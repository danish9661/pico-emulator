/*
 * RP2040 USB Controller with Host Enumeration Simulation
 *
 * Simulates a USB host performing device enumeration:
 *   1. Bus reset
 *   2. GET_DEVICE_DESCRIPTOR (8 bytes)
 *   3. SET_ADDRESS
 *   4. GET_DEVICE_DESCRIPTOR (full)
 *   5. GET_CONFIGURATION_DESCRIPTOR
 *   6. SET_CONFIGURATION
 *   7. CDC SET_LINE_CODING + SET_CONTROL_LINE_STATE
 *
 * After enumeration, CDC bulk endpoints are bridged to stdout/stdin.
 */

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "usb.h"
#include "emulator.h"
#include "nvic.h"
#include "devtools.h"
#include "usbdev.h"

usb_state_t usb_state;
int usb_cdc_stdout_enabled = 0;

/* ========================================================================
 * DPRAM Helpers
 * ======================================================================== */

static uint32_t dpram_read32(uint32_t off) {
    uint32_t val;
    memcpy(&val, &usb_state.dpram[off], 4);
    return val;
}

static void dpram_write32(uint32_t off, uint32_t val) {
    memcpy(&usb_state.dpram[off], &val, 4);
}

/* ========================================================================
 * Interrupt Handling
 * ======================================================================== */

static uint32_t usb_compute_intr(void) {
    uint32_t intr = 0;
    if (usb_state.buff_status)
        intr |= USB_INTR_BUFF_STATUS;
    if (usb_state.sie_status & USB_SIE_BUS_RESET)
        intr |= USB_INTR_BUS_RESET;
    if (usb_state.sie_status & USB_SIE_SETUP_REC)
        intr |= USB_INTR_SETUP_REQ;
    if (usb_state.sie_status & USB_SIE_TRANS_COMPLETE)
        intr |= USB_INTR_TRANS_COMPLETE;
    /* RP2350/Zephyr udc_rpi_pico: VBUS_DETECT in INTR mirrors
     * SIE_STATUS.VBUS_DETECTED; the guest handler pullups DP on it
     * (and W1C-clears SIE_STATUS to drop the level). Gated to RP2350
     * mode so the RP2040 TinyUSB path is untouched. */
    if (membus_rp2350_mode && (usb_state.sie_status & USB_SIE_VBUS_DETECTED))
        intr |= USB_INTR_VBUS_DETECT;
    return intr;
}

static void usb_fire_irq(void) {
    uint32_t intr = usb_compute_intr();
    uint32_t ints = (intr | usb_state.intf) & usb_state.inte;
    { static int rtr = -1; if (rtr < 0) rtr = getenv("PICOEMU_USB_TRACE") ? 1 : 0;
      static int rcnt = 0;
      if (rtr && rcnt < 400) { rcnt++; fprintf(stderr, "[USB-FIRE] ints=%08x intr=%08x inte=%08x buff=%08x sie=%08x\n", ints, intr, usb_state.inte, usb_state.buff_status, usb_state.sie_status); } }
    if (ints) {
        nvic_signal_rp2350_irq(IRQ_USBCTRL_IRQ_ACPI);  /* USBCTRL_IRQ */
    }
}

/* ========================================================================
 * Setup Packet Injection
 * ======================================================================== */

static void usb_send_setup(uint8_t bmRequestType, uint8_t bRequest,
                           uint16_t wValue, uint16_t wIndex, uint16_t wLength) {
    usb_state.dpram[0] = bmRequestType;
    usb_state.dpram[1] = bRequest;
    usb_state.dpram[2] = wValue & 0xFF;
    usb_state.dpram[3] = (wValue >> 8) & 0xFF;
    usb_state.dpram[4] = wIndex & 0xFF;
    usb_state.dpram[5] = (wIndex >> 8) & 0xFF;
    usb_state.dpram[6] = wLength & 0xFF;
    usb_state.dpram[7] = (wLength >> 8) & 0xFF;

    usb_state.sie_status |= USB_SIE_SETUP_REC;
    usb_state.ctrl_state = USB_CTRL_SETUP_SENT;
    usb_fire_irq();
}

/* Complete an EP0 IN transfer (device sent data to us).
 * Emulates RP2040 HW completion of a device-TX buffer:
 *   armed     = AVAIL=1 FULL=1 LEN=buflen (bufctrl_prepare16, is_rx=false)
 *   completed = AVAIL=0 FULL=0 LEN=xferred (HW clears both; sync asserts
 *               !FULL for TX and counts bytes from LEN).
 * Preserve LEN so the guest ISR counts this packet; clear AVAIL so the
 * next arming via bufctrl_write32 doesn't panic("already available"). */
static void usb_complete_ep0_in(void) {
    uint32_t buf_ctrl = dpram_read32(USB_DPRAM_BUF_CTRL);  /* EP0 IN at 0x080 */
    buf_ctrl &= ~(USB_BUF_CTRL_AVAILABLE | USB_BUF_CTRL_FULL);
    dpram_write32(USB_DPRAM_BUF_CTRL, buf_ctrl);
    usb_state.buff_status |= (1u << 0);  /* EP0_IN */
    usb_fire_irq();
}

/* Complete an EP0 OUT transfer (we sent data to device) */
static void usb_complete_ep0_out(uint8_t *data, int len) {
    /* Write data to EP0 buffer */
    if (data && len > 0) {
        memcpy(&usb_state.dpram[USB_DPRAM_EP0_BUF], data, len);
    }
    uint32_t buf_ctrl = dpram_read32(USB_DPRAM_BUF_CTRL + 4);  /* EP0 OUT at 0x084 */
    buf_ctrl &= ~USB_BUF_CTRL_AVAILABLE;
    buf_ctrl |= USB_BUF_CTRL_FULL;
    buf_ctrl = (buf_ctrl & ~USB_BUF_CTRL_LEN_MASK) | (len & USB_BUF_CTRL_LEN_MASK);
    dpram_write32(USB_DPRAM_BUF_CTRL + 4, buf_ctrl);
    usb_state.buff_status |= (1u << 1);  /* EP0_OUT */
    usb_fire_irq();
}

/* WASM debug probes (see picoemu_usb_state32) */
int usb_enum_state_dbg(void) { return (int)usb_state.enum_state; }
int usb_ctrl_state_dbg(void) { return (int)usb_state.ctrl_state; }

/* ========================================================================
 * Control Transfer State Machine
 * ======================================================================== */

static void usb_ctrl_step(void) {
    uint32_t buf_ctrl;
    /* Transition trace (PICOEMU_USB_TRACE=1): logs enum/ctrl changes + guard.
     * Invaluable for diagnosing host/device handshake desyncs. */
    static int trace_en = -1;
    if (trace_en < 0) trace_en = getenv("PICOEMU_USB_TRACE") ? 1 : 0;
    static int last_enum = -1, last_ctrl = -1;
    if (trace_en && ((int)usb_state.enum_state != last_enum ||
                     (int)usb_state.ctrl_state != last_ctrl)) {
        uint32_t in_bc = dpram_read32(USB_DPRAM_BUF_CTRL);
        uint32_t out_bc = dpram_read32(USB_DPRAM_BUF_CTRL + 4);
        fprintf(stderr, "[USB-TRACE] enum=%d ctrl=%d EP0IN=%08x EP0OUT=%08x setup=%02x%02x-%04x-%04x-%d\n",
                (int)usb_state.enum_state, (int)usb_state.ctrl_state,
                in_bc, out_bc, usb_state.dpram[0], usb_state.dpram[1],
                usb_state.dpram[2] | (usb_state.dpram[3] << 8),
                usb_state.dpram[4] | (usb_state.dpram[5] << 8),
                usb_state.dpram[6] | (usb_state.dpram[7] << 8));
        last_enum = (int)usb_state.enum_state;
        last_ctrl = (int)usb_state.ctrl_state;
    }
    /* SagePico/TinyUSB retry guard: if a control stage stalls (firmware
     * retrying cdcd_control_xfer_cb), auto-complete after N polls so the
     * stack doesn't leak via infinite retries. Counter per ctrl_state.
     * NOTE: threshold is in usb_step() polls, NOT wall time. MP's
     * GET_CONFIG_DATA stalls ~2M polls legitimately (multi-packet IN
     * needs the guest ISR to re-arm packet 2 after we consume packet 1;
     * the guest only runs between our polls). 2000000 is safe for the
     * sweep but ages out real MP traffic; keep high, never remove. */
    static int ctrl_stall_ctr = 0;
    static int ctrl_last_state = -1;
    if ((int)usb_state.ctrl_state != ctrl_last_state) {
        ctrl_last_state = (int)usb_state.ctrl_state;
        ctrl_stall_ctr = 0;
    } else if (usb_state.ctrl_state != USB_CTRL_IDLE &&
               usb_state.ctrl_state != USB_CTRL_DONE) {
        /* A real host NEVER abandons a control transfer: it waits (or port-
         * resets) but never injects the next SETUP mid-transfer, because the
         * device would see a stale AVAILABLE arming and TinyUSB panics with
         * "ep %d %s was already available". Firmware routinely masks IRQs
         * for >20k instructions during XIP flash ops, so impatience here
         * desyncs host/device. Just wait; -timeout bounds the run. Log
         * (throttled) so genuine stalls are still observable. */
        if (++ctrl_stall_ctr == 2000000) {
            fprintf(stderr, "[USB] still waiting: enum=%d ctrl=%d (firmware may have IRQs masked)\n",
                    (int)usb_state.enum_state, (int)usb_state.ctrl_state);
            ctrl_stall_ctr = 0;
        }
        /* Fall through: keep waiting for the firmware (never force DONE). */
    }
    switch (usb_state.ctrl_state) {
    case USB_CTRL_IDLE:
    case USB_CTRL_DONE:
        break;

    case USB_CTRL_SETUP_SENT:
        /* Setup just sent — advance immediately. Real HW raises the
         * SETUP_REQ interrupt and tinyusb's IRQ handler consumes the
         * packet WITHOUT writing SIE_STATUS (it clears via INTS), so
         * gating on firmware clearing SETUP_REC waits forever — the old
         * code stalled every transfer at SETUP_SENT (enum never left 4).
         * The transfer-type branch is purely a function of the setup
         * packet we just staged. */
        {
            /* Firmware cleared it, now determine transfer type from setup packet */
            uint8_t bmRequestType = usb_state.dpram[0];
            uint16_t wLength = usb_state.dpram[6] | (usb_state.dpram[7] << 8);

            if (wLength == 0) {
                /* No data phase — wait for status IN (ZLP) */
                usb_state.ctrl_state = USB_CTRL_WAIT_STATUS_IN;
            } else if (bmRequestType & 0x80) {
                /* IN transfer (device → host) — track expected length for multi-packet */
                usb_state.in_accum_len = 0;
                usb_state.in_expected_len = wLength;
                usb_state.ctrl_state = USB_CTRL_WAIT_DATA_IN;
            } else {
                /* OUT transfer (host → device) */
                usb_state.ctrl_state = USB_CTRL_WAIT_DATA_OUT;
            }
        }
        break;

    case USB_CTRL_WAIT_DATA_IN:
        buf_ctrl = dpram_read32(USB_DPRAM_BUF_CTRL);  /* EP0 IN */
        /* tinyusb arms IN with AVAILABLE set; FULL is set only when it
         * copies device->host data (sync_ep_buffer asserts !FULL for
         * TX!). Evidence matrix (live traces):
         *   GET_DESC_8/18/9/84: AVAIL=1 FULL=0 LEN>0  -> pickup, works
         *   hello_usb status ZLP: AVAIL=1 FULL=0 LEN=0 -> must pickup
         *   idle residue after usb_complete_ep0_in: AVAIL=0 LEN=0
         * So: match AVAILABLE regardless of FULL/LEN. The transfer-end
         * test below (expected/short/ZLP) decides completion; a
         * zero-length pickup with expected>accum simply forwards to
         * status (correct ZLP-early-termination semantics). */
        if (buf_ctrl & USB_BUF_CTRL_AVAILABLE) {
            /* Firmware has data ready — accumulate into in_accum buffer */
            int pkt_len = buf_ctrl & USB_BUF_CTRL_LEN_MASK;
            if (pkt_len > 0 && usb_state.in_accum_len + pkt_len <= (int)sizeof(usb_state.in_accum)) {
                memcpy(&usb_state.in_accum[usb_state.in_accum_len],
                       &usb_state.dpram[USB_DPRAM_EP0_BUF], pkt_len);
                usb_state.in_accum_len += pkt_len;
            }
            usb_complete_ep0_in();

            /* Check if transfer is complete:
             * - received all expected bytes, OR
             * - short packet (less than max packet size = 64), OR
             * - zero-length packet.
             *
             * NOTE: do NOT rewrite buf_ctrl LEN here. TinyUSB's ISR counts
             * each packet from the LEN field left by usb_complete_ep0_in;
             * stamping the running total corrupts its accounting (remaining
             * underflows, endpoint re-arms, and the next arming panics with
             * "ep %d %s was already available"). Parsers read in_accum. */
            if (usb_state.in_accum_len >= usb_state.in_expected_len ||
                pkt_len < 64 || pkt_len == 0) {
                usb_state.ctrl_state = USB_CTRL_WAIT_STATUS_OUT;
            }
            /* else: wait for next packet */
        }
        break;

    case USB_CTRL_WAIT_STATUS_OUT:
        buf_ctrl = dpram_read32(USB_DPRAM_BUF_CTRL + 4);  /* EP0 OUT */
        if (buf_ctrl & USB_BUF_CTRL_AVAILABLE) {
            /* Firmware ready for status ZLP */
            usb_complete_ep0_out(NULL, 0);
            usb_state.ctrl_state = USB_CTRL_DONE;
        }
        break;

    case USB_CTRL_WAIT_DATA_OUT:
        buf_ctrl = dpram_read32(USB_DPRAM_BUF_CTRL + 4);  /* EP0 OUT */
        if (buf_ctrl & USB_BUF_CTRL_AVAILABLE) {
            /* Firmware ready to receive data */
            usb_complete_ep0_out(usb_state.out_data, usb_state.out_data_len);
            usb_state.ctrl_state = USB_CTRL_WAIT_STATUS_IN;
        }
        break;

    case USB_CTRL_WAIT_STATUS_IN:
        buf_ctrl = dpram_read32(USB_DPRAM_BUF_CTRL);  /* EP0 IN */
        /* Status-IN (any no-data setup: SET_ADDRESS, SET_CONFIG, class
         * OUT with len 0): tinyusb status_stage_xact arms EP0-IN
         * AVAILABLE-only LEN 0 (usbd_edpt_xfer(ep_in, NULL, 0) ->
         * prepare_ep_buffer buflen 0, FULL clear). RP2040 DCD's
         * dcd_set_address is just hw_endpoint_xfer(0x80, NULL, 0) —
         * same arming, no shortcut. Match AVAILABLE regardless of
         * FULL; LEN 0 always here (any LEN>0 would be a DATA stage,
         * which has its own state). */
        if (buf_ctrl & USB_BUF_CTRL_AVAILABLE) {
            /* Firmware sending status ZLP */
            usb_complete_ep0_in();
            usb_state.ctrl_state = USB_CTRL_DONE;
        }
        break;
    }
}

/* ========================================================================
 * Enumeration State Machine
 * ======================================================================== */

/* Parse configuration descriptor to find CDC bulk endpoints.
 * Reads from in_accum (NOT EP0BUF: multi-packet transfers only leave the
 * last packet staged, and buf_ctrl LEN must keep per-packet values). */
static void usb_parse_config_desc(void) {
    uint8_t *buf = usb_state.in_accum;
    int total_len = usb_state.in_accum_len;
    if (total_len < 9) return;
    { static int tr=-1; if(tr<0) tr=getenv("PICOEMU_USB_TRACE")?1:0;
      if(tr){ fprintf(stderr,"[USB-CFG] len=%d:",total_len);
        for(int i=0;i<total_len;i++) fprintf(stderr," %02x",buf[i]); fprintf(stderr,"\n"); } }

    int pos = 0;
    int in_cdc_data = 0;

    while (pos + 1 < total_len) {
        int desc_len = buf[pos];
        int desc_type = buf[pos + 1];
        if (desc_len < 2 || pos + desc_len > total_len) break;

        if (desc_type == 4 && desc_len >= 9) {
            /* Interface descriptor */
            int iface_class = buf[pos + 5];
            int iface_subclass = buf[pos + 6];
            if (iface_class == 0x0A) {
                /* CDC Data class — endpoints are here */
                in_cdc_data = 1;
            } else {
                if (iface_class == 0x02 && iface_subclass == 0x02) {
                    /* CDC ACM Communication interface — class requests go here */
                    usb_state.cdc_iface = buf[pos + 2];
                }
                in_cdc_data = 0;
            }
        }

        if (desc_type == 5 && desc_len >= 7 && in_cdc_data) {
            /* Endpoint descriptor in CDC Data interface */
            int ep_addr = buf[pos + 2];
            int ep_attr = buf[pos + 3] & 0x03;
            if (ep_attr == 2) {  /* Bulk */
                if (ep_addr & 0x80) {
                    usb_state.cdc_in_ep = ep_addr & 0x0F;
                } else {
                    usb_state.cdc_out_ep = ep_addr & 0x0F;
                }
            }
        }

        pos += desc_len;
    }
}

static void usb_enum_step(void) {
    if (usb_state.ctrl_state != USB_CTRL_IDLE &&
        usb_state.ctrl_state != USB_CTRL_DONE)
        return;  /* Transfer in progress */

    if (usb_state.delay > 0) {
        usb_state.delay--;
        return;
    }

    switch (usb_state.enum_state) {
    case USB_ENUM_DISABLED:
        break;

    case USB_ENUM_WAIT_PULLUP:
        if (usb_state.sie_ctrl & USB_SIE_CTRL_PULLUP_EN) {
            usb_state.enum_state = USB_ENUM_BUS_RESET;
            usb_state.delay = 500;
        }
        break;

    case USB_ENUM_BUS_RESET:
        usb_state.sie_status |= USB_SIE_BUS_RESET | USB_SIE_CONNECTED;
        usb_fire_irq();
        usb_state.enum_state = USB_ENUM_GET_DESC_8;
        usb_state.delay = 500;
        usb_state.ctrl_state = USB_CTRL_IDLE;
        break;

    case USB_ENUM_GET_DESC_8:
        /* Gate the first SETUP on the guest acking BUS_RESET (clearing
         * SIE_STATUS.BUS_RESET in its ISR). A real host holds reset for
         * ~10ms and only then sends tokens, by which time the device has
         * taken the reset IRQ. If SETUP_REC and BUS_RESET are ever both
         * pending in the guest's INTS snapshot, TinyUSB's handler queues
         * SETUP *before* BUS_RESET (dcd_rp2040.c handler order), so the
         * thread arms the data stage, then processes BUS_RESET ->
         * usbd_reset() zeroes _ctrl_xfer, then the XFER_COMPLETE event
         * arrives with a zeroed request (direction=OUT) and the status
         * stage silently never arms (PicoGhostHID/TinyOS-RV32 stall at
         * ctrl=WAIT_STATUS_OUT; MP/CP only survived by taking the reset
         * IRQ inside the old fixed 500-step delay). Wait for the ack;
         * -timeout bounds guests that never clear it. */
        if (usb_state.sie_status & USB_SIE_BUS_RESET) break;
        /* GET_DEVICE_DESCRIPTOR, first 8 bytes */
        usb_send_setup(0x80, 6, 0x0100, 0, 8);
        usb_state.enum_state = USB_ENUM_SET_ADDRESS;
        break;

    case USB_ENUM_SET_ADDRESS:
        if (usb_state.ctrl_state == USB_CTRL_DONE) {
            /* Assign address 1 */
            usb_send_setup(0x00, 5, 1, 0, 0);
            usb_state.enum_state = USB_ENUM_GET_DESC_FULL;
            usb_state.delay = 50;
        }
        break;

    case USB_ENUM_GET_DESC_FULL:
        if (usb_state.ctrl_state == USB_CTRL_DONE) {
            usb_state.ctrl_state = USB_CTRL_IDLE;
            /* GET_DEVICE_DESCRIPTOR, full 18 bytes */
            usb_send_setup(0x80, 6, 0x0100, 0, 18);
            usb_state.enum_state = USB_ENUM_GET_CONFIG_SHORT;
        }
        break;

    case USB_ENUM_GET_CONFIG_SHORT:
        if (usb_state.ctrl_state == USB_CTRL_DONE) {
            usb_state.ctrl_state = USB_CTRL_IDLE;
            /* GET_CONFIGURATION_DESCRIPTOR, first 9 bytes to get total length */
            usb_send_setup(0x80, 6, 0x0200, 0, 9);
            usb_state.enum_state = USB_ENUM_GET_CONFIG_FULL;
        }
        break;

    case USB_ENUM_GET_CONFIG_FULL:
        if (usb_state.ctrl_state == USB_CTRL_DONE) {
            /* Read wTotalLength from the 9-byte config header (in_accum).
             * No 255 cap: MP's CDC config is small (75B) but MSC/NCM
             * composites exceed 255 and truncation wedges parsing. */
            usb_state.config_total_len = 0;
            if (usb_state.in_accum_len >= 4)
                usb_state.config_total_len =
                    usb_state.in_accum[2] | (usb_state.in_accum[3] << 8);
            if (usb_state.config_total_len > (int)sizeof(usb_state.in_accum))
                usb_state.config_total_len = sizeof(usb_state.in_accum);
            usb_state.ctrl_state = USB_CTRL_IDLE;
            /* GET_CONFIGURATION_DESCRIPTOR, full length */
            usb_send_setup(0x80, 6, 0x0200, 0, usb_state.config_total_len);
            usb_state.enum_state = USB_ENUM_GET_CONFIG_DATA;
        }
        break;

    case USB_ENUM_GET_CONFIG_DATA:
        if (usb_state.ctrl_state == USB_CTRL_DONE) {
            /* Parse CDC endpoints now: string requests below will clobber EP0 buf */
            usb_parse_config_desc();
            usbhost_parse_config(usb_state.in_accum, usb_state.in_accum_len);
            if (usb_state.cdc_in_ep == 0) usb_state.cdc_in_ep = 2;
            if (usb_state.cdc_out_ep == 0) usb_state.cdc_out_ep = 2;
            usb_state.ctrl_state = USB_CTRL_IDLE;
            /* GET_STRING descriptor 0 (language IDs) like a real host */
            usb_send_setup(0x80, 6, 0x0300, 0, 4);
            usb_state.enum_state = USB_ENUM_GET_STRING_LANG;
        }
        break;

    case USB_ENUM_GET_STRING_LANG:
        if (usb_state.ctrl_state == USB_CTRL_DONE) {
            usb_state.ctrl_state = USB_CTRL_IDLE;
            /* GET_STRING manufacturer (index 1) */
            usb_send_setup(0x80, 6, 0x0301, 0x0409, 64);
            usb_state.enum_state = USB_ENUM_GET_STRING_MFR;
        }
        break;

    case USB_ENUM_GET_STRING_MFR:
        if (usb_state.ctrl_state == USB_CTRL_DONE) {
            usb_state.ctrl_state = USB_CTRL_IDLE;
            /* GET_STRING product (index 2) */
            usb_send_setup(0x80, 6, 0x0302, 0x0409, 64);
            usb_state.enum_state = USB_ENUM_GET_STRING_PROD;
        }
        break;

    case USB_ENUM_GET_STRING_PROD:
        if (usb_state.ctrl_state == USB_CTRL_DONE) {
            usb_state.ctrl_state = USB_CTRL_IDLE;
            /* GET_STRING serial (index 3) */
            usb_send_setup(0x80, 6, 0x0303, 0x0409, 64);
            usb_state.enum_state = USB_ENUM_GET_STRING_SN;
        }
        break;

    case USB_ENUM_GET_STRING_SN:
        if (usb_state.ctrl_state == USB_CTRL_DONE) {
            usb_state.ctrl_state = USB_CTRL_IDLE;
            /* SET_CONFIGURATION 1 */
            usb_send_setup(0x00, 9, 1, 0, 0);
            usb_state.enum_state = USB_ENUM_SET_CONFIG;
        }
        break;

    case USB_ENUM_SET_CONFIG:
        if (usb_state.ctrl_state == USB_CTRL_DONE) {
            usb_state.ctrl_state = USB_CTRL_IDLE;
            /* SET_INTERFACE alt 0 is only meaningful for the CDC data
             * interface (the CDC-oriented template this host model was
             * built around). A real host does not send it to
             * single-alt-setting HID/vendor devices, and GP2040-CE's
             * TinyUSB (vendor/XInput personality, one FF interface)
             * stalls EP0 on it — the guest reads the SETUP, never arms
             * the status-IN ZLP, and enumeration wedged at WAIT_STATUS_IN
             * forever. Skip straight to the class tail when no CDC
             * interface is present. */
            if (usbhost_has_class(0x02) || usbhost_has_class(0x0A)) {
                /* SET_INTERFACE: select CDC data alt-setting (like real host after config) */
                usb_send_setup(0x01, 0x0B, 0, usb_state.cdc_iface, 0);
                usb_state.enum_state = USB_ENUM_SET_INTERFACE;
            } else {
                (void)usbhost_post_config_setup();
                usb_state.enum_state = USB_ENUM_ACTIVE;
            }
        }
        break;

    case USB_ENUM_SET_INTERFACE:
        if (usb_state.ctrl_state == USB_CTRL_DONE) {
            usb_state.ctrl_state = USB_CTRL_IDLE;
            if (usbhost_post_config_setup()) {
                usb_state.enum_state = USB_ENUM_ACTIVE;
                break;
            }
            /* SET_LINE_CODING: 115200 baud, 8N1 */
            usb_state.out_data[0] = 0x00; usb_state.out_data[1] = 0xC2;
            usb_state.out_data[2] = 0x01; usb_state.out_data[3] = 0x00; /* 115200 LE */
            usb_state.out_data[4] = 0x00; /* 1 stop bit */
            usb_state.out_data[5] = 0x00; /* No parity */
            usb_state.out_data[6] = 0x08; /* 8 data bits */
            usb_state.out_data_len = 7;
            usb_send_setup(0x21, 0x20, 0, usb_state.cdc_iface, 7);
            usb_state.enum_state = USB_ENUM_CDC_SET_LINE_CODING;
        }
        break;

    case USB_ENUM_CDC_SET_LINE_CODING:
        if (usb_state.ctrl_state == USB_CTRL_DONE) {
            usb_state.ctrl_state = USB_CTRL_IDLE;
            /* SET_LINE_CODING: 115200 baud, 8N1 */
            usb_state.out_data[0] = 0x00; usb_state.out_data[1] = 0xC2;
            usb_state.out_data[2] = 0x01; usb_state.out_data[3] = 0x00; /* 115200 LE */
            usb_state.out_data[4] = 0x00; /* 1 stop bit */
            usb_state.out_data[5] = 0x00; /* No parity */
            usb_state.out_data[6] = 0x08; /* 8 data bits */
            usb_state.out_data_len = 7;
            usb_send_setup(0x21, 0x20, 0, usb_state.cdc_iface, 7);
            usb_state.enum_state = USB_ENUM_CDC_SET_CTRL_LINE;
        }
        break;

    case USB_ENUM_CDC_SET_CTRL_LINE:
        if (usb_state.ctrl_state == USB_CTRL_DONE) {
            usb_state.ctrl_state = USB_CTRL_IDLE;
            /* SET_CONTROL_LINE_STATE: DTR=1, RTS=1 */
            usb_send_setup(0x21, 0x22, 0x0003, usb_state.cdc_iface, 0);
            usb_state.enum_state = USB_ENUM_ACTIVE;
        }
        break;

    case USB_ENUM_ACTIVE:
        if (usb_state.ctrl_state == USB_CTRL_DONE) {
            usb_state.ctrl_state = USB_CTRL_IDLE;
        }
        break;
    }
}

/* ========================================================================
 * CDC Data Path
 * ======================================================================== */

static void usb_handle_cdc(void) {
    if (usb_state.cdc_in_ep == 0) return;

    /* Check CDC bulk IN endpoint for data from device */
    int ep = usb_state.cdc_in_ep;
    uint32_t buf_ctrl_off = USB_DPRAM_BUF_CTRL + ep * 8;  /* IN */
    uint32_t buf_ctrl = dpram_read32(buf_ctrl_off);

    if ((buf_ctrl & USB_BUF_CTRL_FULL) && (buf_ctrl & USB_BUF_CTRL_AVAILABLE)) {
        /* IN direction (device->host): bufctrl_prepare16(is_rx=false)
         * arms AVAIL=1 FULL=1 LEN=buflen. Our completion clears both
         * (HW semantics; guest sync asserts !FULL for TX), so a picked
         * buffer never re-matches — no duplicate emits. */
        int len = buf_ctrl & USB_BUF_CTRL_LEN_MASK;
        {
            static int cin_tr = -1;
            if (cin_tr < 0) cin_tr = getenv("PICOEMU_USB_TRACE") ? 1 : 0;
            if (cin_tr)
                fprintf(stderr, "[USB-CDC] IN ep=%d len=%d bc=%08x\n", ep, len, buf_ctrl);
        }

        /* Get buffer address from EP control register */
        uint32_t ep_ctrl_off = USB_DPRAM_EP_CTRL + (ep - 1) * 8;  /* IN control */
        uint32_t ep_ctrl = dpram_read32(ep_ctrl_off);
        uint32_t buf_addr = (ep_ctrl & 0xFFFF) & ~0x3F;  /* bits [15:6] << 0, already aligned */
        /* Actually bits [15:6] are the address divided by 64 ... no, bits [15:6] ARE the address with lower 6 bits zero */
        /* RP2040: BUFFER_ADDRESS is bits [15:6], shift not needed since they store byte address with 64-byte alignment */
        buf_addr = ep_ctrl & 0xFFC0;  /* bits [15:6] */

        if (buf_addr > 0 && buf_addr + len <= USBCTRL_DPRAM_SIZE) {
            /* Always emit CDC output to stdout (UART TX has its own path in
             * uart.c). -stdin selects the *input* target only; conditioning
             * output on usb_cdc_stdout_enabled is what muted UART shells.
             * WASM exception: the browser has a single serial monitor, so
             * CDC output always goes there via putchar (fwrite would bypass
             * it to console.log). */
#ifdef __EMSCRIPTEN__
                /* WASM: route via putchar so browser serial monitor (uart_tx_buf)
                 * captures USB CDC too; fwrite would bypass it to console.log. */
                for (int i = 0; i < len; i++) putchar((int)usb_state.dpram[buf_addr + i]);
#else
                fwrite(&usb_state.dpram[buf_addr], 1, (size_t)len, stdout);
                /* M23: batch flush, not per-write */
                static int cdc_flush_ctr = 0;
                if (++cdc_flush_ctr >= 8 || memchr(&usb_state.dpram[buf_addr], '\n', (size_t)len)) {
                    fflush(stdout);
                    cdc_flush_ctr = 0;
                }
#endif
                if (__builtin_expect(expect_enabled, 0))
                    expect_append((const char *)&usb_state.dpram[buf_addr], (size_t)len);
        }

        /* Complete the transfer */
        buf_ctrl &= ~(USB_BUF_CTRL_AVAILABLE | USB_BUF_CTRL_FULL);
        dpram_write32(buf_ctrl_off, buf_ctrl);
        usb_state.buff_status |= (1u << (ep * 2));  /* EPn_IN */
        usb_fire_irq();
    }
}

/* Push a byte into the CDC OUT endpoint (for stdin input) */
int usb_cdc_rx_push(uint8_t byte) {
    if (usb_state.enum_state != USB_ENUM_ACTIVE) return 0;
    if (usb_state.cdc_out_ep == 0) return 0;

    /* Queue into CDC RX FIFO */
    if (usb_state.cdc_rx_count < (int)sizeof(usb_state.cdc_rx_fifo)) {
        usb_state.cdc_rx_fifo[usb_state.cdc_rx_head] = byte;
        usb_state.cdc_rx_head = (usb_state.cdc_rx_head + 1) % (int)sizeof(usb_state.cdc_rx_fifo);
        usb_state.cdc_rx_count++;
        return 1;
    }

    return 0;
}

int usb_cdc_stdio_active(void) {
    return usb_state.enum_state == USB_ENUM_ACTIVE &&
           usb_state.cdc_in_ep != 0 &&
           usb_state.cdc_out_ep != 0;
}

/* Drain CDC RX FIFO into the OUT endpoint when firmware has buffer available */
static void usb_cdc_rx_drain(void) {
    if (usb_state.cdc_rx_count == 0) return;
    if (usb_state.cdc_out_ep == 0) return;

    int ep = usb_state.cdc_out_ep;
    uint32_t buf_ctrl_off = USB_DPRAM_BUF_CTRL + ep * 8 + 4;  /* OUT */
    uint32_t buf_ctrl = dpram_read32(buf_ctrl_off);

    {
        static int cdc_tr = -1;
        if (cdc_tr < 0) cdc_tr = getenv("PICOEMU_USB_TRACE") ? 1 : 0;
        if (cdc_tr) {
            uint32_t ep_ctrl_dbg = dpram_read32(USB_DPRAM_EP_CTRL + (ep - 1) * 8 + 4);
            fprintf(stderr, "[USB-CDC] drain? count=%d ep=%d bc=%08x epctrl=%08x\n",
                    usb_state.cdc_rx_count, ep, buf_ctrl, ep_ctrl_dbg);
        }
    }

    /* OUT direction (host->device): tinyusb's bufctrl_prepare16 arms
     * RX with AVAILABLE *SET* and FULL *CLEAR* (FULL is TX-only:
     * buf_ctrl |= FULL runs only when !is_rx; verified Sep 2026
     * against MP's bundled tinyusb b549ac1: bufctrl_prepare16 /
     * bufctrl_write32 / dcd_rp2040.c BUFF_STATUS handler). Drain ONLY
     * the armed state (AVAIL=1 FULL=0). A FULL=1 residue is OUR
     * unconsumed completion (HW sets FULL + clears AVAIL on RX done;
     * guest sync asserts FULL) — rewriting it before the guest ISR
     * reaps it destroys the pending bytes (live evidence: 16B
     * "import bluetooth" overwritten by 1B CR). The guest re-arms
     * over FULL=1 freely (bufctrl_write32 panics only on AVAIL, not
     * FULL), so waiting wedges nothing; FIFO holds bytes till then.
     * buf_addr: low 16 bits of EP_CTRL (dpram offset), 64B-aligned. */
    if ((buf_ctrl & USB_BUF_CTRL_AVAILABLE) &&
        !(buf_ctrl & USB_BUF_CTRL_FULL)) {
        /* Get buffer address and max packet size */
        uint32_t ep_ctrl_off = USB_DPRAM_EP_CTRL + (ep - 1) * 8 + 4;  /* OUT control */
        uint32_t ep_ctrl = dpram_read32(ep_ctrl_off);
        uint32_t buf_addr = (ep_ctrl & 0xFFFF) & ~0x3F;
        int max_pkt = buf_ctrl & USB_BUF_CTRL_LEN_MASK;
        if (max_pkt == 0) max_pkt = 64;

        if (buf_addr > 0 && buf_addr < USBCTRL_DPRAM_SIZE) {
            /* Copy as many bytes as possible from FIFO into the buffer */
            int len = 0;
            while (len < max_pkt && usb_state.cdc_rx_count > 0 &&
                   buf_addr + len < USBCTRL_DPRAM_SIZE) {
                usb_state.dpram[buf_addr + len] = usb_state.cdc_rx_fifo[usb_state.cdc_rx_tail];
                usb_state.cdc_rx_tail = (usb_state.cdc_rx_tail + 1) % (int)sizeof(usb_state.cdc_rx_fifo);
                usb_state.cdc_rx_count--;
                len++;
            }

            /* HW completion: HW writes xferred LEN and sets FULL=1,
             * then raises BUFF_STATUS. AVAIL is consumed (guest's next
             * bufctrl_write32 panics if it is still set). LEN = our
             * bytes so the sync copies exactly them. */
            buf_ctrl = (buf_ctrl & ~(USB_BUF_CTRL_AVAILABLE | USB_BUF_CTRL_LEN_MASK))
                     | USB_BUF_CTRL_FULL | (len & USB_BUF_CTRL_LEN_MASK);
            dpram_write32(buf_ctrl_off, buf_ctrl);
            usb_state.buff_status |= (1u << (ep * 2 + 1));  /* EPn_OUT */
            usb_fire_irq();
        }
    }
}

/* ========================================================================
 * USB Step (called from main loop)
 * ======================================================================== */

/* Generic endpoint pump: for each registered non-CDC endpoint,
 * complete armed buffers from the class backend queues. CDC bulk is
 * handled by usb_handle_cdc/usb_cdc_rx_drain above. EPn buffer addr
 * comes from EP_CTRL (dpram offset, 64B aligned), LEN from BUF_CTRL. */
/* Guest-as-host async ("interrupt") endpoint address registers
 * ADDR_ENDP1..15 (offsets 0x04..0x3C): TinyUSB's rp2040/rp2350 HCD
 * programs one slot per non-control endpoint (device addr [6:0],
 * endpoint [19:16], INTEP_DIR bit25 = OUT). Pump matching below keys
 * off these; kept out of usb_state_t (save-state stable). */
static uint32_t gh_addr_endp[15];

/* Guest-as-host async IN delivery: TinyUSB HCD opens EP1+ as async
 * endpoints whose control/buffer-control live in the host DPRAM
 * int_ep areas (int_ep_ctrl @0x008, int_ep_buffer_ctrl @0x088, data
 * buffers inside epx_data @0x180+), NOT the device-mode EPn slots
 * the registry loop below scans. For each armed async IN slot
 * (AVAILABLE set, FULL clear = RX arming), pull a report from the
 * class backend and complete it RX-style (FULL set, LEN=n,
 * BUFF_STATUS bit (slot+1)*2 = IEPn IN per hcd_rp2040.c). */
static void usbhost_pump_guesthost_async(void) {
    if (!usbhost_guesthost_active()) return;
    /* Pace deliveries to the endpoint's bInterval (10 ms FS frames
     * for our keyboard): on hardware the host polls EP1 at that
     * interval, so a press report remains the latest report for a
     * whole guest frame and edge detection in the guest app sees it.
     * Delivering press+release back-to-back inside one guest frame
     * (possible here because usb_step runs per guest instruction)
     * coalesces them -- the app only ever observes the release. */
    {
        static uint64_t gh_last_deliver;
        uint64_t iv = 10000ull * (timing_config.cycles_per_us
                                  ? timing_config.cycles_per_us : 1);
        if (global_cycle_count - gh_last_deliver < iv) return;
        gh_last_deliver = global_cycle_count;
    }
    for (int slot = 0; slot < 15; slot++) {
        uint32_t bc_off = 0x088 + slot * 8;
        uint32_t bc = dpram_read32(bc_off);
        if (!(bc & USB_BUF_CTRL_AVAILABLE)) continue;
        if (bc & USB_BUF_CTRL_FULL) continue; /* RX arms FULL=0 */
        uint32_t ec = dpram_read32(0x008 + slot * 8);
        if (!(ec & (1u << 31))) continue; /* EP_CTRL_ENABLE */
        uint32_t reg = gh_addr_endp[slot];
        int epnum = (int)((reg >> 16) & 0xF);
        int is_out = (reg >> 25) & 1;
        if (!epnum || is_out) continue;
        int cls = -1;
        int ep_count = usbhost_ep_count_get();
        for (int i = 0; i < ep_count; i++) {
            int en, ein, ex, ec2;
            if (usbhost_ep(i, &en, &ein, &ex, &ec2) && en == epnum && ein) {
                cls = ec2;
                break;
            }
        }
        if (cls < 0 || cls == 0x08 || cls == 0x0A) continue;
        uint32_t buf_addr = ec & 0xFFC0;
        if (!buf_addr || buf_addr >= USBCTRL_DPRAM_SIZE) continue;
        int cap = (int)(bc & USB_BUF_CTRL_LEN_MASK);
        if (cap <= 0) cap = 64;
        if (buf_addr + (uint32_t)cap > USBCTRL_DPRAM_SIZE)
            cap = (int)(USBCTRL_DPRAM_SIZE - buf_addr);
        int n = usbhost_ep_in(epnum, cls, &usb_state.dpram[buf_addr], cap);
        { static int atr = -1; if (atr < 0) atr = getenv("PICOEMU_USB_TRACE") ? 1 : 0;
          if (atr) fprintf(stderr, "[USB-GH-EP1] slot=%d ep=%d cls=%02x bc=%08x ec=%08x buf=%03x n=%d\n",
                           slot, epnum, cls, bc, ec, buf_addr, n); }
        if (n < 0) continue;
        bc = (bc & ~(USB_BUF_CTRL_AVAILABLE | USB_BUF_CTRL_FULL |
                     USB_BUF_CTRL_LEN_MASK)) |
             USB_BUF_CTRL_FULL | ((uint32_t)n & USB_BUF_CTRL_LEN_MASK);
        dpram_write32(bc_off, bc);
        usb_state.buff_status |= (1u << ((slot + 1) * 2));
        usb_fire_irq();
    }
}

static void usbhost_pump(void) {
    usbhost_pump_guesthost_async();
    int ep_count = usbhost_ep_count_get();
    for (int i = 0; i < ep_count; i++) {
        int epnum, is_in, xfer, cls;
        if (!usbhost_ep(i, &epnum, &is_in, &xfer, &cls)) continue;
        if (epnum == 0) continue;
        if (cls == 0x0A) continue; /* CDC data: stdio bridge owns it */
        /* Guest-as-host keyboard: the async pump above owns these
         * endpoints (host int_ep DPRAM layout). The legacy slots
         * coincide numerically (EPn IN buf_ctrl 0x080+ep*8 == int_ep
         * slot ep-1), so without this skip both paths would race to
         * answer the same arming -- and the unpaced legacy path would
         * coalesce press+release inside one guest frame. */
        if (usbhost_guesthost_active()) continue;
        uint32_t bc_off = USB_DPRAM_BUF_CTRL + epnum * 8 + (is_in ? 0 : 4);
        uint32_t bc = dpram_read32(bc_off);
        if (cls == 0x08) {
            /* MSC pump trace (PICOEMU_MSC_TRACE): log arming changes */
            static int msc_tr = -1;
            static uint32_t last_in_bc, last_out_bc;
            if (msc_tr < 0) msc_tr = getenv("PICOEMU_MSC_TRACE") ? 1 : 0;
            if (msc_tr) {
                uint32_t *slot = is_in ? &last_in_bc : &last_out_bc;
                if (bc != *slot) {
                    *slot = bc;
                    uint32_t ecraw = dpram_read32(USB_DPRAM_EP_CTRL +
                        (epnum - 1) * 8 + (is_in ? 0 : 4));
                    uint32_t ec = ecraw & 0xFFC0;
                    fprintf(stderr, "[USB-MSC-PUMP] ep%d %s bc=%08x ecraw=%08x "
                            "AVAIL=%d FULL=%d LEN=%d buf=%03x first8=%02x %02x %02x %02x %02x %02x %02x %02x\n",
                            epnum, is_in ? "IN" : "OUT", bc, ecraw,
                            (bc & USB_BUF_CTRL_AVAILABLE) != 0,
                            (bc & USB_BUF_CTRL_FULL) != 0,
                            (int)(bc & USB_BUF_CTRL_LEN_MASK), ec,
                            ec < USBCTRL_DPRAM_SIZE ? usb_state.dpram[ec] : 0,
                            ec + 1 < USBCTRL_DPRAM_SIZE ? usb_state.dpram[ec+1] : 0,
                            ec + 2 < USBCTRL_DPRAM_SIZE ? usb_state.dpram[ec+2] : 0,
                            ec + 3 < USBCTRL_DPRAM_SIZE ? usb_state.dpram[ec+3] : 0,
                            ec + 4 < USBCTRL_DPRAM_SIZE ? usb_state.dpram[ec+4] : 0,
                            ec + 5 < USBCTRL_DPRAM_SIZE ? usb_state.dpram[ec+5] : 0,
                            ec + 6 < USBCTRL_DPRAM_SIZE ? usb_state.dpram[ec+6] : 0,
                            ec + 7 < USBCTRL_DPRAM_SIZE ? usb_state.dpram[ec+7] : 0);
                    fflush(stderr);
                }
            }
        }
        if (is_in) {
            if (!(bc & USB_BUF_CTRL_AVAILABLE)) continue;
            uint32_t ec_off = USB_DPRAM_EP_CTRL + (epnum - 1) * 8;
            uint32_t buf_addr = dpram_read32(ec_off) & 0xFFC0;
            if (!buf_addr || buf_addr >= USBCTRL_DPRAM_SIZE) continue;
            int cap = usb_state.dpram[buf_addr] ? 64 : 64;
            cap = (int)(bc & USB_BUF_CTRL_LEN_MASK);
            if (cap <= 0) cap = 64;
            if (buf_addr + (uint32_t)cap > USBCTRL_DPRAM_SIZE)
                cap = (int)(USBCTRL_DPRAM_SIZE - buf_addr);
            if (cls == 0x08 && usbhost_msc_devhost_active()) {
                /* Guest-as-device MSC: the DEVICE put this packet in
                 * DPRAM (TinyUSB TX arms AVAIL=1 FULL=1 LEN=packet);
                 * harvest it (data chunk or CSW), then complete like
                 * HW for TX: clear AVAIL|FULL, preserve LEN so the
                 * guest ISR counts this packet. Require FULL: an
                 * AVAIL-only IN arming carries no device data. */
                if (!(bc & USB_BUF_CTRL_FULL)) continue;
                int n = usbhost_msc_devhost_in_pickup(epnum,
                                &usb_state.dpram[buf_addr], cap);
                if (n < 0) continue;
                /* Double-buffered IN: TinyUSB RP2040 DCD arms BUFFER0
                 * and BUFFER1 together (both halves FULL+AVAIL, LEN
                 * in each half) and its ISR sync sums both LENs. The
                 * emulator must harvest both packets (buf1 = buf0+64,
                 * the DCD allocation stride) and complete both halves,
                 * or the guest counts every packet twice and ends the
                 * transfer at half the bytes (observed: CP MSC READ
                 * CSW after 256 of 512 bytes, residue 0). */
                bc &= ~(USB_BUF_CTRL_AVAILABLE | USB_BUF_CTRL_FULL);
                if ((bc >> 16) & USB_BUF_CTRL_FULL) {
                    int len1 = (int)((bc >> 16) & USB_BUF_CTRL_LEN_MASK);
                    uint32_t b1 = buf_addr + 64;
                    if (b1 < USBCTRL_DPRAM_SIZE &&
                        b1 + (uint32_t)len1 <= USBCTRL_DPRAM_SIZE)
                        (void)usbhost_msc_devhost_in_pickup(epnum,
                                        &usb_state.dpram[b1], len1);
                    bc &= ~(((USB_BUF_CTRL_AVAILABLE | USB_BUF_CTRL_FULL)) << 16);
                }
                dpram_write32(bc_off, bc);
                usb_state.buff_status |= (1u << (epnum * 2));
                usb_fire_irq();
                continue;
            }
            if ((bc & USB_BUF_CTRL_FULL) && cls != 0x08) {
                /* Guest-as-device TX: TinyUSB arms an IN endpoint with
                 * AVAIL=1 FULL=1 LEN=packet (bufctrl_prepare16 with
                 * is_rx=false copies the packet into DPRAM). We are the
                 * host: ACK-consume it (HW TX completion clears AVAIL|
                 * FULL, preserves LEN) instead of overwriting it with
                 * backend data or NAK-ing forever — the latter hung
                 * ducky/CircuitPython HID devices at their first
                 * tud_hid_send_report. FULL=1 on an IN buffer can only
                 * be this TX arming (a guest host arms RX AVAIL-only),
                 * so the -usb-keys fill below is unaffected. MSC is
                 * excluded: its devhost mode harvests above, and the
                 * guest-as-host personality must keep the ep_in path. */
                int pkt_len = (int)(bc & USB_BUF_CTRL_LEN_MASK);
                {
                    static int tx_tr = -1;
                    if (tx_tr < 0) tx_tr = getenv("PICOEMU_USB_TRACE") ? 1 : 0;
                    if (tx_tr)
                        fprintf(stderr, "[USB-TX] ep%d cls=%02x len=%d first8=%02x %02x %02x %02x %02x %02x %02x %02x\n",
                                epnum, cls, pkt_len,
                                usb_state.dpram[buf_addr],
                                buf_addr + 1 < USBCTRL_DPRAM_SIZE ? usb_state.dpram[buf_addr + 1] : 0,
                                buf_addr + 2 < USBCTRL_DPRAM_SIZE ? usb_state.dpram[buf_addr + 2] : 0,
                                buf_addr + 3 < USBCTRL_DPRAM_SIZE ? usb_state.dpram[buf_addr + 3] : 0,
                                buf_addr + 4 < USBCTRL_DPRAM_SIZE ? usb_state.dpram[buf_addr + 4] : 0,
                                buf_addr + 5 < USBCTRL_DPRAM_SIZE ? usb_state.dpram[buf_addr + 5] : 0,
                                buf_addr + 6 < USBCTRL_DPRAM_SIZE ? usb_state.dpram[buf_addr + 6] : 0,
                                buf_addr + 7 < USBCTRL_DPRAM_SIZE ? usb_state.dpram[buf_addr + 7] : 0);
                }
                (void)pkt_len;
                bc &= ~(USB_BUF_CTRL_AVAILABLE | USB_BUF_CTRL_FULL);
                if ((bc >> 16) & USB_BUF_CTRL_FULL) {
                    /* Double-buffered sibling packet: complete it too
                     * (same stride logic as the MSC devhost pickup). */
                    bc &= ~(((USB_BUF_CTRL_AVAILABLE | USB_BUF_CTRL_FULL)) << 16);
                }
                dpram_write32(bc_off, bc);
                usb_state.buff_status |= (1u << (epnum * 2));
                usb_fire_irq();
                continue;
            }
            int n = usbhost_ep_in(epnum, cls, &usb_state.dpram[buf_addr], cap);
            if (n > 0) {
                /* RX completion (guest host reads our device data):
                 * HW clears AVAIL, sets FULL, LEN = xferred — TinyUSB
                 * bufctrl_sync16 asserts FULL for is_rx. (TX completions
                 * above clear FULL instead; sync asserts !FULL there.) */
                bc = (bc & ~(USB_BUF_CTRL_AVAILABLE |
                             USB_BUF_CTRL_LEN_MASK)) |
                     USB_BUF_CTRL_FULL |
                     ((uint32_t)n & USB_BUF_CTRL_LEN_MASK);
                dpram_write32(bc_off, bc);
                usb_state.buff_status |= (1u << (epnum * 2));
                usb_fire_irq();
            }
            /* n==0: leave armed (NAK); backend may produce data later */
        } else {
            if (!(bc & USB_BUF_CTRL_AVAILABLE) || (bc & USB_BUF_CTRL_FULL)) continue;
            /* Host NAK: no host-originated data for this endpoint.
             * Completing phantom OUT transfers livelocks device
             * drivers that re-arm in their xfer_cb (CP HID EP4). */
            if (!usbhost_ep_out_pending(epnum, cls)) continue;
            uint32_t ec_off = USB_DPRAM_EP_CTRL + (epnum - 1) * 8 + 4;
            uint32_t buf_addr = dpram_read32(ec_off) & 0xFFC0;
            if (!buf_addr || buf_addr >= USBCTRL_DPRAM_SIZE) continue;
            int len = (int)(bc & USB_BUF_CTRL_LEN_MASK);
            if (len <= 0) len = 64;
            if (buf_addr + (uint32_t)len > USBCTRL_DPRAM_SIZE)
                len = (int)(USBCTRL_DPRAM_SIZE - buf_addr);
            if (cls == 0x08 && usbhost_msc_devhost_active()) {
                /* Guest-as-device MSC: WE are the host -- fill the
                 * armed OUT buffer with the next CBW / WRITE-data
                 * packet from the devhost BOT client. n<0 = NAK
                 * (nothing to send yet; leave armed, no spin). */
                int n = usbhost_msc_devhost_out_fill(epnum,
                                &usb_state.dpram[buf_addr], len);
                if (n < 0) continue;
                bc = (bc & ~(USB_BUF_CTRL_AVAILABLE | USB_BUF_CTRL_LEN_MASK)) |
                     USB_BUF_CTRL_FULL | ((uint32_t)n & USB_BUF_CTRL_LEN_MASK);
                /* Double-buffered OUT sibling (see IN above): if the
                 * guest armed BUFFER1 too (AVAIL=1 FULL=0 in the high
                 * half), fill it with the next packet and complete
                 * both halves so the guest sync copies both. */
                if (((bc >> 16) & USB_BUF_CTRL_AVAILABLE) &&
                    !((bc >> 16) & USB_BUF_CTRL_FULL)) {
                    int len1 = (int)((bc >> 16) & USB_BUF_CTRL_LEN_MASK);
                    uint32_t b1 = buf_addr + 64;
                    int n1 = -1;
                    if (b1 < USBCTRL_DPRAM_SIZE &&
                        b1 + (uint32_t)len1 <= USBCTRL_DPRAM_SIZE)
                        n1 = usbhost_msc_devhost_out_fill(epnum,
                                        &usb_state.dpram[b1], len1);
                    bc &= ~(((USB_BUF_CTRL_AVAILABLE |
                               USB_BUF_CTRL_LEN_MASK)) << 16);
                    bc |= ((uint32_t)USB_BUF_CTRL_FULL << 16) |
                          (((uint32_t)(n1 > 0 ? n1 : 0)) << 16);
                }
                dpram_write32(bc_off, bc);
                usb_state.buff_status |= (1u << (epnum * 2 + 1));
                usb_fire_irq();
                continue;
            }
            int n = usbhost_ep_out(epnum, cls, &usb_state.dpram[buf_addr], len);
            /* MSC guest-as-host: a 0 return means "no CBW / not in a
             * WRITE phase" -- NAK by leaving the buffer armed rather
             * than phantom-completing DPRAM residue (guest-as-device
             * firmware would spin re-arming on each completion). */
            if (cls == 0x08 && n == 0) continue;
            bc = (bc & ~(USB_BUF_CTRL_AVAILABLE | USB_BUF_CTRL_LEN_MASK)) |
                 USB_BUF_CTRL_FULL | ((uint32_t)n & USB_BUF_CTRL_LEN_MASK);
            dpram_write32(bc_off, bc);
            usb_state.buff_status |= (1u << (epnum * 2 + 1));
            usb_fire_irq();
        }
    }
}

/* Guest-as-host virtual boot-keyboard device (TinyUSB tuh guests,
 * driven by -usb-keys): when the guest firmware is the USB host it
 * never pulls up, so the emulator-as-host enumeration above stays in
 * WAIT_PULLUP and its EP0 traffic is unanswered -- tuh enumeration
 * stalled at port reset and scripted keys never reached the guest.
 * This poller answers guest-written EP0 SETUP packets with the
 * usbdev.c virtual-keyboard descriptors and completes the
 * DATA/STATUS stages in the same buffer-completion idiom the pump
 * uses for guest-host transfers. Gated on -usb-keys being supplied
 * and on a strict SETUP whitelist so guest-as-device firmware (which
 * arms EP0 OUT awaiting *our* setup token, buffer contents stale)
 * is not mistaken for a host. */
static int gh_ep0_state; /* 0 idle, 1 data_in, 2 status_in, 3 data_out, 4 status_out */
static uint8_t gh_resp[128];
static int gh_resp_len;
static int gh_connected;

static int gh_setup_plausible(const uint8_t *s) {
    uint8_t bm = s[0], breq = s[1];
    uint16_t wlen = s[6] | (s[7] << 8);
    if ((bm & 0x60) == 0x00) {
        switch (breq) {
            case 5: case 9: case 11: return !(bm & 0x80);
            case 6: return (bm & 0x80) && wlen >= 8;
            case 8: case 10: case 12: return (bm & 0x80);
            case 0: return (bm & 0x80) && wlen >= 2 && wlen <= 2;
            default: return 0;
        }
    }
    if ((bm & 0x60) == 0x20) {
        if (bm & 0x80) return breq == 1 || breq == 2 || breq == 3;
        return breq == 9 || breq == 10 || breq == 11;
    }
    return 0;
}

static void usb_guesthost_ep0_poll(void) {
    if (!usbhost_keys_enabled()) return;
    /* Guest-host attach: TinyUSB hcd enters host mode via
     * MAIN_CTRL.HOST_NDEVICE (its SIE_CTRL_BASE carries no RESET_BUS;
     * hcd_port_reset is a no-op in the rp2040 hcd). On HW the attached
     * device's pullup then raises INTR.HOST_CONN_DIS with
     * SIE_STATUS.SPEED set; the guest ISR attaches and W1C-clears
     * SPEED. Present our keyboard as a full-speed device once. */
    if (!gh_connected && ((usb_state.sie_ctrl & USB_SIE_CTRL_RESET_BUS) ||
                          (usb_state.main_ctrl & USB_MAIN_CTRL_HOST_NDEVICE))) {
        gh_connected = 1;
        gh_ep0_state = 0;
        usb_state.sie_status |= USB_SIE_CONNECTED | USB_SIE_STATUS_SPEED_FULL;
        usb_state.intf |= USB_INTR_HOST_CONN_DIS;
        usb_fire_irq();
    } else if (gh_connected) {
        /* SIE_STATUS.SPEED/CONNECTED are RO status on HW (the guest
         * ISR's W1C of SPEED is a no-op there); keep presenting the
         * attached full-speed device. The ISR's W1C write is handled
         * in the SIE_STATUS write path, which drops HOST_CONN_DIS. */
        usb_state.sie_status |= USB_SIE_CONNECTED | USB_SIE_STATUS_SPEED_FULL;
    }

    uint32_t out_bc = dpram_read32(USB_DPRAM_BUF_CTRL + 4);
    uint32_t in_bc = dpram_read32(USB_DPRAM_BUF_CTRL);
    int out_armed = (out_bc & USB_BUF_CTRL_AVAILABLE) && !(out_bc & USB_BUF_CTRL_FULL);
    int in_armed = (in_bc & USB_BUF_CTRL_AVAILABLE) != 0;

    switch (gh_ep0_state) {
    case 0: { /* idle: guest host starts a SETUP stage.
               * TinyUSB hcd_rp2040 drives it via SIE_CTRL
               * SEND_SETUP|START_TRANS with the packet at DPRAM[0],
               * completing via TRANS_COMPLETE; other hcds arm EP0 OUT. */
        static int gh_prev_combo;
        int combo = (usb_state.sie_ctrl & USB_SIE_CTRL_SEND_SETUP) &&
                    (usb_state.sie_ctrl & USB_SIE_CTRL_START_TRANS);
        if (combo && !gh_prev_combo) {
            uint8_t setup[8];
            memcpy(setup, &usb_state.dpram[USB_DPRAM_SETUP], 8);
            if (gh_setup_plausible(setup)) {
                { static int gh_tr = -1;
                  if (gh_tr < 0) gh_tr = getenv("PICOEMU_USB_TRACE") ? 1 : 0;
                  if (gh_tr) fprintf(stderr, "[USB-GH] setup(sie) bm=%02x req=%02x val=%04x len=%d\n",
                      setup[0], setup[1], setup[2] | (setup[3] << 8),
                      setup[6] | (setup[7] << 8)); }
                int stage = usbhost_guesthost_setup(setup, gh_resp, &gh_resp_len);
                if (gh_resp_len > 64) gh_resp_len = 64;
                usb_state.sie_status |= USB_SIE_TRANS_COMPLETE;
                usb_fire_irq();
                gh_ep0_state = stage == 1 ? 1 : stage == 2 ? 3 : 2;
            }
        }
        gh_prev_combo = combo;
        if (gh_ep0_state == 0 && out_armed) {
            uint8_t setup[8];
            memcpy(setup, &usb_state.dpram[USB_DPRAM_EP0_BUF], 8);
            if (!gh_setup_plausible(setup))
                memcpy(setup, &usb_state.dpram[USB_DPRAM_SETUP], 8);
            if (gh_setup_plausible(setup)) {
                { static int gh_tr = -1;
                  if (gh_tr < 0) gh_tr = getenv("PICOEMU_USB_TRACE") ? 1 : 0;
                  if (gh_tr) fprintf(stderr, "[USB-GH] setup bm=%02x req=%02x val=%04x len=%d\n",
                      setup[0], setup[1], setup[2] | (setup[3] << 8),
                      setup[6] | (setup[7] << 8)); }
                int stage = usbhost_guesthost_setup(setup, gh_resp, &gh_resp_len);
                if (gh_resp_len > 64) gh_resp_len = 64;
                usb_complete_ep0_out(setup, 8); /* consume SETUP stage */
                gh_ep0_state = stage == 1 ? 1 : stage == 2 ? 3 : 2;
            }
        }
        break;
    }
    /* TinyUSB's rp2040 HCD drives EP0 through the single shared EPX
     * endpoint (epx_ctrl/epx_buf_ctrl in DPRAM, data at epx_data[0]=
     * USB_DPRAM_EP0_BUF), for BOTH directions -- there is no separate
     * device-mode EP0 OUT buffer (0x084) on the host path. Completion
     * semantics are direction-opposite (rp2040_usb.c sync_ep_buffer):
     * RX (device->host) completes with FULL set; TX (host->device)
     * completes with FULL clear and LEN = bytes sent. Arming is the
     * same AVAILABLE bit in the EPX buf_ctrl low halfword either way,
     * distinguished by SIE_CTRL RECEIVE_DATA/SEND_DATA + our stage. */
    case 1: /* data IN (RX): guest arms EPX, we stage the response */
        if (in_armed) {
            uint32_t bc = in_bc;
            /* Host EPX data buffer: usb_host_dpram_t epx_data[] starts
             * at DPRAM+0x180 (device-mode EP0 buf_a at 0x100 is a
             * different layout). Staging at 0x100 left the guest
             * copying zeros -- bMaxPacketSize0 read as 0 and every
             * subsequent EP0 transfer armed with LEN=0. */
            memcpy(&usb_state.dpram[0x180], gh_resp, gh_resp_len);
            bc = (bc & ~(USB_BUF_CTRL_AVAILABLE | USB_BUF_CTRL_LEN_MASK)) |
                 USB_BUF_CTRL_FULL | ((uint32_t)gh_resp_len & USB_BUF_CTRL_LEN_MASK);
            dpram_write32(USB_DPRAM_BUF_CTRL, bc);
            usb_state.buff_status |= (1u << 0);
            usb_fire_irq();
            gh_ep0_state = 4;
        }
        break;
    case 2: /* status IN (RX zero-length): complete with FULL set */
        if (in_armed) {
            uint32_t bc = (in_bc & ~(USB_BUF_CTRL_AVAILABLE |
                                     USB_BUF_CTRL_LEN_MASK)) |
                          USB_BUF_CTRL_FULL;
            dpram_write32(USB_DPRAM_BUF_CTRL, bc);
            usb_state.buff_status |= (1u << 0);
            usb_fire_irq();
            gh_ep0_state = 0;
        }
        break;
    case 3: /* data OUT (TX): consume EPX packet, FULL clears on done */
        if (in_bc & USB_BUF_CTRL_AVAILABLE) {
            int len = (int)(in_bc & USB_BUF_CTRL_LEN_MASK);
            uint32_t bc = (in_bc & ~(USB_BUF_CTRL_AVAILABLE |
                                     USB_BUF_CTRL_FULL));
            dpram_write32(USB_DPRAM_BUF_CTRL, bc);
            usb_state.buff_status |= (1u << 0);
            usb_fire_irq();
            gh_ep0_state = 2;
            (void)len;
        }
        break;
    case 4: /* status OUT (TX zero-length): FULL clear, LEN 0 */
        if (in_bc & USB_BUF_CTRL_AVAILABLE) {
            uint32_t bc = (in_bc & ~(USB_BUF_CTRL_AVAILABLE |
                                     USB_BUF_CTRL_FULL |
                                     USB_BUF_CTRL_LEN_MASK));
            dpram_write32(USB_DPRAM_BUF_CTRL, bc);
            usb_state.buff_status |= (1u << 0);
            usb_fire_irq();
            gh_ep0_state = 0;
        }
        break;
    }
}

void usb_step(void) {
    /* Only active when controller is enabled */
    if (!(usb_state.main_ctrl & USB_MAIN_CTRL_EN)) {
        return;
    }

    /* First time enabled: start enumeration */
    if (usb_state.enum_state == USB_ENUM_DISABLED) {
        fprintf(stderr, "[USB] Enumeration starting\n");
        usb_state.enum_state = USB_ENUM_WAIT_PULLUP;
        usb_state.sie_status |= USB_SIE_VBUS_DETECTED;
    }

    /* Advance control transfer */
    usb_ctrl_step();

    /* Advance enumeration */
    usb_enum_step();

    /* Guest-as-host firmware (TinyUSB tuh + -usb-keys): answer its
     * EP0 enumeration of our virtual keyboard and pump its endpoint. */
    if (usb_state.enum_state != USB_ENUM_ACTIVE) {
        usb_guesthost_ep0_poll();
        if (usbhost_guesthost_active())
            usbhost_pump();
    }

    /* Handle CDC data when active */
    if (usb_state.enum_state == USB_ENUM_ACTIVE) {
        usb_handle_cdc();
        usb_cdc_rx_drain();
        usbhost_pump();  /* generic class endpoints (HID/MSC/vendor) */
    }

    /* Level-triggered IRQ: real HW keeps the line asserted while any
     * unmasked source is pending, so firmware that enables INTE/NVIC after
     * the event still takes the interrupt. We used to fire only on edges,
     * which lost the first SETUP when firmware enabled USB interrupts a
     * few hundred instructions later (hello_usb stuck before EP0 traffic). */
    {
        uint32_t intr = usb_compute_intr();
        uint32_t ints = (intr | usb_state.intf) & usb_state.inte;
        if (ints)
            nvic_signal_rp2350_irq(IRQ_USBCTRL_IRQ_ACPI);  /* USBCTRL_IRQ */
    }
}

/* ========================================================================
 * Init / Match / Read / Write
 * ======================================================================== */

void usb_init(void) {
    memset(&usb_state, 0, sizeof(usb_state_t));
    usb_state.ep_abort_done = 0xFFFFFFFF;
    memset(gh_addr_endp, 0, sizeof(gh_addr_endp));
}

int usb_match(uint32_t addr) {
    uint32_t base = addr & ~0x3000;
    if (base >= USBCTRL_DPRAM_BASE && base < USBCTRL_DPRAM_BASE + USBCTRL_DPRAM_SIZE)
        return 1;
    if (base >= USBCTRL_REGS_BASE && base < USBCTRL_REGS_BASE + USBCTRL_REGS_SIZE)
        return 1;
    return 0;
}

uint32_t usb_read32(uint32_t addr) {
    uint32_t base = addr & ~0x3000;

    /* DPRAM reads */
    if (base >= USBCTRL_DPRAM_BASE && base < USBCTRL_DPRAM_BASE + USBCTRL_DPRAM_SIZE) {
        uint32_t off = base - USBCTRL_DPRAM_BASE;
        uint32_t val;
        memcpy(&val, &usb_state.dpram[off], 4);
        if (off < 0x100) { static int dtr = -1; static int dcnt = 0;
          if (dtr < 0) dtr = getenv("PICOEMU_USB_TRACE") ? 1 : 0;
          if (dtr && dcnt < 800) { dcnt++; fprintf(stderr, "[USB-DPRAM-R] off=%03x val=%08x (enum=%d ctrl=%d)\n", off, val, (int)usb_state.enum_state, (int)usb_state.ctrl_state); } }
        return val;
    }

    /* Controller registers */
    uint32_t offset = base - USBCTRL_REGS_BASE;
    switch (offset) {
    case USB_ADDR_ENDP:
        return usb_state.addr_endp;
    default:
        if (offset >= 0x04 && offset <= 0x3C && (offset & 3) == 0)
            return gh_addr_endp[(offset - 4) / 4]; /* ADDR_ENDP1..15 */
        break;
    }
    switch (offset) {
    case USB_MAIN_CTRL:
        return usb_state.main_ctrl;
    case USB_SOF_RD:
        { static int str_ = -1; static int scnt = 0;
          if (str_ < 0) str_ = getenv("PICOEMU_USB_TRACE") ? 1 : 0;
          if (str_ && scnt < 200) { scnt++; fprintf(stderr, "[USB-REGR] SOF_RD <= %08x (enum=%d ctrl=%d)\n", 0u, (int)usb_state.enum_state, (int)usb_state.ctrl_state); } }
        return 0;
    case USB_SIE_CTRL:
        return usb_state.sie_ctrl;
    case USB_SIE_STATUS:
        { static int str2 = -1; static int scnt2 = 0;
          if (str2 < 0) str2 = getenv("PICOEMU_USB_TRACE") ? 1 : 0;
          if (str2 && scnt2 < 400) { scnt2++; fprintf(stderr, "[USB-REGR] SIE_STATUS <= %08x (enum=%d ctrl=%d)\n", usb_state.sie_status, (int)usb_state.enum_state, (int)usb_state.ctrl_state); } }
        return usb_state.sie_status;
    case USB_INT_EP_CTRL:
        return usb_state.int_ep_ctrl;
    case USB_BUFF_STATUS:
        { static int rtr = -1; if (rtr < 0) rtr = getenv("PICOEMU_USB_TRACE") ? 1 : 0;
          static int rcnt = 0;
          if (rtr && rcnt < 400) { rcnt++; fprintf(stderr, "[USB-REGR] BUFF_STATUS <= %08x (enum=%d ctrl=%d)\n", usb_state.buff_status, (int)usb_state.enum_state, (int)usb_state.ctrl_state); } }
        return usb_state.buff_status;
    case USB_BUFF_CPU_SHOULD_HANDLE:
        /* RP2040 Table 406/407: single-buffered EPs always use buffer 0,
         * so the selector is 0 for every pending bit here (EP0 + single-
         * buffered OUT arming in usb_cdc_rx_drain). New TinyUSB reads it
         * to pick the completion half; returning buff_status would make
         * it sync buffer 1's zeros (LEN 16 bits up = FULL+PID+garbage).
         * See https://github.com/raspberrypi/pico-sdk usb_dpram.h. */
        return 0;
    case USB_EP_ABORT:
        return usb_state.ep_abort;
    case USB_EP_ABORT_DONE:
        return usb_state.ep_abort_done;
    case USB_EP_STALL_ARM:
        return usb_state.ep_stall_arm;
    case USB_EP_STATUS_STALL_NAK:
        return usb_state.ep_status_stall_nak;
    case USB_USB_MUXING:
        return usb_state.usb_muxing;
    case USB_USB_PWR:
        return usb_state.usb_pwr;
    case USB_INTR:
        return usb_compute_intr();
    case USB_INTE:
        return usb_state.inte;
    case USB_INTF:
        return usb_state.intf;
    case USB_INTS:
        { static int rtr = -1; if (rtr < 0) rtr = getenv("PICOEMU_USB_TRACE") ? 1 : 0;
          static int rcnt = 0;
          uint32_t v = (usb_compute_intr() | usb_state.intf) & usb_state.inte;
          if (rtr && rcnt < 400) { rcnt++; fprintf(stderr, "[USB-REGR] INTS <= %08x (raw=%08x inte=%08x enum=%d ctrl=%d)\n", v, usb_compute_intr() | usb_state.intf, usb_state.inte, (int)usb_state.enum_state, (int)usb_state.ctrl_state); }
          return v; }
    case USB_NAK_POLL:
        return 0;
    default:
        return 0;
    }
}

void usb_write32(uint32_t addr, uint32_t val) {
    uint32_t base = addr & ~0x3000;
    uint32_t alias = (addr >> 12) & 0x3;

    /* DPRAM writes (no alias for DPRAM) (H19: guard unaligned overflow) */
    if (base >= USBCTRL_DPRAM_BASE && base < USBCTRL_DPRAM_BASE + USBCTRL_DPRAM_SIZE) {
        usb_state.dpram_touched = 1;
        uint32_t off = base - USBCTRL_DPRAM_BASE;
        if (off + 4 > USBCTRL_DPRAM_SIZE) return;
        if (alias == 0) {
            memcpy(&usb_state.dpram[off], &val, 4);
        } else {
            uint32_t cur;
            memcpy(&cur, &usb_state.dpram[off], 4);
            switch (alias) {
                case 1: cur ^= val; break;
                case 2: cur |= val; break;
                case 3: cur &= ~val; break;
            }
            memcpy(&usb_state.dpram[off], &cur, 4);
        }
        /* Trace EP0 buf_ctrl arming (PICOEMU_USB_TRACE=1) */
        if (off == USB_DPRAM_BUF_CTRL || off == USB_DPRAM_BUF_CTRL + 4) {
            static int ep0_tr = -1;
            if (ep0_tr < 0) ep0_tr = getenv("PICOEMU_USB_TRACE") ? 1 : 0;
            if (ep0_tr) {
                uint32_t bc;
                memcpy(&bc, &usb_state.dpram[off], 4);
                fprintf(stderr, "[USB-EP0] %s <= %08x (enum=%d ctrl=%d)\n",
                        off == USB_DPRAM_BUF_CTRL ? "IN " : "OUT",
                        bc, (int)usb_state.enum_state, (int)usb_state.ctrl_state);
            }
        }
        return;
    }

    /* Controller registers */
    uint32_t offset = base - USBCTRL_REGS_BASE;

    /* Trace key register writes (PICOEMU_USB_TRACE=1) */
    if (offset == USB_MAIN_CTRL || offset == USB_SIE_CTRL || offset == USB_INTE) {
        static int reg_tr = -1;
        if (reg_tr < 0) reg_tr = getenv("PICOEMU_USB_TRACE") ? 1 : 0;
        if (reg_tr)
            fprintf(stderr, "[USB-REG] +%02x <= %08x (enum=%d ctrl=%d)\n",
                    offset, val, (int)usb_state.enum_state, (int)usb_state.ctrl_state);
    }

    #define ALIAS_APPLY(reg) do { \
        switch (alias) { \
            case 0: (reg) = val; break; \
            case 1: (reg) ^= val; break; \
            case 2: (reg) |= val; break; \
            case 3: (reg) &= ~val; break; \
        } \
    } while(0)

    if (offset >= 0x04 && offset <= 0x3C && (offset & 3) == 0) {
        ALIAS_APPLY(gh_addr_endp[(offset - 4) / 4]); /* ADDR_ENDP1..15 */
        return;
    }
    switch (offset) {
    case USB_ADDR_ENDP:
        ALIAS_APPLY(usb_state.addr_endp);
        break;
    case USB_MAIN_CTRL:
        ALIAS_APPLY(usb_state.main_ctrl);
        break;
    case USB_SIE_CTRL:
        usb_state.sie_ctrl_written = 1;
        ALIAS_APPLY(usb_state.sie_ctrl);
        break;
    case USB_SIE_STATUS:
        /* L26 W1C: all aliases clear (XOR/OR must not set bits) */
        usb_state.sie_status &= ~val;
        /* Guest-host attach ack: the hcd ISR W1C-clears SPEED after
         * HOST_CONN_DIS; drop that INTF bit (SPEED itself is RO and
         * re-asserted by the guesthost poll). */
        if (gh_connected && (val & (3u << 8)))
            usb_state.intf &= ~USB_INTR_HOST_CONN_DIS;
        break;
    case USB_INT_EP_CTRL:
        ALIAS_APPLY(usb_state.int_ep_ctrl);
        break;
    case USB_BUFF_STATUS:
        /* L26 W1C: all aliases clear */
        usb_state.buff_status &= ~val;
        break;
    case USB_EP_ABORT:
        ALIAS_APPLY(usb_state.ep_abort);
        break;
    case USB_EP_ABORT_DONE:
        /* L26 W1C: all aliases clear */
        usb_state.ep_abort_done &= ~val;
        break;
    case USB_EP_STALL_ARM:
        ALIAS_APPLY(usb_state.ep_stall_arm);
        break;
    case USB_EP_STATUS_STALL_NAK:
        /* L26 W1C: all aliases clear */
        usb_state.ep_status_stall_nak &= ~val;
        break;
    case USB_USB_MUXING:
        ALIAS_APPLY(usb_state.usb_muxing);
        break;
    case USB_USB_PWR:
        ALIAS_APPLY(usb_state.usb_pwr);
        /* RP2350/Zephyr (pcfg==NULL boards): forcing VBUS via the
         * override presents VBUS_DETECTED in SIE_STATUS immediately,
         * before MAIN_CTRL enable — the guest samples it during init
         * to decide the DP pullup. RP2350 mode only. */
        if (membus_rp2350_mode &&
            (usb_state.usb_pwr & USB_PWR_VBUS_DETECT_OVERRIDE_EN) &&
            (usb_state.usb_pwr & USB_PWR_VBUS_DETECT))
            usb_state.sie_status |= USB_SIE_VBUS_DETECTED;
        break;
    case USB_INTE:
        ALIAS_APPLY(usb_state.inte);
        break;
    case USB_INTF:
        ALIAS_APPLY(usb_state.intf);
        break;
    default:
        break;
    }

    #undef ALIAS_APPLY
}
