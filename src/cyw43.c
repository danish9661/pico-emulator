#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <time.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <arpa/inet.h>
#include <math.h>
#include "cyw43.h"
#include "tapif.h"
#include "emulator.h"
#include "gpio.h"
#include "vnet.h"

/* -nodhcp: bridge DHCP to vnet/TAP instead of the fake server. */
int cyw43_no_fake_dhcp = 0;

/* -mac preset (survives cyw43_reset, which restores defaults). */
static uint8_t preset_mac[6];
static int has_preset_mac = 0;
static void cyw43_ap_set_up(int up);
static void cyw43_del_scan_result(const char *ssid);void cyw43_set_mac(const uint8_t mac[6]) {
    memcpy(preset_mac, mac, 6);
    has_preset_mac = 1;
    memcpy(cyw43.mac_addr, mac, 6);
}

/* Env-gated trace (PICOEMU_CYW43_TRACE=1): CYW43-only logging at full speed,
 * without the crushing overhead of -debug (CPU step tracing). */
static int cyw43_trace_en(void) {
    static int en = -1;
    if (en < 0) en = getenv("PICOEMU_CYW43_TRACE") ? 1 : 0;
    return en;
}
#define CYW43_DBG (cpu.debug_enabled || cyw43_trace_en())

/* CYW43439 chip ID */
#define CYW43439_CHIP_ID 0x00A9A6A7

/* WiFi GPIO pin assignments (Pico W, from pico_w.h):
 * DATA_OUT=24, DATA_IN=24, HOST_WAKE=24 (shared data/wake line),
 * CLOCK=29 (sideset base the PIO autodetect keys on), CS=25. */
#define WL_CS         25
#define WL_CLK        29
#define WL_DIO        24
/* WL_HOST_WAKE = GPIO 24 (shared with DATA in both phases).
 * Active HIGH: CYW43 asserts this to tell RP2040 that data is available.
 * cyw43_ll.c checks gpio_get(24) != 0 before polling the interrupt register. */
#define WL_HOST_WAKE  24

/* Core wrapper full addresses (BASE + WRAPPER_REGISTER_OFFSET + register_offset) */
/* WLAN ARM CM3: 0x18003000 + 0x100000 = 0x18103000 */
#define CYW43_WLAN_RESETCTRL  0x18103800u  /* WLAN ARM + WRAPPER + AI_RESETCTRL (0x800) */
#define CYW43_WLAN_IOCTRL     0x18103408u  /* WLAN ARM + WRAPPER + AI_IOCTRL (0x408) */
/* SOCRAM: 0x18004000 + 0x100000 = 0x18104000 */
#define CYW43_SOCRAM_RESETCTRL 0x18104800u
#define CYW43_SOCRAM_IOCTRL    0x18104408u
#define CYW43_AIRC_RESET       0x01u

/* SPI_STATUS_REGISTER (0x0008) bits */
#define SPI_STATUS_F2_RX_READY      0x00000020u
#define SPI_STATUS_F2_PKT_AVAILABLE 0x00000100u
#define SPI_STATUS_F2_PKT_LEN_SHIFT 9

cyw43_state_t cyw43;

/* Default MAC address (locally administered) */
static const uint8_t default_mac[6] = {0xDE, 0xAD, 0xBE, 0xEF, 0xCA, 0xFE};

/* ========================================================================
 * RX Queue Management
 * ======================================================================== */

static int rx_queue_count(void) {
    return (cyw43.rx_head - cyw43.rx_tail + CYW43_RX_QUEUE_SIZE) % CYW43_RX_QUEUE_SIZE;
}

/* Drive WL_HOST_WAKE (GPIO 24) HIGH when data is queued, LOW when empty.
 * cyw43_ll.c's sdpcm_poll_device checks gpio_get(WL_HOST_WAKE) == 1 before
 * reading the SPI interrupt register, so we must assert this whenever there
 * is a frame waiting in rx_queue. BT shares the same wake line but with
 * EDGE semantics (see bt_wake_pending): the line asserts when a B2H packet
 * is queued and deasserts when the guest acks the BT interrupt — it is NOT
 * held high while B2H bytes sit unconsumed. Holding it level-high wedges
 * the guest in a GPIO-IRQ/PendSV ping-pong (re-arm fires instantly, thread
 * mode never resumes, the scheduler task that consumes B2H never runs),
 * so the Reset CC sits queued (in=12 out=0) with 0x1001+ never issued.
 * B2H_OUT lives in bt_ram[0x200C..0x200F] (written by the guest when it
 * consumes); bt_b2h_in is our producer cursor. */
static int cyw43_bt_pending(void) {
    uint32_t out = (uint32_t)cyw43.bt_ram[0x200C] |
                   ((uint32_t)cyw43.bt_ram[0x200D] << 8) |
                   ((uint32_t)cyw43.bt_ram[0x200E] << 16) |
                   ((uint32_t)cyw43.bt_ram[0x200F] << 24);
    return ((cyw43.bt_b2h_in - out) & 0xFFF) != 0;
}

static void cyw43_update_irq(void) {
    /* GPIO 24 is WL_DIO (SPI data, output during TX) shared with WL_HOST_WAKE
     * (input when idle). The PIO program does "set pindirs, 0" after RX to
     * switch it back to input, but since we intercept the FIFO without running
     * instructions, we must do this ourselves so gpio_get(24) returns our IRQ
     * state rather than the stale PIO output direction.
     * LEVEL delivery (not edge-pulse): the guest enables a LEVEL_HIGH
     * interrupt (cyw43_driver.c: gpio_set_irq_enabled(WL_HOST_WAKE,
     * GPIO_IRQ_LEVEL_HIGH)) and its handler disables the line until
     * CYW43_POST_POLL_HOOK re-enables it after cyw43_poll drains the
     * queue. A level held HIGH while frames wait is exactly what the
     * handler expects ("it will go off forever until it's serviced").
     * An immediate 1->0 pulse instead leaves gpio_get(24)==0 by the time
     * the guest polls, so with had_successful_packet==0 the driver
     * returns -1 without reading, and the queued IOCTL response (e.g.
     * the first firmware-download reply) is never consumed — the guest
     * then STALLs forever waiting for bus credit (RV32 wifi_join).
     * The old level-storm fear (gpio_irq never returning) applied to a
     * different (MicroPython GPIO-IRQ) path, not this LEVEL_HIGH one. */
    gpio_set_direction(WL_HOST_WAKE, 0);  /* 0 = input */
    gpio_mark_driven(WL_HOST_WAKE);  /* guest OE must not clobber the line */
    int pend = (rx_queue_count() > 0 || cyw43.bt_wake_pending) ? 1 : 0;
    if (CYW43_DBG)
        fprintf(stderr, "[CYW43] update_irq: GPIO24=%d (q=%d btwake=%d btpend=%d)\n",
                pend, rx_queue_count(), cyw43.bt_wake_pending,
                cyw43_bt_pending());
    gpio_set_input_pin(WL_HOST_WAKE, pend);
}

static int rx_queue_push(const uint8_t *data, int len) {
    if (rx_queue_count() >= CYW43_RX_QUEUE_SIZE - 1) return -1;
    if (len > CYW43_MAX_FRAME_SIZE) return -1;

    cyw43_rx_frame_t *f = &cyw43.rx_queue[cyw43.rx_head];
    memcpy(f->data, data, len);
    f->len = len;
    cyw43.rx_head = (cyw43.rx_head + 1) % CYW43_RX_QUEUE_SIZE;
    cyw43_update_irq();
    return 0;
}

static cyw43_rx_frame_t *rx_queue_peek(void) {
    if (rx_queue_count() == 0) return NULL;
    return &cyw43.rx_queue[cyw43.rx_tail];
}

static void rx_queue_pop(void) {
    if (rx_queue_count() > 0) {
        cyw43.rx_tail = (cyw43.rx_tail + 1) % CYW43_RX_QUEUE_SIZE;
        cyw43_update_irq();
    }
}

/* ========================================================================
 * SDPCM Frame Construction Helpers
 * ======================================================================== */

static void sdpcm_fill_header(uint8_t *buf, int total_size, uint8_t channel, uint8_t hdr_len) {
    sdpcm_header_t *h = (sdpcm_header_t *)buf;
    memset(h, 0, sizeof(*h));
    h->size = (uint16_t)total_size;
    h->size_com = ~h->size;
    h->sequence = cyw43.tx_seq++;
    h->channel_and_flags = channel;
    h->header_length = hdr_len;
    h->bus_data_credit = (uint8_t)(cyw43.last_fw_seq + 20);
}

/* Build an IOCTL response and queue it */
static void cyw43_queue_ioctl_response(uint32_t cmd, uint16_t ioctl_id,
                                        const uint8_t *payload, int payload_len,
                                        uint32_t status) {
    uint8_t frame[CYW43_MAX_FRAME_SIZE];
    int offset = 0;

    /* SDPCM header (12 bytes) - control channel, no pad */
    int total = 12 + 16 + payload_len;
    sdpcm_fill_header(frame, total, SDPCM_CONTROL_CHANNEL, 12);
    offset = 12;

    /* CDC header (16 bytes) */
    cdc_header_t *cdc = (cdc_header_t *)(frame + offset);
    cdc->cmd = cmd;
    cdc->len = (uint32_t)payload_len;
    cdc->flags = ((uint32_t)ioctl_id << CDC_ID_SHIFT) | CDC_REPLY;
    cdc->status = status;
    offset += 16;

    /* Payload */
    if (payload && payload_len > 0) {
        memcpy(frame + offset, payload, payload_len);
        offset += payload_len;
    }

    rx_queue_push(frame, offset);
}

/* Build an async event and queue it.
 *
 * Frame layout (offsets relative to BDC payload start = "payload"):
 *   payload[0..13]  : Ethernet header (14 bytes)
 *   payload[14..23] : bcmilcp header: subtype(2)+length(2)+pad(1)+OUI(3)+usr_subtype(2)
 *   payload[24..]   : event body = wl_event_msg_t / cyw43_async_event_t layout:
 *                     _0/version(2), flags(2), event_type(4), status(4), reason(4),
 *                     auth_type(4), datalen(4), addr(6), ifname(16), ifidx(1), bsscfgidx(1)
 *
 * SDK passes buf=payload+24 to cyw43_ll_parse_async_event, which does a memmove
 * (alignment fix) copying buf -> buf-2 (payload+22), then casts to cyw43_async_event_t:
 *   ev._0        = payload[22..23] = was at payload[24..25] = version (0x0002)
 *   ev.flags     = payload[24..25] = was at payload[26..27] (BE uint16)
 *   ev.event_type = payload[26..29] = was at payload[28..31] (BE uint32)
 *   ev.status    = payload[30..33] = was at payload[32..35] (BE uint32)
 *
 * NOTE: that comment describes an older layout. The driver actually does
 * buf=payload+24, ev=buf-2 (realignment only, content stays), so ev content
 * starts at payload+24 with NO extra pad. Do not add pad bytes here.
 */
static void cyw43_queue_event_if(uint32_t event_type, uint32_t status,
                                   uint32_t reason, uint16_t flags,
                                   uint8_t ifidx);
static void cyw43_queue_event(uint32_t event_type, uint32_t status,
                               uint32_t reason, uint16_t flags) {
    cyw43_queue_event_if(event_type, status, reason, flags, 0);
}
/* BT HCI ring (defined below; used early by the vnet ADV hook). */
static void cyw43_bt_queue_hci(uint8_t pkt_type, const uint8_t *payload,
                               int paylen);
/* HCI forward drain (defined below with the bridge pump). */
static int bt_hci_drain(void);
/* Internal GATT link layer (defined below with the HCI responder).
 * NOTE: the multi-link table lives below too; the room-RX path only
 * needs link_up/down/is_up at this point (declared non-static). */
static void bt_gatt_db_reset(void);
static void bt_gatt_handle_room_att(const uint8_t *att, int att_len,
                                    const uint8_t *src_mac);
void bt_gatt_link_up(const uint8_t *peer);
void bt_gatt_link_up_ex(const uint8_t *peer, int peer_addr_type,
                        int peer_addr_type_set);
void bt_gatt_link_down(void);
int bt_gatt_link_is_up(void);

/* Interface-aware event (ifidx: 0=STA, 1=AP). ev.interface selects the
 * driver's STA join-state vs AP link-up path. */
static void cyw43_queue_event_if(uint32_t event_type, uint32_t status,
                                  uint32_t reason, uint16_t flags,
                                  uint8_t ifidx) {
    uint8_t frame[256];
    int offset = 0;

    /* Reserve space for SDPCM (12) + pad (2) + BDC (4) = 18 bytes */
    offset = 18;

    /* Ethernet header (14 bytes) — payload[0..13] */
    memset(frame + offset, 0xFF, 6);                    /* dst: broadcast */
    memcpy(frame + offset + 6, cyw43.mac_addr, 6);      /* src: device MAC */
    frame[offset + 12] = 0x88;                           /* ethertype: 0x886C */
    frame[offset + 13] = 0x6C;
    offset += 14;

    /* bcmilcp header — payload[14..23] */
    frame[offset++] = 0x00; frame[offset++] = 0x01;     /* subtype = 1 (BE) */
    int len_offset = offset;
    frame[offset++] = 0x00; frame[offset++] = 0x00;     /* length placeholder */
    frame[offset++] = 0x00;                              /* pad byte — payload[18] */
    frame[offset++] = 0x00; frame[offset++] = 0x10; frame[offset++] = 0x18; /* OUI — payload[19-21] */
    frame[offset++] = 0x80; frame[offset++] = 0x02;     /* usr_subtype — payload[22-23] */

    /* Event body — payload[24..] */

    /* ev._0 = version = 0x0002 (BE uint16; SDK ignores this field) */
    frame[offset++] = 0x00;
    frame[offset++] = 0x02;

    /* ev.flags (BE uint16): bit 0 = link-up for EV_LINK — payload[26..27] */
    frame[offset++] = (flags >> 8) & 0xFF;
    frame[offset++] = flags & 0xFF;

    /* ev.event_type (BE u32) — payload[28..31] */
    frame[offset++] = (event_type >> 24) & 0xFF;
    frame[offset++] = (event_type >> 16) & 0xFF;
    frame[offset++] = (event_type >>  8) & 0xFF;
    frame[offset++] = (event_type >>  0) & 0xFF;

    /* ev.status (BE u32) — payload[32..35] */
    frame[offset++] = (status >> 24) & 0xFF;
    frame[offset++] = (status >> 16) & 0xFF;
    frame[offset++] = (status >>  8) & 0xFF;
    frame[offset++] = (status >>  0) & 0xFF;

    /* ev.reason (BE u32) — payload[36..39] */
    frame[offset++] = (reason >> 24) & 0xFF;
    frame[offset++] = (reason >> 16) & 0xFF;
    frame[offset++] = (reason >>  8) & 0xFF;
    frame[offset++] = (reason >>  0) & 0xFF;

    /* ev._1[0..3]: auth_type (BE u32) = 0 — payload[40..43] */
    frame[offset++] = 0; frame[offset++] = 0;
    frame[offset++] = 0; frame[offset++] = 0;

    /* ev._1[4..7]: datalen (BE u32) = 0 */
    frame[offset++] = 0; frame[offset++] = 0;
    frame[offset++] = 0; frame[offset++] = 0;

    /* ev._1[8..13]: addr (6 bytes) = device MAC */
    memcpy(frame + offset, cyw43.mac_addr, 6);
    offset += 6;

    /* ev._1[14..29]: ifname (16 bytes) = "wl0" */
    memset(frame + offset, 0, 16);
    frame[offset] = 'w'; frame[offset+1] = 'l'; frame[offset+2] = '0';
    offset += 16;

    /* ifidx + bsscfgidx (= ev.interface selects STA/AP path) */
    frame[offset++] = ifidx;  /* ifidx */
    frame[offset++] = ifidx;  /* bsscfgidx */

    /* Fill bcmilcp length field: total bytes following the length field */
    uint16_t ev_len = (uint16_t)(offset - len_offset - 2);
    frame[len_offset]     = (ev_len >> 8) & 0xFF;
    frame[len_offset + 1] = ev_len & 0xFF;

    /* Fill SDPCM + pad + BDC at the beginning */
    sdpcm_fill_header(frame, offset, SDPCM_EVENT_CHANNEL, 14);
    frame[12] = 0; frame[13] = 0;  /* 2-byte pad */

    bdc_header_t *bdc = (bdc_header_t *)(frame + 14);
    bdc->flags = 0x20;
    bdc->priority = 0;
    bdc->flags2 = 0;
    bdc->data_offset = 0;

    rx_queue_push(frame, offset);
}

/* Minimal RSN IE (WPA2-PSK, CCMP) for secured scan results */
static const uint8_t escan_rsn_ie[22] = {
    0x30, 0x14, 0x01, 0x00, 0x00, 0x0F, 0xAC, 0x04, 0x01, 0x00,
    0x00, 0x0F, 0xAC, 0x04, 0x01, 0x00, 0x00, 0x0F, 0xAC, 0x02,
    0x00, 0x00
};
/* WPA3-SAE variant: same RSN IE with AKM suite type 8 (SAE) instead of
 * 2 (PSK) at byte 19. */
static const uint8_t escan_rsn_sae_ie[22] = {
    0x30, 0x14, 0x01, 0x00, 0x00, 0x0F, 0xAC, 0x04, 0x01, 0x00,
    0x00, 0x0F, 0xAC, 0x04, 0x01, 0x00, 0x00, 0x0F, 0xAC, 0x08,
    0x00, 0x00
};

/* Queue one escan PARTIAL result event + parsing matches the driver's
 * bss overlay (ev->u.scan_result aliases the blob: bssid@[20],
 * ssid_len@[30], ssid@[31], chanspec@[83], rssi@[88]; all LE). */
static void cyw43_queue_escan_result(const cyw43_scan_result_t *r) {
    uint8_t frame[512];
    int off = 0;
    /* Reserve SDPCM(12) + pad(2) + BDC(4) = 18 */
    off = 18;
    /* ETH header (broadcast) */
    memset(frame + off, 0xFF, 6);
    memcpy(frame + off + 6, cyw43.mac_addr, 6);
    frame[off + 12] = 0x88; frame[off + 13] = 0x6C;
    off += 14;
    /* bcmilcp header (mirrors cyw43_queue_event) */
    frame[off++] = 0x00; frame[off++] = 0x01;
    int len_offset = off;
    frame[off++] = 0x00; frame[off++] = 0x00;
    frame[off++] = 0x00;
    frame[off++] = 0x00; frame[off++] = 0x10; frame[off++] = 0x18;
    frame[off++] = 0x80; frame[off++] = 0x02;
    /* ev body starts here (payload+24 == driver ev; see queue_event) */
    frame[off++] = 0x00; frame[off++] = 0x02;
    frame[off++] = 0x00; frame[off++] = 0x00;
    frame[off++] = 0x00; frame[off++] = 0x00; frame[off++] = 0x00; frame[off++] = 69;
    frame[off++] = 0x00; frame[off++] = 0x00; frame[off++] = 0x00; frame[off++] = 8;
    frame[off++] = 0x00; frame[off++] = 0x00; frame[off++] = 0x00; frame[off++] = 0x00;
    memset(frame + off, 0, 4 + 4 + 6 + 16);
    off += 4 + 4 + 6 + 16;
    frame[off++] = 0; frame[off++] = 0;
    /* BSS blob (LE, overlays ev->u.scan_result) */
    /* BSS blob with TRUE compiler offsets (no packing! the driver reads
     * via struct: rateset_count@52, chanspec@72, rssi@78, ie_offset@116,
     * ie_length@120, total 128 bytes). */
    int secured = (r->auth_mode != 0);
    const uint8_t *rsn_ie = (r->auth_mode == 4) ? escan_rsn_sae_ie : escan_rsn_ie;
    int ie_len = secured ? (int)sizeof(escan_rsn_ie) : 0;
    frame[off++] = (140 + ie_len) & 0xFF; frame[off++] = 0; frame[off++] = 0; frame[off++] = 0;  /* buflen */
    frame[off++] = 107; frame[off++] = 0; frame[off++] = 0; frame[off++] = 0;         /* version */
    frame[off++] = 0; frame[off++] = 0;                                              /* sync_id */
    frame[off++] = 1; frame[off++] = 0;                                              /* bss_count */
    frame[off++] = 107; frame[off++] = 0; frame[off++] = 0; frame[off++] = 0;         /* bss.version */
    frame[off++] = (128 + ie_len) & 0xFF; frame[off++] = 0; frame[off++] = 0; frame[off++] = 0; /* length */
    memcpy(frame + off, r->bssid, 6); off += 6;
    frame[off++] = 100; frame[off++] = 0;                                            /* beacon_period */
    frame[off++] = secured ? 0x31 : 0x21; frame[off++] = 0x04;                        /* capability */
    size_t slen = strlen(r->ssid);
    if (slen > CYW43_MAX_SSID_LEN) slen = CYW43_MAX_SSID_LEN;
    frame[off++] = (uint8_t)slen;
    memset(frame + off, 0, 32);
    memcpy(frame + off, r->ssid, slen);
    off += 32;                               /* off == bss+51 */
    frame[off++] = 0;                        /* pad -> rateset_count@52 */
    frame[off++] = 8; frame[off++] = 0; frame[off++] = 0; frame[off++] = 0;
    memset(frame + off, 0, 16);
    frame[off] = 0x82; frame[off + 1] = 0x84; frame[off + 2] = 0x8B; frame[off + 3] = 0x96;
    off += 16;                               /* off == bss+72 */
    frame[off++] = r->channel; frame[off++] = 0;   /* chanspec@72 */
    frame[off++] = 0; frame[off++] = 0;            /* atim@74 */
    frame[off++] = 1;                              /* dtim@76 */
    frame[off++] = 0;                              /* pad -> rssi@78 */
    frame[off++] = (uint8_t)(r->rssi & 0xFF); frame[off++] = (uint8_t)((r->rssi >> 8) & 0xFF);
    frame[off++] = 0xB0;                           /* phy_noise@80 */
    frame[off++] = 0;                              /* n_cap@81 */
    frame[off++] = 0; frame[off++] = 0;            /* pad -> nbss_cap@84 */
    frame[off++] = 0; frame[off++] = 0; frame[off++] = 0; frame[off++] = 0;
    frame[off++] = r->channel;                     /* ctl_ch@88 */
    frame[off++] = 0; frame[off++] = 0; frame[off++] = 0; /* pad -> reserved32@92 */
    frame[off++] = 0; frame[off++] = 0; frame[off++] = 0; frame[off++] = 0;
    frame[off++] = 0;                              /* flags@96 */
    frame[off++] = 0; frame[off++] = 0; frame[off++] = 0; /* reserved@97 */
    memset(frame + off, 0, 16);                    /* basic_mcs@100 */
    off += 16;                               /* off == bss+116 */
    frame[off++] = 128; frame[off++] = 0;          /* ie_offset@116 */
    frame[off++] = 0; frame[off++] = 0;            /* pad -> ie_length@120 */
    frame[off++] = ie_len & 0xFF; frame[off++] = 0; frame[off++] = 0; frame[off++] = 0;
    frame[off++] = 0; frame[off++] = 0;            /* SNR@124 */
    frame[off++] = 0; frame[off++] = 0;            /* pad -> bss end@128 */
    if (ie_len) {
        memcpy(frame + off, rsn_ie, sizeof(rsn_ie));
        off += sizeof(escan_rsn_ie);
    }
    uint16_t ev_len = (uint16_t)(off - len_offset - 2);
    frame[len_offset] = (ev_len >> 8) & 0xFF;
    frame[len_offset + 1] = ev_len & 0xFF;
    sdpcm_fill_header(frame, off, SDPCM_EVENT_CHANNEL, 14);
    frame[12] = 0; frame[13] = 0;
    bdc_header_t *bdc = (bdc_header_t *)(frame + 14);
    bdc->flags = 0x20;
    bdc->priority = 0;
    bdc->flags2 = 0;
    bdc->data_offset = 0;
    rx_queue_push(frame, off);
    if (CYW43_DBG)
        fprintf(stderr, "[CYW43] escan result: '%s' ch=%d rssi=%d\n", r->ssid, r->channel, r->rssi);
}

/* Answer an escan request with the fake AP list + completion. */
static void cyw43_send_scan_results_filtered(const char *ssid_filter,
                                             const uint8_t *channels, int nch) {
    for (int i = 0; i < cyw43.scan_count; i++) {
        const cyw43_scan_result_t *r = &cyw43.scan_results[i];
        if (ssid_filter && ssid_filter[0] &&
            strcmp(r->ssid, ssid_filter) != 0) continue;
        if (channels && nch > 0) {
            int ok = 0;
            for (int c = 0; c < nch; c++)
                if (channels[c] == r->channel) ok = 1;
            if (!ok) continue;
        }
        cyw43_queue_escan_result(r);
    }
    cyw43_queue_event(CYW43_EV_ESCAN_RESULT, CYW43_STATUS_SUCCESS, 0, 0);
}

/* Queue connection events (simulates successful WiFi join) */
static void cyw43_queue_connect_events(void) {
    cyw43_queue_event(CYW43_EV_AUTH, CYW43_STATUS_SUCCESS, 0, 0);
    cyw43_queue_event(CYW43_EV_LINK, CYW43_STATUS_SUCCESS, 0, 1);  /* flags=1: link-up */
    cyw43_queue_event(CYW43_EV_SET_SSID, CYW43_STATUS_SUCCESS, 0, 0);
    /* PSK_SUP/KEYED only for secured networks: sending it on an open
     * join wedges the driver's state machine (it never reaches the
     * connected combination the join-wait loop wants). */
    if (cyw43.last_wpa_auth != 0)
        cyw43_queue_event(CYW43_EV_PSK_SUP, CYW43_SUP_KEYED, 0, 0);
    cyw43.wifi_state = CYW43_WIFI_CONNECTED;

    if (CYW43_DBG)
        fprintf(stderr, "[CYW43] Queued connection events for SSID '%s'\n",
                cyw43.connected_ssid);
}

/* Wrong-passphrase join: the real chip reports an AUTH failure, a
 * DEAUTH (reason 2 = previous auth invalid, what the driver maps to
 * "probably wrong password"), then a SET_SSID failure. The driver's
 * cyw43_cb_process_async_event turns that into WIFI_JOIN_STATE_BADAUTH
 * and the link never comes up. */
static void cyw43_queue_connect_fail_events(void) {
    cyw43_queue_event(CYW43_EV_AUTH, 1, 0, 0);
    cyw43_queue_event(CYW43_EV_DEAUTH, 0, 2, 0);
    cyw43_queue_event(CYW43_EV_SET_SSID, 1, 0, 0);
    cyw43.wifi_state = CYW43_WIFI_OFF;
    if (CYW43_DBG)
        fprintf(stderr, "[CYW43] Join to '%s' rejected (bad passphrase)\n",
                cyw43.connected_ssid);
}

/* Wrap an Ethernet frame in SDPCM + BDC and queue for firmware, tagged
 * for interface itf (0=STA, 1=AP selects the driver's netif). */
static void cyw43_queue_rx_data_itf(const uint8_t *eth_frame, int eth_len,
                                     uint8_t itf) {
    uint8_t frame[CYW43_MAX_FRAME_SIZE];
    int total = 18 + eth_len;  /* SDPCM(12) + pad(2) + BDC(4) + ethernet */

    if (total > CYW43_MAX_FRAME_SIZE) return;

    sdpcm_fill_header(frame, total, SDPCM_DATA_CHANNEL, 14);

    /* 2-byte pad */
    frame[12] = 0; frame[13] = 0;

    /* BDC header */
    bdc_header_t *bdc = (bdc_header_t *)(frame + 14);
    bdc->flags = 0x20;
    bdc->priority = 0;
    bdc->flags2 = itf;
    bdc->data_offset = 0;

    /* Ethernet frame */
    memcpy(frame + 18, eth_frame, eth_len);

    rx_queue_push(frame, total);
}

/* Wrap an Ethernet frame from TAP in SDPCM + BDC and queue for firmware */
static void cyw43_queue_rx_data(const uint8_t *eth_frame, int eth_len) {
    cyw43_queue_rx_data_itf(eth_frame, eth_len, 0);
}

/* vnet/TAP RX for a possibly-AP device: STA copy always, plus an AP copy
 * while the soft-AP is up (each netif filters by IP/MAC; harmless dup). */
static void cyw43_queue_rx_vnet(const uint8_t *eth_frame, int eth_len) {
    cyw43_queue_rx_data_itf(eth_frame, eth_len, 0);
    if (cyw43.ap_up)
        cyw43_queue_rx_data_itf(eth_frame, eth_len, 1);
}

/* vnet port receive: wrap a vnet Ethernet frame and queue for firmware.
 * BT link state + helpers are defined with the HCI responder below. */
/* BLE GATT room protocol (ethertype 0x88B6) — see the ATT engine below
 * for the full layout. These fwd declarations let the room-RX path call
 * into the link table before its storage (which lives with the engine). */
#define BT_GATT_MAX_LINKS 8
#define BT_GATT_BASE_HANDLE 0x0042
/* Responder capacity (was 4 links / 16 attrs / 32-byte values / MTU 64).
 * Sized for real MicroPython btstack GATT servers (services with many
 * characteristics + CCCDs) rather than only the tiny demo DB. */
#define BT_GATT_MAX_ATTRS  64
#define BT_GATT_MAX_VALUE  128
#define BT_GATT_MTU        247
struct bt_gatt_link_state {
    int active;
    uint16_t handle;
    uint8_t peer[6];
    uint16_t peer_mtu;
    uint16_t cccd_cfg;
    int ind_pending;
    uint8_t ntf_value[BT_GATT_MAX_VALUE];
    uint8_t ntf_vlen;
    uint16_t ntf_handle;
    int ntf_indicate;
    int ntf_queued;
    uint8_t prep_buf[BT_GATT_MAX_VALUE];
    uint16_t prep_handle;
    int prep_len;
    uint8_t peer_addr_type;  /* LE Connection Complete peer addr type */
    int peer_addr_type_set;
    uint8_t phy_tx;          /* current PHYs: 1=1M, 2=2M, 3=Coded */
    uint8_t phy_rx;
    /* SMP (legacy pairing) responder state. stage: 0=idle, 'r'=await
     * rand, 'k'=await key (passkey), 'd'=done/failed (reason in smp_err). */
    int smp_stage;
    uint8_t smp_err;
    int smp_bonded;
    uint8_t smp_ltk[16];
    uint8_t smp_stk[16];
    uint8_t smp_rand[16];
    uint8_t smp_ediv[2];
    uint8_t smp_presp[16];   /* our pairing response PDU (16B, zero-pad) */
    uint8_t smp_preq[16];    /* initiator's pairing request PDU (16B) */
    uint8_t smp_nc[16];      /* initiator nonce */
    uint8_t smp_nr[16];      /* responder nonce */
    uint8_t smp_peer_cfm[16];
    uint8_t smp_tk[16];
    uint8_t smp_io_m;      /* our IO capability (received peer's in smp_peer_req) */
    uint8_t smp_io_p;
    uint8_t smp_authreq;
    int smp_have_peer_req;
    uint8_t smp_ia[6];
    uint8_t smp_ra[6];
    uint8_t smp_iat;         /* initiator address type (0=public, 1=random) */
    uint8_t smp_rat;         /* responder address type */
    uint32_t smp_passcode;
    int smp_have_passcode;
    int smp_role;          /* pair role we act in: 0=slave(responder), 1=master */
    /* Secure Connections state. */
    int smp_sc;              /* 1 = SC negotiated (AuthReq bit5 both) */
    uint8_t smp_dhkey_priv[32];
    uint8_t smp_ecdh_pub[64]; /* our public key (Ux||Uy, LE halves) */
    uint8_t smp_ecdh_peer[64];
    uint8_t smp_dhkey[32];
    uint8_t smp_mackey[16];
    uint8_t smp_ltk_sc[16];
    uint8_t smp_t_sc[16];       /* f5 salt output T */
    uint8_t smp_peer_dhcheck[16];
    uint8_t smp_my_dhcheck[16];
    int smp_sc_have_ecdh;
    int smp_sc_dhkey_done;
    int smp_sc_peer_key_done;
    int smp_sc_my_dhcheck_done;
    int smp_sc_peer_dhcheck_done;
    int smp_sc_requested;    /* initiator: send SC bit in Pairing Request */
    int smp_sc_peer_nonce_done;
    int smp_sc_peer_round;   /* completed peer Confirm/Random rounds */
    int smp_sc_my_sent;      /* Confirm/Random rounds sent */
    int smp_sc_peer_cfm_done;
    uint32_t smp_nc_value;   /* Numeric Comparison value (g2), 0 if n/a */
    /* OOB (out-of-band) data, host-configured per link and preserved
     * across pairing resets like the passcode. smp_oob_random is OUR
     * OOB random (Ra as responder, Rb as initiator); peer slots hold
     * the peer's OOB values as delivered over the OOB channel. */
    uint8_t smp_oob_random[16];
    int smp_oob_random_set;
    uint8_t smp_peer_oob_random[16];
    int smp_peer_oob_set;
    uint8_t smp_peer_oob_cfm[16];
    int smp_peer_oob_cfm_set;
    uint8_t smp_oob_tk[16];  /* legacy OOB TK override */
    int smp_oob_tk_set;
    int smp_oob;             /* OOB negotiated for this pairing */
    int smp_peer_oob_flag;   /* peer Pairing Req/Resp OOB flag byte */
};
static int bt_gatt_link_by_peer(const uint8_t *peer);
static int bt_gatt_link_by_handle(uint16_t h);
static void bt_gatt_sync_link0(void);
static void bt_gatt_link_down_peer(const uint8_t *peer);
static int bt_gatt_att_is_response(uint8_t op);
static void bt_gatt_deliver_room_resp(int li, const uint8_t *att, int att_len);
static void bt_gatt_route_room_att(const uint8_t *att, int att_len);
static void bt_gatt_route_room_att_on(int li, const uint8_t *att, int att_len);
static void bt_gatt_handle_room_att_on(int li, const uint8_t *att, int att_len,
                                       const uint8_t *src_mac);
static void bt_smp_handle_on(int li, const uint8_t *pdu, int len);
static void bt_smp_send_cid6_on(int li, const uint8_t *pdu, int len);
static void bt_smp_reset_link(int li);
/* Classic BR/EDR responder (defined with the HCI command handler below;
 * fwd-declared for reset, the room-RX path, and H2B ACL routing). */
static void bt_classic_reset_state(void);
static void bt_classic_handle_room_frame(const uint8_t *frame, int len);
static int bt_classic_handle_h2b_acl(const uint8_t *p, int len);
/* BR slot-clock / power-mode pump (defined in the classic block;
 * driven from the beacon + H2B polls above it). */
static void bt_classic_power_poll_from_wall(void);
extern struct bt_gatt_link_state bt_gatt_links[BT_GATT_MAX_LINKS];
/* Bonding persistence: LTK/EDIV/LRAND keyed by peer identity address,
 * surviving link teardown/reconnect within a host session. Keyed by
 * identity address (not the connection's peer MAC alias). */
#define BT_BOND_MAX 16
typedef struct {
    int valid;
    uint8_t addr[6];
    uint8_t addr_type;
    uint8_t ltk[16];
    uint8_t ediv[2];
    uint8_t lrand[8];
} bt_bond_t;
static bt_bond_t bt_bonds[BT_BOND_MAX];
static const bt_bond_t *bt_bond_find(const uint8_t addr[6], int addr_type) {
    for (int i = 0; i < BT_BOND_MAX; i++)
        if (bt_bonds[i].valid && bt_bonds[i].addr_type == (uint8_t)addr_type &&
            !memcmp(bt_bonds[i].addr, addr, 6)) return &bt_bonds[i];
    return NULL;
}
/* Optional file-backed bond persistence (native builds): when a
 * path is configured via -bond-file / PICOEMU_BONDS env, bonds are
 * saved on every store/forget and loaded at init, surviving process
 * restarts. Format: "PEB1" + u16 count + count x {addr[6], type,
 * ltk[16], ediv[2], lrand[8]}. WASM keeps the in-session store. */
static char bt_bond_path[512];
static int bt_bond_file_loaded;
static void bt_bond_save_file(void) {
#ifndef __EMSCRIPTEN__
    FILE *f;
    int n = 0;
    if (!bt_bond_path[0]) return;
    for (int i = 0; i < BT_BOND_MAX; i++) if (bt_bonds[i].valid) n++;
    f = fopen(bt_bond_path, "wb");
    if (!f) return;
    fwrite("PEB1", 1, 4, f);
    fputc(n & 0xFF, f);
    fputc((n >> 8) & 0xFF, f);
    for (int i = 0; i < BT_BOND_MAX; i++) {
        if (!bt_bonds[i].valid) continue;
        fwrite(bt_bonds[i].addr, 1, 6, f);
        fputc(bt_bonds[i].addr_type, f);
        fwrite(bt_bonds[i].ltk, 1, 16, f);
        fwrite(bt_bonds[i].ediv, 1, 2, f);
        fwrite(bt_bonds[i].lrand, 1, 8, f);
    }
    fclose(f);
#endif
}
static int bt_bond_load_file(void) {
#ifndef __EMSCRIPTEN__
    FILE *f;
    uint8_t hdr[6];
    int n, slot = 0;
    if (!bt_bond_path[0]) return 0;
    f = fopen(bt_bond_path, "rb");
    if (!f) { bt_bond_file_loaded = 1; return 0; }
    memset(bt_bonds, 0, sizeof(bt_bonds));
    if (fread(hdr, 1, 6, f) != 6 || memcmp(hdr, "PEB1", 4) != 0) {
        fclose(f);
        bt_bond_file_loaded = 1;
        return 0;
    }
    n = hdr[4] | (hdr[5] << 8);
    if (n > BT_BOND_MAX) n = BT_BOND_MAX;
    for (int i = 0; i < n; i++) {
        uint8_t rec[33];
        if (fread(rec, 1, 33, f) != 33) break;
        memcpy(bt_bonds[slot].addr, rec, 6);
        bt_bonds[slot].addr_type = rec[6];
        memcpy(bt_bonds[slot].ltk, rec + 7, 16);
        memcpy(bt_bonds[slot].ediv, rec + 23, 2);
        memcpy(bt_bonds[slot].lrand, rec + 25, 8);
        bt_bonds[slot].valid = 1;
        slot++;
    }
    fclose(f);
    bt_bond_file_loaded = 1;
    return slot;
#else
    (void)0;
    return 0;
#endif
}
void bt_bond_set_file(const char *path) {
    if (!path || !path[0]) {
        bt_bond_path[0] = 0;
        bt_bond_file_loaded = 0;
        return;
    }
    strncpy(bt_bond_path, path, sizeof(bt_bond_path) - 1);
    bt_bond_path[sizeof(bt_bond_path) - 1] = 0;
    bt_bond_file_loaded = 0;
    bt_bond_load_file();
}
static void bt_bond_ensure_env(void) {
    const char *e = getenv("PICOEMU_BONDS");
    if (e && e[0] && !bt_bond_path[0]) bt_bond_set_file(e);
    else if (bt_bond_path[0] && !bt_bond_file_loaded) bt_bond_load_file();
}

static void bt_bond_store(int li) {
    struct bt_gatt_link_state *L = &bt_gatt_links[li];
    bt_bond_t *slot = NULL;
    /* Key by the remote device identity on this connection
     * (peer MAC + its address type), whichever SMP role we took. */
    const uint8_t *raddr = L->peer;
    uint8_t rtype = L->peer_addr_type;
    if (!L->smp_bonded || !(L->smp_authreq & 0x01)) return;  /* bonding bit */
    for (int i = 0; i < BT_BOND_MAX; i++)
        if (bt_bonds[i].valid && bt_bonds[i].addr_type == rtype &&
            !memcmp(bt_bonds[i].addr, raddr, 6)) { slot = &bt_bonds[i]; break; }
    if (!slot)
        for (int i = 0; i < BT_BOND_MAX; i++)
            if (!bt_bonds[i].valid) { slot = &bt_bonds[i]; break; }
    if (!slot) return;
    slot->valid = 1;
    memcpy(slot->addr, raddr, 6);
    slot->addr_type = rtype;
    memcpy(slot->ltk, L->smp_ltk, 16);
    memcpy(slot->ediv, L->smp_ediv, 2);
    memcpy(slot->lrand, L->smp_rand, 8);
    bt_bond_save_file();
}
static void bt_bond_forget_peer(const uint8_t addr[6], int addr_type) {
    for (int i = 0; i < BT_BOND_MAX; i++)
        if (bt_bonds[i].valid && bt_bonds[i].addr_type == (uint8_t)addr_type &&
            !memcmp(bt_bonds[i].addr, addr, 6))
            memset(&bt_bonds[i], 0, sizeof(bt_bonds[i]));
    bt_bond_save_file();
}
static void cyw43_vnet_rx(void *ctx, const uint8_t *frame, int len) {
    (void)ctx;
    /* BLE ADV share (ethertype 0x88B5): a scanning peer turns a room
     * advertisement into an LE Advertising Report HCI event. */
    if (len >= 14 + 38 && frame[12] == 0x88 && frame[13] == 0xB5 &&
        cyw43.bt_scan_enabled &&
        memcmp(frame + 14, cyw43.mac_addr, 6) != 0) {
        int dlen = frame[20];
        if (dlen > len - 21) dlen = len - 21;
        if (dlen > 251) dlen = 251;
        /* Extended advertising data (dlen > 31) needs the guest to have
         * enabled extended scanning; otherwise report the legacy 31B
         * view, which is exactly what a legacy-only scanner sees. */
        if (dlen > 31 && cyw43.bt_ext_scan_enabled) {
            uint8_t ev[2 + 1 + 25 + 251];
            int o = 0;
            ev[o++] = 0x3E;
            o++;                                  /* event length below */
            ev[o++] = 0x0D;                        /* EXT_ADV_REPORT */
            ev[o++] = 0x01;                        /* num reports */
            ev[o++] = 0x13; ev[o++] = 0x00;        /* event_type: ADV_IND complete */
            ev[o++] = 0x00;                        /* addr type public */
            memcpy(ev + o, frame + 14, 6); o += 6; /* advertiser */
            ev[o++] = 0x01;                        /* primary PHY LE 1M */
            ev[o++] = 0x00;                        /* secondary PHY none */
            ev[o++] = 0x00;                        /* SID 0 */
            ev[o++] = 0x00;                        /* TX power unknown */
            ev[o++] = 0xC8;                        /* RSSI -56 */
            ev[o++] = 0x00; ev[o++] = 0x00;        /* periodic interval */
            ev[o++] = 0x00;                        /* direct addr type */
            memset(ev + o, 0, 6); o += 6;          /* direct addr */
            ev[o++] = (uint8_t)(dlen & 0xFF);
            memcpy(ev + o, frame + 21, (size_t)dlen); o += dlen;
            ev[1] = (uint8_t)(o - 2);
            cyw43_bt_queue_hci(0x04, ev, o);
            return;
        }
        if (dlen > 31) dlen = 31;
        uint8_t ev[2 + 12 + 31 + 1];
        ev[0] = 0x3E;
        ev[1] = (uint8_t)(12 + dlen);
        ev[2] = 0x02; ev[3] = 0x01;       /* ADV_REPORT, 1 report */
        ev[4] = 0x00; ev[5] = 0x00;       /* ADV_IND, public addr */
        memcpy(ev + 6, frame + 14, 6);
        ev[12] = (uint8_t)dlen;
        memcpy(ev + 13, frame + 21, (size_t)dlen);
        ev[13 + dlen] = 0xC8;             /* RSSI -56 dBm */
        cyw43_bt_queue_hci(0x04, ev, 13 + dlen + 1);
        if (CYW43_DBG)
            fprintf(stderr, "[CYW43] BT ADV report from %02X:%02X:%02X:%02X:%02X:%02X\n",
                    frame[14], frame[15], frame[16],
                    frame[17], frame[18], frame[19]);
        return;
    }
    /* BLE GATT share (ethertype 0x88B6): virtual LE-U link frames from a
     * peer central. Layout: [peerMAC 6][att_len 1][ATT PDU...].
     * CONNECT_REQ (att PDU opcode 0xF0) brings the link up + raises LE
     * Connection Complete; ATT requests are served from bt_gatt_db and
     * answered as HCI ACL; DISCONNECT (opcode 0xF1) drops the link with
     * Disconnection Complete. Frames not for us are ignored.
     * ATT responses (first byte 0x01/0x03/0x05/0x07/0x09/0x0B/0x0D/0x0F/
     * 0x11/0x13/0x17/0x19/0x1B/0x1D) are the peer-server's answer to OUR
     * client request: deliver as HCI ACL so the guest stack completes
     * its ATT client op (two-instance GATT: A requests, B serves + routes
     * the response frame back to A's MAC). */
    if (len >= 14 + 6 + 1 && frame[12] == 0x88 && frame[13] == 0xB6) {
        int alen = frame[20];
        const uint8_t *att = frame + 21;
        if (alen > 0 && 21 + alen <= len) {
            if (att[0] == 0xF0 && alen >= 8) {
                /* CONNECT_REQ: [F0][peer_type][peerMAC 6]. */
                bt_gatt_link_up(att + 2);
                return;
            }
            if (att[0] == 0xF1) {
                bt_gatt_link_down_peer(frame + 6);
                bt_gatt_sync_link0();
                return;
            }
            if (att[0] == 0xF2 && alen >= 1) {
                /* SMP payload on the room bus (CID 6): [F2][SMP PDU...].
                 * Same addressing as ATT responses: must be for us and
                 * not our own echo. Route to the source peer's link. */
                if (memcmp(frame, cyw43.mac_addr, 6) == 0 &&
                    memcmp(frame + 6, cyw43.mac_addr, 6) != 0) {
                    int li = bt_gatt_link_by_peer(frame + 6);
                    if (li < 0) li = bt_gatt_link_by_peer(frame + 14);
                    if (li >= 0) bt_smp_handle_on(li, att + 1, alen - 1);
                }
                return;
            }
            if (bt_gatt_att_is_response(att[0])) {
                /* Peer's answer to our request: must be link-up, must be
                 * addressed to us (dst MAC == our MAC), and must not be
                 * our own echo (src MAC == our MAC). Routed to the link
                 * whence the request came (by source peer MAC). */
                if (memcmp(frame, cyw43.mac_addr, 6) == 0 &&
                    memcmp(frame + 6, cyw43.mac_addr, 6) != 0) {
                    int li = bt_gatt_link_by_peer(frame + 6);
                    if (li >= 0)
                        bt_gatt_deliver_room_resp(li, att, alen);
                    return;
                }
                return;
            }
            /* ATT request addressed to our link: serve it. */
            if (memcmp(frame + 14, cyw43.mac_addr, 6) != 0) {
                int li = bt_gatt_link_by_peer(frame + 6);
                if (li < 0) li = bt_gatt_link_by_peer(frame + 14);
                if (li < 0 && bt_gatt_links[0].active) li = 0;
                if (li >= 0)
                    bt_gatt_handle_room_att_on(li, att, alen, frame + 14);
                return;
            }
        }
        return;
    }
    /* Classic BR/EDR share (ethertype 0x88B7): ACL relay framed exactly
     * like genuine HCI ACL payloads, plus CONNECT_REQ/DISCONNECT link
     * ops. Layout: [srcBDADDR 6][dstBDADDR 6][op 1][data...] in the
     * payload (eth dst = broadcast, src = our WLAN MAC; receivers
     * filter on dstBDADDR + own-echo guard). See bt_classic block. */
    if (len >= 14 + 13 && frame[12] == 0x88 && frame[13] == 0xB7) {
        bt_classic_handle_room_frame(frame, len);
        return;
    }
    cyw43_queue_rx_vnet(frame, len);
}

/* Attach CYW43 to the vnet bus (native gateway path). Idempotent. */
void cyw43_vnet_attach(void) {
    /* Re-register if a vnet_init() since (e.g. another test's) wiped
     * the port table under our stale index. */
    if (cyw43.vnet_port >= 0 && cyw43.vnet_port < VNET_MAX_PORTS &&
        vnet.ports[cyw43.vnet_port].active &&
        vnet.ports[cyw43.vnet_port].rx_fn == cyw43_vnet_rx)
        return;
    cyw43.vnet_port = vnet_register_port("cyw43", VNET_PORT_CYW43,
                                         cyw43.mac_addr, cyw43_vnet_rx, NULL);
    if (CYW43_DBG)
        fprintf(stderr, "[CYW43] vnet port %d attached (nodhcp=%d)\n",
                cyw43.vnet_port, cyw43_no_fake_dhcp);
}

/* ========================================================================
 * IOCTL Handler
 * ======================================================================== */

/* Pure payload parsers for the iovar SETs below (unit-tested). */

/* "join" iovar value (cyw43_ll_wifi_join with a BSSID): [le32 ssid_len]
 * [ssid 32][scan_type+pad][nprobes/active/passive/home 4x le32]
 * [bssid 6][pad 2][le32 chanspec_num][le16 chanspec ...]. Returns 1 on a
 * well-formed value. channel_out is -1 when no chanspec was given. */
int cyw43_parse_join_payload(const uint8_t *v, int vlen,
                             char *ssid_out, int ssid_max,
                             uint8_t bssid_out[6], int *channel_out) {
    if (!v || vlen < 62 || !ssid_out || ssid_max < 2) return 0;
    uint32_t slen = v[0] | ((uint32_t)v[1] << 8) | ((uint32_t)v[2] << 16) |
                    ((uint32_t)v[3] << 24);
    if (slen == 0 || slen >= 32 || slen >= (uint32_t)ssid_max) return 0;
    memcpy(ssid_out, v + 4, slen);
    ssid_out[slen] = '\0';
    if (bssid_out) memcpy(bssid_out, v + 56, 6);
    if (channel_out) {
        *channel_out = -1;
        if (vlen >= 70) {
            uint32_t nch = v[64] | ((uint32_t)v[65] << 8) |
                           ((uint32_t)v[66] << 16) | ((uint32_t)v[67] << 24);
            if (nch > 0) {
                int cs = v[68] | (v[69] << 8);
                *channel_out = cs & 0xFF;
            }
        }
    }
    return 1;
}

/* "sae_password" iovar value: [le16 key_len][key...]. Returns the key
 * length copied, or -1. */
int cyw43_parse_sae_payload(const uint8_t *v, int vlen,
                            uint8_t *key_out, int key_max) {
    if (!v || vlen < 2 || !key_out || key_max <= 0) return -1;
    int kl = v[0] | (v[1] << 8);
    if (kl < 0 || kl > key_max || kl > vlen - 2) return -1;
    memcpy(key_out, v + 2, (size_t)kl);
    return kl;
}

/* "escan" iovar value (cyw43_wifi_scan_options_t): version/action pad,
 * le32 ssid_len@8, ssid@12, bssid@44, type bytes, 4x le32 timers,
 * le32 channel_num@68, le16 channel_list@72. Empty filter = all APs.
 * Returns 1 when the value is long enough to parse. */
int cyw43_parse_gpioout_payload(const uint8_t *v, int vlen,
                                uint32_t *mask_out, uint32_t *value_out) {
    if (!v || vlen < 8 || !mask_out || !value_out) return 0;
    *mask_out = (uint32_t)v[0] | ((uint32_t)v[1] << 8) |
                ((uint32_t)v[2] << 16) | ((uint32_t)v[3] << 24);
    *value_out = (uint32_t)v[4] | ((uint32_t)v[5] << 8) |
                 ((uint32_t)v[6] << 16) | ((uint32_t)v[7] << 24);
    return 1;
}

void cyw43_chip_gpio_apply(uint32_t mask, uint32_t value) {
    cyw43.chip_gpio_mask = mask;
    cyw43.chip_gpio_out = (cyw43.chip_gpio_out & ~mask) | (value & mask);
}

uint32_t cyw43_chip_gpio_out_state(void) { return cyw43.chip_gpio_out; }

void cyw43_chip_gpio_set_input(uint32_t mask, uint32_t value) {
    cyw43.chip_gpio_in = (cyw43.chip_gpio_in & ~mask) | (value & mask);
}

int cyw43_parse_scan_filter(const uint8_t *v, int vlen,
                            char *ssid_out, int ssid_max,
                            uint8_t *channels, int ch_max, int *nch_out) {
    if (!v || !ssid_out || ssid_max < 2 || !nch_out) return 0;
    ssid_out[0] = '\0';
    *nch_out = 0;
    if (vlen < 72) return 0;
    uint32_t slen = v[8] | ((uint32_t)v[9] << 8) | ((uint32_t)v[10] << 16) |
                    ((uint32_t)v[11] << 24);
    if (slen > 0) {
        if (slen >= 32 || slen >= (uint32_t)ssid_max) return 0;
        memcpy(ssid_out, v + 12, slen);
        ssid_out[slen] = '\0';
    }
    uint32_t nc = v[68] | ((uint32_t)v[69] << 8) | ((uint32_t)v[70] << 16) |
                  ((uint32_t)v[71] << 24);
    if (nc > 0 && channels && ch_max > 0 && vlen >= 72) {
        int cap = (vlen - 72) / 2;
        int n = nc < (uint32_t)cap ? (int)nc : cap;
        if (n > ch_max) n = ch_max;
        for (int i = 0; i < n; i++)
            channels[i] = (uint8_t)(v[72 + 2 * i] | (v[73 + 2 * i] << 8));
        *nch_out = n;
    }
    return 1;
}

static void cyw43_handle_ioctl(const uint8_t *buf, int len) {
    if (len < 12 + 16) return;  /* SDPCM + CDC minimum */

    sdpcm_header_t *sdpcm = (sdpcm_header_t *)buf;
    cdc_header_t *cdc = (cdc_header_t *)(buf + 12);

    cyw43.last_fw_seq = sdpcm->sequence;

    uint32_t cmd = cdc->cmd;
    uint16_t ioctl_id = (uint16_t)(cdc->flags >> CDC_ID_SHIFT);
    /* SET/GET is bit 1 of flags (SDPCM_SET=2/SDPCM_GET=0 in the real
     * driver: cyw43_do_ioctl passes kind straight through). The old
     * mask 0x02 is the same bit, kept explicit here. */
    int is_set = (cdc->flags & 0x02) != 0;
    const uint8_t *payload = buf + 28;  /* After SDPCM(12) + CDC(16) */
    int payload_len = len - 28;

    if (CYW43_DBG)
        fprintf(stderr, "[CYW43] IOCTL cmd=%d %s id=%d payload_len=%d\n",
                cmd, is_set ? "SET" : "GET", ioctl_id, payload_len);

    switch (cmd) {
    case WLC_SET_VAR: {
        /* iovar SET: varname\0 + value. "escan" triggers scan results. */
        const char *varname = (const char *)payload;
        size_t vlen = strnlen(varname, (size_t)(payload_len > 0 ? payload_len : 0));
        if (vlen == strlen("escan") && memcmp(varname, "escan", vlen) == 0) {
            /* Honour the requested SSID/channel filter (0 = all). */
            char filt_ssid[CYW43_MAX_SSID_LEN + 1];
            uint8_t filt_ch[14];
            int filt_nch = 0;
            const uint8_t *v = payload + vlen + 1;
            cyw43_parse_scan_filter(v, payload_len - (int)(vlen + 1),
                                    filt_ssid, sizeof(filt_ssid),
                                    filt_ch, (int)sizeof(filt_ch), &filt_nch);
            cyw43_send_scan_results_filtered(filt_ssid, filt_ch, filt_nch);
        }
        /* WPA3: "sae_password" ([le16 len][key]) precedes WLC_SET_SSID in
         * place of WSEC_PMK; store it as the join key. */
        if (vlen == strlen("sae_password") &&
            memcmp(varname, "sae_password", vlen) == 0) {
            const uint8_t *v = payload + vlen + 1;
            int kl = cyw43_parse_sae_payload(v, payload_len - (int)(vlen + 1),
                                             cyw43.join_key,
                                             (int)sizeof(cyw43.join_key));
            if (kl >= 0) {
                cyw43.join_key_len = kl;
                cyw43.join_key_set = 1;
            }
        }
        /* BSSID-directed join ("join" iovar, ll_wifi_join with bssid):
         * same join semantics as WLC_SET_SSID, events on response pop. */
        if (vlen == strlen("join") && memcmp(varname, "join", vlen) == 0) {
            const uint8_t *v = payload + vlen + 1;
            char jssid[CYW43_MAX_SSID_LEN + 1];
            uint8_t jbssid[6];
            int jch = -1;
            if (cyw43_parse_join_payload(v, payload_len - (int)(vlen + 1),
                                         jssid, sizeof(jssid), jbssid, &jch)) {
                snprintf(cyw43.connected_ssid, sizeof(cyw43.connected_ssid),
                         "%s", jssid);
                cyw43_queue_ioctl_response(cmd, ioctl_id, NULL, 0, 0);
                cyw43.connect_pending_fail =
                    !cyw43_join_auth_check(cyw43.connected_ssid,
                                           cyw43.join_key, cyw43.join_key_len);
                cyw43.connect_pending_id = (int)ioctl_id;
                return;
            }
        }
        /* AP bringup: bsscfg:ssid (ifidx, ssid_len, ssid) records the
         * beacon; bss (ifidx, up) raises/lowers the soft-AP. */
        if (vlen == strlen("bsscfg:ssid") && memcmp(varname, "bsscfg:ssid", vlen) == 0 &&
            payload_len >= (int)(vlen + 1 + 8)) {
            const uint8_t *v = payload + vlen + 1;
            uint32_t ifidx = v[0] | (v[1] << 8) | (v[2] << 16) | (v[3] << 24);
            uint32_t slen = v[4] | (v[5] << 8) | (v[6] << 16) | (v[7] << 24);
            if (ifidx == 1 && slen > 0 && slen <= CYW43_MAX_SSID_LEN &&
                payload_len >= (int)(vlen + 1 + 8 + slen)) {
                memcpy(cyw43.ap_ssid, v + 8, slen);
                cyw43.ap_ssid[slen] = '\0';
            }
        }
        if (vlen == strlen("bss") && memcmp(varname, "bss", vlen) == 0 &&
            payload_len >= (int)(vlen + 1 + 8)) {
            const uint8_t *v = payload + vlen + 1;
            uint32_t ifidx = v[0] | (v[1] << 8) | (v[2] << 16) | (v[3] << 24);
            uint32_t up = v[4] | (v[5] << 8) | (v[6] << 16) | (v[7] << 24);
            if (ifidx == 1)
                cyw43_ap_set_up(up != 0);
        }
        /* Chip GPIOs: "gpioout" ({mask,value}) drives WL_GPIO0-2 —
         * GPIO0 is the Pico W onboard LED. "gpio" alias accepted. */
        if (((vlen == strlen("gpioout") && memcmp(varname, "gpioout", vlen) == 0) ||
             (vlen == strlen("gpio") && memcmp(varname, "gpio", vlen) == 0))) {
            uint32_t mask, value;
            if (cyw43_parse_gpioout_payload(payload + vlen + 1,
                                            payload_len - (int)(vlen + 1),
                                            &mask, &value))
                cyw43_chip_gpio_apply(mask, value);
        }
        cyw43_queue_ioctl_response(cmd, ioctl_id, NULL, 0, 0);
        return;
    }
    case WLC_GET_VAR: {
        /* payload is null-terminated iovar name */
        const char *varname = (const char *)payload;

        /* L30: payload comes from guest memory and may lack a NUL —
         * compare bounded by payload_len (requires the terminator). */
        size_t vlen = strnlen(varname, (size_t)(payload_len > 0 ? payload_len : 0));
        if (vlen == strlen("cur_etheraddr") &&
            memcmp(varname, "cur_etheraddr", vlen) == 0) {
            cyw43_queue_ioctl_response(cmd, ioctl_id, cyw43.mac_addr, 6, 0);
            return;
        }
        if (vlen == strlen("ver") &&
            memcmp(varname, "ver", vlen) == 0) {
            const char *ver = "wl0: Pico-emu CYW43 Emulator\n";
            cyw43_queue_ioctl_response(cmd, ioctl_id,
                                        (const uint8_t *)ver, (int)strlen(ver) + 1, 0);
            return;
        }
        if (vlen == strlen("gpioin") &&
            memcmp(varname, "gpioin", vlen) == 0) {
            uint8_t resp[4];
            uint32_t v = cyw43.chip_gpio_in;
            resp[0]=(uint8_t)v; resp[1]=(uint8_t)(v>>8); resp[2]=(uint8_t)(v>>16); resp[3]=(uint8_t)(v>>24);
            cyw43_queue_ioctl_response(cmd, ioctl_id, resp, 4, 0);
            return;
        }
        if ((vlen == strlen("gpioout") && memcmp(varname, "gpioout", vlen) == 0) ||
            (vlen == strlen("gpio") && memcmp(varname, "gpio", vlen) == 0)) {
            uint8_t resp[8];
            uint32_t m = cyw43.chip_gpio_mask, v = cyw43.chip_gpio_out;
            resp[0]=(uint8_t)m; resp[1]=(uint8_t)(m>>8); resp[2]=(uint8_t)(m>>16); resp[3]=(uint8_t)(m>>24);
            resp[4]=(uint8_t)v; resp[5]=(uint8_t)(v>>8); resp[6]=(uint8_t)(v>>16); resp[7]=(uint8_t)(v>>24);
            cyw43_queue_ioctl_response(cmd, ioctl_id, resp, 8, 0);
            return;
        }
        if (vlen == strlen("bss") &&
            memcmp(varname, "bss", vlen) == 0) {
            /* AP state query (preceded by "bss\0" + ifidx): 0 = down. */
            uint8_t up[4] = { (uint8_t)(cyw43.ap_up ? 1 : 0), 0, 0, 0 };
            cyw43_queue_ioctl_response(cmd, ioctl_id, up, 4, 0);
            return;
        }
        /* Default: return zeros */
        uint8_t zeros[256];
        memset(zeros, 0, sizeof(zeros));
        int resp_len = payload_len > 0 ? payload_len : 4;
        if (resp_len > (int)sizeof(zeros)) resp_len = (int)sizeof(zeros);
        cyw43_queue_ioctl_response(cmd, ioctl_id, zeros, resp_len, 0);
        return;
    }

    case WLC_SET_SSID: {
        /* Payload: 4 bytes SSID length + SSID string (32 bytes) */
        if (payload_len >= 36) {
            uint32_t ssid_len = payload[0] | (payload[1] << 8) |
                                (payload[2] << 16) | (payload[3] << 24);
            if (ssid_len > CYW43_MAX_SSID_LEN) ssid_len = CYW43_MAX_SSID_LEN;
            memcpy(cyw43.connected_ssid, payload + 4, ssid_len);
            cyw43.connected_ssid[ssid_len] = '\0';

            if (cpu.debug_enabled)
                fprintf(stderr, "[CYW43] JOIN SSID: '%s'\n", cyw43.connected_ssid);
        }

        /* Respond success */
        cyw43_queue_ioctl_response(cmd, ioctl_id, NULL, 0, 0);

        /* Arm join events: they queue when this response is popped (see
         * connect_pending_id), i.e. strictly after ACTIVE. A secured AP
         * with a mismatched passphrase queues FAILURE events instead. */
        cyw43.connect_pending_fail =
            !cyw43_join_auth_check(cyw43.connected_ssid,
                                   cyw43.join_key, cyw43.join_key_len);
        cyw43.connect_pending_id = (int)ioctl_id;
        return;
    }

    case WLC_GET_SSID: {
        /* Return current SSID: 4 bytes length + 32 bytes SSID */
        uint8_t resp[36];
        memset(resp, 0, sizeof(resp));
        uint32_t slen = (uint32_t)strlen(cyw43.connected_ssid);
        resp[0] = slen & 0xFF;
        resp[1] = (slen >> 8) & 0xFF;
        resp[2] = (slen >> 16) & 0xFF;
        resp[3] = (slen >> 24) & 0xFF;
        memcpy(resp + 4, cyw43.connected_ssid, slen);
        cyw43_queue_ioctl_response(cmd, ioctl_id, resp, 36, 0);
        return;
    }

    case WLC_GET_BSSID: {
        /* Return a fake BSSID */
        uint8_t bssid[6] = {0x02, 0xCA, 0xFE, 0xBA, 0xBE, 0x01};
        cyw43_queue_ioctl_response(cmd, ioctl_id, bssid, 6, 0);
        return;
    }

    case WLC_SET_WPA_AUTH: {
        /* u32 WPA auth mode (0 = open). Remember for join events. */
        if (payload_len >= 4)
            cyw43.last_wpa_auth = payload[0] | (payload[1] << 8) |
                                  (payload[2] << 16) | (payload[3] << 24);
        cyw43_queue_ioctl_response(cmd, ioctl_id, NULL, 0, 0);
        return;
    }

    case WLC_SET_WSEC_PMK: {
        /* wsec_pmk_t: [le16 key_len][le16 flags][key bytes]. Recorded so
         * WLC_SET_SSID can accept/reject a secured join. */
        if (payload_len >= 4) {
            int kl = payload[0] | (payload[1] << 8);
            if (kl < 0) kl = 0;
            if (kl > (int)sizeof(cyw43.join_key)) kl = (int)sizeof(cyw43.join_key);
            if (kl > payload_len - 4) kl = payload_len - 4;
            memcpy(cyw43.join_key, payload + 4, (size_t)kl);
            cyw43.join_key_len = kl;
            cyw43.join_key_set = 1;
            if (CYW43_DBG)
                fprintf(stderr, "[CYW43] WSEC_PMK %d bytes\n", kl);
        }
        cyw43_queue_ioctl_response(cmd, ioctl_id, NULL, 0, 0);
        return;
    }

    case WLC_DISASSOC: {
        /* Disconnect: success response first, then DISASSOC + LINK-down
         * events in the same RX queue order (driver maps them to
         * set_link_down + join_state=0). Wifi state resets to OFF;
         * the stored PMK/SAE key survives for a later rejoin. */
        cyw43_queue_ioctl_response(cmd, ioctl_id, NULL, 0, 0);
        cyw43_queue_event(CYW43_EV_DISASSOC, CYW43_STATUS_SUCCESS, 0, 0);
        cyw43_queue_event(CYW43_EV_LINK, CYW43_STATUS_SUCCESS, 0, 0);
        cyw43.wifi_state = CYW43_WIFI_OFF;
        cyw43.connected_ssid[0] = '\0';
        if (CYW43_DBG)
            fprintf(stderr, "[CYW43] DISASSOC (STA)\n");
        return;
    }

    case WLC_SET_CHANNEL: {        /* u32 channel (AP bringup targets the AP bss via STA iface).
         * Remember it for the AP beacon once an AP SSID is known. */
        if (payload_len >= 4 && cyw43.ap_ssid[0]) {
            uint32_t ch = payload[0] | (payload[1] << 8) |
                          (payload[2] << 16) | (payload[3] << 24);
            if (ch >= 1 && ch <= 14)
                cyw43.ap_channel = (int)ch;
        }
        cyw43_queue_ioctl_response(cmd, ioctl_id, NULL, 0, 0);
        return;
    }

    default:
        /* All other IOCTLs: return success with echo payload for GET, empty for SET */
        if (is_set) {
            cyw43_queue_ioctl_response(cmd, ioctl_id, NULL, 0, 0);
        } else {
            /* GET: return payload echoed (or zeros) */
            uint8_t zeros[256];
            memset(zeros, 0, sizeof(zeros));
            int resp_len = payload_len > 0 ? payload_len : 4;
            if (resp_len > (int)sizeof(zeros)) resp_len = (int)sizeof(zeros);
            cyw43_queue_ioctl_response(cmd, ioctl_id, zeros, resp_len, 0);
        }
        return;
    }
}

/* ========================================================================
 * Fake DHCP Server (assigns 192.168.4.2 to firmware, no real network needed)
 * ======================================================================== */

/* Fixed IP addressing for the virtual WiFi network */
static const uint8_t dhcp_client_ip[4]  = {192, 168,   4, 2};
static const uint8_t dhcp_server_ip[4]  = {192, 168,   4, 1};
static const uint8_t dhcp_subnet[4]     = {255, 255, 255, 0};
static const uint8_t dhcp_lease_time[4] = {0, 0, 14, 16};  /* 3600 s */

/* Build and queue a DHCP OFFER (msg_type=2) or ACK (msg_type=5) reply. */
static void cyw43_send_dhcp_reply(const uint8_t *eth_req, int eth_len, uint8_t reply_type) {
    if (eth_len < 14 + 20 + 8 + 240) return;

    const uint8_t *ip_req  = eth_req + 14;
    int ip_hlen = (ip_req[0] & 0x0F) * 4;
    if (ip_hlen < 20 || ip_hlen > 60) return;  /* L47: validate IHL */
    const uint8_t *dhcp    = ip_req + ip_hlen + 8;  /* skip IP+UDP */
    int dhcp_len           = eth_len - 14 - ip_hlen - 8;
    if (dhcp_len < 236) return;

    uint32_t xid = ((uint32_t)dhcp[4] << 24) | ((uint32_t)dhcp[5] << 16) |
                   ((uint32_t)dhcp[6] <<  8) |  (uint32_t)dhcp[7];
    const uint8_t *chaddr  = dhcp + 28;  /* client MAC (first 6 bytes) */

    uint8_t frame[512];
    memset(frame, 0, sizeof(frame));
    int off = 0;

    /* Ethernet header: broadcast dst, server MAC src */
    memset(frame + off, 0xFF, 6);               off += 6;
    memcpy(frame + off, cyw43.mac_addr, 6);     off += 6;
    frame[off++] = 0x08; frame[off++] = 0x00;   /* IPv4 */

    /* IPv4 header */
    int ip_off = off;
    frame[off++] = 0x45;                        /* v4, IHL=5 */
    frame[off++] = 0x00;                        /* DSCP/ECN */
    int ip_len_off = off; off += 2;             /* total length (filled later) */
    frame[off++] = 0x00; frame[off++] = 0x01;  /* ID */
    frame[off++] = 0x00; frame[off++] = 0x00;  /* flags/frag */
    frame[off++] = 0x80;                        /* TTL=128 */
    frame[off++] = 0x11;                        /* proto=UDP */
    int ip_csum_off = off; off += 2;            /* checksum (filled later) */
    memcpy(frame + off, dhcp_server_ip, 4);     off += 4;  /* src = server */
    frame[off++] = 255; frame[off++] = 255;
    frame[off++] = 255; frame[off++] = 255;    /* dst = broadcast */

    /* UDP header */
    int udp_off = off;
    frame[off++] = 0x00; frame[off++] = 67;    /* src port = 67 */
    frame[off++] = 0x00; frame[off++] = 68;    /* dst port = 68 */
    int udp_len_off = off; off += 2;            /* UDP length (filled later) */
    frame[off++] = 0x00; frame[off++] = 0x00;  /* checksum = 0 */

    /* DHCP message */
    int dhcp_off = off;
    frame[off++] = 0x02;                        /* op = BOOTREPLY */
    frame[off++] = 0x01; frame[off++] = 0x06;  /* htype=1, hlen=6 */
    frame[off++] = 0x00;                        /* hops */
    frame[off++] = (xid >> 24) & 0xFF;
    frame[off++] = (xid >> 16) & 0xFF;
    frame[off++] = (xid >>  8) & 0xFF;
    frame[off++] = (xid >>  0) & 0xFF;
    frame[off++] = 0x00; frame[off++] = 0x00;  /* secs */
    frame[off++] = 0x80; frame[off++] = 0x00;  /* flags: broadcast */
    frame[off++] = 0x00; frame[off++] = 0x00;
    frame[off++] = 0x00; frame[off++] = 0x00;  /* ciaddr = 0 */
    memcpy(frame + off, dhcp_client_ip, 4);     off += 4;  /* yiaddr */
    memcpy(frame + off, dhcp_server_ip, 4);     off += 4;  /* siaddr */
    frame[off++] = 0x00; frame[off++] = 0x00;
    frame[off++] = 0x00; frame[off++] = 0x00;  /* giaddr = 0 */
    memcpy(frame + off, chaddr, 16);            off += 16; /* chaddr */
    memset(frame + off, 0, 64);                 off += 64; /* sname */
    memset(frame + off, 0, 128);                off += 128;/* file */
    /* Magic cookie */
    frame[off++] = 0x63; frame[off++] = 0x82;
    frame[off++] = 0x53; frame[off++] = 0x63;
    /* Options */
    frame[off++] = 53; frame[off++] = 1; frame[off++] = reply_type;  /* msg type */
    frame[off++] = 54; frame[off++] = 4;
    memcpy(frame + off, dhcp_server_ip, 4);     off += 4;  /* server ID */
    frame[off++] = 51; frame[off++] = 4;
    memcpy(frame + off, dhcp_lease_time, 4);    off += 4;  /* lease time */
    frame[off++] =  1; frame[off++] = 4;
    memcpy(frame + off, dhcp_subnet, 4);        off += 4;  /* subnet mask */
    frame[off++] =  3; frame[off++] = 4;
    memcpy(frame + off, dhcp_server_ip, 4);     off += 4;  /* router */
    frame[off++] =  6; frame[off++] = 4;
    memcpy(frame + off, dhcp_server_ip, 4);     off += 4;  /* DNS */
    frame[off++] = 255;                                    /* end */

    /* Fill in lengths */
    int ip_total  = off - ip_off;
    int udp_total = off - udp_off;
    frame[ip_len_off]     = (ip_total  >> 8) & 0xFF;
    frame[ip_len_off + 1] =  ip_total        & 0xFF;
    frame[udp_len_off]    = (udp_total >> 8) & 0xFF;
    frame[udp_len_off + 1] = udp_total       & 0xFF;

    /* IPv4 header checksum */
    uint32_t csum = 0;
    for (int i = 0; i < 20; i += 2)
        csum += ((uint32_t)frame[ip_off + i] << 8) | frame[ip_off + i + 1];
    while (csum >> 16) csum = (csum & 0xFFFF) + (csum >> 16);
    csum = ~csum & 0xFFFF;
    frame[ip_csum_off]     = (csum >> 8) & 0xFF;
    frame[ip_csum_off + 1] =  csum       & 0xFF;

    (void)udp_off; (void)dhcp_off;

    cyw43_queue_rx_data(frame, off);

    if (cpu.debug_enabled)
        fprintf(stderr, "[CYW43] DHCP %s → offer %d.%d.%d.%d\n",
                reply_type == 2 ? "DISCOVER" : "REQUEST",
                dhcp_client_ip[0], dhcp_client_ip[1],
                dhcp_client_ip[2], dhcp_client_ip[3]);
}

/* Virtual gateway MAC (distinct from the device MAC). */
static const uint8_t fake_gw_mac[6] = {0x02, 0x12, 0x34, 0x56, 0x78, 0x01};
static const uint8_t fake_gw_ip[4] = {192, 168, 4, 1};

/* Fake ARP responder for the virtual gateway: who-has .1 -> is-at gwmac.
 * Lets offline guests resolve the gateway (ping/DHCP-less static setups).
 * Returns 1 if handled. */
static int cyw43_handle_fake_arp(const uint8_t *eth_frame, int eth_len) {
    if (eth_len < 14 + 28) return 0;
    if (eth_frame[12] != 0x08 || eth_frame[13] != 0x06) return 0;  /* ARP */
    const uint8_t *a = eth_frame + 14;
    if (a[0] != 0 || a[1] != 1) return 0;             /* Ethernet */
    if (a[2] != 0x08 || a[3] != 0x00) return 0;       /* IPv4 */
    if (a[4] != 6 || a[5] != 4) return 0;
    if (a[6] != 0 || a[7] != 1) return 0;             /* request? */
    if (memcmp(a + 24, fake_gw_ip, 4) != 0) return 0; /* who-has .1? */

    uint8_t frame[64];
    int off = 0;
    memcpy(frame + off, a + 8, 6);  off += 6;    /* dst = requester */
    memcpy(frame + off, fake_gw_mac, 6); off += 6; /* src = gateway */
    frame[off++] = 0x08; frame[off++] = 0x06;
    frame[off++] = 0x00; frame[off++] = 0x01;
    frame[off++] = 0x08; frame[off++] = 0x00;
    frame[off++] = 0x06; frame[off++] = 0x04;
    frame[off++] = 0x00; frame[off++] = 0x02;    /* reply */
    memcpy(frame + off, fake_gw_mac, 6); off += 6;
    memcpy(frame + off, fake_gw_ip, 4);  off += 4;
    memcpy(frame + off, a + 8, 6);       off += 6;  /* target = requester */
    memcpy(frame + off, a + 14, 4);      off += 4;
    while (off < 60) frame[off++] = 0;            /* min frame pad */

    cyw43_queue_rx_vnet(frame, off);
    return 1;
}

/* Fake ICMP echo responder for the virtual gateway (.1): lets offline
 * guests (browser demos) ping something that always answers. Only used
 * when the fake network is active (see -nodhcp). Returns 1 if handled. */
static int cyw43_handle_fake_icmp(const uint8_t *eth_frame, int eth_len) {    static const uint8_t gw_ip[4] = {192, 168, 4, 1};
    if (eth_len < 14 + 20 + 8) return 0;
    if (eth_frame[12] != 0x08 || eth_frame[13] != 0x00) return 0;  /* IPv4 */
    const uint8_t *ip = eth_frame + 14;
    if ((ip[0] >> 4) != 4) return 0;
    int ip_hlen = (ip[0] & 0x0F) * 4;
    if (ip_hlen < 20 || ip_hlen > 60) return 0;
    if (ip[9] != 1) return 0;  /* not ICMP */
    if (memcmp(ip + 16, gw_ip, 4) != 0) return 0;  /* not for us */
    const uint8_t *icmp = ip + ip_hlen;
    int icmp_len = eth_len - 14 - ip_hlen;
    if (icmp_len < 8 || icmp[0] != 8 || icmp[1] != 0) return 0;  /* echo req? */

    uint8_t frame[CYW43_MAX_FRAME_SIZE];
    if (14 + ip_hlen + icmp_len > (int)sizeof(frame)) return 0;
    int off = 0;
    memcpy(frame + off, eth_frame + 6, 6);  off += 6;   /* dst = requester */
    memcpy(frame + off, cyw43.mac_addr, 6); off += 6;   /* src = us */
    frame[off++] = 0x08; frame[off++] = 0x00;           /* IPv4 */
    int ip_off = off;
    memcpy(frame + off, ip, ip_hlen);                   off += ip_hlen;
    /* swap src/dst IP */
    memcpy(frame + ip_off + 12, ip + 16, 4);
    memcpy(frame + ip_off + 16, ip + 12, 4);
    int icmp_off = off;
    memcpy(frame + off, icmp, icmp_len);                off += icmp_len;
    frame[icmp_off] = 0;                                /* echo reply */
    frame[icmp_off + 2] = 0; frame[icmp_off + 3] = 0;   /* csum recompute */
    /* checksums */
    frame[ip_off + 10] = 0; frame[ip_off + 11] = 0;
    uint32_t csum = 0;
    for (int i = 0; i < ip_hlen; i += 2)
        csum += ((uint32_t)frame[ip_off + i] << 8) | frame[ip_off + i + 1];
    while (csum >> 16) csum = (csum & 0xFFFF) + (csum >> 16);
    csum = ~csum & 0xFFFF;
    frame[ip_off + 10] = (csum >> 8) & 0xFF;
    frame[ip_off + 11] = csum & 0xFF;
    csum = 0;
    for (int i = 0; i + 1 < icmp_len; i += 2)
        csum += ((uint32_t)frame[icmp_off + i] << 8) | frame[icmp_off + i + 1];
    if (icmp_len & 1) csum += (uint32_t)frame[icmp_off + icmp_len - 1] << 8;
    while (csum >> 16) csum = (csum & 0xFFFF) + (csum >> 16);
    csum = ~csum & 0xFFFF;
    frame[icmp_off + 2] = (csum >> 8) & 0xFF;
    frame[icmp_off + 3] = csum & 0xFF;

    cyw43_queue_rx_vnet(frame, off);
    return 1;
}

/* Fake DNS responder for the virtual network (offline mode): answers
 * any A query with the gateway 192.168.4.1 and any AAAA query with the
 * ULA fd00:4::1, so getaddrinfo()/lwIP dns_gethostbyname() succeed with
 * no gateway attached. Pairs with the fake DHCP lease that advertises
 * .1 as the resolver. Pure builder (unit-testable, no state);
 * cyw43_handle_fake_dns below queues its output. Returns the reply
 * frame length, or 0 when the frame is not a DNS query we serve. */
int cyw43_build_dns_reply(const uint8_t *eth, int eth_len,
                         uint8_t *out, int out_max) {
    if (eth_len < 14 + 20 + 8 + 12) return 0;
    if (eth[12] != 0x08 || eth[13] != 0x00) return 0;      /* IPv4 */
    const uint8_t *ip = eth + 14;
    if ((ip[0] >> 4) != 4) return 0;
    int ihl = (ip[0] & 0x0F) * 4;
    if (ihl < 20 || ihl > 60) return 0;
    if (ip[9] != 17) return 0;                             /* UDP */
    int tot = (ip[2] << 8) | ip[3];
    if (tot < ihl + 8 + 12 || 14 + tot > eth_len) return 0;
    const uint8_t *udp = ip + ihl;
    if (((udp[2] << 8) | udp[3]) != 53) return 0;          /* dport 53 */
    const uint8_t *dns = udp + 8;
    int dns_len = tot - ihl - 8;
    if (dns_len < 12) return 0;
    if (dns[2] & 0x80) return 0;                           /* reply, not query */
    if (dns[4] != 0 || dns[5] < 1) return 0;               /* QDCOUNT >= 1 */
    /* Walk the first question name (labels, no compression in queries). */
    int q = 12;
    while (q < dns_len) {
        uint8_t l = dns[q];
        if (l == 0) { q++; break; }
        if ((l & 0xC0) != 0) return 0;
        q += 1 + l;
    }
    if (q + 4 > dns_len) return 0;
    int qtype = (dns[q] << 8) | dns[q + 1];
    int qclass = (dns[q + 2] << 8) | dns[q + 3];
    int q_end = q + 4;                                     /* header+question */
    int answer_len = (qtype == 1) ? 4 : (qtype == 28) ? 16 : 0;
    if (qclass != 1) answer_len = 0;
    int reply_dns = q_end + (answer_len ? 12 + answer_len : 0);
    int frame_len = 14 + 20 + 8 + reply_dns;
    if (frame_len > out_max) return 0;

    /* Ethernet: swap addresses, keep IPv4. */
    memcpy(out, eth + 6, 6);
    memcpy(out + 6, cyw43.mac_addr, 6);
    out[12] = 0x08; out[13] = 0x00;
    /* IPv4: swap addresses, fresh length/csum, no options. */
    uint8_t *oip = out + 14;
    memset(oip, 0, 20);
    oip[0] = 0x45; oip[8] = 64; oip[9] = 17;
    oip[2] = (uint8_t)((20 + 8 + reply_dns) >> 8);
    oip[3] = (uint8_t)((20 + 8 + reply_dns) & 0xFF);
    memcpy(oip + 12, ip + 16, 4);                          /* src = old dst (.1) */
    memcpy(oip + 16, ip + 12, 4);                          /* dst = old src (guest) */
    uint32_t csum = 0;
    for (int i = 0; i < 20; i += 2)
        csum += ((uint32_t)oip[i] << 8) | oip[i + 1];
    while (csum >> 16) csum = (csum & 0xFFFF) + (csum >> 16);
    csum = ~csum & 0xFFFF;
    oip[10] = (csum >> 8) & 0xFF; oip[11] = csum & 0xFF;
    /* UDP: swap ports (53 -> original sport), checksum 0 is legal v4. */
    uint8_t *oudp = oip + 20;
    oudp[0] = udp[2]; oudp[1] = udp[3];
    oudp[2] = udp[0]; oudp[3] = udp[1];
    int udp_len = 8 + reply_dns;
    oudp[4] = (uint8_t)(udp_len >> 8); oudp[5] = (uint8_t)(udp_len & 0xFF);
    oudp[6] = 0; oudp[7] = 0;
    /* DNS: keep ID/opcode/RD, set QR|RA, answer the first question. */
    uint8_t *od = oudp + 8;
    memcpy(od, dns, (size_t)q_end);
    od[2] = (uint8_t)((dns[2] & 0x01) | 0x80);             /* keep RD, set QR */
    od[3] = 0x80;                                         /* RA, rcode 0 */
    od[4] = 0; od[5] = answer_len ? (qtype == 1 ? 1 : 1) : 0;  /* ANCOUNT */
    od[6] = 0; od[7] = 0; od[8] = 0; od[9] = 0; od[10] = 0; od[11] = 0;
    if (answer_len) {
        uint8_t *an = od + q_end;
        an[0] = 0xC0; an[1] = 0x0C;                        /* name ptr */
        an[2] = (uint8_t)(qtype >> 8); an[3] = (uint8_t)qtype;
        an[4] = 0; an[5] = 1;                              /* IN */
        an[6] = 0; an[7] = 0; an[8] = 0; an[9] = 60;       /* TTL 60 */
        an[10] = 0; an[11] = (uint8_t)answer_len;
        if (qtype == 1) {
            memcpy(an + 12, fake_gw_ip, 4);
        } else {
            /* fd00:4::1 (same ULA as fake_gw_ip6_ula below; local so
             * this builder stays above that definition). */
            static const uint8_t aaaa[16] =
                {0xFD, 0x00, 0x00, 0x04, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x01};
            memcpy(an + 12, aaaa, 16);
        }
    }
    return frame_len;
}

static int cyw43_handle_fake_dns(const uint8_t *eth_frame, int eth_len) {
    uint8_t frame[CYW43_MAX_FRAME_SIZE];
    int n = cyw43_build_dns_reply(eth_frame, eth_len, frame, (int)sizeof(frame));
    if (n <= 0) return 0;
    cyw43_queue_rx_vnet(frame, n);
    return 1;
}

/* Fake IPv6 gateway identities (link-local + ULA). Guests resolve the
 * router and autoconfigure fd00:4::/64 via the RA below. */
static const uint8_t fake_gw_ip6_ll[16] =
    {0xFE, 0x80, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x01};
static const uint8_t fake_gw_ip6_ula[16] =
    {0xFD, 0x00, 0x00, 0x04, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x01};
static const uint8_t fake_ip6_prefix[8] =
    {0xFD, 0x00, 0x00, 0x04, 0, 0, 0, 0};
static const uint8_t fake_ip6_mcast_all[16] =
    {0xFF, 0x02, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x01};
static const uint8_t fake_ip6_unspec[16] = {0};

/* ICMPv6 checksum over pseudo-header + payload (payload csum field zero). */
static uint16_t cyw43_icmp6_cksum(const uint8_t *src, const uint8_t *dst,
                                  const uint8_t *pl, int plen) {
    uint32_t csum = 0;
    for (int i = 0; i < 16; i += 2)
        csum += ((uint32_t)src[i] << 8) | src[i + 1];
    for (int i = 0; i < 16; i += 2)
        csum += ((uint32_t)dst[i] << 8) | dst[i + 1];
    csum += (uint32_t)plen;
    csum += 58;  /* next header: ICMPv6 */
    for (int i = 0; i + 1 < plen; i += 2)
        csum += ((uint32_t)pl[i] << 8) | pl[i + 1];
    if (plen & 1)
        csum += (uint32_t)pl[plen - 1] << 8;
    while (csum >> 16)
        csum = (csum & 0xFFFF) + (csum >> 16);
    return (uint16_t)(~csum & 0xFFFF);
}

/* Start an ETH+IPv6+ICMPv6 frame in buf; returns offset of ICMPv6 body. */
static int cyw43_icmp6_frame_start(uint8_t *buf, const uint8_t *dst_mac,
                                   const uint8_t *src_ip,
                                   const uint8_t *dst_ip, int icmp_len) {
    int off = 0;
    memcpy(buf + off, dst_mac, 6);  off += 6;
    memcpy(buf + off, fake_gw_mac, 6);  off += 6;
    buf[off++] = 0x86; buf[off++] = 0xDD;
    buf[off++] = 0x60; buf[off++] = 0; buf[off++] = 0; buf[off++] = 0;
    buf[off++] = (icmp_len >> 8) & 0xFF; buf[off++] = icmp_len & 0xFF;
    buf[off++] = 58; buf[off++] = 255;  /* ICMPv6, hop limit 255 (NDP) */
    memcpy(buf + off, src_ip, 16);  off += 16;
    memcpy(buf + off, dst_ip, 16);  off += 16;
    return off;  /* == 54 */
}

/* Fake NDP: Router Solicitation -> Advertisement (SLAAC for fd00:4::/64),
 * Neighbor Solicitation for a gateway address -> Advertisement.
 * Returns 1 if handled. */
static void cyw43_fake_send_ra(const uint8_t *dst_ip,
                               const uint8_t *rep_dst_mac) {
    /* RA body 16 + src-ll 8 + prefix 32 + mtu 8 = 64 */
    uint8_t frame[CYW43_MAX_FRAME_SIZE];
    int off = cyw43_icmp6_frame_start(frame, rep_dst_mac, fake_gw_ip6_ll,
                                      dst_ip, 64);
    int io = off;
    frame[off++] = 134; frame[off++] = 0;     /* RA */
    frame[off++] = 0; frame[off++] = 0;       /* cksum later */
    frame[off++] = 64;                        /* cur hop limit */
    frame[off++] = 0;                         /* M/O flags */
    frame[off++] = 0x07; frame[off++] = 0x08; /* router lifetime 1800 */
    frame[off++] = 0; frame[off++] = 0;
    frame[off++] = 0; frame[off++] = 0;       /* reachable */
    frame[off++] = 0; frame[off++] = 0;
    frame[off++] = 0; frame[off++] = 0;       /* retrans */
    frame[off++] = 1; frame[off++] = 1;       /* src link-layer */
    memcpy(frame + off, fake_gw_mac, 6); off += 6;
    frame[off++] = 3; frame[off++] = 4;       /* prefix info */
    frame[off++] = 64;                        /* prefix len */
    frame[off++] = 0xC0;                      /* L + A (SLAAC) */
    frame[off++] = 0; frame[off++] = 1;
    frame[off++] = 0x51; frame[off++] = 0x80; /* valid 86400 */
    frame[off++] = 0; frame[off++] = 0;
    frame[off++] = 0x38; frame[off++] = 0x40; /* preferred 14400 */
    frame[off++] = 0; frame[off++] = 0;
    frame[off++] = 0; frame[off++] = 0;       /* reserved */
    memcpy(frame + off, fake_ip6_prefix, 8); off += 8;
    memset(frame + off, 0, 8); off += 8;
    frame[off++] = 5; frame[off++] = 1;       /* MTU */
    frame[off++] = 0; frame[off++] = 0;
    frame[off++] = 0; frame[off++] = 0x05;
    frame[off++] = 0xDC; frame[off++] = 0x00; /* 1500 */
    uint16_t cs = cyw43_icmp6_cksum(fake_gw_ip6_ll, dst_ip,
                                    frame + io, 64);
    frame[io + 2] = (cs >> 8) & 0xFF; frame[io + 3] = cs & 0xFF;
    cyw43_queue_rx_vnet(frame, off);
}

/* Periodic unsolicited RA (all-nodes multicast): guests whose stack
 * never sends RS (e.g. no timer pump) still learn the prefix via SLAAC.
 * Host-clocked; fake-net mode only (the real gateway sends its own). */
static uint64_t ndp_ra_next_ms = 0;
/* ND address-resolution wait window (wall ms, monotonic). Set to now+4s
 * whenever guest transmits an ICMPv6 Neighbor Solicitation; while active,
 * dual_core_step freezes WFE fast-forward so guest ND timers
 * (1s INCOMPLETE lifetime) can't outrun host-speed peer answers. */
uint64_t picoemu_nd_wait_until_ms = 0;
/* Snoop guest WLAN TX for ICMPv6 Neighbor Solicitations. Address
 * resolution is a wall-time race in the emulator: the peer/bridge
 * answers in wall ms, but WFE fast-forward can advance emulated time
 * seconds in the same span, letting nd6_tmr free the INCOMPLETE entry
 * before the solicited NA is processed (NA then drops: "no longer
 * care", queued UDP never flushes). Arming a 4s wait window makes the
 * fast-forward path freeze (host polls still run) until the NA arrives. */
static void picoemu_nd_snoop_tx(const uint8_t *eth, int eth_len) {
    if (eth_len < 14 + 40 + 8) return;
    if (eth[12] != 0x86 || eth[13] != 0xDD) return;  /* IPv6 */
    const uint8_t *ip6 = eth + 14;
    if ((ip6[0] >> 4) != 6 || ip6[6] != 58) return;  /* not ICMPv6 */
    if (ip6[40] != 135 || ip6[41] != 0) return;      /* NS, code 0 */
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    picoemu_nd_wait_until_ms =
        (uint64_t)ts.tv_sec * 1000u + (uint64_t)ts.tv_nsec / 1000000u + 4000;
}
void cyw43_ndp_ra_poll(void) {
    if (cyw43_no_fake_dhcp) return;
    if (cyw43.wifi_state != CYW43_WIFI_CONNECTED) return;
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    uint64_t now = (uint64_t)ts.tv_sec * 1000u + (uint64_t)ts.tv_nsec / 1000000u;
    if (now < ndp_ra_next_ms) return;
    ndp_ra_next_ms = now + 7000;
    uint8_t mcast_mac[6] = {0x33, 0x33, 0, 0, 0, 1};
    cyw43_fake_send_ra(fake_ip6_mcast_all, mcast_mac);
}

static int cyw43_handle_fake_icmp6(const uint8_t *eth_frame, int eth_len) {
    if (eth_len < 14 + 40 + 8) return 0;
    if (eth_frame[12] != 0x86 || eth_frame[13] != 0xDD) return 0;  /* IPv6 */
    const uint8_t *ip6 = eth_frame + 14;
    if ((ip6[0] >> 4) != 6) return 0;
    if (ip6[6] != 58) return 0;  /* not ICMPv6 */
    const uint8_t *ic = ip6 + 40;
    int icmp_len = eth_len - 14 - 40;
    uint8_t type = ic[0];

    uint8_t frame[CYW43_MAX_FRAME_SIZE];
    int off, io;

    if (type == 133) {  /* Router Solicitation -> Advertisement */
        const uint8_t *dst_ip = ip6 + 8;
        uint8_t mcast_mac[6] = {0x33, 0x33, 0, 0, 0, 1};
        const uint8_t *rep_dst_mac = eth_frame + 6;
        if (memcmp(ip6 + 8, fake_ip6_unspec, 16) == 0) {
            dst_ip = fake_ip6_mcast_all;
            rep_dst_mac = mcast_mac;
        }
        cyw43_fake_send_ra(dst_ip, rep_dst_mac);
        return 1;
    }

    if (type == 135 && icmp_len >= 28) {  /* Neighbor Solicitation */
        const uint8_t *tgt = ic + 8;
        const uint8_t *gw = NULL;
        if (memcmp(tgt, fake_gw_ip6_ll, 16) == 0) gw = fake_gw_ip6_ll;
        else if (memcmp(tgt, fake_gw_ip6_ula, 16) == 0) gw = fake_gw_ip6_ula;
        if (!gw) return 0;
        /* NA body 4 (hdr) + 4 (flags) + target 16 + tgt-ll 8 = 32, S+O */
        off = cyw43_icmp6_frame_start(frame, eth_frame + 6, gw, ip6 + 8, 32);
        io = off;
        frame[off++] = 136; frame[off++] = 0;     /* NA */
        frame[off++] = 0; frame[off++] = 0;       /* cksum later */
        frame[off++] = 0x60;                      /* S + O */
        frame[off++] = 0; frame[off++] = 0; frame[off++] = 0;
        memcpy(frame + off, tgt, 16); off += 16;
        frame[off++] = 2; frame[off++] = 1;       /* target link-layer */
        memcpy(frame + off, fake_gw_mac, 6); off += 6;
        uint16_t cs = cyw43_icmp6_cksum(gw, ip6 + 8, frame + io, 32);
        frame[io + 2] = (cs >> 8) & 0xFF; frame[io + 3] = cs & 0xFF;
        cyw43_queue_rx_vnet(frame, off);
        return 1;
    }
    return 0;
}

/* Returns 1 if this was a DHCP packet that we handled, 0 otherwise. */
static int cyw43_handle_dhcp(const uint8_t *eth_frame, int eth_len) {    if (eth_len < 14 + 20 + 8 + 240) return 0;
    /* IPv4 only */
    if (eth_frame[12] != 0x08 || eth_frame[13] != 0x00) return 0;

    const uint8_t *ip = eth_frame + 14;
    if ((ip[0] >> 4) != 4) return 0;
    int ip_hlen = (ip[0] & 0x0F) * 4;
    if (ip_hlen < 20 || ip_hlen > 60) return 0;  /* L47: validate IHL */
    if (ip[9] != 17) return 0;          /* not UDP */

    const uint8_t *udp = ip + ip_hlen;
    uint16_t src_port  = ((uint16_t)udp[0] << 8) | udp[1];
    uint16_t dst_port  = ((uint16_t)udp[2] << 8) | udp[3];
    if (src_port != 68 || dst_port != 67) return 0;

    const uint8_t *dhcp = udp + 8;
    int dhcp_len = eth_len - 14 - ip_hlen - 8;
    if (dhcp_len < 240) return 0;
    /* Verify magic cookie */
    if (dhcp[236] != 0x63 || dhcp[237] != 0x82 ||
        dhcp[238] != 0x53 || dhcp[239] != 0x63) return 0;

    /* Scan options for message type (opt 53) */
    uint8_t msg_type = 0;
    for (int i = 240; i < dhcp_len; ) {
        uint8_t opt = dhcp[i++];
        if (opt == 255) break;
        if (opt == 0) continue;
        if (i >= dhcp_len) break;
        uint8_t olen = dhcp[i++];
        if (opt == 53 && olen == 1 && i < dhcp_len)
            msg_type = dhcp[i];
        i += olen;
    }

    if (msg_type == 1) {        /* DISCOVER → OFFER */
        cyw43_send_dhcp_reply(eth_frame, eth_len, 2);
        return 1;
    } else if (msg_type == 3) { /* REQUEST → ACK */
        cyw43_send_dhcp_reply(eth_frame, eth_len, 5);
        return 1;
    }
    return 0;
}

/* ========================================================================
 * WLAN TX Processing (firmware -> CYW43)
 * ======================================================================== */

static void cyw43_wlan_tx_word(uint32_t val) {
    if (cyw43.wlan_tx_offset + 4 <= CYW43_WLAN_TX_BUF_SIZE) {
        cyw43.wlan_tx_buf[cyw43.wlan_tx_offset++] = (val >>  0) & 0xFF;
        cyw43.wlan_tx_buf[cyw43.wlan_tx_offset++] = (val >>  8) & 0xFF;
        cyw43.wlan_tx_buf[cyw43.wlan_tx_offset++] = (val >> 16) & 0xFF;
        cyw43.wlan_tx_buf[cyw43.wlan_tx_offset++] = (val >> 24) & 0xFF;
    }
}

static void cyw43_wlan_tx_complete(void) {
    int len = cyw43.wlan_tx_offset;
    if (len < 12) {
        cyw43.wlan_tx_offset = 0;
        return;
    }

    sdpcm_header_t *sdpcm = (sdpcm_header_t *)cyw43.wlan_tx_buf;
    cyw43.last_fw_seq = sdpcm->sequence;

    uint8_t channel = sdpcm->channel_and_flags & 0x0F;

    if (CYW43_DBG)
        fprintf(stderr, "[CYW43] WLAN TX: size=%d channel=%d seq=%d\n",
                sdpcm->size, channel, sdpcm->sequence);

    switch (channel) {
    case SDPCM_CONTROL_CHANNEL:
        cyw43_handle_ioctl(cyw43.wlan_tx_buf, len);
        break;

    case SDPCM_DATA_CHANNEL: {
        /* Extract Ethernet frame: skip SDPCM(12) + pad(2) + BDC(4+extra) bytes */
        if (len > 18) {
            int eth_offset = 18;
            bdc_header_t *bdc = (bdc_header_t *)(cyw43.wlan_tx_buf + 14);
            eth_offset += bdc->data_offset * 4;

            int eth_len = len - eth_offset;
            if (eth_len > 0) {
                const uint8_t *eth = cyw43.wlan_tx_buf + eth_offset;
                picoemu_nd_snoop_tx(eth, eth_len);
                /* Fake DHCP/DNS+ICMP (+NDP) unless -nodhcp (gateway provides them). */
                if (!cyw43_no_fake_dhcp &&
                    (cyw43_handle_dhcp(eth, eth_len) ||
                     cyw43_handle_fake_dns(eth, eth_len) ||
                     cyw43_handle_fake_arp(eth, eth_len) ||
                     cyw43_handle_fake_icmp(eth, eth_len) ||
                     cyw43_handle_fake_icmp6(eth, eth_len))) {
                    /* Handled by fake server. */
                } else {
                    /* Real uplink: vnet bus (gateway/peer/TAP) ... */
                    if (vnet.enabled && cyw43.vnet_port >= 0)
                        vnet_tx_frame(cyw43.vnet_port, eth, eth_len);
                    /* ... and legacy TAP socket if open. */
                    if (cyw43.tap_fd >= 0) {
                        tapif_write(cyw43.tap_fd, eth, eth_len);
                        if (CYW43_DBG)
                            fprintf(stderr, "[CYW43] TAP TX: %d bytes\n", eth_len);
                    }
                }
            }
        }
        break;
    }

    default:
        if (cpu.debug_enabled)
            fprintf(stderr, "[CYW43] WLAN TX unknown channel %d\n", channel);
        break;
    }

    cyw43.wlan_tx_offset = 0;
}

/* Forward declarations for PIO gSPI state (defined in PIO section below) */
static int pio_init_swap_remaining;
static int pio_cmd_is_swap;

/* Forward declarations for backplane core wrapper state */
static uint8_t cyw43_wlan_resetctrl;
static uint8_t cyw43_wlan_ioctrl;
static uint8_t cyw43_socram_resetctrl;
static uint8_t cyw43_socram_ioctrl;

/* ========================================================================
 * Init / Reset
 * ======================================================================== */

void cyw43_init(void) {
    /* vnet_port has no valid zero state (0 is a live port); the BSS
     * zero must become -1 exactly once — reboot preserves the port. */
    static int booted = 0;
    if (!booted) { cyw43.vnet_port = -1; booted = 1; }
    cyw43_reset();

    /* Default fake APs for testing. All in-tree WiFi guests join
     * "Pico-emuNet" (sources vendored: test-firmware/rvwifi/,
     * test-firmware/arduino/webping/, test-firmware/arduino/websrv/),
     * so no legacy alias is needed. Three APs total: scans report n=3. */
    cyw43_add_scan_result_ex("Pico-emuNet", -45, 6, 3, "testpassword");
    cyw43_add_scan_result_ex("PicoTestAP", -60, 1, 3, "testpassword");
    cyw43_add_scan_result("OpenNetwork", -70, 11, 0);
    bt_bond_ensure_env();
}

void cyw43_reset(void) {
    int saved_enabled = cyw43.enabled;
    int saved_tap_fd = cyw43.tap_fd;
    int saved_vnet_port = cyw43.vnet_port;
    char saved_tap_name[32];
    memcpy(saved_tap_name, cyw43.tap_name, sizeof(saved_tap_name));

    memset(&cyw43, 0, sizeof(cyw43_state_t));

    /* NOTE: cyw43.bt_ram / bt_h2b_out / bt_b2h_in / bt_int_status are
     * inside the memset region, so H2B/B2H rings + index shadows reset
     * here too (unit probes rely on a clean ring after cyw43_init). */

    cyw43.enabled = saved_enabled;
    cyw43.tap_fd = saved_tap_fd;
    cyw43.vnet_port = saved_vnet_port;
    memcpy(cyw43.tap_name, saved_tap_name, sizeof(cyw43.tap_name));

    memcpy(cyw43.mac_addr, default_mac, 6);
    if (has_preset_mac)
        memcpy(cyw43.mac_addr, preset_mac, 6);
    memcpy(cyw43.bt_local_addr, cyw43.mac_addr, 6);
    snprintf(cyw43.country, sizeof(cyw43.country), "XX");
    cyw43.wifi_state = CYW43_WIFI_OFF;
    cyw43.chipclkcsr = CYW43_HT_AVAIL | CYW43_ALP_AVAIL;
    cyw43.sleepcsr = 0x03;  /* KSO_SET | DEVICE_ON */
    cyw43.connect_pending_id = -1;  /* no join in flight */
    cyw43.connect_pending_fail = 0;
    cyw43.pio_num = -1;
    cyw43.pio_sm = -1;
    pio_init_swap_remaining = 2;  /* First 2 commands use SWAP32 encoding */
    pio_cmd_is_swap = 0;

    bt_classic_reset_state();  /* BR/EDR responder state is file-static */
    /* Core wrappers start in reset (RESETCTRL=1 = AIRC_RESET) */
    cyw43_wlan_resetctrl = CYW43_AIRC_RESET;
    cyw43_wlan_ioctrl = 0;
    cyw43_socram_resetctrl = CYW43_AIRC_RESET;
    cyw43_socram_ioctrl = 0;
}

int cyw43_is_wifi_gpio(uint32_t gpio) {
    return cyw43.enabled && (gpio == WL_CS || gpio == WL_CLK || gpio == WL_DIO);
}

/* ========================================================================
 * TAP Bridge
 * ======================================================================== */

int cyw43_tap_open(const char *name) {
    cyw43.tap_fd = tapif_open(name);
    if (cyw43.tap_fd >= 0) {
        snprintf(cyw43.tap_name, sizeof(cyw43.tap_name), "%s", name);
        fprintf(stderr, "[CYW43] TAP bridge enabled on '%s'\n", name);
    }
    return cyw43.tap_fd;
}

void cyw43_tap_close(void) {
    if (cyw43.tap_fd >= 0) {
        tapif_close(cyw43.tap_fd);
        cyw43.tap_fd = -1;
    }
}

void cyw43_tap_poll(void) {
    if (cyw43.tap_fd < 0) return;
    if (cyw43.wifi_state != CYW43_WIFI_CONNECTED) return;

    /* Read Ethernet frames from TAP and queue for firmware.
     * L46: drain a burst per poll (like vnet's 16) to avoid backpressure. */
    uint8_t eth_buf[1522];  /* Max Ethernet frame + VLAN headroom */
    for (int burst = 0; burst < 16; burst++) {
        int n = tapif_read(cyw43.tap_fd, eth_buf, (int)sizeof(eth_buf));
        if (n > 0) {
            cyw43_queue_rx_vnet(eth_buf, n);
            if (cpu.debug_enabled)
                fprintf(stderr, "[CYW43] TAP RX: %d bytes queued\n", n);
        } else {
            if (n < 0) {
                /* Persistent error — close TAP to avoid spin-polling a dead fd */
                fprintf(stderr, "[CYW43] TAP read error, closing interface\n");
                tapif_close(cyw43.tap_fd);
                cyw43.tap_fd = -1;
            }
            break;
        }
    }
}

/* ========================================================================
 * Bus Register Access (Function 0)
 * ======================================================================== */

static uint32_t cyw43_bus_read(uint32_t addr) {
    switch (addr & 0xFF) {
    case 0x00: /* SPI_BUS_CONTROL */
        return cyw43.bus_ctrl;
    case 0x04: /* SPI_INTERRUPT_REGISTER - F2_PACKET_AVAILABLE=0x20 when a
                 * WLAN frame is queued. BT events do NOT live here: the BT
                 * driver reads them via the windowed SDIO_INT_STATUS word
                 * (0x18002020, func=1 addr=0x0A020), which carries FC_CHANGE
                 * while B2H bytes wait. OR-ing 0x20 for BT here fakes an
                 * F2 WLAN packet: sdpcm_poll passes its F2 gate, reads a
                 * zero WLAN frame and returns -1, and the BT poll that
                 * follows in cyw43_poll_func never runs again once the BT
                 * stack stops re-scheduling it — Reset CC sits queued
                 * (in=12 out=0) with 0x1001+ never issued. */
    {
        uint32_t val = cyw43.bus_int;
        if (rx_queue_count() > 0)
            val |= CYW43_BUS_INT_F2_PKT_AVAIL;  /* = 0x20 = F2_PACKET_AVAILABLE */
        if (cpu.debug_enabled)
            fprintf(stderr, "[CYW43] INT_REG read: 0x%02X (q=%d)\n", val, rx_queue_count());
        return val;
    }
    case 0x08: /* SPI_STATUS_REGISTER - F2_RX_READY + packet info */
    {
        /* F2 (WLAN) is always ready in our emulation */
        uint32_t val = SPI_STATUS_F2_RX_READY;
        cyw43_rx_frame_t *f = rx_queue_peek();
        if (f && f->len > 0) {
            val |= SPI_STATUS_F2_PKT_AVAILABLE;
            val |= ((uint32_t)(f->len & 0x7FF)) << SPI_STATUS_F2_PKT_LEN_SHIFT;
        }
        if (cpu.debug_enabled)
            fprintf(stderr, "[CYW43] STATUS_REG read: 0x%08X (q=%d)\n", val, rx_queue_count());
        return val;
    }
    case 0x14: /* SPI_READ_TEST_REGISTER = FEEDBEAD */
        return 0xFEEDBEAD;
    case 0x18:
        return cyw43.bus_test_reg;
    default:
        if (cpu.debug_enabled)
            fprintf(stderr, "[CYW43] Bus read unknown reg 0x%02X\n", addr & 0xFF);
        return 0;
    }
}

static void cyw43_bus_write(uint32_t addr, uint32_t val) {
    switch (addr & 0xFF) {
    case CYW43_REG_BUS_CTRL:
        cyw43.bus_ctrl = val;
        if (cpu.debug_enabled)
            fprintf(stderr, "[CYW43] Bus ctrl = 0x%08X\n", val);
        break;
    case CYW43_REG_BUS_INTERRUPT:
        cyw43.bus_int &= ~val;  /* W1C */
        break;
    case CYW43_REG_BUS_INTMASK:
        cyw43.bus_intmask = val;
        break;
    case CYW43_REG_BUS_TEST:
        cyw43.bus_test_reg = val;
        if (cpu.debug_enabled)
            fprintf(stderr, "[CYW43] Test reg = 0x%08X\n", val);
        break;
    default:
        if (cpu.debug_enabled)
            fprintf(stderr, "[CYW43] Bus write unknown reg 0x%02X = 0x%08X\n",
                    addr & 0xFF, val);
        break;
    }
}

/* ========================================================================
 * BT HCI (shared-bus circular buffers in BT RAM)
 *
 * Layout (offsets from CYW43_BT_RAM_BASE): H2B data [0,0x1000),
 * B2H data [0x1000,0x2000), indices H2B_IN +0x2000, H2B_OUT +0x2004,
 * B2H_IN +0x2008, B2H_OUT +0x200C. Packets are [len_lo,len_hi,0,type]
 * + payload, padded to 4. The host writes H2B_IN after appending
 * commands; we answer synchronously (responses are already queued when
 * the host reads back), so no IRQ emulation is needed for bring-up.
 *
 * HCI FORWARDING (-bt-hci <sock>): instead of the internal responder,
 * guest H2B packets go out as H4 ([type]+payload, u32-LE-length-framed)
 * over a unix socket to a host controller (Bumble virtual controller
 * or BlueZ adapter via a bridge), and socket input is queued into the
 * B2H ring. picoemu listens; the bridge connects. Up to 8 outbound
 * packets are stashed pre-connect and flushed on accept.
 * ======================================================================== */
static char bt_hci_sock_path[256];
static int bt_hci_listen_fd = -1;
static int bt_hci_fd = -1;
static uint8_t bt_hci_pend[8][1088];
static uint16_t bt_hci_pend_len[8];
static int bt_hci_pend_count = 0;
static uint8_t bt_hci_rxbuf[2048];
static int bt_hci_rxlen = 0;

/* JS/WASM uplink (no sockets in the browser): H4 ring drained by the
 * embedder via cyw43_bt_hci_js_pop, fed via cyw43_bt_hci_js_push. */
static int bt_hci_js_mode = 0;
static uint8_t bt_hci_js_tx[8][1088];
static uint16_t bt_hci_js_tx_len[8];
static int bt_hci_js_tx_head = 0, bt_hci_js_tx_tail = 0;

void cyw43_bt_hci_js_enable(int on) {
    bt_hci_js_mode = on ? 1 : 0;
    if (!on)
        bt_hci_js_tx_head = bt_hci_js_tx_tail = 0;
}

/* Drain one outbound H4 packet ([type]+payload) into out[]. Returns its
 * length, 0 when empty, -1 when it doesn't fit (retry bigger). */
int cyw43_bt_hci_js_pop(uint8_t *out, int maxlen) {
    if (bt_hci_js_tx_head == bt_hci_js_tx_tail) return 0;
    int len = bt_hci_js_tx_len[bt_hci_js_tx_tail];
    if (!out || len > maxlen) return -1;
    memcpy(out, bt_hci_js_tx[bt_hci_js_tx_tail], (size_t)len);
    bt_hci_js_tx_tail = (bt_hci_js_tx_tail + 1) % 8;
    return len;
}

/* External-central GATT bridge (browser JS H4 uplink). A real controller
 * (Bumble/RootCanal) drives the ATT client: its LE Connection Complete and
 * ACL/ATT packets are served by our proven host-side GATT DB, with the H4
 * ACL replies sent straight back to the JS TX ring. This is the same DB the
 * guest reads via the internal GATT loopback cell. */
static int bt_gatt_external_mode = 0;

/* Inject one inbound H4 packet ([type]+payload) into the B2H ring. */
void cyw43_bt_hci_js_push(const uint8_t *h4, int h4len) {
    if (!h4 || h4len < 2 || h4len > 1084) return;
    if (bt_hci_js_mode) {
        /* H4 type 4 = event. LE Meta (0x3E) subevent 0x01 is LE Connection
         * Complete: [3E][len][01][status][handle lo/hi][role][addr type][MAC]. */
        if (h4[0] == 0x04 && h4len >= 15 && h4[1] == 0x3E &&
            h4[3] == 0x01 && h4[4] == 0x00) {
            uint16_t handle = (uint16_t)(h4[5] | (h4[6] << 8));
            const uint8_t *peer = h4 + 9;
            bt_gatt_link_up_ex(peer, h4len >= 9 ? h4[8] : 0, h4len >= 9);
            int li = bt_gatt_link_by_peer(peer);
            if (li >= 0) {
                bt_gatt_links[li].handle = handle & 0x0FFF;
                bt_gatt_external_mode = 1;
            }
        }
        /* H4 type 2 = ACL from the controller: [handle lo/hi][acl len][l2 len]
         * [CID lo/hi][ATT...]. Serve CID 4 ATT requests from the GATT DB;
         * bt_gatt_send_acl() routes the reply back to the JS ring in
         * external mode. */
        if (h4[0] == 0x02 && bt_gatt_external_mode && h4len >= 10) {
            uint16_t handle = (uint16_t)(h4[1] | ((h4[2] & 0x0F) << 8));
            int li = bt_gatt_link_by_handle(handle);
            int cid = h4[7] | (h4[8] << 8);
            if (li >= 0 && cid == 4 && h4[9] >= 0x02) {
                bt_gatt_handle_room_att_on(li, h4 + 9, h4len - 9, NULL);
                return;  /* consumed: reply went to the JS H4 TX ring */
            }
            if (li >= 0 && cid == 6 && h4len >= 9) {
                bt_smp_handle_on(li, h4 + 9, h4len - 9);
                return;  /* CID 6 consumed internally (JS mode: replies on H4 ring) */
            }
        }
    }
    cyw43_bt_queue_hci(h4[0], h4 + 1, h4len - 1);
}

void cyw43_bt_hci_attach(const char *path) {
    if (!path || !path[0]) return;
    strncpy(bt_hci_sock_path, path, sizeof(bt_hci_sock_path) - 1);
    bt_hci_sock_path[sizeof(bt_hci_sock_path) - 1] = '\0';
}

static void bt_hci_set_nonblock(int fd) {
    int fl = fcntl(fd, F_GETFL, 0);
    if (fl != -1)
        fcntl(fd, F_SETFL, fl | O_NONBLOCK);
}

/* Write one framed H4 packet to the forwarder (1 = sent/stashed). */
static int bt_hci_forward(const uint8_t *h4, int h4len) {
    if (bt_hci_sock_path[0] == '\0') return 0;
    if (h4len < 1 || h4len > 1084) return 0;
    if (bt_hci_fd < 0) {
        /* No bridge yet: stash for post-accept flush (drop-new if full). */
        if (bt_hci_pend_count < 8) {
            memcpy(bt_hci_pend[bt_hci_pend_count], h4, (size_t)h4len);
            bt_hci_pend_len[bt_hci_pend_count] = (uint16_t)h4len;
            bt_hci_pend_count++;
            return 1;
        }
        return 0;
    }
    uint8_t hdr[4];
    uint32_t L = (uint32_t)h4len;
    hdr[0] = L & 0xFF; hdr[1] = (L >> 8) & 0xFF;
    hdr[2] = (L >> 16) & 0xFF; hdr[3] = (L >> 24) & 0xFF;
    /* Non-blocking best-effort: short writes are dropped (guest stacks
     * retry commands; events/ACL from a stalled bridge are expendable). */
    if (write(bt_hci_fd, hdr, 4) != 4) return 0;
    size_t off = 0;
    while (off < (size_t)h4len) {
        ssize_t n = write(bt_hci_fd, h4 + off, (size_t)h4len - off);
        if (n <= 0) {
            if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) return 0;
            close(bt_hci_fd);
            bt_hci_fd = -1;
            return 0;
        }
        off += (size_t)n;
    }
    return 1;
}

/* Periodic pump: listen/accept + drain inbound H4 into the B2H ring. */
void cyw43_bt_hci_bridge_poll(void) {
#ifdef __EMSCRIPTEN__
    /* No unix sockets in the browser: the JS H4 ring (bt_hci_js_mode,
     * --ble-hci in cli.js / connectBleHci in index.html) is the bridge.
     * Inbound H4 is already queued by cyw43_bt_hci_js_push; nothing to
     * listen/accept/drain here. */
    return;
#else
    if (bt_hci_sock_path[0] == '\0') return;
    if (bt_hci_listen_fd < 0 && bt_hci_fd < 0) {
        int lfd = socket(AF_UNIX, SOCK_STREAM, 0);
        if (lfd >= 0) {
            struct sockaddr_un addr;
            memset(&addr, 0, sizeof(addr));
            addr.sun_family = AF_UNIX;
            strncpy(addr.sun_path, bt_hci_sock_path,
                    sizeof(addr.sun_path) - 1);
            if (bind(lfd, (struct sockaddr *)&addr, sizeof(addr)) == 0 &&
                listen(lfd, 1) == 0) {
                bt_hci_set_nonblock(lfd);
                bt_hci_listen_fd = lfd;
                if (CYW43_DBG)
                    fprintf(stderr, "[CYW43] BT HCI forward: listening on %s\n",
                            bt_hci_sock_path);
            } else {
                close(lfd);
            }
        }
        if (bt_hci_listen_fd < 0) return;
    }
    if (bt_hci_fd < 0 && bt_hci_listen_fd >= 0) {
        int cfd = accept(bt_hci_listen_fd, NULL, NULL);
        if (cfd >= 0) {
            bt_hci_set_nonblock(cfd);
            bt_hci_fd = cfd;
            if (CYW43_DBG)
                fprintf(stderr, "[CYW43] BT HCI forward: bridge connected\n");
            /* Flush pre-connect backlog in order. */
            for (int i = 0; i < bt_hci_pend_count; i++) {
                uint8_t hdr[4];
                uint32_t L = bt_hci_pend_len[i];
                hdr[0] = L & 0xFF; hdr[1] = (L >> 8) & 0xFF;
                hdr[2] = (L >> 16) & 0xFF; hdr[3] = (L >> 24) & 0xFF;
                if (write(bt_hci_fd, hdr, 4) != 4) break;
                size_t off = 0;
                int ok = 1;
                while (off < L) {
                    ssize_t n = write(bt_hci_fd, bt_hci_pend[i] + off, L - off);
                    if (n <= 0) { ok = 0; break; }
                    off += (size_t)n;
                }
                if (!ok) break;
            }
            bt_hci_pend_count = 0;
        }
    }
    if (bt_hci_fd < 0) return;
    bt_hci_drain();
#endif
}

/* Read available socket bytes, queue complete H4 packets into B2H.
 * Returns packets queued (-1 if the bridge went away). Loops until
 * EAGAIN so a burst of replies (e.g. 8 back-to-back CCs) is fully
 * drained in one poll instead of one packet per host-poll tick. */
static int bt_hci_drain(void) {
    if (bt_hci_fd < 0) return -1;
    int queued = 0;
    for (;;) {
        ssize_t n = read(bt_hci_fd, bt_hci_rxbuf + bt_hci_rxlen,
                         sizeof(bt_hci_rxbuf) - (size_t)bt_hci_rxlen);
        if (n == 0) {
            if (CYW43_DBG)
                fprintf(stderr, "[CYW43] BT HCI forward: bridge gone\n");
            close(bt_hci_fd);
            bt_hci_fd = -1;
            bt_hci_rxlen = 0;
            return -1;
        }
        if (n < 0) {
            if (errno != EAGAIN && errno != EWOULDBLOCK) {
                close(bt_hci_fd);
                bt_hci_fd = -1;
                bt_hci_rxlen = 0;
                return -1;
            }
            return queued;
        }
        bt_hci_rxlen += (int)n;
        /* Extract framed H4 packets: [u32 LE len][type+payload]. */
        while (bt_hci_rxlen >= 4) {
            uint32_t L = (uint32_t)bt_hci_rxbuf[0] |
                         ((uint32_t)bt_hci_rxbuf[1] << 8) |
                         ((uint32_t)bt_hci_rxbuf[2] << 16) |
                         ((uint32_t)bt_hci_rxbuf[3] << 24);
            if (L < 1 || L > 1084) {  /* desync: drop everything */
                bt_hci_rxlen = 0;
                return queued;
            }
            if (bt_hci_rxlen < 4 + (int)L) break;  /* incomplete: read more */
            cyw43_bt_queue_hci(bt_hci_rxbuf[4], bt_hci_rxbuf + 5, (int)L - 1);
            queued++;
            int total = 4 + (int)L;
            if (bt_hci_rxlen > total)
                memmove(bt_hci_rxbuf, bt_hci_rxbuf + total,
                        (size_t)(bt_hci_rxlen - total));
            bt_hci_rxlen -= total;
        }
    }
}

/* Forward one H4 packet and, for HCI commands, wait briefly (wall time)
 * for the controller's reply so it lands synchronously like the internal
 * responder's. Guest clocks can otherwise outrun real controllers and
 * time out before answers arrive. */
static void bt_hci_forward_sync(const uint8_t *h4, int h4len) {
    bt_hci_forward(h4, h4len);
    if (h4len < 1 || h4[0] != 0x01 || bt_hci_fd < 0) return;
    for (int i = 0; i < 40; i++) {
        struct pollfd pfd;
        pfd.fd = bt_hci_fd;
        pfd.events = POLLIN;
        pfd.revents = 0;
        int r = poll(&pfd, 1, 10);
        if (r < 0) return;
        if (r == 0) continue;
        if (bt_hci_drain() != 0) return;  /* got ≥1 (or bridge gone) */
    }
}

/* Forward one ring-side HCI packet (payload WITHOUT the H4 type byte)
 * with an explicit type, used when the internal command responder must
 * defer to the external controller (e.g. LE_Create_Connection). */
static void bt_hci_forward_sync_ext(const uint8_t *payload, int paylen,
                                    uint8_t type) {
    uint8_t h4[264 + 1];
    int n = paylen > 264 ? 264 : paylen;
    h4[0] = type;
    for (int i = 0; i < n; i++) h4[1 + i] = payload[i];
    bt_hci_forward(h4, 1 + n);
    if (type != 0x01 || bt_hci_fd < 0) return;
    for (int i = 0; i < 40; i++) {
        struct pollfd pfd;
        pfd.fd = bt_hci_fd;
        pfd.events = POLLIN;
        pfd.revents = 0;
        int r = poll(&pfd, 1, 10);
        if (r < 0) return;
        if (r == 0) continue;
        if (bt_hci_drain() != 0) return;
    }
}
static uint32_t bt_ram_rd32(uint32_t off) {
    return (uint32_t)cyw43.bt_ram[off] |
           ((uint32_t)cyw43.bt_ram[off + 1] << 8) |
           ((uint32_t)cyw43.bt_ram[off + 2] << 16) |
           ((uint32_t)cyw43.bt_ram[off + 3] << 24);
}

static void bt_ram_wr32(uint32_t off, uint32_t v) {
    cyw43.bt_ram[off] = v & 0xFF;
    cyw43.bt_ram[off + 1] = (v >> 8) & 0xFF;
    cyw43.bt_ram[off + 2] = (v >> 16) & 0xFF;
    cyw43.bt_ram[off + 3] = (v >> 24) & 0xFF;
}

/* Append a packet to the BT->host ring and flag FC_CHANGE. Payload
 * EXCLUDES the H4 type byte (the ring header carries it in hdr[3],
 * mirroring the host->BT direction); pass it separately. */
static void cyw43_bt_queue_hci(uint8_t pkt_type, const uint8_t *payload,
                               int paylen) {
    int pktlen = 4 + ((paylen + 3) & ~3);
    uint32_t pos = cyw43.bt_b2h_in & 0xFFF;
    uint8_t hdr[4] = { paylen & 0xFF, (paylen >> 8) & 0xFF, 0x00, pkt_type };
    for (int i = 0; i < 4; i++)
        cyw43.bt_ram[0x1000 + ((pos + i) & 0xFFF)] = hdr[i];
    for (int i = 0; i < paylen; i++)
        cyw43.bt_ram[0x1000 + ((pos + 4 + i) & 0xFFF)] = payload[i];
    for (int i = 4 + paylen; i < pktlen; i++)
        cyw43.bt_ram[0x1000 + ((pos + i) & 0xFFF)] = 0;
    cyw43.bt_b2h_in = (cyw43.bt_b2h_in + (uint32_t)pktlen) & 0xFFF;
    bt_ram_wr32(0x2008, cyw43.bt_b2h_in);
    cyw43.bt_int_status |= CYW43_BT_FC_CHANGE;
    cyw43.bt_wake_pending = 1;  /* edge: (re)assert the shared wake line */
    if (CYW43_DBG)
        fprintf(stderr, "[CYW43] BT B2H queued type=%u paylen=%d in=%u out=%u\n",
                pkt_type, paylen, cyw43.bt_b2h_in,
                (unsigned)(bt_ram_rd32(0x200C) & 0xFFF));
    cyw43_update_irq();  /* shared wake line for BT too */
}

static void cyw43_bt_cmd_complete_st(uint16_t opcode, uint8_t status,
                                     const uint8_t *params, int plen) {
    uint8_t ev[80];
    if (plen > 71) plen = 71;
    ev[0] = 0x0E; ev[1] = (uint8_t)(4 + plen); ev[2] = 0x01;
    ev[3] = opcode & 0xFF; ev[4] = (opcode >> 8) & 0xFF; ev[5] = status;
    for (int i = 0; i < plen; i++) ev[6 + i] = params[i];
    cyw43_bt_queue_hci(0x04, ev, 6 + plen);
}

/* HCI Command Status event (0x0F): [status][ncmd=1][opcode] — the ack
 * for commands whose completion is reported by a later event (the
 * synchronous-connection setup family: Vol 4 Part E 7.1.26/7.1.27
 * Setup/Accept Synchronous, 7.1.45/7.1.46 Enhanced forms, all
 * "shall send HCI_Command_Status", Return parameters: None). Used
 * for both the accepted path (status 0, setup pending) and immediate
 * rejections (status = error, no completion event follows). */
static void cyw43_bt_cmd_status(uint16_t opcode, uint8_t status) {
    uint8_t ev[6];
    ev[0] = 0x0F; ev[1] = 4; ev[2] = status; ev[3] = 0x01;
    ev[4] = opcode & 0xFF; ev[5] = (opcode >> 8) & 0xFF;
    cyw43_bt_queue_hci(0x04, ev, 6);
}

static void cyw43_bt_cmd_complete(uint16_t opcode, const uint8_t *params,
                                  int plen) {
    /* HCI Event packet WITHOUT the H4 type byte: [0E, len, ncmd,
     * opcode_lo, opcode_hi, status, params...]; len covers ncmd (1) +
     * opcode (2) + status/params (1+plen). Buffer sized for the 64B
     * supported-commands mask (6 + 64 = 70). */
    uint8_t ev[80];
    if (plen > 72) plen = 72;
    ev[0] = 0x0E; ev[1] = (uint8_t)(4 + plen); ev[2] = 0x01;
    ev[3] = opcode & 0xFF; ev[4] = (opcode >> 8) & 0xFF; ev[5] = 0x00;
    for (int i = 0; i < plen; i++) ev[6 + i] = params[i];
    cyw43_bt_queue_hci(0x04, ev, 6 + plen);
}

/* Broadcast our ADV payload to the vnet room (ethertype 0x88B5) so
 * scanning peers can synthesize LE Advertising Reports. */
static void cyw43_bt_adv_announce(void) {
    if (CYW43_DBG)
        fprintf(stderr, "[CYW43] BT ADV enabled (%dB)\n", cyw43.bt_adv_data_len);
    if (!vnet.enabled || cyw43.vnet_port < 0)
        return;
    /* Extended advertising data (up to 251B) rides the same room frame:
     * legacy peers clamp dlen to 31, extended scanners get the whole
     * payload. */
    int dlen = cyw43.bt_adv_data_len;
    const uint8_t *data = cyw43.bt_adv_data;
    if (cyw43.bt_ext_adv_enabled && cyw43.bt_ext_adv_len > 31) {
        dlen = cyw43.bt_ext_adv_len;
        data = cyw43.bt_ext_adv_data;
    }
    if (dlen > 251) dlen = 251;
    uint8_t f[14 + 6 + 1 + 251];
    memset(f, 0xFF, 6);
    memcpy(f + 6, cyw43.bt_local_addr, 6);
    f[12] = 0x88; f[13] = 0xB5;
    memcpy(f + 14, cyw43.bt_local_addr, 6);
    f[20] = (uint8_t)dlen;
    memcpy(f + 21, data, (size_t)dlen);
    vnet_tx_frame(cyw43.vnet_port, f, 14 + 6 + 1 + dlen);
}

/* Periodic ADV beacon while advertising (real advertisers repeat theirs;
 * also heals races where a peer attaches after the enable announce). */
static uint64_t bt_adv_next_ms = 0;
static uint64_t cyw43_now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000u + (uint64_t)ts.tv_nsec / 1000000u;
}
void cyw43_bt_beacon_poll(void) {
    bt_classic_power_poll_from_wall();  /* BR sniff/hold/park anchors */
    if (!cyw43.bt_adv_enabled) return;
    if (!vnet.enabled || cyw43.vnet_port < 0) return;
    uint64_t now = cyw43_now_ms();
    if (now < bt_adv_next_ms) return;
    bt_adv_next_ms = now + 2000; /* every 2s wall */
    cyw43_bt_adv_announce();
}

/* ---- Minimal internal GATT/ATT link layer (no external controller).
 * MicroPython's btstack keeps the whole ATT DB host-side; the ONLY thing a
 * central needs from the controller is an LE-U ACL data path: HCI ACL
 * packets both ways + connection lifecycle events. We model one virtual
 * central:
 *  - vnet ethertype 0x88B6 carries LE link frames between instances
 *    (CONNECT_REQ / ATT request / ATT response / DISCONNECT),
 *  - guest side raises LE Connection Complete (0x3E/0x01) on accept and
 *    delivers inbound ATT as HCI ACL (type 0x02, L2CAP CID 4),
 *  - guest->controller ATT responses go out as HCI ACL, translated back
 *    onto the room bus.
 * ATT served from a tiny static DB (GAP 0x1800/device-name 0x2A00
 * "Pico-emu", GATT 0x1801/service-changed, plus RW scratch for handles
 * MP registers): MTU exchange, Read Req/Blob, Write Req/Cmd, Find Info,
 * Read-By-Type/Group. Enough for gatts_register_services + gatts_write +
 * gap_advertise E2E between two instances.
 * STATE LIVES HERE (file-static): cyw43_state_t is memset-zeroed on
 * reset, so per-link/DB state must NOT live there. */
#define CYW43_BT_ATT_MTU_DEFAULT 23
#define CYW43_BT_GATT_HANDLE_BASE 0x0010
/* Legacy single-link mirror (link 0 fast path). The multi-link table
 * below is authoritative; this stays in sync via bt_gatt_sync_link0(). */
static struct {
    int active;
    uint16_t handle;
    uint8_t peer[6];
} bt_gatt_link;
/* ATT attribute row. CCCD rows (uuid 0x2902) gate server-initiated
 * Handle-Value Notifications/Indications per bonded central. `guest` marks
 * a row registered through the guest-DB bridge (WASM export or the guest's
 * vendor HCI command) — bt_gatt_db_reset() preserves those rows so a LE
 * (re)connect never silently drops the guest's table. */
typedef struct {
    uint16_t handle;
    uint16_t uuid;          /* 16-bit UUID (0 when uuid128 is used) */
    uint8_t uuid128[16];    /* all-zero = 16-bit UUID row */
    uint8_t props;
    uint8_t value[BT_GATT_MAX_VALUE];
    uint8_t vlen;
    uint8_t guest;
} bt_gatt_attr_t;
static bt_gatt_attr_t bt_gatt_attrs[BT_GATT_MAX_ATTRS];
static int bt_gatt_nattrs;
static uint16_t bt_gatt_next_handle;
/* Multi-link: up to 4 concurrent virtual LE-U links. Link 0 is the
 * loopback/default (HCI handle 0x0042); peer links allocate 0x0043+.
 * The ATT DB is shared; per-link state (CCCD arm, MTU, indication
 * outstanding, long-write staging, notify slot) is per-link so two
 * centrals don't clobber each other. The legacy single-link statics
 * (bt_gatt_link etc.) mirror link 0 for the existing fast paths.
 * (struct + storage defined once here; the room-RX path above only
 * holds extern fwd declarations.) */
struct bt_gatt_link_state bt_gatt_links[BT_GATT_MAX_LINKS];
/* Link-table helpers: find by peer MAC / by HCI handle / free slot. */
static int bt_gatt_link_by_peer(const uint8_t *peer) {
    for (int i = 0; i < BT_GATT_MAX_LINKS; i++)
        if (bt_gatt_links[i].active && !memcmp(bt_gatt_links[i].peer, peer, 6))
            return i;
    return -1;
}
static int bt_gatt_link_by_handle(uint16_t h) {
    for (int i = 0; i < BT_GATT_MAX_LINKS; i++)
        if (bt_gatt_links[i].active && bt_gatt_links[i].handle == h)
            return i;
    return -1;
}
static int bt_gatt_link_alloc(const uint8_t *peer) {
    int old = bt_gatt_link_by_peer(peer);
    if (old >= 0) return old;
    for (int i = 0; i < BT_GATT_MAX_LINKS; i++)
        if (!bt_gatt_links[i].active) {
            /* Host-configured pairing material (passcode, OOB data)
             * survives link allocation like a configured identity. */
            uint32_t pc = bt_gatt_links[i].smp_passcode;
            int have = bt_gatt_links[i].smp_have_passcode;
            uint8_t oob_r[16], peer_oob_r[16], peer_oob_c[16], oob_tk[16];
            int oob_r_set = bt_gatt_links[i].smp_oob_random_set;
            int peer_oob_set = bt_gatt_links[i].smp_peer_oob_set;
            int peer_oob_c_set = bt_gatt_links[i].smp_peer_oob_cfm_set;
            int oob_tk_set = bt_gatt_links[i].smp_oob_tk_set;
            memcpy(oob_r, bt_gatt_links[i].smp_oob_random, 16);
            memcpy(peer_oob_r, bt_gatt_links[i].smp_peer_oob_random, 16);
            memcpy(peer_oob_c, bt_gatt_links[i].smp_peer_oob_cfm, 16);
            memcpy(oob_tk, bt_gatt_links[i].smp_oob_tk, 16);
            memset(&bt_gatt_links[i], 0, sizeof(bt_gatt_links[i]));
            bt_gatt_links[i].smp_passcode = pc;
            bt_gatt_links[i].smp_have_passcode = have;
            memcpy(bt_gatt_links[i].smp_oob_random, oob_r, 16);
            bt_gatt_links[i].smp_oob_random_set = oob_r_set;
            memcpy(bt_gatt_links[i].smp_peer_oob_random, peer_oob_r, 16);
            bt_gatt_links[i].smp_peer_oob_set = peer_oob_set;
            memcpy(bt_gatt_links[i].smp_peer_oob_cfm, peer_oob_c, 16);
            bt_gatt_links[i].smp_peer_oob_cfm_set = peer_oob_c_set;
            memcpy(bt_gatt_links[i].smp_oob_tk, oob_tk, 16);
            bt_gatt_links[i].smp_oob_tk_set = oob_tk_set;
            bt_gatt_links[i].active = 1;
            bt_gatt_links[i].handle = BT_GATT_BASE_HANDLE + i;
            memcpy(bt_gatt_links[i].peer, peer, 6);
            bt_gatt_links[i].peer_mtu = CYW43_BT_ATT_MTU_DEFAULT;
            return i;
        }
    return -1;
}
/* Keep the legacy link-0 mirror in sync with the table. */
static void bt_gatt_sync_link0(void) {
    bt_gatt_link.active = bt_gatt_links[0].active;
    bt_gatt_link.handle = bt_gatt_links[0].handle;
    memcpy(bt_gatt_link.peer, bt_gatt_links[0].peer, 6);
}
static void bt_gatt_link_raise_complete(int li) {
    uint8_t ev[19];
    ev[0] = 0x3E; ev[1] = 18; ev[2] = 0x01; ev[3] = 0x00;
    ev[4] = bt_gatt_links[li].handle & 0xFF;
    ev[5] = (bt_gatt_links[li].handle >> 8) & 0xFF;
    ev[6] = 0x00;                            /* role: central (we initiated) */
    memcpy(ev + 7, bt_gatt_links[li].peer, 6);
    ev[13] = 0; ev[14] = 0; ev[15] = 0; ev[16] = 0;
    ev[17] = 0; ev[18] = 0;
    cyw43_bt_queue_hci(0x04, ev, 19);
    if (CYW43_DBG)
        fprintf(stderr, "[CYW43] BT GATT link up peer=%02X:%02X:%02X:%02X:%02X:%02X h=%04x\n",
                bt_gatt_links[li].peer[0], bt_gatt_links[li].peer[1],
                bt_gatt_links[li].peer[2], bt_gatt_links[li].peer[3],
                bt_gatt_links[li].peer[4], bt_gatt_links[li].peer[5],
                bt_gatt_links[li].handle);
}
/* Notify/indicate outbox (one slot): queued by bt_gatt_notify(), drained
 * by the next cyw43_bt_hci_poll() as an ATT Handle-Value Notification
 * (0x1B) or Indication (0x1D) HCI ACL on the live link. Indications arm
 * bt_gatt_ind_pending until the peer's Handle-Value Confirmation (0x1E). */
static uint8_t bt_gatt_ntf_value[BT_GATT_MAX_VALUE];
static uint8_t bt_gatt_ntf_vlen;
static uint16_t bt_gatt_ntf_handle;
static int bt_gatt_ntf_indicate;
static int bt_gatt_ntf_queued;
static int bt_gatt_ind_pending;
/* Long-write staging (Prepare 0x16 / Execute 0x18): one outstanding
 * sequence per link (single-link responder). */
static uint8_t bt_gatt_prep_buf[BT_GATT_MAX_VALUE];
static uint16_t bt_gatt_prep_handle;
static int bt_gatt_prep_len;

/* Guest-DB bridge: register/replace one GATT attribute. The host bridge
 * calls this through the WASM export; a real guest can emit vendor HCI
 * command 0xFCD2 with the same payload. Guest rows survive the static-DB
 * reset on LE connect so the characteristic is still there when an
 * external central (Bumble) actually reads it. Returns 1 on success. */
static int bt_gatt_register_attr_common(uint16_t handle, uint16_t uuid,
                                        const uint8_t *uuid128, uint8_t props,
                                        const uint8_t *val, int vlen) {
    if (vlen < 0 || vlen > BT_GATT_MAX_VALUE || handle == 0) return 0;
    int idx = -1;
    for (int i = 0; i < bt_gatt_nattrs; i++)
        if (bt_gatt_attrs[i].handle == handle) { idx = i; break; }
    if (idx < 0) {
        if (bt_gatt_nattrs >= (int)(sizeof(bt_gatt_attrs) / sizeof(bt_gatt_attrs[0]))) return 0;
        idx = bt_gatt_nattrs++;
    }
    if (handle >= bt_gatt_next_handle) bt_gatt_next_handle = handle + 1;
    memset(&bt_gatt_attrs[idx], 0, sizeof(bt_gatt_attrs[idx]));
    bt_gatt_attrs[idx].handle = handle;
    bt_gatt_attrs[idx].uuid = uuid;
    if (uuid128) memcpy(bt_gatt_attrs[idx].uuid128, uuid128, 16);
    bt_gatt_attrs[idx].props = props;
    bt_gatt_attrs[idx].guest = 1;
    if (vlen > 0 && val) memcpy(bt_gatt_attrs[idx].value, val, (size_t)vlen);
    bt_gatt_attrs[idx].vlen = (uint8_t)vlen;
    return 1;
}
int bt_gatt_register_attr(uint16_t handle, uint16_t uuid, uint8_t props,
                          const uint8_t *val, int vlen) {
    return bt_gatt_register_attr_common(handle, uuid, NULL, props, val, vlen);
}
int bt_gatt_register_attr128(uint16_t handle, const uint8_t uuid128[16],
                             uint8_t props, const uint8_t *val, int vlen) {
    if (!uuid128) return 0;
    /* A 128-bit UUID equal to the standard base form is still 128-bit
     * here: rows are matched by the client's requested type length. */
    return bt_gatt_register_attr_common(handle, 0, uuid128, props, val, vlen);
}

/* UUID helpers: a row is 128-bit when uuid128 has any nonzero byte. */
static int bt_gatt_attr_is_uuid128(const bt_gatt_attr_t *a) {
    for (int i = 0; i < 16; i++)
        if (a->uuid128[i]) return 1;
    return 0;
}
static int bt_gatt_uuid_eq(const bt_gatt_attr_t *a, const uint8_t *u, int ulen) {
    if (ulen == 2) {
        return !bt_gatt_attr_is_uuid128(a) &&
               a->uuid == (uint16_t)(u[0] | (u[1] << 8));
    }
    if (ulen == 16) {
        return bt_gatt_attr_is_uuid128(a) && !memcmp(a->uuid128, u, 16);
    }
    return 0;
}
/* Service-declaration row (group): 16-bit 0x2800, or the 128-bit base
 * form 0000xxxx-0000-1000-8000-00805F9B34FB with xxxx == 0x2800. */
static int bt_gatt_attr_is_group(const bt_gatt_attr_t *a) {
    if (!bt_gatt_attr_is_uuid128(a)) return a->uuid == 0x2800;
    static const uint8_t base_tail[12] =
        {0x00, 0x00, 0x10, 0x00, 0x80, 0x00, 0x00, 0x80, 0x5F, 0x9B, 0x34, 0xFB};
    return a->uuid128[0] == 0x00 && a->uuid128[1] == 0x00 &&
           a->uuid128[2] == 0x00 && a->uuid128[3] == 0x28 &&
           !memcmp(a->uuid128 + 4, base_tail, 12);
}

static void bt_gatt_db_reset(void) {
    /* Preserve guest-registered rows across the static rebuild. */
    bt_gatt_attr_t guest[(sizeof(bt_gatt_attrs) / sizeof(bt_gatt_attrs[0]))];
    int ng = 0;
    for (int i = 0; i < bt_gatt_nattrs; i++)
        if (bt_gatt_attrs[i].guest) guest[ng++] = bt_gatt_attrs[i];
    /* Attribute layout (handles 0x0010-0x0014):
     *   0x0010  GAP primary service 0x2800 = 0x1800
     *   0x0011  device-name char 0x2A00 "Pico-emu" (read 0x02)
     *   0x0012  scratch char 0x2A01 "??" (write 0x08 + read 0x02)
     *   0x0013  scratch CCCD 0x2902 = 00:00 (notify/indicate gate)
     *   0x0014  notify/indicate source char 0x2A01 (notify 0x10 +
     *           indicate 0x20 + read 0x02), value mirrors 0x0012 so
     *           Write -> notify/indicate -> Read-back round-trips.
     * MP-registered handles / loopback write+read-back tests use 0x0012. */
    bt_gatt_nattrs = 0;
    bt_gatt_next_handle = CYW43_BT_GATT_HANDLE_BASE;
    memset(bt_gatt_attrs, 0, sizeof(bt_gatt_attrs[0]) * 5);
    bt_gatt_attrs[0].handle = bt_gatt_next_handle++;
    bt_gatt_attrs[0].uuid = 0x2800;
    bt_gatt_attrs[0].props = 0;
    bt_gatt_attrs[0].value[0] = 0x00; bt_gatt_attrs[0].value[1] = 0x18;
    bt_gatt_attrs[0].vlen = 2;
    bt_gatt_attrs[1].handle = bt_gatt_next_handle++;
    bt_gatt_attrs[1].uuid = 0x2A00;
    bt_gatt_attrs[1].props = 0x02;
    memcpy(bt_gatt_attrs[1].value, "Pico-emu", 7);
    bt_gatt_attrs[1].vlen = 7;
    bt_gatt_attrs[2].handle = bt_gatt_next_handle++;
    bt_gatt_attrs[2].uuid = 0x2A01;
    bt_gatt_attrs[2].props = 0x08 | 0x02;
    memcpy(bt_gatt_attrs[2].value, "??", 2);
    bt_gatt_attrs[2].vlen = 2;
    bt_gatt_attrs[3].handle = bt_gatt_next_handle++;
    bt_gatt_attrs[3].uuid = 0x2902;
    bt_gatt_attrs[3].props = 0x08 | 0x02;  /* CCCD is itself writable */
    bt_gatt_attrs[3].value[0] = 0; bt_gatt_attrs[3].value[1] = 0;
    bt_gatt_attrs[3].vlen = 2;
    bt_gatt_attrs[4].handle = bt_gatt_next_handle++;
    bt_gatt_attrs[4].uuid = 0x2A01;
    bt_gatt_attrs[4].props = 0x10 | 0x20 | 0x02;
    memcpy(bt_gatt_attrs[4].value, "??", 2);
    bt_gatt_attrs[4].vlen = 2;
    bt_gatt_nattrs = 5;
    /* Re-append the guest table (replace a static row on handle collision). */
    for (int i = 0; i < ng; i++) {
        int j = -1;
        for (int k = 0; k < bt_gatt_nattrs; k++)
            if (bt_gatt_attrs[k].handle == guest[i].handle) { j = k; break; }
        if (j < 0) j = bt_gatt_nattrs++;
        bt_gatt_attrs[j] = guest[i];
        if (guest[i].handle >= bt_gatt_next_handle)
            bt_gatt_next_handle = guest[i].handle + 1;
    }
    bt_gatt_ntf_queued = 0;
    bt_gatt_ind_pending = 0;
    bt_gatt_prep_handle = 0; bt_gatt_prep_len = 0;
}

/* vnet-RX callbacks (cyw43_vnet_rx is defined before this point). */
/* Multi-link helpers: fwd declarations were hoisted to the room-RX path
 * above; definitions live here with the table storage. */
void bt_gatt_link_up(const uint8_t *peer);
void bt_gatt_link_down(void);
int bt_gatt_link_is_up(void);

void bt_gatt_link_up_ex(const uint8_t *peer, int peer_addr_type,
                        int peer_addr_type_set) {
    int li = bt_gatt_link_alloc(peer);
    if (li < 0) return;  /* table full: refuse (no CC raised) */
    bt_smp_reset_link(li);
    bt_gatt_db_reset();
    /* Reset per-link volatile state on (re)connect. */
    bt_gatt_links[li].cccd_cfg = 0;
    bt_gatt_links[li].ind_pending = 0;
    bt_gatt_links[li].ntf_queued = 0;
    bt_gatt_links[li].prep_handle = 0; bt_gatt_links[li].prep_len = 0;
    bt_gatt_links[li].peer_mtu = CYW43_BT_ATT_MTU_DEFAULT;
    /* Snapshot both identities now: pairing math must not observe a
     * later FC01/random-address change mid-exchange. Local identity:
     * bt_local_addr is the wire identity (device MAC unless FC01 set
     * it); its type is random exactly when a random address is set. */
    memcpy(bt_gatt_links[li].smp_ia, peer, 6);
    memcpy(bt_gatt_links[li].smp_ra,
           cyw43.bt_rand_addr_set ? cyw43.bt_rand_addr : cyw43.bt_local_addr, 6);
    if (peer_addr_type_set) {
        bt_gatt_links[li].peer_addr_type = (uint8_t)(peer_addr_type ? 1 : 0);
        bt_gatt_links[li].peer_addr_type_set = 1;
    }
    bt_gatt_links[li].phy_tx = 1;
    bt_gatt_links[li].phy_rx = 1;
    bt_gatt_links[li].smp_iat = bt_gatt_links[li].peer_addr_type;
    bt_gatt_links[li].smp_rat = cyw43.bt_rand_addr_set ? 1 : 0;
    {
        const bt_bond_t *b = bt_bond_find(bt_gatt_links[li].peer,
                                         bt_gatt_links[li].peer_addr_type);
        if (b) {
            memcpy(bt_gatt_links[li].smp_ltk, b->ltk, 16);
            memcpy(bt_gatt_links[li].smp_ediv, b->ediv, 2);
            memcpy(bt_gatt_links[li].smp_rand, b->lrand, 8);
            bt_gatt_links[li].smp_bonded = 1;
            bt_gatt_links[li].smp_authreq = 0x01;
        }
    }
    bt_gatt_sync_link0();
    bt_gatt_link_raise_complete(li);
}

void bt_gatt_link_up(const uint8_t *peer) {
    bt_gatt_link_up_ex(peer, 0, 0);
}

void bt_gatt_link_down(void) {
    if (!bt_gatt_link.active) return;
    bt_gatt_link.active = 0;
    bt_gatt_links[0].active = 0;
    bt_gatt_links[0].ntf_queued = 0;
    bt_gatt_links[0].ind_pending = 0;
    bt_gatt_links[0].prep_handle = 0; bt_gatt_links[0].prep_len = 0;
    bt_gatt_ntf_queued = 0;
    bt_gatt_ind_pending = 0;
    bt_gatt_prep_handle = 0; bt_gatt_prep_len = 0;
    uint8_t ev[4] = { 0x05, 3, 0x42, 0x00 };
    ev[3] = 0x13;  /* remote user terminated */
    cyw43_bt_queue_hci(0x04, ev, 4);
}

/* Drop one peer link by MAC (room DISCONNECT): per-link teardown with
 * that link's own HCI handle in the Disconnection Complete event. */
static void bt_gatt_link_down_peer(const uint8_t *peer) {
    int li = bt_gatt_link_by_peer(peer);
    if (li < 0) return;
    uint16_t h = bt_gatt_links[li].handle;
    memset(&bt_gatt_links[li], 0, sizeof(bt_gatt_links[li]));
    bt_gatt_sync_link0();
    uint8_t ev[4] = { 0x05, 3, h & 0xFF, (h >> 8) & 0xFF };
    ev[3] = 0x13;
    cyw43_bt_queue_hci(0x04, ev, 4);
}

/* Test hook (unit tests only): write the scratch CCCD 0x0013 directly.
 * Returns 1 if the CCCD row exists. */
int bt_gatt_test_cccd_write(uint16_t v) {
    return bt_gatt_test_cccd_write_on(0, v);
}
int bt_gatt_test_cccd_write_on(int li, uint16_t v) {
    if (li < 0) li = 0;
    if (li >= BT_GATT_MAX_LINKS || !bt_gatt_links[li].active) return 0;
    bt_gatt_links[li].cccd_cfg = v;
    /* Mirror ONLY for link 0 (loopback fast path shares the DB row). */
    if (li == 0) {
        for (int i = 0; i < bt_gatt_nattrs; i++)
            if (bt_gatt_attrs[i].uuid == 0x2902) {
                bt_gatt_attrs[i].value[0] = v & 0xFF;
                bt_gatt_attrs[i].value[1] = (v >> 8) & 0xFF;
                bt_gatt_attrs[i].vlen = 2;
                return 1;
            }
        return 0;
    }
    return 1;
}
/* Test hooks: per-link handle/MTU + raw ATT dispatch (error-path cover). */
int bt_gatt_test_link_handle(int li) {
    if (li < 0 || li >= BT_GATT_MAX_LINKS || !bt_gatt_links[li].active)
        return -1;
    return bt_gatt_links[li].handle;
}
void bt_gatt_test_set_mtu(int li, uint16_t mtu) {
    if (li < 0 || li >= BT_GATT_MAX_LINKS) return;
    bt_gatt_links[li].peer_mtu = mtu;
}
int bt_gatt_test_get_mtu(int li) {
    if (li < 0 || li >= BT_GATT_MAX_LINKS || !bt_gatt_links[li].active)
        return -1;
    return bt_gatt_links[li].peer_mtu;
}
int bt_gatt_test_att(const uint8_t *pdu, int len) {
    if (!bt_gatt_links[0].active) return 0;
    bt_gatt_handle_room_att_on(0, pdu, len, cyw43.mac_addr);
    return 1;
}
/* HCI init-path probes: push one H2B command through the internal
 * responder (type 0x01 ring slot), then pop the oldest B2H payload.
 * B2H pop returns the payload length (excludes the 4B ring header),
 * 0 when empty, -1 when the buffer is too small. */
int bt_gatt_test_hci_cmd(const uint8_t *pdu, int len) {
    uint32_t in, out, avail, pktlen;
    if (!pdu || len < 3 || len > 260) return -1;
    /* H2B data region is bt_ram[0,0x1000), NOT [0x2000,...): the 0x2000
     * offsets are the INDEX registers (H2B_IN/OUT as u32 words). */
    in = bt_ram_rd32(0x2000) & 0xFFF;
    out = cyw43.bt_h2b_out & 0xFFF;
    avail = (in - out) & 0xFFF;
    pktlen = 4 + ((uint32_t)(len + 3) & ~3u);
    if (pktlen + 4 > 0xFFF - avail) return -1;  /* ring full */
    cyw43.bt_ram[(in + 0) & 0xFFF] = len & 0xFF;
    cyw43.bt_ram[(in + 1) & 0xFFF] = (len >> 8) & 0xFF;
    cyw43.bt_ram[(in + 2) & 0xFFF] = 0;
    cyw43.bt_ram[(in + 3) & 0xFFF] = 0x01;
    for (int i = 0; i < len; i++)
        cyw43.bt_ram[(in + 4 + i) & 0xFFF] = pdu[i];
    for (uint32_t i = (uint32_t)len; i < (pktlen - 4); i++)
        cyw43.bt_ram[(in + 4 + i) & 0xFFF] = 0;
    bt_ram_wr32(0x2000, (in + pktlen) & 0xFFF);
    cyw43_bt_hci_poll();
    return len;
}
int bt_gatt_test_b2h_pop(uint8_t *out, int maxlen) {
    uint32_t bin, bout, hlen;
    if (!out || maxlen <= 0) return -1;
    bin = cyw43.bt_b2h_in & 0xFFF;
    bout = bt_ram_rd32(0x200C) & 0xFFF;
    if (bin == bout) return 0;
    /* B2H data lives at bt_ram[0x1000 + (pos & 0xFFF)]: mask the OFFSET,
     * then add the base (masking after adding the base strips 0x1000). */
    hlen = cyw43.bt_ram[0x1000 + (bout & 0xFFF)] |
           ((uint32_t)cyw43.bt_ram[0x1000 + ((bout + 1) & 0xFFF)] << 8);
    if ((int)hlen > maxlen) return -1;
    for (uint32_t i = 0; i < hlen; i++)
        out[i] = cyw43.bt_ram[0x1000 + ((bout + 4 + i) & 0xFFF)];
    bt_ram_wr32(0x200C, (bout + 4 + ((hlen + 3) & ~3u)) & 0xFFF);
    return (int)hlen;
}
/* BT identity probe. */
void bt_gatt_test_local_addr(uint8_t out[6]) {
    if (out) memcpy(out, cyw43.bt_local_addr, 6);
}

/* CCCD lookup: in our DB the scratch CCCD at 0x0013 *precedes* its
 * notify source at 0x0014 (standard layouts put it after; accept both
 * neighbors so either ordering arms the value handle). Per-link arm
 * bits live in the link table (bt_gatt_links[li].cccd_cfg); the shared
 * DB row mirrors link 0 for the loopback fast path. */
static int bt_gatt_cccd_on(int li, uint16_t h_val, int indicate) {
    uint16_t cfg;
    if (li < 0) li = 0;
    if (li >= BT_GATT_MAX_LINKS || !bt_gatt_links[li].active) return 0;
    cfg = bt_gatt_links[li].cccd_cfg;
    /* Fall back to the shared DB row (loopback writes land there). */
    if (!cfg) {
        for (int i = 0; i < bt_gatt_nattrs; i++) {
            if (bt_gatt_attrs[i].uuid == 0x2902 &&
                (bt_gatt_attrs[i].handle == (uint16_t)(h_val + 1) ||
                 bt_gatt_attrs[i].handle == (uint16_t)(h_val - 1)) &&
                bt_gatt_attrs[i].vlen >= 2) {
                cfg = bt_gatt_attrs[i].value[0] |
                      ((uint16_t)bt_gatt_attrs[i].value[1] << 8);
                break;
            }
        }
    }
    return indicate ? ((cfg & 0x0002) != 0) : ((cfg & 0x0001) != 0);
}
static int bt_gatt_cccd_enabled(uint16_t h_val, int indicate) {
    return bt_gatt_cccd_on(0, h_val, indicate);
}

/* CCCD probe (unit-test only): expose bt_gatt_cccd_enabled. */
int bt_gatt_cccd_probe(uint16_t h, int ind) {
    return bt_gatt_cccd_enabled(h, ind);
}

/* Debug dump (unit-test probe): print DB rows + notify slot to stderr. */
void bt_gatt_debug_dump(void) {
    fprintf(stderr, "[GATT-DB] nattrs=%d link=%d queued=%d indpend=%d\n",
            bt_gatt_nattrs, bt_gatt_link.active,
            bt_gatt_ntf_queued, bt_gatt_ind_pending);
    for (int i = 0; i < bt_gatt_nattrs; i++)
        fprintf(stderr, "[GATT-DB] [%d] h=%04x uuid=%04x props=%02x vlen=%d val=%02x%02x\n",
                i, bt_gatt_attrs[i].handle, bt_gatt_attrs[i].uuid,
                bt_gatt_attrs[i].props, bt_gatt_attrs[i].vlen,
                bt_gatt_attrs[i].value[0],
                bt_gatt_attrs[i].vlen > 1 ? bt_gatt_attrs[i].value[1] : 0);
}

int bt_gatt_link_is_up(void) {
    return bt_gatt_link.active;
}

static const void *bt_gatt_attr_by_handle(uint16_t h, int *idx_out) {
    for (int i = 0; i < bt_gatt_nattrs; i++)
        if (bt_gatt_attrs[i].handle == h) {
            if (idx_out) *idx_out = i;
            return &bt_gatt_attrs[i];
        }
    return NULL;
}

void aes128_encrypt_block(const uint8_t rk[176], const uint8_t in[16],
                          uint8_t out[16]);
static void aes128_expand(const uint8_t k[16], uint8_t rk[176]);

/* Queue one HCI ACL packet (type 0x02) toward the guest: L2CAP header
 * (len + CID 4) + ATT payload, connection handle in PB/BC flags. */
static void bt_gatt_send_acl(uint16_t conn, const uint8_t *att, int att_len) {
    uint8_t acl[4 + 4 + BT_GATT_MTU];
    int l2len = 4 + att_len;
    acl[0] = conn & 0xFF; acl[1] = ((conn >> 8) & 0x0F) | 0x20; /* PB=10 start */
    acl[2] = l2len & 0xFF; acl[3] = (l2len >> 8) & 0xFF;
    acl[4] = att_len & 0xFF; acl[5] = (att_len >> 8) & 0xFF;
    acl[6] = 0x04; acl[7] = 0x00;                              /* CID 4 = ATT */
    if (att_len > 0) memcpy(acl + 8, att, (size_t)att_len);
    if (bt_gatt_external_mode && bt_hci_js_mode) {
        /* Real external central: answer on the H4 uplink, not the guest's
         * B2H ring (the guest is only the advertiser in this path). */
        int total = 1 + 8 + att_len;
        int n = (bt_hci_js_tx_head + 1) % 8;
        if (n != bt_hci_js_tx_tail && total <= 1088) {
            bt_hci_js_tx[bt_hci_js_tx_head][0] = 0x02;
            memcpy(bt_hci_js_tx[bt_hci_js_tx_head] + 1, acl, (size_t)(8 + att_len));
            bt_hci_js_tx_len[bt_hci_js_tx_head] = (uint16_t)total;
            bt_hci_js_tx_head = n;
        }
        return;
    }
    cyw43_bt_queue_hci(0x02, acl, 8 + att_len);
}

/* =====================================================================
 * SMP (LE legacy pairing) responder — CID 6.
 *
 * Scope: pairing that a CYW43 guest stack completes against a peer
 * central/peripheral over the room link or the external H4 link:
 * Pairing Request/Response, Confirm, Random, Encryption Info and
 * Identity Info/Address, with real AES-CMAC (s1/c1) + STK/LTK
 * derivation in the engine (same AES-128 as LE_Encrypt above).
 *
 * Legacy pairing only, one association model: PASSKEY ENTRY or
 * JUST WORKS, selected by the IO-capability/auth-req combination of
 * the two requests (spec Table 2.8 subset). NUMERIC COMPARISON and
 * OOB need Secure Connections (ECDH) and are not claimed.
 * The passcode is fixed at 0 (the harness/test value); an configured
 * passcode can be set with bt_smp_test_set_local_passcode(), which is
 * where a real UI acceptance would plug in. Encryption *enablement*
 * (LE_Start_Encryption) is guest-stack/controller business: when the
 * peer sends Encryption Change we record it; the HCI
 * LE_Long_Term_Key_Request event is answered with the derived LTK.
 * ===================================================================== */

/* AES-CMAC over the 16-byte key (RFC 4493, single-block inputs) for the
 * SMP c1/s1 functions and LTK generation. */
static void aes_cmac16(const uint8_t key[16], const uint8_t *msg, int mlen,
                       uint8_t out16[16]) {
    uint8_t rk[176];
    uint8_t L[16], K1[16], K2[16], Y[16];
    if (mlen < 0) mlen = 0;
    if (mlen > 16) mlen = 16;               /* SMP max input is 16B */
    aes128_expand(key, rk);
    aes128_encrypt_block(rk, (const uint8_t *)"\x00\x00\x00\x00\x00\x00\x00\x00"
                             "\x00\x00\x00\x00\x00\x00\x00\x00", L);
    /* K1 = L << 1 (xor Rb=0x87 if msb), K2 = K1 << 1 (xor Rb if msb). */
    for (int dst = 0; dst < 2; dst++) {
        uint8_t *K = dst ? K2 : K1;
        const uint8_t *src = dst ? K1 : L;
        int msb = (src[0] & 0x80) != 0;
        uint8_t carry = 0;
        for (int i = 15; i >= 0; i--) {
            K[i] = (uint8_t)((src[i] << 1) | carry);
            carry = (src[i] & 0x80) ? 1 : 0;
        }
        if (msb) K[15] ^= 0x87;
    }
    if (mlen == 16) {
        for (int i = 0; i < 16; i++) Y[i] = (uint8_t)(msg[i] ^ K1[i]);
    } else {
        memset(Y, 0, sizeof(Y));
        memcpy(Y, msg, (size_t)mlen);
        Y[mlen] = 0x80;
        for (int i = 0; i < 16; i++) Y[i] ^= K2[i];
    }
    aes128_encrypt_block(rk, Y, out16);
}

/* SMP c1 (confirm value, legacy): c1(k, r, preq, pres, iat, ra, iat2?...)
 * Spec: c1(tk, rand, p1, p2, iat, ra, iat, ra) truncated to 16 bytes:
 *   m = preq(16) | pres(16) | r(16) -> 48B. CMAC is only fed the input
 *   in 16B blocks here by folding: SMP inputs are always 16 multiples
 *   in practice for this subset, so we run a CBC-CMAC chain directly. */
static void aes_cmac_chain(const uint8_t key[16], const uint8_t *msg, int mlen,
                           uint8_t out16[16]) {
    uint8_t rk[176];
    uint8_t Y[16];
    if (mlen <= 16) { aes_cmac16(key, msg, mlen, out16); return; }
    aes128_expand(key, rk);
    memset(Y, 0, sizeof(Y));
    int full = mlen / 16;
    /* CBC every complete block except a complete final block, which
     * is XORed with K1 below (encrypting it plain first would
     * double-encrypt the tail). */
    int cbc_blocks = (mlen % 16 == 0) ? full - 1 : full;
    for (int b = 0; b < cbc_blocks; b++) {
        uint8_t blk[16];
        for (int i = 0; i < 16; i++) blk[i] = (uint8_t)(msg[b * 16 + i] ^ Y[i]);
        aes128_encrypt_block(rk, blk, Y);
    }
    if (mlen % 16) {                        /* pad the tail block */
        uint8_t tail[16];
        int rem = mlen % 16;
        memset(tail, 0, sizeof(tail));
        memcpy(tail, msg + full * 16, (size_t)rem);
        tail[rem] = 0x80;
        /* K2 subkey of the plain CMAC, recomputed for the last block. */
        uint8_t L[16], K2[16];
        memset(L, 0, sizeof(L));
        aes128_encrypt_block(rk, L, L);     /* E_k(0) */
        int msb = (L[0] & 0x80) != 0;
        uint8_t carry = 0, k1_15 = 0;
        for (int i = 15; i >= 0; i--) {
            K2[i] = (uint8_t)((L[i] << 1) | carry);
            carry = (L[i] & 0x80) ? 1 : 0;
            if (i == 15) k1_15 = (uint8_t)((L[i] << 1) | 0);
        }
        if (msb) K2[15] ^= 0x87;
        /* second shift for K2 */
        uint8_t tmp[16];
        memcpy(tmp, K2, 16);
        msb = (tmp[0] & 0x80) != 0;
        carry = 0;
        for (int i = 15; i >= 0; i--) {
            K2[i] = (uint8_t)((tmp[i] << 1) | carry);
            carry = (tmp[i] & 0x80) ? 1 : 0;
        }
        if (msb) K2[15] ^= 0x87;
        (void)k1_15;
        for (int i = 0; i < 16; i++) tail[i] ^= K2[i];
        for (int i = 0; i < 16; i++) tail[i] ^= Y[i];
        aes128_encrypt_block(rk, tail, out16);
    } else {
        /* Complete final block: XOR with K1. */
        uint8_t L[16], K1[16];
        memset(L, 0, sizeof(L));
        aes128_encrypt_block(rk, L, L);
        int msb = (L[0] & 0x80) != 0;
        uint8_t carry = 0;
        for (int i = 15; i >= 0; i--) {
            K1[i] = (uint8_t)((L[i] << 1) | carry);
            carry = (L[i] & 0x80) ? 1 : 0;
        }
        if (msb) K1[15] ^= 0x87;
        for (int i = 0; i < 16; i++)
            Y[i] = (uint8_t)(msg[(full - 1) * 16 + i] ^ K1[i] ^ Y[i]);
        aes128_encrypt_block(rk, Y, out16);
    }
}

/* s1(k, r1, r2) = AES-128(k, r1 XOR r2). */
static void smp_s1(const uint8_t k[16], const uint8_t r1[16],
                   const uint8_t r2[16], uint8_t out[16]) {
    uint8_t rk[176], x[16];
    for (int i = 0; i < 16; i++) x[i] = (uint8_t)(r1[i] ^ r2[i]);
    aes128_expand(k, rk);
    aes128_encrypt_block(rk, x, out);
}

/* c1 for legacy pairing: inputs are tk, rand, req, rsp, ia, ra
 * (ia/ra used twice: initiator then responder address roles collapse
 * here for the responder-position computation; see bt_smp_handle_on). */
static void smp_c1(const uint8_t tk[16], const uint8_t randv[16],
                   const uint8_t preq[16], const uint8_t pres[16],
                   uint8_t iat, const uint8_t ia[6],
                   uint8_t rat, const uint8_t ra[6],
                   uint8_t out[16]) {
    /* Core Spec Vol 3 Part H 3.5.5.2 (legacy c1):
     * c1(k, r, preq, pres, iat, ia, rat, ra) =
     *   AES-CMAC(k, r || preq || pres || iat || ia || rat || ra)
     * truncated to 16 bytes. The full message is 16+16+16+1+6+1+6 = 62
     * bytes; iat/rat here are the 1-byte address types carried ahead
     * of each 6-byte address. */
    uint8_t full[62];
    uint8_t zero6[6] = {0, 0, 0, 0, 0, 0};
    int n = 0;
    memcpy(full + n, randv, 16); n += 16;
    memcpy(full + n, preq, 16); n += 16;
    memcpy(full + n, pres, 16); n += 16;
    full[n++] = iat ? 1 : 0;
    memcpy(full + n, ia, 6); n += 6;
    full[n++] = rat ? 1 : 0;
    memcpy(full + n, ra, 6); n += 6;
    (void)zero6;
    aes_cmac_chain(tk, full, n, out);
}

/* Queue one SMP PDU on CID 6. There is no room-bus SMP opcode today:
 * internal loopback goes to the guest (B2H), external-controller mode
 * goes to the JS H4 uplink, room peers get the same PDU through the
 * 0x88B6 frame payload with CID tag 0xF2 (see room RX). */
static void bt_smp_send_cid6_on(int li, const uint8_t *pdu, int len) {
    uint16_t conn;
    uint8_t acl[4 + 4 + 65];
    if (li < 0) li = 0;
    if (li >= BT_GATT_MAX_LINKS || !bt_gatt_links[li].active) return;
    conn = bt_gatt_links[li].handle;
    if (len < 1 || len > 65) return;   /* 65 = SC Public Key PDU */
    acl[0] = conn & 0xFF; acl[1] = ((conn >> 8) & 0x0F) | 0x20;
    acl[2] = (uint8_t)((len + 2) & 0xFF); acl[3] = (uint8_t)((len + 2) >> 8);
    acl[4] = (uint8_t)(len & 0xFF); acl[5] = (uint8_t)(len >> 8);
    acl[6] = 0x06; acl[7] = 0x00;                     /* CID 6 = SMP */
    memcpy(acl + 8, pdu, (size_t)len);
    if (bt_gatt_external_mode && bt_hci_js_mode) {
        int total = 1 + 8 + len;
        int n = (bt_hci_js_tx_head + 1) % 8;
        if (n != bt_hci_js_tx_tail && total <= 1088) {
            bt_hci_js_tx[bt_hci_js_tx_head][0] = 0x02;
            memcpy(bt_hci_js_tx[bt_hci_js_tx_head] + 1, acl, (size_t)(8 + len));
            bt_hci_js_tx_len[bt_hci_js_tx_head] = (uint16_t)total;
            bt_hci_js_tx_head = n;
        }
        return;
    }
    cyw43_bt_queue_hci(0x02, acl, 8 + len);
    /* Room peers: same SMP PDU tagged 0xF2 on the 0x88B6 bus so a
     * second instance's guest stack completes its side. Loopback
     * (peer == our MAC) is skipped by the RX echo guard. */
    {
        uint8_t tagged[1 + 65];
        tagged[0] = 0xF2;
        memcpy(tagged + 1, pdu, (size_t)len);
        bt_gatt_route_room_att_on(li, tagged, len + 1);
    }
}

static void bt_smp_reset_link(int li) {
    /* Passcode and address snapshot are host/link state, not pairing
     * state: preserve both across resets (the Pairing Request handler
     * resets mid-exchange, and the snapshot must survive it). */
    uint32_t pc = 0;
    int have = 0;
    uint8_t ia[6], ra[6], iat = 0, rat = 0;
    uint8_t oob_r[16], peer_oob_r[16], peer_oob_c[16], oob_tk[16];
    int oob_r_set = 0, peer_oob_set = 0, peer_oob_c_set = 0, oob_tk_set = 0;
    if (li < 0 || li >= BT_GATT_MAX_LINKS) return;
    pc = bt_gatt_links[li].smp_passcode;
    have = bt_gatt_links[li].smp_have_passcode;
    memcpy(oob_r, bt_gatt_links[li].smp_oob_random, 16);
    oob_r_set = bt_gatt_links[li].smp_oob_random_set;
    memcpy(peer_oob_r, bt_gatt_links[li].smp_peer_oob_random, 16);
    peer_oob_set = bt_gatt_links[li].smp_peer_oob_set;
    memcpy(peer_oob_c, bt_gatt_links[li].smp_peer_oob_cfm, 16);
    peer_oob_c_set = bt_gatt_links[li].smp_peer_oob_cfm_set;
    memcpy(oob_tk, bt_gatt_links[li].smp_oob_tk, 16);
    oob_tk_set = bt_gatt_links[li].smp_oob_tk_set;
    memcpy(ia, bt_gatt_links[li].smp_ia, 6);
    memcpy(ra, bt_gatt_links[li].smp_ra, 6);
    iat = bt_gatt_links[li].smp_iat;
    rat = bt_gatt_links[li].smp_rat;
    memset(&bt_gatt_links[li].smp_stage, 0,
           offsetof(struct bt_gatt_link_state,
                    smp_role) - offsetof(struct bt_gatt_link_state,
                                         smp_stage) + sizeof(int));
    bt_gatt_links[li].smp_stage = 0;
    bt_gatt_links[li].smp_err = 0;
    bt_gatt_links[li].smp_bonded = 0;
    bt_gatt_links[li].smp_have_peer_req = 0;
    bt_gatt_links[li].smp_role = 0;
    bt_gatt_links[li].smp_sc = 0;
    bt_gatt_links[li].smp_sc_have_ecdh = 0;
    bt_gatt_links[li].smp_sc_dhkey_done = 0;
    bt_gatt_links[li].smp_sc_peer_key_done = 0;
    bt_gatt_links[li].smp_sc_my_dhcheck_done = 0;
    bt_gatt_links[li].smp_sc_peer_dhcheck_done = 0;
    bt_gatt_links[li].smp_sc_peer_cfm_done = 0;
    bt_gatt_links[li].smp_sc_peer_nonce_done = 0;
    bt_gatt_links[li].smp_sc_peer_round = 0;
    bt_gatt_links[li].smp_sc_my_sent = 0;
    bt_gatt_links[li].smp_nc_value = 0;
    bt_gatt_links[li].smp_passcode = pc;
    bt_gatt_links[li].smp_have_passcode = have;
    memcpy(bt_gatt_links[li].smp_oob_random, oob_r, 16);
    bt_gatt_links[li].smp_oob_random_set = oob_r_set;
    memcpy(bt_gatt_links[li].smp_peer_oob_random, peer_oob_r, 16);
    bt_gatt_links[li].smp_peer_oob_set = peer_oob_set;
    memcpy(bt_gatt_links[li].smp_peer_oob_cfm, peer_oob_c, 16);
    bt_gatt_links[li].smp_peer_oob_cfm_set = peer_oob_c_set;
    memcpy(bt_gatt_links[li].smp_oob_tk, oob_tk, 16);
    bt_gatt_links[li].smp_oob_tk_set = oob_tk_set;
    bt_gatt_links[li].smp_oob = 0;
    bt_gatt_links[li].smp_peer_oob_flag = 0;
    memcpy(bt_gatt_links[li].smp_ia, ia, 6);
    memcpy(bt_gatt_links[li].smp_ra, ra, 6);
    bt_gatt_links[li].smp_iat = iat;
    bt_gatt_links[li].smp_rat = rat;
}

static void bt_smp_send_pairing_failed(int li, uint8_t reason) {
    uint8_t p[2] = { 0x05, reason };          /* Pairing Failed */
    bt_gatt_links[li].smp_stage = 0;
    bt_gatt_links[li].smp_err = reason;
    bt_smp_send_cid6_on(li, p, 2);
    if (CYW43_DBG)
        fprintf(stderr, "[CYW43] SMP pairing failed li=%d reason=%u\n",
                li, reason);
}

/* Raise HCI LE_Long_Term_Key_Request (29.8.26, event 0x3E/0x05) — the
 * guest/controller stack asks us for the LTK to start encryption.
 * Also raise Number_Of_Packet_Packets_Packets... no. And when we have
 * an LTK, emit Encryption Change (0x08, encrypted=1) after a positive
 * reply is handled by the caller (bt_smp_respond_ltk). */
static void bt_smp_raise_ltk_request(int li) {
    struct bt_gatt_link_state *L = &bt_gatt_links[li];
    /* LE Long Term Key Request (event 0x3E sub 0x05):
     * [handle 2][EDIV 2][random 8]. */
    uint8_t ev[2 + 1 + 2 + 2 + 8];
    int o = 0;
    ev[o++] = 0x3E;
    ev[o++] = 0;                              /* length below */
    ev[o++] = 0x05;
    ev[o++] = (uint8_t)(L->handle & 0xFF);
    ev[o++] = (uint8_t)(L->handle >> 8);
    ev[o++] = L->smp_ediv[0];
    ev[o++] = L->smp_ediv[1];
    memcpy(ev + o, L->smp_rand, 8);
    o += 8;
    ev[1] = (uint8_t)(o - 2);
    cyw43_bt_queue_hci(0x04, ev, o);
}

/* Encryption Change event (0x08): [handle 2][encrypted 1]. */
static void bt_smp_raise_encryption_change(int li, int encrypted) {
    uint8_t ev[5];
    ev[0] = 0x08; ev[1] = 3;
    ev[2] = (uint8_t)(bt_gatt_links[li].handle & 0xFF);
    ev[3] = (uint8_t)(bt_gatt_links[li].handle >> 8);
    ev[4] = encrypted ? 1 : 0;
    cyw43_bt_queue_hci(0x04, ev, 5);
}


/* SMP state machine (legacy pairing). Link role: we are the responder
 * (slave/peripheral) when the peer sends Pairing Request; we are the
 * initiator (master) when the peer sends Pairing Response first on a
 * link we opened. Both paths share confirm/random handling with the
 * role swap applied to c1 addresses (initiator = master side).
 * Address types: peer_addr_type is public (0) unless the link peer is
 * a random-address advertiser; loopback/test links use public. */
static void bt_smp_derive_keys(int li) {
    struct bt_gatt_link_state *L = &bt_gatt_links[li];
    /* STK = s1(TK, N1a, N1b), initiator nonce first. smp_rand holds
     * the 8-byte LRAND; smp_nr holds our full responder nonce. */
    smp_s1(L->smp_tk, L->smp_nc, L->smp_nr, L->smp_stk);
    /* LTK = AES-128(STK, EDIV || LRAND || 0^48) — EDIV/LRAND from the
     * initiator (stored in smp_ediv/smp_rand by the handler). */
    uint8_t blk[16], rk[176];
    memset(blk, 0, sizeof(blk));
    memcpy(blk, L->smp_ediv, 2);
    memcpy(blk + 2, L->smp_rand, 8);
    aes128_expand(L->smp_stk, rk);
    aes128_encrypt_block(rk, blk, L->smp_ltk);
    L->smp_bonded = 1;
}

static void bt_smp_send_encryption_info(int li) {
    struct bt_gatt_link_state *L = &bt_gatt_links[li];
    uint8_t p[1 + 16 + 2];
    p[0] = 0x06;                          /* Encryption Information */
    memcpy(p + 1, L->smp_ltk, 16);
    memcpy(p + 17, L->smp_ediv, 2);
    bt_smp_send_cid6_on(li, p, 19);
}

static void bt_smp_raise_pair_complete(int li, uint8_t status) {
    uint8_t ev[7];
    ev[0] = 0x3E; ev[1] = 5; ev[2] = 0x05; /* LE Meta / Pairing Complete */
    ev[3] = status;
    ev[4] = (uint8_t)(bt_gatt_links[li].handle & 0xFF);
    ev[5] = (uint8_t)(bt_gatt_links[li].handle >> 8);
    ev[6] = 0x01;                          /* key type: LTK */
    cyw43_bt_queue_hci(0x04, ev, 7);
}

static void bt_smp_finish(int li) {
    struct bt_gatt_link_state *L = &bt_gatt_links[li];
    L->smp_stage = 'd';
    if (L->smp_role == 0 && !L->smp_sc) {
        /* Responder distributes LTK in Encryption Info (legacy only;
         * SC derives the LTK via f5 on both sides). */
        bt_smp_send_encryption_info(li);
    }
    bt_smp_raise_pair_complete(li, 0x00);
    /* Ask the peer stack for the LTK to enable encryption. */
    bt_smp_raise_ltk_request(li);
    bt_bond_store(li);
    if (CYW43_DBG)
        fprintf(stderr, "[CYW43] SMP paired li=%d role=%d bonded=%d\n",
                li, L->smp_role, L->smp_bonded);
}

static void p256_make_keypair(const uint8_t priv_le[32], uint8_t pub_le[64]);
static int p256_validate_pubkey(const uint8_t pub_le[64]);
static int p256_dhkey(const uint8_t priv_le[32], const uint8_t peer_pub_le[64],
                      uint8_t out_x_le[32]);

/* ---- Secure Connections helpers (Vol 3 Part H 3.5.5/3.5.6) ---- */
/* f4(U,V,X,Z) = AES-CMAC_X(U || V || Z) truncated to 16B.
 * Keys are stored in LE wire order; f4/g2 consume big-endian halves
 * (btstack's internal ec_q order, verified against its debug key):
 * reverse each 32B coordinate half when building the CMAC input. */
static void smp_f4(const uint8_t *U, const uint8_t *V, const uint8_t X[16],
                   uint8_t Z, uint8_t out[16]) {
    uint8_t msg[65];
    for (int i = 0; i < 32; i++) msg[i] = U[31 - i];
    for (int i = 0; i < 32; i++) msg[32 + i] = V[31 - i];
    msg[64] = Z;
    aes_cmac_chain(X, msg, 65, out);
}
/* f5 salt step: T = AES-CMAC_salt(DHKey). */
static void smp_f5_salt(const uint8_t dhkey[32], uint8_t t[16]) {
    static const uint8_t salt[16] =
        {0x6C,0x88,0x83,0x91,0xAA,0xF5,0xA5,0x38,0x60,0x37,0x0B,0xDB,0x5A,0x60,0x83,0xBE};
    aes_cmac_chain(salt, dhkey, 32, t);
}
/* f5 MacKey/LTK step: counter 0 (MacKey) or 1 (LTK) sharing the tail. */
static void smp_f5_key(const uint8_t T[16], const uint8_t N1[16],
                       const uint8_t N2[16], const uint8_t A1[7],
                       const uint8_t A2[7], int ltk, uint8_t out[16]) {
    static const uint8_t keyid[4] = {0x62, 0x74, 0x6C, 0x65}; /* "btle" */
    static const uint8_t len256[2] = {0x01, 0x00};
    uint8_t msg[53];
    msg[0] = ltk ? 1 : 0;
    memcpy(msg + 1, keyid, 4);
    memcpy(msg + 5, N1, 16);
    memcpy(msg + 21, N2, 16);
    memcpy(msg + 37, A1, 7);
    memcpy(msg + 44, A2, 7);
    memcpy(msg + 51, len256, 2);
    aes_cmac_chain(T, msg, 53, out);
}
/* f6(N1,N2,R,IOCap,A1,A2) with MacKey W. IOCap = {AuthReq,OOB,IOCap}. */
static void smp_f6(const uint8_t W[16], const uint8_t N1[16],
                   const uint8_t N2[16], const uint8_t R[16],
                   const uint8_t iocap[3], const uint8_t A1[7],
                   const uint8_t A2[7], uint8_t out[16]) {
    uint8_t msg[65];
    memcpy(msg, N1, 16);
    memcpy(msg + 16, N2, 16);
    memcpy(msg + 32, R, 16);
    memcpy(msg + 48, iocap, 3);
    memcpy(msg + 51, A1, 7);
    memcpy(msg + 58, A2, 7);
    aes_cmac_chain(W, msg, 65, out);
}
/* g2 numeric comparison value: AES-CMAC_X(U||V||Y) mod 1000000. */
static uint32_t smp_g2(const uint8_t *U, const uint8_t *V,
                       const uint8_t X[16], const uint8_t Y[16]) {
    uint8_t msg[80], out[16];
    for (int i = 0; i < 32; i++) msg[i] = U[31 - i];
    for (int i = 0; i < 32; i++) msg[32 + i] = V[31 - i];
    memcpy(msg + 64, Y, 16);
    aes_cmac_chain(X, msg, 80, out);
    return ((uint32_t)out[12] << 24 | (uint32_t)out[13] << 16 |
            (uint32_t)out[14] << 8 | out[15]) % 1000000u;
}
/* A1/A2 7-byte address+type blocks for f5/f6 (type first, then LE addr). */
static void smp_addr7(uint8_t out[7], uint8_t atype, const uint8_t addr[6]) {
    out[0] = atype;
    memcpy(out + 1, addr, 6);
}


/* ---- Secure Connections exchange ---- */
static void bt_smp_sc_generate_keypair(int li) {
    struct bt_gatt_link_state *L = &bt_gatt_links[li];
    /* Deterministic per-link keys for the harness (peer-visible only
     * through the wire PDU); never zero (would be invalid pubkey). */
    memset(L->smp_dhkey_priv, 0, sizeof(L->smp_dhkey_priv));
    for (int i = 0; i < 32; i++)
        L->smp_dhkey_priv[i] = (uint8_t)(0x30 + 7 * i + li);
    L->smp_dhkey_priv[0] |= 0x01;
    p256_make_keypair(L->smp_dhkey_priv, L->smp_ecdh_pub);
    L->smp_sc_have_ecdh = 1;
}
static void bt_smp_sc_send_public_key(int li) {
    struct bt_gatt_link_state *L = &bt_gatt_links[li];
    uint8_t p[65];
    p[0] = 0x0C;                          /* Pairing Public Key */
    memcpy(p + 1, L->smp_ecdh_pub, 64);
    bt_smp_send_cid6_on(li, p, 65);
    L->smp_sc_peer_key_done = 0;
}
static int bt_smp_sc_compute_dhkey(int li) {
    struct bt_gatt_link_state *L = &bt_gatt_links[li];
    if (!L->smp_sc_have_ecdh) bt_smp_sc_generate_keypair(li);
    if (memcmp(L->smp_ecdh_peer, L->smp_ecdh_pub, 64) == 0) return 0;
    if (!p256_validate_pubkey(L->smp_ecdh_peer)) return 0;
    /* p256_dhkey returns LE X; f5 consumes big-endian DHKey
     * (btstack order), so store the reversed copy in smp_dhkey. */
    {
        uint8_t dh_le[32];
        if (!p256_dhkey(L->smp_dhkey_priv, L->smp_ecdh_peer, dh_le)) return 0;
        for (int i = 0; i < 32; i++) L->smp_dhkey[i] = dh_le[31 - i];
    }
    {
        int allff = 1;
        for (int i = 0; i < 32; i++) if (L->smp_dhkey[i] != 0xFF) allff = 0;
        if (allff) return 0;              /* DHKey check failed (spec) */
    }
    /* f5 salt only here; MacKey/LTK are (re)derived in finish_keys
     * once both nonces are known, in initiator-first order. */
    smp_f5_salt(L->smp_dhkey, L->smp_t_sc);
    L->smp_sc_dhkey_done = 1;
    return 1;
}
static void bt_smp_sc_finish_keys(int li) {
    /* Re-derive MacKey with correct nonce order now both nonces known:
     * initiator: N1=Na (ours), N2=Nb (peer). responder: N1=Nb? Spec:
     * f5 MacKey uses N1 = initiator nonce, N2 = responder nonce from
     * either side's viewpoint -- i.e. always (Na, Nb). */
    struct bt_gatt_link_state *L = &bt_gatt_links[li];
    const uint8_t *Na = L->smp_nc;   /* initiator nonce */
    const uint8_t *Nb = L->smp_nr;   /* responder nonce */
    uint8_t A1[7], A2[7];
    smp_addr7(A1, L->smp_iat, L->smp_ia);
    smp_addr7(A2, L->smp_rat, L->smp_ra);
    smp_f5_key(L->smp_t_sc, Na, Nb, A1, A2, 0, L->smp_mackey);
    smp_f5_key(L->smp_t_sc, Na, Nb, A1, A2, 1, L->smp_ltk_sc);
    memcpy(L->smp_ltk, L->smp_ltk_sc, 16);
    L->smp_bonded = 1;
    if (L->smp_sc_have_ecdh && L->smp_sc_peer_key_done) {
        /* Both sides compute g2(PKa, PKb, Na, Nb): initiator keys and
         * nonces first regardless of local role. */
        const uint8_t *U = (L->smp_role == 1) ? L->smp_ecdh_pub : L->smp_ecdh_peer;
        const uint8_t *V = (L->smp_role == 1) ? L->smp_ecdh_peer : L->smp_ecdh_pub;
        const uint8_t *X = L->smp_nc;   /* Na (initiator nonce) */
        const uint8_t *Y = L->smp_nr;   /* Nb (responder nonce) */
        L->smp_nc_value = smp_g2(U, V, X, Y);
    }
}
static void bt_smp_sc_send_dhkey_check(int li) {
    struct bt_gatt_link_state *L = &bt_gatt_links[li];
    uint8_t p[17], A1[7], A2[7], ioa[3], iob[3];
    smp_addr7(A1, L->smp_iat, L->smp_ia);
    smp_addr7(A2, L->smp_rat, L->smp_ra);
    ioa[0] = L->smp_preq[3]; ioa[1] = L->smp_preq[2]; ioa[2] = L->smp_preq[1];
    iob[0] = L->smp_presp[3]; iob[1] = L->smp_presp[2]; iob[2] = L->smp_presp[1];
    /* R = 0^128 for non-OOB (btstack sm_ra/sm_rb remain zero);
     * OOB: R is the sender's own OOB random (slot holds Ra/Rb). */
    {
        uint8_t r0[16] = {0};
        const uint8_t *R = L->smp_oob
            ? (L->smp_role == 1 ? L->smp_nc : L->smp_nr) : r0;
        if (L->smp_role == 0) /* responder: own = Nb, peer = Na */
            smp_f6(L->smp_mackey, L->smp_nr, L->smp_nc, R, iob, A2, A1, L->smp_my_dhcheck);
        else                  /* initiator: own = Na, peer = Nb */
            smp_f6(L->smp_mackey, L->smp_nc, L->smp_nr, R, ioa, A1, A2, L->smp_my_dhcheck);
    }
    L->smp_sc_my_dhcheck_done = 1;
    p[0] = 0x0D;                          /* DHKey Check */
    memcpy(p + 1, L->smp_my_dhcheck, 16);
    bt_smp_send_cid6_on(li, p, 17);
}
static int bt_smp_sc_verify_dhkey_check(int li) {
    struct bt_gatt_link_state *L = &bt_gatt_links[li];
    uint8_t calc[16], A1[7], A2[7], ioa[3], iob[3];
    smp_addr7(A1, L->smp_iat, L->smp_ia);
    smp_addr7(A2, L->smp_rat, L->smp_ra);
    ioa[0] = L->smp_preq[3]; ioa[1] = L->smp_preq[2]; ioa[2] = L->smp_preq[1];
    iob[0] = L->smp_presp[3]; iob[1] = L->smp_presp[2]; iob[2] = L->smp_presp[1];
    {
        uint8_t r0[16] = {0};
        const uint8_t *R = L->smp_oob
            ? (L->smp_role == 1 ? L->smp_nr : L->smp_nc) : r0;
        if (L->smp_role == 0)
            smp_f6(L->smp_mackey, L->smp_nc, L->smp_nr, R, ioa, A1, A2, calc);
        else
            smp_f6(L->smp_mackey, L->smp_nr, L->smp_nc, R, iob, A2, A1, calc);
    }
    return memcmp(calc, L->smp_peer_dhcheck, 16) == 0;
}

/* ---- SC Confirm/Random round machinery ---- *
 * btstack/spec order: both sides send Public Key, compute DHKey,
 * then exchange Confirm+Random (1 round for Just Works / Numeric
 * Comparison, 20 rounds of f4 for Passkey Entry, one passcode bit
 * per round in Z). Peer Confirm/Random may arrive in either order;
 * flags + advance() make the exchange order-insensitive. */
static int smp_sc_total_rounds(int li) {
    return bt_gatt_links[li].smp_have_passcode ? 20 : 1;
}
static uint8_t smp_sc_z(int li, int round) {
    struct bt_gatt_link_state *L = &bt_gatt_links[li];
    if (!L->smp_have_passcode) return 0;
    uint32_t pc = L->smp_passcode % 1000000u;
    return (uint8_t)(0x80u | ((pc >> round) & 1u));
}
static void bt_smp_sc_send_confirm_random(int li, int round) {
    struct bt_gatt_link_state *L = &bt_gatt_links[li];
    uint8_t cfm[17], rnd[17], out[16];
    /* Local f4 = f4(own pub, peer pub, local nonce): initiator
     * Na = A0..AF, responder Nb = B0..BF (fixed per link). */
    uint8_t *my_nonce = (L->smp_role == 1) ? L->smp_nc : L->smp_nr;
    uint8_t base = (L->smp_role == 1) ? 0xA0 : 0xB0;
    for (int k = 0; k < 16; k++) my_nonce[k] = (uint8_t)(base + k);
    smp_f4(L->smp_ecdh_pub, L->smp_ecdh_peer, my_nonce,
           smp_sc_z(li, round), out);
    cfm[0] = 0x03;
    memcpy(cfm + 1, out, 16);
    bt_smp_send_cid6_on(li, cfm, 17);
    rnd[0] = 0x04;
    memcpy(rnd + 1, my_nonce, 16);
    bt_smp_send_cid6_on(li, rnd, 17);
    L->smp_sc_my_sent = round + 1;
}
static int bt_smp_sc_verify_peer_confirm(int li, int round) {
    struct bt_gatt_link_state *L = &bt_gatt_links[li];
    /* Peer f4 = f4(peer pub, own pub, peer nonce). */
    uint8_t *peer_nonce = (L->smp_role == 1) ? L->smp_nr : L->smp_nc;
    uint8_t exp[16];
    smp_f4(L->smp_ecdh_peer, L->smp_ecdh_pub, peer_nonce,
           smp_sc_z(li, round), exp);
    return memcmp(exp, L->smp_peer_cfm, 16) == 0;
}
static void bt_smp_sc_enter_dhcheck_phase(int li) {
    struct bt_gatt_link_state *L = &bt_gatt_links[li];
    bt_smp_sc_finish_keys(li);
    L->smp_stage = 'k';
    if (L->smp_role == 1) {
        /* Initiator sends its DHKey Check first. */
        bt_smp_sc_send_dhkey_check(li);
        if (L->smp_sc_peer_dhcheck_done) {
            if (!bt_smp_sc_verify_dhkey_check(li)) {
                bt_smp_send_pairing_failed(li, 0x04);
                return;
            }
            bt_smp_finish(li);
        }
    } else if (L->smp_sc_peer_dhcheck_done) {
        if (!bt_smp_sc_verify_dhkey_check(li)) {
            bt_smp_send_pairing_failed(li, 0x04);
            return;
        }
        bt_smp_sc_send_dhkey_check(li);
        bt_smp_finish(li);
    }
}
static void bt_smp_sc_advance(int li) {
    struct bt_gatt_link_state *L = &bt_gatt_links[li];
    if (L->smp_stage == 'k' || L->smp_stage == 'd') return;
    if (!L->smp_sc_peer_key_done || !L->smp_sc_dhkey_done) return;
    if (!L->smp_sc_peer_cfm_done || !L->smp_sc_peer_nonce_done) return;
    if (!bt_smp_sc_verify_peer_confirm(li, L->smp_sc_peer_round)) {
        bt_smp_send_pairing_failed(li, 0x04);
        return;
    }
    L->smp_sc_peer_round++;
    L->smp_sc_peer_cfm_done = 0;
    L->smp_sc_peer_nonce_done = 0;
    if (L->smp_sc_peer_round < smp_sc_total_rounds(li)) {
        if (L->smp_sc_my_sent <= L->smp_sc_peer_round)
            bt_smp_sc_send_confirm_random(li, L->smp_sc_peer_round);
    } else {
        bt_smp_sc_enter_dhcheck_phase(li);
    }
}

/* TK selection (legacy): passkey -> 16B LE passcode; else all-zero. */
static void bt_smp_derive_tk(int li) {
    struct bt_gatt_link_state *L = &bt_gatt_links[li];
    memset(L->smp_tk, 0, sizeof(L->smp_tk));
    /* OOB association (peer OOB flag set): TK comes from the OOB
     * channel — explicit TK override first, then peer OOB random,
     * then our OOB random. */
    if (L->smp_peer_oob_flag && L->smp_oob_tk_set) {
        memcpy(L->smp_tk, L->smp_oob_tk, 16);
        return;
    }
    if (L->smp_peer_oob_flag && L->smp_peer_oob_set) {
        memcpy(L->smp_tk, L->smp_peer_oob_random, 16);
        return;
    }
    if (L->smp_peer_oob_flag && L->smp_oob_random_set) {
        memcpy(L->smp_tk, L->smp_oob_random, 16);
        return;
    }
    if (L->smp_have_passcode) {
        uint32_t pc = L->smp_passcode % 1000000u;
        L->smp_tk[0] = (uint8_t)(pc & 0xFF);
        L->smp_tk[1] = (uint8_t)((pc >> 8) & 0xFF);
        L->smp_tk[2] = (uint8_t)((pc >> 16) & 0xFF);
        L->smp_tk[3] = (uint8_t)((pc >> 24) & 0xFF);
    }
}

static void bt_smp_handle_on(int li, const uint8_t *pdu, int len) {
    struct bt_gatt_link_state *L;
    if (li < 0) li = 0;
    if (li >= BT_GATT_MAX_LINKS || !bt_gatt_links[li].active) return;
    if (!pdu || len < 1) return;
    L = &bt_gatt_links[li];
    uint8_t op = pdu[0];

    switch (op) {
    case 0x01: { /* Pairing Request: peer (central) initiates. */
        if (len < 7) { bt_smp_send_pairing_failed(li, 0x04); return; }
        bt_smp_reset_link(li);
        L = &bt_gatt_links[li];
        L->smp_role = 0;
        L->smp_have_peer_req = 1;
        L->smp_io_p = pdu[1];
        L->smp_peer_oob_flag = pdu[2] & 0x01;
        L->smp_authreq = pdu[3];
        memset(L->smp_preq, 0, sizeof(L->smp_preq));
        memcpy(L->smp_preq, pdu, len < 16 ? (size_t)len : 16);
        bt_smp_derive_tk(li);
        /* Our response PDU (verbatim for c1), then send it. */
        memset(L->smp_presp, 0, sizeof(L->smp_presp));
        L->smp_presp[0] = 0x02;
        L->smp_presp[1] = 0x03;                 /* NoInputNoOutput */
        /* OOB flag: offer OOB only if peer offered it and we have
         * OOB data configured (random and/or TK). */
        L->smp_presp[2] = (L->smp_peer_oob_flag &&
                           (L->smp_oob_random_set || L->smp_oob_tk_set))
                          ? 0x01 : 0x00;
        /* AuthReq: bonding 0x01 always offered; SC 0x08 mirrored
         * from the peer request (btstack SM_AUTHREQ_* values). */
        L->smp_presp[3] = (uint8_t)(0x01 | (L->smp_authreq & 0x08));
        L->smp_presp[4] = L->smp_have_passcode ? 16 : 7;
        L->smp_presp[5] = 0x00;
        L->smp_presp[6] = 0x01;                 /* responder LTK key */
        bt_smp_send_cid6_on(li, L->smp_presp, 7);
        L->smp_oob = L->smp_presp[2] & 0x01;
        L->smp_sc = (L->smp_authreq & 0x08) && (L->smp_presp[3] & 0x08);
        if (L->smp_sc) {
            /* Secure Connections: responder sends its Public Key next. */
            bt_smp_sc_generate_keypair(li);
            bt_smp_sc_send_public_key(li);
            L->smp_stage = 'p';                 /* await peer Public Key */
        } else {
            L->smp_stage = 'a';                 /* await peer Confirm */
        }
        return;
    }
    case 0x02: { /* Pairing Response: peer is responder, we initiated. */
        static const uint8_t our_req[6] = {0x01, 0x03, 0x00, 0x01, 7, 0x00};
        if (len < 7) { bt_smp_send_pairing_failed(li, 0x04); return; }
        /* Only valid if we already sent a request as initiator. Our
         * initiator entry point is bt_smp_test_start_pairing (tests) or
         * the guest stack's own SMP via H2B CID6 (forwarded, not here).
         * A stray response with no state is a protocol error. */
        if (L->smp_stage != 'i') { bt_smp_send_pairing_failed(li, 0x04); return; }
        L->smp_role = 1;
        /* Snapshot was taken as (peer, local) at link_up; as initiator
         * the effective pair is (local, peer): swap to role order. */
        {
            uint8_t t6[6], tt;
            memcpy(t6, L->smp_ia, 6);
            memcpy(L->smp_ia, L->smp_ra, 6);
            memcpy(L->smp_ra, t6, 6);
            tt = L->smp_iat; L->smp_iat = L->smp_rat; L->smp_rat = tt;
        }
        L->smp_have_peer_req = 1;
        L->smp_io_m = pdu[1];
        L->smp_peer_oob_flag = pdu[2] & 0x01;
        L->smp_authreq = pdu[3];
        memset(L->smp_presp, 0, sizeof(L->smp_presp));
        memcpy(L->smp_presp, pdu, len < 16 ? (size_t)len : 16);
        bt_smp_derive_tk(li);
        L->smp_oob = (L->smp_preq[2] & 0x01) && L->smp_peer_oob_flag;
        L->smp_sc = (L->smp_preq[3] & 0x08) && (L->smp_presp[3] & 0x08);
        if (L->smp_sc) {
            /* SC initiator: send Public Key, await responder's. */
            bt_smp_sc_generate_keypair(li);
            bt_smp_sc_send_public_key(li);
            L->smp_stage = 'p';
            (void)our_req;
            return;
        }
        /* Initiator sends Confirm(Nc) first. */
        {

            uint8_t exp[16], cfm[17];
            for (int k = 0; k < 16; k++)
                L->smp_nc[k] = (uint8_t)(0xA0 + k);
            smp_c1(L->smp_tk, L->smp_nc, L->smp_preq, L->smp_presp,
                   L->smp_iat, L->smp_ia, L->smp_rat, L->smp_ra, exp);
            cfm[0] = 0x03;
            memcpy(cfm + 1, exp, 16);
            bt_smp_send_cid6_on(li, cfm, 17);
            L->smp_stage = 'a';
        }
        (void)our_req;
        return;
    }
    case 0x03: { /* Confirm */
        if (len < 17) { bt_smp_send_pairing_failed(li, 0x04); return; }
        if (L->smp_sc) {
            if (L->smp_stage == 'k' || L->smp_stage == 'd') {
                bt_smp_send_pairing_failed(li, 0x04);
                return;
            }
            memcpy(L->smp_peer_cfm, pdu + 1, 16);
            L->smp_sc_peer_cfm_done = 1;
            bt_smp_sc_advance(li);
            return;
        }
        if (L->smp_stage == 'a' && L->smp_role == 0) {
            /* Responder: remember peer confirm, answer with ours. */

            uint8_t exp[16], cfm[17], rnd[17];
            memcpy(L->smp_peer_cfm, pdu + 1, 16);
            for (int k = 0; k < 16; k++)
                L->smp_nr[k] = (uint8_t)(0xB0 + k);
            smp_c1(L->smp_tk, L->smp_nr, L->smp_preq, L->smp_presp,
                   L->smp_iat, L->smp_ia, L->smp_rat, L->smp_ra, exp);
            cfm[0] = 0x03;
            memcpy(cfm + 1, exp, 16);
            bt_smp_send_cid6_on(li, cfm, 17);
            rnd[0] = 0x04;
            memcpy(rnd + 1, L->smp_nr, 16);
            bt_smp_send_cid6_on(li, rnd, 17);
            L->smp_stage = 'r';                 /* await peer Random */
            return;
        }
        if (L->smp_stage == 'a' && L->smp_role == 1) {
            /* Initiator: responder Confirm must match c1(TK,Nr,...) —
             * Nr not known yet; stash and verify on Random. */
            memcpy(L->smp_peer_cfm, pdu + 1, 16);
            L->smp_stage = 'c';                 /* await responder Random */
            return;
        }
        bt_smp_send_pairing_failed(li, 0x04);
        return;
    }
    case 0x04: { /* Random */
        if (len < 17) { bt_smp_send_pairing_failed(li, 0x04); return; }
        if (L->smp_sc) {
            if (L->smp_stage == 'k' || L->smp_stage == 'd') {
                bt_smp_send_pairing_failed(li, 0x04);
                return;
            }
            /* Peer nonce lands in the initiator/responder slot by
             * peer role, not by ours: initiator peer is responder. */
            if (L->smp_role == 1) memcpy(L->smp_nr, pdu + 1, 16);
            else                  memcpy(L->smp_nc, pdu + 1, 16);
            L->smp_sc_peer_nonce_done = 1;
            bt_smp_sc_advance(li);
            return;
        }
        if (L->smp_stage == 'r' && L->smp_role == 0) {

            uint8_t exp[16], rnd_key[8];
            memcpy(L->smp_nc, pdu + 1, 16);
            smp_c1(L->smp_tk, L->smp_nc, L->smp_preq, L->smp_presp,
                   L->smp_iat, L->smp_ia, L->smp_rat, L->smp_ra, exp);
            if (memcmp(exp, L->smp_peer_cfm, 16) != 0) {
                bt_smp_send_pairing_failed(li, 0x04);
                return;
            }
            /* LTK inputs: EDIV=lrand low bits, LRAND = Nc[0..8]. */
            L->smp_ediv[0] = L->smp_nc[0];
            L->smp_ediv[1] = L->smp_nc[1];
            memcpy(L->smp_rand, L->smp_nc, 8);
            (void)rnd_key;
            bt_smp_derive_keys(li);
            bt_smp_finish(li);
            return;
        }
        if (L->smp_stage == 'c' && L->smp_role == 1) {

            uint8_t exp[16], rnd[17];
            memcpy(L->smp_nr, pdu + 1, 16);
            smp_c1(L->smp_tk, L->smp_nr, L->smp_preq, L->smp_presp,
                   L->smp_iat, L->smp_ia, L->smp_rat, L->smp_ra, exp);
            if (memcmp(exp, L->smp_peer_cfm, 16) != 0) {
                bt_smp_send_pairing_failed(li, 0x04);
                return;
            }
            rnd[0] = 0x04;
            memcpy(rnd + 1, L->smp_nc, 16);
            bt_smp_send_cid6_on(li, rnd, 17);
            L->smp_ediv[0] = L->smp_nc[0];
            L->smp_ediv[1] = L->smp_nc[1];
            memcpy(L->smp_rand, L->smp_nc, 8);
            bt_smp_derive_keys(li);
            bt_smp_finish(li);
            return;
        }
        bt_smp_send_pairing_failed(li, 0x04);
        return;
    }
    case 0x0C: { /* Pairing Public Key (Secure Connections) */
        if (!L->smp_sc) { bt_smp_send_pairing_failed(li, 0x04); return; }
        if (len < 65) { bt_smp_send_pairing_failed(li, 0x04); return; }
        memcpy(L->smp_ecdh_peer, pdu + 1, 64);
        L->smp_sc_peer_key_done = 1;
        if (!bt_smp_sc_compute_dhkey(li)) {
            bt_smp_send_pairing_failed(li, 0x04);
            return;
        }
        if (L->smp_oob) {
            /* SC OOB: no SMP Confirm/Random rounds — the Confirm
             * values travelled over the OOB channel. Nonce slots
             * take the OOB randoms (initiator: Na slot=Rb,
             * responder: Nb slot=Ra; peer slots likewise), which
             * feeds f5/f6/g2 exactly as Na/Nb do. */
            if (!L->smp_oob_random_set || !L->smp_peer_oob_set) {
                bt_smp_send_pairing_failed(li, 0x04);
                return;
            }
            if (L->smp_role == 1) {
                memcpy(L->smp_nc, L->smp_oob_random, 16);
                memcpy(L->smp_nr, L->smp_peer_oob_random, 16);
            } else {
                memcpy(L->smp_nr, L->smp_oob_random, 16);
                memcpy(L->smp_nc, L->smp_peer_oob_random, 16);
            }
            if (L->smp_peer_oob_cfm_set) {
                uint8_t exp[16];
                const uint8_t *pn = (L->smp_role == 1) ? L->smp_nr : L->smp_nc;
                smp_f4(L->smp_ecdh_peer, L->smp_ecdh_pub, pn, 0, exp);
                if (memcmp(exp, L->smp_peer_oob_cfm, 16) != 0) {
                    bt_smp_send_pairing_failed(li, 0x04);
                    return;
                }
            }
            bt_smp_sc_enter_dhcheck_phase(li);
            return;
        }
        /* Both roles answer peer Public Key with Confirm+Random
         * round 0 (responder's own PK went out after Response). */
        bt_smp_sc_send_confirm_random(li, 0);
        L->smp_stage = 'a';
        bt_smp_sc_advance(li);
        return;
    }
    case 0x0D: { /* DHKey Check (Secure Connections) */
        if (!L->smp_sc || len < 17) { bt_smp_send_pairing_failed(li, 0x04); return; }
        memcpy(L->smp_peer_dhcheck, pdu + 1, 16);
        L->smp_sc_peer_dhcheck_done = 1;
        if (L->smp_stage != 'k') return;  /* verified on phase entry */
        if (!bt_smp_sc_verify_dhkey_check(li)) {
            bt_smp_send_pairing_failed(li, 0x04);
            return;
        }
        if (L->smp_role == 0) bt_smp_sc_send_dhkey_check(li);
        bt_smp_finish(li);
        return;
    }
    case 0x05: /* Pairing Failed */
        L->smp_err = (len >= 2) ? pdu[1] : 0x04;
        L->smp_stage = 0;
        bt_smp_raise_pair_complete(li, L->smp_err);
        return;
    case 0x06: { /* Encryption Information (peer LTK) */
        if (len < 19) { bt_smp_send_pairing_failed(li, 0x04); return; }
        memcpy(L->smp_ltk, pdu + 1, 16);
        memcpy(L->smp_ediv, pdu + 17, 2);
        L->smp_bonded = 1;
        bt_bond_store(li);
        L->smp_stage = 'd';
        bt_smp_raise_pair_complete(li, 0x00);
        return;
    }
    case 0x07: /* Master Identification */
        if (len >= 11) {
            memcpy(L->smp_ediv, pdu + 1, 2);
            memcpy(L->smp_rand, pdu + 3, 8);
        }
        return;
    case 0x09: /* Identity Information */
    case 0x0A: /* Identity Address Information */
        return;
    default:
        bt_smp_send_pairing_failed(li, 0x03);
        return;
    }
}

/* Initiator entry point (tests / a future guest-drive hook): send
 * Pairing Request on CID 6 and arm the initiator state machine. */
int bt_smp_test_start_pairing(int li) {
    static const uint8_t req_base[7] = {0x01, 0x03, 0x00, 0x01, 7, 0x00, 0x01};
    uint8_t req[7];
    memcpy(req, req_base, 7);
    if (li < 0) li = 0;
    if (li >= BT_GATT_MAX_LINKS || !bt_gatt_links[li].active) return 0;
    if (bt_gatt_links[li].smp_sc_requested) req[3] |= 0x08;  /* SC bit */
    if (bt_gatt_links[li].smp_oob_random_set ||
        bt_gatt_links[li].smp_oob_tk_set ||
        bt_gatt_links[li].smp_peer_oob_set)
        req[2] = 0x01;                      /* OOB data present */
    bt_smp_reset_link(li);
    bt_gatt_links[li].smp_sc_requested = (req[3] & 0x08) ? 1 : 0;
    bt_gatt_links[li].smp_role = 1;
    bt_gatt_links[li].smp_stage = 'i';
    memset(bt_gatt_links[li].smp_preq, 0, sizeof(bt_gatt_links[li].smp_preq));
    memcpy(bt_gatt_links[li].smp_preq, req, 7);
    bt_smp_send_cid6_on(li, req, 7);
    return 1;
}

/* Test/config hooks: fixed passcode for the harness. */
void bt_smp_test_set_local_passcode(uint32_t passcode) {
    bt_gatt_links[0].smp_passcode = passcode % 1000000u;
    bt_gatt_links[0].smp_have_passcode = 1;
}
int bt_smp_test_is_bonded(int li) {
    if (li < 0) li = 0;
    if (li >= BT_GATT_MAX_LINKS) return -1;
    return bt_gatt_links[li].smp_bonded;
}
int bt_smp_test_get_ltk(int li, uint8_t out[16]) {
    if (li < 0) li = 0;
    if (!out || li >= BT_GATT_MAX_LINKS || !bt_gatt_links[li].smp_bonded)
        return 0;
    memcpy(out, bt_gatt_links[li].smp_ltk, 16);
    return 1;
}
int bt_smp_test_bond_count(void) {
    int n = 0;
    for (int i = 0; i < BT_BOND_MAX; i++) if (bt_bonds[i].valid) n++;
    return n;
}
int bt_smp_test_has_bond(const uint8_t addr[6], int addr_type) {
    return addr && bt_bond_find(addr, addr_type) ? 1 : 0;
}
void bt_smp_test_forget_bond(const uint8_t addr[6], int addr_type) {
    if (addr) bt_bond_forget_peer(addr, addr_type);
}
int bt_smp_test_stage(int li) {
    if (li < 0) li = 0;
    if (li >= BT_GATT_MAX_LINKS) return -1;
    return bt_gatt_links[li].smp_stage;
}
void bt_smp_test_respond_ltk(int li, const uint8_t ltk[16]) {
    if (li < 0) li = 0;
    if (ltk && li < BT_GATT_MAX_LINKS && bt_gatt_links[li].smp_bonded)
        memcpy(bt_gatt_links[li].smp_ltk, ltk, 16);
}
/* Test hooks: address-type control for SMP c1 (the public link_up
 * path infers peer type from the connection event; these let unit
 * tests pin both sides). Must be called after link_up. */
void bt_smp_test_set_peer_addr_type(int li, int peer_addr_type) {
    if (li < 0) li = 0;
    if (li >= BT_GATT_MAX_LINKS) return;
    bt_gatt_links[li].peer_addr_type = peer_addr_type ? 1 : 0;
    bt_gatt_links[li].peer_addr_type_set = 1;
    bt_gatt_links[li].smp_iat = peer_addr_type ? 1 : 0;
}
void bt_smp_test_set_local_random_addr(const uint8_t addr[6]) {
    if (!addr) return;
    memcpy(cyw43.bt_rand_addr, addr, 6);
    cyw43.bt_rand_addr_set = 1;
    for (int i = 0; i < BT_GATT_MAX_LINKS; i++) {
        if (bt_gatt_links[i].active) {
            memcpy(bt_gatt_links[i].smp_ra, addr, 6);
            bt_gatt_links[i].smp_rat = 1;
        }
    }
}
void bt_smp_test_set_sc_requested(int li, int on) {
    if (li < 0) li = 0;
    if (li < BT_GATT_MAX_LINKS) bt_gatt_links[li].smp_sc_requested = on ? 1 : 0;
}
int bt_smp_test_get_nc_value(int li, uint32_t *out) {
    if (li < 0) li = 0;
    if (!out || li >= BT_GATT_MAX_LINKS) return 0;
    *out = bt_gatt_links[li].smp_nc_value;
    return 1;
}
int bt_smp_test_is_sc(int li) {
    if (li < 0) li = 0;
    if (li >= BT_GATT_MAX_LINKS) return -1;
    return bt_gatt_links[li].smp_sc;
}
void bt_smp_test_clear_passcode_link(int li) {
    if (li < 0) li = 0;
    if (li < BT_GATT_MAX_LINKS) bt_gatt_links[li].smp_have_passcode = 0;
}
void bt_smp_test_set_passcode_link(int li, uint32_t passcode) {
    if (li < 0) li = 0;
    if (li >= BT_GATT_MAX_LINKS) return;
    bt_gatt_links[li].smp_passcode = passcode % 1000000u;
    bt_gatt_links[li].smp_have_passcode = 1;
}
/* Pin the role-effective SMP address snapshot for a link (the stored
 * slots are initiator/responder order). Unit tests use this to give
 * two shuttle links one consistent device pair. */
void bt_smp_test_set_smp_addrs(int li, const uint8_t ia[6], int iat,
                               const uint8_t ra[6], int rat) {
    if (li < 0) li = 0;
    if (li >= BT_GATT_MAX_LINKS || !ia || !ra) return;
    memcpy(bt_gatt_links[li].smp_ia, ia, 6);
    bt_gatt_links[li].smp_iat = iat ? 1 : 0;
    memcpy(bt_gatt_links[li].smp_ra, ra, 6);
    bt_gatt_links[li].smp_rat = rat ? 1 : 0;
}
void bt_smp_test_set_oob_random(int li, const uint8_t random16[16]) {
    if (li < 0) li = 0;
    if (li >= BT_GATT_MAX_LINKS || !random16) return;
    memcpy(bt_gatt_links[li].smp_oob_random, random16, 16);
    bt_gatt_links[li].smp_oob_random_set = 1;
}
void bt_smp_test_set_peer_oob_random(int li, const uint8_t random16[16]) {
    if (li < 0) li = 0;
    if (li >= BT_GATT_MAX_LINKS || !random16) return;
    memcpy(bt_gatt_links[li].smp_peer_oob_random, random16, 16);
    bt_gatt_links[li].smp_peer_oob_set = 1;
}
void bt_smp_test_set_peer_oob_confirm(int li, const uint8_t confirm16[16]) {
    if (li < 0) li = 0;
    if (li >= BT_GATT_MAX_LINKS || !confirm16) return;
    memcpy(bt_gatt_links[li].smp_peer_oob_cfm, confirm16, 16);
    bt_gatt_links[li].smp_peer_oob_cfm_set = 1;
}
void bt_smp_test_set_oob_tk(int li, const uint8_t tk16[16]) {
    if (li < 0) li = 0;
    if (li >= BT_GATT_MAX_LINKS || !tk16) return;
    memcpy(bt_gatt_links[li].smp_oob_tk, tk16, 16);
    bt_gatt_links[li].smp_oob_tk_set = 1;
}
int bt_smp_test_is_oob(int li) {
    if (li < 0) li = 0;
    if (li >= BT_GATT_MAX_LINKS) return -1;
    return bt_gatt_links[li].smp_oob;
}
void bt_smp_test_set_bond_file(const char *path) {
    bt_bond_set_file(path);
}
void bt_smp_test_clear_bonds(void) {
    memset(bt_bonds, 0, sizeof(bt_bonds));
}
int bt_smp_test_load_bonds(void) {
    bt_bond_file_loaded = 0;
    return bt_bond_load_file();
}
int bt_smp_test_dispatch(int li, const uint8_t *pdu, int len) {
    if (li < 0) li = 0;
    if (li >= BT_GATT_MAX_LINKS || !bt_gatt_links[li].active) return 0;
    bt_smp_handle_on(li, pdu, len);
    return 1;
}


/* =====================================================================
 * P-256 (secp256r1) for SMP Secure Connections.
 * Field arithmetic follows the public-domain µECC vli_* structure
 * (32-bit words): schoolbook multiply + vli_mmod_fast reduction
 * (NSA Suite-B routines), affine double-and-add scalar multiplication.
 * Verified against NIST vectors in test_p256_ecdh.
 * ===================================================================== */
typedef uint32_t p256w_t;
typedef struct { p256w_t v[8]; } p256_t;

static const p256_t P256_P = {{0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0x00000000u,
                               0x00000000u, 0x00000000u, 0x00000001u, 0xFFFFFFFFu}};
static const p256_t P256_A = {{0xFFFFFFFCu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0x00000000u,
                               0x00000000u, 0x00000000u, 0x00000001u, 0xFFFFFFFFu}};
static const p256_t P256_B = {{0x27D2604Bu, 0x3BCE3C3Eu, 0xCC53B0F6u, 0x651D06B0u,
                               0x769886BCu, 0xB3EBBD55u, 0xAA3A93E7u, 0x5AC635D8u}};
static const p256_t P256_GX = {{0xD898C296u, 0xF4A13945u, 0x2DEB33A0u, 0x77037D81u,
                                0x63A440F2u, 0xF8BCE6E5u, 0xE12C4247u, 0x6B17D1F2u}};
static const p256_t P256_GY = {{0x37BF51F5u, 0xCBB64068u, 0x6B315ECEu, 0x2BCE3357u,
                                0x7C0F9E16u, 0x8EE7EB4Au, 0xFE1A7F9Bu, 0x4FE342E2u}};

static int p256_is_zero(const p256_t *a) {
    uint32_t z = 0;
    for (int i = 0; i < 8; i++) z |= a->v[i];
    return z == 0;
}
static int p256_equal(const p256_t *a, const p256_t *b) {
    uint32_t d = 0;
    for (int i = 0; i < 8; i++) d |= a->v[i] ^ b->v[i];
    return d == 0;
}
static void p256_from_le(p256_t *out, const uint8_t in[32]) {
    for (int i = 0; i < 8; i++)
        out->v[i] = (uint32_t)in[4*i] | ((uint32_t)in[4*i+1] << 8) |
                    ((uint32_t)in[4*i+2] << 16) | ((uint32_t)in[4*i+3] << 24);
}
static void p256_to_le(const p256_t *a, uint8_t out[32]) {
    for (int i = 0; i < 8; i++) {
        out[4*i]   = (uint8_t)(a->v[i] & 0xFF);
        out[4*i+1] = (uint8_t)((a->v[i] >> 8) & 0xFF);
        out[4*i+2] = (uint8_t)((a->v[i] >> 16) & 0xFF);
        out[4*i+3] = (uint8_t)((a->v[i] >> 24) & 0xFF);
    }
}
static int p256_cmp(const p256_t *a, const p256_t *b) {
    for (int i = 7; i >= 0; i--) {
        if (a->v[i] < b->v[i]) return -1;
        if (a->v[i] > b->v[i]) return 1;
    }
    return 0;
}
/* vli_add/vli_sub returning carry/borrow (µECC semantics). */
static uint32_t p256_vadd(p256_t *r, const p256_t *a, const p256_t *b) {
    uint64_t c = 0;
    for (int i = 0; i < 8; i++) {
        uint64_t t = (uint64_t)a->v[i] + b->v[i] + c;
        r->v[i] = (uint32_t)t;
        c = t >> 32;
    }
    return (uint32_t)c;
}
static uint32_t p256_vsub(p256_t *r, const p256_t *a, const p256_t *b) {
    uint64_t borrow = 0;
    for (int i = 0; i < 8; i++) {
        uint64_t t = (uint64_t)a->v[i] - b->v[i] - borrow;
        r->v[i] = (uint32_t)t;
        borrow = (t >> 63) & 1;
    }
    return (uint32_t)borrow;
}
static void p256_addmod(const p256_t *a, const p256_t *b, p256_t *out) {
    p256_t r;
    uint32_t c = p256_vadd(&r, a, b);
    if (c || p256_cmp(&r, &P256_P) >= 0) p256_vsub(&r, &r, &P256_P);
    *out = r;
}
static void p256_submod(const p256_t *a, const p256_t *b, p256_t *out) {
    p256_t r;
    uint32_t borrow = p256_vsub(&r, a, b);
    if (borrow) p256_vadd(&r, &r, &P256_P);
    *out = r;
}
/* vli_mmod_fast (word-size-4 form), transcribed from µECC. */
static void p256_reduce512(const uint32_t product[16], p256_t *out) {
    p256_t result, tmp;
    int carry;
    for (int i = 0; i < 8; i++) result.v[i] = product[i];
    /* s1 */
    tmp.v[0] = tmp.v[1] = tmp.v[2] = 0;
    tmp.v[3] = product[11]; tmp.v[4] = product[12];
    tmp.v[5] = product[13]; tmp.v[6] = product[14];
    tmp.v[7] = product[15];
    carry = (int)p256_vadd(&tmp, &tmp, &tmp);
    carry += (int)p256_vadd(&result, &result, &tmp);
    /* s2 */
    tmp.v[3] = product[12]; tmp.v[4] = product[13];
    tmp.v[5] = product[14]; tmp.v[6] = product[15];
    tmp.v[7] = 0;
    carry += (int)p256_vadd(&tmp, &tmp, &tmp);
    carry += (int)p256_vadd(&result, &result, &tmp);
    /* s3 */
    tmp.v[0] = product[8]; tmp.v[1] = product[9]; tmp.v[2] = product[10];
    tmp.v[3] = tmp.v[4] = tmp.v[5] = 0;
    tmp.v[6] = product[14]; tmp.v[7] = product[15];
    carry += (int)p256_vadd(&result, &result, &tmp);
    /* s4 */
    tmp.v[0] = product[9]; tmp.v[1] = product[10]; tmp.v[2] = product[11];
    tmp.v[3] = product[13]; tmp.v[4] = product[14]; tmp.v[5] = product[15];
    tmp.v[6] = product[13]; tmp.v[7] = product[8];
    carry += (int)p256_vadd(&result, &result, &tmp);
    /* d1 */
    tmp.v[0] = product[11]; tmp.v[1] = product[12]; tmp.v[2] = product[13];
    tmp.v[3] = tmp.v[4] = tmp.v[5] = 0;
    tmp.v[6] = product[8]; tmp.v[7] = product[10];
    carry -= (int)p256_vsub(&result, &result, &tmp);
    /* d2 */
    tmp.v[0] = product[12]; tmp.v[1] = product[13];
    tmp.v[2] = product[14]; tmp.v[3] = product[15];
    tmp.v[4] = tmp.v[5] = 0;
    tmp.v[6] = product[9]; tmp.v[7] = product[11];
    carry -= (int)p256_vsub(&result, &result, &tmp);
    /* d3 */
    tmp.v[0] = product[13]; tmp.v[1] = product[14]; tmp.v[2] = product[15];
    tmp.v[3] = product[8]; tmp.v[4] = product[9]; tmp.v[5] = product[10];
    tmp.v[6] = 0; tmp.v[7] = product[12];
    carry -= (int)p256_vsub(&result, &result, &tmp);
    /* d4 */
    tmp.v[0] = product[14]; tmp.v[1] = product[15]; tmp.v[2] = 0;
    tmp.v[3] = product[9]; tmp.v[4] = product[10]; tmp.v[5] = product[11];
    tmp.v[6] = 0; tmp.v[7] = product[13];
    carry -= (int)p256_vsub(&result, &result, &tmp);

    if (carry < 0) {
        do { carry += (int)p256_vadd(&result, &result, &P256_P); } while (carry < 0);
    } else {
        while (carry || p256_cmp(&P256_P, &result) != 1) {
            carry -= (int)p256_vsub(&result, &result, &P256_P);
        }
    }
    *out = result;
}
static void p256_mul(const p256_t *a, const p256_t *b, p256_t *out) {
    uint32_t prod[16] = {0};
    for (int i = 0; i < 8; i++) {
        uint64_t carry = 0;
        for (int j = 0; j < 8; j++) {
            uint64_t t = (uint64_t)a->v[i] * b->v[j] + prod[i + j] + carry;
            prod[i + j] = (uint32_t)t;
            carry = t >> 32;
        }
        {
            uint64_t t = (uint64_t)prod[i + 8] + carry;
            prod[i + 8] = (uint32_t)t;
            /* carry out of the top limb folds into prod[i+9] the same
             * way the next row's inner loop will pick it up only if
             * i+9 < 16; for i=7 the overflow beyond 512 bits is dropped
             * here and handled correctly because the true carry out of
             * limb 15 is zero for inputs < p (product < p^2 < 2^512). */
            (void)t;
        }
    }
    p256_reduce512(prod, out);
}
static void p256_sqr(const p256_t *a, p256_t *out) { p256_mul(a, a, out); }
static void p256_mod_inv(const p256_t *a, p256_t *out) {
    static const uint32_t exp_l[8] = {0xFFFFFFFDu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0x00000000u,
                                      0x00000000u, 0x00000000u, 0x00000001u, 0xFFFFFFFFu};
    p256_t result = {{1,0,0,0,0,0,0,0}};
    p256_t base = *a;
    for (int i = 0; i < 256; i++) {
        int limb = i / 32, bit = i % 32;
        if ((exp_l[limb] >> bit) & 1u) {
            p256_t t; p256_mul(&result, &base, &t); result = t;
        }
        if (i != 255) { p256_t t; p256_mul(&base, &base, &t); base = t; }
    }
    *out = result;
}
typedef struct { p256_t x, y; int inf; } p256_point_t;
static void p256_point_add(const p256_point_t *P, const p256_point_t *Q,
                           p256_point_t *R) {
    p256_t num, den, m, t1, t2;
    if (P->inf) { *R = *Q; return; }
    if (Q->inf) { *R = *P; return; }
    if (p256_equal(&P->x, &Q->x)) {
        p256_addmod(&P->y, &Q->y, &t2);
        if (p256_is_zero(&t2)) { R->inf = 1; return; }
        p256_sqr(&P->x, &t1);                    /* x^2 */
        p256_addmod(&t1, &t1, &num);             /* 2x^2 */
        p256_addmod(&num, &t1, &num);            /* 3x^2 */
        p256_addmod(&num, &P256_A, &num);        /* 3x^2 + a */
        p256_addmod(&P->y, &P->y, &den);         /* 2y */
    } else {
        p256_submod(&Q->y, &P->y, &num);
        p256_submod(&Q->x, &P->x, &den);
    }
    p256_mod_inv(&den, &t2);
    p256_mul(&num, &t2, &m);
    p256_sqr(&m, &t1);
    p256_submod(&t1, &P->x, &t1);
    p256_submod(&t1, &Q->x, &R->x);
    p256_submod(&P->x, &R->x, &t2);
    p256_mul(&m, &t2, &t1);
    p256_submod(&t1, &P->y, &R->y);
    R->inf = 0;
}
static void p256_point_mul(const uint8_t k_le[32], const p256_point_t *P,
                           p256_point_t *R) {
    p256_point_t acc = { .inf = 1 };
    p256_point_t cur = *P;
    for (int i = 0; i < 256; i++) {
        int bit = (k_le[i / 8] >> (i % 8)) & 1;
        if (bit) {
            p256_point_t t; p256_point_add(&acc, &cur, &t); acc = t;
        }
        if (i != 255) {
            p256_point_t t; p256_point_add(&cur, &cur, &t); cur = t;
        }
    }
    *R = acc;
}
static int p256_validate_pubkey(const uint8_t pub_le[64]) {
    p256_t x, y, x2, x3, ax, rhs;
    p256_from_le(&x, pub_le);
    p256_from_le(&y, pub_le + 32);
    if (p256_cmp(&x, &P256_P) >= 0 || p256_cmp(&y, &P256_P) >= 0) return 0;
    if (p256_is_zero(&x) && p256_is_zero(&y)) return 0;
    p256_sqr(&x, &x2);
    p256_mul(&x2, &x, &x3);
    p256_mul(&P256_A, &x, &ax);
    p256_addmod(&x3, &ax, &rhs);
    p256_addmod(&rhs, &P256_B, &rhs);
    p256_sqr(&y, &x2);
    return p256_equal(&x2, &rhs);
}
static void p256_make_keypair(const uint8_t priv_le[32], uint8_t pub_le[64]) {
    p256_point_t G = { P256_GX, P256_GY, 0 };
    p256_point_t Q;
    p256_point_mul(priv_le, &G, &Q);
    p256_to_le(&Q.x, pub_le);
    p256_to_le(&Q.y, pub_le + 32);
}
static int p256_dhkey(const uint8_t priv_le[32], const uint8_t peer_pub_le[64],
                      uint8_t out_x_le[32]) {
    p256_point_t P, R;
    if (!p256_validate_pubkey(peer_pub_le)) return 0;
    p256_from_le(&P.x, peer_pub_le);
    p256_from_le(&P.y, peer_pub_le + 32);
    P.inf = 0;
    p256_point_mul(priv_le, &P, &R);
    if (R.inf) return 0;
    p256_to_le(&R.x, out_x_le);
    return 1;
}

/* Test hook: multi-block AES-CMAC chain (f4/f5/f6 input lengths). */
int bt_cmac_test_chain(const uint8_t key[16], const uint8_t *msg, int len,
                       uint8_t out[16]) {
    if (!key || !msg || !out || len < 0 || len > 65535) return 0;
    aes_cmac_chain(key, msg, len, out);
    return 1;
}

/* Test hooks for the P-256 primitive (unit coverage without
 * widening the public header). */
int bt_p256_test_make_keypair(uint8_t priv_byte, uint8_t pub[64]) {
    uint8_t priv[32] = {0};
    priv[0] = priv_byte;
    if (!pub || priv_byte == 0) return 0;
    p256_make_keypair(priv, pub);
    return 1;
}
int bt_p256_test_dhkey(uint8_t priv_byte, const uint8_t peer_pub[64],
                       uint8_t out_x[32]) {
    uint8_t priv[32] = {0};
    priv[0] = priv_byte;
    if (!peer_pub || !out_x || priv_byte == 0) return 0;
    return p256_dhkey(priv, peer_pub, out_x);
}

/* ATT Error Response helper. */
static void bt_gatt_send_error(uint16_t conn, uint8_t req_op, uint16_t handle,
                               uint8_t err) {
    uint8_t r[5] = { 0x01, req_op, handle & 0xFF, (handle >> 8) & 0xFF, err };
    bt_gatt_send_acl(conn, r, 5);
}

/* Server-side emit: queue one Handle-Value Notification (0x1B) or
 * Indication (0x1D) for value handle h with payload v/vn. Returns 1 if
 * queued (link up, CCCD armed, no indication outstanding, no slot busy),
 * 0 otherwise. The poll loop drains the slot as an HCI ACL. Indications
 * arm ind_pending until the peer's Confirmation (0x1E). Link index li<0
 * means "link 0" (legacy callers). */
int bt_gatt_notify_on(int li, uint16_t h, const uint8_t *v, int vn, int indicate) {
    int idx = -1;
    if (li < 0) li = 0;
    if (li >= BT_GATT_MAX_LINKS || !bt_gatt_links[li].active) return 0;
    if (!bt_gatt_attr_by_handle(h, &idx)) return 0;
    if (indicate && bt_gatt_links[li].ind_pending) return 0;
    if (bt_gatt_links[li].ntf_queued) return 0;
    if (!bt_gatt_cccd_on(li, h, indicate)) return 0;
    if (vn < 0) vn = 0;
    if (vn > BT_GATT_MAX_VALUE) vn = BT_GATT_MAX_VALUE;
    if (vn > 0 && v) memcpy(bt_gatt_links[li].ntf_value, v, (size_t)vn);
    bt_gatt_links[li].ntf_vlen = (uint8_t)vn;
    bt_gatt_links[li].ntf_handle = h;
    bt_gatt_links[li].ntf_indicate = indicate ? 1 : 0;
    bt_gatt_links[li].ntf_queued = 1;
    if (indicate) bt_gatt_links[li].ind_pending = 1;
    /* Legacy mirror (link 0 fast path). */
    if (li == 0) {
        if (vn > 0 && v) memcpy(bt_gatt_ntf_value, v, (size_t)vn);
        bt_gatt_ntf_vlen = (uint8_t)vn;
        bt_gatt_ntf_handle = h;
        bt_gatt_ntf_indicate = indicate ? 1 : 0;
        bt_gatt_ntf_queued = 1;
        if (indicate) bt_gatt_ind_pending = 1;
    }
    return 1;
}
int bt_gatt_notify(uint16_t h, const uint8_t *v, int vn, int indicate) {
    return bt_gatt_notify_on(0, h, v, vn, indicate);
}

/* Drain the notify/indicate outbox as one HCI ACL (called from the poll
 * loop so server emits interleave safely with request/response traffic).
 * Also routes a copy onto the room bus so a peer central (two-instance
 * GATT) sees the server emit, not just the local guest. Drains ALL
 * active links (per-link slots), link 0 first. */
static void bt_gatt_poll_notify(void) {
    uint8_t pdu[3 + BT_GATT_MAX_VALUE];
    for (int li = 0; li < BT_GATT_MAX_LINKS; li++) {
        if (!bt_gatt_links[li].ntf_queued || !bt_gatt_links[li].active)
            continue;
        pdu[0] = bt_gatt_links[li].ntf_indicate ? 0x1D : 0x1B;
        pdu[1] = bt_gatt_links[li].ntf_handle & 0xFF;
        pdu[2] = (bt_gatt_links[li].ntf_handle >> 8) & 0xFF;
        if (bt_gatt_links[li].ntf_vlen)
            memcpy(pdu + 3, bt_gatt_links[li].ntf_value,
                   bt_gatt_links[li].ntf_vlen);
        bt_gatt_links[li].ntf_queued = 0;
        if (li == 0) bt_gatt_ntf_queued = 0;
        bt_gatt_send_acl(bt_gatt_links[li].handle,
                         pdu, 3 + bt_gatt_links[li].ntf_vlen);
        bt_gatt_route_room_att_on(li, pdu, 3 + bt_gatt_links[li].ntf_vlen);
    }
    if (!bt_gatt_ntf_queued || !bt_gatt_link.active) return;
    pdu[0] = bt_gatt_ntf_indicate ? 0x1D : 0x1B;
    pdu[1] = bt_gatt_ntf_handle & 0xFF;
    pdu[2] = (bt_gatt_ntf_handle >> 8) & 0xFF;
    if (bt_gatt_ntf_vlen) memcpy(pdu + 3, bt_gatt_ntf_value, bt_gatt_ntf_vlen);
    bt_gatt_ntf_queued = 0;
    bt_gatt_send_acl(bt_gatt_link.handle ? bt_gatt_link.handle : 0x0042,
                     pdu, 3 + bt_gatt_ntf_vlen);
    bt_gatt_route_room_att(pdu, 3 + bt_gatt_ntf_vlen);
}

/* ATT opcode classes: server responses (incl. notifications) vs
 * client requests. Room frames carrying a response opcode are the
 * peer-server's answer routed back to the requesting central. */
static int bt_gatt_att_is_response(uint8_t op) {
    switch (op) {
    case 0x01: case 0x03: case 0x05: case 0x07: case 0x09: case 0x0B:
    case 0x0D: case 0x0F: case 0x11: case 0x13: case 0x17: case 0x19:
    case 0x1B: case 0x1D:
        return 1;
    default:
        return 0;
    }
}

/* Deliver a peer-server ATT response/notify as HCI ACL to OUR guest
 * (it is the GATT client that requested it). Link index selects the
 * HCI handle + per-link indication state. */
static void bt_gatt_deliver_room_resp(int li, const uint8_t *att, int att_len) {
    uint8_t resp[BT_GATT_MTU];
    if (att_len < 1) return;
    if (li < 0) li = 0;
    if (li >= BT_GATT_MAX_LINKS || !bt_gatt_links[li].active) return;
    int n = att_len > 60 ? 60 : att_len;
    memcpy(resp, att, (size_t)n);
    if (att[0] == 0x1D) {
        /* Peer indication: our stack must confirm (spec: exactly one
         * outstanding indication per link). Confirmation goes back on
         * the room bus to the peer server. */
        uint8_t cfm[1] = { 0x1E };
        bt_gatt_route_room_att_on(li, cfm, 1);
    }
    bt_gatt_send_acl(bt_gatt_links[li].handle, resp, n);
}

/* Route one ATT PDU onto the room bus addressed to the link peer
 * (dst = peer MAC, src = our MAC, ethertype 0x88B6). Used for client
 * requests issued when the peer (not loopback) owns the server DB,
 * indication confirmations, and server emits. No-op without vnet.
 * _on(li) targets one link; unqualified = link 0 (legacy callers). */
static void bt_gatt_route_room_att_on(int li, const uint8_t *att, int att_len) {
    uint8_t f[14 + 6 + 1 + 64];
    if (!vnet.enabled || cyw43.vnet_port < 0) return;
    if (li < 0) li = 0;
    if (li >= BT_GATT_MAX_LINKS || !bt_gatt_links[li].active) return;
    if (att_len < 1 || att_len > 64) return;
    memcpy(f, bt_gatt_links[li].peer, 6);
    memcpy(f + 6, cyw43.mac_addr, 6);
    f[12] = 0x88; f[13] = 0xB6;
    memcpy(f + 14, bt_gatt_links[li].peer, 6);
    f[20] = (uint8_t)att_len;
    memcpy(f + 21, att, (size_t)att_len);
    vnet_tx_frame(cyw43.vnet_port, f, 21 + att_len);
}
static void bt_gatt_route_room_att(const uint8_t *att, int att_len) {
    bt_gatt_route_room_att_on(0, att, att_len);
}

/* Serve one ATT request PDU from the guest-as-central... no: from the
 * ROOM central (peer instance acting as GATT client). Responses go back
 * as HCI ACL so the guest btstack stack can complete its ATT client ops;
 * requests the guest itself emits (as server, type 0x02 H2B ACL) are
 * handled by bt_gatt_handle_local_acl() below. Shared by the room path
 * and the H2B loopback path (same DB, same wire format). Link index
 * li<0 = link 0 (loopback fast path): MTU/CCCD/prep state is per-link. */
static void bt_gatt_handle_room_att_on(int li, const uint8_t *att, int att_len,
                                       const uint8_t *src_mac) {
    uint16_t conn;
    if (li < 0) li = 0;
    if (li >= BT_GATT_MAX_LINKS || !bt_gatt_links[li].active) return;
    conn = bt_gatt_links[li].handle;
    if (att_len < 1) return;
    uint8_t op = att[0];
    uint8_t resp[BT_GATT_MTU];
    int rlen = 0;
    switch (op) {
    case 0x02: { /* Exchange MTU Request: record per-link, answer 64. */
        uint16_t peer_mtu = att_len >= 3 ? (att[1] | (att[2] << 8)) : 23;
        if (peer_mtu < 23) peer_mtu = 23;
        if (peer_mtu > BT_GATT_MTU) peer_mtu = BT_GATT_MTU;
        bt_gatt_links[li].peer_mtu = peer_mtu;
        resp[0] = 0x03;
        resp[1] = BT_GATT_MTU & 0xFF; resp[2] = BT_GATT_MTU >> 8;
        rlen = 3;
        break;
    }
    case 0x04: { /* Find Information Request */
        if (att_len < 5) break;
        uint16_t h1 = att[1] | (att[2] << 8), h2 = att[3] | (att[4] << 8);
        /* One format per response (0x01 = 16-bit, 0x02 = 128-bit),
         * chosen by the first row in range; a mixed DB is paged by the
         * client re-requesting after the last handle. */
        int fmt = 0x01;
        for (int i = 0; i < bt_gatt_nattrs; i++) {
            uint16_t h = bt_gatt_attrs[i].handle;
            if (h < h1 || h > h2) continue;
            fmt = bt_gatt_attr_is_uuid128(&bt_gatt_attrs[i]) ? 0x02 : 0x01;
            break;
        }
        int ent = fmt == 0x02 ? 18 : 4;
        resp[0] = 0x05; resp[1] = (uint8_t)fmt;
        rlen = 2;
        for (int i = 0; i < bt_gatt_nattrs && rlen + ent <= BT_GATT_MTU - 4; i++) {
            uint16_t h = bt_gatt_attrs[i].handle;
            if (h < h1 || h > h2) continue;
            if ((bt_gatt_attr_is_uuid128(&bt_gatt_attrs[i]) ? 0x02 : 0x01) != fmt) continue;
            resp[rlen++] = h & 0xFF; resp[rlen++] = (h >> 8) & 0xFF;
            if (fmt == 0x02) {
                memcpy(resp + rlen, bt_gatt_attrs[i].uuid128, 16);
                rlen += 16;
            } else {
                resp[rlen++] = bt_gatt_attrs[i].uuid & 0xFF;
                resp[rlen++] = (bt_gatt_attrs[i].uuid >> 8) & 0xFF;
            }
        }
        if (rlen == 2) { bt_gatt_send_error(conn, op, h1, 0x0A); return; }
        break;
    }
    case 0x06: { /* Find By Type Value Request (service discovery by
                    * UUID+value): [h1, h2, uuid16, value...]. Our only
                    * group row is the GAP primary service at 0x0010. */
        if (att_len < 7) break;
        uint16_t h1 = att[1] | (att[2] << 8), h2 = att[3] | (att[4] << 8);
        /* Type length is implicit: 16-bit when a row matches att[5..6],
         * else 128-bit (att[5..20]) when the PDU is long enough. */
        int ulen = 2;
        for (int i = 0; i < bt_gatt_nattrs; i++) {
            if (!bt_gatt_attr_is_uuid128(&bt_gatt_attrs[i]) &&
                bt_gatt_attrs[i].uuid == (uint16_t)(att[5] | (att[6] << 8))) {
                break;
            }
            if (i == bt_gatt_nattrs - 1 && att_len >= 21) ulen = 16;
        }
        if (att_len < 5 + ulen) break;
        int vlen = att_len - 5 - ulen;
        const uint8_t *val = att + 5 + ulen;
        resp[0] = 0x07;
        rlen = 1;
        for (int i = 0; i < bt_gatt_nattrs; i++) {
            if (!bt_gatt_uuid_eq(&bt_gatt_attrs[i], att + 5, ulen)) continue;
            uint16_t h = bt_gatt_attrs[i].handle;
            if (h < h1 || h > h2) continue;
            if (bt_gatt_attrs[i].vlen != vlen ||
                (vlen && memcmp(bt_gatt_attrs[i].value, val, vlen))) continue;
            /* Found-group handle range: this handle..next group start-1
             * (or h2). Single service here: clamp to h2. */
            uint16_t hend = h2;
            for (int j = 0; j < bt_gatt_nattrs; j++) {
                if (bt_gatt_attr_is_group(&bt_gatt_attrs[j]) &&
                    bt_gatt_attrs[j].handle > h &&
                    bt_gatt_attrs[j].handle - 1 < hend)
                    hend = bt_gatt_attrs[j].handle - 1;
            }
            if (rlen + 4 > BT_GATT_MTU - 4) break;
            resp[rlen++] = h & 0xFF; resp[rlen++] = (h >> 8) & 0xFF;
            resp[rlen++] = hend & 0xFF; resp[rlen++] = (hend >> 8) & 0xFF;
        }
        if (rlen == 1) { bt_gatt_send_error(conn, op, h1, 0x0A); return; }
        break;
    }
    case 0x08: { /* Read By Type Request */
        if (att_len < 7) break;
        uint16_t h1 = att[1] | (att[2] << 8), h2 = att[3] | (att[4] << 8);
        int ulen = att_len - 5;   /* 2 = 16-bit type, 16 = 128-bit */
        if (ulen != 2 && ulen != 16) {
            bt_gatt_send_error(conn, op, h1, 0x0D); return;
        }
        resp[0] = 0x09; resp[1] = 0;  /* length filled below */
        rlen = 2;
        int pair_len = 0;
        for (int i = 0; i < bt_gatt_nattrs; i++) {
            uint16_t h = bt_gatt_attrs[i].handle;
            if (h < h1 || h > h2) continue;
            if (!bt_gatt_uuid_eq(&bt_gatt_attrs[i], att + 5, ulen)) continue;
            int need = 2 + bt_gatt_attrs[i].vlen;
            if (pair_len == 0) pair_len = need;
            if (need != pair_len || rlen + need > BT_GATT_MTU - 4) break;
            resp[rlen++] = h & 0xFF; resp[rlen++] = (h >> 8) & 0xFF;
            memcpy(resp + rlen, bt_gatt_attrs[i].value, bt_gatt_attrs[i].vlen);
            rlen += bt_gatt_attrs[i].vlen;
        }
        if (rlen == 2) { bt_gatt_send_error(conn, op, h1, 0x0A); return; }
        resp[1] = (uint8_t)pair_len;
        break;
    }
    case 0x0A: { /* Read Request */
        if (att_len < 3) break;
        uint16_t h = att[1] | (att[2] << 8);
        int idx = -1;
        if (!bt_gatt_attr_by_handle(h, &idx)) {
            bt_gatt_send_error(conn, op, h, 0x0A); return;
        }
        resp[0] = 0x0B;
        int n = bt_gatt_attrs[idx].vlen;
        if (n > BT_GATT_MTU - 1) n = BT_GATT_MTU - 1;
        memcpy(resp + 1, bt_gatt_attrs[idx].value, (size_t)n);
        rlen = 1 + n;
        break;
    }
    case 0x0E: { /* Read Multiple Request: [h1, h2, ...] concatenated.
                    * Truncated to the MTU-60 response budget. */
        if (att_len < 3 || ((att_len - 1) & 1)) {
            bt_gatt_send_error(conn, op,
                               att_len >= 3 ? (att[1] | (att[2] << 8)) : 0,
                               0x0D); return;  /* invalid PDU length */
        }
        resp[0] = 0x0F;
        rlen = 1;
        for (int o = 1; o + 1 < att_len; o += 2) {
            uint16_t h = att[o] | (att[o + 1] << 8);
            int idx = -1;
            if (!bt_gatt_attr_by_handle(h, &idx)) {
                bt_gatt_send_error(conn, op, h, 0x0A); return;
            }
            int n = bt_gatt_attrs[idx].vlen;
            if (rlen + n > BT_GATT_MTU - 4) break;  /* budget: truncate, still respond */
            memcpy(resp + rlen, bt_gatt_attrs[idx].value, (size_t)n);
            rlen += n;
        }
        break;
    }
    case 0x0C: { /* Read Blob Request */
        if (att_len < 5) break;
        uint16_t h = att[1] | (att[2] << 8);
        uint16_t off = att[3] | (att[4] << 8);
        int idx = -1;
        if (!bt_gatt_attr_by_handle(h, &idx)) {
            bt_gatt_send_error(conn, op, h, 0x0A); return;
        }
        if (off > bt_gatt_attrs[idx].vlen) {
            bt_gatt_send_error(conn, op, h, 0x07); return;  /* invalid offset */
        }
        resp[0] = 0x0D;
        int n = 0;
        if (off < bt_gatt_attrs[idx].vlen) {
            n = bt_gatt_attrs[idx].vlen - off;
            if (n > BT_GATT_MTU - 1) n = BT_GATT_MTU - 1;
            memcpy(resp + 1, bt_gatt_attrs[idx].value + off, (size_t)n);
        }
        rlen = 1 + n;
        break;
    }
    case 0x10: { /* Read By Group Type Request (service discovery) */
        if (att_len < 7) break;
        uint16_t h1 = att[1] | (att[2] << 8), h2 = att[3] | (att[4] << 8);
        int ulen = att_len - 5;   /* 2 = 16-bit group type, 16 = 128-bit */
        if (ulen != 2 && ulen != 16) {
            bt_gatt_send_error(conn, op, h1, 0x0D); return;
        }
        /* Primary-service declarations only: 0x2800, or any 128-bit type
         * the guest advertised as a service (rows must be group rows). */
        if (ulen == 2 && !(att[5] == 0x00 && att[6] == 0x28)) {
            bt_gatt_send_error(conn, op, h1, 0x10); return;  /* unsupported */
        }
        resp[0] = 0x11; resp[1] = 0;  /* length filled below */
        rlen = 2;
        int grp_len = 0;
        for (int i = 0; i < bt_gatt_nattrs; i++) {
            if (!bt_gatt_attr_is_group(&bt_gatt_attrs[i])) continue;
            if (!bt_gatt_uuid_eq(&bt_gatt_attrs[i], att + 5, ulen)) continue;
            uint16_t h = bt_gatt_attrs[i].handle;
            if (h < h1 || h > h2) continue;
            /* end-group-handle = last handle in DB (single service). */
            uint16_t hend = bt_gatt_attrs[bt_gatt_nattrs - 1].handle;
            if (hend > h2) hend = h2;
            int need = 2 + 2 + bt_gatt_attrs[i].vlen;
            if (grp_len == 0) grp_len = need;
            if (need != grp_len || rlen + need > BT_GATT_MTU - 4) break;
            resp[rlen++] = h & 0xFF; resp[rlen++] = (h >> 8) & 0xFF;
            resp[rlen++] = hend & 0xFF; resp[rlen++] = (hend >> 8) & 0xFF;
            memcpy(resp + rlen, bt_gatt_attrs[i].value, bt_gatt_attrs[i].vlen);
            rlen += bt_gatt_attrs[i].vlen;
        }
        if (rlen == 2) { bt_gatt_send_error(conn, op, h1, 0x0A); return; }
        resp[1] = (uint8_t)grp_len;
        break;
    }
    case 0x12: { /* Write Request */
        if (att_len < 3) break;
        uint16_t h = att[1] | (att[2] << 8);
        int idx = -1;
        if (!bt_gatt_attr_by_handle(h, &idx)) {
            bt_gatt_send_error(conn, op, h, 0x0A); return;
        }
        if (!(bt_gatt_attrs[idx].props & 0x08)) {
            bt_gatt_send_error(conn, op, h, 0x03); return;  /* not writable */
        }
        int n = att_len - 3;
        if (n > BT_GATT_MAX_VALUE) n = BT_GATT_MAX_VALUE;
        if (n > 0) memcpy(bt_gatt_attrs[idx].value, att + 3, (size_t)n);
        bt_gatt_attrs[idx].vlen = (uint8_t)n;
        /* CCCD write of 0x0001/0x0002 arms notify/indicate on the
         * preceding value handle; mirror scratch writes (0x0012) into
         * the notify source (0x0014) so Write -> notify round-trips. */
        if (bt_gatt_attrs[idx].uuid == 0x2902 && n == 2) {
            uint16_t cfg = att[3] | ((uint16_t)att[4] << 8);
            if ((cfg & ~0x0003u) != 0) {
                bt_gatt_send_error(conn, op, h, 0x0D); return;  /* bad value */
            }
            bt_gatt_links[li].cccd_cfg = cfg;
        }
        if (h == 0x0012) {
            int j = -1;
            if (bt_gatt_attr_by_handle(0x0014, &j)) {
                if (n > 0) memcpy(bt_gatt_attrs[j].value, att + 3, (size_t)n);
                bt_gatt_attrs[j].vlen = (uint8_t)n;
            }
        }
        resp[0] = 0x13;
        rlen = 1;
        break;
    }
    case 0x1E: { /* Handle-Value Confirmation (indication ack) */
        bt_gatt_links[li].ind_pending = 0;
        bt_gatt_ind_pending = 0;
        return;
    }
    case 0x16: { /* Prepare Write Request: [h, off, value...]. Staged in
                    * the prep-write buffer; Execute Write commits. */
        if (att_len < 5) break;
        uint16_t h = att[1] | (att[2] << 8);
        uint16_t off = att[3] | (att[4] << 8);
        int idx = -1;
        if (!bt_gatt_attr_by_handle(h, &idx)) {
            bt_gatt_send_error(conn, op, h, 0x0A); return;
        }
        if (!(bt_gatt_attrs[idx].props & 0x08)) {
            bt_gatt_send_error(conn, op, h, 0x03); return;
        }
        int n = att_len - 5;
        if (off > BT_GATT_MAX_VALUE || off + n > BT_GATT_MAX_VALUE) {
            bt_gatt_send_error(conn, op, h, 0x07); return;  /* bad offset */
        }
        if (bt_gatt_links[li].prep_handle != 0 && bt_gatt_links[li].prep_handle != h) {
            bt_gatt_send_error(conn, op, h, 0x0E); return;  /* unlikely err */
        }
        bt_gatt_links[li].prep_handle = h;
        if (n > 0) memcpy(bt_gatt_links[li].prep_buf + off, att + 5, (size_t)n);
        int end = off + n;
        if (end > bt_gatt_links[li].prep_len) bt_gatt_links[li].prep_len = end;
        resp[0] = 0x17;  /* Prepare Write Response echoes request */
        resp[1] = h & 0xFF; resp[2] = (h >> 8) & 0xFF;
        resp[3] = off & 0xFF; resp[4] = (off >> 8) & 0xFF;
        if (n > 0) memcpy(resp + 5, att + 5, (size_t)n);
        rlen = 5 + n;
        break;
    }
    case 0x18: { /* Execute Write Request: [flags]. 0x00 cancel, 0x01 commit
                    * the staged prepare-writes to the attribute. */
        if (att_len < 2) break;
        if (att[1] == 0x01 && bt_gatt_links[li].prep_handle != 0) {
            int idx = -1;
            if (!bt_gatt_attr_by_handle(bt_gatt_links[li].prep_handle, &idx)) {
                bt_gatt_send_error(conn, op, bt_gatt_links[li].prep_handle, 0x0A);
                bt_gatt_links[li].prep_handle = 0; bt_gatt_links[li].prep_len = 0;
                return;
            }
            int n = bt_gatt_links[li].prep_len;
            if (n > BT_GATT_MAX_VALUE) n = BT_GATT_MAX_VALUE;
            if (n > 0) memcpy(bt_gatt_attrs[idx].value, bt_gatt_links[li].prep_buf, (size_t)n);
            bt_gatt_attrs[idx].vlen = (uint8_t)n;
            if (bt_gatt_links[li].prep_handle == 0x0012) {
                int j = -1;
                if (bt_gatt_attr_by_handle(0x0014, &j)) {
                    if (n > 0) memcpy(bt_gatt_attrs[j].value, bt_gatt_links[li].prep_buf, (size_t)n);
                    bt_gatt_attrs[j].vlen = (uint8_t)n;
                }
            }
        }
        bt_gatt_links[li].prep_handle = 0; bt_gatt_links[li].prep_len = 0;
        resp[0] = 0x19;
        rlen = 1;
        break;
    }
    case 0x52: { /* Write Command: no response */
        if (att_len >= 3) {
            uint16_t h = att[1] | (att[2] << 8);
            int idx = -1;
            if (bt_gatt_attr_by_handle(h, &idx) &&
                (bt_gatt_attrs[idx].props & 0x08)) {
                int n = att_len - 3;
                if (n > BT_GATT_MAX_VALUE) n = BT_GATT_MAX_VALUE;
                if (n > 0) memcpy(bt_gatt_attrs[idx].value, att + 3, (size_t)n);
                bt_gatt_attrs[idx].vlen = (uint8_t)n;
                if (h == 0x0012) {
                    int j = -1;
                    if (bt_gatt_attr_by_handle(0x0014, &j)) {
                        if (n > 0)
                            memcpy(bt_gatt_attrs[j].value, att + 3, (size_t)n);
                        bt_gatt_attrs[j].vlen = (uint8_t)n;
                    }
                }
            }
        }
        return;
    }
    default:
        bt_gatt_send_error(conn, att_len >= 3 ? (att[1] | (att[2] << 8)) : 0,
                           op, 0x06);
        return;
    }
    if (rlen > 0) {
        bt_gatt_send_acl(conn, resp, rlen);
        /* Two-instance GATT: when the request came from a peer central
         * (src != our MAC), route the response back on the room bus so
         * the peer's guest stack completes its client op. Loopback
         * (src == our MAC) skips this: the B2H ACL above is the reply. */
        if (src_mac && memcmp(src_mac, cyw43.mac_addr, 6) != 0) {
            int rli = bt_gatt_link_by_peer(src_mac);
            if (rli < 0) rli = li;
            bt_gatt_route_room_att_on(rli, resp, rlen);
        }
    }
    (void)src_mac;
}

/* Legacy wrapper (loopback fast path): link 0. */
static void bt_gatt_handle_room_att(const uint8_t *att, int att_len,
                                    const uint8_t *src_mac) {
    bt_gatt_handle_room_att_on(0, att, att_len, src_mac);
}

/* Guest-as-server path: the guest stack emits HCI ACL (type 0x02 H2B)
 * when IT answers a peer central (its own ATT DB via btstack, e.g. MP
 * gatts_register_services). We cannot serve those from OUR static DB —
 * the ATT payload is a RESPONSE the peer central asked for — so route
 * it onto the room bus addressed to the link peer; the peer instance
 * delivers it as HCI ACL to its guest (see bt_gatt_deliver_room_resp).
 * Returns 1 if routed, 0 if not ours (no link / not ATT / not response). */
static int bt_gatt_handle_local_acl_on(int li, const uint8_t *h4payload, int h4len) {
    if (li < 0) li = 0;
    if (li >= BT_GATT_MAX_LINKS || !bt_gatt_links[li].active) return 0;
    if (h4len < 8) return 0;
    uint16_t cid = h4payload[6] | ((uint16_t)h4payload[7] << 8);
    if (cid != 4 && cid != 6) return 0;
    int l2len = h4payload[4] | ((uint16_t)h4payload[5] << 8);
    int att_len = l2len - 2;
    if (att_len <= 0 || att_len > h4len - 8) return 0;
    if (cid == 6) {
        /* Guest-stack SMP (it acts as peripheral): forward tagged. */
        uint8_t tagged[1 + 65];
        if (att_len > 64) return 0;
        tagged[0] = 0xF2;
        memcpy(tagged + 1, h4payload + 8, (size_t)att_len);
        bt_gatt_route_room_att_on(li, tagged, att_len + 1);
        return 1;
    }
    if (!bt_gatt_att_is_response(h4payload[8])) return 0;
    bt_gatt_route_room_att_on(li, h4payload + 8, att_len);
    return 1;
}
static int bt_gatt_handle_local_acl(const uint8_t *h4payload, int h4len) {
    return bt_gatt_handle_local_acl_on(0, h4payload, h4len);
}

/* H2B path: the guest stack's own ATT PDUs (it is EITHER the GATT client
 * talking to OUR virtual link — e.g. MP gattc_discover/gattc_read after
 * WE initiated the link — OR the GATT server answering a peer central
 * from ITS OWN btstack DB). Layout of the H2B payload: [handle_lo,
 * handle_hi|flags, acl_len_lo, acl_len_hi, l2cap_len_lo, l2cap_len_hi,
 * cid_lo, cid_hi, ATT...]. CID != 4 is not ATT (leave for the forwarder).
 * Responses route to the peer (guest-as-server); requests serve from our
 * DB (guest-as-client loopback); confirmations (0x1E) do both (clear our
 * pending flag AND route to the peer server). Returns 1 if consumed. */
static int bt_gatt_handle_h2b_acl(const uint8_t *p, int len) {
    if (len < 8) return 0;
    if (CYW43_DBG)
        fprintf(stderr, "[CYW43] BT H2B ACL? len=%d: %02x %02x %02x %02x %02x %02x %02x %02x link=%d\n",
                len, p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7],
                bt_gatt_link.active);
    uint16_t cid = p[6] | (p[7] << 8);
    /* Classic BR/EDR ACL (internal responder only): handles in the
     * classic range are served by the BR/EDR fake-peer stack (L2CAP
     * signaling/SDP/RFCOMM/A2DP/HIDP). With an external controller
     * attached the ACL falls through to the forwarder untouched. */
    if (!bt_hci_js_mode && bt_hci_sock_path[0] == '\0' &&
        bt_classic_handle_h2b_acl(p, len))
        return 1;
    if (cid != 4 && cid != 6) return 0;
    uint16_t conn = p[0] | ((uint16_t)(p[1] & 0x0F) << 8);
    int li = bt_gatt_link_by_handle(conn);
    if (li < 0) li = 0;  /* legacy guests always use 0x0042 */
    if (!bt_gatt_links[li].active) return 0;
    int l2len = p[4] | (p[5] << 8);
    int att_len = l2len - 2;  /* L2CAP payload = CID(2) + ATT */
    if (att_len <= 0 || att_len > len - 8) return 0;
    if (cid == 6) {
        bt_smp_handle_on(li, p + 8, att_len);
        return 1;
    }
    uint8_t op = p[8];
    if (op == 0x1E) {
        /* Confirmation: ack our outstanding indication AND inform the
         * peer server (it may be waiting for exactly this). */
        bt_gatt_links[li].ind_pending = 0;
        bt_gatt_ind_pending = 0;
        bt_gatt_route_room_att_on(li, p + 8, att_len);
        return 1;
    }
    if (bt_gatt_att_is_response(op))
        return bt_gatt_handle_local_acl_on(li, p, len);
    /* Serve from our DB but direct the reply at the H2B loopback: reuse
     * the room handler with our own MAC as source (replies go to B2H). */
    bt_gatt_handle_room_att_on(li, p + 8, att_len, cyw43.mac_addr);
    return 1;
}

/* Central role: open a virtual LE-U link TO a peer peripheral whose ADV
 * we heard (0x88B5 room frame). Sends CONNECT_REQ on 0x88B6 and raises
 * LE Connection Complete locally so the guest stack can run its GATT
 * client (discover/read) over the link. Returns 1 if sent. Works
 * WITHOUT vnet too (loopback link to self): the room TX is best-effort
 * for peers, but the local accept always completes. */
static int bt_gatt_connect_to(const uint8_t *peer_mac) {
    if (bt_gatt_link_by_peer(peer_mac) >= 0) return 0;
    if (vnet.enabled && cyw43.vnet_port >= 0) {
        uint8_t f[14 + 6 + 1 + 8];
        memset(f, 0xFF, 6);
        memcpy(f + 6, cyw43.mac_addr, 6);
        f[12] = 0x88; f[13] = 0xB6;
        memcpy(f + 14, peer_mac, 6);
        f[20] = 8;
        f[21] = 0xF0; f[22] = 0x00;  /* CONNECT_REQ, peer_type public */
        memcpy(f + 23, cyw43.mac_addr, 6);
        vnet_tx_frame(cyw43.vnet_port, f, 14 + 6 + 1 + 8);
    }
    /* Loop the accept back locally: the peer's CONNECT_REQ echo comes
     * back through our own vnet_rx (room hub reflects to sender too),
     * which raises Connection Complete. If the hub doesn't reflect
     * (or no vnet at all), raise it directly here. */
    if (bt_gatt_link_by_peer(peer_mac) < 0) {
        int li = bt_gatt_link_alloc(peer_mac);
        if (li < 0) return 0;  /* table full */
        bt_gatt_db_reset();
        bt_gatt_sync_link0();
        bt_gatt_link_raise_complete(li);
    }
    return 1;
}

/* =====================================================================
 * Minimal AES-128 (ECB, one block) for HCI LE_Encrypt (0x2017).
 * FIPS-197; the S-box is COMPUTED (GF(2^8) inverse + affine), so there is
 * no 256-byte table to typo. Verified against the FIPS-197 vector in
 * test_hci_le_encrypt_aes.
 * ===================================================================== */
static uint8_t aes_gf_mul(uint8_t a, uint8_t b) {
    uint8_t r = 0;
    while (b) {
        if (b & 1) r ^= a;
        a = (uint8_t)((a << 1) ^ ((a & 0x80) ? 0x1B : 0));
        b >>= 1;
    }
    return r;
}
static uint8_t aes_rotl8(uint8_t x, int n) {
    return (uint8_t)((x << n) | (x >> (8 - n)));
}
static const uint8_t *aes_sbox_tab(void) {
    static uint8_t sbox[256];
    static int ready;
    if (!ready) {
        for (int i = 0; i < 256; i++) {
            uint8_t inv = 0;
            if (i) {
                uint8_t r = 1, base = (uint8_t)i;
                unsigned e = 254;          /* i^254 = i^-1 in GF(2^8) */
                while (e) {
                    if (e & 1) r = aes_gf_mul(r, base);
                    base = aes_gf_mul(base, base);
                    e >>= 1;
                }
                inv = r;
            }
            sbox[i] = (uint8_t)(inv ^ aes_rotl8(inv, 1) ^ aes_rotl8(inv, 2) ^
                               aes_rotl8(inv, 3) ^ aes_rotl8(inv, 4) ^ 0x63);
        }
        ready = 1;
    }
    return sbox;
}
static void aes128_expand(const uint8_t k[16], uint8_t rk[176]) {
    const uint8_t *sb = aes_sbox_tab();
    memcpy(rk, k, 16);
    uint8_t rcon = 1;
    for (int i = 16; i < 176; i += 4) {
        uint8_t t[4] = { rk[i - 4], rk[i - 3], rk[i - 2], rk[i - 1] };
        if (i % 16 == 0) {
            uint8_t tmp = t[0];
            t[0] = (uint8_t)(sb[t[1]] ^ rcon);
            t[1] = sb[t[2]];
            t[2] = sb[t[3]];
            t[3] = sb[tmp];
            rcon = (uint8_t)((rcon << 1) ^ ((rcon & 0x80) ? 0x1B : 0));
        }
        for (int j = 0; j < 4; j++) rk[i + j] = (uint8_t)(rk[i - 16 + j] ^ t[j]);
    }
}
void aes128_encrypt_block(const uint8_t rk[176], const uint8_t in[16],
                          uint8_t out[16]) {
    const uint8_t *sb = aes_sbox_tab();
    uint8_t s[16];
    memcpy(s, in, 16);
    for (int i = 0; i < 16; i++) s[i] ^= rk[i];
    for (int round = 1; round <= 10; round++) {
        for (int i = 0; i < 16; i++) s[i] = sb[s[i]];      /* SubBytes */
        uint8_t t;                                         /* ShiftRows */
        t = s[1]; s[1] = s[5]; s[5] = s[9]; s[9] = s[13]; s[13] = t;
        t = s[2]; s[2] = s[10]; s[10] = t;
        t = s[6]; s[6] = s[14]; s[14] = t;
        t = s[15]; s[15] = s[11]; s[11] = s[7]; s[7] = s[3]; s[3] = t;
        if (round != 10) {                                 /* MixColumns */
            for (int c = 0; c < 4; c++) {
                uint8_t *col = s + 4 * c;
                uint8_t a0 = col[0], a1 = col[1], a2 = col[2], a3 = col[3];
                col[0] = (uint8_t)(aes_gf_mul(a0, 2) ^ aes_gf_mul(a1, 3) ^ a2 ^ a3);
                col[1] = (uint8_t)(a0 ^ aes_gf_mul(a1, 2) ^ aes_gf_mul(a2, 3) ^ a3);
                col[2] = (uint8_t)(a0 ^ a1 ^ aes_gf_mul(a2, 2) ^ aes_gf_mul(a3, 3));
                col[3] = (uint8_t)(aes_gf_mul(a0, 3) ^ a1 ^ a2 ^ aes_gf_mul(a3, 2));
            }
        }
        for (int i = 0; i < 16; i++) s[i] ^= rk[round * 16 + i];
    }
    memcpy(out, s, 16);
}

/* =====================================================================
 * SHA-256 (FIPS 180-4) + HMAC-SHA-256 (RFC 2104) for BR/EDR Secure
 * Simple Pairing (Vol 2 Part H 7.7: f1/g/f2/f3). One-shot helpers over
 * the small inputs SSP uses (<= 80B messages, <= 32B keys).
 * ===================================================================== */
static uint32_t sha256_rotr(uint32_t x, int n) { return (x >> n) | (x << (32 - n)); }
static void sha256_block(uint32_t st[8], const uint8_t *p) {
    static const uint32_t K[64] = {
        0x428a2f98u,0x71374491u,0xb5c0fbcfu,0xe9b5dba5u,0x3956c25bu,0x59f111f1u,0x923f82a4u,0xab1c5ed5u,
        0xd807aa98u,0x12835b01u,0x243185beu,0x550c7dc3u,0x72be5d74u,0x80deb1feu,0x9bdc06a7u,0xc19bf174u,
        0xe49b69c1u,0xefbe4786u,0x0fc19dc6u,0x240ca1ccu,0x2de92c6fu,0x4a7484aau,0x5cb0a9dcu,0x76f988dau,
        0x983e5152u,0xa831c66du,0xb00327c8u,0xbf597fc7u,0xc6e00bf3u,0xd5a79147u,0x06ca6351u,0x14292967u,
        0x27b70a85u,0x2e1b2138u,0x4d2c6dfcu,0x53380d13u,0x650a7354u,0x766a0abbu,0x81c2c92eu,0x92722c85u,
        0xa2bfe8a1u,0xa81a664bu,0xc24b8b70u,0xc76c51a3u,0xd192e819u,0xd6990624u,0xf40e3585u,0x106aa070u,
        0x19a4c116u,0x1e376c08u,0x2748774cu,0x34b0bcb5u,0x391c0cb3u,0x4ed8aa4au,0x5b9cca4fu,0x682e6ff3u,
        0x748f82eeu,0x78a5636fu,0x84c87814u,0x8cc70208u,0x90befffau,0xa4506cebu,0xbef9a3f7u,0xc67178f2u};
    uint32_t w[64];
    for (int i = 0; i < 16; i++)
        w[i] = ((uint32_t)p[4*i] << 24) | ((uint32_t)p[4*i+1] << 16) |
               ((uint32_t)p[4*i+2] << 8) | p[4*i+3];
    for (int i = 16; i < 64; i++) {
        uint32_t s0 = sha256_rotr(w[i-15],7) ^ sha256_rotr(w[i-15],18) ^ (w[i-15] >> 3);
        uint32_t s1 = sha256_rotr(w[i-2],17) ^ sha256_rotr(w[i-2],19) ^ (w[i-2] >> 10);
        w[i] = w[i-16] + s0 + w[i-7] + s1;
    }
    uint32_t a=st[0],b=st[1],c=st[2],d=st[3],e=st[4],f=st[5],g=st[6],h=st[7];
    for (int i = 0; i < 64; i++) {
        uint32_t S1 = sha256_rotr(e,6) ^ sha256_rotr(e,11) ^ sha256_rotr(e,25);
        uint32_t ch = (e & f) ^ (~e & g);
        uint32_t t1 = h + S1 + ch + K[i] + w[i];
        uint32_t S0 = sha256_rotr(a,2) ^ sha256_rotr(a,13) ^ sha256_rotr(a,22);
        uint32_t mj = (a & b) ^ (a & c) ^ (b & c);
        uint32_t t2 = S0 + mj;
        h=g; g=f; f=e; e=d+t1; d=c; c=b; b=a; a=t1+t2;
    }
    st[0]+=a; st[1]+=b; st[2]+=c; st[3]+=d; st[4]+=e; st[5]+=f; st[6]+=g; st[7]+=h;
}
static void sha256_oneshot(const uint8_t *data, int len, uint8_t out[32]) {
    uint32_t st[8] = {0x6a09e667u,0xbb67ae85u,0x3c6ef372u,0xa54ff53au,
                      0x510e527fu,0x9b05688cu,0x1f83d9abu,0x5be0cd19u};
    uint8_t tail[128];
    int full = len / 64, rem = len % 64;
    for (int i = 0; i < full; i++) sha256_block(st, data + i * 64);
    memset(tail, 0, sizeof(tail));
    if (rem) memcpy(tail, data + full * 64, (size_t)rem);
    tail[rem] = 0x80;
    int tailblocks = (rem >= 56) ? 2 : 1;
    uint64_t bits = (uint64_t)len * 8;
    for (int i = 0; i < 8; i++)
        tail[tailblocks * 64 - 8 + i] = (uint8_t)(bits >> (56 - 8 * i));
    for (int i = 0; i < tailblocks; i++) sha256_block(st, tail + i * 64);
    for (int i = 0; i < 8; i++) {
        out[4*i]   = (uint8_t)(st[i] >> 24); out[4*i+1] = (uint8_t)(st[i] >> 16);
        out[4*i+2] = (uint8_t)(st[i] >> 8);  out[4*i+3] = (uint8_t)st[i];
    }
}
static void hmac_sha256(const uint8_t *key, int klen, const uint8_t *msg,
                        int mlen, uint8_t out[32]) {
    uint8_t k0[64];
    memset(k0, 0, sizeof(k0));
    if (klen > 64) sha256_oneshot(key, klen, k0);
    else if (klen > 0) memcpy(k0, key, (size_t)klen);
    uint8_t inner[64 + 512], digest[32];
    /* SSP messages are <= 80B; cap at the buffer (callers stay below). */
    if (mlen > 448) mlen = 448;
    for (int i = 0; i < 64; i++) inner[i] = (uint8_t)(k0[i] ^ 0x36);
    if (mlen > 0) memcpy(inner + 64, msg, (size_t)mlen);
    sha256_oneshot(inner, 64 + mlen, digest);
    for (int i = 0; i < 64; i++) inner[i] = (uint8_t)(k0[i] ^ 0x5C);
    memcpy(inner + 64, digest, 32);
    sha256_oneshot(inner, 96, out);
}

/* =====================================================================
 * Classic Bluetooth BR/EDR internal responder (CYW43439 dual-mode).
 *
 * The CYW43 BT core is dual-mode; only the LE half was modeled. This
 * block adds the BR/EDR half on the SAME H4/shared-bus transport and
 * the SAME internal-vs-external split as LE: with -bt-hci / JS H4 the
 * packets forward verbatim to a real controller (poll routing is
 * unchanged); with the internal responder, an in-engine "virtual
 * peer stack" plays the remote device:
 *  - HCI Link Control: Inquiry (+Extended) with a fake-peer registry,
 *    Create/Accept Connection, Disconnect, Remote Name Request;
 *  - authentication: Link Key Request / PIN Code Request events with
 *    host replies, IO Capability (0x31) + User Confirmation (0x33) /
 *    User Passkey Request (0x34) / User Passkey Notification (0x3B) /
 *    Remote OOB Data Request (0x35) events (Vol 4 Part E codes),
 *    Simple Pairing Complete, Link Key Notification, Authentication
 *    Complete; Set Connection Encryption with Encryption Change.
 *    Legacy pairing uses the spec SAFER+ chain (E22 PIN-augmented
 *    Kinit -> E21 combination-key XOR, E1 ACO, E3 Kc; Vol 2 Part H
 *    3.2/6.1-6.4) and BR Secure Simple Pairing uses P-256 ECDH with
 *    HMAC-SHA-256 f1/g/f2/f3 (Part H 7.7) in all four association
 *    models (Just Works / Numeric Comparison 7.2.1, OOB 7.2.2 with
 *    Cb=f1(...) verification, Passkey Entry 7.2.3 with 20-round
 *    f1 commitments, Na20/Nb20 into Phase 3/4), both verified
 *    against the Part G sample data. ACL and SCO/eSCO payloads are
 *    E0-ciphered while the link is encrypted (Part H 4.2-4.6,
 *    per-packet re-init on a packet counter standing in for
 *    CLK26..1; see the bt_classic_e0_* helpers). On SC-capable links
 *    (guest Write_Secure_Connections_Host_Support 0x0C7A + peer SC
 *    flag, SSP link key) encryption switches to AES-CCM (Part H 9):
 *    h4/h5 secure authentication, h3 AES key, IV=ACO, payload-counter
 *    ACL nonce with 4-octet MIC, clock-format eSCO nonce without MIC;
 *    plain SCO is not sent under AES-CCM (Part B 6.5.2). Encryption key
 *    length is negotiated per 4.1 (local/peer L_max/L_min, 1..16,
 *    §4.1 algorithm in bt_classic_negotiated_key_len) and reported
 *    by Read_Encryption_Key_Size (0x1408; 0x1008 alias retained).
 *    Encryption pause/resume (Part H 1.1/1.3) is exposed via the
 *    spec commands Refresh_Encryption_Key (0x0C53) and Switch_Role
 *    (0x080B; Role Change 0x12, Refresh Complete 0x30 precedes it) —
 *    there is no HCI Pause_Encryption command; a short-form
 *    0x0807 alias ([handle][pause]) is also accepted (documented
 *    in bt_classic_hci_cmd). LMP harness secrets are generated per
 *    use (bt_harness_* below; deterministic/injected via test hooks);
 *  - L2CAP BR signaling (CID 1): Connection/Configure/Disconnect,
 *    Echo and Information requests, Command Reject for the rest;
 *    Enhanced Retransmission Mode (ERTM, §5.4/§8.6) when negotiated
 *    via the Retransmission-and-Flow-Control option (mode 3) on a
 *    channel whose peer advertises it (see bt_classic_ertm_* below;
 *    basic-mode channels are byte-identical to the pre-ERTM model),
 *    plus the legacy numbered modes 1 (Retransmission, §8.4),
 *    2 (Flow Control, §8.5) and 4 (Streaming, §8.7) per the Table 5.2
 *    mode numbering (note: some summaries mislabel Streaming as
 *    mode 2 — Table 5.2 assigns 2 to Flow Control and 4 to
 *    Streaming, followed here), and the 16-bit FCS of 3.3.5 when
 *    negotiated per 5.5. Mode 1 reuses the ERTM engine with the
 *    Standard Control Field (bit 7 = R), mandatory FCS and REJ
 *    go-back-N (no SREJ/RNR/Poll), including §8.4 idle MonitorTimer
 *    RR S-frames while the RetransmissionTimer is inactive. Mode 2
 *    uses the same engine without retransmission (timer expiry drops
 *    the oldest unacked frame, §8.5.5). Mode 4 sends numbered
 *    I-frames with ReqSeq=0 and never acknowledges or retains
 *    (§8.7); out-of-sequence unsegmented frames are accepted as
 *    8.7.2 prescribes.
 *    Extended Window Size (option 0x07, §5.7 — option 0x02 is the
 *    Flush Timeout option): ERTM values 1..63 keep the Enhanced
 *    Control Field byte-identical; 64..0x3FFF switch both directions
 *    to the Extended Control Field (§3.3.2, 14-bit TxSeq/ReqSeq) and
 *    size our send window at the option value; >0x3FFF is reserved
 *    and rejected result=unacceptable (1) with the option repeated.
 *    Streaming accepts exactly 0 (enables the Extended field) and
 *    rejects nonzero (Table 5.7). §5.4 state-1/state-2 mode
 *    precedence (Basic > ERTM > Streaming; second CONFIG_REQ on a
 *    negative RSP, disconnect rules, OPEN->CONFIG gating) is
 *    implemented for the ranked modes {0,3,4} — modes 1/2 keep
 *    their directional legacy handling (§5.4 does not rank them).
 *  - SDP (PSM 1): Service Search/Search-Attribute/Attribute requests
 *    over prebuilt records (SPP, HID, A2DP sink/source);
 *  - RFCOMM (PSM 3): SABM/DISC/TEST/UA + UIH data, FCS-checked, with
 *    virtual-serial loopback, a drainable pop ring, and room relay
 *    (ethertype 0x88B7, mirroring the LE 0x88B6 pattern) so a second
 *    instance's guest receives the data as HCI ACL;
 *  - A2DP (SIG PSM 0x19, media PSM 0x1B): DISCOVER/GET_CAPABILITIES/
 *    SET_CONFIGURATION/OPEN/START/CLOSE/SUSPEND/ABORT, media packets
 *    split into SBC frames in a drainable raw ring and decoded to
 *    interleaved s16 PCM in a drainable ring (bt_sbc_decode: CRC,
 *    joint stereo, SNR/loudness allocation, synthesis filterbank;
 *    negotiation-mismatched/mSBC frames dropped with counters);
 *    HIDP (PSM 0x11/0x13): handshake + report forwarding.
 *  - SCO/eSCO synchronous links: Add_SCO_Connection (0x0429, legacy
 *    handle form), Setup_Synchronous_Connection (0x0428),
 *    Accept_Synchronous_Connection (0x0429 BD_ADDR form) and
 *    Accept_Connection_Request (0x0409) over a pending SCO/eSCO
 *    Connection Request (0x04). Creation raises Connection Complete
 *    (0x03, link_type 0=SCO/2=eSCO), Synchronous Connection Complete
 *    (0x2C, negotiated intervals/packet lengths/air mode) and, for
 *    eSCO, Synchronous Connection Changed (0x2D). Guest SCO data
 *    (H2B type 0x03) is codec passthrough (CVSD/mSBC bytes verbatim,
 *    marker/sync framing preserved, no decode) into a drainable PCM
 *    ring stamped in virtual 625us slots; peer SCO is injected the
 *    same way toward the guest (B2H type 0x03). When the owning ACL
 *    is encrypted (not paused) SCO/eSCO payloads are E0-ciphered in
 *    both directions with the shared per-packet counters (Part H
 *    4.2/4.3 point-to-point ciphering; internal-responder HCI
 *    boundary carries the ciphered representation, SCO header plain).
 *    Packet-type choice,
 *    slot intervals and packet lengths are a documented model table
 *    (see bt_classic_sco_pick_packet); eSCO transmission/retransmis-
 *    sion windows are derived from it + the retransmission effort,
 *    stored per link, and reported in the 0x2C/0x2D events + info API.
 *    Enhanced Setup/Accept Synchronous (0x043D/0x043E, BT5 coding-
 *    format negotiation, Vol 4 Part E 7.1.45/7.1.46) create links the
 *    same way (table-full/no-packet-type/unknown-handle statuses
 *    mirrored from the legacy forms); the verbatim 5-octet
 *    Transmit/Receive/Input/Output Coding_Format fields and codec
 *    frame sizes are stored per link, and the Synchronous
 *    Connection Complete Air_Mode is the Transmit_Coding_Format
 *    octet 0 (7.7.35). Enhanced Setup on an existing eSCO handle
 *    modifies only Packet_Type/Retransmission_Effort/Max_Latency
 *    and raises Synchronous Connection Changed; on an existing SCO
 *    it is disallowed (0x0C) per 7.1.45. The whole synchronous-setup
 *    family (0x0428/0x0429 legacy, 0x043D/0x043E enhanced) acks with
 *    HCI_Command_Status per 7.1.26/7.1.27/7.1.45/7.1.46 ("shall send
 *    HCI_Command_Status", no return parameters); completion rides the
 *    Synchronous Connection Complete/Changed events. Guest SCO packets
 *    are also relayed to a room peer (ethertype 0x88B7 op 0xC3,
 *    format at bt_classic_handle_room_frame); with no room peer the
 *    relay is a no-op and the local PCM ring path is unchanged.
 *  - BR link power modes (Link Policy group): Hold_Mode (0x0801),
 *    Sniff_Mode_Request (0x0803), Exit_Sniff_Mode (0x0804),
 *    Park_Mode (0x0805; the 0x080C form with 6-byte park parameters
 *    is also accepted as an alias), Exit_Park_Mode (0x0806) and
 *    Sniff_Subrating (0x0811). NOTE the task text's "Hold 0x0805 /
 *    Park 0x080C / Mode Change 0x03" conflates opcodes with the
 *    Mode Change event's Current_Mode values (Hold=1, Sniff=2,
 *    Park=3); the wire opcodes/event code here follow the spec
 *    (Vol 4 Part E) and btstack's hci_cmd.h, verified against the
 *    Pico SDK btstack headers: Mode Change event = 0x14
 *    [status][handle][mode][interval], Max Slots Change = 0x1B.
 *    Entry raises Mode Change + Max Slots Change (1 slot), exit to
 *    Active raises both again (max slots restored to 5). TIMING
 *    MODEL (approximate anchors, spec-shaped state/events): a
 *    per-link virtual slot clock (625us/slot, wall-synced in the
 *    beacon/H2B polls, jumpable via bt_classic_test_tick_slots)
 *    drives (a) sniff anchors every negotiated sniff interval
 *    (subrating scales it by max_latency+1, capped by any nonzero
 *    subrating timeout) — deferred ACL in BOTH directions (peer->
 *    guest held from the B2H ring, guest->peer held from H2B
 *    processing) is flushed as one batch at each anchor; (b) hold
 *    expiry at the negotiated hold interval (auto-exit to Active);
 *    (c) park beacons every beacon interval — a beacon with ACL
 *    pending wakes the parked link (broadcast ARC/addressed-beacon
 *    wake stub: real units wake on the master's beacon carrying
 *    their PM_ADDR; here any due beacon with pending data wakes,
 *    and bt_classic_test_park_beacon forces one). SCO/eSCO traffic
 *    bypasses ACL deferral (sync slots are reserved regardless).
 *    HCI events themselves are never deferred.
 * LMP itself never crosses this boundary (it is controller-internal
 * air interface); the "LMP abstraction" here is the controller-side
 * link state machine above.
 * ===================================================================== */
#define BT_CLASSIC_MAX_LINKS     2
#define BT_CLASSIC_MAX_PEERS     8
#define BT_CLASSIC_MAX_CHANNELS  4
#define BT_CLASSIC_BASE_HANDLE   0x0100
#define BT_CLASSIC_LOCAL_MTU     512
#define BT_CLASSIC_RFCOMM_RING   8
#define BT_CLASSIC_SBC_RING      8
#define BT_CLASSIC_HID_RING      8
#define BT_CLASSIC_MAX_SCO       4
#define BT_CLASSIC_SCO_HANDLE_BASE 0x0200
#define BT_CLASSIC_SCO_RING      16
#define BT_CLASSIC_SCO_MAX_DATA  512
#define BT_CLASSIC_DEFQ_DEPTH    4
#define BT_CLASSIC_DEFQ_MAX      1044  /* incl. AES-CCM MIC variant */
/* HCI Mode Change "current mode" values (also our power_mode values). */
#define BT_CLASSIC_MODE_ACTIVE   0x00
#define BT_CLASSIC_MODE_HOLD     0x01
#define BT_CLASSIC_MODE_SNIFF    0x02
#define BT_CLASSIC_MODE_PARK     0x03
/* ERTM sizing (Core Spec Vol 3 Part A §5.4/§8.6): sequence numbers are
 * 6 bits (mod 64), the enhanced TxWindow range is 1..63, and frames are
 * segmented to the negotiated MPS. Our advertised MTU/MPS are clamped to
 * the controller ACL buffer the responder already assumes (1024-octet
 * L2CAP payloads): we advertise a 2048-octet MTU and at most a
 * 512-octet MPS; a peer may always send smaller segments than its MPS.
 * Timers run on poll ticks (see bt_classic_ertm_tick_all): one tick is
 * modelled as 10 ms, so the §8.6.2.1 ACL-U defaults (2000 ms
 * retransmission / 12000 ms monitor) are 200 / 1200 ticks. */
#define BT_CLASSIC_ERTM_LOCAL_MTU   2048
#define BT_CLASSIC_ERTM_MPS_MAX     512
#define BT_CLASSIC_ERTM_WIN_MAX     63
/* Extended Window Size (§5.7): valid ERTM values 1..0x3FFF switch both
 * directions to the 4-octet Extended Control Field (§3.3.2) with
 * 14-bit TxSeq/ReqSeq (mod 16384). In-flight retention is a per-channel
 * ring of BT_CLASSIC_ERTM_WIN_RING frames; negotiated windows above the
 * ring capacity are honoured by the 14-bit sequence arithmetic while
 * the excess frames stay pending. Ring sizing: one retained frame is
 * 528 octets (512-octet MPS payload + header fields), so 1024 frames
 * cost 540672 octets per channel. Measured cyw43.o BSS delta for
 * 128 -> 1024 is 5681088 octets total: 8 link channels plus the
 * 4-channel function-static scratch link in the SBC feed hook
 * (12 channels x 896 frames x 528 B), i.e. ~5.4 MiB added BSS in a
 * 256 MiB-max WASM module — the documented cap chosen in place of
 * the full 0x3FFF (16383 x 528 ~= 8.6 MiB per channel, ~103 MiB). */
#define BT_CLASSIC_ERTM_EXT_WIN_MAX 0x3FFF
#define BT_CLASSIC_ERTM_WIN_RING    1024
#define BT_CLASSIC_ERTM_PEND_MAX    32
#define BT_CLASSIC_ERTM_SDU_MAX     4096
#define BT_CLASSIC_ERTM_TICK_MS     10
#define BT_CLASSIC_ERTM_RETX_DEF_TICKS 200
#define BT_CLASSIC_ERTM_MON_DEF_TICKS  1200
/* L2CAP RTX timer (§6.2.1), in the same 10 ms poll ticks: initial
 * value 500 ticks = 5 s (spec bounds the initial value to 1..60 s),
 * at most 3 retransmissions with the interval at least doubled each
 * time, and channel termination initiated no later than 6000 ticks
 * (60 s) after the initial start, per §6.2.1's total bound. */
#define BT_CLASSIC_RTX_INIT_TICKS      500
#define BT_CLASSIC_RTX_MAX_TOTAL_TICKS 6000
#define BT_CLASSIC_RTX_MAX_RETX        3
#define BT_CLASSIC_ERTM_SDU_RING    4

/* One retained ERTM I-frame segment (pending or unacked-in-window). */
typedef struct {
    int valid;
    uint8_t sar;              /* 0 unsegmented, 1 start, 2 end, 3 cont */
    uint8_t relay;            /* mirror to room bus with this frame */
    uint16_t txseq;           /* 6-bit Enhanced / 14-bit Extended */
    uint8_t tx_count;         /* transmissions so far (initial send = 1) */
    uint16_t sdu_len;         /* total SDU length (SAR=start only) */
    uint16_t len;             /* segment payload octets */
    uint8_t data[BT_CLASSIC_ERTM_MPS_MAX];
} bt_classic_ertm_frame_t;

typedef struct {
    int in_use;
    uint16_t psm;
    uint16_t cid_us;      /* CID we assign: guest addresses us here */
    uint16_t cid_guest;   /* guest's CID (its SCID) */
    int open;
    int cfg_guest_done;   /* guest Configure Request received+answered */
    int cfg_us_done;      /* guest Configure Response accepted */
    uint16_t mtu_guest;
    uint16_t media_seq;   /* AVDTP media tx sequence (peer reports) */
    /* SDP continuation state (byte offset into sdp_buf). */
    uint16_t sdp_off;
    uint16_t sdp_len;
    uint8_t sdp_buf[384];
    /* ---- ERTM state (valid only when ertm_active; all zero = basic) ----
     * Negotiated per §5.4: the Retransmission-and-Flow-Control option
     * (type 0x04: mode/txwindow/maxtransmit/retx-to/mon-to/MPS) plus the
     * MTU (0x01) and FCS (0x05) options. Directional semantics (§5.4):
     * a side's TxWindow/MPS bound what its PEER may send to it, and the
     * MaxTransmit in a Configure REQUEST bounds the RECEIVER's
     * retransmissions toward the requester. Hence *_to_guest values are
     * taken from the guest's request, *_from_guest from our offer. */
    int ertm_active;          /* both directions agreed mode=3 + open */
    int cfg_ertm_us_offered;  /* our Configure Req carried mode=3 */
    int cfg_ertm_us_accepted; /* guest Configure Rsp accepted it */
    int cfg_ertm_guest_ok;    /* we accepted guest's mode=3 request */
    int ertm_failed;          /* ertm_only peer, ERTM not agreed: no open */
    uint16_t win_to_guest;    /* guest TxWindow: our unacked budget */
    uint8_t win_from_guest;   /* our TxWindow advertised */
    uint8_t maxtx_to_guest;   /* guest MaxTransmit caps our retx (0=inf) */
    uint8_t maxtx_from_guest; /* our MaxTransmit advertised */
    uint16_t mps_to_guest;    /* guest MPS (clamped): our segment size */
    uint16_t mps_from_guest;  /* our MPS advertised (clamped) */
    uint16_t retx_ticks;      /* our retransmission timer, in ticks */
    uint16_t mon_ticks;       /* our monitor timer, in ticks */
    int guest_fcs_no;         /* guest FCS option value 0 (No FCS) */
    int us_fcs_no;            /* we offer FCS option value 0 */
    /* btlink2 mode/FCS negotiation state. l2mode is the negotiated
     * Table 5.2 mode (0 basic, 1 Retransmission, 2 Flow Control,
     * 3 ERTM, 4 Streaming); modes 1-4 share the numbered engine
     * below with mode-specific branches. fcs_present is the
     * channel-wide 3.3.5 FCS decision (5.5: present unless both
     * CONFIG_REQs carried FCS=0; forced present for modes 1/2). */
    int l2mode;
    int cfg_num_us_offered;
    int cfg_num_us_accepted;
    int cfg_num_guest_ok;
    uint8_t l2mode_us;
    uint8_t l2mode_guest;
    int guest_fcs_seen;
    int us_fcs_seen;
    int fcs_present;
    /* §5.4 mode-precedence dance state (Vol 3 Part A 5.4/6.1.4-5):
     * prec_state 0 none; 1 = part 2 (we rejected the guest's
     * Configure Request with a negative RSP proposing prec_mode,
     * awaiting its second Configure Request carrying prec_mode);
     * 2 = part 1 (we sent a second Configure Request proposing
     * prec_mode after the guest's negative RSP, awaiting its
     * Configure Response; prec_req_id is that Request's identifier).
     * cfg_reconf marks an OPEN channel that has entered CONFIG for
     * reconfiguration (data suspended, open==0) until the dance
     * completes; l2mode keeps the pre-reconfiguration mode until
     * bt_classic_ch_maybe_open switches it. prec_guest_req_mode /
     * prec_guest_rsp_mode remember the modes the guest proposed in
     * its Configure Request and in its negative Configure Response
     * so the part-1 mismatch rule (RSP mode != REQ mode ->
     * disconnect) can be evaluated in either arrival order. */
    int prec_state;
    int prec_mode;
    uint8_t prec_req_id;
    int prec_guest_req_valid;
    int prec_guest_req_mode;
    int prec_guest_rsp_valid;
    int prec_guest_rsp_mode;
    int cfg_reconf;
    /* §6.1.5 outgoing-SDU completion precondition: a Configure
     * Request received while OPEN is not acted on (no RSP, no entry
     * to CONFIG) while this entity still has unacked or pending
     * outgoing I-frames; the saved signaling PDU is reprocessed by
     * bt_classic_ch_cfg_defer_flush once the window drains (all PDUs
     * of the outgoing SDU reliably transmitted and acknowledged,
     * per the §6.1.5 note). One-deep: a second Request arriving
     * while one is deferred is dropped (documented leniency). */
    int cfg_defer_pending;
    uint16_t cfg_defer_len;
    uint8_t cfg_defer_pdu[256];
    /* §6.2.1 RTX (Response Timeout eXpired) timer for our
     * outstanding Configure Request: saved PDU (retransmitted
     * verbatim, same identifier, on expiry), start/deadline in
     * poll ticks, current interval (doubled per retransmission),
     * and retransmissions sent. Disarmed by any Configure Response;
     * on final expiry (retries exhausted or the 60 s total bound)
     * the channel is disconnected. */
    int rtx_running;
    int rtx_retries;
    uint32_t rtx_start;
    uint32_t rtx_deadline;
    uint32_t rtx_interval;
    uint16_t rtx_pdu_len;
    uint8_t rtx_pdu[48];
    int extwin_applied;       /* guest ExtWin applied to win_to_guest */
    uint16_t extwin_guest;
    int ext_ctrl;             /* Extended Control Field (§3.3.2) both dirs */
    uint16_t tx_next;         /* NextTxSeq (us -> guest) */
    uint16_t tx_expected_ack; /* ExpectedAckSeq */
    uint16_t rx_expected;     /* ExpectedTxSeq (guest -> us) = our ReqSeq */
    int remote_busy;          /* guest sent RNR: hold new TX I-frames */
    int local_busy;           /* test-hook busy: we RNR the guest */
    int rej_outstanding;      /* we sent REJ, awaiting retransmission */
    int tx_rej_pending;       /* REJ received while busy: retx deferred */
    int poll_outstanding;     /* P=1 sent, awaiting F=1 (monitor timer) */
    int mon_poll_count;       /* poll S-frame transmissions so far */
    int drop_new_at;          /* test hook: drop the Nth next new I-frame */
    bt_classic_ertm_frame_t pend[BT_CLASSIC_ERTM_PEND_MAX];
    int pend_head, pend_tail, pend_count;
    bt_classic_ertm_frame_t win[BT_CLASSIC_ERTM_WIN_RING];
    int win_head, win_count;  /* ring; win[win_head] is oldest unacked */
    int rx_sdu_active;
    uint16_t rx_sdu_len;      /* declared SDU length (SAR=start) */
    uint16_t rx_sdu_have;
    uint8_t rx_sdu[BT_CLASSIC_ERTM_SDU_MAX];
    uint32_t retx_deadline;
    int retx_running;
    uint32_t mon_deadline;
    int mon_running;
} bt_classic_channel_t;

enum { /* auth stages (controller-side pairing state machine) */
    BT_CLASSIC_AUTH_NONE = 0,
    BT_CLASSIC_AUTH_PIN_WAIT,
    BT_CLASSIC_AUTH_LINKKEY_WAIT,
    BT_CLASSIC_AUTH_IOCAP_WAIT,
    BT_CLASSIC_AUTH_USERCONF_WAIT,
    BT_CLASSIC_AUTH_PASSKEY_WAIT,  /* PE_ENTER: awaiting User_Passkey_Reply */
    BT_CLASSIC_AUTH_OOB_WAIT,      /* OOB: awaiting Remote_OOB_Data_Reply */
};

/* Deferred ACL batch queue (power-mode hold): one built HCI ACL packet
 * (to guest and/or room-relayed) or one raw guest H2B ACL packet to be
 * (re)processed at wake (kind=1, set at flush time, mode already Active). */
typedef struct {
    uint16_t len;
    uint8_t kind;          /* 0 = built ACL, 1 = raw guest H2B ACL */
    uint8_t to_guest;
    uint8_t relay;
    uint8_t data[BT_CLASSIC_DEFQ_MAX];
} bt_classic_defq_entry_t;

/* Per-link SBC decoder state (see bt_sbc_decode below): synthesis
 * filterbank history + last decoded format, the subband samples of the
 * last decoded frame (for packet-loss concealment), the cross-packet
 * reassembly buffer for a frame split over AVDTP media packets, and
 * the media-header receive sequence tracker.  Each ACL link owns one
 * instance so simultaneous A2DP streams on different links decode
 * independently; the feed_sbc test hook uses a like-shaped default
 * instance (NULL-link semantics). */
typedef struct {
    float hist[2][10][8];      /* synthesis history, lag 0 = newest */
    int cfg_freq, cfg_nsub, cfg_nch;
    float last_sbs[16][2][8];  /* dequantized subbands, last decoded frame */
    int last_freq, last_nch, last_nsub, last_blocks, have_last;
    uint8_t reasm[1100];       /* carried incomplete-frame tail */
    int reasm_len, reasm_expected; /* expected total frame length, 0 = n/a */
    int rx_seq_valid;          /* media seq baseline established */
    uint16_t rx_seq;           /* last accepted forward media seq */
} bt_sbc_dec_t;

typedef struct {
    int in_use;
    uint16_t handle;
    uint8_t peer[6];
    int outgoing;          /* 1 = we paged (central), 0 = incoming */
    /* BR link power mode (see header timing model). */
    uint8_t power_mode;    /* BT_CLASSIC_MODE_* */
    uint16_t max_slots;    /* LMP max slots (5 active, 1 low-power) */
    uint16_t sniff_interval, sniff_max_iv, sniff_min_iv;
    uint16_t sniff_attempt, sniff_timeout;
    uint64_t sniff_next_anchor;
    uint32_t sniff_anchor_phase; /* Dsniff: anchor CLK residue (8.7) */
    /* Per-link master-clock model (Vol 2 Part B 1.1/2.2.4): CLK is a
     * 28-bit counter ticking at 312.5us (CLK0 = half-slot phase);
     * this model ticks at slot granularity, so CLK0 is always 0 at
     * slot boundaries and only CLK27-1 (= CLK>>1, 27 bits, one tick
     * per 625us slot) is materialised:
     *   master_CLK27-1(slot) = (bt_classic_slots
     *                           + master_clk_offset) mod 2^27.
     * Central links offset 0 (our native clock IS the piconet CLK,
     * 2.2.4: Peripheral clock offset is zero for the Central).
     * Peripheral links offset = peer clock_offset << 1
     * (HCI bits 14:0 are CLK[16:2] of the difference, so 1 LSB =
     * 2 slots; Vol 4 Part E 7.7.2). Taken from the peer registry at
     * link allocation and refreshed live on any later
     * clock-offset update for that peer (see
     * bt_classic_test_set_peer_clock_offset). When the link was
     * created from an FHS reception the offset instead comes from
     * the FHS-slot derivation (bt_classic_test_fhs_reception):
     * peripheral_clock_offset = Central CLK27-1 at the reception
     * slot (FHS CLK27-2 << 1, CLK1=0 on even Central slots) minus
     * our native CLK27-1 at that slot (Vol 2 Part B 2.2.4/6.5.1.4).
     * Per-link drift: clk_drift_ppm is the master's clock rate
     * error vs the global virtual slot clock (test hook only; no
     * wire source in this packet model); the effective CLK adds
     * (slots - clk_drift_base) * ppm / 1e6 to the base offset, so
     * sniff anchor residues land on the drifted schedule while the
     * global slot counter stays shared. */
    uint32_t master_clk_offset;
    uint16_t clk_peer_offset15;   /* snapshot, bits 14:0 */
    int32_t clk_drift_ppm;        /* master-clock rate error vs slots */
    uint64_t clk_drift_base;      /* slot epoch of the drift residue */
    int clk_fhs_derived;          /* offset from FHS-slot derivation */
    uint32_t sniff_dsniff;
    uint8_t sniff_init2;
    uint16_t hold_interval, hold_max_iv, hold_min_iv;
    uint64_t hold_until;
    uint16_t park_interval, park_max_iv, park_min_iv;
    uint64_t park_next_beacon;
    int subrating_on;
    uint16_t sub_max_latency, sub_min_remote_to, sub_min_local_to;
    uint16_t link_policy;  /* Write_Link_Policy_Settings value, stored */
    uint64_t sniff_anchors, park_beacons;
    bt_classic_defq_entry_t defq[BT_CLASSIC_DEFQ_DEPTH];
    int defq_head, defq_tail, defq_count;
    uint32_t defq_dropped;
    int defq_bypass;       /* set while flushing a batch at an anchor */
    int authenticated;
    int encrypted;
    uint8_t link_key[16];
    int have_link_key;
    uint8_t link_key_type;
    uint8_t auth_stage;
    int auth_encrypt_pending;
    int ssp_enabled;
    uint8_t guest_io_cap;
    uint8_t guest_oob;       /* HCI IO_Capability_Reply OOB flag */
    uint8_t guest_auth_req;  /* HCI IO_Capability_Reply AuthReq */
    uint8_t peer_io_cap;
    uint8_t peer_oob;        /* peer OOB flag snapshot (LMP IO cap exch.) */
    uint8_t peer_auth_req;   /* peer AuthReq snapshot */
    int peer_key_lmax;       /* peer L_max snapshot (Part H 4.1) */
    int peer_key_lmin;       /* peer L_min snapshot */
    uint32_t nc_value;
    /* SSP association-model state (Part H 7.2): chosen model, Phase-3
     * check values, OOB randomizers (7.2.2) and Passkey Entry rounds
     * (7.2.3: 20 commitment rounds, final nonces Na20/Nb20). */
    uint8_t ssp_model;
    uint8_t ssp_link_key_type;
    uint8_t ssp_ea[16], ssp_eb[16];
    uint8_t oob_r_local[16], oob_r_peer[16];
    uint8_t oob_peer_hashc[16];
    int oob_local_valid;
    uint32_t pe_local_passkey, pe_peer_passkey;
    int pe_rounds_done, pe_failed_round, pe_display;
    uint8_t pe_last_ca[16], pe_last_cb[16];
    /* BR SSP Phase 1-4 state (Part H 7): deterministic harness
     * ECDH keys/nonces (mirrors the LE SC fixed-pattern style). */
    uint8_t ec_priv[32];     /* LE private key bytes */
    uint8_t ec_pub[64];      /* LE X||Y */
    uint8_t ec_peer_pub[64]; /* LE X||Y */
    uint8_t dhkey_be[32];    /* DHKey X coordinate, MSB first */
    uint8_t nonce_a[16];     /* initiator nonce Na */
    uint8_t nonce_b[16];     /* responder nonce Nb */
    int ssp_setup_done;
    /* E0 encryption state (Part H 3.2.5/4.3): ACO from E1, Kc from E3,
     * K_session from Kc, per-packet CLK26..1 packet counters. */
    uint8_t aco[12];
    uint8_t k_enc[16];
    uint8_t k_session[16];
    uint8_t enc_key_len;     /* negotiated effective key length (4.1) */
    int enc_paused;          /* encryption pause window (Part H 1.1/1.3) */
    uint32_t e0_tx_clk, e0_rx_clk;
    /* Secure Connections state (Part H 7.5/9; Vol 4 Part E 0x0C79/0x0C7A):
     * peer_sc = registry SC Controller+Host flag snapshot; key_from_ssp =
     * current link key came from SSP f2 (legacy PIN/stored keys use E0);
     * ccm_active = AES-CCM selected at encryption setup; aes_key/ccm_iv
     * from h3/h5; ACL payload counters are per-direction u64 (39-bit on
     * the wire); esco_clk/esco_day drive the clock-format nonce (model
     * CLK[27:1] counter standing in for the piconet clock, one increment
     * per eSCO packet in either direction — see bt_classic_ccm_esco_packet). */
    int peer_sc;
    int key_from_ssp;
    int ccm_active;
    uint8_t aes_key[16];
    uint8_t ccm_iv[8];       /* ACO, spec written (MSB-first) order */
    uint64_t ccm_tx_ctr, ccm_rx_ctr;
    uint32_t esco_clk;       /* next CLK[27:1] model value */
    uint32_t esco_day;       /* dayCounter (11-bit accumulation) */
    uint32_t mic_failures;
    uint16_t next_cid;
    uint8_t next_sig_id;
    uint8_t rfcomm_open[32];  /* per-DLCI flags (index = DLCI) */
    int a2dp_streaming;
    /* ERTM offer snapshot from the peer registry (link_alloc): what we
     * put in our Configure Request and require of the guest's. */
    int ertm_on;
    int ertm_only;
    uint8_t ertm_window;
    uint8_t ertm_max_transmit;
    uint16_t ertm_mps;
    int ertm_fcs;             /* FCS value offered in our ConfigReq */
    /* btlink2 legacy-mode offer snapshot (see peer struct). */
    int l2mode_offer;         /* 0 none, else 1/2/4 (3 via ertm_on) */
    uint8_t l2mode_window;
    uint8_t l2mode_max_transmit;
    uint16_t l2mode_mps;
    int l2mode_only;
    uint8_t supp_modes;       /* bitmask 1<<mode supported (1,2,3,4) */
    /* Negotiated SBC config from the last accepted SET_CONFIGURATION
     * (caps bytes verbatim; bit maps per A2DP Media Codec Capability:
     * freq 0x80=16k 0x40=32k 0x20=44.1k 0x10=48k, chan 0x08=mono
     * 0x04=dual 0x02=stereo 0x01=joint).  sbc_neg_valid gates PCM
     * decode; unset (no SET_CONFIGURATION yet) decodes permissively. */
    uint8_t sbc_neg_freq;
    uint8_t sbc_neg_chan;
    int sbc_neg_valid;
    bt_sbc_dec_t sbc_dec;      /* per-link SBC decoder/filterbank state */
    bt_classic_channel_t ch[BT_CLASSIC_MAX_CHANNELS];
} bt_classic_link_t;
/* ERTM entry points used before their definition below this block. */
static void bt_classic_ertm_send_sdu(bt_classic_link_t *L,
                                     bt_classic_channel_t *ch,
                                     const uint8_t *sdu, int len, int relay);
static void bt_classic_ertm_rx(bt_classic_link_t *L, bt_classic_channel_t *ch,
                               const uint8_t *pdu, int len);
static void bt_classic_ertm_tick_all(void);
static int bt_classic_ch_numbered(bt_classic_channel_t *ch);
static bt_classic_link_t bt_classic_links[BT_CLASSIC_MAX_LINKS];

typedef struct {
    int valid;
    uint8_t addr[6];
    uint32_t cod;
    uint16_t clock_offset;
    int32_t clock_drift_ppm;      /* fake peer clock drift (test hook) */
    char name[32];
    uint8_t pin[16];
    int pin_len;
    int pin_set;
    uint8_t link_key[16];
    int link_key_set;
    uint8_t io_cap;        /* fake peer IO capability (default 0x03) */
    uint8_t auth_req;      /* fake peer AuthReq octet (default 0) */
    uint8_t oob;           /* fake peer OOB flag (default 0) */
    uint32_t passkey;      /* fake peer entered passkey (PE, 7.2.3) */
    int passkey_set;
    int key_lmax;          /* fake peer L_max (Part H 4.1; default 16) */
    int key_lmin;          /* fake peer L_min (default 1) */
    int ssp;               /* fake peer negotiates SSP when on */
    int sc;                /* fake peer SC Controller+Host support (LMP bits) */
    int ertm_on;           /* offer ERTM in our Configure Request */
    int ertm_only;         /* refuse to open a non-ERTM channel */
    uint8_t ertm_window;   /* our advertised TxWindow (1..63) */
    uint8_t ertm_max_transmit; /* our advertised MaxTransmit (0 = inf) */
    uint16_t ertm_mps;     /* our advertised MPS */
    int ertm_fcs;            /* FCS value in our Configure Request */
    /* btlink2: legacy numbered-mode offer/support (Table 5.2). */
    int l2mode_offer;        /* mode offered in our ConfigReq (0=none) */
    uint8_t l2mode_window;   /* our advertised TxWindow for that mode */
    uint8_t l2mode_max_transmit;
    uint16_t l2mode_mps;     /* our advertised MPS for that mode */
    int l2mode_only;         /* refuse to open in any other mode */
    uint8_t supp_modes;      /* bitmask 1<<mode (1,2,3,4) supported */
} bt_classic_peer_t;
static bt_classic_peer_t bt_classic_peers[BT_CLASSIC_MAX_PEERS];
static int bt_classic_loopback = 1;
static int bt_classic_ssp_default;
/* Secure Connections host support (Vol 4 Part E 6.39; default disabled).
 * Set by HCI_Write_Secure_Connections_Host_Support (0x0C7A). The local
 * controller-support bit is always 1 in this model (CCM implemented);
 * a link is SC-capable only when this AND the peer flag are both on. */
static int bt_classic_sc_host_support;
/* Local E0 key-size limits (Part H 4.1: L_max/L_min, 1..16 octets;
 * defaults full-range, narrowed by Set_Min_Encryption_Key_Size or
 * the test setter). Peer limits live in the fake-peer registry. */
static int bt_classic_local_key_lmax = 16;
static int bt_classic_local_key_lmin = 1;
/* Test-injected local display passkey for PE_DISPLAY (7.2.3: the
 * passkey "should be generated randomly during each pairing"). */
static uint32_t bt_classic_local_passkey_value;
static int bt_classic_local_passkey_valid;
static uint32_t bt_classic_local_cod = 0x5A020C;
static int bt_classic_inquiry_active;

/* RFCOMM guest->peer data ring (drained by bt_classic_test_rfcomm_pop). */
typedef struct { uint8_t dlci; uint16_t len; uint8_t data[256]; }
    bt_classic_rfcomm_entry_t;
static bt_classic_rfcomm_entry_t bt_classic_rfcomm_ring[BT_CLASSIC_RFCOMM_RING];
static int bt_classic_rfcomm_head, bt_classic_rfcomm_tail, bt_classic_rfcomm_count;
/* A2DP SBC frame ring (runner-drainable; frames are raw SBC). */
typedef struct { uint16_t len; uint8_t data[1100]; } bt_classic_sbc_entry_t;
static bt_classic_sbc_entry_t bt_classic_sbc_ring[BT_CLASSIC_SBC_RING];
static int bt_classic_sbc_head, bt_classic_sbc_tail, bt_classic_sbc_count;
/* HIDP report ring (guest->peer payloads, header byte stripped). */
typedef struct { uint16_t len; uint8_t data[64]; } bt_classic_hid_entry_t;
static bt_classic_hid_entry_t bt_classic_hid_ring[BT_CLASSIC_HID_RING];
static int bt_classic_hid_head, bt_classic_hid_tail, bt_classic_hid_count;
/* ERTM poll-tick counter (monotonic; advanced by cyw43_bt_hci_poll and
 * bt_classic_test_ertm_tick) and the reassembled-SDU capture ring used
 * to verify whole-SDU delivery on ERTM channels in tests. */
static uint32_t bt_classic_ertm_ticks;
typedef struct { uint16_t len; uint8_t data[BT_CLASSIC_ERTM_SDU_MAX]; }
    bt_classic_ertm_sdu_entry_t;
static bt_classic_ertm_sdu_entry_t bt_classic_ertm_sdu_ring[BT_CLASSIC_ERTM_SDU_RING];
static int bt_classic_ertm_sdu_head, bt_classic_ertm_sdu_tail,
    bt_classic_ertm_sdu_count;

/* ---- SCO/eSCO synchronous links ---- */
typedef struct {
    int in_use;
    uint16_t handle;
    uint16_t acl_handle;
    uint8_t peer[6];
    uint8_t link_type;     /* 0x00 SCO, 0x02 eSCO (HCI link types) */
    uint32_t tx_bw, rx_bw;
    uint16_t max_latency;
    uint16_t packet_type;  /* negotiated (model choice from request mask) */
    uint8_t retrans_effort;
    uint8_t coding_format; /* voice/content coding byte as requested */
    uint8_t air_mode;      /* model map: 0 u-law, 1 A-law, 2 CVSD, 3 mSBC */
    uint8_t tx_interval;   /* slots between packets */
    uint8_t retx_interval; /* retransmission window, slots (0 = none) */
    uint16_t rx_pkt_len, tx_pkt_len;
    uint64_t tx_packets;
    /* btlink2 enhanced (0x043D/0x043E) coding-format fields. */
    uint8_t enhanced;
    uint8_t tx_coding[5], rx_coding[5], in_coding[5], out_coding[5];
    uint16_t tx_codec_frame, rx_codec_frame;
} bt_classic_sco_t;
static bt_classic_sco_t bt_classic_scos[BT_CLASSIC_MAX_SCO];

/* Guest->peer SCO PCM ring (codec passthrough, stamped in virtual slots). */
typedef struct {
    uint16_t handle;
    uint16_t len;
    uint64_t stamp_slots;
    uint8_t data[BT_CLASSIC_SCO_MAX_DATA];
} bt_classic_sco_entry_t;
static bt_classic_sco_entry_t bt_classic_sco_ring[BT_CLASSIC_SCO_RING];
static int bt_classic_sco_head, bt_classic_sco_tail, bt_classic_sco_count;

/* Pending incoming Connection Requests (0x04) awaiting Accept/Reject. */
typedef struct {
    int valid;
    uint8_t peer[6];
    uint8_t link_type;     /* 0x00 SCO, 0x01 ACL, 0x02 eSCO */
    uint32_t cod;
} bt_classic_pending_t;
#define BT_CLASSIC_MAX_PENDING 4
static bt_classic_pending_t bt_classic_pending[BT_CLASSIC_MAX_PENDING];

/* Virtual BR slot clock (625us/slot). Wall-synced (max of wall-derived
 * and explicitly ticked values, never regresses) by the beacon/H2B
 * polls; tests jump it via bt_classic_test_tick_slots. */
static uint64_t bt_classic_slots;
static uint64_t bt_classic_wall_base_ms, bt_classic_wall_base_slots;
static int bt_classic_wall_init;

static bt_classic_peer_t *bt_classic_peer_ensure(const uint8_t addr[6]) {
    bt_classic_peer_t *slot = NULL;
    for (int i = 0; i < BT_CLASSIC_MAX_PEERS; i++) {
        if (bt_classic_peers[i].valid && !memcmp(bt_classic_peers[i].addr, addr, 6))
            return &bt_classic_peers[i];
        if (!slot && !bt_classic_peers[i].valid) slot = &bt_classic_peers[i];
    }
    if (!slot) return NULL;
    memset(slot, 0, sizeof(*slot));
    slot->valid = 1;
    memcpy(slot->addr, addr, 6);
    slot->io_cap = 0x03;  /* NoInputNoOutput default */
    slot->key_lmax = 16;  /* Part H 4.1 defaults: full-range key sizes */
    slot->key_lmin = 1;
    return slot;
}
static bt_classic_peer_t *bt_classic_peer_find(const uint8_t addr[6]) {
    for (int i = 0; i < BT_CLASSIC_MAX_PEERS; i++)
        if (bt_classic_peers[i].valid && !memcmp(bt_classic_peers[i].addr, addr, 6))
            return &bt_classic_peers[i];
    return NULL;
}

static bt_classic_link_t *bt_classic_link_by_peer(const uint8_t peer[6]) {
    for (int i = 0; i < BT_CLASSIC_MAX_LINKS; i++)
        if (bt_classic_links[i].in_use && !memcmp(bt_classic_links[i].peer, peer, 6))
            return &bt_classic_links[i];
    return NULL;
}
static bt_classic_link_t *bt_classic_link_by_handle(uint16_t h) {
    for (int i = 0; i < BT_CLASSIC_MAX_LINKS; i++)
        if (bt_classic_links[i].in_use && bt_classic_links[i].handle == h)
            return &bt_classic_links[i];
    return NULL;
}
static bt_classic_link_t *bt_classic_link_alloc(const uint8_t peer[6],
                                                int outgoing) {
    bt_classic_link_t *L = bt_classic_link_by_peer(peer);
    if (L) { L->outgoing = outgoing; return L; }
    for (int i = 0; i < BT_CLASSIC_MAX_LINKS; i++) {
        if (bt_classic_links[i].in_use) continue;
        memset(&bt_classic_links[i], 0, sizeof(bt_classic_links[i]));
        L = &bt_classic_links[i];
        L->in_use = 1;
        L->handle = BT_CLASSIC_BASE_HANDLE + (uint16_t)i;
        memcpy(L->peer, peer, 6);
        L->outgoing = outgoing;
        L->next_cid = 0x0040;
        L->next_sig_id = 1;
        L->peer_io_cap = 0x03;
        L->peer_key_lmax = 16;
        L->peer_key_lmin = 1;
        L->pe_failed_round = -1;
        L->max_slots = 5;  /* default LMP max slots (active mode) */
        bt_classic_peer_t *P = bt_classic_peer_find(peer);
        if (P) {
            L->peer_io_cap = P->io_cap;
            L->peer_oob = P->oob;
            L->peer_auth_req = P->auth_req;
            L->peer_key_lmax = P->key_lmax ? P->key_lmax : 16;
            L->peer_key_lmin = P->key_lmin ? P->key_lmin : 1;
            L->ssp_enabled = P->ssp;
            L->peer_sc = P->sc;
            L->ertm_on = P->ertm_on;
            L->ertm_only = P->ertm_only;
            L->ertm_window = P->ertm_window;
            L->ertm_max_transmit = P->ertm_max_transmit;
            L->ertm_mps = P->ertm_mps;
            L->ertm_fcs = P->ertm_fcs;
            L->l2mode_offer = P->l2mode_offer;
            L->l2mode_window = P->l2mode_window;
            L->l2mode_max_transmit = P->l2mode_max_transmit;
            L->l2mode_mps = P->l2mode_mps;
            L->l2mode_only = P->l2mode_only;
            L->supp_modes = P->supp_modes;
            if (P->ertm_on) L->supp_modes |= (uint8_t)(1u << 3);
            /* Master CLK offset snapshot (see link struct): only a
             * Peripheral-role link's master clock comes from the
             * peer; a Central link's CLK is our own native clock. */
            L->clk_peer_offset15 = (uint16_t)(P->clock_offset & 0x7FFFu);
            L->clk_drift_ppm = outgoing ? 0 : P->clock_drift_ppm;
        }
        L->clk_drift_base = bt_classic_slots;
        L->master_clk_offset = outgoing ? 0
            : ((uint32_t)L->clk_peer_offset15 << 1);
        if (bt_classic_ssp_default) L->ssp_enabled = 1;
        return L;
    }
    return NULL;
}
static bt_classic_channel_t *bt_classic_ch_alloc(bt_classic_link_t *L) {
    for (int i = 0; i < BT_CLASSIC_MAX_CHANNELS; i++)
        if (!L->ch[i].in_use) {
            memset(&L->ch[i], 0, sizeof(L->ch[i]));
            L->ch[i].in_use = 1;
            return &L->ch[i];
        }
    return NULL;
}
static bt_classic_channel_t *bt_classic_ch_by_cid_us(bt_classic_link_t *L,
                                                     uint16_t cid) {
    for (int i = 0; i < BT_CLASSIC_MAX_CHANNELS; i++)
        if (L->ch[i].in_use && L->ch[i].cid_us == cid) return &L->ch[i];
    return NULL;
}
static bt_classic_channel_t *bt_classic_ch_by_psm(bt_classic_link_t *L,
                                                  uint16_t psm) {
    for (int i = 0; i < BT_CLASSIC_MAX_CHANNELS; i++)
        if (L->ch[i].in_use && L->ch[i].psm == psm) return &L->ch[i];
    return NULL;
}
static bt_classic_channel_t *bt_classic_ch_by_cid_guest(bt_classic_link_t *L,
                                                        uint16_t cid) {
    for (int i = 0; i < BT_CLASSIC_MAX_CHANNELS; i++)
        if (L->ch[i].in_use && L->ch[i].cid_guest == cid) return &L->ch[i];
    return NULL;
}

/* Room relay (ethertype 0x88B7): payload [srcBDADDR 6][dstBDADDR 6]
 * [op 1][data...]; op 0xC0 = HCI ACL relay ([acl_len u16][acl...]),
 * 0xC1 = CONNECT_REQ, 0xC2 = DISCONNECT,
 * 0xC3 = SCO relay ([acl_handle u16][link_type 1][sco_len u16]
 * [sco_data...]): sco_data is the codec payload WITHOUT the 2-byte
 * HCI SCO handle header (the bytes after [handle] in a type-0x03
 * packet, exactly what the local PCM ring stores), max 512 octets.
 * acl_handle/link_type are the SENDER's values (informational: the
 * receiver re-stamps its own SCO handle for that ACL link, handles
 * being local). Delivery requires a receiver-side SCO link bound
 * to the ACL link from srcBDADDR, else the packet is dropped —
 * mirroring ACL relay requiring the ACL link (CONNECT_REQ creates
 * only the ACL; the receiver's guest creates its SCO link by HCI).
 * No vnet room / loopback peer: bt_classic_room_tx no-ops, so the
 * local SCO paths are byte-identical to the pre-relay model. */
static void bt_classic_room_tx(bt_classic_link_t *L, uint8_t op,
                               const uint8_t *data, int dlen) {
    uint8_t f[14 + 13 + 1088];
    if (!vnet.enabled || cyw43.vnet_port < 0 || !L) return;
    if (!memcmp(L->peer, cyw43.bt_local_addr, 6)) return;  /* loopback */
    if (dlen < 0 || dlen > 1088) return;
    memset(f, 0xFF, 6);
    memcpy(f + 6, cyw43.mac_addr, 6);
    f[12] = 0x88; f[13] = 0xB7;
    memcpy(f + 14, cyw43.bt_local_addr, 6);
    memcpy(f + 20, L->peer, 6);
    f[26] = op;
    if (dlen > 0 && data) memcpy(f + 27, data, (size_t)dlen);
    vnet_tx_frame(cyw43.vnet_port, f, 27 + dlen);
}

static void bt_classic_e0_packet(const bt_classic_link_t *L, uint32_t clk,
                                 uint8_t *buf, int len);
/* AES-CCM packet core (defined with the SC crypto block below). */
static int bt_ccm_acl_pkt(const uint8_t key[16], const uint8_t iv[8],
                          uint64_t counter, int direction,
                          const uint8_t *in, int inlen,
                          uint8_t *out, int outcap, int decrypt);
static void bt_ccm_esco_pkt(const uint8_t key[16], const uint8_t iv[8],
                            uint32_t clk27_1, uint32_t day_counter,
                            uint8_t *buf, int len);
static int bt_classic_sc_link_capable(bt_classic_link_t *L);
/* Queue one HCI ACL packet toward the guest (type 0x02): 4B ACL header
 * (PB=10 start) + L2CAP header (len + CID) + payload. The CID stamped
 * is the DESTINATION cid (the guest's allocated CID, ch->cid_guest);
 * the guest stamps our cid_us when sending to us — asymmetric, like
 * real L2CAP. relay=1 also mirrors the framed ACL onto the room bus.
 * While the link is encrypted the bytes after the 4B ACL header are
 * E0-ciphered with the next TX packet counter (internal-responder
 * model: the HCI boundary carries the ciphered representation, which
 * is what the tests verify; see the gaps note in the final report). */
/* Queue one built ACL (or raw guest ACL, kind=1) for delivery at the
 * next power-mode wake/anchor. Returns 1 queued, 0 dropped (full). */
static int bt_classic_defq_push(bt_classic_link_t *L, int kind,
                                const uint8_t *bytes, int len,
                                int to_guest, int relay) {
    if (!L || len < 0 || len > BT_CLASSIC_DEFQ_MAX) { if (L) L->defq_dropped++; return 0; }
    if (L->defq_count >= BT_CLASSIC_DEFQ_DEPTH) { L->defq_dropped++; return 0; }
    bt_classic_defq_entry_t *e = &L->defq[L->defq_head];
    e->len = (uint16_t)len;
    e->kind = (uint8_t)kind;
    e->to_guest = to_guest ? 1 : 0;
    e->relay = relay ? 1 : 0;
    if (len > 0) memcpy(e->data, bytes, (size_t)len);
    L->defq_head = (L->defq_head + 1) % BT_CLASSIC_DEFQ_DEPTH;
    L->defq_count++;
    return 1;
}

static void bt_classic_send_acl_raw(bt_classic_link_t *L, uint16_t cid,
                                    const uint8_t *payload, int len,
                                    int to_guest, int relay) {
    uint8_t acl[4 + 4 + 1032 + 4];
    if (!L || !L->in_use || len < 0 || len > 1024) return;
    /* L2CAP PDU Length (§3.3.1): octets following the CID field
     * (Control/SDU-Length/Information/FCS) — the CID itself is not
     * counted. This matches the LE path (acl[4] = att_len) and the
     * §3.3.5 examples (I-frame PDU Length 14 = ctrl2+info10+FCS2). */
    int l2len = len;
    int totlen = 8 + len;
    acl[0] = L->handle & 0xFF;
    acl[1] = ((L->handle >> 8) & 0x0F) | 0x20;  /* PB=10 */
    acl[2] = (8 + len - 4) & 0xFF; acl[3] = ((8 + len - 4) >> 8) & 0xFF;
    acl[4] = l2len & 0xFF; acl[5] = (l2len >> 8) & 0xFF;
    acl[6] = cid & 0xFF; acl[7] = (cid >> 8) & 0xFF;
    if (len > 0) memcpy(acl + 8, payload, (size_t)len);
    if (L->encrypted && !L->enc_paused) {
        if (L->ccm_active) {
            /* AES-CCM: append encrypted MIC (Part H 9); HCI length in
             * this boundary model carries the MIC octets. Direction:
             * Central->Peripheral = 0 (we are Central iff outgoing). */
            int dir = L->outgoing ? 0 : 1;
            int n = bt_ccm_acl_pkt(L->aes_key, L->ccm_iv, L->ccm_tx_ctr++,
                                   dir, acl + 4, 4 + len, acl + 4,
                                   (int)sizeof(acl) - 4, 0);
            if (n < 0) return;
            totlen = 4 + n;
            acl[2] = (totlen - 4) & 0xFF; acl[3] = ((totlen - 4) >> 8) & 0xFF;
        } else {
            bt_classic_e0_packet(L, L->e0_tx_clk++, acl + 4, 4 + len);
        }
    }
    /* Power mode: while Hold/Sniff/Park the slave only exchanges ACL
     * at anchors/wake. Defer the whole built packet (guest delivery
     * and/or room relay) into the batch queue. */
    if (L->power_mode != BT_CLASSIC_MODE_ACTIVE && !L->defq_bypass &&
        (to_guest || relay)) {
        bt_classic_defq_push(L, 0, acl, totlen, to_guest, relay);
        return;
    }
    if (to_guest) cyw43_bt_queue_hci(0x02, acl, totlen);
    if (relay) {
        uint8_t d[2 + 1036];
        int alen = totlen;
        d[0] = alen & 0xFF; d[1] = (alen >> 8) & 0xFF;
        memcpy(d + 2, acl, (size_t)alen);
        bt_classic_room_tx(L, 0xC0, d, alen + 2);
    }
}
static void bt_classic_send_acl_ex(bt_classic_link_t *L, uint16_t cid,
                                   const uint8_t *payload, int len,
                                   int to_guest, int relay);
static void bt_classic_send_acl(bt_classic_link_t *L, uint16_t cid,
                                const uint8_t *payload, int len, int relay) {
    bt_classic_send_acl_ex(L, cid, payload, len, 1, relay);
}
/* SDU entry point for peer->guest traffic: on an open ERTM channel the
 * SDU is segmented into I-frames (bt_classic_ertm_send_sdu); every
 * other path (signaling CID, basic channels, room-relay-only sends)
 * is the original raw basic-mode send, byte-identical to before. */
static void bt_classic_send_acl_ex(bt_classic_link_t *L, uint16_t cid,
                                   const uint8_t *payload, int len,
                                   int to_guest, int relay) {
    if (to_guest && cid != 0x0001 && L && L->in_use) {
        bt_classic_channel_t *ch = bt_classic_ch_by_cid_guest(L, cid);
        /* §7.1: during a reconfiguration session (OPEN->CONFIG,
         * §6.1.5) channel data traffic is suspended pending the
         * outcome; signaling (CID 1) is unaffected. */
        if (ch && ch->cfg_reconf) return;
        if (ch && ch->open && bt_classic_ch_numbered(ch)) {
            bt_classic_ertm_send_sdu(L, ch, payload, len, relay);
            return;
        }
    }
    bt_classic_send_acl_raw(L, cid, payload, len, to_guest, relay);
}

/* ---- HCI event helpers (BR/EDR shapes) ---- */
static void bt_classic_send_event(const uint8_t *ev, int len) {
    cyw43_bt_queue_hci(0x04, ev, len);
}
static void bt_classic_queue_conn_complete(bt_classic_link_t *L, uint8_t status) {
    uint8_t ev[13];
    ev[0] = 0x03; ev[1] = 11; ev[2] = status;
    ev[3] = L->handle & 0xFF; ev[4] = (L->handle >> 8) & 0xFF;
    memcpy(ev + 5, L->peer, 6);
    ev[11] = 0x01;  /* link type ACL */
    ev[12] = L->encrypted ? 1 : 0;
    bt_classic_send_event(ev, 13);
}
static void bt_classic_queue_disc_complete(uint16_t handle, uint8_t reason) {
    uint8_t ev[6];
    ev[0] = 0x05; ev[1] = 4; ev[2] = 0x00;
    ev[3] = handle & 0xFF; ev[4] = (handle >> 8) & 0xFF;
    ev[5] = reason;
    bt_classic_send_event(ev, 6);
}
static void bt_classic_auth_complete(bt_classic_link_t *L, uint8_t status) {
    uint8_t ev[5];
    ev[0] = 0x06; ev[1] = 3; ev[2] = status;
    ev[3] = L->handle & 0xFF; ev[4] = (L->handle >> 8) & 0xFF;
    bt_classic_send_event(ev, 5);
}
static void bt_classic_encryption_change(bt_classic_link_t *L, uint8_t status,
                                         uint8_t enabled) {
    uint8_t ev[6];
    ev[0] = 0x08; ev[1] = 4; ev[2] = status;
    ev[3] = L->handle & 0xFF; ev[4] = (L->handle >> 8) & 0xFF;
    /* Vol 4 Part E 7.7.8 enhanced reporting (SC host support on):
     * 0x01 = on with E0, 0x02 = on with AES-CCM; legacy otherwise. */
    ev[5] = (enabled && L->ccm_active && bt_classic_sc_host_support)
            ? 0x02 : enabled;
    bt_classic_send_event(ev, 6);
}
static void bt_classic_link_key_notification(bt_classic_link_t *L) {
    uint8_t ev[2 + 23];
    ev[0] = 0x18; ev[1] = 23;
    memcpy(ev + 2, L->peer, 6);
    memcpy(ev + 8, L->link_key, 16);
    ev[24] = L->link_key_type;
    bt_classic_send_event(ev, 25);
}
/* Keypress Notification (Vol 4 Part E 7.7.49, event 0x3C): sent to the
 * Host after a passkey notification is RECEIVED from the remote
 * (KeyboardOnly) entering device via LMP_KEYPRESS_NOTIFICATION
 * (Vol 2 Part C 4.2.7.3.4). Notification_Type: 0=entry started,
 * 1=digit entered, 2=digit erased, 3=cleared, 4=entry completed
 * (same enum as HCI_Send_Keypress_Notification 7.3.63 and SMP
 * Table 3.8; the event carries no digit value). Model bulk-emits at
 * the acceptance point: started, one digit-entered per passkey digit
 * (6-digit zero-padded entry), completed. Local entry (we are the
 * KeyboardOnly side) is reported by the Host via the 0x0460 command
 * and does NOT generate a 0x3C event to ourselves. */
static void bt_classic_queue_keypress(bt_classic_link_t *L, uint8_t type) {
    uint8_t ev[9];
    ev[0] = 0x3C; ev[1] = 7;
    memcpy(ev + 2, L->peer, 6);
    ev[8] = type;
    bt_classic_send_event(ev, 9);
}
static void bt_classic_emit_peer_keypress(bt_classic_link_t *L) {
    bt_classic_queue_keypress(L, 0x00);
    for (int i = 0; i < 6; i++) bt_classic_queue_keypress(L, 0x01);
    bt_classic_queue_keypress(L, 0x04);
}
static void bt_classic_simple_pairing_complete(bt_classic_link_t *L,
                                               uint8_t status) {
    uint8_t ev[9];
    ev[0] = 0x36; ev[1] = 7; ev[2] = status;
    memcpy(ev + 3, L->peer, 6);
    bt_classic_send_event(ev, 9);
}

/* ---- BR link power modes + SCO/eSCO (see block header) ---- */
static void bt_classic_queue_mode_change(bt_classic_link_t *L, uint8_t mode,
                                         uint16_t interval) {
    uint8_t ev[8];
    ev[0] = 0x14; ev[1] = 6; ev[2] = 0x00;  /* Mode Change: status */
    ev[3] = L->handle & 0xFF; ev[4] = (L->handle >> 8) & 0xFF;
    ev[5] = mode;
    ev[6] = interval & 0xFF; ev[7] = (interval >> 8) & 0xFF;
    bt_classic_send_event(ev, 8);
}
static void bt_classic_queue_max_slots(bt_classic_link_t *L, uint8_t slots) {
    uint8_t ev[5];
    ev[0] = 0x1B; ev[1] = 3;  /* Max Slots Change */
    ev[2] = L->handle & 0xFF; ev[3] = (L->handle >> 8) & 0xFF;
    ev[4] = slots;
    bt_classic_send_event(ev, 5);
}
/* Effective sniff anchor period: sniff interval, widened by sniff
 * subrating (max_latency+1 sniff intervals per wake, capped by any
 * nonzero subrating timeout, all in slots). */
static uint32_t bt_classic_sniff_effective(bt_classic_link_t *L) {
    uint32_t iv = L->sniff_interval ? L->sniff_interval : 1;
    if (L->subrating_on) {
        uint32_t cand = iv * ((uint32_t)L->sub_max_latency + 1u);
        uint32_t cap = 0;
        if (L->sub_min_remote_to && (!cap || L->sub_min_remote_to < cap))
            cap = L->sub_min_remote_to;
        if (L->sub_min_local_to && (!cap || L->sub_min_local_to < cap))
            cap = L->sub_min_local_to;
        if (cap && cand > cap) cand = cap;
        iv = cand;
    }
    return iv ? iv : 1;
}
static int bt_classic_handle_h2b_acl_raw(const uint8_t *p, int len);
/* Flush the deferred batch in order. Caller sets Active mode first for
 * wake flushes; anchor flushes call this with mode still Sniff but the
 * replay bypasses re-deferral by queueing/processing directly. */
static void bt_classic_defq_flush(bt_classic_link_t *L) {
    /* Replay bypasses deferral: at a sniff anchor the mode is still
     * Sniff, but this batch is exactly what the anchor delivers
     * (including loopback replies generated by raw guest packets). */
    L->defq_bypass = 1;
    while (L->defq_count > 0) {
        bt_classic_defq_entry_t *e = &L->defq[L->defq_tail];
        uint8_t bytes[BT_CLASSIC_DEFQ_MAX];
        int kind = e->kind, to_guest = e->to_guest, relay = e->relay;
        int n = e->len;
        memcpy(bytes, e->data, (size_t)n);
        L->defq_tail = (L->defq_tail + 1) % BT_CLASSIC_DEFQ_DEPTH;
        L->defq_count--;
        if (kind == 1) {  /* raw guest H2B ACL: (re)process now */
            bt_classic_handle_h2b_acl_raw(bytes, n);
            continue;
        }
        if (to_guest) cyw43_bt_queue_hci(0x02, bytes, n);
        if (relay) {
            uint8_t d[2 + BT_CLASSIC_DEFQ_MAX];
            if (n + 2 <= (int)sizeof(d)) {
                d[0] = n & 0xFF; d[1] = (n >> 8) & 0xFF;
                memcpy(d + 2, bytes, (size_t)n);
                bt_classic_room_tx(L, 0xC0, d, n + 2);
            }
        }
    }
    L->defq_bypass = 0;
}
/* Master CLK27-1 (Vol 2 Part B 1.1: the 27-bit slot-ticking part of
 * the 28-bit CLK; CLK0 half-slot phase is 0 at slot boundaries in
 * this slot-granular model). Advances 1 per virtual slot, plus the
 * per-link drift correction (clk_drift_ppm since clk_drift_base)
 * when a drift is configured; zero for undrifted links, so the
 * undrifted path is byte-identical to the plain slot+offset sum. */
static int64_t bt_classic_link_drift_correction_at(bt_classic_link_t *L,
                                                   uint64_t slot) {
    if (!L->clk_drift_ppm || slot <= L->clk_drift_base) return 0;
    uint64_t elapsed = slot - L->clk_drift_base;
    uint64_t mag = L->clk_drift_ppm < 0
        ? (uint64_t)(-(int64_t)L->clk_drift_ppm)
        : (uint64_t)L->clk_drift_ppm;
    /* Split at 1e6 slots so neither partial product overflows u64
     * for any realistic slot count. */
    uint64_t corr = (elapsed / 1000000u) * mag +
                    ((elapsed % 1000000u) * mag) / 1000000u;
    return L->clk_drift_ppm < 0 ? -(int64_t)corr : (int64_t)corr;
}
static uint32_t bt_classic_master_clk27_1_at(bt_classic_link_t *L,
                                             uint64_t slot) {
    int64_t v = (int64_t)slot + (int64_t)L->master_clk_offset +
                bt_classic_link_drift_correction_at(L, slot);
    return (uint32_t)v & 0x7FFFFFFu;
}
static uint32_t bt_classic_master_clk27_1(bt_classic_link_t *L) {
    return bt_classic_master_clk27_1_at(L, bt_classic_slots);
}
/* Fold accumulated drift into the base offset and restart the drift
 * epoch at the current slot (used when the offset is replaced or
 * the ppm changes, so the effective CLK is continuous). */
static void bt_classic_link_clk_rebase(bt_classic_link_t *L) {
    int64_t corr = bt_classic_link_drift_correction_at(L, bt_classic_slots);
    if (corr) {
        int64_t v = (int64_t)L->master_clk_offset + corr;
        L->master_clk_offset = (uint32_t)(v & 0x7FFFFFF);
    }
    L->clk_drift_base = bt_classic_slots;
}
/* Sniff init-2 transform of a CLK27-1 value (§8.7): {~CLK27,CLK26-1}
 * when CLK27=1, identity otherwise. */
static uint32_t bt_classic_clk_transformed(uint32_t clk) {
    return ((clk >> 26) & 1u) ? (clk ^ (1u << 26)) : clk;
}
/* Smallest slot >= min_slot whose transformed master CLK satisfies
 * CLK mod eff == d, under the link's drifted clock. The unwrapped
 * CLK (slot + offset + drift correction) is monotonic for
 * ppm > -1e6, so: take the residue at min_slot, compute the next
 * unwrapped CLK value carrying residue d, and binary-search the
 * first slot reaching it. (If an increment-2 drift step skips the
 * exact residue value, the first slot at/after it is returned —
 * the slot-granular approximation of the crossing; init-2
 * transform-region crossings keep the pre-existing approximation.) */
static int64_t bt_classic_master_clk_unwrapped_at(bt_classic_link_t *L,
                                                  uint64_t slot) {
    return (int64_t)slot + (int64_t)L->master_clk_offset +
           bt_classic_link_drift_correction_at(L, slot);
}
static uint64_t bt_classic_sniff_find_residue_slot(bt_classic_link_t *L,
                                                   uint32_t eff, uint32_t d,
                                                   uint64_t min_slot) {
    uint32_t clk0 = bt_classic_master_clk27_1_at(L, min_slot);
    uint32_t r0 = bt_classic_clk_transformed(clk0) % eff;
    if (r0 == d) return min_slot;
    int64_t target = bt_classic_master_clk_unwrapped_at(L, min_slot) +
                     (int64_t)((d + eff - r0) % eff);
    uint64_t lo = min_slot, hi = min_slot + eff + 64;
    while (bt_classic_master_clk_unwrapped_at(L, hi) < target &&
           hi < min_slot + 64ull * eff + 1024ull)
        hi = min_slot + (hi - min_slot) * 2 + 64;
    while (lo < hi) {
        uint64_t mid = lo + (hi - lo) / 2;
        if (bt_classic_master_clk_unwrapped_at(L, mid) >= target)
            hi = mid;
        else
            lo = mid + 1;
    }
    return lo;
}
/* (Re)anchor the sniff schedule one effective interval ahead on the
 * master clock (Vol 2 Part B 8.7): the sending device picks the
 * init procedure from CLK27 (init 1 when 0, init 2 when 1) and an
 * even Dsniff; anchors are the slots where the (possibly init-2
 * transformed) clock satisfies CLK mod Tsniff == Dsniff, spaced
 * Tsniff apart thereafter. This controller chooses
 * Dsniff = (anchor clock at setup) mod Tsniff rounded down to even
 * (anchors must land on Central slots, CLK1=0, i.e. even CLK27-1),
 * so the first anchor is the next slot boundary carrying that
 * residue, strictly in the future. sniff_anchor_phase reports
 * Dsniff (the CLK residue), NOT a slot-counter residue.
 * Offset provenance: links created from a scripted FHS reception
 * carry the FHS-slot derivation (bt_classic_test_fhs_reception,
 * Vol 2 Part B 2.2.4/6.5.1.4: Central CLK27-1 at reception =
 * FHS CLK27-2 << 1, CLK1=0 on even Central slots, minus our native
 * CLK27-1 at the reception slot); synthetic links without an FHS
 * reception fall back to the peer's inquiry clock_offset (HCI
 * bits[16:2] of the difference), refreshed live when that value
 * updates (2.2.4 peripheral_clock_offset tracking; a sniffing link
 * re-anchors). Per-link drift (clk_drift_ppm, test hook — this
 * packet model has no drift wire source) shifts the effective CLK
 * by (slot - epoch) * ppm / 1e6; a drifted link's anchors are
 * placed by residue search on the drifted clock instead of the
 * fixed eff slot spacing. The init-2 transform is applied to the
 * residue computation; anchor spacing stays eff slots (undrifted),
 * and crossing the 2^27 day wrap re-anchors (bt_classic_power_process)
 * so the CLK residue survives the wrap. */
static void bt_classic_sniff_reanchor(bt_classic_link_t *L) {
    uint32_t eff = bt_classic_sniff_effective(L);
    uint32_t clk = bt_classic_master_clk27_1(L);
    uint32_t a, d, delta;
    L->sniff_init2 = (uint8_t)((clk >> 26) & 1u);  /* CLK27 of CLK28 */
    a = L->sniff_init2 ? (clk ^ (1u << 26)) : clk; /* {~CLK27,CLK26-1} */
    d = (a % eff) & ~1u;
    L->sniff_dsniff = d;
    L->sniff_anchor_phase = d;
    if (L->clk_drift_ppm) {
        L->sniff_next_anchor = bt_classic_sniff_find_residue_slot(
            L, eff, d, bt_classic_slots + 1);
        return;
    }
    delta = (d + eff - (a % eff)) % eff;
    if (delta == 0) delta = eff;
    L->sniff_next_anchor = bt_classic_slots + delta;
}
/* Enter a low-power mode: state + Mode Change + Max Slots Change(1). */
static void bt_classic_power_enter(bt_classic_link_t *L, uint8_t mode,
                                   uint16_t interval) {
    L->power_mode = mode;
    L->max_slots = 1;
    if (mode == BT_CLASSIC_MODE_SNIFF) {
        L->sniff_interval = interval;
        bt_classic_sniff_reanchor(L);  /* master-CLK anchor, §8.7 */
    } else if (mode == BT_CLASSIC_MODE_HOLD) {
        L->hold_interval = interval;
        L->hold_until = bt_classic_slots + (interval ? interval : 1);
    } else if (mode == BT_CLASSIC_MODE_PARK) {
        L->park_interval = interval;
        L->park_next_beacon = bt_classic_slots + (interval ? interval : 1);
    }
    bt_classic_queue_mode_change(L, mode, interval);
    bt_classic_queue_max_slots(L, 1);
}
/* Exit to Active: Mode Change(Active,0) + Max Slots Change(5), then
 * flush the deferred batch. No-op when already Active. */
static void bt_classic_power_exit_active(bt_classic_link_t *L) {
    if (!L || L->power_mode == BT_CLASSIC_MODE_ACTIVE) return;
    L->power_mode = BT_CLASSIC_MODE_ACTIVE;
    L->max_slots = 5;
    bt_classic_queue_mode_change(L, BT_CLASSIC_MODE_ACTIVE, 0);
    bt_classic_queue_max_slots(L, 5);
    bt_classic_defq_flush(L);
}
/* One park beacon slot event: count it; wake (exit park + flush) iff
 * ACL is pending (broadcast-wake stub, see block header). Returns 1
 * when the beacon woke the link. */
static int bt_classic_park_beacon(bt_classic_link_t *L) {
    if (!L || L->power_mode != BT_CLASSIC_MODE_PARK) return 0;
    L->park_beacons++;
    if (L->defq_count > 0) {
        bt_classic_power_exit_active(L);
        return 1;
    }
    return 0;
}
/* Run due power transitions for all links at the current slot counter:
 * sniff anchors (batch flush, once per tick batch), hold expiry,
 * park beacons. */
static void bt_classic_power_process(void) {
    for (int i = 0; i < BT_CLASSIC_MAX_LINKS; i++) {
        bt_classic_link_t *L = &bt_classic_links[i];
        if (!L->in_use || L->power_mode == BT_CLASSIC_MODE_ACTIVE) continue;
        if (L->power_mode == BT_CLASSIC_MODE_SNIFF) {
            uint32_t eff = bt_classic_sniff_effective(L);
            if (eff && bt_classic_slots >= L->sniff_next_anchor) {
                uint64_t missed;
                int wrap;
                if (L->clk_drift_ppm) {
                    /* Drifted CLK: count anchors by elapsed CLK
                     * (not slot) distance and advance to the next
                     * slot carrying the preserved Dsniff residue on
                     * the drifted clock — the drifted schedule. The
                     * 2^27 day-wrap test uses unwrapped drifted CLK
                     * sums; a wrap still re-anchors (new Dsniff). */
                    int64_t clkdiff =
                        (int64_t)(bt_classic_slots - L->sniff_next_anchor) +
                        bt_classic_link_drift_correction_at(L, bt_classic_slots) -
                        bt_classic_link_drift_correction_at(L, L->sniff_next_anchor);
                    missed = clkdiff > 0 ? (uint64_t)clkdiff / eff + 1 : 1;
                    int64_t day_a =
                        (int64_t)L->sniff_next_anchor +
                        (int64_t)L->master_clk_offset +
                        bt_classic_link_drift_correction_at(L, L->sniff_next_anchor);
                    int64_t day_b =
                        (int64_t)bt_classic_slots +
                        (int64_t)L->master_clk_offset +
                        bt_classic_link_drift_correction_at(L, bt_classic_slots);
                    wrap = (day_a >> 27) != (day_b >> 27);
                    L->sniff_anchors += missed;
                    if (wrap) {
                        bt_classic_sniff_reanchor(L);
                    } else {
                        L->sniff_next_anchor = bt_classic_sniff_find_residue_slot(
                            L, eff, L->sniff_dsniff, bt_classic_slots + 1);
                    }
                    bt_classic_defq_flush(L);
                    continue;
                }
                missed = (bt_classic_slots - L->sniff_next_anchor) / eff + 1;
                L->sniff_anchors += missed;
                /* 2^27 day wrap (CLK27-1 wraps at 2^27 slots): slot-
                 * space anchor spacing no longer matches the CLK
                 * residue when eff does not divide 2^27, so crossing
                 * a wrap boundary re-anchors from the current master
                 * CLK (recomputing Dsniff/init) rather than advancing
                 * arithmetically. */
                if (((L->sniff_next_anchor + L->master_clk_offset) >> 27) !=
                    ((bt_classic_slots + L->master_clk_offset) >> 27)) {
                    bt_classic_sniff_reanchor(L);
                } else {
                    L->sniff_next_anchor += missed * eff;
                }
                bt_classic_defq_flush(L);
            }
        } else if (L->power_mode == BT_CLASSIC_MODE_HOLD) {
            if (bt_classic_slots >= L->hold_until)
                bt_classic_power_exit_active(L);
        } else if (L->power_mode == BT_CLASSIC_MODE_PARK) {
            uint32_t iv = L->park_interval ? L->park_interval : 1;
            if (bt_classic_slots >= L->park_next_beacon) {
                uint64_t missed =
                    (bt_classic_slots - L->park_next_beacon) / iv + 1;
                L->park_next_beacon += missed * iv;
                /* Beacons observed; only the last due beacon can wake
                 * (pending data would have woken at the first one). */
                L->park_beacons += missed;
                if (L->defq_count > 0) bt_classic_power_exit_active(L);
            }
        }
    }
}
/* Wall-sync the slot clock (1 slot = 625us = 1600/s), then process. */
static void bt_classic_sync_wall_slots(void) {
    uint64_t now = cyw43_now_ms();
    if (!bt_classic_wall_init) {
        bt_classic_wall_init = 1;
        bt_classic_wall_base_ms = now;
        bt_classic_wall_base_slots = bt_classic_slots;
        return;
    }
    uint64_t wall_slots = bt_classic_wall_base_slots +
        (now - bt_classic_wall_base_ms) * 1600u / 1000u;
    if (wall_slots > bt_classic_slots) bt_classic_slots = wall_slots;
}
static void bt_classic_power_poll_from_wall(void) {
    bt_classic_sync_wall_slots();
    bt_classic_power_process();
}
void cyw43_bt_classic_poll(void) {
    bt_classic_power_poll_from_wall();
}
/* Negotiated-interval choice (documented model): the peer (central)
 * accepts the requested minimum when it is nonzero and <= max, else
 * the maximum, else a sane default. All units are slots. */
static uint16_t bt_classic_pick_interval(uint16_t min_iv, uint16_t max_iv,
                                         uint16_t def_iv) {
    if (min_iv && (!max_iv || min_iv <= max_iv)) return min_iv;
    if (max_iv) return max_iv;
    if (min_iv) return min_iv;
    return def_iv;
}

/* ---- SCO/eSCO helpers ---- */
static bt_classic_sco_t *bt_classic_sco_by_handle(uint16_t h) {
    for (int i = 0; i < BT_CLASSIC_MAX_SCO; i++)
        if (bt_classic_scos[i].in_use && bt_classic_scos[i].handle == h)
            return &bt_classic_scos[i];
    return NULL;
}
static bt_classic_sco_t *bt_classic_sco_by_acl(uint16_t acl) {
    for (int i = 0; i < BT_CLASSIC_MAX_SCO; i++)
        if (bt_classic_scos[i].in_use && bt_classic_scos[i].acl_handle == acl)
            return &bt_classic_scos[i];
    return NULL;
}
/* Model packet table: preferred packet type from the request mask in
 * descending-bandwidth order, its slot interval and payload bytes.
 * eSCO types: EV3/EV4/EV5/2-EV3/2-EV5/3-EV3/3-EV5; SCO types HV1/2/3. */
typedef struct { uint16_t type; uint8_t interval; uint16_t len; int esco; }
    bt_classic_sco_pkt_t;
static const bt_classic_sco_pkt_t bt_classic_sco_pkts[] = {
    { 0x0200, 12, 360, 1 },  /* 3-EV5 */
    { 0x0080, 12, 240, 1 },  /* 2-EV5 */
    { 0x0100,  6,  90, 1 },  /* 3-EV3 */
    { 0x0040,  6,  60, 1 },  /* 2-EV3 */
    { 0x0020, 12, 120, 1 },  /* EV5 */
    { 0x0010, 12, 120, 1 },  /* EV4 */
    { 0x0008,  6,  30, 1 },  /* EV3 */
    { 0x0004,  6,  30, 0 },  /* HV3 */
    { 0x0002,  4,  20, 0 },  /* HV2 */
    { 0x0001,  2,  10, 0 },  /* HV1 */
};
static const bt_classic_sco_pkt_t *bt_classic_sco_pick_packet(uint16_t mask) {
    for (unsigned i = 0; i < sizeof(bt_classic_sco_pkts) / sizeof(bt_classic_sco_pkts[0]); i++)
        if (mask & bt_classic_sco_pkts[i].type) return &bt_classic_sco_pkts[i];
    return NULL;
}
/* Creation failure status for sync commands: under AES-CCM an SCO-only
 * packet-type mask cannot be established -> 0x0E (Vol 4 Part E Setup_
 * Synchronous_Connection; Part B 6.5.2 SCO not sent under AES-CCM). */
static uint8_t bt_classic_sco_fail_status(bt_classic_link_t *L,
                                          uint16_t mask) {
    const bt_classic_sco_pkt_t *pk = bt_classic_sco_pick_packet(mask);
    if (L && L->encrypted && !L->enc_paused && L->ccm_active && pk &&
        !pk->esco)
        return 0x0E;
    return pk ? 0x0A : 0x12;
}
static void bt_classic_queue_conn_complete_sco(bt_classic_sco_t *S) {
    bt_classic_link_t *L = bt_classic_link_by_handle(S->acl_handle);
    uint8_t ev[13];
    ev[0] = 0x03; ev[1] = 11; ev[2] = 0x00;
    ev[3] = S->handle & 0xFF; ev[4] = (S->handle >> 8) & 0xFF;
    memcpy(ev + 5, S->peer, 6);
    ev[11] = S->link_type;  /* 0x00 SCO / 0x02 eSCO */
    ev[12] = (L && L->encrypted) ? 1 : 0;
    bt_classic_send_event(ev, 13);
}
static void bt_classic_queue_sync_complete(bt_classic_sco_t *S) {
    uint8_t ev[19];
    ev[0] = 0x2C; ev[1] = 17; ev[2] = 0x00;  /* Synchronous Connection Complete */
    ev[3] = S->handle & 0xFF; ev[4] = (S->handle >> 8) & 0xFF;
    memcpy(ev + 5, S->peer, 6);
    ev[11] = S->link_type;
    ev[12] = S->tx_interval;
    ev[13] = S->retx_interval;
    ev[14] = S->rx_pkt_len & 0xFF; ev[15] = (S->rx_pkt_len >> 8) & 0xFF;
    ev[16] = S->tx_pkt_len & 0xFF; ev[17] = (S->tx_pkt_len >> 8) & 0xFF;
    ev[18] = S->air_mode;
    bt_classic_send_event(ev, 19);
}
static void bt_classic_queue_sync_changed(bt_classic_sco_t *S) {
    uint8_t ev[12];
    ev[0] = 0x2D; ev[1] = 10; ev[2] = 0x00;  /* Synchronous Connection Changed */
    ev[3] = S->handle & 0xFF; ev[4] = (S->handle >> 8) & 0xFF;
    ev[5] = S->tx_interval;
    ev[6] = S->retx_interval;
    ev[7] = S->rx_pkt_len & 0xFF; ev[8] = (S->rx_pkt_len >> 8) & 0xFF;
    ev[9] = S->tx_pkt_len & 0xFF; ev[10] = (S->tx_pkt_len >> 8) & 0xFF;
    ev[11] = S->air_mode;
    bt_classic_send_event(ev, 12);
}
/* Retransmission-window derivation shared by create + enhance-modify. */
static uint8_t bt_classic_sco_retx_window(const bt_classic_sco_pkt_t *pk,
                                          uint8_t retrans_effort) {
    if (retrans_effort == 0xFF) return 0;
    if (retrans_effort == 0) return pk->interval;
    uint32_t w = ((uint32_t)pk->interval * retrans_effort + 9u) / 10u;
    return (uint8_t)(w ? w : 1);
}
/* Create + announce one SCO/eSCO link over ACL L. coding_format is the
 * host's voice-setting byte (Setup/Accept Synchronous) or content-
 * format byte (Add_SCO legacy); air_mode uses the documented model
 * map (not a full Voice_Setting decode): coding 0->u-law(0),
 * 1->A-law(1), 2->mSBC(3) for eSCO / CVSD(2) for SCO, else CVSD(2).
 * Returns the link, or NULL when the SCO table is full. */
static bt_classic_sco_t *bt_classic_create_sco_ex(
        bt_classic_link_t *L, uint16_t packet_mask, uint8_t retrans_effort,
        uint8_t coding_format, uint32_t tx_bw, uint32_t rx_bw,
        uint16_t max_latency,
        const uint8_t txcf[5], const uint8_t rxcf[5],
        const uint8_t incf[5], const uint8_t outcf[5],
        uint16_t tx_frame_size, uint16_t rx_frame_size) {
    const bt_classic_sco_pkt_t *pk = bt_classic_sco_pick_packet(packet_mask);
    bt_classic_sco_t *S = NULL;
    if (!pk) return NULL;
    if (L && L->encrypted && !L->enc_paused && L->ccm_active && !pk->esco)
        return NULL;  /* SCO-only under AES-CCM: fail status 0x0E callers */
    for (int i = 0; i < BT_CLASSIC_MAX_SCO; i++)
        if (!bt_classic_scos[i].in_use) { S = &bt_classic_scos[i]; break; }
    if (!S) return NULL;
    memset(S, 0, sizeof(*S));
    S->in_use = 1;
    S->handle = (uint16_t)(BT_CLASSIC_SCO_HANDLE_BASE +
                           (uint16_t)(S - bt_classic_scos));
    S->acl_handle = L->handle;
    memcpy(S->peer, L->peer, 6);
    S->link_type = pk->esco ? 0x02 : 0x00;
    S->tx_bw = tx_bw; S->rx_bw = rx_bw;
    S->max_latency = max_latency;
    S->packet_type = pk->type;
    S->retrans_effort = retrans_effort;
    S->coding_format = coding_format;
    S->tx_interval = pk->interval;
    /* Retransmission window from the effort (% of tx interval);
     * 0xFF (don't care/none) -> no retransmission window. */
    S->retx_interval = bt_classic_sco_retx_window(pk, retrans_effort);
    S->rx_pkt_len = pk->len;
    S->tx_pkt_len = pk->len;
    if (coding_format == 0x00) S->air_mode = 0;
    else if (coding_format == 0x01) S->air_mode = 1;
    else if (coding_format == 0x02) S->air_mode = pk->esco ? 3 : 2;
    else S->air_mode = 2;
    if (txcf) {
        /* Enhanced path (7.1.45/46): store the coding formats verbatim;
         * Air_Mode in the Complete/Changed events is the first octet
         * of Transmit_Coding_Format (7.7.35), so it overrides the
         * legacy model map above. */
        S->enhanced = 1;
        if (rxcf) memcpy(S->rx_coding, rxcf, 5);
        if (incf) memcpy(S->in_coding, incf, 5);
        if (outcf) memcpy(S->out_coding, outcf, 5);
        memcpy(S->tx_coding, txcf, 5);
        S->coding_format = txcf[0];
        S->air_mode = txcf[0];
        S->tx_codec_frame = tx_frame_size;
        S->rx_codec_frame = rx_frame_size;
    }
    return S;
}
static bt_classic_sco_t *bt_classic_create_sco(
        bt_classic_link_t *L, uint16_t packet_mask, uint8_t retrans_effort,
        uint8_t coding_format, uint32_t tx_bw, uint32_t rx_bw,
        uint16_t max_latency) {
    return bt_classic_create_sco_ex(L, packet_mask, retrans_effort,
                                    coding_format, tx_bw, rx_bw,
                                    max_latency, NULL, NULL, NULL, NULL,
                                    0, 0);
}
/* Announce a created SCO link: Connection Complete (0x03) +
 * Synchronous Connection Complete (0x2C) + (eSCO)
 * Synchronous Connection Changed (0x2D). Callers queue the command's
 * Command Complete first, matching the existing classic ordering. */
static void bt_classic_announce_sco(bt_classic_sco_t *S) {
    bt_classic_queue_conn_complete_sco(S);
    bt_classic_queue_sync_complete(S);
    if (S->link_type == 0x02) bt_classic_queue_sync_changed(S);
}
static void bt_classic_teardown_sco(bt_classic_sco_t *S, uint8_t reason) {
    uint16_t h = S->handle;
    memset(S, 0, sizeof(*S));
    bt_classic_queue_disc_complete(h, reason);
}
/* Guest Disconnect targeting a SCO handle: tear down only the SCO
 * link (the owning ACL stays up). Returns 1 when consumed. */
static int bt_classic_disconnect_sco_handle(uint16_t handle, uint8_t reason) {
    bt_classic_sco_t *S = bt_classic_sco_by_handle(handle);
    if (!S) return 0;
    bt_classic_teardown_sco(S, reason ? reason : 0x16);
    return 1;
}
static void bt_classic_sco_push_ring(uint16_t handle, const uint8_t *data,
                                     int len) {
    bt_classic_sco_entry_t *e = &bt_classic_sco_ring[bt_classic_sco_head];
    e->handle = handle;
    e->len = (uint16_t)len;
    e->stamp_slots = bt_classic_slots;
    if (len > 0) memcpy(e->data, data, (size_t)len);
    bt_classic_sco_head = (bt_classic_sco_head + 1) % BT_CLASSIC_SCO_RING;
    if (bt_classic_sco_count < BT_CLASSIC_SCO_RING) {
        bt_classic_sco_count++;
    } else {
        bt_classic_sco_tail =
            (bt_classic_sco_tail + 1) % BT_CLASSIC_SCO_RING;
    }
}
/* Consume one guest SCO packet (H2B ring type 0x03 payload:
 * [handle 2B (PB/BC flags in byte 1 high nibble)][audio...]).
 * Codec passthrough into the PCM ring. While the owning ACL link is
 * encrypted (and not paused) the payload bytes arrive E0-ciphered —
 * point-to-point ciphering covers every packet payload on the link
 * (Part H 4.2/4.3: "Each packet payload shall be ciphered
 * separately", broadcast excepted; SCO/eSCO are point-to-point
 * logical links) — and are deciphered here with the next RX packet
 * counter (shared with ACL rx packets: one central clock, 4.3).
 * The 2-byte SCO header stays plain, mirroring the ACL header.
 * Returns 1 when the packet was ours/consumed. */
static int bt_classic_handle_h2b_sco(const uint8_t *p, int len) {
    if (!p || len < 2) return 1;
    uint16_t handle = (uint16_t)(p[0] | (((uint16_t)p[1] & 0x0F) << 8));
    bt_classic_sco_t *S = bt_classic_sco_by_handle(handle);
    if (!S) return 1;  /* unknown SCO handle: swallow (drop) */
    int dlen = len - 2;
    if (dlen > BT_CLASSIC_SCO_MAX_DATA) dlen = BT_CLASSIC_SCO_MAX_DATA;
    bt_classic_link_t *L = bt_classic_link_by_handle(S->acl_handle);
    if (L && L->encrypted && !L->enc_paused && L->ccm_active &&
        S->link_type != 0x02) {
        /* Vol 2 Part B 6.5.2: "SCO packets shall not be sent when
         * AES-CCM Encryption is enabled" (eSCO only, clock nonce). */
        S->tx_packets++;
        return 1;
    }
    if (L && L->encrypted && !L->enc_paused && dlen > 0) {
        uint8_t tmp[BT_CLASSIC_SCO_MAX_DATA];
        memcpy(tmp, p + 2, (size_t)dlen);
        if (L->ccm_active) {
            bt_ccm_esco_pkt(L->aes_key, L->ccm_iv, L->esco_clk,
                            L->esco_day, tmp, dlen);
            if (++L->esco_clk >= 0x8000000u) { L->esco_clk = 0; L->esco_day++; }
        } else {
            bt_classic_e0_packet(L, L->e0_rx_clk++, tmp, dlen);
        }
        bt_classic_sco_push_ring(handle, tmp, dlen);
    } else {
        bt_classic_sco_push_ring(handle, p + 2, dlen);
    }
    S->tx_packets++;
    /* btlink2: mirror to the room peer as op 0xC3 (see format at
     * bt_classic_room_tx). No room peer -> no-op, ring path above
     * is unchanged (loopback-compatible). */
    {
        bt_classic_link_t *L = bt_classic_link_by_handle(S->acl_handle);
        if (L) {
            uint8_t d[5 + BT_CLASSIC_SCO_MAX_DATA];
            d[0] = (uint8_t)(S->acl_handle & 0xFF);
            d[1] = (uint8_t)(S->acl_handle >> 8);
            d[2] = S->link_type;
            d[3] = (uint8_t)(dlen & 0xFF);
            d[4] = (uint8_t)(dlen >> 8);
            if (dlen > 0) memcpy(d + 5, p + 2, (size_t)dlen);
            bt_classic_room_tx(L, 0xC3, d, 5 + dlen);
        }
    }
    return 1;
}
static bt_classic_pending_t *bt_classic_pending_ensure(const uint8_t peer[6]) {
    bt_classic_pending_t *slot = NULL;
    for (int i = 0; i < BT_CLASSIC_MAX_PENDING; i++) {
        if (bt_classic_pending[i].valid &&
            !memcmp(bt_classic_pending[i].peer, peer, 6))
            return &bt_classic_pending[i];
        if (!slot && !bt_classic_pending[i].valid)
            slot = &bt_classic_pending[i];
    }
    if (!slot) return NULL;
    memset(slot, 0, sizeof(*slot));
    memcpy(slot->peer, peer, 6);
    return slot;
}
static bt_classic_pending_t *bt_classic_pending_find(const uint8_t peer[6]) {
    for (int i = 0; i < BT_CLASSIC_MAX_PENDING; i++)
        if (bt_classic_pending[i].valid &&
            !memcmp(bt_classic_pending[i].peer, peer, 6))
            return &bt_classic_pending[i];
    return NULL;
}
static void bt_classic_pending_clear(bt_classic_pending_t *P) {
    if (P) memset(P, 0, sizeof(*P));
}
/* =====================================================================
 * Spec cryptography for BR/EDR (Vol 2 Part H): SAFER+ Ar/A'r (6.2),
 * Hash/E1 (6.1), E21/E22 (6.3), E3 (6.4), E0 (4.4-4.6 + Table 4.4),
 * BR SSP f1/g/f2/f3 (7.7). Byte arrays are in spec written order
 * (octet 0 first, as in the Part G traces). All of these paths are
 * verified against the Part G sample data by the test hooks at the
 * end of this block. LMP secrets that would be random per session on
 * the air (IN_RAND, LK_RANDs, AU_RAND, EN_RAND, ECDH keys/nonces, OOB
 * randomizer, PE round nonces) are generated per use by the harness
 * RNG below (fresh per reset/use by default; deterministic patterns
 * or injected values via the bt_classic_test_harness_* hooks restore
 * exact spec-derived keys for vector tests); a real controller
 * exchanges fresh values over LMP, which never crosses the HCI here.
 * ===================================================================== */
static uint8_t bt_safer_exp_tab[256], bt_safer_log_tab[256];
static int bt_safer_tabs_ready;
static void bt_safer_init_tabs(void) {
    if (bt_safer_tabs_ready) return;
    uint32_t v = 1;  /* 45^i mod 257 */
    for (int i = 0; i < 256; i++) {
        uint8_t e = (v == 256) ? 0 : (uint8_t)v;  /* e(x)=45^x mod 257 mod 256 (6.2.2) */
        bt_safer_exp_tab[i] = e;
        bt_safer_log_tab[e] = (uint8_t)i;         /* l(x): inverse of e */
        v = (v * 45u) % 257u;
    }
    bt_safer_tabs_ready = 1;
}
static void bt_safer_expand(const uint8_t key[16], uint8_t rk[17][16]) {
    uint8_t lk[17];
    memcpy(lk, key, 16);
    uint8_t p = 0;
    for (int i = 0; i < 16; i++) p ^= key[i];
    lk[16] = p;
    memcpy(rk[0], key, 16);
    for (int i = 0; i < 16; i++) {
        for (int j = 0; j < 17; j++) lk[j] = (uint8_t)((lk[j] << 3) | (lk[j] >> 5));
        int k = 17 * i + 35, m = i + 1;
        for (int j = 0; j < 16; j++) {
            rk[i + 1][j] = (uint8_t)(lk[m] +
                bt_safer_exp_tab[bt_safer_exp_tab[(k + j) & 255]]);
            m = (m == 16) ? 0 : m + 1;
        }
    }
}
#define BT_SAFER_PHT(a, b) do { \
    x[a] = (uint8_t)(x[a] + x[b]); x[b] = (uint8_t)(x[b] + x[a]); } while (0)
static void bt_safer_round(uint8_t x[16], const uint8_t *k1, const uint8_t *k2) {
    for (int j = 0; j < 16; j++) {
        if (j % 4 == 0 || j % 4 == 3)
            x[j] = (uint8_t)(bt_safer_exp_tab[x[j] ^ k1[j]] + k2[j]);
        else
            x[j] = (uint8_t)(bt_safer_log_tab[(uint8_t)(x[j] + k1[j])] ^ k2[j]);
    }
    /* Pseudo-Hadamard Transform, 4 stages (6.2.1, Fig 6.2). */
    BT_SAFER_PHT(1,0); BT_SAFER_PHT(3,2); BT_SAFER_PHT(5,4); BT_SAFER_PHT(7,6);
    BT_SAFER_PHT(9,8); BT_SAFER_PHT(11,10); BT_SAFER_PHT(13,12); BT_SAFER_PHT(15,14);
    BT_SAFER_PHT(7,0); BT_SAFER_PHT(1,2); BT_SAFER_PHT(3,4); BT_SAFER_PHT(5,6);
    BT_SAFER_PHT(11,8); BT_SAFER_PHT(9,10); BT_SAFER_PHT(15,12); BT_SAFER_PHT(13,14);
    BT_SAFER_PHT(3,0); BT_SAFER_PHT(15,2); BT_SAFER_PHT(7,4); BT_SAFER_PHT(1,6);
    BT_SAFER_PHT(5,8); BT_SAFER_PHT(13,10); BT_SAFER_PHT(11,12); BT_SAFER_PHT(9,14);
    BT_SAFER_PHT(13,0); BT_SAFER_PHT(5,2); BT_SAFER_PHT(9,4); BT_SAFER_PHT(11,6);
    BT_SAFER_PHT(15,8); BT_SAFER_PHT(1,10); BT_SAFER_PHT(3,12); BT_SAFER_PHT(7,14);
    uint8_t o[16];
    memcpy(o, x, 16);
    o[0]=x[14]; o[14]=x[12]; o[12]=x[10]; o[10]=x[2]; o[2]=x[8]; o[8]=x[4]; o[4]=x[0];
    o[1]=x[7]; o[7]=x[11]; o[11]=x[5]; o[5]=x[13]; o[13]=x[1];
    o[15]=x[3]; o[3]=x[15];
    memcpy(x, o, 16);
}
#undef BT_SAFER_PHT
/* Ar (prime=0) / A'r (prime=1, 6.2): in A'r the input of round 1 is
 * mixed into the input of round 3 (XOR on exp positions, addition on
 * log positions — the trace-verified reading of Fig 6.2). */
static void bt_safer_ar(const uint8_t key[16], const uint8_t pt[16],
                        uint8_t out[16], int prime) {
    bt_safer_init_tabs();
    uint8_t rk[17][16], x[16], orig[16];
    bt_safer_expand(key, rk);
    memcpy(x, pt, 16); memcpy(orig, pt, 16);
    for (int r = 0; r < 8; r++) {
        if (prime && r == 2) {
            for (int j = 0; j < 16; j++) {
                if (j % 4 == 0 || j % 4 == 3) x[j] ^= orig[j];
                else x[j] = (uint8_t)(x[j] + orig[j]);
            }
        }
        bt_safer_round(x, rk[2*r], rk[2*r + 1]);
    }
    for (int j = 0; j < 16; j++) {
        if (j % 4 == 0 || j % 4 == 3) x[j] ^= rk[16][j];
        else x[j] = (uint8_t)(x[j] + rk[16][j]);
    }
    memcpy(out, x, 16);
}
static void bt_legacy_ktilde(const uint8_t K[16], uint8_t out[16]) {
    static const uint8_t c[8] = {233,229,223,193,179,167,149,131};
    for (int i = 0; i < 16; i++) {
        uint8_t cc = c[i & 7];
        if (i < 8) out[i] = (i % 2 == 0) ? (uint8_t)(K[i] + cc) : (uint8_t)(K[i] ^ cc);
        else       out[i] = (i % 2 == 0) ? (uint8_t)(K[i] ^ cc) : (uint8_t)(K[i] + cc);
    }
}
/* Hash(K,I1,I2,L) (EQ 13): T=Ar(K,I1); A'(K~, (T xor I1) + E(I2,L))
 * with byte-wise xor-then-add and E expanding I2 by i mod L (EQ 14). */
static void bt_legacy_hash(const uint8_t K[16], const uint8_t I1[16],
                           const uint8_t *I2, int L, uint8_t out[16]) {
    uint8_t T[16], Kt[16], inp[16];
    bt_safer_ar(K, I1, T, 0);
    bt_legacy_ktilde(K, Kt);
    for (int j = 0; j < 16; j++)
        inp[j] = (uint8_t)((T[j] ^ I1[j]) + I2[j % L]);
    bt_safer_ar(Kt, inp, out, 1);
}
static void bt_legacy_e1(const uint8_t K[16], const uint8_t randv[16],
                         const uint8_t addr[6], uint8_t out[16]) {
    bt_legacy_hash(K, randv, addr, 6, out);   /* [0..3]=SRES, [4..15]=ACO */
}
static uint8_t bt_legacy_pin_augment(const uint8_t *pin, int pin_len,
                                     const uint8_t addr[6], uint8_t pinp[16]) {
    int lp = pin_len + 6;
    if (lp > 16) lp = 16;
    if (pin_len > 16) pin_len = 16;
    if (pin_len > 0) memcpy(pinp, pin, (size_t)pin_len);
    for (int i = pin_len; i < lp; i++) pinp[i] = addr[i - pin_len];
    return (uint8_t)lp;
}
static void bt_legacy_e21(const uint8_t randv[16], const uint8_t addr[6],
                          uint8_t out[16]) {
    uint8_t X[16], Y[16];
    memcpy(X, randv, 16); X[15] ^= 6;         /* RAND xor 6*2^120 (EQ 19) */
    for (int i = 0; i < 16; i++) Y[i] = addr[i % 6];
    bt_safer_ar(X, Y, out, 1);
}
static void bt_legacy_e22(const uint8_t randv[16], const uint8_t *pinp,
                          int lp, uint8_t out[16]) {
    uint8_t X[16], Y[16];
    for (int i = 0; i < 16; i++) X[i] = pinp[i % lp];
    memcpy(Y, randv, 16); Y[15] ^= (uint8_t)lp;  /* RAND xor L'*2^120 (EQ 22) */
    bt_safer_ar(X, Y, out, 1);
}
static void bt_legacy_e3(const uint8_t K[16], const uint8_t randv[16],
                         const uint8_t cof[12], uint8_t out[16]) {
    bt_legacy_hash(K, randv, cof, 12, out);
}
static void bt_classic_const16(uint8_t out[16], uint8_t base, uint8_t mul) {
    for (int i = 0; i < 16; i++) out[i] = (uint8_t)(base + mul * i);
}

/* ---- Harness secret generation (Part H 2: "Each device shall have a
 * random number generator"; 3.2.5 EN_RAND, 7.2.1 nonces "shall be
 * freshly generated with each instantiation"). LMP never crosses the
 * HCI boundary here, so the controller-side secrets that a real LM
 * would exchange fresh per session (IN_RAND, LK_RANDs, AU_RAND,
 * EN_RAND, SSP ECDH keys/nonces, OOB randomizer, PE round nonces) are
 * generated per use by default:
 *  - native: bytes from /dev/urandom;
 *  - fallback (incl. WASM, where there is no host urandom file):
 *    splitmix64 counter stream seeded per reset from the reset count,
 *    wall clock (cyw43_now_ms) and -- native only -- the pid.
 * Deterministic mode (bt_classic_test_harness_set_deterministic) or
 * per-field injection (bt_classic_test_harness_inject) restores the
 * exact pre-existing harness constants / known values so vector
 * tests can assert spec-derived keys. The deterministic flag survives
 * resets (tests set it once after cyw43_init); injection does not. */
typedef struct {
    uint8_t au_rand[16], en_rand[16], in_rand[16];
    uint8_t lk_rand_a[16], lk_rand_b[16];
    uint8_t ec_priv[32], peer_priv[32];
    uint8_t nonce_a[16], nonce_b[16], oob_r_local[16];
    uint32_t valid_mask;    /* fields populated by generation/injection */
    uint32_t inject_mask;   /* fields pinned by injection */
    int deterministic;
    uint32_t reset_count;
    uint64_t rng_state;
} bt_harness_state_t;
static bt_harness_state_t bt_harness;
static uint64_t bt_harness_splitmix(void) {
    uint64_t z = (bt_harness.rng_state += 0x9E3779B97F4A7C15ULL);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
}
static void bt_harness_fill_rand(uint8_t *out, int len) {
#ifndef __EMSCRIPTEN__
    FILE *f = fopen("/dev/urandom", "rb");
    if (f) {
        size_t got = fread(out, 1, (size_t)len, f);
        fclose(f);
        if (got == (size_t)len) return;
    }
#endif
    for (int i = 0; i < len; i += 8) {
        uint64_t v = bt_harness_splitmix();
        for (int b = 0; b < 8 && i + b < len; b++)
            out[i + b] = (uint8_t)(v >> (8 * b));
    }
}
static void bt_harness_seed_reset(void) {
    bt_harness.reset_count++;
    bt_harness.rng_state ^= (uint64_t)bt_harness.reset_count * 0x9E3779B9ULL
        + cyw43_now_ms() * 0xBF58476DULL + 0x2545F4914F6CDD1DULL;
#ifndef __EMSCRIPTEN__
    bt_harness.rng_state ^= (uint64_t)(uint32_t)getpid() << 32;
#endif
    bt_harness.valid_mask = 0;
    bt_harness.inject_mask = 0;
    memset(bt_harness.au_rand, 0, sizeof(bt_harness.au_rand));
    memset(bt_harness.en_rand, 0, sizeof(bt_harness.en_rand));
    memset(bt_harness.in_rand, 0, sizeof(bt_harness.in_rand));
    memset(bt_harness.lk_rand_a, 0, sizeof(bt_harness.lk_rand_a));
    memset(bt_harness.lk_rand_b, 0, sizeof(bt_harness.lk_rand_b));
    memset(bt_harness.ec_priv, 0, sizeof(bt_harness.ec_priv));
    memset(bt_harness.peer_priv, 0, sizeof(bt_harness.peer_priv));
    memset(bt_harness.nonce_a, 0, sizeof(bt_harness.nonce_a));
    memset(bt_harness.nonce_b, 0, sizeof(bt_harness.nonce_b));
    memset(bt_harness.oob_r_local, 0, sizeof(bt_harness.oob_r_local));
}
/* One generated field: injected value wins, then the deterministic
 * pattern (the original fixed harness constants), else fresh bytes. */
static void bt_harness_gen16(uint8_t *stored, uint32_t mask_bit,
                             uint8_t base, uint8_t mul_step, uint8_t out[16]) {
    if (bt_harness.inject_mask & mask_bit) {
        memcpy(out, stored, 16);
    } else if (bt_harness.deterministic) {
        bt_classic_const16(out, base, mul_step);
        memcpy(stored, out, 16);
    } else {
        bt_harness_fill_rand(out, 16);
        memcpy(stored, out, 16);
    }
    bt_harness.valid_mask |= mask_bit;
}
static void bt_harness_gen_au_rand(uint8_t out[16]) {
    bt_harness_gen16(bt_harness.au_rand, BT_CLASSIC_HARNESS_AU_RAND, 0x5C, 7, out);
}
static void bt_harness_gen_en_rand(uint8_t out[16]) {
    bt_harness_gen16(bt_harness.en_rand, BT_CLASSIC_HARNESS_EN_RAND, 0xE8, 13, out);
}
static void bt_harness_gen_in_rand(uint8_t out[16]) {
    bt_harness_gen16(bt_harness.in_rand, BT_CLASSIC_HARNESS_IN_RAND, 0x31, 3, out);
}
static void bt_harness_gen_lk_rand_a(uint8_t out[16]) {
    bt_harness_gen16(bt_harness.lk_rand_a, BT_CLASSIC_HARNESS_LK_RAND_A, 0x77, 5, out);
}
static void bt_harness_gen_lk_rand_b(uint8_t out[16]) {
    bt_harness_gen16(bt_harness.lk_rand_b, BT_CLASSIC_HARNESS_LK_RAND_B, 0x19, 11, out);
}
static void bt_harness_gen_nonce_a(uint8_t out[16]) {
    bt_harness_gen16(bt_harness.nonce_a, BT_CLASSIC_HARNESS_NONCE_A, 0xA0, 1, out);
}
static void bt_harness_gen_nonce_b(uint8_t out[16]) {
    bt_harness_gen16(bt_harness.nonce_b, BT_CLASSIC_HARNESS_NONCE_B, 0xB0, 1, out);
}
static void bt_harness_gen_oob_r(uint8_t out[16]) {
    bt_harness_gen16(bt_harness.oob_r_local, BT_CLASSIC_HARNESS_OOB_R, 0xD0, 1, out);
}
static void bt_harness_gen_priv(uint8_t *stored, uint32_t mask_bit,
                                uint8_t base, uint8_t mul_step, uint8_t out[32]) {
    if (bt_harness.inject_mask & mask_bit) {
        memcpy(out, stored, 32);
    } else if (bt_harness.deterministic) {
        for (int i = 0; i < 32; i++) out[i] = (uint8_t)(base + mul_step * i);
        memcpy(stored, out, 32);
    } else {
        bt_harness_fill_rand(out, 32);
        memcpy(stored, out, 32);
    }
    /* Part H 7.6: private keys < 2^255 in this model; never zero. */
    out[31] &= 0x7F;
    int nz = 0;
    for (int i = 0; i < 32; i++) nz |= out[i];
    if (!nz) out[0] = 1;
    bt_harness.valid_mask |= mask_bit;
}
static void bt_harness_gen_ec_priv(uint8_t out[32]) {
    bt_harness_gen_priv(bt_harness.ec_priv, BT_CLASSIC_HARNESS_EC_PRIV, 0x30, 7, out);
}
static void bt_harness_gen_peer_priv(uint8_t out[32]) {
    bt_harness_gen_priv(bt_harness.peer_priv, BT_CLASSIC_HARNESS_PEER_PRIV, 0x11, 3, out);
}
/* PE round nonces (7.2.3): fresh 128-bit nonce per round per side.
 * Deterministic harness pattern: Na_r = 0xA0+16r+j, Nb_r = 0xB0+16r+j
 * (round index from the MSB bit, r=0..19); injected nonce_a/b are not
 * used for rounds (they pin the NC/JW single nonces). */
static void bt_harness_gen_pe_nonce(int initiator_side, int round, uint8_t out[16]) {
    if (bt_harness.deterministic) {
        uint8_t base = initiator_side ? 0xA0 : 0xB0;
        for (int j = 0; j < 16; j++)
            out[j] = (uint8_t)(base + 16 * round + j);
    } else {
        bt_harness_fill_rand(out, 16);
    }
}

/* ---- E0 stream cipher (Part H 4.4-4.6) ---- */
typedef struct { uint64_t reg[4]; uint8_t c, cp; } bt_e0_state_t;
static const uint8_t bt_e0_len[4] = {25, 31, 33, 39};
static const uint8_t bt_e0_taps[4][4] = {   /* from newest bit (bit 0), Table 4.2 */
    {7,11,19,24}, {11,15,23,30}, {3,23,27,32}, {3,27,35,38}};
static const uint8_t bt_e0_outbit[4] = {23, 23, 31, 31};  /* positions 24/24/32/32 */
static uint8_t bt_e0_t2(uint8_t c) { return (uint8_t)(((c & 1) << 1) | (((c >> 1) & 1) ^ (c & 1))); }
static void bt_e0_shift(bt_e0_state_t *st, int i, uint8_t inp, int closed) {
    uint64_t reg = st->reg[i];
    uint8_t nw;
    if (closed) {
        uint8_t f = 0;
        for (int t = 0; t < 4; t++) f ^= (uint8_t)((reg >> bt_e0_taps[i][t]) & 1);
        nw = (uint8_t)(f ^ inp);
    } else nw = inp;
    st->reg[i] = ((reg << 1) | nw) & ((1ULL << bt_e0_len[i]) - 1ULL);
}
static int bt_e0_combine(bt_e0_state_t *st) {
    int x[4], sum = 0;
    for (int i = 0; i < 4; i++) { x[i] = (int)((st->reg[i] >> bt_e0_outbit[i]) & 1); sum += x[i]; }
    int z = x[0] ^ x[1] ^ x[2] ^ x[3] ^ (st->c & 1);
    uint8_t s = (uint8_t)((sum + st->c) >> 1);
    uint8_t nc = (uint8_t)(s ^ st->c ^ bt_e0_t2(st->cp));
    st->cp = st->c; st->c = nc;
    return z;
}
/* Per-packet init (4.5): shift in the 208 Figure-4.5 input bits
 * (49/55/49/55 per LFSR, feedback closing per register), run the
 * combiner from t=40 reset at t=39, then parallel-load the last 128
 * of the 200 generated bits at t=240 keeping the blend registers. */
static void bt_e0_init(bt_e0_state_t *st, const uint8_t ks[16],
                       const uint8_t addr[6], uint32_t clk26) {
    uint8_t seq[4][55];
    int n[4] = {0,0,0,0};
    uint8_t clb[4];
    for (int j = 0; j < 4; j++) clb[j] = (uint8_t)(clk26 >> (8 * j));
    #define E0_PUT(regidx, bitval) seq[regidx][n[regidx]++] = (uint8_t)(bitval)
    #define E0_PUTBYTE(regidx, byteval) do { \
        for (int b_ = 0; b_ < 8; b_++) E0_PUT(regidx, ((byteval) >> b_) & 1); } while (0)
    #define E0_PUTCL(regidx, bit0, cnt) do { \
        for (int b_ = 0; b_ < (cnt); b_++) { int bit_ = (bit0) + b_; \
            E0_PUT(regidx, (clb[bit_ >> 3] >> (bit_ & 7)) & 1); } } while (0)
    E0_PUT(0, (clb[3] >> 0) & 1);                       /* CL[24] */
    E0_PUTBYTE(0, ks[0]); E0_PUTBYTE(0, ks[4]); E0_PUTBYTE(0, ks[8]); E0_PUTBYTE(0, ks[12]);
    E0_PUTCL(0, 8, 8);                                  /* CL[8..15] */
    E0_PUTBYTE(0, addr[2]);
    E0_PUT(1,1); E0_PUT(1,0); E0_PUT(1,0);              /* constant 111001 (split) */
    E0_PUTCL(1, 0, 4);                                  /* CL[0..3] */
    E0_PUTBYTE(1, ks[1]); E0_PUTBYTE(1, ks[5]); E0_PUTBYTE(1, ks[9]); E0_PUTBYTE(1, ks[13]);
    E0_PUTBYTE(1, addr[0]); E0_PUTBYTE(1, addr[3]);
    E0_PUT(2, (clb[3] >> 1) & 1);                       /* CL[25] */
    E0_PUTBYTE(2, ks[2]); E0_PUTBYTE(2, ks[6]); E0_PUTBYTE(2, ks[10]); E0_PUTBYTE(2, ks[14]);
    E0_PUTCL(2, 16, 8);                                 /* CL[16..23] */
    E0_PUTBYTE(2, addr[4]);
    E0_PUT(3,1); E0_PUT(3,1); E0_PUT(3,1);
    E0_PUTCL(3, 4, 4);                                  /* CL[4..7] */
    E0_PUTBYTE(3, ks[3]); E0_PUTBYTE(3, ks[7]); E0_PUTBYTE(3, ks[11]); E0_PUTBYTE(3, ks[15]);
    E0_PUTBYTE(3, addr[1]); E0_PUTBYTE(3, addr[5]);
    #undef E0_PUTCL
    #undef E0_PUTBYTE
    #undef E0_PUT
    memset(st, 0, sizeof(*st));
    uint8_t zb[200];
    int zn = 0;
    uint8_t held_c = 0, held_cp = 0;
    for (int t = 1; t < 240; t++) {
        for (int i = 0; i < 4; i++) {
            uint8_t inp = (t - 1 < n[i]) ? seq[i][t - 1] : 0;
            bt_e0_shift(st, i, inp, t > bt_e0_len[i]);
        }
        if (t == 39) { st->c = 0; st->cp = 0; (void)bt_e0_combine(st); }
        else if (t >= 40) {
            held_c = st->c; held_cp = st->cp;
            zb[zn++] = (uint8_t)bt_e0_combine(st);
        }
    }
    uint8_t Zb[16];
    for (int j = 0; j < 16; j++) {
        uint8_t v = 0;
        for (int b = 0; b < 8; b++) v |= (uint8_t)(zb[72 + 8 * j + b] << b);
        Zb[j] = v;
    }
    st->reg[0] = (uint64_t)Zb[0] | ((uint64_t)Zb[4] << 8) | ((uint64_t)Zb[8] << 16) |
                 ((uint64_t)(Zb[12] & 1) << 24);
    st->reg[1] = (uint64_t)Zb[1] | ((uint64_t)Zb[5] << 8) | ((uint64_t)Zb[9] << 16) |
                 ((uint64_t)(Zb[12] >> 1) << 24);
    st->reg[2] = (uint64_t)Zb[2] | ((uint64_t)Zb[6] << 8) | ((uint64_t)Zb[10] << 16) |
                 ((uint64_t)Zb[13] << 24) | ((uint64_t)(Zb[15] & 1) << 32);
    st->reg[3] = (uint64_t)Zb[3] | ((uint64_t)Zb[7] << 8) | ((uint64_t)Zb[11] << 16) |
                 ((uint64_t)Zb[14] << 24) | ((uint64_t)(Zb[15] >> 1) << 32);
    st->c = held_c; st->cp = held_cp;
}
static void bt_e0_apply(bt_e0_state_t *st, uint8_t *buf, int len) {
    for (int i = 0; i < len; i++) {
        uint8_t b = 0;
        for (int bit = 0; bit < 8; bit++) {
            b |= (uint8_t)(bt_e0_combine(st) << bit);
            for (int r = 0; r < 4; r++) bt_e0_shift(st, r, 0, 1);
        }
        buf[i] ^= b;
    }
}
/* K_session = g2(L) * (K_enc mod g1(L)) over GF(2) (EQ 10, Table 4.4).
 * Polynomials are (hi,lo) u64 pairs, bit i = coefficient of x^i, which
 * is octet i/8 bit i%8 of the byte arrays (4.5 bit numbering). */
typedef struct { uint64_t hi, lo; } bt_poly128_t;
static const bt_poly128_t bt_e0_g1[17] = {
    {0,0},
    {0x0000000000000000ULL,0x000000000000011dULL},
    {0x0000000000000000ULL,0x000000000001003fULL},
    {0x0000000000000000ULL,0x00000000010000dbULL},
    {0x0000000000000000ULL,0x00000001000000afULL},
    {0x0000000000000000ULL,0x0000010000000039ULL},
    {0x0000000000000000ULL,0x0001000000000291ULL},
    {0x0000000000000000ULL,0x0100000000000095ULL},
    {0x0000000000000001ULL,0x000000000000001bULL},
    {0x0000000000000100ULL,0x0000000000000609ULL},
    {0x0000000000010000ULL,0x0000000000000215ULL},
    {0x0000000001000000ULL,0x000000000000013bULL},
    {0x0000000100000000ULL,0x00000000000000ddULL},
    {0x0000010000000000ULL,0x000000000000049dULL},
    {0x0001000000000000ULL,0x000000000000014fULL},
    {0x0100000000000000ULL,0x00000000000000e7ULL},
    {0x8000000000000000ULL,0x0000000000000000ULL},  /* x^128: remainder is identity */
};
static const bt_poly128_t bt_e0_g2[17] = {
    {0,0},
    {0x00e275a0abd218d4ULL,0xcf928b9bbf6cb08fULL},
    {0x0001e3f63d7659b3ULL,0x7f18c258cff6efefULL},
    {0x000001bef66c6c3aULL,0xb1030a5a1919808bULL},
    {0x000000016ab89969ULL,0xde17467fd3736ad9ULL},
    {0x0000000001630632ULL,0x91da50ec55715247ULL},
    {0x0000000000002c93ULL,0x52aa6cc054468311ULL},
    {0x00000000000000b3ULL,0xf7fffce279f3a073ULL},
    {0x0000000000000000ULL,0xa1ab815bc7ec8025ULL},
    {0x0000000000000000ULL,0x0002c98011d8b04dULL},
    {0x0000000000000000ULL,0x0000058e24f9a4bbULL},
    {0x0000000000000000ULL,0x0000000ca76024d7ULL},
    {0x0000000000000000ULL,0x000000001c9c26b9ULL},
    {0x0000000000000000ULL,0x000000000026d9e3ULL},
    {0x0000000000000000ULL,0x0000000000004377ULL},
    {0x0000000000000000ULL,0x0000000000000089ULL},
    {0x0000000000000000ULL,0x0000000000000001ULL},
};
static void bt_poly128_shl(const bt_poly128_t *a, int s, bt_poly128_t *r) {
    if (s <= 0) { *r = *a; return; }
    if (s >= 64) { r->hi = a->lo << (s - 64); r->lo = 0; }
    else { r->hi = (a->hi << s) | (a->lo >> (64 - s)); r->lo = a->lo << s; }
}
static int bt_poly128_bit(const bt_poly128_t *a, int i) {
    return (i < 64) ? (int)((a->lo >> i) & 1) : (int)((a->hi >> (i - 64)) & 1);
}
static void bt_e0_session_key(const uint8_t kenc[16], int L, uint8_t out[16]) {
    if (L < 1) L = 1;
    if (L > 16) L = 16;
    bt_poly128_t a, rem, prod, t;
    a.lo = 0; a.hi = 0;
    for (int j = 0; j < 8; j++) a.lo |= (uint64_t)kenc[j] << (8 * j);
    for (int j = 0; j < 8; j++) a.hi |= (uint64_t)kenc[8 + j] << (8 * j);
    rem = a;
    int degm = 8 * L;
    if (degm < 128) {
        for (int bit = 127; bit >= degm; bit--) {
            if (bt_poly128_bit(&rem, bit)) {
                bt_poly128_shl(&bt_e0_g1[L], bit - degm, &t);
                rem.hi ^= t.hi; rem.lo ^= t.lo;
            }
        }
    }
    prod.hi = 0; prod.lo = 0;
    for (int i = 0; i < 128; i++) {
        if (bt_poly128_bit(&bt_e0_g2[L], i)) {
            bt_poly128_shl(&rem, i, &t);
            prod.hi ^= t.hi; prod.lo ^= t.lo;
        }
    }
    for (int j = 0; j < 8; j++) out[j] = (uint8_t)(prod.lo >> (8 * j));
    for (int j = 0; j < 8; j++) out[8 + j] = (uint8_t)(prod.hi >> (8 * j));
}
static void bt_classic_central_addr(const bt_classic_link_t *L, uint8_t out[6]) {
    memcpy(out, L->outgoing ? cyw43.bt_local_addr : L->peer, 6);
}
static void bt_classic_peripheral_addr(const bt_classic_link_t *L, uint8_t out[6]) {
    memcpy(out, L->outgoing ? L->peer : cyw43.bt_local_addr, 6);
}
/* XOR len bytes at buf with the E0 keystream for one packet (fresh
 * init per packet, 4.3/4.6). Encryption and decryption are identical. */
static void bt_classic_e0_packet(const bt_classic_link_t *L, uint32_t clk,
                                 uint8_t *buf, int len) {
    bt_e0_state_t st;
    uint8_t central[6];
    bt_classic_central_addr(L, central);
    bt_e0_init(&st, L->k_session, central, clk & 0x3FFFFFFu);
    bt_e0_apply(&st, buf, len);
}
/* ---- Secure Connections: AES-CCM (Part H 9.1-9.4, 7.7.6-7.7.8) ----
 * BR SC link key is still f2 (Phase 4, 7.4/7.7.3); Phase 5 secure
 * authentication derives dk=h4(linkkey,"btdk",BD_ADDR_C,BD_ADDR_P),
 * SRES_C||SRES_P||ACO=h5(dk,AU_RAND_C,AU_RAND_P), AES key=h3(linkkey,
 * "btak",BD_ADDR_C,BD_ADDR_P,ACO), IV=ACO (9.1). LE f5/f6 do not apply
 * to BR/EDR. CCM: M=4, L=2, B0 flags 0x49, B1 = packet/payload header +
 * zero pad (AAD length omitted, 9.2); CTR blocks flags 0x01 (9.3).
 * Byte arrays in spec written order; outputs are leftmost 16 octets. */
static void bt_sc_h4(const uint8_t W[16], const uint8_t A1[6],
                     const uint8_t A2[6], uint8_t out[16]) {
    uint8_t msg[16], dig[32];
    memcpy(msg, "btdk", 4); memcpy(msg + 4, A1, 6); memcpy(msg + 10, A2, 6);
    hmac_sha256(W, 16, msg, 16, dig);
    memcpy(out, dig, 16);
}
static void bt_sc_h5(const uint8_t W[16], const uint8_t R1[16],
                     const uint8_t R2[16], uint8_t out[16]) {
    uint8_t msg[32], dig[32];
    memcpy(msg, R1, 16); memcpy(msg + 16, R2, 16);
    hmac_sha256(W, 16, msg, 32, dig);
    memcpy(out, dig, 16);  /* SRES_C[0..3] || SRES_P[4..7] || ACO[8..15] */
}
static void bt_sc_h3(const uint8_t W[16], const uint8_t A1[6],
                     const uint8_t A2[6], const uint8_t aco[8],
                     uint8_t out[16]) {
    uint8_t msg[24], dig[32];
    memcpy(msg, "btak", 4); memcpy(msg + 4, A1, 6);
    memcpy(msg + 10, A2, 6); memcpy(msg + 16, aco, 8);
    hmac_sha256(W, 16, msg, 24, dig);
    memcpy(out, dig, 16);
}
/* 9.4 key-size reduction: keep the most significant octets, zero the
 * least significant (written-order) tail. */
static void bt_ccm_key_reduce(const uint8_t key[16], int klen,
                              uint8_t out[16]) {
    int k = klen < 1 ? 1 : (klen > 16 ? 16 : klen);
    for (int i = 0; i < 16; i++) out[i] = (i < k) ? key[i] : 0;
}
/* Table 9.1 ACL payload-counter nonce. iv[] is ACO in written order;
 * nonce carries IV[7:0] first (Nonce5..Nonce12 = IV LSB..MSB). */
static void bt_ccm_nonce_acl(uint8_t nonce[13], const uint8_t iv[8],
                             uint64_t counter, int direction,
                             int zero_cont) {
    nonce[0] = (uint8_t)(counter & 0xFF);
    nonce[1] = (uint8_t)((counter >> 8) & 0xFF);
    nonce[2] = (uint8_t)((counter >> 16) & 0xFF);
    nonce[3] = (uint8_t)((counter >> 24) & 0xFF);
    nonce[4] = (uint8_t)(((counter >> 32) & 0x0Fu) |
                         ((zero_cont & 1) << 4) | ((direction & 1) << 5));
    for (int i = 0; i < 8; i++) nonce[5 + i] = iv[7 - i];
}
/* Table 9.1 eSCO clock-format nonce. clk27_1 is CLK[27:1]. */
static void bt_ccm_nonce_esco(uint8_t nonce[13], const uint8_t iv[8],
                              uint32_t clk27_1, uint32_t day_counter) {
    nonce[0] = (uint8_t)(clk27_1 & 0xFF);
    nonce[1] = (uint8_t)((clk27_1 >> 8) & 0xFF);
    nonce[2] = (uint8_t)((clk27_1 >> 16) & 0xFF);
    nonce[3] = (uint8_t)(((clk27_1 >> 24) & 0x07u) |
                         ((day_counter & 0x1Fu) << 3));
    nonce[4] = (uint8_t)(((day_counter >> 5) & 0x3Fu) | (1u << 6));
    for (int i = 0; i < 8; i++) nonce[5 + i] = iv[7 - i];
}
/* CBC-MAC over B0 || B1(aad[3] + 13 zero pad) || payload blocks (9.2). */
static void bt_ccm_mac(const uint8_t rk[176], const uint8_t nonce[13],
                       const uint8_t aad[3], const uint8_t *payload,
                       int len, uint8_t tag16[16]) {
    uint8_t blk[16], x[16], b1[16];
    blk[0] = 0x49; memcpy(blk + 1, nonce, 13);
    blk[14] = (uint8_t)((len >> 8) & 0xFF); blk[15] = (uint8_t)(len & 0xFF);
    aes128_encrypt_block(rk, blk, x);
    memset(b1, 0, 16); memcpy(b1, aad, 3);
    for (int i = 0; i < 16; i++) b1[i] ^= x[i];
    aes128_encrypt_block(rk, b1, x);
    for (int off = 0; off < len; off += 16) {
        uint8_t b[16];
        int n = (len - off < 16) ? len - off : 16;
        memset(b, 0, 16); memcpy(b, payload + off, (size_t)n);
        for (int i = 0; i < 16; i++) b[i] ^= x[i];
        aes128_encrypt_block(rk, b, x);
    }
    memcpy(tag16, x, 16);
}
/* CTR crypt (9.3): block A_i = 0x01 || nonce || i (MSO,LSO). Payload
 * starts at i=1 (i=0 masks the MIC); for eSCO (no MIC) i=0 is skipped
 * too (Part G 1.2.14 payload uses CTR1..). In-place. */
static void bt_ccm_ctr(const uint8_t rk[176], const uint8_t nonce[13],
                       uint8_t *buf, int len) {
    uint8_t ab[16], s[16];
    ab[0] = 0x01; memcpy(ab + 1, nonce, 13);
    for (int off = 0, ctr = 1; off < len; off += 16, ctr++) {
        int n = (len - off < 16) ? len - off : 16;
        ab[14] = (uint8_t)((ctr >> 8) & 0xFF); ab[15] = (uint8_t)(ctr & 0xFF);
        aes128_encrypt_block(rk, ab, s);
        for (int i = 0; i < n; i++) buf[off + i] ^= s[i];
    }
}
static void bt_ccm_s0(const uint8_t rk[176], const uint8_t nonce[13],
                      uint8_t s0[16]) {
    uint8_t ab[16];
    ab[0] = 0x01; memcpy(ab + 1, nonce, 13); ab[14] = 0; ab[15] = 0;
    aes128_encrypt_block(rk, ab, s0);
}
/* Model baseband AAD (Table 9.4): packet header MSO=0 (ARQN/SEQN/FLOW
 * masked), LSO = TYPE(DM1=3)<<3 | LT_ADDR(1) (FLOW masked), payload
 * header = LLID(2, ACL-U start). The HCI boundary model treats each
 * ACL packet as one DM1-class start packet (see header note). */
static const uint8_t bt_ccm_acl_aad[3] = {0x00, 0x19, 0x02};
/* One ACL CCM packet. Encrypt: in=plaintext -> out=ct||MIC (len+4).
 * Decrypt: in=ct||MIC -> out=plaintext; -1 on MIC failure. out may
 * alias in (encrypt appends MIC past len; caller sizes outcap). */
static int bt_ccm_acl_pkt(const uint8_t key[16], const uint8_t iv[8],
                          uint64_t counter, int direction,
                          const uint8_t *in, int inlen,
                          uint8_t *out, int outcap, int decrypt) {
    uint8_t rk[176], nonce[13], tag[16], s0[16];
    aes128_expand(key, rk);
    bt_ccm_nonce_acl(nonce, iv, counter, direction, 0);
    if (!decrypt) {
        if (inlen < 0 || outcap < inlen + 4) return -1;
        bt_ccm_mac(rk, nonce, bt_ccm_acl_aad, in, inlen, tag);
        if (out != in) memcpy(out, in, (size_t)inlen);
        bt_ccm_ctr(rk, nonce, out, inlen);
        bt_ccm_s0(rk, nonce, s0);
        for (int i = 0; i < 4; i++) out[inlen + i] = (uint8_t)(tag[i] ^ s0[i]);
        return inlen + 4;
    }
    int ptlen = inlen - 4;
    if (ptlen < 0 || outcap < ptlen) return -1;
    if (out != in) memcpy(out, in, (size_t)ptlen);
    bt_ccm_ctr(rk, nonce, out, ptlen);
    bt_ccm_mac(rk, nonce, bt_ccm_acl_aad, out, ptlen, tag);
    bt_ccm_s0(rk, nonce, s0);
    for (int i = 0; i < 4; i++)
        if (in[ptlen + i] != (uint8_t)(tag[i] ^ s0[i])) return -1;
    return ptlen;
}
/* One eSCO CCM packet: clock nonce, no MIC, CTR from block 1. In-place. */
static void bt_ccm_esco_pkt(const uint8_t key[16], const uint8_t iv[8],
                            uint32_t clk27_1, uint32_t day_counter,
                            uint8_t *buf, int len) {
    uint8_t rk[176], nonce[13];
    if (len <= 0) return;
    aes128_expand(key, rk);
    bt_ccm_nonce_esco(nonce, iv, clk27_1, day_counter);
    bt_ccm_ctr(rk, nonce, buf, len);
}
/* Encryption key size negotiation (Part H 4.1): each device has
 * L_max (1..16 octets) and each application L_min. The Central sends
 * L_sug_c (initially its L_max_c); the Peripheral accepts when
 * L_sug >= L_min_p and the length is supported, else proposes the
 * largest supported length below the suggestion; repeat until
 * agreement or abort (L_sug < L_min on either side). Returns the
 * negotiated length, or 0 when negotiation aborts. */
static int bt_classic_negotiated_key_len(bt_classic_link_t *L) {
    int central_is_us = L->outgoing;
    int lmax_c = central_is_us ? bt_classic_local_key_lmax : L->peer_key_lmax;
    int lmin_c = central_is_us ? bt_classic_local_key_lmin : L->peer_key_lmin;
    int lmax_p = central_is_us ? L->peer_key_lmax : bt_classic_local_key_lmax;
    int lmin_p = central_is_us ? L->peer_key_lmin : bt_classic_local_key_lmin;
    if (lmax_c < 1) lmax_c = 1; if (lmax_c > 16) lmax_c = 16;
    if (lmax_p < 1) return 0;
    if (lmax_p > 16) lmax_p = 16;
    int sug = lmax_c;
    for (int iter = 0; iter < 20; iter++) {
        if (sug >= lmin_p && sug <= lmax_p) {
            return (sug >= lmin_c) ? sug : 0;
        }
        int nsug = (lmax_p < sug) ? lmax_p : sug - 1;
        if (nsug < 1 || nsug < lmin_c) return 0;
        sug = nsug;
    }
    return 0;
}
/* Encryption activation (3.2.5): ACO from E1 over the link key with
 * the claimant = peripheral address, Kc = E3(link_key, EN_RAND, ACO),
 * K_session from Kc at the negotiated length (4.1). Fresh AU_RAND /
 * EN_RAND per activation (harness RNG; §4.3 EN_RAND_C issued by the
 * Central before entering encryption mode). Packet counters restart
 * at 0 (a real controller would start from the live CLK26..1).
 * Returns 1 on success, 0 when negotiation aborts (link stays plain;
 * callers report Encryption Change status 0x25). */
/* SC-capable link (Vol 2 Part C 4.2.1): secure authentication/encryption
 * when both devices support SC Controller AND Host. Local controller
 * support is always 1 here; local host from 0x0C7A; peer from registry
 * (refreshed live so test setters after link alloc still apply). */
static int bt_classic_sc_link_capable(bt_classic_link_t *L) {
    bt_classic_peer_t *P = bt_classic_peer_find(L->peer);
    if (P) L->peer_sc = P->sc;
    return bt_classic_sc_host_support && L->peer_sc;
}
static int bt_classic_encryption_setup(bt_classic_link_t *L) {
    uint8_t hash[16], aurand[16], enrand[16], periph[6];
    int klen = bt_classic_negotiated_key_len(L);
    if (klen < 1) {
        L->encrypted = 0;
        L->enc_paused = 0;
        L->enc_key_len = 0;
        L->ccm_active = 0;
        return 0;
    }
    bt_harness_gen_au_rand(aurand);
    bt_harness_gen_en_rand(enrand);
    L->enc_key_len = (uint8_t)klen;
    L->ccm_tx_ctr = 0; L->ccm_rx_ctr = 0;
    L->esco_clk = 0; L->esco_day = 0; L->mic_failures = 0;
    L->e0_tx_clk = 0; L->e0_rx_clk = 0;
    if (bt_classic_sc_link_capable(L) && L->key_from_ssp) {
        /* Phase 5 secure authentication (7.5/7.7.7-8): the harness
         * au/en slots stand in for AU_RAND_C/AU_RAND_P by role
         * (central slot first). ACO -> IV (9.1); AES key via h3, then
         * 9.4 reduction at the negotiated length. */
        uint8_t central[6], dk[16], hh[16], raw[16];
        const uint8_t *rand_c = L->outgoing ? aurand : enrand;
        const uint8_t *rand_p = L->outgoing ? enrand : aurand;
        bt_classic_central_addr(L, central);
        bt_classic_peripheral_addr(L, periph);
        bt_sc_h4(L->link_key, central, periph, dk);
        bt_sc_h5(dk, rand_c, rand_p, hh);       /* SRES_C||SRES_P||ACO */
        memcpy(L->ccm_iv, hh + 8, 8);
        bt_sc_h3(L->link_key, central, periph, L->ccm_iv, raw);
        bt_ccm_key_reduce(raw, klen, L->aes_key);
        memcpy(L->k_enc, L->aes_key, 16);  /* enc-key probe (CCM key) */
        L->ccm_active = 1;
        L->encrypted = 1;
        L->enc_paused = 0;
        return 1;
    }
    L->ccm_active = 0;
    bt_classic_peripheral_addr(L, periph);
    bt_legacy_hash(L->link_key, aurand, periph, 6, hash);
    memcpy(L->aco, hash + 4, 12);
    bt_legacy_e3(L->link_key, enrand, L->aco, L->k_enc);
    bt_e0_session_key(L->k_enc, L->enc_key_len, L->k_session);
    L->encrypted = 1;
    L->enc_paused = 0;
    return 1;
}

/* Authentication success tail: mark, (optionally) notify the new key,
 * Authentication Complete, and Encryption Change if encryption was
 * requested while unauthenticated. */
static void bt_classic_auth_success(bt_classic_link_t *L, int notify) {
    L->authenticated = 1;
    L->auth_stage = BT_CLASSIC_AUTH_NONE;
    if (notify) bt_classic_link_key_notification(L);
    bt_classic_auth_complete(L, 0x00);
    if (L->auth_encrypt_pending) {
        L->auth_encrypt_pending = 0;
        if (bt_classic_encryption_setup(L)) {
            bt_classic_encryption_change(L, 0x00, 1);
        } else {
            bt_classic_encryption_change(L, 0x25, 0); /* enc. mode not acceptable */
        }
    }
}
static void bt_classic_auth_fail(bt_classic_link_t *L, uint8_t status) {
    L->auth_stage = BT_CLASSIC_AUTH_NONE;
    L->auth_encrypt_pending = 0;
    bt_classic_auth_complete(L, status);
}

/* Legacy PIN pairing (3.2.1/3.2.4): Kinit = E22(IN_RAND, PIN') with
 * PIN' augmented by the responder (peripheral) BD_ADDR — the device
 * that receives IN_RAND when both PINs are variable; combination key
 * Kab = E21(LK_RAND_A, BD_ADDR_A) xor E21(LK_RAND_B, BD_ADDR_B). The
 * LK_RANDs/In_RAND exchanged over LMP in cleartext-XORed form are the
 * fixed harness constants above, so both fake endpoints (and the
 * Python cross-check) derive identical keys. */
static void bt_classic_derive_pin_key(bt_classic_link_t *L,
                                      const uint8_t *pin, int pin_len) {
    uint8_t pinp[16], inrand[16], lk_a[16], lk_b[16], ka[16], kb[16], kinit[16];
    uint8_t resp_addr[6];
    if (pin_len < 0) pin_len = 0;
    if (pin_len > 16) pin_len = 16;
    bt_classic_peripheral_addr(L, resp_addr);
    uint8_t lp = bt_legacy_pin_augment(pin, pin_len, resp_addr, pinp);
    bt_harness_gen_in_rand(inrand);
    bt_legacy_e22(inrand, pinp, lp, kinit);
    bt_harness_gen_lk_rand_a(lk_a);
    bt_harness_gen_lk_rand_b(lk_b);
    bt_legacy_e21(lk_a, cyw43.bt_local_addr, ka);
    bt_legacy_e21(lk_b, L->peer, kb);
    (void)kinit;  /* LK_RAND exchange is controller-internal here; the
                     combination-key inputs above are the spec inputs. */
    for (int i = 0; i < 16; i++) L->link_key[i] = (uint8_t)(ka[i] ^ kb[i]);
    L->have_link_key = 1;
    L->key_from_ssp = 0;
    L->link_key_type = 0x00;  /* legacy PIN */
}

/* ---- BR Secure Simple Pairing (Part H 7) ----
 * 7.7 functions use HMAC-SHA-256 / SHA-256 over MSB-first octet
 * strings. (The task's "f4/f5/f6" names are the LE Secure Connections
 * analogues in Vol 3 Part H 2.2.6-2.2.8 — AES-CMAC based; BR/EDR SSP
 * itself specifies f1/g/f2/f3 here, which is what is implemented.) */
static void bt_ssp_f1(const uint8_t U[32], const uint8_t V[32],
                      const uint8_t X[16], uint8_t Z, uint8_t out[16]) {
    uint8_t msg[65], dig[32];
    memcpy(msg, U, 32); memcpy(msg + 32, V, 32); msg[64] = Z;
    hmac_sha256(X, 16, msg, 65, dig);
    memcpy(out, dig, 16);
}
static uint32_t bt_ssp_g(const uint8_t U[32], const uint8_t V[32],
                         const uint8_t X[16], const uint8_t Y[16]) {
    uint8_t msg[96], dig[32];
    memcpy(msg, U, 32); memcpy(msg + 32, V, 32);
    memcpy(msg + 64, X, 16); memcpy(msg + 80, Y, 16);
    sha256_oneshot(msg, 96, dig);
    uint32_t v = ((uint32_t)dig[28] << 24) | ((uint32_t)dig[29] << 16) |
                 ((uint32_t)dig[30] << 8) | dig[31];
    return v % 1000000u;
}
static void bt_ssp_f2(const uint8_t dhkey[32], const uint8_t N1[16],
                      const uint8_t N2[16], const uint8_t A1[6],
                      const uint8_t A2[6], uint8_t out[16]) {
    uint8_t msg[48], dig[32];
    memcpy(msg, N1, 16); memcpy(msg + 16, N2, 16);
    memcpy(msg + 32, "btlk", 4);
    memcpy(msg + 36, A1, 6); memcpy(msg + 42, A2, 6);
    hmac_sha256(dhkey, 32, msg, 48, dig);
    memcpy(out, dig, 16);
}
static void bt_ssp_f3(const uint8_t dhkey[32], const uint8_t N1[16],
                      const uint8_t N2[16], const uint8_t R[16],
                      const uint8_t iocap[3], const uint8_t A1[6],
                      const uint8_t A2[6], uint8_t out[16]) {
    uint8_t msg[63], dig[32];
    memcpy(msg, N1, 16); memcpy(msg + 16, N2, 16); memcpy(msg + 32, R, 16);
    memcpy(msg + 48, iocap, 3);
    memcpy(msg + 51, A1, 6); memcpy(msg + 57, A2, 6);
    hmac_sha256(dhkey, 32, msg, 63, dig);
    memcpy(out, dig, 16);
}
/* Single MSB-first copy of a LE-stored X coordinate. */
static void bt_ssp_xbe(const uint8_t pub_le[64], uint8_t out32[32]) {
    for (int i = 0; i < 32; i++) out32[i] = pub_le[31 - i];
}
/* Phase 1 setup (7.1/7.2.1): harness ECDH pair for us and for the
 * fake peer (private keys < 2^255 per 7.6, generated per setup by
 * the harness RNG; deterministic patterns 0x30+7i / 0x11+3i in LE
 * under deterministic mode), DHKey, and role nonces Na (initiator) /
 * Nb (responder), freshly generated per instantiation (7.2.1 step 2).
 * PE/OOB flows overwrite nonce_a/b with the final round nonces /
 * OOB randomizers before derive (7.2.2/7.2.3: Na=Na20, Nb=Nb20). */
static void bt_classic_ssp_setup(bt_classic_link_t *L) {
    if (L->ssp_setup_done) return;
    uint8_t peer_priv[32], dh_le[32];
    bt_harness_gen_ec_priv(L->ec_priv);
    bt_harness_gen_peer_priv(peer_priv);
    p256_make_keypair(L->ec_priv, L->ec_pub);
    p256_make_keypair(peer_priv, L->ec_peer_pub);
    memset(L->dhkey_be, 0, 32);
    if (p256_dhkey(L->ec_priv, L->ec_peer_pub, dh_le)) {
        for (int i = 0; i < 32; i++) L->dhkey_be[i] = dh_le[31 - i];
    }
    bt_harness_gen_nonce_a(L->nonce_a);
    bt_harness_gen_nonce_b(L->nonce_b);
    L->ssp_setup_done = 1;
}
/* Link key (Phase 4, 7.4): f2(DHKey, Nc, Np, "btlk", BD_ADDR_C,
 * BD_ADDR_P) with Nc = central nonce, Np = peripheral nonce. Central
 * is the initiator in this model, so Nc=Na and Np=Nb by role (PE:
 * Na=Na20/Nb=Nb20 final round nonces; OOB: Na/Nb are the exchanged
 * randomizers ra/rb — flows overwrite nonce_a/b before derive).
 * Phase 3 check values Ea/Eb (7.7.4) are computed both ways and kept
 * for probes: R=0 for NC/JW/PE, R=initiator's (Ea) / responder's (Eb)
 * OOB randomizer for the OOB protocol (7.2.2). With a fake peer
 * sharing the inputs they agree by construction; the exact input
 * ordering is exercised here. Link key type (Vol 4 Part E 7.7.24):
 * JW -> unauthenticated, NC/PE/OOB -> authenticated; P-192 values
 * 0x04/0x05 on non-SC links, P-256 values 0x07/0x08 on SC-capable
 * links (7.7.24: 0x07/0x08 only when the Host indicated SC support;
 * Part H 7.1: both sides SC -> P-256). Model note: the ECDH code path
 * is P-256 internally on all SSP links; the reported curve follows
 * the SC-capability selection above (pre-existing vector-compat
 * simplification retained for non-SC links). */
static void bt_classic_derive_ssp_key(bt_classic_link_t *L) {
    bt_classic_ssp_setup(L);
    uint8_t central[6], periph[6];
    bt_classic_central_addr(L, central);
    bt_classic_peripheral_addr(L, periph);
    {
        uint8_t zero16[16] = {0};
        uint8_t *ra_r = zero16, *rb_r = zero16;
        uint8_t iocap_a[3], iocap_b[3];
        bt_classic_peer_t *P = bt_classic_peer_find(L->peer);
        uint8_t peer_cap = P ? P->io_cap : 0x03;
        uint8_t peer_auth = P ? P->auth_req : 0;
        uint8_t peer_oob = P ? P->oob : 0;
        if (L->ssp_model == BT_CLASSIC_SSP_MODEL_OOB) {
            /* nonce_a holds the initiator randomizer, nonce_b the
             * responder randomizer (set by the OOB flow). */
            ra_r = L->nonce_a; rb_r = L->nonce_b;
        }
        if (L->outgoing) {
            iocap_a[0]=L->guest_auth_req; iocap_a[1]=L->guest_oob; iocap_a[2]=L->guest_io_cap;
            iocap_b[0]=peer_auth; iocap_b[1]=peer_oob; iocap_b[2]=peer_cap;
            bt_ssp_f3(L->dhkey_be, L->nonce_a, L->nonce_b, ra_r, iocap_a,
                      cyw43.bt_local_addr, L->peer, L->ssp_ea);
            bt_ssp_f3(L->dhkey_be, L->nonce_b, L->nonce_a, rb_r, iocap_b,
                      L->peer, cyw43.bt_local_addr, L->ssp_eb);
        } else {
            iocap_a[0]=peer_auth; iocap_a[1]=peer_oob; iocap_a[2]=peer_cap;
            iocap_b[0]=L->guest_auth_req; iocap_b[1]=L->guest_oob; iocap_b[2]=L->guest_io_cap;
            bt_ssp_f3(L->dhkey_be, L->nonce_a, L->nonce_b, ra_r, iocap_a,
                      L->peer, cyw43.bt_local_addr, L->ssp_ea);
            bt_ssp_f3(L->dhkey_be, L->nonce_b, L->nonce_a, rb_r, iocap_b,
                      cyw43.bt_local_addr, L->peer, L->ssp_eb);
        }
    }
    bt_ssp_f2(L->dhkey_be, L->nonce_a, L->nonce_b, central, periph, L->link_key);
    L->have_link_key = 1;
    L->key_from_ssp = 1;
    if (bt_classic_sc_link_capable(L)) {
        L->link_key_type = (L->ssp_model == BT_CLASSIC_SSP_MODEL_JUST_WORKS)
                           ? 0x07 : 0x08;
    } else {
        L->link_key_type = L->ssp_link_key_type ? L->ssp_link_key_type : 0x04;
    }
}
/* Numeric comparison value g(PKax, PKbx, Na, Nb) mod 10^6 (7.7.2). */
static uint32_t bt_classic_nc_value(bt_classic_link_t *L) {
    bt_classic_ssp_setup(L);
    uint8_t ua[32], ub[32];
    if (L->outgoing) {
        bt_ssp_xbe(L->ec_pub, ua);
        bt_ssp_xbe(L->ec_peer_pub, ub);
    } else {
        bt_ssp_xbe(L->ec_peer_pub, ua);
        bt_ssp_xbe(L->ec_pub, ub);
    }
    return bt_ssp_g(ua, ub, L->nonce_a, L->nonce_b);
}

/* ---- SSP association model selection (Part H 7.2 / Vol 1 Part A
 * 5.2.4 table; IO caps 0=DisplayOnly 1=DisplayYesNo 2=KeyboardOnly
 * 3=NoInputNoOutput 4=KeyboardDisplay). OOB (either side has OOB
 * authentication data, 7.2.2) wins; then Just Works when either side
 * is NoInputNoOutput (or neither side can display-and-confirm /
 * enter); Numeric Comparison when both sides can display and
 * confirm (cap in {1,4} on both sides); otherwise Passkey Entry,
 * with direction: we DISPLAY (User_Passkey_Notification) when the
 * peer is KeyboardOnly and we can display, else we ENTER
 * (User_Passkey_Request) — including the KeyboardDisplay x
 * DisplayOnly and KeyboardOnly x KeyboardOnly cases. */
static void bt_classic_ssp_pick_model(bt_classic_link_t *L) {
    uint8_t loc = L->guest_io_cap, rem = L->peer_io_cap;
    L->pe_display = 0;
    L->ssp_link_key_type = 0x04;
    if (L->guest_oob || L->peer_oob) {
        L->ssp_model = BT_CLASSIC_SSP_MODEL_OOB;
        L->ssp_link_key_type = 0x05;  /* authenticated P-256 */
        return;
    }
    if (loc == 0x03 || rem == 0x03) {
        L->ssp_model = BT_CLASSIC_SSP_MODEL_JUST_WORKS;
        return;
    }
    int loc_cf = (loc == 0x01 || loc == 0x04);   /* display+confirm */
    int rem_cf = (rem == 0x01 || rem == 0x04);
    if (loc_cf && rem_cf) {
        L->ssp_model = BT_CLASSIC_SSP_MODEL_NUMERIC_COMPARISON;
        /* NC is an authenticated model (Vol 4 Part E 7.7.24: authenticated
         * key type when SSP was used and Just Works was not); the old
         * NC=0x04 unauthenticated simplification is corrected here. */
        L->ssp_link_key_type = 0x05;
        return;
    }
    int loc_disp = (loc == 0x00 || loc == 0x01 || loc == 0x04);
    int rem_disp = (rem == 0x00 || rem == 0x01 || rem == 0x04);
    int loc_kb = (loc == 0x02 || loc == 0x04);
    int rem_kb = (rem == 0x02 || rem == 0x04);
    if ((loc_disp && rem_kb) || (rem_disp && loc_kb) ||
        (loc_kb && rem_kb)) {  /* KBxKB: both enter (Vol 1 Part A 5.2.4) */
        L->ssp_model = BT_CLASSIC_SSP_MODEL_PASSKEY_ENTRY;
        L->ssp_link_key_type = 0x05;  /* authenticated P-256 */
        /* We display when the peer must enter (peer KeyboardOnly,
         * or peer has no display while we can display+enter is
         * covered by the enter branch below when both are KB). */
        if (loc_disp && rem == 0x02) L->pe_display = 1;
        else if (loc == 0x02 && rem_disp) L->pe_display = 0;
        else if (loc == 0x04 && rem == 0x00) L->pe_display = 0; /* peer displays */
        else if (loc == 0x01 && rem == 0x02) L->pe_display = 1;
        else L->pe_display = 0;  /* KB x KB: both enter (Request) */
        return;
    }
    L->ssp_model = BT_CLASSIC_SSP_MODEL_JUST_WORKS;
}
/* Passkey Entry protocol (7.2.3, steps 3-8 repeated 20 times for the
 * 20 bits of the 6-digit passkey, MSB first): each side commits per
 * bit, Ca_i = f1(PKAx, PKBx, Na_i, 0x80|bit_a) (7.7.1: MSB of Z set,
 * LSB = passkey bit), then reveals and checks; first mismatching bit
 * aborts (gradual disclosure: at most one un-guessed bit leaks).
 * Controller-internal LMP abstraction: the fake peer's entered
 * passkey is the registry value (default: peer enters what we
 * entered/displayed). On success nonce_a/b := Na20/Nb20 (last round,
 * bit 0) for Phase 3/4. Returns 1 on success. */
static int bt_classic_ssp_run_passkey_entry(bt_classic_link_t *L) {
    bt_classic_ssp_setup(L);
    uint8_t ua[32], ub[32], na[16], nb[16], ca[16], cb[16];
    bt_classic_peer_t *P = bt_classic_peer_find(L->peer);
    L->pe_peer_passkey = (P && P->passkey_set) ? P->passkey
                        : (L->pe_display ? L->pe_local_passkey
                                        : L->pe_local_passkey);
    L->pe_rounds_done = 0;
    L->pe_failed_round = -1;
    memset(L->pe_last_ca, 0, 16);
    memset(L->pe_last_cb, 0, 16);
    if (L->outgoing) {
        bt_ssp_xbe(L->ec_pub, ua);
        bt_ssp_xbe(L->ec_peer_pub, ub);
    } else {
        bt_ssp_xbe(L->ec_peer_pub, ua);
        bt_ssp_xbe(L->ec_pub, ub);
    }
    for (int r = 0; r < 20; r++) {
        int bitpos = 19 - r;
        uint32_t bit_local = (L->pe_local_passkey >> bitpos) & 1u;
        uint32_t bit_peer = (L->pe_peer_passkey >> bitpos) & 1u;
        int bit_initiator = L->outgoing ? (int)bit_local : (int)bit_peer;
        int bit_responder = L->outgoing ? (int)bit_peer : (int)bit_local;
        bt_harness_gen_pe_nonce(1, r, na);
        bt_harness_gen_pe_nonce(0, r, nb);
        bt_ssp_f1(ua, ub, na, (uint8_t)(0x80u | (uint8_t)bit_initiator), ca);
        bt_ssp_f1(ua, ub, nb, (uint8_t)(0x80u | (uint8_t)bit_responder), cb);
        memcpy(L->pe_last_ca, ca, 16);
        memcpy(L->pe_last_cb, cb, 16);
        memcpy(L->nonce_a, na, 16);  /* track latest round nonces */
        memcpy(L->nonce_b, nb, 16);
        if (bit_local != bit_peer) {
            L->pe_failed_round = r;
            return 0;
        }
        L->pe_rounds_done = r + 1;
    }
    return 1;
}
/* Generate the display-side passkey (7.2.3 step 2): injected test
 * value wins, then the deterministic harness value 123456, else a
 * fresh random 6-digit value. */
static uint32_t bt_classic_ssp_gen_display_passkey(void) {
    if (bt_classic_local_passkey_valid) return bt_classic_local_passkey_value;
    if (bt_harness.deterministic) return 123456u;
    uint8_t b[4];
    bt_harness_fill_rand(b, 4);
    uint32_t v = (uint32_t)b[0] | ((uint32_t)b[1] << 8) |
                 ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
    return v % 1000000u;
}
/* Local OOB randomizer (7.2.2 step 2: own r starts random; if the
 * peer's LMP IO capability says no OOB data was received by it, own
 * r is set to 0 — modeled here as: no peer OOB flag and no host OOB
 * data in flight at generation time keeps the generated value, the
 * peer-side rule is exercised by the fake peer sharing r_a). */
static void bt_classic_ssp_ensure_local_oob(bt_classic_link_t *L) {
    if (L->oob_local_valid) return;
    bt_harness_gen_oob_r(L->oob_r_local);
    L->oob_local_valid = 1;
    bt_harness.valid_mask |= BT_CLASSIC_HARNESS_OOB_R;
}

/* Start (or restart) controller-side authentication for a link:
 * known key -> Link Key Request event; SSP -> IO Capability Request;
 * otherwise legacy PIN Code Request. */
static void bt_classic_start_auth(bt_classic_link_t *L) {
    uint8_t ev[8];
    if (L->have_link_key) {
        bt_classic_auth_success(L, 0);
        return;
    }
    bt_classic_peer_t *P = bt_classic_peer_find(L->peer);
    if (P && P->link_key_set) {
        memcpy(L->link_key, P->link_key, 16);
        L->have_link_key = 1;
        L->auth_stage = BT_CLASSIC_AUTH_LINKKEY_WAIT;
        ev[0] = 0x17; ev[1] = 6;
        memcpy(ev + 2, L->peer, 6);
        bt_classic_send_event(ev, 8);
        return;
    }
    if (L->ssp_enabled) {
        L->auth_stage = BT_CLASSIC_AUTH_IOCAP_WAIT;
        ev[0] = 0x31; ev[1] = 6;  /* IO_Capability_Request (Vol 4, Part E) */
        memcpy(ev + 2, L->peer, 6);
        bt_classic_send_event(ev, 8);
        return;
    }
    L->auth_stage = BT_CLASSIC_AUTH_PIN_WAIT;
    ev[0] = 0x16; ev[1] = 6;
    memcpy(ev + 2, L->peer, 6);
    bt_classic_send_event(ev, 8);
}

/* Teardown one classic link (channels + auth + RFCOMM flags) and raise
 * Disconnection Complete. Caller handles Command Complete (guest
 * Disconnect) and room relay ordering. */
static void bt_classic_teardown(bt_classic_link_t *L, uint8_t reason) {
    uint16_t h = L->handle;
    /* Owned SCO/eSCO links die with the ACL: Disconnection Complete
     * for each SCO first (spec LMP detach ordering), then the ACL. */
    for (int i = 0; i < BT_CLASSIC_MAX_SCO; i++)
        if (bt_classic_scos[i].in_use &&
            bt_classic_scos[i].acl_handle == h)
            bt_classic_teardown_sco(&bt_classic_scos[i], reason);
    memset(L, 0, sizeof(*L));
    bt_classic_queue_disc_complete(h, reason);
}
/* Guest Disconnect command target: 1 when handle was a classic link. */
static int bt_classic_disconnect_handle(uint16_t handle, uint8_t reason) {
    bt_classic_link_t *L = bt_classic_link_by_handle(handle);
    if (!L) return 0;
    bt_classic_room_tx(L, 0xC2, NULL, 0);
    bt_classic_teardown(L, reason ? reason : 0x16);
    return 1;
}

/* ---- SDP records (SPP / HID / A2DP sink / A2DP source) ---- */
#define BT_CLASSIC_SDP_MAX_RECORDS 4
#define BT_CLASSIC_SDP_MAX_ATTRS   16
typedef struct {
    uint32_t handle;
    uint16_t svc_uuid;
    uint8_t buf[340];
    uint16_t len;
    uint16_t attr_id[BT_CLASSIC_SDP_MAX_ATTRS];
    uint16_t attr_off[BT_CLASSIC_SDP_MAX_ATTRS];
    uint16_t attr_len[BT_CLASSIC_SDP_MAX_ATTRS];
    int nattr;
} bt_classic_sdp_record_t;
static bt_classic_sdp_record_t bt_classic_sdp_records[BT_CLASSIC_SDP_MAX_RECORDS];
static int bt_classic_sdp_nrecords;

static uint16_t sdp_e_u8(uint8_t *b, uint16_t o, uint8_t v) {
    b[o++] = 0x08; b[o++] = v; return o;
}
static uint16_t sdp_e_u16(uint8_t *b, uint16_t o, uint16_t v) {
    b[o++] = 0x09; b[o++] = v & 0xFF; b[o++] = (v >> 8) & 0xFF; return o;
}
static uint16_t sdp_e_u32(uint8_t *b, uint16_t o, uint32_t v) {
    b[o++] = 0x0A;
    b[o++] = v & 0xFF; b[o++] = (v >> 8) & 0xFF;
    b[o++] = (v >> 16) & 0xFF; b[o++] = (v >> 24) & 0xFF;
    return o;
}
static uint16_t sdp_e_uuid16(uint8_t *b, uint16_t o, uint16_t v) {
    b[o++] = 0x19; b[o++] = v & 0xFF; b[o++] = (v >> 8) & 0xFF; return o;
}
static uint16_t sdp_e_bool(uint8_t *b, uint16_t o, int v) {
    b[o++] = 0x28; b[o++] = v ? 1 : 0; return o;
}
static uint16_t sdp_e_text(uint8_t *b, uint16_t o, const char *s) {
    int n = (int)strlen(s);
    if (n > 200) n = 200;
    b[o++] = 0x25; b[o++] = (uint8_t)n;
    memcpy(b + o, s, (size_t)n);
    return (uint16_t)(o + n);
}
static uint16_t sdp_seq_begin(uint8_t *b, uint16_t o, uint16_t *lenpos) {
    b[o++] = 0x35; *lenpos = o; b[o++] = 0; return o;
}
static void sdp_seq_end(uint8_t *b, uint16_t lenpos, uint16_t end) {
    b[lenpos] = (uint8_t)(end - (lenpos + 1));
}
static void sdp_attr_begin(bt_classic_sdp_record_t *r, uint16_t id) {
    r->attr_off[r->nattr] = r->len;
    r->attr_id[r->nattr] = id;
    r->len = sdp_e_u16(r->buf, r->len, id);
}
static void sdp_attr_end(bt_classic_sdp_record_t *r) {
    r->attr_len[r->nattr] = (uint16_t)(r->len - r->attr_off[r->nattr]);
    r->nattr++;
}
static uint16_t sdp_attr_u16(bt_classic_sdp_record_t *r, uint16_t id, uint16_t v) {
    sdp_attr_begin(r, id);
    r->len = sdp_e_u16(r->buf, r->len, v);
    sdp_attr_end(r);
    return r->len;
}
static uint16_t sdp_attr_u32(bt_classic_sdp_record_t *r, uint16_t id, uint32_t v) {
    sdp_attr_begin(r, id);
    r->len = sdp_e_u32(r->buf, r->len, v);
    sdp_attr_end(r);
    return r->len;
}
static uint16_t sdp_attr_u8(bt_classic_sdp_record_t *r, uint16_t id, uint8_t v) {
    sdp_attr_begin(r, id);
    r->len = sdp_e_u8(r->buf, r->len, v);
    sdp_attr_end(r);
    return r->len;
}
static uint16_t sdp_attr_bool(bt_classic_sdp_record_t *r, uint16_t id, int v) {
    sdp_attr_begin(r, id);
    r->len = sdp_e_bool(r->buf, r->len, v);
    sdp_attr_end(r);
    return r->len;
}
static uint16_t sdp_attr_text(bt_classic_sdp_record_t *r, uint16_t id,
                              const char *s) {
    sdp_attr_begin(r, id);
    r->len = sdp_e_text(r->buf, r->len, s);
    sdp_attr_end(r);
    return r->len;
}
/* ServiceClassIDList / BrowseGroupList: seq of one UUID16. */
static void sdp_attr_uuid_list(bt_classic_sdp_record_t *r, uint16_t id,
                               uint16_t uuid) {
    uint16_t lp;
    sdp_attr_begin(r, id);
    r->len = sdp_seq_begin(r->buf, r->len, &lp);
    r->len = sdp_e_uuid16(r->buf, r->len, uuid);
    sdp_seq_end(r->buf, lp, r->len);
    sdp_attr_end(r);
}
/* ProtocolDescriptorList: seq of seqs {uuid16[, params...]} built by
 * the caller between sdp_proto_begin/end pairs. */
static void sdp_attr_proto_begin(bt_classic_sdp_record_t *r, uint16_t *lp) {
    sdp_attr_begin(r, 0x0004);
    r->len = sdp_seq_begin(r->buf, r->len, lp);
}
static void sdp_proto_elem(bt_classic_sdp_record_t *r, uint16_t uuid,
                           int param_kind, uint32_t param) {
    uint16_t lp;
    r->len = sdp_seq_begin(r->buf, r->len, &lp);
    r->len = sdp_e_uuid16(r->buf, r->len, uuid);
    if (param_kind == 1) r->len = sdp_e_u16(r->buf, r->len, (uint16_t)param);
    else if (param_kind == 2) r->len = sdp_e_u8(r->buf, r->len, (uint8_t)param);
    sdp_seq_end(r->buf, lp, r->len);
}
static void sdp_attr_proto_end(bt_classic_sdp_record_t *r, uint16_t lp) {
    sdp_seq_end(r->buf, lp, r->len);
    sdp_attr_end(r);
}
/* ProfileDescriptorList: seq{ seq{profile-uuid, version u16} }. */
static void sdp_attr_profile(bt_classic_sdp_record_t *r, uint16_t uuid,
                             uint16_t ver) {
    uint16_t lp;
    sdp_attr_begin(r, 0x0009);
    r->len = sdp_seq_begin(r->buf, r->len, &lp);
    uint16_t lp2;
    r->len = sdp_seq_begin(r->buf, r->len, &lp2);
    r->len = sdp_e_uuid16(r->buf, r->len, uuid);
    r->len = sdp_e_u16(r->buf, r->len, ver);
    sdp_seq_end(r->buf, lp2, r->len);
    sdp_seq_end(r->buf, lp, r->len);
    sdp_attr_end(r);
}

static void bt_classic_sdp_build(void) {
    bt_classic_sdp_record_t *r;
    uint16_t lp;
    memset(bt_classic_sdp_records, 0, sizeof(bt_classic_sdp_records));
    bt_classic_sdp_nrecords = 0;
    /* --- SPP (Serial Port Profile) --- */
    r = &bt_classic_sdp_records[bt_classic_sdp_nrecords++];
    r->handle = 0x00010001; r->svc_uuid = 0x1101;
    sdp_attr_u32(r, 0x0000, r->handle);
    sdp_attr_uuid_list(r, 0x0001, 0x1101);
    sdp_attr_proto_begin(r, &lp);
    sdp_proto_elem(r, 0x0100, 1, 0x0003);  /* L2CAP, PSM 3 */
    sdp_proto_elem(r, 0x0003, 2, 1);       /* RFCOMM, server channel 1 */
    sdp_attr_proto_end(r, lp);
    sdp_attr_uuid_list(r, 0x0005, 0x1002);
    sdp_attr_u16(r, 0x0006, 0x0100);
    sdp_attr_profile(r, 0x1101, 0x0102);
    sdp_attr_text(r, 0x0100, "Serial Port");
    sdp_attr_text(r, 0x0101, "Pico-emu virtual serial port");
    sdp_attr_text(r, 0x0102, "Pico-emu");
    /* --- HID --- */
    r = &bt_classic_sdp_records[bt_classic_sdp_nrecords++];
    r->handle = 0x00010002; r->svc_uuid = 0x1124;
    sdp_attr_u32(r, 0x0000, r->handle);
    sdp_attr_uuid_list(r, 0x0001, 0x1124);
    sdp_attr_proto_begin(r, &lp);
    sdp_proto_elem(r, 0x0100, 1, 0x0011);  /* L2CAP, PSM HID control */
    sdp_proto_elem(r, 0x0011, 0, 0);       /* HIDP */
    sdp_attr_proto_end(r, lp);
    sdp_attr_uuid_list(r, 0x0005, 0x1002);
    sdp_attr_u16(r, 0x0006, 0x0100);
    sdp_attr_profile(r, 0x1124, 0x0101);
    sdp_attr_bool(r, 0x0200, 1);           /* HIDParsable */
    sdp_attr_u8(r, 0x0201, 0x00);          /* HIDSubclass: none */
    sdp_attr_u8(r, 0x0202, 0x00);          /* HIDCountryCode: not localized */
    sdp_attr_bool(r, 0x0203, 0);           /* HIDVirtualCable */
    sdp_attr_bool(r, 0x0204, 0);           /* BootDevice */
    sdp_attr_begin(r, 0x0206);             /* HIDDescriptorList */
    r->len = sdp_seq_begin(r->buf, r->len, &lp);
    {
        uint16_t lp2;
        r->len = sdp_seq_begin(r->buf, r->len, &lp2);
        r->len = sdp_e_u8(r->buf, r->len, 0x22);  /* report descriptor */
        r->len = sdp_e_text(r->buf, r->len, "");
        sdp_seq_end(r->buf, lp2, r->len);
    }
    sdp_seq_end(r->buf, lp, r->len);
    sdp_attr_end(r);
    sdp_attr_begin(r, 0x0207);             /* HIDLangIDBaseList */
    r->len = sdp_seq_begin(r->buf, r->len, &lp);
    {
        uint16_t lp2;
        r->len = sdp_seq_begin(r->buf, r->len, &lp2);
        r->len = sdp_e_u16(r->buf, r->len, 0x0409);  /* en-US */
        r->len = sdp_e_u16(r->buf, r->len, 0x0100);  /* UTF-8 */
        r->len = sdp_e_u16(r->buf, r->len, 0x006A);
        sdp_seq_end(r->buf, lp2, r->len);
    }
    sdp_seq_end(r->buf, lp, r->len);
    sdp_attr_end(r);
    sdp_attr_text(r, 0x0100, "Pico-emu HID");
    /* --- A2DP sink --- */
    r = &bt_classic_sdp_records[bt_classic_sdp_nrecords++];
    r->handle = 0x00010003; r->svc_uuid = 0x110B;
    sdp_attr_u32(r, 0x0000, r->handle);
    sdp_attr_uuid_list(r, 0x0001, 0x110B);
    sdp_attr_proto_begin(r, &lp);
    sdp_proto_elem(r, 0x0100, 1, 0x0019);  /* L2CAP, PSM AVDTP signaling */
    sdp_proto_elem(r, 0x0019, 0, 0);       /* A2DP */
    sdp_attr_proto_end(r, lp);
    sdp_attr_uuid_list(r, 0x0005, 0x1002);
    sdp_attr_u16(r, 0x0006, 0x0100);
    sdp_attr_profile(r, 0x1108, 0x0102);
    sdp_attr_u16(r, 0x0311, 0x0001);       /* SupportedFeatures: sink */
    sdp_attr_text(r, 0x0100, "A2DP Sink");
    /* --- A2DP source --- */
    r = &bt_classic_sdp_records[bt_classic_sdp_nrecords++];
    r->handle = 0x00010004; r->svc_uuid = 0x110A;
    sdp_attr_u32(r, 0x0000, r->handle);
    sdp_attr_uuid_list(r, 0x0001, 0x110A);
    sdp_attr_proto_begin(r, &lp);
    sdp_proto_elem(r, 0x0100, 1, 0x0019);
    sdp_proto_elem(r, 0x0019, 0, 0);
    sdp_attr_proto_end(r, lp);
    sdp_attr_uuid_list(r, 0x0005, 0x1002);
    sdp_attr_u16(r, 0x0006, 0x0100);
    sdp_attr_profile(r, 0x1108, 0x0102);
    sdp_attr_u16(r, 0x0311, 0x0002);       /* SupportedFeatures: source */
    sdp_attr_text(r, 0x0100, "A2DP Source");
}

static bt_classic_sdp_record_t *bt_classic_sdp_by_handle(uint32_t h) {
    for (int i = 0; i < bt_classic_sdp_nrecords; i++)
        if (bt_classic_sdp_records[i].handle == h)
            return &bt_classic_sdp_records[i];
    return NULL;
}

/* ---- SDP protocol (PSM 1) ---- */
/* Read one data-element header; returns 1 on a well-formed element. */
static int sdp_de_header(const uint8_t *p, int len, int *type, int *vlen,
                         int *hdrlen) {
    if (len < 1) return 0;
    int sz = p[0] & 7;
    *type = (p[0] >> 3) & 31;
    switch (sz) {
    case 0: *vlen = 1; *hdrlen = 1; break;
    case 1: *vlen = 2; *hdrlen = 1; break;
    case 2: *vlen = 4; *hdrlen = 1; break;
    case 3: *vlen = 8; *hdrlen = 1; break;
    case 4: *vlen = 16; *hdrlen = 1; break;
    case 5: if (len < 2) return 0; *vlen = p[1]; *hdrlen = 2; break;
    case 6:
        if (len < 3) return 0;
        *vlen = p[1] | ((int)p[2] << 8); *hdrlen = 3; break;
    default:
        if (len < 5) return 0;
        *vlen = p[1] | ((int)p[2] << 8) | ((int)p[3] << 16) |
                ((int)p[4] << 24);
        *hdrlen = 5; break;
    }
    if (*hdrlen + *vlen > len) return 0;
    return 1;
}
/* First UUID16 inside a ServiceSearchPattern data element (the pattern
 * is a sequence containing UUID elements; a bare UUID is also OK). */
static int sdp_pattern_uuid16(const uint8_t *p, int len) {
    int type, vlen, hdr;
    if (!sdp_de_header(p, len, &type, &vlen, &hdr)) return -1;
    if (type == 3) {
        if (vlen == 2) return p[hdr] | ((int)p[hdr + 1] << 8);
        return -1;  /* 32/128-bit search UUIDs: no record matches */
    }
    if (type != 6) return -1;
    int off = hdr, end = hdr + vlen;
    while (off < end) {
        int t2, v2, h2;
        if (!sdp_de_header(p + off, end - off, &t2, &v2, &h2)) return -1;
        if (t2 == 3) {
            if (v2 == 2) return p[off + h2] | ((int)p[off + h2 + 1] << 8);
            return -1;
        }
        off += h2 + v2;
    }
    return -1;
}
/* AttributeIDList data element -> ids[] (0x0000 = all). Returns count. */
static int sdp_parse_attr_ids(const uint8_t *p, int len, uint16_t *ids,
                              int max_ids) {
    int type, vlen, hdr, n = 0;
    if (!sdp_de_header(p, len, &type, &vlen, &hdr) || type != 6) return 0;
    int off = hdr, end = hdr + vlen;
    while (off < end) {
        int t2, v2, h2;
        if (!sdp_de_header(p + off, end - off, &t2, &v2, &h2)) break;
        if (t2 == 1 && v2 == 2 && n < max_ids)
            ids[n++] = (uint16_t)(p[off + h2] | ((int)p[off + h2 + 1] << 8));
        off += h2 + v2;
    }
    return n;
}
/* Build the attribute-list sequence bytes for a record into out[].
 * ids==NULL or any id==0 selects all attributes. Returns length. */
static int bt_classic_sdp_build_attrlist(bt_classic_sdp_record_t *r,
                                         const uint16_t *ids, int nids,
                                         uint8_t *out, int out_max) {
    int all = (nids == 0);
    for (int i = 0; i < nids; i++) if (ids[i] == 0x0000) all = 1;
    int total = 0;
    for (int i = 0; i < r->nattr; i++) {
        if (all) { total += r->attr_len[i]; continue; }
        for (int j = 0; j < nids; j++)
            if (ids[j] == r->attr_id[i]) { total += r->attr_len[i]; break; }
    }
    int hdr = (total < 256) ? 2 : 3;
    if (total + hdr > out_max) return -1;
    int o = 0;
    if (hdr == 2) { out[o++] = 0x35; out[o++] = (uint8_t)total; }
    else {
        out[o++] = 0x36; out[o++] = total & 0xFF; out[o++] = (total >> 8) & 0xFF;
    }
    for (int i = 0; i < r->nattr; i++) {
        int take = all;
        for (int j = 0; !take && j < nids; j++)
            if (ids[j] == r->attr_id[i]) take = 1;
        if (!take) continue;
        memcpy(out + o, r->buf + r->attr_off[i], r->attr_len[i]);
        o += r->attr_len[i];
    }
    return o;
}
static void bt_classic_sdp_error(bt_classic_link_t *L, bt_classic_channel_t *ch,
                                 uint16_t code) {
    uint8_t r[3];
    r[0] = 0x01; r[1] = code & 0xFF; r[2] = (code >> 8) & 0xFF;
    bt_classic_send_acl(L, ch->cid_guest, r, 3, 0);
}
/* Continuation-aware attribute response (op 0x07/0x09): the full
 * sequence lives in ch->sdp_buf; the continuation state we hand back
 * is [len=2][next-offset u16] (a fresh request has len 0). */
static void bt_classic_sdp_send_attrs(bt_classic_link_t *L,
                                      bt_classic_channel_t *ch,
                                      uint8_t resp_op, uint16_t max_list,
                                      uint16_t cont_off) {
    if (cont_off > ch->sdp_len) cont_off = ch->sdp_len;
    int remain = ch->sdp_len - cont_off;
    int chunk = remain;
    if (max_list == 0) max_list = 200;
    if (chunk > max_list) chunk = max_list;
    uint8_t r[4 + 384 + 3];
    r[0] = resp_op;
    r[1] = chunk & 0xFF; r[2] = (chunk >> 8) & 0xFF;
    if (chunk > 0) memcpy(r + 3, ch->sdp_buf + cont_off, (size_t)chunk);
    int o = 3 + chunk;
    uint16_t next = (uint16_t)(cont_off + chunk);
    if (next < ch->sdp_len) {
        r[o++] = 2; r[o++] = next & 0xFF; r[o++] = (next >> 8) & 0xFF;
    } else {
        r[o++] = 0;
    }
    bt_classic_send_acl(L, ch->cid_guest, r, o, 0);
}
static void bt_classic_sdp_handle(bt_classic_link_t *L,
                                  bt_classic_channel_t *ch,
                                  const uint8_t *pdu, int len) {
    if (len < 1) return;
    uint8_t op = pdu[0];
    uint32_t handle;
    uint16_t max_list, cont_off = 0;
    bt_classic_sdp_record_t *rec;
    uint16_t ids[16];
    int nids;
    switch (op) {
    case 0x02: { /* Service Search Request */
        int type, vlen, hdr;
        if (!sdp_de_header(pdu + 1, len - 1, &type, &vlen, &hdr)) {
            bt_classic_sdp_error(L, ch, 0x0003); return;
        }
        int uuid = sdp_pattern_uuid16(pdu + 1, hdr + vlen);
        uint32_t found = 0;
        int nfound = 0;
        for (int i = 0; i < bt_classic_sdp_nrecords; i++) {
            if ((int)bt_classic_sdp_records[i].svc_uuid == uuid) {
                if (!nfound) found = bt_classic_sdp_records[i].handle;
                nfound++;
            }
        }
        uint8_t r[2 + 2 + 2 + 4 + 4 + 1];
        int o = 0;
        r[o++] = 0x03;
        r[o++] = nfound & 0xFF; r[o++] = (nfound >> 8) & 0xFF;  /* total scanned */
        r[o++] = found & 0xFF; r[o++] = (found >> 8) & 0xFF;
        r[o++] = (found >> 16) & 0xFF; r[o++] = (found >> 24) & 0xFF;
        int dl = nfound ? 4 : 0;
        r[o++] = dl & 0xFF; r[o++] = (dl >> 8) & 0xFF;
        if (nfound) {
            r[o++] = found & 0xFF; r[o++] = (found >> 8) & 0xFF;
            r[o++] = (found >> 16) & 0xFF; r[o++] = (found >> 24) & 0xFF;
        }
        r[o++] = 0;  /* continuation: none */
        bt_classic_send_acl(L, ch->cid_guest, r, o, 0);
        return;
    }
    case 0x06: /* Service Search Attribute Request */
    case 0x08: { /* Service Attribute Request (same tail, one id) */
        if (len < 7) { bt_classic_sdp_error(L, ch, 0x0003); return; }
        handle = (uint32_t)pdu[1] | ((uint32_t)pdu[2] << 8) |
                 ((uint32_t)pdu[3] << 16) | ((uint32_t)pdu[4] << 24);
        rec = bt_classic_sdp_by_handle(handle);
        if (!rec) { bt_classic_sdp_error(L, ch, 0x0002); return; }
        int cont_at;
        if (op == 0x06) {
            max_list = (uint16_t)(pdu[5] | ((int)pdu[6] << 8));
            int type, vlen, hdr;
            if (!sdp_de_header(pdu + 7, len - 7, &type, &vlen, &hdr)) {
                bt_classic_sdp_error(L, ch, 0x0003); return;
            }
            nids = sdp_parse_attr_ids(pdu + 7, hdr + vlen, ids, 16);
            cont_at = 7 + hdr + vlen;
        } else {
            uint16_t aid = (uint16_t)(pdu[5] | ((int)pdu[6] << 8));
            max_list = 0;
            if (len >= 9) max_list = (uint16_t)(pdu[7] | ((int)pdu[8] << 8));
            ids[0] = aid; nids = 1;
            cont_at = (len >= 9) ? 9 : 7;
        }
        if (cont_at < len && pdu[cont_at] == 2 && cont_at + 2 < len)
            cont_off = (uint16_t)(pdu[cont_at + 1] | ((int)pdu[cont_at + 2] << 8));
        if (cont_off == 0) {
            int bl = bt_classic_sdp_build_attrlist(rec, ids, nids,
                                                   ch->sdp_buf,
                                                   (int)sizeof(ch->sdp_buf));
            if (bl < 0) { bt_classic_sdp_error(L, ch, 0x0006); return; }
            ch->sdp_len = (uint16_t)bl;
            ch->sdp_off = 0;
        }
        uint8_t rop = (op == 0x06) ? 0x07 : 0x09;
        bt_classic_sdp_send_attrs(L, ch, rop, max_list, cont_off);
        return;
    }
    default:
        bt_classic_sdp_error(L, ch, 0x0001);
        return;
    }
}

/* ---- RFCOMM (PSM 3) ---- */
/* TS 07.10 FCS: CRC-8 (x^8+x^2+x+1), init/final-xor 0xFF, over the
 * address+control(+length) header octets only. */
static uint8_t bt_classic_rfcomm_fcs(const uint8_t *p, int len) {
    uint8_t crc = 0xFF;
    for (int i = 0; i < len; i++) {
        crc ^= p[i];
        for (int b = 0; b < 8; b++)
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07)
                               : (uint8_t)(crc << 1);
    }
    return (uint8_t)~crc;
}
static int bt_classic_rfcomm_build(uint8_t dlci, uint8_t control,
                                   const uint8_t *info, int info_len,
                                   uint8_t *out, int out_max) {
    int o = 0;
    if (info_len < 0 || out_max < 5 + info_len) return -1;
    out[o++] = (uint8_t)((dlci << 1) | 1);      /* EA=1: 1-byte address */
    out[o++] = control;
    if (info_len < 128) {
        out[o++] = (uint8_t)((info_len << 1) | 1);
    } else {
        out[o++] = (uint8_t)((info_len << 1) & 0xFE);
        out[o++] = (uint8_t)(info_len >> 7);
    }
    out[o] = bt_classic_rfcomm_fcs(out, o);
    o++;
    if (info_len > 0) memcpy(out + o, info, (size_t)info_len);
    return o + info_len;
}
/* Parse a received RFCOMM frame. Returns 1 when well-formed + FCS ok. */
static int bt_classic_rfcomm_parse(const uint8_t *f, int len, uint8_t *dlci_out,
                                   uint8_t *control_out,
                                   const uint8_t **info_out, int *info_len_out) {
    if (len < 4) return 0;
    int addr_bytes = 1;
    int dlci;
    if (f[0] & 1) {
        dlci = f[0] >> 1;
    } else {
        if (len < 5) return 0;
        addr_bytes = 2;
        dlci = (f[0] >> 1) | ((f[1] & 0x7F) << 7);
    }
    uint8_t control = f[addr_bytes];
    int len_bytes = 1;
    int ilen;
    if (f[addr_bytes + 1] & 1) {
        ilen = f[addr_bytes + 1] >> 1;
    } else {
        if (len < addr_bytes + 4) return 0;
        len_bytes = 2;
        ilen = ((f[addr_bytes + 1] >> 1) | ((int)f[addr_bytes + 2] << 7));
    }
    int hdr = addr_bytes + 1 + len_bytes;
    if (len < hdr + 1) return 0;
    if (bt_classic_rfcomm_fcs(f, hdr) != f[hdr]) return 0;  /* FCS check */
    int avail = len - (hdr + 1);
    int skip = 0;
    /* Credit byte: present only with P/F set on UIH; the frame length
     * disambiguates (avail == ilen+1 means a credit octet rides). */
    if ((control & 0x10) && avail == ilen + 1) skip = 1;
    if (avail - skip < ilen) return 0;
    *dlci_out = (uint8_t)dlci;
    *control_out = control;
    *info_out = f + hdr + 1 + skip;
    *info_len_out = ilen;
    return 1;
}
static void bt_classic_rfcomm_push_ring(uint8_t dlci, const uint8_t *data,
                                        int len) {
    if (len > 256) len = 256;
    bt_classic_rfcomm_entry_t *e = &bt_classic_rfcomm_ring[bt_classic_rfcomm_head];
    e->dlci = dlci;
    e->len = (uint16_t)len;
    if (len > 0) memcpy(e->data, data, (size_t)len);
    bt_classic_rfcomm_head = (bt_classic_rfcomm_head + 1) % BT_CLASSIC_RFCOMM_RING;
    if (bt_classic_rfcomm_count < BT_CLASSIC_RFCOMM_RING) {
        bt_classic_rfcomm_count++;
    } else {
        bt_classic_rfcomm_tail =
            (bt_classic_rfcomm_tail + 1) % BT_CLASSIC_RFCOMM_RING;
    }
}
static void bt_classic_rfcomm_send(bt_classic_link_t *L,
                                   bt_classic_channel_t *ch, uint8_t dlci,
                                   uint8_t control, const uint8_t *info,
                                   int info_len, int relay) {
    /* Sized for a full ERTM MTU SDU; in basic mode the existing
     * 1024-octet ACL payload cap in the raw sender still applies. */
    uint8_t f[BT_CLASSIC_ERTM_LOCAL_MTU + 8];
    int fl = bt_classic_rfcomm_build(dlci, control, info, info_len,
                                     f, (int)sizeof(f));
    if (fl < 0) return;
    bt_classic_send_acl_ex(L, ch->cid_guest, f, fl, !relay, relay);
}
enum { RFC_SABM = 0x2F, RFC_UA = 0x63, RFC_DISC = 0x43, RFC_DM = 0x0F,
       RFC_TEST = 0xE3, RFC_UIH = 0xEF };
static void bt_classic_rfcomm_handle(bt_classic_link_t *L,
                                     bt_classic_channel_t *ch,
                                     const uint8_t *pdu, int len) {
    uint8_t dlci, control;
    const uint8_t *info;
    int ilen;
    if (!bt_classic_rfcomm_parse(pdu, len, &dlci, &control, &info, &ilen))
        return;  /* bad FCS/length: drop like a real mux would */
    uint8_t op = (uint8_t)(control & 0xEF);  /* mask P/F */
    if (dlci >= 32) dlci = 31;
    switch (op) {
    case RFC_SABM:  /* set-up: acknowledge with UA (mux or data DLCI) */
        L->rfcomm_open[dlci] = 1;
        bt_classic_rfcomm_send(L, ch, dlci, RFC_UA, NULL, 0, 0);
        break;
    case RFC_DISC:  /* disconnect: UA back, DLCI closed */
        L->rfcomm_open[dlci] = 0;
        bt_classic_rfcomm_send(L, ch, dlci, RFC_UA, NULL, 0, 0);
        break;
    case RFC_TEST:  /* echo the info field verbatim */
        bt_classic_rfcomm_send(L, ch, dlci, RFC_TEST, info, ilen, 0);
        break;
    case RFC_UIH:
        if (dlci == 0) {
            /* Multiplexer control (MSC/RPN/...): accepted silently.
             * btstack does not wait for an MSC ack, and echoing modem
             * status back would be a second command, not a response. */
            break;
        }
        bt_classic_rfcomm_push_ring(dlci, info, ilen);
        if (vnet.enabled && cyw43.vnet_port >= 0 &&
            memcmp(L->peer, cyw43.bt_local_addr, 6) != 0) {
            /* Room relay: peer instance guest gets the UIH as ACL. */
            bt_classic_rfcomm_send(L, ch, dlci, RFC_UIH, info, ilen, 1);
        } else if (bt_classic_loopback) {
            /* Virtual serial loopback: echo back on the same DLCI. */
            bt_classic_rfcomm_send(L, ch, dlci, RFC_UIH, info, ilen, 0);
        }
        break;
    default:
        break;  /* RR/RNR/REJ/DM...: no credits are ever issued */
    }
}

/* ---- A2DP (SIG PSM 0x19, media PSM 0x1B) ---- */
/* SBC codec capabilities info advertised by our virtual sink SEP:
 * sample freq bits 0x80=16k 0x40=32k 0x20=44.1k 0x10=48k (0xC0 = 16k|32k;
 * byte kept for compatibility with existing guest stacks/tests - the
 * decode gate follows the guest-selected SET_CONFIGURATION byte, not
 * this advertisement), channel bits 0x08=mono 0x04=dual 0x02=stereo
 * 0x01=joint (0x03 = stereo|joint), blocks 4-16, subbands 4/8, SNR+loud,
 * bitpool 2..250 (7 octets after the codec-type octet). */
static const uint8_t bt_classic_sbc_caps[8] =
    {0x00,             /* codec type SBC */
     0xC0,             /* 16k | 32k (spec bit order) */
     0x03,             /* stereo | joint stereo */
     0xF0,             /* blocks 16/12/8/4 */
     0x03,             /* subbands 8/4 */
     0x06,             /* allocation SNR | loudness */
     2, 250};          /* min/max bitpool */
/* SBC decoder helpers defined with the decoder below: stream-end flush
 * of a carried reassembly tail to the raw ring, and the clean-slate
 * reset applied when RECONFIGURE changes the negotiated format. */
static void bt_sbc_link_flush_reasm(bt_classic_link_t *L);
static void bt_sbc_link_reconfigure_reset(bt_classic_link_t *L);
static void bt_classic_a2dp_sig(bt_classic_link_t *L, bt_classic_channel_t *ch,
                                const uint8_t *pdu, int len) {
    if (len < 1) return;
    uint8_t cmd = pdu[0] & 0x7F;
    uint8_t r[32];
    int o = 0;
    switch (cmd) {
    case 0x01: /* DISCOVER: one sink SEP (SEID 1) */
        r[o++] = (uint8_t)(cmd | 0x80);
        r[o++] = 1;  /* ACP_SEID */
        r[o++] = 2;  /* INT_SEID */
        break;
    case 0x02: /* GET_CAPABILITIES -> SBC caps */
        r[o++] = (uint8_t)(cmd | 0x80);
        if (len >= 2) r[o++] = pdu[1];  /* SEID echo */
        r[o++] = 0x01;                  /* Media Codec capability */
        r[o++] = 8;                     /* length */
        memcpy(r + o, bt_classic_sbc_caps, 8); o += 8;
        break;
    case 0x03: /* SET_CONFIGURATION: [ACP_SEID][INT_SEID][caps...] */
        if (len >= 6 && pdu[3] == 0x01 && pdu[5] == 0x00) {
            r[o++] = (uint8_t)(cmd | 0x80);  /* accepted (SBC) */
            if (len >= 8) {  /* caps[1]=freq byte, caps[2]=chan byte */
                L->sbc_neg_freq = pdu[6];
                L->sbc_neg_chan = pdu[7];
                L->sbc_neg_valid = 1;
                /* A carried partial frame belongs to the old stream
                 * configuration: flush it raw-only (stream end). */
                bt_sbc_link_flush_reasm(L);
            }
        } else if (len >= 6) {
            r[o++] = (uint8_t)(cmd | 0x80); r[o++] = 0x13;  /* bad codec type */
        } else {
            r[o++] = (uint8_t)(cmd | 0x80); r[o++] = 0x12;  /* bad length */
        }
        break;
    case 0x04: /* GET_CONFIGURATION -> our caps */
        r[o++] = (uint8_t)(cmd | 0x80);
        if (len >= 2) r[o++] = pdu[1];
        r[o++] = 0x01; r[o++] = 8;
        memcpy(r + o, bt_classic_sbc_caps, 8); o += 8;
        break;
    case 0x06: /* OPEN */
        r[o++] = (uint8_t)(cmd | 0x80);
        break;
    case 0x07: /* START */
        L->a2dp_streaming = 1;
        r[o++] = (uint8_t)(cmd | 0x80);
        break;
    case 0x08: /* CLOSE: stream end - flush any carried partial SBC
                * frame to the raw ring (truncated-at-stream-end) */
        L->a2dp_streaming = 0;
        bt_sbc_link_flush_reasm(L);
        r[o++] = (uint8_t)(cmd | 0x80);
        break;
    case 0x09: /* SUSPEND: stream end for reassembly purposes */
        L->a2dp_streaming = 0;
        bt_sbc_link_flush_reasm(L);
        r[o++] = (uint8_t)(cmd | 0x80);
        break;
    case 0x0A: /* ABORT: stream end for reassembly purposes */
        L->a2dp_streaming = 0;
        bt_sbc_link_flush_reasm(L);
        r[o++] = (uint8_t)(cmd | 0x80);
        break;
    case 0x05: { /* RECONFIGURE (AVDTP): [ACP_SEID][service categories...]
                * in the spec shape (BlueZ avdtp.c reconf_req: one SEID
                * octet, then category/length/caps IEs).  The SBC Media
                * Codec IE is located by scanning for this model's
                * Media Codec IE shape [cat=0x01][len=8][codec=0x00]
                * [freq][chan]...; the SET_CONFIGURATION shape with an
                * added INT_SEID byte matches the same scan.  On accept
                * the negotiated SBC config is replaced exactly as
                * SET_CONFIGURATION does, the carried reassembly tail is
                * flushed raw-only and the link's filterbank/PLC state
                * is reset (format restart).  Accept response is the
                * spec single-octet accept [0x85]; rejects mirror the
                * SET_CONFIGURATION error codes (0x12 bad length,
                * 0x13 bad codec type). */
        int i, found = 0;
        for (i = 1; i + 4 < len; i++) {
            if (pdu[i] == 0x01 && pdu[i + 1] == 8 && pdu[i + 2] == 0x00) {
                L->sbc_neg_freq = pdu[i + 3];
                L->sbc_neg_chan = pdu[i + 4];
                L->sbc_neg_valid = 1;
                found = 1;
                break;
            }
        }
        if (!found) {  /* spec Media Codec category (0x07) shape:
                       * [cat][len][media-type|codec=SBC(0)][freq][chan] */
            for (i = 1; i + 4 < len; i++) {
                if (pdu[i] == 0x07 && (pdu[i + 2] & 0x0F) == 0x00) {
                    L->sbc_neg_freq = pdu[i + 3];
                    L->sbc_neg_chan = pdu[i + 4];
                    L->sbc_neg_valid = 1;
                    found = 1;
                    break;
                }
            }
        }
        r[o++] = (uint8_t)(cmd | 0x80);
        if (found) {
            bt_sbc_link_reconfigure_reset(L);  /* counts the reconfigure */
        } else if (len >= 5) {
            r[o++] = 0x13;  /* bad codec type / no SBC codec IE */
        } else {
            r[o++] = 0x12;  /* bad length */
        }
        break;
    }
    default:   /* anything else: bad-cmd reject */
        r[o++] = (uint8_t)(cmd | 0x80);
        r[o++] = 0x01;  /* invalid command */
        break;
    }
    bt_classic_send_acl(L, ch->cid_guest, r, o, 0);
}
/* ==== SBC decoder (A2DP spec Appendix B; header layout also in
 * draft-ietf-payload-rtp-sbc-04 Sec. 3.2) ====
 * Frame: [0]=syncword 0x9C, [1]=SF(2) BL(2) CM(2) A(1) S(1), [2]=bitpool,
 * [3]=CRC-8, then joint bits (joint stereo only, subbands bits incl. the
 * trailing RFA bit), scale factors (4 bits each), coded audio samples,
 * zero padding to a byte boundary.  NOTE: the field extraction and the
 * joint+audio bit packing below follow the spec; an earlier tree version
 * read blocks/mode/subbands/bitpool from the wrong octets.
 * Decoded PCM lands in a drainable interleaved-s16 ring alongside the
 * raw SBC frame ring (raw ring kept for existing consumers).  Frames are
 * dropped from PCM (raw ring still records them) with counters when:
 * CRC-8 mismatches, the header/bitpool is invalid, the stream is mSBC
 * (syncword 0xAD, HFP wideband speech - a different codec config), or a
 * SET_CONFIGURATION/RECONFIGURE-negotiated freq/channel-mode does not
 * match exactly.  Decoder state (filterbank history/format, PLC last
 * frame, reassembly tail, media sequence) is per-link; the NULL-link
 * feed hook uses a default instance.  Frames split across media
 * packets are reassembled; a forward media-sequence gap flushes any
 * carried tail raw-only and synthesizes one concealed frame. */
#define BT_SBC_PCM_RING 8192 /* s16 samples, interleaved */
static int16_t bt_sbc_pcm_ring[BT_SBC_PCM_RING];
static int bt_sbc_pcm_head, bt_sbc_pcm_tail, bt_sbc_pcm_count;
static bt_classic_sbc_stats_t bt_sbc_stats;
static int bt_sbc_last_nch;
static int bt_sbc_last_freq = -1;
/* Synthesis state is per-link (bt_sbc_dec_t, in bt_classic_link_t):
 * last 10 blocks of dequantized subband samples per channel (lag 0 =
 * newest) plus the last decoded format.  L == NULL (feed_sbc hook)
 * uses bt_sbc_default_dec below.  Only the synthesis coefficients
 * g[k][t] = D[t] * cos(pi/M (k+1/2) (t - 3M/2)), t = lag*M + pos,
 * remain a shared cache: they are a pure function of the subband
 * count M, rebuilt on demand when a frame needs the other M.
 * bt_sbc_last_nch/last_freq mirror the most recently decoded frame
 * across all links (the pcm_channels/sample_rate hooks' semantics). */
static bt_sbc_dec_t bt_sbc_default_dec;
static float bt_sbc_g[8][80];
static int bt_sbc_g_nsub;
static bt_sbc_dec_t *bt_sbc_dec_for(bt_classic_link_t *L) {
    return L ? &L->sbc_dec : &bt_sbc_default_dec;
}
static void bt_sbc_dec_synth_reset(bt_sbc_dec_t *d) {
    memset(d->hist, 0, sizeof(d->hist));
    d->cfg_freq = -1;
    d->cfg_nsub = 0;
    d->cfg_nch = 0;
    d->have_last = 0;
}
/* Synthesis window prototype numerators (D[t] * 8192, A2DP App. B table;
 * magnitudes cross-checked against the fixed-point window tables in
 * Google's libsbc, signs fixed by the modulation convention above).
 * Same values/generated vectors as tests/sbc_ref.py (D7/D8_INT). */
static const int16_t bt_sbc_d4[40] = {
    0, 18, 49, 90, 126, 128, 61, -100,
    -358, -670, -946, -1055, -848, -201, 944, 2544,
    4443, 6389, 8082, 9235, 9644, 9235, 8082, 6389,
    4443, 2544, 944, -201, -848, -1055, -946, -670,
    -358, -100, 61, 128, 126, 90, 49, 18};
static const int16_t bt_sbc_d8[80] = {
    0, 10, 22, 36, 54, 75, 97, 117,
    132, 138, 131, 106, 59, -12, -108, -229,
    -371, -526, -685, -835, -960, -1042, -1063, -1004,
    -848, -580, -192, 322, 959, 1711, 2561, 3486,
    4456, 5438, 6395, 7287, 8078, 8734, 9224, 9528,
    9631, 9528, 9224, 8734, 8078, 7287, 6395, 5438,
    4456, 3486, 2561, 1711, 959, 322, -192, -580,
    -848, -1004, -1063, -1042, -960, -835, -685, -526,
    -371, -229, -108, -12, 59, 106, 131, 138,
    132, 117, 97, 75, 54, 36, 22, 10};
static const int bt_sbc_offset4[4][4] = {
    {-1, 0, 0, 0}, {-2, 0, 0, 1}, {-2, 0, 0, 1}, {-2, 0, 0, 1}};
static const int bt_sbc_offset8[4][8] = {
    {-2, 0, 0, 0, 0, 0, 0, 1}, {-3, 0, 0, 0, 0, 0, 1, 2},
    {-4, 0, 0, 0, 0, 0, 1, 2}, {-4, 0, 0, 0, 0, 0, 1, 2}};
static const int bt_sbc_rates_hz[4] = {16000, 32000, 44100, 48000};

/* Full-reset path: clear the default-link decoder.  Per-link state
 * is cleared by the links-array memset in bt_classic_reset_state and
 * by link_alloc's memset. */
static void bt_sbc_synth_reset(void) {
    memset(&bt_sbc_default_dec, 0, sizeof(bt_sbc_default_dec));
    bt_sbc_default_dec.cfg_freq = -1;
    bt_sbc_g_nsub = 0;
}
static void bt_sbc_build_g(int nsub) {
    const int16_t *D = (nsub == 8) ? bt_sbc_d8 : bt_sbc_d4;
    const double pi = 3.14159265358979323846;
    double c = 1.5 * nsub;
    int k, t;
    for (k = 0; k < nsub; k++)
        for (t = 0; t < 10 * nsub; t++)
            bt_sbc_g[k][t] = (float)((D[t] / 8192.0) *
                cos(pi / nsub * (k + 0.5) * (t - c)));
    bt_sbc_g_nsub = nsub;
}
static void bt_sbc_pcm_push(int16_t v) {
    if (bt_sbc_pcm_count >= BT_SBC_PCM_RING) {  /* drop oldest */
        bt_sbc_pcm_tail = (bt_sbc_pcm_tail + 1) % BT_SBC_PCM_RING;
        bt_sbc_pcm_count--;
        bt_sbc_stats.pcm_dropped++;
    }
    bt_sbc_pcm_ring[bt_sbc_pcm_head] = v;
    bt_sbc_pcm_head = (bt_sbc_pcm_head + 1) % BT_SBC_PCM_RING;
    bt_sbc_pcm_count++;
}
/* SBC frame length from its 4-octet header (spec layout above):
 * 4 + scale-factor bytes (nch*nsub*4/8) +
 * ceil((joint bits + blocks*bitpool*(dual?2:1)) / 8).  The joint bits
 * share the final padding byte with the coded audio (no per-field
 * rounding).  Returns 0 when invalid (incl. bitpool bounds: <=16*nsub
 * mono/dual, <=32*nsub stereo/joint, and <=250 per A2DP). */
/* Expected total frame length from the 4-octet header alone (needs
 * avail >= 4), 0 when the header/bitpool is invalid.  Unlike
 * bt_classic_sbc_frame_len this ignores how many bytes are buffered,
 * which cross-packet reassembly needs to know how much of a split
 * frame is still to come. */
static int bt_sbc_expected_len(const uint8_t *f, int avail) {
    if (avail < 4 || f[0] != 0x9C) return 0;
    int blocks = 4 + ((f[1] >> 4) & 3) * 4;
    int mode = (f[1] >> 2) & 3;          /* 0 mono 1 dual 2 stereo 3 joint */
    int nch = (mode == 0) ? 1 : 2;
    int nsub = (f[1] & 0x01) ? 8 : 4;
    int bitpool = f[2];
    if (bitpool == 0 || bitpool > 250) return 0;
    if ((mode == 0 || mode == 1) && bitpool > 16 * nsub) return 0;
    if ((mode == 2 || mode == 3) && bitpool > 32 * nsub) return 0;
    int bits = ((mode == 3) ? nsub : 0) +
               blocks * bitpool * (mode == 1 ? 2 : 1);
    int flen = 4 + (nch * nsub * 4) / 8 + (bits + 7) / 8;
    if (flen < 4) return 0;
    return flen;
}
static int bt_classic_sbc_frame_len(const uint8_t *f, int avail) {
    int flen = bt_sbc_expected_len(f, avail);
    if (flen == 0 || flen > avail) return 0;
    return flen;
}
static void bt_classic_sbc_push(const uint8_t *f, int len) {
    if (len > 1100) len = 1100;
    bt_classic_sbc_entry_t *e = &bt_classic_sbc_ring[bt_classic_sbc_head];
    e->len = (uint16_t)len;
    memcpy(e->data, f, (size_t)len);
    bt_classic_sbc_head = (bt_classic_sbc_head + 1) % BT_CLASSIC_SBC_RING;
    if (bt_classic_sbc_count < BT_CLASSIC_SBC_RING) {
        bt_classic_sbc_count++;
    } else {
        bt_classic_sbc_tail = (bt_classic_sbc_tail + 1) % BT_CLASSIC_SBC_RING;
    }
}
/* Synthesis filterbank for one frame's dequantized subband samples
 * into this decoder's history and the shared PCM ring (direct form of
 * the A2DP App. B synthesis window, lag-major). */
static void bt_sbc_synthesize(bt_sbc_dec_t *d, float sbs[16][2][8],
                              int blocks, int nsub, int nch) {
    float pcmf[2][128];
    int blk, ch, sb, lag, p, i;
    if (bt_sbc_g_nsub != nsub) bt_sbc_build_g(nsub);
    memset(pcmf, 0, sizeof(pcmf));
    for (blk = 0; blk < blocks; blk++)
        for (ch = 0; ch < nch; ch++) {
            for (lag = 9; lag > 0; lag--)
                memcpy(d->hist[ch][lag], d->hist[ch][lag - 1],
                       sizeof(d->hist[ch][0]));
            for (sb = 0; sb < nsub; sb++)
                d->hist[ch][0][sb] = sbs[blk][ch][sb];
            for (lag = 0; lag < 10; lag++) {
                int base = lag * nsub;
                for (sb = 0; sb < nsub; sb++) {
                    float sv = d->hist[ch][lag][sb];
                    if (sv == 0.0f) continue;
                    for (p = 0; p < nsub; p++)
                        pcmf[ch][blk * nsub + p] +=
                            sv * bt_sbc_g[sb][base + p];
                }
            }
        }
    for (i = 0; i < blocks * nsub; i++)
        for (ch = 0; ch < nch; ch++) {
            double v = pcmf[ch][i];
            long r = (v >= 0) ? (long)(v + 0.5) : -(long)(-v + 0.5);
            if (r > 32767) r = 32767;
            if (r < -32768) r = -32768;
            bt_sbc_pcm_push((int16_t)r);
        }
}
/* Packet-loss concealment (one frame): the A2DP spec does not
 * prescribe concealment (its App. B defines the decoder filterbank
 * only), while the SBC RTP payload draft (draft-ietf-payload-rtp-sbc,
 * "Concealment") says the SBC decoder SHOULD be extended by a packet
 * loss concealment algorithm providing good audio quality in case of
 * losses.  Model choice: repeat the previous frame's dequantized
 * subband samples, attenuated by 0.5 (-6 dB) per concealed frame,
 * through the same synthesis filterbank/history.  The attenuated
 * samples become the new "last" frame, so a second consecutive gap
 * decays to 0.25, etc.  Emits exactly the previous frame's sample
 * count (blocks*nsub per channel).  No-op (no counter) when no frame
 * has been decoded on this link since the last format reset. */
static void bt_sbc_plc(bt_sbc_dec_t *d) {
    float sbs[16][2][8];
    int blk, ch, sb;
    if (!d->have_last) return;
    if (d->cfg_freq != d->last_freq || d->cfg_nsub != d->last_nsub ||
        d->cfg_nch != d->last_nch) return;  /* stale format: no PLC */
    if (bt_sbc_g_nsub != d->last_nsub) bt_sbc_build_g(d->last_nsub);
    for (blk = 0; blk < d->last_blocks; blk++)
        for (ch = 0; ch < d->last_nch; ch++)
            for (sb = 0; sb < d->last_nsub; sb++)
                sbs[blk][ch][sb] = d->last_sbs[blk][ch][sb] * 0.5f;
    bt_sbc_synthesize(d, sbs, d->last_blocks, d->last_nsub, d->last_nch);
    memcpy(d->last_sbs, sbs, sizeof(d->last_sbs));
    bt_sbc_stats.plc_frames++;
}
/* Flush a carried reassembly tail to the raw ring, raw-only (no PCM):
 * used at stream end (CLOSE/SUSPEND/ABORT, SET_CONFIGURATION /
 * RECONFIGURE, or a forward media-sequence gap that strands the
 * tail).  Clears the carried state either way. */
static void bt_sbc_dec_flush_reasm(bt_sbc_dec_t *d) {
    if (d->reasm_len > 0)
        bt_classic_sbc_push(d->reasm, d->reasm_len);
    d->reasm_len = 0;
    d->reasm_expected = 0;
}
static void bt_sbc_link_flush_reasm(bt_classic_link_t *L) {
    bt_sbc_dec_flush_reasm(bt_sbc_dec_for(L));
}
/* Accepted RECONFIGURE: flush the old stream's carried tail raw-only,
 * reset this link's filterbank history and PLC state (clean format
 * restart; a subsequent decode also resets on format change), and
 * count the reconfigure.  Media sequence tracking is kept: an RTP
 * sequence continues across a reconfigure of the same stream. */
static void bt_sbc_link_reconfigure_reset(bt_classic_link_t *L) {
    bt_sbc_dec_t *d = bt_sbc_dec_for(L);
    bt_sbc_stats.reconfigures++;
    bt_sbc_dec_flush_reasm(d);
    bt_sbc_dec_synth_reset(d);
}
/* Bit allocation (A2DP App. B): compute bits[ch][sb] from scale
 * factors.  Loudness: bitneed from sf minus the per-freq/subband
 * offset table (halved when positive, -5 when sf==0); SNR: bitneed=sf.
 * Mono/dual allocate per channel; stereo/joint share one pool. */
static void bt_sbc_calc_bits(int mode, int alloc, int freq, int nsub,
                             int bitpool, const int sf[2][8], int nch,
                             int bits[2][8]) {
    int bn[2][8];
    int ch, sb;
    for (ch = 0; ch < nch; ch++)
        for (sb = 0; sb < nsub; sb++) {
            if (alloc == 1) {
                bn[ch][sb] = sf[ch][sb];
            } else if (sf[ch][sb] == 0) {
                bn[ch][sb] = -5;
            } else {
                int off = (nsub == 4) ? bt_sbc_offset4[freq][sb]
                                      : bt_sbc_offset8[freq][sb];
                int loud = sf[ch][sb] - off;
                bn[ch][sb] = (loud > 0) ? loud / 2 : loud;
            }
        }
    if (mode == 0 || mode == 1) {
        for (ch = 0; ch < nch; ch++) {
            int max_bn = bn[ch][0], bitcount = 0, slicecount = 0;
            int bitslice, s2;
            for (sb = 1; sb < nsub; sb++)
                if (bn[ch][sb] > max_bn) max_bn = bn[ch][sb];
            bitslice = max_bn + 1;
            do {
                bitslice--;
                bitcount += slicecount;
                slicecount = 0;
                for (sb = 0; sb < nsub; sb++) {
                    if (bn[ch][sb] > bitslice + 1 &&
                        bn[ch][sb] < bitslice + 16)
                        slicecount++;
                    else if (bn[ch][sb] == bitslice + 1)
                        slicecount += 2;
                }
            } while (bitcount + slicecount < bitpool);
            if (bitcount + slicecount == bitpool) {
                bitcount += slicecount;
                bitslice--;
            }
            for (sb = 0; sb < nsub; sb++)
                bits[ch][sb] = (bn[ch][sb] < bitslice + 2) ? 0 :
                    ((bn[ch][sb] - bitslice > 16) ? 16
                                                  : bn[ch][sb] - bitslice);
            for (sb = 0; sb < nsub && bitcount < bitpool; sb++) {
                if (bits[ch][sb] >= 2 && bits[ch][sb] < 16) {
                    bits[ch][sb]++;
                    bitcount++;
                } else if (bn[ch][sb] == bitslice + 1 &&
                           bitpool > bitcount + 1) {
                    bits[ch][sb] = 2;
                    bitcount += 2;
                }
            }
            for (s2 = 0; s2 < nsub && bitcount < bitpool; s2++)
                if (bits[ch][s2] < 16) {
                    bits[ch][s2]++;
                    bitcount++;
                }
        }
        return;
    }
    /* stereo / joint stereo: one shared pool */
    {
        int max_bn = bn[0][0], bitcount = 0, slicecount = 0, bitslice;
        for (ch = 0; ch < 2; ch++)
            for (sb = 0; sb < nsub; sb++)
                if (bn[ch][sb] > max_bn) max_bn = bn[ch][sb];
        bitslice = max_bn + 1;
        do {
            bitslice--;
            bitcount += slicecount;
            slicecount = 0;
            for (ch = 0; ch < 2; ch++)
                for (sb = 0; sb < nsub; sb++) {
                    if (bn[ch][sb] > bitslice + 1 &&
                        bn[ch][sb] < bitslice + 16)
                        slicecount++;
                    else if (bn[ch][sb] == bitslice + 1)
                        slicecount += 2;
                }
        } while (bitcount + slicecount < bitpool);
        if (bitcount + slicecount == bitpool) {
            bitcount += slicecount;
            bitslice--;
        }
        for (ch = 0; ch < 2; ch++)
            for (sb = 0; sb < nsub; sb++)
                bits[ch][sb] = (bn[ch][sb] < bitslice + 2) ? 0 :
                    ((bn[ch][sb] - bitslice > 16) ? 16
                                                  : bn[ch][sb] - bitslice);
        ch = 0; sb = 0;
        while (bitcount < bitpool) {
            if (bits[ch][sb] >= 2 && bits[ch][sb] < 16) {
                bits[ch][sb]++;
                bitcount++;
            } else if (bn[ch][sb] == bitslice + 1 &&
                       bitpool > bitcount + 1) {
                bits[ch][sb] = 2;
                bitcount += 2;
            }
            if (ch == 1) {
                ch = 0;
                sb++;
                if (sb >= nsub) break;
            } else {
                ch = 1;
            }
        }
        ch = 0; sb = 0;
        while (bitcount < bitpool) {
            if (bits[ch][sb] < 16) {
                bits[ch][sb]++;
                bitcount++;
            }
            if (ch == 1) {
                ch = 0;
                sb++;
                if (sb >= nsub) break;
            } else {
                ch = 1;
            }
        }
    }
}
/* Decode one length-validated SBC frame into the PCM ring.  Returns 1
 * when decoded, 0 when dropped (counter updated).  L may be NULL
 * (feed hook: no negotiation gate). */
static int bt_sbc_decode(bt_classic_link_t *L, const uint8_t *f, int len) {
    int freq, blocks, mode, alloc, nsub, bitpool, nch, ch, sb, blk;
    int sf[2][8];
    int bits[2][8];
    int joint = 0;
    float sbs[16][2][8];
    uint8_t crc = 0x0F;
    int pos = 32;
    if (len < 4 || f[0] != 0x9C ||
        bt_classic_sbc_frame_len(f, len) != len) {
        bt_sbc_stats.bad_header++;
        return 0;
    }
    freq = (f[1] >> 6) & 3;
    blocks = 4 + ((f[1] >> 4) & 3) * 4;
    mode = (f[1] >> 2) & 3;
    alloc = (f[1] >> 1) & 1;
    nsub = (f[1] & 0x01) ? 8 : 4;
    bitpool = f[2];
    nch = (mode == 0) ? 1 : 2;
    /* Negotiation gate (exact freq + channel mode vs the negotiated
     * SET_CONFIGURATION/RECONFIGURE bytes).  A2DP Media Codec
     * Capability channel-mode bits: 0x08 mono, 0x04 dual, 0x02 stereo,
     * 0x01 joint stereo; sample-frequency bits 0x80>>freq.  The frame
     * mode must match its own bit exactly (e.g. a joint-stereo frame
     * needs the joint bit, mere stereo does not suffice). */
    if (L && L->sbc_neg_valid) {
        int fbit = 0x80 >> freq;
        int mbit = (mode == 0) ? 0x08 : (mode == 1) ? 0x04 :
                   (mode == 2) ? 0x02 : 0x01;
        int cok = (L->sbc_neg_chan & mbit) != 0;
        if (!(L->sbc_neg_freq & fbit) || !cok) {
            bt_sbc_stats.negot_drop++;
            return 0;
        }
    }
    /* CRC-8 (poly 0x1D, init 0x0F) over header bytes 1-2, joint bits
     * and scale factors, MSB-first as transmitted. */
    {
        int i;
        for (i = 1; i <= 2; i++) {
            int b;
            for (b = 7; b >= 0; b--) {
                int top = ((crc >> 7) ^ ((f[i] >> b) & 1)) & 1;
                crc = (uint8_t)(crc << 1);
                if (top) crc ^= 0x1D;
            }
        }
    }
    if (mode == 3) {
        for (sb = 0; sb < nsub; sb++) {
            int bit = (f[pos >> 3] >> (7 - (pos & 7))) & 1;
            int top = ((crc >> 7) ^ bit) & 1;
            pos++;
            crc = (uint8_t)(crc << 1);
            if (top) crc ^= 0x1D;
            if (sb < nsub - 1) joint |= bit << sb;
        }
    }
    memset(sf, 0, sizeof(sf));
    for (ch = 0; ch < nch; ch++)
        for (sb = 0; sb < nsub; sb++) {
            int v = 0, b;
            for (b = 0; b < 4; b++) {
                int bit = (f[pos >> 3] >> (7 - (pos & 7))) & 1;
                int top = ((crc >> 7) ^ bit) & 1;
                pos++;
                crc = (uint8_t)(crc << 1);
                if (top) crc ^= 0x1D;
                v = (v << 1) | bit;
            }
            sf[ch][sb] = v;
        }
    if (crc != f[3]) {
        bt_sbc_stats.bad_crc++;
        return 0;
    }
    bt_sbc_calc_bits(mode, alloc, freq, nsub, bitpool, sf, nch, bits);
    memset(sbs, 0, sizeof(sbs));
    for (blk = 0; blk < blocks; blk++)
        for (ch = 0; ch < nch; ch++)
            for (sb = 0; sb < nsub; sb++) {
                int nb = bits[ch][sb], b;
                uint32_t code = 0;
                if (nb == 0) continue;
                if (pos + nb > len * 8) {
                    bt_sbc_stats.bad_header++;
                    return 0;
                }
                for (b = 0; b < nb; b++) {
                    code = (code << 1) |
                        (uint32_t)((f[pos >> 3] >> (7 - (pos & 7))) & 1);
                    pos++;
                }
                {
                    double levels = (double)((1u << nb) - 1u);
                    sbs[blk][ch][sb] = (float)(
                        ((2.0 * (double)code + 1.0) / levels - 1.0) *
                        ldexp(1.0, sf[ch][sb] + 1));
                }
            }
    if (mode == 3) {  /* joint-stereo uncoupling */
        for (blk = 0; blk < blocks; blk++)
            for (sb = 0; sb < nsub - 1; sb++)
                if (joint & (1 << sb)) {
                    float t = sbs[blk][0][sb] + sbs[blk][1][sb];
                    sbs[blk][1][sb] = sbs[blk][0][sb] - sbs[blk][1][sb];
                    sbs[blk][0][sb] = t;
                }
    }
    /* Parameter change resets this decoder's synthesis filterbank
     * state (per-link history, so interleaved links with different
     * formats never disturb each other's filterbank). */
    {
        bt_sbc_dec_t *d = bt_sbc_dec_for(L);
        if (freq != d->cfg_freq || nsub != d->cfg_nsub ||
            nch != d->cfg_nch) {
            memset(d->hist, 0, sizeof(d->hist));
            d->cfg_freq = freq;
            d->cfg_nsub = nsub;
            d->cfg_nch = nch;
            d->have_last = 0;  /* previous format's samples are stale */
        }
        bt_sbc_synthesize(d, sbs, blocks, nsub, nch);
        /* Remember this frame (post joint-uncoupled subbands) for PLC. */
        memcpy(d->last_sbs, sbs, sizeof(d->last_sbs));
        d->last_freq = freq;
        d->last_nch = nch;
        d->last_nsub = nsub;
        d->last_blocks = blocks;
        d->have_last = 1;
    }
    bt_sbc_last_nch = nch;
    bt_sbc_last_freq = freq;
    bt_sbc_stats.decoded_frames++;
    return 1;
}
/* Split a media payload into SBC frames: each length-valid frame goes
 * to the raw ring and through the decoder; 0xAD bytes (mSBC syncword)
 * are counted and skipped; other garbage is skipped by resynchronizing
 * on the next 0x9C/0xAD (counted in resync_skipped).
 *
 * Cross-packet reassembly: an SBC frame may be split across AVDTP
 * media packets (the spec frame length from the header governs the
 * split).  A tail whose header is present but whose expected length
 * runs past this payload - or a 1..3 byte partial header - is carried
 * in this decoder's reassembly buffer and prepended to the next
 * payload on the same link (counted in reassembled_frames when it
 * completes; no bad_header/raw entry while carried).  A carried tail
 * is flushed raw-only only at stream end: CLOSE/SUSPEND/ABORT,
 * SET_CONFIGURATION/RECONFIGURE, or a forward media-sequence gap
 * (see bt_classic_a2dp_media).  An invalid-header sync candidate at
 * the very end keeps the historical bad_header + raw-only delivery.
 * Returns the number of frames decoded to PCM. */
static int bt_sbc_split(bt_classic_link_t *L, const uint8_t *p, int len) {
    bt_sbc_dec_t *d = bt_sbc_dec_for(L);
    uint8_t buf[4096];
    int carried = d->reasm_len;
    int blen, off = 0, decoded = 0;
    if (carried + len > (int)sizeof(buf)) {  /* oversize: strand tail raw */
        bt_sbc_dec_flush_reasm(d);
        carried = 0;
        if (len > (int)sizeof(buf)) len = (int)sizeof(buf);
    }
    if (carried > 0) memcpy(buf, d->reasm, (size_t)carried);
    if (len > 0) memcpy(buf + carried, p, (size_t)len);
    blen = carried + len;
    d->reasm_len = 0;
    d->reasm_expected = 0;
    while (off < blen) {
        int rem = blen - off;
        int exp = (rem >= 4) ? bt_sbc_expected_len(buf + off, rem) : 0;
        int fl = (exp > 0 && exp <= rem) ? exp : 0;
        if (buf[off] == 0xAD) {
            bt_sbc_stats.msbc_drop++;
            off++;
            continue;
        }
        if (fl <= 0) {
            if (buf[off] == 0x9C && exp > 0) {
                /* Valid header, frame continues in a later packet. */
                if (rem > (int)sizeof(d->reasm))
                    rem = (int)sizeof(d->reasm);
                memcpy(d->reasm, buf + off, (size_t)rem);
                d->reasm_len = rem;
                d->reasm_expected = exp;
                break;
            }
            if (buf[off] == 0x9C && rem < 4) {
                /* Partial header at packet end: carry to next packet. */
                memcpy(d->reasm, buf + off, (size_t)rem);
                d->reasm_len = rem;
                d->reasm_expected = 0;
                break;
            }
            {
                int nxt = off + 1;
                while (nxt < blen && buf[nxt] != 0x9C && buf[nxt] != 0xAD)
                    nxt++;
                if (buf[off] == 0x9C) {
                    bt_sbc_stats.bad_header++;
                    if (nxt >= blen) {
                        if (blen - off >= 4)
                            bt_classic_sbc_push(buf + off, blen - off);
                        break;
                    }
                } else if (nxt >= blen) {
                    bt_sbc_stats.resync_skipped += (blen - off);
                    break;
                }
                bt_sbc_stats.resync_skipped += (nxt - off);
                off = nxt;
                continue;
            }
        }
        bt_classic_sbc_push(buf + off, fl);
        decoded += bt_sbc_decode(L, buf + off, fl);
        if (off < carried) bt_sbc_stats.reassembled_frames++;
        off += fl;
    }
    return decoded;
}
/* AVDTP media packet: 12-octet RTP-style header (V/P/X/CC | M/PT |
 * seq | timestamp | SSRC) + CSRC list when CC>0, then SBC frames.
 * The sequence number is read little-endian, matching this model's
 * fake-peer emitter (bt_classic_test_peer_media).  A forward jump
 * (lost packet(s)): any carried reassembly tail is stranded and
 * flushed raw-only, one concealed frame is synthesized (bt_sbc_plc),
 * and the new packet's payload is then parsed fresh (stream resync).
 * Duplicate/backward sequence numbers never drop the payload (some
 * test senders reuse a sequence number) and never trigger PLC; they
 * leave the expected-sequence baseline unchanged. */
static void bt_classic_a2dp_media(bt_classic_link_t *L,
                                  bt_classic_channel_t *ch,
                                  const uint8_t *pdu, int len) {
    (void)ch;
    if (len < 13) return;
    int cc = pdu[0] & 0x0F;
    if (pdu[0] & 0x10) return;  /* X=extension: unsupported, drop */
    int off = 12 + 4 * cc;
    if (off >= len) return;
    {
        bt_sbc_dec_t *d = bt_sbc_dec_for(L);
        uint16_t seq = (uint16_t)(pdu[2] | ((uint16_t)pdu[3] << 8));
        if (!d->rx_seq_valid) {
            d->rx_seq_valid = 1;
            d->rx_seq = seq;
        } else {
            uint16_t expect = (uint16_t)(d->rx_seq + 1);
            uint16_t fwd = (uint16_t)(seq - expect);
            if (seq == expect) {
                d->rx_seq = seq;
            } else if (fwd >= 1 && fwd <= 0x7FFF) {
                /* Forward gap: loss detected. */
                bt_sbc_dec_flush_reasm(d);
                bt_sbc_plc(d);
                d->rx_seq = seq;
            }
            /* duplicate/backward: payload still parsed below */
        }
    }
    (void)bt_sbc_split(L, pdu + off, len - off);
}

/* ---- HIDP (control PSM 0x11, interrupt PSM 0x13) ---- */
/* Minimal HIDP: header byte = (type<<4)|param. Control messages get a
 * HANDSHAKE(success=0x00) answer; interrupt DATA (type 0xA with param =
 * report type, or type 1) payloads land in the report ring. No HID
 * report-descriptor parsing (the SDP record carries an empty one). */
static void bt_classic_hidp(bt_classic_link_t *L, bt_classic_channel_t *ch,
                            const uint8_t *pdu, int len) {
    if (len < 1) return;
    uint8_t type = (uint8_t)(pdu[0] >> 4);
    if (ch->psm == 0x0011) {
        if (type == 0) return;  /* handshake: nothing to answer */
        if (len > 1) {
            bt_classic_hid_entry_t *e =
                &bt_classic_hid_ring[bt_classic_hid_head];
            int n = len - 1; if (n > 64) n = 64;
            e->len = (uint16_t)n;
            memcpy(e->data, pdu + 1, (size_t)n);
            bt_classic_hid_head =
                (bt_classic_hid_head + 1) % BT_CLASSIC_HID_RING;
            if (bt_classic_hid_count < BT_CLASSIC_HID_RING) {
                bt_classic_hid_count++;
            } else {
                bt_classic_hid_tail =
                    (bt_classic_hid_tail + 1) % BT_CLASSIC_HID_RING;
            }
        }
        uint8_t hs = 0x00;  /* HANDSHAKE, success */
        bt_classic_send_acl(L, ch->cid_guest, &hs, 1, 0);
        return;
    }
    /* Interrupt channel: DATA reports (header stripped into the ring). */
    if (type == 0x0A || type == 0x01) {
        if (len > 1) {
            bt_classic_hid_entry_t *e =
                &bt_classic_hid_ring[bt_classic_hid_head];
            int n = len - 1; if (n > 64) n = 64;
            e->len = (uint16_t)n;
            memcpy(e->data, pdu + 1, (size_t)n);
            bt_classic_hid_head =
                (bt_classic_hid_head + 1) % BT_CLASSIC_HID_RING;
            if (bt_classic_hid_count < BT_CLASSIC_HID_RING) {
                bt_classic_hid_count++;
            } else {
                bt_classic_hid_tail =
                    (bt_classic_hid_tail + 1) % BT_CLASSIC_HID_RING;
            }
        }
    }
}

/* ---- L2CAP BR signaling (CID 1) + data dispatch ---- */
static void bt_classic_sig_send(bt_classic_link_t *L, const uint8_t *pdu,
                                int len) {
    bt_classic_send_acl(L, 0x0001, pdu, len, 0);
}
static void bt_classic_sig_reject(bt_classic_link_t *L, uint8_t id) {
    uint8_t r[6];
    r[0] = 0x01; r[1] = id; r[2] = 2; r[3] = 0;
    r[4] = 0x00; r[5] = 0x00;  /* reason: command not understood */
    bt_classic_sig_send(L, r, 6);
}
/* Clamps for ERTM parameters we advertise/accept (see the sizing note
 * at BT_CLASSIC_ERTM_LOCAL_MTU). Defaults apply when a zero field was
 * configured through the test hook. */
static uint8_t bt_classic_ertm_clamp_win(int w) {
    if (w < 1) return BT_CLASSIC_ERTM_WIN_MAX;
    if (w > BT_CLASSIC_ERTM_WIN_MAX) return BT_CLASSIC_ERTM_WIN_MAX;
    return (uint8_t)w;
}
/* Retransmission/Flow Control TxWindow range is 1..32 (5.4). */
static uint8_t bt_classic_ertm_clamp_win32(int w) {
    if (w < 1) return 32;
    if (w > 32) return 32;
    return (uint8_t)w;
}
/* L2CAP Frame Check Sequence (Vol 3 Part A 3.3.5): generator
 * g(D) = D^16 + D^15 + D^2 + 1 (0x8005), LFSR initially 0x0000,
 * data shifted in LSB-first per octet, register then transmitted
 * LSB-first. No final XOR. Reflected-poly form (0xA001, init 0)
 * reproduces both spec examples: I-frame (len 14, CID 0x0040,
 * ctrl 0x0002, payload 00..09) -> 0x6138; RR (len 4, CID 0x0040,
 * ctrl 0x0101) -> 0x14D4. The FCS covers the Basic L2CAP header
 * (PDU Length + CID), Control, SDU Length and Information Payload.
 * NOTE the task text's "CRC-16-CCITT-like": CCITT (0x1021) is a
 * different polynomial — 3.3.5's examples only match 0x8005. */
static uint16_t bt_classic_l2cap_fcs16(const uint8_t *p, int len) {
    uint16_t crc = 0x0000;
    for (int i = 0; i < len; i++) {
        crc ^= p[i];
        for (int b = 0; b < 8; b++)
            crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0xA001)
                            : (uint16_t)(crc >> 1);
    }
    return crc;
}
/* Append the negotiated FCS (3.3.5) to a built numbered frame in
 * `fr` (flen octets, FCS not included) at the guest CID. `out` must
 * hold flen+2 octets. Returns total frame length (flen, or flen+2
 * with FCS present). No-FCS channels return flen unchanged, so the
 * pre-FCS wire format is byte-identical. The FCS is computed over
 * the 4-octet Basic L2CAP header (PDU Length incl. FCS + CID)
 * followed by the frame, exactly as 3.3.5 prescribes. */
static int bt_classic_frame_with_fcs(bt_classic_channel_t *ch,
                                     const uint8_t *fr, int flen,
                                     uint8_t *out) {
    if (!ch->fcs_present) {
        if (flen > 0) memcpy(out, fr, (size_t)flen);
        return flen;
    }
    uint8_t hdr[4];
    uint8_t cov[4 + 1028];
    /* PDU Length per §3.3.1/§3.3.5: Control (+ SDU Length) +
     * Information Payload + FCS, excluding the CID octets (the
     * §3.3.5 worked examples: I-frame len 14, RR len 4). The FCS
     * covers the Basic L2CAP header (that Length + CID), Control,
     * SDU Length and Information Payload as transmitted, exactly
     * the literal header bytes bt_classic_send_acl_raw emits now
     * that its length field uses the same spec convention. */
    uint16_t plen = (uint16_t)(flen + 2);
    hdr[0] = (uint8_t)(plen & 0xFF); hdr[1] = (uint8_t)(plen >> 8);
    hdr[2] = (uint8_t)(ch->cid_guest & 0xFF);
    hdr[3] = (uint8_t)(ch->cid_guest >> 8);
    if (flen < 0 || flen > 1024) return flen;  /* cannot happen: MPS<=512 */
    memcpy(cov, hdr, 4);
    if (flen > 0) memcpy(cov + 4, fr, (size_t)flen);
    uint16_t crc = bt_classic_l2cap_fcs16(cov, 4 + flen);
    if (flen > 0) memcpy(out, fr, (size_t)flen);
    out[flen] = (uint8_t)(crc & 0xFF);
    out[flen + 1] = (uint8_t)(crc >> 8);
    return flen + 2;
}
static uint16_t bt_classic_ertm_clamp_mps(int m) {
    if (m < 48) return 48;
    if (m > BT_CLASSIC_ERTM_MPS_MAX) return BT_CLASSIC_ERTM_MPS_MAX;
    return (uint16_t)m;
}
static uint16_t bt_classic_ertm_ticks_from_ms(uint16_t ms, uint16_t dflt) {
    uint32_t t;
    if (ms == 0) return dflt;  /* ACL-U requests carry 0 (§8.6.2.1) */
    t = ms / BT_CLASSIC_ERTM_TICK_MS;
    if (t < 1) t = 1;
    if (t > 6000) t = 6000;
    return (uint16_t)t;
}
/* Parsed Configure options (§5): MTU 0x01, Flush Timeout 0x02, QoS
 * 0x03, Retransmission-and-Flow-Control 0x04 (mode/window/max-transmit/
 * retx-timeout/monitor-timeout/MPS), FCS 0x05, Extended Flow Spec 0x06,
 * Extended Window Size 0x07. Unknown types < 0x80 refuse the whole
 * request (§5); types >= 0x80 are ignored. */
typedef struct {
    int has_mtu;
    uint16_t mtu;
    int has_rfc;
    int rfc_bad;
    uint8_t mode, win, maxtx;
    uint16_t retx_ms, mon_ms, mps;
    const uint8_t *rfc_opt;
    int rfc_opt_len;
    int has_fcs;
    uint8_t fcs;
    int has_extwin;
    uint16_t extwin;
    int unknown_low;
} bt_classic_cfg_opts_t;
static void bt_classic_l2cap_parse_opts(const uint8_t *opts, int olen,
                                        bt_classic_cfg_opts_t *o) {
    int p = 0;
    memset(o, 0, sizeof(*o));
    while (p + 1 < olen) {
        uint8_t type = opts[p];
        int l = opts[p + 1];
        const uint8_t *v = opts + p + 2;
        if (p + 2 + l > olen) break;
        switch (type) {
        case 0x01:
            if (l >= 2) { o->has_mtu = 1; o->mtu = (uint16_t)(v[0] | (v[1] << 8)); }
            break;
        case 0x04:
            o->has_rfc = 1;
            o->rfc_opt = opts + p;
            o->rfc_opt_len = 2 + l;
            if (l >= 9) {
                o->mode = v[0]; o->win = v[1]; o->maxtx = v[2];
                o->retx_ms = (uint16_t)(v[3] | (v[4] << 8));
                o->mon_ms = (uint16_t)(v[5] | (v[6] << 8));
                o->mps = (uint16_t)(v[7] | (v[8] << 8));
            } else {
                o->rfc_bad = 1;
            }
            break;
        case 0x05:
            if (l >= 1) { o->has_fcs = 1; o->fcs = v[0]; }
            break;
        case 0x07:
            if (l >= 2) {
                o->has_extwin = 1;
                o->extwin = (uint16_t)(v[0] | (v[1] << 8));
            }
            break;
        case 0x02: case 0x03: case 0x06:
            break;  /* known but unused by this responder */
        default:
            if (type < 0x80) o->unknown_low = 1;
            break;  /* >= 0x80: ignore the option */
        }
        p += 2 + l;
    }
}
/* Append our ERTM parameters as a Retransmission-and-Flow-Control
 * option (§5.4: mode 3 = Enhanced Retransmission). In a REQUEST the
 * timeout values are 0 per §8.6.2.1 (ACL-U); in a positive RESPONSE
 * they carry the values we will use. Returns the option length. */
static int bt_classic_ertm_write_rfc_opt(bt_classic_link_t *L,
                                         bt_classic_channel_t *ch,
                                         uint8_t *out, int in_response) {
    uint8_t win = bt_classic_ertm_clamp_win(L->ertm_window);
    uint8_t maxtx = L->ertm_max_transmit;
    uint16_t mps = bt_classic_ertm_clamp_mps(L->ertm_mps);
    uint16_t retx = in_response ? 2000 : 0;
    uint16_t mon = in_response ? 12000 : 0;
    (void)ch;
    out[0] = 0x04; out[1] = 9; out[2] = 3;  /* mode: ERTM */
    out[3] = win; out[4] = maxtx;
    out[5] = retx & 0xFF; out[6] = (retx >> 8) & 0xFF;
    out[7] = mon & 0xFF; out[8] = (mon >> 8) & 0xFF;
    out[9] = mps & 0xFF; out[10] = (mps >> 8) & 0xFF;
    return 11;
}
/* Generalized Retransmission-and-Flow-Control option writer for the
 * btlink2 modes. Mode 3 delegates to the original ERTM writer so
 * its bytes are unchanged. For modes 1/2 the advertised TxWindow
 * is clamped to the 1..32 range (5.4); for Streaming (4) the
 * TxWindow/MaxTransmit/timeout fields are reserved and sent as 0
 * (5.4). Timeouts in a REQUEST are 0 (ACL-U convention). */
static int bt_classic_write_rfc_opt_mode(bt_classic_link_t *L,
                                         bt_classic_channel_t *ch,
                                         uint8_t *out, int in_response,
                                         int mode) {
    uint8_t win, maxtx;
    uint16_t mps, retx, mon;
    if (mode == 3)
        return bt_classic_ertm_write_rfc_opt(L, ch, out, in_response);
    if (mode == 0) {
        /* Basic-mode proposal (§5.4 Table 5.2 mode 0x00; all other
         * parameters ignored for Basic): explicit RFC option so a
         * negative response unambiguously proposes Basic. */
        out[0] = 0x04; out[1] = 9; out[2] = 0;
        memset(out + 3, 0, 8);
        return 11;
    }
    if (L->l2mode_offer == mode) {
        win = L->l2mode_window;
        maxtx = L->l2mode_max_transmit;
        mps = L->l2mode_mps;
    } else {
        win = 32; maxtx = 16; mps = 512;
    }
    if (mode == 1 || mode == 2)
        win = bt_classic_ertm_clamp_win32(win);
    if (mode == 4) { win = 0; maxtx = 0; }
    mps = bt_classic_ertm_clamp_mps(mps);
    retx = (in_response && mode != 4) ? 2000 : 0;
    mon = (in_response && mode != 4) ? 12000 : 0;
    out[0] = 0x04; out[1] = 9; out[2] = (uint8_t)mode;
    out[3] = win; out[4] = maxtx;
    out[5] = retx & 0xFF; out[6] = (retx >> 8) & 0xFF;
    out[7] = mon & 0xFF; out[8] = (mon >> 8) & 0xFF;
    out[9] = mps & 0xFF; out[10] = (mps >> 8) & 0xFF;
    return 11;
}
/* §6.2.1 RTX timer: arm for an outgoing Configure Request and send
 * it. The PDU is saved verbatim so a retransmission reuses the same
 * identifier and options in the same state context (§6.2.1). */
static void bt_classic_rtx_arm(bt_classic_channel_t *ch,
                               const uint8_t *pdu, int len) {
    if (!pdu || len <= 0 || len > (int)sizeof(ch->rtx_pdu)) {
        ch->rtx_running = 0;
        return;
    }
    memcpy(ch->rtx_pdu, pdu, (size_t)len);
    ch->rtx_pdu_len = (uint16_t)len;
    ch->rtx_start = bt_classic_ertm_ticks;
    ch->rtx_interval = BT_CLASSIC_RTX_INIT_TICKS;
    ch->rtx_deadline = ch->rtx_start + ch->rtx_interval;
    ch->rtx_retries = 0;
    ch->rtx_running = 1;
}
static void bt_classic_send_cfg_req_rtx(bt_classic_link_t *L,
                                        bt_classic_channel_t *ch,
                                        const uint8_t *pdu, int len) {
    bt_classic_rtx_arm(ch, pdu, len);
    bt_classic_sig_send(L, pdu, len);
}
/* Our Configure Request for a channel. Basic channels keep the exact
 * pre-ERTM 12-octet MTU-only request; an ERTM-offering peer instead
 * sends MTU(2048) + RFC(mode=3) + FCS(No FCS) options. */
static void bt_classic_l2cap_send_config_req(bt_classic_link_t *L,
                                             bt_classic_channel_t *ch) {
    uint8_t id = L->next_sig_id++;
    if ((L->l2mode_offer >= 1 && L->l2mode_offer <= 2) ||
        L->l2mode_offer == 4) {
        /* btlink2 legacy-mode offer: MTU(2048) + RFC(mode) [+ FCS for
         * Streaming, the only legacy mode allowed the FCS option,
         * 5.5]. Retransmission/Flow Control omit FCS (mandatory on
         * the wire per 3.3.5, option not used there). */
        uint8_t r[4 + 4 + 4 + 11 + 3];
        int o = 8;
        int mode = L->l2mode_offer;
        r[0] = 0x04; r[1] = id; r[2] = 0; r[3] = 0;
        r[4] = ch->cid_guest & 0xFF; r[5] = (ch->cid_guest >> 8) & 0xFF;
        r[6] = 0; r[7] = 0;
        r[o++] = 1; r[o++] = 2;
        r[o++] = BT_CLASSIC_ERTM_LOCAL_MTU & 0xFF;
        r[o++] = (BT_CLASSIC_ERTM_LOCAL_MTU >> 8) & 0xFF;
        o += bt_classic_write_rfc_opt_mode(L, ch, r + o, 0, mode);
        if (mode == 4) {
            r[o++] = 5; r[o++] = 1;
            r[o++] = L->ertm_fcs ? 1 : 0;
            ch->us_fcs_seen = 1;
            ch->us_fcs_no = L->ertm_fcs ? 0 : 1;
        }
        r[2] = (uint8_t)((o - 4) & 0xFF); r[3] = (uint8_t)(((o - 4) >> 8) & 0xFF);
        ch->cfg_num_us_offered = 1;
        ch->cfg_num_us_accepted = 0;
        ch->l2mode_us = (uint8_t)mode;
        ch->win_from_guest = bt_classic_ertm_clamp_win32(L->l2mode_window);
        ch->maxtx_from_guest = L->l2mode_max_transmit;
        ch->mps_from_guest = bt_classic_ertm_clamp_mps(L->l2mode_mps);
        bt_classic_send_cfg_req_rtx(L, ch, r, o);
        return;
    }
    if (L->ertm_on) {
        uint8_t r[4 + 4 + 4 + 11 + 3];
        int o = 8;
        r[0] = 0x04; r[1] = id; r[2] = 22; r[3] = 0;
        r[4] = ch->cid_guest & 0xFF; r[5] = (ch->cid_guest >> 8) & 0xFF;
        r[6] = 0; r[7] = 0;                 /* flags */
        r[o++] = 1; r[o++] = 2;             /* MTU option */
        r[o++] = BT_CLASSIC_ERTM_LOCAL_MTU & 0xFF;
        r[o++] = (BT_CLASSIC_ERTM_LOCAL_MTU >> 8) & 0xFF;
        o += bt_classic_ertm_write_rfc_opt(L, ch, r + o, 0);
        /* FCS option: peer-registry value (0 = No FCS, default
         * byte-identical to the pre-FCS model; 1 = 16-bit FCS). */
        r[o++] = 5; r[o++] = 1; r[o++] = L->ertm_fcs ? 1 : 0;
        ch->cfg_ertm_us_offered = 1;
        ch->cfg_ertm_us_accepted = 0;
        ch->cfg_num_us_offered = 1;
        ch->cfg_num_us_accepted = 0;
        ch->l2mode_us = 3;
        ch->us_fcs_seen = 1;
        ch->us_fcs_no = L->ertm_fcs ? 0 : 1;
        ch->win_from_guest = bt_classic_ertm_clamp_win(L->ertm_window);
        ch->maxtx_from_guest = L->ertm_max_transmit;
        ch->mps_from_guest = bt_classic_ertm_clamp_mps(L->ertm_mps);
        bt_classic_send_cfg_req_rtx(L, ch, r, o);
        return;
    }
    {
        uint8_t r[12];
        r[0] = 0x04; r[1] = id; r[2] = 8; r[3] = 0;
        r[4] = ch->cid_guest & 0xFF; r[5] = (ch->cid_guest >> 8) & 0xFF;
        r[6] = 0; r[7] = 0;                 /* flags */
        r[8] = 1; r[9] = 2;                 /* MTU option */
        r[10] = BT_CLASSIC_LOCAL_MTU & 0xFF;
        r[11] = (BT_CLASSIC_LOCAL_MTU >> 8) & 0xFF;
        bt_classic_send_cfg_req_rtx(L, ch, r, 12);
    }
}
/* Defined with the ERTM engine below; used by the §5.4 dance. */
static void bt_classic_ertm_disconnect_channel(bt_classic_link_t *L,
                                               bt_classic_channel_t *ch);
/* §5.4 precedence (Core 5.4, Vol 3 Part A §5.4): "In state 1, Basic
 * L2CAP mode has the highest precedence... Enhanced Retransmission
 * mode has the second highest precedence... Streaming mode shall
 * have the next level of precedence after Enhanced Retransmission
 * mode." Modes 1/2 (Retransmission/Flow Control) are NOT ranked by
 * §5.4 — they are configured per-direction for backwards
 * compatibility with entities not supporting mode 3/4 — so the
 * dance ranks only {0,3,4}; rank 0 here means "not ranked". */
static int bt54_rank(int mode) {
    switch (mode) {
    case 0: return 3;  /* Basic */
    case 3: return 2;  /* Enhanced Retransmission */
    case 4: return 1;  /* Streaming */
    default: return 0;
    }
}
static int bt54_ranked(int mode) { return bt54_rank(mode) > 0; }
/* State-2 required mode for this peer (-1 = state 1, preferred):
 * ertm_only requires ERTM, l2mode_only requires its offered mode. */
static int bt54_required_mode(bt_classic_link_t *L) {
    if (L->ertm_only) return 3;
    if (L->l2mode_only) return L->l2mode_offer;
    return -1;
}
/* The mode this entity proposes/desires for the channel: the
 * current negotiated mode while OPEN (reconfiguration), else the
 * mode in our outstanding Configure Request (Basic when none). */
static int bt54_our_mode(bt_classic_link_t *L, bt_classic_channel_t *ch) {
    (void)L;
    if (ch->open || ch->cfg_reconf) return ch->l2mode;
    if (ch->cfg_num_us_offered) return ch->l2mode_us;
    return 0;
}
/* Second Configure Request proposing `mode` (ranked 0/3/4), §5.4
 * part 1 / §7.1.4 rule 4: the same options as the first request
 * with only the rejected mode option changed. Bytes for modes 3/4
 * are exactly the first-request ERTM/legacy-mode shapes (no ExtWin
 * option is added here — §5.7 Extended-field selection arrives via
 * the guest's Req/RSP ExtWin handling, and ext_ctrl is preserved
 * for modes 3/4 so a guest-direction ExtWin already applied this
 * round stands, §5.7 either-direction rule); mode 0 keeps
 * MTU(2048) and carries an explicit mode-0 RFC option, clearing
 * any Extended-field state (Basic has no control field). */
static void bt_classic_l2cap_send_config_req_mode(bt_classic_link_t *L,
                                                  bt_classic_channel_t *ch,
                                                  int mode) {
    uint8_t r[4 + 4 + 4 + 11 + 3];
    int o = 8;
    uint8_t id = L->next_sig_id++;
    ch->prec_req_id = id;
    r[0] = 0x04; r[1] = id; r[2] = 0; r[3] = 0;
    r[4] = ch->cid_guest & 0xFF; r[5] = (ch->cid_guest >> 8) & 0xFF;
    r[6] = 0; r[7] = 0;
    r[o++] = 1; r[o++] = 2;
    r[o++] = BT_CLASSIC_ERTM_LOCAL_MTU & 0xFF;
    r[o++] = (BT_CLASSIC_ERTM_LOCAL_MTU >> 8) & 0xFF;
    o += bt_classic_write_rfc_opt_mode(L, ch, r + o, 0, mode);
    if (mode == 3 || mode == 4) {
        r[o++] = 5; r[o++] = 1; r[o++] = L->ertm_fcs ? 1 : 0;
        ch->us_fcs_seen = 1;
        ch->us_fcs_no = L->ertm_fcs ? 0 : 1;
    } else {
        ch->us_fcs_seen = 0;
        ch->us_fcs_no = 0;
        ch->ext_ctrl = 0;  /* Basic: no Extended Control Field */
        ch->extwin_applied = 0;
        ch->extwin_guest = 0;
    }
    r[2] = (uint8_t)((o - 4) & 0xFF); r[3] = (uint8_t)(((o - 4) >> 8) & 0xFF);
    ch->cfg_ertm_us_offered = (mode == 3);
    ch->cfg_ertm_us_accepted = 0;
    ch->cfg_num_us_offered = 1;
    ch->cfg_num_us_accepted = 0;
    ch->cfg_us_done = 0;
    ch->l2mode_us = (uint8_t)mode;
    if (mode == 3) {
        ch->win_from_guest = bt_classic_ertm_clamp_win(L->ertm_window);
        ch->maxtx_from_guest = L->ertm_max_transmit;
        ch->mps_from_guest = bt_classic_ertm_clamp_mps(L->ertm_mps);
    } else if (mode == 4) {
        ch->win_from_guest = bt_classic_ertm_clamp_win32(L->l2mode_window);
        ch->maxtx_from_guest = L->l2mode_max_transmit;
        ch->mps_from_guest = bt_classic_ertm_clamp_mps(L->l2mode_mps);
    } else {
        ch->win_from_guest = 0;
        ch->maxtx_from_guest = 0;
        ch->mps_from_guest = 0;
    }
    bt_classic_send_cfg_req_rtx(L, ch, r, o);
}
/* §6.1.5 completion precondition, as observable in this model: no
 * pending (never-yet-transmitted) and no unacked in-window I-frames.
 * (Basic-mode channels hold no I-frames, so their outgoing SDUs are
 * complete as soon as the ACL packet is queued.) */
static int bt_classic_ch_outgoing_complete(bt_classic_channel_t *ch) {
    return ch->pend_count == 0 && ch->win_count == 0;
}
static void bt_classic_ch_maybe_open(bt_classic_link_t *L,
                                     bt_classic_channel_t *ch) {
    if (!ch->cfg_guest_done || !ch->cfg_us_done) return;
    /* §5.4 dance in progress: part 2 waits for the guest's second
     * Configure Request (§6.1.4 CONFIG substates); part 1 waits for
     * the guest's response to our second Request. Completion paths
     * clear prec_state before calling here. */
    if (ch->prec_state == 1 || ch->prec_state == 2) return;
    {
        /* btlink2: negotiated numbered mode requires both directions
         * to agree on the same Table 5.2 mode (5.4). The legacy
         * ertm fields are the mode-3 instance of the same check. */
        int negotiated = 0;
        if (ch->cfg_num_guest_ok && ch->cfg_num_us_accepted &&
            ch->l2mode_guest != 0 && ch->l2mode_guest == ch->l2mode_us)
            negotiated = ch->l2mode_guest;
        else if (ch->cfg_ertm_us_accepted && ch->cfg_ertm_guest_ok)
            negotiated = 3;
        if (!negotiated) {
            ch->ertm_active = 0;
            ch->l2mode = 0;
            ch->fcs_present = 0;
            ch->ext_ctrl = 0;  /* Basic fallback: no Extended field */
            if (L->ertm_only || L->l2mode_only) {
                ch->ertm_failed = 1;  /* required numbered mode not agreed */
                ch->open = 0;
            } else {
                ch->open = 1;         /* basic fallback (pre-ERTM behaviour) */
            }
            /* Configuration concluded (Basic): no dance may linger. */
            ch->cfg_reconf = 0;
            ch->prec_state = 0;
            return;
        }
        if (ch->l2mode != negotiated) {
            /* Fresh ERTM state (sequence numbers init to 0, §8.3). */
            ch->tx_next = 0;
            ch->tx_expected_ack = 0;
            ch->rx_expected = 0;
            ch->remote_busy = 0;
            ch->local_busy = 0;
            ch->rej_outstanding = 0;
            ch->tx_rej_pending = 0;
            ch->poll_outstanding = 0;
            ch->mon_poll_count = 0;
            ch->pend_head = ch->pend_tail = ch->pend_count = 0;
            ch->win_head = ch->win_count = 0;
            ch->rx_sdu_active = 0;
            ch->rx_sdu_len = ch->rx_sdu_have = 0;
            ch->retx_running = 0;
            ch->mon_running = 0;
            if (ch->retx_ticks == 0)
                ch->retx_ticks = BT_CLASSIC_ERTM_RETX_DEF_TICKS;
            if (ch->mon_ticks == 0)
                ch->mon_ticks = BT_CLASSIC_ERTM_MON_DEF_TICKS;
        }
        ch->l2mode = negotiated;
        ch->ertm_active = (negotiated == 3) ? 1 : 0;
        /* FCS decision (5.5/3.3.5): mandatory for modes 1/2;
         * otherwise present unless BOTH Configure Requests carried
         * FCS=0. An omitted FCS option on either side defaults to
         * present. */
        if (negotiated == 1 || negotiated == 2)
            ch->fcs_present = 1;
        else
            ch->fcs_present = !(ch->guest_fcs_seen && ch->guest_fcs_no &&
                                ch->us_fcs_seen && ch->us_fcs_no);
        ch->open = 1;
        /* Reconfiguration complete: OPEN again (§6.1.5). */
        ch->cfg_reconf = 0;
        ch->prec_state = 0;
    }
}
/* Fake peer initiates an L2CAP channel to the guest (guest is the
 * server for this PSM). Returns the channel or NULL. */
static bt_classic_channel_t *bt_classic_peer_connect_l2cap(
        bt_classic_link_t *L, uint16_t psm) {
    bt_classic_channel_t *ch = bt_classic_ch_alloc(L);
    if (!ch) return NULL;
    ch->psm = psm;
    ch->cid_us = L->next_cid++;
    uint8_t id = L->next_sig_id++;
    uint8_t r[8];
    r[0] = 0x02; r[1] = id; r[2] = 4; r[3] = 0;
    r[4] = psm & 0xFF; r[5] = (psm >> 8) & 0xFF;
    r[6] = ch->cid_us & 0xFF; r[7] = (ch->cid_us >> 8) & 0xFF;
    bt_classic_sig_send(L, r, 8);
    return ch;
}
static void bt_classic_l2cap_signaling(bt_classic_link_t *L,
                                       const uint8_t *pdu, int len) {
    if (len < 4) return;
    uint8_t code = pdu[0];
    uint8_t id = pdu[1];
    int slen = pdu[2] | ((int)pdu[3] << 8);
    const uint8_t *d = pdu + 4;
    int dlen = len - 4;
    if (slen > dlen) dlen = slen > len - 4 ? len - 4 : slen;
    if (dlen < 0) dlen = 0;
    switch (code) {
    case 0x02: { /* Connection Request: [PSM 2][SCID 2] */
        if (dlen < 4) { bt_classic_sig_reject(L, id); return; }
        uint16_t psm = (uint16_t)(d[0] | ((int)d[1] << 8));
        uint16_t scid = (uint16_t)(d[2] | ((int)d[3] << 8));
        bt_classic_channel_t *ch = bt_classic_ch_alloc(L);
        if (!ch) { bt_classic_sig_reject(L, id); return; }
        ch->psm = psm;
        ch->cid_us = L->next_cid++;
        ch->cid_guest = scid;
        uint8_t r[12];
        r[0] = 0x03; r[1] = id; r[2] = 8; r[3] = 0;
        r[4] = ch->cid_us & 0xFF; r[5] = (ch->cid_us >> 8) & 0xFF;   /* DCID */
        r[6] = scid & 0xFF; r[7] = (scid >> 8) & 0xFF;               /* SCID */
        r[8] = 0; r[9] = 0; r[10] = 0; r[11] = 0;  /* result/status ok */
        bt_classic_sig_send(L, r, 12);
        bt_classic_l2cap_send_config_req(L, ch);
        break;
    }
    case 0x03: { /* Connection Response to our request */
        if (dlen < 8) return;
        uint16_t dcid = (uint16_t)(d[0] | ((int)d[1] << 8));
        uint16_t scid = (uint16_t)(d[2] | ((int)d[3] << 8));
        uint16_t result = (uint16_t)(d[4] | ((int)d[5] << 8));
        bt_classic_channel_t *ch = bt_classic_ch_by_cid_us(L, scid);
        if (!ch) return;
        ch->cid_guest = dcid;
        if (result == 0) bt_classic_l2cap_send_config_req(L, ch);
        else memset(ch, 0, sizeof(*ch));
        break;
    }
    case 0x04: { /* Configure Request: [DCID 2][flags 2][options] */
        if (dlen < 4) return;
        uint16_t dcid = (uint16_t)(d[0] | ((int)d[1] << 8));
        bt_classic_channel_t *ch = bt_classic_ch_by_cid_us(L, dcid);
        if (!ch) return;
        /* §6.1.5 OPEN-state rows: an incoming Configure Request is
         * answered only after the outgoing SDU is completed from
         * the remote entity's view (all its PDUs reliably
         * transmitted and acknowledged). While our TX window still
         * holds unacked/pending I-frames, save the Request and
         * defer it (channel stays OPEN, data keeps flowing); it is
         * reprocessed verbatim by bt_classic_ch_cfg_defer_flush
         * once the window drains. A second Request arriving while
         * one is deferred is dropped (one-deep, documented). */
        if (ch->open && !bt_classic_ch_outgoing_complete(ch)) {
            if (!ch->cfg_defer_pending &&
                len <= (int)sizeof(ch->cfg_defer_pdu)) {
                memcpy(ch->cfg_defer_pdu, pdu, (size_t)len);
                ch->cfg_defer_len = (uint16_t)len;
                ch->cfg_defer_pending = 1;
            }
            break;
        }
        bt_classic_cfg_opts_t o;
        uint16_t result = 0;  /* 0 ok, 1 unacceptable, 3 unknown option */
        int guest_ertm = 0;
        int reject_extwin = 0;
        int extwin_apply = 0;
        int extwin_ext_apply = 0;   /* >63 ERTM value: Extended field */
        int extctrl_streaming = 0;  /* Streaming + ExtWin==0 (§5.7) */
        bt_classic_l2cap_parse_opts(d + 4, dlen - 4, &o);
        ch->mtu_guest = o.has_mtu ? o.mtu : 672;
        ch->guest_fcs_seen = o.has_fcs ? 1 : 0;
        ch->guest_fcs_no = (o.has_fcs && o.fcs == 0) ? 1 : 0;
        /* Extended Window Size (0x07, 5.7, non-negotiable option;
         * Table 5.7 values): ERTM valid 1..0x3FFF — values <=63 keep
         * the pre-existing Enhanced-field behaviour byte-identical,
         * values >63 switch BOTH directions to the Extended Control
         * Field (§3.3.2) and size our send window at the option
         * value (§5.7: a successfully configured option in either
         * direction puts Extended fields on all S/I-frames).
         * Streaming valid value is exactly 0, whose sole effect is
         * enabling the Extended Control Field; nonzero is invalid
         * there. Modes 1/2 use the Standard field with TxWindow
         * 1..32 (§5.4), so >63 stays rejected for them. Values
         * >0x3FFF are reserved — rejected with result=1 and the
         * option repeated, as before. ERTM ExtWin==0 (invalid per
         * Table 5.7) keeps the model's lenient <=63-era handling:
         * ignored, classical RFC window applies. The option is
         * ignored for Basic mode per 5.7. */
        if (o.has_extwin && o.has_rfc && o.mode != 0) {
            if (o.mode == 4) {
                if (o.extwin == 0)
                    extctrl_streaming = 1;
                else
                    reject_extwin = 1;
            } else if (o.mode == 3) {
                if (o.extwin > BT_CLASSIC_ERTM_EXT_WIN_MAX)
                    reject_extwin = 1;
                else if (o.extwin > 63)
                    extwin_ext_apply = o.extwin;
                else if (o.extwin >= 1)
                    extwin_apply = o.extwin;
            } else if (o.extwin > 63) {
                reject_extwin = 1;
            } else if (o.extwin >= 1) {
                extwin_apply = o.extwin;
            }
        }
        /* §5.4 mode-precedence dance (ranked modes 0/3/4 only):
         * record the guest's proposed mode, enforce the pending
         * dance's mismatch disconnects, and decide whether this
         * Request is a part-2 rejection (guest mode lower precedence
         * than our desired mode, or any mode != a state-2 required
         * mode) or a higher-precedence reconfiguration proposal
         * (part 1: accept, then send our own Request for that mode).
         * Requests with unacceptable parameters (including an ExtWin
         * rejection computed above) keep the existing rejection
         * bytes below (no dance); ExtWin >63 / Streaming==0
         * acceptance in the guest's direction is unaffected when
         * the dance accepts the Request. */
        int gmode_p = o.has_rfc ? o.mode : 0;
        int prec_reject = 0, prec_proposed = -1, prec_reconf_part1 = 0;
        int was_open_p = ch->open;
        int req_p = bt54_required_mode(L);
        int desired_p = (req_p >= 0) ? req_p : bt54_our_mode(L, ch);
        int prec_params_ok = !o.unknown_low && !o.rfc_bad &&
            !reject_extwin &&
            (gmode_p == 0 ||
             (gmode_p == 3 && L->ertm_on && o.win != 0 && o.mps != 0) ||
             (gmode_p == 4 && (L->supp_modes & (1u << 4)) && o.mps != 0));
        ch->prec_guest_req_mode = gmode_p;
        ch->prec_guest_req_valid = 1;
        if (ch->prec_state == 1 && gmode_p != ch->prec_mode) {
            /* Part 2: second Request without the proposed mode. */
            bt_classic_ertm_disconnect_channel(L, ch);
            break;
        }
        if (ch->prec_state == 2 && ch->prec_guest_rsp_valid &&
            gmode_p != ch->prec_guest_rsp_mode) {
            /* Part 1: Request mode != mode in the guest's negative
             * Configure Response. */
            bt_classic_ertm_disconnect_channel(L, ch);
            break;
        }
        if (ch->prec_state == 0 && prec_params_ok &&
            bt54_ranked(gmode_p) && gmode_p != desired_p) {
            if (req_p >= 0) {
                prec_reject = 1; prec_proposed = req_p;
            } else if (bt54_rank(gmode_p) < bt54_rank(desired_p)) {
                prec_reject = 1; prec_proposed = desired_p;
            } else if (was_open_p && bt54_ranked(ch->l2mode)) {
                prec_reconf_part1 = 1;
            }
            /* else: higher-precedence initial proposal — accept
             * normally below; the part-1 second Request is triggered
             * by the guest's negative Configure Response. */
        }
        if (prec_reject) {
            ch->prec_state = 1;
            ch->prec_mode = prec_proposed;
            if (was_open_p) {
                /* OPEN -> CONFIG (§6.1.5/§6.1.4): suspend data and
                 * require the dance to complete before reopening. */
                ch->cfg_reconf = 1;
                ch->open = 0;
                ch->cfg_us_done = 0;
                ch->cfg_num_us_accepted = 0;
                ch->cfg_ertm_us_accepted = 0;
            }
        }
        if (prec_reject) {
            result = 1;  /* §5.4 part 2 / state 2: propose prec_mode */
        } else if (o.unknown_low) {
            result = 3;  /* §5: unknown option type < 0x80 refuses all */
        } else if (o.rfc_bad) {
            result = 1;
        } else if (reject_extwin) {
            result = 1;
        } else if (o.has_rfc && o.mode == 3) {
            /* Guest requests Enhanced Retransmission (§5.4 mode 3). */
            if (!L->ertm_on || o.win == 0 || o.mps == 0) {
                result = 1;
            } else {
                guest_ertm = 1;
                ch->cfg_ertm_guest_ok = 1;
                ch->cfg_num_guest_ok = 1;
                ch->l2mode_guest = 3;
                ch->win_to_guest = bt_classic_ertm_clamp_win(o.win);
                ch->maxtx_to_guest = o.maxtx;
                ch->mps_to_guest = bt_classic_ertm_clamp_mps(o.mps);
                if (o.retx_ms)
                    ch->retx_ticks = bt_classic_ertm_ticks_from_ms(
                        o.retx_ms, BT_CLASSIC_ERTM_RETX_DEF_TICKS);
                if (o.mon_ms)
                    ch->mon_ticks = bt_classic_ertm_ticks_from_ms(
                        o.mon_ms, BT_CLASSIC_ERTM_MON_DEF_TICKS);
            }
        } else if (o.has_rfc && o.mode == 1) {
            /* Retransmission mode (8.4): Standard Control Field,
             * TxWindow 1..32, MaxTransmit nonzero (5.4), FCS
             * mandatory on the wire (3.3.5). */
            if (!(L->supp_modes & (1u << 1)) || o.win == 0 ||
                o.maxtx == 0 || o.mps == 0) {
                result = 1;
            } else {
                guest_ertm = 1;
                ch->cfg_num_guest_ok = 1;
                ch->l2mode_guest = 1;
                ch->win_to_guest = bt_classic_ertm_clamp_win32(o.win);
                ch->maxtx_to_guest = o.maxtx;
                ch->mps_to_guest = bt_classic_ertm_clamp_mps(o.mps);
                if (o.retx_ms)
                    ch->retx_ticks = bt_classic_ertm_ticks_from_ms(
                        o.retx_ms, BT_CLASSIC_ERTM_RETX_DEF_TICKS);
                if (o.mon_ms)
                    ch->mon_ticks = bt_classic_ertm_ticks_from_ms(
                        o.mon_ms, BT_CLASSIC_ERTM_MON_DEF_TICKS);
            }
        } else if (o.has_rfc && o.mode == 2) {
            /* Flow Control mode (8.5): Standard Control Field,
             * TxWindow 1..32, no retransmission, FCS mandatory. */
            if (!(L->supp_modes & (1u << 2)) || o.win == 0 ||
                o.mps == 0) {
                result = 1;
            } else {
                guest_ertm = 1;
                ch->cfg_num_guest_ok = 1;
                ch->l2mode_guest = 2;
                ch->win_to_guest = bt_classic_ertm_clamp_win32(o.win);
                ch->maxtx_to_guest = 0;  /* reserved/ignored in Flow Control */
                ch->mps_to_guest = bt_classic_ertm_clamp_mps(o.mps);
                if (o.retx_ms)
                    ch->retx_ticks = bt_classic_ertm_ticks_from_ms(
                        o.retx_ms, BT_CLASSIC_ERTM_RETX_DEF_TICKS);
                if (o.mon_ms)
                    ch->mon_ticks = bt_classic_ertm_ticks_from_ms(
                        o.mon_ms, BT_CLASSIC_ERTM_MON_DEF_TICKS);
            }
        } else if (o.has_rfc && o.mode == 4) {
            /* Streaming mode (8.7): Enhanced Control Field, no
             * acks/retransmission; TxWindow/MaxTransmit/timeouts are
             * reserved (5.4) and ignored. MPS still applies. */
            if (!(L->supp_modes & (1u << 4)) || o.mps == 0) {
                result = 1;
            } else {
                guest_ertm = 1;
                ch->cfg_num_guest_ok = 1;
                ch->l2mode_guest = 4;
                ch->win_to_guest = 0;
                ch->maxtx_to_guest = 0;
                ch->mps_to_guest = bt_classic_ertm_clamp_mps(o.mps);
            }
        } else if (o.has_rfc && o.mode != 0) {
            result = 1;  /* reserved mode values (5.4 Table 5.2) */
        } else if (L->ertm_only || L->l2mode_only) {
            result = 1;  /* required-mode peer refuses a basic offer */
        }
        if (result == 0 && guest_ertm && extwin_apply) {
            ch->win_to_guest = bt_classic_ertm_clamp_win(extwin_apply);
            ch->extwin_applied = 1;
            ch->extwin_guest = (uint16_t)extwin_apply;
        }
        if (result == 0 && guest_ertm && extwin_ext_apply) {
            /* §5.7: the option value replaces the RFC TxWindow for
             * our sending direction, and success in either direction
             * puts Extended Control Fields on all frames. */
            ch->win_to_guest = (uint16_t)extwin_ext_apply;
            ch->extwin_applied = 1;
            ch->extwin_guest = (uint16_t)extwin_ext_apply;
            ch->ext_ctrl = 1;
        }
        if (result == 0 && guest_ertm && extctrl_streaming)
            ch->ext_ctrl = 1;  /* Streaming + ExtWin==0 (§5.7) */
        {
            uint8_t r[64];
            int opos = 10;
            r[0] = 0x05; r[1] = id;
            r[4] = dcid & 0xFF; r[5] = (dcid >> 8) & 0xFF;   /* SCID */
            r[6] = 0; r[7] = 0;                              /* flags */
            r[8] = result & 0xFF; r[9] = (result >> 8) & 0xFF;
            if (result == 0) {
                ch->cfg_guest_done = 1;
                if (ch->prec_state == 1 && gmode_p == ch->prec_mode) {
                    /* Part-2 second Request accepted: dance complete
                     * for this direction. On reconfiguration the
                     * pre-existing our-direction agreement (old mode)
                     * stands, so restore cfg_us_done. */
                    ch->prec_state = 0;
                    if (ch->cfg_reconf) {
                        ch->cfg_us_done = 1;
                        ch->cfg_num_us_accepted = (ch->l2mode != 0);
                        ch->cfg_ertm_us_accepted = (ch->l2mode == 3);
                        ch->cfg_reconf = 0;
                    }
                }
                if (guest_ertm) {
                    /* Positive numbered-mode response: our MTU + RFC
                     * (+ FCS for ERTM/Streaming only, 5.5 — modes 1/2
                     * omit the option; their FCS is mandatory on the
                     * wire). The FCS response value is the effective
                     * channel decision from the two Requests (5.5):
                     * 0 only when both Requests carried FCS=0. */
                    int gmode = ch->l2mode_guest ? ch->l2mode_guest : 3;
                    r[opos++] = 1; r[opos++] = 2;
                    r[opos++] = BT_CLASSIC_ERTM_LOCAL_MTU & 0xFF;
                    r[opos++] = (BT_CLASSIC_ERTM_LOCAL_MTU >> 8) & 0xFF;
                    opos += bt_classic_write_rfc_opt_mode(L, ch, r + opos, 1, gmode);
                    if (gmode == 3 || gmode == 4) {
                        int fcs_rsp = (ch->guest_fcs_seen && ch->guest_fcs_no &&
                                       ch->us_fcs_seen && ch->us_fcs_no) ? 0 : 1;
                        r[opos++] = 5; r[opos++] = 1;
                        r[opos++] = (uint8_t)fcs_rsp;
                    }
                    /* Extended Window echo (§5.7) on the >63 ERTM and
                     * Streaming==0 paths only — the <=63 positive
                     * response stays byte-identical to the model this
                     * supersedes. */
                    if (extwin_ext_apply || extctrl_streaming) {
                        uint16_t ew = extwin_ext_apply
                            ? (uint16_t)extwin_ext_apply : 0;
                        r[opos++] = 7; r[opos++] = 2;
                        r[opos++] = (uint8_t)(ew & 0xFF);
                        r[opos++] = (uint8_t)(ew >> 8);
                    }
                } else if (dlen - 4 >= 4) {
                    /* Basic mode: unchanged MTU echo (byte-identical). */
                    r[opos++] = 1; r[opos++] = 2;
                    r[opos++] = BT_CLASSIC_LOCAL_MTU & 0xFF;
                    r[opos++] = (BT_CLASSIC_LOCAL_MTU >> 8) & 0xFF;
                } else {
                    /* Basic mode, no options: the pre-ERTM responder
                     * emitted the 2 trailing option-type bytes alone
                     * (12-octet PDU, data len 8); keep it identical. */
                    r[opos++] = 1; r[opos++] = 2;
                }
            } else {
                ch->cfg_guest_done = 0;
                ch->cfg_ertm_guest_ok = 0;
                ch->cfg_num_guest_ok = 0;
                /* Negative response repeats the offending option, or
                 * (basic offer on a required-mode peer) our required
                 * one. An Extended Window rejection also repeats the
                 * extwin option (5.7 result=unacceptable). */
                if (prec_reject && opos + 11 <= (int)sizeof(r)) {
                    /* §5.4 part 2: the negative response proposes
                     * our desired mode (mode-0 RFC option for Basic). */
                    opos += bt_classic_write_rfc_opt_mode(L, ch, r + opos, 1,
                                                          prec_proposed);
                } else if (result != 3 && o.has_rfc && o.rfc_opt &&
                    opos + o.rfc_opt_len <= (int)sizeof(r)) {
                    memcpy(r + opos, o.rfc_opt, (size_t)o.rfc_opt_len);
                    opos += o.rfc_opt_len;
                } else if (result != 3 && (L->ertm_on || L->l2mode_offer) &&
                           opos + 11 <= (int)sizeof(r)) {
                    int omode = L->ertm_on ? 3 : L->l2mode_offer;
                    opos += bt_classic_write_rfc_opt_mode(L, ch, r + opos, 1, omode);
                }
                if (result != 3 && reject_extwin &&
                    opos + 4 <= (int)sizeof(r)) {
                    r[opos++] = 7; r[opos++] = 2;
                    r[opos++] = (uint8_t)(o.extwin & 0xFF);
                    r[opos++] = (uint8_t)(o.extwin >> 8);
                }
            }
            r[2] = (opos - 4) & 0xFF; r[3] = ((opos - 4) >> 8) & 0xFF;
            bt_classic_sig_send(L, r, opos);
        }
        if (prec_reconf_part1 && result == 0) {
            /* Higher-precedence reconfiguration proposal accepted
             * for the guest's direction; reconfigure ours with a
             * Configure Request for the same mode and stay in CONFIG
             * until the guest responds (§7.1 two-phase reconfig). */
            ch->cfg_reconf = 1;
            ch->open = 0;
            ch->prec_guest_rsp_valid = 0;
            bt_classic_l2cap_send_config_req_mode(L, ch, gmode_p);
            ch->prec_state = 2;
            ch->prec_mode = gmode_p;
        }
        bt_classic_ch_maybe_open(L, ch);
        break;
    }
    case 0x05: { /* Configure Response: [SCID 2][flags 2][result 2][opts] */
        if (dlen < 6) return;
        uint16_t scid = (uint16_t)(d[0] | ((int)d[1] << 8));
        uint16_t result = (uint16_t)(d[4] | ((int)d[5] << 8));
        bt_classic_channel_t *ch = bt_classic_ch_by_cid_us(L, scid);
        if (!ch) return;
        /* §6.2.1: the RTX timer is disabled when the response to
         * our Configure Request is received (any result). */
        ch->rtx_running = 0;
        if (result != 0) {
            /* §5.4 negative-response handling. The mode proposed in
             * the guest's negative RSP RFC option is remembered for
             * the part-1 mismatch rule. */
            bt_classic_cfg_opts_t no;
            int rsp_mode;
            bt_classic_l2cap_parse_opts(d + 6, dlen > 6 ? dlen - 6 : 0, &no);
            rsp_mode = no.has_rfc ? no.mode : -1;
            if (no.has_rfc) {
                ch->prec_guest_rsp_mode = rsp_mode;
                ch->prec_guest_rsp_valid = 1;
            }
            if (ch->prec_state == 1) {
                /* Part 2: negative RSP after our proposing rejection
                 * -> disconnect (§5.4). */
                bt_classic_ertm_disconnect_channel(L, ch);
                break;
            }
            if (ch->prec_state == 2) {
                /* Negative RSP to our second Request: the
                 * precedence-selected mode was refused, leaving no
                 * further ranked candidate -> disconnect (failure
                 * rule; cf. §7.1.4 bounded negotiation). A negative
                 * RSP to the superseded first Request is ignored. */
                if (id == ch->prec_req_id)
                    bt_classic_ertm_disconnect_channel(L, ch);
                break;
            }
            if (!ch->open && !ch->cfg_reconf && ch->cfg_num_us_offered &&
                rsp_mode >= 0 && bt54_ranked(rsp_mode) &&
                rsp_mode != ch->l2mode_us &&
                bt54_rank(rsp_mode) > bt54_rank(ch->l2mode_us) &&
                bt54_required_mode(L) < 0 &&
                (rsp_mode == 0 ||
                 (rsp_mode == 3 && L->ertm_on) ||
                 (rsp_mode == 4 && (L->supp_modes & (1u << 4))))) {
                /* Part 1: the guest proposes a higher-precedence
                 * mode. Its mode must match its Configure Request
                 * mode (when already seen) or we disconnect. */
                if (ch->prec_guest_req_valid &&
                    ch->prec_guest_req_mode != rsp_mode) {
                    bt_classic_ertm_disconnect_channel(L, ch);
                    break;
                }
                bt_classic_l2cap_send_config_req_mode(L, ch, rsp_mode);
                ch->prec_state = 2;
                ch->prec_mode = rsp_mode;
                break;
            }
            /* else: legacy negative handling below. */
        }
        if (result == 0) {
            bt_classic_cfg_opts_t o;
            bt_classic_l2cap_parse_opts(d + 6, dlen > 6 ? dlen - 6 : 0, &o);
            if (ch->cfg_num_us_offered &&
                (!o.has_rfc || o.mode == ch->l2mode_us)) {
                ch->cfg_num_us_accepted = 1;
                if (ch->l2mode_us == 3) ch->cfg_ertm_us_accepted = 1;
                if (o.has_rfc) {
                    /* RSP timeouts are the guest's timer values (§5.4);
                     * zero fields (ACL-U REQUEST convention) keep ours. */
                    if (o.retx_ms)
                        ch->retx_ticks = bt_classic_ertm_ticks_from_ms(
                            o.retx_ms, BT_CLASSIC_ERTM_RETX_DEF_TICKS);
                    if (o.mon_ms)
                        ch->mon_ticks = bt_classic_ertm_ticks_from_ms(
                            o.mon_ms, BT_CLASSIC_ERTM_MON_DEF_TICKS);
                }
                /* An ExtWin >63 carried in the guest's positive RSP
                 * configures the option in this direction (§5.7):
                 * Extended fields on all frames, window ours to use.
                 * (<=63 in RSP keeps the existing lenient ignore.) */
                if (o.has_extwin && o.extwin > 63 &&
                    o.extwin <= BT_CLASSIC_ERTM_EXT_WIN_MAX &&
                    (ch->l2mode_us == 3 || ch->l2mode_guest == 3)) {
                    ch->win_to_guest = o.extwin;
                    ch->extwin_applied = 1;
                    ch->extwin_guest = o.extwin;
                    ch->ext_ctrl = 1;
                }
                if (o.has_extwin && o.extwin == 0 &&
                    (ch->l2mode_us == 4 || ch->l2mode_guest == 4))
                    ch->ext_ctrl = 1;  /* Streaming enable (§5.7) */
            } else {
                ch->cfg_ertm_us_accepted = 0;
                ch->cfg_num_us_accepted = 0;
            }
            if (ch->prec_state == 2 && id == ch->prec_req_id)
                ch->prec_state = 0;  /* part-1 second Request accepted */
            ch->cfg_us_done = 1;
            bt_classic_ch_maybe_open(L, ch);
        } else if (ch->cfg_num_us_offered && !L->ertm_only &&
                   !L->l2mode_only) {
            /* Our numbered-mode offer refused by a peer that does
             * not require it: the channel may still open in basic
             * mode (legacy path). */
            ch->cfg_ertm_us_offered = 0;
            ch->cfg_ertm_us_accepted = 0;
            ch->cfg_num_us_offered = 0;
            ch->cfg_num_us_accepted = 0;
            ch->cfg_us_done = 1;
            bt_classic_ch_maybe_open(L, ch);
        } else if (L->ertm_only || L->l2mode_only) {
            ch->cfg_ertm_us_accepted = 0;
            ch->cfg_num_us_accepted = 0;
            ch->ertm_failed = 1;
        }
        break;
    }
    case 0x06: { /* Disconnect Request: [DCID 2][SCID 2] */
        if (dlen < 4) return;
        uint16_t dcid = (uint16_t)(d[0] | ((int)d[1] << 8));
        uint16_t scid = (uint16_t)(d[2] | ((int)d[3] << 8));
        uint8_t r[8];
        r[0] = 0x07; r[1] = id; r[2] = 4; r[3] = 0;
        r[4] = dcid & 0xFF; r[5] = (dcid >> 8) & 0xFF;
        r[6] = scid & 0xFF; r[7] = (scid >> 8) & 0xFF;
        bt_classic_sig_send(L, r, 8);
        bt_classic_channel_t *ch = bt_classic_ch_by_cid_us(L, dcid);
        if (ch) {
            if (ch->psm == 0x0019) L->a2dp_streaming = 0;
            if (ch->psm == 0x0003) memset(L->rfcomm_open, 0,
                                          sizeof(L->rfcomm_open));
            memset(ch, 0, sizeof(*ch));
        }
        break;
    }
    case 0x08: { /* Echo Request -> Echo Response (verbatim data) */
        uint8_t r[4 + 256];
        int n = dlen > 256 ? 256 : dlen;
        r[0] = 0x09; r[1] = id;
        r[2] = n & 0xFF; r[3] = (n >> 8) & 0xFF;
        if (n > 0) memcpy(r + 4, d, (size_t)n);
        bt_classic_sig_send(L, r, 4 + n);
        break;
    }
    case 0x0A: { /* Information Request: [type 2] */
        if (dlen < 2) return;
        uint16_t itype = (uint16_t)(d[0] | ((int)d[1] << 8));
        int dl = (itype == 2) ? 8 : 4;
        uint16_t result = (itype == 1 || itype == 2) ? 0 : 1;
        uint8_t r[4 + 4 + 8];
        r[0] = 0x0B; r[1] = id;
        r[2] = (4 + (result == 0 ? dl : 0)) & 0xFF;
        r[3] = ((4 + (result == 0 ? dl : 0)) >> 8) & 0xFF;
        r[4] = itype & 0xFF; r[5] = (itype >> 8) & 0xFF;
        r[6] = result & 0xFF; r[7] = (result >> 8) & 0xFF;
        memset(r + 8, 0, (size_t)(result == 0 ? dl : 0));
        if (result == 0 && itype == 2 && L->supp_modes) {
            /* Extended Features Mask (4.12): octet0 bit0 = Flow
             * Control, bit1 = Retransmission, bit3 = Enhanced
             * Retransmission, bit4 = Streaming, bit5 = FCS Option,
             * octet1 bit0 = Extended Window Size (§5.7). Bits are
             * set only for modes this peer supports (the ERTM-only
             * octet0 is exactly the historical 0x28). The Extended
             * Window bit is advertised with ERTM support now that
             * the Extended Control Field is implemented; <=63
             * option values keep the prior Enhanced-field handling
             * byte-identical on the wire. */
            uint8_t m = 0;
            if (L->supp_modes & (1u << 2)) m |= 0x01;
            if (L->supp_modes & (1u << 1)) m |= 0x02;
            if (L->supp_modes & (1u << 3)) m |= 0x08;
            if (L->supp_modes & (1u << 4)) m |= 0x10;
            if ((L->supp_modes & (1u << 3)) || (L->supp_modes & (1u << 4)))
                m |= 0x20;
            r[8] = m;
            if (L->supp_modes & (1u << 3)) r[9] = 0x01;  /* ExtWin bit */
        }
        bt_classic_sig_send(L, r, 8 + (result == 0 ? dl : 0));
        break;
    }
    default:
        bt_classic_sig_reject(L, id);
        break;
    }
}
/* §6.1.5: reprocess a deferred OPEN-state Configure Request once
 * the outgoing SDU has completed (window drained). Clears the
 * deferral before re-entering the signaling handler so the
 * reprocessed Request takes the normal CONFIG-entry paths. */
static void bt_classic_ch_cfg_defer_flush(bt_classic_link_t *L,
                                          bt_classic_channel_t *ch) {
    uint8_t pdu[256];
    int len;
    if (!ch->in_use || !ch->cfg_defer_pending) return;
    if (!bt_classic_ch_outgoing_complete(ch)) return;
    len = ch->cfg_defer_len;
    if (len <= 0 || len > (int)sizeof(pdu)) {
        ch->cfg_defer_pending = 0;
        ch->cfg_defer_len = 0;
        return;
    }
    memcpy(pdu, ch->cfg_defer_pdu, (size_t)len);
    ch->cfg_defer_pending = 0;
    ch->cfg_defer_len = 0;
    bt_classic_l2cap_signaling(L, pdu, len);
}
static void bt_classic_l2cap_data(bt_classic_link_t *L,
                                  bt_classic_channel_t *ch,
                                  const uint8_t *pdu, int len) {
    switch (ch->psm) {
    case 0x0001: bt_classic_sdp_handle(L, ch, pdu, len); break;
    case 0x0003: bt_classic_rfcomm_handle(L, ch, pdu, len); break;
    case 0x0019: bt_classic_a2dp_sig(L, ch, pdu, len); break;
    case 0x001B: bt_classic_a2dp_media(L, ch, pdu, len); break;
    case 0x0011:
    case 0x0013: bt_classic_hidp(L, ch, pdu, len); break;
    default: break;  /* unknown PSM: channel exists, payload dropped */
    }
}

/* ================= L2CAP Enhanced Retransmission Mode (§8.6) =========
 * Enhanced Control Field (§3.3.2), 2 octets little-endian:
 *   I-frame: bit0=0, bits6-1 TxSeq, bit7 F, bits13-8 ReqSeq,
 *            bits15-14 SAR (0 unsegmented, 1 start, 2 end, 3 cont);
 *            an SAR=start frame carries the 2-octet SDU Length field
 *            after the control field (§3.3.3).
 *   S-frame: bit0=1, bits3-2 S (0 RR, 1 REJ, 2 RNR, 3 SREJ), bit4 P,
 *            bit7 F, bits13-8 ReqSeq.
 * The sender retains unacked I-frames in the TX window (go-back-N:
 * REJ and the retransmission timer resend from ExpectedAckSeq; SREJ
 * resends only the named frame) and never exceeds the peer's
 * advertised TxWindow. The receiver delivers only in-order segments,
 * reassembles segmented SDUs, REJs on a sequence gap, and discards
 * (then RR-acks) duplicates. RNR from the peer stops NEW I-frames;
 * RR clears it (an RR with P=1 also clears a busy state we reported
 * with RNR, §8.6.1.1). Exceeding MaxTransmit on a retransmission
 * disconnects the channel with a Disconnect Request (§5.4).
 * Timing model: timers are poll-tick counters, not wall clock. One
 * tick is taken per cyw43_bt_hci_poll() invocation (the runner calls
 * it on every H2B_IN write and per execution step), modelled as
 * BT_CLASSIC_ERTM_TICK_MS=10 ms; bt_classic_test_ertm_tick() advances
 * the same counter deterministically in tests. Negotiated timeouts
 * of 0 (the ACL-U REQUEST convention, §8.6.2.1) use the spec
 * defaults of 2000 ms retransmission / 12000 ms monitor.
 * Extended Control Fields (§3.3.2) are implemented for the >63
 * Extended Window Size paths (and Streaming ExtWin==0): 14-bit
 * TxSeq/ReqSeq, 4-octet S/I control fields, all sharing this engine
 * via bt_classic_seq_mask(). §5.4 mode precedence (state 1:
 * Basic > ERTM > Streaming; state 2: the required mode) is
 * implemented for the ranked modes {0,3,4} at initial
 * configuration and on OPEN->CONFIG reconfiguration: part-2
 * negative responses proposing our desired mode, part-1 second
 * Configure Requests adopting the guest's proposed mode, and the
 * mismatch/negative-response disconnect rules (see the prec_state
 * notes on bt_classic_channel_t). Modes 1/2 are directional legacy
 * modes §5.4 does not rank; they keep the pre-existing handling.
 * Deferred, documented: S-frame retransmission beyond the monitor
 * poll. Modelled: the §6.1.5 outgoing-SDU completion precondition
 * for OPEN->CONFIG (an incoming Configure Request is deferred,
 * channel staying OPEN, until our TX window drains — see
 * cfg_defer_* on bt_classic_channel_t) and the §6.2.1 RTX timer
 * (our Configure Requests are retransmitted verbatim with doubled
 * intervals and the channel is disconnected after the retry budget
 * / 60 s total bound — see bt_classic_rtx_arm).
 * Retransmission-mode idle MonitorTimer RR S-frames
 * (§8.4.1/§8.4.4) ARE generated by bt_classic_ertm_tick_all().
 * The 16-bit FCS (3.3.5) is implemented per 5.5 above; modes 1/2
 * share this engine with the Standard Control Field (bit7=R),
 * mode 2 replacing retransmission with drop-oldest on timer expiry
 * (8.5.5) and mode 4 bypassing retention/acks entirely (8.7). */
static void bt_classic_ertm_disconnect_channel(bt_classic_link_t *L,
                                               bt_classic_channel_t *ch) {
    uint8_t r[8];
    r[0] = 0x06; r[1] = L->next_sig_id++; r[2] = 4; r[3] = 0;
    r[4] = ch->cid_guest & 0xFF; r[5] = (ch->cid_guest >> 8) & 0xFF;
    r[6] = ch->cid_us & 0xFF; r[7] = (ch->cid_us >> 8) & 0xFF;
    bt_classic_sig_send(L, r, 8);
    memset(ch, 0, sizeof(*ch));
}
static void bt_classic_ertm_arm_retx(bt_classic_channel_t *ch) {
    ch->retx_running = 1;
    ch->retx_deadline = bt_classic_ertm_ticks +
        (ch->retx_ticks ? ch->retx_ticks : BT_CLASSIC_ERTM_RETX_DEF_TICKS);
}
/* Numbered-engine activity (modes 1-4; ertm_active is mode 3). */
static int bt_classic_ch_numbered(bt_classic_channel_t *ch) {
    return ch->l2mode >= 1 && ch->l2mode <= 4;
}
/* Sequence-number modulus mask: 6-bit Enhanced/Standard fields
 * (mod 64) or the 14-bit Extended Control Field (mod 16384, §3.3.2
 * Fig. 3.6/3.9: TxSeq bits 31:18, ReqSeq bits 15:2). All sequence
 * arithmetic goes through this so the two formats share one engine. */
static uint16_t bt_classic_seq_mask(bt_classic_channel_t *ch) {
    return ch->ext_ctrl ? (uint16_t)0x3FFF : (uint16_t)0x3F;
}
static uint16_t bt_classic_seq_next(bt_classic_channel_t *ch,
                                    uint16_t seq) {
    return (uint16_t)((seq + 1) & bt_classic_seq_mask(ch));
}
static void bt_classic_ertm_send_sframe(bt_classic_link_t *L,
                                        bt_classic_channel_t *ch,
                                        uint8_t func, uint8_t poll,
                                        uint8_t final) {
    uint8_t p[4 + 4];
    int flen;
    int clen = 2;
    if (ch->l2mode == 4) return;  /* Streaming: S-frames shall not be used (8.7) */
    if (ch->l2mode == 1 || ch->l2mode == 2) {
        /* Standard Control Field (3.3.2): bit7 = R (Retransmission
         * Disable), bit4 reserved (no Poll). Mode 2: R always 0 and
         * only RR is emitted (8.5); mode 1: RR/REJ with R=local_busy. */
        uint8_t rbit = (ch->l2mode == 1 && ch->local_busy) ? 1 : 0;
        p[0] = (uint8_t)(0x01 | ((func & 3) << 2) | (rbit << 7));
        poll = 0; final = 0;
        p[1] = (uint8_t)(ch->rx_expected & 0x3F);
    } else if (ch->ext_ctrl) {
        /* Extended Control Field S-frame (§3.3.2 Fig. 3.9, LE32):
         * bit0 type=1, bit1 F, bits15:2 ReqSeq, bits17:16 S,
         * bit18 P, bits31:19 reserved. */
        uint32_t c = 1u | ((uint32_t)(final & 1) << 1) |
                     ((uint32_t)(ch->rx_expected & 0x3FFF) << 2) |
                     ((uint32_t)(func & 3) << 16) |
                     ((uint32_t)(poll & 1) << 18);
        p[0] = (uint8_t)(c & 0xFF); p[1] = (uint8_t)((c >> 8) & 0xFF);
        p[2] = (uint8_t)((c >> 16) & 0xFF); p[3] = (uint8_t)((c >> 24) & 0xFF);
        clen = 4;
    } else {
        p[0] = (uint8_t)(0x01 | ((func & 3) << 2) | ((poll & 1) << 4) |
                         ((final & 1) << 7));
        p[1] = (uint8_t)(ch->rx_expected & 0x3F);
    }
    flen = bt_classic_frame_with_fcs(ch, p, clen, p);
    bt_classic_send_acl_raw(L, ch->cid_guest, p, flen, 1, 0);
    if (poll && !final) {
        ch->poll_outstanding = 1;
        ch->mon_poll_count++;
        ch->mon_running = 1;
        ch->mon_deadline = bt_classic_ertm_ticks +
            (ch->mon_ticks ? ch->mon_ticks : BT_CLASSIC_ERTM_MON_DEF_TICKS);
    }
    if (ch->l2mode == 1 && ch->mon_running) {
        /* §8.4.4/§8.4.3: an S-frame sent while the MonitorTimer is
         * active restarts it (acks also count as peer-alive signals). */
        ch->mon_deadline = bt_classic_ertm_ticks +
            (ch->mon_ticks ? ch->mon_ticks : BT_CLASSIC_ERTM_MON_DEF_TICKS);
    }
}
static void bt_classic_ertm_send_iframe(bt_classic_link_t *L,
                                        bt_classic_channel_t *ch,
                                        bt_classic_ertm_frame_t *f,
                                        uint8_t final) {
    uint8_t p[6 + BT_CLASSIC_ERTM_MPS_MAX + 2];
    /* Bit 7: F (Enhanced, mode 3), always 0 (Streaming, 8.7), or
     * R = local busy (Standard, modes 1/2 — mode 2 always R=0, 8.5).
     * ReqSeq: ExpectedTxSeq, except Streaming where 8.7.1 sets 0.
     * Extended (§3.3.2 Fig. 3.6, LE32): bit0=0, bit1 F (mode 3;
     * Streaming F=0), bits15:2 ReqSeq, bits17:16 SAR, bits31:18 TxSeq. */
    uint8_t bit7 = (ch->l2mode == 1) ? (ch->local_busy ? 1 : 0)
                 : (ch->l2mode == 2 || ch->l2mode == 4) ? 0
                 : (uint8_t)(final & 1);
    uint16_t reqseq = (ch->l2mode == 4) ? 0
                      : (uint16_t)(ch->rx_expected &
                                   bt_classic_seq_mask(ch));
    uint16_t txseq = (uint16_t)(f->txseq & bt_classic_seq_mask(ch));
    int o = 0;
    if (ch->ext_ctrl) {
        uint32_t c = ((uint32_t)txseq << 18) |
                     ((uint32_t)(f->sar & 3) << 16) |
                     ((uint32_t)reqseq << 2) |
                     ((uint32_t)bit7 << 1);
        p[o++] = (uint8_t)(c & 0xFF); p[o++] = (uint8_t)((c >> 8) & 0xFF);
        p[o++] = (uint8_t)((c >> 16) & 0xFF); p[o++] = (uint8_t)((c >> 24) & 0xFF);
    } else {
        uint16_t ctrl = (uint16_t)(((txseq & 0x3F) << 1) |
                                   ((uint16_t)bit7 << 7) |
                                   ((reqseq & 0x3F) << 8) |
                                   ((f->sar & 3) << 14));
        p[o++] = ctrl & 0xFF; p[o++] = (ctrl >> 8) & 0xFF;
    }
    if (f->sar == 1) {  /* SDU Length field (§3.3.3) */
        p[o++] = f->sdu_len & 0xFF; p[o++] = (f->sdu_len >> 8) & 0xFF;
    }
    if (f->len > 0) memcpy(p + o, f->data, f->len);
    o += f->len;
    o = bt_classic_frame_with_fcs(ch, p, o, p);
    bt_classic_send_acl_raw(L, ch->cid_guest, p, o, 1, f->relay);
}
/* Advance ExpectedAckSeq per a received ReqSeq (§8.3.1.3): valid iff
 * ExpectedAckSeq <= ReqSeq <= NextTxSeq (mod 64 Enhanced / mod 16384
 * Extended); out-of-range acks are ignored (documented leniency). */
static void bt_classic_ertm_update_ack(bt_classic_link_t *L,
                                       bt_classic_channel_t *ch,
                                       uint16_t reqseq) {
    uint16_t mask = bt_classic_seq_mask(ch);
    int outstanding = (int)((ch->tx_next - ch->tx_expected_ack) & mask);
    int diff = (int)(((reqseq & mask) - ch->tx_expected_ack) & mask);
    if (diff > outstanding) return;
    while (diff > 0 && ch->win_count > 0) {
        ch->win[ch->win_head].valid = 0;
        ch->win_head = (ch->win_head + 1) % BT_CLASSIC_ERTM_WIN_RING;
        ch->win_count--;
        diff--;
    }
    ch->tx_expected_ack = (uint16_t)(reqseq & mask);
    if (ch->win_count == 0) ch->retx_running = 0;
    /* §6.1.5: an ack that drains the window may release a deferred
     * OPEN-state Configure Request. */
    bt_classic_ch_cfg_defer_flush(L, ch);
}
/* Retransmit one retained frame. Returns 0 when MaxTransmit forced a
 * channel disconnect (the channel has been cleared by the callee). */
static int bt_classic_ertm_retransmit_frame(bt_classic_link_t *L,
                                            bt_classic_channel_t *ch,
                                            bt_classic_ertm_frame_t *f,
                                            uint8_t final) {
    if (ch->maxtx_to_guest > 0 && f->tx_count >= ch->maxtx_to_guest) {
        bt_classic_ertm_disconnect_channel(L, ch);
        return 0;
    }
    f->tx_count++;
    bt_classic_ertm_send_iframe(L, ch, f, final);
    bt_classic_ertm_arm_retx(ch);
    return 1;
}
static int bt_classic_ertm_retransmit_window(bt_classic_link_t *L,
                                             bt_classic_channel_t *ch,
                                             uint8_t final_first) {
    if (ch->remote_busy) { ch->tx_rej_pending = 1; return 1; }
    for (int i = 0; i < ch->win_count; i++) {
        bt_classic_ertm_frame_t *f =
            &ch->win[(ch->win_head + i) % BT_CLASSIC_ERTM_WIN_RING];
        if (!bt_classic_ertm_retransmit_frame(L, ch, f,
                                              i == 0 ? final_first : 0))
            return 0;
    }
    return 1;
}
static void bt_classic_ertm_tx_process(bt_classic_link_t *L,
                                       bt_classic_channel_t *ch) {
    if (!ch->open || !bt_classic_ch_numbered(ch) || ch->l2mode == 4 ||
        ch->remote_busy) return;
    if (ch->tx_rej_pending && ch->win_count > 0) {
        ch->tx_rej_pending = 0;
        if (!bt_classic_ertm_retransmit_window(L, ch, 0)) return;
    }
    /* In-flight retention is ring-bounded: a negotiated window above
     * the ring capacity simply leaves frames pending (sequence space
     * is still the full 14-bit modulus, so ordering stays exact). */
    while (ch->pend_count > 0 && ch->win_count < ch->win_to_guest &&
           ch->win_count < BT_CLASSIC_ERTM_WIN_RING) {
        bt_classic_ertm_frame_t *dst =
            &ch->win[(ch->win_head + ch->win_count) % BT_CLASSIC_ERTM_WIN_RING];
        bt_classic_ertm_frame_t *src = &ch->pend[ch->pend_head];
        int drop = 0;
        *dst = *src;
        src->valid = 0;
        ch->pend_head = (ch->pend_head + 1) % BT_CLASSIC_ERTM_PEND_MAX;
        ch->pend_count--;
        ch->win_count++;
        dst->txseq = ch->tx_next;
        ch->tx_next = bt_classic_seq_next(ch, ch->tx_next);
        dst->tx_count = 1;
        if (ch->drop_new_at > 0 && --ch->drop_new_at == 0) drop = 1;
        if (!drop) bt_classic_ertm_send_iframe(L, ch, dst, 0);
        bt_classic_ertm_arm_retx(ch);
    }
}
/* Segment an SDU into pending I-frames (§3.3.1): the control field
 * (and the SDU-Length field on the first segment) count against MPS.
 * Segments beyond the pending capacity are dropped (documented). */
static void bt_classic_ertm_send_sdu(bt_classic_link_t *L,
                                     bt_classic_channel_t *ch,
                                     const uint8_t *sdu, int len, int relay) {
    uint16_t mps = ch->mps_to_guest ? ch->mps_to_guest
                                    : BT_CLASSIC_ERTM_MPS_MAX;
    /* The FCS (when present) is part of the PDU, so it consumes MPS
     * budget exactly like the control/SDU-length fields (3.3.1). */
    int fcs_sz = ch->fcs_present ? 2 : 0;
    int ctrl_sz = ch->ext_ctrl ? 4 : 2;
    int first_cap = (int)mps - ctrl_sz - 2 - fcs_sz;
    int rest_cap = (int)mps - ctrl_sz - fcs_sz;
    int off = 0, first = 1;
    if (len < 0) return;
    if (first_cap < 1) first_cap = 1;
    if (rest_cap < 1) rest_cap = 1;
    if (ch->l2mode == 4) {
        /* Streaming (8.7): numbered I-frames are sent immediately,
         * never retained or acknowledged; TxWindow/timers unused.
         * The ERTM drop hook does not apply to this mode. */
        int soff = 0, sfirst = 1;
        if (len == 0) {
            bt_classic_ertm_frame_t f;
            memset(&f, 0, sizeof(f));
            f.valid = 1; f.relay = relay ? 1 : 0;
            f.txseq = ch->tx_next;
            ch->tx_next = bt_classic_seq_next(ch, ch->tx_next);
            bt_classic_ertm_send_iframe(L, ch, &f, 0);
            return;
        }
        while (soff < len) {
            int cap = sfirst ? first_cap : rest_cap;
            int chunk = (len - soff < cap) ? (len - soff) : cap;
            int is_last = (soff + chunk >= len);
            bt_classic_ertm_frame_t f;
            memset(&f, 0, sizeof(f));
            f.valid = 1;
            f.relay = relay ? 1 : 0;
            f.sdu_len = (uint16_t)len;
            f.sar = (len <= first_cap) ? 0 : sfirst ? 1 : is_last ? 2 : 3;
            f.len = (uint16_t)chunk;
            memcpy(f.data, sdu + soff, (size_t)chunk);
            f.txseq = ch->tx_next;
            ch->tx_next = bt_classic_seq_next(ch, ch->tx_next);
            bt_classic_ertm_send_iframe(L, ch, &f, 0);
            soff += chunk;
            sfirst = 0;
        }
        return;
    }
    if (len == 0) {
        if (ch->pend_count < BT_CLASSIC_ERTM_PEND_MAX) {
            bt_classic_ertm_frame_t *e = &ch->pend[ch->pend_tail];
            memset(e, 0, sizeof(*e));
            e->valid = 1; e->sar = 0; e->relay = relay ? 1 : 0;
            ch->pend_tail = (ch->pend_tail + 1) % BT_CLASSIC_ERTM_PEND_MAX;
            ch->pend_count++;
        }
    }
    while (off < len) {
        int cap = first ? first_cap : rest_cap;
        int chunk = (len - off < cap) ? (len - off) : cap;
        int is_last = (off + chunk >= len);
        bt_classic_ertm_frame_t *e;
        if (ch->pend_count >= BT_CLASSIC_ERTM_PEND_MAX) break;
        e = &ch->pend[ch->pend_tail];
        memset(e, 0, sizeof(*e));
        e->valid = 1;
        e->relay = relay ? 1 : 0;
        e->sdu_len = (uint16_t)len;
        e->sar = (len <= first_cap) ? 0 : first ? 1 : is_last ? 2 : 3;
        e->len = (uint16_t)chunk;
        memcpy(e->data, sdu + off, (size_t)chunk);
        ch->pend_tail = (ch->pend_tail + 1) % BT_CLASSIC_ERTM_PEND_MAX;
        ch->pend_count++;
        off += chunk;
        first = 0;
    }
    bt_classic_ertm_tx_process(L, ch);
}
static void bt_classic_ertm_capture_sdu(const uint8_t *sdu, int len) {
    bt_classic_ertm_sdu_entry_t *e =
        &bt_classic_ertm_sdu_ring[bt_classic_ertm_sdu_head];
    if (len < 0) len = 0;
    if (len > BT_CLASSIC_ERTM_SDU_MAX) len = BT_CLASSIC_ERTM_SDU_MAX;
    e->len = (uint16_t)len;
    if (len > 0) memcpy(e->data, sdu, (size_t)len);
    bt_classic_ertm_sdu_head =
        (bt_classic_ertm_sdu_head + 1) % BT_CLASSIC_ERTM_SDU_RING;
    if (bt_classic_ertm_sdu_count < BT_CLASSIC_ERTM_SDU_RING) {
        bt_classic_ertm_sdu_count++;
    } else {
        bt_classic_ertm_sdu_tail =
            (bt_classic_ertm_sdu_tail + 1) % BT_CLASSIC_ERTM_SDU_RING;
    }
}
static void bt_classic_ertm_rx_i_frame(bt_classic_link_t *L,
                                       bt_classic_channel_t *ch,
                                       const uint8_t *pdu, int len,
                                       uint16_t txseq, uint16_t reqseq,
                                       uint8_t final, uint8_t sar,
                                       int hdr_off) {
    int off = hdr_off, seglen, diff;
    uint16_t mask = bt_classic_seq_mask(ch);
    uint16_t sdu_len = 0;
    /* ReqSeq piggyback ack: Streaming ignores ReqSeq (8.7.2). The
     * caller-decoded F bit is only meaningful in ERTM; in modes 1/2
     * the same position is the R bit (no poll). */
    if (ch->l2mode != 4)
        bt_classic_ertm_update_ack(L, ch, reqseq);
    if (ch->l2mode == 3 && final && ch->poll_outstanding) {
        ch->poll_outstanding = 0; ch->mon_running = 0; ch->mon_poll_count = 0;
    }
    if (ch->local_busy) {
        /* ERTM: RNR. Retransmission: RR with R=1 (send_sframe encodes
         * local_busy into R for mode 1). Streaming/Flow: drop. */
        if (ch->l2mode == 3)
            bt_classic_ertm_send_sframe(L, ch, 2, 0, 0);  /* RNR, no advance */
        else if (ch->l2mode == 1)
            bt_classic_ertm_send_sframe(L, ch, 0, 0, 0);  /* RR(R=1) */
        return;
    }
    diff = (int)((txseq - ch->rx_expected) & mask);
    if (diff > (int)(mask / 2)) {  /* duplicate of an already-delivered frame */
        bt_classic_ertm_send_sframe(L, ch, 0, 0, 0);  /* RR re-ack (no-op in Streaming) */
        return;
    }
    if (diff != 0 && (ch->l2mode == 4 || ch->l2mode == 2)) {
        /* Streaming (8.7.2) / Flow Control (8.5.2): frames before
         * TxSeq are assumed lost, ExpectedTxSeq := TxSeq+1, and this
         * frame is accepted. A continuation/end segment belongs to
         * the lost SDU: drop the segment (partial SDU discarded).
         * Unsegmented/start segments fall through to normal delivery
         * with the reassembly buffer reset. */
        ch->rx_expected = bt_classic_seq_next(ch, txseq);
        ch->rx_sdu_active = 0;
        ch->rx_sdu_have = 0;
        ch->rx_sdu_len = 0;
        if (sar == 2 || sar == 3) {
            bt_classic_ertm_send_sframe(L, ch, 0, 0, 0);  /* RR (Flow only; no-op Streaming) */
            return;
        }
        /* fall through; rx_expected already advanced past this frame,
         * so skip the increment at the validation tail by marking
         * txseq as consumed: set a flag via diff reuse below. */
        diff = 0xFF;
    } else if (diff != 0) {   /* gap: discard, REJ once per exception (§8.6.1.2 / §8.4.7.1) */
        if (!ch->rej_outstanding) {
            ch->rej_outstanding = 1;
            bt_classic_ertm_send_sframe(L, ch, 1, 0, 0);
        }
        return;
    }
    ch->rej_outstanding = 0;
    if (sar == 1) {
        if (len < hdr_off + 2) { bt_classic_ertm_disconnect_channel(L, ch); return; }
        sdu_len = (uint16_t)(pdu[hdr_off] | ((int)pdu[hdr_off + 1] << 8));
        off = hdr_off + 2;
    }
    seglen = len - off;
    if (seglen < 0) seglen = 0;
    /* SAR sequence / SDU-length validation (§3.3.7): an invalid frame
     * disconnects the channel rather than delivering corrupt data. */
    {
        int invalid = 0;
        if (sar == 0) {
            if (ch->rx_sdu_active ||
                seglen > BT_CLASSIC_ERTM_LOCAL_MTU) invalid = 1;
        } else if (sar == 1) {
            if (ch->rx_sdu_active ||
                sdu_len > BT_CLASSIC_ERTM_LOCAL_MTU ||
                seglen > sdu_len) invalid = 1;
        } else if (sar == 3) {
            if (!ch->rx_sdu_active ||
                ch->rx_sdu_have + seglen > ch->rx_sdu_len) invalid = 1;
        } else {  /* sar == 2, end */
            if (!ch->rx_sdu_active ||
                ch->rx_sdu_have + seglen != ch->rx_sdu_len) invalid = 1;
        }
        if (invalid) { bt_classic_ertm_disconnect_channel(L, ch); return; }
    }
    ch->rx_expected = bt_classic_seq_next(ch, txseq);
    if (sar == 0) {
        bt_classic_ertm_send_sframe(L, ch, 0, 0, 0);  /* RR before dispatch */
        bt_classic_ertm_capture_sdu(pdu + off, seglen);
        bt_classic_l2cap_data(L, ch, pdu + off, seglen);
    } else if (sar == 1) {
        ch->rx_sdu_active = 1;
        ch->rx_sdu_len = sdu_len;
        ch->rx_sdu_have = (uint16_t)seglen;
        if (seglen > 0) memcpy(ch->rx_sdu, pdu + off, (size_t)seglen);
        bt_classic_ertm_send_sframe(L, ch, 0, 0, 0);
    } else if (sar == 3) {
        memcpy(ch->rx_sdu + ch->rx_sdu_have, pdu + off, (size_t)seglen);
        ch->rx_sdu_have = (uint16_t)(ch->rx_sdu_have + seglen);
        bt_classic_ertm_send_sframe(L, ch, 0, 0, 0);
    } else {  /* end of segmented SDU */
        memcpy(ch->rx_sdu + ch->rx_sdu_have, pdu + off, (size_t)seglen);
        ch->rx_sdu_have = (uint16_t)(ch->rx_sdu_have + seglen);
        ch->rx_sdu_active = 0;
        bt_classic_ertm_send_sframe(L, ch, 0, 0, 0);
        bt_classic_ertm_capture_sdu(ch->rx_sdu, ch->rx_sdu_have);
        bt_classic_l2cap_data(L, ch, ch->rx_sdu, ch->rx_sdu_have);
    }
    bt_classic_ertm_tx_process(L, ch);
}
static void bt_classic_ertm_rx(bt_classic_link_t *L, bt_classic_channel_t *ch,
                               const uint8_t *pdu, int len) {
    uint8_t func, poll, final;
    uint16_t reqseq;
    if (len < 2) return;
    if (ch->ext_ctrl) {
        /* Extended Control Field (§3.3.2 Fig. 3.6/3.9): 4 octets LE.
         * The format is channel state, not signalled in-frame, so an
         * ext_ctrl channel only ever carries 4-octet control fields. */
        uint32_t c32;
        if (len < 4) return;
        c32 = (uint32_t)pdu[0] | ((uint32_t)pdu[1] << 8) |
              ((uint32_t)pdu[2] << 16) | ((uint32_t)pdu[3] << 24);
        reqseq = (uint16_t)((c32 >> 2) & 0x3FFF);
        if ((c32 & 1) == 0) {
            bt_classic_ertm_rx_i_frame(L, ch, pdu, len,
                                       (uint16_t)((c32 >> 18) & 0x3FFF),
                                       reqseq,
                                       (uint8_t)((c32 >> 1) & 1),
                                       (uint8_t)((c32 >> 16) & 3), 4);
            return;
        }
        func = (uint8_t)((c32 >> 16) & 3);
        poll = (uint8_t)((c32 >> 18) & 1);
        final = (uint8_t)((c32 >> 1) & 1);
    } else {
        uint16_t ctrl = (uint16_t)(pdu[0] | ((int)pdu[1] << 8));
        if ((ctrl & 1) == 0) {
            bt_classic_ertm_rx_i_frame(L, ch, pdu, len,
                                       (uint16_t)((ctrl >> 1) & 0x3F),
                                       (uint16_t)((ctrl >> 8) & 0x3F),
                                       (uint8_t)((ctrl >> 7) & 1),
                                       (uint8_t)((ctrl >> 14) & 3), 2);
            return;
        }
        func = (uint8_t)((ctrl >> 2) & 3);
        poll = (uint8_t)((ctrl >> 4) & 1);
        final = (uint8_t)((ctrl >> 7) & 1);
        reqseq = (uint16_t)((ctrl >> 8) & 0x3F);
    }
    /* S-frame (§8.6.1): RR / REJ / RNR / SREJ (Enhanced bits 3-2 /
     * Extended bits 17-16, decoded above). */
    if (ch->l2mode == 4) return;  /* Streaming: no S-frames (8.7) */
    if (ch->l2mode == 1) {
        /* Retransmission (8.4.4): RR/REJ only, bit7 = R.
         * REJ = go-back-N from ReqSeq (8.4.5; our window resend
         * from ExpectedAckSeq after the ack update is the same
         * observable). RNR/SREJ do not exist in this mode. */
        if (func == 0) {
            bt_classic_ertm_update_ack(L, ch, reqseq);
            ch->remote_busy = final ? 1 : 0;  /* R=1 stops retransmission */
            if (!ch->remote_busy && ch->tx_rej_pending &&
                ch->win_count > 0) {
                ch->tx_rej_pending = 0;
                if (!bt_classic_ertm_retransmit_window(L, ch, 0))
                    return;
            }
            bt_classic_ertm_tx_process(L, ch);
        } else if (func == 1) {
            bt_classic_ertm_update_ack(L, ch, reqseq);
            if (ch->win_count > 0 &&
                !bt_classic_ertm_retransmit_window(L, ch, 0))
                return;
            bt_classic_ertm_tx_process(L, ch);
        }
        return;
    }
    if (ch->l2mode == 2) {
        /* Flow Control (8.5): RR acks only; REJ shall not be
         * used (receiving one is ignored), R always 0. */
        if (func == 0) {
            bt_classic_ertm_update_ack(L, ch, reqseq);
            bt_classic_ertm_tx_process(L, ch);
        }
        return;
    }
    if (final && ch->poll_outstanding) {
        ch->poll_outstanding = 0; ch->mon_running = 0;
        ch->mon_poll_count = 0;
    }
    if (func == 0) {  /* RR: ack + ready (clears any RNR state) */
        bt_classic_ertm_update_ack(L, ch, reqseq);
        ch->remote_busy = 0;
        if (poll) bt_classic_ertm_send_sframe(L, ch, 0, 0, 1);
        if (ch->tx_rej_pending && ch->win_count > 0) {
            ch->tx_rej_pending = 0;
            if (!bt_classic_ertm_retransmit_window(L, ch, 0)) return;
        }
        bt_classic_ertm_tx_process(L, ch);
    } else if (func == 2) {  /* RNR: ack up to ReqSeq-1, then busy */
        bt_classic_ertm_update_ack(L, ch, reqseq);
        ch->remote_busy = 1;
        if (poll) bt_classic_ertm_send_sframe(L, ch, 2, 0, 1);
    } else if (func == 1) {  /* REJ: go-back-N from ReqSeq */
        bt_classic_ertm_update_ack(L, ch, reqseq);
        if (ch->win_count > 0) {
            if (!bt_classic_ertm_retransmit_window(L, ch, poll)) return;
        } else if (poll) {
            bt_classic_ertm_send_sframe(L, ch, 0, 0, 1);
        }
        bt_classic_ertm_tx_process(L, ch);
    } else {  /* SREJ: selective retransmission of one frame */
        int found = 0;
        if (poll) bt_classic_ertm_update_ack(L, ch, reqseq);
        for (int i = 0; i < ch->win_count; i++) {
            bt_classic_ertm_frame_t *f =
                &ch->win[(ch->win_head + i) % BT_CLASSIC_ERTM_WIN_RING];
            if (f->txseq == reqseq) {
                if (!bt_classic_ertm_retransmit_frame(L, ch, f, poll))
                    return;
                found = 1;
                break;
            }
        }
        if (poll && !found) bt_classic_ertm_send_sframe(L, ch, 0, 0, 1);
        bt_classic_ertm_tx_process(L, ch);
    }
}
/* One poll tick: monitor-timer poll resend / disconnect, then
 * retransmission-timer go-back-N. Called from cyw43_bt_hci_poll and
 * the bt_classic_test_ertm_tick() hook (same counter). */
static void bt_classic_ertm_tick_all(void) {
    bt_classic_ertm_ticks++;
    /* §6.2.1 RTX timers (CONFIG-state channels are not OPEN, so this
     * sweep is independent of the numbered-mode timer loop below).
     * On expiry the saved Configure Request is retransmitted
     * verbatim with the interval at least doubled; once the retry
     * budget is spent or the 60 s total bound is reached the
     * channel is disconnected (a Disconnect Request is sent, then
     * the channel is cleared — §6.2.1 also permits direct CLOSED). */
    for (int li = 0; li < BT_CLASSIC_MAX_LINKS; li++) {
        bt_classic_link_t *L = &bt_classic_links[li];
        if (!L->in_use) continue;
        for (int ci = 0; ci < BT_CLASSIC_MAX_CHANNELS; ci++) {
            bt_classic_channel_t *ch = &L->ch[ci];
            if (!ch->in_use || !ch->rtx_running) continue;
            if ((int32_t)(bt_classic_ertm_ticks - ch->rtx_deadline) < 0)
                continue;
            if (ch->rtx_retries < BT_CLASSIC_RTX_MAX_RETX) {
                uint32_t cap = ch->rtx_start +
                               BT_CLASSIC_RTX_MAX_TOTAL_TICKS;
                bt_classic_sig_send(L, ch->rtx_pdu, ch->rtx_pdu_len);
                ch->rtx_retries++;
                ch->rtx_interval *= 2;
                ch->rtx_deadline = bt_classic_ertm_ticks +
                                   ch->rtx_interval;
                if (ch->rtx_deadline > cap) ch->rtx_deadline = cap;
            } else {
                bt_classic_ertm_disconnect_channel(L, ch);
            }
        }
    }
    for (int li = 0; li < BT_CLASSIC_MAX_LINKS; li++) {
        bt_classic_link_t *L = &bt_classic_links[li];
        if (!L->in_use) continue;
        for (int ci = 0; ci < BT_CLASSIC_MAX_CHANNELS; ci++) {
            bt_classic_channel_t *ch = &L->ch[ci];
            if (!ch->in_use || !ch->open || !bt_classic_ch_numbered(ch)) continue;
            if (ch->l2mode == 4) continue;  /* Streaming: no timers (8.7) */
            if (ch->l2mode == 2) {
                /* Flow Control (8.5.5): RetransmissionTimer expiry
                 * considers the oldest unacked frame lost (no
                 * retransmission): drop it from the window and
                 * advance ExpectedAckSeq, then continue with any
                 * pending frames. */
                if (ch->retx_running && ch->win_count > 0 &&
                    bt_classic_ertm_ticks >= ch->retx_deadline) {
                    ch->win[ch->win_head].valid = 0;
                    ch->win_head =
                        (ch->win_head + 1) % BT_CLASSIC_ERTM_WIN_RING;
                    ch->win_count--;
                    ch->tx_expected_ack =
                        bt_classic_seq_next(ch, ch->tx_expected_ack);
                    if (ch->win_count > 0)
                        bt_classic_ertm_arm_retx(ch);
                    else
                        ch->retx_running = 0;
                    bt_classic_ertm_tx_process(L, ch);
                }
                continue;
            }
            if (ch->l2mode == 1) {
                /* Retransmission mode idle monitor (§8.4.1/§8.4.4,
                 * RFC Monitor Timeout): the MonitorTimer runs
                 * whenever the RetransmissionTimer does not (no
                 * unacked I-frames and none waiting — or R=1, where
                 * only S-frames may flow, §8.4.1.2); on expiry an
                 * RR S-frame (Standard field, R=local_busy) is sent
                 * and the timer restarted. The two timers are never
                 * active concurrently (§8.4.4). No MaxTransmit
                 * disconnect attaches to monitor expiry in this
                 * mode (that governs the RetransmissionTimer,
                 * §8.4.6). */
                int idle = (ch->win_count == 0 && !ch->retx_running &&
                            (ch->pend_count == 0 || ch->remote_busy));
                if (idle) {
                    if (!ch->mon_running) {
                        ch->mon_running = 1;
                        ch->mon_deadline = bt_classic_ertm_ticks +
                            (ch->mon_ticks ? ch->mon_ticks
                                           : BT_CLASSIC_ERTM_MON_DEF_TICKS);
                    } else if (bt_classic_ertm_ticks >= ch->mon_deadline) {
                        bt_classic_ertm_send_sframe(L, ch, 0, 0, 0); /* RR */
                        ch->mon_deadline = bt_classic_ertm_ticks +
                            (ch->mon_ticks ? ch->mon_ticks
                                           : BT_CLASSIC_ERTM_MON_DEF_TICKS);
                    }
                    continue;
                }
                ch->mon_running = 0;  /* RetransmissionTimer governs */
            }
            /* Mode 3: monitor timer supervises P-polls (§8.6.2.1). */
            if (ch->l2mode == 3 && ch->mon_running &&
                bt_classic_ertm_ticks >= ch->mon_deadline) {
                if (ch->maxtx_to_guest > 0 &&
                    ch->mon_poll_count >= ch->maxtx_to_guest) {
                    bt_classic_ertm_disconnect_channel(L, ch);
                    continue;
                }
                bt_classic_ertm_send_sframe(L, ch, 0, 1, 0);  /* RR poll */
            }
            if (ch->in_use && ch->retx_running && ch->win_count > 0 &&
                !ch->remote_busy &&
                bt_classic_ertm_ticks >= ch->retx_deadline) {
                (void)bt_classic_ertm_retransmit_window(L, ch, 0);
            }
        }
    }
    /* §6.1.5: release deferred Configure Requests whose outgoing
     * SDU completed through a timer path (e.g. Flow Control mode-2
     * drop-oldest above) rather than an ack. */
    for (int li = 0; li < BT_CLASSIC_MAX_LINKS; li++) {
        bt_classic_link_t *L = &bt_classic_links[li];
        if (!L->in_use) continue;
        for (int ci = 0; ci < BT_CLASSIC_MAX_CHANNELS; ci++) {
            bt_classic_channel_t *ch = &L->ch[ci];
            if (ch->in_use && ch->cfg_defer_pending)
                bt_classic_ch_cfg_defer_flush(L, ch);
        }
    }
}

/* ---- HCI BR/EDR commands (called from the default arm) ---- */
static void bt_classic_queue_inquiry_results(int extended,
                                             const uint8_t *fec, int fec_len) {
    (void)fec; (void)fec_len;
    uint8_t ev[2 + 1 + 12 * BT_CLASSIC_MAX_PEERS];
    int n = 0;
    for (int i = 0; i < BT_CLASSIC_MAX_PEERS; i++)
        if (bt_classic_peers[i].valid) n++;
    if (extended) {
        for (int i = 0; i < BT_CLASSIC_MAX_PEERS; i++) {
            bt_classic_peer_t *P = &bt_classic_peers[i];
            if (!P->valid) continue;
            int nl = (int)strlen(P->name);
            uint8_t e[2 + 1 + 6 + 1 + 1 + 3 + 2 + 1 + 31 + 1 + 34];
            int o = 0;
            e[o++] = 0x2F;
            e[o++] = 0;  /* length below */
            e[o++] = 0x00;               /* status */
            memcpy(e + o, P->addr, 6); o += 6;
            e[o++] = 0x00;               /* page scan mode */
            e[o++] = 0xC8;               /* RSSI -56 */
            e[o++] = P->cod & 0xFF; e[o++] = (P->cod >> 8) & 0xFF;
            e[o++] = (P->cod >> 16) & 0xFF;
            e[o++] = P->clock_offset & 0xFF;
            e[o++] = (P->clock_offset >> 8) & 0xFF;
            e[o++] = (uint8_t)nl;
            memcpy(e + o, P->name, (size_t)nl); o += nl;
            /* EIR: complete local name (type 0x09). */
            e[o++] = (uint8_t)(nl + 1);
            e[o++] = 0x09;
            memcpy(e + o, P->name, (size_t)nl); o += nl;
            e[1] = (uint8_t)(o - 2);
            bt_classic_send_event(e, o);
        }
        return;
    }
    ev[0] = 0x02;
    ev[1] = (uint8_t)(1 + 12 * n);
    ev[2] = (uint8_t)n;
    int o = 3;
    for (int i = 0; i < BT_CLASSIC_MAX_PEERS; i++) {
        bt_classic_peer_t *P = &bt_classic_peers[i];
        if (!P->valid) continue;
        memcpy(ev + o, P->addr, 6); o += 6;
        ev[o++] = 0x00;                  /* page scan mode */
        ev[o++] = P->cod & 0xFF; ev[o++] = (P->cod >> 8) & 0xFF;
        ev[o++] = (P->cod >> 16) & 0xFF;
        ev[o++] = P->clock_offset & 0xFF;
        ev[o++] = (P->clock_offset >> 8) & 0xFF;
    }
    if (n > 0) bt_classic_send_event(ev, o);
}
static void bt_classic_queue_inquiry_complete(uint8_t status) {
    uint8_t ev[3];
    ev[0] = 0x01; ev[1] = 1; ev[2] = status;
    bt_classic_send_event(ev, 3);
}
/* Remote Name Request (spec opcode 0x0419; the pre-existing model
 * also accepted it on 0x0807 — that form is kept for plen==9 only,
 * see the Pause_Encryption alias note in bt_classic_hci_cmd).
 * Params: [BD_ADDR 6][page scan mode 1][clock offset 2]. */
static int bt_classic_do_remote_name(uint16_t op, const uint8_t *p, uint32_t len) {
    cyw43_bt_cmd_complete(op, NULL, 0);
    uint8_t ev[2 + 1 + 6 + 248];
    memset(ev, 0, sizeof(ev));
    ev[0] = 0x07; ev[1] = 255;  /* len: status+addr+248 name */
    bt_classic_peer_t *P = (len >= 9) ? bt_classic_peer_find(p + 3) : NULL;
    ev[2] = P ? 0x00 : 0x02;
    if (len >= 9) memcpy(ev + 3, p + 3, 6);
    if (P) {
        int nl = (int)strlen(P->name);
        if (nl > 248) nl = 248;
        memcpy(ev + 9, P->name, (size_t)nl);
    }
    bt_classic_send_event(ev, 2 + 1 + 6 + 248);
    return 1;
}
/* Encryption Key Refresh Complete (0x30): [status][handle]. Sent
 * when encryption is paused and resumed with a refreshed key
 * (Vol 4 Part E; precedes Role Change when embedded in a role
 * switch, and precedes Change Connection Link Key Complete when
 * embedded in a link-key change). */
static void bt_classic_queue_enc_key_refresh(bt_classic_link_t *L) {
    uint8_t ev[5];
    ev[0] = 0x30; ev[1] = 3; ev[2] = 0x00;
    ev[3] = L->handle & 0xFF; ev[4] = (L->handle >> 8) & 0xFF;
    bt_classic_send_event(ev, 5);
}
/* Role Change (0x12): [status][BD_ADDR][new role]. Role values:
 * 0 = central, 1 = peripheral. */
static void bt_classic_queue_role_change(bt_classic_link_t *L) {
    uint8_t ev[10];
    ev[0] = 0x12; ev[1] = 8; ev[2] = 0x00;
    memcpy(ev + 3, L->peer, 6);
    ev[9] = L->outgoing ? 0x00 : 0x01;
    bt_classic_send_event(ev, 10);
}
/* Switch central/peripheral roles (Vol 2 Part H 1.1 + Part F MSC
 * 4.11): on an encrypted link encryption is paused, the switch is
 * performed, encryption resumed with a refreshed key (new central
 * address/clock basis -> fresh ACO/Kc), Refresh Complete precedes
 * Role Change. Returns 1 when a switch actually happened. */
static int bt_classic_switch_role(bt_classic_link_t *L, int want_outgoing) {
    if (!L || L->outgoing == want_outgoing) return 0;
    int was_enc = L->encrypted;
    int was_paused = L->enc_paused;
    L->outgoing = want_outgoing;
    /* New Central, new master-CLK basis (2.2.4): central links use
     * our native clock (offset 0); peripheral links use the peer
     * snapshot offset. A sniffing link re-anchors on the new CLK. */
    L->master_clk_offset = want_outgoing ? 0
        : ((uint32_t)L->clk_peer_offset15 << 1);
    if (L->power_mode == BT_CLASSIC_MODE_SNIFF)
        bt_classic_sniff_reanchor(L);
    if (was_enc) {
        /* Resume side of the embedded pause: refresh keys under the
         * new roles (still paused if it was paused on entry). */
        int keep_paused = was_paused;
        if (bt_classic_encryption_setup(L)) {
            L->enc_paused = keep_paused;
            bt_classic_queue_enc_key_refresh(L);
        }
    }
    bt_classic_queue_role_change(L);
    return 1;
}
/* btlink2: Enhanced Setup/Accept Synchronous Connection parameter
 * block (Vol 4 Part E 7.1.45/7.1.46). Both commands share every
 * field after the first; Setup (0x043D) leads with Connection_Handle
 * (2B, 59B total), Accept (0x043E) with BD_ADDR (6B, 63B total), so
 * `base` is p+3 (Setup) or p+3+4 (Accept) and all offsets below are
 * Setup-relative. Only the fields this model consumes are decoded;
 * the rest (bandwidths of Input/Output paths, PCM formats, data
 * paths, transport unit sizes) are validated for presence by the
 * total-length check in the callers and otherwise ignored (codec
 * passthrough: no transcoding is modeled). */
typedef struct {
    uint32_t tx_bw, rx_bw;
    uint8_t txcf[5], rxcf[5], incf[5], outcf[5];
    uint16_t tx_frame, rx_frame, max_latency, pkt_mask;
    uint8_t retx;
} bt_classic_enh_sync_t;
static uint16_t bt_enh_u16(const uint8_t *q) {
    return (uint16_t)(q[0] | ((uint16_t)q[1] << 8));
}
static uint32_t bt_enh_u32(const uint8_t *q) {
    return (uint32_t)q[0] | ((uint32_t)q[1] << 8) |
           ((uint32_t)q[2] << 16) | ((uint32_t)q[3] << 24);
}
static void bt_classic_parse_enh_sync(const uint8_t *q,
                                      bt_classic_enh_sync_t *o) {
    memset(o, 0, sizeof(*o));
    o->tx_bw = bt_enh_u32(q + 2);
    o->rx_bw = bt_enh_u32(q + 6);
    memcpy(o->txcf, q + 10, 5);
    memcpy(o->rxcf, q + 15, 5);
    o->tx_frame = bt_enh_u16(q + 20);
    o->rx_frame = bt_enh_u16(q + 22);
    memcpy(o->incf, q + 32, 5);
    memcpy(o->outcf, q + 37, 5);
    o->max_latency = bt_enh_u16(q + 54);
    o->pkt_mask = bt_enh_u16(q + 56);
    o->retx = q[58];
}
static int bt_classic_hci_cmd(uint16_t op, const uint8_t *p, uint32_t len) {
    bt_classic_link_t *L;
    bt_classic_peer_t *P;
    switch (op) {
    case 0x0401: /* Inquiry: [LAP 3][len 1][num_rsp 1] */
        cyw43_bt_cmd_complete(op, NULL, 0);
        bt_classic_queue_inquiry_results(0, NULL, 0);
        bt_classic_queue_inquiry_complete(0x00);
        return 1;
    case 0x042F: { /* Spec: User_Passkey_Request_Negative_Reply (Vol 4
                    * Part E 7.1.33, OCF 0x002F): [BD_ADDR 6]. There is
                    * no Extended_Inquiry command in the current spec
                    * (extended results ride HCI_Inquiry after
                    * Write_Inquiry_Mode); the pre-existing model
                    * accepted an Extended_Inquiry form on this opcode
                    * ([LAP 3][len][num][FEC...]), retained here when no
                    * PE flow is waiting for this BD_ADDR. */
        bt_classic_link_t *Lp = (len >= 9) ? bt_classic_link_by_peer(p + 3) : NULL;
        if (Lp && Lp->auth_stage == BT_CLASSIC_AUTH_PASSKEY_WAIT) {
            cyw43_bt_cmd_complete(op, p + 3, 6);
            bt_classic_simple_pairing_complete(Lp, 0x01); /* PE failed */
            bt_classic_auth_fail(Lp, 0x05);
            return 1;
        }
        cyw43_bt_cmd_complete(op, NULL, 0);
        bt_classic_queue_inquiry_results(1, len >= 10 ? p + 9 : NULL,
                                         len >= 10 ? (int)(len - 9) : 0);
        bt_classic_queue_inquiry_complete(0x00);
        return 1;
    }
    case 0x0403: /* Periodic_Inquiry_Mode (one-shot results, stays on) */
        cyw43_bt_cmd_complete(op, NULL, 0);
        bt_classic_inquiry_active = 1;
        bt_classic_queue_inquiry_results(0, NULL, 0);
        return 1;
    case 0x0404: /* Exit_Periodic_Inquiry_Mode */
        cyw43_bt_cmd_complete(op, NULL, 0);
        bt_classic_inquiry_active = 0;
        return 1;
    case 0x0402: /* Inquiry_Cancel */
        cyw43_bt_cmd_complete(op, NULL, 0);
        if (bt_classic_inquiry_active) {
            bt_classic_inquiry_active = 0;
            bt_classic_queue_inquiry_complete(0x05);
        }
        return 1;
    case 0x0405: { /* Create_Connection: [BD_ADDR 6][packet_type 2] */
        uint8_t peer[6] = {0};
        if (len >= 9) memcpy(peer, p + 3, 6);
        cyw43_bt_cmd_complete(op, NULL, 0);
        bt_classic_peer_ensure(peer);
        L = bt_classic_link_alloc(peer, 1);
        if (!L) {
            uint8_t ev[13];
            ev[0] = 0x03; ev[1] = 11; ev[2] = 0x0A;  /* limited resources */
            ev[3] = 0; ev[4] = 0;
            memcpy(ev + 5, peer, 6);
            ev[11] = 1; ev[12] = 0;
            bt_classic_send_event(ev, 13);
            return 1;
        }
        bt_classic_room_tx(L, 0xC1, NULL, 0);
        bt_classic_queue_conn_complete(L, 0x00);
        return 1;
    }
    case 0x0409: { /* Accept_Connection_Request: [BD_ADDR 6][role 1].
                    * With a pending SCO/eSCO Connection Request for this
                    * peer, accepts THAT synchronous link (model defaults:
                    * HV3 for SCO, EV3 + full retransmission for eSCO,
                    * 8000 B/s each way); otherwise the ACL path below. */
        uint8_t peer[6] = {0};
        if (len >= 9) memcpy(peer, p + 3, 6);
        cyw43_bt_cmd_complete(op, NULL, 0);
        bt_classic_pending_t *pd = bt_classic_pending_find(peer);
        if (pd && pd->link_type != 0x01) {
            uint8_t lt = pd->link_type;
            bt_classic_pending_clear(pd);
            L = bt_classic_link_by_peer(peer);
            if (!L) return 1;
            bt_classic_sco_t *S = bt_classic_create_sco(
                L, lt == 0x02 ? 0x0008 : 0x0004,
                lt == 0x02 ? 0x00 : 0xFF, 0x02, 8000, 8000, 0x000C);
            if (S) bt_classic_announce_sco(S);
            return 1;
        }
        bt_classic_peer_ensure(peer);
        L = bt_classic_link_alloc(peer, 0);
        if (!L) return 1;
        bt_classic_room_tx(L, 0xC1, NULL, 0);
        bt_classic_queue_conn_complete(L, 0x00);
        return 1;
    }
    case 0x0408: /* Create_Connection_Cancel: [BD_ADDR 6] */
    case 0x040A: /* Reject_Connection_Request: [BD_ADDR 6][reason 1] */
        cyw43_bt_cmd_complete(op, NULL, 0);
        return 1;
    case 0x0411: { /* Authentication_Requested: [handle 2] */
        uint16_t h = (len >= 5) ? (uint16_t)(p[3] | ((int)p[4] << 8)) : 0;
        cyw43_bt_cmd_complete(op, NULL, 0);
        L = bt_classic_link_by_handle(h);
        if (L) bt_classic_start_auth(L);
        return 1;
    }
    case 0x0415: { /* Change_Connection_Link_Key: [handle 2] */
        uint16_t h = (len >= 5) ? (uint16_t)(p[3] | ((int)p[4] << 8)) : 0;
        cyw43_bt_cmd_complete(op, NULL, 0);
        L = bt_classic_link_by_handle(h);
        if (L) {
            L->have_link_key = 0;
            L->authenticated = 0;
            L->encrypted = 0;  /* Kc/ACO belong to the old link key */
            L->ccm_active = 0;
            L->key_from_ssp = 0;
            L->enc_paused = 0;
            L->ssp_setup_done = 0;
            L->oob_local_valid = 0;
            bt_classic_start_auth(L);
        }
        return 1;
    }
    case 0x0413: { /* Set_Connection_Encryption: [handle 2][enable 1] */
        uint16_t h = (len >= 5) ? (uint16_t)(p[3] | ((int)p[4] << 8)) : 0;
        uint8_t en = (len >= 6) ? p[5] : 0;
        cyw43_bt_cmd_complete(op, NULL, 0);
        L = bt_classic_link_by_handle(h);
        if (!L) return 1;
        if (!en) {
            L->encrypted = 0;
            L->enc_paused = 0;
            L->ccm_active = 0;
            bt_classic_encryption_change(L, 0x00, 0);
        } else if (L->authenticated) {
            /* Real activation (4.1/4.3): length negotiated per 4.1
             * (local/peer L_max/L_min), Kc via E3, E0 from next packet;
             * negotiation abort -> status 0x25, link stays plain. */
            if (bt_classic_encryption_setup(L)) {
                bt_classic_encryption_change(L, 0x00, 1);
            } else {
                bt_classic_encryption_change(L, 0x25, 0);
            }
        } else {
            L->auth_encrypt_pending = 1;
            bt_classic_start_auth(L);
        }
        return 1;
    }
    case 0x040B: /* Link_Key_Request_Reply: [BD_ADDR 6][key 16] */
        L = (len >= 9) ? bt_classic_link_by_peer(p + 3) : NULL;
        cyw43_bt_cmd_complete(op, len >= 9 ? p + 3 : NULL, len >= 9 ? 6 : 0);
        if (L && len >= 3 + 22) {
            memcpy(L->link_key, p + 9, 16);
            L->have_link_key = 1;
            if (L->auth_stage == BT_CLASSIC_AUTH_LINKKEY_WAIT)
                bt_classic_auth_success(L, 0);
        }
        return 1;
    case 0x040C: /* Link_Key_Request_Negative_Reply: [BD_ADDR 6] */
        L = (len >= 9) ? bt_classic_link_by_peer(p + 3) : NULL;
        cyw43_bt_cmd_complete(op, len >= 9 ? p + 3 : NULL, len >= 9 ? 6 : 0);
        if (L && L->auth_stage == BT_CLASSIC_AUTH_LINKKEY_WAIT)
            bt_classic_auth_fail(L, 0x05);
        return 1;
    case 0x040D: { /* Pin_Code_Request_Reply: [BD_ADDR][len][PIN 16] */
        L = (len >= 9) ? bt_classic_link_by_peer(p + 3) : NULL;
        int pin_len = (len >= 10) ? p[9] : 0;
        if (L && len >= (uint32_t)(10 + pin_len)) {
            P = bt_classic_peer_find(L->peer);
            int bad = 0;
            if (P && P->pin_set) {
                if (P->pin_len != pin_len ||
                    memcmp(P->pin, p + 10, (size_t)pin_len) != 0)
                    bad = 1;
            }
            if (bad) {
                cyw43_bt_cmd_complete(op, p + 3, 6);
                bt_classic_auth_fail(L, 0x05);
                return 1;
            }
            bt_classic_derive_pin_key(L, p + 10, pin_len);
            cyw43_bt_cmd_complete(op, p + 3, 6);
            bt_classic_auth_success(L, 1);
            return 1;
        }
        cyw43_bt_cmd_complete(op, len >= 9 ? p + 3 : NULL, len >= 9 ? 6 : 0);
        return 1;
    }
    case 0x040E: /* Pin_Code_Request_Negative_Reply: [BD_ADDR 6] */
        L = (len >= 9) ? bt_classic_link_by_peer(p + 3) : NULL;
        cyw43_bt_cmd_complete(op, len >= 9 ? p + 3 : NULL, len >= 9 ? 6 : 0);
        if (L && L->auth_stage == BT_CLASSIC_AUTH_PIN_WAIT)
            bt_classic_auth_fail(L, 0x05);
        return 1;
    case 0x042B: { /* IO_Capability_Request_Reply: [addr][cap][oob][auth] */
        L = (len >= 9) ? bt_classic_link_by_peer(p + 3) : NULL;
        cyw43_bt_cmd_complete(op, len >= 9 ? p + 3 : NULL, len >= 9 ? 6 : 0);
        if (!L || L->auth_stage != BT_CLASSIC_AUTH_IOCAP_WAIT) return 1;
        L->guest_io_cap = (len >= 10) ? p[9] : 3;
        L->guest_oob = (len >= 11) ? p[10] : 0;
        L->guest_auth_req = (len >= 12) ? p[11] : 0;
        bt_classic_peer_t *Pr = bt_classic_peer_find(L->peer);
        if (Pr) {  /* refresh snapshots (registry may have changed) */
            L->peer_io_cap = Pr->io_cap;
            L->peer_oob = Pr->oob;
            L->peer_auth_req = Pr->auth_req;
        }
        bt_classic_ssp_pick_model(L);
        if (L->ssp_model == BT_CLASSIC_SSP_MODEL_JUST_WORKS) {
            L->nc_value = 0;
            bt_classic_derive_ssp_key(L);
            bt_classic_simple_pairing_complete(L, 0x00);
            bt_classic_auth_success(L, 1);
        } else if (L->ssp_model == BT_CLASSIC_SSP_MODEL_NUMERIC_COMPARISON) {
            L->nc_value = bt_classic_nc_value(L);
            L->auth_stage = BT_CLASSIC_AUTH_USERCONF_WAIT;
            uint8_t ev[2 + 10];
            ev[0] = 0x33; ev[1] = 10;  /* User_Confirmation_Request */
            memcpy(ev + 2, L->peer, 6);
            ev[8] = L->nc_value & 0xFF; ev[9] = (L->nc_value >> 8) & 0xFF;
            ev[10] = (L->nc_value >> 16) & 0xFF;
            ev[11] = (L->nc_value >> 24) & 0xFF;
            bt_classic_send_event(ev, 12);
        } else if (L->ssp_model == BT_CLASSIC_SSP_MODEL_PASSKEY_ENTRY &&
                   !L->pe_display) {
            /* PE_ENTER: peer displays, we must enter the passkey. */
            L->auth_stage = BT_CLASSIC_AUTH_PASSKEY_WAIT;
            uint8_t ev[8];
            ev[0] = 0x34; ev[1] = 6;  /* User_Passkey_Request */
            memcpy(ev + 2, L->peer, 6);
            bt_classic_send_event(ev, 8);
        } else if (L->ssp_model == BT_CLASSIC_SSP_MODEL_PASSKEY_ENTRY) {
            /* PE_DISPLAY: we generate+display the passkey, the peer
             * enters it (registry value). Notification first, then
             * the 20 commitment rounds run controller-side. */
            L->pe_local_passkey = bt_classic_ssp_gen_display_passkey();
            uint8_t ev[12];
            ev[0] = 0x3B; ev[1] = 10;  /* User_Passkey_Notification */
            memcpy(ev + 2, L->peer, 6);
            ev[8] = L->pe_local_passkey & 0xFF;
            ev[9] = (L->pe_local_passkey >> 8) & 0xFF;
            ev[10] = (L->pe_local_passkey >> 16) & 0xFF;
            ev[11] = (L->pe_local_passkey >> 24) & 0xFF;
            bt_classic_send_event(ev, 12);
            if (bt_classic_ssp_run_passkey_entry(L)) {
                /* Peer (KeyboardOnly) entered the displayed passkey:
                 * received keypress notifications -> 0x3C sequence. */
                bt_classic_emit_peer_keypress(L);
                bt_classic_derive_ssp_key(L);
                bt_classic_simple_pairing_complete(L, 0x00);
                bt_classic_auth_success(L, 1);
            } else {
                bt_classic_simple_pairing_complete(L, 0x01); /* PE failed */
                bt_classic_auth_fail(L, 0x05);
            }
        } else {  /* OOB model (7.2.2): ask host for peer C/R if the
                   * peer signalled OOB data, else proceed with r_peer=0
                   * only when neither side can supply it (cannot happen
                   * here: model requires a flag; guest_oob alone also
                   * waits for the host reply). */
            L->auth_stage = BT_CLASSIC_AUTH_OOB_WAIT;
            bt_classic_ssp_ensure_local_oob(L);
            uint8_t ev[8];
            ev[0] = 0x35; ev[1] = 6;  /* Remote_OOB_Data_Request */
            memcpy(ev + 2, L->peer, 6);
            bt_classic_send_event(ev, 8);
        }
        return 1;
    }
    case 0x042C: /* User_Confirmation_Request_Reply: [BD_ADDR 6] */
        L = (len >= 9) ? bt_classic_link_by_peer(p + 3) : NULL;
        cyw43_bt_cmd_complete(op, len >= 9 ? p + 3 : NULL, len >= 9 ? 6 : 0);
        if (L && L->auth_stage == BT_CLASSIC_AUTH_USERCONF_WAIT) {
            bt_classic_derive_ssp_key(L);
            bt_classic_simple_pairing_complete(L, 0x00);
            bt_classic_auth_success(L, 1);
        }
        return 1;
    case 0x042D: /* User_Confirmation_Request_Negative_Reply */
        L = (len >= 9) ? bt_classic_link_by_peer(p + 3) : NULL;
        cyw43_bt_cmd_complete(op, len >= 9 ? p + 3 : NULL, len >= 9 ? 6 : 0);
        if (L && L->auth_stage == BT_CLASSIC_AUTH_USERCONF_WAIT) {
            bt_classic_simple_pairing_complete(L, 0x14);
            bt_classic_auth_fail(L, 0x05);
        }
        return 1;
    case 0x042E: { /* User_Passkey_Request_Reply: [addr][Numeric_Value 4] */
        L = (len >= 9) ? bt_classic_link_by_peer(p + 3) : NULL;
        cyw43_bt_cmd_complete(op, len >= 9 ? p + 3 : NULL, len >= 9 ? 6 : 0);
        if (L && L->auth_stage == BT_CLASSIC_AUTH_PASSKEY_WAIT && len >= 13) {
            L->pe_local_passkey = (uint32_t)p[9] | ((uint32_t)p[10] << 8) |
                                  ((uint32_t)p[11] << 16) |
                                  ((uint32_t)p[12] << 24);
            if (bt_classic_ssp_run_passkey_entry(L)) {
                /* KBxKB only: the peer ALSO entered on its keyboard, so
                 * its keypress notifications are received (-> 0x3C).
                 * Peer-display cases emit nothing: local entry is the
                 * Host's own Send_Keypress_Notification (0x0460). */
                if (L->guest_io_cap == 0x02 && L->peer_io_cap == 0x02)
                    bt_classic_emit_peer_keypress(L);
                bt_classic_derive_ssp_key(L);
                bt_classic_simple_pairing_complete(L, 0x00);
                bt_classic_auth_success(L, 1);
            } else {
                bt_classic_simple_pairing_complete(L, 0x01); /* PE failed */
                bt_classic_auth_fail(L, 0x05);
            }
        }
        return 1;
    }
    /* 0x042F User_Passkey_Request_Negative_Reply: handled in the
     * merged case above (opcode also carried the legacy
     * Extended_Inquiry form). */
    case 0x0430: { /* Remote_OOB_Data_Request_Reply: [addr][Hash_C 16][R 16]
                    * (Vol 4 Part E: C then R; 7.2.2 verification:
                    * Cb = f1(PKAx, PKBx, Rb, 0) must equal Hash_C.) */
        L = (len >= 9) ? bt_classic_link_by_peer(p + 3) : NULL;
        cyw43_bt_cmd_complete(op, len >= 9 ? p + 3 : NULL, len >= 9 ? 6 : 0);
        if (L && (L->auth_stage == BT_CLASSIC_AUTH_OOB_WAIT ||
                  L->auth_stage == BT_CLASSIC_AUTH_IOCAP_WAIT) &&
            len >= 3 + 6 + 32) {
            bt_classic_ssp_setup(L);
            bt_classic_ssp_ensure_local_oob(L);
            memcpy(L->oob_peer_hashc, p + 9, 16);
            memcpy(L->oob_r_peer, p + 25, 16);
            uint8_t ua[32], ub[32], expect[16];
            if (L->outgoing) {
                bt_ssp_xbe(L->ec_pub, ua);
                bt_ssp_xbe(L->ec_peer_pub, ub);
            } else {
                bt_ssp_xbe(L->ec_peer_pub, ua);
                bt_ssp_xbe(L->ec_pub, ub);
            }
            bt_ssp_f1(ua, ub, L->oob_r_peer, 0x00, expect);
            if (memcmp(expect, L->oob_peer_hashc, 16) != 0) {
                bt_classic_simple_pairing_complete(L, 0x04); /* confirm fail */
                bt_classic_auth_fail(L, 0x05);
                return 1;
            }
            /* Stage 2/4 nonces := exchanged randomizers by role. */
            if (L->outgoing) {
                memcpy(L->nonce_a, L->oob_r_local, 16);       /* Na = ra */
                memcpy(L->nonce_b, L->oob_r_peer, 16);        /* Nb = rb */
            } else {
                memcpy(L->nonce_a, L->oob_r_peer, 16);        /* Na = rb */
                memcpy(L->nonce_b, L->oob_r_local, 16);       /* Nb = ra */
            }
            L->ssp_model = BT_CLASSIC_SSP_MODEL_OOB;
            L->ssp_link_key_type = 0x05;
            L->nc_value = 0;
            bt_classic_derive_ssp_key(L);
            bt_classic_simple_pairing_complete(L, 0x00);
            bt_classic_auth_success(L, 1);
        }
        return 1;
    }
    case 0x0433: /* Remote_OOB_Data_Request_Negative_Reply */
        L = (len >= 9) ? bt_classic_link_by_peer(p + 3) : NULL;
        cyw43_bt_cmd_complete(op, len >= 9 ? p + 3 : NULL, len >= 9 ? 6 : 0);
        if (L && L->auth_stage == BT_CLASSIC_AUTH_OOB_WAIT) {
            bt_classic_simple_pairing_complete(L, 0x02); /* OOB not available */
            bt_classic_auth_fail(L, 0x05);
        }
        return 1;
    case 0x0434: /* IO_Capability_Request_Negative_Reply: SSP aborted */
        L = (len >= 9) ? bt_classic_link_by_peer(p + 3) : NULL;
        cyw43_bt_cmd_complete(op, len >= 9 ? p + 3 : NULL, len >= 9 ? 6 : 0);
        if (L && L->auth_stage == BT_CLASSIC_AUTH_IOCAP_WAIT) {
            bt_classic_simple_pairing_complete(L, 0x05); /* not supported */
            bt_classic_auth_fail(L, 0x05);
        }
        return 1;
    case 0x0429: { /* Add_SCO_Connection (legacy, 16B params: [handle 2]
                    * [tx_bw 4][rx_bw 4][max_latency 2][content_format 1]
                    * [retrans_effort 1][packet_type 2]) OR
                    * Accept_Synchronous_Connection (21B params: [BD_ADDR 6]
                    * [tx_bw 4][rx_bw 4][max_latency 2][voice_setting 2]
                    * [retrans_effort 1][packet_type 2]); the two forms are
                    * told apart by parameter length (spec Vol 4 Part E
                    * 7.3.x; btstack hci_cmd.h). Unknown ACL -> 0x02, no
                    * packet type in mask -> 0x12, SCO table full -> 0x0A. */
        uint32_t plen = (len >= 3) ? len - 3 : 0;
        if (plen == 16 && len >= 19) {
            uint16_t h = (uint16_t)(p[3] | ((uint16_t)p[4] << 8));
            uint32_t tx_bw = (uint32_t)p[5] | ((uint32_t)p[6] << 8) |
                             ((uint32_t)p[7] << 16) | ((uint32_t)p[8] << 24);
            uint32_t rx_bw = (uint32_t)p[9] | ((uint32_t)p[10] << 8) |
                             ((uint32_t)p[11] << 16) | ((uint32_t)p[12] << 24);
            uint16_t max_lat = (uint16_t)(p[13] | ((uint16_t)p[14] << 8));
            uint8_t cfmt = p[15];
            uint8_t retx = p[16];
            uint16_t pmask = (uint16_t)(p[17] | ((uint16_t)p[18] << 8));
            L = bt_classic_link_by_handle(h);
            if (!L) { cyw43_bt_cmd_status(op, 0x02); return 1; }
            bt_classic_sco_t *S = bt_classic_create_sco(
                L, pmask, retx, cfmt, tx_bw, rx_bw, max_lat);
            if (!S) {
                cyw43_bt_cmd_status(op,
                    bt_classic_sco_fail_status(L, pmask));
                return 1;
            }
            cyw43_bt_cmd_status(op, 0x00);
            bt_classic_announce_sco(S);
            return 1;
        }
        if (plen == 21 && len >= 24) {
            uint8_t peer[6];
            memcpy(peer, p + 3, 6);
            uint32_t tx_bw = (uint32_t)p[9] | ((uint32_t)p[10] << 8) |
                             ((uint32_t)p[11] << 16) | ((uint32_t)p[12] << 24);
            uint32_t rx_bw = (uint32_t)p[13] | ((uint32_t)p[14] << 8) |
                             ((uint32_t)p[15] << 16) | ((uint32_t)p[16] << 24);
            uint16_t max_lat = (uint16_t)(p[17] | ((uint16_t)p[18] << 8));
            uint16_t voice = (uint16_t)(p[19] | ((uint16_t)p[20] << 8));
            uint8_t retx = p[21];
            uint16_t pmask = (uint16_t)(p[22] | ((uint16_t)p[23] << 8));
            bt_classic_pending_t *pd = bt_classic_pending_find(peer);
            bt_classic_pending_clear(pd);
            L = bt_classic_link_by_peer(peer);
            if (!L) { cyw43_bt_cmd_status(op, 0x02); return 1; }
            bt_classic_sco_t *S = bt_classic_create_sco(
                L, pmask, retx, (uint8_t)(voice >> 8), tx_bw, rx_bw, max_lat);
            if (!S) {
                cyw43_bt_cmd_status(op,
                    bt_classic_sco_fail_status(L, pmask));
                return 1;
            }
            cyw43_bt_cmd_status(op, 0x00);
            bt_classic_announce_sco(S);
            return 1;
        }
        cyw43_bt_cmd_status(op, 0x12);  /* bad param length */
        return 1;
    }
    case 0x0428: { /* Setup_Synchronous_Connection: [handle 2][tx_bw 4]
                    * [rx_bw 4][max_latency 2][voice_setting 2]
                    * [retrans_effort 1][packet_type 2] (17B params) */
        if (len < 20) { cyw43_bt_cmd_status(op, 0x12); return 1; }
        uint16_t h = (uint16_t)(p[3] | ((uint16_t)p[4] << 8));
        uint32_t tx_bw = (uint32_t)p[5] | ((uint32_t)p[6] << 8) |
                         ((uint32_t)p[7] << 16) | ((uint32_t)p[8] << 24);
        uint32_t rx_bw = (uint32_t)p[9] | ((uint32_t)p[10] << 8) |
                         ((uint32_t)p[11] << 16) | ((uint32_t)p[12] << 24);
        uint16_t max_lat = (uint16_t)(p[13] | ((uint16_t)p[14] << 8));
        uint16_t voice = (uint16_t)(p[15] | ((uint16_t)p[16] << 8));
        uint8_t retx = p[17];
        uint16_t pmask = (uint16_t)(p[18] | ((uint16_t)p[19] << 8));
        L = bt_classic_link_by_handle(h);
        if (!L) { cyw43_bt_cmd_status(op, 0x02); return 1; }
        bt_classic_sco_t *S = bt_classic_create_sco(
            L, pmask, retx, (uint8_t)(voice >> 8), tx_bw, rx_bw, max_lat);
        if (!S) {
            cyw43_bt_cmd_status(op,
                bt_classic_sco_fail_status(L, pmask));
            return 1;
        }
        cyw43_bt_cmd_status(op, 0x00);
        bt_classic_announce_sco(S);
        return 1;
    }
    case 0x043D: { /* Enhanced_Setup_Synchronous_Connection (59B params,
                    * 7.1.45): ACL handle -> new SCO/eSCO link; existing
                    * eSCO handle -> modify (Changed event only). */
        if (len < 3 + 59) {
            cyw43_bt_cmd_status(op, 0x12);
            return 1;
        }
        uint16_t h = bt_enh_u16(p + 3);
        bt_classic_enh_sync_t o;
        bt_classic_parse_enh_sync(p + 3, &o);
        bt_classic_sco_t *ex = bt_classic_sco_by_handle(h);
        if (ex) {
            if (ex->link_type != 0x02) {
                /* 7.1.45: cannot be used to change a SCO link. */
                cyw43_bt_cmd_status(op, 0x0C);
                return 1;
            }
            const bt_classic_sco_pkt_t *pk =
                bt_classic_sco_pick_packet(o.pkt_mask);
            if (!pk || pk->esco != 1) {
                cyw43_bt_cmd_status(op, 0x12);
                return 1;
            }
            /* Only Packet_Type/Retransmission_Effort/Max_Latency may
             * be modified (7.1.45); coding formats stay as created. */
            ex->max_latency = o.max_latency;
            ex->retrans_effort = o.retx;
            ex->packet_type = pk->type;
            ex->tx_interval = pk->interval;
            ex->retx_interval =
                bt_classic_sco_retx_window(pk, o.retx);
            ex->rx_pkt_len = pk->len;
            ex->tx_pkt_len = pk->len;
            cyw43_bt_cmd_status(op, 0x00);
            bt_classic_queue_sync_changed(ex);
            return 1;
        }
        L = bt_classic_link_by_handle(h);
        if (!L) { cyw43_bt_cmd_status(op, 0x02); return 1; }
        bt_classic_sco_t *S = bt_classic_create_sco_ex(
            L, o.pkt_mask, o.retx, o.txcf[0], o.tx_bw, o.rx_bw,
            o.max_latency, o.txcf, o.rxcf, o.incf, o.outcf,
            o.tx_frame, o.rx_frame);
        if (!S) {
            cyw43_bt_cmd_status(op,
                bt_classic_sco_fail_status(L, o.pkt_mask));
            return 1;
        }
        cyw43_bt_cmd_status(op, 0x00);
        bt_classic_announce_sco(S);
        return 1;
    }
    case 0x043E: { /* Enhanced_Accept_Synchronous_Connection_Request
                    * (63B params, 7.1.46): BD_ADDR form of the above. */
        if (len < 3 + 63) {
            cyw43_bt_cmd_status(op, 0x12);
            return 1;
        }
        uint8_t peer[6];
        memcpy(peer, p + 3, 6);
        bt_classic_enh_sync_t o;
        bt_classic_parse_enh_sync(p + 3 + 4, &o);
        bt_classic_pending_t *pd = bt_classic_pending_find(peer);
        bt_classic_pending_clear(pd);
        L = bt_classic_link_by_peer(peer);
        if (!L) { cyw43_bt_cmd_status(op, 0x02); return 1; }
        bt_classic_sco_t *S = bt_classic_create_sco_ex(
            L, o.pkt_mask, o.retx, o.txcf[0], o.tx_bw, o.rx_bw,
            o.max_latency, o.txcf, o.rxcf, o.incf, o.outcf,
            o.tx_frame, o.rx_frame);
        if (!S) {
            cyw43_bt_cmd_status(op,
                bt_classic_sco_fail_status(L, o.pkt_mask));
            return 1;
        }
        cyw43_bt_cmd_status(op, 0x00);
        bt_classic_announce_sco(S);
        return 1;
    }
    case 0x0801: { /* Hold_Mode: [handle 2][max_interval 2][min_interval 2] */
        uint16_t h = (len >= 5) ? (uint16_t)(p[3] | ((uint16_t)p[4] << 8)) : 0;
        L = bt_classic_link_by_handle(h);
        if (!L) { cyw43_bt_cmd_complete_st(op, 0x02, NULL, 0); return 1; }
        if (L->power_mode != BT_CLASSIC_MODE_ACTIVE) {
            cyw43_bt_cmd_complete_st(op, 0x0C, NULL, 0); return 1;
        }
        uint16_t mx = (len >= 7) ? (uint16_t)(p[5] | ((uint16_t)p[6] << 8)) : 0;
        uint16_t mn = (len >= 9) ? (uint16_t)(p[7] | ((uint16_t)p[8] << 8)) : 0;
        L->hold_max_iv = mx; L->hold_min_iv = mn;
        uint16_t iv = bt_classic_pick_interval(mn, mx, 0x0400);
        cyw43_bt_cmd_complete(op, NULL, 0);
        bt_classic_power_enter(L, BT_CLASSIC_MODE_HOLD, iv);
        return 1;
    }
    case 0x0803: { /* Sniff_Mode_Request: [handle 2][max_iv 2][min_iv 2]
                    * [attempt 2][timeout 2] (10B params) */
        uint16_t h = (len >= 5) ? (uint16_t)(p[3] | ((uint16_t)p[4] << 8)) : 0;
        L = bt_classic_link_by_handle(h);
        if (!L) { cyw43_bt_cmd_complete_st(op, 0x02, NULL, 0); return 1; }
        if (L->power_mode == BT_CLASSIC_MODE_HOLD ||
            L->power_mode == BT_CLASSIC_MODE_PARK) {
            cyw43_bt_cmd_complete_st(op, 0x0C, NULL, 0); return 1;
        }
        uint16_t mx = (len >= 7) ? (uint16_t)(p[5] | ((uint16_t)p[6] << 8)) : 0;
        uint16_t mn = (len >= 9) ? (uint16_t)(p[7] | ((uint16_t)p[8] << 8)) : 0;
        L->sniff_max_iv = mx; L->sniff_min_iv = mn;
        L->sniff_attempt = (len >= 11) ? (uint16_t)(p[9] | ((uint16_t)p[10] << 8)) : 0;
        L->sniff_timeout = (len >= 13) ? (uint16_t)(p[11] | ((uint16_t)p[12] << 8)) : 0;
        uint16_t iv = bt_classic_pick_interval(mn, mx, 0x03E8);
        cyw43_bt_cmd_complete(op, NULL, 0);
        if (L->power_mode == BT_CLASSIC_MODE_SNIFF) {
            /* Re-negotiation while sniffing: re-anchor at the new
             * interval and re-report (Max Slots unchanged, still 1). */
            L->sniff_interval = iv;
            bt_classic_sniff_reanchor(L);
            bt_classic_queue_mode_change(L, BT_CLASSIC_MODE_SNIFF, iv);
        } else {
            bt_classic_power_enter(L, BT_CLASSIC_MODE_SNIFF, iv);
        }
        return 1;
    }
    case 0x0804: { /* Exit_Sniff_Mode: [handle 2] */
        uint16_t h = (len >= 5) ? (uint16_t)(p[3] | ((uint16_t)p[4] << 8)) : 0;
        L = bt_classic_link_by_handle(h);
        if (!L) { cyw43_bt_cmd_complete_st(op, 0x02, NULL, 0); return 1; }
        if (L->power_mode != BT_CLASSIC_MODE_SNIFF) {
            cyw43_bt_cmd_complete_st(op, 0x0C, NULL, 0); return 1;
        }
        cyw43_bt_cmd_complete(op, NULL, 0);
        bt_classic_power_exit_active(L);
        return 1;
    }
    case 0x0805: { /* Park_Mode: [handle 2][max_beacon_iv 2][min_beacon_iv 2] */
        uint16_t h = (len >= 5) ? (uint16_t)(p[3] | ((uint16_t)p[4] << 8)) : 0;
        L = bt_classic_link_by_handle(h);
        if (!L) { cyw43_bt_cmd_complete_st(op, 0x02, NULL, 0); return 1; }
        if (L->power_mode != BT_CLASSIC_MODE_ACTIVE) {
            cyw43_bt_cmd_complete_st(op, 0x0C, NULL, 0); return 1;
        }
        uint16_t mx = (len >= 7) ? (uint16_t)(p[5] | ((uint16_t)p[6] << 8)) : 0;
        uint16_t mn = (len >= 9) ? (uint16_t)(p[7] | ((uint16_t)p[8] << 8)) : 0;
        L->park_max_iv = mx; L->park_min_iv = mn;
        uint16_t iv = bt_classic_pick_interval(mn, mx, 0x03E8);
        cyw43_bt_cmd_complete(op, NULL, 0);
        bt_classic_power_enter(L, BT_CLASSIC_MODE_PARK, iv);
        return 1;
    }
    case 0x0806: { /* Exit_Park_Mode: [handle 2] */
        uint16_t h = (len >= 5) ? (uint16_t)(p[3] | ((uint16_t)p[4] << 8)) : 0;
        L = bt_classic_link_by_handle(h);
        if (!L) { cyw43_bt_cmd_complete_st(op, 0x02, NULL, 0); return 1; }
        if (L->power_mode != BT_CLASSIC_MODE_PARK) {
            cyw43_bt_cmd_complete_st(op, 0x0C, NULL, 0); return 1;
        }
        cyw43_bt_cmd_complete(op, NULL, 0);
        bt_classic_power_exit_active(L);
        return 1;
    }
    case 0x080C: { /* Read_Link_Policy_Settings [handle 2] -> CC(status,
                    * handle, settings): settings stored (default
                    * hold|sniff|park enabled = 0x000E). The 6-byte form
                    * is the park-parameters alias noted in the header. */
        if (len >= 9 && (len - 3) >= 6) {
            /* Park alias (task-text opcode): fall through to park logic
             * by re-dispatching through the 0x0805 shape. */
            uint16_t h = (uint16_t)(p[3] | ((uint16_t)p[4] << 8));
            L = bt_classic_link_by_handle(h);
            if (!L) { cyw43_bt_cmd_complete_st(op, 0x02, NULL, 0); return 1; }
            if (L->power_mode != BT_CLASSIC_MODE_ACTIVE) {
                cyw43_bt_cmd_complete_st(op, 0x0C, NULL, 0); return 1;
            }
            uint16_t mx = (uint16_t)(p[5] | ((uint16_t)p[6] << 8));
            uint16_t mn = (uint16_t)(p[7] | ((uint16_t)p[8] << 8));
            L->park_max_iv = mx; L->park_min_iv = mn;
            uint16_t iv = bt_classic_pick_interval(mn, mx, 0x03E8);
            cyw43_bt_cmd_complete(op, NULL, 0);
            bt_classic_power_enter(L, BT_CLASSIC_MODE_PARK, iv);
            return 1;
        }
        uint16_t h = (len >= 5) ? (uint16_t)(p[3] | ((uint16_t)p[4] << 8)) : 0;
        L = bt_classic_link_by_handle(h);
        uint16_t settings = L ? (L->link_policy ? L->link_policy : 0x000E) : 0x000E;
        uint8_t v[4];
        v[0] = h & 0xFF; v[1] = (h >> 8) & 0xFF;
        v[2] = settings & 0xFF; v[3] = (settings >> 8) & 0xFF;
        cyw43_bt_cmd_complete(op, v, 4);
        return 1;
    }
    case 0x080D: { /* Write_Link_Policy_Settings: [handle 2][settings 2]
                    * (stored; mode entry stays permissive in this model) */
        uint16_t h = (len >= 5) ? (uint16_t)(p[3] | ((uint16_t)p[4] << 8)) : 0;
        L = bt_classic_link_by_handle(h);
        if (L && len >= 7)
            L->link_policy = (uint16_t)(p[5] | ((uint16_t)p[6] << 8));
        cyw43_bt_cmd_complete(op, NULL, 0);
        return 1;
    }
    case 0x0811: { /* Sniff_Subrating: [handle 2][max_latency 2]
                    * [min_remote_timeout 2][min_local_timeout 2].
                    * No event in spec (CC only). Stored + applied to
                    * the sniff anchor period; accepted before sniff
                    * entry as a pending subrating (documented). */
        uint16_t h = (len >= 5) ? (uint16_t)(p[3] | ((uint16_t)p[4] << 8)) : 0;
        L = bt_classic_link_by_handle(h);
        if (!L) { cyw43_bt_cmd_complete_st(op, 0x02, NULL, 0); return 1; }
        L->subrating_on = 1;
        L->sub_max_latency = (len >= 7) ? (uint16_t)(p[5] | ((uint16_t)p[6] << 8)) : 0;
        L->sub_min_remote_to = (len >= 9) ? (uint16_t)(p[7] | ((uint16_t)p[8] << 8)) : 0;
        L->sub_min_local_to = (len >= 11) ? (uint16_t)(p[9] | ((uint16_t)p[10] << 8)) : 0;
        if (L->power_mode == BT_CLASSIC_MODE_SNIFF)
            bt_classic_sniff_reanchor(L);
        cyw43_bt_cmd_complete(op, NULL, 0);
        return 1;
    }
    case 0x0419: /* Remote_Name_Request (spec opcode): [addr][scan][clock] */
        if ((len - 3) == 9) return bt_classic_do_remote_name(op, p, len);
        cyw43_bt_cmd_complete_st(op, 0x12, NULL, 0);
        return 1;
    case 0x0807: { /* Task-text "Pause_Encryption" alias (short form
                    * only): [handle 2][pause 1 (1=pause, 0=resume)];
                    * plen==2 ([handle]) means pause. NOTE: there is no
                    * HCI Pause_Encryption command in the spec — 0x0807
                    * is QoS_Setup (Link Policy OCF 0x07, 20B params,
                    * still falls through unhandled/generic below) and
                    * encryption pause is an LMP procedure (Vol 2 Part H
                    * 1.1) embedded in Switch_Role / Refresh_Encryption_Key
                    * (0x0C53). The plen==9 form keeps the pre-existing
                    * Remote_Name_Request acceptance on this opcode.
                    * Pause: E0 ciphering suspends both directions until
                    * resume (fresh Kc + Refresh Complete event). */
        uint32_t plen = (len >= 3) ? len - 3 : 0;
        if (plen == 9) return bt_classic_do_remote_name(op, p, len);
        if (plen == 2 || plen == 3) {
            uint16_t h = (uint16_t)(p[3] | ((int)p[4] << 8));
            int pause = (plen == 3) ? (p[5] != 0) : 1;
            L = bt_classic_link_by_handle(h);
            if (!L) { cyw43_bt_cmd_complete_st(op, 0x02, NULL, 0); return 1; }
            if (!L->encrypted) {
                cyw43_bt_cmd_complete_st(op, 0x0C, NULL, 0); return 1;
            }
            cyw43_bt_cmd_complete(op, NULL, 0);
            if (pause) {
                L->enc_paused = 1;
            } else if (L->enc_paused) {
                if (bt_classic_encryption_setup(L))
                    bt_classic_queue_enc_key_refresh(L);
            }
            return 1;
        }
        return 0;  /* QoS_Setup form: generic handling by caller */
    }
    case 0x1408: /* Read_Encryption_Key_Size (spec: Status Params
                  * OGF 0x05 OCF 0x08); 0x1008 below is the pre-existing
                  * alias kept for main-tree test compatibility. */
    case 0x1008: { /* Read_Encryption_Key_Size: [handle] -> actual
                    * negotiated length (0 when not encrypted) */
        uint16_t h = (len >= 5) ? (uint16_t)(p[3] | ((int)p[4] << 8)) : 0;
        L = bt_classic_link_by_handle(h);
        uint8_t v[3];
        v[0] = h & 0xFF; v[1] = (h >> 8) & 0xFF;
        v[2] = (L && L->encrypted) ? L->enc_key_len : 0;
        cyw43_bt_cmd_complete(op, v, 3);
        return 1;
    }
    case 0x1405: { /* Read_RSSI: [handle] -> -56 dBm fake peer value */
        uint16_t h = (len >= 5) ? (uint16_t)(p[3] | ((int)p[4] << 8)) : 0;
        uint8_t v[3];
        v[0] = h & 0xFF; v[1] = (h >> 8) & 0xFF; v[2] = 0xC8;
        cyw43_bt_cmd_complete(op, v, 3);
        return 1;
    }
    case 0x1403: { /* Read_Link_Quality: [handle] -> 255 (perfect) */
        uint16_t h = (len >= 5) ? (uint16_t)(p[3] | ((int)p[4] << 8)) : 0;
        uint8_t v[3];
        v[0] = h & 0xFF; v[1] = (h >> 8) & 0xFF; v[2] = 0xFF;
        cyw43_bt_cmd_complete(op, v, 3);
        return 1;
    }
    case 0x080B: { /* Switch_Role (spec opcode, Link Policy OCF 0x0B):
                    * [BD_ADDR 6][role 1: 0=central, 1=peripheral].
                    * Embedded pause/resume on encrypted links (Part H
                    * 1.1, Part F 4.11): Refresh Complete precedes the
                    * Role Change event. Requesting the current role is
                    * a successful no-op (CC only, no event). */
        if (len < 3 + 7) { cyw43_bt_cmd_complete_st(op, 0x12, NULL, 0); return 1; }
        L = bt_classic_link_by_peer(p + 3);
        if (!L) { cyw43_bt_cmd_complete_st(op, 0x02, NULL, 0); return 1; }
        cyw43_bt_cmd_complete(op, NULL, 0);
        bt_classic_switch_role(L, p[9] == 0);
        return 1;
    }
    case 0x0809: { /* Role_Discovery (spec, plen 2): [handle] ->
                    * [handle][role]. Task-text alias form (plen 7):
                    * [BD_ADDR 6][role 1] treated as Switch_Role — the
                    * task text cites 0x0809 for the switch, but 0x0809
                    * is Role_Discovery and Switch_Role is 0x080B. */
        uint32_t plen = (len >= 3) ? len - 3 : 0;
        if (plen == 7) {
            L = bt_classic_link_by_peer(p + 3);
            if (!L) { cyw43_bt_cmd_complete_st(op, 0x02, NULL, 0); return 1; }
            cyw43_bt_cmd_complete(op, NULL, 0);
            bt_classic_switch_role(L, p[9] == 0);
            return 1;
        }
        uint16_t h = (len >= 5) ? (uint16_t)(p[3] | ((int)p[4] << 8)) : 0;
        L = bt_classic_link_by_handle(h);
        uint8_t v[3];
        v[0] = h & 0xFF; v[1] = (h >> 8) & 0xFF;
        v[2] = (L && !L->outgoing) ? 1 : 0;  /* 0 central, 1 peripheral */
        cyw43_bt_cmd_complete(op, v, 3);
        return 1;
    }
    case 0x0C53: { /* Refresh_Encryption_Key: [handle]. Pauses and
                    * resumes encryption with a refreshed key (Part H
                    * 1.3); completion -> Encryption Key Refresh
                    * Complete (0x30). Not-encrypted -> Command
                    * Disallowed (0x0C), unknown handle -> 0x02. */
        uint16_t h = (len >= 5) ? (uint16_t)(p[3] | ((int)p[4] << 8)) : 0;
        L = bt_classic_link_by_handle(h);
        if (!L) { cyw43_bt_cmd_complete_st(op, 0x02, NULL, 0); return 1; }
        if (!L->encrypted) {
            cyw43_bt_cmd_complete_st(op, 0x0C, NULL, 0); return 1;
        }
        cyw43_bt_cmd_complete(op, NULL, 0);
        if (bt_classic_encryption_setup(L))
            bt_classic_queue_enc_key_refresh(L);
        else
            bt_classic_encryption_change(L, 0x25, 0);
        return 1;
    }
    case 0x0C57: { /* Read_Local_OOB_Data: -> [Hash_C 16][Randomizer_R 16]
                    * (Vol 4 Part E). C = f1(PKAx, PKBx, r_a, 0) needs
                    * both public keys, so in this harness it is taken
                    * from the current/first link's Phase-1 exchange;
                    * with no link, a scratch setup is used (documented
                    * simplification). r_a is generated once per link
                    * and kept stable for the pairing (7.2.2 step 2). */
        L = NULL;
        for (int i = 0; i < BT_CLASSIC_MAX_LINKS; i++)
            if (bt_classic_links[i].in_use) { L = &bt_classic_links[i]; break; }
        static bt_classic_link_t scratch;
        if (!L) {
            memset(&scratch, 0, sizeof(scratch));
            scratch.in_use = 1;
            scratch.outgoing = 1;
            L = &scratch;
        }
        bt_classic_ssp_setup(L);
        bt_classic_ssp_ensure_local_oob(L);
        uint8_t ua[32], ub[32], v[32];
        if (L->outgoing) {
            bt_ssp_xbe(L->ec_pub, ua);
            bt_ssp_xbe(L->ec_peer_pub, ub);
        } else {
            bt_ssp_xbe(L->ec_peer_pub, ua);
            bt_ssp_xbe(L->ec_pub, ub);
        }
        bt_ssp_f1(ua, ub, L->oob_r_local, 0x00, v);
        memcpy(v + 16, L->oob_r_local, 16);
        cyw43_bt_cmd_complete(op, v, 32);
        return 1;
    }
    case 0x0C84: { /* Set_Min_Encryption_Key_Size: [min 1] (Vol 4 Part E;
                    * Controller & Baseband OCF 0x84). Sets local L_min
                    * for SUBSEQUENT negotiations only (existing links
                    * unaffected). Invalid (>16 or 0) -> 0x12. */
        uint8_t mn = (len >= 4) ? p[3] : 0;
        if (mn < 1 || mn > 16) {
            cyw43_bt_cmd_complete_st(op, 0x12, NULL, 0); return 1;
        }
        bt_classic_local_key_lmin = mn;
        cyw43_bt_cmd_complete(op, NULL, 0);
        return 1;
    }
    case 0x0C47: /* Write_Simple_Pairing_Mode: [enable] */
        bt_classic_ssp_default = (len >= 4) ? (p[3] != 0) : 0;
        cyw43_bt_cmd_complete(op, NULL, 0);
        return 1;
    case 0x0C79: { /* Read_Secure_Connections_Host_Support (Vol 4 Part E
                     * 7.3.91): -> [support]. Controller bit always 1. */
        uint8_t v[1] = {(uint8_t)(bt_classic_sc_host_support ? 1 : 0)};
        cyw43_bt_cmd_complete(op, v, 1);
        return 1;
    }
    case 0x0C7A: /* Write_Secure_Connections_Host_Support (7.3.92):
                  * [enable]. Spec default disabled; affects links
                  * authenticated afterwards (existing links unchanged). */
        if (len >= 4) bt_classic_sc_host_support = (p[3] != 0);
        cyw43_bt_cmd_complete(op, NULL, 0);
        return 1;
    case 0x0C6A: /* Spec opcode is Write_Best_Effort_Flush_Timeout
                  * ([handle 2][timeout 4]); the pre-existing model
                  * alias treated a 1-octet parameter as SSP/SC enable.
                  * Disambiguate by parameter length (len includes the
                  * 3-octet HCI header): 6 params -> best-effort (stored
                  * no-op), 1 param -> legacy SC-enable alias (also sets
                  * SC host support so both spellings enable SC). */
        if (len >= 9) {
            /* best-effort flush timeout: accepted, no model effect */
        } else if (len >= 4) {
            bt_classic_ssp_default = (p[3] != 0);
            bt_classic_sc_host_support = (p[3] != 0);
        }
        cyw43_bt_cmd_complete(op, NULL, 0);
        return 1;
    case 0x0460: { /* Send_Keypress_Notification (Vol 4 Part E 7.3.63):
                    * [BD_ADDR 6][Notification_Type 1]. Host (KeyboardOnly
                    * side) informs the remote device of key entry; the
                    * controller forwards via LMP (internal model: no
                    * peer-visible packet, command chain only). The
                    * return parameters are [Status][BD_ADDR]. */
        uint8_t rp[6];
        if (len >= 9) memcpy(rp, p + 3, 6); else memset(rp, 0, 6);
        cyw43_bt_cmd_complete(op, rp, 6);  /* status byte prepended */
        return 1;
    }
    case 0x0C13: /* Write_Class_Of_Device: [CoD 3] */
        if (len >= 6)
            bt_classic_local_cod = (uint32_t)p[3] | ((uint32_t)p[4] << 8) |
                                   ((uint32_t)p[5] << 16);
        cyw43_bt_cmd_complete(op, NULL, 0);
        return 1;
    case 0x0C24: { /* Read_Class_Of_Device -> [CoD 3] */
        uint8_t v[3];
        v[0] = bt_classic_local_cod & 0xFF;
        v[1] = (bt_classic_local_cod >> 8) & 0xFF;
        v[2] = (bt_classic_local_cod >> 16) & 0xFF;
        cyw43_bt_cmd_complete(op, v, 3);
        return 1;
    }
    case 0x0C3C: case 0x0C3D: /* Write_Inquiry/Page_Scan_Activity */
    case 0x0C42: case 0x0C46: /* Write_Inquiry/Page_Scan_Type */
    case 0x0417:              /* Master_Link_Key */
        cyw43_bt_cmd_complete(op, NULL, 0);
        return 1;
    default:
        return 0;
    }
}

/* ---- room RX (ethertype 0x88B7) ---- */
static void bt_classic_handle_room_frame(const uint8_t *frame, int len) {
    if (len < 27) return;
    const uint8_t *pl = frame + 14;
    const uint8_t *src = pl;          /* sender BD_ADDR */
    const uint8_t *dst = pl + 6;
    uint8_t op = pl[12];
    const uint8_t *data = pl + 13;
    int dlen = len - 27;
    if (memcmp(dst, cyw43.bt_local_addr, 6) != 0) return;
    if (memcmp(frame + 6, cyw43.mac_addr, 6) == 0) return;  /* own echo */
    switch (op) {
    case 0xC0: { /* ACL relay: [acl_len u16][acl payload...] */
        if (dlen < 2) return;
        int alen = data[0] | ((int)data[1] << 8);
        if (alen < 4 || 2 + alen > dlen || alen > 1044) return;
        bt_classic_link_t *L = bt_classic_link_by_peer(src);
        if (!L) return;
        uint8_t acl[1048];
        memcpy(acl, data + 2, (size_t)alen);
        /* Encrypted link: decrypt with the next RX packet counter,
         * rewrite handle/CID in the clear, then re-cipher with the
         * same packet keystream for delivery across our HCI boundary
         * (the sender ciphered exactly these bytes). AES-CCM: sender
         * direction is opposite our TX direction (peer is Central iff
         * we are not outgoing); MIC verified, plaintext re-MICed. */
        uint32_t e0clk = 0;
        uint64_t ccmctr = 0;
        int ccm_dir = 0, ccm_plain = 0;
        int ciphered = L->encrypted && !L->enc_paused && alen > 4;
        if (ciphered && L->ccm_active) {
            ccm_dir = L->outgoing ? 1 : 0;
            ccmctr = L->ccm_rx_ctr++;
            int n = bt_ccm_acl_pkt(L->aes_key, L->ccm_iv, ccmctr, ccm_dir,
                                   acl + 4, alen - 4, acl + 4,
                                   (int)sizeof(acl) - 4, 1);
            if (n < 0) { L->mic_failures++; return; }
            ccm_plain = n;
        } else if (ciphered) {
            e0clk = L->e0_rx_clk++;
            bt_classic_e0_packet(L, e0clk, acl + 4, alen - 4);
        }
        /* Rewrite the handle to OUR handle for this link, and the CID
         * to the destination CID our guest stack allocated. */
        acl[0] = L->handle & 0xFF;
        acl[1] = (uint8_t)((acl[1] & 0xF0) | (L->handle >> 8));
        if (alen >= 8) {
            uint16_t rcid = (uint16_t)(acl[6] | ((int)acl[7] << 8));
            bt_classic_channel_t *rch = bt_classic_ch_by_cid_us(L, rcid);
            if (rch && rch->cid_guest) {
                acl[6] = rch->cid_guest & 0xFF;
                acl[7] = (rch->cid_guest >> 8) & 0xFF;
            }
        }
        if (ciphered && L->ccm_active) {
            int n = bt_ccm_acl_pkt(L->aes_key, L->ccm_iv, ccmctr, ccm_dir,
                                   acl + 4, ccm_plain, acl + 4,
                                   (int)sizeof(acl) - 4, 0);
            if (n < 0) return;
            alen = 4 + n;
            acl[2] = (alen - 4) & 0xFF; acl[3] = ((alen - 4) >> 8) & 0xFF;
        } else if (ciphered) bt_classic_e0_packet(L, e0clk, acl + 4, alen - 4);
        /* Park/Sniff/Hold: room-relayed ACL batches at the anchor too. */
        if (L->power_mode != BT_CLASSIC_MODE_ACTIVE) {
            bt_classic_defq_push(L, 0, acl, alen, 1, 0);
            break;
        }
        cyw43_bt_queue_hci(0x02, acl, alen);
        break;
    }
    case 0xC1: { /* CONNECT_REQ: incoming ACL link from a room peer */
        bt_classic_link_t *L = bt_classic_link_alloc(src, 0);
        if (L) bt_classic_queue_conn_complete(L, 0x00);
        break;
    }
    case 0xC2: { /* DISCONNECT */
        bt_classic_link_t *L = bt_classic_link_by_peer(src);
        if (L) bt_classic_teardown(L, 0x13);
        break;
    }
    case 0xC3: { /* SCO relay: [acl_handle u16][link_type 1]
                * [sco_len u16][sco_data...] (format at room_tx) */
        if (dlen < 5) return;
        int slen = data[3] | ((int)data[4] << 8);
        if (slen < 0 || slen > BT_CLASSIC_SCO_MAX_DATA ||
            5 + slen > dlen)
            return;
        bt_classic_link_t *L = bt_classic_link_by_peer(src);
        if (!L) return;
        bt_classic_sco_t *S = bt_classic_sco_by_acl(L->handle);
        if (!S) return;  /* no receiver-side SCO link: drop */
        uint8_t pkt[2 + BT_CLASSIC_SCO_MAX_DATA];
        pkt[0] = (uint8_t)(S->handle & 0xFF);
        pkt[1] = (uint8_t)((S->handle >> 8) & 0x0F);  /* PB=00, BC=00 */
        if (slen > 0) memcpy(pkt + 2, data + 5, (size_t)slen);
        /* SCO bypasses ACL power-mode deferral (sync slots reserved),
         * same as bt_classic_test_inject_sco. */
        cyw43_bt_queue_hci(0x03, pkt, 2 + slen);
        break;
    }
    default:
        break;
    }
}

/* ---- H2B ACL entry (guest -> controller): returns 1 when the packet
 * belonged to a classic link and was consumed by the fake peer.
 * While the link's power mode is not Active the raw guest packet is
 * deferred (kind=1) and (re)processed at the next anchor/wake; the
 * raw worker below is what flush replays call. ---- */
static int bt_classic_handle_h2b_acl(const uint8_t *p, int len) {
    if (p && len >= 6) {
        uint16_t handle = (uint16_t)(p[0] | (((uint16_t)p[1] & 0x0F) << 8));
        bt_classic_link_t *L = bt_classic_link_by_handle(handle);
        if (L && L->power_mode != BT_CLASSIC_MODE_ACTIVE && !L->defq_bypass) {
            bt_classic_defq_push(L, 1, p, len, 0, 0);
            return 1;
        }
    }
    return bt_classic_handle_h2b_acl_raw(p, len);
}
static int bt_classic_handle_h2b_acl_raw(const uint8_t *p, int len) {
    if (len < 8) return 0;
    uint16_t handle = (uint16_t)(p[0] | (((uint16_t)p[1] & 0x0F) << 8));
    uint8_t pb = (uint8_t)((p[1] >> 4) & 3);
    bt_classic_link_t *L = bt_classic_link_by_handle(handle);
    if (!L) return 0;
    if (pb != 2) return 1;  /* continuation/flush fragments: swallowed */
    /* Encrypted link: bytes after the 4B ACL header arrive ciphered;
     * decrypt with the next RX packet counter before parsing. */
    uint8_t buf[1100];
    const uint8_t *q = p;
    int efflen = len;
    if (L->encrypted && !L->enc_paused) {
        if (len > (int)sizeof(buf)) return 1;
        memcpy(buf, p, (size_t)len);
        if (L->ccm_active) {
            /* AES-CCM: decrypt ct||MIC, verify MIC (Part H 9.5:
             * failure = authentication failure, packet dropped; the
             * payload counter is still consumed). RX direction is
             * opposite TX: guest Central -> us = 0 iff outgoing. */
            int dir = L->outgoing ? 0 : 1;
            int n = bt_ccm_acl_pkt(L->aes_key, L->ccm_iv, L->ccm_rx_ctr++,
                                   dir, buf + 4, len - 4, buf + 4,
                                   (int)sizeof(buf) - 4, 1);
            if (n < 0) { L->mic_failures++; return 1; }
            efflen = 4 + n;
        } else {
            bt_classic_e0_packet(L, L->e0_rx_clk++, buf + 4, len - 4);
        }
        q = buf;
    }
    uint16_t cid = (uint16_t)(q[6] | ((int)q[7] << 8));
    int l2len = q[4] | ((int)q[5] << 8);
    /* PDU Length excludes the CID octets (§3.3.1), so the payload
     * after the 4-octet Basic header is exactly l2len octets. */
    int paylen = l2len;
    if (paylen < 0 || 8 + paylen > efflen) return 1;
    if (cid == 0x0001) {
        bt_classic_l2cap_signaling(L, q + 8, paylen);
        return 1;
    }
    bt_classic_channel_t *ch = bt_classic_ch_by_cid_us(L, cid);
    if (!ch) return 1;  /* unknown CID on a classic handle: drop */
    if (ch->cfg_reconf) return 1;  /* CONFIG: data suspended (§7.1) */
    if (ch->open && bt_classic_ch_numbered(ch)) {
        int frame_len = paylen;
        if (ch->fcs_present) {
            /* Verify the 3.3.5 FCS over the Basic L2CAP header +
             * frame (bytes q+4 .. q+8+paylen-2, post-decryption so
             * encrypted links verify in the clear). On mismatch the
             * PDU is ignored entirely (3.3.7) — no delivery, no ack,
             * no sequence advance; the peer's timer/REJ recovers. */
            uint16_t got, calc;
            if (paylen < 2) return 1;
            got = (uint16_t)(q[8 + paylen - 2] |
                             ((uint16_t)q[8 + paylen - 1] << 8));
            calc = bt_classic_l2cap_fcs16(q + 4, 4 + paylen - 2);
            if (got != calc) return 1;
            frame_len = paylen - 2;
        }
        bt_classic_ertm_rx(L, ch, q + 8, frame_len);
    } else {
        bt_classic_l2cap_data(L, ch, q + 8, paylen);
    }
    return 1;
}

/* ---- test hooks (cyw43.h) ---- */
void bt_classic_test_reset(void) {
    bt_classic_reset_state();
}
static int bt_classic_h2b_ring_push(uint8_t type, const uint8_t *pkt, int len);
static int bt_classic_acl_ring_push(const uint8_t *acl, int len) {
    if (!acl || len < 4 || len > 1028) return -1;
    return bt_classic_h2b_ring_push(0x02, acl, len);
}
static int bt_classic_h2b_ring_push(uint8_t type, const uint8_t *pkt, int len) {
    uint32_t in, out, avail, pktlen;
    if (!pkt || len < 0 || len > 1028) return -1;
    const uint8_t *acl = pkt;
    in = bt_ram_rd32(0x2000) & 0xFFF;
    out = cyw43.bt_h2b_out & 0xFFF;
    avail = (in - out) & 0xFFF;
    pktlen = 4 + ((uint32_t)(len + 3) & ~3u);
    if (pktlen + 4 > 0xFFF - avail) return -1;
    cyw43.bt_ram[(in + 0) & 0xFFF] = len & 0xFF;
    cyw43.bt_ram[(in + 1) & 0xFFF] = (len >> 8) & 0xFF;
    cyw43.bt_ram[(in + 2) & 0xFFF] = 0;
    cyw43.bt_ram[(in + 3) & 0xFFF] = type;  /* ACL 0x02 / SCO 0x03 */
    for (int i = 0; i < len; i++)
        cyw43.bt_ram[(in + 4 + i) & 0xFFF] = acl[i];
    for (uint32_t i = (uint32_t)len; i < (pktlen - 4); i++)
        cyw43.bt_ram[(in + 4 + i) & 0xFFF] = 0;
    bt_ram_wr32(0x2000, (in + pktlen) & 0xFFF);
    cyw43_bt_hci_poll();
    return len;
}
int bt_classic_test_hci_acl(const uint8_t *acl, int len) {
    return bt_classic_acl_ring_push(acl, len);
}
int bt_classic_test_add_peer(const uint8_t addr[6], uint32_t cod,
                             const char *name) {
    bt_classic_peer_t *P = bt_classic_peer_ensure(addr);
    if (!P) return 0;
    P->cod = cod;
    if (name) {
        strncpy(P->name, name, sizeof(P->name) - 1);
        P->name[sizeof(P->name) - 1] = 0;
    }
    return 1;
}
int bt_classic_test_peer_count(void) {
    int n = 0;
    for (int i = 0; i < BT_CLASSIC_MAX_PEERS; i++)
        if (bt_classic_peers[i].valid) n++;
    return n;
}
void bt_classic_test_set_pin(const uint8_t addr[6], const uint8_t *pin,
                             int len) {
    bt_classic_peer_t *P = bt_classic_peer_ensure(addr);
    if (!P) return;
    if (len > 16) len = 16;
    if (len < 0) len = 0;
    memset(P->pin, 0, sizeof(P->pin));
    if (len > 0 && pin) memcpy(P->pin, pin, (size_t)len);
    P->pin_len = len;
    P->pin_set = 1;
}
void bt_classic_test_set_link_key(const uint8_t addr[6], const uint8_t key[16]) {
    bt_classic_peer_t *P = bt_classic_peer_ensure(addr);
    if (!P || !key) return;
    memcpy(P->link_key, key, 16);
    P->link_key_set = 1;
}
void bt_classic_test_set_ssp(const uint8_t addr[6], int on) {
    bt_classic_peer_t *P = bt_classic_peer_ensure(addr);
    if (P) P->ssp = on ? 1 : 0;
}
void bt_classic_test_set_peer_sc(const uint8_t addr[6], int on) {
    bt_classic_peer_t *P = bt_classic_peer_ensure(addr);
    if (P) P->sc = on ? 1 : 0;
}
void bt_classic_test_set_peer_io_cap(const uint8_t addr[6], uint8_t io_cap) {
    bt_classic_peer_t *P = bt_classic_peer_ensure(addr);
    if (P) P->io_cap = io_cap;
}
void bt_classic_test_set_peer_clock_offset(const uint8_t addr[6],
                                           uint16_t clock_offset) {
    bt_classic_peer_t *P = bt_classic_peer_ensure(addr);
    if (P) P->clock_offset = clock_offset;
    /* Peripheral-role clock-offset update (Vol 2 Part B 2.2.4): a
     * new peer clock_offset (fresh FHS / inquiry information — the
     * same registry value the inquiry results above report live)
     * replaces the allocation-time snapshot on any live
     * Peripheral-role link to this peer, and a sniffing link
     * re-anchors its schedule on the corrected master CLK
     * (Vol 2 Part B 8.7). Central-role links keep offset 0 (our
     * native clock is the piconet CLK). Per-link drift is tracked
     * separately (bt_classic_test_set_peer_clock_drift_ppm); the
     * drift epoch restarts here so the correction residue does not
     * jump across the offset replacement. */
    for (int i = 0; i < BT_CLASSIC_MAX_LINKS; i++) {
        bt_classic_link_t *L = &bt_classic_links[i];
        if (!L->in_use || L->outgoing) continue;
        if (memcmp(L->peer, addr, 6) != 0) continue;
        L->clk_peer_offset15 = (uint16_t)(clock_offset & 0x7FFFu);
        L->master_clk_offset = (uint32_t)L->clk_peer_offset15 << 1;
        L->clk_fhs_derived = 0;
        L->clk_drift_base = bt_classic_slots;
        if (L->power_mode == BT_CLASSIC_MODE_SNIFF)
            bt_classic_sniff_reanchor(L);
    }
}
static int32_t bt_classic_clamp_drift_ppm(int32_t ppm) {
    /* Spec-average drift is <=20ppm; the hook accepts exaggerated
     * values for test observability, clamped below the -1e6 point
     * where the drifted CLK would stop advancing monotonically. */
    if (ppm > 1000000) ppm = 1000000;
    if (ppm < -999999) ppm = -999999;
    return ppm;
}
void bt_classic_test_set_peer_clock_drift_ppm(const uint8_t addr[6],
                                              int32_t ppm) {
    ppm = bt_classic_clamp_drift_ppm(ppm);
    bt_classic_peer_t *P = bt_classic_peer_ensure(addr);
    if (P) P->clock_drift_ppm = ppm;
    /* Live Peripheral-role links pick the drift up at once: fold
     * the old residue into the base offset (continuous CLK), then
     * restart the epoch under the new rate; a sniffing link
     * re-anchors on the drifted schedule. */
    for (int i = 0; i < BT_CLASSIC_MAX_LINKS; i++) {
        bt_classic_link_t *L = &bt_classic_links[i];
        if (!L->in_use || L->outgoing) continue;
        if (memcmp(L->peer, addr, 6) != 0) continue;
        bt_classic_link_clk_rebase(L);
        L->clk_drift_ppm = ppm;
        if (L->power_mode == BT_CLASSIC_MODE_SNIFF)
            bt_classic_sniff_reanchor(L);
    }
}
int bt_classic_test_fhs_reception(const uint8_t addr[6],
                                  uint32_t fhs_clk27_2) {
    bt_classic_peer_t *P = bt_classic_peer_ensure(addr);
    bt_classic_link_t *L = bt_classic_link_alloc(addr, 0);
    if (!L) return -1;
    /* FHS clock derivation (Vol 2 Part B 2.2.4/6.5.1.4): the FHS
     * CLK27-2 field (26 bits) is the sender's native CLK[27:2]
     * sampled at the beginning of the access-code transmission.
     * The Central transmits in even slots only, so at reception
     * CLK1=CLK0=0 and the Central's CLK27-1 at the reception slot
     * is (CLK27-2 << 1). The Peripheral adds peripheral_clock_offset
     * = Central CLK27-1(reception) - CLKN(reception) (mod 2^27) to
     * its native clock; in this model's slot units that offset is
     * exactly master_clk_offset. The HCI inquiry clock_offset for
     * the same difference is bits [16:2] of it, i.e. offset >> 1
     * in slot units (truncated to 15 bits), recorded in the peer
     * registry. The registry snapshot taken by link_alloc stands
     * only as the fallback for links created without an FHS
     * reception (synthetic/test links). */
    uint32_t master27_1 = (fhs_clk27_2 & 0x3FFFFFFu) << 1;
    uint32_t native27_1 = (uint32_t)bt_classic_slots & 0x7FFFFFFu;
    uint32_t offset = (master27_1 - native27_1) & 0x7FFFFFFu;
    L->master_clk_offset = offset;
    L->clk_peer_offset15 = (uint16_t)((offset >> 1) & 0x7FFFu);
    L->clk_fhs_derived = 1;
    L->clk_drift_base = bt_classic_slots;
    if (P) P->clock_offset = L->clk_peer_offset15;
    if (L->power_mode == BT_CLASSIC_MODE_SNIFF)
        bt_classic_sniff_reanchor(L);
    return (int)L->handle;
}
int bt_classic_test_handle_for_peer(const uint8_t addr[6]) {
    bt_classic_link_t *L = bt_classic_link_by_peer(addr);
    return L ? (int)L->handle : -1;
}
int bt_classic_test_is_authenticated(int handle) {
    bt_classic_link_t *L = bt_classic_link_by_handle((uint16_t)handle);
    return (L && L->authenticated) ? 1 : 0;
}
int bt_classic_test_is_encrypted(int handle) {
    bt_classic_link_t *L = bt_classic_link_by_handle((uint16_t)handle);
    return (L && L->encrypted) ? 1 : 0;
}
int bt_classic_test_channel_open(int handle, uint16_t psm) {
    bt_classic_link_t *L = bt_classic_link_by_handle((uint16_t)handle);
    if (!L) return -1;
    bt_classic_channel_t *ch = bt_classic_ch_by_psm(L, psm);
    return (ch && ch->open) ? 1 : 0;
}
int bt_classic_test_remote_connect(const uint8_t addr[6]) {
    bt_classic_peer_ensure(addr);
    bt_classic_link_t *L = bt_classic_link_alloc(addr, 0);
    if (!L) return -1;
    bt_classic_queue_conn_complete(L, 0x00);
    return (int)L->handle;
}
int bt_classic_test_peer_connect_l2cap(int handle, uint16_t psm) {
    bt_classic_link_t *L = bt_classic_link_by_handle((uint16_t)handle);
    if (!L) return -1;
    bt_classic_channel_t *ch = bt_classic_peer_connect_l2cap(L, psm);
    return ch ? (int)ch->cid_us : -1;
}
int bt_classic_test_peer_rfcomm(int handle, uint8_t dlci,
                                const uint8_t *data, int len) {
    bt_classic_link_t *L = bt_classic_link_by_handle((uint16_t)handle);
    if (!L) return -1;
    bt_classic_channel_t *ch = bt_classic_ch_by_psm(L, 0x0003);
    if (!ch) return -1;
    uint8_t f[600];
    int fl = bt_classic_rfcomm_build(dlci, RFC_UIH, data, len,
                                     f, (int)sizeof(f));
    if (fl < 0) return -1;
    bt_classic_send_acl(L, ch->cid_guest, f, fl, 0);
    return fl;
}
int bt_classic_test_rfcomm_pop(uint8_t *out, int maxlen) {
    if (bt_classic_rfcomm_count == 0) return 0;
    bt_classic_rfcomm_entry_t *e = &bt_classic_rfcomm_ring[bt_classic_rfcomm_tail];
    if (!out || (int)e->len > maxlen) return -1;
    if (e->len > 0) memcpy(out, e->data, e->len);
    int n = e->len;
    bt_classic_rfcomm_tail =
        (bt_classic_rfcomm_tail + 1) % BT_CLASSIC_RFCOMM_RING;
    bt_classic_rfcomm_count--;
    return n;
}
int bt_classic_test_rfcomm_pop_dlci(void) {
    if (bt_classic_rfcomm_count == 0) return -1;
    return bt_classic_rfcomm_ring[bt_classic_rfcomm_tail].dlci;
}
void bt_classic_test_set_loopback(int on) {
    bt_classic_loopback = on ? 1 : 0;
}
int bt_classic_test_a2dp_media_pop(uint8_t *out, int maxlen) {
    if (bt_classic_sbc_count == 0) return 0;
    bt_classic_sbc_entry_t *e = &bt_classic_sbc_ring[bt_classic_sbc_tail];
    if (!out || (int)e->len > maxlen) return -1;
    memcpy(out, e->data, e->len);
    int n = e->len;
    bt_classic_sbc_tail = (bt_classic_sbc_tail + 1) % BT_CLASSIC_SBC_RING;
    bt_classic_sbc_count--;
    return n;
}
int bt_classic_test_a2dp_media_count(void) {
    return bt_classic_sbc_count;
}
/* Decoded PCM: interleaved s16 (L,R for stereo), up to max_samples
 * samples popped from the PCM ring; returns the count popped. */
int bt_classic_test_a2dp_pcm_pop(int16_t *out, int max_samples) {
    int n, i;
    if (!out || max_samples < 0) return -1;
    n = bt_sbc_pcm_count < max_samples ? bt_sbc_pcm_count : max_samples;
    for (i = 0; i < n; i++) {
        out[i] = bt_sbc_pcm_ring[bt_sbc_pcm_tail];
        bt_sbc_pcm_tail = (bt_sbc_pcm_tail + 1) % BT_SBC_PCM_RING;
    }
    bt_sbc_pcm_count -= n;
    return n;
}
int bt_classic_test_a2dp_pcm_count(void) {
    return bt_sbc_pcm_count;
}
int bt_classic_test_a2dp_pcm_channels(void) {
    return bt_sbc_last_nch;
}
int bt_classic_test_a2dp_pcm_sample_rate(void) {
    return bt_sbc_last_freq >= 0 ? bt_sbc_rates_hz[bt_sbc_last_freq] : 0;
}
void bt_classic_test_a2dp_sbc_stats(bt_classic_sbc_stats_t *out) {
    if (out) *out = bt_sbc_stats;
}
/* Test-only: feed an SBC media payload (one or more frames, garbage
 * tolerated by resync) straight to the splitter/decoder with no link
 * (negotiation gate permissive, default-link decoder state - see the
 * cyw43.h note; a frame split across two feed calls reassembles in
 * the default state).  Frames also land in the raw ring.
 * Returns the number of frames decoded to PCM, -1 on bad args. */
int bt_classic_test_a2dp_feed_sbc(const uint8_t *payload, int len) {
    if (!payload || len < 0) return -1;
    return bt_sbc_split(NULL, payload, len);
}
/* Peer -> guest media: wrap SBC payload in an AVDTP media packet on
 * the media channel (PSM 0x1B) and deliver as HCI ACL to the guest. */
int bt_classic_test_peer_media(int handle, const uint8_t *sbc, int len) {
    bt_classic_link_t *L = bt_classic_link_by_handle((uint16_t)handle);
    if (!L || !sbc || len < 0 || len > 1000) return -1;
    bt_classic_channel_t *ch = bt_classic_ch_by_psm(L, 0x001B);
    if (!ch) return -1;
    uint8_t pkt[12 + 1024];
    pkt[0] = 0x80;  /* V=2 */
    pkt[1] = 0x00;  /* M=0, PT=0 (SBC) */
    pkt[2] = ch->media_seq & 0xFF; pkt[3] = (ch->media_seq >> 8) & 0xFF;
    ch->media_seq++;
    memset(pkt + 4, 0, 8);  /* timestamp + SSRC (fake peer: zero) */
    memcpy(pkt + 12, sbc, (size_t)len);
    bt_classic_send_acl(L, ch->cid_guest, pkt, 12 + len, 0);
    return 12 + len;
}
int bt_classic_test_hid_pop(uint8_t *out, int maxlen) {
    if (bt_classic_hid_count == 0) return 0;
    bt_classic_hid_entry_t *e = &bt_classic_hid_ring[bt_classic_hid_tail];
    if (!out || (int)e->len > maxlen) return -1;
    if (e->len > 0) memcpy(out, e->data, e->len);
    int n = e->len;
    bt_classic_hid_tail = (bt_classic_hid_tail + 1) % BT_CLASSIC_HID_RING;
    bt_classic_hid_count--;
    return n;
}
int bt_classic_test_peer_hid_report(int handle, const uint8_t *rep, int len) {
    bt_classic_link_t *L = bt_classic_link_by_handle((uint16_t)handle);
    if (!L || !rep || len < 0 || len > 63) return -1;
    bt_classic_channel_t *ch = bt_classic_ch_by_psm(L, 0x0013);
    if (!ch) return -1;
    uint8_t pdu[64];
    pdu[0] = 0xA1;  /* HIDP DATA on interrupt, input report */
    memcpy(pdu + 1, rep, (size_t)len);
    bt_classic_send_acl(L, ch->cid_guest, pdu, 1 + len, 0);
    return 1 + len;
}
/* ---- SCO/eSCO + power-mode test/runner hooks (cyw43.h) ---- */
int bt_classic_test_sco_info(int handle, bt_classic_sco_info_t *out) {
    bt_classic_sco_t *S = bt_classic_sco_by_handle((uint16_t)handle);
    if (!S || !out) return -1;
    memset(out, 0, sizeof(*out));
    out->handle = S->handle;
    out->acl_handle = S->acl_handle;
    out->link_type = S->link_type;
    out->tx_bandwidth = S->tx_bw;
    out->rx_bandwidth = S->rx_bw;
    out->max_latency = S->max_latency;
    out->packet_type = S->packet_type;
    out->retrans_effort = S->retrans_effort;
    out->coding_format = S->coding_format;
    out->air_mode = S->air_mode;
    out->tx_interval = S->tx_interval;
    out->retx_interval = S->retx_interval;
    out->tx_window = S->tx_interval;
    out->retx_window = S->retx_interval;
    out->rx_packet_len = S->rx_pkt_len;
    out->tx_packet_len = S->tx_pkt_len;
    memcpy(out->tx_coding_format, S->tx_coding, 5);
    memcpy(out->rx_coding_format, S->rx_coding, 5);
    memcpy(out->input_coding_format, S->in_coding, 5);
    memcpy(out->output_coding_format, S->out_coding, 5);
    out->tx_codec_frame_size = S->tx_codec_frame;
    out->rx_codec_frame_size = S->rx_codec_frame;
    out->enhanced = S->enhanced;
    return 0;
}
int bt_classic_test_sco_handle_for_acl(int acl_handle) {
    bt_classic_sco_t *S = bt_classic_sco_by_acl((uint16_t)acl_handle);
    return S ? (int)S->handle : -1;
}
int bt_classic_test_sco_link_type(int handle) {
    bt_classic_sco_t *S = bt_classic_sco_by_handle((uint16_t)handle);
    return S ? (int)S->link_type : -1;
}
int bt_classic_test_hci_sco(int handle, const uint8_t *data, int len) {
    if (!data || len < 0 || len > BT_CLASSIC_SCO_MAX_DATA) return -1;
    uint8_t pkt[2 + BT_CLASSIC_SCO_MAX_DATA];
    pkt[0] = (uint8_t)(handle & 0xFF);
    pkt[1] = (uint8_t)((handle >> 8) & 0x0F);  /* PB=00, BC=00 */
    if (len > 0) memcpy(pkt + 2, data, (size_t)len);
    return bt_classic_h2b_ring_push(0x03, pkt, 2 + len);
}
int bt_classic_test_inject_sco(int handle, const uint8_t *data, int len) {
    bt_classic_sco_t *S = bt_classic_sco_by_handle((uint16_t)handle);
    if (!S || !data || len < 0 || len > BT_CLASSIC_SCO_MAX_DATA) return -1;
    uint8_t pkt[2 + BT_CLASSIC_SCO_MAX_DATA];
    pkt[0] = (uint8_t)(S->handle & 0xFF);
    pkt[1] = (uint8_t)((S->handle >> 8) & 0x0F);  /* PB=00, BC=00 */
    if (len > 0) memcpy(pkt + 2, data, (size_t)len);
    /* Encrypted ACL: E0-cipher the payload (Part H 4.2/4.3) with the
     * next TX packet counter before it crosses the HCI boundary to
     * the guest (internal-responder model, same as ACL ciphering). */
    bt_classic_link_t *L = bt_classic_link_by_handle(S->acl_handle);
    if (L && L->encrypted && !L->enc_paused && L->ccm_active &&
        S->link_type != 0x02)
        return -1;  /* SCO not sent under AES-CCM (Part B 6.5.2) */
    if (L && L->encrypted && !L->enc_paused && len > 0) {
        if (L->ccm_active) {
            bt_ccm_esco_pkt(L->aes_key, L->ccm_iv, L->esco_clk,
                            L->esco_day, pkt + 2, len);
            if (++L->esco_clk >= 0x8000000u) { L->esco_clk = 0; L->esco_day++; }
        } else {
            bt_classic_e0_packet(L, L->e0_tx_clk++, pkt + 2, len);
        }
    }
    /* SCO bypasses ACL power-mode deferral (sync slots reserved). */
    cyw43_bt_queue_hci(0x03, pkt, 2 + len);
    return len;
}
int bt_classic_sco_pop(uint8_t *out, int maxlen, uint16_t *handle_out,
                       uint64_t *stamp_slots_out) {
    if (bt_classic_sco_count == 0) return 0;
    bt_classic_sco_entry_t *e = &bt_classic_sco_ring[bt_classic_sco_tail];
    if (!out || (int)e->len > maxlen) return -1;
    if (e->len > 0) memcpy(out, e->data, e->len);
    int n = e->len;
    if (handle_out) *handle_out = e->handle;
    if (stamp_slots_out) *stamp_slots_out = e->stamp_slots;
    bt_classic_sco_tail = (bt_classic_sco_tail + 1) % BT_CLASSIC_SCO_RING;
    bt_classic_sco_count--;
    return n;
}
int bt_classic_test_sco_pop(uint8_t *out, int maxlen) {
    return bt_classic_sco_pop(out, maxlen, NULL, NULL);
}
int bt_classic_test_sco_count(void) {
    return bt_classic_sco_count;
}
int bt_classic_test_peer_sco_request(int acl_handle, int esco_on) {
    bt_classic_link_t *L = bt_classic_link_by_handle((uint16_t)acl_handle);
    if (!L) return -1;
    bt_classic_pending_t *pd = bt_classic_pending_ensure(L->peer);
    if (!pd) return -1;
    pd->valid = 1;
    pd->link_type = esco_on ? 0x02 : 0x00;
    bt_classic_peer_t *P = bt_classic_peer_find(L->peer);
    pd->cod = P ? P->cod : 0x5A020C;
    uint8_t ev[13];
    ev[0] = 0x04; ev[1] = 11; ev[2] = 0x00;  /* Connection Request */
    memcpy(ev + 3, L->peer, 6);
    ev[9] = pd->link_type;
    ev[10] = pd->cod & 0xFF; ev[11] = (pd->cod >> 8) & 0xFF;
    ev[12] = (pd->cod >> 16) & 0xFF;
    bt_classic_send_event(ev, 13);
    return (int)pd->link_type;
}
int bt_classic_test_power_info(int handle, bt_classic_power_info_t *out) {
    bt_classic_link_t *L = bt_classic_link_by_handle((uint16_t)handle);
    if (!L || !out) return -1;
    memset(out, 0, sizeof(*out));
    out->mode = L->power_mode;
    out->interval = L->power_mode == BT_CLASSIC_MODE_SNIFF ? L->sniff_interval :
                    L->power_mode == BT_CLASSIC_MODE_HOLD ? L->hold_interval :
                    L->power_mode == BT_CLASSIC_MODE_PARK ? L->park_interval : 0;
    out->max_slots = L->max_slots;
    out->sniff_interval = L->sniff_interval;
    out->hold_interval = L->hold_interval;
    out->park_interval = L->park_interval;
    out->subrating_on = L->subrating_on;
    out->sub_max_latency = L->sub_max_latency;
    out->sub_min_remote_timeout = L->sub_min_remote_to;
    out->sub_min_local_timeout = L->sub_min_local_to;
    out->pending_acl = (uint32_t)L->defq_count;
    out->pending_dropped = L->defq_dropped;
    out->sniff_anchors = L->sniff_anchors;
    out->park_beacons = L->park_beacons;
    out->sniff_anchor_phase = L->sniff_anchor_phase;
    out->sniff_next_anchor = L->sniff_next_anchor;
    out->master_clk27_1 = bt_classic_master_clk27_1(L);
    out->master_clk_offset = L->master_clk_offset;
    out->sniff_dsniff = L->sniff_dsniff;
    out->sniff_init2 = L->sniff_init2;
    out->clk_drift_ppm = L->clk_drift_ppm;
    out->clk_fhs_derived = (uint8_t)(L->clk_fhs_derived ? 1 : 0);
    return 0;
}
int bt_classic_test_power_mode(int handle) {
    bt_classic_link_t *L = bt_classic_link_by_handle((uint16_t)handle);
    return L ? (int)L->power_mode : -1;
}
void bt_classic_test_tick_slots(uint32_t slots) {
    bt_classic_slots += slots;
    bt_classic_power_process();
}
uint64_t bt_classic_test_slot_counter(void) {
    return bt_classic_slots;
}
void bt_classic_test_park_beacon(int handle) {
    bt_classic_link_t *L = bt_classic_link_by_handle((uint16_t)handle);
    if (L) bt_classic_park_beacon(L);
}
/* ---- ERTM test hooks ---- */
void bt_classic_test_set_ertm_ex(const uint8_t addr[6], int tx_window,
                                 int max_transmit, int mps, int ertm_only,
                                 int fcs_on) {
    bt_classic_peer_t *P = bt_classic_peer_ensure(addr);
    if (!P) return;
    P->ertm_on = (tx_window > 0) ? 1 : 0;
    P->ertm_only = (P->ertm_on && ertm_only) ? 1 : 0;
    P->ertm_window = bt_classic_ertm_clamp_win(tx_window);
    P->ertm_max_transmit = (uint8_t)(max_transmit > 255 ? 255 : max_transmit);
    P->ertm_mps = bt_classic_ertm_clamp_mps(mps);
    P->ertm_fcs = fcs_on ? 1 : 0;
    if (P->ertm_on) P->supp_modes |= (uint8_t)(1u << 3);
    else P->supp_modes &= (uint8_t)~(1u << 3);
    /* A live link to this peer picks the offer up immediately too. */
    bt_classic_link_t *L = bt_classic_link_by_peer(addr);
    if (L) {
        L->ertm_on = P->ertm_on;
        L->ertm_only = P->ertm_only;
        L->ertm_window = P->ertm_window;
        L->ertm_max_transmit = P->ertm_max_transmit;
        L->ertm_mps = P->ertm_mps;
        L->ertm_fcs = P->ertm_fcs;
        L->supp_modes = P->supp_modes;
    }
}
void bt_classic_test_set_ertm(const uint8_t addr[6], int tx_window,
                              int max_transmit, int mps, int ertm_only) {
    bt_classic_test_set_ertm_ex(addr, tx_window, max_transmit, mps,
                                ertm_only, 0);
}
/* btlink2: legacy numbered-mode peer offer/support. mode is the
 * Table 5.2 value (1 Retransmission, 2 Flow Control, 4 Streaming;
 * 3 delegates to the ERTM hook). The mode is both advertised
 * (Extended Features Mask) and offered in our Configure Request;
 * guest-initiated requests for it are accepted only when set.
 * Defaults (_mode form): window 32 (1/2) or 0 (4), MaxTransmit 16,
 * MPS 512, not required-only. */
void bt_classic_test_set_l2cap_mode_ex(const uint8_t addr[6], int mode,
                                       int tx_window, int max_transmit,
                                       int mps, int only) {
    bt_classic_peer_t *P = bt_classic_peer_ensure(addr);
    if (!P) return;
    if (mode == 3) {
        bt_classic_test_set_ertm_ex(addr, tx_window > 0 ? tx_window : 63,
                                    max_transmit > 0 ? max_transmit : 16,
                                    mps > 0 ? mps : 512, only, P->ertm_fcs);
        return;
    }
    P->l2mode_offer = (mode == 1 || mode == 2 || mode == 4) ? mode : 0;
    if (mode == 1 || mode == 2)
        P->l2mode_window = bt_classic_ertm_clamp_win32(tx_window);
    else if (mode == 4)
        P->l2mode_window = 0;
    P->l2mode_max_transmit =
        (uint8_t)(max_transmit > 255 ? 255 : (max_transmit < 0 ? 0 : max_transmit));
    if (P->l2mode_max_transmit == 0 && mode == 1)
        P->l2mode_max_transmit = 16;
    P->l2mode_mps = bt_classic_ertm_clamp_mps(mps > 0 ? mps : 512);
    P->l2mode_only = (P->l2mode_offer && only) ? 1 : 0;
    P->supp_modes &= (uint8_t)~((1u << 1) | (1u << 2) | (1u << 4));
    if (P->l2mode_offer)
        P->supp_modes |= (uint8_t)(1u << P->l2mode_offer);
    bt_classic_link_t *L = bt_classic_link_by_peer(addr);
    if (L) {
        L->l2mode_offer = P->l2mode_offer;
        L->l2mode_window = P->l2mode_window;
        L->l2mode_max_transmit = P->l2mode_max_transmit;
        L->l2mode_mps = P->l2mode_mps;
        L->l2mode_only = P->l2mode_only;
        L->supp_modes = P->supp_modes;
    }
}
void bt_classic_test_set_l2cap_mode(const uint8_t addr[6], int mode) {
    bt_classic_test_set_l2cap_mode_ex(addr, mode, mode == 4 ? 0 : 32,
                                      16, 512, 0);
}
int bt_classic_test_channel_mode(int handle, uint16_t psm) {
    bt_classic_link_t *L = bt_classic_link_by_handle((uint16_t)handle);
    if (!L) return -1;
    bt_classic_channel_t *ch = bt_classic_ch_by_psm(L, psm);
    return ch ? ch->l2mode : -1;
}
int bt_classic_test_channel_fcs(int handle, uint16_t psm) {
    bt_classic_link_t *L = bt_classic_link_by_handle((uint16_t)handle);
    if (!L) return -1;
    bt_classic_channel_t *ch = bt_classic_ch_by_psm(L, psm);
    return ch ? (ch->fcs_present ? 1 : 0) : -1;
}
int bt_classic_test_channel_window(int handle, uint16_t psm) {
    bt_classic_link_t *L = bt_classic_link_by_handle((uint16_t)handle);
    if (!L) return -1;
    bt_classic_channel_t *ch = bt_classic_ch_by_psm(L, psm);
    return ch ? (int)ch->win_to_guest : -1;
}
int bt_classic_test_channel_ext_ctrl(int handle, uint16_t psm) {
    bt_classic_link_t *L = bt_classic_link_by_handle((uint16_t)handle);
    if (!L) return -1;
    bt_classic_channel_t *ch = bt_classic_ch_by_psm(L, psm);
    return ch ? (ch->ext_ctrl ? 1 : 0) : -1;
}
int bt_classic_test_channel_prec_state(int handle, uint16_t psm) {
    bt_classic_link_t *L = bt_classic_link_by_handle((uint16_t)handle);
    if (!L) return -1;
    bt_classic_channel_t *ch = bt_classic_ch_by_psm(L, psm);
    return ch ? ch->prec_state : -1;
}
int bt_classic_test_channel_prec_mode(int handle, uint16_t psm) {
    bt_classic_link_t *L = bt_classic_link_by_handle((uint16_t)handle);
    if (!L) return -1;
    bt_classic_channel_t *ch = bt_classic_ch_by_psm(L, psm);
    return ch ? ch->prec_mode : -1;
}
int bt_classic_test_channel_reconf(int handle, uint16_t psm) {
    bt_classic_link_t *L = bt_classic_link_by_handle((uint16_t)handle);
    if (!L) return -1;
    bt_classic_channel_t *ch = bt_classic_ch_by_psm(L, psm);
    return ch ? ch->cfg_reconf : -1;
}
int bt_classic_test_ertm_fcs_compute(const uint8_t *data, int len,
                                     uint8_t out[2]) {
    uint16_t crc;
    if (!out || len < 0 || (!data && len > 0)) return 0;
    crc = bt_classic_l2cap_fcs16(data, len);
    out[0] = (uint8_t)(crc & 0xFF);
    out[1] = (uint8_t)(crc >> 8);
    return 1;
}
int bt_classic_test_channel_ertm(int handle, uint16_t psm) {
    bt_classic_link_t *L = bt_classic_link_by_handle((uint16_t)handle);
    if (!L) return -1;
    bt_classic_channel_t *ch = bt_classic_ch_by_psm(L, psm);
    return (ch && ch->open && ch->ertm_active) ? 1 : 0;
}
int bt_classic_test_ertm_tx_unacked(int handle, uint16_t psm) {
    bt_classic_link_t *L = bt_classic_link_by_handle((uint16_t)handle);
    if (!L) return -1;
    bt_classic_channel_t *ch = bt_classic_ch_by_psm(L, psm);
    return ch ? ch->win_count : -1;
}
int bt_classic_test_ertm_set_local_busy(int handle, uint16_t psm, int on) {
    bt_classic_link_t *L = bt_classic_link_by_handle((uint16_t)handle);
    if (!L) return -1;
    bt_classic_channel_t *ch = bt_classic_ch_by_psm(L, psm);
    if (!ch || !ch->ertm_active) return -1;
    ch->local_busy = on ? 1 : 0;
    if (on) {
        bt_classic_ertm_send_sframe(L, ch, 2, 0, 0);  /* RNR */
    } else {
        /* Clearance is signalled with RR(P=1) (§8.6.1.1). */
        bt_classic_ertm_send_sframe(L, ch, 0, 1, 0);
    }
    return 1;
}
void bt_classic_test_ertm_drop_tx(int handle, uint16_t psm, int nth_from_now) {
    bt_classic_link_t *L = bt_classic_link_by_handle((uint16_t)handle);
    if (!L) return;
    bt_classic_channel_t *ch = bt_classic_ch_by_psm(L, psm);
    if (ch) ch->drop_new_at = nth_from_now > 0 ? nth_from_now : 0;
}
void bt_classic_test_ertm_tick(int ticks) {
    for (int i = 0; i < ticks; i++) bt_classic_ertm_tick_all();
}
int bt_classic_test_ertm_sdu_pop(uint8_t *out, int maxlen) {
    bt_classic_ertm_sdu_entry_t *e;
    if (bt_classic_ertm_sdu_count == 0) return 0;
    e = &bt_classic_ertm_sdu_ring[bt_classic_ertm_sdu_tail];
    if (!out || (int)e->len > maxlen) return -1;
    if (e->len > 0) memcpy(out, e->data, e->len);
    int n = e->len;
    bt_classic_ertm_sdu_tail =
        (bt_classic_ertm_sdu_tail + 1) % BT_CLASSIC_ERTM_SDU_RING;
    bt_classic_ertm_sdu_count--;
    return n;
}
int bt_classic_test_ertm_sdu_count(void) {
    return bt_classic_ertm_sdu_count;
}

/* ---- Spec-crypto test hooks (cyw43.h): SAFER+/E1/E21/E22/E3, E0
 * session key + per-packet crypt, BR SSP f1/g/f2/f3, SHA-256/HMAC.
 * Inputs/outputs are byte arrays in spec written order. ---- */
int bt_classic_test_safer(const uint8_t key[16], const uint8_t pt[16],
                          uint8_t out[16]) {
    if (!key || !pt || !out) return 0;
    bt_safer_ar(key, pt, out, 0);
    return 1;
}
int bt_classic_test_e1(const uint8_t key[16], const uint8_t randv[16],
                       const uint8_t addr[6], uint8_t sres[4], uint8_t aco[12]) {
    uint8_t out[16];
    if (!key || !randv || !addr) return 0;
    bt_legacy_e1(key, randv, addr, out);
    if (sres) memcpy(sres, out, 4);
    if (aco) memcpy(aco, out + 4, 12);
    return 1;
}
int bt_classic_test_e21(const uint8_t randv[16], const uint8_t addr[6],
                        uint8_t out[16]) {
    if (!randv || !addr || !out) return 0;
    bt_legacy_e21(randv, addr, out);
    return 1;
}
int bt_classic_test_e22(const uint8_t randv[16], const uint8_t pinp[16],
                        int lp, uint8_t out[16]) {
    if (!randv || !pinp || !out || lp < 1 || lp > 16) return 0;
    bt_legacy_e22(randv, pinp, lp, out);
    return 1;
}
uint8_t bt_classic_test_pin_augment(const uint8_t *pin, int pin_len,
                                    const uint8_t addr[6], uint8_t pinp[16]) {
    if (!addr || !pinp) return 0;
    if (pin_len < 0) pin_len = 0;
    if (pin_len > 16) pin_len = 16;
    return bt_legacy_pin_augment(pin, pin_len, addr, pinp);
}
int bt_classic_test_e3(const uint8_t key[16], const uint8_t randv[16],
                       const uint8_t cof[12], uint8_t out[16]) {
    if (!key || !randv || !cof || !out) return 0;
    bt_legacy_e3(key, randv, cof, out);
    return 1;
}
int bt_classic_test_e0_session_key(const uint8_t kenc[16], int key_len,
                                   uint8_t out[16]) {
    if (!kenc || !out || key_len < 1 || key_len > 16) return 0;
    bt_e0_session_key(kenc, key_len, out);
    return 1;
}
int bt_classic_test_e0_crypt(const uint8_t kenc[16], const uint8_t central[6],
                             uint32_t clk26, int key_len, uint8_t *buf, int len) {
    bt_e0_state_t st;
    uint8_t ks[16];
    if (!kenc || !central || !buf || len < 0 || key_len < 1 || key_len > 16) return 0;
    bt_e0_session_key(kenc, key_len, ks);
    bt_e0_init(&st, ks, central, clk26 & 0x3FFFFFFu);
    bt_e0_apply(&st, buf, len);
    return 1;
}
int bt_classic_test_ssp_f1(const uint8_t U[32], const uint8_t V[32],
                           const uint8_t X[16], uint8_t Z, uint8_t out[16]) {
    if (!U || !V || !X || !out) return 0;
    bt_ssp_f1(U, V, X, Z, out);
    return 1;
}
uint32_t bt_classic_test_ssp_g(const uint8_t U[32], const uint8_t V[32],
                               const uint8_t X[16], const uint8_t Y[16]) {
    if (!U || !V || !X || !Y) return 0;
    return bt_ssp_g(U, V, X, Y);
}
int bt_classic_test_ssp_f2(const uint8_t dhkey[32], const uint8_t N1[16],
                           const uint8_t N2[16], const uint8_t A1[6],
                           const uint8_t A2[6], uint8_t out[16]) {
    if (!dhkey || !N1 || !N2 || !A1 || !A2 || !out) return 0;
    bt_ssp_f2(dhkey, N1, N2, A1, A2, out);
    return 1;
}
int bt_classic_test_ssp_f3(const uint8_t dhkey[32], const uint8_t N1[16],
                           const uint8_t N2[16], const uint8_t R[16],
                           const uint8_t iocap[3], const uint8_t A1[6],
                           const uint8_t A2[6], uint8_t out[16]) {
    if (!dhkey || !N1 || !N2 || !R || !iocap || !A1 || !A2 || !out) return 0;
    bt_ssp_f3(dhkey, N1, N2, R, iocap, A1, A2, out);
    return 1;
}
int bt_classic_test_sha256(const uint8_t *data, int len, uint8_t out[32]) {
    if (!out || len < 0 || (!data && len > 0)) return 0;
    sha256_oneshot(data, len, out);
    return 1;
}
int bt_classic_test_hmac_sha256(const uint8_t *key, int klen,
                                const uint8_t *msg, int mlen, uint8_t out[32]) {
    if (!key || !msg || !out || klen < 0 || mlen < 0 || mlen > 448) return 0;
    hmac_sha256(key, klen, msg, mlen, out);
    return 1;
}
int bt_classic_test_sc_h4(const uint8_t W[16], const uint8_t A1[6],
                          const uint8_t A2[6], uint8_t out[16]) {
    if (!W || !A1 || !A2 || !out) return 0;
    bt_sc_h4(W, A1, A2, out);
    return 1;
}
int bt_classic_test_sc_h5(const uint8_t W[16], const uint8_t R1[16],
                          const uint8_t R2[16], uint8_t out[16]) {
    if (!W || !R1 || !R2 || !out) return 0;
    bt_sc_h5(W, R1, R2, out);
    return 1;
}
int bt_classic_test_sc_h3(const uint8_t W[16], const uint8_t A1[6],
                          const uint8_t A2[6], const uint8_t aco[8],
                          uint8_t out[16]) {
    if (!W || !A1 || !A2 || !aco || !out) return 0;
    bt_sc_h3(W, A1, A2, aco, out);
    return 1;
}
int bt_classic_test_ccm_acl_encrypt(const uint8_t key[16],
                                    const uint8_t iv[8], uint64_t counter,
                                    int direction, const uint8_t *in,
                                    int len, uint8_t *out, int outcap) {
    if (!key || !iv || !in || !out || len < 0) return -1;
    return bt_ccm_acl_pkt(key, iv, counter, direction, in, len, out,
                          outcap, 0);
}
int bt_classic_test_ccm_acl_decrypt(const uint8_t key[16],
                                    const uint8_t iv[8], uint64_t counter,
                                    int direction, const uint8_t *in,
                                    int len, uint8_t *out, int outcap) {
    if (!key || !iv || !in || !out || len < 0) return -1;
    return bt_ccm_acl_pkt(key, iv, counter, direction, in, len, out,
                          outcap, 1);
}
int bt_classic_test_ccm_esco_crypt(const uint8_t key[16],
                                   const uint8_t iv[8], uint32_t clk27_1,
                                   uint32_t day_counter, uint8_t *buf,
                                   int len) {
    if (!key || !iv || !buf || len < 0) return 0;
    bt_ccm_esco_pkt(key, iv, clk27_1, day_counter, buf, len);
    return 1;
}
int bt_classic_test_sc_info(int handle, bt_classic_sc_info_t *out) {
    bt_classic_link_t *L = bt_classic_link_by_handle((uint16_t)handle);
    if (!L || !out) return -1;
    memset(out, 0, sizeof(*out));
    out->sc_link = bt_classic_sc_link_capable(L) ? 1 : 0;
    out->ccm = (L->encrypted && L->ccm_active) ? 1 : 0;
    out->enc_key_len = L->enc_key_len;
    out->mic_failures = L->mic_failures;
    out->tx_counter = L->ccm_tx_ctr;
    out->rx_counter = L->ccm_rx_ctr;
    out->esco_clk = L->esco_clk;
    if (L->encrypted) {
        memcpy(out->aes_key, L->ccm_active ? L->aes_key : L->k_enc, 16);
        if (L->ccm_active) memcpy(out->iv, L->ccm_iv, 8);
    }
    return 0;
}
/* ---- Passkey Entry / OOB / key-size / harness-secret hooks ---- */
int bt_classic_test_ssp_pe_commitment(const uint8_t U[32], const uint8_t V[32],
                                      const uint8_t nonce[16], int bit,
                                      uint8_t out[16]) {
    if (!U || !V || !nonce || !out) return 0;
    bt_ssp_f1(U, V, nonce, (uint8_t)(0x80u | (uint8_t)(bit & 1)), out);
    return 1;
}
void bt_classic_test_set_peer_passkey(const uint8_t addr[6], uint32_t passkey) {
    bt_classic_peer_t *P = bt_classic_peer_ensure(addr);
    if (!P) return;
    P->passkey = passkey;
    P->passkey_set = 1;
}
void bt_classic_test_set_peer_oob(const uint8_t addr[6], int on) {
    bt_classic_peer_t *P = bt_classic_peer_ensure(addr);
    if (P) P->oob = on ? 1 : 0;
}
void bt_classic_test_set_peer_key_size(const uint8_t addr[6], int lmax, int lmin) {
    bt_classic_peer_t *P = bt_classic_peer_ensure(addr);
    if (!P) return;
    if (lmax < 1) lmax = 1; if (lmax > 16) lmax = 16;
    if (lmin < 1) lmin = 1; if (lmin > 16) lmin = 16;
    P->key_lmax = lmax;
    P->key_lmin = lmin;
}
void bt_classic_test_set_local_key_limits(int lmax, int lmin) {
    if (lmax < 1) lmax = 1; if (lmax > 16) lmax = 16;
    if (lmin < 1) lmin = 1; if (lmin > 16) lmin = 16;
    bt_classic_local_key_lmax = lmax;
    bt_classic_local_key_lmin = lmin;
}
void bt_classic_test_set_local_passkey(uint32_t passkey) {
    bt_classic_local_passkey_value = passkey;
    bt_classic_local_passkey_valid = 1;
}
int bt_classic_test_ssp_info(int handle, bt_classic_ssp_info_t *out) {
    bt_classic_link_t *L = bt_classic_link_by_handle((uint16_t)handle);
    if (!L || !out) return -1;
    memset(out, 0, sizeof(*out));
    out->model = L->ssp_model;
    out->pe_display = L->pe_display;
    out->rounds_done = L->pe_rounds_done;
    out->failed_round = L->pe_failed_round;
    out->local_passkey = L->pe_local_passkey;
    out->peer_passkey = L->pe_peer_passkey;
    out->nc_value = L->nc_value;
    memcpy(out->last_ca, L->pe_last_ca, 16);
    memcpy(out->last_cb, L->pe_last_cb, 16);
    memcpy(out->ea, L->ssp_ea, 16);
    memcpy(out->eb, L->ssp_eb, 16);
    memcpy(out->oob_r_local, L->oob_r_local, 16);
    memcpy(out->oob_r_peer, L->oob_r_peer, 16);
    return 0;
}
int bt_classic_test_ssp_pubkeys(int handle, uint8_t ua[32], uint8_t ub[32]) {
    bt_classic_link_t *L = bt_classic_link_by_handle((uint16_t)handle);
    if (!L || !ua || !ub) return -1;
    bt_classic_ssp_setup(L);
    if (L->outgoing) {
        bt_ssp_xbe(L->ec_pub, ua);
        bt_ssp_xbe(L->ec_peer_pub, ub);
    } else {
        bt_ssp_xbe(L->ec_peer_pub, ua);
        bt_ssp_xbe(L->ec_pub, ub);
    }
    return 0;
}
int bt_classic_test_enc_key_len(int handle) {
    bt_classic_link_t *L = bt_classic_link_by_handle((uint16_t)handle);
    return (L && L->encrypted) ? (int)L->enc_key_len : 0;
}
int bt_classic_test_get_enc_key(int handle, uint8_t out[16]) {
    bt_classic_link_t *L = bt_classic_link_by_handle((uint16_t)handle);
    if (!L || !out || !L->encrypted) return -1;
    memcpy(out, L->k_enc, 16);
    return 0;
}
int bt_classic_test_is_paused(int handle) {
    bt_classic_link_t *L = bt_classic_link_by_handle((uint16_t)handle);
    return L ? (L->enc_paused ? 1 : 0) : -1;
}
int bt_classic_test_role(int handle) {
    bt_classic_link_t *L = bt_classic_link_by_handle((uint16_t)handle);
    return L ? (L->outgoing ? 0 : 1) : -1;
}
void bt_classic_test_harness_inject(const bt_classic_harness_secrets_t *s) {
    if (!s) return;
    if (s->valid_mask & BT_CLASSIC_HARNESS_AU_RAND) {
        memcpy(bt_harness.au_rand, s->au_rand, 16);
        bt_harness.inject_mask |= BT_CLASSIC_HARNESS_AU_RAND;
    }
    if (s->valid_mask & BT_CLASSIC_HARNESS_EN_RAND) {
        memcpy(bt_harness.en_rand, s->en_rand, 16);
        bt_harness.inject_mask |= BT_CLASSIC_HARNESS_EN_RAND;
    }
    if (s->valid_mask & BT_CLASSIC_HARNESS_IN_RAND) {
        memcpy(bt_harness.in_rand, s->in_rand, 16);
        bt_harness.inject_mask |= BT_CLASSIC_HARNESS_IN_RAND;
    }
    if (s->valid_mask & BT_CLASSIC_HARNESS_LK_RAND_A) {
        memcpy(bt_harness.lk_rand_a, s->lk_rand_a, 16);
        bt_harness.inject_mask |= BT_CLASSIC_HARNESS_LK_RAND_A;
    }
    if (s->valid_mask & BT_CLASSIC_HARNESS_LK_RAND_B) {
        memcpy(bt_harness.lk_rand_b, s->lk_rand_b, 16);
        bt_harness.inject_mask |= BT_CLASSIC_HARNESS_LK_RAND_B;
    }
    if (s->valid_mask & BT_CLASSIC_HARNESS_EC_PRIV) {
        memcpy(bt_harness.ec_priv, s->ec_priv, 32);
        bt_harness.inject_mask |= BT_CLASSIC_HARNESS_EC_PRIV;
    }
    if (s->valid_mask & BT_CLASSIC_HARNESS_PEER_PRIV) {
        memcpy(bt_harness.peer_priv, s->peer_priv, 32);
        bt_harness.inject_mask |= BT_CLASSIC_HARNESS_PEER_PRIV;
    }
    if (s->valid_mask & BT_CLASSIC_HARNESS_NONCE_A) {
        memcpy(bt_harness.nonce_a, s->nonce_a, 16);
        bt_harness.inject_mask |= BT_CLASSIC_HARNESS_NONCE_A;
    }
    if (s->valid_mask & BT_CLASSIC_HARNESS_NONCE_B) {
        memcpy(bt_harness.nonce_b, s->nonce_b, 16);
        bt_harness.inject_mask |= BT_CLASSIC_HARNESS_NONCE_B;
    }
    if (s->valid_mask & BT_CLASSIC_HARNESS_OOB_R) {
        memcpy(bt_harness.oob_r_local, s->oob_r_local, 16);
        bt_harness.inject_mask |= BT_CLASSIC_HARNESS_OOB_R;
    }
}
int bt_classic_test_harness_get(bt_classic_harness_secrets_t *out) {
    if (!out) return -1;
    memset(out, 0, sizeof(*out));
    memcpy(out->au_rand, bt_harness.au_rand, 16);
    memcpy(out->en_rand, bt_harness.en_rand, 16);
    memcpy(out->in_rand, bt_harness.in_rand, 16);
    memcpy(out->lk_rand_a, bt_harness.lk_rand_a, 16);
    memcpy(out->lk_rand_b, bt_harness.lk_rand_b, 16);
    memcpy(out->ec_priv, bt_harness.ec_priv, 32);
    memcpy(out->peer_priv, bt_harness.peer_priv, 32);
    memcpy(out->nonce_a, bt_harness.nonce_a, 16);
    memcpy(out->nonce_b, bt_harness.nonce_b, 16);
    memcpy(out->oob_r_local, bt_harness.oob_r_local, 16);
    out->valid_mask = bt_harness.valid_mask;
    return 0;
}
void bt_classic_test_harness_set_deterministic(int on) {
    bt_harness.deterministic = on ? 1 : 0;
}
int bt_classic_test_harness_is_deterministic(void) {
    return bt_harness.deterministic;
}
uint32_t bt_classic_test_harness_reset_count(void) {
    return bt_harness.reset_count;
}

/* Full BR/EDR responder reset (also the cyw43_reset / HCI Reset path):
 * links, auth, channels, rings cleared; fake-peer registry reseeded
 * with the default peer; SDP records rebuilt. */
static void bt_classic_reset_state(void) {
    memset(bt_classic_links, 0, sizeof(bt_classic_links));
    memset(bt_classic_peers, 0, sizeof(bt_classic_peers));
    memset(bt_classic_rfcomm_ring, 0, sizeof(bt_classic_rfcomm_ring));
    memset(bt_classic_sbc_ring, 0, sizeof(bt_classic_sbc_ring));
    memset(bt_classic_hid_ring, 0, sizeof(bt_classic_hid_ring));
    memset(bt_classic_scos, 0, sizeof(bt_classic_scos));
    memset(bt_classic_sco_ring, 0, sizeof(bt_classic_sco_ring));
    memset(bt_classic_pending, 0, sizeof(bt_classic_pending));
    bt_classic_rfcomm_head = bt_classic_rfcomm_tail = bt_classic_rfcomm_count = 0;
    bt_classic_sbc_head = bt_classic_sbc_tail = bt_classic_sbc_count = 0;
    memset(&bt_sbc_stats, 0, sizeof(bt_sbc_stats));
    bt_sbc_pcm_head = bt_sbc_pcm_tail = bt_sbc_pcm_count = 0;
    bt_sbc_last_nch = 0;
    bt_sbc_last_freq = -1;
    bt_sbc_synth_reset();
    bt_classic_hid_head = bt_classic_hid_tail = bt_classic_hid_count = 0;
    bt_classic_sco_head = bt_classic_sco_tail = bt_classic_sco_count = 0;
    bt_classic_slots = 0;
    bt_classic_wall_init = 0;
    bt_classic_wall_base_ms = 0;
    bt_classic_wall_base_slots = 0;
    memset(bt_classic_ertm_sdu_ring, 0, sizeof(bt_classic_ertm_sdu_ring));
    bt_classic_ertm_sdu_head = bt_classic_ertm_sdu_tail =
        bt_classic_ertm_sdu_count = 0;
    bt_classic_ertm_ticks = 0;
    bt_classic_loopback = 1;
    bt_classic_ssp_default = 0;
    bt_classic_sc_host_support = 0;
    bt_classic_inquiry_active = 0;
    bt_classic_local_cod = 0x5A020C;
    bt_classic_local_key_lmax = 16;
    bt_classic_local_key_lmin = 1;
    bt_classic_local_passkey_valid = 0;
    bt_harness_seed_reset();  /* fresh per-reset harness RNG state */
    {
        static const uint8_t def_peer[6] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66};
        bt_classic_peer_t *P = bt_classic_peer_ensure(def_peer);
        if (P) {
            P->cod = 0x5A020C;
            P->clock_offset = 0x0000;
            strncpy(P->name, "Pico-emu-BT", sizeof(P->name) - 1);
        }
    }
    bt_classic_sdp_build();
}

static void cyw43_bt_hci_cmd(const uint8_t *p, uint32_t len) {
    if (len < 3) return;
    uint16_t op = (uint16_t)p[0] | ((uint16_t)p[1] << 8);
    if (CYW43_DBG)
        fprintf(stderr, "[CYW43] BT HCI cmd %04x len %u\n", op,
                (unsigned)(len - 3));
    switch (op) {
    case 0x0C03: /* Reset: also regenerated the BR/EDR responder state
                  * (fake peers re-seeded, links/auth cleared). */
        bt_classic_reset_state();
        cyw43_bt_cmd_complete(op, NULL, 0);
        break;
    case 0x0C01: /* Set_Event_Mask */
    case 0x2001: /* LE_Set_Event_Mask */
    case 0x0C6D: /* Write_LE_Host_Support */
    case 0x0C33: /* Host_Buffer_Size */
        cyw43_bt_cmd_complete(op, NULL, 0);
        break;
    case 0x1001: { /* Read_Local_Version_Information */
        const uint8_t v[8] = {0x09, 0, 0, 0x09, 0x0F, 0, 0, 0};
        cyw43_bt_cmd_complete(op, v, 8);
        break;
    }
    case 0x1002: { /* Read_Local_Supported_Commands: 64B bitmask.
                    * Report a LEGACY-ONLY LE controller: legacy ADV
                    * (0x2006/0x2008/0x200A/0x200B/0x200C) + random addr
                    * (0x2005) + scan-rsp (0x2009) + create-conn (0x200D)
                    * + data-length (0x2022/0x2023); extended-ADV bit
                    * (byte 36 bit 6) and V2-buffer bit (byte 41 bit 5)
                    * CLEAR so btstack takes the legacy hci_send_cmd path
                    * (MP gap_advertise emits zero HCI otherwise: with the
                    * bit set it queues ext-ADV tasks our CC answers never
                    * satisfy). Classic bits mirrored where harmless. */
        uint8_t v[64];
        memset(v, 0, sizeof(v));
        /* BR/EDR block (opcodes 0x0401-0x043F region): the internal
         * responder acks (and for the classic surface, fully models)
         * Link Control / Link Key / PIN / SSP commands, so advertise
         * the low block; bytes 25-33 below stay the LE block. */
        v[0] = 0xFF; v[1] = 0xFF; v[2] = 0xFF; v[3] = 0xFF;
        v[4] = 0xFF; v[5] = 0xFF; v[6] = 0xFF;
        v[14] |= (1 << 7);  /* Read_Buffer_Size */
        v[22] |= (1 << 2);  /* Set_Event_Mask_Page_2 */
        v[24] |= (1 << 6);  /* Write_LE_Host_Support */
        v[34] |= (1 << 0);  /* LE_Write_Suggested_Default_Data_Length */
        v[35] |= (1 << 3) | (1 << 5);  /* LE_Read_Max_Data_Length, Set_Default_PHY */
        /* bytes 25-33 bit 0..7 ~= LE legacy block incl. ADV + conn;
         * leave byte 36 (ext-ADV) and byte 41 (V2) zero. */
        v[25] = 0xFF; v[26] = 0xFF; v[27] = 0xFF; v[28] = 0xFF;
        v[29] = 0xFF; v[30] = 0xFF; v[31] = 0xFF; v[32] = 0xFF;
        v[33] = 0xFF;
        cyw43_bt_cmd_complete(op, v, 64);
        break;
    }
    case 0x1003: { /* Read_Local_Supported_Features: 8B LMP features.
                    * btstack gates: hci_classic_supported() is
                    *   (features[4] & (1<<5)) == 0  (bit5 = No BR/EDR)
                    * hci_le_supported() is
                    *   (features[4] & (1<<6)) != 0  (bit6 = LE Supported).
                    * Dual-mode controller (CYW43439 is BR/EDR+LE):
                    * byte0 = 3-slot/5-slot ACL + role switch, byte3 =
                    * EDR ACL 2M/3M, byte4 = 0x40 (LE supported, BR/EDR
                    * supported), byte5 bit0 = SSP host support. The
                    * BR/EDR surface is modeled by bt_classic below. */
        const uint8_t v[8] = {0x23, 0x00, 0x00, 0x03, 0x40, 0x01, 0x00, 0x00};
        cyw43_bt_cmd_complete(op, v, 8);
        break;
    }
    case 0x1005: { /* Read_Buffer_Size */
        const uint8_t v[8] = {0xFD, 0x03, 0xFF, 4, 0, 4, 0, 0};
        cyw43_bt_cmd_complete(op, v, 8);
        break;
    }
    case 0x1009: /* Read_BD_ADDR: report the BT identity (NOT the WiFi
                    * MAC: MP chipset init programs mac+1 via FC01 and the
                    * guest's local_bd_addr syncs from this reply). */
        cyw43_bt_cmd_complete(op, cyw43.bt_local_addr, 6);
        break;
    case 0x2002: { /* LE_Read_Buffer_Size */
        const uint8_t v[3] = {27, 0, 8};
        cyw43_bt_cmd_complete(op, v, 3);
        break;
    }
    case 0x2003: { /* LE_Read_Supported_States */
        const uint8_t v[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
        cyw43_bt_cmd_complete(op, v, 8);
        break;
    }
    case 0x2006: /* LE_Set_Advertising_Parameters */
        cyw43_bt_cmd_complete(op, NULL, 0);
        break;
    case 0x2008: { /* LE_Set_Advertising_Data: [len, 31B data] */
        if (len >= 4) {
            int alen = p[3];
            if (alen > 31) alen = 31;
            if (4 + alen > (int)len) alen = (int)len - 4;
            if (alen < 0) alen = 0;
            cyw43.bt_adv_data_len = alen;
            for (int i = 0; i < alen; i++)
                cyw43.bt_adv_data[i] = p[4 + i];
        }
        cyw43_bt_cmd_complete(op, NULL, 0);
        break;
    }
    case 0x200A: { /* LE_Set_Advertise_Enable */
        int en = (len >= 4) ? (p[3] != 0) : 0;
        if (en && !cyw43.bt_adv_enabled)
            cyw43_bt_adv_announce();
        if (!en && cyw43.bt_adv_enabled && CYW43_DBG)
            fprintf(stderr, "[CYW43] BT ADV disabled\n");
        cyw43.bt_adv_enabled = en;
        if (en)
            bt_adv_next_ms = cyw43_now_ms() + 2000;
        cyw43_bt_cmd_complete(op, NULL, 0);
        break;
    }
    case 0x200B: /* LE_Set_Scan_Parameters */
        cyw43_bt_cmd_complete(op, NULL, 0);
        break;
    case 0x2041: /* LE_Set_Extended_Scan_Parameters */
        cyw43_bt_cmd_complete(op, NULL, 0);
        break;
    case 0x2042: { /* LE_Set_Extended_Scan_Enable: [en, filter_dup, ...] */
        cyw43.bt_ext_scan_enabled = (len >= 4) ? (p[3] != 0) : 0;
        cyw43_bt_cmd_complete(op, NULL, 0);
        break;
    }
    case 0x2005: { /* LE_Set_Random_Address: [addr 6]. Stored; ADV/scans
                    * report it when set (mirrors controllers that-
                    * advertise the random identity). */
        if (len >= 3 + 6) {
            memcpy(cyw43.bt_rand_addr, p + 3, 6);
            cyw43.bt_rand_addr_set = 1;
        }
        cyw43_bt_cmd_complete(op, NULL, 0);
        break;
    }
    case 0x2009: { /* LE_Set_Scan_Response_Data: [len, 31B]. Stored and
                    * announced alongside ADV (SCANNABLE legacy sets). */
        if (len >= 4) {
            int slen = p[3];
            if (slen > 31) slen = 31;
            if (4 + slen > (int)len) slen = (int)len - 4;
            if (slen < 0) slen = 0;
            cyw43.bt_scan_rsp_len = slen;
            for (int i = 0; i < slen; i++)
                cyw43.bt_scan_rsp_data[i] = p[4 + i];
        }
        cyw43_bt_cmd_complete(op, NULL, 0);
        break;
    }
    case 0x200C: { /* LE_Set_Scan_Enable */
        cyw43.bt_scan_enabled = (len >= 4) ? (p[3] != 0) : 0;
        if (CYW43_DBG)
            fprintf(stderr, "[CYW43] BT scan %s\n",
                    cyw43.bt_scan_enabled ? "enabled" : "disabled");
        cyw43_bt_cmd_complete(op, NULL, 0);
        break;
    }
    case 0xFCD2: { /* Vendor: guest registers one GATT attribute with the
                     * host bridge. Params: [handle lo/hi][uuid lo/hi]
                     * [props][vlen][value...]. Command Complete status
                     * 0x00 = registered, 0x0C = table full / bad args.
                     * This is the guest-side half of the guest-DB ABI; the
                     * runner uses the WASM export when the guest is a
                     * bare-metal image that cannot emit vendor HCI. */
        uint8_t st = 0x0C;
        if (len >= 3 + 6) {
            uint16_t h = (uint16_t)(p[3] | ((uint16_t)p[4] << 8));
            uint16_t u = (uint16_t)(p[5] | ((uint16_t)p[6] << 8));
            uint8_t props = p[7];
            int vl = p[8];
            if (vl > BT_GATT_MAX_VALUE) vl = BT_GATT_MAX_VALUE;
            if (3 + 6 + vl <= (int)len && vl >= 0)
                st = bt_gatt_register_attr(h, u, props, p + 9, vl) ? 0 : 0x0C;
        }
        cyw43_bt_cmd_complete_st(op, st, NULL, 0);
        break;
    }
    case 0x200D: { /* LE_Create_Connection: [scan_int, scan_win,
                    * init_filter, peer_type, peerMAC 6, own_type,
                    * conn_int_min/max, latency, timeout, ce_min/max].
                    * With an external controller attached (-bt-hci), the
                    * command goes to real silicon (it owns the LL
                    * handshake, Connection Complete, and the ACL path).
                    * With the internal responder, short-circuit: send
                    * CONNECT_REQ on the room bus and complete immediately. */
        uint8_t peer[6] = {0};
        if (len >= 13) memcpy(peer, p + 7, 6);
        if (bt_hci_sock_path[0] != '\0' || bt_hci_js_mode) {
            /* External controller owns the link: forward the command and
             * let ITS Connection Complete / ACL path drive the guest.
             * Loopback exception: a create-connection to OUR OWN BT
             * identity has no LL peer on ANY controller (RootCanal
             * accepts it with status 0 but no Complete ever arrives),
             * so serve it from the internal loopback exactly as without
             * -bt-hci (same link table, same CC+Complete sequence). */
            if (!memcmp(peer, cyw43.bt_local_addr, 6)) {
                cyw43_bt_cmd_complete(op, NULL, 0);
                bt_gatt_connect_to(peer);
                break;
            }
            bt_hci_forward_sync_ext(p, len, 0x01);
            return;
        }
        cyw43_bt_cmd_complete(op, NULL, 0);  /* status 0 first */
        if (!bt_gatt_link.active) {
            /* LE Connection Complete as the central role. */
            bt_gatt_connect_to(peer);
        }
        break;
    }
    case 0x0406: { /* Disconnect: [handle_lo, handle_hi, reason]. */
        /* Classic BR/EDR link? Teardown with the spec-shaped
         * Disconnection Complete ([status][handle][reason]); LE
         * links keep their legacy path below. A SCO/eSCO handle tears
         * down only the synchronous link (owning ACL stays up). */
        if (len >= 6 && bt_classic_sco_by_handle(
                (uint16_t)(p[3] | ((uint16_t)p[4] << 8)))) {
            cyw43_bt_cmd_complete(op, NULL, 0);
            bt_classic_disconnect_sco_handle(
                (uint16_t)(p[3] | ((uint16_t)p[4] << 8)), p[5]);
            break;
        }
        if (len >= 6 && bt_classic_link_by_handle(
                (uint16_t)(p[3] | ((uint16_t)p[4] << 8)))) {
            cyw43_bt_cmd_complete(op, NULL, 0);
            bt_classic_disconnect_handle(
                (uint16_t)(p[3] | ((uint16_t)p[4] << 8)), p[5]);
            break;
        }
        cyw43_bt_cmd_complete(op, NULL, 0);
        if (bt_gatt_link.active && vnet.enabled && cyw43.vnet_port >= 0) {
            uint8_t f[14 + 6 + 1 + 1];
            memset(f, 0xFF, 6);
            memcpy(f + 6, cyw43.mac_addr, 6);
            f[12] = 0x88; f[13] = 0xB6;
            memcpy(f + 14, bt_gatt_link.peer, 6);
            f[20] = 1; f[21] = 0xF1;
            vnet_tx_frame(cyw43.vnet_port, f, 22);
        }
        if (bt_gatt_link.active) {
            bt_gatt_link.active = 0;
            uint8_t ev[4] = { 0x05, 3, 0x42, 0x00 };
            ev[3] = 0x16;  /* local host terminated */
            cyw43_bt_queue_hci(0x04, ev, 4);
        }
        break;
    }
    /* ---- Extended advertising set 0 (0x2036 params / 0x2037 data /
     * 0x2039 enable). Modeled as legacy ADV on the room bus: params
     * cached, data announced like 0x2008, enable beacons like 0x200A. */
    case 0x2036: { /* LE_Set_Extended_Advertising_Parameters */
        if (len >= 3 + 1 + 6) cyw43.bt_ext_adv_sid = p[4] & 0x0F;
        cyw43_bt_cmd_complete(op, NULL, 0);
        break;
    }
    case 0x2037: { /* LE_Set_Extended_Advertising_Data: [set, op, frag, len, data] */
        if (len >= 3 + 4) {
            int dlen = p[6];
            if (dlen > 251) dlen = 251;
            if (7 + dlen > (int)len) dlen = (int)len - 7;
            if (dlen < 0) dlen = 0;
            cyw43.bt_ext_adv_len = dlen;
            for (int i = 0; i < dlen; i++)
                cyw43.bt_ext_adv_data[i] = p[7 + i];
            /* Mirror first 31B into the legacy ADV slot so room peers
             * and scanners see the same payload. */
            int m = dlen > 31 ? 31 : dlen;
            cyw43.bt_adv_data_len = m;
            for (int i = 0; i < m; i++)
                cyw43.bt_adv_data[i] = cyw43.bt_ext_adv_data[i];
        }
        cyw43_bt_cmd_complete(op, NULL, 0);
        break;
    }
    case 0x2039: { /* LE_Set_Extended_Advertising_Enable: [en, nsets, set, dur, maxev] */
        int en = (len >= 4) ? (p[3] != 0) : 0;
        cyw43.bt_ext_adv_enabled = en;
        if (en && !cyw43.bt_adv_enabled)
            cyw43_bt_adv_announce();
        cyw43.bt_adv_enabled = en ? 1 : cyw43.bt_adv_enabled;
        if (en)
            bt_adv_next_ms = cyw43_now_ms() + 2000;
        cyw43_bt_cmd_complete(op, NULL, 0);
        break;
    }
    /* ---- Data length / PHY (0x2022/23/30/32), per-connection.
     * PHY is a link property: Set_Default_PHY's ALL flag applies to
     * every connection; without it, [handle] selects one link. Valid
     * PHY values are 1 (1M), 2 (2M), 3 (Coded); anything else is
     * Invalid Parameter (0x12). Max data length reports the
     * controller maximum (251 octets, 2120 us) and honours a
     * suggested default written by 0x2022. */
    case 0x2022: { /* LE_Write_Suggested_Default_Data_Length */
        if (len >= 3 + 4) {
            cyw43.bt_max_tx_octets = p[3] | ((uint16_t)p[4] << 8);
            cyw43.bt_max_tx_time = p[5] | ((uint16_t)p[6] << 8);
        }
        cyw43_bt_cmd_complete(op, NULL, 0);
        break;
    }
    case 0x2023: { /* LE_Read_Maximum_Data_Length: octets+time x2 */
        uint16_t oct = cyw43.bt_max_tx_octets ? cyw43.bt_max_tx_octets : 251;
        uint16_t tim = cyw43.bt_max_tx_time ? cyw43.bt_max_tx_time : 2120;
        uint8_t v[8] = { (uint8_t)(oct & 0xFF), (uint8_t)(oct >> 8),
                         (uint8_t)(tim & 0xFF), (uint8_t)(tim >> 8),
                         0xFB, 0x00, 0x48, 0x08 };
        cyw43_bt_cmd_complete(op, v, 8);
        break;
    }
    case 0x2030: { /* LE_Read_PHY: [handle] -> CC(status, handle, tx, rx) */
        uint16_t hnd = (len >= 5) ? (uint16_t)(p[3] | (p[4] << 8)) : 0x42;
        int li = bt_gatt_link_by_handle(hnd);
        uint8_t v[4] = { (uint8_t)(hnd & 0xFF), (uint8_t)(hnd >> 8), 1, 1 };
        if (li >= 0) {
            v[2] = bt_gatt_links[li].phy_tx ? bt_gatt_links[li].phy_tx : 1;
            v[3] = bt_gatt_links[li].phy_rx ? bt_gatt_links[li].phy_rx : 1;
        }
        cyw43_bt_cmd_complete(op, v, 4);
        break;
    }
    case 0x2032: { /* LE_Set_Default_PHY: [all_phys, tx_phys, rx_phys] */
        uint8_t st = 0x00;
        if (len >= 3 + 3) {
            uint8_t all = p[3], txp = p[4], rxp = p[5];
            /* ALL set: both fields must be valid (1..3). ALL clear:
             * 0 in a field means "no change"; nonzero must be 1..3. */
            int valid = (all & 0x01)
                ? (txp >= 1 && txp <= 3 && rxp >= 1 && rxp <= 3)
                : ((txp == 0 || (txp >= 1 && txp <= 3)) &&
                   (rxp == 0 || (rxp >= 1 && rxp <= 3)));
            if (!valid) {
                st = 0x12;                     /* Invalid Parameter */
            } else {
                for (int i = 0; i < BT_GATT_MAX_LINKS; i++) {
                    if (!bt_gatt_links[i].active) continue;
                    if (all & 0x01) {
                        bt_gatt_links[i].phy_tx = txp;
                        bt_gatt_links[i].phy_rx = rxp;
                    } else {
                        if (txp) bt_gatt_links[i].phy_tx = txp;
                        if (rxp) bt_gatt_links[i].phy_rx = rxp;
                    }
                }
                cyw43.bt_tx_phy = txp;
                cyw43.bt_rx_phy = rxp;
            }
        }
        cyw43_bt_cmd_complete_st(op, st, NULL, 0);
        break;
    }
    case 0x2019: { /* LE_Start_Encryption: [handle 2][rand 8][ediv 2][LTK 16] */
        int hnd = (len >= 5) ? (p[3] | (p[4] << 8)) : -1;
        int li = (hnd >= 0) ? bt_gatt_link_by_handle((uint16_t)hnd) : -1;
        cyw43_bt_cmd_complete(op, NULL, 0);
        if (li >= 0 && len >= 3 + 28) {
            struct bt_gatt_link_state *L = &bt_gatt_links[li];
            memcpy(L->smp_rand, p + 11, 8);
            memcpy(L->smp_ediv, p + 19, 2);
            memcpy(L->smp_ltk, p + 21, 16);
            L->smp_bonded = 1;
            bt_smp_raise_encryption_change(li, 1);
        }
        break;
    }
    case 0x201A: { /* LE_Long_Term_Key_Request_Reply: [handle 2][LTK 16] */
        int hnd = (len >= 5) ? (p[3] | (p[4] << 8)) : -1;
        int li = (hnd >= 0) ? bt_gatt_link_by_handle((uint16_t)hnd) : -1;
        cyw43_bt_cmd_complete(op, NULL, 0);
        if (li >= 0 && len >= 3 + 18) {
            memcpy(bt_gatt_links[li].smp_ltk, p + 5, 16);
            bt_gatt_links[li].smp_bonded = 1;
            bt_smp_raise_encryption_change(li, 1);
        }
        break;
    }
    case 0x201B: { /* LE_Long_Term_Key_Request_Negative_Reply: [handle 2] */
        int hnd = (len >= 5) ? (p[3] | (p[4] << 8)) : -1;
        int li = (hnd >= 0) ? bt_gatt_link_by_handle((uint16_t)hnd) : -1;
        cyw43_bt_cmd_complete(op, NULL, 0);
        if (li >= 0) bt_smp_raise_encryption_change(li, 0);
        break;
    }
    /* ---- SMP stub (0x0C56 Pin_Request reply-class + 0x0430 IO-cap
     * passkey class). Real pairing crypto needs a controller; we ack so
     * stacks proceed, and record pairing-start for the trace log. */
    case 0x0C56: /* Pin_Code_Request_Reply (SMP-adjacent legacy pairing) */
        cyw43.bt_smp_pairing = 1;
        cyw43_bt_cmd_complete(op, cyw43.mac_addr, 6);
        break;
    case 0x0C57: /* Read_Local_OOB_Data (Controller & Baseband OCF
                  * 0x57): classic responder owns it (C+R, 32B). The
                  * pre-existing stub answered with the MAC here;
                  * fall back to it only if classic declines. */
        if (bt_classic_hci_cmd(op, p, len)) break;
        cyw43.bt_smp_pairing = 0;
        cyw43_bt_cmd_complete(op, cyw43.mac_addr, 6);
        break;
    case 0xFC01: { /* Broadcom Set_BD_ADDR (chipset init): [addr 6].
                    * The CYW43 btstack chipset sends this during init
                    * (hci_set_bd_addr(mac+1)). Adopt it as the BT identity
                    * (bt_local_addr) so ADV frames and the guest's
                    * local_bd_addr (synced from our Read_BD_ADDR reply)
                    * agree. WiFi mac_addr is untouched. */
        if (len >= 3 + 6) {
            memcpy(cyw43.bt_rand_addr, p + 3, 6);
            cyw43.bt_rand_addr_set = 1;
            memcpy(cyw43.bt_local_addr, p + 3, 6);
        }
        cyw43_bt_cmd_complete(op, NULL, 0);
        break;
    }
    case 0x2060: { /* LE_Read_Buffer_Size_V2: ACL + ISO buffer sizes. */
        const uint8_t v[6] = {0x1B, 0x00, 0x04, 0x1B, 0x00, 0x04};
        cyw43_bt_cmd_complete(op, v, 6);
        break;
    }
    case 0x2017: { /* LE_Encrypt: AES-128-ECB(key, plaintext), FIPS-197.
                    * Params: 16B key then 16B plaintext. */
        uint8_t v[16] = {0};
        if (len >= 3 + 32) {
            uint8_t rk[176];
            aes128_expand(p + 3, rk);
            aes128_encrypt_block(rk, p + 19, v);
        }
        cyw43_bt_cmd_complete(op, v, 16);
        break;
    }
    default:
        /* BR/EDR command surface (inquiry, create/accept connection,
         * authentication/PIN/link-key/SSP, encryption, name, ...):
         * handled by the classic responder below, which queues its
         * own Command Complete. Unhandled opcodes fall through to
         * the Broadcom-vendor ack so init always proceeds. */
        if (bt_classic_hci_cmd(op, p, len))
            break;
        cyw43_bt_cmd_complete(op, NULL, 0);
        break;
    }
}

/* Consume newly arrived host->BT packets (called on H2B_IN write).
 * ALSO polled from the WFE fast-forward path (see cpu.c): the guest's
 * BT bring-up sits in cyw43_delay_ms -> best_effort_wfe_or_timeout ->
 * WFE loops whose timer IRQs we never model, so without host-side
 * pumping the H2B ring would never drain during those spins. Polling
 * here is side-effect-free when no new bytes arrived (avail==0). */
void cyw43_bt_hci_poll(void) {
    bt_classic_power_poll_from_wall();  /* BR sniff/hold/park anchors */
    uint32_t in = bt_ram_rd32(0x2000) & 0xFFF;
    uint32_t out = cyw43.bt_h2b_out & 0xFFF;
    uint32_t avail = (in - out) & 0xFFF;
    if (avail > 0x800) {  /* stale shadow (re-init?): resync, drop */
        cyw43.bt_h2b_out = in;
        bt_ram_wr32(0x2004, in);
        return;
    }
    /* Server-side notify/indicate outbox drains first so request/response
     * traffic behind it never starves a queued Handle-Value PDU. */
    if (bt_gatt_ntf_queued && bt_gatt_link.active) bt_gatt_poll_notify();
    while (avail >= 4) {
        uint8_t hdr[4];
        for (int i = 0; i < 4; i++)
            hdr[i] = cyw43.bt_ram[(out + i) & 0xFFF];
        uint32_t hlen = hdr[0] | ((uint32_t)hdr[1] << 8);
        uint8_t type = hdr[3];
        uint32_t pktlen = 4 + ((hlen + 3) & ~3u);
        /* Cap raised 264 -> 1032 for BR/EDR ACL (Read_Buffer_Size
         * advertises 1021-byte ACL packets); LE ATT traffic is far
         * below either bound and the avail check still guards. */
        if (pktlen > avail || pktlen > 1032) break;
        uint8_t payload[1032];
        for (uint32_t i = 0; i < hlen && i < sizeof(payload); i++)
            payload[i] = cyw43.bt_ram[(out + 4 + i) & 0xFFF];
        out = (out + pktlen) & 0xFFF;
        avail -= pktlen;
        cyw43.bt_h2b_out = out;
        bt_ram_wr32(0x2004, out);
        /* Guest->controller HCI ACL (L2CAP/ATT, ring type 0x02): with the
         * internal responder, serve ATT for OUR virtual link directly
         * (loopback GATT); anything else still forwards below. */
        if (type == 0x02) {
            extern int bt_gatt_handle_h2b_acl(const uint8_t *p, int len);
            if (bt_gatt_handle_h2b_acl(payload, (int)hlen))
                continue;  /* consumed: response already queued */
            /* fall through to forward below (external controller/room) */
        }
        /* H4 uplink for every unhandled packet (commands AND unmatched
         * ACL): JS ring, unix socket, else internal command responder.
         * NOTE: with no -bt-hci path and no JS mode, only type 0x01
         * (commands) reach the internal responder; type 0x02 without a
         * virtual link has nowhere to go and is dropped. */
        {
            uint32_t cplen = hlen > 264 ? 264 : hlen;
            /* Internal responder: guest SCO packets (type 0x03) go to
             * the classic SCO sink (PCM ring). With an external
             * controller (JS/socket) they forward verbatim below. */
            if (!bt_hci_js_mode && bt_hci_sock_path[0] == '\0' &&
                type == 0x03) {
                bt_classic_handle_h2b_sco(payload, (int)hlen);
                continue;
            }
            /* Guest-DB ABI: vendor HCI 0xFCD2 is answered by the internal
             * bridge even when the JS H4 uplink is active (a real external
             * controller does not know this opcode). Everything else still
             * goes to the controller. */
            if (bt_hci_js_mode && type == 0x01 && hlen >= 3 &&
                ((uint16_t)payload[0] | ((uint16_t)payload[1] << 8)) == 0xFCD2) {
                cyw43_bt_hci_cmd(payload, hlen);
                continue;
            }
            if (bt_hci_js_mode) {
                /* Browser/WASM uplink: ring for the embedder to drain. */
                uint32_t total = 1 + cplen;
                int n = (bt_hci_js_tx_head + 1) % 8;
                if (n != bt_hci_js_tx_tail && total <= 1088) {
                    bt_hci_js_tx[bt_hci_js_tx_head][0] = type;
                    for (uint32_t i = 0; i < cplen; i++)
                        bt_hci_js_tx[bt_hci_js_tx_head][1 + i] = payload[i];
                    bt_hci_js_tx_len[bt_hci_js_tx_head] = (uint16_t)total;
                    bt_hci_js_tx_head = n;
                }
            } else if (bt_hci_sock_path[0] != '\0') {
                uint8_t h4[264 + 1];
                h4[0] = type;
                for (uint32_t i = 0; i < cplen; i++)
                    h4[1 + i] = payload[i];
                bt_hci_forward_sync(h4, 1 + (int)cplen);
            } else if (type == 0x01) {
                cyw43_bt_hci_cmd(payload, hlen);
            }
        }
    }
    /* ERTM timing model: one poll tick per poll invocation, taken
     * after any H2B packets above were processed (so acknowledgments
     * in this poll land before timer expiry is considered). */
    bt_classic_ertm_tick_all();
}

/* ========================================================================
 * Backplane Access (Function 1)
 * ======================================================================== */

static uint32_t cyw43_backplane_read(uint32_t addr) {
    /* SPI backplane addresses carry SBSDIO_SB_ACCESS_2_4B_FLAG (0x8000);
     * strip it before every compare below (window regs, direct regs,
     * SDIO alias, and the windowed full_addr path all use raw offsets). */
    addr &= ~0x8000u;
    /* CHIPCLKCSR - ALP/HT clock status (SDIO func1 direct register) */
    if (addr == CYW43_BP_CHIPCLKCSR) {
        return cyw43.chipclkcsr;
    }

    /* SDIO_INT_STATUS (full 0x18002020): the SAME word as BT INT_STATUS.
     * The BT driver (cyw43_ll_bt_has_work) reads it windowed: the driver
     * sets the window to 0x18000000 (full & ~0x7FFF) then reads raw
     * 0x0A020 (0x2020 + 0x8000 flag, stripped above). Reconstruct the
     * full address from window + low 15 bits and match that single
     * form: it covers the stale-window case too (bp_window still
     * 0x18000000 when set_backplane_window is a no-op). Without this
     * the FC_CHANGE clear is dropped, bt_has_work stays true forever,
     * and the guest spins on the same stale CC read (0A020 x360k,
     * never issuing 0x1001+). */
    uint32_t sdio_full = cyw43.bp_window | (addr & 0x7FFF);
    if (sdio_full == 0x18002020u) {
        /* The FC_CHANGE bit itself stays level while B2H bytes wait (so
         * no wakeup is lost), but READING the word acks the BT share of
         * the HOST_WAKE edge: deassert the line here. The guest's
         * level-IRQ handler already disabled its own IRQ enable on
         * entry; the line must be LOW when POST_POLL_HOOK re-enables
         * it, or it refires instantly into an IRQ/PendSV ping-pong
         * that starves the scheduler task which consumes B2H. A NEW
         * B2H packet reasserts (see cyw43_bt_queue_hci). */
        if (cyw43_bt_pending())
            cyw43.bt_int_status |= CYW43_BT_FC_CHANGE;
        if (cyw43.bt_wake_pending && (cyw43.bt_int_status & CYW43_BT_FC_CHANGE)) {
            cyw43.bt_wake_pending = 0;
            cyw43_update_irq();
        }
        if (CYW43_DBG) {
            /* Sampled guest-PC log: the guest spins here ~1M× while
             * the Reset CC sits queued. First 10 + every 100kth shows
             * which caller spins (bt_has_work vs WLAN SDIO clear)
             * without flooding the trace. cpu.r[15] mirrors the
             * GPIO-TRACE pc= pattern; cpu.r[14] (LR) identifies the
             * caller inside cyw43_spi_transfer. */
            static unsigned sdio_rd_n = 0;
            if (sdio_rd_n < 10 || (sdio_rd_n % 100000) == 0)
                fprintf(stderr, "[CYW43] SDIO_INT rd #%u pc=0x%08X lr=0x%08X "
                        "-> 0x%08X (pend=%d in=%u out=%u)\n",
                        sdio_rd_n, cpu.r[15], cpu.r[14], cyw43.bt_int_status,
                        cyw43_bt_pending(), cyw43.bt_b2h_in & 0xFFF,
                        bt_ram_rd32(0x200C) & 0xFFF);
            sdio_rd_n++;
        }
        return cyw43.bt_int_status;
    }

    /* Window address register reads */
    if (addr == 0x1000A) return (cyw43.bp_window >> 8) & 0xFF;
    if (addr == 0x1000B) return (cyw43.bp_window >> 16) & 0xFF;
    if (addr == 0x1000C) return (cyw43.bp_window >> 24) & 0xFF;

    /* SDIO func1 direct registers (full 17-bit address, no windowing) */
    if (addr == CYW43_BP_F2_WATERMARK) {
        /* F2 watermark scratch: BT-enabled guests write 0x10 then read
         * it back; a mismatch aborts bus_init with -EIO. */
        return cyw43.f2_watermark;
    }
    if (addr == 0x1001F) {
        /* SBSDIO_FUNC1_SLEEPCSR (KSO): KSO bit tracks guest writes,
         * DEVICE_ON always set. A stuck-1 KSO makes the driver's
         * 64-round kso_set(0) sleep-confirm spin on every idle poll. */
        return cyw43.sleepcsr;
    }

    /* Windowed backplane access: reconstruct full address from window + offset */
    uint32_t full_addr = cyw43.bp_window | (addr & 0x7FFF);

    /* Chip ID at CHIPCOMMON offset 0 */
    if (full_addr == 0x18000000u)
        return CYW43439_CHIP_ID;

    /* Core wrapper registers (use full address comparison) */
    if (full_addr == CYW43_WLAN_RESETCTRL)  return cyw43_wlan_resetctrl;
    if (full_addr == CYW43_WLAN_IOCTRL)     return cyw43_wlan_ioctrl;
    if (full_addr == CYW43_SOCRAM_RESETCTRL) return cyw43_socram_resetctrl;
    if (full_addr == CYW43_SOCRAM_IOCTRL)    return cyw43_socram_ioctrl;

    /* BT core: firmware is "already loaded" so FW_RDY/AWAKE always set;
     * HOST_CTRL returns stored bits; RAM base is discovered by driver. */
    if (full_addr == CYW43_BT_CTRL_REG)
        return CYW43_BT_FW_RDY | CYW43_BT_AWAKE;
    if (full_addr == CYW43_BT_HOST_CTRL_REG) return cyw43.bt_host_ctrl;
    if (full_addr == CYW43_BT_RAM_BASE_REG) return CYW43_BT_RAM_BASE;
    if (full_addr == CYW43_BT_INT_STATUS_REG) {
        /* Same word as SDIO_INT_STATUS above (identical address): the
         * read acks the BT HOST_WAKE edge the same way. */
        if (cyw43_bt_pending())
            cyw43.bt_int_status |= CYW43_BT_FC_CHANGE;
        if (cyw43.bt_wake_pending && (cyw43.bt_int_status & CYW43_BT_FC_CHANGE)) {
            cyw43.bt_wake_pending = 0;
            cyw43_update_irq();
        }
        return cyw43.bt_int_status;
    }
    if (full_addr >= CYW43_BT_RAM_BASE &&
        full_addr + 4 <= CYW43_BT_RAM_BASE + CYW43_BT_RAM_SIZE) {
        uint32_t o = full_addr - CYW43_BT_RAM_BASE;
        uint32_t v = (uint32_t)cyw43.bt_ram[o] |
               ((uint32_t)cyw43.bt_ram[o + 1] << 8) |
               ((uint32_t)cyw43.bt_ram[o + 2] << 16) |
               ((uint32_t)cyw43.bt_ram[o + 3] << 24);
        /* B2H consumer index (B2H_OUT @ 0x200C) is the ONLY proof the
         * guest consumed the queued Reset CC. Log every write to the
         * index word + every read of it (unconditional: only ~10
         * expected per run, and this is the crux of the stall). */
        if (CYW43_DBG && o == 0x200C)
            fprintf(stderr, "[CYW43] B2H_OUT rd pc=0x%08X -> 0x%08X "
                    "(b2h_in=%u win=0x%08X)\n",
                    cpu.r[15], v, cyw43.bt_b2h_in & 0xFFF,
                    cyw43.bp_window);
        if (CYW43_DBG) {
            /* Trace BT-RAM windowed accesses: indices live at 0x2000+,
             * payload at 0x0000-0x1FFF (H2B) / 0x1000-0x1FFF (B2H).
             * First 40 + every 200kth: enough to see the one index-block
             * read vs the missing payload follow-up. */
            static unsigned btram_n = 0;
            if (btram_n < 40 || (btram_n % 200000) == 0)
                fprintf(stderr, "[CYW43] BT_RAM rd #%u pc=0x%08X "
                        "off=0x%04X -> 0x%08X (win=0x%08X)\n",
                        btram_n, cpu.r[15], o, v, cyw43.bp_window);
            btram_n++;
        }
        return v;
    }

    /* BT firmware download window: return 0 (readback of patchram
     * is only used for alignment padding, never validated). */
    if (full_addr >= 0x19000000u && full_addr < 0x19400000u)
        return 0;

    if (cpu.debug_enabled || CYW43_DBG)
        fprintf(stderr, "[CYW43] Backplane read addr=0x%05X (full=0x%08X) -> 0\n",
                addr, full_addr);
    return 0;
}

static void cyw43_backplane_write(uint32_t addr, uint32_t val) {
    /* Strip SBSDIO_SB_ACCESS_2_4B_FLAG like the read path. */
    addr &= ~0x8000u;
    /* Window address registers: 3 byte writes build the window */
    if (addr == 0x1000A) { /* SDIO_BACKPLANE_ADDRESS_LOW: bits [15:8] */
        cyw43.bp_window = (cyw43.bp_window & 0xFFFF00FFu) | ((val & 0xFF) << 8);
        if (CYW43_DBG)
            fprintf(stderr, "[CYW43] WIN <= %08X (set LOW=%02X)\n",
                    cyw43.bp_window, val & 0xFF);
        return;
    }
    if (addr == 0x1000B) { /* SDIO_BACKPLANE_ADDRESS_MID: bits [23:16] */
        cyw43.bp_window = (cyw43.bp_window & 0xFF00FFFFu) | ((val & 0xFF) << 16);
        if (CYW43_DBG)
            fprintf(stderr, "[CYW43] WIN <= %08X (set MID=%02X)\n",
                    cyw43.bp_window, val & 0xFF);
        return;
    }
    if (addr == 0x1000C) { /* SDIO_BACKPLANE_ADDRESS_HIGH: bits [31:24] */
        cyw43.bp_window = (cyw43.bp_window & 0x00FFFFFFu) | ((val & 0xFF) << 24);
        if (CYW43_DBG)
            fprintf(stderr, "[CYW43] WIN <= %08X (set HIGH=%02X)\n",
                    cyw43.bp_window, val & 0xFF);
        return;
    }

    /* CHIPCLKCSR write (SDIO func1 direct register) */
    if (addr == CYW43_BP_CHIPCLKCSR) {
        cyw43.chipclkcsr = val | CYW43_HT_AVAIL | CYW43_ALP_AVAIL;
        return;
    }

    /* SLEEPCSR write: KSO bit sticks (DEVICE_ON always reads set). */
    if (addr == 0x1001F) {
        cyw43.sleepcsr = (uint8_t)((val & 0x01) | 0x02);
        return;
    }

    /* F2 watermark scratch write (see read path). */
    if (addr == CYW43_BP_F2_WATERMARK) {
        cyw43.f2_watermark = (uint8_t)(val & 0xFF);
        return;
    }

    /* Windowed backplane access: reconstruct full address */
    uint32_t full_addr = cyw43.bp_window | (addr & 0x7FFF);

    /* SDIO_INT_STATUS write: same word as BT INT_STATUS (see the read
     * path above: match the reconstructed full 0x18002020).
     * Plain write-1-to-clear: the FC_CHANGE bit itself stays level via
     * the read path while B2H bytes wait (no wakeup lost), and the
     * HOST_WAKE edge was already acked by the read that precedes this
     * write in bt_has_work. */
    if (full_addr == 0x18002020u) {
        cyw43.bt_int_status &= ~val;
        return;
    }

    /* Core wrapper registers (use full address comparison) */
    if (full_addr == CYW43_WLAN_RESETCTRL)  { cyw43_wlan_resetctrl = val & 0xFF; return; }
    if (full_addr == CYW43_WLAN_IOCTRL)     { cyw43_wlan_ioctrl = val & 0xFF; return; }
    if (full_addr == CYW43_SOCRAM_RESETCTRL) { cyw43_socram_resetctrl = val & 0xFF; return; }
    if (full_addr == CYW43_SOCRAM_IOCTRL)    { cyw43_socram_ioctrl = val & 0xFF; return; }

    /* BT core: HOST_CTRL stored RMW; BT RAM window byte-stored;
     * INT_STATUS is write-1-to-clear (BT FC_CHANGE for HCI events).
     * NOTE: the WLAN SDIO_INT_STATUS paths above already match the
     * full 0x18002020 address, so no separate full-address case is
     * needed here. */
    if (full_addr == CYW43_BT_HOST_CTRL_REG) { cyw43.bt_host_ctrl = val; return; }
    if (full_addr == CYW43_BT_INT_STATUS_REG) {
        /* Plain write-1-to-clear (same word as above). */
        cyw43.bt_int_status &= ~val;
        return;
    }
    if (full_addr >= CYW43_BT_RAM_BASE &&
        full_addr + 4 <= CYW43_BT_RAM_BASE + CYW43_BT_RAM_SIZE) {
        uint32_t o = full_addr - CYW43_BT_RAM_BASE;
        cyw43.bt_ram[o] = val & 0xFF;
        cyw43.bt_ram[o + 1] = (val >> 8) & 0xFF;
        cyw43.bt_ram[o + 2] = (val >> 16) & 0xFF;
        cyw43.bt_ram[o + 3] = (val >> 24) & 0xFF;
        if (CYW43_DBG) {
            static unsigned btramw_n = 0;
            if (btramw_n < 40 || (btramw_n % 200000) == 0)
                fprintf(stderr, "[CYW43] BT_RAM wr #%u pc=0x%08X "
                        "off=0x%04X <= 0x%08X (win=0x%08X)\n",
                        btramw_n, cpu.r[15], o, val, cyw43.bp_window);
            btramw_n++;
        }
        /* Host appended HCI bytes: parse + answer synchronously.
         * Bulk writes land consecutive words, so any word covering
         * H2B_IN (offset 0x2000) means new bytes arrived. */
        if (o <= 0x2000 && 0x2000 < o + 4)
            cyw43_bt_hci_poll();
        /* Host consumed BT bytes: re-evaluate the shared wake line. */
        if (o <= 0x200C && 0x200C < o + 4)
            cyw43_update_irq();
        return;
    }
    /* BT firmware download window (cybt_fw_download writes the 43439
     * patchram image at BTFW_MEM_OFFSET 0x19000000 + dest): accept and
     * ignore — firmware is modeled as already loaded (FW_RDY/AWAKE
     * always set). Without this the writes fall to the unmapped debug
     * print and, worse, any future range check could trap; the download
     * then completes and the driver proceeds to HCI bring-up. */
    if (full_addr >= 0x19000000u && full_addr < 0x19400000u)
        return;

    if (cpu.debug_enabled || CYW43_DBG)
        fprintf(stderr, "[CYW43] Backplane write addr=0x%05X (full=0x%08X) = 0x%08X\n",
                addr, full_addr, val);
}

/* ========================================================================
 * GPIO-Level gSPI (legacy, unused by Pico SDK PIO driver)
 * ======================================================================== */

static uint8_t dio_out_value = 0;
static int dio_out_bit = 0;

static void cyw43_clock_bit(int dio_in) {
    cyw43_spi_state_t *s = &cyw43.spi;

    if (!s->in_data_phase) {
        s->cmd_word = (s->cmd_word << 1) | (dio_in & 1);
        s->cmd_bits++;
        if (s->cmd_bits >= 32) {
            /* Would need to process command here */
            s->in_data_phase = 1;
        }
    } else if (s->is_write) {
        /* Write data phase */
    } else {
        /* Read data phase */
        if (dio_out_bit == 0) {
            if (s->resp_offset < s->resp_len)
                dio_out_value = s->resp_buf[s->resp_offset++];
            else
                dio_out_value = 0;
        }
        dio_out_bit++;
        if (dio_out_bit >= 8) dio_out_bit = 0;
    }
}

int cyw43_gpio_intercept(uint32_t gpio, uint32_t value) {
    if (!cyw43.enabled) return 0;

    switch (gpio) {
    case WL_CS:
        if (value == 0) {
            cyw43.spi.cs_active = 1;
            cyw43.spi.cmd_word = 0;
            cyw43.spi.cmd_bits = 0;
            cyw43.spi.in_data_phase = 0;
            cyw43.spi.data_offset = 0;
            dio_out_bit = 0;
        } else {
            cyw43.spi.cs_active = 0;
        }
        return 1;
    case WL_CLK:
        if (cyw43.spi.cs_active && value == 1) {
            int dio_in = 0;
            cyw43_clock_bit(dio_in);
        }
        return 1;
    case WL_DIO:
        return 1;
    default:
        return 0;
    }
}

uint32_t cyw43_gpio_read_dio(void) {
    if (!cyw43.enabled) return 0;
    cyw43_spi_state_t *s = &cyw43.spi;
    if (!s->cs_active || s->is_write || !s->in_data_phase) return 0;
    return (dio_out_value >> (7 - dio_out_bit)) & 1;
}

void cyw43_add_scan_result_ex(const char *ssid, int rssi, int channel,
                             int auth, const char *password) {
    if (cyw43.scan_count >= CYW43_MAX_SCAN_RESULTS) return;

    cyw43_scan_result_t *r = &cyw43.scan_results[cyw43.scan_count];
    snprintf(r->ssid, CYW43_MAX_SSID_LEN + 1, "%s", ssid);
    r->ssid[CYW43_MAX_SSID_LEN] = '\0';
    r->rssi = (int16_t)rssi;
    r->channel = (uint8_t)channel;
    r->auth_mode = (uint8_t)auth;
    snprintf(r->password, sizeof(r->password), "%s", password ? password : "");

    uint32_t hash = 0x12345678;
    for (const char *p = ssid; *p; p++)
        hash = hash * 31 + *p;
    r->bssid[0] = 0x02;
    r->bssid[1] = (hash >> 24) & 0xFF;
    r->bssid[2] = (hash >> 16) & 0xFF;
    r->bssid[3] = (hash >>  8) & 0xFF;
    r->bssid[4] = (hash >>  0) & 0xFF;
    r->bssid[5] = cyw43.scan_count;

    cyw43.scan_count++;
}

void cyw43_add_scan_result(const char *ssid, int rssi, int channel, int auth) {
    cyw43_add_scan_result_ex(ssid, rssi, channel, auth, NULL);
}

/* Join authentication check: a secured, known AP only accepts the
 * passphrase configured for it; open/unknown APs and APs without an
 * expectation accept anything (the chip would just try). */
int cyw43_join_auth_check(const char *ssid, const uint8_t *key, int key_len) {
    if (!ssid) return 1;
    for (int i = 0; i < cyw43.scan_count; i++) {
        const cyw43_scan_result_t *r = &cyw43.scan_results[i];
        if (strcmp(r->ssid, ssid) != 0) continue;
        if (r->auth_mode == 0) return 1;          /* open network */
        if (r->password[0] == '\0') return 1;     /* no expectation set */
        if (!key || key_len <= 0) return 0;       /* secured, no key */
        int plen = (int)strlen(r->password);
        return key_len == plen && memcmp(key, r->password, (size_t)plen) == 0;
    }
    return 1;  /* unknown SSID: permissive, like a real chip that tries */
}

/* Remove a scan result by SSID (e.g. soft-AP going down). */
static void cyw43_del_scan_result(const char *ssid) {
    for (int i = 0; i < cyw43.scan_count; i++) {
        if (strncmp(cyw43.scan_results[i].ssid, ssid, CYW43_MAX_SSID_LEN + 1) == 0) {
            memmove(&cyw43.scan_results[i], &cyw43.scan_results[i + 1],
                    (size_t)(cyw43.scan_count - i - 1) * sizeof(cyw43_scan_result_t));
            cyw43.scan_count--;
            return;
        }
    }
}

/* Bring the soft-AP up/down: track state, publish/withdraw the beacon
 * (scan list), and queue AP-interface events for the driver. */
static void cyw43_ap_set_up(int up) {
    if (up && !cyw43.ap_up) {
        cyw43.ap_up = 1;
        if (cyw43.ap_ssid[0])
            cyw43_add_scan_result(cyw43.ap_ssid, -50,
                                  cyw43.ap_channel ? cyw43.ap_channel : 6, 0);
        cyw43_queue_event_if(CYW43_EV_SET_SSID, CYW43_STATUS_SUCCESS, 0, 0, 1);
        cyw43_queue_event_if(CYW43_EV_LINK, CYW43_STATUS_SUCCESS, 0, 1, 1);
        if (CYW43_DBG)
            fprintf(stderr, "[CYW43] AP up: '%s' ch=%d\n",
                    cyw43.ap_ssid, cyw43.ap_channel);
    } else if (!up && cyw43.ap_up) {
        cyw43.ap_up = 0;
        if (cyw43.ap_ssid[0])
            cyw43_del_scan_result(cyw43.ap_ssid);
        cyw43_queue_event_if(CYW43_EV_DISASSOC, CYW43_STATUS_SUCCESS, 0, 0, 1);
    }
}

/* ========================================================================
 * PIO-Level gSPI Protocol Handling
 *
 * The Pico SDK CYW43 driver uses PIO0 SM0 for gSPI communication.
 * TX FIFO writes = gSPI command/data words
 * RX FIFO reads  = gSPI response words
 * ======================================================================== */

static enum {
    PIO_CYW43_IDLE,
    PIO_CYW43_WRITE,
    PIO_CYW43_READ
} pio_cyw43_phase = PIO_CYW43_IDLE;

static uint32_t pio_cmd_function;
static uint32_t pio_cmd_address;
static uint32_t pio_cmd_size;
static uint32_t pio_words_remaining;

static uint32_t pio_resp_buf[512];
static int pio_resp_count;
static int pio_resp_idx;

/* Count of pre-DMA pio_sm_put writes to skip (bit count words, not gSPI data) */
static int pio_pre_dma_skip = 0;

/* Number of remaining commands that use SWAP32 encoding (first 2 at boot) */
static int pio_init_swap_remaining = 0;

/* Whether the current command uses SWAP32 encoding */
static int pio_cmd_is_swap = 0;

/* Reverse bytes within each 16-bit halfword (ARM REV16 / SWAP32) */
static inline uint32_t cyw43_rev16(uint32_t x) {
    return ((x & 0xFF00FF00u) >> 8) | ((x & 0x00FF00FFu) << 8);
}

/* Reverse all 4 bytes of a 32-bit word */
static inline uint32_t cyw43_bswap32(uint32_t x) {
    return ((x >> 24) & 0xFF) | ((x >> 8) & 0xFF00) |
           ((x << 8) & 0xFF0000) | ((x << 24) & 0xFF000000);
}

/* Decode a TXF word to the original make_cmd() value */
static inline uint32_t cyw43_decode_txf(uint32_t val, int is_swap) {
    /* Regular: TXF = bswap32(cmd)  → cmd = bswap32(TXF)
     * Swap:    TXF = bswap32(rev16(cmd)) → cmd = rev16(bswap32(TXF)) */
    uint32_t b = cyw43_bswap32(val);
    return is_swap ? cyw43_rev16(b) : b;
}

/* Encode a response value for pio_resp_buf so firmware sees 'expected' after DMA bswap */
static inline uint32_t cyw43_encode_resp(uint32_t expected, int is_swap) {
    /* Regular: firmware reads bswap32(X) as uint32_t → X = bswap32(expected)
     * Swap:    firmware reads SWAP32(bswap32(X))    → X = bswap32(rev16(expected)) */
    return is_swap ? cyw43_bswap32(cyw43_rev16(expected)) : cyw43_bswap32(expected);
}

/* Called when CYW43 PIO SM is restarted (before each transfer setup).
 * The restart strobe announces a FRESH command stream: drop any partial
 * command/data the previous transfer left behind (e.g. a guest that
 * only wrote skip words then restarted would otherwise glue them onto
 * the next command and decode addr=0 size=0 garbage). The 2-word X/Y
 * skip is per-TRANSFER setup (SDK: restart + 2x pio_sm_put + DMA), NOT
 * per-boot: re-arm it on every restart, not just the first two. */
void cyw43_pio_sm_restart(void) {
    pio_pre_dma_skip = 2;
    pio_cyw43_phase = PIO_CYW43_IDLE;
    pio_words_remaining = 0;
    pio_resp_count = 0;
    pio_resp_idx = 0;
}

void cyw43_pio_tx_write(uint32_t val) {
    if (!cyw43.enabled) return;

    /* Skip the pre-DMA bit-count words (from pio_sm_put for X/Y registers) */
    if (pio_pre_dma_skip > 0) {
        pio_pre_dma_skip--;
        return;
    }

    switch (pio_cyw43_phase) {
    case PIO_CYW43_IDLE: {
        /* Determine encoding: first 2 commands at boot use SWAP32 (rev16+bswap),
         * all subsequent commands use plain bswap32. */
        pio_cmd_is_swap = (pio_init_swap_remaining > 0);
        if (pio_cmd_is_swap)
            pio_init_swap_remaining--;

        uint32_t cmd = cyw43_decode_txf(val, pio_cmd_is_swap);

        int is_write     = (cmd >> 31) & 1;
        pio_cmd_function = (cmd >> 28) & 0x3;   /* 2-bit function field */
        pio_cmd_address  = (cmd >> 11) & 0x1FFFF;
        pio_cmd_size     = cmd & 0x7FF;          /* 11-bit size field */

        if (CYW43_DBG)
            fprintf(stderr, "[CYW43] PIO gSPI: %s func=%d addr=0x%05X size=%d%s (raw=0x%08X)\n",
                    is_write ? "WR" : "RD", pio_cmd_function,
                    pio_cmd_address, pio_cmd_size,
                    pio_cmd_is_swap ? " (swap)" : "", val);

        if (is_write) {
            pio_cyw43_phase = PIO_CYW43_WRITE;
            pio_words_remaining = (pio_cmd_size + 3) / 4;
            if (pio_words_remaining == 0) pio_words_remaining = 1;

            /* Reset WLAN TX buffer for accumulation */
            if (pio_cmd_function == CYW43_FUNC_WLAN)
                cyw43.wlan_tx_offset = 0;
        } else {
            /* Prepare read response */
            pio_resp_count = 0;
            pio_resp_idx = 0;

            int total_words = (pio_cmd_size + 3) / 4;
            if (total_words <= 0) total_words = 1;
            if (total_words > 512) total_words = 512;

            memset(pio_resp_buf, 0, total_words * 4);

            switch (pio_cmd_function) {
            case CYW43_FUNC_BUS: {
                uint32_t resp = cyw43_bus_read(pio_cmd_address);
                pio_resp_buf[0] = cyw43_encode_resp(resp, pio_cmd_is_swap);
                pio_resp_count = total_words;
                break;
            }
            case CYW43_FUNC_BACKPLANE: {
                /* Backplane reads have CYW43_BACKPLANE_READ_PAD_LEN_BYTES=16 of padding
                 * (for CYW43_USE_SPI). The firmware DMA reads (4 + pad + data) bytes,
                 * returning (rx_length/4 - tx_length/4) = (24/4 - 1) = 5 words from RXF.
                 * The actual response goes at index pad_words = 4. */
                int pad_words = 4; /* CYW43_BACKPLANE_READ_PAD_LEN_BYTES / 4 = 16/4 = 4 */
                int total_words_bp = total_words + pad_words;
                if (total_words_bp > 512) total_words_bp = 512;
                memset(pio_resp_buf, 0, total_words_bp * 4);
                /* Serve consecutive words for bulk reads (BT HCI buffers,
                 * mem_read padding); single-word reads behave as before. */
                for (int j = 0; j < total_words && pad_words + j < 512; j++) {
                    uint32_t resp = cyw43_backplane_read(pio_cmd_address + (uint32_t)(j * 4));
                    pio_resp_buf[pad_words + j] = cyw43_encode_resp(resp, pio_cmd_is_swap);
                }
                pio_resp_count = total_words_bp;
                break;
            }
            case CYW43_FUNC_WLAN: {
                /* Return queued RX frame.
                 * Each word in pio_resp_buf must be bswap32 of the LE frame word,
                 * because DMA bswap will reverse it back for the firmware. */
                cyw43_rx_frame_t *f = rx_queue_peek();
                if (f && f->len > 0) {
                    int copy_len = f->len;
                    if (copy_len > (int)pio_cmd_size) copy_len = (int)pio_cmd_size;
                    if (copy_len > (int)sizeof(pio_resp_buf)) copy_len = (int)sizeof(pio_resp_buf);
                    int words = (copy_len + 3) / 4;
                    memset(pio_resp_buf, 0, words * 4);
                    /* Copy bytes then bswap32 each word so firmware gets correct byte order */
                    memcpy(pio_resp_buf, f->data, copy_len);
                    for (int j = 0; j < words; j++)
                        pio_resp_buf[j] = cyw43_bswap32(pio_resp_buf[j]);
                    pio_resp_count = total_words;
                    /* Popping the SET_SSID response: ll_wifi_join assigns
                     * ACTIVE right after this, so queue join events now —
                     * any later poll consumes them strictly after ACTIVE
                     * (see connect_pending_id). */
                    if (cyw43.connect_pending_id >= 0 &&
                        (f->data[5] & 0x0F) == SDPCM_CONTROL_CHANNEL &&
                        f->len >= 24 &&
                        (int)(f->data[22] | ((uint16_t)f->data[23] << 8)) ==
                            cyw43.connect_pending_id) {
                        cyw43.connect_pending_id = -1;
                        if (cyw43.connect_pending_fail) {
                            cyw43.connect_pending_fail = 0;
                            cyw43_queue_connect_fail_events();
                        } else {
                            cyw43_queue_connect_events();
                        }
                    }
                    rx_queue_pop();

                    if (CYW43_DBG)
                        fprintf(stderr, "[CYW43] WLAN RX: delivering %d byte frame (ch=%d seq=%d)\n",
                                copy_len, f->data[4] & 0x0F, f->data[3]);
                } else {
                    /* No data - return empty SDPCM (size=0) */
                    pio_resp_count = total_words;
                }
                break;
            }
            }

            pio_cyw43_phase = PIO_CYW43_READ;
        }
        break;
    }

    case PIO_CYW43_WRITE: {
        /* Decode data word: same transform as the command word */
        uint32_t decoded = cyw43_decode_txf(val, pio_cmd_is_swap);
        switch (pio_cmd_function) {
        case CYW43_FUNC_BUS:
            cyw43_bus_write(pio_cmd_address, decoded);
            break;
        case CYW43_FUNC_BACKPLANE:
            cyw43_backplane_write(pio_cmd_address, decoded);
            break;
        case CYW43_FUNC_WLAN:
            /* decoded = bswap32(TXF) = LE word with correct frame bytes */
            cyw43_wlan_tx_word(decoded);
            break;
        }
        pio_cmd_address += 4;

        if (--pio_words_remaining <= 0) {
            if (pio_cmd_function == CYW43_FUNC_WLAN)
                cyw43_wlan_tx_complete();
            pio_cyw43_phase = PIO_CYW43_IDLE;
        }
        break;
    }

    case PIO_CYW43_READ:
        pio_cyw43_phase = PIO_CYW43_IDLE;
        cyw43_pio_tx_write(val);
        break;
    }
}

uint32_t cyw43_pio_rx_read(void) {
    if (!cyw43.enabled) return 0;

    if (pio_cyw43_phase == PIO_CYW43_READ && pio_resp_idx < pio_resp_count) {
        uint32_t val = pio_resp_buf[pio_resp_idx++];
        if (pio_resp_idx >= pio_resp_count) {
            pio_cyw43_phase = PIO_CYW43_IDLE;
        }
        return val;
    }

    return 0;
}

int cyw43_pio_rx_ready(void) {
    return (pio_cyw43_phase == PIO_CYW43_READ && pio_resp_idx < pio_resp_count);
}

int cyw43_pio_phase_is_idle(void) {
    return (pio_cyw43_phase == PIO_CYW43_IDLE);
}
