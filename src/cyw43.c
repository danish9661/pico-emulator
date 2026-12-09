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
    cyw43_queue_rx_vnet(frame, len);
}

/* Attach CYW43 to the vnet bus (native gateway path). Idempotent. */
void cyw43_vnet_attach(void) {
    if (cyw43.vnet_port >= 0) return;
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

static void cyw43_bt_hci_cmd(const uint8_t *p, uint32_t len) {
    if (len < 3) return;
    uint16_t op = (uint16_t)p[0] | ((uint16_t)p[1] << 8);
    if (CYW43_DBG)
        fprintf(stderr, "[CYW43] BT HCI cmd %04x len %u\n", op,
                (unsigned)(len - 3));
    switch (op) {
    case 0x0C03: /* Reset */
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
                    * Report 0x60 = LE-only controller (no BR/EDR + LE),
                    * matching our legacy-only LE responder. */
        const uint8_t v[8] = {0x00, 0x00, 0x00, 0x00, 0x60, 0x00, 0x00, 0x00};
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
    case 0x0C57: /* Pin_Code_Request_Negative_Reply */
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
        /* Broadcom vendor + anything else: ack with status 0 so init
         * proceeds; the opcode is logged for follow-up work. */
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
        if (pktlen > avail || pktlen > 264) break;
        uint8_t payload[264];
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
