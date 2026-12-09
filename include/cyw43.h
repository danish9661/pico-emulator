/*
 * CYW43439 WiFi/BT Chip Emulation for Pico W
 *
 * The Pico W communicates with the CYW43439 via GPIO bit-banged SPI:
 *   GPIO 23 = WL_CS (chip select, directly driven)
 *   GPIO 24 = WL_CLK (clock, directly driven)
 *   GPIO 25 = WL_DIO (bidirectional data)
 *   GPIO 24 = WL_IRQ (active-low interrupt to RP2040, active via PIO)
 *
 * The Pico SDK cyw43_driver uses PIO for SPI bit-bang. We intercept
 * at the gSPI protocol level, decoding 32-bit command words.
 *
 * gSPI Protocol:
 *   Command word: [31]=write, [30:28]=function, [27:17]=address, [16:0]=size
 *   Functions: 0=bus, 1=backplane, 2=wlan
 *
 * TAP Bridge (optional):
 *   -tap <ifname> bridges CYW43 WLAN data frames to a Linux TAP interface,
 *   enabling real internet access for emulated Pico W firmware.
 *
 * Usage:
 *   ./picoemu firmware.uf2 -wifi              # Stub mode (no networking)
 *   ./picoemu firmware.uf2 -wifi -tap tap0    # TAP bridge mode
 */

#ifndef CYW43_H
#define CYW43_H

#include <stdint.h>

/* ======================================================================== */
/* gSPI Functions                                                            */
/* ======================================================================== */

#define CYW43_FUNC_BUS       0   /* Bus/SPI control */
#define CYW43_FUNC_BACKPLANE  1   /* Chip backplane (registers, memory) */
#define CYW43_FUNC_WLAN       2   /* WLAN (802.11 frames) */

/* ======================================================================== */
/* Bus Registers (Function 0)                                                */
/* ======================================================================== */

#define CYW43_REG_BUS_CTRL        0x00
#define CYW43_REG_BUS_INTERRUPT   0x04
#define CYW43_REG_BUS_INTMASK     0x08
#define CYW43_REG_BUS_STATUS      0x0C
#define CYW43_REG_BUS_FEEDBEAD    0x14
#define CYW43_REG_BUS_TEST        0x18

/* Bus interrupt bits */
#define CYW43_BUS_INT_F2_PKT_AVAIL  0x20  /* Bit 5: F2 packet available */

/* ======================================================================== */
/* Backplane Registers (Function 1)                                          */
/* ======================================================================== */

#define CYW43_REG_BP_CHIPID       0x00
#define CYW43_REG_BP_WIN_ADDR     0x1000A
#define CYW43_BP_CHIPCLKCSR       0x1000E  /* Chip clock CSR */
#define CYW43_BP_F2_WATERMARK     0x10008  /* Func1 F2 watermark scratch (BT builds check readback) */

/* CHIPCLKCSR bits */
#define CYW43_HT_AVAIL            0x80
#define CYW43_ALP_AVAIL           0x40

/* BT core (shared-bus) registers: the BT firmware-download handshake
 * polls FW_RDY/AWAKE, then uses HOST_CTRL RMW + buffer indices. */
#define CYW43_BT_CTRL_REG         0x18000c7c
#define CYW43_BT_HOST_CTRL_REG    0x18000d6c
#define CYW43_BT_RAM_BASE_REG     0x18000d68
#define CYW43_BT_INT_STATUS_REG   0x18002020
#define CYW43_BT_FW_RDY           (1u << 24)
#define CYW43_BT_AWAKE            (1u << 8)
#define CYW43_BT_FC_CHANGE        (1u << 5)
/* Emulated BT RAM window (HCI buffers + indices); base reported via
 * WLAN_RAM_BASE_REG so the driver discovers it dynamically. */
#define CYW43_BT_RAM_BASE         0x001C0000u
#define CYW43_BT_RAM_SIZE         0x4000u

/* ======================================================================== */
/* SDPCM Protocol (Host <-> CYW43 WLAN data framing)                        */
/* ======================================================================== */

/* SDPCM channel types */
#define SDPCM_CONTROL_CHANNEL    0
#define SDPCM_EVENT_CHANNEL      1
#define SDPCM_DATA_CHANNEL       2

/* SDPCM header (12 bytes, little-endian) */
typedef struct __attribute__((packed)) {
    uint16_t size;              /* Total frame size */
    uint16_t size_com;          /* ~size & 0xFFFF (complement) */
    uint8_t  sequence;          /* Sequence number */
    uint8_t  channel_and_flags; /* Channel type (lower 4 bits) */
    uint8_t  next_length;       /* 0 */
    uint8_t  header_length;     /* 12 for control, 14 for data (with pad) */
    uint8_t  wireless_flow_ctrl;
    uint8_t  bus_data_credit;   /* TX credit for host */
    uint8_t  reserved[2];
} sdpcm_header_t;

/* BDC header (4 bytes, after SDPCM + optional 2-byte pad) */
typedef struct __attribute__((packed)) {
    uint8_t  flags;       /* 0x20 (BDC v2) */
    uint8_t  priority;    /* 0 */
    uint8_t  flags2;      /* Interface number (0=STA) */
    uint8_t  data_offset; /* Extra offset in 4-byte units */
} bdc_header_t;

/* CDC/IOCTL header (16 bytes, after SDPCM on control channel) */
typedef struct __attribute__((packed)) {
    uint32_t cmd;     /* WLC_* command number */
    uint32_t len;     /* Output length (lower 16) / input length (upper 16) */
    uint32_t flags;   /* (ioctl_id << 16) | kind | (iface << 12) */
    uint32_t status;  /* 0 for request, result code for response */
} cdc_header_t;

/* CDC flags */
#define CDC_GET      0x00
#define CDC_SET      0x02
#define CDC_REPLY    0x01
#define CDC_ID_SHIFT 16
#define CDC_IF_SHIFT 12

/* ======================================================================== */
/* WLC IOCTL Commands                                                        */
/* ======================================================================== */

#define WLC_UP              2
#define WLC_DOWN            3
#define WLC_SET_INFRA       20
#define WLC_SET_AUTH        22
#define WLC_GET_BSSID       23
#define WLC_GET_SSID        25
#define WLC_SET_SSID        26
#define WLC_SET_CHANNEL     30
#define WLC_DISASSOC        52
#define WLC_SET_PASSIVE_SCAN 49
#define WLC_SET_PM          86
#define WLC_SET_GMODE       110
#define WLC_SET_WSEC        134
#define WLC_SET_BAND        142
#define WLC_SET_WPA_AUTH    165
#define WLC_GET_VAR         262
#define WLC_SET_VAR         263
#define WLC_SET_WSEC_PMK    268

/* ======================================================================== */
/* Async Event Types (big-endian in wire format)                             */
/* ======================================================================== */

#define CYW43_EV_SET_SSID       0
#define CYW43_EV_AUTH            3
#define CYW43_EV_DEAUTH         5
#define CYW43_EV_DISASSOC        12
#define CYW43_EV_LINK            16
#define CYW43_EV_PSK_SUP         46
#define CYW43_EV_ESCAN_RESULT    69
#define CYW43_STATUS_PARTIAL     8

/* Event status codes */
#define CYW43_STATUS_SUCCESS     0
#define CYW43_SUP_KEYED          6

/* Broadcom event ethertype */
#define BCMILCP_ETHER_TYPE       0x886C
#define BCMILCP_BCM_SUBTYPE_EVENT 0x8002

/* ======================================================================== */
/* WiFi Connection States                                                    */
/* ======================================================================== */

#define CYW43_WIFI_OFF        0
#define CYW43_WIFI_SCANNING   1
#define CYW43_WIFI_CONNECTING 2
#define CYW43_WIFI_CONNECTED  3

/* ======================================================================== */
/* Limits                                                                    */
/* ======================================================================== */

#define CYW43_MAX_SCAN_RESULTS  8
#define CYW43_MAX_SSID_LEN     32
#define CYW43_MAC_LEN           6
#define CYW43_MAX_FRAME_SIZE   2048
#define CYW43_RX_QUEUE_SIZE    32
#define CYW43_WLAN_TX_BUF_SIZE 2048

/* ======================================================================== */
/* Scan Result                                                               */
/* ======================================================================== */

typedef struct {
    char ssid[CYW43_MAX_SSID_LEN + 1];
    uint8_t bssid[CYW43_MAC_LEN];
    int16_t rssi;
    uint8_t channel;
    uint8_t auth_mode;    /* 0=open, 1=WEP, 2=WPA, 3=WPA2 */
    char password[33];    /* expected passphrase for secured APs ("" = any) */
} cyw43_scan_result_t;

/* ======================================================================== */
/* gSPI Transaction State                                                    */
/* ======================================================================== */

typedef struct {
    int cs_active;
    uint32_t cmd_word;
    int cmd_bits;
    int in_data_phase;
    int is_write;
    int function;
    uint32_t address;
    uint32_t size;
    uint32_t data_offset;

    uint8_t resp_buf[2048];
    uint32_t resp_len;
    uint32_t resp_offset;
} cyw43_spi_state_t;

/* ======================================================================== */
/* RX Frame Queue (device -> host)                                           */
/* ======================================================================== */

typedef struct {
    uint8_t data[CYW43_MAX_FRAME_SIZE];
    int len;
} cyw43_rx_frame_t;

/* ======================================================================== */
/* CYW43 Emulator State                                                      */
/* ======================================================================== */

typedef struct {
    int enabled;
    int initialized;

    /* gSPI state */
    cyw43_spi_state_t spi;

    /* Bus registers (function 0) */
    uint32_t bus_test_reg;
    uint32_t bus_ctrl;
    uint32_t bus_int;
    uint32_t bus_intmask;
    uint32_t bus_status;

    /* Backplane (function 1) */
    uint32_t bp_window;
    uint32_t chipclkcsr;
    uint8_t sleepcsr;   /* SDIO_SLEEP_CSR: KSO bit is guest-writable */
    uint8_t f2_watermark; /* SDIO_FUNCTION2_WATERMARK: guest-writable scratch */
    uint32_t bt_host_ctrl; /* BT HOST_CTRL: stored RMW (driver caches reads) */
    uint8_t bt_ram[CYW43_BT_RAM_SIZE]; /* emulated BT core RAM window */
    uint32_t bt_int_status; /* sticky SDIO INT_STATUS bits (BT FC_CHANGE) */
    uint32_t bt_h2b_out; /* host->BT consumed position (mod 0x1000) */
    uint32_t bt_b2h_in;  /* BT->host produce position (mod 0x1000) */
    /* BT HOST_WAKE edge latch: set when a B2H packet is queued, cleared
     * when the guest acks the BT interrupt (reads INT_STATUS with
     * FC_CHANGE, or writes FC_CHANGE to clear). Real CYW43 deasserts the
     * wake line on INT ack — it does NOT hold it level-high while B2H
     * bytes sit unconsumed. Holding it level-high wedges the guest in
     * an IRQ/PendSV ping-pong that starves its own scheduler task, so
     * the queued HCI event is never consumed (Reset CC in=12 out=0
     * forever, 0x1001+ never issued). WLAN frames keep level semantics
     * (rx_queue level) — only the BT share of the line is edge. */
    int bt_wake_pending;
    /* BLE GAP state (bare-metal + room): advertising flag + payload,
     * scanner flag. Peers exchange ADV over vnet ethertype 0x88B5. */
    int bt_adv_enabled;
    int bt_scan_enabled;
    uint8_t bt_adv_data[31];
    int bt_adv_data_len;
    uint8_t bt_scan_rsp_data[31];
    int bt_scan_rsp_len;
    uint8_t bt_rand_addr[6];
    int bt_rand_addr_set;
    /* Local BT identity (BD_ADDR): what we report for Read_BD_ADDR and
     * stamp on ADV frames. Tracks mac_addr at reset, then follows the
     * guest's FC01 Set_BD_ADDR (MP chipset init sets mac+1). The guest's
     * local_bd_addr syncs from our Read_BD_ADDR reply, so the ADV MAC
     * and the btstack address always agree. */
    uint8_t bt_local_addr[6];
    /* Extended advertising set 0 (0x2036/37/39): sid/params/data/enable. */
    int bt_ext_adv_sid;
    uint8_t bt_ext_adv_data[251];
    int bt_ext_adv_len;
    int bt_ext_adv_enabled;
    int bt_ext_scan_enabled;   /* guest asked for extended scan reports */
    /* Data-length / PHY request cache (0x2022/0x2023/0x2032/0x2030). */
    uint16_t bt_max_tx_octets;
    uint16_t bt_max_tx_time;
    uint8_t bt_tx_phy;
    uint8_t bt_rx_phy;
    /* SMP legacy pairing: 1 while a PIN-code flow is in progress. */
    int bt_smp_pairing;

    /* WiFi state */
    int wifi_state;
    int connect_pending_id;
    /* WLC_SET_SSID ioctl id whose response-pop queues join events (-1).
     * The guest assigns wifi_join_state=ACTIVE right after ll_wifi_join
     * consumes that response, so events queued at pop time can only be
     * polled after ACTIVE (guest polls are strictly ordered). Queuing
     * them synchronously in the SET_SSID handler instead lets an early
     * poll consume them first, and the ACTIVE assignment then wipes the
     * AUTH/LINK/KEYED bits, wedging the join at status 1. */
    char connected_ssid[CYW43_MAX_SSID_LEN + 1];
    uint8_t mac_addr[CYW43_MAC_LEN];
    uint32_t ip_addr;

    /* Soft-AP state (hostap): set via bsscfg:ssid + bss up */
    int ap_up;
    char ap_ssid[CYW43_MAX_SSID_LEN + 1];
    int ap_channel;

    /* Last WLC_SET_WPA_AUTH value (0 = open): gates PSK_SUP on join */
    uint32_t last_wpa_auth;
    /* Passphrase from WLC_SET_WSEC_PMK: a wrong one fails the join like
     * real hardware (AUTH/DEAUTH_IND/SET_SSID failure events). */
    uint8_t join_key[64];
    int join_key_len;
    int join_key_set;
    /* 1 = the pending SET_SSID response-pop must queue FAILURE events. */
    int connect_pending_fail;
    /* Scan results */
    cyw43_scan_result_t scan_results[CYW43_MAX_SCAN_RESULTS];
    int scan_count;

    /* Country code */
    char country[4];

    /* TAP bridge */
    int tap_fd;
    char tap_name[32];

    /* vnet uplink (native gateway path): port index, -1 = detached */
    int vnet_port;

    /* WLAN TX accumulation buffer */
    uint8_t wlan_tx_buf[CYW43_WLAN_TX_BUF_SIZE];
    int wlan_tx_offset;

    /* RX frame queue (IOCTL responses, events, data from TAP) */
    cyw43_rx_frame_t rx_queue[CYW43_RX_QUEUE_SIZE];
    int rx_head;
    int rx_tail;

    /* SDPCM sequencing */
    uint8_t tx_seq;          /* Our TX sequence (for responses/events) */
    uint8_t last_fw_seq;     /* Last sequence received from firmware */
    uint16_t ioctl_id_next;  /* Next IOCTL ID for matching */

    /* Auto-detected PIO/SM for gSPI (set when sideset pin == WL_CLK) */
    int pio_num;             /* -1 = not detected yet */
    int pio_sm;
} cyw43_state_t;

extern cyw43_state_t cyw43;

/* Fake offline DNS: build an A/AAAA reply for a DNS query Ethernet frame.
 * Returns the reply frame length, or 0 when the frame is not a query we
 * serve. Pure (no state) so tests can drive it directly. */
int cyw43_build_dns_reply(const uint8_t *eth, int eth_len,
                         uint8_t *out, int out_max);

/* Initialize CYW43 emulation */
void cyw43_init(void);

/* Reset CYW43 to power-on defaults */
void cyw43_reset(void);

/* GPIO intercept */
int cyw43_gpio_intercept(uint32_t gpio, uint32_t value);
uint32_t cyw43_gpio_read_dio(void);
int cyw43_is_wifi_gpio(uint32_t gpio);

/* Add a fake AP to scan results */
void cyw43_add_scan_result(const char *ssid, int rssi, int channel, int auth);
/* Same, with the passphrase a join must present (NULL/"" = accept any). */
void cyw43_add_scan_result_ex(const char *ssid, int rssi, int channel,
                             int auth, const char *password);
/* Can a join to ssid with this key succeed? Open/unknown APs: yes.
 * Secured known AP: the key must match its configured passphrase. */
int cyw43_join_auth_check(const char *ssid, const uint8_t *key, int key_len);
/* Pure iovar payload parsers (BSSID join, SAE password, escan filter). */
int cyw43_parse_join_payload(const uint8_t *v, int vlen,
                             char *ssid_out, int ssid_max,
                             uint8_t bssid_out[6], int *channel_out);
int cyw43_parse_sae_payload(const uint8_t *v, int vlen,
                            uint8_t *key_out, int key_max);
int cyw43_parse_scan_filter(const uint8_t *v, int vlen,
                            char *ssid_out, int ssid_max,
                            uint8_t *channels, int ch_max, int *nch_out);

/* GATT guest-DB bridge, 128-bit UUID variant (zeros = 16-bit row). */
int bt_gatt_register_attr128(uint16_t handle, const uint8_t uuid128[16],
                             uint8_t props, const uint8_t *val, int vlen);

/* PIO-level intercept */
void cyw43_pio_tx_write(uint32_t val);
uint32_t cyw43_pio_rx_read(void);
int cyw43_pio_rx_ready(void);
void cyw43_pio_sm_restart(void);
int cyw43_pio_phase_is_idle(void);

/* TAP bridge */
int cyw43_tap_open(const char *name);

/* vnet uplink (native gateway path; -nodhcp disables the fake DHCP
 * server so DHCP/DNS flow through vnet to the real gateway) */
extern int cyw43_no_fake_dhcp;
void cyw43_vnet_attach(void);
void cyw43_set_mac(const uint8_t mac[6]);
void cyw43_tap_close(void);void cyw43_tap_poll(void);
/* BLE ADV beacon pump (call from the periodic host polls). */
void cyw43_bt_beacon_poll(void);
/* Periodic unsolicited RA pump (same call sites; fake-net SLAAC). */
void cyw43_ndp_ra_poll(void);
/* HCI forwarding to a host controller over a unix socket (H4 frames).
 * -bt-hci <sock>: picoemu listens, bridge connects. Empty = internal
 * responder (default). */
void cyw43_bt_hci_attach(const char *path);
void cyw43_bt_hci_bridge_poll(void);
/* Host->BT ring pump. Called on H2B_IN write; ALSO called from the WFE
 * fast-forward path (ff_host_poll) because the guest's BT bring-up spins
 * in delay loops whose timer IRQs we never model. */
void cyw43_bt_hci_poll(void);
/* Internal GATT responder (in-emulator ATT DB + loopback LE-U link).
 * bt_gatt_notify queues one Handle-Value Notification (indicate=0) or
 * Indication (indicate=1) for value handle h; drained as HCI ACL by the
 * next cyw43_bt_hci_poll(). Returns 1 if queued, 0 if dropped (no link,
 * CCCD not armed, indication outstanding, or slot busy). */
int bt_gatt_notify(uint16_t h, const uint8_t *v, int vn, int indicate);
/* Guest-DB bridge: register one guest-defined GATT attribute. Guest rows
 * are preserved by the static-DB reset on LE connect. */
int bt_gatt_register_attr(uint16_t handle, uint16_t uuid, uint8_t props,
                          const uint8_t *val, int vlen);
/* GATT link lifecycle (also raised from the vnet 0x88B6 room path). */
void bt_gatt_link_up(const uint8_t *peer);
void bt_gatt_link_up_ex(const uint8_t *peer, int peer_addr_type,
                        int peer_addr_type_set);
void bt_gatt_link_down(void);
int bt_gatt_link_is_up(void);
/* Test hook (unit tests only): write the scratch CCCD directly. */
int bt_gatt_test_cccd_write(uint16_t v);
int bt_gatt_test_cccd_write_on(int li, uint16_t v);
int bt_gatt_notify_on(int li, uint16_t h, const uint8_t *v, int vn, int indicate);
int bt_gatt_test_link_handle(int li);
void bt_gatt_test_set_mtu(int li, uint16_t mtu);
int bt_gatt_test_get_mtu(int li);
int bt_gatt_test_att(const uint8_t *pdu, int len);
/* SMP pairing (unit tests): fixed passcode, bond/LTK probes, raw
 * CID-6 dispatch, and the initiator entry point. */
void bt_smp_test_set_local_passcode(uint32_t passcode);
int bt_smp_test_is_bonded(int li);
int bt_smp_test_get_ltk(int li, uint8_t out[16]);
int bt_smp_test_stage(int li);
int bt_smp_test_dispatch(int li, const uint8_t *pdu, int len);
int bt_smp_test_start_pairing(int li);
void bt_smp_test_set_sc_requested(int li, int on);
int bt_smp_test_get_nc_value(int li, uint32_t *out);
int bt_smp_test_is_sc(int li);
void bt_smp_test_set_passcode_link(int li, uint32_t passcode);
void bt_bond_set_file(const char *path);
void bt_smp_test_set_oob_random(int li, const uint8_t random16[16]);
void bt_smp_test_set_peer_oob_random(int li, const uint8_t random16[16]);
void bt_smp_test_set_peer_oob_confirm(int li, const uint8_t confirm16[16]);
void bt_smp_test_set_oob_tk(int li, const uint8_t tk16[16]);
int bt_smp_test_is_oob(int li);
void bt_smp_test_set_bond_file(const char *path);
void bt_smp_test_clear_bonds(void);
int bt_smp_test_load_bonds(void);
void bt_smp_test_clear_passcode_link(int li);
void bt_smp_test_set_smp_addrs(int li, const uint8_t ia[6], int iat,
                               const uint8_t ra[6], int rat);
int bt_smp_test_bond_count(void);
int bt_smp_test_has_bond(const uint8_t addr[6], int addr_type);
void bt_smp_test_forget_bond(const uint8_t addr[6], int addr_type);
void bt_smp_test_set_peer_addr_type(int li, int peer_addr_type);
void bt_smp_test_set_local_random_addr(const uint8_t addr[6]);
/* HCI init-path probes (unit tests): feed one H2B command PDU through the
 * internal responder, then pop one B2H event payload. Returns lengths. */
int bt_gatt_test_hci_cmd(const uint8_t *pdu, int len);
int bt_gatt_test_b2h_pop(uint8_t *out, int maxlen);
/* BT identity probe: current BD_ADDR reported by Read_BD_ADDR / ADV. */
void bt_gatt_test_local_addr(uint8_t out[6]);
/* Debug dump (unit-test probe). */
void bt_gatt_debug_dump(void);
/* CCCD probe (unit-test only). */
int bt_gatt_cccd_probe(uint16_t h, int ind);
/* Browser/WASM uplink (no sockets): enable JS H4 ring, drain outbound,
 * inject inbound. Raw H4 ([type]+payload), 1088B max. */
void cyw43_bt_hci_js_enable(int on);
int cyw43_bt_hci_js_pop(uint8_t *out, int maxlen);
void cyw43_bt_hci_js_push(const uint8_t *h4, int h4len);

#endif /* CYW43_H */
