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

    /* Chip-side GPIOs (CYW43 WL_GPIO0-2): driven via the "gpioout"
     * iovar (mask/value); GPIO0 is the Pico W onboard LED. */
    uint32_t chip_gpio_out;    /* current output levels */
    uint32_t chip_gpio_mask;   /* last mask written */
    uint32_t chip_gpio_in;     /* externally driven inputs (FE injection) */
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
/* Chip-GPIO ("gpioout" iovar: {u32le mask, u32le value}). */
int cyw43_parse_gpioout_payload(const uint8_t *v, int vlen,
                                uint32_t *mask_out, uint32_t *value_out);
void cyw43_chip_gpio_apply(uint32_t mask, uint32_t value);
uint32_t cyw43_chip_gpio_out_state(void);
/* Inject externally-driven chip-GPIO inputs (e.g. WL_GPIO1 = VBUS). */
void cyw43_chip_gpio_set_input(uint32_t mask, uint32_t value);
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
/* Classic Bluetooth (BR/EDR) internal responder + test hooks: fake-peer
 * registry (inquiry/name answers), link/auth state probes, raw HCI-ACL
 * injection through the H2B ring, RFCOMM/A2DP/HID payload rings. Same
 * calling convention as the bt_smp_test_* / bt_gatt_test_* hooks. */
void bt_classic_test_reset(void);
int bt_classic_test_add_peer(const uint8_t addr[6], uint32_t cod,
                             const char *name);
int bt_classic_test_peer_count(void);
void bt_classic_test_set_pin(const uint8_t addr[6], const uint8_t *pin,
                             int len);
void bt_classic_test_set_link_key(const uint8_t addr[6],
                                  const uint8_t key[16]);
void bt_classic_test_set_ssp(const uint8_t addr[6], int on);
/* Secure Connections (Vol 2 Part H 7.5/7.7.6-8, 9): peer registry flag for
 * SC Controller+Host support (LMP feature bits). A link uses AES-CCM only
 * when the guest enabled SC host support (HCI_Write_Secure_Connections_
 * Host_Support 0x0C7A) AND this flag is on; otherwise E0 (spec downgrade). */
void bt_classic_test_set_peer_sc(const uint8_t addr[6], int on);
/* Peer registry Clock_Offset (HCI Inquiry_Result/Extended_Inquiry
 * field, Vol 4 Part E 7.7.2/7.7.38: bits 14:0 = CLK[16:2] of the
 * clock difference, bit 15 reserved). Snapshotted at link allocation
 * for incoming (Peripheral-role) links as the master-CLK offset; see
 * the CLK model in cyw43.c. */
void bt_classic_test_set_peer_clock_offset(const uint8_t addr[6],
                                           uint16_t clock_offset);
/* Per-peer master-clock drift (ppm vs the virtual slot clock),
 * test hook only — this packet model has no clock-manipulation wire
 * source. Snapshotted at Peripheral-role link allocation and
 * applied live to existing Peripheral-role links (folding the old
 * residue into the base offset first); sniff anchors of a drifted
 * link land on the drifted CLK schedule. Clamped to (-1e6, 1e6]. */
void bt_classic_test_set_peer_clock_drift_ppm(const uint8_t addr[6],
                                              int32_t ppm);
/* Scripted FHS packet reception at the current virtual slot
 * (Vol 2 Part B 6.5.1.4/2.2.4): fhs_clk27_2 is the sender's native
 * CLK[27:2] field from the FHS payload. Derives the Peripheral
 * link's master-clock offset from the reception slot — Central
 * CLK27-1 at reception = (fhs_clk27_2 << 1) (CLK1=0, even Central
 * slots) minus our native CLK27-1 at the reception slot — and
 * creates/updates the Peripheral-role link to addr. Returns its
 * handle, or -1. Links created without an FHS reception keep the
 * registry clock_offset snapshot as fallback. */
int bt_classic_test_fhs_reception(const uint8_t addr[6],
                                  uint32_t fhs_clk27_2);
void bt_classic_test_set_peer_io_cap(const uint8_t addr[6], uint8_t io_cap);
int bt_classic_test_handle_for_peer(const uint8_t addr[6]);
int bt_classic_test_is_authenticated(int handle);
int bt_classic_test_is_encrypted(int handle);
int bt_classic_test_channel_open(int handle, uint16_t psm);
int bt_classic_test_remote_connect(const uint8_t addr[6]);
int bt_classic_test_peer_connect_l2cap(int handle, uint16_t psm);
int bt_classic_test_hci_acl(const uint8_t *acl, int len);
int bt_classic_test_peer_rfcomm(int handle, uint8_t dlci,
                                const uint8_t *data, int len);
int bt_classic_test_rfcomm_pop(uint8_t *out, int maxlen);
int bt_classic_test_rfcomm_pop_dlci(void);
void bt_classic_test_set_loopback(int on);
int bt_classic_test_a2dp_media_pop(uint8_t *out, int maxlen);
int bt_classic_test_a2dp_media_count(void);
int bt_classic_test_peer_media(int handle, const uint8_t *sbc, int len);
/* Decoded SBC PCM (interleaved s16) ring + decoder counters.  Pop
 * returns up to max_samples samples; channels/sample_rate describe
 * the last decoded frame (0 when none decoded yet). */
typedef struct {
    uint32_t decoded_frames;   /* frames decoded to PCM */
    uint32_t bad_crc;          /* CRC-8 mismatch drops */
    uint32_t bad_header;       /* invalid/truncated header candidates */
    uint32_t negot_drop;       /* negotiated freq/chan mismatch drops */
    uint32_t msbc_drop;        /* mSBC (0xAD syncword) bytes dropped */
    uint32_t resync_skipped;   /* bytes skipped hunting the syncword */
    uint32_t pcm_dropped;      /* oldest PCM samples dropped (ring full) */
    uint32_t plc_frames;       /* concealed frames synthesized on a media
                                * sequence gap (repeat last subbands x0.5) */
    uint32_t reassembled_frames; /* frames completed from bytes carried
                                * across an AVDTP media packet boundary */
    uint32_t reconfigures;     /* accepted AVDTP RECONFIGUREs that updated
                                * the negotiated SBC configuration */
} bt_classic_sbc_stats_t;
int bt_classic_test_a2dp_pcm_pop(int16_t *out, int max_samples);
int bt_classic_test_a2dp_pcm_count(void);
int bt_classic_test_a2dp_pcm_channels(void);
int bt_classic_test_a2dp_pcm_sample_rate(void);
void bt_classic_test_a2dp_sbc_stats(bt_classic_sbc_stats_t *out);
/* Test-only: feed SBC media payload directly to splitter/decoder.
 * Default-link semantics: the NULL-link path uses a dedicated default
 * decoder state (filterbank history, format, reassembly buffer), kept
 * across calls until bt_classic_test_reset(); it has no negotiation
 * gate and no media sequence numbers (hence no PLC).  Real links (media
 * path) each carry independent decoder state. */
int bt_classic_test_a2dp_feed_sbc(const uint8_t *payload, int len);
int bt_classic_test_hid_pop(uint8_t *out, int maxlen);
int bt_classic_test_peer_hid_report(int handle, const uint8_t *rep, int len);
/* SCO/eSCO synchronous links + BR link power modes (sniff/hold/park).
 * SCO data is codec passthrough: CVSD/mSBC bytes forwarded verbatim
 * (marker/sync framing included, no decode). Guest->controller SCO
 * packets (H2B ring type 0x03) land in a drainable PCM ring; pop with
 * timestamps via bt_classic_sco_pop (runner/FE getter, stamp in virtual
 * 625us slots since classic reset) or bt_classic_test_sco_pop.
 * Peer-originated SCO is injected with bt_classic_test_inject_sco and
 * delivered to the guest as B2H type 0x03. */
typedef struct {
    uint16_t handle;        /* SCO/eSCO connection handle */
    uint16_t acl_handle;    /* owning ACL connection handle */
    uint8_t link_type;      /* 0x00 SCO, 0x02 eSCO (HCI link types) */
    uint32_t tx_bandwidth;  /* bytes/sec as requested by the host */
    uint32_t rx_bandwidth;
    uint16_t max_latency;   /* slots (HCI units) as requested */
    uint16_t packet_type;   /* negotiated packet type (model choice) */
    uint8_t retrans_effort; /* as requested (0xFF = don't care/none) */
    uint8_t coding_format;  /* voice/content coding byte as requested */
    uint8_t air_mode;       /* 0 u-law, 1 A-law, 2 CVSD, 3 mSBC (model map) */
    uint8_t tx_interval;    /* slots between SCO packets */
    uint8_t retx_interval;  /* slots of retransmission window (0 = none) */
    uint8_t tx_window;      /* slots reserved per interval (= tx_interval) */
    uint8_t retx_window;    /* slots reserved for retransmission */
    uint16_t rx_packet_len; /* bytes per packet, model table by packet type */
    uint16_t tx_packet_len;
    /* BT5 enhanced coding-format negotiation (0x043D/0x043E, Vol 4
     * Part E 7.1.45/7.1.46): verbatim 5-octet Coding_Format fields
     * ([format][company ID lo/hi][vendor codec lo/hi]) as requested;
     * air_mode above is the Transmit_Coding_Format octet 0 for these
     * links (Vol 4 Part E 7.7.35). Zero for legacy-created links. */
    uint8_t tx_coding_format[5];
    uint8_t rx_coding_format[5];
    uint8_t input_coding_format[5];
    uint8_t output_coding_format[5];
    uint16_t tx_codec_frame_size;
    uint16_t rx_codec_frame_size;
    uint8_t enhanced;       /* 1 = created via Enhanced Setup/Accept */
} bt_classic_sco_info_t;
int bt_classic_test_sco_info(int handle, bt_classic_sco_info_t *out);
int bt_classic_test_sco_handle_for_acl(int acl_handle);
int bt_classic_test_sco_link_type(int handle);
/* Push one guest SCO packet through the H2B ring (type 0x03). */
int bt_classic_test_hci_sco(int handle, const uint8_t *data, int len);
/* Inject one peer SCO packet to the guest (B2H type 0x03). */
int bt_classic_test_inject_sco(int handle, const uint8_t *data, int len);
int bt_classic_test_sco_pop(uint8_t *out, int maxlen);
int bt_classic_test_sco_count(void);
/* Runner/FE getter: pop with handle + virtual-slot timestamp. */
int bt_classic_sco_pop(uint8_t *out, int maxlen, uint16_t *handle_out,
                       uint64_t *stamp_slots_out);
/* Raise an incoming Connection Request (0x04) for a SCO/eSCO link on an
 * existing ACL (link_type 0x00 SCO / 0x02 eSCO by esco_on); the guest
 * then accepts via Accept_Connection_Request (0x0409) or
 * Accept_Synchronous_Connection (0x0429, BD_ADDR form). */
int bt_classic_test_peer_sco_request(int acl_handle, int esco_on);
/* BR link power modes: 0 Active, 1 Hold, 2 Sniff, 3 Park (the HCI
 * Mode Change "current mode" values). While a link is not Active, ACL
 * delivery in both directions is deferred in a per-link batch queue
 * and flushed at sniff anchors / hold expiry / park beacon wake,
 * driven by the virtual slot tick (625us/slot): cyw43_bt_classic_poll
 * (called from the beacon/H2B polls, wall-clock synced) or the test
 * tick hook below. SCO traffic bypasses ACL power-mode deferral. */
typedef struct {
    uint8_t mode;           /* 0 Active, 1 Hold, 2 Sniff, 3 Park */
    uint16_t interval;      /* negotiated interval in slots (0 = active) */
    uint16_t max_slots;     /* current LMP max slots (5 active, 1 low-power) */
    uint16_t sniff_interval;
    uint16_t hold_interval;
    uint16_t park_interval;
    int subrating_on;
    uint16_t sub_max_latency;
    uint16_t sub_min_remote_timeout;
    uint16_t sub_min_local_timeout;
    uint32_t pending_acl;   /* deferred ACL packets queued */
    uint32_t pending_dropped;
    uint64_t sniff_anchors; /* anchor batches delivered */
    uint64_t park_beacons;  /* park beacons observed */
    /* Sniff anchor phase from the per-link master CLK (Vol 2 Part B
     * 1.1/2.2.4/8.7): the Dsniff residue, i.e. CLK27-1 (init-1 clock,
     * or the {~CLK27,CLK26-1} transform for init 2) modulo the
     * effective sniff interval at the anchor slot. Dsniff is even
     * (anchors fall on Central slots). The master CLK27-1 value and
     * the slot offset behind it are reported alongside; see the
     * CLK model notes in cyw43.c (FHS-slot derivation where an FHS
     * reception was scripted, registry clock_offset fallback
     * otherwise; per-link drift via the drift test hook). */
    uint32_t sniff_anchor_phase;
    uint64_t sniff_next_anchor;
    uint32_t master_clk27_1;        /* master CLK[27:1] at probe time */
    uint32_t master_clk_offset;     /* slots added to the virtual slot
                                     * counter for master CLK27-1 */
    uint32_t sniff_dsniff;          /* chosen Dsniff (= anchor phase) */
    uint8_t sniff_init2;            /* 1 when CLK27=1 selected init 2 */
    int32_t clk_drift_ppm;          /* per-link drift vs slot clock */
    uint8_t clk_fhs_derived;        /* 1 = offset from FHS-slot derivation */
} bt_classic_power_info_t;
int bt_classic_test_power_info(int handle, bt_classic_power_info_t *out);
int bt_classic_test_power_mode(int handle);
/* Advance the virtual BR slot clock (625us each) and run due power-mode
 * transitions (sniff anchors, hold expiry, park beacons). */
void bt_classic_test_tick_slots(uint32_t slots);
uint64_t bt_classic_test_slot_counter(void);
/* Force one park beacon now: wakes a parked link if ACL is pending
 * (broadcast-wake stub, see cyw43.c), else just counts the beacon. */
void bt_classic_test_park_beacon(int handle);
/* Public tick entry for runner/host polls: syncs the virtual slot
 * clock to wall time, then runs due power-mode transitions. */
void cyw43_bt_classic_poll(void);
/* L2CAP Enhanced Retransmission Mode (ERTM, Core Spec Vol 3 Part A
 * §5.4/§8.6) test hooks: per-peer ERTM offer (window/max-transmit/MPS
 * advertised in our Configure Request; ertm_only rejects a peer that
 * will not negotiate ERTM), negotiated-state probes, local-busy (RNR)
 * injection, outbound new-I-frame drop injection, the deterministic
 * poll-tick timer advance, and the reassembled-SDU capture ring
 * (guest->peer SDUs delivered whole on ERTM channels). */
void bt_classic_test_set_ertm(const uint8_t addr[6], int tx_window,
                              int max_transmit, int mps, int ertm_only);
int bt_classic_test_channel_ertm(int handle, uint16_t psm);
int bt_classic_test_ertm_tx_unacked(int handle, uint16_t psm);
int bt_classic_test_ertm_set_local_busy(int handle, uint16_t psm, int on);
void bt_classic_test_ertm_drop_tx(int handle, uint16_t psm, int nth_from_now);
void bt_classic_test_ertm_tick(int ticks);
int bt_classic_test_ertm_sdu_pop(uint8_t *out, int maxlen);
int bt_classic_test_ertm_sdu_count(void);
/* btlink2: ERTM FCS (Vol 3 Part A 3.3.5/5.5), legacy L2CAP modes
 * (Retransmission 1 / Flow Control 2 / Streaming 4, Table 5.2),
 * and Extended Window Size (0x07, 5.7) hooks. etrm_ex is
 * bt_classic_test_set_ertm plus the FCS value offered in our
 * Configure Request (0 = No FCS, nonzero = 16-bit FCS);
 * set_ertm remains the FCS=0 form. The FCS is channel-wide:
 * present unless BOTH Configure Requests carried FCS=0 (5.5),
 * and mandatory in Retransmission/Flow Control modes (3.3.5). */
void bt_classic_test_set_ertm_ex(const uint8_t addr[6], int tx_window,
                                 int max_transmit, int mps, int ertm_only,
                                 int fcs_on);
void bt_classic_test_set_l2cap_mode(const uint8_t addr[6], int mode);
void bt_classic_test_set_l2cap_mode_ex(const uint8_t addr[6], int mode,
                                       int tx_window, int max_transmit,
                                       int mps, int only);
int bt_classic_test_channel_mode(int handle, uint16_t psm);
int bt_classic_test_channel_fcs(int handle, uint16_t psm);
int bt_classic_test_channel_window(int handle, uint16_t psm);
/* 1 when the channel negotiated the Extended Control Field (§3.3.2,
 * ExtWin >63 ERTM or Streaming ExtWin==0), 0 otherwise, -1 no channel. */
int bt_classic_test_channel_ext_ctrl(int handle, uint16_t psm);
/* L2CAP §5.4 mode-precedence dance probes: state 0 none, 1 awaiting
 * the guest's second Configure Request (part 2: we rejected with a
 * proposed mode), 2 awaiting the guest's Configure Response to our
 * second Configure Request (part 1); the precedence-selected mode;
 * and 1 while an OPEN channel sits in CONFIG for reconfiguration. */
int bt_classic_test_channel_prec_state(int handle, uint16_t psm);
int bt_classic_test_channel_prec_mode(int handle, uint16_t psm);
int bt_classic_test_channel_reconf(int handle, uint16_t psm);
/* Pure L2CAP FCS (3.3.5) over caller-supplied bytes (Basic L2CAP
 * header + control/SDU-length/payload, i.e. everything before the
 * FCS field); writes the 2 FCS octets LSB-first. Returns 1. */
int bt_classic_test_ertm_fcs_compute(const uint8_t *data, int len,
                                     uint8_t out[2]);
/* Spec-crypto unit hooks (Vol 2 Part H; vectors from Part G sample
 * data): SAFER+ Ar, E1/E21/E22/E3 + PIN augment, E0 K_session and
 * per-packet crypt (clk26 = packet counter standing in for
 * CLK26..1), BR SSP f1/g/f2/f3, SHA-256/HMAC-SHA-256. */
int bt_classic_test_safer(const uint8_t key[16], const uint8_t pt[16],
                          uint8_t out[16]);
int bt_classic_test_e1(const uint8_t key[16], const uint8_t randv[16],
                       const uint8_t addr[6], uint8_t sres[4], uint8_t aco[12]);
int bt_classic_test_e21(const uint8_t randv[16], const uint8_t addr[6],
                        uint8_t out[16]);
int bt_classic_test_e22(const uint8_t randv[16], const uint8_t pinp[16],
                        int lp, uint8_t out[16]);
uint8_t bt_classic_test_pin_augment(const uint8_t *pin, int pin_len,
                                    const uint8_t addr[6], uint8_t pinp[16]);
int bt_classic_test_e3(const uint8_t key[16], const uint8_t randv[16],
                       const uint8_t cof[12], uint8_t out[16]);
int bt_classic_test_e0_session_key(const uint8_t kenc[16], int key_len,
                                   uint8_t out[16]);
int bt_classic_test_e0_crypt(const uint8_t kenc[16], const uint8_t central[6],
                             uint32_t clk26, int key_len, uint8_t *buf, int len);
int bt_classic_test_ssp_f1(const uint8_t U[32], const uint8_t V[32],
                           const uint8_t X[16], uint8_t Z, uint8_t out[16]);
uint32_t bt_classic_test_ssp_g(const uint8_t U[32], const uint8_t V[32],
                               const uint8_t X[16], const uint8_t Y[16]);
int bt_classic_test_ssp_f2(const uint8_t dhkey[32], const uint8_t N1[16],
                           const uint8_t N2[16], const uint8_t A1[6],
                           const uint8_t A2[6], uint8_t out[16]);
int bt_classic_test_ssp_f3(const uint8_t dhkey[32], const uint8_t N1[16],
                           const uint8_t N2[16], const uint8_t R[16],
                           const uint8_t iocap[3], const uint8_t A1[6],
                           const uint8_t A2[6], uint8_t out[16]);
int bt_classic_test_sha256(const uint8_t *data, int len, uint8_t out[32]);
int bt_classic_test_hmac_sha256(const uint8_t *key, int klen,
                                const uint8_t *msg, int mlen, uint8_t out[32]);
/* BR Secure Connections key derivation (Vol 2 Part H 7.7.6-7.7.8; Part G
 * 7.2.6-7.2.8 vectors): h4 device-auth key (keyID "btdk", A1=Central,
 * A2=Peripheral), h5 confirmation (SRES_C||SRES_P||ACO), h3 AES key
 * (keyID "btak", ACO appended). All outputs leftmost 16 octets. */
int bt_classic_test_sc_h4(const uint8_t W[16], const uint8_t A1[6],
                          const uint8_t A2[6], uint8_t out[16]);
int bt_classic_test_sc_h5(const uint8_t W[16], const uint8_t R1[16],
                          const uint8_t R2[16], uint8_t out[16]);
int bt_classic_test_sc_h3(const uint8_t W[16], const uint8_t A1[6],
                          const uint8_t A2[6], const uint8_t aco[8],
                          uint8_t out[16]);
/* BR AES-CCM packet hooks (Vol 2 Part H 9.1-9.3; Part G 1.2 samples).
 * ACL: payload-counter nonce (counter39, direction 0=C->P/1=P->C),
 * AAD = model baseband header {0x00, (3<<3)|1, 0x02} (DM1/LLID=2 start,
 * LT_ADDR=1), MIC 4 octets encrypted with CTR0 and appended. iv[] is the
 * 8-octet ACO in spec written (MSB-first) order. Encrypt returns len+4
 * (out must hold len+4) or -1; decrypt takes ct including MIC and
 * returns plaintext len or -1 on MIC failure. eSCO: clock-format nonce
 * (clk27_1 = CLK[27:1], day_counter), no MIC, CTR payload from block 1
 * (CTR0 reserved, Part G 1.2.14); in-place, encrypt==decrypt. */
int bt_classic_test_ccm_acl_encrypt(const uint8_t key[16],
                                    const uint8_t iv[8], uint64_t counter,
                                    int direction, const uint8_t *in,
                                    int len, uint8_t *out, int outcap);
int bt_classic_test_ccm_acl_decrypt(const uint8_t key[16],
                                    const uint8_t iv[8], uint64_t counter,
                                    int direction, const uint8_t *in,
                                    int len, uint8_t *out, int outcap);
int bt_classic_test_ccm_esco_crypt(const uint8_t key[16],
                                   const uint8_t iv[8], uint32_t clk27_1,
                                   uint32_t day_counter, uint8_t *buf,
                                   int len);
typedef struct {
    uint8_t sc_link;       /* 1 = SC-capable link (local host + peer flags) */
    uint8_t ccm;           /* 1 = AES-CCM active, 0 = E0 / plain */
    uint8_t enc_key_len;   /* negotiated length (Part H 4.1 / 9.4) */
    uint32_t mic_failures; /* ACL MIC failures seen this activation */
    uint64_t tx_counter;   /* ACL payload counters (per direction) */
    uint64_t rx_counter;
    uint32_t esco_clk;     /* eSCO clock-format counter (CLK[27:1] model) */
    uint8_t aes_key[16];   /* h3 output (CCM) / Kc (E0) once encrypted */
    uint8_t iv[8];         /* ACO written order (CCM), else zero */
} bt_classic_sc_info_t;
int bt_classic_test_sc_info(int handle, bt_classic_sc_info_t *out);
/* SSP Passkey Entry (Vol 2 Part H 7.2.3) + OOB (7.2.2) extensions:
 * pure per-round commitment f1(PKAx,PKBx,nonce,0x80|bit), per-peer
 * passkey/OOB/key-size registry setters, local display-passkey and
 * local encryption-key-limit setters, and per-link SSP probes. */
int bt_classic_test_ssp_pe_commitment(const uint8_t U[32], const uint8_t V[32],
                                      const uint8_t nonce[16], int bit,
                                      uint8_t out[16]);
void bt_classic_test_set_peer_passkey(const uint8_t addr[6], uint32_t passkey);
void bt_classic_test_set_peer_oob(const uint8_t addr[6], int on);
void bt_classic_test_set_peer_key_size(const uint8_t addr[6], int lmax,
                                       int lmin);
void bt_classic_test_set_local_key_limits(int lmax, int lmin);
void bt_classic_test_set_local_passkey(uint32_t passkey);
enum {
    BT_CLASSIC_SSP_MODEL_NONE = 0,
    BT_CLASSIC_SSP_MODEL_JUST_WORKS = 1,
    BT_CLASSIC_SSP_MODEL_NUMERIC_COMPARISON = 2,
    BT_CLASSIC_SSP_MODEL_PASSKEY_ENTRY = 3,
    BT_CLASSIC_SSP_MODEL_OOB = 4
};
typedef struct {
    uint8_t model;            /* BT_CLASSIC_SSP_MODEL_* */
    uint8_t pe_display;       /* 1 = we displayed (Notification), 0 = we entered */
    int rounds_done;          /* PE rounds completed (0..20) */
    int failed_round;         /* PE round index of first mismatch, -1 none */
    uint32_t local_passkey;
    uint32_t peer_passkey;
    uint32_t nc_value;
    uint8_t last_ca[16];      /* PE final-round commitments (spec order) */
    uint8_t last_cb[16];
    uint8_t ea[16];           /* Phase-3 f3 check values from last derive */
    uint8_t eb[16];
    uint8_t oob_r_local[16];
    uint8_t oob_r_peer[16];
} bt_classic_ssp_info_t;
int bt_classic_test_ssp_info(int handle, bt_classic_ssp_info_t *out);
int bt_classic_test_ssp_pubkeys(int handle, uint8_t ua[32], uint8_t ub[32]);
int bt_classic_test_enc_key_len(int handle);
int bt_classic_test_get_enc_key(int handle, uint8_t out[16]);
int bt_classic_test_is_paused(int handle);
int bt_classic_test_role(int handle);  /* 0 central, 1 peripheral, -1 none */
/* Harness secrets (Vol 2 Part H 2/3.2/4.3/7.2): fresh values generated
 * per use by default (native /dev/urandom, counter-PRNG fallback);
 * deterministic patterns (the pre-existing harness constants) or
 * injected values restore exact-key determinism for vector tests. */
typedef struct {
    uint8_t au_rand[16];
    uint8_t en_rand[16];
    uint8_t in_rand[16];
    uint8_t lk_rand_a[16];
    uint8_t lk_rand_b[16];
    uint8_t ec_priv[32];
    uint8_t peer_priv[32];
    uint8_t nonce_a[16];
    uint8_t nonce_b[16];
    uint8_t oob_r_local[16];
    uint32_t valid_mask;
} bt_classic_harness_secrets_t;
#define BT_CLASSIC_HARNESS_AU_RAND   0x001u
#define BT_CLASSIC_HARNESS_EN_RAND   0x002u
#define BT_CLASSIC_HARNESS_IN_RAND   0x004u
#define BT_CLASSIC_HARNESS_LK_RAND_A 0x008u
#define BT_CLASSIC_HARNESS_LK_RAND_B 0x010u
#define BT_CLASSIC_HARNESS_EC_PRIV   0x020u
#define BT_CLASSIC_HARNESS_PEER_PRIV 0x040u
#define BT_CLASSIC_HARNESS_NONCE_A   0x080u
#define BT_CLASSIC_HARNESS_NONCE_B   0x100u
#define BT_CLASSIC_HARNESS_OOB_R     0x200u
void bt_classic_test_harness_inject(const bt_classic_harness_secrets_t *s);
int bt_classic_test_harness_get(bt_classic_harness_secrets_t *out);
void bt_classic_test_harness_set_deterministic(int on);
int bt_classic_test_harness_is_deterministic(void);
uint32_t bt_classic_test_harness_reset_count(void);
/* Browser/WASM uplink (no sockets): enable JS H4 ring, drain outbound,
 * inject inbound. Raw H4 ([type]+payload), 1088B max. */
void cyw43_bt_hci_js_enable(int on);
int cyw43_bt_hci_js_pop(uint8_t *out, int maxlen);
void cyw43_bt_hci_js_push(const uint8_t *h4, int h4len);

#endif /* CYW43_H */
