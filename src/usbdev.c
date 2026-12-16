/* Generic USB host engine (emulator-as-host toward a guest device).
 * Parses the guest's configuration descriptor into an endpoint
 * registry (any interface class), services endpoints by class:
 *  - CDC data (0x0A): bulk IN -> stdout, stdin -> bulk OUT (existing
 *    cdc paths in usb.c keep working: registry mirrors into them)
 *  - HID (0x03): interrupt IN reports; scripted keystrokes via
 *    -usb-keys "text"; boot protocol class requests answered
 *  - MSC (0x08): Bulk-Only Transport. Guest-as-host (-usb-msc
 *    <file>): emulator serves the file to the guest's CBWs.
 *    Guest-as-device (-usb-msc-host[-write] <file>): emulator is the
 *    BOT host and initiates CBWs at the guest MSC device (e.g.
 *    CircuitPython), streaming sector data to/from <file>.
 *  - vendor/other: bulk endpoints pumped to opaque queues (loopback
 *    OUT->IN) so generic class drivers make progress.
 * Enumeration (control EP0) stays in usb.c; this module hooks the
 * config parse + post-config setup via usbhost_* entry points. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "usbdev.h"
#include "usb.h"

#define USBHOST_MAX_EPS 16
#define USBHOST_QUEUE 8192

typedef struct {
    int used;
    int epnum;          /* 0..15 */
    int is_in;          /* endpoint direction (device->host) */
    int xfer_type;      /* 0 ctrl 1 isoch 2 bulk 3 intr */
    int iface_class;
    int iface_number;
} usbhost_ep_t;

static usbhost_ep_t usbhost_eps[USBHOST_MAX_EPS];
static int usbhost_ep_count;

/* Opaque loopback queues for vendor endpoints */
static uint8_t usbhost_q[USBHOST_QUEUE];
static int usbhost_q_len;

/* HID state */
static char usbhost_keys[256];
static int usbhost_keys_len, usbhost_keys_pos;
static int usbhost_hid_proto; /* 0 boot, 1 report */
static uint8_t usbhost_hid_idle, usbhost_hid_leds;

/* MSC state: guest-as-host BOT device service (-usb-msc) */
static FILE *usbhost_msc_f;
static uint32_t usbhost_msc_blocks;
static int usbhost_msc_in_ep, usbhost_msc_out_ep;
static uint8_t usbhost_msc_data[512 * 8];
static int usbhost_msc_data_len, usbhost_msc_data_pos;
/* sense data set by the last failing command (REQUEST SENSE source) */
static uint8_t msc_sense_key, msc_sense_asc, msc_sense_ascq;
/* READ(10) streaming (guest-as-host): file bytes not yet staged */
static uint32_t msc_rd_remaining;      /* bytes still to read from file */
static uint32_t msc_rd_total;          /* bytes expected by the host */
static uint32_t msc_rd_delivered;      /* bytes handed out via ep_in */
static uint64_t msc_rd_file_off;       /* next file offset to stage */
static int msc_in_status;              /* CSW status for current IN cmd */
static uint32_t msc_in_lba;            /* READ: first LBA */
static int msc_in_is_read;             /* current IN cmd streams from file */
static uint32_t msc_cur_xfer_len;
static uint32_t msc_cur_tag;
static int msc_rd_active;              /* data IN being streamed */
/* WRITE(10) streaming (guest-as-host): bytes still expected on OUT */
static int msc_wr_active;
static uint32_t msc_wr_remaining;
static uint32_t msc_wr_xfer_len;
static uint32_t msc_wr_tag;
static uint64_t msc_wr_file_off;       /* next file offset to write */
static uint32_t msc_wr_sector_off;     /* file offset % 512 of first chunk */
static uint8_t msc_wr_buf[512];
static int msc_wr_buf_len;
static int msc_wr_error;               /* delayed CHECK CONDITION */
/* CSW staging (guest-as-host): queued after the data phase drains */
static uint8_t msc_csw[13];
static int msc_csw_len, msc_csw_pos;
static uint8_t msc_csw_status;

/* MSC mode: the two personalities are mutually exclusive. */
enum { MSC_MODE_NONE = 0, MSC_MODE_GUEST_HOST = 1, MSC_MODE_DEVHOST = 2 };
static int usbhost_msc_mode;

/* ---- devhost (guest-as-device) host-initiation BOT client ---- */
static FILE *dh_f;
static uint32_t dh_image_blocks;       /* blocks in the host image file */
static uint32_t dh_dev_blocks;         /* blocks reported by READ CAPACITY */
static uint32_t dh_dev_blocksize;
static int dh_write_mode;              /* 1 = WRITE image->guest + read back */
static int dh_started, dh_done, dh_error;
static uint32_t dh_delay_steps;        /* pump calls to wait before starting */
static uint32_t dh_ops_done, dh_sectors_rw;
enum {
    DH_PH_INQUIRY = 0, DH_PH_TUR, DH_PH_READCAP, DH_PH_WRITE,
    DH_PH_SYNC, DH_PH_READ, DH_PH_DONE, DH_PH_ERROR, DH_PH_RSENSE
};
static int dh_phase;
static uint32_t dh_tag_next;
enum { DH_ST_CBW = 0, DH_ST_DATA_IN, DH_ST_DATA_OUT, DH_ST_CSW };
static int dh_state;
static uint32_t dh_cur_tag, dh_cur_xfer, dh_cur_lba;
static int dh_cur_dir_in;
static uint8_t dh_cdb[16];
static int dh_cdb_len;
static uint8_t dh_data[512];           /* data-phase accumulator/serve buf */
static uint32_t dh_data_pos;           /* bytes into dh_data */
static uint32_t dh_data_total;         /* bytes expected (in) / loaded (out) */
static int dh_tur_retried;
static uint32_t dh_write_total;        /* blocks to WRITE (write mode) */
static uint32_t dh_read_total;         /* blocks to READ (read mode / read-back) */
static int dh_cur_is_writeback;        /* READ phase is post-WRITE read-back */
static int dh_trace = -1;

static void usbhost_store32le(uint8_t *b, uint32_t v) {
    b[0] = v; b[1] = v >> 8; b[2] = v >> 16; b[3] = v >> 24;
}

static int usbhost_keys_on;
static int gh_active; /* guest-host keyboard configured (see below) */

/* Scripted-key hold: a key is delivered as its press report repeated
 * for this many bInterval polls, then one release report. One poll
 * (10 ms) is shorter than a guest frame (16.7 ms at 60 fps), so a
 * single-poll press is routinely processed-and-released between two
 * of the guest's per-frame HID samples and never seen (PicoPeanutGB
 * menu: press+release both queued before the next tuh_task, pad
 * sample reads the release). A held key on real hardware repeats
 * its report at every poll, and a human tap lasts ~50-150 ms;
 * 10 polls = 100 ms models that faithfully while keeping the
 * bInterval poll cadence. */
#define USBHOST_KEY_HOLD_POLLS 10
static uint8_t usbhost_held_key;
static int usbhost_hold_left;

void usbhost_set_keys(const char *text) {
    usbhost_held_key = 0;
    usbhost_hold_left = 0;
    if (!text) { usbhost_keys_len = 0; usbhost_keys_pos = 0; usbhost_keys_on = 0; gh_active = 0; return; }
    strncpy(usbhost_keys, text, sizeof(usbhost_keys) - 1);
    usbhost_keys[sizeof(usbhost_keys) - 1] = 0;
    usbhost_keys_len = (int)strlen(usbhost_keys);
    usbhost_keys_pos = 0;
    usbhost_keys_on = usbhost_keys_len > 0;
    /* Keys-off also drops the guest-host personality: usb.c's pump
     * gates the legacy registry loop on gh_active, so a stale 1
     * would suppress device-mode endpoint servicing for the rest of
     * the process (observable in the test suite). */
    if (!usbhost_keys_on) gh_active = 0;
}

int usbhost_keys_enabled(void) { return usbhost_keys_on; }

static void msc_clear_guest_host_state(void) {
    usbhost_msc_data_len = usbhost_msc_data_pos = 0;
    msc_rd_remaining = msc_rd_total = msc_rd_delivered = 0;
    msc_rd_file_off = 0;
    msc_in_status = 0;
    msc_rd_active = 0;
    msc_wr_active = 0;
    msc_wr_remaining = msc_wr_xfer_len = 0;
    msc_wr_buf_len = 0;
    msc_wr_error = 0;
    msc_csw_len = msc_csw_pos = 0;
    msc_sense_key = msc_sense_asc = msc_sense_ascq = 0;
}

void usbhost_msc_reset(void) {
    if (usbhost_msc_f) { fclose(usbhost_msc_f); usbhost_msc_f = NULL; }
    if (dh_f) { fclose(dh_f); dh_f = NULL; }
    usbhost_msc_blocks = 0;
    usbhost_msc_mode = MSC_MODE_NONE;
    dh_started = dh_done = dh_error = 0;
    dh_phase = DH_PH_INQUIRY;
    dh_state = DH_ST_CBW;
    dh_write_mode = 0;
    dh_image_blocks = dh_dev_blocks = 0;
    dh_dev_blocksize = 512;
    dh_ops_done = dh_sectors_rw = 0;
    dh_tag_next = 1;
    dh_data_pos = dh_data_total = 0;
    dh_tur_retried = 0;
    msc_clear_guest_host_state();
}

int usbhost_open_msc(const char *path) {
    if (!path) return 0;
    /* guest-as-host: guest sends CBWs, emulator serves this file */
    usbhost_msc_reset();
    usbhost_msc_f = fopen(path, "r+b");
    if (!usbhost_msc_f) usbhost_msc_f = fopen(path, "rb");
    if (!usbhost_msc_f) return 0;
    if (fseek(usbhost_msc_f, 0, SEEK_END) != 0) return 0;
    long sz = ftell(usbhost_msc_f);
    if (sz < 512) return 0;
    usbhost_msc_blocks = (uint32_t)(sz / 512);
    rewind(usbhost_msc_f);
    usbhost_msc_mode = MSC_MODE_GUEST_HOST;
    return 1;
}

int usbhost_msc_devhost_active(void) {
    return usbhost_msc_mode == MSC_MODE_DEVHOST && dh_f != NULL;
}
int usbhost_msc_devhost_done(void) { return dh_done; }

int usbhost_open_msc_devhost(const char *path, int write_mode) {
    if (!path) return 0;
    /* guest-as-device: emulator host initiates BOT against the guest.
     * read mode: image is created/truncated and filled from the guest.
     * write mode: image must exist; blocks are written to the guest,
     * then read back into the image (round-trip evidence). */
    usbhost_msc_reset();
    dh_f = write_mode ? fopen(path, "r+b") : fopen(path, "w+b");
    if (!dh_f) return 0;
    long sz = 0;
    if (fseek(dh_f, 0, SEEK_END) == 0) {
        sz = ftell(dh_f);
        if (sz > 0) dh_image_blocks = (uint32_t)(sz / 512);
    }
    rewind(dh_f);
    dh_write_mode = write_mode ? 1 : 0;
    const char *d = getenv("PICOEMU_MSC_HOST_DELAY");
    dh_delay_steps = d ? (uint32_t)strtoul(d, NULL, 0) : 0;
    usbhost_msc_mode = MSC_MODE_DEVHOST;
    dh_started = 0;
    dh_phase = DH_PH_INQUIRY;
    dh_state = DH_ST_CBW;
    return 1;
}

static uint8_t hid_ascii_to_usage(char c) {
    if (c >= 'a' && c <= 'z') return (uint8_t)(0x04 + (c - 'a'));
    if (c >= 'A' && c <= 'Z') return (uint8_t)(0x04 + (c - 'A'));
    if (c >= '1' && c <= '9') return (uint8_t)(0x1E + (c - '1'));
    if (c == '0') return 0x27;
    switch (c) {
    case '\n': return 0x28; case 0x1B: return 0x29; case '\b': return 0x2A;
    case '\t': return 0x2B; case ' ': return 0x2C;
    case '-': return 0x2D; case '=': return 0x2E;
    case '[': return 0x2F; case ']': return 0x30;
    case ';': return 0x33; case '\'': return 0x34;
    case '`': return 0x35; case ',': return 0x36;
    case '.': return 0x37; case '/': return 0x38;
    default: return 0;
    }
}

/* Parse config descriptor (in_accum) into the EP registry. */
void usbhost_parse_config(const uint8_t *buf, int len) {
    usbhost_ep_count = 0;
    memset(usbhost_eps, 0, sizeof(usbhost_eps));
    usbhost_msc_in_ep = usbhost_msc_out_ep = 0;
    usbhost_hid_proto = 0;
    int pos = 0, cur_iface = -1, cur_class = -1, cur_sub = -1;
    while (pos + 1 < len) {
        int dlen = buf[pos];
        int dtype = buf[pos + 1];
        if (dlen < 2 || pos + dlen > len) break;
        if (dtype == 4 && dlen >= 9) {          /* interface */
            cur_iface = buf[pos + 2];
            cur_class = buf[pos + 5];
            cur_sub = buf[pos + 6];
        } else if (dtype == 5 && dlen >= 7) {   /* endpoint */
            if (usbhost_ep_count < USBHOST_MAX_EPS) {
                usbhost_ep_t *e = &usbhost_eps[usbhost_ep_count++];
                int addr = buf[pos + 2];
                e->used = 1;
                e->epnum = addr & 0x0F;
                e->is_in = (addr & 0x80) != 0;
                e->xfer_type = buf[pos + 3] & 3;
                e->iface_class = cur_class;
                e->iface_number = cur_iface;
                if (cur_class == 0x08) {        /* MSC */
                    if (e->is_in) usbhost_msc_in_ep = e->epnum;
                    else usbhost_msc_out_ep = e->epnum;
                }
            }
        }
        (void)cur_sub;
        pos += dlen;
    }
}

int usbhost_ep_count_get(void) { return usbhost_ep_count; }
int usbhost_ep(int idx, int *epnum, int *is_in, int *xfer, int *cls) {
    if (idx < 0 || idx >= usbhost_ep_count) return 0;
    const usbhost_ep_t *e = &usbhost_eps[idx];
    if (epnum) *epnum = e->epnum;
    if (is_in) *is_in = e->is_in;
    if (xfer) *xfer = e->xfer_type;
    if (cls) *cls = e->iface_class;
    return 1;
}
int usbhost_has_class(int cls) {
    for (int i = 0; i < usbhost_ep_count; i++)
        if (usbhost_eps[i].iface_class == cls) return 1;
    return 0;
}

/* Class-specific SETUP handling for the enumeration tail. Called
 * from usb.c where CDC line coding used to be hardcoded:
 * returns 1 if the post-config setup for the detected class is
 * fully handled here (usb.c skips its CDC steps). */
int usbhost_post_config_setup(void) {
    /* Composite devices (e.g. CircuitPython: CDC + MSC + HID + audio)
     * still need the CDC SET_LINE_CODING / SET_CONTROL_LINE_STATE tail
     * in usb.c — TinyUSB CDC drivers gate stdio on DTR. Only pure
     * HID/MSC personalities skip the CDC steps. */
    if (usbhost_has_class(0x0A)) return 0;
    if (usbhost_has_class(0x03)) {
        /* HID: SET_IDLE + SET_PROTOCOL(boot) via control requests are
         * issued by the guest host stack normally; nothing to force. */
        return 1;
    }
    if (usbhost_has_class(0x08)) {
        msc_clear_guest_host_state();
        return 1;
    }
    /* Vendor/other personalities (e.g. GP2040-CE's vendor-class
     * XInput/WebUSB interface, no CDC/HID/MSC): enumeration is complete
     * once configured; the generic endpoint pump loopbacks vendor bulk/
     * interrupt endpoints. Sending the CDC SET_LINE_CODING tail here
     * would target a nonexistent CDC interface and stall EP0. */
    return 1;
}

/* HID class requests (control EP0, IN fills data). */
int usbhost_hid_class_request(uint8_t bmReq, uint8_t bReq, uint16_t wVal,
                              uint16_t wIdx, uint16_t wLen, uint8_t *data) {
    (void)wIdx;
    if ((bmReq & 0x60) != 0x20) return -1; /* class only */
    if (bmReq & 0x80) {                    /* IN */
        if (bReq == 0x01) {                /* GET_REPORT */
            int type = (wVal >> 8) & 3;
            if (type == 1 && wLen >= 8) {
                memset(data, 0, 8);
                return 8;
            }
            return -1;
        }
        if (bReq == 0x02) {                /* GET_IDLE */
            if (wLen >= 1) { data[0] = usbhost_hid_idle; return 1; }
            return -1;
        }
        if (bReq == 0x03) {                /* GET_PROTOCOL */
            if (wLen >= 1) { data[0] = (uint8_t)usbhost_hid_proto; return 1; }
            return -1;
        }
        return -1;
    }
    /* OUT */
    if (bReq == 0x0A) { usbhost_hid_idle = (uint8_t)(wVal >> 8); return 0; }
    if (bReq == 0x0B) { usbhost_hid_proto = wVal & 1; return 0; }
    if (bReq == 0x09) { usbhost_hid_leds = (uint8_t)wVal; return 0; } /* SET_REPORT (leds in wValue for boot kbd) */
    return -1;
}

/* ---- Guest-as-host virtual boot keyboard (-usb-keys) ----
 * TinyUSB-host guests (tuh) enumerate a device on their bus; without a
 * device-side responder their port-reset/EP0 sequence stalls forever
 * (no CONNECTED, no descriptors), so scripted keys never arrived.
 * usb.c's EP0 poll feeds SETUP packets here; we answer with a minimal
 * boot-HID keyboard (device/config/string/report descriptors, HID
 * class requests) and register its interrupt-IN endpoint in the usual
 * registry so usbhost_pump delivers key reports to the guest host. */
static const uint8_t gh_dev_desc[] = {
    18, 1, 0x00, 0x02, 0, 0, 0, 64,
    0x09, 0x12, 0x01, 0x00, 0, 0, 1, 2, 3, 1
};
static const uint8_t gh_cfg_desc[] = {
    9, 2, 34, 0, 1, 1, 0, 0xA0, 50,
    9, 4, 0, 0, 1, 3, 1, 1, 0,
    9, 0x21, 0x11, 0x01, 0, 1, 0x22, 63, 0,
    7, 5, 0x81, 3, 8, 0, 10
};
static const uint8_t gh_hid_desc[] = { 9, 0x21, 0x11, 0x01, 0, 1, 0x22, 63, 0 };
/* Standard 63-byte boot-keyboard report descriptor. */
static const uint8_t gh_report_desc[] = {
    0x05, 0x01, 0x09, 0x06, 0xA1, 0x01, 0x05, 0x07, 0x19, 0xE0, 0x29, 0xE7,
    0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02, 0x95, 0x01,
    0x75, 0x08, 0x81, 0x01, 0x95, 0x05, 0x75, 0x01, 0x05, 0x08, 0x19, 0x01,
    0x29, 0x05, 0x91, 0x02, 0x95, 0x01, 0x75, 0x03, 0x91, 0x01, 0x95, 0x06,
    0x75, 0x08, 0x15, 0x00, 0x25, 0x65, 0x05, 0x07, 0x19, 0x00, 0x29, 0x65,
    0x81, 0x00, 0xC0
};
int usbhost_guesthost_active(void) { return gh_active; }

static int gh_string(const char *s, uint16_t wlen, uint8_t *out) {
    int n = 0;
    out[n++] = 0; out[n++] = 3; out[n++] = 0x09; out[n++] = 0x04;
    for (const char *p = s; *p && n + 2 <= 64; p++) {
        out[n++] = (uint8_t)*p; out[n++] = 0;
    }
    out[0] = (uint8_t)n;
    if (n > (int)wlen) n = wlen;
    return n;
}

/* Stage return: 0=STATUS_IN, 1=DATA_IN, 2=DATA_OUT. */
int usbhost_guesthost_setup(const uint8_t setup[8], uint8_t *data, int *len_out) {
    uint8_t bm = setup[0], breq = setup[1];
    uint16_t wval = setup[2] | (setup[3] << 8);
    uint16_t wlen = setup[6] | (setup[7] << 8);
    *len_out = 0;
    if ((bm & 0x60) == 0x20) { /* HID class */
        if (bm & 0x80) {
            if (breq == 0x01 && ((wval >> 8) & 3) == 1) { /* GET_REPORT input */
                int n = usbhost_ep_in(1, 3, data, 8);
                if (n != 8) { memset(data, 0, 8); n = 8; }
                *len_out = n;
                return 1;
            }
            int n = usbhost_hid_class_request(bm, breq, wval, 0, wlen, data);
            if (n > 0) { *len_out = n; return 1; }
            return 0;
        }
        if (breq == 0x09 && wlen > 0) return 2; /* SET_REPORT with data stage */
        (void)usbhost_hid_class_request(bm, breq, wval, 0, wlen, data);
        return 0;
    }
    if (bm & 0x80) { /* standard IN */
        if (breq == 6) { /* GET_DESCRIPTOR */
            int type = wval >> 8, idx = wval & 0xFF;
            const uint8_t *src = NULL;
            int slen = 0;
            if (type == 1) { src = gh_dev_desc; slen = (int)sizeof(gh_dev_desc); }
            else if (type == 2) { src = gh_cfg_desc; slen = (int)sizeof(gh_cfg_desc); }
            else if (type == 0x21) { src = gh_hid_desc; slen = (int)sizeof(gh_hid_desc); }
            else if (type == 0x22) { src = gh_report_desc; slen = (int)sizeof(gh_report_desc); }
            else if (type == 3) {
                if (idx == 0) {
                    static const uint8_t lang[] = { 4, 3, 0x09, 0x04 };
                    int n = (int)wlen < 4 ? wlen : 4;
                    memcpy(data, lang, n); *len_out = n; return 1;
                }
                const char *s = idx == 1 ? "Pico-emu" : idx == 2 ? "HID Keyboard" : "1";
                *len_out = gh_string(s, wlen, data);
                return 1;
            }
            if (src) {
                int n = slen < (int)wlen ? slen : (int)wlen;
                memcpy(data, src, n);
                *len_out = n;
                return 1;
            }
            return 0;
        }
        if (breq == 8) { data[0] = gh_active ? 1 : 0; *len_out = 1; return 1; }
        if (breq == 10) { data[0] = 0; *len_out = 1; return 1; }
        if (breq == 0) { data[0] = data[1] = 0; *len_out = 2; return 1; }
        return 0;
    }
    /* standard OUT (no data stage in our whitelist) */
    if (breq == 9 && (wval & 0xFF) == 1) { /* SET_CONFIGURATION */
        usbhost_parse_config(gh_cfg_desc, (int)sizeof(gh_cfg_desc));
        gh_active = 1;
    }
    return 0;
}

/* ---- MSC Bulk-Only Transport (guest-as-host servicing) ---- */
static void msc_send_csw(uint8_t *out, uint32_t tag, uint32_t residue, uint8_t status) {
    usbhost_store32le(out + 0, 0x53425355u); /* "USBS" CSW signature on the wire
                                                (0x43425355 "USBC" is the CBW sig) */
    usbhost_store32le(out + 4, tag);
    usbhost_store32le(out + 8, residue);
    out[12] = status;
}

static int msc_trace_on(void) {
    if (dh_trace < 0) dh_trace = getenv("PICOEMU_MSC_TRACE") ? 1 : 0;
    return dh_trace;
}
#define MSC_LOG(...) do { if (msc_trace_on()) { \
    fprintf(stderr, "[USB-MSC] " __VA_ARGS__); fflush(stderr); } } while (0)

/* Queue the CSW for the completed command into the dedicated CSW
 * staging (served by ep_in after any data phase drains). */
static void msc_queue_csw(uint32_t tag, uint32_t residue, uint8_t status) {
    msc_send_csw(msc_csw, tag, residue, status);
    msc_csw_len = 13;
    msc_csw_pos = 0;
    msc_csw_status = status;
    MSC_LOG("CSW tag=%u residue=%u status=%u\n", tag, residue, status);
}

static void msc_set_sense(uint8_t key, uint8_t asc, uint8_t ascq) {
    msc_sense_key = key; msc_sense_asc = asc; msc_sense_ascq = ascq;
}

static uint32_t rd_be32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | p[3];
}
static uint32_t rd_be16(const uint8_t *p) {
    return ((uint32_t)p[0] << 8) | p[1];
}

/* ---- guest-as-host SCSI execution ---- */
static int msc_rd_refill(void) {
    uint32_t chunk = msc_rd_remaining;
    if (chunk > sizeof(usbhost_msc_data)) chunk = (uint32_t)sizeof(usbhost_msc_data);
    if (chunk == 0) return 0;
    if (fseek(usbhost_msc_f, (long)msc_rd_file_off, SEEK_SET) != 0) return -1;
    size_t got = fread(usbhost_msc_data, 1, chunk, usbhost_msc_f);
    if (got == 0) return -1;
    usbhost_msc_data_len = (int)got;
    usbhost_msc_data_pos = 0;
    msc_rd_file_off += got;
    msc_rd_remaining -= (uint32_t)got;
    return (int)got;
}

/* Execute a data-IN command core (INQUIRY / READ CAPACITY /
 * REQUEST SENSE generate their payload here; READ(10)/(6) stage the
 * first chunk and stream the rest via msc_rd_refill). Sets
 * usbhost_msc_data(_len) for small payloads, or msc_rd_active for
 * streaming reads. Returns CSW status (0 ok, 1 check condition) and
 * the number of data bytes that will be delivered (*deliver). */
static int msc_exec_in(const uint8_t *cdb, int cdb_len, uint32_t xfer,
                       uint32_t *deliver) {
    uint8_t op = cdb[0];
    *deliver = 0;
    if (op == 0x12) { /* INQUIRY */
        uint32_t alloc = cdb_len > 4 ? cdb[4] : 36;
        uint32_t n = 36;
        if (alloc && alloc < n) n = alloc;
        if (xfer && xfer < n) n = xfer;
        memset(usbhost_msc_data, 0, n);
        if (n > 4) usbhost_msc_data[4] = 31; /* additional length */
        memcpy(usbhost_msc_data + 8, "PICOEMU ", 8);
        if (n >= 32) memcpy(usbhost_msc_data + 16, "VIRTUAL DISK    ", 16);
        if (n >= 36) memcpy(usbhost_msc_data + 32, "1.00", 4);
        usbhost_msc_data_len = (int)n;
        usbhost_msc_data_pos = 0;
        *deliver = n;
        msc_set_sense(0, 0, 0);
        return 0;
    }
    if (op == 0x03) { /* REQUEST SENSE */
        uint32_t alloc = cdb_len > 4 ? cdb[4] : 18;
        uint32_t n = 18;
        if (alloc && alloc < n) n = alloc;
        if (xfer && xfer < n) n = xfer;
        memset(usbhost_msc_data, 0, n);
        if (n > 13) {
            usbhost_msc_data[0] = 0x70;
            usbhost_msc_data[2] = msc_sense_key;
            usbhost_msc_data[7] = 10;
            usbhost_msc_data[12] = msc_sense_asc;
            usbhost_msc_data[13] = msc_sense_ascq;
        } else if (n > 2) {
            usbhost_msc_data[0] = 0x70;
            usbhost_msc_data[2] = msc_sense_key;
        }
        usbhost_msc_data_len = (int)n;
        usbhost_msc_data_pos = 0;
        *deliver = n;
        msc_set_sense(0, 0, 0); /* reported once */
        return 0;
    }
    if (op == 0x25) { /* READ CAPACITY(10) */
        uint32_t n = 8;
        if (xfer && xfer < n) n = xfer;
        memset(usbhost_msc_data, 0, n);
        if (usbhost_msc_blocks == 0) {
            msc_set_sense(2, 4, 1);
            return 1;
        }
        uint32_t last = usbhost_msc_blocks - 1;
        if (n >= 4) {
            usbhost_msc_data[0] = (uint8_t)(last >> 24);
            usbhost_msc_data[1] = (uint8_t)(last >> 16);
            usbhost_msc_data[2] = (uint8_t)(last >> 8);
            usbhost_msc_data[3] = (uint8_t)last;
        }
        if (n >= 8) { /* 512 as BE32: 00 00 02 00 */
            usbhost_msc_data[4] = 0; usbhost_msc_data[5] = 0;
            usbhost_msc_data[6] = 2; usbhost_msc_data[7] = 0;
        }
        usbhost_msc_data_len = (int)n;
        usbhost_msc_data_pos = 0;
        *deliver = n;
        return 0;
    }
    if (op == 0x28 || op == 0x08) { /* READ(10) / READ(6) */
        uint32_t lba, cnt;
        if (op == 0x28) {
            if (cdb_len < 10) { msc_set_sense(5, 0x24, 0); return 1; }
            lba = rd_be32(cdb + 2);
            cnt = rd_be16(cdb + 7);
        } else {
            lba = ((uint32_t)cdb[1] << 16) | ((uint32_t)cdb[2] << 8) | cdb[3];
            cnt = cdb[4];
        }
        if (cnt == 0) cnt = 256;
        uint64_t want = (uint64_t)cnt * 512u;
        if (want > xfer && xfer) want = xfer;
        /* deliverable = min(requested, bytes actually in the image */
        uint64_t in_image = 0;
        if (lba < usbhost_msc_blocks)
            in_image = (uint64_t)(usbhost_msc_blocks - lba) * 512u;
        if ((uint64_t)lba * 512u >= (uint64_t)usbhost_msc_blocks * 512u ||
            cnt > usbhost_msc_blocks) {
            /* LBA at/past end (or count running past end): BOT hosts
             * (TinyUSB usbh) request in-range transfers; anything
             * else is CHECK CONDITION, LBA out of range. A count that
             * merely overhangs the end is truncated below instead
             * when the start LBA is in range. */
            if (lba >= usbhost_msc_blocks) {
                msc_set_sense(5, 0x21, 0);
                *deliver = 0;
                return 1;
            }
        }
        if (want > in_image) want = in_image;
        msc_in_lba = lba;
        msc_in_is_read = 1;
        msc_rd_total = (uint32_t)want;
        msc_rd_remaining = (uint32_t)want;
        msc_rd_delivered = 0;
        msc_rd_file_off = (uint64_t)lba * 512u;
        if (want == 0) return 0;
        if (msc_rd_refill() < 0) {
            msc_set_sense(3, 0x11, 0);
            return 1;
        }
        *deliver = (uint32_t)want;
        return 0;
    }
    msc_set_sense(5, 0x20, 0); /* ILLEGAL REQUEST, invalid opcode */
    return 1;
}

/* Process one CBW (p = 31-byte CBW). Data-IN payloads are staged and
 * drained by ep_in (CSW queued when the drain completes); no-data
 * commands queue their CSW at once; WRITE(10) arms the streaming
 * data phase consumed by ep_out (CSW queued at phase end). */
static void msc_handle_cbw(const uint8_t *p, int len) {
    (void)len;
    if (!p || memcmp(p, "USBC", 4) != 0) return;
    uint32_t tag = (uint32_t)p[4] | ((uint32_t)p[5] << 8) |
                   ((uint32_t)p[6] << 16) | ((uint32_t)p[7] << 24);
    uint32_t xfer = (uint32_t)p[8] | ((uint32_t)p[9] << 8) |
                    ((uint32_t)p[10] << 16) | ((uint32_t)p[11] << 24);
    int dir_in = (p[12] & 0x80) != 0;
    int cdb_len = p[14] & 0x1F;
    const uint8_t *cdb = p + 15;
    uint8_t op = cdb_len > 0 ? cdb[0] : 0xFF;
    MSC_LOG("CBW tag=%u xfer=%u dir=%s cdb_len=%d op=0x%02x\n",
            tag, xfer, dir_in ? "IN" : "OUT", cdb_len, op);

    /* fresh per-command state */
    usbhost_msc_data_len = usbhost_msc_data_pos = 0;
    msc_rd_active = 0;
    msc_in_is_read = 0;
    msc_rd_remaining = msc_rd_total = msc_rd_delivered = 0;
    msc_wr_active = 0;
    msc_wr_buf_len = 0;
    msc_csw_len = msc_csw_pos = 0;
    msc_cur_tag = tag;
    msc_cur_xfer_len = xfer;
    msc_in_status = 0;

    if (!usbhost_msc_f) {
        msc_set_sense(2, 4, 0);
        msc_queue_csw(tag, xfer, 1);
        return;
    }
    if (cdb_len < 6 || cdb_len > 16) {
        msc_set_sense(5, 0x24, 0);
        msc_queue_csw(tag, xfer, 1);
        return;
    }

    if (op == 0x2A || op == 0x0A) { /* WRITE(10)/(6): data OUT phase */
        uint32_t lba, cnt;
        if (op == 0x2A) {
            lba = rd_be32(cdb + 2);
            cnt = rd_be16(cdb + 7);
        } else {
            lba = ((uint32_t)cdb[1] << 16) | ((uint32_t)cdb[2] << 8) | cdb[3];
            cnt = cdb[4];
        }
        if (cnt == 0) cnt = 256;
        msc_wr_active = 1;
        msc_wr_tag = tag;
        msc_wr_xfer_len = xfer;
        msc_wr_remaining = xfer;
        msc_wr_file_off = (uint64_t)lba * 512u;
        msc_wr_sector_off = 0;
        msc_wr_buf_len = 0;
        msc_wr_error = 0;
        if ((uint64_t)lba + cnt > usbhost_msc_blocks) {
            /* still consume the data phase (discarding), CSW fails */
            msc_wr_error = 1;
            msc_set_sense(5, 0x21, 0);
        }
        if (xfer == 0) { /* degenerate: complete immediately */
            msc_wr_active = 0;
            msc_queue_csw(tag, 0, msc_wr_error ? 1 : 0);
        }
        return;
    }

    if (op == 0x28 || op == 0x08 || op == 0x12 || op == 0x25 || op == 0x03) {
        uint32_t deliver = 0;
        int st = msc_exec_in(cdb, cdb_len, xfer, &deliver);
        msc_in_status = st;
        if (deliver == 0) {
            msc_queue_csw(tag, xfer, st ? 1 : 0);
            return;
        }
        /* data staged (small payload or first READ chunk) */
        msc_rd_active = 1;
        msc_rd_total = deliver;
        if (!msc_in_is_read) msc_rd_delivered = 0;
        return;
    }

    /* no-data commands */
    int st = 1;
    switch (op) {
    case 0x00: /* TEST UNIT READY */
        st = usbhost_msc_blocks ? 0 : 1;
        if (st) msc_set_sense(2, 4, 0);
        break;
    case 0x1B: /* START STOP UNIT */
    case 0x1E: /* PREVENT ALLOW MEDIUM REMOVAL */
    case 0x35: /* SYNCHRONIZE CACHE(10) */
    case 0x2F: /* VERIFY(10) */
        if (op == 0x35) fflush(usbhost_msc_f);
        st = 0;
        break;
    default:
        msc_set_sense(5, 0x20, 0);
        st = 1;
        break;
    }
    msc_queue_csw(tag, xfer, st ? 1 : 0);
}

/* Consume one WRITE data-phase chunk (guest-as-host OUT). Streams
 * into 512B sectors written to the image; queues CSW when the CBW
 * xfer_len has been received. Returns bytes consumed. */
static int msc_wr_consume(const uint8_t *buf, int len) {
    if (len <= 0 || msc_wr_remaining == 0) return 0;
    int want = len;
    if ((uint32_t)want > msc_wr_remaining) want = (int)msc_wr_remaining;
    int consumed = 0;
    while (consumed < want) {
        int room = 512 - msc_wr_buf_len;
        int take = want - consumed;
        if (take > room) take = room;
        memcpy(msc_wr_buf + msc_wr_buf_len, buf + consumed, (size_t)take);
        msc_wr_buf_len += take;
        consumed += take;
        if (msc_wr_buf_len == 512) {
            if (!msc_wr_error && usbhost_msc_f) {
                if (fseek(usbhost_msc_f, (long)msc_wr_file_off, SEEK_SET) == 0)
                    fwrite(msc_wr_buf, 1, 512, usbhost_msc_f);
                else
                    msc_wr_error = 1;
            }
            msc_wr_file_off += 512;
            msc_wr_buf_len = 0;
        }
    }
    msc_wr_remaining -= (uint32_t)consumed;
    if (msc_wr_remaining == 0) {
        if (msc_wr_buf_len > 0 && !msc_wr_error && usbhost_msc_f) {
            /* non-sector-multiple xfer: flush the partial tail */
            if (fseek(usbhost_msc_f, (long)msc_wr_file_off, SEEK_SET) == 0)
                fwrite(msc_wr_buf, 1, (size_t)msc_wr_buf_len, usbhost_msc_f);
            msc_wr_file_off += msc_wr_buf_len;
            msc_wr_buf_len = 0;
        }
        fflush(usbhost_msc_f);
        uint32_t tag = msc_wr_tag;
        int err = msc_wr_error;
        msc_wr_active = 0;
        msc_queue_csw(tag, 0, err ? 1 : 0);
    }
    return consumed;
}

/* Does the emulator-as-host have data to send on this OUT endpoint?
 * A real host NAKs OUT tokens it has nothing for; phantom-completing
 * armed OUT buffers makes device firmware (TinyUSB HID/MSC/audio
 * drivers) spin: arm -> instant complete -> xfer_cb -> re-arm.
 * CircuitPython (composite CDC+MSC+HID) wedged exactly this way on
 * its HID OUT EP4: the pump delivered 64B of DPRAM residue per loop,
 * filled the loopback queue, then completed with len 0 forever,
 * starving tud_task before the REPL ever ran. Host-originated OUT
 * data exists only for MSC BOT when -usb-msc opted in (guest-as-host
 * mode; the guest-as-device mode is pumped through the devhost fill
 * path instead); HID LED reports / audio are never generated by
 * this host model. Vendor classes keep the guest-as-host loopback
 * (echo personality). */
int usbhost_ep_out_pending(int epnum, int iface_class) {
    (void)epnum;
    if (iface_class == 0x03) return 0; /* HID host->device: no LED reports modelled */
    if (iface_class == 0x01) return 0; /* audio OUT: no host audio initiator */
    if (iface_class == 0x08) {
        if (usbhost_msc_mode == MSC_MODE_DEVHOST)
            return usbhost_msc_devhost_active(); /* pump fills via devhost path */
        return usbhost_msc_mode == MSC_MODE_GUEST_HOST && usbhost_msc_f != NULL;
    }
    return 1;
}

/* Generic endpoint data-source/sink used by the usb.c pump.
 * IN: fill buf from device (returns bytes, 0 = nothing ready).
 * OUT: consume bytes from host (guest). */
int usbhost_ep_in(int epnum, int iface_class, uint8_t *buf, int cap) {
    if (iface_class == 3) { /* HID interrupt IN: 8-byte boot reports */
        if (cap < 8) return 0;
        memset(buf, 0, 8);
        if (usbhost_held_key) {
            if (usbhost_hold_left > 0) { /* key still held: repeat press */
                buf[2] = usbhost_held_key;
                usbhost_hold_left--;
                return 8;
            }
            usbhost_held_key = 0; /* hold expired: release report */
            return 8;
        }
        if (usbhost_keys_pos < usbhost_keys_len) {
            uint8_t u = hid_ascii_to_usage(usbhost_keys[usbhost_keys_pos++]);
            if (u) {
                buf[2] = u;
                usbhost_held_key = u;
                usbhost_hold_left = USBHOST_KEY_HOLD_POLLS - 1;
                return 8;
            }
        }
        return 0;
    }
    if (iface_class == 8) { /* MSC bulk IN (guest-as-host servicing) */
        if (usbhost_msc_mode != MSC_MODE_GUEST_HOST) return 0;
        if (epnum != usbhost_msc_in_ep) return 0;
        if (!usbhost_msc_f) return 0;
        if (msc_rd_active && usbhost_msc_data_pos < usbhost_msc_data_len) {
            int n = usbhost_msc_data_len - usbhost_msc_data_pos;
            if (n > cap) n = cap;
            memcpy(buf, usbhost_msc_data + usbhost_msc_data_pos, (size_t)n);
            usbhost_msc_data_pos += n;
            msc_rd_delivered += (uint32_t)n;
            if (usbhost_msc_data_pos >= usbhost_msc_data_len) {
                if (msc_in_is_read && msc_rd_remaining > 0) {
                    if (msc_rd_refill() < 0) {
                        msc_rd_remaining = 0;
                        msc_in_status = 1;
                        msc_rd_active = 0;
                        msc_queue_csw(msc_cur_tag,
                                      msc_cur_xfer_len - msc_rd_delivered, 1);
                        return n;
                    }
                } else {
                    msc_rd_active = 0;
                    uint32_t residue = msc_cur_xfer_len > msc_rd_delivered
                        ? msc_cur_xfer_len - msc_rd_delivered : 0;
                    msc_queue_csw(msc_cur_tag, residue,
                                  msc_in_status ? 1 : 0);
                }
            }
            return n;
        }
        if (msc_csw_len > msc_csw_pos) {
            int n = msc_csw_len - msc_csw_pos;
            if (n > cap) n = cap;
            memcpy(buf, msc_csw + msc_csw_pos, (size_t)n);
            msc_csw_pos += n;
            if (msc_csw_pos >= msc_csw_len) msc_csw_len = msc_csw_pos = 0;
            return n;
        }
        return 0;
    }
    /* CDC comm interrupt-IN (serial state) and audio IN carry
     * device-originated data only; the loopback queue must never
     * inject stale bytes into them. */
    if (iface_class == 0x01 || iface_class == 0x02) return 0;
    /* opaque loopback for vendor/other classes */
    if (usbhost_q_len > 0) {
        int n = usbhost_q_len < cap ? usbhost_q_len : cap;
        memcpy(buf, usbhost_q, (size_t)n);
        memmove(usbhost_q, usbhost_q + n, (size_t)(usbhost_q_len - n));
        usbhost_q_len -= n;
        return n;
    }
    return 0;
}

/* Fragmented-CBW accumulator (guest-as-host): TinyUSB hosts send a
 * CBW in one 31B packet, but a host that arms smaller OUT packets
 * must still work. */
static uint8_t msc_cbw_accum[31];
static int msc_cbw_accum_len;

int usbhost_ep_out(int epnum, int iface_class, const uint8_t *buf, int len) {
    if (iface_class == 8) {
        if (usbhost_msc_mode != MSC_MODE_GUEST_HOST) return 0;
        if (epnum != usbhost_msc_out_ep) return 0;
        if (!usbhost_msc_f) return 0;
        if (msc_wr_active) return msc_wr_consume(buf, len);
        if (msc_cbw_accum_len > 0) {
            int room = 31 - msc_cbw_accum_len;
            int take = len < room ? len : room;
            memcpy(msc_cbw_accum + msc_cbw_accum_len, buf, (size_t)take);
            msc_cbw_accum_len += take;
            if (msc_cbw_accum_len >= 31) {
                msc_cbw_accum_len = 0;
                msc_handle_cbw(msc_cbw_accum, 31);
                return take;
            }
            return take;
        }
        if (len >= 4 && memcmp(buf, "USBC", 4) == 0) {
            if (len >= 31) {
                msc_handle_cbw(buf, len);
                return 31;
            }
            /* fragmented CBW start */
            memcpy(msc_cbw_accum, buf, (size_t)len);
            msc_cbw_accum_len = len;
            return len;
        }
        /* Not a CBW and no WRITE phase expecting data: NAK (return 0).
         * Completing phantom OUT buffers with DPRAM residue (the old
         * behaviour) livelocks guest-as-device MSC drivers. */
        return 0;
    }
    if (usbhost_q_len + len <= USBHOST_QUEUE) {
        memcpy(usbhost_q + usbhost_q_len, buf, (size_t)len);
        usbhost_q_len += len;
        return len;
    }
    return 0;
}

/* ===================================================================
 * Devhost mode: emulator-as-host BOT initiation at a guest MSC
 * device (guest-as-device, e.g. CircuitPython). The usb.c pump
 * moves DPRAM buffers; this state machine decides their contents.
 *
 * Sequence (read mode):  INQUIRY -> TEST UNIT READY ->
 *   READ CAPACITY(10) -> READ(10) x dev_blocks (1 block/op) -> done.
 * Sequence (write mode): same preamble -> WRITE(10) x image_blocks
 *   (capped at dev_blocks) -> SYNCHRONIZE CACHE(10) ->
 *   READ(10) read-back of the written blocks into the image -> done.
 * A failed CSW (except TUR, which gets REQUEST SENSE + one retry)
 * aborts the sequence and is logged; the image is left as-is.
 * =================================================================== */
static const char *dh_phase_name(int ph) {
    switch (ph) {
    case DH_PH_INQUIRY: return "INQUIRY";
    case DH_PH_TUR: return "TUR";
    case DH_PH_RSENSE: return "REQ_SENSE";
    case DH_PH_READCAP: return "READCAP";
    case DH_PH_WRITE: return "WRITE";
    case DH_PH_SYNC: return "SYNC";
    case DH_PH_READ: return "READ";
    default: return "?";
    }
}

/* Build the CDB/xfer for the current dh_phase (dh_cur_lba for
 * READ/WRITE). Sets dh_state = DH_ST_CBW. */
static void dh_build_current(void) {
    memset(dh_cdb, 0, sizeof(dh_cdb));
    dh_cdb_len = 6;
    dh_cur_xfer = 0;
    dh_cur_dir_in = 0;
    dh_data_total = 0;
    dh_data_pos = 0;
    switch (dh_phase) {
    case DH_PH_INQUIRY:
        dh_cdb[0] = 0x12; dh_cdb[4] = 36;
        dh_cur_xfer = 36; dh_cur_dir_in = 1;
        dh_data_total = 36;
        memset(dh_data, 0, sizeof(dh_data));
        break;
    case DH_PH_TUR:
        dh_cdb[0] = 0x00;
        break;
    case DH_PH_RSENSE:
        dh_cdb[0] = 0x03; dh_cdb[4] = 18;
        dh_cur_xfer = 18; dh_cur_dir_in = 1;
        dh_data_total = 18;
        break;
    case DH_PH_READCAP:
        dh_cdb[0] = 0x25; dh_cdb_len = 10;
        dh_cur_xfer = 8; dh_cur_dir_in = 1;
        dh_data_total = 8;
        break;
    case DH_PH_WRITE: {
        dh_cdb[0] = 0x2A; dh_cdb_len = 10;
        dh_cdb[2] = (uint8_t)(dh_cur_lba >> 24);
        dh_cdb[3] = (uint8_t)(dh_cur_lba >> 16);
        dh_cdb[4] = (uint8_t)(dh_cur_lba >> 8);
        dh_cdb[5] = (uint8_t)dh_cur_lba;
        dh_cdb[7] = 0; dh_cdb[8] = 1; /* 1 block */
        dh_cur_xfer = 512; dh_cur_dir_in = 0;
        /* load the sector from the image (zero-pad a short tail) */
        memset(dh_data, 0, sizeof(dh_data));
        if (dh_f && fseek(dh_f, (long)dh_cur_lba * 512, SEEK_SET) == 0)
            (void)fread(dh_data, 1, sizeof(dh_data), dh_f);
        dh_data_total = 512;
        break;
    }
    case DH_PH_SYNC:
        dh_cdb[0] = 0x35; dh_cdb_len = 10;
        break;
    case DH_PH_READ:
        dh_cdb[0] = 0x28; dh_cdb_len = 10;
        dh_cdb[2] = (uint8_t)(dh_cur_lba >> 24);
        dh_cdb[3] = (uint8_t)(dh_cur_lba >> 16);
        dh_cdb[4] = (uint8_t)(dh_cur_lba >> 8);
        dh_cdb[5] = (uint8_t)dh_cur_lba;
        dh_cdb[7] = 0; dh_cdb[8] = 1;
        dh_cur_xfer = 512; dh_cur_dir_in = 1;
        dh_data_total = 512;
        memset(dh_data, 0, sizeof(dh_data));
        break;
    default:
        break;
    }
    dh_cur_tag = dh_tag_next++;
    if (dh_tag_next == 0) dh_tag_next = 1;
    dh_state = DH_ST_CBW;
    MSC_LOG("DH op=%s tag=%u lba=%u xfer=%u dir=%s (write_mode=%d) cdb=%02x %02x %02x %02x %02x %02x %02x %02x %02x %02x\n",
            dh_phase_name(dh_phase), dh_cur_tag, dh_cur_lba,
            dh_cur_xfer, dh_cur_dir_in ? "IN" : "OUT", dh_write_mode,
            dh_cdb[0], dh_cdb[1], dh_cdb[2], dh_cdb[3], dh_cdb[4],
            dh_cdb[5], dh_cdb[6], dh_cdb[7], dh_cdb[8], dh_cdb[9]);
}

static void dh_finish(int error) {
    dh_phase = error ? DH_PH_ERROR : DH_PH_DONE;
    dh_error = error;
    dh_done = 1;
    dh_state = DH_ST_CBW;
    if (dh_f) fflush(dh_f);
    MSC_LOG("DH DONE error=%d ops=%u sectors_rw=%u dev_blocks=%u "
            "image_blocks=%u write_total=%u read_total=%u\n",
            error, dh_ops_done, dh_sectors_rw, dh_dev_blocks,
            dh_image_blocks, dh_write_total, dh_read_total);
    fprintf(stderr,
            "[USB-MSC-HOST] %s ops=%u sectors=%u dev_blocks=%u "
            "image_blocks=%u\n",
            error ? "FAILED" : "done", dh_ops_done, dh_sectors_rw,
            dh_dev_blocks, dh_image_blocks);
    fflush(stderr);
}

/* Advance after a CSW: apply data-phase side effects, pick the
 * next op (and build it). */
static void dh_advance_after_csw(uint8_t status) {
    dh_ops_done++;
    int ph = dh_phase;
    if (status != 0) {
        MSC_LOG("DH %s FAILED status=%u tag=%u lba=%u\n",
                dh_phase_name(ph), status, dh_cur_tag, dh_cur_lba);
        if (ph == DH_PH_SYNC) {
            /* CP's TinyUSB MSC device does not implement SYNCHRONIZE
             * CACHE (0x35) and returns CHECK CONDITION (verified live,
             * tag 2053). Cache sync is best-effort for a BOT host:
             * warn and continue to the read-back phase. */
            MSC_LOG("DH SYNC unsupported by guest (non-fatal, continuing)\n");
            dh_phase = DH_PH_SYNC;
            /* fall through to the success transition below */
            status = 0;
        } else if (ph == DH_PH_TUR && !dh_tur_retried) {
            dh_tur_retried = 1;
            dh_phase = DH_PH_RSENSE;
            dh_build_current();
            return;
        }
        if (status != 0) { /* SYNC failure was forgiven above */
            dh_finish(1);
            return;
        }
    }
    switch (ph) {
    case DH_PH_INQUIRY:
        /* dh_data holds the INQUIRY payload; log vendor/product */
        MSC_LOG("DH INQUIRY: type=0x%02x vendor='%.8s' product='%.16s'\n",
                dh_data[0], (char *)dh_data + 8, (char *)dh_data + 16);
        dh_phase = DH_PH_TUR;
        break;
    case DH_PH_RSENSE:
        MSC_LOG("DH REQUEST SENSE: key=0x%02x asc=0x%02x\n",
                dh_data_total > 2 ? dh_data[2] : 0,
                dh_data_total > 12 ? dh_data[12] : 0);
        dh_phase = DH_PH_TUR; /* one retry */
        break;
    case DH_PH_TUR:
        dh_phase = DH_PH_READCAP;
        break;
    case DH_PH_READCAP: {
        uint32_t last = rd_be32(dh_data);
        dh_dev_blocks = last + 1;
        dh_dev_blocksize = rd_be32(dh_data + 4);
        MSC_LOG("DH READCAP: dev_blocks=%u blocksize=%u\n",
                dh_dev_blocks, dh_dev_blocksize);
        if (dh_dev_blocksize != 512 || dh_dev_blocks == 0) {
            MSC_LOG("DH unsupported blocksize/blocks\n");
            dh_finish(1);
            return;
        }
        dh_cur_lba = 0;
        if (dh_write_mode) {
            dh_write_total = dh_image_blocks < dh_dev_blocks
                ? dh_image_blocks : dh_dev_blocks;
            dh_read_total = dh_write_total; /* read-back bound */
            dh_cur_is_writeback = 0;
            if (dh_write_total == 0) { dh_finish(1); return; }
            dh_phase = DH_PH_WRITE;
        } else {
            dh_read_total = dh_dev_blocks;
            dh_cur_is_writeback = 0;
            /* size the image file to the device volume */
            if (dh_f) {
                uint64_t total = (uint64_t)dh_dev_blocks * 512u;
                if (fseek(dh_f, (long)(total - 1), SEEK_SET) == 0) {
                    fputc(0, dh_f);
                    fflush(dh_f);
                }
                dh_image_blocks = dh_dev_blocks;
                rewind(dh_f);
            }
            dh_phase = DH_PH_READ;
        }
        break;
    }
    case DH_PH_WRITE:
        dh_sectors_rw++;
        dh_cur_lba++;
        if (dh_cur_lba >= dh_write_total) dh_phase = DH_PH_SYNC;
        break;
    case DH_PH_SYNC:
        dh_cur_lba = 0;
        dh_cur_is_writeback = 1;
        dh_phase = DH_PH_READ;
        if (dh_read_total == 0) { dh_finish(0); return; }
        break;
    case DH_PH_READ:
        dh_sectors_rw++;
        dh_cur_lba++;
        if (dh_cur_lba >= dh_read_total) { dh_finish(0); return; }
        break;
    default:
        dh_finish(1);
        return;
    }
    dh_build_current();
}

int usbhost_msc_devhost_out_fill(int epnum, uint8_t *buf, int cap) {
    if (!usbhost_msc_devhost_active()) return -1;
    if (epnum != usbhost_msc_out_ep) return -1;
    if (dh_done) return -1;
    if (!dh_started) {
        if (dh_delay_steps > 0) { dh_delay_steps--; return -1; }
        dh_started = 1;
        dh_phase = DH_PH_INQUIRY;
        dh_build_current();
    }
    if (dh_state == DH_ST_CBW) {
        if (cap < 31) return -1;
        memset(buf, 0, 31);
        usbhost_store32le(buf + 0, 0x43425355u); /* "USBC" */
        usbhost_store32le(buf + 4, dh_cur_tag);
        usbhost_store32le(buf + 8, dh_cur_xfer);
        buf[12] = dh_cur_dir_in ? 0x80 : 0x00;
        buf[13] = 0; /* LUN 0 */
        buf[14] = (uint8_t)dh_cdb_len;
        memcpy(buf + 15, dh_cdb, (size_t)dh_cdb_len);
        if (dh_cur_dir_in)
            dh_state = dh_cur_xfer ? DH_ST_DATA_IN : DH_ST_CSW;
        else
            dh_state = dh_cur_xfer ? DH_ST_DATA_OUT : DH_ST_CSW;
        return 31;
    }
    if (dh_state == DH_ST_DATA_OUT) {
        if (dh_data_pos >= dh_data_total) { dh_state = DH_ST_CSW; return -1; }
        int n = (int)(dh_data_total - dh_data_pos);
        if (n > cap) n = cap;
        memcpy(buf, dh_data + dh_data_pos, (size_t)n);
        dh_data_pos += (uint32_t)n;
        if (dh_data_pos >= dh_data_total) dh_state = DH_ST_CSW;
        return n;
    }
    return -1; /* waiting for IN data/CSW */
}

int usbhost_msc_devhost_in_pickup(int epnum, const uint8_t *buf, int len) {
    if (!usbhost_msc_devhost_active()) return -1;
    if (epnum != usbhost_msc_in_ep) return -1;
    if (dh_done) return len; /* drain stray packets after completion */
    if (dh_state == DH_ST_DATA_IN) {
        if (len == 0) return 0; /* ZLP mid-data: consume, keep waiting */
        if (len == 13 && memcmp(buf, "USBS", 4) == 0) {
            /* CSW arrived before the full data phase (short transfer,
             * e.g. device chunking): handle as the CSW it is. */
            uint32_t tag = (uint32_t)buf[4] | ((uint32_t)buf[5] << 8) |
                           ((uint32_t)buf[6] << 16) | ((uint32_t)buf[7] << 24);
            uint32_t residue = (uint32_t)buf[8] | ((uint32_t)buf[9] << 8) |
                               ((uint32_t)buf[10] << 16) | ((uint32_t)buf[11] << 24);
            MSC_LOG("DH short-data CSW pos=%u/%u tag=%u residue=%u status=%u\n",
                    dh_data_pos, dh_data_total, tag, residue, buf[12]);
            if (tag != dh_cur_tag) { dh_finish(1); return len; }
            dh_state = DH_ST_CSW;
            /* re-enter CSW handling below by falling through */
            dh_state = DH_ST_CSW;
            /* fallthrough to CSW processing */
            goto dh_csw;
        }
        MSC_LOG("DH data-in packet len=%d pos=%u/%u phase=%s\n",
                len, dh_data_pos, dh_data_total, dh_phase_name(dh_phase));
        uint32_t room = dh_data_total - dh_data_pos;
        uint32_t take = (uint32_t)len < room ? (uint32_t)len : room;
        if (take) memcpy(dh_data + dh_data_pos, buf, take);
        dh_data_pos += take;
        if (dh_data_pos >= dh_data_total) {
            if (dh_phase == DH_PH_READ && dh_f) {
                /* commit this sector to the image */
                if (fseek(dh_f, (long)dh_cur_lba * 512, SEEK_SET) == 0)
                    fwrite(dh_data, 1, 512, dh_f);
                fflush(dh_f);
            }
            dh_state = DH_ST_CSW;
        }
        return len;
    }
dh_csw:
    if (dh_state == DH_ST_CSW) {
        if (len == 0) return 0;
        if (len < 13) {
            MSC_LOG("DH short CSW packet len=%d tag_expected=%u\n",
                    len, dh_cur_tag);
            dh_finish(1);
            return len;
        }
        uint32_t sig = (uint32_t)buf[0] | ((uint32_t)buf[1] << 8) |
                       ((uint32_t)buf[2] << 16) | ((uint32_t)buf[3] << 24);
        uint32_t tag = (uint32_t)buf[4] | ((uint32_t)buf[5] << 8) |
                       ((uint32_t)buf[6] << 16) | ((uint32_t)buf[7] << 24);
        uint32_t residue = (uint32_t)buf[8] | ((uint32_t)buf[9] << 8) |
                           ((uint32_t)buf[10] << 16) | ((uint32_t)buf[11] << 24);
        uint8_t status = buf[12];
        MSC_LOG("DH CSW sig=%08x tag=%u (exp %u) residue=%u status=%u\n",
                sig, tag, dh_cur_tag, residue, status);
        if (sig != 0x53425355u /* "USBS" CSW signature */ || tag != dh_cur_tag) {
            MSC_LOG("DH CSW mismatch -- aborting sequence\n");
            dh_finish(1);
            return len;
        }
        dh_advance_after_csw(status);
        return len;
    }
    /* IN packet while expecting OUT: consume & discard (desync
     * guard -- a real device never does this mid-sequence). */
    MSC_LOG("DH stray IN packet len=%d in state=%d phase=%s\n",
            len, dh_state, dh_phase_name(dh_phase));
    return len;
}
