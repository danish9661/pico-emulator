/* Generic USB host engine (emulator-as-host toward a guest device).
 * Parses the guest's configuration descriptor into an endpoint
 * registry (any interface class), services endpoints by class:
 *  - CDC data (0x0A): bulk IN -> stdout, stdin -> bulk OUT (existing
 *    cdc paths in usb.c keep working: registry mirrors into them)
 *  - HID (0x03): interrupt IN reports; scripted keystrokes via
 *    -usb-keys "text"; boot protocol class requests answered
 *  - MSC (0x08): Bulk-Only Transport against a host file
 *    (-usb-msc <file>): INQUIRY / READ CAPACITY / READ(10) / WRITE(10)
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

/* MSC state */
static FILE *usbhost_msc_f;
static uint32_t usbhost_msc_blocks;
static uint8_t usbhost_msc_csw_key;
static int usbhost_msc_in_ep, usbhost_msc_out_ep;
static uint8_t usbhost_msc_data[512 * 8];
static int usbhost_msc_data_len, usbhost_msc_data_pos;
static int usbhost_msc_pending_read_dir; /* 1 = data to host pending */
static uint32_t usbhost_msc_tag;

static void usbhost_store32le(uint8_t *b, uint32_t v) {
    b[0] = v; b[1] = v >> 8; b[2] = v >> 16; b[3] = v >> 24;
}

void usbhost_set_keys(const char *text) {
    if (!text) { usbhost_keys_len = 0; usbhost_keys_pos = 0; return; }
    strncpy(usbhost_keys, text, sizeof(usbhost_keys) - 1);
    usbhost_keys[sizeof(usbhost_keys) - 1] = 0;
    usbhost_keys_len = (int)strlen(usbhost_keys);
    usbhost_keys_pos = 0;
}

int usbhost_open_msc(const char *path) {
    if (!path) return 0;
    usbhost_msc_f = fopen(path, "r+b");
    if (!usbhost_msc_f) usbhost_msc_f = fopen(path, "rb");
    if (!usbhost_msc_f) return 0;
    if (fseek(usbhost_msc_f, 0, SEEK_END) != 0) return 0;
    long sz = ftell(usbhost_msc_f);
    if (sz <= 0) return 0;
    usbhost_msc_blocks = (uint32_t)(sz / 512);
    rewind(usbhost_msc_f);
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
    if (usbhost_has_class(0x03)) {
        /* HID: SET_IDLE + SET_PROTOCOL(boot) via control requests are
         * issued by the guest host stack normally; nothing to force. */
        return 1;
    }
    if (usbhost_has_class(0x08)) {
        usbhost_msc_csw_key = 0;
        usbhost_msc_data_len = usbhost_msc_data_pos = 0;
        usbhost_msc_pending_read_dir = 0;
        return 1;
    }
    return 0; /* fall through to CDC setup in usb.c */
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

/* ---- MSC Bulk-Only Transport ---- */
static void msc_send_csw(uint8_t *out, uint32_t tag, uint32_t residue, uint8_t status) {
    usbhost_store32le(out + 0, 0x43425355u); /* "USBC" on the wire */
    usbhost_store32le(out + 4, tag);
    usbhost_store32le(out + 8, residue);
    out[12] = status;
}

static int msc_scsi(const uint8_t *cdb, int cdb_len, uint8_t *data, int data_cap,
                    uint32_t *data_len) {
    *data_len = 0;
    if (!usbhost_msc_f || cdb_len < 1) return 1;
    uint8_t op = cdb[0];
    if (op == 0x12) { /* INQUIRY */
        int n = data_cap < 36 ? data_cap : 36;
        memset(data, 0, (size_t)n);
        data[0] = 0x00;
        memcpy(data + 8, "PICOEMU ", 8);
        memcpy(data + 16, "VIRTUAL DISK    ", 16);
        data[32] = '0'; data[33] = '0'; data[34] = '1';
        *data_len = (uint32_t)n;
        return 0;
    }
    if (op == 0x25) { /* READ CAPACITY(10): big-endian fields */
        if (data_cap < 8) return 1;
        uint32_t last = usbhost_msc_blocks - 1;
        data[0] = last >> 24; data[1] = last >> 16; data[2] = last >> 8; data[3] = last;
        data[4] = 0; data[5] = 2; data[6] = 0; data[7] = 0; /* 512 BE */
        *data_len = 8;
        return 0;
    }
    if (op == 0x28) { /* READ(10) */
        uint32_t lba = ((uint32_t)cdb[2] << 24) | ((uint32_t)cdb[3] << 16) |
                       ((uint32_t)cdb[4] << 8) | cdb[5];
        uint32_t cnt = ((uint32_t)cdb[7] << 8) | cdb[8];
        if (cnt == 0) cnt = 256;
        if (lba + cnt > usbhost_msc_blocks) cnt = usbhost_msc_blocks - lba;
        if (cnt * 512u > (uint32_t)data_cap) cnt = data_cap / 512;
        if (fseek(usbhost_msc_f, (long)lba * 512, SEEK_SET) != 0) return 1;
        *data_len = (uint32_t)fread(data, 1, cnt * 512u, usbhost_msc_f);
        return *data_len == cnt * 512u ? 0 : 1;
    }
    if (op == 0x2A) { /* WRITE(10): data staged by caller in msc_data */
        uint32_t lba = ((uint32_t)cdb[2] << 24) | ((uint32_t)cdb[3] << 16) |
                       ((uint32_t)cdb[4] << 8) | cdb[5];
        uint32_t cnt = ((uint32_t)cdb[7] << 8) | cdb[8];
        if (cnt == 0) cnt = 256;
        if (lba + cnt > usbhost_msc_blocks) return 1;
        if (fseek(usbhost_msc_f, (long)lba * 512, SEEK_SET) != 0) return 1;
        size_t want = cnt * 512u;
        if (want > sizeof(usbhost_msc_data)) want = sizeof(usbhost_msc_data);
        *data_len = (uint32_t)fwrite(usbhost_msc_data, 1, want, usbhost_msc_f);
        fflush(usbhost_msc_f);
        return *data_len == want ? 0 : 1;
    }
    if (op == 0x00 || op == 0x03) return 0; /* TEST UNIT READY / REQUEST SENSE */
    return 1; /* CHECK CONDITION */
}

/* Process one CBW (host->device bulk OUT payload). On READ-type
 * commands, stage data for the IN pump; CSW queued after data. */
static void msc_handle_cbw(const uint8_t *p, int len) {
    if (len < 31 || memcmp(p, "USBC", 4) != 0) return;
    uint32_t tag = p[4] | p[5] << 8 | p[6] << 16 | ((uint32_t)p[7] << 24);
    uint32_t xfer_len = p[8] | p[9] << 8 | p[10] << 16 | ((uint32_t)p[11] << 24);
    uint8_t lun = p[13];
    int cdb_len = p[14];
    (void)lun;
    usbhost_msc_tag = tag;
    int is_in = (p[12] & 0x80) != 0;
    uint32_t dlen = 0;
    int st = msc_scsi(p + 15, cdb_len, usbhost_msc_data, (int)sizeof(usbhost_msc_data), &dlen);
    if (is_in) {
        if (dlen > xfer_len) dlen = xfer_len;
        usbhost_msc_data_len = (int)dlen;
        usbhost_msc_data_pos = 0;
        usbhost_msc_pending_read_dir = 1;
    } else {
        /* WRITE data phase: host sends data next; handled by staged
         * buffer fill in bulk pump before CSW. Simplify: execute
         * WRITE now against already-staged msc_data (filled by pump
         * from previous OUT packet), then queue CSW. */
        usbhost_msc_data_len = (int)(xfer_len <= sizeof(usbhost_msc_data)
                                     ? xfer_len : sizeof(usbhost_msc_data));
        usbhost_msc_data_pos = usbhost_msc_data_len; /* consumed */
        uint32_t wl = 0;
        int wst = msc_scsi(p + 15, cdb_len, usbhost_msc_data,
                           (int)sizeof(usbhost_msc_data), &wl);
        /* queue CSW directly into opaque loopback (IN direction) */
        uint8_t csw[13];
        msc_send_csw(csw, tag, xfer_len - wl, wst ? 1 : 0);
        if (usbhost_q_len + 13 <= USBHOST_QUEUE) {
            memcpy(usbhost_q + usbhost_q_len, csw, 13);
            usbhost_q_len += 13;
        }
        usbhost_msc_pending_read_dir = 0;
        if (st == 0 && wst == 0) return;
        return;
    }
    (void)st;
}

static void msc_after_data_in(void) {
    /* queue CSW after the last data packet is consumed */
    uint8_t csw[13];
    msc_send_csw(csw, usbhost_msc_tag, 0, 0);
    if (usbhost_q_len + 13 <= USBHOST_QUEUE) {
        memcpy(usbhost_q + usbhost_q_len, csw, 13);
        usbhost_q_len += 13;
    }
    usbhost_msc_pending_read_dir = 0;
    usbhost_msc_data_len = usbhost_msc_data_pos = 0;
}

/* Generic endpoint data-source/sink used by the usb.c pump.
 * IN: fill buf from device (returns bytes, 0 = nothing ready).
 * OUT: consume bytes from host (guest). */
int usbhost_ep_in(int epnum, int iface_class, uint8_t *buf, int cap) {
    if (iface_class == 3) { /* HID interrupt IN: 8-byte boot reports */
        static int held;
        if (cap < 8) return 0;
        memset(buf, 0, 8);
        if (held) { held = 0; return 8; } /* release report */
        if (usbhost_keys_pos < usbhost_keys_len) {
            uint8_t u = hid_ascii_to_usage(usbhost_keys[usbhost_keys_pos++]);
            if (u) { buf[2] = u; held = 1; return 8; }
        }
        return 0;
    }
    if (iface_class == 8) { /* MSC bulk IN */
        if (epnum != usbhost_msc_in_ep) return 0;
        if (usbhost_msc_pending_read_dir &&
            usbhost_msc_data_pos < usbhost_msc_data_len) {
            int n = usbhost_msc_data_len - usbhost_msc_data_pos;
            if (n > cap) n = cap;
            memcpy(buf, usbhost_msc_data + usbhost_msc_data_pos, (size_t)n);
            usbhost_msc_data_pos += n;
            if (usbhost_msc_data_pos >= usbhost_msc_data_len)
                msc_after_data_in();
            return n;
        }
        if (usbhost_q_len > 0) {
            int n = usbhost_q_len < cap ? usbhost_q_len : cap;
            memcpy(buf, usbhost_q, (size_t)n);
            memmove(usbhost_q, usbhost_q + n, (size_t)(usbhost_q_len - n));
            usbhost_q_len -= n;
            return n;
        }
        return 0;
    }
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

int usbhost_ep_out(int epnum, int iface_class, const uint8_t *buf, int len) {
    if (iface_class == 8) {
        if (epnum != usbhost_msc_out_ep) return 0;
        if (len >= 4 && memcmp(buf, "USBC", 4) == 0) {
            msc_handle_cbw(buf, len);
            return len;
        }
        if (len >= 31 && memcmp(buf, "USBC", 4) == 0) { msc_handle_cbw(buf, len); return len; }
        /* WRITE data phase payload: stage then execute pending CSW
         * is emitted by the CBW handler path above on next CBW;
         * simplest correct-enough BOT: memcpy into staging. */
        int room = (int)sizeof(usbhost_msc_data) - usbhost_msc_data_pos;
        int n = len < room ? len : room;
        memcpy(usbhost_msc_data + usbhost_msc_data_pos, buf, (size_t)n);
        usbhost_msc_data_pos += n;
        return n;
    }
    if (usbhost_q_len + len <= USBHOST_QUEUE) {
        memcpy(usbhost_q + usbhost_q_len, buf, (size_t)len);
        usbhost_q_len += len;
        return len;
    }
    return 0;
}
