/*
 * SDD SPI-mirror device: observes MOSI and injects MISO for the
 * OpenHW-studio runner (MAX7219/SD-card cells).
 *
 * A virtual SPI slave: every transfer's MOSI byte is pushed into a
 * pollable ring, and the MISO reply comes from a JS-filled inject
 * queue (open-bus 0xFF when empty — same idle as the SD card model).
 * CS assert/deassert frame the ring. The simulator UI owns the actual
 * component models; this device is purely the electrical
 * termination + observer.
 *
 * Ring entry encoding (uint16_t):
 *   0x100 | spi   CS assert on bus spi (selected)
 *   0x200 | spi   CS deassert on bus spi
 *   0x00..0xFF    MOSI data byte
 *
 * NOTE: the PL022 model holds a single device slot per bus (last
 * attach wins), so a spimirror replaces any sdcard/emmc on that bus.
 * Overflow: drop-oldest + sticky drop counter (diagnostics).
 *
 * Usage:
 *   spimirror:spi=0
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "sdd.h"

#ifdef __EMSCRIPTEN__
#include <emscripten/emscripten.h>
/* Synchronous JS exchange hook: returns the MISO byte for this clock
 * (0..255) or -1 when no JS model is registered, letting the runner's
 * bridge models answer full-duplex protocols (MFRC522/SD/MCP3008)
 * in the same byte the guest clocks — the post-hoc ring drain is one
 * byte late for simultaneous-exchange models. The runner installs
 * globalThis.__picoemuSpiXfer = (mosi, byteIndex) => byte|null. */
EM_JS(int, picoemu_spimirror_js_xfer, (int mosi, int idx), {
    var fn = globalThis.__picoemuSpiXfer;
    if (typeof fn !== 'function') return -1;
    var r = fn(mosi & 0xff, idx);
    return (typeof r === 'number' && isFinite(r)) ? (r & 0xff) : -1;
});
static int spimirror_js_xfer(uint8_t mosi, int idx) {
    return picoemu_spimirror_js_xfer((int)mosi, idx);
}
#else
static int spimirror_js_xfer(uint8_t mosi, int idx) { (void)mosi; (void)idx; return -1; }
#endif

#define SPIMIRROR_RING_BITS  12
#define SPIMIRROR_RING_SIZE  (1u << SPIMIRROR_RING_BITS)
#define SPIMIRROR_RING_MASK  (SPIMIRROR_RING_SIZE - 1u)

#define SPIMIRROR_EVT_CS_ASSERT(spi)   (0x0100u | ((uint16_t)(spi) & 1u))
#define SPIMIRROR_EVT_CS_DEASSERT(spi) (0x0200u | ((uint16_t)(spi) & 1u))

#define SPIMIRROR_INJECT_SIZE 256

static uint16_t spimirror_ring[SPIMIRROR_RING_SIZE];
static uint32_t spimirror_head = 0;
static uint32_t spimirror_tail = 0;
static uint32_t spimirror_drops = 0;

static uint8_t spimirror_inject[SPIMIRROR_INJECT_SIZE];
static uint32_t spimirror_inj_head = 0;
static uint32_t spimirror_inj_tail = 0;

static int spimirror_last_cs[2] = { -1, -1 };

static void spimirror_push(uint16_t entry) {
    spimirror_ring[spimirror_head & SPIMIRROR_RING_MASK] = entry;
    spimirror_head++;
    if (spimirror_head - spimirror_tail > SPIMIRROR_RING_SIZE) {
        spimirror_tail = spimirror_head - SPIMIRROR_RING_SIZE;
        spimirror_drops++;
    }
}

/* --- device callbacks --- */

typedef struct {
    int spi_bus;
} sdd_spimirror_devctx_t;

static int spimirror_frame_idx = 0;

/* Firmware-provenance byte reversal (browser-pack SPI driver bit-
 * reverses MOSI in software). OFF by default: the mirror is
 * byte-verbatim. The runner enables it ONLY from explicit firmware
 * provenance metadata (compile source == browser pack) via
 * picoemu_spimirror_set_byte_reverse(); never heuristically, never
 * globally. Cleared by spimirror_reset() on every firmware load. */
static int spimirror_byte_reverse = 0;
static uint8_t spimirror_rev8(uint8_t v) {
    v = (uint8_t)(((v & 0x55u) << 1) | ((v >> 1) & 0x55u));
    v = (uint8_t)(((v & 0x33u) << 2) | ((v >> 2) & 0x33u));
    v = (uint8_t)((v << 4) | (v >> 4));
    return v;
}
void picoemu_spimirror_set_byte_reverse(int en) { spimirror_byte_reverse = en ? 1 : 0; }
int picoemu_spimirror_byte_reverse(void) { return spimirror_byte_reverse; }

static uint8_t spimirror_spi_xfer(void *ctx, uint8_t mosi) {
    (void)ctx;
    uint8_t m = spimirror_byte_reverse ? spimirror_rev8(mosi) : mosi;
    spimirror_push((uint16_t)m);
    /* Synchronous JS model answer for THIS byte (when registered). The
     * ring entry above remains the observer/protocol-lane record; the
     * runner must not re-exchange drained bytes when the hook is live
     * (it checks its own registration flag). */
    int jr = spimirror_js_xfer(m, spimirror_frame_idx++);
    uint8_t miso;
    if (jr >= 0) miso = (uint8_t)jr;
    else if (spimirror_inj_tail != spimirror_inj_head) {
        miso = spimirror_inject[spimirror_inj_tail %
                                SPIMIRROR_INJECT_SIZE];
        spimirror_inj_tail++;
    } else miso = 0xFF;  /* idle bus pulls high (matches sdcard model) */
    return spimirror_byte_reverse ? spimirror_rev8(miso) : miso;
}

static void spimirror_spi_cs(void *ctx, int cs_active) {
    sdd_spimirror_devctx_t *d = (sdd_spimirror_devctx_t *)ctx;
    if (!d || d->spi_bus < 0 || d->spi_bus > 1) return;
    if (spimirror_last_cs[d->spi_bus] == (cs_active ? 1 : 0)) return;
    spimirror_last_cs[d->spi_bus] = cs_active ? 1 : 0;
    if (cs_active) spimirror_frame_idx = 0;
    spimirror_push(cs_active ? SPIMIRROR_EVT_CS_ASSERT(d->spi_bus)
                             : SPIMIRROR_EVT_CS_DEASSERT(d->spi_bus));
}

spi_device_cs_fn sdd_spimirror_cs_fn(void) { return spimirror_spi_cs; }

static void spimirror_cleanup(void *ctx) {
    free(ctx);
}

/* --- JS polling API (exported) --- */

void spimirror_reset(void) {
    spimirror_head = spimirror_tail = spimirror_drops = 0;
    spimirror_inj_head = spimirror_inj_tail = 0;
    spimirror_last_cs[0] = spimirror_last_cs[1] = -1;
    spimirror_frame_idx = 0;
    spimirror_byte_reverse = 0; /* provenance is per-firmware-load */
}

int picoemu_spimirror_pending(void) {
    return (int)(spimirror_head - spimirror_tail);
}

int picoemu_spimirror_drops(void) {
    return (int)spimirror_drops;
}

int picoemu_spimirror_pop(uint16_t *out, int max) {
    int n = 0;
    if (!out || max <= 0) return 0;
    while (n < max && spimirror_tail != spimirror_head) {
        out[n++] = spimirror_ring[spimirror_tail & SPIMIRROR_RING_MASK];
        spimirror_tail++;
    }
    return n;
}

/* Queue MISO reply bytes for future transfers. Returns queued count. */
int picoemu_spimirror_inject(const uint8_t *data, int len) {
    int n = 0;
    if (!data || len <= 0) return 0;
    while (n < len &&
           spimirror_inj_head - spimirror_inj_tail < SPIMIRROR_INJECT_SIZE) {
        spimirror_inject[spimirror_inj_head % SPIMIRROR_INJECT_SIZE] = data[n];
        spimirror_inj_head++;
        n++;
    }
    return n;
}

/* --- factory --- */

int sdd_create_spimirror(int spi_bus) {
    if (spi_bus < 0 || spi_bus > 1) {
        fprintf(stderr, "[SDD] spimirror needs spi=0|1\n");
        return -1;
    }
    sdd_spimirror_devctx_t *state =
        (sdd_spimirror_devctx_t *)calloc(1, sizeof(sdd_spimirror_devctx_t));
    if (!state) return -1;
    state->spi_bus = spi_bus;

    sdd_device_t dev;
    memset(&dev, 0, sizeof(dev));
    strncpy(dev.name, "spimirror", SDD_NAME_LEN - 1);
    dev.i2c_bus = -1;
    dev.i2c_addr = -1;
    dev.spi_bus = spi_bus;
    dev.spi_xfer = spimirror_spi_xfer;
    dev.spi_cs = spimirror_spi_cs;
    dev.cleanup = spimirror_cleanup;
    dev.ctx = state;

    int idx = sdd_register(&dev);
    if (idx < 0) {
        free(state);
        return -1;
    }
    fprintf(stderr, "[SDD] spimirror on SPI%d (ring shared)\n", spi_bus);
    return idx;
}
