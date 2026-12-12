/*
 * SDD JS-mirror device: ACKs its addresses and mirrors every transaction
 * into a JS-pollable ring for the OpenHW-studio runner.
 *
 * A virtual I2C slave that ACKs its address and mirrors every transaction
 * into a pollable ring buffer for the JS host, instead of modelling any
 * real chip. The simulator UI owns the actual component models (displays,
 * sensors); this device is purely the electrical termination + observer:
 * firmware sees a live ACKed bus, JS sees every byte.
 *
 * Ring entry encoding (uint16_t):
 *   0x100 | addr7   START (incl. RESTART) targeting addr7
 *   0x200           STOP
 *   0x00..0xFF      data byte (direction: master→slave write path)
 *
 * Reads are served from a per-address 256-byte register image that the JS
 * host fills with `picoemu_jsmirror_set_map` (each sensor's
 * onI2CReadRequest image). The mirror tracks the register pointer exactly
 * like a real slave: the first write byte after START sets the pointer,
 * later write bytes store into the image and auto-increment, and every
 * read returns image[pointer++] (0xFF when no image was pushed, which is
 * the old open-bus behavior).
 *
 * Multiple addresses share one ring (one sdd_add call attaches all of
 * them — sdd_add resets the registry per call, so batching here is what
 * makes multi-slave boards work). The JS side tracks the current address
 * from the last START, exactly like the AVR TWIAdapter's activeSlave.
 *
 * Overflow: drop-oldest + sticky drop counter (polled for diagnostics).
 *
 * Usage (single call, comma-separated):
 *   jsmirror:i2c=0,addr=0x3c          one mirror on I2C0 at 0x3C
 *   jsmirror:i2c=0,addr=0x3c,addr=0x27 two mirrors sharing the ring
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "sdd.h"

#define JSMIRROR_RING_BITS  12
#define JSMIRROR_RING_SIZE  (1u << JSMIRROR_RING_BITS)
#define JSMIRROR_RING_MASK  (JSMIRROR_RING_SIZE - 1u)

#define JSMIRROR_EVT_START  0x0100u
#define JSMIRROR_EVT_STOP   0x0200u

#define JSMIRROR_MAP_ADDRS 128
#define JSMIRROR_MAP_SIZE  256

typedef struct {
    int i2c_addr;
    uint8_t reg_ptr;      /* current register pointer (auto-increments) */
    uint8_t phase;        /* 0: next write sets reg_ptr; 1: data writes */
    uint8_t byte_idx;     /* regmode: byte within current register */
} sdd_jsmirror_devctx_t;

static uint16_t jsmirror_ring[JSMIRROR_RING_SIZE];
static uint32_t jsmirror_head = 0;
static uint32_t jsmirror_tail = 0;
static uint32_t jsmirror_drops = 0;

/* Per-address register images pushed by the JS host (one per sensor). */
static uint8_t jsmirror_map[JSMIRROR_MAP_ADDRS][JSMIRROR_MAP_SIZE];
static uint8_t jsmirror_map_valid[JSMIRROR_MAP_ADDRS];

/* Register-scoped mode (set_regmap): the flat byte map cannot represent
 * multi-byte registers — guest pointer P must yield register P's bytes
 * (INA219 bus-voltage reg 0x02 read back the shunt register's bytes via
 * the stream layout). Mode 1 (reg): data is nregs*stride row-major;
 * read/write pointer advances per REGISTER after stride bytes. Mode 2
 * (noreg): pointer-less devices (BH1750 commands, PCF8574 port) — reads
 * serve the pushed stream from index 0 every transaction, writes never
 * set a pointer. Legacy byte-map mode stays the default for devices
 * whose onI2CReadRequest(0,N) stream already matches reg addressing. */
#define JSMIRROR_REG_MAXSTRIDE 2
static uint8_t jsmirror_regmap[JSMIRROR_MAP_ADDRS][JSMIRROR_MAP_SIZE][JSMIRROR_REG_MAXSTRIDE];
static uint8_t jsmirror_regmode[JSMIRROR_MAP_ADDRS];   /* 0 legacy, 1 reg, 2 noreg */
static uint8_t jsmirror_regstride[JSMIRROR_MAP_ADDRS];

static void jsmirror_push(uint16_t entry) {
    jsmirror_ring[jsmirror_head & JSMIRROR_RING_MASK] = entry;
    jsmirror_head++;
    if (jsmirror_head - jsmirror_tail > JSMIRROR_RING_SIZE) {
        jsmirror_tail = jsmirror_head - JSMIRROR_RING_SIZE;
        jsmirror_drops++;
    }
}

/* --- device callbacks (one ctx per attached address) --- */

static void jsmirror_i2c_start(void *ctx) {
    sdd_jsmirror_devctx_t *d = (sdd_jsmirror_devctx_t *)ctx;
    if (!d) return;
    /* New transfer: the next write byte is the register pointer. The
     * pointer itself survives across transfers (real-slave behavior). */
    d->phase = 0;
    d->byte_idx = 0;
    jsmirror_push(JSMIRROR_EVT_START | ((uint16_t)(d->i2c_addr & 0x7F)));
}

static void jsmirror_i2c_stop(void *ctx) {
    sdd_jsmirror_devctx_t *d = (sdd_jsmirror_devctx_t *)ctx;
    /* A STOP ends the transfer: the next write byte is a fresh register
     * pointer (otherwise a read transfer's phase would leak into the next
     * transaction and its pointer byte would be stored as data). */
    if (d) d->phase = 0;
    jsmirror_push(JSMIRROR_EVT_STOP);
}

static int jsmirror_i2c_write(void *ctx, uint8_t data) {
    sdd_jsmirror_devctx_t *d = (sdd_jsmirror_devctx_t *)ctx;
    jsmirror_push((uint16_t)data);
    if (!d) return 0;
    unsigned a = (unsigned)d->i2c_addr & 0x7F;
    if (jsmirror_regmode[a] == 1) {
        if (d->phase == 0) {
            d->reg_ptr = data;
            d->byte_idx = 0;
            d->phase = 1;
        } else {
            int stride = jsmirror_regstride[a] > 0 ? jsmirror_regstride[a] : 1;
            if (stride > JSMIRROR_REG_MAXSTRIDE) stride = JSMIRROR_REG_MAXSTRIDE;
            jsmirror_regmap[a][d->reg_ptr][d->byte_idx] = data;
            if (++d->byte_idx >= stride) { d->byte_idx = 0; d->reg_ptr = (uint8_t)(d->reg_ptr + 1); }
        }
        return 0;
    }
    if (jsmirror_regmode[a] == 2) return 0;  /* noreg: writes are commands/data for JS models only */
    if (d->phase == 0) {
        d->reg_ptr = data;
        d->phase = 1;
    } else {
        jsmirror_map[a][d->reg_ptr] = data;
        d->reg_ptr = (uint8_t)(d->reg_ptr + 1);
    }
    return 0;  /* ACK everything */
}

static uint8_t jsmirror_i2c_read(void *ctx) {
    sdd_jsmirror_devctx_t *d = (sdd_jsmirror_devctx_t *)ctx;
    if (!d) return 0xFF;
    unsigned a = (unsigned)d->i2c_addr & 0x7F;
    if (jsmirror_regmode[a] == 1) {
        if (!jsmirror_map_valid[a]) return 0xFF;
        int stride = jsmirror_regstride[a] > 0 ? jsmirror_regstride[a] : 1;
        if (stride > JSMIRROR_REG_MAXSTRIDE) stride = JSMIRROR_REG_MAXSTRIDE;
        uint8_t v = jsmirror_regmap[a][d->reg_ptr][d->byte_idx];
        if (++d->byte_idx >= stride) { d->byte_idx = 0; d->reg_ptr = (uint8_t)(d->reg_ptr + 1); }
        d->phase = 1;
        return v;
    }
    if (jsmirror_regmode[a] == 2) {
        if (!jsmirror_map_valid[a]) return 0xFF;
        /* Stream from index 0 (byte_idx resets on START, wraps at 256);
         * the tail past the pushed stream is 0xFF-filled (open bus). */
        uint8_t v = jsmirror_regmap[a][d->byte_idx][0];
        d->byte_idx = (uint8_t)(d->byte_idx + 1);
        d->phase = 1;
        return v;
    }
    uint8_t v = jsmirror_map_valid[a] ? jsmirror_map[a][d->reg_ptr] : 0xFF;
    d->reg_ptr = (uint8_t)(d->reg_ptr + 1);
    d->phase = 1;
    return v;
}

static void jsmirror_cleanup(void *ctx) {
    free(ctx);
}

/* --- JS polling API (exported) --- */

void jsmirror_reset(void) {
    jsmirror_head = jsmirror_tail = jsmirror_drops = 0;
    /* Drop host register images too: a new firmware image must not read a
     * previous run's sensor bytes before the runner pushes fresh maps. */
    memset(jsmirror_map_valid, 0, sizeof(jsmirror_map_valid));
    memset(jsmirror_regmode, 0, sizeof(jsmirror_regmode));
    memset(jsmirror_regstride, 0, sizeof(jsmirror_regstride));
}

int picoemu_jsmirror_pending(void) {
    return (int)(jsmirror_head - jsmirror_tail);
}

int picoemu_jsmirror_drops(void) {
    return (int)jsmirror_drops;
}

int picoemu_jsmirror_pop(uint16_t *out, int max) {
    int n = 0;
    if (!out || max <= 0) return 0;
    while (n < max && jsmirror_tail != jsmirror_head) {
        out[n++] = jsmirror_ring[jsmirror_tail & JSMIRROR_RING_MASK];
        jsmirror_tail++;
    }
    return n;
}

/* JS host pushes a model's full register image for one 7-bit address.
 * Unwritten tail bytes read 0xFF (open bus), matching an absent register. */
void picoemu_jsmirror_set_map(int addr7, const uint8_t *data, int len) {
    unsigned a = (unsigned)addr7 & 0x7F;
    memset(jsmirror_map[a], 0xFF, JSMIRROR_MAP_SIZE);
    if (data && len > 0) {
        if (len > JSMIRROR_MAP_SIZE) len = JSMIRROR_MAP_SIZE;
        memcpy(jsmirror_map[a], data, (size_t)len);
    }
    jsmirror_map_valid[a] = 1;
    jsmirror_regmode[a] = 0;
}

/* Register-scoped image push (see mode comment at jsmirror_regmap):
 * mode 1 (reg): data is nregs*stride bytes row-major (register-major);
 * mode 2 (noreg): data is a flat byte stream served from index 0.
 * Tail bytes beyond len read 0xFF (open bus). */
void picoemu_jsmirror_set_regmap(int addr7, const uint8_t *data, int len, int stride, int mode) {
    unsigned a = (unsigned)addr7 & 0x7F;
    if (stride < 1) stride = 1;
    if (stride > JSMIRROR_REG_MAXSTRIDE) stride = JSMIRROR_REG_MAXSTRIDE;
    if (mode != 1 && mode != 2) mode = 1;
    memset(jsmirror_regmap[a], 0xFF, sizeof(jsmirror_regmap[a]));
    if (data && len > 0) {
        int cap = (mode == 2) ? JSMIRROR_MAP_SIZE : JSMIRROR_MAP_SIZE * stride;
        if (len > cap) len = cap;
        if (mode == 2) {
            for (int i = 0; i < len; i++) jsmirror_regmap[a][i][0] = data[i];
        } else {
            memcpy(jsmirror_regmap[a], data, (size_t)len);
        }
    }
    jsmirror_regstride[a] = (uint8_t)stride;
    jsmirror_regmode[a] = (uint8_t)mode;
    jsmirror_map_valid[a] = 1;
}

/* --- factory --- */

static int jsmirror_attach_one(int i2c_bus, int i2c_addr, const char *name) {
    sdd_jsmirror_devctx_t *state =
        (sdd_jsmirror_devctx_t *)calloc(1, sizeof(sdd_jsmirror_devctx_t));
    if (!state) return -1;
    state->i2c_addr = i2c_addr & 0x7F;

    sdd_device_t dev;
    memset(&dev, 0, sizeof(dev));
    strncpy(dev.name, name ? name : "jsmirror", SDD_NAME_LEN - 1);
    dev.i2c_bus = i2c_bus;
    dev.i2c_addr = state->i2c_addr;
    dev.i2c_write = jsmirror_i2c_write;
    dev.i2c_read = jsmirror_i2c_read;
    dev.i2c_start = jsmirror_i2c_start;
    dev.i2c_stop = jsmirror_i2c_stop;
    dev.spi_bus = -1;
    dev.cleanup = jsmirror_cleanup;
    dev.ctx = state;

    int idx = sdd_register(&dev);
    if (idx < 0) {
        free(state);
        return -1;
    }
    fprintf(stderr, "[SDD] jsmirror on I2C%d addr 0x%02X (ring shared)\n",
            i2c_bus, state->i2c_addr);
    return idx;
}

int sdd_create_jsmirror(int i2c_bus, const int *addrs, int naddrs) {
    int ok = 0;
    for (int i = 0; i < naddrs; i++) {
        if (jsmirror_attach_one(i2c_bus, addrs[i], "jsmirror") >= 0) ok++;
    }
    return ok > 0 ? ok : -1;
}
