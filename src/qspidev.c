/*
 * QSPI memory device model behind the RP2350 QMI. See qspidev.h.
 *
 * Direct-mode protocol: bytes are full-duplex. qdev_direct_write()
 * clocks one MOSI byte (command/address/data state machine),
 * qdev_direct_read() returns the MISO byte for the current read
 * position (position 0 = the byte received while the command byte
 * was being sent, always 0x00 in this model). Devices: CS0 = NOR
 * flash (W25Q-style responses), CS1 = PSRAM (APS6404L-style ID
 * stream the SDK auto-detection expects: kgd 0x5D at rx[5], EID at
 * rx[6]).
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "qspidev.h"
#include "emulator.h"
#include "spi.h"
#include "harness.h"

extern void gpio_inject_level(uint8_t pin, uint8_t value);

typedef struct {
    uint8_t cmd;
    uint32_t tx_pos; /* bytes clocked out in current sequence */
    uint32_t rx_pos; /* bytes clocked in */
    uint32_t addr;   /* latched address for data commands */
    int quad;
    int cut_suppress; /* harness flash-cut fired: drop this program stream */
} qdev_cs_t;

static qdev_cs_t qcs[2];
static uint32_t qdev_flash_bytes = 2u * 1024 * 1024;
static uint8_t *qdev_psram;
static uint32_t qdev_psram_bytes;
static int qdev_wr_m1;

/* QMI register storage (shared model; RV periph keeps its own mirror
 * for M0/M1 timing registers and only delegates direct mode here). */
static uint32_t q_direct_csr;
static uint8_t q_direct_tx_last;
static uint32_t q_mregs[12]; /* M0/M1 timing, rfmt, rcmd, wfmt, wcmd */
static uint32_t q_atrans[32];
static uint32_t q_xip_ctrl;

/* QSPI pad state, indices 0..5 = POWMAN sources 48..53
 * (qspi_ss, qspi_sd0..3, qspi_sclk). Idle: SS/SD high, SCLK low
 * (SIO HI_IN 0x3E readback in gpio.c). Edge flags record a
 * transition into the level even if the pad returns before
 * POWMAN samples it (sub-tick pulse evidence, like the GPIO INTR
 * latch; POWMAN consumes the flags via edge_clear). */
static uint8_t qdev_pad_level[6] = {1, 1, 1, 1, 1, 0}; /* idle */
static uint8_t qdev_pad_edge_hi[6];
static uint8_t qdev_pad_edge_lo[6];
static int qdev_cs_asserted[2];

static void qdev_pad_set(int idx, int level) {
    level = level ? 1 : 0;
    if (qdev_pad_level[idx] == (uint8_t)level) return;
    qdev_pad_level[idx] = (uint8_t)level;
    if (level) qdev_pad_edge_hi[idx] = 1;
    else       qdev_pad_edge_lo[idx] = 1;
}

static void qdev_pad_idle(void) {
    qdev_pad_level[0] = 1; /* SS deasserted (high) */
    qdev_pad_level[1] = qdev_pad_level[2] = 1;
    qdev_pad_level[3] = qdev_pad_level[4] = 1; /* SD0-3 pulled high */
    qdev_pad_level[5] = 0; /* SCLK idle low */
}

static void qdev_ss_update(void) {
    /* Pin 48 is the single qspi_ss POWMAN source (active low);
     * either CS asserted drives it low (no separate CS1 source). */
    qdev_pad_set(0, (qdev_cs_asserted[0] || qdev_cs_asserted[1]) ? 0 : 1);
}

static void qdev_cs_set(int cs, int asserted) {
    if (cs < 0 || cs > 1) return;
    qdev_cs_asserted[cs] = asserted ? 1 : 0;
    qdev_ss_update();
}

/* One byte clocked on the pads: 8 SCLK toggles ending at idle
 * low, SD lines left at the last-driven bits. */
static void qdev_pad_clock_byte(int cs, uint8_t tx_byte, uint8_t rx_byte,
                                int is_read) {
    qdev_cs_set(cs, 1);
    for (int i = 0; i < 8; i++) {
        qdev_pad_set(5, 1);
        qdev_pad_set(5, 0);
    }
    if (qcs[cs].quad) {
        uint8_t b = is_read ? rx_byte : tx_byte;
        for (int i = 0; i < 4; i++)
            qdev_pad_set(1 + i, (b >> i) & 1u);
    } else if (is_read) {
        qdev_pad_set(2, rx_byte & 1u); /* SD1: MISO, last bit clocked */
    } else {
        qdev_pad_set(1, tx_byte & 1u); /* SD0: MOSI, last bit clocked */
    }
}

uint8_t qdev_qspi_pad_level(uint32_t pin) {
    if (pin < 48u || pin > 53u) return 0;
    return qdev_pad_level[pin - 48u];
}

uint8_t qdev_qspi_pad_edge_latched(uint32_t pin, uint8_t rising) {
    if (pin < 48u || pin > 53u) return 0;
    return rising ? qdev_pad_edge_hi[pin - 48u] : qdev_pad_edge_lo[pin - 48u];
}

void qdev_qspi_pad_edge_clear(uint32_t pin, uint8_t rising) {
    if (pin < 48u || pin > 53u) return;
    if (rising) qdev_pad_edge_hi[pin - 48u] = 0;
    else        qdev_pad_edge_lo[pin - 48u] = 0;
}

void qdev_xip_access(int cs) {
    if (cs < 0 || cs > 1) return;
    qdev_cs_set(cs, 1);
    qdev_pad_set(5, 1);
    qdev_pad_set(5, 0);
    qdev_pad_set(5, 1);
    qdev_pad_set(5, 0);
    qdev_cs_set(cs, 0);
}

void qdev_reset(void) {
    memset(qcs, 0, sizeof(qcs));
    q_direct_csr = 0x01800000u; /* DIRECT_CSR reset (CLKDIV=6) */
    q_direct_tx_last = 0;
    memset(q_mregs, 0, sizeof(q_mregs));
    memset(q_atrans, 0, sizeof(q_atrans));
    qdev_wr_m1 = 0;
    q_xip_ctrl = 0;
    memset(qdev_pad_edge_hi, 0, sizeof(qdev_pad_edge_hi));
    memset(qdev_pad_edge_lo, 0, sizeof(qdev_pad_edge_lo));
    qdev_cs_asserted[0] = qdev_cs_asserted[1] = 0;
    qdev_pad_idle();
}

void qdev_set_flash_size(uint32_t bytes) {
    uint32_t s = 512u * 1024;
    while (s < bytes && s < 16u * 1024 * 1024) s <<= 1;
    qdev_flash_bytes = s;
}

uint32_t qdev_flash_size(void) { return qdev_flash_bytes; }

uint32_t qdev_flash_window_size(void) {
    return qdev_flash_bytes ? qdev_flash_bytes : (2u * 1024 * 1024);
}

void qdev_detect_flash_size(const uint8_t *flash, uint32_t bufsize) {
    qdev_detect_flash_size_ex(flash, bufsize, membus_rp2350_mode);
}

void qdev_detect_flash_size_ex(const uint8_t *flash, uint32_t bufsize, int rp2350) {
    if (!flash || bufsize == 0) return;
    uint32_t end = bufsize;
    while (end > 0) {
        uint32_t chunk = end > 4096 ? 4096 : end;
        const uint8_t *p = flash + (end - chunk);
        int all_ff = 1;
        for (uint32_t i = 0; i < chunk; i++)
            if (p[i] != 0xFF) { all_ff = 0; break; }
        if (!all_ff) break;
        end -= chunk;
    }
    if (end == 0) end = 512u * 1024;
    /* Floor at the board-typical chip size so the JEDEC capacity is
     * stable across boots: detecting from the image extent alone
     * gives 512K-1M on first boot (no FS yet) and a larger size once
     * a guest-created FS extends the image, which breaks guests
     * that derive FS layout from the JEDEC capacity (CircuitPython
     * RP2350: formats FS against the first-seen size, then refuses
     * to mount it on the next boot under a different capacity). */
    {
        uint32_t floor_sz = rp2350 ? (4u * 1024 * 1024)
                                               : (2u * 1024 * 1024);
        if (end < floor_sz) end = floor_sz;
    }
    qdev_set_flash_size(end);
}

static void qdev_psram_spi_attach(void);
static void qdev_psram_spi_detach(void);

int qdev_psram_configure(uint32_t size_bytes) {
    free(qdev_psram);
    qdev_psram = NULL;
    qdev_psram_bytes = 0;
    if (size_bytes == 0) {
        qdev_psram_spi_detach();
        return 1;
    }
    if (size_bytes > QDEV_PSRAM_XIP_MAX) size_bytes = QDEV_PSRAM_XIP_MAX;
    qdev_psram = (uint8_t *)calloc(1, size_bytes);
    if (!qdev_psram) return 0;
    qdev_psram_bytes = size_bytes;
    qdev_psram_spi_attach();
    return 1;
}

uint32_t qdev_psram_size(void) { return qdev_psram_bytes; }
uint8_t *qdev_psram_data(void) { return qdev_psram; }

int qdev_psram_contains(uint32_t addr) {
    if (!qdev_psram) return 0;
    if (addr >= QDEV_PSRAM_XIP_BASE &&
        (addr - QDEV_PSRAM_XIP_BASE) < qdev_psram_bytes)
        return 1;
    if (addr >= QDEV_PSRAM_XIP_BASE2 &&
        (addr - QDEV_PSRAM_XIP_BASE2) < qdev_psram_bytes)
        return 1;
    return 0;
}

void qdev_set_writable_m1(int on) { qdev_wr_m1 = on ? 1 : 0; }
int qdev_writable_m1(void) { return qdev_wr_m1; }

static uint8_t qdev_flash_cap(void) {
    /* JEDEC capacity byte = log2(size_bytes): 512KiB=0x13, 2MiB=0x15,
     * 4MiB=0x16, 16MiB=0x18 (W25Q series). */
    uint32_t s = qdev_flash_bytes;
    int e = 0;
    while (s > 1) { s >>= 1; e++; }
    if (e < 0x12) e = 0x12;
    if (e > 0x18) e = 0x18;
    return (uint8_t)e;
}

static uint8_t qdev_psram_eid(void) {
    switch (qdev_psram_bytes) {
    case 0:              return 0;
    case 2u*1024*1024:   return 0x06;
    case 4u*1024*1024:   return 0x27;
    case 16u*1024*1024:  return 0x86; /* ISSI-style size_id 4 */
    default:             return 0x26; /* APS6404L 8MiB */
    }
}

static const uint8_t qdev_sfdp_hdr[8] = {
    'S', 'F', 'D', 'P', 0x00, 0x01, 0x00, 0xFF /* ver 1.0, NPH=0 */
};

static uint8_t qdev_flash_byte(uint32_t addr) {
    if (addr >= FLASH_SIZE_MAX) return 0xFF;
    return cpu.flash[addr];
}

static uint8_t qdev_resp_byte(int cs, uint32_t pos) {
    qdev_cs_t *c = &qcs[cs];
    if (pos == 0 || c->cmd == 0) return 0x00;
    switch (c->cmd) {
    case 0x9F: /* READ ID */
        if (cs == 0) {
            if (pos == 1) return 0xEF;
            if (pos == 2) return 0x40;
            if (pos == 3) return qdev_flash_cap();
            return 0x00;
        }
        if (pos == 5) return 0x5D;              /* KGD (APS6404) */
        if (pos == 6) return qdev_psram_eid();  /* EID */
        return 0x00;
    case 0x05: return pos == 1 ? 0x00 : 0x00;                 /* SR1: RDY, WEL=0 */
    case 0x35: return pos == 1 ? (cs == 0 ? 0x02 : 0x00) : 0x00; /* SR2 QE (flash) */
    case 0x15: return 0x00;                                    /* SR3 */
    case 0x5A: /* SFDP */
        if (pos >= 1 && pos <= 8) return qdev_sfdp_hdr[pos - 1];
        if (pos >= 9 && pos <= 12) {
            /* Basic-table density (bits 31:0 at SFDP offset 8, LE):
             * total flash size in bits. Guests sizing the device
             * from SFDP (PicoMite RP2350) read 0 here before and
             * computed a zero-length filesystem (lfs NOSPC). */
            uint32_t density = qdev_flash_bytes * 8u;
            return (uint8_t)(density >> ((pos - 9) * 8));
        }
        return 0x00;
    case 0xAB: /* RELEASE POWER DOWN / DEVICE ID */
        return (pos == 1 && cs == 0) ? 0x17 : 0x00;
    case 0x03: { /* READ DATA */
        uint32_t base = (cs == 1) ? 5 : 4; /* PSRAM SPI read has 1 dummy */
        if (pos < base) return 0x00;
        uint32_t a = c->addr + (pos - base);
        if (cs == 0) return qdev_flash_byte(a);
        return (qdev_psram && a < qdev_psram_bytes) ? qdev_psram[a] : 0x00;
    }
    case 0x0B: { /* FAST READ (flash, 1 dummy) */
        if (pos < 5) return 0x00;
        return qdev_flash_byte(c->addr + (pos - 5));
    }
    default:
        return 0x00;
    }
}

void qdev_direct_reset(int cs) {
    if (cs < 0 || cs > 1) return;
    memset(&qcs[cs], 0, sizeof(qcs[cs]));
    qdev_cs_set(cs, 0); /* frame end: SS releases */
    qdev_pad_set(5, 0); /* SCLK idle */
}

void qdev_direct_write(int cs, uint8_t byte) {
    if (cs < 0 || cs > 1) return;
    { static int qt = -1; if (qt < 0) qt = getenv("PICOEMU_QDEV_TRACE") ? 1 : 0;
      if (qt) fprintf(stderr, "[QDEV-W] cs=%d tx=%02x pos=%u\n", cs, byte, qcs[cs].tx_pos); }
    qdev_pad_clock_byte(cs, byte, 0, 0);
    qdev_cs_t *c = &qcs[cs];
    uint32_t tp = c->tx_pos++;
    if (tp == 0) {
        c->cmd = byte;
        c->addr = 0;
        if (byte == 0x35) c->quad = 1;          /* QUAD ENABLE */
        if (byte == 0x66 || byte == 0x99) c->cmd = 0; /* RESET */
        return;
    }
    switch (c->cmd) {
    case 0x03: case 0x0B: case 0x02:
        if (tp >= 1 && tp <= 3) {
            c->addr = (c->addr << 8) | byte;
        } else if (c->cmd == 0x02) {
            /* PAGE PROGRAM (flash) / SPI WRITE (psram) data byte.
             * Harness: count the op at its first data byte; a fired
             * cut suppresses the rest of the stream (power is gone). */
            if (cs == 0 && tp == 4 &&
                harness_flash_op_begin(FLASH_OP_PROGRAM, c->addr, 256))
                c->cut_suppress = 1;
            if (cs == 0) {
                if (!c->cut_suppress && c->addr < FLASH_SIZE_MAX)
                    cpu.flash[c->addr] = byte;
            } else if (qdev_psram && c->addr < qdev_psram_bytes) {
                qdev_psram[c->addr] = byte;
            }
            c->addr++;
        }
        break;
    case 0x20: case 0x52: case 0xD8: {
        /* SECTOR (4K) / BLOCK (32K/64K) ERASE: execute after address */
        if (tp == 3 && cs == 0) {
            uint32_t sz = (c->cmd == 0x20) ? 4096u :
                          (c->cmd == 0xD8) ? 32768u : 65536u;
            /* tp==3 executes before the third address byte shifts in:
             * c->addr holds addr[23:8]; sector alignment (>=4K) makes
             * the not-yet-clocked low byte irrelevant to the base. */
            uint32_t base = (c->addr << 8) & ~(sz - 1);
            if (!harness_flash_op_begin(FLASH_OP_ERASE, base, sz))
                for (uint32_t i = 0; i < sz && base + i < FLASH_SIZE_MAX; i++)
                    cpu.flash[base + i] = 0xFF;
        }
        if (tp >= 1 && tp <= 3) c->addr = (c->addr << 8) | byte;
        break;
    }
    case 0xC7: /* CHIP ERASE */
        if (tp == 1 && cs == 0 &&
            !harness_flash_op_begin(FLASH_OP_CHIP_ERASE, 0, FLASH_SIZE_MAX))
            memset(cpu.flash, 0xFF, FLASH_SIZE_MAX);
        break;
    default:
        break;
    }
}

uint8_t qdev_direct_read(int cs) {
    if (cs < 0 || cs > 1) return 0x00;
    { static int qt = -1; if (qt < 0) qt = getenv("PICOEMU_QDEV_TRACE") ? 1 : 0;
      if (qt) fprintf(stderr, "[QDEV-R] cs=%d cmd=%02x pos=%u\n", cs, qcs[cs].cmd, qcs[cs].rx_pos); }
    qdev_cs_t *c = &qcs[cs];
    uint8_t b = qdev_resp_byte(cs, c->rx_pos++);
    qdev_pad_clock_byte(cs, 0, b, 1);
    return b;
}

uint32_t qdev_xip_ctrl_read32(uint32_t offset) {
    if (offset == 0) return q_xip_ctrl;
    if (offset == 8) return (1u << 2) | (1u << 1); /* FIFO_EMPTY|FLUSH_READY */
    return 0;
}

void qdev_xip_ctrl_write32(uint32_t offset, uint32_t val) {
    if (offset == 0) {
        q_xip_ctrl = val & 0xFFFu;
        qdev_set_writable_m1((val >> 11) & 1u);
    }
}

static int qdev_qmi_sel_cs(void) {
    /* DIRECT_CSR chip select (RP2350 datasheet): ASSERT_CS1N (bit3) /
     * ASSERT_CS0N (bit2) manually assert a chip; AUTO_CS1N (bit7) /
     * AUTO_CS0N (bit6) auto-assert around FIFO activity. Guests mix
     * both (frank-sdk PSRAM probe: EN|CLKDIV then sets ASSERT_CS1N
     * around each transfer) — checking only AUTO_CS1N routed PSRAM
     * commands to flash (pico-snesPlus probe read flash JEDEC bytes
     * and failed its KGD check). */
    if (q_direct_csr & (1u << 3)) return 1; /* ASSERT_CS1N */
    if (q_direct_csr & (1u << 2)) return 0; /* ASSERT_CS0N */
    return (q_direct_csr & (1u << 7)) ? 1 : 0; /* AUTO_CS1N */
}

/* DIRECT_RX pending-byte count for DIRECT_CSR status composition
 * (TX path is synchronous: each TX write produces one RX byte). */
static int q_direct_rx_pending;

uint32_t qdev_qmi_read32(uint32_t offset) {
    offset &= 0xFFFu;
    switch (offset) {
    case 0x00: {
        /* Status bits composed live (SDK qmi.h DIRECT_CSR): BUSY=0
         * (synchronous), TXEMPTY=1, TXFULL=0, TXLEVEL=0,
         * RXEMPTY=(pending==0), RXFULL=(pending>=8), RXLEVEL=min. */
        uint32_t v = q_direct_csr & ~((1u << 1) | (1u << 10) | (1u << 11) |
                                     (0x7u << 12) | (1u << 16) | (1u << 17) |
                                     (0x7u << 18));
        v |= (1u << 11); /* TXEMPTY */
        if (q_direct_rx_pending <= 0) v |= (1u << 16); /* RXEMPTY */
        if (q_direct_rx_pending >= 8) v |= (1u << 17); /* RXFULL */
        int lvl = q_direct_rx_pending;
        if (lvl < 0) lvl = 0;
        if (lvl > 7) lvl = 7;
        v |= ((uint32_t)lvl << 18); /* RXLEVEL */
        return v;
    }
    case 0x04: return q_direct_tx_last;
    case 0x08:
        if (q_direct_rx_pending > 0) q_direct_rx_pending--;
        return qdev_direct_read(qdev_qmi_sel_cs());
    default:
        if (offset >= 0x0C && offset < 0x34)
            return q_mregs[(offset - 0x0C) / 4];
        if (offset >= 0x34 && offset < 0x54)
            return q_atrans[(offset - 0x34) / 4];
        return 0;
    }
}

void qdev_qmi_write32(uint32_t offset, uint32_t val) {
    offset &= 0xFFFu;
    switch (offset) {
    case 0x00: {
        int old_en = (q_direct_csr & 1u) != 0;
        int old_cs = qdev_qmi_sel_cs();
        uint32_t old_csr = q_direct_csr;
        q_direct_csr = val;
        if (!old_en && (val & 1u)) /* EN rising: SS asserts for the frame */
            qdev_cs_set(qdev_qmi_sel_cs(), 1);
        if (old_en && !(val & 1u)) /* EN falling edge: end transfer */
            qdev_direct_reset(old_cs);
        /* CS deassert (ASSERT_CSn falling while the matching AUTO bit
         * is clear) ends the frame like a real chip-select pulse: the
         * device command state resets. frank-sdk's PSRAM probe relies
         * on this (0xF5 phase, CS1 pulse, then 0x9F ID read) —
         * without it the latched first command (0xF5) answered the ID
         * read with zeros and the KGD check failed. */
        if ((old_csr & (1u << 3)) && !(val & (1u << 3)) && !(val & (1u << 7)))
            qdev_direct_reset(1);
        if ((old_csr & (1u << 2)) && !(val & (1u << 2)) && !(val & (1u << 6)))
            qdev_direct_reset(0);
        break;
    }
    case 0x04:
        q_direct_tx_last = (uint8_t)val;
        qdev_direct_write(qdev_qmi_sel_cs(), (uint8_t)val);
        q_direct_rx_pending++;
        break;
    case 0x08:
        break; /* DIRECT_RX is read-only */
    default:
        if (offset >= 0x0C && offset < 0x34)
            q_mregs[(offset - 0x0C) / 4] = val;
        else if (offset >= 0x34 && offset < 0x54)
            q_atrans[(offset - 0x34) / 4] = val;
        break;
    }
}

/* ========================================================================
 * PL022-attached PSRAM chips (RP2040 boards wiring PSRAM to a PL022
 * SPI bus with GPIO chip-selects, e.g. pico-linux: SPI1, CS GP21/GP22,
 * 2x8MiB). Byte protocol (single-bit SPI, APS6404-style):
 *   0x66 / 0x99  reset enable / reset (separate CS transactions)
 *   0x9F         read ID: 3 dummy bytes, then the ID stream; the
 *                second read byte is the Known-Good-Die marker 0x5D
 *   0x02         write: cmd + 24-bit addr (MSB first) + data
 *   0x03         read:  cmd + 24-bit addr + data
 *   0x0B         fast read: cmd + 24-bit addr + 1 dummy + data
 * Chip-select is a GPIO level watch (guests toggle CS via gpio_put,
 * the PL022 FSS line is not involved), mirroring the SD card model.
 * Two chips share the qdev_psram backing store at chip-size offsets.
 * Env: PICOEMU_PSRAM_SPI (default 1), PICOEMU_PSRAM_CS1 (21),
 * PICOEMU_PSRAM_CS2 (22, -1 = none), PICOEMU_PSRAM_CHIPSIZE_MB (8).
 * ======================================================================== */
typedef struct {
    uint8_t cmd;
    uint32_t addr;
    uint32_t pos; /* bytes clocked since CS assert (cmd = pos 0) */
    uint32_t base;
    int cs_pin;
    int cs_level; /* last sampled GPIO level (1 = deasserted) */
    /* GPIO bitbang slave state (firmware variants clocking PSRAM
     * over plain GPIOs instead of the PL022). */
    uint8_t bb_tx_shift;
    int bb_tx_bits;  /* MOSI bits sampled in current byte (0..8) */
    uint8_t bb_rx_byte; /* outgoing byte being shifted */
    uint8_t bb_next_rx; /* response for the next byte (lookahead) */
    int bb_has_next;
} psram_spi_chip_t;

static psram_spi_chip_t psram_spi_chips[2];
static int psram_spi_bus = 1;
static int psram_spi_attached;
static int psram_bb_ck_pin = 10;
static int psram_bb_tx_pin = 11;
static int psram_bb_rx_pin = 12;

static int psram_spi_active_chip(void) {
    for (int i = 0; i < 2; i++) {
        psram_spi_chip_t *c = &psram_spi_chips[i];
        if (c->cs_pin >= 0 && c->cs_level == 0) return i;
    }
    return -1;
}

/* Response byte for the NEXT byte to clock (bitbang lookahead):
 * computed from engine state after the just-completed byte. */
static uint8_t psram_spi_next_rx(int ci) {
    psram_spi_chip_t *c = &psram_spi_chips[ci];
    uint32_t pos = c->pos; /* next byte index to clock */
    if (!qdev_psram) return 0xFF;
    switch (c->cmd) {
    case 0x9F:
        if (pos == 4) return 0x80;
        if (pos == 5) return 0x5D;
        if (pos == 6) return 0x00;
        if (pos == 7) return 0x00;
        if (pos == 8) return 0x01;
        if (pos == 9) return qdev_psram_eid();
        return 0x00;
    case 0x03:
        if (pos >= 4) {
            uint32_t a = c->base + c->addr;
            return (a < qdev_psram_bytes) ? qdev_psram[a] : 0x00;
        }
        return 0xFF;
    case 0x0B:
        if (pos >= 5) {
            uint32_t a = c->base + c->addr;
            return (a < qdev_psram_bytes) ? qdev_psram[a] : 0x00;
        }
        return 0xFF;
    default:
        return 0xFF;
    }
}

static uint8_t psram_spi_byte(int ci, uint8_t mosi) {
    psram_spi_chip_t *c = &psram_spi_chips[ci];
    uint32_t pos = c->pos++;
    uint8_t rx = 0xFF;
    if (pos == 0) {
        c->cmd = mosi;
        c->addr = 0;
        if (mosi == 0x66 || mosi == 0x99) c->cmd = 0; /* reset pair */
        return rx;
    }
    switch (c->cmd) {
    case 0x9F: /* JEDEC ID: data from pos 4; [1] = KGD 0x5D */
        if (pos == 4) rx = 0x80;
        else if (pos == 5) rx = 0x5D;
        else if (pos == 6) rx = 0x00;
        else if (pos == 7) rx = 0x00;
        else if (pos == 8) rx = 0x01;
        else if (pos == 9) rx = qdev_psram_eid();
        else rx = 0x00;
        break;
    case 0x02: /* WRITE */
        if (pos <= 3) {
            c->addr = (c->addr << 8) | mosi;
        } else {
            uint32_t a = c->base + c->addr;
            if (a < qdev_psram_bytes) qdev_psram[a] = mosi;
            c->addr++;
        }
        break;
    case 0x03: /* READ */
        if (pos <= 3) {
            c->addr = (c->addr << 8) | mosi;
        } else {
            uint32_t a = c->base + c->addr;
            rx = (a < qdev_psram_bytes) ? qdev_psram[a] : 0x00;
            c->addr++;
        }
        break;
    case 0x0B: /* FAST READ: 1 dummy at pos 4 */
        if (pos <= 3) {
            c->addr = (c->addr << 8) | mosi;
        } else if (pos >= 5) {
            uint32_t a = c->base + c->addr;
            rx = (a < qdev_psram_bytes) ? qdev_psram[a] : 0x00;
            c->addr++;
        }
        break;
    default:
        rx = 0x00;
        break;
    }
    return rx;
}

static uint8_t psram_spi_xfer(void *ctx, uint8_t mosi) {
    (void)ctx;
    int ci = psram_spi_active_chip();
    if (ci < 0 || !qdev_psram) return 0xFF;
    return psram_spi_byte(ci, mosi);
}

static int psram_bb_ck_prev = 1;

void psram_spi_gpio_hook(uint32_t eff_pins) {
    if (!psram_spi_attached) return;
    for (int i = 0; i < 2; i++) {
        psram_spi_chip_t *c = &psram_spi_chips[i];
        if (c->cs_pin < 0 || c->cs_pin > 47) continue;
        int lvl = (int)((eff_pins >> c->cs_pin) & 1u);
        if (lvl == 0 && c->cs_level == 1) {
                    /* CS assert: new transaction */
            c->cmd = 0;
            c->addr = 0;
            c->pos = 0;
            c->bb_tx_shift = 0;
            c->bb_tx_bits = 0;
            c->bb_rx_byte = 0xFF;
            if (psram_bb_rx_pin >= 0 && psram_bb_rx_pin < 32)
                gpio_inject_level((uint8_t)psram_bb_rx_pin, 1);
        }
        c->cs_level = lvl;
    }
    /* GPIO bitbang slave: sample MOSI on CK rising edges, drive
     * MISO from the byte engine. The guest pulses CK (high, low)
     * then samples MISO after the fall, so the outgoing bit for
     * cycle k must be driven at rise k and held through the fall.
     * Responses are computed one byte ahead (psram_spi_next_rx)
     * at the completing rise of the previous byte and applied at
     * the first rise of the next byte; the completing rise itself
     * still presents bit0 of the byte being received. */
    if (psram_bb_ck_pin < 0 || psram_bb_ck_pin > 47) return;
    int ck = (int)((eff_pins >> psram_bb_ck_pin) & 1u);
    if (ck == 1 && psram_bb_ck_prev == 0) {
        int ci = psram_spi_active_chip();
        if (ci >= 0 && qdev_psram) {
            psram_spi_chip_t *c = &psram_spi_chips[ci];
            if (c->bb_tx_bits == 0 && c->bb_has_next) {
                c->bb_rx_byte = c->bb_next_rx;
                c->bb_has_next = 0;
            }
            int mosi = (psram_bb_tx_pin >= 0 && psram_bb_tx_pin < 32)
                ? (int)((eff_pins >> psram_bb_tx_pin) & 1u) : 0;
            c->bb_tx_shift = (uint8_t)((c->bb_tx_shift << 1) | (uint8_t)mosi);
            c->bb_tx_bits++;
            int out_bit;
            if (c->bb_tx_bits == 8) {
                out_bit = c->bb_rx_byte & 1u;
                (void)psram_spi_byte(ci, c->bb_tx_shift);
                c->bb_tx_shift = 0;
                c->bb_tx_bits = 0;
                c->bb_next_rx = psram_spi_next_rx(ci);
                c->bb_has_next = 1;
            } else {
                out_bit = (c->bb_rx_byte >> (7 - (c->bb_tx_bits - 1))) & 1;
            }
            if (psram_bb_rx_pin >= 0 && psram_bb_rx_pin < 32)
                gpio_inject_level((uint8_t)psram_bb_rx_pin, (uint8_t)out_bit);
        }
    }
    psram_bb_ck_prev = ck;
}

static int psram_env_int(const char *name, int dflt) {
    const char *e = getenv(name);
    return e ? atoi(e) : dflt;
}

static void qdev_psram_spi_attach(void) {
    if (psram_spi_attached) return;
    psram_spi_bus = psram_env_int("PICOEMU_PSRAM_SPI", 1);
    int cs1 = psram_env_int("PICOEMU_PSRAM_CS1", 21);
    int cs2 = psram_env_int("PICOEMU_PSRAM_CS2", 22);
    psram_bb_ck_pin = psram_env_int("PICOEMU_PSRAM_CK", 10);
    psram_bb_tx_pin = psram_env_int("PICOEMU_PSRAM_TX", 11);
    psram_bb_rx_pin = psram_env_int("PICOEMU_PSRAM_RX", 12);
    int mb = psram_env_int("PICOEMU_PSRAM_CHIPSIZE_MB", 8);
    if (mb <= 0) mb = 8;
    uint32_t chip_bytes = (uint32_t)mb * 1024u * 1024u;
    memset(psram_spi_chips, 0, sizeof(psram_spi_chips));
    psram_spi_chips[0].base = 0;
    psram_spi_chips[0].cs_pin = cs1;
    psram_spi_chips[0].cs_level = 1;
    psram_spi_chips[1].base = chip_bytes;
    psram_spi_chips[1].cs_pin = cs2;
    psram_spi_chips[1].cs_level = 1;
    spi_attach_device(psram_spi_bus, psram_spi_xfer, NULL, psram_spi_chips);
    psram_spi_attached = 1;
}

static void qdev_psram_spi_detach(void) {
    if (!psram_spi_attached) return;
    spi_detach_device_if(psram_spi_bus, psram_spi_chips);
    psram_spi_attached = 0;
}

/* Boot init (spi_init) clears all SPI device slots after arg
 * parsing; re-register the PSRAM device if configured (same
 * pattern as w5500_board_reattach). */
void qdev_psram_spi_reattach(void) {
    if (!psram_spi_attached) return;
    spi_attach_device(psram_spi_bus, psram_spi_xfer, NULL, psram_spi_chips);
}

/* Post-sdd_init variant: sdd_init() also detaches all slots; only
 * reclaim the bus when it is still empty (an explicit -sdd device
 * that claimed the bus keeps it), mirroring the board reattach
 * pattern in main.c/picoemu_wasm.c. */
void qdev_psram_spi_reattach_if_empty(void) {
    if (!psram_spi_attached) return;
    if (spi_state[psram_spi_bus].device.xfer != NULL) return;
    spi_attach_device(psram_spi_bus, psram_spi_xfer, NULL, psram_spi_chips);
}
