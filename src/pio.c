/*
 * RP2040 PIO (Programmable I/O) Emulation
 *
 * Full PIO implementation with instruction execution:
 * - 9 PIO instructions: JMP, WAIT, IN, OUT, PUSH, PULL, MOV, IRQ, SET
 * - Per-SM: ISR, OSR, X, Y scratch registers, shift counters
 * - 4-deep TX/RX FIFOs per state machine
 * - EXECCTRL wrap control, SHIFTCTRL autopush/autopull
 * - GPIO pin interaction via gpio.h
 * - Instruction memory is writable and readable
 * - Per-SM registers (CLKDIV, EXECCTRL, SHIFTCTRL, PINCTRL) are stored
 * - CTRL SM_ENABLE bits control which SMs are running
 */

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "pio.h"
#include "gpio.h"
#include "cyw43.h"
#include "sdcard.h"

/* L39: chip pin count lives in the membus (declared here to avoid pulling
 * in emulator.h, whose SIO fifo_push/pop clash with the PIO FIFO helpers) */
extern int membus_rp2350_mode;

pio_block_t pio_state[PIO_NUM_BLOCKS];

#include "nvic.h"

/* Forward declare FIFO helpers needed by pio_compute_intr */
static int fifo_full(pio_fifo_t *f);
static int fifo_empty(pio_fifo_t *f);

/*
 * Compute PIO INTR (raw interrupt status) from hardware state.
 * Bits [11:8]: SM3..SM0 IRQ flags
 * Bits [7:4]:  SM3..SM0 TX FIFO not full
 * Bits [3:0]:  SM3..SM0 RX FIFO not empty
 */
static uint32_t pio_compute_intr(pio_block_t *p) {
    uint32_t intr = 0;
    for (int sm = 0; sm < PIO_NUM_SM; sm++) {
        if (!fifo_full(&p->sm[sm].tx_fifo))
            intr |= (1u << (4 + sm));
        if (!fifo_empty(&p->sm[sm].rx_fifo))
            intr |= (1u << sm);
    }
    /* SM IRQ flags: RP2040 routes only flags 0-3 (INTR bits 11:8);
     * RP2350 routes all eight flags (INTR bits 15:8). */
    if (membus_rp2350_mode)
        intr |= (p->irq & 0xFFu) << 8;
    else
        intr |= (p->irq & 0x0Fu) << 8;
    return intr;
}

/* Check PIO interrupt conditions and signal NVIC */
static void pio_check_irq(int pio_num) {
    pio_block_t *p = &pio_state[pio_num];
    uint32_t intr = pio_compute_intr(p);
    if (membus_rp2350_mode && pio_num == 2) {
        /* PIO2 exists only on RP2350; its IRQ numbers (19/20) must NOT go
         * through the RP2040->RP2350 translation table (19 would map to
         * RP2040 SPI1's translation). Signal the RP2350 numbers directly. */
        if ((intr | p->irq0_intf) & p->irq0_inte)
            nvic_signal_irq(RP2350_IRQ_PIO2_IRQ_0);
        if ((intr | p->irq1_intf) & p->irq1_inte)
            nvic_signal_irq(RP2350_IRQ_PIO2_IRQ_1);
        return;
    }
    if (pio_num > 1) return;  /* PIO2 unreachable in RP2040 mode */
    if ((intr | p->irq0_intf) & p->irq0_inte)
        nvic_signal_rp2350_irq(pio_num == 0 ? IRQ_PIO0_IRQ_0 : IRQ_PIO1_IRQ_0);
    if ((intr | p->irq1_intf) & p->irq1_inte)
        nvic_signal_rp2350_irq(pio_num == 0 ? IRQ_PIO0_IRQ_1 : IRQ_PIO1_IRQ_1);
}

/* ========================================================================
 * FIFO Helpers
 * ======================================================================== */

static int fifo_depth(pio_fifo_t *f) {
    return f->eff_depth < 0 ? PIO_FIFO_DEPTH : f->eff_depth;
}

static int fifo_push(pio_fifo_t *f, uint32_t val) {
    int d = fifo_depth(f);
    if (d == 0 || f->count >= d) return 0;
    f->data[f->wr % d] = val;
    f->wr = (uint8_t)((f->wr + 1) % d);
    f->count++;
    return 1;
}

static int fifo_pop(pio_fifo_t *f, uint32_t *val) {
    int d = fifo_depth(f);
    if (d == 0 || f->count == 0) return 0;
    *val = f->data[f->rd % d];
    f->rd = (uint8_t)((f->rd + 1) % d);
    f->count--;
    return 1;
}

static int fifo_empty(pio_fifo_t *f) { return f->count == 0; }
static int fifo_full(pio_fifo_t *f)  { return f->count >= fifo_depth(f); }

/* Sync effective FIFO depths from SHIFTCTRL join bits (datasheet 11.5.3):
 * FJOIN_TX (bit30) joins TX to 8 deep and disables RX; FJOIN_RX (bit31)
 * joins RX to 8 deep and disables TX; both set disables both. On RP2350
 * FJOIN_RX_PUT/GET (bits15:14) disable the RX queue (storage becomes the
 * PUTGET registers). A disabled FIFO reads as both full and empty. */
static void sm_sync_fifo_joins(pio_sm_t *s) {
    uint32_t sc = s->shiftctrl;
    int fj_rx = (sc >> 31) & 1;
    int fj_tx = (sc >> 30) & 1;
    int putget = (sc >> 14) & 0x3;
    s->tx_fifo.eff_depth = (int8_t)(fj_rx ? 0 : (fj_tx ? 8 : PIO_FIFO_DEPTH));
    s->rx_fifo.eff_depth = (int8_t)((fj_tx || putget) ? 0
                                    : (fj_rx ? 8 : PIO_FIFO_DEPTH));
    if (s->tx_fifo.count > (uint8_t)fifo_depth(&s->tx_fifo) &&
        fifo_depth(&s->tx_fifo) > 0)
        s->tx_fifo.count = (uint8_t)fifo_depth(&s->tx_fifo);
    if (s->rx_fifo.count > (uint8_t)fifo_depth(&s->rx_fifo) &&
        fifo_depth(&s->rx_fifo) > 0)
        s->rx_fifo.count = (uint8_t)fifo_depth(&s->rx_fifo);
}

static void fifo_flush(pio_fifo_t *f) {
    memset(f->data, 0, sizeof(f->data));
    f->rd = f->wr = f->count = 0;
}

/* FDEBUG sticky flags (W1C, datasheet PIO_FDEBUG). */
static void fdebug_set(pio_block_t *p, int sm, int shift) {
    p->fdebug |= (1u << (shift + sm));
}

static int num_pio_blocks_active(void) {
    return membus_rp2350_mode ? 3 : 2;
}

/* Decode an IRQ/WAIT-IRQ index field (5 bits) to (block, flag).
 * RP2040 (v0): bit4 = REL (low two bits += SM num, bit2 preserved).
 * RP2350 (v1): bits4:3 = IdxMode: 00 direct, 01 PREV block, 10 REL,
 * 11 NEXT block (datasheet 11.4.3/11.4.11). */
static void decode_irq_index(int pio_num, int sm_num, uint8_t idx5,
                             int *blk, int *flag) {
    if (!membus_rp2350_mode) {
        *blk = pio_num;
        if (idx5 & 0x10)
            *flag = (int)(((idx5 & 0x03u) + (uint32_t)sm_num) & 0x03u) |
                    (idx5 & 0x04u);
        else
            *flag = idx5 & 0x07u;
        return;
    }
    int mode = (idx5 >> 3) & 0x03;
    int base = idx5 & 0x07;
    switch (mode) {
    case 1:  /* PREV: next-lower-numbered block, wrapping */
        *blk = (pio_num + 2) % 3; *flag = base; break;
    case 3:  /* NEXT: next-higher-numbered block, wrapping */
        *blk = (pio_num + 1) % 3; *flag = base; break;
    case 2:  /* REL */
        *blk = pio_num;
        *flag = (int)(((base & 0x03) + sm_num) & 0x03) | (base & 0x04);
        break;
    default:
        *blk = pio_num; *flag = base; break;
    }
}

/* ========================================================================
 * EXECCTRL / SHIFTCTRL field extraction helpers
 * ======================================================================== */

static uint8_t sm_wrap_bottom(pio_sm_t *s) {
    return (s->execctrl >> 7) & 0x1F;
}

static uint8_t sm_wrap_top(pio_sm_t *s) {
    return (s->execctrl >> 12) & 0x1F;
}

static int sm_out_shift_right(pio_sm_t *s) {
    return (s->shiftctrl >> 19) & 1;
}

static int sm_in_shift_right(pio_sm_t *s) {
    return (s->shiftctrl >> 18) & 1;
}

static int sm_autopull(pio_sm_t *s) {
    return (s->shiftctrl >> 17) & 1;
}

static int sm_autopush(pio_sm_t *s) {
    return (s->shiftctrl >> 16) & 1;
}

static uint8_t sm_pull_thresh(pio_sm_t *s) {
    uint8_t t = (s->shiftctrl >> 25) & 0x1F;
    return t == 0 ? 32 : t;
}

static uint8_t sm_push_thresh(pio_sm_t *s) {
    uint8_t t = (s->shiftctrl >> 20) & 0x1F;
    return t == 0 ? 32 : t;
}

/* PINCTRL field extraction */
static uint8_t sm_set_count(pio_sm_t *s) {
    return (s->pinctrl >> 26) & 0x07;
}

static uint8_t sm_set_base(pio_sm_t *s) {
    return (s->pinctrl >> 5) & 0x1F;
}

static uint8_t sm_out_count(pio_sm_t *s) {
    return (s->pinctrl >> 20) & 0x3F;
}

static uint8_t sm_out_base(pio_sm_t *s) {
    return (s->pinctrl >> 0) & 0x1F;
}

static uint8_t sm_in_base(pio_sm_t *s) {
    return (s->pinctrl >> 15) & 0x1F;
}

/* ========================================================================
 * GPIO Pin Helpers (read/write N pins from base)
 * ======================================================================== */

/* Pin mapping is in PIO-internal 32-pin space (datasheet 11.5.6): bases
 * wrap modulo 32 internally, then RP2350 GPIOBASE (0 or 16, per block)
 * selects the system GPIO window. Internal pins with no physical pad
 * (RP2040 pins 30-31, windows past pin 47) read 0 and drop writes --
 * silicon pads the IN bus with zeroes rather than aliasing pins. */
static int internal_to_system_pin(pio_block_t *p, uint8_t internal) {
    uint32_t npins = (uint32_t)pico_chip_gpio_count();
    uint32_t sys = (uint32_t)(internal & 0x1F) + p->gpio_base;
    if (sys >= npins) return -1;
    return (int)sys;
}

/* ACCESSCTRL security hook (see pio.h). Integration point for the main
 * tree: devtools.c's ACCESSCTRL model (ac_regs, endpoint offsets
 * PIO0=0x4C/PIO1=0x50/PIO2=0x54) should install
 *   static int ac_pio_gpio_blocked(int pio, int gpio) {
 *       uint32_t ep = ac_regs[(0x4C + 4*pio) >> 2];
 *       if (!(ep & AC_NSP)) return 0;       // secure-only PIO: not limited
 *       return !gpio_nsmask_bit(gpio);      // NS PIO sees NS GPIOs only
 *   }
 * via pio_set_gpio_security_hook() at ACCESSCTRL init/reset. The membus
 * tz_gate already drops NS register accesses to secure-only endpoints;
 * this hook covers the datasheet's second half (11.1.1): an
 * NS-accessible PIO observing/driving a Secure GPIO. Until installed
 * (NULL), behavior is ungated, matching this tree's defaults. */
static pio_gpio_security_hook_t gpio_security_hook = NULL;

void pio_set_gpio_security_hook(pio_gpio_security_hook_t fn) {
    gpio_security_hook = fn;
}

static int gpio_blocked(int pio_num, int sys) {
    return gpio_security_hook && gpio_security_hook(pio_num, sys);
}

/* Sample all 32 internal pads of a block (raw pad levels, before
 * synchronizer/security filtering) into internal-pin bit order. */
static uint32_t sample_pads(pio_block_t *p) {
    uint32_t v = 0;
    for (int i = 0; i < 32; i++) {
        int sys = internal_to_system_pin(p, (uint8_t)i);
        if (sys >= 0 && gpio_get_pin((uint8_t)sys))
            v |= (1u << i);
    }
    return v;
}

/* Advance the SM's 2-flop input synchronizer by one execution cycle.
 * Called at the start of every pio_sm_exec_internal (fetches, stall
 * retries, EXEC executees and SM_INSTR writes each count as one SM
 * cycle presenting inputs). First advance seeds both stages from the
 * current pads: on silicon the flops settle during CPU setup while the
 * SM is disabled, so a pin stable since before enable reads correctly
 * on the first instruction; changes after that lag by two SM cycles.
 * Delay-burn cycles do not present an instruction and do not advance
 * the pipeline (documented model granularity). */
static void sm_advance_input_sync(int pio_num, pio_sm_t *s) {
    pio_block_t *p = &pio_state[pio_num];
    uint32_t cur = sample_pads(p);
    if (!s->sync_seeded) {
        s->sync_stage1 = cur;
        s->sync_stage2 = cur;
        s->sync_seeded = 1;
        return;
    }
    s->sync_stage2 = s->sync_stage1;
    s->sync_stage1 = cur;
}

/* PIO-visible input level of an internal pin: security-gated, then
 * INPUT_SYNC_BYPASS (bit = system GPIO number, 0-31; system pins
 * 32-47 have no bypass bit and are always synchronized) combinational,
 * else the synchronizer output stage. */
static int read_internal_pin(int pio_num, pio_block_t *p, pio_sm_t *s,
                             uint8_t internal) {
    int sys = internal_to_system_pin(p, internal);
    if (sys < 0) return 0;
    if (gpio_blocked(pio_num, sys)) return 0;
    if (sys < 32 && ((p->input_sync_bypass >> sys) & 1u))
        return gpio_get_pin((uint8_t)sys) ? 1 : 0;
    return (int)((s->sync_stage2 >> (internal & 0x1F)) & 1u);
}

static uint32_t read_pins(int pio_num, pio_block_t *p, pio_sm_t *s,
                          uint8_t base, uint8_t count) {
    if (count == 0) return 0;
    uint32_t val = 0;
    for (int i = 0; i < count && i < 32; i++) {
        if (read_internal_pin(pio_num, p, s, (uint8_t)((base + i) & 0x1F)))
            val |= (1u << i);
    }
    return val;
}

static void write_pins(int pio_num, pio_block_t *p, uint8_t base, uint8_t count, uint32_t val) {
    for (int i = 0; i < count && i < 32; i++) {
        int sys = internal_to_system_pin(p, (uint8_t)((base + i) & 0x1F));
        if (sys >= 0 && !gpio_blocked(pio_num, sys))
            gpio_set_pin((uint8_t)sys, (uint8_t)((val >> i) & 1u));
    }
}

/* PIO-SPI SD bridge shape check: does this SM run the pico-sdk
 * spi_cpha0 program (the one pico_shared's tf_card uses for SD cards
 * wired to non-PL022 pin sets)? Signature: 2-instruction wrap,
 * OUT PINS,1 / IN PINS,1, 1 side-set pin (SCK), 8-bit frames with
 * autopull+autopush and left shifts both ways, distinct SCK/MOSI/MISO
 * system pins. Only consulted when an SD card is attached; the
 * bridge further gates on the card's CS level in sdcard.c, so other
 * SPI-shaped PIO users are unaffected while CS is high. */
static int pio_sm_is_pio_spi(int pio_num, int sm_num) {
    if (!sdcard_pio_bridge_attached()) return 0;
    pio_block_t *p = &pio_state[pio_num];
    pio_sm_t *s = &p->sm[sm_num];
    if (((s->pinctrl >> 29) & 0x07) != 1) return 0; /* SIDESET_COUNT */
    if (sm_out_count(s) != 1) return 0;
    if (sm_pull_thresh(s) != 8 || sm_push_thresh(s) != 8) return 0;
    if (!sm_autopull(s) || !sm_autopush(s)) return 0;
    if (sm_in_shift_right(s) || sm_out_shift_right(s)) return 0;
    uint8_t wb = sm_wrap_bottom(s), wt = sm_wrap_top(s);
    if ((((wt - wb) & 0x1F) != 1)) return 0;
    uint16_t i0 = (uint16_t)(p->instr_mem[wb] & 0xFFFFu);
    uint16_t i1 = (uint16_t)(p->instr_mem[wt] & 0xFFFFu);
    if (((i0 >> 13) & 0x07) != PIO_OP_OUT) return 0;
    if (((i0 >> 5) & 0x07) != 0 || (i0 & 0x1F) != 1) return 0; /* OUT PINS,1 */
    if (((i1 >> 13) & 0x07) != PIO_OP_IN) return 0;
    if (((i1 >> 5) & 0x07) != 0 || (i1 & 0x1F) != 1) return 0; /* IN PINS,1 */
    int sck = internal_to_system_pin(p, (uint8_t)((s->pinctrl >> 10) & 0x1F));
    int mosi = internal_to_system_pin(p, sm_out_base(s));
    int miso = internal_to_system_pin(p, sm_in_base(s));
    if (sck < 0 || mosi < 0 || miso < 0) return 0;
    if (sck == mosi || sck == miso || mosi == miso) return 0;
    return 1;
}

static void write_pindirs(int pio_num, pio_block_t *p, uint8_t base, uint8_t count, uint32_t val) {
    for (int i = 0; i < count && i < 32; i++) {
        int sys = internal_to_system_pin(p, (uint8_t)((base + i) & 0x1F));
        if (sys >= 0 && !gpio_blocked(pio_num, sys))
            gpio_set_direction((uint8_t)sys, (uint8_t)((val >> i) & 1u));
    }
}

/* RP2350 SHIFTCTRL_IN_COUNT (bits4:0, 0=32): pins at/after IN_COUNT in
 * the IN-mapped group read as 0 (IN PINS, WAIT PIN, MOV x,PINS). */
static uint8_t sm_in_count(pio_sm_t *s) {
    uint8_t c = (uint8_t)(s->shiftctrl & 0x1F);
    return c == 0 ? 32 : c;
}

static uint32_t read_in_pins(int pio_num, pio_block_t *p, pio_sm_t *s, uint8_t count) {
    uint32_t v = read_pins(pio_num, p, s, sm_in_base(s), count);
    if (membus_rp2350_mode) {
        uint8_t ic = sm_in_count(s);
        if (ic < 32)
            v &= (ic == 32) ? 0xFFFFFFFFu : ((1u << ic) - 1u);
    }
    return v;
}

/* MOV x, STATUS source (datasheet 11.4.10 + EXECCTRL STATUS_SEL/N):
 * all-ones when the selected condition holds, else all-zeroes.
 * RP2040: SEL bit4 (0=TX level<N, 1=RX level<N), N bits3:0.
 * RP2350: SEL bits6:5 (0=TX, 1=RX, 2=IRQ flag), N bits4:0 where the IRQ
 * form encodes 0x00-07 direct, 0x08-0x0F PREV block, 0x10-0x17 NEXT. */
static uint32_t mov_status_value(int pio_num, pio_sm_t *s) {
    uint32_t sel, n;
    if (membus_rp2350_mode) {
        sel = (s->execctrl >> 5) & 0x03;
        n = s->execctrl & 0x1F;
    } else {
        sel = (s->execctrl >> 4) & 0x01;
        n = s->execctrl & 0x0F;
    }
    pio_block_t *p = &pio_state[pio_num];
    (void)p;
    if (sel == 0)
        return ((uint32_t)(fifo_depth(&s->tx_fifo) == 0 ? 0 : s->tx_fifo.count) < n)
                   ? 0xFFFFFFFFu : 0u;
    if (sel == 1)
        return ((uint32_t)(fifo_depth(&s->rx_fifo) == 0 ? 0 : s->rx_fifo.count) < n)
                   ? 0xFFFFFFFFu : 0u;
    if (membus_rp2350_mode && sel == 2) {
        int blk = pio_num;
        if (n & 0x10)      blk = (pio_num + 1) % 3;
        else if (n & 0x08) blk = (pio_num + 2) % 3;
        int flag = (int)(n & 0x07);
        return (pio_state[blk].irq & (1u << flag)) ? 0xFFFFFFFFu : 0u;
    }
    return 0;
}

/* ========================================================================
 * PIO SM PC Advance (with wrap)
 * ======================================================================== */

static void sm_advance_pc(pio_sm_t *s) {
    if (s->pc == sm_wrap_top(s))
        s->pc = sm_wrap_bottom(s);
    else
        s->pc = (s->pc + 1) & 0x1F;
}

/* ========================================================================
 * PIO Instruction Execution
 * ======================================================================== */

/* OUT_STICKY capture/replay (EXECCTRL bit17): the most recent OUT/SET
 * PINS (resp. PINDIRS) write is re-asserted every SM cycle. Stored in
 * system-pin space (bits 0-47). */
static void sticky_capture(int pio_num, int is_pindir, pio_block_t *p, pio_sm_t *s,
                           uint8_t base, uint8_t count, uint32_t val) {
    if (!((s->execctrl >> 17) & 1u)) return;
    uint64_t *mask = is_pindir ? &s->sticky_pindirs_mask : &s->sticky_pins_mask;
    uint64_t *data = is_pindir ? &s->sticky_pindirs_data : &s->sticky_pins_data;
    *mask = 0; *data = 0;
    for (int i = 0; i < count && i < 32; i++) {
        int sys = internal_to_system_pin(p, (uint8_t)((base + i) & 0x1F));
        if (sys < 0 || gpio_blocked(pio_num, sys)) continue;
        *mask |= (1ull << sys);
        if ((val >> i) & 1u) *data |= (1ull << sys);
    }
}

static void sticky_apply(int pio_num, pio_sm_t *s) {
    if (!((s->execctrl >> 17) & 1u)) return;
    uint64_t m = s->sticky_pins_mask;
    while (m) {
        int pin = __builtin_ctzll(m);
        m &= m - 1;
        if (!gpio_blocked(pio_num, pin))
            gpio_set_pin((uint8_t)pin, (uint8_t)((s->sticky_pins_data >> pin) & 1ull));
    }
    m = s->sticky_pindirs_mask;
    while (m) {
        int pin = __builtin_ctzll(m);
        m &= m - 1;
        if (!gpio_blocked(pio_num, pin))
            gpio_set_direction((uint8_t)pin,
                               (uint8_t)((s->sticky_pindirs_data >> pin) & 1ull));
    }
}

/* INLINE_OUT_EN deassert (EXECCTRL bits 18/23:19, datasheet register
 * description): an OUT PINS/PINDIRS write whose enable bit is 0 does
 * not write the pins and, with OUT_STICKY, deasserts the latest pin
 * write -- the sticky assertion is dropped and the previously sticky
 * pins are driven deasserted (levels 0 / directions 0). */
static void sticky_deassert(int pio_num, int is_pindir, pio_sm_t *s) {
    uint64_t *mask = is_pindir ? &s->sticky_pindirs_mask : &s->sticky_pins_mask;
    uint64_t *data = is_pindir ? &s->sticky_pindirs_data : &s->sticky_pins_data;
    uint64_t m = *mask;
    while (m) {
        int pin = __builtin_ctzll(m);
        m &= m - 1;
        if (gpio_blocked(pio_num, pin)) continue;
        if (is_pindir) gpio_set_direction((uint8_t)pin, 0);
        else gpio_set_pin((uint8_t)pin, 0);
    }
    *mask = 0;
    *data = 0;
}

/* Execution modes (datasheet 11.5.7):
 * NORMAL: fetched from instruction memory; PC advances/wraps at the end.
 * FORCED: written to SMx_INSTR; PC does not advance (unless the instr
 *         jumps / writes PC), delay cycles are ignored.
 * LATCH:  an OUT/MOV EXEC executee; PC does not advance (unless jump/PC
 *         write), its own delay cycles apply. */
#define PIO_EXEC_NORMAL 0
#define PIO_EXEC_FORCED 1
#define PIO_EXEC_LATCH  2

static void pio_sm_exec_internal(int pio_num, int sm_num, uint16_t instr, int mode);

void pio_sm_exec(int pio_num, int sm_num, uint16_t instr) {
    pio_sm_exec_internal(pio_num, sm_num, instr, PIO_EXEC_NORMAL);
}

static void pio_sm_exec_internal(int pio_num, int sm_num, uint16_t instr, int mode) {
    pio_block_t *p = &pio_state[pio_num];
    pio_sm_t *s = &p->sm[sm_num];

    sm_sync_fifo_joins(s);
    /* One input-synchronizer advance per execution cycle (see
     * sm_advance_input_sync). Must precede any input sampling below. */
    sm_advance_input_sync(pio_num, s);

    uint8_t opcode = (instr >> 13) & 0x07;
    uint8_t arg = instr & 0xFF;  /* Lower 8 bits */

    /* Delay / side-set field (bits [12:8], datasheet 11.5.1). The field
     * layout is fixed by PINCTRL_SIDESET_COUNT (N, inclusive of the
     * optional enable bit): data occupies the top N bits (top N-1 below
     * the enable bit when SIDE_EN), delay the remaining 5-N bits --
     * regardless of the enable value. Side-set application is deferred
     * until after the main instruction writes (side-set wins on overlap
     * within one SM) but still happens on stalling instructions. */
    int ss_apply = 0, ss_pindir = 0;
    uint8_t ss_base = (uint8_t)((s->pinctrl >> 10) & 0x1F);
    uint8_t ss_n = 0;
    uint32_t ss_data = 0;
    uint8_t delay = 0;
    {
        int ss_count = (s->pinctrl >> 29) & 0x07;
        if (ss_count > 5) ss_count = 5;
        int side_en = (s->execctrl >> 30) & 1;
        ss_pindir = (s->execctrl >> 29) & 1;
        uint8_t ds = (uint8_t)((instr >> 8) & 0x1F);
        if (ss_count == 0) {
            delay = ds;
        } else {
            int delay_bits = 5 - ss_count;
            delay = delay_bits ? (uint8_t)(ds & ((1u << delay_bits) - 1u)) : 0;
            if (side_en) {
                if (ds & 0x10) {
                    int n = ss_count - 1;  /* data pins below the enable bit */
                    if (n > 0) {
                        ss_apply = 1;
                        ss_n = (uint8_t)n;
                        ss_data = (ds >> delay_bits) & ((1u << n) - 1u);
                    }
                }
            } else {
                ss_apply = 1;
                ss_n = (uint8_t)ss_count;
                ss_data = (ds >> delay_bits) & ((1u << ss_count) - 1u);
            }
        }
    }
    /* SM_INSTR-written instructions ignore delay cycles (11.5.7). */
    s->delay_count = (mode == PIO_EXEC_FORCED) ? 0 : delay;

#define APPLY_SIDESET() do { \
        if (ss_apply) { \
            if (ss_pindir) write_pindirs(pio_num, p, ss_base, ss_n, ss_data); \
            else write_pins(pio_num, p, ss_base, ss_n, ss_data); \
        } \
    } while (0)

    s->stalled = 0;

    switch (opcode) {

    /* ----------------------------------------------------------------
     * JMP: condition, address
     * [7:5] = condition, [4:0] = address
     * ---------------------------------------------------------------- */
    case PIO_OP_JMP: {
        uint8_t cond = (arg >> 5) & 0x07;
        uint8_t addr = arg & 0x1F;
        int take = 0;
        switch (cond) {
        case 0: take = 1; break;                    /* always */
        case 1: take = (s->x == 0); break;          /* !X (X is zero) */
        /* X--/Y--: branch iff the register is initially nonzero, and
         * ALWAYS decrement (datasheet 11.4.2.2: "The decrement is not
         * conditional on the current value"). A loop that falls through
         * therefore leaves the counter at 0xFFFFFFFF, as on silicon. */
        case 2: take = (s->x != 0); s->x--; break;  /* X-- */
        case 3: take = (s->y == 0); break;          /* !Y */
        case 4: take = (s->y != 0); s->y--; break;  /* Y-- */
        case 5: take = (s->x != s->y); break;       /* X!=Y */
        case 6: {
            /* PIN: branch on EXECCTRL_JMP_PIN (internal pin space) */
            uint8_t jmp_pin = (uint8_t)((s->execctrl >> 24) & 0x1F);
            take = read_internal_pin(pio_num, p, s, jmp_pin);
            break;
        }
        case 7: take = (s->osr_count < sm_pull_thresh(s)); break; /* !OSRE (OSR not empty) */
        }
        if (take) {
            s->pc = addr;
        } else if (mode == PIO_EXEC_NORMAL) {
            sm_advance_pc(s);
        }
        /* FORCED/LATCH executees never advance PC on a non-taken branch */
        APPLY_SIDESET();
        return;  /* PC already handled */
    }

    /* ----------------------------------------------------------------
     * WAIT: polarity, source, index
     * [7] = polarity, [6:5] = source, [4:0] = index
     * ---------------------------------------------------------------- */
    case PIO_OP_WAIT: {
        uint8_t polarity = (arg >> 7) & 1;
        uint8_t source = (arg >> 5) & 0x03;
        uint8_t index = arg & 0x1F;
        int condition_met = 0;

        switch (source) {
        case 0: /* GPIO: internal pin index (absolute in PIO pin space;
                 * RP2350 GPIOBASE offsets it to the system pin) */
            condition_met = (read_internal_pin(pio_num, p, s, index) == polarity);
            break;
        case 1: /* PIN: IN-base + index, wrapping in internal space;
                 * beyond IN_COUNT (RP2350) the pin reads 0 */
            if (membus_rp2350_mode && index >= sm_in_count(s))
                condition_met = (0 == polarity);
            else
                condition_met = (read_internal_pin(pio_num, p, s,
                               (uint8_t)((sm_in_base(s) + index) & 0x1F))
                                 == polarity);
            break;
        case 2: { /* IRQ flag (full index decode incl. REL/PREV/NEXT) */
            int blk, flag;
            decode_irq_index(pio_num, sm_num, index, &blk, &flag);
            int lvl = (pio_state[blk].irq & (1u << flag)) ? 1 : 0;
            condition_met = (lvl == polarity);
            if (condition_met && polarity) {
                pio_state[blk].irq &= ~(1u << flag);  /* Auto-clear on wait */
            }
            break;
        }
        default: /* 3: JMPPIN (RP2350 v1): EXECCTRL_JMP_PIN + index(0-3) */
            if (membus_rp2350_mode) {
                uint8_t jmp_pin = (uint8_t)((s->execctrl >> 24) & 0x1F);
                condition_met = (read_internal_pin(pio_num, p, s,
                               (uint8_t)((jmp_pin + (index & 0x03)) & 0x1F))
                                 == polarity);
            } else {
                condition_met = 1;  /* reserved on v0: legacy pass-through */
            }
            break;
        }

        if (!condition_met) {
            APPLY_SIDESET();
            s->stalled = 1;
            return;  /* Don't advance PC */
        }
        break;
    }

    /* ----------------------------------------------------------------
     * IN: source, bit_count
     * [7:5] = source, [4:0] = bit_count (0 means 32)
     * ---------------------------------------------------------------- */
    case PIO_OP_IN: {
        uint8_t source = (arg >> 5) & 0x07;
        uint8_t bit_count = arg & 0x1F;
        if (bit_count == 0) bit_count = 32;

        uint32_t data = 0;
        switch (source) {
        case 0: data = read_in_pins(pio_num, p, s, bit_count); break;  /* PINS */
        case 1: data = s->x; break;           /* X */
        case 2: data = s->y; break;           /* Y */
        case 3: data = 0; break;              /* NULL (zeros) */
        case 6: data = s->isr; break;         /* ISR */
        case 7: data = s->osr; break;         /* OSR */
        default: data = 0; break;             /* 4/5 reserved */
        }

        /* Mask to bit_count bits */
        if (bit_count < 32) data &= (1u << bit_count) - 1;

        /* Autopush stall check BEFORE shifting (datasheet 11.5.4.1): if
         * this IN would reach the push threshold and the RX FIFO is full,
         * the instruction stalls and re-executes next cycle -- the shift
         * must not happen twice. */
        uint32_t new_count = (uint32_t)s->isr_count + bit_count;
        if (new_count > 32) new_count = 32;
        if (sm_autopush(s) && new_count >= sm_push_thresh(s) &&
            fifo_full(&s->rx_fifo)) {
            fdebug_set(p, sm_num, PIO_FDEBUG_RXSTALL_SHIFT);
            APPLY_SIDESET();
            s->stalled = 1;
            return;
        }

        /* Shift into ISR (32-bit shifts guarded: shifting a 32-bit value
         * by 32 is UB in C and yields the source unchanged here) */
        if (sm_in_shift_right(s)) {
            if (bit_count == 32) s->isr = data;
            else s->isr = (s->isr >> bit_count) | (data << (32 - bit_count));
        } else {
            if (bit_count == 32) s->isr = data;
            else s->isr = (s->isr << bit_count) | data;
        }
        s->isr_count = (uint8_t)new_count;

        /* Autopush (pre-checked above, so the push cannot fail here) */
        if (sm_autopush(s) && s->isr_count >= sm_push_thresh(s)) {
            if (fifo_push(&s->rx_fifo, s->isr)) {
                s->isr = 0;
                s->isr_count = 0;
            }
        }
        break;
    }

    /* ----------------------------------------------------------------
     * OUT: destination, bit_count
     * [7:5] = destination, [4:0] = bit_count (0 means 32)
     * ---------------------------------------------------------------- */
    case PIO_OP_OUT: {
        uint8_t dest = (arg >> 5) & 0x07;
        uint8_t bit_count = arg & 0x1F;
        if (bit_count == 0) bit_count = 32;

        /* Autopull pre-check (datasheet 11.5.4.2): on an OUT cycle where
         * the OSR shift count has already reached the pull threshold,
         * the state machine pulls a fresh word (stalling this cycle --
         * it cannot fill an empty OSR and OUT it on the same cycle) or
         * stalls on an empty TX FIFO. A simultaneous post-OUT refill
         * (below) covers the threshold-crossing case. */
        if (sm_autopull(s) && s->osr_count >= sm_pull_thresh(s)) {
            uint32_t val;
            if (fifo_pop(&s->tx_fifo, &val)) {
                s->osr = val;
                s->osr_count = 0;
            } else {
                fdebug_set(p, sm_num, PIO_FDEBUG_TXSTALL_SHIFT);
            }
            APPLY_SIDESET();
            s->stalled = 1;
            return;
        }

        /* Extract data from OSR (32-bit shifts guarded against UB) */
        uint32_t data;
        if (sm_out_shift_right(s)) {
            data = (bit_count == 32) ? s->osr
                                     : (s->osr & ((1u << bit_count) - 1u));
            s->osr = (bit_count == 32) ? 0 : (s->osr >> bit_count);
        } else {
            data = (bit_count == 32) ? s->osr : (s->osr >> (32 - bit_count));
            s->osr = (bit_count == 32) ? 0 : (s->osr << bit_count);
        }
        uint32_t noc = (uint32_t)s->osr_count + bit_count;
        s->osr_count = (uint8_t)(noc > 32 ? 32 : noc);

        /* Simultaneous post-OUT autopull refill */
#define OUT_POST_REFILL() do { \
            if (sm_autopull(s) && s->osr_count >= sm_pull_thresh(s) && \
                !fifo_empty(&s->tx_fifo)) { \
                uint32_t v_; \
                if (fifo_pop(&s->tx_fifo, &v_)) { s->osr = v_; s->osr_count = 0; } \
            } \
        } while (0)

        /* Inline OUT enable (EXECCTRL bits 18/23:19): bit OUT_EN_SEL of
         * the OUT data gates PINS/PINDIRS writes. */
        int inline_en_ok = 1;
        if ((s->execctrl & (1u << 18)) && (dest == 0 || dest == 4)) {
            uint32_t sel = (s->execctrl >> 19) & 0x1F;
            inline_en_ok = (int)((data >> sel) & 1u);
        }

        /* Route data to destination */
        switch (dest) {
        case 0: /* PINS */
            if (inline_en_ok) {
                write_pins(pio_num, p, sm_out_base(s), sm_out_count(s), data);
                sticky_capture(pio_num, 0, p, s, sm_out_base(s), sm_out_count(s), data);
            } else if ((s->execctrl >> 17) & 1u) {
                /* INLINE_OUT_EN=0 with OUT_STICKY: deassert latest write */
                sticky_deassert(pio_num, 0, s);
            }
            break;
        case 1: s->x = data; break;
        case 2: s->y = data; break;
        case 3: /* NULL (discard) */ break;
        case 4: /* PINDIRS */
            if (inline_en_ok) {
                write_pindirs(pio_num, p, sm_out_base(s), sm_out_count(s), data);
                sticky_capture(pio_num, 1, p, s, sm_out_base(s), sm_out_count(s), data);
            } else if ((s->execctrl >> 17) & 1u) {
                sticky_deassert(pio_num, 1, s);
            }
            break;
        case 5: /* PC: unconditional jump to the shifted-out address */
            OUT_POST_REFILL();
            s->pc = data & 0x1F;
            APPLY_SIDESET();
            return;
        case 6: s->isr = data; s->isr_count = bit_count; break;
        case 7: /* EXEC: latch the shifted data; it executes NEXT cycle
                 * (datasheet 11.4.5). Outer delay cycles are ignored. */
            OUT_POST_REFILL();
            s->exec_latch_instr = (uint16_t)data;
            s->exec_latch_kind = 2;
            s->exec_pending = 0;
            s->delay_count = 0;
            if (mode == PIO_EXEC_NORMAL) sm_advance_pc(s);
            APPLY_SIDESET();
            return;
        }
        OUT_POST_REFILL();
        break;
    }

    /* ----------------------------------------------------------------
     * PUSH / PULL
     * [7] = 0 for PUSH, 1 for PULL
     * [6] = if_full/if_empty flag
     * [5] = block flag
     * ---------------------------------------------------------------- */
    case PIO_OP_PUSH_PULL: {
        /* RP2350 (v1) MOV-to/from-RX encodings live in this opcode space:
         * bits7:4 = 0001 (PUT: mov rxfifo[idx], isr) / 1001 (GET: mov osr,
         * rxfifo[idx]). PUSH/PULL have bits4:0 = 00000, so bit4 selects. */
        if (membus_rp2350_mode && (arg & 0x10u) &&
            ((arg & 0xE0u) == 0x00u || (arg & 0xE0u) == 0x80u)) {
            int is_get = (arg >> 7) & 1;
            int idx = ((arg >> 3) & 1u) ? (arg & 0x03u) : (int)(s->y & 0x03u);
            if (is_get) {
                s->osr = s->rxfifo_putget[idx];
                s->osr_count = 0;  /* MOV OSR clears the output counter */
            } else {
                s->rxfifo_putget[idx] = s->isr;
            }
            break;
        }

        int is_pull = (arg >> 7) & 1;
        int ife = (arg >> 6) & 1;   /* if_full (push) / if_empty (pull) */
        int block = (arg >> 5) & 1;

        if (is_pull) {
            /* PULL: TX FIFO → OSR. With autopull enabled PULL is a no-op
             * (barrier) while the OSR is not yet at the pull threshold. */
            if (sm_autopull(s) && s->osr_count < sm_pull_thresh(s))
                break;
            if (ife && s->osr_count < sm_pull_thresh(s)) {
                /* if_empty: only pull once the threshold is reached */
                break;
            }
            uint32_t val;
            if (fifo_pop(&s->tx_fifo, &val)) {
                s->osr = val;
                s->osr_count = 0;
            } else if (block) {
                fdebug_set(p, sm_num, PIO_FDEBUG_TXSTALL_SHIFT);
                APPLY_SIDESET();
                s->stalled = 1;
                return;
            } else {
                /* Non-blocking: copy X to OSR (same as MOV OSR, X) */
                s->osr = s->x;
                s->osr_count = 0;
            }
        } else {
            /* PUSH: ISR → RX FIFO */
            if (ife && s->isr_count < sm_push_thresh(s)) {
                /* if_full: only push if ISR reached the threshold */
                break;
            }
            if (fifo_push(&s->rx_fifo, s->isr)) {
                s->isr = 0;
                s->isr_count = 0;
            } else {
                fdebug_set(p, sm_num, PIO_FDEBUG_RXSTALL_SHIFT);
                if (block) {
                    APPLY_SIDESET();
                    s->stalled = 1;
                    return;
                }
                /* Non-blocking on a full FIFO: the word is dropped but
                 * the ISR is still cleared (datasheet 11.4.6). */
                s->isr = 0;
                s->isr_count = 0;
            }
        }
        break;
    }

    /* ----------------------------------------------------------------
     * MOV: destination, op, source
     * [7:5] = destination, [4:3] = operation, [2:0] = source
     * ---------------------------------------------------------------- */
    case PIO_OP_MOV: {
        uint8_t dest = (arg >> 5) & 0x07;
        uint8_t op = (arg >> 3) & 0x03;
        uint8_t source = arg & 0x07;

        /* Read source */
        uint32_t val = 0;
        switch (source) {
        case 0: val = read_in_pins(pio_num, p, s, 32); break;  /* PINS (IN mapping) */
        case 1: val = s->x; break;
        case 2: val = s->y; break;
        case 3: val = 0; break;              /* NULL */
        case 5: val = mov_status_value(pio_num, s); break;  /* STATUS */
        case 6: val = s->isr; break;
        case 7: val = s->osr; break;
        default: val = 0; break;             /* 4 reserved */
        }

        /* Apply operation */
        switch (op) {
        case 0: /* None */ break;
        case 1: val = ~val; break;          /* Invert */
        case 2: {                           /* Bit-reverse */
            uint32_t r = 0;
            for (int i = 0; i < 32; i++)
                if (val & (1u << i)) r |= (1u << (31 - i));
            val = r;
            break;
        }
        default: break;
        }

        /* Write destination */
        switch (dest) {
        case 0: write_pins(pio_num, p, sm_out_base(s), sm_out_count(s), val); break;  /* PINS */
        case 1: s->x = val; break;
        case 2: s->y = val; break;
        case 3: /* PINDIRS (RP2350 v1 MOV destination; reserved on v0) */
            if (membus_rp2350_mode)
                write_pindirs(pio_num, p, sm_out_base(s), sm_out_count(s), val);
            break;
        case 4: /* EXEC: latch; executes next cycle, outer delay ignored */
            s->exec_latch_instr = (uint16_t)val;
            s->exec_latch_kind = 2;
            s->exec_pending = 0;
            s->delay_count = 0;
            if (mode == PIO_EXEC_NORMAL) sm_advance_pc(s);
            APPLY_SIDESET();
            return;
        case 5: s->pc = val & 0x1F; APPLY_SIDESET(); return;  /* PC */
        case 6: s->isr = val; s->isr_count = 0; break;  /* MOV ISR resets counter */
        case 7: s->osr = val; s->osr_count = 0; break;  /* MOV OSR resets counter */
        default: break;
        }
        break;
    }

    /* ----------------------------------------------------------------
     * IRQ: clear, wait, index
     * [7] = unused, [6] = clear, [5] = wait, [4:0] = index
     * ---------------------------------------------------------------- */
    case PIO_OP_IRQ: {
        int clr = (arg >> 6) & 1;
        int wait = (arg >> 5) & 1;
        uint8_t index = arg & 0x1F;

        int blk, flag;
        decode_irq_index(pio_num, sm_num, index, &blk, &flag);

        if (clr) {
            /* Clear (the Wait bit has no effect when Clear is set) */
            pio_state[blk].irq &= ~(1u << flag);
        } else if (wait && s->irq_wait_active &&
                   s->irq_wait_pio == (uint8_t)blk &&
                   s->irq_wait_flag == (uint8_t)flag) {
            /* Stalled retry of IRQ WAIT: the flag was already set by the
             * first execution; do NOT re-set it, just re-check. */
            if (pio_state[blk].irq & (1u << flag)) {
                APPLY_SIDESET();
                s->stalled = 1;
                return;
            }
            s->irq_wait_active = 0;
        } else {
            pio_state[blk].irq |= (1u << flag);
            if (wait) {
                /* Halt until the raised flag is lowered again */
                s->irq_wait_active = 1;
                s->irq_wait_pio = (uint8_t)blk;
                s->irq_wait_flag = (uint8_t)flag;
                APPLY_SIDESET();
                s->stalled = 1;
                return;
            }
        }
        break;
    }

    /* ----------------------------------------------------------------
     * SET: destination, data
     * [7:5] = destination, [4:0] = data (5-bit immediate)
     * ---------------------------------------------------------------- */
    case PIO_OP_SET: {
        uint8_t dest = (arg >> 5) & 0x07;
        uint32_t data = arg & 0x1F;

        /* SET destinations follow the shared pio_src_dest enum
         * (pico-sdk hardware/pio_instructions.h): 0=PINS, 1=X, 2=Y,
         * 4=PINDIRS. (3/5/6/7 carry _PIO_INVALID_SET_DEST and are
         * UNPREDICTABLE on silicon — ignored here, never aliased.) */
        switch (dest) {
        case 0:
            write_pins(pio_num, p, sm_set_base(s), sm_set_count(s), data);
            sticky_capture(pio_num, 0, p, s, sm_set_base(s), sm_set_count(s), data);
            break;                                                           /* PINS */
        case 1: s->x = data; break;                                          /* X */
        case 2: s->y = data; break;                                          /* Y */
        case 4:
            write_pindirs(pio_num, p, sm_set_base(s), sm_set_count(s), data);
            sticky_capture(pio_num, 1, p, s, sm_set_base(s), sm_set_count(s), data);
            break;                                                           /* PINDIRS */
        default: break;
        }
        break;
    }

    } /* switch opcode */

    /* Side-set applies after the main writes (wins on overlap), then PC
     * advances for instruction-memory fetches only. FORCED (SM_INSTR) and
     * LATCH (EXEC executee) executions never advance PC implicitly. */
    APPLY_SIDESET();
    if (mode == PIO_EXEC_NORMAL)
        sm_advance_pc(s);
#undef APPLY_SIDESET
}

/* ========================================================================
 * PIO Step: execute one cycle for all enabled SMs
 * ======================================================================== */

/* Pin-write priority (datasheet 11.5.6.1): within one PIO block and one
 * cycle, per GPIO the highest-numbered SM's write wins (levels and
 * directions arbitrated separately). The sequential SM0..SM3 order
 * below reproduces exactly that within a block: later SMs overwrite
 * earlier ones in the shared pad latches, mirroring the hardware
 * priority mux for writes landing in the same cycle. Cross-block, the
 * pad mux is the IO_BANK0 FUNCSEL (only the selected PIO reaches the
 * pad); this emulator drives one shared latch per pin and does not gate
 * writes by FUNCSEL (guests and tests routinely drive PIO pins without
 * programming FUNCSEL, matching the pre-existing SIO-shared model), so
 * across blocks the last-executed block in this loop wins. Left as-is
 * deliberately; see test_pio_pin_priority_blocks_sms for the pinned
 * observable behavior. */
void pio_step(void) {
    int nblocks = num_pio_blocks_active();
    for (int b = 0; b < nblocks; b++) {
        pio_block_t *p = &pio_state[b];
        /* Idle-block fast path: no SM enabled, no EXEC/SM_INSTR latch
         * pending in any SM, and no IRQ armed (INTE==0 makes
         * pio_check_irq a no-op by construction). The only state that
         * must still advance is the free-running clock divider
         * accumulator (its due pulses are dropped while disabled);
         * FIFO-join sync stays on the register-access paths that
         * already perform it, and the IRQ check resumes the cycle
         * the guest arms INTE via the normal path below. */
        if (p->ctrl == 0 && p->irq0_inte == 0 && p->irq1_inte == 0 &&
            !p->sm[0].exec_latch_kind && !p->sm[1].exec_latch_kind &&
            !p->sm[2].exec_latch_kind && !p->sm[3].exec_latch_kind) {
            for (int sm = 0; sm < PIO_NUM_SM; sm++) {
                pio_sm_t *s = &p->sm[sm];
                uint16_t clk_int = (s->clkdiv >> 16) & 0xFFFF;
                uint8_t clk_frac = (s->clkdiv >> 8) & 0xFF;
                if (clk_int != 1 || clk_frac != 0) {
                    uint32_t effective_int = (clk_int == 0) ? 65536u : clk_int;
                    uint32_t divisor_fp = (effective_int << 8) | clk_frac;
                    s->clk_frac_acc += 256;
                    if (s->clk_frac_acc >= divisor_fp)
                        s->clk_frac_acc -= divisor_fp;
                }
            }
            continue;
        }
        for (int sm = 0; sm < PIO_NUM_SM; sm++) {
            pio_sm_t *s = &p->sm[sm];
            sm_sync_fifo_joins(s);

            /* Clock divider (16.8 fixed point): accrue 1.0 per system
             * cycle; due when acc >= divisor, then acc -= divisor.
             * Phase starts at 0 on CLKDIV_RESTART (matching hardware-
             * checked sequences e.g. /2: exec on cycles 2,4,6...;
             * /1.5: 2,3,5,7...). INT=0 means 65536. The divider is
             * FREE-RUNNING (datasheet CTRL_CLKDIV_RESTART note:
             * "setting/clearing SM_ENABLE does not stop the clock
             * divider"), so the accumulator advances even while the SM
             * is disabled; due pulses are simply dropped. */
            uint16_t clk_int = (s->clkdiv >> 16) & 0xFFFF;
            uint8_t clk_frac = (s->clkdiv >> 8) & 0xFF;
            int due = 1;
            if (clk_int != 1 || clk_frac != 0) {
                uint32_t effective_int = (clk_int == 0) ? 65536u : clk_int;
                uint32_t divisor_fp = (effective_int << 8) | clk_frac;
                s->clk_frac_acc += 256;
                if (s->clk_frac_acc >= divisor_fp) {
                    s->clk_frac_acc -= divisor_fp;
                    due = 1;
                } else {
                    due = 0;
                }
            }

            /* SM_INSTR latch: executes even while the SM is disabled and
             * bypasses the clock divider and delay counter (11.5.7). If
             * it stalls it stays latched (EXEC_STALLED) and retries. */
            if (s->exec_latch_kind == 1) {
                uint16_t instr = s->exec_latch_instr;
                uint8_t kind = s->exec_latch_kind;
                s->exec_latch_kind = 0;
                s->exec_pending = 0;
                pio_sm_exec_internal(b, sm, instr, PIO_EXEC_FORCED);
                if (s->stalled) {
                    s->exec_latch_kind = kind;
                    s->exec_pending = 1;
                }
                continue;
            }

            if (!(p->ctrl & (1u << sm))) continue;  /* SM not enabled */
            if (!due) continue;                     /* divider not due */

            /* OUT_STICKY re-assertion on every SM cycle (before this
             * cycle's own writes, which may then override it) */
            sticky_apply(b, s);

            /* EXEC executee latch: runs on this cycle instead of a fetch */
            if (s->exec_latch_kind == 2) {
                uint16_t instr = s->exec_latch_instr;
                s->exec_latch_kind = 0;
                pio_sm_exec_internal(b, sm, instr, PIO_EXEC_LATCH);
                if (s->stalled)
                    s->exec_latch_kind = 2;  /* retry next cycle */
                continue;
            }

            /* Skip if stalled: re-execute the same instruction. Delay
             * cycles do not begin until the stall clears. */
            if (s->stalled) {
                uint16_t instr = p->instr_mem[s->pc] & 0xFFFF;
                pio_sm_exec(b, sm, instr);
                continue;
            }

            /* Delay cycles from the previous instruction's delay field */
            if (s->delay_count > 0) {
                s->delay_count--;
                continue;
            }

            /* Async autopull on non-OUT cycles (11.5.4.2): refill the
             * OSR before a non-OUT instruction when the threshold has
             * been reached and TX data is available. */
            uint16_t instr = p->instr_mem[s->pc] & 0xFFFF;
            if (sm_autopull(s) && s->osr_count >= sm_pull_thresh(s) &&
                ((instr >> 13) & 0x07) != PIO_OP_OUT &&
                !fifo_empty(&s->tx_fifo)) {
                uint32_t val;
                if (fifo_pop(&s->tx_fifo, &val)) {
                    s->osr = val;
                    s->osr_count = 0;
                }
            }

            /* Fetch and execute from instruction memory */
            s->addr = s->pc;  /* Update addr register (visible to CPU) */
            pio_sm_exec(b, sm, instr);
        }
        /* Check IRQs after stepping all SMs in this block */
        pio_check_irq(b);
    }
}

/* Batched pio_step(): advance n system cycles. Exact equivalent of n
 * pio_step() calls: when every block is idle (the pio_step fast path:
 * no SM enabled, no latch pending, no IRQ armed) the divider accrual
 * is done arithmetically in one step — nothing else can change state
 * without a guest register write, and no writes happen mid-batch.
 * Otherwise loop the per-cycle step (active SM work is identical). */
void pio_step_cycles(uint32_t n) {
    if (!n) return;
    if (n == 1) { pio_step(); return; }
    int nblocks = num_pio_blocks_active();
    int all_idle = 1;
    for (int b = 0; b < nblocks; b++) {
        pio_block_t *p = &pio_state[b];
        if (!(p->ctrl == 0 && p->irq0_inte == 0 && p->irq1_inte == 0 &&
              !p->sm[0].exec_latch_kind && !p->sm[1].exec_latch_kind &&
              !p->sm[2].exec_latch_kind && !p->sm[3].exec_latch_kind)) {
            all_idle = 0;
            break;
        }
    }
    if (all_idle) {
        for (int b = 0; b < nblocks; b++) {
            pio_block_t *p = &pio_state[b];
            for (int sm = 0; sm < PIO_NUM_SM; sm++) {
                pio_sm_t *s = &p->sm[sm];
                uint16_t clk_int = (s->clkdiv >> 16) & 0xFFFF;
                uint8_t clk_frac = (s->clkdiv >> 8) & 0xFF;
                if (clk_int != 1 || clk_frac != 0) {
                    uint32_t effective_int = (clk_int == 0) ? 65536u : clk_int;
                    uint32_t divisor_fp = (effective_int << 8) | clk_frac;
                    s->clk_frac_acc =
                        (uint32_t)(((uint64_t)s->clk_frac_acc + 256ull * n) % divisor_fp);
                }
            }
        }
        return;
    }
    for (uint32_t i = 0; i < n; i++) pio_step();
}

/* ========================================================================
 * Init
 * ======================================================================== */

void pio_init(void) {
    memset(pio_state, 0, sizeof(pio_state));
    for (int b = 0; b < PIO_NUM_BLOCKS; b++) {
        for (int sm = 0; sm < PIO_NUM_SM; sm++) {
            /* Default CLKDIV: INT=1, FRAC=0 (run every cycle) */
            pio_state[b].sm[sm].clkdiv = (1u << 16);
            /* Default EXECCTRL: WRAP_TOP=31, STATUS_SEL=0 */
            pio_state[b].sm[sm].execctrl = (31u << 12);  /* wrap_top=31 */
            /* Default SHIFTCTRL: PULL_THRESH=0, PUSH_THRESH=0, both autopush/pull off */
            pio_state[b].sm[sm].shiftctrl = (1u << 18) | (1u << 19);  /* IN/OUT shift right */
            pio_state[b].sm[sm].tx_fifo.eff_depth = -1;
            pio_state[b].sm[sm].rx_fifo.eff_depth = -1;
        }
    }
}

/* ========================================================================
 * Address Matching
 * ======================================================================== */

int pio_match(uint32_t addr) {
    uint32_t base = addr & ~0x3000;  /* Strip atomic alias bits */
    if (base >= PIO0_BASE && base < PIO0_BASE + PIO_BLOCK_SIZE)
        return 0;
    if (base >= PIO1_BASE && base < PIO1_BASE + PIO_BLOCK_SIZE)
        return 1;
    if (base >= PIO2_BASE && base < PIO2_BASE + PIO_BLOCK_SIZE)
        return 2;  /* PIO2: RP2350 only */
    return -1;
}

/* ========================================================================
 * Register Read
 * ======================================================================== */

uint32_t pio_read32(int pio_num, uint32_t offset) {
    pio_block_t *p = &pio_state[pio_num];

    for (int sm = 0; sm < PIO_NUM_SM; sm++)
        sm_sync_fifo_joins(&p->sm[sm]);

    /* RP2350 (v1) relocated/extended register window at 0x128+ */
    if (membus_rp2350_mode && offset >= PIO_RXF_PUTGET_BASE) {
        if (offset < PIO_GPIOBASE) {
            int sm = (int)((offset - PIO_RXF_PUTGET_BASE) / 0x10);
            int idx = (int)(((offset - PIO_RXF_PUTGET_BASE) / 4) & 0x03);
            uint32_t sc = p->sm[sm].shiftctrl;
            int put = (sc >> 15) & 1, get = (sc >> 14) & 1;
            /* System access only when exactly one of PUT/GET is set */
            if (put ^ get)
                return p->sm[sm].rxfifo_putget[idx];
            return 0;
        }
        if (offset == PIO_GPIOBASE)
            return p->gpio_base & 0x10u;
        switch (offset) {
        case PIO_INTR_RP2350:    return pio_compute_intr(p);
        case PIO_IRQ0_INTE_RP2350: return p->irq0_inte;
        case PIO_IRQ0_INTF_RP2350: return p->irq0_intf;
        case PIO_IRQ0_INTS_RP2350:
            return (pio_compute_intr(p) | p->irq0_intf) & p->irq0_inte;
        case PIO_IRQ1_INTE_RP2350: return p->irq1_inte;
        case PIO_IRQ1_INTF_RP2350: return p->irq1_intf;
        case PIO_IRQ1_INTS_RP2350:
            return (pio_compute_intr(p) | p->irq1_intf) & p->irq1_inte;
        default: return 0;
        }
    }

    switch (offset) {
    case PIO_CTRL:
        return p->ctrl;

    case PIO_FSTAT: {
        /* Build FSTAT from actual FIFO state */
        uint32_t fstat = 0;
        for (int sm = 0; sm < PIO_NUM_SM; sm++) {
            /* CYW43 intercept: PIO0 SM0 reports virtual FIFO status */
            if (cyw43.enabled && pio_num == cyw43.pio_num && sm == cyw43.pio_sm) {
                /* TX always accepts (never full, always "empty" for writes) */
                fstat |= (1u << (PIO_FSTAT_TXEMPTY_SHIFT + sm));
                /* RX has data when in read phase */
                if (!cyw43_pio_rx_ready()) {
                    fstat |= (1u << (PIO_FSTAT_RXEMPTY_SHIFT + sm));
                }
                continue;
            }
            /* W6300 PIO-QSPI bridge: TX never full (bytes always
             * accepted); RX non-empty while the parser sits in the DATA
             * phase of a READ frame (on-demand serve). */
            {
                extern int w6300_pio_rx_ready(int pio_num, int sm);
                extern int w6300_pio_is_armed(int pio_num, int sm);
                if (w6300_pio_is_armed(pio_num, sm)) {
                    fstat |= (1u << (PIO_FSTAT_TXEMPTY_SHIFT + sm));
                    if (!w6300_pio_rx_ready(pio_num, sm)) {
                        fstat |= (1u << (PIO_FSTAT_RXEMPTY_SHIFT + sm));
                    }
                    continue;
                }
            }
            /* SD PIO-SPI bridge: same treatment — TX always accepts,
             * RX non-empty while card responses are queued. Without
             * this the guest's FIFO polls burn its millisecond
             * timeouts on SM-clocked garbage words (cooperative
             * stepping) and SD init aborts mid-sequence. */
            if (pio_sm_is_pio_spi(pio_num, sm)) {
                fstat |= (1u << (PIO_FSTAT_TXEMPTY_SHIFT + sm));
                /* RX empty only while CS asserted with no response
                 * queued; with CS high the guest still clocks dummy
                 * bytes whose RX reads are discarded (HW FIFO path). */
                if (sdcard_pio_bridge_cs_active() &&
                    sdcard_pio_bridge_rx_count(pio_num, sm) == 0)
                    fstat |= (1u << (PIO_FSTAT_RXEMPTY_SHIFT + sm));
                continue;
            }
            if (fifo_full(&p->sm[sm].tx_fifo))
                fstat |= (1u << (PIO_FSTAT_TXFULL_SHIFT + sm));
            if (fifo_empty(&p->sm[sm].tx_fifo))
                fstat |= (1u << (PIO_FSTAT_TXEMPTY_SHIFT + sm));
            if (fifo_full(&p->sm[sm].rx_fifo))
                fstat |= (1u << (PIO_FSTAT_RXFULL_SHIFT + sm));
            if (fifo_empty(&p->sm[sm].rx_fifo))
                fstat |= (1u << (PIO_FSTAT_RXEMPTY_SHIFT + sm));
        }
        return fstat;
    }

    case PIO_FDEBUG: {
        uint32_t fdebug_val = p->fdebug;
        /* Dynamically set TXSTALL for CYW43 SM when idle (no pending TX) */
        if (cyw43.enabled && pio_num == cyw43.pio_num && cyw43.pio_sm >= 0) {
            if (cyw43_pio_phase_is_idle())
                fdebug_val |= (1u << (24 + cyw43.pio_sm));
        }
        /* W6300 PIO-QSPI bridge: TXSTALL always set on armed SMs (the
         * driver spins on it after each DMA program step). */
        {
            extern int w6300_pio_is_armed(int pio_num, int sm);
            for (int sm = 0; sm < PIO_NUM_SM; sm++)
                if (w6300_pio_is_armed(pio_num, sm))
                    fdebug_val |= (1u << (24 + sm));
        }
        return fdebug_val;
    }

    case PIO_FLEVEL: {
        /* 4 bits per SM: [TX_level:RX_level], SM0 in lowest bits */
        uint32_t flevel = 0;
        for (int sm = 0; sm < PIO_NUM_SM; sm++) {
            uint32_t tx_lvl = p->sm[sm].tx_fifo.count & 0x0F;
            uint32_t rx_lvl = p->sm[sm].rx_fifo.count & 0x0F;
            /* W6300 bridge: on-demand RX availability (1 when the parser
             * sits in a READ DATA phase, else 0) on armed SMs */
            {
                extern int w6300_pio_rx_level(int pio_num, int sm);
                int q = w6300_pio_rx_level(pio_num, sm);
                if (q >= 0) rx_lvl = (uint32_t)(q & 0x0F);
            }
            /* SD PIO-SPI bridge: report bridge ring depth/TX drained */
            if (pio_sm_is_pio_spi(pio_num, sm)) {
                int q = sdcard_pio_bridge_rx_count(pio_num, sm);
                rx_lvl = (uint32_t)((q > 0 ? q :
                                     (sdcard_pio_bridge_cs_active() ? 0 : 1)) & 0x0F);
                tx_lvl = 0;
            }
            flevel |= (tx_lvl << (sm * 8)) | (rx_lvl << (sm * 8 + 4));
        }
        return flevel;
    }

    /* TX FIFOs: write-only, reading returns 0 */
    case PIO_TXF0: case PIO_TXF1: case PIO_TXF2: case PIO_TXF3:
        return 0;

    /* RX FIFOs: pop from SM's RX FIFO */
    case PIO_RXF0: case PIO_RXF1: case PIO_RXF2: case PIO_RXF3: {
        int sm = (offset - PIO_RXF0) / 4;
        /* CYW43 WiFi intercept: PIO0 SM0 RX returns gSPI response */
        if (cyw43.enabled && pio_num == cyw43.pio_num && sm == cyw43.pio_sm) {
            return cyw43_pio_rx_read();
        }
        /* W6300 PIO-QSPI bridge: when the parser sits in the DATA phase
         * of a READ frame, serve one model byte per RXF read (on-demand,
         * addr++). NOTE: this must come before the hardware FIFO pop —
         * the driver's DMA pulls RXF for every response byte, and the HW
         * FIFO is always empty (the PIO program is not executed, only
         * snooped). Response bytes are model register values (full
         * 8-bit); the DMA bswap only matters for multi-byte words, and
         * the driver uses DMA_SIZE_8 here, so no byte-lane shifting. */
        {
            extern int w6300_pio_rx_ready(int pio_num, int sm);
            extern uint32_t w6300_pio_rx_read(int pio_num, int sm);
            if (w6300_pio_rx_ready(pio_num, sm))
                return w6300_pio_rx_read(pio_num, sm);
        }
        /* SD PIO-SPI bridge: serve queued card responses in TX
         * order. Discard one HW FIFO word (the SM-clocked pin
         * garbage) per byte served so the SM never wedges on a full
         * RX FIFO; when no response is queued, fall through to the
         * normal FIFO pop. */
        if (pio_sm_is_pio_spi(pio_num, sm)) {
            uint8_t b;
            if (sdcard_pio_bridge_rx(pio_num, sm, &b)) {
                uint32_t dummy = 0;
                (void)fifo_pop(&p->sm[sm].rx_fifo, &dummy);
                return b;
            }
        }
        uint32_t val = 0;
        if (!fifo_pop(&p->sm[sm].rx_fifo, &val))
            fdebug_set(p, sm, PIO_FDEBUG_RXUNDER_SHIFT);
        return val;
    }

    case PIO_IRQ:
        return p->irq;

    case PIO_IRQ_FORCE:
        return p->irq_force;

    case PIO_INPUT_SYNC_BYPASS:
        return p->input_sync_bypass;

    case PIO_DBG_PADOUT:
    case PIO_DBG_PADOE: {
        /* Internal-pin-space pad levels / output enables PIO is driving
         * (bit i = internal pin i, i.e. system pin gpio_base+i). This
         * emulator drives pins through the shared GPIO latches, so the
         * debug sample reflects the current OUT/OE latch state. */
        uint32_t v = 0;
        uint32_t npins = (uint32_t)pico_chip_gpio_count();
        for (int i = 0; i < 32; i++) {
            uint32_t sys = p->gpio_base + (uint32_t)i;
            if (sys >= npins) break;
            uint32_t bit;
            if (offset == PIO_DBG_PADOUT)
                bit = (sys < 32) ? ((gpio_state.gpio_out >> sys) & 1u)
                                 : ((gpio_state.gpio_out_hi >> (sys - 32)) & 1u);
            else
                bit = (sys < 32) ? ((gpio_state.gpio_oe >> sys) & 1u)
                                 : ((gpio_state.gpio_oe_hi >> (sys - 32)) & 1u);
            if (bit) v |= (1u << i);
        }
        return v;
    }

    case PIO_DBG_CFGINFO:
        /* VERSION[31:28] (0=RP2040, 1=RP2350), IMEM_SIZE[21:16],
         * SM_COUNT[11:8], FIFO_DEPTH[5:0] */
        return (((membus_rp2350_mode ? 1u : 0u)) << 28) |
               ((uint32_t)PIO_INSTR_MEM_SIZE << 16) |
               ((uint32_t)PIO_NUM_SM << 8) |
               (uint32_t)PIO_FIFO_DEPTH;

    /* Interrupt registers */
    case PIO_INTR:
        return pio_compute_intr(p);
    case PIO_IRQ0_INTE:
        return p->irq0_inte;
    case PIO_IRQ0_INTF:
        return p->irq0_intf;
    case PIO_IRQ0_INTS:
        return (pio_compute_intr(p) | p->irq0_intf) & p->irq0_inte;
    case PIO_IRQ1_INTE:
        return p->irq1_inte;
    case PIO_IRQ1_INTF:
        return p->irq1_intf;
    case PIO_IRQ1_INTS:
        return (pio_compute_intr(p) | p->irq1_intf) & p->irq1_inte;

    default:
        break;
    }

    /* Instruction memory: 0x048 - 0x0C4 (32 words) */
    if (offset >= PIO_INSTR_MEM0 && offset < PIO_INSTR_MEM0 + PIO_INSTR_MEM_SIZE * 4) {
        int idx = (offset - PIO_INSTR_MEM0) / 4;
        return p->instr_mem[idx];
    }

    /* Per-SM registers: SM0 at 0x0C8, stride 0x18, 4 SMs */
    if (offset >= PIO_SM0_CLKDIV && offset < PIO_SM0_CLKDIV + PIO_NUM_SM * PIO_SM_STRIDE) {
        int sm = (offset - PIO_SM0_CLKDIV) / PIO_SM_STRIDE;
        int reg = (offset - PIO_SM0_CLKDIV) % PIO_SM_STRIDE;
        pio_sm_t *s = &p->sm[sm];

        switch (reg) {
        case 0x00: return s->clkdiv & 0xFFFFFF00u;  /* low byte reserved */
        case 0x04: {  /* EXECCTRL: bit31 EXEC_STALLED is read-only status */
            uint32_t v = s->execctrl & ~0x80000000u;
            if (s->exec_latch_kind && s->stalled)
                v |= 0x80000000u;
            return v;
        }
        case 0x08: return s->shiftctrl;
        case 0x0C: return s->pc;  /* ADDR = current PC */
        case 0x10:  /* SM_INSTR read: instruction at PC (or the latched
                     * stalled instruction), per datasheet */
            return s->exec_latch_kind ? s->exec_latch_instr
                                      : (p->instr_mem[s->pc] & 0xFFFFu);
        case 0x14: return s->pinctrl;
        default: return 0;
        }
    }

    return 0;
}

/* ========================================================================
 * Register Write
 * ======================================================================== */

void pio_write32(int pio_num, uint32_t offset, uint32_t val) {
    pio_block_t *p = &pio_state[pio_num];

    for (int sm = 0; sm < PIO_NUM_SM; sm++)
        sm_sync_fifo_joins(&p->sm[sm]);

    /* RP2350 (v1) relocated/extended register window at 0x128+ */
    if (membus_rp2350_mode && offset >= PIO_RXF_PUTGET_BASE) {
        if (offset < PIO_GPIOBASE) {
            int sm = (int)((offset - PIO_RXF_PUTGET_BASE) / 0x10);
            int idx = (int)(((offset - PIO_RXF_PUTGET_BASE) / 4) & 0x03);
            uint32_t sc = p->sm[sm].shiftctrl;
            int put = (sc >> 15) & 1, get = (sc >> 14) & 1;
            if (put ^ get)
                p->sm[sm].rxfifo_putget[idx] = val;
        } else if (offset == PIO_GPIOBASE) {
            p->gpio_base = val & 0x10u;  /* only bit 4 writable (0 or 16) */
        } else {
            switch (offset) {
            case PIO_IRQ0_INTE_RP2350: p->irq0_inte = val & 0xFFFF; break;
            case PIO_IRQ0_INTF_RP2350: p->irq0_intf = val & 0xFFFF; break;
            case PIO_IRQ1_INTE_RP2350: p->irq1_inte = val & 0xFFFF; break;
            case PIO_IRQ1_INTF_RP2350: p->irq1_intf = val & 0xFFFF; break;
            default: break;  /* INTR/INTS read-only */
            }
        }
        pio_check_irq(pio_num);
        return;
    }

    switch (offset) {
    case PIO_CTRL: {
        /* SM_ENABLE bits [3:0] are level state (SDK pio_sm_set_enabled
         * uses hw_set_bits/hw_clear_bits aliases, which OR/AND before
         * calling here — so a plain store of val&mask is correct). */
        p->ctrl = val & PIO_CTRL_SM_ENABLE_MASK;

        /* SM_RESTART [7:4] (strobe, self-clearing). Silicon semantics
         * (datasheet CTRL_SM_RESTART): clears the shift counters (ISR
         * count 0, OSR count 32), ISR contents, delay counter,
         * waiting-on-IRQ state, any stalled SM_INSTR/EXEC latch, and any
         * OUT_STICKY pin write. PC, OSR contents, X/Y and the FIFOs are
         * NOT affected (the SDK's pio_sm_restart helper jumps and drains
         * explicitly on top of this). */
        uint8_t restart = (val >> 4) & 0x0F;
        for (int sm = 0; sm < PIO_NUM_SM; sm++) {
            if (restart & (1u << sm)) {
                pio_sm_t *s = &p->sm[sm];
                s->stalled = 0;
                s->isr = 0;
                s->isr_count = 0;
                s->osr_count = 32;
                s->delay_count = 0;
                s->irq_wait_active = 0;
                s->exec_latch_kind = 0;
                s->exec_pending = 0;
                s->sticky_pins_mask = 0;
                s->sticky_pindirs_mask = 0;
                s->clk_frac_acc = 0;
                /* Notify CYW43 intercept of SM restart */
                if (cyw43.enabled && pio_num == cyw43.pio_num && sm == cyw43.pio_sm)
                    cyw43_pio_sm_restart();
                /* W6300 bridge parser restart (per-transaction reset):
                 * the driver calls pio_sm_restart() at the start of
                 * EVERY transaction before pushing the new frame's
                 * bytes, and pio_sm_clear_fifos() after. The armed
                 * flag is NOT touched here (it is set by PINCTRL
                 * writes at open time and persists). Parser state
                 * (phase/hdr/quad) and the setup_skip counter are reset
                 * — matching the real SM restart semantics where stale
                 * X/Y/state does not leak into the next transaction.
                 * (Reads need no queue handling: RXF serves the model
                 * on-demand, so there is nothing to preserve or drop.) */
                {
                    extern void w6300_pio_sm_restart(int pio_num, int sm);
                    w6300_pio_sm_restart(pio_num, sm);
                }
            }
        }

        /* CLKDIV_RESTART [11:8]: restart clock dividers (strobe, self-clearing) */
        uint8_t clkdiv_restart = (val >> 8) & 0x0F;
        for (int sm = 0; sm < PIO_NUM_SM; sm++) {
            if (clkdiv_restart & (1u << sm)) {
                p->sm[sm].clk_frac_acc = 0;
            }
        }

        /* RP2350 NEXTPREV operations [26:24] with PREV/NEXT masks
         * [19:16]/[23:20]: apply enable/disable/clkdiv-restart to SMs in
         * the neighbouring blocks in the same write. Disable wins over
         * enable when both bits are set. Neighbours wrap (PIO0's PREV is
         * the highest block); with 3 blocks PREV and NEXT differ. */
        if (membus_rp2350_mode &&
            (val & (PIO_CTRL_NEXTPREV_SM_ENABLE |
                    PIO_CTRL_NEXTPREV_SM_DISABLE |
                    PIO_CTRL_NEXTPREV_CLKDIV_RESTART))) {
            int nb = num_pio_blocks_active();
            int prev_blk = (pio_num + nb - 1) % nb;
            int next_blk = (pio_num + 1) % nb;
            uint32_t prev_mask = (val >> PIO_CTRL_PREV_PIO_MASK_SHIFT) & 0x0F;
            uint32_t next_mask = (val >> PIO_CTRL_NEXT_PIO_MASK_SHIFT) & 0x0F;
            if (val & PIO_CTRL_NEXTPREV_CLKDIV_RESTART) {
                for (int sm = 0; sm < PIO_NUM_SM; sm++) {
                    if (prev_mask & (1u << sm))
                        pio_state[prev_blk].sm[sm].clk_frac_acc = 0;
                    if (next_mask & (1u << sm))
                        pio_state[next_blk].sm[sm].clk_frac_acc = 0;
                }
            }
            if (val & PIO_CTRL_NEXTPREV_SM_ENABLE) {
                pio_state[prev_blk].ctrl |= prev_mask;
                pio_state[next_blk].ctrl |= next_mask;
            }
            if (val & PIO_CTRL_NEXTPREV_SM_DISABLE) {
                pio_state[prev_blk].ctrl &= ~prev_mask;
                pio_state[next_blk].ctrl &= ~next_mask;
            }
        }
        break;
    }

    case PIO_FSTAT:
        break;  /* Read-only */

    case PIO_FDEBUG:
        p->fdebug &= ~val;  /* Write-1-to-clear */
        break;

    /* TX FIFOs: push into SM's TX FIFO */
    case PIO_TXF0: case PIO_TXF1: case PIO_TXF2: case PIO_TXF3: {
        int sm = (offset - PIO_TXF0) / 4;
        /* CYW43 WiFi intercept: PIO0 SM0 TX triggers gSPI processing */
        if (cyw43.enabled && pio_num == cyw43.pio_num && sm == cyw43.pio_sm) {
            cyw43_pio_tx_write(val);
            break;
        }
        /* W6300 PIO-QSPI bridge: snoop TXF pushes on the armed SM.
         * Declared in w6300.h; internally no-ops unless the pico-w6300
         * board is on and this SM's OUT base is 18. */
        {
            extern void w6300_pio_tx_write(int pio_num, int sm, uint32_t val);
            w6300_pio_tx_write(pio_num, sm, val);
        }
        /* SD PIO-SPI bridge: forward TXF bytes to the SD card model
         * on spi_cpha0-shaped SMs (byte in the low lane for the
         * narrow-store path, top byte for MSB-justified pushes).
         * The push still lands in the HW FIFO below so the SM keeps
         * clocking (guest flow control polls FIFO status). */
        if (pio_sm_is_pio_spi(pio_num, sm)) {
            uint8_t b = (val & 0xFFFFFFu) ? (uint8_t)(val & 0xFFu)
                                          : (uint8_t)(val >> 24);
            sdcard_pio_bridge_tx(pio_num, sm, b);
        } else if (sdcard_pio_bridge_attached()) {
            static int sdtr = -1;
            if (sdtr < 0) sdtr = getenv("PICOEMU_SD_TRACE") ? 1 : 0;
            if (sdtr)
                fprintf(stderr, "[SD-PIO] TXF pio%d sm%d val=0x%08x not-shaped\n",
                        pio_num, sm, val);
        }
        if (!fifo_push(&p->sm[sm].tx_fifo, val))
            fdebug_set(p, sm, PIO_FDEBUG_TXOVER_SHIFT);
        break;
    }

    case PIO_IRQ:
        p->irq &= ~(val & 0xFF);  /* Write-1-to-clear */
        break;

    case PIO_IRQ_FORCE:
        p->irq_force = val & 0xFF;
        p->irq |= val & 0xFF;
        break;

    case PIO_INPUT_SYNC_BYPASS:
        p->input_sync_bypass = val;
        break;

    case PIO_IRQ0_INTE:
        p->irq0_inte = val & 0xFFF;
        break;
    case PIO_IRQ0_INTF:
        p->irq0_intf = val & 0xFFF;
        break;
    case PIO_IRQ1_INTE:
        p->irq1_inte = val & 0xFFF;
        break;
    case PIO_IRQ1_INTF:
        p->irq1_intf = val & 0xFFF;
        break;

    default:
        break;
    }

    /* Instruction memory */
    if (offset >= PIO_INSTR_MEM0 && offset < PIO_INSTR_MEM0 + PIO_INSTR_MEM_SIZE * 4) {
        int idx = (offset - PIO_INSTR_MEM0) / 4;
        p->instr_mem[idx] = val & 0xFFFF;
        return;
    }

    /* Per-SM registers */
    if (offset >= PIO_SM0_CLKDIV && offset < PIO_SM0_CLKDIV + PIO_NUM_SM * PIO_SM_STRIDE) {
        int sm = (offset - PIO_SM0_CLKDIV) / PIO_SM_STRIDE;
        int reg = (offset - PIO_SM0_CLKDIV) % PIO_SM_STRIDE;
        pio_sm_t *s = &p->sm[sm];

        switch (reg) {
        case 0x00: s->clkdiv = val & 0xFFFFFF00u; break;
        case 0x04: s->execctrl = val & ~0x80000000u; break;  /* EXEC_STALLED is RO */
        case 0x08: {
            uint32_t nv = val;
            /* Setting FJOIN_RX_PUT/GET clears FJOIN_TX/RX (RP2350) */
            if (membus_rp2350_mode && (nv & 0xC000u))
                nv &= ~0xC0000000u;
            /* Changing any join bit flushes both FIFOs (11.5.3) */
            if (((s->shiftctrl ^ nv) & 0xC000C000u)) {
                fifo_flush(&s->tx_fifo);
                fifo_flush(&s->rx_fifo);
            }
            s->shiftctrl = nv;
            sm_sync_fifo_joins(s);
            break;
        }
        case 0x0C: /* ADDR is read-only */ break;
        case 0x10:
            /* Writing SM_INSTR triggers forced execution.
             * W6300 bridge note: the QSPI driver loads X/Y bit-counts
             * via pio_sm_exec(pio_encode_out(...)) — OUT-to-X/Y with a
             * 32-bit count pops the TXF. Those setup words must NOT reach
             * the bridge parser, so consume them here: if the forced
             * instruction is OUT X/Y (32 bits), pop+discard one TXF word
             * instead of executing a shift that would drain real data. */
            s->instr = val & 0xFFFF;
            if (((val >> 13) & 0x07) == PIO_OP_OUT) {
                uint8_t dest = (val >> 5) & 0x07;
                uint8_t bc = val & 0x1F;
                if ((dest == 1 || dest == 2) && (bc == 0)) {
                    uint32_t drop = 0;
                    /* Consume from the HW TX FIFO first (real SM-exec
                     * pio_sm_put ordering: TXF push, then OUT exec pops
                     * it into X/Y). The driver's bit-count setup words
                     * always arrive this way in the live path. */
                    if (!fifo_pop(&s->tx_fifo, &drop)) {
                        /* Bridge queue fallback (unit-test path that
                         * writes TXF directly without a bridge-arm): */
                        extern int w6300_pio_exec_out_drop(int pio_num, int sm);
                        (void)w6300_pio_exec_out_drop(pio_num, sm);
                    }
                    break;
                }
            }
            /* Datasheet: "Write to execute an instruction immediately
             * (including jumps) and then resume execution." Execute it
             * NOW, under the PINCTRL in effect at the write: the SDK's
             * pio_sm_set_pins/pindirs helpers rely on this — they write a
             * temporary PINCTRL, exec SET PINS/PINDIRS via SM_INSTR, then
             * immediately restore PINCTRL, all within one CPU quantum.
             * Deferring to the next pio_step ran the forced instruction
             * under the restored PINCTRL (SET_COUNT=0), silently dropping
             * the pin/direction write (ws2812 OE on pin 2 never set, so
             * the side-set pin read back constant pull-up). Only a
             * stalling forced instruction stays latched for stepper
             * retry (EXEC_STALLED semantics); delay cycles are ignored
             * either way. */
            pio_sm_exec_internal(pio_num, sm, (uint16_t)(val & 0xFFFF),
                                 PIO_EXEC_FORCED);
            if (s->exec_latch_kind == 2) {
                /* OUT EXEC just latched an executee for next cycle;
                 * leave that latch alone. */
            } else if (s->stalled) {
                s->exec_latch_instr = (uint16_t)(val & 0xFFFF);
                s->exec_latch_kind = 1;
                s->exec_pending = 1;
            } else {
                s->exec_latch_kind = 0;
                s->exec_pending = 0;
            }
            break;
        case 0x14:
            s->pinctrl = val;
            /* Auto-detect CYW43 PIO/SM: SIDESET_BASE field (bits 14:10)
             * selects pin 29 (WL_CLK on Pico W). */
            if (cyw43.enabled) {
                uint8_t ss_base = (val >> 10) & 0x1F;
                if (ss_base == 29 && cyw43.pio_num < 0) {
                    cyw43.pio_num = pio_num;
                    cyw43.pio_sm = sm;
                    fprintf(stderr, "[CYW43] Auto-detected PIO%d SM%d for gSPI\n",
                            pio_num, sm);
                }
            }
            /* Notify W6300 PIO-QSPI bridge of OUT-base changes: arming
             * is OUT base == 18 (driver's sm_config_set_out_pins(...,18,4),
             * applied via pio_sm_set_config, not pio_sm_set_pindirs).
             * Declared in w6300.h; no-op unless the pico-w6300 board is on. */
            {
                extern void w6300_pio_pinctrl(int pio_num, int sm);
                w6300_pio_pinctrl(pio_num, sm);
            }
            break;
        default: break;
        }
    }

    pio_check_irq(pio_num);
}

/* ========================================================================
 * JS taps: PIO FIFO observe/inject + state readback (I2S-audio and other
 * PIO cells drive/consumed through these FIFOs; the runner owns the
 * component models, the engine is the electrical endpoint).
 * TX push feeds data TO a PIO program (e.g. I2S-out samples, WS2812
 * pixels); RX pop observes data FROM it (e.g. I2S-in samples).
 * Any out-param may be NULL. 0 ok, -1 bad index/full/empty.
 * ======================================================================== */
static pio_sm_t *pio_tap_sm(int block, int sm) {
    if (block < 0 || block >= PIO_NUM_BLOCKS) return NULL;
    if (sm < 0 || sm >= PIO_NUM_SM) return NULL;
    sm_sync_fifo_joins(&pio_state[block].sm[sm]);
    return &pio_state[block].sm[sm];
}

int picoemu_pio_tx_push(int block, int sm, uint32_t word) {
    pio_sm_t *s = pio_tap_sm(block, sm);
    if (!s) return -1;
    return fifo_push(&s->tx_fifo, word) ? 0 : -1;
}

int picoemu_pio_rx_pop(int block, int sm, uint32_t *word) {
    pio_sm_t *s = pio_tap_sm(block, sm);
    if (!s || !word) return -1;
    return fifo_pop(&s->rx_fifo, word) ? 0 : -1;
}

int picoemu_pio_state(int block, int sm, uint32_t *pc, uint32_t *txlevel,
                      uint32_t *rxlevel, int *stalled) {
    pio_sm_t *s = pio_tap_sm(block, sm);
    if (!s) return -1;
    if (pc) *pc = s->pc;
    if (txlevel) *txlevel = s->tx_fifo.count;
    if (rxlevel) *rxlevel = s->rx_fifo.count;
    if (stalled) *stalled = s->stalled ? 1 : 0;
    return 0;
}
