#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include "gpio.h"
#include "sdcard.h"
#include "qspidev.h"
#include "emulator.h"
#include "nvic.h"
#include "devtools.h"
#include "i2c.h"
#include "i2c_bitbang.h"
#include "swd.h"
#include "spi.h"
#include "timer.h"

/* RP2350A/2354A (QFN-60): HI pads 38-47 do not exist (QSPI 32-37 do);
 * mask them out of HI register storage/readback. */
static uint32_t chip_hi_mask(void) {
    return (membus_rp2350_mode && pico_chip_is_a()) ? 0x3Fu : 0xFFFFu;
}

/* pico-eth (W5500-EVB-Pico) GPIO hook. w5500.c is always linked into
 * every target (native, tests, WASM), so declare the real functions
 * directly — no weak fallback (which would shadow the board when the
 * linker prefers the weak def over the w5500.c strong one). Cost when
 * the board is off: one integer flag test in w5500_board_gpio_write. */
void w5500_board_gpio_write(uint32_t pin, uint32_t value);
int w5500_board_enabled(void);
void w6300_board_gpio_write(uint32_t pin, uint32_t value);
int w6300_board_enabled(void);
void enc28j60_board_gpio_write(uint32_t pin, uint32_t value);
int enc28j60_board_enabled(void);

/* Helper: trace GPIO changes via VCD when gpio_out is modified */
static inline void gpio_trace_changes(uint32_t old_val, uint32_t new_val) {
    if (__builtin_expect(!gpio_trace_enabled, 1)) return;
    uint32_t changed = old_val ^ new_val;
    while (changed) {
        int pin = __builtin_ctz(changed);
        gpio_trace_record((uint8_t)pin, (new_val >> pin) & 1);
        changed &= changed - 1;
    }
}

/* GPIO state */
gpio_state_t gpio_state;

/* ── Guest output edge ring ──────────────────────────────────────────────
 * A runner tick executes millions of instructions before it gets control
 * back, so any protocol carried by pin edges shorter than a tick (HC-SR04
 * TRIG 10 us, 1-Wire reset, bit-banged I2C/SPI, DHT slots, IR) collapses to
 * a single sampled level and is invisible to the host component models.
 * Record every transition of the guest-driven pad level
 * (gpio_out & gpio_oe) with the exact engine cycle stamp, so the runner can
 * replay them in order after each step slice. Only guest outputs are
 * recorded: host-injected input levels (setGpioInput/rails) must not echo
 * back as component edges. Ring entries are FIFO; on overflow the oldest
 * entry is dropped and counted so a pathological burst cannot deadlock. */
#define GPIO_EDGE_RING 8192
static uint32_t gpio_edge_mask[GPIO_EDGE_RING];
static uint32_t gpio_edge_high[GPIO_EDGE_RING];
static double   gpio_edge_cycle[GPIO_EDGE_RING];
static uint8_t  gpio_edge_kind[GPIO_EDGE_RING]; /* 0=normal edge, 1=OE-release restore edge */
static uint32_t gpio_edge_head;   /* next write */
static uint32_t gpio_edge_tail;   /* next read */
static uint32_t gpio_edge_drops;
/* Last popped entry (pop returns 1 and publishes it through these). */
static uint32_t gpio_edge_last_mask;
static uint32_t gpio_edge_last_high;
static double   gpio_edge_last_cycle;
static uint8_t  gpio_edge_last_kind;

static inline double gpio_now_cycles(void) {
    uint32_t cpus = timing_config.cycles_per_us ? timing_config.cycles_per_us : 1;
    return (double)timer_state.time_us * (double)cpus
         + (double)timing_config.cycle_accumulator;
}

static inline void gpio_edge_record_kind(uint32_t changed, uint32_t new_driven, uint8_t kind) {
    if (!changed) return;
    uint32_t next = (gpio_edge_head + 1u) % GPIO_EDGE_RING;
    if (next == gpio_edge_tail) {
        /* Full: drop the oldest, keep the newest frame intact. */
        gpio_edge_tail = (gpio_edge_tail + 1u) % GPIO_EDGE_RING;
        gpio_edge_drops++;
    }
    gpio_edge_mask[gpio_edge_head] = changed;
    gpio_edge_high[gpio_edge_head] = new_driven;
    gpio_edge_cycle[gpio_edge_head] = gpio_now_cycles();
    gpio_edge_kind[gpio_edge_head] = kind;
    gpio_edge_head = next;
}
static inline void gpio_edge_record(uint32_t changed, uint32_t new_driven) {
    gpio_edge_record_kind(changed, new_driven, 0);
}

/* Hi companion ring (pins 32-47): the low ring's 32-bit mask cannot
 * represent RP2350 GP32-47, so hi edges get their own FIFO with the
 * same entry semantics; mask/high carry pin-32 in bits 0-15. The low
 * ring ABI (pending/pop/mask/high/cycle/kind) is unchanged. Runners
 * drain both rings per tick; cross-ring ordering within one guest
 * write is moot (a single SIO write touches low XOR hi registers)
 * and timestamps (cycle) give a common time base. */
static uint32_t gpio_edge_hi_mask_r[GPIO_EDGE_RING];
static uint32_t gpio_edge_hi_high_r[GPIO_EDGE_RING];
static double   gpio_edge_hi_cycle_r[GPIO_EDGE_RING];
static uint8_t  gpio_edge_hi_kind_r[GPIO_EDGE_RING];
static uint32_t gpio_edge_hi_head, gpio_edge_hi_tail, gpio_edge_hi_drops;
static uint32_t gpio_edge_hi_last_mask, gpio_edge_hi_last_high;
static double   gpio_edge_hi_last_cycle;
static uint8_t  gpio_edge_hi_last_kind;

static inline void gpio_edge_hi_record_kind(uint32_t changed, uint32_t new_driven, uint8_t kind) {
    if (!changed) return;
    uint32_t next = (gpio_edge_hi_head + 1u) % GPIO_EDGE_RING;
    if (next == gpio_edge_hi_tail) {
        gpio_edge_hi_tail = (gpio_edge_hi_tail + 1u) % GPIO_EDGE_RING;
        gpio_edge_hi_drops++;
    }
    gpio_edge_hi_mask_r[gpio_edge_hi_head] = changed & 0xFFFFu;
    gpio_edge_hi_high_r[gpio_edge_hi_head] = new_driven & 0xFFFFu;
    gpio_edge_hi_cycle_r[gpio_edge_hi_head] = gpio_now_cycles();
    gpio_edge_hi_kind_r[gpio_edge_hi_head] = kind;
    gpio_edge_hi_head = next;
}
static inline void gpio_edge_hi_record(uint32_t changed, uint32_t new_driven) {
    gpio_edge_hi_record_kind(changed, new_driven, 0);
}

void gpio_edges_reset(void) {
    gpio_edge_head = 0;
    gpio_edge_tail = 0;
    gpio_edge_drops = 0;
    gpio_edge_last_mask = 0;
    gpio_edge_last_high = 0;
    gpio_edge_last_cycle = 0;
    gpio_edge_last_kind = 0;
    gpio_edge_hi_head = 0;
    gpio_edge_hi_tail = 0;
    gpio_edge_hi_drops = 0;
    gpio_edge_hi_last_mask = 0;
    gpio_edge_hi_last_high = 0;
    gpio_edge_hi_last_cycle = 0;
    gpio_edge_hi_last_kind = 0;
}

int picoemu_gpio_edge_pending(void) {
    return (int)((gpio_edge_head + GPIO_EDGE_RING - gpio_edge_tail) % GPIO_EDGE_RING);
}

/* Pop the oldest edge. Returns 0 when the ring is empty; on 1, read the
 * entry with picoemu_gpio_edge_mask/high/cycle. */
int picoemu_gpio_edge_pop(void) {
    if (gpio_edge_tail == gpio_edge_head) return 0;
    gpio_edge_last_mask = gpio_edge_mask[gpio_edge_tail];
    gpio_edge_last_high = gpio_edge_high[gpio_edge_tail];
    gpio_edge_last_cycle = gpio_edge_cycle[gpio_edge_tail];
    gpio_edge_last_kind = gpio_edge_kind[gpio_edge_tail];
    gpio_edge_tail = (gpio_edge_tail + 1u) % GPIO_EDGE_RING;
    return 1;
}

uint32_t picoemu_gpio_edge_mask(void) { return gpio_edge_last_mask; }
uint32_t picoemu_gpio_edge_high(void) { return gpio_edge_last_high; }
double picoemu_gpio_edge_cycle(void) { return gpio_edge_last_cycle; }
uint32_t picoemu_gpio_edge_kind(void) { return gpio_edge_last_kind; }
uint32_t picoemu_gpio_edge_drops(void) { return gpio_edge_drops; }

int picoemu_gpio_edge_hi_pending(void) {
    return (int)((gpio_edge_hi_head + GPIO_EDGE_RING - gpio_edge_hi_tail) % GPIO_EDGE_RING);
}
int picoemu_gpio_edge_hi_pop(void) {
    if (gpio_edge_hi_tail == gpio_edge_hi_head) return 0;
    gpio_edge_hi_last_mask = gpio_edge_hi_mask_r[gpio_edge_hi_tail];
    gpio_edge_hi_last_high = gpio_edge_hi_high_r[gpio_edge_hi_tail];
    gpio_edge_hi_last_cycle = gpio_edge_hi_cycle_r[gpio_edge_hi_tail];
    gpio_edge_hi_last_kind = gpio_edge_hi_kind_r[gpio_edge_hi_tail];
    gpio_edge_hi_tail = (gpio_edge_hi_tail + 1u) % GPIO_EDGE_RING;
    return 1;
}
uint32_t picoemu_gpio_edge_hi_mask(void) { return gpio_edge_hi_last_mask; }
uint32_t picoemu_gpio_edge_hi_high(void) { return gpio_edge_hi_last_high; }
double picoemu_gpio_edge_hi_cycle(void) { return gpio_edge_hi_last_cycle; }
uint32_t picoemu_gpio_edge_hi_kind(void) { return gpio_edge_hi_last_kind; }
uint32_t picoemu_gpio_edge_hi_drops(void) { return gpio_edge_hi_drops; }

/* Pins the emulator itself drives as inputs (W5500 INTn GPIO21,
 * CYW43 HOST_WAKE GPIO24, ...): guest OE/OUT writes must never be
 * allowed to overwrite the driven level. Without this, any guest that
 * configures the line as an output (e.g. Arduino gpio_init + INPUT
 * + attachInterrupt still leaves OE set on some paths, or a stale
 * OUT=0 mirrored into IN by gpio_sync_in_to_out) clobbers the
 * emulator-driven level: effective-pins goes to OUT and the OFFER
 * IRQ never reaches the guest (ioLibrary DHCP stalls after
 * DISCOVER). Driven pins keep their emulator level in gpio_in and
 * read from it regardless of OE. */
static uint32_t gpio_driven_mask = 0;

void gpio_mark_driven(uint8_t pin) {
    if (pin < NUM_GPIO_PINS) gpio_driven_mask |= (1u << (uint32_t)pin);
}

void gpio_unmark_driven(uint8_t pin) {
    if (pin < NUM_GPIO_PINS) gpio_driven_mask &= ~(1u << (uint32_t)pin);
}

/* Force an input-latch level with no edge/IRQ side effects: models a
 * slave device pulling an open-drain line (bit-bang I2C ACK/data bits).
 * Unlike gpio_set_input_pin (board lines: fires GPIO IRQs), this is
 * silent — the guest samples the level, it does not interrupt on it.
 * Board-driven lines (driven_mask) win over slaves. */
void gpio_inject_level(uint8_t pin, uint8_t value) {
    if (pin >= 32) return;
    uint32_t mask = 1u << (uint32_t)pin;
    if (gpio_driven_mask & mask) return;
    if (value) gpio_state.gpio_in |= mask;
    else gpio_state.gpio_in &= ~mask;
}

/* Sync the IN latch to the OUT latch for pins becoming outputs (mask).
 * Real silicon: IN reads the driven pad for output pins. Without this, a
 * pin left high in IN by an earlier input phase shadows the new OUT level
 * through the OE-gated effective rule and bit-banged CS never asserts.
 * No INTR/edge side effects: direction changes are not transitions.
 * NOTE: gpio_reset() memsets state to 0, but the IN pull for undriven
 * pins must read HIGH (pull-up): the reset default below sets IN=1 for
 * all pins, and the attach path re-syncs CS/RST to their driven levels.
 * The earlier default (IN=0) is what wedged CS low after the first
 * OUT_SET: OE_SET synced IN:=OUT(0) over the pulled-high attach state.
 * Driven input pins are excluded (see gpio_driven_mask). */
static void gpio_sync_in_to_out(uint32_t mask) {
    uint32_t m = mask & ~gpio_driven_mask;
    if (gpio_state.gpio_out & m)
        gpio_state.gpio_in |= m;
    else
        gpio_state.gpio_in &= ~m;
}

/* Initialize GPIO subsystem */
void gpio_init(void) {
    gpio_reset();
}

/* Reset GPIO to power-on defaults */
void gpio_reset(void) {
    memset(&gpio_state, 0, sizeof(gpio_state_t));
    gpio_driven_mask = 0;
    gpio_edges_reset();

    /* Default: all pins as inputs with SIO function */
    for (int i = 0; i < NUM_GPIO_PINS; i++) {
        gpio_state.pins[i].ctrl = GPIO_FUNC_SIO;  /* Default to SIO function */
        gpio_state.pads[i] = 0x00000056;  /* Default pad config: IE=1, OD=0, PUE=1, PDE=1 */
    }

    /* All pins start as inputs (OE=0) with pull-ups: undriven IN
     * reads HIGH (0x3E-style QSPI default, pads PUE=1). IN=0 here is
     * what wedged bit-banged CS: the attach OE_SET synced IN:=OUT(0)
     * over the idle-high state and every later OUT_SET reasserted
     * against a stale-low IN latch. */
    gpio_state.gpio_oe = 0x00000000;
    gpio_state.gpio_out = 0x00000000;
    gpio_state.gpio_in = 0xFFFFFFFF;
    gpio_state.voltage_select = 0x00000001;  /* L5: default 3V3 bank voltage */

    /* SWD DP state resets with the chip (attachment kept). */
    swd_dp_reset();
}

/* Recompute INTS and signal NVIC if any interrupt is active.
 * Covers all 6 banks (48 pins) and both cores' enable masks. */
static void gpio_check_irq(void) {
    uint32_t any_active = 0;
    for (int i = 0; i < 6; i++) {
        gpio_state.proc0_ints[i] = (gpio_state.intr[i] | gpio_state.proc0_intf[i])
                                    & gpio_state.proc0_inte[i];
        gpio_state.proc1_ints[i] = (gpio_state.intr[i] | gpio_state.proc1_intf[i])
                                    & gpio_state.proc1_inte[i];
        any_active |= gpio_state.proc0_ints[i] | gpio_state.proc1_ints[i];
    }
    if (any_active) {
        /* RP2350 IO_IRQ_BANK0 is NVIC 21, RP2040 is 13 (see nvic.h).
         * nvic_signal_rp2350_irq translates in RP2350 mode so the
         * pending bit lands where the RP2350 guest enabled it
         * (Arduino M33 attachInterrupt arms ISER bit 21; firing 13
         * left the GPIO ISR permanently pending-but-disabled and
         * DHCP stalled after DISCOVER). */
        nvic_signal_rp2350_irq(IRQ_IO_IRQ_BANK0);
    }
}

/*
 * Detect GPIO edge/level events by comparing old and new pin values.
 * Sets INTR bits: per pin 4 bits = [edge_high, edge_low, level_high, level_low]
 * Level interrupts are continuously asserted while the pin is at that level.
 * Edge interrupts are latched (W1C) when a transition occurs.
 */
static void gpio_detect_events(uint32_t old_pins, uint32_t new_pins) {
    /* Recompute level interrupts from current pin state (all 6 banks) */
    for (int reg = 0; reg < 6; reg++) {
        uint32_t level_bits = 0;
        for (int bit = 0; bit < 8; bit++) {
            int pin = reg * 8 + bit;
            if (pin >= NUM_GPIO_PINS) break;
            int val = (new_pins >> pin) & 1;
            uint32_t shift = bit * 4;
            /* Level low (bit 0): pin is 0 */
            if (!val) level_bits |= (GPIO_INTR_LEVEL_LOW << shift);
            /* Level high (bit 1): pin is 1 */
            if (val)  level_bits |= (GPIO_INTR_LEVEL_HIGH << shift);
        }
        /* Level bits are not latched — recompute every time.
         * Merge with existing edge bits (which are latched/W1C). */
        uint32_t edge_mask = 0;
        for (int bit = 0; bit < 8; bit++) {
            uint32_t shift = bit * 4;
            edge_mask |= ((GPIO_INTR_EDGE_LOW | GPIO_INTR_EDGE_HIGH) << shift);
        }
        gpio_state.intr[reg] = (gpio_state.intr[reg] & edge_mask) | level_bits;
    }

    /* Detect edges from changed pins (iterate only set bits, safe for 0-31) */
    uint32_t changed = old_pins ^ new_pins;
    while (changed) {
        int pin = __builtin_ctz(changed);
        changed &= changed - 1;
        {
            int reg = pin / 8;
            int bit = pin % 8;
            uint32_t shift = (uint32_t)bit * 4u;
            int new_val = (int)((new_pins >> (uint32_t)pin) & 1u);
            if (new_val) {
                /* Rising edge */
                gpio_state.intr[reg] |= (GPIO_INTR_EDGE_HIGH << shift);
            } else {
                /* Falling edge */
                gpio_state.intr[reg] |= (GPIO_INTR_EDGE_LOW << shift);
            }
        }
    }

    gpio_check_irq();
}

/* Compute effective pin values (what SIO_GPIO_IN would return).
 * Canonical model: a pin reads from OUT iff its OE bit is set, else
 * from IN. OE is the output-enable — OUT without OE does not drive.
 * Firmware bit-bangs CSn/RSTn via gpio_put after gpio_set_dir(OUT),
 * exactly like real silicon; the pico-eth tests do the same.
 * EXCEPTION: emulator-driven input pins (gpio_driven_mask: W5500 INTn,
 * CYW43 HOST_WAKE) always read their driven IN level — guest OE/OUT
 * state must not clobber an external device's line (see above). */
uint32_t gpio_effective_pins(void) {
    return (gpio_state.gpio_out & gpio_state.gpio_oe & ~gpio_driven_mask) |
           (gpio_state.gpio_in & ~(gpio_state.gpio_oe & ~gpio_driven_mask));
}

/* Effective hi-pin (32-47) levels, bits 0-15 = pins 32-47. Mirrors
 * gpio_effective_pins; emulator-driven hi inputs do not exist as a
 * class (QSPI HI_IN is computed at read time), so no driven mask. */
static inline uint32_t gpio_effective_hi(void) {
    return ((gpio_state.gpio_out_hi & gpio_state.gpio_oe_hi) |
            (gpio_state.gpio_in_hi & ~gpio_state.gpio_oe_hi)) & 0xFFFFu;
}

/* Latch hi-pin IRQ bits (edge + level) for old->new effective change.
 * Shared by the SIO HI write path and the hi helpers below. */
static void gpio_hi_detect_irq(uint32_t old_hi, uint32_t new_hi) {
    uint32_t chg = old_hi ^ new_hi;
    while (chg) {
        int b = __builtin_ctz(chg);
        chg &= chg - 1;
        int pin = 32 + b;
        int reg = pin / 8;
        int bit = pin % 8;
        uint32_t shift = (uint32_t)bit * 4u;
        if ((new_hi >> (uint32_t)b) & 1u)
            gpio_state.intr[reg] |= (GPIO_INTR_EDGE_HIGH << shift);
        else
            gpio_state.intr[reg] |= (GPIO_INTR_EDGE_LOW << shift);
        gpio_state.intr[reg] &= ~((0x3u) << shift);
        if ((new_hi >> (uint32_t)b) & 1u)
            gpio_state.intr[reg] |= (GPIO_INTR_LEVEL_HIGH << shift);
        else
            gpio_state.intr[reg] |= (GPIO_INTR_LEVEL_LOW << shift);
    }
    if (old_hi != new_hi) gpio_check_irq();
}

/* ------------------------------------------------------------------
 * RP2350 SIO GPIO register map (rebased on owner tree 2026-11-28).
 *
 * RP2350 INTERLEAVES the SIO GPIO registers; the RP2040 map is
 * sequential. The engine implements the RP2040 map for BOTH chips
 * (include/gpio.h:30-39), so an RP2350 guest's SIO_GPIO_OUT_SET
 * (silicon 0x18) lands on the engine's SIO_GPIO_OUT_CLR (0x18) -> the
 * bit is CLEARED instead of set, SIO_GPIO_OUT_CLR (0x20) lands on the
 * engine's SIO_GPIO_OE (0x20), and SIO_GPIO_OE_SET (0x38) is dropped.
 *
 * The M33 never sees it: on RP2350 the pico-sdk drives the ARM GPIO
 * coprocessor (MCR p0, src/thumb32.c); the RISC-V core has NO
 * coprocessor, so an RV32 guest falls back to the SIO registers and
 * every GPIO write lands on the wrong register.
 *
 * RP2350 offset -> engine's internal RP2040 offset:
 *   0x18 OUT_SET -> 0x14, 0x20 OUT_CLR -> 0x18, 0x28 OUT_XOR -> 0x1C,
 *   0x30 OE      -> 0x20, 0x38 OE_SET  -> 0x24, 0x40 OE_CLR  -> 0x28,
 *   0x48 OE_XOR  -> 0x2C; HI_* slots 0x14/0x1C/0x24/0x2C and
 *   0x34/0x3C/0x44/0x4C map to 0x30/0x34/0x38/0x3C and
 *   0x40/0x44/0x48/0x4C.
 * ------------------------------------------------------------------ */
static uint32_t sio_gpio_addr(uint32_t addr) {
    if (!membus_rp2350_mode) return addr;
    if (addr < SIO_BASE_GPIO || addr >= SIO_BASE_GPIO + 0x100) return addr;
    uint32_t off = addr - SIO_BASE_GPIO;
    uint32_t mapped;
    switch (off) {
    case 0x04: mapped = 0x04; break; /* GPIO_IN           */
    case 0x08: mapped = 0x08; break; /* GPIO_HI_IN        */
    case 0x10: mapped = 0x10; break; /* GPIO_OUT          */
    case 0x14: mapped = 0x30; break; /* GPIO_HI_OUT       */
    case 0x18: mapped = 0x14; break; /* GPIO_OUT_SET      */
    case 0x1C: mapped = 0x34; break; /* GPIO_HI_OUT_SET   */
    case 0x20: mapped = 0x18; break; /* GPIO_OUT_CLR      */
    case 0x24: mapped = 0x38; break; /* GPIO_HI_OUT_CLR   */
    case 0x28: mapped = 0x1C; break; /* GPIO_OUT_XOR      */
    case 0x2C: mapped = 0x3C; break; /* GPIO_HI_OUT_XOR   */
    case 0x30: mapped = 0x20; break; /* GPIO_OE           */
    case 0x34: mapped = 0x40; break; /* GPIO_HI_OE        */
    case 0x38: mapped = 0x24; break; /* GPIO_OE_SET       */
    case 0x3C: mapped = 0x44; break; /* GPIO_HI_OE_SET    */
    case 0x40: mapped = 0x28; break; /* GPIO_OE_CLR       */
    case 0x44: mapped = 0x48; break; /* GPIO_HI_OE_CLR    */
    case 0x48: mapped = 0x2C; break; /* GPIO_OE_XOR       */
    case 0x4C: mapped = 0x4C; break; /* GPIO_HI_OE_XOR    */
    default: return addr;
    }
    return SIO_BASE_GPIO + mapped;
}

/* ------------------------------------------------------------------
 * RP2350 GPIO coprocessor (CP0) helpers (datasheet SS3.6.1).
 * Silicon SIO offsets differ per chip (RP2350 interleaves, see the
 * map above); pick the silicon address for the active chip and let
 * gpio_read32/gpio_write32 translate. op: 0=put 1=xor 2=set 3=clr.
 * ------------------------------------------------------------------ */
static uint32_t sio_coproc_off(int group, int hi, int op) {
    static const uint8_t rp2350_off[2][2][4] = {
        /* OUT: put, xor, set, clr */
        { {0x10, 0x28, 0x18, 0x20}, {0x14, 0x2C, 0x1C, 0x24} },
        /* OE */
        { {0x30, 0x48, 0x38, 0x40}, {0x34, 0x4C, 0x3C, 0x44} },
    };
    static const uint8_t rp2040_off[2][2][4] = {
        { {0x10, 0x1C, 0x14, 0x18}, {0x30, 0x3C, 0x34, 0x38} },
        { {0x20, 0x2C, 0x24, 0x28}, {0x40, 0x4C, 0x44, 0x48} },
    };
    if (group > 1) group = 1;
    if (hi) hi = 1;
    if (op > 3) op = 0;
    return membus_rp2350_mode ? rp2350_off[group][hi][op]
                              : rp2040_off[group][hi][op];
}

void gpio_coproc_mask_write(int group, int hi, int op, uint32_t mask) {
    gpio_write32(SIO_BASE_GPIO + sio_coproc_off(group, hi, op), mask);
}

uint32_t gpio_coproc_read(int group, int hi) {
    uint32_t off;
    if (group == 2) {          /* GPIO_IN / GPIO_HI_IN (effective) */
        off = hi ? (membus_rp2350_mode ? 0x24u : 0x38u) : 0x04u;
    } else if (group == 1) {   /* GPIO_OE / GPIO_HI_OE */
        off = hi ? (membus_rp2350_mode ? 0x34u : 0x40u)
                 : (membus_rp2350_mode ? 0x30u : 0x20u);
    } else {                   /* GPIO_OUT / GPIO_HI_OUT */
        off = hi ? (membus_rp2350_mode ? 0x14u : 0x30u) : 0x10u;
    }
    return gpio_read32(SIO_BASE_GPIO + off);
}

/* Read from GPIO register space */
uint32_t gpio_read32(uint32_t addr) {
    /* SIO GPIO registers (fast access). Atomic-alias window
     * (+0x1000/+0x2000/+0x3000) reads back the canonical register. */
    if (addr >= SIO_BASE_GPIO && addr < SIO_BASE_GPIO + 0x4000u &&
        ((addr - SIO_BASE_GPIO) & 0xFFFu) >= 0x04u &&
        ((addr - SIO_BASE_GPIO) & 0xFFFu) <= 0x4Cu) {
        addr = SIO_BASE_GPIO + ((addr - SIO_BASE_GPIO) & 0xFFFu);
        /* RP2350 interleaves the SIO map: translate to RP2040 slots. */
        addr = sio_gpio_addr(addr);
        switch (addr) {
            case SIO_GPIO_IN:
                /* Return RAW input values (gpio_in latch), NOT the
                 * OE-gated effective level. Real RP2040 SIO_GPIO_IN
                 * reflects the pad input buffer regardless of OE, so a
                 * pin with OE=1 + OUT=0 still reads the external level
                 * (e.g. W5500 INTn GPIO21: board drives IN=1 idle, guest
                 * sets OE=1 via gpio_init+gpio_set_dir(OUT) in the Arduino
                 * attach path — effective-pins would return OUT=0 forever
                 * and ioLibrary DHCP never sees the OFFER). */
                return gpio_state.gpio_in;

            case SIO_GPIO_HI_IN:
                if (!membus_rp2350_mode)
                    /* RP2040: bits1-5 SS+SD high, SCLK low (static) */
                    return 0x3E;
                {
                    /* RP2350 (SDK sio.h GPIO_HI_IN): [15:0] GPIO32-47,
                     * [24] USB_DP, [25] USB_DM, [26] QSPI_SCK,
                     * [27] QSPI_CSN, [31:28] QSPI_SD0-3. QSPI pad
                     * levels from the device model (idle: CSN/SD high,
                     * SCK low); USB DP/DM read 0 (no host attached). */
                    uint32_t v = ((gpio_state.gpio_out_hi & gpio_state.gpio_oe_hi) |
                                  (gpio_state.gpio_in_hi & ~gpio_state.gpio_oe_hi)) &
                                 chip_hi_mask();
                    if (qdev_qspi_pad_level(QDEV_QSPI_PAD_SS))   v |= (1u << 27);
                    if (qdev_qspi_pad_level(QDEV_QSPI_PAD_SCLK)) v |= (1u << 26);
                    if (qdev_qspi_pad_level(QDEV_QSPI_PAD_SD0))  v |= (1u << 28);
                    if (qdev_qspi_pad_level(QDEV_QSPI_PAD_SD1))  v |= (1u << 29);
                    if (qdev_qspi_pad_level(QDEV_QSPI_PAD_SD2))  v |= (1u << 30);
                    if (qdev_qspi_pad_level(QDEV_QSPI_PAD_SD3))  v |= (1u << 31);
                    return v;
                }

            case SIO_GPIO_OUT:
                return gpio_state.gpio_out;

            case SIO_GPIO_OE:
                return gpio_state.gpio_oe;

            default:
                /* RP2350 high GPIO (pins 32-47) at SIO+0x30-0x4C */
                if (addr >= SIO_BASE_GPIO + 0x30 && addr < SIO_BASE_GPIO + 0x50) {
                    uint32_t off = addr - (SIO_BASE_GPIO + 0x30);
                    if (off == 0x00) /* GPIO_HI_OUT */
                        return gpio_state.gpio_out_hi & chip_hi_mask();
                    if (off == 0x04) /* GPIO_HI_OE */
                        return gpio_state.gpio_oe_hi & chip_hi_mask();
                    if (off == 0x08) /* GPIO_HI_IN */
                        return ((gpio_state.gpio_out_hi & gpio_state.gpio_oe_hi) |
                                (gpio_state.gpio_in_hi & ~gpio_state.gpio_oe_hi)) & chip_hi_mask();
                }
                return 0x00000000;
        }
    }

    /* IO_BANK0 interrupt registers. Layout differs per chip:
     *   RP2040: INTR0-3 @0xF0,  P0INTE @0x100, P0INTF @0x110, P0INTS @0x120,
     *           P1INTE @0x130, P1INTF @0x140, P1INTS @0x150 (4 regs each)
     *   RP2350: INTR0-5 @0x230, P0INTE @0x248, P0INTF @0x260, P0INTS @0x278,
     *           P1INTE @0x290, P1INTF @0x2A8, P1INTS @0x2C0 (6 regs each)
     * A hybrid map (6 regs at RP2040 addresses) matches neither chip and
     * silently misroutes guest IRQ setup (e.g. CYW43 HOST_WAKE on pin 24:
     * guest INTE3@0x10C landed in our INTE1 on RP2040, so RX IRQs died). */
    {
        /* Active IO_BANK0 base: RP2350 guests (Arduino M33, SDK) use
         * 0x40028000, RP2040 guests use 0x40014000 (see gpio.h). */
        uint32_t iobase = membus_rp2350_mode ? IO_BANK0_BASE_RP2350 : IO_BANK0_BASE;
        uint32_t base_addr = addr;
        if (addr >= iobase + REG_ALIAS_CLR_BITS && addr < iobase + REG_ALIAS_CLR_BITS + 0x400)
            base_addr -= REG_ALIAS_CLR_BITS;
        else if (addr >= iobase + REG_ALIAS_SET_BITS && addr < iobase + REG_ALIAS_SET_BITS + 0x400)
            base_addr -= REG_ALIAS_SET_BITS;
        else if (addr >= iobase + REG_ALIAS_XOR_BITS && addr < iobase + REG_ALIAS_XOR_BITS + 0x400)
            base_addr -= REG_ALIAS_XOR_BITS;

        uint32_t off = base_addr - iobase;
        int rp2350 = membus_rp2350_mode;
        /* (kind, index): 0=INTR 1=P0INTE 2=P0INTF 3=P0INTS 4=P1INTE 5=P1INTF 6=P1INTS */
        int kind = -1, idx = 0;
        if (!rp2350) {
            if (off >= 0xF0 && off < 0x100)       { kind = 0; idx = (off - 0xF0) / 4; }
            else if (off >= 0x100 && off < 0x110) { kind = 1; idx = (off - 0x100) / 4; }
            else if (off >= 0x110 && off < 0x120) { kind = 2; idx = (off - 0x110) / 4; }
            else if (off >= 0x120 && off < 0x130) { kind = 3; idx = (off - 0x120) / 4; }
            else if (off >= 0x130 && off < 0x140) { kind = 4; idx = (off - 0x130) / 4; }
            else if (off >= 0x140 && off < 0x150) { kind = 5; idx = (off - 0x140) / 4; }
            else if (off >= 0x150 && off < 0x160) { kind = 6; idx = (off - 0x150) / 4; }
        } else {
            if (off >= 0x230 && off < 0x248)      { kind = 0; idx = (off - 0x230) / 4; }
            else if (off >= 0x248 && off < 0x260) { kind = 1; idx = (off - 0x248) / 4; }
            else if (off >= 0x260 && off < 0x278) { kind = 2; idx = (off - 0x260) / 4; }
            else if (off >= 0x278 && off < 0x290) { kind = 3; idx = (off - 0x278) / 4; }
            else if (off >= 0x290 && off < 0x2A8) { kind = 4; idx = (off - 0x290) / 4; }
            else if (off >= 0x2A8 && off < 0x2C0) { kind = 5; idx = (off - 0x2A8) / 4; }
            else if (off >= 0x2C0 && off < 0x2D8) { kind = 6; idx = (off - 0x2C0) / 4; }
        }
        if (kind >= 0) {
            int nreg = rp2350 ? 6 : 4;
            if (idx >= 0 && idx < nreg) {
                switch (kind) {
                case 0: return gpio_state.intr[idx];
                case 1: return gpio_state.proc0_inte[idx];
                case 2: return gpio_state.proc0_intf[idx];
                case 3: return gpio_state.proc0_ints[idx];
                case 4: return gpio_state.proc1_inte[idx];
                case 5: return gpio_state.proc1_intf[idx];
                case 6: return gpio_state.proc1_ints[idx];
                }
            }
            return 0;
        }
    }

    /* IO_BANK0 registers (per-pin configuration; RP2350 has 48 pins so
     * its config extends to 0x180, still below the IRQ block at 0x230) */
    {
        uint32_t iobase = membus_rp2350_mode ? IO_BANK0_BASE_RP2350 : IO_BANK0_BASE;
        if (addr >= iobase &&
            addr < iobase + (membus_rp2350_mode ? 0x180u : 0xF0u)) {
            uint32_t offset = addr - iobase;
            uint32_t pin = offset / 8;  /* Each pin has 8 bytes (STATUS + CTRL) */
            uint32_t reg = offset % 8;

            if (pin < NUM_GPIO_PINS) {
                if (reg == GPIO_STATUS_OFFSET) {
                    return gpio_state.pins[pin].status;
                } else if (reg == GPIO_CTRL_OFFSET) {
                    return gpio_state.pins[pin].ctrl;
                }
            }
        }
    }

    /* PADS_BANK0 registers with alias support. Base moves on RP2350
     * (0x40038000, 48 pins) vs RP2040 (0x4001C000, 30 pins); match the
     * active base so RP2350 gpio_set_function writes land (membus
     * routes via gpio_bus_match with the same active base). */
    uint32_t pads_base = membus_rp2350_mode ? 0x40038000u : PADS_BANK0_BASE;
    uint32_t pads_size = membus_rp2350_mode ? 0xC0u : 0x80u;
    if ((addr >= pads_base && addr < pads_base + pads_size) ||
        (addr >= pads_base + REG_ALIAS_XOR_BITS && addr < pads_base + REG_ALIAS_XOR_BITS + pads_size) ||
        (addr >= pads_base + REG_ALIAS_SET_BITS && addr < pads_base + REG_ALIAS_SET_BITS + pads_size) ||
        (addr >= pads_base + REG_ALIAS_CLR_BITS && addr < pads_base + REG_ALIAS_CLR_BITS + pads_size)) {
        /* Strip alias offset to get base address */
        uint32_t base_addr = addr;

        if (addr >= pads_base + REG_ALIAS_CLR_BITS) {
            base_addr = addr - REG_ALIAS_CLR_BITS;
        } else if (addr >= pads_base + REG_ALIAS_SET_BITS) {
            base_addr = addr - REG_ALIAS_SET_BITS;
        } else if (addr >= pads_base + REG_ALIAS_XOR_BITS) {
            base_addr = addr - REG_ALIAS_XOR_BITS;
        }

        uint32_t offset = (base_addr - pads_base) / 4;
        
        if (offset > 0 && offset <= NUM_GPIO_PINS) {
            return gpio_state.pads[offset - 1];
        }
        if (offset == 0)
            return gpio_state.voltage_select;  /* L5: VOLTAGE_SELECT */
        /* Other pad registers */
        return 0x00000056;  /* Default pad config */
    }

    return 0x00000000;
}

/* Write to GPIO register space */
void gpio_write32(uint32_t addr, uint32_t val) {
    /* SIO GPIO registers (fast access with atomic operations).
     * Atomic-alias forms (hw_set_bits/hw_clear_bits on SIO regs,
     * e.g. SDK gpio_set_dir) live at +0x1000/+0x2000/+0x3000 from the
     * SIO base and were previously dropped by membus routing, wedging
     * OE release on both chips (DHT/1-Wire wake never happened).
     * Normalize: read canonical reg, apply alias transform, then run
     * the plain-register path below. */
    if (addr >= SIO_BASE_GPIO && addr < SIO_BASE_GPIO + 0x4000u &&
        ((addr - SIO_BASE_GPIO) & 0xFFFu) >= 0x04u &&
        ((addr - SIO_BASE_GPIO) & 0xFFFu) <= 0x4Cu) {
        uint32_t alias = (addr - SIO_BASE_GPIO) & 0x3000u;
        addr = SIO_BASE_GPIO + ((addr - SIO_BASE_GPIO) & 0xFFFu);
        if (alias) {
            uint32_t cur = gpio_read32(addr);
            if (alias == REG_ALIAS_SET_BITS) val |= cur;
            else if (alias == REG_ALIAS_CLR_BITS) val = cur & ~val;
            else val ^= cur; /* XOR alias */
        }
        /* RP2350 interleaves the SIO map: translate to RP2040 slots. */
        addr = sio_gpio_addr(addr);
        uint32_t old_pins = gpio_effective_pins();
        uint32_t old_oe = gpio_state.gpio_oe;
        uint32_t old_driven = gpio_state.gpio_out & gpio_state.gpio_oe;
        uint32_t old_hi = (gpio_state.gpio_out_hi & gpio_state.gpio_oe_hi) |
                          (gpio_state.gpio_in_hi & ~gpio_state.gpio_oe_hi);
        switch (addr) {
            case SIO_GPIO_OUT: {
                uint32_t old = gpio_state.gpio_out;
                gpio_state.gpio_out = val;
                gpio_trace_changes(old, val);
                /* Real silicon: IN follows the driven pad for output
                 * pins. Without this mirror, OUT_SET after OUT_CLR
                 * leaves IN stale-low and the OE-gated effective level
                 * never goes high again — bit-banged CS wedges low
                 * after its first assert (pico-eth VERSIONR reads
                 * 0xFF on M0+/M33; RV32 worked only because its SIO
                 * path bypassed this latch). Driven input pins are
                 * excluded (see gpio_driven_mask). */
                gpio_state.gpio_in = (gpio_state.gpio_in & ~(gpio_state.gpio_oe & ~gpio_driven_mask)) |
                                     (gpio_state.gpio_out & gpio_state.gpio_oe & ~gpio_driven_mask);
                break;
            }
            case SIO_GPIO_OUT_SET: {
                uint32_t old = gpio_state.gpio_out;
                gpio_state.gpio_out |= val;
                gpio_trace_changes(old, gpio_state.gpio_out);
                gpio_state.gpio_in |= (val & gpio_state.gpio_oe & ~gpio_driven_mask);
                break;
            }
            case SIO_GPIO_OUT_CLR: {
                uint32_t old = gpio_state.gpio_out;
                gpio_state.gpio_out &= ~val;
                gpio_trace_changes(old, gpio_state.gpio_out);
                gpio_state.gpio_in &= ~(val & gpio_state.gpio_oe & ~gpio_driven_mask);
                break;
            }
            case SIO_GPIO_OUT_XOR: {
                uint32_t old = gpio_state.gpio_out;
                gpio_state.gpio_out ^= val;
                gpio_trace_changes(old, gpio_state.gpio_out);
                gpio_state.gpio_in = (gpio_state.gpio_in & ~(gpio_state.gpio_oe & ~gpio_driven_mask)) |
                                     (gpio_state.gpio_out & gpio_state.gpio_oe & ~gpio_driven_mask);
                break;
            }

            case SIO_GPIO_OE:
                gpio_state.gpio_oe = val;
                /* Direct-OE write bypasses the atomic-SET sync: mirror the
                 * driven pad for newly-enabled outputs (same rule as
                 * gpio_sync_in_to_out). Without this, firmware that writes
                 * SIO_GPIO_OE directly (instead of OE_SET) leaves IN=0
                 * under a stale input latch and bit-banged CS wedges low
                 * on its first deassert (pico-eth RX len-hi read 0x00).
                 * Driven pins excluded. */
                gpio_state.gpio_in = (gpio_state.gpio_in & ~(gpio_state.gpio_oe & ~gpio_driven_mask)) |
                                     (gpio_state.gpio_out & gpio_state.gpio_oe & ~gpio_driven_mask);
                break;

            case SIO_GPIO_OE_SET:
                gpio_state.gpio_oe |= val;  /* Atomic set */
                gpio_sync_in_to_out(val);
                break;

            case SIO_GPIO_OE_CLR:
                gpio_state.gpio_oe &= ~val;  /* Atomic clear */
                break;

            case SIO_GPIO_OE_XOR:
                gpio_state.gpio_oe ^= val;  /* Atomic toggle */
                break;

            /* GPIO_IN is read-only, writes ignored */
            case SIO_GPIO_IN:
                break;
            default:
                /* RP2350 high pins 32-47 */
                if (addr >= SIO_BASE_GPIO + 0x30 && addr < SIO_BASE_GPIO + 0x50) {
                    uint32_t off = addr - (SIO_BASE_GPIO + 0x30);
                    uint32_t m = val & chip_hi_mask();
                    uint32_t old_oe_hi = gpio_state.gpio_oe_hi;
                    if (off == 0x00) gpio_state.gpio_out_hi = (gpio_state.gpio_out_hi & ~0xFFFFu) | m;
                    else if (off == 0x04) { /* HI_OUT_SET */
                        gpio_state.gpio_out_hi |= m;
                    } else if (off == 0x08) { /* HI_OUT_CLR */
                        gpio_state.gpio_out_hi &= ~m;
                    } else if (off == 0x0C) { /* HI_OUT_XOR */
                        gpio_state.gpio_out_hi ^= m;
                    } else if (off == 0x10) { /* HI_OE */
                        gpio_state.gpio_oe_hi = (gpio_state.gpio_oe_hi & ~0xFFFFu) | m;
                    } else if (off == 0x14) { /* HI_OE_SET */
                        gpio_state.gpio_oe_hi |= m;
                    } else if (off == 0x18) { /* HI_OE_CLR */
                        gpio_state.gpio_oe_hi &= ~m;
                    } else if (off == 0x1C) { /* HI_OE_XOR */
                        gpio_state.gpio_oe_hi ^= m;
                    }
                    /* Mirror the low OE_SET IN sync: pins becoming
                     * outputs read their OUT level through the IN
                     * latch, so a later OE release restores from the
                     * driven level (kind=1 edge), not stale input. */
                    if (off == 0x10 || off == 0x14 || off == 0x1C) {
                        uint32_t syncm = m & gpio_state.gpio_oe_hi;
                        gpio_state.gpio_in_hi = (gpio_state.gpio_in_hi & ~syncm) |
                                                (gpio_state.gpio_out_hi & syncm);
                    }
                    /* Edge ring (hi companion) + open-drain release
                     * restore, mirroring the low-pin SIO path: normal
                     * edge at the pre-restore level, then IN latch back
                     * HIGH for released pins as a kind=1 edge. IRQ bits
                     * latch on the final levels. */
                    {
                        uint32_t pre_hi = gpio_effective_hi();
                        gpio_edge_hi_record(old_hi ^ pre_hi, pre_hi);
                        uint32_t released_hi = old_oe_hi & ~gpio_state.gpio_oe_hi & 0xFFFFu;
                        if (released_hi) gpio_state.gpio_in_hi |= released_hi;
                        uint32_t new_hi = gpio_effective_hi();
                        uint32_t rel_chg = (pre_hi ^ new_hi) & released_hi;
                        if (rel_chg) gpio_edge_hi_record_kind(rel_chg, new_hi, 1);
                        gpio_hi_detect_irq(old_hi, new_hi);
                    }
                }
                break;
        }
        /* Record effective-pad transitions (sub-tick protocols). Uses the
         * effective pad so OE transitions also register: a pin that becomes
         * an output with OUT=0 must drive LOW immediately, and components
         * watching the pad (e-paper DC, HD44780 RS) otherwise never saw the
         * very first driven LOW (OUT stayed 0 through the OE write, so the
         * old (OUT & OE) delta never changed). */
        {
            uint32_t new_driven = gpio_effective_pins();
            gpio_edge_record(old_pins ^ new_driven, new_driven);
        }
        uint32_t pre_restore_pins = gpio_effective_pins();
        /* Open-drain release restore + bit-bang I2C slave bridge.
         * Real silicon with pulls-up returns a released line HIGH;
         * without this the IN latch keeps the last driven level and
         * soft-I2C masters (MicroPython scan) can neither see their
         * own STOP nor sample a slave ACK (and burn 50ms timeouts
         * polling a stuck-low clock). The restore is unconditional
         * silicon fidelity; only the slave observer is gated on
         * attached I2C devices, so a bare board keeps no extra ACKs. */
        {
            uint32_t released = old_oe & ~gpio_state.gpio_oe;
            if (released) {
                gpio_state.gpio_in |= (released & ~gpio_driven_mask);
            }
            i2c_bb_observe(old_pins, gpio_effective_pins());
            /* SWD pin responder (no-op unless swd_attach()ed): the
             * external-debugger bit-bang rides the same SIO writes. */
            swd_observe(old_pins, gpio_effective_pins());
        }
        /* Release transitions (host-release protocols: DHT/1-Wire
         * wake): record the restored HIGH as a KIND=1 edge. No dwell
         * gate — dwell windows overlap with init-cascade OE toggles
         * on strobed buses (bisected 20k/50k/200k/1M). The runner
         * drops kind=1 edges for parallel-HD44780 endpoints only;
         * host-release protocol models (DHT/1-Wire) consume them. */
        {
            uint32_t released_mask = old_oe & ~gpio_state.gpio_oe;
            if (released_mask) {
                uint32_t rel_new = gpio_effective_pins();
                uint32_t rel_changed = (pre_restore_pins ^ rel_new) & released_mask;
                if (rel_changed) gpio_edge_record_kind(rel_changed, rel_new, 1);
            }
        }
        /* No SS-pad watch here: mirror CS framing is runner-side, and
         * native SPI devices (W5500/W6300/ENC boards) already get CS
         * via their dedicated board watches below. A GP17 watch
         * double-fires CS into those devices (eth-lan stall) and into
         * the mirror for parallel-LCD data pins (GP17=D4). The
         * spi_device_watch_cs helper remains for future scoped use. */
        /* Detect edge/level events from pin value changes */
        gpio_detect_events(old_pins, gpio_effective_pins());
        /* pico-eth CSn/RSTn watch: firmware bit-bangs these via OUT with
         * OE set (gpio_set_dir OUT + gpio_put), so the effective level
         * is the driven level. */
        if (w5500_board_enabled()) {
            uint32_t eff = gpio_effective_pins();
            w5500_board_gpio_write(17, (eff >> 17) & 1u);
            w5500_board_gpio_write(20, (eff >> 20) & 1u);
        }
        if (w6300_board_enabled()) {
            uint32_t eff = gpio_effective_pins();
            w6300_board_gpio_write(16, (eff >> 16) & 1u);
            w6300_board_gpio_write(22, (eff >> 22) & 1u);
        }
        if (enc28j60_board_enabled()) {
            uint32_t eff = gpio_effective_pins();
            enc28j60_board_gpio_write(17, (eff >> 17) & 1u);
        }
        /* SD card CS (pin-scoped watch inside sdcard.c; no-op when
         * no card attached). SdFat/Arduino drives CS as a GPIO. */
        sdcard_gpio_hook(gpio_effective_pins());
        /* PL022 PSRAM chip-selects (GPIO watch in qspidev.c; no-op
         * unless PSRAM is configured). */
        psram_spi_gpio_hook(gpio_effective_pins());
        return;
    }

    /* IO_BANK0 interrupt registers FIRST (C2 fix) */
    {
        /* Active IO_BANK0 base (see read path above). */
        uint32_t iobase = membus_rp2350_mode ? IO_BANK0_BASE_RP2350 : IO_BANK0_BASE;
        uint32_t irq_alias = REG_ALIAS_RW_BITS;
        uint32_t base_addr = addr;
        if (addr >= iobase + REG_ALIAS_CLR_BITS &&
            addr <  iobase + REG_ALIAS_CLR_BITS + 0x400) {
            irq_alias = REG_ALIAS_CLR_BITS;
            base_addr -= REG_ALIAS_CLR_BITS;
        } else if (addr >= iobase + REG_ALIAS_SET_BITS &&
                   addr <  iobase + REG_ALIAS_SET_BITS + 0x400) {
            irq_alias = REG_ALIAS_SET_BITS;
            base_addr -= REG_ALIAS_SET_BITS;
        } else if (addr >= iobase + REG_ALIAS_XOR_BITS &&
                   addr <  iobase + REG_ALIAS_XOR_BITS + 0x400) {
            irq_alias = REG_ALIAS_XOR_BITS;
            base_addr -= REG_ALIAS_XOR_BITS;
        }

        /* Same arch-aware map as the read path (see gpio_read32). */
        uint32_t off = base_addr - iobase;
        int rp2350 = membus_rp2350_mode;
        int kind = -1, idx = 0;
        if (!rp2350) {
            if (off >= 0xF0 && off < 0x100)       { kind = 0; idx = (off - 0xF0) / 4; }
            else if (off >= 0x100 && off < 0x110) { kind = 1; idx = (off - 0x100) / 4; }
            else if (off >= 0x110 && off < 0x120) { kind = 2; idx = (off - 0x110) / 4; }
            else if (off >= 0x120 && off < 0x130) { kind = 3; idx = (off - 0x120) / 4; }
            else if (off >= 0x130 && off < 0x140) { kind = 4; idx = (off - 0x130) / 4; }
            else if (off >= 0x140 && off < 0x150) { kind = 5; idx = (off - 0x140) / 4; }
            else if (off >= 0x150 && off < 0x160) { kind = 6; idx = (off - 0x150) / 4; }
        } else {
            if (off >= 0x230 && off < 0x248)      { kind = 0; idx = (off - 0x230) / 4; }
            else if (off >= 0x248 && off < 0x260) { kind = 1; idx = (off - 0x248) / 4; }
            else if (off >= 0x260 && off < 0x278) { kind = 2; idx = (off - 0x260) / 4; }
            else if (off >= 0x278 && off < 0x290) { kind = 3; idx = (off - 0x278) / 4; }
            else if (off >= 0x290 && off < 0x2A8) { kind = 4; idx = (off - 0x290) / 4; }
            else if (off >= 0x2A8 && off < 0x2C0) { kind = 5; idx = (off - 0x2A8) / 4; }
            else if (off >= 0x2C0 && off < 0x2D8) { kind = 6; idx = (off - 0x2C0) / 4; }
        }
        if (kind >= 0) {
            int nreg = rp2350 ? 6 : 4;
            uint32_t *reg_ptr = NULL;
            if (idx >= 0 && idx < nreg) {
                if (kind == 1 && idx == 3)
                    fprintf(stderr, "[GPIO-TRACE] INTE3 write 0x%08X (alias=%u pc=0x%08X)\n",
                            val, irq_alias, cpu.r[15]);
                switch (kind) {
                case 0: /* INTR - W1C regardless of alias */
                    gpio_state.intr[idx] &= ~val;
                    break;
                case 1: reg_ptr = &gpio_state.proc0_inte[idx]; break;
                case 2: reg_ptr = &gpio_state.proc0_intf[idx]; break;
                case 4: reg_ptr = &gpio_state.proc1_inte[idx]; break;
                case 5: reg_ptr = &gpio_state.proc1_intf[idx]; break;
                default: break; /* INTS read-only */
                }
            }
            /* INTS is read-only */

            if (reg_ptr) {
                switch (irq_alias) {
                case REG_ALIAS_SET_BITS: *reg_ptr |= val;  break;
                case REG_ALIAS_CLR_BITS: *reg_ptr &= ~val; break;
                case REG_ALIAS_XOR_BITS: *reg_ptr ^= val;  break;
                default:                 *reg_ptr  = val;  break;
                }
            }
            gpio_check_irq();
            return;
        }
    }

    /* IO_BANK0 registers (per-pin configuration: RP2040 <0xF0 for 30
     * pins, RP2350 <0x180 for 48 pins — active base per chip). */
    {
        uint32_t iobase = membus_rp2350_mode ? IO_BANK0_BASE_RP2350 : IO_BANK0_BASE;
        uint32_t iosize = membus_rp2350_mode ? 0x180u : 0xF0u;
        if (addr >= iobase && addr < iobase + iosize) {
            uint32_t offset = addr - iobase;
            uint32_t pin = offset / 8;
            uint32_t reg = offset % 8;

            if (pin < NUM_GPIO_PINS) {
                if (reg == GPIO_STATUS_OFFSET) {
                    /* STATUS is read-only on hardware; ignore writes */
                    (void)val;
                } else if (reg == GPIO_CTRL_OFFSET) {
                    /* Store full CTRL (FUNCSEL + overrides) */
                    gpio_state.pins[pin].ctrl = val;
                }
            }
            return;
        }
    }

    /* ===== CRITICAL FIX: PADS_BANK0 with Alias Support (active base
     * per chip, same as the read path above) ===== */
    /* Handle all 4 alias regions: 0x0000, 0x1000, 0x2000, 0x3000 */
    uint32_t wpads_base = membus_rp2350_mode ? 0x40038000u : PADS_BANK0_BASE;
    uint32_t wpads_size = membus_rp2350_mode ? 0xC0u : 0x80u;
    if ((addr >= wpads_base && addr < wpads_base + wpads_size) ||
        (addr >= wpads_base + REG_ALIAS_XOR_BITS && addr < wpads_base + REG_ALIAS_XOR_BITS + wpads_size) ||
        (addr >= wpads_base + REG_ALIAS_SET_BITS && addr < wpads_base + REG_ALIAS_SET_BITS + wpads_size) ||
        (addr >= wpads_base + REG_ALIAS_CLR_BITS && addr < wpads_base + REG_ALIAS_CLR_BITS + wpads_size)) {
        /* Determine which alias region we're in */
        uint32_t alias_offset = REG_ALIAS_RW_BITS;  /* Default to normal access */
        uint32_t base_addr = addr;

        if (addr >= wpads_base + REG_ALIAS_CLR_BITS) {
            alias_offset = REG_ALIAS_CLR_BITS;  /* 0x3000 - CLEAR */
            base_addr = addr - REG_ALIAS_CLR_BITS;
        } else if (addr >= wpads_base + REG_ALIAS_SET_BITS) {
            alias_offset = REG_ALIAS_SET_BITS;  /* 0x2000 - SET */
            base_addr = addr - REG_ALIAS_SET_BITS;
        } else if (addr >= wpads_base + REG_ALIAS_XOR_BITS) {
            alias_offset = REG_ALIAS_XOR_BITS;  /* 0x1000 - XOR */
            base_addr = addr - REG_ALIAS_XOR_BITS;
        }

        uint32_t offset = (base_addr - wpads_base) / 4;
        
        if (offset > 0 && offset <= NUM_GPIO_PINS) {
            uint32_t pin_idx = offset - 1;
            
            /* Apply atomic operation based on alias */
            switch (alias_offset) {
                case REG_ALIAS_RW_BITS:  /* 0x0000 - Normal write */
                    gpio_state.pads[pin_idx] = val;
                    break;
                    
                case REG_ALIAS_XOR_BITS:  /* 0x1000 - XOR */
                    gpio_state.pads[pin_idx] ^= val;
                    break;
                    
                case REG_ALIAS_SET_BITS:  /* 0x2000 - SET */
                    gpio_state.pads[pin_idx] |= val;  /* Set bits where val=1 */
                    break;
                    
                case REG_ALIAS_CLR_BITS:  /* 0x3000 - CLEAR */
                    gpio_state.pads[pin_idx] &= ~val;  /* Clear bits where val=1 */
                    break;
            }
        } else if (offset == 0) {
            /* L5: VOLTAGE_SELECT register (bit0 only) with alias ops */
            switch (alias_offset) {
                case REG_ALIAS_RW_BITS: gpio_state.voltage_select = val & 0x1; break;
                case REG_ALIAS_XOR_BITS: gpio_state.voltage_select ^= (val & 0x1); break;
                case REG_ALIAS_SET_BITS: gpio_state.voltage_select |= (val & 0x1); break;
                case REG_ALIAS_CLR_BITS: gpio_state.voltage_select &= ~(val & 0x1); break;
            }
        }
        return;
    }
}

/* Helper functions for GPIO pin operations */

void gpio_set_pin(uint8_t pin, uint8_t value) {
    if (pin >= NUM_GPIO_PINS) return;
    if (pin < 32) {
        uint32_t old_pins = gpio_effective_pins();
        uint32_t mask = 1u << (uint32_t)pin;
        if (value) {
            gpio_state.gpio_out |= mask;
        } else {
            gpio_state.gpio_out &= ~mask;
        }
        {
            uint32_t new_driven = gpio_effective_pins();
            gpio_edge_record(old_pins ^ new_driven, new_driven);
        }
        swd_observe(old_pins, gpio_effective_pins());
        gpio_detect_events(old_pins, gpio_effective_pins());
        /* VCD trace: PIO-driven pins (e.g. STEP) land here, not via the
         * SIO OUT paths that call gpio_trace_changes. */
        if (__builtin_expect(gpio_trace_enabled, 0))
            gpio_trace_record(pin, (uint8_t)((gpio_effective_pins() >> pin) & 1u));
        /* pico-eth CSn/RSTn watch (PIO writes land here). */
        if ((pin == 17 || pin == 20) && w5500_board_enabled()) {
            uint32_t eff = gpio_effective_pins();
            w5500_board_gpio_write(17, (eff >> 17) & 1u);
            w5500_board_gpio_write(20, (eff >> 20) & 1u);
        }
        /* pico-w6300 CSn/RSTn watch (CSn=16/RSTn=22). */
        if ((pin == 16 || pin == 22) && w6300_board_enabled()) {
            uint32_t eff = gpio_effective_pins();
            w6300_board_gpio_write(16, (eff >> 16) & 1u);
            w6300_board_gpio_write(22, (eff >> 22) & 1u);
        }
        /* pico-enc CSn watch (CSn=17). */
        if (pin == 17 && enc28j60_board_enabled()) {
            uint32_t eff = gpio_effective_pins();
            enc28j60_board_gpio_write(17, (eff >> 17) & 1u);
        }
    } else {
        uint32_t b = (uint32_t)pin - 32u;
        uint32_t mask = 1u << b;
        uint32_t old_hi = (gpio_state.gpio_out_hi & gpio_state.gpio_oe_hi) |
                          (gpio_state.gpio_in_hi & ~gpio_state.gpio_oe_hi);
        if (value) gpio_state.gpio_out_hi |= mask;
        else gpio_state.gpio_out_hi &= ~mask;
        uint32_t new_hi = (gpio_state.gpio_out_hi & gpio_state.gpio_oe_hi) |
                          (gpio_state.gpio_in_hi & ~gpio_state.gpio_oe_hi);
        gpio_edge_hi_record(old_hi ^ new_hi, new_hi);
        /* reuse hi edge logic via direct intr update */
        uint32_t chg = old_hi ^ new_hi;
        while (chg) {
            int bb = __builtin_ctz(chg);
            chg &= chg - 1;
            int p = 32 + bb;
            int reg = p / 8;
            int bit = p % 8;
            uint32_t shift = (uint32_t)bit * 4u;
            if ((new_hi >> (uint32_t)bb) & 1u)
                gpio_state.intr[reg] |= (GPIO_INTR_EDGE_HIGH << shift);
            else
                gpio_state.intr[reg] |= (GPIO_INTR_EDGE_LOW << shift);
        }
        gpio_check_irq();
    }
}

uint8_t gpio_get_pin(uint8_t pin) {
    if (pin >= NUM_GPIO_PINS) return 0;
    if (pin < 32) {
        /* Emulator-driven input pins always read their driven level
         * (see gpio_driven_mask); guest OE/OUT must not shadow them. */
        if (gpio_driven_mask & (1u << (uint32_t)pin))
            return (uint8_t)((gpio_state.gpio_in >> (uint32_t)pin) & 1u);
        /* If pin is output, return output value (C4: use 1u) */
        if (gpio_state.gpio_oe & (1u << (uint32_t)pin)) {
            return (uint8_t)((gpio_state.gpio_out >> (uint32_t)pin) & 1u);
        }
        /* Otherwise return input value */
        return (uint8_t)((gpio_state.gpio_in >> (uint32_t)pin) & 1u);
    } else {
        uint32_t b = (uint32_t)pin - 32u;
        if (gpio_state.gpio_oe_hi & (1u << b)) {
            return (uint8_t)((gpio_state.gpio_out_hi >> b) & 1u);
        }
        return (uint8_t)((gpio_state.gpio_in_hi >> b) & 1u);
    }
}

uint8_t gpio_pin_edge_latched(uint8_t pin, uint8_t rising) {
    if (pin >= NUM_GPIO_PINS) return 0;
    uint32_t shift = (uint32_t)(pin % 8) * 4u;
    uint32_t bit = (rising ? (uint32_t)GPIO_INTR_EDGE_HIGH
                           : (uint32_t)GPIO_INTR_EDGE_LOW) << shift;
    return (gpio_state.intr[pin / 8] & bit) ? 1 : 0;
}

void gpio_set_input_pin(uint8_t pin, uint8_t value) {
    if (pin >= NUM_GPIO_PINS) return;
    if (pin < 32) {
        uint32_t old_pins = gpio_effective_pins();
        uint32_t mask = 1u << (uint32_t)pin;
        if (value) {
            gpio_state.gpio_in |= mask;
        } else {
            gpio_state.gpio_in &= ~mask;
        }
        swd_observe(old_pins, gpio_effective_pins());
        gpio_detect_events(old_pins, gpio_effective_pins());
        /* Emulator-driven input change (e.g. CYW43 HOST_WAKE) must
         * signal NVIC like guest-driven changes do, or level/edge
         * IRQs (IO_BANK0) never fire. */
        gpio_check_irq();
    } else {
        uint32_t b = (uint32_t)pin - 32u;
        uint32_t mask = 1u << b;
        uint32_t old_hi = (gpio_state.gpio_out_hi & gpio_state.gpio_oe_hi) |
                          (gpio_state.gpio_in_hi & ~gpio_state.gpio_oe_hi);
        if (value) gpio_state.gpio_in_hi |= mask;
        else gpio_state.gpio_in_hi &= ~mask;
        uint32_t new_hi = (gpio_state.gpio_out_hi & gpio_state.gpio_oe_hi) |
                          (gpio_state.gpio_in_hi & ~gpio_state.gpio_oe_hi);
        uint32_t chg = old_hi ^ new_hi;
        while (chg) {
            int bb = __builtin_ctz(chg);
            chg &= chg - 1;
            int p = 32 + bb;
            int reg = p / 8;
            int bit = p % 8;
            uint32_t shift = (uint32_t)bit * 4u;
            if ((new_hi >> (uint32_t)bb) & 1u)
                gpio_state.intr[reg] |= (GPIO_INTR_EDGE_HIGH << shift);
            else
                gpio_state.intr[reg] |= (GPIO_INTR_EDGE_LOW << shift);
        }
        gpio_check_irq();
    }
}

void gpio_set_direction(uint8_t pin, uint8_t output) {
    if (pin >= NUM_GPIO_PINS) return;
    if (pin < 32) {
        uint32_t mask = 1u << (uint32_t)pin;
        uint32_t old_pins = gpio_effective_pins();
        uint32_t was_oe = gpio_state.gpio_oe & mask;
        if (output) {
            gpio_state.gpio_oe |= mask;
            gpio_sync_in_to_out(mask);
        } else {
            gpio_state.gpio_oe &= ~mask;
        }
        /* Mirror the SIO-write path: record the effective-pin edge,
         * then the open-drain release restore (IN latch back HIGH)
         * as a kind=1 edge. PIO pin-dir changes and the thumb32 MCR
         * GPIO shapes reach pins through here; without this the edge
         * ring never saw direction changes at all. */
        uint32_t pre_restore = gpio_effective_pins();
        {
            uint32_t nd = pre_restore;
            gpio_edge_record(old_pins ^ nd, nd);
        }
        if (!output && was_oe) {
            gpio_state.gpio_in |= (mask & ~gpio_driven_mask);
            uint32_t rel_new = gpio_effective_pins();
            uint32_t rel_changed = (pre_restore ^ rel_new) & mask;
            if (rel_changed) gpio_edge_record_kind(rel_changed, rel_new, 1);
        }
        gpio_detect_events(old_pins, gpio_effective_pins());
    } else {
        uint32_t mask = 1u << ((uint32_t)pin - 32u);
        uint32_t old_hi = gpio_effective_hi();
        uint32_t was_oe = gpio_state.gpio_oe_hi & mask;
        if (output) {
            gpio_state.gpio_oe_hi |= mask;
            /* mirror gpio_sync_in_to_out for the hi latch */
            gpio_state.gpio_in_hi = (gpio_state.gpio_in_hi & ~mask) |
                                    (gpio_state.gpio_out_hi & mask);
        } else {
            gpio_state.gpio_oe_hi &= ~mask;
        }
        uint32_t pre_restore = gpio_effective_hi();
        gpio_edge_hi_record(old_hi ^ pre_restore, pre_restore);
        if (!output && was_oe) {
            gpio_state.gpio_in_hi |= mask;
            uint32_t rel_new = gpio_effective_hi();
            uint32_t rel_chg = (pre_restore ^ rel_new) & mask;
            if (rel_chg) gpio_edge_hi_record_kind(rel_chg, rel_new, 1);
        }
        gpio_hi_detect_irq(old_hi, gpio_effective_hi());
    }
}

void gpio_set_function(uint8_t pin, uint8_t func) {
    if (pin >= NUM_GPIO_PINS) return;

    gpio_state.pins[pin].ctrl = (gpio_state.pins[pin].ctrl & ~0x1F) | (func & 0x1F);
}
