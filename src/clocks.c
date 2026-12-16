#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "clocks.h"
#include "emulator.h"
#include "nvic.h"

/* Global clock-domain peripheral state */
clocks_state_t clocks_state;

/* Watchdog reboot flag - checked by main loop */
int watchdog_reboot_pending = 0;

static inline uint32_t resets_all_mask(void) {
    return membus_rp2350_mode ? RP2350_RESETS_ALL_MASK : RP2040_RESETS_ALL_MASK;
}

static inline uint32_t psm_all_mask(void) {
    return membus_rp2350_mode ? RP2350_PSM_ALL_MASK : RP2040_PSM_ALL_MASK;
}

static inline uint32_t psm_proc1_mask(void) {
    return membus_rp2350_mode ? RP2350_PSM_FRCE_OFF_PROC1_BITS : RP2040_PSM_FRCE_OFF_PROC1_BITS;
}

/* Initialize all clock-domain peripherals */
void clocks_init(void) {
    clocks_reset();
}

/* Reset to power-on defaults */
void clocks_reset(void) {
    memset(&clocks_state, 0, sizeof(clocks_state_t));

    /* RP2040 boots with all peripherals held in reset */
    clocks_state.reset = resets_all_mask();

    /* Clock dividers default to 1:0 (no division) */
    for (int i = 0; i < NUM_CLOCK_GENERATORS; i++) {
        clocks_state.clk_div[i] = (1u << 8); /* Integer part = 1 */
    }

    /* XOSC defaults */
    clocks_state.xosc_startup = 0x00C4; /* Default startup delay */

    /* PLL defaults - powered down at reset */
    clocks_state.pll_sys.pwr = 0x0000002D; /* PD=1, VCOPD=1, POSTDIVPD=1 */
    clocks_state.pll_usb.pwr = 0x0000002D;
    clocks_state.pll_sys.fbdiv = 0;
    clocks_state.pll_usb.fbdiv = 0;

    /* RESUS_CTRL reset value: TIMEOUT=0xFF, ENABLE=0 (datasheet). */
    clocks_state.resus_ctrl = 0xFFu;

    /* Watchdog: CTRL resets to PAUSE bits only (ENABLE=0, TIME=0), as on
     * silicon. TICK generator modelled as disabled (existing behaviour). */
    clocks_state.wdog_ctrl = WATCHDOG_CTRL_PAUSE_MASK;
    clocks_state.wdog_tick = 0;

    /* PSM defaults: everything powered on, nothing watchdog-selected */
    clocks_state.psm_frce_on = 0;
    clocks_state.psm_frce_off = 0;
    clocks_state.psm_wdsel = 0;
}

/* ========================================================================
 * RP2040 Atomic Register Aliases
 *
 * Each peripheral's 4KB register space is mirrored 4 times in a 16KB block:
 *   +0x0000: Normal read/write
 *   +0x1000: XOR (write XORs with current value)
 *   +0x2000: SET (write ORs bits into current value)
 *   +0x3000: CLR (write clears bits from current value)
 *
 * This function applies the alias operation to a register value.
 * ======================================================================== */
static uint32_t apply_alias_write(uint32_t current, uint32_t val, uint32_t alias) {
    switch (alias) {
        case 0: return val;              /* Normal write */
        case 1: return current ^ val;    /* XOR */
        case 2: return current | val;    /* SET */
        case 3: return current & ~val;   /* CLR */
        default: return val;
    }
}

/* ========================================================================
 * Resets Peripheral
 * ======================================================================== */

static uint32_t resets_read(uint32_t addr) {
    uint32_t offset = addr & 0xFFF;
    switch (offset) {
        case 0x00: /* RESET */
            return clocks_state.reset;
        case 0x04: /* WDSEL */
            return clocks_state.wdsel;
        case 0x08: /* RESET_DONE */
            /* A peripheral is "done" when NOT held in reset */
            return (~clocks_state.reset) & resets_all_mask();
        default:
            return 0;
    }
}

static void resets_write(uint32_t addr, uint32_t val, uint32_t alias) {
    uint32_t offset = addr & 0xFFF;
    switch (offset) {
        case 0x00: /* RESET */
            clocks_state.reset = apply_alias_write(
                clocks_state.reset, val, alias) & resets_all_mask();
            break;
        case 0x04: /* WDSEL */
            clocks_state.wdsel = apply_alias_write(
                clocks_state.wdsel, val, alias) & resets_all_mask();
            break;
        default:
            break;
    }
}

/* ========================================================================
 * Clocks Peripheral
 * ======================================================================== */

static uint32_t clocks_domain_read(uint32_t addr) {
    uint32_t offset = addr & 0xFFF;

    /* Clock generator registers: 10 generators, stride 0x0C each */
    if (offset < NUM_CLOCK_GENERATORS * 0x0C) {
        uint32_t gen = offset / 0x0C;
        uint32_t reg = offset % 0x0C;
        switch (reg) {
            case CLK_CTRL_OFFSET:
                return clocks_state.clk_ctrl[gen];
            case CLK_DIV_OFFSET:
                return clocks_state.clk_div[gen];
            case CLK_SELECTED_OFFSET:
                if (gen == CLK_REF) {
                    return 1u << (clocks_state.clk_ctrl[gen] & 0x3u);
                }
                if (gen == CLK_SYS) {
                    /* RP2350 SRC is 2 bits (ROSC/XOSC/PLL_SYS/PLL_USB);
                     * RP2040 SRC is 1 bit. SDK spins on 1<<src. */
                    return 1u << (clocks_state.clk_ctrl[gen] &
                                  (membus_rp2350_mode ? 0x3u : 0x1u));
                }
                /* Other clocks are aux-selected: SELECTED has one bit per
                 * source, set when the glitchless mux locks. Report the
                 * configured AUXSRC bit (SDK clock_configure spins until
                 * its source bit appears; hardwired 0x1 hung firmware
                 * using any nonzero source, e.g. littleos_pico2 GPOUT).
                 * CTRL=0 (reset) still yields 0x1, as before. */
                return 1u << ((clocks_state.clk_ctrl[gen] >> 5) & 0xFu);
            default:
                return 0;
        }
    }

    /* Additional clocks registers */
    switch (offset) {
        case 0x78: /* CLK_SYS_RESUS_CTRL (RP2040) */
            return membus_rp2350_mode ? 0 : clocks_state.resus_ctrl;
        case 0x7C: /* CLK_SYS_RESUS_STATUS (RP2040) */
            return membus_rp2350_mode ? 0 : clocks_state.resus_status;
        case 0x84: /* CLK_SYS_RESUS_CTRL (RP2350); FC0_MIN_KHZ (RP2040) */
            return membus_rp2350_mode ? clocks_state.resus_ctrl : 0;
        case 0x88: /* CLK_SYS_RESUS_STATUS (RP2350); FC0_MAX_KHZ (RP2040) */
            return membus_rp2350_mode ? clocks_state.resus_status : 0;
        case 0xBC: /* INTE (RP2040) */
            return membus_rp2350_mode ? 0 : clocks_state.clocks_inte;
        case 0xC4: /* INTS (RP2040) */
            return membus_rp2350_mode ? 0 : clocks_state.resus_status;
        case 0xC8: /* INTE (RP2350) */
            return membus_rp2350_mode ? clocks_state.clocks_inte : 0;
        case 0xD0: /* INTS (RP2350) */
            return membus_rp2350_mode ? clocks_state.resus_status : 0;
        case 0x80: /* FC0_REF_KHZ */
        case 0x8C: /* FC0_DELAY */
        case 0x90: /* FC0_INTERVAL */
        case 0x94: /* FC0_SRC */
            return 0;
        case 0x98: /* FC0_STATUS (RP2040); FC0_DELAY on RP2350 */
            return membus_rp2350_mode ? 0 : (1u << 4); /* DONE=1 */
        case 0xA4: /* FC0_STATUS (RP2350) */
            return membus_rp2350_mode ? (1u << 4) : 0; /* DONE=1 */
        case 0x9C: /* FC0_RESULT (RP2040); FC0_INTERVAL on RP2350 */
        case 0xA8: /* FC0_RESULT (RP2350) */
            if ((offset == 0x9C) == (membus_rp2350_mode != 0))
                return 0;
        { /*
             * Compute system frequency from PLL_SYS config:
             * freq_khz = (XOSC_KHZ * FBDIV) / (REFDIV * POSTDIV1 * POSTDIV2)
             * XOSC = 12MHz, REFDIV = CS[5:0], FBDIV = FBDIV_INT,
             * POSTDIV1 = PRIM[18:16], POSTDIV2 = PRIM[14:12]
             */
            uint32_t fbdiv = clocks_state.pll_sys.fbdiv;
            uint32_t refdiv = clocks_state.pll_sys.cs & 0x3F;
            uint32_t postdiv1 = (clocks_state.pll_sys.prim >> 16) & 0x07;
            uint32_t postdiv2 = (clocks_state.pll_sys.prim >> 12) & 0x07;
            if (refdiv == 0) refdiv = 1;
            if (postdiv1 == 0) postdiv1 = 1;
            if (postdiv2 == 0) postdiv2 = 1;
            uint32_t freq_khz;
            if (fbdiv > 0) {
                freq_khz = (12000u * fbdiv) / (refdiv * postdiv1 * postdiv2);
            } else {
                freq_khz = 125000u; /* Default 125MHz if PLL not configured */
            }
            return (freq_khz << 5); /* Result format: KHz in bits [29:5] */
        }
        default:
            return 0;
    }
}

/* CLK_SYS resuscitation detector (datasheet CLOCKS_CLK_SYS_RESUS):
 * with RESUS enabled, if clk_sys is selected from PLL_SYS while
 * PLL_SYS is powered down, the clk_ref-domain watchdog expires after
 * TIMEOUT clk_ref cycles (nominal 12MHz XOSC here), forces clk_sys
 * to clk_ref, sets RESUSSED and raises CLOCKS_IRQ when INTE allows.
 * Previously RESUS_CTRL writes were dropped and STATUS always read
 * 0, so pico-examples clocks/hello_resus (pll_deinit under resus)
 * spun forever waiting for a callback that never fired. */
static int resus_condition_broken(void) {
    uint32_t ctrl = clocks_state.clk_ctrl[CLK_SYS];
    int src_aux = (ctrl & 1u) != 0;                  /* SRC: 1 = clk_sys_aux */
    uint32_t auxsrc = (ctrl >> 5) & 0x1Fu;           /* AUXSRC: 0 = PLL_SYS */
    int pll_pd = (clocks_state.pll_sys.pwr & 1u) != 0; /* PLL_PWR.PD */
    return src_aux && auxsrc == 0 && pll_pd;
}

static void resus_maybe_schedule(void) {
    static int tr = -1;
    if (tr < 0) tr = getenv("PICOEMU_RESUS_TRACE") ? 1 : 0;
    if (clocks_state.resus_pending)
        return;
    if (!(clocks_state.resus_ctrl & (1u << 8))) {   /* ENABLE */
        if (tr) fprintf(stderr, "[RESUS] schedule blocked: ENABLE=0 ctrl=0x%x\n",
                        clocks_state.resus_ctrl);
        return;
    }
    if (!resus_condition_broken()) {
        if (tr) fprintf(stderr, "[RESUS] schedule blocked: condition ok "
                        "clk_ctrl[sys]=0x%x pll_pwr=0x%x\n",
                        clocks_state.clk_ctrl[CLK_SYS], clocks_state.pll_sys.pwr);
        return;
    }
    uint32_t timeout_cycles = clocks_state.resus_ctrl & 0xFFu;
    uint32_t us = timeout_cycles / 12u;             /* clk_ref ~12MHz */
    clocks_state.resus_countdown_us = us ? us : 1;
    clocks_state.resus_pending = 1;
    if (tr) fprintf(stderr, "[RESUS] scheduled in %u us (timeout field %u)\n",
                    clocks_state.resus_countdown_us, timeout_cycles);
}

void clocks_resus_tick(uint32_t us) {
    if (!clocks_state.resus_pending)
        return;
    if (us < clocks_state.resus_countdown_us) {
        clocks_state.resus_countdown_us -= us;
        return;
    }
    clocks_state.resus_pending = 0;
    clocks_state.resus_countdown_us = 0;
    if (!(clocks_state.resus_ctrl & (1u << 8)) || !resus_condition_broken())
        return;                                     /* recovered in time */
    clocks_state.resus_status = 1;                  /* RESUSSED */
    /* Hardware forces clk_sys onto clk_ref (SRC=0). */
    clocks_state.clk_ctrl[CLK_SYS] &= ~1u;
    {
        static int tr = -1;
        if (tr < 0) tr = getenv("PICOEMU_RESUS_TRACE") ? 1 : 0;
        if (tr) fprintf(stderr, "[RESUS] EVENT fired inte=0x%x\n",
                        clocks_state.clocks_inte);
    }
    if (clocks_state.clocks_inte & 1u) {
        nvic_signal_rp2350_irq(membus_rp2350_mode ? RP2350_IRQ_CLOCKS_IRQ
                                                  : IRQ_CLOCKS_IRQ);
    }
}

static void clocks_domain_write(uint32_t addr, uint32_t val, uint32_t alias) {
    uint32_t offset = addr & 0xFFF;

    /* Clock generator registers */
    if (offset < NUM_CLOCK_GENERATORS * 0x0C) {
        uint32_t gen = offset / 0x0C;
        uint32_t reg = offset % 0x0C;
        switch (reg) {
            case CLK_CTRL_OFFSET:
                clocks_state.clk_ctrl[gen] = apply_alias_write(
                    clocks_state.clk_ctrl[gen], val, alias);
                if (gen == CLK_SYS)
                    resus_maybe_schedule();
                break;
            case CLK_DIV_OFFSET:
                clocks_state.clk_div[gen] = apply_alias_write(
                    clocks_state.clk_div[gen], val, alias);
                break;
            default:
                break;
        }
    }
    /* CLK_SYS resuscitation registers (arch-disjoint offsets:
     * RP2040 CTRL 0x78 / INTE 0xBC; RP2350 CTRL 0x84 / INTE 0xC8). */
    {
        uint32_t resus_ctrl_off = membus_rp2350_mode ? 0x84u : 0x78u;
        uint32_t inte_off = membus_rp2350_mode ? 0xC8u : 0xBCu;
        if (offset == resus_ctrl_off) {
            clocks_state.resus_ctrl = apply_alias_write(
                clocks_state.resus_ctrl, val, alias) & 0x111FFu;
            if (clocks_state.resus_ctrl & (1u << 16)) {   /* CLEAR */
                clocks_state.resus_status = 0;
                clocks_state.resus_pending = 0;
                clocks_state.resus_countdown_us = 0;
            }
            if (clocks_state.resus_ctrl & (1u << 12)) {   /* FRCE */
                clocks_state.resus_countdown_us = 1;
                clocks_state.resus_pending = 1;
            } else {
                resus_maybe_schedule();
            }
        } else if (offset == inte_off) {
            clocks_state.clocks_inte = apply_alias_write(
                clocks_state.clocks_inte, val, alias) & 1u;
        }
    }
    /* Other writes silently accepted */
}

/* ========================================================================
 * XOSC
 * ======================================================================== */

static uint32_t xosc_read(uint32_t addr) {
    uint32_t offset = addr & 0xFFF;
    switch (offset) {
        case 0x00: /* CTRL */
            return clocks_state.xosc_ctrl;
        case 0x04: /* STATUS */
            /* Always report STABLE and ENABLED */
            return XOSC_STATUS_STABLE | XOSC_STATUS_ENABLED;
        case 0x0C: /* STARTUP */
            return clocks_state.xosc_startup;
        case 0x1C: /* COUNT */
            return clocks_state.xosc_count;
        default:
            return 0;
    }
}

static void xosc_write(uint32_t addr, uint32_t val, uint32_t alias) {
    uint32_t offset = addr & 0xFFF;
    switch (offset) {
        case 0x00: /* CTRL */
            clocks_state.xosc_ctrl = apply_alias_write(
                clocks_state.xosc_ctrl, val, alias);
            break;
        case 0x0C: /* STARTUP */
            clocks_state.xosc_startup = apply_alias_write(
                clocks_state.xosc_startup, val, alias);
            break;
        case 0x1C: /* COUNT */
            clocks_state.xosc_count = apply_alias_write(
                clocks_state.xosc_count, val, alias);
            break;
        default:
            break;
    }
}

/* ========================================================================
 * PLL (shared between PLL_SYS and PLL_USB)
 * ======================================================================== */

static uint32_t pll_read(pll_state_t *pll, uint32_t offset) {
    switch (offset) {
        case PLL_CS_OFFSET: {
            /* LOCK reports the PLL actually running: cleared while
             * PD or VCOPD powers the PLL/VCO down (datasheet PLL_CS).
             * Hardwiring LOCK=1 made SDK pll_init() take its
             * "already correctly configured" early return after a
             * pll_deinit, leaving the PLL powered down forever
             * (hello_resus callback re-init hung in clock_configure
             * waiting for a dead PLL). Lock asserts immediately once
             * PD+VCOPD clear, as SDK pll_init's poll expects. */
            int locked = !(pll->pwr & 1u) && !(pll->pwr & (1u << 5));
            return pll->cs | (locked ? PLL_CS_LOCK : 0);
        }
        case PLL_PWR_OFFSET:
            return pll->pwr;
        case PLL_FBDIV_INT_OFFSET:
            return pll->fbdiv;
        case PLL_PRIM_OFFSET:
            return pll->prim;
        default:
            return 0;
    }
}

static void pll_write(pll_state_t *pll, uint32_t offset, uint32_t val,
                       uint32_t alias) {
    switch (offset) {
        case PLL_CS_OFFSET:
            pll->cs = apply_alias_write(pll->cs, val, alias);
            break;
        case PLL_PWR_OFFSET:
            pll->pwr = apply_alias_write(pll->pwr, val, alias);
            break;
        case PLL_FBDIV_INT_OFFSET:
            pll->fbdiv = apply_alias_write(pll->fbdiv, val, alias);
            break;
        case PLL_PRIM_OFFSET:
            pll->prim = apply_alias_write(pll->prim, val, alias);
            break;
        default:
            break;
    }
}

/* ========================================================================
 * Watchdog
 * ======================================================================== */

uint32_t watchdog_read(uint32_t addr) {
    uint32_t offset = addr & 0xFFF;
    switch (offset) {
        case 0x00: /* CTRL: sticky ENABLE/PAUSE/TRIGGER + live TIME countdown */
            return (clocks_state.wdog_ctrl & WATCHDOG_CTRL_RW_MASK) |
                   (clocks_state.wdog_time & WATCHDOG_CTRL_TIME_MASK);
        case 0x04: /* LOAD/TIMELOAD: write-only on silicon; last load is
                    * readable here so host-side polls (the browser runner's
                    * legacy WDT poll) can compute the period. Guests never
                    * rely on a LOAD readback (undefined on hardware). */
            return clocks_state.wdog_load & WATCHDOG_LOAD_MASK;
        case 0x08: /* REASON */
            return clocks_state.wdog_reason & 0x3u;
        case 0x2C: /* TICK */
            /* Return stored value with RUNNING bit set if ENABLE is set */
            if (clocks_state.wdog_tick & WATCHDOG_TICK_ENABLE) {
                return clocks_state.wdog_tick | WATCHDOG_TICK_RUNNING;
            }
            return clocks_state.wdog_tick;
        default:
            /* Scratch registers at offset 0x0C - 0x28 */
            if (offset >= 0x0C && offset <= 0x28 && (offset & 0x3) == 0) {
                uint32_t idx = (offset - 0x0C) / 4;
                if (idx < WATCHDOG_NUM_SCRATCH)
                    return clocks_state.wdog_scratch[idx];
            }
            return 0;
    }
}

/* Fire the watchdog reset: sticky TRIGGER + REASON latch + reboot request
 * for the existing main/wasm reboot polls. Idempotent — repeated fires
 * while a reboot is already pending change nothing observable. */
static void watchdog_fire(uint32_t reason_bit) {
    clocks_state.wdog_ctrl |= WATCHDOG_CTRL_TRIGGER;
    clocks_state.wdog_reason |= reason_bit;
    watchdog_reboot_pending = 1;
    /* POWMAN WDSEL coupling (datasheet §3.5): POWMAN only observes
     * watchdog resets when PSM_WDSEL selects CLOCKS (bit5) or an
     * earlier stage (bits 0..5); latch HAD_WATCHDOG_* in the active
     * POWMAN instance per its WDSEL bits. */
    if (membus_rp2350_mode && (clocks_state.psm_wdsel & 0x3Fu)) {
        extern void rp2350_powman_note_watchdog_reset(void);
        rp2350_powman_note_watchdog_reset();
    }
}

void watchdog_write(uint32_t addr, uint32_t val, uint32_t alias) {
    uint32_t offset = addr & 0xFFF;
    switch (offset) {
        case 0x00: /* CTRL */ {
            /* TIME[23:0] is read-only: mask writes to the writable bits so
             * a read-modify-write poller (browser runner) that writes the
             * live countdown back cannot disturb it. */
            uint32_t new_ctrl = apply_alias_write(
                clocks_state.wdog_ctrl, val, alias) & WATCHDOG_CTRL_RW_MASK;
            /* Bit 31 = TRIGGER (self-clearing on silicon; kept sticky here
             * until the reboot poll consumes it, as before). */
            if (new_ctrl & WATCHDOG_CTRL_TRIGGER) {
                clocks_state.wdog_ctrl = new_ctrl;
                watchdog_fire(WATCHDOG_REASON_FORCE);
            } else {
                clocks_state.wdog_ctrl = new_ctrl;
            }
            break;
        }
        case 0x04: /* LOAD/TIMELOAD: writing loads the countdown timer
                    * immediately (SDK watchdog_update() feed path), any alias */
            clocks_state.wdog_load = val & WATCHDOG_LOAD_MASK;
            clocks_state.wdog_time = clocks_state.wdog_load;
            break;
        case 0x2C: /* TICK */
            clocks_state.wdog_tick = apply_alias_write(
                clocks_state.wdog_tick, val, alias);
            break;
        default:
            /* Scratch registers */
            if (offset >= 0x0C && offset <= 0x28 && (offset & 0x3) == 0) {
                uint32_t idx = (offset - 0x0C) / 4;
                if (idx < WATCHDOG_NUM_SCRATCH) {
                    clocks_state.wdog_scratch[idx] = apply_alias_write(
                        clocks_state.wdog_scratch[idx], val, alias);
                }
            }
            break;
    }
}

/* Engine-side countdown (see watchdog_tick declaration). Driven from
 * timer_tick(), i.e. emulated microseconds: M0+ timing_tick, WFI/WFE
 * fast-forward chunks, RV32 CLINT-derived us, and the wasm step loops all
 * funnel through there, so every path that advances guest time advances
 * the watchdog exactly once per us. */
void watchdog_tick(uint32_t us) {
    if (us == 0)
        return;
    uint32_t ctrl = clocks_state.wdog_ctrl;
    if (!(ctrl & WATCHDOG_CTRL_ENABLE))
        return; /* disabled: countdown paused, TIME retained */
    if (ctrl & WATCHDOG_CTRL_TRIGGER)
        return; /* already fired: frozen at zero until the reboot poll runs */
    if ((ctrl & WATCHDOG_CTRL_PAUSE_DBG0) && clocks_state.wdog_dbg_paused[0])
        return;
    if ((ctrl & WATCHDOG_CTRL_PAUSE_DBG1) && clocks_state.wdog_dbg_paused[1])
        return;
    /* 1MHz WDT tick domain: 1us == 1 tick. RP2040 errata RP2040-E1 makes
     * silicon decrement twice per tick (the SDK doubles LOAD to
     * compensate); RP2350 decrements once. */
    uint64_t dec = (uint64_t)us * (membus_rp2350_mode ? 1u : 2u);
    if (clocks_state.wdog_time == 0) {
        /* Enabled at TIME=0 (reset value): firmware that sets
         * CTRL.ENABLE before writing TIMELOAD (TinyOS), or loads 0,
         * must not fire on the first tick. Silicon's down-counter
         * fires on decrement *to* zero from a non-zero value and
         * wraps through zero; only a full 24-bit cycle reaches zero
         * again. */
        if (dec >= 0x1000000ULL) {
            watchdog_fire(WATCHDOG_REASON_TIMER);
        } else {
            clocks_state.wdog_time =
                (uint32_t)((0x1000000ULL - dec) & WATCHDOG_CTRL_TIME_MASK);
        }
    } else if (dec >= clocks_state.wdog_time) {
        clocks_state.wdog_time = 0;
        watchdog_fire(WATCHDOG_REASON_TIMER);
    } else {
        clocks_state.wdog_time -= (uint32_t)dec;
    }
}

void watchdog_set_debug_paused(int core, int paused) {
    if (core < 0 || core > 1)
        return;
    clocks_state.wdog_dbg_paused[core] = paused ? 1 : 0;
}

void watchdog_snapshot(watchdog_snapshot_t *snap) {
    if (!snap)
        return;
    memcpy(snap->scratch, clocks_state.wdog_scratch,
           sizeof(clocks_state.wdog_scratch));
    snap->reason = clocks_state.wdog_reason;
}

void watchdog_restore(const watchdog_snapshot_t *snap) {
    if (!snap)
        return;
    memcpy(clocks_state.wdog_scratch, snap->scratch,
           sizeof(clocks_state.wdog_scratch));
    clocks_state.wdog_reason = snap->reason & 0x3u;
}

/* ========================================================================
 * PSM (Power State Machine)
 * ======================================================================== */

uint32_t psm_read(uint32_t addr) {
    uint32_t offset = addr & 0xFFF;
    uint32_t mask = psm_all_mask();

    switch (offset) {
        case PSM_FRCE_ON_OFFSET:
            return clocks_state.psm_frce_on;
        case PSM_FRCE_OFF_OFFSET:
            return clocks_state.psm_frce_off;
        case PSM_WDSEL_OFFSET:
            return clocks_state.psm_wdsel;
        case PSM_DONE_OFFSET:
            /* DONE = subsystem out of reset: force-off wins unless
             * force-on overrides it (reset asserted iff
             * FRCE_OFF & ~FRCE_ON). With FRCE_ON=0 (the usual case)
             * this is the previous ~FRCE_OFF readback. */
            return (clocks_state.psm_frce_on |
                    ~clocks_state.psm_frce_off) & mask;
        default:
            return 0;
    }
}

void psm_write(uint32_t addr, uint32_t val, uint32_t alias) {
    uint32_t offset = addr & 0xFFF;
    uint32_t mask = psm_all_mask();
    uint32_t proc1_mask = psm_proc1_mask();
    /* Core1 reset assertion under the DONE truth table
     * (FRCE_OFF & ~FRCE_ON); drive SIO only on a change so unrelated
     * PSM writes cannot fight the RESETS-driven reset state. */
    int prev_core1_reset =
        ((clocks_state.psm_frce_off & proc1_mask) != 0) &&
        ((clocks_state.psm_frce_on & proc1_mask) == 0);

    switch (offset) {
        case PSM_FRCE_ON_OFFSET:
            clocks_state.psm_frce_on = apply_alias_write(
                clocks_state.psm_frce_on, val, alias) & mask;
            break;
        case PSM_FRCE_OFF_OFFSET:
            clocks_state.psm_frce_off = apply_alias_write(
                clocks_state.psm_frce_off, val, alias) & mask;
            break;
        case PSM_WDSEL_OFFSET:
            clocks_state.psm_wdsel = apply_alias_write(
                clocks_state.psm_wdsel, val, alias) & mask;
            break;
        default:
            break;
    }

    if (offset == PSM_FRCE_ON_OFFSET || offset == PSM_FRCE_OFF_OFFSET) {
        int core1_reset =
            ((clocks_state.psm_frce_off & proc1_mask) != 0) &&
            ((clocks_state.psm_frce_on & proc1_mask) == 0);
        if (core1_reset != prev_core1_reset)
            sio_set_core1_reset(core1_reset);
    }
}

/* ========================================================================
 * ROSC (Ring Oscillator) - 0x40060000
 * ======================================================================== */

static uint32_t rosc_read(uint32_t addr) {
    uint32_t offset = addr & 0xFFF;
    switch (offset) {
    case 0x00: return clocks_state.rosc_ctrl;
    case 0x04: return clocks_state.rosc_freqa;
    case 0x08: return clocks_state.rosc_freqb;
    case 0x10: return clocks_state.rosc_div;
    case 0x14: return clocks_state.rosc_phase;
    case 0x18: {
        /* STATUS: bit 31=STABLE, bit 24=ENABLED, bit 12=DIV_RUNNING */
        uint32_t enabled = ((clocks_state.rosc_ctrl >> 12) & 0xFFF) == 0xFAB ? 1 : 0;
        return (1u << 31) | (enabled << 24) | (1u << 12);
    }
    case 0x1C: {
        /* RANDOMBIT: pseudo-random via LFSR */
        uint32_t s = clocks_state.rosc_random_state;
        if (s == 0) s = 0xDEADBEEF;
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        clocks_state.rosc_random_state = s;
        return s & 1;
    }
    case 0x20: return clocks_state.rosc_count;
    default: return 0;
    }
}

static void rosc_write(uint32_t addr, uint32_t val, uint32_t alias) {
    uint32_t offset = addr & 0xFFF;
    switch (offset) {
    case 0x00:
        clocks_state.rosc_ctrl = apply_alias_write(clocks_state.rosc_ctrl, val, alias);
        break;
    case 0x04:
        clocks_state.rosc_freqa = apply_alias_write(clocks_state.rosc_freqa, val, alias);
        break;
    case 0x08:
        clocks_state.rosc_freqb = apply_alias_write(clocks_state.rosc_freqb, val, alias);
        break;
    case 0x10:
        clocks_state.rosc_div = apply_alias_write(clocks_state.rosc_div, val, alias);
        break;
    case 0x14:
        clocks_state.rosc_phase = apply_alias_write(clocks_state.rosc_phase, val, alias);
        break;
    case 0x20:
        clocks_state.rosc_count = apply_alias_write(clocks_state.rosc_count, val, alias);
        break;
    default:
        break;
    }
}

/* ========================================================================
 * Top-level dispatch (called from membus.c)
 * ======================================================================== */

uint32_t clocks_read32(uint32_t addr) {
    /* Reads always return the canonical register value regardless of alias */
    uint32_t base_aligned = addr & ~0x3FFF;
    uint32_t reg_offset = addr & 0xFFF;
    (void)reg_offset; /* Used implicitly by sub-readers via addr masking */

    /* Map to canonical address for reading */
    uint32_t canonical = base_aligned | (addr & 0xFFF);

    /* RP2350 bases first when in RP2350 mode: 0x40010000 is PSM on RP2040
     * but CLOCKS on RP2350, and 0x40058000 is WATCHDOG on RP2040 but
     * PLL_USB on RP2350. Checking RP2040 first would misroute both. */
    if (membus_rp2350_mode) {
        if (base_aligned == RP2350_RESETS_BASE)
            return resets_read(canonical);
        if (base_aligned == RP2350_CLOCKS_BASE)
            return clocks_domain_read(canonical);
        if (base_aligned == RP2350_XOSC_BASE)
            return xosc_read(canonical);
        if (base_aligned == RP2350_PLL_SYS_BASE)
            return pll_read(&clocks_state.pll_sys, canonical & 0xFFF);
        if (base_aligned == RP2350_PLL_USB_BASE)
            return pll_read(&clocks_state.pll_usb, canonical & 0xFFF);
        if (base_aligned == RP2350_WATCHDOG_BASE)
            return watchdog_read(canonical);
        if (base_aligned == RP2350_PSM_BASE)
            return psm_read(canonical);
        if (base_aligned == RP2350_ROSC_BASE)
            return rosc_read(canonical);
    }

    /* RP2040 bases (and shared bases) */
    if (base_aligned == RESETS_BASE)
        return resets_read(canonical);
    if (base_aligned == CLOCKS_BASE)
        return clocks_domain_read(canonical);
    if (base_aligned == XOSC_BASE)
        return xosc_read(canonical);
    if (base_aligned == PLL_SYS_BASE)
        return pll_read(&clocks_state.pll_sys, canonical & 0xFFF);
    if (base_aligned == PLL_USB_BASE)
        return pll_read(&clocks_state.pll_usb, canonical & 0xFFF);
    if (base_aligned == WATCHDOG_BASE)
        return watchdog_read(canonical);
    if (base_aligned == PSM_BASE)
        return psm_read(canonical);
    if (base_aligned == ROSC_BASE)
        return rosc_read(canonical);

    return 0;
}

void clocks_write32(uint32_t addr, uint32_t val) {
    uint32_t base_aligned = addr & ~0x3FFF;
    uint32_t alias = (addr >> 12) & 0x3;
    uint32_t canonical = base_aligned | (addr & 0xFFF);

    /* RP2350 bases first when in RP2350 mode (see read path: 0x40010000
     * and 0x40058000 collide with RP2040 PSM/WATCHDOG). */
    if (membus_rp2350_mode && base_aligned == RP2350_RESETS_BASE)
        resets_write(canonical, val, alias);
    else if (membus_rp2350_mode && base_aligned == RP2350_CLOCKS_BASE)
        clocks_domain_write(canonical, val, alias);
    else if (membus_rp2350_mode && base_aligned == RP2350_XOSC_BASE)
        xosc_write(canonical, val, alias);
    else if (membus_rp2350_mode && base_aligned == RP2350_PLL_SYS_BASE) {
        pll_write(&clocks_state.pll_sys, canonical & 0xFFF, val, alias);
        if ((canonical & 0xFFF) == PLL_PWR_OFFSET) resus_maybe_schedule();
    }
    else if (membus_rp2350_mode && base_aligned == RP2350_PLL_USB_BASE)
        pll_write(&clocks_state.pll_usb, canonical & 0xFFF, val, alias);
    else if (membus_rp2350_mode && base_aligned == RP2350_WATCHDOG_BASE)
        watchdog_write(canonical, val, alias);
    else if (membus_rp2350_mode && base_aligned == RP2350_PSM_BASE)
        psm_write(canonical, val, alias);
    else if (membus_rp2350_mode && base_aligned == RP2350_ROSC_BASE)
        rosc_write(canonical, val, alias);
    /* RP2040 bases (and shared bases) */
    else if (base_aligned == RESETS_BASE)
        resets_write(canonical, val, alias);
    else if (base_aligned == CLOCKS_BASE)
        clocks_domain_write(canonical, val, alias);
    else if (base_aligned == XOSC_BASE)
        xosc_write(canonical, val, alias);
    else if (base_aligned == PLL_SYS_BASE) {
        pll_write(&clocks_state.pll_sys, canonical & 0xFFF, val, alias);
        if ((canonical & 0xFFF) == PLL_PWR_OFFSET) resus_maybe_schedule();
    }
    else if (base_aligned == PLL_USB_BASE)
        pll_write(&clocks_state.pll_usb, canonical & 0xFFF, val, alias);
    else if (base_aligned == WATCHDOG_BASE)
        watchdog_write(canonical, val, alias);
    else if (base_aligned == PSM_BASE)
        psm_write(canonical, val, alias);
    else if (base_aligned == ROSC_BASE)
        rosc_write(canonical, val, alias);
}
