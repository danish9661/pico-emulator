/*
 * RP2350-Specific Peripheral Emulation
 *
 * Implements TICKS, POWMAN, QMI, OTP, BOOTRAM, TIMER1, GLITCH,
 * CORESIGHT, and ACCESSCTRL peripherals for RP2350 emulation.
 */

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "rp2350_rv/rp2350_periph.h"
#include "rp2350_rv/rp2350_memmap.h"
#include "qspidev.h"

/* Shared ACCESSCTRL endpoint map lives in devtools.c. Declared here
 * directly instead of including devtools.h: that header also declares
 * devtools' own ticks_read/otp_read models, whose names clash with
 * the static helpers of the same name further down this file. */
extern int accessctrl_endpoint_offset(uint32_t addr);
/* CoreSight model lives in devtools.c; declare only its entry points
 * (including devtools.h here would clash with the ticks and otp helpers above). */
uint32_t stubwin_read(uint32_t addr);
void stubwin_write(uint32_t addr, uint32_t val);
/* Per-core ETM (0xE0041000) + CTI (0xE0042000) windows dispatch to
 * the shared devtools.c model, mirroring the ARM membus path
 * (membus.c etm_match routing). Without this, an RV-mode guest
 * could not program the ETM registers at all (the RV retirement
 * observers were unreachable from guest code): writes fell into
 * the unmapped/default space. etm_core() inside devtools.c reads
 * the ARM active_core (0 in RV mode), so this wires hart0/live
 * single-hart guests; hart1 register programming keeps touching
 * core 0's ETM window, a pre-existing etm_core() limitation. */
int etm_match(uint32_t addr);
uint32_t etm_read(uint32_t addr);
void etm_write(uint32_t addr, uint32_t val);
/* GPIO pin sampling for POWMAN PWRUP wake channels (gpio.c is always
 * in EMU_SOURCES; declared here like the timer_read32 externs below
 * instead of including gpio.h). */
extern uint8_t gpio_get_pin(uint8_t pin);
/* Sub-tick pwrup evidence (gpio.c INTR edge latch, non-destructive). */
extern uint8_t gpio_pin_edge_latched(uint8_t pin, uint8_t rising);

/* Active POWMAN instance for cross-layer hooks (SWD coresight
 * pwrupreq, watchdog WDSEL latching): the most recently inited
 * rp2350_periph_state. Production has exactly one (owned by
 * rv_membus); tests init standalone states and the last init wins.
 * powman_clint is the rv_clint_state_t registered by rv_membus_init
 * for level-style MEIP delivery of IRQ44/45 alongside the NVIC
 * rising-edge path. */
static rp2350_powman_state_t *powman_active;
static void *powman_clint;
static int powman_coresight_active(const rp2350_powman_state_t *p);
/* BOD comparator eval (defined with the injection hooks below);
 * pend_reset=0 at init (boot-time level, no reboot request). */
static void powman_bod_eval(rp2350_powman_state_t *p, int pend_reset);

/* ========================================================================
 * Initialization
 * ======================================================================== */

void rp2350_periph_init(rp2350_periph_state_t *state, int for_arm) {
    /* ARM: bx lr (0x4770) in Thumb. RISC-V: jalr x0, 0(ra) (0x00008067) */
    static const uint32_t bootram_stub_arm = 0x00004770u;
    static const uint32_t bootram_stub_rv  = 0x00008067u;
    const uint32_t bootram_xip_reentry_stub = for_arm ? bootram_stub_arm : bootram_stub_rv;

    memset(state, 0, sizeof(*state));
    powman_active = &state->powman; /* cross-layer hooks (SWD/watchdog) */

    /* TICKS: enable proc0/proc1/timer0 by default (1 tick per cycle) */
    state->ticks.ctrl[0] = 1;  /* PROC0 enabled */
    state->ticks.ctrl[1] = 1;  /* PROC1 enabled */
    state->ticks.ctrl[2] = 1;  /* TIMER0 enabled */
    state->ticks.ctrl[3] = 1;  /* TIMER1 enabled */
    state->ticks.ctrl[4] = 1;  /* WATCHDOG enabled */

    /* POWMAN reset values (SDK hardware/regs/powman.h POWMAN_*_RESET).
     * STATE.CURRENT resets to 0xF (all domains down) at POR, but the
     * bootrom sequencer powers every domain up before guest code runs
     * and the emulator boots straight at the guest, so the
     * guest-visible state is all-up (CURRENT=REQ=0) — the same
     * post-bootrom convention as the CPACR reset state. CHIP_RESET
     * likewise reads HAD_POR, the reset cause of an emulator boot. */
    state->powman.vreg_ctrl = 0x00008050;
    state->powman.vreg = 0x000000B0;
    state->powman.vreg_lp_entry = 0x000000B4;
    state->powman.vreg_lp_exit = 0x000000B0;
    state->powman.bod = 0x000000B1;
    state->powman.bod_lp_entry = 0x000000B0;
    state->powman.bod_lp_exit = 0x000000B1;
    state->powman.lposc = 0x00000203;
    state->powman.chip_reset = 0x00010000; /* HAD_POR */
    state->powman.seq_cfg = 0x000011F0;
    state->powman.state_current = 0; /* all domains powered (inverted encoding) */
    state->powman.state_req = 0;
    state->powman.seq_step_domain = -1;
    state->powman.pow_fastdiv = 0x00000040;
    state->powman.pow_delay = 0x00002011;
    state->powman.ext_ctrl[0] = 0x0000003F;
    state->powman.ext_ctrl[1] = 0x0000003F;
    state->powman.lposc_freq_khz_int = 0x00000020;
    state->powman.lposc_freq_khz_frac = 0x0000C49C;
    state->powman.xosc_freq_khz_int = 0x00002EE0;
    for (int i = 0; i < 4; i++)
        state->powman.pwrup[i] = 0x0000003F; /* SOURCE=none, disabled */

    /* Supply rail for the BOD comparator: 3300mV default,
     * PICOEMU_VDD_MV env override (host test stimulus). A boot-time
     * trip latches HAD_BOR but does not pend a reboot. */
    state->powman.supply_mv = 3300;
    {
        const char *e = getenv("PICOEMU_VDD_MV");
        if (e && *e) {
            char *end = NULL;
            long v = strtol(e, &end, 10);
            if (end != e && v > 0) state->powman.supply_mv = (uint32_t)v;
        }
    }
    powman_bod_eval(&state->powman, 0);

    /* QMI: default flash read command (03h, standard SPI) */
    state->qmi.m0_rcmd = 0x03000000;
    state->qmi.direct_csr = 0x01;  /* EN=1 */

    /* OTP: unprogrammed (all 0xFFFF) */
    memset(state->otp.data, 0xFF, sizeof(state->otp.data));

    /* BOOTRAM: cleared */
    memset(state->bootram, 0, BOOTRAM_SIZE);
    state->bootram_bootlock_stat = 0xFF;  /* All bootlocks start unclaimed. */
    /* The RP2350 SDK later copies BOOTRAM_BASE into a RAM buffer and calls it
     * to "re-enter XIP". In the emulator XIP stays accessible, so a simple
     * return stub is sufficient and avoids jumping into zero-filled RAM. */
    memcpy(state->bootram, &bootram_xip_reentry_stub, sizeof(bootram_xip_reentry_stub));

    /* Timer1: starts at 0 */
    state->timer1.time_us = 0;

    /* ACCESSCTRL: default all-access */
    memset(state->accessctrl_regs, 0xFF, sizeof(state->accessctrl_regs));
}

/* ========================================================================
 * Address Matching
 * ======================================================================== */

int rp2350_periph_match(uint32_t addr) {
    /* CORESIGHT window: raw address (alias-strip would mangle the
     * 0x1000-aligned subwindow bits); no atomic aliases there. */
    if (addr >= RP2350_CORESIGHT_BASE && addr < RP2350_CORESIGHT_BASE + 0x10000) return 1;
    if (etm_match(addr)) return 1; /* per-core ETM/CTI windows */
    if (addr >= 0x50700000u && addr < 0x50701000u) return 1;
    uint32_t base = addr & ~0x3000u;  /* Strip atomic aliases */

    /* TICKS */
    if (base >= RP2350_TICKS_BASE && base < RP2350_TICKS_BASE + 0x100) return 1;
    /* POWMAN */
    if (base >= RP2350_POWMAN_BASE && base < RP2350_POWMAN_BASE + 0x100) return 1;
    /* QMI */
    if (base >= RP2350_QMI_BASE && base < RP2350_QMI_BASE + 0x100) return 1;
    /* OTP controller */
    if (base >= RP2350_OTP_BASE && base < RP2350_OTP_BASE + 0x100) return 1;
    /* OTP data */
    if (addr >= RP2350_OTP_DATA_BASE && addr < RP2350_OTP_DATA_BASE + OTP_NUM_ROWS * 4) return 1;
    /* BOOTRAM scratch plus adjacent bootrom-owned registers */
    if (addr >= RP2350_BOOTRAM_BASE && addr < RP2350_BOOTRAM_BASE + BOOTRAM_REGS_END) return 1;
    /* TIMER1 */
    if (base >= RP2350_TIMER1_BASE && base < RP2350_TIMER1_BASE + 0x100) return 1;
    /* GLITCH */
    if (base >= RP2350_GLITCH_BASE && base < RP2350_GLITCH_BASE + 0x20) return 1;
    /* CORESIGHT: low register window (0x00-0x3F) plus ID window
     * (0xFF0-0xFFF, CIDR/PIDR readbacks mirroring the ARM stubwin
     * values in devtools.c). ETM trace output is not modelled. */
    if (base >= RP2350_CORESIGHT_BASE && base < RP2350_CORESIGHT_BASE + 0x40) return 1;
    if (addr >= RP2350_CORESIGHT_BASE + 0xFF0u && addr < RP2350_CORESIGHT_BASE + 0x1000u) return 1;
    /* ACCESSCTRL */
    if (base >= RP2350_ACCESSCTRL_BASE && base < RP2350_ACCESSCTRL_BASE + 0x100) return 1;
    /* TIMER0 at RP2350 address (moved from 0x40054000 to 0x400B0000) */
    if (base >= RP2350_TIMER0_BASE && base < RP2350_TIMER0_BASE + 0x100) return 1;
    /* XIP_CTRL */
    if (base >= 0x400C8000u && base < 0x400C8020u) return 1;
    /* TRNG / SHA-256: delegate to the shared devtools models */
    if (base >= RP2350_TRNG_BASE && base < RP2350_TRNG_BASE + 0x1000) return 1;
    if (base >= RP2350_SHA256_BASE && base < RP2350_SHA256_BASE + 0x1000) return 1;

    return 0;
}

/* ========================================================================
 * TICKS (0x40108000)
 * Each generator: CTRL at +0, CYCLES at +4, 8 bytes per generator
 * ======================================================================== */

static uint32_t ticks_read(rp2350_ticks_state_t *t, uint32_t offset) {
    uint32_t gen = offset / 8;
    uint32_t reg = offset % 8;
    if (gen >= RP2350_TICKS_NUM_GENERATORS) return 0;
    return (reg == 0) ? t->ctrl[gen] : t->cycles[gen];
}

static void ticks_write(rp2350_ticks_state_t *t, uint32_t offset, uint32_t val) {
    uint32_t gen = offset / 8;
    uint32_t reg = offset % 8;
    if (gen >= RP2350_TICKS_NUM_GENERATORS) return;
    if (reg == 0) t->ctrl[gen] = val;
    /* CYCLES is read-only */
}

/* ========================================================================
 * POWMAN (0x40100000) — RP2350 power manager (datasheet §3.5; register
 * map in rp2350_periph.h). Silicon address is 0x40100000 on both the
 * ARM and RISC-V personalities (SDK addressmap.h POWMAN_BASE); the
 * membus routes the ARM path here too when RP2350 mode is on.
 * (0x40108000 is TICKS, 0x40160000 is TBMAN — neither is POWMAN.)
 *
 * Guest-visible semantics modelled:
 *  - password-gated writes (0x5AFE in bits[31:16] sets BADPASSWD and
 *    drops the write otherwise), atomic-alias aware storage;
 *  - VREG/BOD control storage with SDK reset values; brown-out
 *    comparator over the host supply rail (see BOD block below):
 *    trip latches HAD_BOR, asserts INTR.VREG_OUTPUT_LOW level and
 *    VREG_STS.VOUT_OK=0, pends IRQ44 and sets
 *    watchdog_reboot_pending; recovery clears the levels only;
 *  - STATE power-domain sequencer: REQ/CURRENT inverted domain bits
 *    (bit3 SWCORE, bit2 XIP, bit1 SRAM0, bit0 SRAM1; 1 = powered
 *    down), invalid-transition detection (mixed up+down in one
 *    request, or SWCORE up with XIP down -> BAD_SW_REQ, power-ups
 *    applied and power-downs ignored — datasheet §6.2.3.1 / SDK
 *    POWMAN_STATE description). Accepted requests run the sequencer
 *    timed (below), stepwise in CURRENT: power-ups step
 *    SRAM1->SRAM0->XIP->SWCORE, power-downs in reverse (SWCORE down
 *    excepted, see WAITING). STATE.CHANGING (bit13 RO) reads 1 from
 *    the REQ write until the last step completes; while CHANGING,
 *    ALL POWMAN register writes are ignored (STATE description:
 *    "POWMAN register writes are ignored until the transition
 *    completes"; SEQ_CFG field note: "Writes are ignored while
 *    POWMAN_STATE_CHANGING=1") — including correct-password writes,
 *    WC clears, and the ungated SCRATCH/BOOT cells. The password
 *    gate still runs first for protected registers (a bad-password
 *    write during CHANGING latches BADPASSWD as usual). A STATE
 *    write during CHANGING that attempts to change REQ latches
 *    REQ_IGNORED (WC) — the one side effect retained for an ignored
 *    request (STATE_REQ_IGNORED: "a software state change request
 *    was ignored because it clashed with an ongoing hardware or
 *    debugger request"). A REQ write that would power SWCORE down
 *    while a pwrup request is pending is likewise ignored with
 *    REQ_IGNORED set (SDK powman_set_power_state checks exactly
 *    this). Step durations come from POW_DELAY (reset 0x2011: SRAM
 *    32 ticks, XIP/SWCORE 1 lposc period) modelled at the datasheet
 *    minima in POWMAN_SEQ_*_US (header), advanced by the us delta
 *    in rp2350_timer1_tick independent of TIMER.RUN (the sequencer
 *    runs on clk_pow, not the AON timer).
 *    SWCORE power-down parks in WAITING and never starts CHANGING:
 *    datasheet keeps WAITING until the processors halt, and the
 *    emulator never halts them (documented instant-park model — do
 *    not halt emulated cores for this). There is no DONE-equivalent
 *    STATE bit (bits[13:0] are CURRENT/REQ/REQ_IGNORED/
 *    PWRUP_WHILE_WAITING/BAD_SW_REQ/BAD_HW_REQ/WAITING/CHANGING), so
 *    WAITING persisting with CURRENT unchanged is the completion
 *    observable; rewriting REQ (cancel/change) is the exit. The
 *    whole parked request (including any SRAM/XIP downs in it)
 *    waits, REQ may be rewritten while WAITING (datasheet).
 *    BAD_HW_REQ (bit11, RO) reads 0: no in-tree hardware requester
 *    can issue an invalid REQ. Evidence: the clocks.c PSM/watchdog
 *    path (psm_write stores FRCE_ON/OFF/WDSEL only; watchdog_fire
 *    latches TRIGGER/REASON + reboot-pending only) never writes
 *    POWMAN STATE, and POWMAN WDSEL is storage-only here. The one
 *    modelled hardware requester is the pwrup wake below (plus the
 *    debugger coresight wake): both issue homogeneous power-up
 *    REQs by construction, which are always valid P1->P0
 *    transitions (datasheet §6.2.3), so BAD_HW_REQ stays 0. SW
 *    writes cannot set it (RO field, dropped like other RO bits);
 *  - interrupts: INTS (INTR|INTF)&INTE rising edges signal the
 *    M33 NVIC on BOTH cores via nvic_signal_irq() — IRQ44
 *    (POWMAN_IRQ_POW) for INTR bits 0/2/3 (VREG_OUTPUT_LOW /
 *    STATE_REQ_IGNORED / PWRUP_WHILE_WAITING) and IRQ45
 *    (POWMAN_IRQ_TIMER) for INTR bit1 (TIMER alarm), per the
 *    datasheet §3.2.1 interrupt list / SDK intctrl.h (the two
 *    POWMAN outputs). Signal sites: every POWMAN write (wrapper),
 *    the timer tick, and the injection hooks. RV32: no PLIC block
 *    exists in-tree and rp2350_periph_state_t carries no CLINT
 *    handle (the TIMER1->CLINT ext-pending bridge lives in the
 *    main/wasm step loops, which peek timer1.intr edges), so RV
 *    guests read INTS but MEIP delivery for POWMAN is NOT wired —
 *    documented gap, not a silent omission;
 *  - wake sources (PWRUP0..3 GPIO + AON alarm + coresight):
 *    GPIO0..47 channels sample gpio_get_pin() on each tick. Edge
 *    mode also latches on a sub-tick pulse via the GPIO INTR edge
 *    latch (gpio_pin_edge_latched, refreshed on PWRUPn writes so
 *    a pre-enable stale latch cannot false-trigger; a second pulse
 *    is missed if the guest never clears that GPIO latch — the
 *    injection hook is the workaround). QSPI sources 48..53
 *    (48 qspi_ss, 49..52 qspi_sd0..3, 53 qspi_sclk) sample live
 *    pad levels from the QSPI device model (qdev_qspi_pad_level;
 *    SS low during direct-mode frames/XIP pulses, SCLK last-driven
 *    per byte clocked, SD last-driven bits — qspidev.h). Edge mode
 *    on QSPI sources also latches on sub-tick pad transitions via
 *    the qdev edge flags (consumed by this eval; refreshed without
 *    latching on PWRUPn writes, like pwrup_pin_prev).
 *    Sources >53 (incl. 63/none reset) are invalid and ignored
 *    (datasheet PWRUPn: "An invalid selection will be ignored").
 *    Level mode asserts while the pin matches DIRECTION; edge mode
 *    latches PWRUPn.STATUS (WC). RAW_STATUS reads the live pin
 *    level when enabled (GPIO or QSPI source), else 0. The alarm asserts when
 *    TIMER.PWRUP_ON_ALARM+ALARM_ENAB and the fired latch/due time
 *    is reached (TIMER.ALARM is a WC latch here; it re-fires while
 *    enabled past the alarm time, per the SDK note). Asserting any
 *    source while WAITING latches PWRUP_WHILE_WAITING and
 *    REQ_IGNORED (datasheet §6.2.3.1: the parked REQ transition is
 *    halted) and runs the hardware wake: SWCORE+XIP power up
 *    always, SRAM0/1 power up iff SEQ_CFG HW_PWRUP_SRAM0/1==0
 *    (1 = no change; SDK powman_configure_wakeup_state), sequenced
 *    through CURRENT with REQ rewritten to the hardware target
 *    (valid ups only, see BAD_HW_REQ above). Park-model note: if
 *    that target equals CURRENT (SWCORE never actually went down
 *    in the park model), no transition begins and WAITING persists
 *    as before. A coresight (debugger CSYSPWRUPREQ, §6.2.3.3)
 *    wake instead powers ALL domains (P0.0) and, while asserted
 *    and unmasked by DBG_PWRCFG.IGNORE, inhibits SW REQ changes
 *    with REQ_IGNORED. CURRENT_PWRUP_REQ composes the lowest
 *    active source code (1..4 pwrup, 5 coresight, 6 alarm —
 *    simultaneous-source priority is not specified by the
 *    datasheet and modelled ascending); clearing a channel
 *    ENABLE (or ALARM_ENAB for the alarm) drops its request.
 *    LAST_SWCORE_PWRUP captures CURRENT_PWRUP_REQ when a SWCORE
 *    power-up step completes, and at a hardware wake that starts
 *    a transition out of WAITING (in the park model no SWCORE
 *    step runs, the wake itself is the power-up event). Injection
 *    hooks (rp2350_powman_inject_*_pwrup, set_coresight_pwrup)
 *    model events with no guest pin stimulus, in the style of
 *    rp2350_powman_set_had_bor;
 *  - CHIP_RESET cause latches (HAD_* read-only, RESCUE_FLAG
 *    write-1-to-clear, DOUBLE_TAP stored) — the brown-out cause is
 *    HAD_BOR (there is no separate BOD status register on RP2350;
 *    the clear-on-write status latches that do exist are
 *    STATE.REQ_IGNORED / PWRUP_WHILE_WAITING, INTR.VREG_OUTPUT_LOW,
 *    CHIP_RESET.RESCUE_FLAG and BADPASSWD, all WC here);
 *  - AON timer storage (SET_TIME loads, TIMER.RUN advances in ms via
 *    rp2350_timer1_tick with the sub-ms remainder carried in
 *    timer_sub_us — previously dropped, so repeated sub-ms ticks
 *    now accumulate), ALARM latch/compare, scratch/boot storage.
 * Not modelled: a membus call site for qdev_xip_access (XIP pad
 * pulses are exposed by the QSPI model but the membus XIP read/
 * write paths do not note them yet), a real SW-DP CSYSPWRUPREQ driver
 * (host-injected), RV32 MEIP delivery of POWMAN IRQs (no PLIC /
 * no periph->CLINT handle in-tree), watchdog->POWMAN WDSEL reset
 * coupling (clocks.c watchdog path never touches POWMAN), and
 * low-power state entry actually parking cores.
 * ======================================================================== */

#define POWMAN_PASSWORD 0x5AFE0000u
#define POWMAN_CHIP_RESET_HAD_BOR_BIT 0x00020000u
/* NVIC outputs (SDK intctrl.h POWMAN_IRQ_POW/TIMER; nvic.h defines
 * RP2350_IRQ_POWMAN_POW/TIMER with the same numbers). */
#define POWMAN_IRQ_POW   44u
#define POWMAN_IRQ_TIMER 45u

/* INTS rising-edge -> NVIC delivery (defined at powman_intr_raw;
 * forward-declared for the injection hooks above it). */
static void powman_intr_update_irq(rp2350_powman_state_t *p);
static void powman_hw_wake_on_pwrup(rp2350_powman_state_t *p);

void rp2350_powman_register_clint(void *clint) { powman_clint = clint; }

/* Watchdog-reset coupling (datasheet §3.5; SDK POWMAN_WDSEL at
 * 0x30, CHIP_RESET HAD_WATCHDOG_* bits 28/24/23/22): called by the
 * clocks.c watchdog fire path when PSM_WDSEL selects CLOCKS or an
 * earlier stage (POWMAN ignores watchdog resets otherwise). Latches
 * HAD_WATCHDOG_RESET_{PSM,SWCORE,POWMAN,POWMAN_ASYNC} per WDSEL. */
void rp2350_powman_note_watchdog_reset(void) {
    rp2350_powman_state_t *p = powman_active;
    if (!p) return;
    uint32_t w = p->wdsel & 0x1111u;
    if (w & 0x1000u) p->chip_reset |= (1u << 28); /* RESET_PSM */
    if (w & 0x0100u) p->chip_reset |= (1u << 24); /* RESET_SWCORE */
    if (w & 0x0010u) p->chip_reset |= (1u << 23); /* RESET_POWMAN */
    if (w & 0x0001u) p->chip_reset |= (1u << 22); /* RESET_POWMAN_ASYNC */
}

/* SW-DP CTRL/STAT.CSYSPWRUPREQ -> POWMAN coresight wake source. */
void rp2350_powman_swd_pwrupreq(int asserted) {
    if (powman_active)
        rp2350_powman_set_coresight_pwrup(powman_active, asserted);
}

/* CSYSPWRUPACK follows the coresight wake source when a POWMAN
 * instance exists; legacy stub behaviour (ack asserted) otherwise. */
int rp2350_powman_swd_pwrupack(void) {
    if (!powman_active) return 1;
    return powman_coresight_active(powman_active) ? 1 : 0;
}

void rp2350_powman_set_had_bor(rp2350_powman_state_t *p) {
    p->chip_reset |= POWMAN_CHIP_RESET_HAD_BOR_BIT;
}

void rp2350_powman_set_vreg_low(rp2350_powman_state_t *p) {
    p->intr_vreg_low = 1;
    powman_intr_update_irq(p);
}

/* --- Brown-out detector -------------------------------------------- */

/* Threshold per SDK hardware/regs/powman.h POWMAN_BOD_VSEL:
 * "00000 - 0.473V, 00001 - 0.516V, 00010 - 0.559V, ...,
 *  10001 - 1.204V" — 473mV base, 43mV/step; the header lists
 * VSEL 0x00..0x11, so larger codes clamp at 1204mV. */
static uint32_t powman_bod_threshold_mv(uint32_t vsel) {
    if (vsel > 17u) vsel = 17u;
    return 473u + 43u * vsel;
}

/* Comparator output level. Enabled + selected settings by power
 * state (SDK POWMAN_SEQ_CFG USE_BOD_LP/USE_BOD_HP: "Set to 0 to
 * prevent automatic switching to bod low power mode when
 * switched-core is powered down" / "...high power mode when
 * switched-core is powered up" — each "takes effect when the
 * swcore is next powered down/up"):
 *  - SWCORE down (CURRENT bit3, or the WAITING park model where
 *    CURRENT stays up under a parked SWCORE-down REQ): LP_ENTRY
 *    settings if USE_BOD_LP, else the HP BOD settings;
 *  - SWCORE up: HP BOD settings if USE_BOD_HP, else LP_EXIT.
 * BOD/BOD_LP_ENTRY/BOD_LP_EXIT bit0 is EN ("enable brown-out
 * detection, 0=not enabled, 1=enabled"); bits[8:4] is VSEL. */
static int powman_bod_level(const rp2350_powman_state_t *p) {
    int swcore_down = (p->state_current & 0x8u) != 0 ||
                      (p->state_waiting && (p->state_req & 0x8u));
    uint32_t reg;
    if (swcore_down && (p->seq_cfg & 0x40u))
        reg = p->bod_lp_entry;
    else if (!swcore_down && !(p->seq_cfg & 0x80u))
        reg = p->bod_lp_exit;
    else
        reg = p->bod;
    if (!(reg & 1u)) return 0; /* EN=0: never trips */
    return p->supply_mv < powman_bod_threshold_mv((reg >> 4) & 0x1Fu);
}

/* Rising trip edge latches CHIP_RESET.HAD_BOR ("Last reset was
 * from the brown-out detection block", SDK POWMAN_CHIP_RESET_
 * HAD_BOR) and, outside boot-time init, sets the established
 * reset-pending flag clocks.c watchdog fires use
 * (watchdog_reboot_pending, polled by the main/wasm loops, which
 * run picoemu_watchdog_reboot()). Recovery (level falls) leaves
 * HAD_BOR latched; INTR.VREG_OUTPUT_LOW is composed from the
 * level in powman_intr_raw, so it clears on recovery. */
static void powman_bod_eval(rp2350_powman_state_t *p, int pend_reset) {
    int trip = powman_bod_level(p);
    if (trip && !p->bod_tripped) {
        p->chip_reset |= POWMAN_CHIP_RESET_HAD_BOR_BIT;
        if (pend_reset) {
            extern int watchdog_reboot_pending; /* clocks.c */
            watchdog_reboot_pending = 1;
        }
    }
    p->bod_tripped = trip ? 1 : 0;
}

void rp2350_powman_set_supply_mv(rp2350_powman_state_t *p, uint32_t mv) {
    if (!p) return;
    p->supply_mv = mv;
    powman_bod_eval(p, 1);
    powman_intr_update_irq(p);
}

uint32_t rp2350_powman_supply_mv(const rp2350_powman_state_t *p) {
    return p ? p->supply_mv : 0;
}

int rp2350_powman_bod_tripped(const rp2350_powman_state_t *p) {
    return p ? p->bod_tripped : 0;
}

/* Alias application (0=direct, 1=XOR, 2=SET, 3=CLR) masked to field. */
static uint32_t powman_apply(uint32_t cur, uint32_t eff, uint32_t mask,
                             int alias) {
    uint32_t n;
    switch (alias) {
    case 2: n = cur | eff; break;
    case 3: n = cur & ~eff; break;
    case 1: n = cur ^ eff; break;
    default: n = eff; break;
    }
    return n & mask;
}

/* --- AON alarm + pwrup wake sources ---------------------------------- */

static uint64_t powman_alarm_time(const rp2350_powman_state_t *p) {
    uint64_t alarm = 0;
    for (int i = 0; i < 4; i++) alarm |= (uint64_t)p->alarm_time[i] << (48 - 16 * i);
    return alarm;
}

/* ALARM_ENAB set and the (ms) timer at/past the alarm time. Composition
 * (not the latch) so enabling the alarm when already due reads fired
 * immediately, as the previous model did; the WC latch in
 * timer_alarm_latched covers expiry-then-disable-then-read sequences
 * where the guest cleared ALARM_ENAB only after the tick latched it
 * — gated by ALARM_ENAB at every read, matching the old bit. */
static int powman_alarm_due(const rp2350_powman_state_t *p) {
    return (p->timer_ctrl & 0x10u) && /* ALARM_ENAB */
           (p->timer_alarm_latched || p->timer >= powman_alarm_time(p));
}

static int powman_alarm_pwrup_active(const rp2350_powman_state_t *p) {
    if (!(p->timer_ctrl & 0x20u)) return 0; /* PWRUP_ON_ALARM */
    if (!(p->timer_ctrl & 0x10u)) return 0; /* ALARM_ENAB (clears req) */
    return p->pwrup_alarm_force || powman_alarm_due(p);
}

/* Live pin level for a PWRUP channel source: 0..47 = GPIO
 * (gpio_get_pin); 48..53 = QSPI pads sampled from the QSPI device
 * model (qdev_qspi_pad_level: SS/SCLK/SD driven by QMI direct-mode
 * frames and XIP access pulses). Sources >53 are invalid. */
static uint8_t powman_pwrup_pin_level(const rp2350_powman_state_t *p, int ch) {
    uint32_t source = p->pwrup[ch] & 0x3Fu;
    if (source >= POWMAN_PWRUP_SOURCE_QSPI_SS)
        return qdev_qspi_pad_level(source);
    return gpio_get_pin((uint8_t)source) ? 1 : 0;
}

static int powman_pwrup_channel_active(const rp2350_powman_state_t *p, int ch) {
    uint32_t cfg = p->pwrup[ch];
    if (!(cfg & 0x40u)) return 0;            /* ENABLE */
    uint32_t source = cfg & 0x3Fu;
    /* Datasheet PWRUPn: "An invalid selection will be ignored"
     * (sources >53, incl. the 63/none reset value). */
    if (source > POWMAN_PWRUP_SOURCE_QSPI_SCLK) return 0;
    if (cfg & 0x100u) return p->pwrup_status[ch] != 0; /* MODE=edge: latch */
    /* MODE=level: asserted while pin == DIRECTION level, for GPIO
     * and QSPI-pad sources alike (live sample). */
    return powman_pwrup_pin_level(p, ch) == ((cfg >> 7) & 1u);
}

/* Debugger CSYSPWRUPREQ request, masked by DBG_PWRCFG.IGNORE
 * (datasheet §6.2.3.3). */
static int powman_coresight_active(const rp2350_powman_state_t *p) {
    return p->pwrup_coresight_force && !(p->dbg_pwrcfg & 1u);
}

/* CURRENT_PWRUP_REQ composition (datasheet source codes 0..6, header).
 * Simultaneous-source priority is unspecified; modelled ascending
 * (pwrup0..3, coresight, alarm). */
static uint32_t powman_current_pwrup_req(const rp2350_powman_state_t *p) {
    for (int ch = 0; ch < 4; ch++)
        if (powman_pwrup_channel_active(p, ch)) return (uint32_t)(1 + ch);
    if (powman_coresight_active(p)) return POWMAN_PWRUP_REQ_CORESIGHT;
    if (powman_alarm_pwrup_active(p)) return POWMAN_PWRUP_REQ_ALARM;
    return POWMAN_PWRUP_REQ_CHIP_RESET;
}

/* A wake source became active: if the sequencer is parked in WAITING
 * (SWCORE power-down pending), latch PWRUP_WHILE_WAITING and
 * REQ_IGNORED (datasheet §6.2.3.1: "the transition requested via
 * STATE.REQ will be halted and the power up request completed...
 * PWRUP_WHILE_WAITING and REQ_IGNORED will be set") and run the
 * hardware wake (powman_hw_wake_on_pwrup, after the sequencer). */
static void powman_pwrup_assert_event(rp2350_powman_state_t *p) {
    if (!p->state_waiting) return;
    p->state_pwrup_while_waiting = 1;
    p->state_req_ignored = 1;
    powman_hw_wake_on_pwrup(p);
}

/* Sample PWRUP pins (tick path: sample_edges=1 also latches edge
 * detections) and fire assert events for sources that newly became
 * active since the last eval. Called from rp2350_timer1_tick and on
 * PWRUPn writes (sample_edges=0 there: refresh prev levels only, so
 * enabling a channel does not false-edge on a static level). */
static void powman_pwrup_eval(rp2350_powman_state_t *p, int sample_edges) {
    /* Fast path: nothing enabled/configured (the usual case) — pin
     * prev levels are refreshed on PWRUPn writes, so skipping the
     * sampling here cannot false-edge a later enable. */
    int any_enabled = 0;
    for (int ch = 0; ch < 4; ch++)
        if (p->pwrup[ch] & 0x40u) any_enabled = 1;
    if (!any_enabled && !p->pwrup_alarm_force && !powman_coresight_active(p) &&
        !(p->timer_ctrl & 0x20u)) { /* PWRUP_ON_ALARM */
        p->pwrup_prev_active = 0;
        return;
    }
    uint32_t active = 0;
    for (int ch = 0; ch < 4; ch++) {
        uint32_t cfg = p->pwrup[ch];
        uint8_t level = powman_pwrup_pin_level(p, ch);
        if ((cfg & 0x40u) && (cfg & 0x100u) && (cfg & 0x3Fu) < 48u) {
            /* Sub-tick evidence: the GPIO INTR edge latch records a
             * transition into the asserted level even if the pin has
             * already returned before this tick (sampled-edge logic
             * below cannot see that pulse). The latch is refreshed on
             * every eval — including PWRUPn writes (sample_edges=0),
             * mirroring pwrup_pin_prev — so enabling a channel does
             * not false-trigger on a stale pre-enable latch. */
            uint8_t latched = gpio_pin_edge_latched(
                (uint8_t)(cfg & 0x3Fu), (uint8_t)((cfg >> 7) & 1u));
            if (sample_edges && latched && !p->pwrup_gpio_edge_seen[ch])
                p->pwrup_status[ch] = 1;     /* sub-tick edge into asserted level */
            p->pwrup_gpio_edge_seen[ch] = latched;
        } else if ((cfg & 0x40u) && (cfg & 0x100u)) {
            /* QSPI source (48..53): sub-tick evidence is the qdev
             * pad edge flag (SS fall at frame start, SCLK toggles,
             * SD last-bit changes). POWMAN owns consuming it: peek,
             * latch STATUS on a sampling eval, then clear — also on
             * refresh evals (PWRUPn writes), so enabling a channel
             * mid-frame does not false-edge on pre-enable activity. */
            uint32_t src = cfg & 0x3Fu;
            uint8_t rising = (uint8_t)((cfg >> 7) & 1u);
            if (sample_edges && qdev_qspi_pad_edge_latched(src, rising))
                p->pwrup_status[ch] = 1;     /* sub-tick edge into asserted level */
            qdev_qspi_pad_edge_clear(src, rising);
        }
        if (sample_edges && (cfg & 0x40u) && (cfg & 0x100u) &&
            level != p->pwrup_pin_prev[ch] &&
            level == ((cfg >> 7) & 1u))
            p->pwrup_status[ch] = 1;         /* sampled edge into asserted level */
        p->pwrup_pin_prev[ch] = level;
        if (powman_pwrup_channel_active(p, ch)) active |= 1u << ch;
    }
    if (powman_alarm_pwrup_active(p)) active |= 1u << 4;
    if (powman_coresight_active(p)) active |= 1u << 5;
    if (active & ~p->pwrup_prev_active)
        powman_pwrup_assert_event(p);
    p->pwrup_prev_active = active;
}

void rp2350_powman_inject_gpio_pwrup(rp2350_powman_state_t *p, int channel) {
    if (!p || channel < 0 || channel > 3) return;
    p->pwrup_status[channel] = 1;            /* edge-latch semantics */
    p->pwrup_pin_prev[channel] = (uint8_t)((p->pwrup[channel] >> 7) & 1u);
    powman_pwrup_assert_event(p);
    p->pwrup_prev_active |= 1u << channel;   /* eval: not "new" again */
    powman_intr_update_irq(p);
}

void rp2350_powman_inject_alarm_pwrup(rp2350_powman_state_t *p) {
    if (!p) return;
    p->pwrup_alarm_force = 1;
    powman_pwrup_assert_event(p);
    p->pwrup_prev_active |= 1u << 4;
    powman_intr_update_irq(p);
}

void rp2350_powman_set_coresight_pwrup(rp2350_powman_state_t *p, int asserted) {
    if (!p) return;
    uint8_t was = p->pwrup_coresight_force;
    p->pwrup_coresight_force = asserted ? 1 : 0;
    if (asserted && !was) {
        powman_pwrup_assert_event(p);
        p->pwrup_prev_active |= 1u << 5;   /* eval: not "new" again */
    } else if (!asserted) {
        p->pwrup_prev_active &= ~(1u << 5);
    }
    powman_intr_update_irq(p);
}

/* --- Power sequencer -------------------------------------------------- */

/* Duration (us) of one sequencer step for a domain, from POW_DELAY
 * fields at step start (datasheet §3.5; header POWMAN_SEQ_*_US). */
static uint32_t powman_seq_step_us(const rp2350_powman_state_t *p, int domain) {
    uint32_t pd = p->pow_delay;
    if (domain <= 1) {                       /* SRAM1/SRAM0: SRAM_STEP[15:8] */
        uint32_t units = (pd >> 8) & 0xFFu;
        return (units ? units : 1u) * POWMAN_SEQ_SRAM_TICK_US;
    }
    if (domain == 2) {                       /* XIP: XIP_STEP[7:4] lposc periods */
        uint32_t units = (pd >> 4) & 0xFu;
        return (units ? units : 1u) * POWMAN_SEQ_LPOSC_PERIOD_US;
    }                                        /* SWCORE: SWCORE_STEP[3:0] */
    uint32_t units = pd & 0xFu;
    return (units ? units : 1u) * POWMAN_SEQ_LPOSC_PERIOD_US;
}

/* Next domain to step: ups in SRAM1,SRAM0,XIP,SWCORE order; downs in
 * reverse (XIP,SRAM0,SRAM1,SWCORE — SWCORE down never reaches the
 * sequencer, it parks in WAITING, so it is never pending here).
 * Valid runs are homogeneous and invalid runs keep ups only, so the
 * pending set is single-direction. */
static int powman_seq_next_domain(const rp2350_powman_state_t *p) {
    static const uint8_t up_order[4] = {0, 1, 2, 3};
    static const uint8_t down_order[4] = {2, 1, 0, 3};
    int ups = (p->state_current & ~p->seq_target) & p->seq_pending;
    const uint8_t *order = ups ? up_order : down_order;
    for (int i = 0; i < 4; i++)
        if (p->seq_pending & (1u << order[i])) return order[i];
    return -1;
}

/* Start a sequencer run toward target (already-validated effective
 * target: req_new, or cur&req_new for invalid ups-only). Clears
 * WAITING in all cases (incl. the no-op target==CURRENT cancel). */
static void powman_seq_start(rp2350_powman_state_t *p, uint32_t target) {
    p->state_waiting = 0;
    p->seq_target = target & 0xFu;
    p->seq_pending = (p->state_current ^ p->seq_target) & 0xFu;
    p->seq_step_domain = -1;
    p->seq_step_us = 0;
    p->seq_elapsed_us = 0;
    p->state_changing = p->seq_pending != 0;
}

/* Hardware wake power-up (datasheet §6.2.3.2 transitions from P1
 * states; §6.2.3.3 debugger transitions): a pwrup source asserted
 * while a SWCORE power-down is parked in WAITING halts the parked
 * request and completes a power-up instead. SWCORE and XIP always
 * power up; SRAM0/1 power up iff SEQ_CFG HW_PWRUP_SRAM0/1 == 0
 * (==1 is "no change" — SDK powman_configure_wakeup_state sets the
 * bit exactly when the SRAM state is unchanged sleep->wake, and
 * clears it for OFF->ON). A coresight (debugger) wake powers ALL
 * domains (P0.0, §6.2.3.3) regardless of the HW_PWRUP bits. The
 * hardware REQ is written back to state_req (STATE_REQ is "written
 * by software or hardware"); it is homogeneous ups only, hence
 * always a valid transition — this is the modelled hardware
 * requester behind BAD_HW_REQ==0 (it cannot be invalid).
 * Park-model note: SWCORE never went down in CURRENT here, so if
 * the target equals CURRENT no sequencer run begins and WAITING
 * persists (the pre-existing park behaviour/tests); otherwise the
 * run clears WAITING, sets CHANGING, and captures
 * LAST_SWCORE_PWRUP — no SWCORE step runs in the park model, so
 * the wake itself captures as the power-up event. */
static void powman_hw_wake_on_pwrup(rp2350_powman_state_t *p) {
    if (!p->state_waiting || p->state_changing) return;
    uint32_t target;
    if (powman_coresight_active(p)) {
        target = 0;                          /* debugger: P0.0, all up */
    } else {
        target = p->state_current & 0xFu;
        target &= ~0x8u;                     /* SWCORE up (always) */
        target &= ~0x4u;                     /* XIP up (always) */
        if (!(p->seq_cfg & POWMAN_SEQ_CFG_HW_PWRUP_SRAM0))
            target &= ~0x2u;                 /* SRAM0 up */
        if (!(p->seq_cfg & POWMAN_SEQ_CFG_HW_PWRUP_SRAM1))
            target &= ~0x1u;                 /* SRAM1 up */
    }
    if (target == (p->state_current & 0xFu)) return; /* park no-op */
    p->last_swcore_pwrup = powman_current_pwrup_req(p);
    p->state_req = target;
    powman_seq_start(p, target);             /* clears WAITING */
}

/* Advance the sequencer by us (rp2350_timer1_tick). CURRENT flips one
 * domain per completed step; CHANGING clears with the last step. A
 * SWCORE power-up step captures LAST_SWCORE_PWRUP. */
static void powman_seq_tick(rp2350_powman_state_t *p, uint32_t us) {
    while (us && p->state_changing) {
        if (p->seq_step_domain < 0) {
            int d = powman_seq_next_domain(p);
            if (d < 0) { p->state_changing = 0; break; }
            p->seq_step_domain = d;
            p->seq_step_us = powman_seq_step_us(p, d);
            p->seq_elapsed_us = 0;
        }
        uint32_t remain = p->seq_step_us - p->seq_elapsed_us;
        uint32_t consume = us < remain ? us : remain;
        p->seq_elapsed_us += consume;
        us -= consume;
        if (p->seq_elapsed_us >= p->seq_step_us) {
            int d = p->seq_step_domain;
            uint32_t bit = 1u << d;
            if (p->seq_target & bit) p->state_current |= bit;
            else                     p->state_current &= ~bit;
            p->seq_pending &= ~bit;
            p->seq_step_domain = -1;
            p->seq_elapsed_us = 0;
            if (d == 3 && !(p->seq_target & bit)) /* SWCORE up step */
                p->last_swcore_pwrup = powman_current_pwrup_req(p);
            if (!p->seq_pending) p->state_changing = 0;
        }
    }
}

static uint32_t powman_intr_raw(const rp2350_powman_state_t *p) {
    uint32_t v = 0;
    if (p->intr_vreg_low || p->bod_tripped) v |= 1u << 0;  /* VREG_OUTPUT_LOW (WC latch | BOD level) */
    if (powman_alarm_due(p)) v |= 1u << 1;                 /* TIMER (ALARM_ENAB-gated) */
    if (p->state_req_ignored) v |= 1u << 2;
    if (p->state_pwrup_while_waiting) v |= 1u << 3;
    return v;
}

/* INTS rising-edge -> M33 NVIC delivery. POWMAN has two NVIC
 * outputs (datasheet §3.2.1 list; SDK intctrl.h): IRQ44
 * POWMAN_IRQ_POW aggregates INTR bits 0/2/3 (VREG_OUTPUT_LOW,
 * STATE_REQ_IGNORED, PWRUP_WHILE_WAITING), IRQ45
 * POWMAN_IRQ_TIMER is INTR bit1 (TIMER alarm). nvic_signal_irq()
 * pends BOTH cores (shared peripheral line; each core gates on
 * its own ISER). Called after every POWMAN write (wrapper), at
 * the end of rp2350_timer1_tick, and from the injection hooks —
 * the TIMER1 model in this file signals the same way. RV32 has
 * no PLIC and no periph->CLINT handle in-tree (see file header),
 * so this NVIC-only delivery is the documented RV gap. */
static void powman_intr_update_irq(rp2350_powman_state_t *p) {
    extern void nvic_signal_irq(uint32_t irq);
    uint32_t ints = (powman_intr_raw(p) | p->intf) & p->inte;
    uint32_t rising = ints & ~p->intr_prev_ints;
    p->intr_prev_ints = ints;
    if (rising & 0xDu) nvic_signal_irq(POWMAN_IRQ_POW);    /* bits 0,2,3 */
    if (rising & 0x2u) nvic_signal_irq(POWMAN_IRQ_TIMER);  /* bit 1 */
    /* Level-style delivery to the RV32 CLINT external pending bits
     * (there is no PLIC in-tree; rv_cpu.c MEIE gates from
     * ext_pending). Registered by rv_membus_init. */
    if (powman_clint) {
        extern void rv_clint_set_ext_pending(void *clint, uint32_t irq_num);
        extern void rv_clint_clear_ext_pending(void *clint, uint32_t irq_num);
        if (ints & 0xDu) rv_clint_set_ext_pending(powman_clint, POWMAN_IRQ_POW);
        else rv_clint_clear_ext_pending(powman_clint, POWMAN_IRQ_POW);
        if (ints & 0x2u) rv_clint_set_ext_pending(powman_clint, POWMAN_IRQ_TIMER);
        else rv_clint_clear_ext_pending(powman_clint, POWMAN_IRQ_TIMER);
    }
}

static uint32_t powman_read(rp2350_powman_state_t *p, uint32_t offset) {
    switch (offset) {
    case 0x00: return p->badpasswd;
    case 0x04: return p->vreg_ctrl;
    case 0x08: return p->bod_tripped ? 0x00u : 0x10u; /* VREG_STS: VOUT_OK level with BOD */
    case 0x0C: return p->vreg;
    case 0x10: return p->vreg_lp_entry;
    case 0x14: return p->vreg_lp_exit;
    case 0x18: return p->bod_ctrl;
    case 0x1C: return p->bod;
    case 0x20: return p->bod_lp_entry;
    case 0x24: return p->bod_lp_exit;
    case 0x28: return p->lposc;
    case 0x2C: return p->chip_reset;
    case 0x30: return p->wdsel;
    case 0x34: { /* SEQ_CFG: USING_* status bits composed from USE_* */
        uint32_t v = p->seq_cfg & 0x11F3u;
        if (v & 0x1000u) v |= 1u << 20; /* USING_FAST_POWCK follows USE_FAST_POWCK */
        if (p->state_current == 0xFu) { /* low-power state: LP modes in use */
            if (v & 0x40u) v |= 1u << 17;  /* USING_BOD_LP */
            if (v & 0x10u) v |= 1u << 16;  /* USING_VREG_LP */
        }
        return v;
    }
    case 0x38: /* STATE: BAD_HW_REQ (bit11) reads 0 — modelled HW
                * requests (pwrup/debugger wake) are valid by
                * construction; no other HW requester exists
                * in-tree (file header). Bit11 is RO: SW writes to
                * it are dropped by the REQ-field-only write path. */
        return (p->state_current & 0xFu) |
               ((p->state_req & 0xFu) << 4) |
               ((uint32_t)p->state_req_ignored << 8) |
               ((uint32_t)p->state_pwrup_while_waiting << 9) |
               ((uint32_t)p->state_bad_sw_req << 10) |
               ((uint32_t)p->state_waiting << 12) |
               ((uint32_t)p->state_changing << 13);
    case 0x3C: return p->pow_fastdiv;
    case 0x40: return p->pow_delay;
    case 0x44: return p->ext_ctrl[0];
    case 0x48: return p->ext_ctrl[1];
    case 0x4C: return p->ext_time_ref;
    case 0x50: return p->lposc_freq_khz_int;
    case 0x54: return p->lposc_freq_khz_frac;
    case 0x58: return p->xosc_freq_khz_int;
    case 0x5C: return p->xosc_freq_khz_frac;
    case 0x70: return (uint32_t)(p->timer >> 32); /* READ_TIME_UPPER */
    case 0x74: return (uint32_t)p->timer;         /* READ_TIME_LOWER */
    case 0x88: { /* TIMER: USING_* composed, ALARM is read-only status */
        uint32_t v = p->timer_ctrl & 0x2333u;
        if (v & 0x2000u) v |= 1u << 19;
        if (v & 0x0400u) v |= 1u << 18;
        if (v & 0x0200u) v |= 1u << 17;
        if (v & 0x0100u) v |= 1u << 16;
        if (powman_intr_raw(p) & 2u) v |= 1u << 6;
        return v;
    }
    case 0x9C: return powman_current_pwrup_req(p); /* CURRENT_PWRUP_REQ */
    case 0xA0: return p->last_swcore_pwrup & 0x7Fu; /* LAST_SWCORE_PWRUP */
    case 0xA4: return p->dbg_pwrcfg;
    case 0xA8: return p->bootdis;
    case 0xAC: return p->dbgconfig;
    case 0xE0: return powman_intr_raw(p);
    case 0xE4: return p->inte;
    case 0xE8: return p->intf;
    case 0xEC: return (powman_intr_raw(p) | p->intf) & p->inte; /* INTS */
    default:
        if (offset >= 0x60 && offset < 0x70)
            return p->set_time[(offset - 0x60) / 4];
        if (offset >= 0x78 && offset < 0x88)
            return p->alarm_time[(offset - 0x78) / 4];
        if (offset >= 0x8C && offset < 0x9C) {
            /* PWRUPn: RW bits[8:0] | STATUS latch bit9 (WC) | RAW_STATUS
             * bit10 = live pin level when ENABLE (GPIO or QSPI source). */
            uint32_t ch = (offset - 0x8C) / 4;
            uint32_t v = p->pwrup[ch] & 0x1FFu;
            if (p->pwrup_status[ch]) v |= 0x200u;
            if ((v & 0x40u) && powman_pwrup_pin_level(p, (int)ch)) v |= 0x400u;
            return v;
        }
        if (offset >= 0xB0 && offset < 0xD0)
            return p->scratch[(offset - 0xB0) / 4];
        if (offset >= 0xD0 && offset < 0xE0)
            return p->boot[(offset - 0xD0) / 4];
        return 0;
    }
}

static void powman_write_inner(rp2350_powman_state_t *p, uint32_t offset,
                               uint32_t val, int alias) {
    /* SCRATCH/BOOT are full 32-bit storage: they cannot carry the
     * password in bits[31:16] while holding arbitrary data, and the
     * SDK never password-writes them, so they stay password-ungated
     * (as in the previous model) with alias application on the full
     * word — but like every POWMAN register they are ignored while
     * STATE.CHANGING=1 (STATE description, file header). */
    if (offset >= 0xB0 && offset < 0xD0) {
        if (!p->state_changing) {
            uint32_t idx = (offset - 0xB0) / 4;
            p->scratch[idx] = powman_apply(p->scratch[idx], val, 0xFFFFFFFFu, alias);
        }
        return;
    }
    if (offset >= 0xD0 && offset < 0xE0) {
        if (!p->state_changing) {
            uint32_t idx = (offset - 0xD0) / 4;
            p->boot[idx] = powman_apply(p->boot[idx], val, 0xFFFFFFFFu, alias);
        }
        return;
    }
    if ((val & 0xFFFF0000u) != POWMAN_PASSWORD) {
        p->badpasswd = 1;
        return;
    }
    /* CHANGING gate (datasheet STATE/SEQ_CFG descriptions, file
     * header): every remaining POWMAN write — any register, any
     * alias, including WC clears — is ignored until the transition
     * completes. Sole retained side effect: a STATE write that
     * attempts to change REQ latches REQ_IGNORED. REQ may still be
     * rewritten while WAITING (CHANGING=0 then), per the datasheet. */
    if (p->state_changing) {
        if (offset == 0x38) {
            uint32_t req_new = powman_apply(p->state_req,
                                            (val >> 4) & 0xFu, 0xFu, alias);
            if (req_new != (p->state_req & 0xFu)) p->state_req_ignored = 1;
        }
        return;
    }
    uint32_t eff = val & 0xFFFFu;
    switch (offset) {
    case 0x00: /* BADPASSWD: write-1-to-clear, any alias */
        if (eff & 1u) p->badpasswd = 0;
        break;
    case 0x04: p->vreg_ctrl = powman_apply(p->vreg_ctrl, eff, 0xB170u, alias); break;
    case 0x08: break; /* VREG_STS read-only */
    case 0x0C: p->vreg = powman_apply(p->vreg, eff, 0x01F2u, alias); break;
    case 0x10: p->vreg_lp_entry = powman_apply(p->vreg_lp_entry, eff, 0x01F6u, alias); break;
    case 0x14: p->vreg_lp_exit = powman_apply(p->vreg_lp_exit, eff, 0x01F6u, alias); break;
    case 0x18: p->bod_ctrl = powman_apply(p->bod_ctrl, eff, 0x1000u, alias); break;
    case 0x1C: p->bod = powman_apply(p->bod, eff, 0x01F1u, alias); break;
    case 0x20: p->bod_lp_entry = powman_apply(p->bod_lp_entry, eff, 0x01F1u, alias); break;
    case 0x24: p->bod_lp_exit = powman_apply(p->bod_lp_exit, eff, 0x01F1u, alias); break;
    case 0x28: p->lposc = powman_apply(p->lposc, eff, 0x03F3u, alias); break;
    case 0x2C: { /* CHIP_RESET: HAD_* RO, RESCUE_FLAG WC, DOUBLE_TAP RW */
        if (eff & 0x10u) p->chip_reset &= ~0x10u; /* RESCUE_FLAG, any alias */
        uint32_t dt = powman_apply(p->chip_reset & 1u, eff, 1u, alias);
        p->chip_reset = (p->chip_reset & ~1u) | dt;
        break;
    }
    case 0x30: p->wdsel = powman_apply(p->wdsel, eff, 0x1111u, alias); break;
    case 0x34: /* SEQ_CFG (CHANGING gate above handles the ignore) */
        p->seq_cfg = powman_apply(p->seq_cfg, eff, 0x11F3u, alias);
        break;
    case 0x38: { /* STATE */
        if (eff & 0x100u) p->state_req_ignored = 0;        /* WC, any alias */
        if (eff & 0x200u) p->state_pwrup_while_waiting = 0; /* WC, any alias */
        uint32_t req_new = powman_apply(p->state_req, (eff >> 4) & 0xFu, 0xFu, alias);
        uint32_t cur = p->state_current & 0xFu;
        /* CHANGING is handled by the gate above (WC bits included). */
        if (powman_coresight_active(p) &&
            req_new != (p->state_req & 0xFu)) {
            /* Debugger CSYSPWRUPREQ asserted: SW transitions are
             * inhibited, REQ_IGNORED is the guest-visible hint
             * (datasheet §6.2.3.3). WC bits above still applied. */
            p->state_req_ignored = 1;
            break;
        }
        if (req_new != (p->state_req & 0xFu) &&
            (req_new & 0x8u) && !(cur & 0x8u) &&
            powman_current_pwrup_req(p) != 0) {
            /* SWCORE power-down while a pwrup req is pending: ignored
             * (SDK powman_set_power_state REQ_IGNORED check). Requests
             * that keep/power SWCORE up proceed. */
            p->state_req_ignored = 1;
            break;
        }
        uint32_t up = cur & ~req_new & 0xFu;    /* 1->0 transitions (power up) */
        uint32_t down = ~cur & req_new & 0xFu;  /* 0->1 transitions (power down) */
        int swcore_up_xip_down =
            ((req_new & 0x8u) == 0) && ((req_new & 0x4u) != 0);
        int invalid = (up && down) || swcore_up_xip_down;
        p->state_bad_sw_req = invalid ? 1 : 0;
        p->state_req = req_new;
        if (invalid) {
            /* Implement power-ups, ignore power-downs (sequenced). */
            powman_seq_start(p, cur & req_new);
        } else if ((req_new & 0x8u) && !(cur & 0x8u)) {
            /* Valid SWCORE power-down: park in WAITING until the
             * processors halt (never, in this model — no DONE bit
             * exists, see file header). REQ may be rewritten to
             * change/cancel; the sequencer does not start. */
            p->seq_target = cur;
            p->seq_pending = 0;
            p->seq_step_domain = -1;
            p->state_changing = 0;
            p->state_waiting = 1;
        } else {
            powman_seq_start(p, req_new);
        }
        break;
    }
    case 0x3C: p->pow_fastdiv = powman_apply(p->pow_fastdiv, eff, 0x07FFu, alias); break;
    case 0x40: p->pow_delay = powman_apply(p->pow_delay, eff, 0xFFFFu, alias); break;
    case 0x44: p->ext_ctrl[0] = powman_apply(p->ext_ctrl[0], eff, 0x713Fu, alias); break;
    case 0x48: p->ext_ctrl[1] = powman_apply(p->ext_ctrl[1], eff, 0x713Fu, alias); break;
    case 0x4C: p->ext_time_ref = powman_apply(p->ext_time_ref, eff, 0x0013u, alias); break;
    case 0x50: p->lposc_freq_khz_int = powman_apply(p->lposc_freq_khz_int, eff, 0x003Fu, alias); break;
    case 0x54: p->lposc_freq_khz_frac = powman_apply(p->lposc_freq_khz_frac, eff, 0xFFFFu, alias); break;
    case 0x58: p->xosc_freq_khz_int = powman_apply(p->xosc_freq_khz_int, eff, 0xFFFFu, alias); break;
    case 0x5C: p->xosc_freq_khz_frac = powman_apply(p->xosc_freq_khz_frac, eff, 0xFFFFu, alias); break;
    case 0x70: case 0x74: break; /* READ_TIME read-only */
    case 0x88: { /* TIMER */
        p->timer_ctrl = powman_apply(p->timer_ctrl, eff, 0x2333u, alias);
        if (eff & 0x40u) /* ALARM: write-1-to-clear the fired latch */
            p->timer_alarm_latched = 0;
        if (eff & 0x4u) { /* CLEAR: zero the timer (self-clearing) */
            p->timer = 0;
            p->timer_sub_us = 0;
            memset(p->set_time, 0, sizeof(p->set_time));
        }
        /* Enabling ALARM_ENAB/PWRUP_ON_ALARM when already due asserts
         * the alarm pwrup now (assert-event semantics, no edges). */
        powman_pwrup_eval(p, 0);
        break;
    }
    case 0x9C: case 0xA0: break; /* read-only status */
    case 0xA4: p->dbg_pwrcfg = powman_apply(p->dbg_pwrcfg, eff, 1u, alias); break;
    case 0xA8: { /* BOOTDIS: NOW is RW, NEXT always ORs writes in */
        uint32_t now = powman_apply(p->bootdis & 1u, eff, 1u, alias);
        uint32_t nxt = (p->bootdis & 2u) | (eff & 2u);
        p->bootdis = now | nxt;
        break;
    }
    case 0xAC: p->dbgconfig = powman_apply(p->dbgconfig, eff, 0xFu, alias); break;
    case 0xE0: /* INTR: VREG_OUTPUT_LOW is WC; other bits are sources */
        if (eff & 1u) p->intr_vreg_low = 0;
        break;
    case 0xE4: p->inte = powman_apply(p->inte, eff, 0xFu, alias); break;
    case 0xE8: p->intf = powman_apply(p->intf, eff, 0xFu, alias); break;
    case 0xEC: break; /* INTS read-only */
    default:
        if (offset >= 0x60 && offset < 0x70) {
            uint32_t idx = (offset - 0x60) / 4;
            p->set_time[idx] =
                powman_apply(p->set_time[idx], eff, 0xFFFFu, alias);
            /* SET_TIME words load the AON timer (SDK writes all four
             * words; the assembled value settles on the last write). */
            p->timer = ((uint64_t)p->set_time[0] << 48) |
                       ((uint64_t)p->set_time[1] << 32) |
                       ((uint64_t)p->set_time[2] << 16) |
                       (uint64_t)p->set_time[3];
            p->timer_sub_us = 0;
        } else if (offset >= 0x78 && offset < 0x88) {
            uint32_t idx = (offset - 0x78) / 4;
            p->alarm_time[idx] =
                powman_apply(p->alarm_time[idx], eff, 0xFFFFu, alias);
        } else if (offset >= 0x8C && offset < 0x9C) {
            uint32_t idx = (offset - 0x8C) / 4;
            p->pwrup[idx] = powman_apply(p->pwrup[idx], eff, 0x01FFu, alias);
            if (eff & 0x200u) p->pwrup_status[idx] = 0; /* STATUS WC, any alias */
            /* Refresh edge prev (no false edge on enable) and fire an
             * assert event if enabling made a level channel active
             * while WAITING. Clearing ENABLE drops the request via
             * composition; the edge latch itself needs the WC above
             * (datasheet ENABLE description). */
            p->pwrup_pin_prev[idx] = powman_pwrup_pin_level(p, (int)idx);
            powman_pwrup_eval(p, 0);
        }
        break;
    }
}

/* Write wrapper: INTS rising edges from this write (INTE/INTF
 * changes, WC clears, REQ_IGNORED set by the CHANGING gate or a
 * coresight-inhibited REQ, pwrup assert events from TIMER/PWRUPn
 * evals) deliver to NVIC IRQ44/45. */
static void powman_write(rp2350_powman_state_t *p, uint32_t offset,
                         uint32_t val, int alias) {
    powman_write_inner(p, offset, val, alias);
    /* BOD, BOD_LP_ENTRY/EXIT, SEQ_CFG and STATE writes change the
     * comparator selection; re-evaluate before INTS rising-edge
     * delivery so a trip caused by the write itself pends IRQ44. */
    powman_bod_eval(p, 1);
    powman_intr_update_irq(p);
}

/* ========================================================================
 * QMI (0x400D0000)
 * ======================================================================== */

static uint32_t qmi_read(rp2350_qmi_state_t *q, uint32_t offset) {
    switch (offset) {
    case 0x00: return q->direct_csr | 0x00040000;  /* BUSY=0, EN=1 */
    case 0x04: return q->direct_tx;
    case 0x08: return q->direct_rx;
    case 0x0C: return q->m0_timing;
    case 0x10: return q->m0_rfmt;
    case 0x14: return q->m0_rcmd;
    case 0x18: return q->m0_wfmt;
    case 0x1C: return q->m0_wcmd;
    case 0x20: return q->m1_timing;
    case 0x24: return q->m1_rfmt;
    case 0x28: return q->m1_rcmd;
    case 0x2C: return q->m1_wfmt;
    case 0x30: return q->m1_wcmd;
    default:
        if (offset >= 0x34 && offset < 0x54)
            return q->atrans[(offset - 0x34) / 4];
        return 0;
    }
}

static void qmi_write(rp2350_qmi_state_t *q, uint32_t offset, uint32_t val) {
    switch (offset) {
    case 0x00: q->direct_csr = val; break;
    case 0x04: q->direct_tx = val; break;
    case 0x0C: q->m0_timing = val; break;
    case 0x10: q->m0_rfmt = val; break;
    case 0x14: q->m0_rcmd = val; break;
    case 0x18: q->m0_wfmt = val; break;
    case 0x1C: q->m0_wcmd = val; break;
    case 0x20: q->m1_timing = val; break;
    case 0x24: q->m1_rfmt = val; break;
    case 0x28: q->m1_rcmd = val; break;
    case 0x2C: q->m1_wfmt = val; break;
    case 0x30: q->m1_wcmd = val; break;
    default:
        if (offset >= 0x34 && offset < 0x54)
            q->atrans[(offset - 0x34) / 4] = val;
        break;
    }
}

/* ========================================================================
 * OTP (0x40120000 control, 0x40130000 data readout)
 * ======================================================================== */

static uint32_t otp_read(rp2350_otp_state_t *o, uint32_t addr) {
    if (addr >= RP2350_OTP_DATA_BASE) {
        /* Data readout: each row is 32-bit aligned, returns 16-bit data in low halfword */
        uint32_t row = (addr - RP2350_OTP_DATA_BASE) / 4;
        if (row < OTP_NUM_ROWS) return o->data[row];
        return 0;
    }
    /* Controller registers */
    uint32_t offset = (addr - RP2350_OTP_BASE) & 0xFFF;
    if (offset / 4 < 32) return o->ctrl_regs[offset / 4];
    return 0;
}

static void otp_write(rp2350_otp_state_t *o, uint32_t addr, uint32_t val) {
    if (addr >= RP2350_OTP_DATA_BASE) return;  /* Data is read-only */
    uint32_t offset = (addr - RP2350_OTP_BASE) & 0xFFF;
    if (offset / 4 < 32) o->ctrl_regs[offset / 4] = val;
}

/* ========================================================================
 * BOOTRAM register bank (0x400E0000)
 * ======================================================================== */

static uint32_t bootram_read(rp2350_periph_state_t *state, uint32_t addr) {
    uint32_t offset = addr - RP2350_BOOTRAM_BASE;

    if (offset < BOOTRAM_SIZE) {
        uint32_t val = 0;
        memcpy(&val, &state->bootram[offset], 4);
        return val;
    }

    switch (offset) {
    case BOOTRAM_WRITE_ONCE_OFFSET:
        return state->bootram_write_once[0];
    case BOOTRAM_WRITE_ONCE_OFFSET + 4:
        return state->bootram_write_once[1];
    case BOOTRAM_BOOTLOCK_STAT_OFFSET:
        return state->bootram_bootlock_stat;
    default:
        if (offset >= BOOTRAM_BOOTLOCK0_OFFSET &&
            offset < BOOTRAM_BOOTLOCK0_OFFSET + BOOTRAM_BOOTLOCK_COUNT * 4) {
            uint32_t lock_num = (offset - BOOTRAM_BOOTLOCK0_OFFSET) / 4;
            uint32_t bit = 1u << lock_num;
            if (state->bootram_bootlock_stat & bit) {
                state->bootram_bootlock_stat &= ~bit;
                return bit;
            }
            return 0;
        }
        return 0;
    }
}

static void bootram_write(rp2350_periph_state_t *state, uint32_t addr, uint32_t val) {
    uint32_t offset = addr - RP2350_BOOTRAM_BASE;

    if (offset < BOOTRAM_SIZE) {
        memcpy(&state->bootram[offset], &val, 4);
        return;
    }

    switch (offset) {
    case BOOTRAM_WRITE_ONCE_OFFSET:
        state->bootram_write_once[0] |= val;
        break;
    case BOOTRAM_WRITE_ONCE_OFFSET + 4:
        state->bootram_write_once[1] |= val;
        break;
    case BOOTRAM_BOOTLOCK_STAT_OFFSET:
        state->bootram_bootlock_stat = val & 0xFF;
        break;
    default:
        if (offset >= BOOTRAM_BOOTLOCK0_OFFSET &&
            offset < BOOTRAM_BOOTLOCK0_OFFSET + BOOTRAM_BOOTLOCK_COUNT * 4) {
            uint32_t lock_num = (offset - BOOTRAM_BOOTLOCK0_OFFSET) / 4;
            state->bootram_bootlock_stat |= (1u << lock_num);
        }
        break;
    }
}

/* ========================================================================
 * TIMER1 (0x400B8000) — RP2350 register layout (LOCKED@0x34, SOURCE@0x38,
 * INTR@0x3C, INTE@0x40, INTF@0x44, INTS@0x48). Same shape as the shared
 * RP2040 timer but independent alarm state; fires TIMER1_IRQ_0..3
 * (NVIC 4..7) like silicon. The old copy of the RP2040 map (INTR@0x34
 * ...) swallowed the guest's INTE write at 0x40 as INTS (read-only)
 * and never armed the NVIC — alarm-pool IRQs never dispatched.
 * ======================================================================== */

static uint32_t timer1_read(rp2350_timer1_state_t *t, uint32_t offset) {
    switch (offset) {
    case 0x08: return (uint32_t)(t->time_us >> 32);  /* TIMEHR (latched on TIMELR read) */
    case 0x0C:
        t->latched_high = (uint32_t)(t->time_us >> 32);
        return (uint32_t)t->time_us;  /* TIMELR */
    case 0x10: return t->alarm[0];
    case 0x14: return t->alarm[1];
    case 0x18: return t->alarm[2];
    case 0x1C: return t->alarm[3];
    case 0x20: return t->armed;
    case 0x24: return (uint32_t)(t->time_us >> 32);  /* TIMERAWH */
    case 0x28: return (uint32_t)t->time_us;           /* TIMERAWL */
    case 0x30: return t->paused;
    case 0x34: return 0;  /* LOCKED (not modelled) */
    case 0x38: return 0;  /* SOURCE (not modelled) */
    case 0x3C: return t->intr;
    case 0x40: return t->inte;
    case 0x44: return t->intf;
    case 0x48: return (t->intr | t->intf) & t->inte;  /* INTS */
    default: return 0;
    }
}

static void timer1_write(rp2350_timer1_state_t *t, uint32_t offset, uint32_t val) {
    switch (offset) {
    case 0x00: t->time_us = (t->time_us & 0xFFFFFFFF) | ((uint64_t)val << 32); break;
    case 0x04: t->time_us = (t->time_us & 0xFFFFFFFF00000000ULL) | val; break;
    case 0x10: t->alarm[0] = val; t->armed |= 1; break;
    case 0x14: t->alarm[1] = val; t->armed |= 2; break;
    case 0x18: t->alarm[2] = val; t->armed |= 4; break;
    case 0x1C: t->alarm[3] = val; t->armed |= 8; break;
    case 0x20: t->armed &= ~val; break;  /* W1C */
    case 0x30: t->paused = val & 1; break;
    case 0x34: break;  /* LOCKED (not modelled) */
    case 0x38: break;  /* SOURCE (not modelled) */
    case 0x3C: t->intr &= ~val; break;   /* W1C */
    case 0x40: {  /* INTE: signal NVIC for newly-enabled pending bits */
        extern void nvic_signal_irq(uint32_t irq);
        t->inte = val & 0xF;
        uint32_t ints = (t->intr | t->intf) & t->inte;
        for (int i = 0; i < 4; i++)
            if (ints & (1u << i)) nvic_signal_irq(4u + (uint32_t)i);
        break;
    }
    case 0x44: {  /* INTF: signal NVIC for newly-forced pending bits */
        extern void nvic_signal_irq(uint32_t irq);
        t->intf = val & 0xF;
        uint32_t ints = (t->intr | t->intf) & t->inte;
        for (int i = 0; i < 4; i++)
            if (ints & (1u << i)) nvic_signal_irq(4u + (uint32_t)i);
        break;
    }
    default: break;
    }
}

void rp2350_timer1_tick(rp2350_periph_state_t *state, uint32_t us) {
    rp2350_timer1_state_t *t = &state->timer1;
    rp2350_powman_state_t *p = &state->powman;
    /* POWMAN AON timer (ms) free-runs off the same emulated-time
     * delta while TIMER.RUN is set, independent of TIMER1 pause.
     * The sub-ms remainder is carried (timer_sub_us) instead of
     * dropped, so repeated sub-ms ticks accumulate whole ms. */
    if (us && (p->timer_ctrl & 2u)) {
        uint32_t total_us = p->timer_sub_us + us;
        p->timer += total_us / 1000;
        p->timer_sub_us = total_us % 1000;
        if ((p->timer_ctrl & 0x10u) && p->timer >= powman_alarm_time(p))
            p->timer_alarm_latched = 1;      /* TIMER.ALARM fired latch */
    }
    if (us) {
        /* Wake-source sampling before the sequencer advance, so an
         * alarm/GPIO wake landing in the same tick is visible to a
         * SWCORE power-up step completing in it (LAST_SWCORE_PWRUP).
         * The sequencer itself runs on clk_pow (not TIMER.RUN). */
        powman_bod_eval(p, 1);
        powman_pwrup_eval(p, 1);
        powman_seq_tick(p, us);
    }
    /* POWMAN INTS rising edges (alarm expiry in this tick, pwrup
     * assert events, direct INTR-latch manipulation by tests)
     * deliver to NVIC IRQ44/45. */
    powman_intr_update_irq(p);
    if (t->paused || us == 0) return;
    t->time_us += us;
    /* Check alarms */
    uint32_t time_lo = (uint32_t)t->time_us;
    for (int i = 0; i < 4; i++) {
        if ((t->armed & (1u << i)) && (int32_t)(time_lo - t->alarm[i]) >= 0) {
            extern void nvic_signal_irq(uint32_t irq);
            t->intr |= (1u << i);
            t->armed &= ~(1u << i);
            if ((t->intr | t->intf) & t->inte & (1u << i))
                nvic_signal_irq(4u + (uint32_t)i);  /* TIMER1_IRQ_i */
        }
    }
}

uint32_t rp2350_timer1_next_wakeup_us(rp2350_periph_state_t *state) {
    rp2350_timer1_state_t *t;
    uint32_t now, best = 0xFFFFFFFF;
    int found, i;
    if (!state) return 1000;
    t = &state->timer1;
    if (t->paused) return 1000;
    now = (uint32_t)(t->time_us & 0xFFFFFFFF);
    found = 0;
    for (i = 0; i < 4; i++) {
        uint32_t dt;
        if (!(t->armed & (1u << i)))
            continue;
        found = 1;
        if ((int32_t)(now - t->alarm[i]) >= 0) {
            return 1;  /* already due: minimal step still fires it */
        }
        dt = t->alarm[i] - now;
        if (dt < best)
            best = dt;
    }
    if (!found)
        return 1000;  /* nothing armed: same idle chunk as TIMER0 */
    return best;
}

/* ========================================================================
 * Unified Read/Write Dispatch
 * ======================================================================== */

uint32_t rp2350_periph_read32(rp2350_periph_state_t *state, uint32_t addr) {
    if (etm_match(addr)) return etm_read(addr);
    if ((addr >= RP2350_CORESIGHT_BASE && addr < RP2350_CORESIGHT_BASE + 0x10000) ||
        (addr >= 0x50700000u && addr < 0x50701000u))
        return stubwin_read(addr);
    /* HSTX FIFO alias window (0x50600000) — raw-addressed like the
     * ARM membus path; shared functional model in devtools.c. */
    if (addr >= 0x50600000u && addr < 0x50600008u) {
        extern uint32_t hstx_fifo_read(uint32_t offset);
        return hstx_fifo_read(addr & 0xFFFu);
    }
    uint32_t base = addr & ~0x3000u;

    /* TICKS */
    if (base >= RP2350_TICKS_BASE && base < RP2350_TICKS_BASE + 0x100)
        return ticks_read(&state->ticks, base - RP2350_TICKS_BASE);

    /* POWMAN */
    if (base >= RP2350_POWMAN_BASE && base < RP2350_POWMAN_BASE + 0x100)
        return powman_read(&state->powman, base - RP2350_POWMAN_BASE);

    /* QMI — shared device model (direct protocol + storage) */
    if (base >= RP2350_QMI_BASE && base < RP2350_QMI_BASE + 0x100)
        return qdev_qmi_read32(base - RP2350_QMI_BASE);

    /* XIP_CTRL (0x400C8000): WRITABLE_M1 gates PSRAM XIP writes */
    if (base >= 0x400C8000u && base < 0x400C8020u)
        return qdev_xip_ctrl_read32(base - 0x400C8000u);

    /* OTP controller + data */
    if (base >= RP2350_OTP_BASE && base < RP2350_OTP_BASE + 0x100)
        return otp_read(&state->otp, base);
    if (addr >= RP2350_OTP_DATA_BASE && addr < RP2350_OTP_DATA_BASE + OTP_NUM_ROWS * 4)
        return otp_read(&state->otp, addr);

    /* BOOTRAM scratch plus adjacent bootrom registers */
    if (addr >= RP2350_BOOTRAM_BASE && addr < RP2350_BOOTRAM_BASE + BOOTRAM_REGS_END)
        return bootram_read(state, addr);

    /* TIMER1 */
    if (base >= RP2350_TIMER1_BASE && base < RP2350_TIMER1_BASE + 0x100)
        return timer1_read(&state->timer1, base - RP2350_TIMER1_BASE);

    /* TIMER0 at RP2350 address — redirect to RP2040 timer via offset translation.
     * RP2350 inserts LOCKED/SOURCE at +0x34/+0x38, shifting DBGPAUSE/PAUSE/
     * INTR/INTE/INTF/INTS by +8: subtract 8 for offsets >= +0x2C so guest
     * DBGPAUSE/PAUSE/INTR/INTE/INTF/INTS land on the shared model's
     * RP2040-map registers. Guest LOCKED/SOURCE (+0x34/+0x38) become
     * TIMER_LOCKED_RP2350/SOURCE_RP2350 sentinels (write-ignored; the
     * shared model never locks and always runs on clk_sys). This keeps
     * the shared timer model on ONE map — no alias cases inside
     * timer_read32/timer_write32. */
    if (base >= RP2350_TIMER0_BASE && base < RP2350_TIMER0_BASE + 0x100) {
        extern uint32_t timer_read32(uint32_t addr);
        uint32_t off = base - RP2350_TIMER0_BASE;
        if (off == 0x34u) return timer_read32(0x40054000u + 0x100u); /* LOCKED: RAZ */
        if (off == 0x38u) return timer_read32(0x40054000u + 0x104u); /* SOURCE: RAZ */
        if (off >= 0x2Cu) off -= 8u;
        return timer_read32(0x40054000 + off);
    }

    /* GLITCH */
    if (base >= RP2350_GLITCH_BASE && base < RP2350_GLITCH_BASE + 0x20) {
        uint32_t idx = (base - RP2350_GLITCH_BASE) / 4;
        return (idx < 8) ? state->glitch_regs[idx] : 0;
    }

    /* CORESIGHT handled at function entry (raw addr). */

    /* TRNG / SHA-256 — shared functional models (devtools.c), same
     * delegation pattern as TIMER0 above. */
    if (base >= RP2350_TRNG_BASE && base < RP2350_TRNG_BASE + 0x1000) {
        extern uint32_t trng_read(uint32_t offset);
        return trng_read(base - RP2350_TRNG_BASE);
    }
    if (base >= RP2350_SHA256_BASE && base < RP2350_SHA256_BASE + 0x1000) {
        extern uint32_t sha256_read(uint32_t offset);
        return sha256_read(base - RP2350_SHA256_BASE);
    }

    /* HSTX control block — shared functional model (devtools.c),
     * same delegation as the ARM membus path. */
    if (base >= RP2350_HSTX_BASE && base < RP2350_HSTX_BASE + 0x30) {
        extern uint32_t hstx_read(uint32_t offset);
        return hstx_read(addr & 0xFFFu);
    }

    /* ACCESSCTRL (base was wrongly 0x40160000 here — that is TBMAN;
     * rp2350_periph_match() above already used the correct base, so
     * reads in the real window fell through to 0). NOTE: this storage
     * serves the RV32 path; the M33 membus path uses the devtools
     * ACCESSCTRL model (programming rules + enforcement). */
    if (base >= RP2350_ACCESSCTRL_BASE && base < RP2350_ACCESSCTRL_BASE + 0x100) {
        uint32_t idx = (base - RP2350_ACCESSCTRL_BASE) / 4;
        return (idx < 64) ? state->accessctrl_regs[idx] : 0;
    }

    return 0;
}

void rp2350_periph_write32(rp2350_periph_state_t *state, uint32_t addr, uint32_t val) {
    if (etm_match(addr)) { etm_write(addr, val); return; }
    if ((addr >= RP2350_CORESIGHT_BASE && addr < RP2350_CORESIGHT_BASE + 0x10000) ||
        (addr >= 0x50700000u && addr < 0x50701000u)) {
        stubwin_write(addr, val);
        return;
    }
    /* HSTX FIFO alias window (0x50600000) — raw-addressed, direct
     * write semantics like the ARM membus path. */
    if (addr >= 0x50600000u && addr < 0x50600008u) {
        extern void hstx_fifo_write(uint32_t offset, uint32_t val);
        hstx_fifo_write(addr & 0xFFFu, val);
        return;
    }
    /* RP2350 atomic aliases (+0x1000 XOR / +0x2000 SET / +0x3000 CLR):
     * the SDK uses hw_set_bits/hw_clear_bits for INTE/INTF/ARMED, so
     * strip the alias and apply RMW. INTR is W1C — route all aliases
     * as a direct W1C write (RMW would clear (cur|val) instead of val,
     * same rule as the shared RP2040 timer path in membus.c). */
    /* POWMAN handles its own password + alias semantics (the generic
     * RMW pre-pass below would mangle the password in the CLR alias
     * and resurrect WC bits), so dispatch it first with the raw
     * value and alias index (0=direct, 1=XOR, 2=SET, 3=CLR). */
    {
        uint32_t pbase = addr & ~0x3000u;
        if (pbase >= RP2350_POWMAN_BASE && pbase < RP2350_POWMAN_BASE + 0x100) {
            powman_write(&state->powman, pbase - RP2350_POWMAN_BASE, val,
                         (int)((addr >> 12) & 3u));
            return;
        }
    }
    uint32_t alias = addr & 0x3000u;
    uint32_t base = addr & ~0x3000u;
    if (alias == 0x2000u) {  /* SET: cur | val */
        uint32_t cur = rp2350_periph_read32(state, base);
        /* INTR has no SET meaning; INTE/INTF/ARMED do. Guard INTR. */
        uint32_t off = base & 0xFFu;
        int is_t0 = (base >= RP2350_TIMER0_BASE && base < RP2350_TIMER0_BASE + 0x100);
        int is_t1 = (base >= RP2350_TIMER1_BASE && base < RP2350_TIMER1_BASE + 0x100);
        if (!((is_t0 || is_t1) && off == 0x3Cu))
            val = cur | val;
        base = addr & ~0x3000u;
        addr = base;
    } else if (alias == 0x3000u) {  /* CLR: cur & ~val */
        uint32_t cur = rp2350_periph_read32(state, base);
        uint32_t off = base & 0xFFu;
        int is_t0 = (base >= RP2350_TIMER0_BASE && base < RP2350_TIMER0_BASE + 0x100);
        int is_t1 = (base >= RP2350_TIMER1_BASE && base < RP2350_TIMER1_BASE + 0x100);
        if (!((is_t0 || is_t1) && off == 0x3Cu))
            val = cur & ~val;
        addr = base;
    } else if (alias == 0x1000u) {  /* XOR: cur ^ val */
        uint32_t cur = rp2350_periph_read32(state, base);
        val = cur ^ val;
        addr = base;
    }

    /* TICKS */
    if (base >= RP2350_TICKS_BASE && base < RP2350_TICKS_BASE + 0x100) {
        ticks_write(&state->ticks, base - RP2350_TICKS_BASE, val);
        return;
    }

    /* POWMAN is dispatched at the top of this function (see there). */

    /* QMI — shared device model (direct protocol + storage) */
    if (base >= RP2350_QMI_BASE && base < RP2350_QMI_BASE + 0x100) {
        qdev_qmi_write32(base - RP2350_QMI_BASE, val);
        return;
    }

    /* QMI — shared device model (direct protocol + storage) */
    if (base >= RP2350_QMI_BASE && base < RP2350_QMI_BASE + 0x100) {
        qdev_qmi_write32(base - RP2350_QMI_BASE, val);
        return;
    }

    /* XIP_CTRL (0x400C8000) */
    if (base >= 0x400C8000u && base < 0x400C8020u) {
        qdev_xip_ctrl_write32(base - 0x400C8000u, val);
        return;
    }

    /* OTP */
    if (base >= RP2350_OTP_BASE && base < RP2350_OTP_BASE + 0x100) {
        otp_write(&state->otp, base, val);
        return;
    }

    /* BOOTRAM scratch plus adjacent bootrom registers */
    if (addr >= RP2350_BOOTRAM_BASE && addr < RP2350_BOOTRAM_BASE + BOOTRAM_REGS_END) {
        bootram_write(state, addr, val);
        return;
    }

    /* TIMER1 */
    if (base >= RP2350_TIMER1_BASE && base < RP2350_TIMER1_BASE + 0x100) {
        timer1_write(&state->timer1, base - RP2350_TIMER1_BASE, val);
        return;
    }

    /* TIMER0 at RP2350 address — redirect (same translation as the read
     * path above: LOCKED/SOURCE dropped, >= +0x2C shifted by -8). */
    if (base >= RP2350_TIMER0_BASE && base < RP2350_TIMER0_BASE + 0x100) {
        extern void timer_write32(uint32_t addr, uint32_t val);
        uint32_t off = base - RP2350_TIMER0_BASE;
        if (off == 0x34u || off == 0x38u) return; /* LOCKED/SOURCE: WI */
        if (off >= 0x2Cu) off -= 8u;
        timer_write32(0x40054000 + off, val);
        return;
    }

    /* GLITCH */
    if (base >= RP2350_GLITCH_BASE && base < RP2350_GLITCH_BASE + 0x20) {
        uint32_t idx = (base - RP2350_GLITCH_BASE) / 4;
        if (idx < 8) state->glitch_regs[idx] = val;
        return;
    }

    /* CORESIGHT handled at function entry (raw addr). */

    /* ACCESSCTRL (see read-path note on the corrected base) */
    if (base >= RP2350_ACCESSCTRL_BASE && base < RP2350_ACCESSCTRL_BASE + 0x100) {
        uint32_t idx = (base - RP2350_ACCESSCTRL_BASE) / 4;
        if (idx < 64) state->accessctrl_regs[idx] = val;
        return;
    }

    /* TRNG / SHA-256 — shared functional models (devtools.c). */
    if (base >= RP2350_TRNG_BASE && base < RP2350_TRNG_BASE + 0x1000) {
        extern void trng_write(uint32_t offset, uint32_t val);
        trng_write(base - RP2350_TRNG_BASE, val);
        return;
    }
    if (base >= RP2350_SHA256_BASE && base < RP2350_SHA256_BASE + 0x1000) {
        extern void sha256_write(uint32_t offset, uint32_t val);
        sha256_write(base - RP2350_SHA256_BASE, val);
        return;
    }
    if (base >= RP2350_SHA256_BASE && base < RP2350_SHA256_BASE + 0x1000) {
        extern void sha256_write(uint32_t offset, uint32_t val);
        sha256_write(base - RP2350_SHA256_BASE, val);
        return;
    }

    /* HSTX control block — shared functional model (devtools.c);
     * alias RMW above already applied SET/CLR semantics via the
     * delegated read, mirroring the ARM membus path. */
    if (base >= RP2350_HSTX_BASE && base < RP2350_HSTX_BASE + 0x30) {
        extern void hstx_write(uint32_t offset, uint32_t val);
        hstx_write(addr & 0xFFFu, val);
        return;
    }
}

/* RV32 ACCESSCTRL gate. Privilege/security mapping per RP2350
 * datasheet SS10.6.2 (bus access control register bit definitions):
 *   SP  allows Machine-mode RISC-V software;
 *   NSP allows Machine-mode RISC-V on core 1 when
 *       FORCE_CORE_NS.CORE1 is set;
 *   NSU (in addition to NSP) allows User-mode RISC-V software.
 * (An earlier model treated all RV accesses as Non-secure
 * Privileged / NSP-gated; that contradicts SS10.6.2 and is replaced
 * here — test_rv_accessctrl_endpoints pins the datasheet table.)
 * FORCE_CORE_NS is this bus's accessctrl_regs[0x04>>2] bit1.
 * CORE0/CORE1/DMA/DBG master bits are stored but do not gate RV
 * harts in this model (pre-existing simplification, unchanged).
 * Defaults are open: rp2350_periph_init() fills accessctrl_regs
 * with 0xFF, so unprogrammed RV firmware is unchanged. Blocked
 * accesses are suppressed by the caller (read data 0 / write
 * dropped) with no exception injection — rv_mem_* has no fault
 * return channel, matching the observable data behavior of the
 * ARM gate. NOTE: this storage is the pre-existing RV-path copy;
 * ARM-path programming lives in the devtools ACCESSCTRL model
 * (round-1 split, unchanged here). */
int rp2350_periph_accessctrl_blocked(rp2350_periph_state_t *state, uint32_t addr,
                                     int hart, int privilege) {
    if (!state) return 0;
    int off = accessctrl_endpoint_offset(addr);
    if (off < 0) return 0;
    uint32_t reg = state->accessctrl_regs[(off >> 2) & 0x3F];
    if (privilege == 3) {
        /* Machine mode: Secure-Privileged (SP), unless hart 1 is
         * forced Non-secure, in which case NSP (SS10.6.2). */
        if ((hart & 1) && (state->accessctrl_regs[0x04 >> 2] & 2u))
            return !(reg & 2u); /* NSP */
        return !(reg & 8u);     /* SP */
    }
    /* User mode: NSU level — NSP and NSU both required (SS10.6.2). */
    return !((reg & 2u) && (reg & 1u));
}



uint8_t rp2350_periph_read8(rp2350_periph_state_t *state, uint32_t addr) {
    /* BOOTRAM byte access */
    if (addr >= RP2350_BOOTRAM_BASE && addr < RP2350_BOOTRAM_BASE + BOOTRAM_SIZE)
        return state->bootram[addr - RP2350_BOOTRAM_BASE];
    /* Fall back to 32-bit read */
    uint32_t aligned = addr & ~3u;
    uint32_t val = rp2350_periph_read32(state, aligned);
    return (uint8_t)(val >> ((addr & 3) * 8));
}

void rp2350_periph_write8(rp2350_periph_state_t *state, uint32_t addr, uint8_t val) {
    /* BOOTRAM byte access */
    if (addr >= RP2350_BOOTRAM_BASE && addr < RP2350_BOOTRAM_BASE + BOOTRAM_SIZE) {
        state->bootram[addr - RP2350_BOOTRAM_BASE] = val;
        return;
    }
    /* Other peripherals: read-modify-write */
    uint32_t aligned = addr & ~3u;
    uint32_t word = rp2350_periph_read32(state, aligned);
    uint32_t shift = (addr & 3) * 8;
    word = (word & ~(0xFFu << shift)) | ((uint32_t)val << shift);
    rp2350_periph_write32(state, aligned, word);
}
