/*
 * RP2350-Specific Peripheral Emulation
 *
 * Peripherals that are new or different on RP2350 vs RP2040:
 *   - TICKS (0x40108000): Tick generators for watchdog/timer clocking
 *   - POWMAN (0x40100000): Power manager (AON domain)
 *   - QMI (0x400D0000): QSPI memory interface (replaces XIP SSI)
 *   - OTP (0x40120000/0x40130000): One-time programmable memory + data readout
 *   - BOOTRAM (0x400E0000): 256-byte boot scratch RAM
 *   - GLITCH (0x40158000): Glitch detector
 *   - CORESIGHT (0x40140000): CoreSight trace peripherals
 *   - ACCESSCTRL (0x40060000): Peripheral access control
 *   - TIMER1 (0x400B8000): Second hardware timer (instance of RP2040 timer)
 *   - PIO2 (0x50400000): Third PIO block
 *
 * These are handled in the RV memory bus and membus fallthrough for RP2350 mode.
 */

#ifndef RP2350_PERIPH_H
#define RP2350_PERIPH_H

#include <stdint.h>

/* ========================================================================
 * TICKS Peripheral (0x40108000)
 * Provides tick generators for proc0, proc1, timer0, timer1, watchdog, etc.
 * Each generator has CTRL (enable + cycles) and CYCLES registers.
 * ======================================================================== */

#define RP2350_TICKS_NUM_GENERATORS  9
/* Generator indices: PROC0=0, PROC1=1, TIMER0=2, TIMER1=3, WATCHDOG=4,
 * RISCV=5, REFTICK=6, ADC=7, reserved=8 */

typedef struct {
    uint32_t ctrl[RP2350_TICKS_NUM_GENERATORS];   /* Enable + cycle count */
    uint32_t cycles[RP2350_TICKS_NUM_GENERATORS]; /* Running cycle counter */
} rp2350_ticks_state_t;

/* ========================================================================
 * POWMAN (0x40100000)
 * Power manager — controls voltage regulators, power domains, AON timer.
 * ======================================================================== */

/* Register map (pico-sdk hardware/regs/powman.h, datasheet §3.5):
 *   0x00 BADPASSWD (WC)   0x04 VREG_CTRL   0x08 VREG_STS (RO)
 *   0x0C VREG             0x10 VREG_LP_ENTRY  0x14 VREG_LP_EXIT
 *   0x18 BOD_CTRL         0x1C BOD         0x20 BOD_LP_ENTRY  0x24 BOD_LP_EXIT
 *   0x28 LPOSC            0x2C CHIP_RESET  0x30 WDSEL        0x34 SEQ_CFG
 *   0x38 STATE            0x3C POW_FASTDIV 0x40 POW_DELAY
 *   0x44/48 EXT_CTRL0/1   0x4C EXT_TIME_REF
 *   0x50..5C freq regs    0x60..6C SET_TIME  0x70/74 READ_TIME
 *   0x78..84 ALARM_TIME   0x88 TIMER       0x8C..98 PWRUP0..3
 *   0x9C CURRENT_PWRUP_REQ (RO)  0xA0 LAST_SWCORE_PWRUP (RO)
 *   0xA4 DBG_PWRCFG       0xA8 BOOTDIS     0xAC DBGCONFIG
 *   0xB0..CC SCRATCH0..7  0xD0..DC BOOT0..3
 *   0xE0 INTR  0xE4 INTE  0xE8 INTF  0xEC INTS (RO)
 * Writes (except SCRATCH/BOOT, which are full 32-bit) require the
 * password 0x5AFE0000 in bits[31:16]; a bad password sets BADPASSWD
 * and drops the write (SDK powman_write/powman_set_bits). */
typedef struct {
    uint32_t badpasswd;      /* WC latch */
    uint32_t vreg_ctrl;
    uint32_t vreg;
    uint32_t vreg_lp_entry;
    uint32_t vreg_lp_exit;
    uint32_t bod_ctrl;
    uint32_t bod;
    uint32_t bod_lp_entry;
    uint32_t bod_lp_exit;
    uint32_t lposc;
    uint32_t chip_reset;     /* HAD_* (RO) | RESCUE_FLAG (WC) | DOUBLE_TAP (RW) */
    uint32_t wdsel;
    uint32_t seq_cfg;        /* RW bits only; USING_* composed on read */
    uint32_t state_req;      /* STATE.REQ[7:4] inverted domain-off bits */
    uint32_t state_current;  /* STATE.CURRENT[3:0] inverted (0=up) */
    uint8_t state_waiting;   /* STATE.WAITING: swcore-down pending */
    uint8_t state_changing;  /* STATE.CHANGING (bit13 RO): sequencer run active */
    uint8_t state_bad_sw_req;/* STATE.BAD_SW_REQ latch for last REQ */
    uint8_t state_req_ignored;   /* STATE.REQ_IGNORED (WC) */
    uint8_t state_pwrup_while_waiting; /* STATE.PWRUP_WHILE_WAITING (WC) */
    /* Sequencer run state (rp2350_periph.c: powman_seq_*). Domains step
     * CURRENT toward seq_target one at a time; seq_pending holds the
     * domain bits not yet stepped. Duration of the step in progress is
     * derived from POW_DELAY at step start (see POWMAN_SEQ_*_US). */
    uint32_t seq_target;     /* effective STATE.CURRENT target of the run */
    uint32_t seq_pending;    /* CURRENT^target bits still to step */
    int32_t seq_step_domain; /* domain stepping now (-1 = between steps) */
    uint32_t seq_step_us;    /* modelled duration of the current step */
    uint32_t seq_elapsed_us; /* us accumulated toward seq_step_us */
    uint32_t pow_fastdiv;
    uint32_t pow_delay;
    uint32_t ext_ctrl[2];
    uint32_t ext_time_ref;
    uint32_t lposc_freq_khz_int;
    uint32_t lposc_freq_khz_frac;
    uint32_t xosc_freq_khz_int;
    uint32_t xosc_freq_khz_frac;
    uint32_t set_time[4];    /* 63to48, 47to32, 31to16, 15to0 */
    uint64_t timer;          /* AON timer value in ms (READ_TIME_*) */
    uint32_t timer_sub_us;   /* sub-ms AON remainder carried between ticks */
    uint8_t timer_alarm_latched; /* TIMER.ALARM (WC) fired latch */
    uint32_t alarm_time[4];
    uint32_t timer_ctrl;     /* TIMER RW bits; USING/ALARM composed on read */
    uint32_t pwrup[4];       /* RW bits[8:0]; STATUS latch separate */
    uint8_t pwrup_status[4]; /* PWRUPn.STATUS edge latches (WC) */
    uint8_t pwrup_pin_prev[4]; /* last tick-sampled pin level (edge detect) */
    uint8_t pwrup_gpio_edge_seen[4]; /* last observed gpio INTR edge latch
                                        (sub-tick pwrup evidence, item 6) */
    uint8_t pwrup_alarm_force; /* injected alarm pwrup request latch */
    uint8_t pwrup_coresight_force; /* injected CSYSPWRUPREQ latch (debugger) */
    uint32_t pwrup_prev_active; /* source mask active at last wake eval:
                                   bits0-3 = PWRUP0-3, bit4 = alarm */
    uint32_t last_swcore_pwrup; /* LAST_SWCORE_PWRUP source code (0..6) */
    uint32_t dbg_pwrcfg;
    uint32_t bootdis;        /* NOW (RW) | NEXT (ORs writes) */
    uint32_t dbgconfig;
    uint32_t scratch[8];
    uint32_t boot[4];
    uint8_t intr_vreg_low;   /* INTR.VREG_OUTPUT_LOW WC latch */
    uint32_t supply_mv;      /* host-settled supply rail (BOD compare) */
    uint8_t bod_tripped;     /* BOD comparator output level */
    uint32_t inte;
    uint32_t intf;
    uint32_t intr_prev_ints; /* INTS at last NVIC-signal eval (rising-edge
                                IRQ44/45 delivery, see rp2350_periph.c) */
} rp2350_powman_state_t;

/* ========================================================================
 * QMI (0x400D0000)
 * QSPI Memory Interface — controls flash access (replaces XIP SSI on RP2350).
 * ======================================================================== */

typedef struct {
    uint32_t direct_csr;       /* Direct-mode control */
    uint32_t direct_tx;        /* Direct TX data */
    uint32_t direct_rx;        /* Direct RX data */
    uint32_t m0_timing;        /* Memory 0 timing */
    uint32_t m0_rfmt;          /* Memory 0 read format */
    uint32_t m0_rcmd;          /* Memory 0 read command */
    uint32_t m0_wfmt;          /* Memory 0 write format */
    uint32_t m0_wcmd;          /* Memory 0 write command */
    uint32_t m1_timing;        /* Memory 1 timing */
    uint32_t m1_rfmt;          /* Memory 1 read format */
    uint32_t m1_rcmd;          /* Memory 1 read command */
    uint32_t m1_wfmt;          /* Memory 1 write format */
    uint32_t m1_wcmd;          /* Memory 1 write command */
    uint32_t atrans[8];        /* Address translation */
} rp2350_qmi_state_t;

/* ========================================================================
 * OTP (0x40120000 control, 0x40130000 data)
 * One-Time Programmable memory — 8192 rows of 16-bit data.
 * ======================================================================== */

#define OTP_NUM_ROWS  8192

typedef struct {
    uint16_t data[OTP_NUM_ROWS];  /* OTP data (16-bit per row) */
    uint32_t ctrl_regs[32];       /* OTP controller registers */
} rp2350_otp_state_t;

/* ========================================================================
 * BOOTRAM (0x400E0000)
 * 1KB boot scratch RAM plus adjacent bootrom-owned registers.
 * ======================================================================== */

#define BOOTRAM_SIZE                 0x400
#define BOOTRAM_WRITE_ONCE_OFFSET    0x800
#define BOOTRAM_BOOTLOCK_STAT_OFFSET 0x808
#define BOOTRAM_BOOTLOCK0_OFFSET     0x80C
#define BOOTRAM_BOOTLOCK_COUNT       8
#define BOOTRAM_REGS_END             0x82C

/* ========================================================================
 * TIMER1 (0x400B8000)
 * Second hardware timer — same register layout as RP2040 timer.
 * ======================================================================== */

typedef struct {
    uint64_t time_us;
    uint32_t alarm[4];
    uint32_t armed;
    uint32_t intr;
    uint32_t inte;
    uint32_t intf;
    uint32_t paused;
    uint32_t latched_high;     /* For atomic 64-bit reads */
} rp2350_timer1_state_t;

/* ========================================================================
 * Unified RP2350 Peripheral State
 * ======================================================================== */

typedef struct {
    rp2350_ticks_state_t ticks;
    rp2350_powman_state_t powman;
    rp2350_qmi_state_t qmi;
    rp2350_otp_state_t otp;
    rp2350_timer1_state_t timer1;
    uint8_t bootram[BOOTRAM_SIZE];
    uint32_t bootram_write_once[2];
    uint32_t bootram_bootlock_stat;
    uint32_t glitch_regs[8];      /* Glitch detector */
    uint32_t coresight_regs[16];  /* CoreSight trace */
    uint32_t accessctrl_regs[64]; /* Access control */
} rp2350_periph_state_t;

/* ========================================================================
 * API
 * ======================================================================== */

void rp2350_periph_init(rp2350_periph_state_t *state, int for_arm);

/* Returns 1 if addr is handled, 0 otherwise */
int rp2350_periph_match(uint32_t addr);

uint32_t rp2350_periph_read32(rp2350_periph_state_t *state, uint32_t addr);
void rp2350_periph_write32(rp2350_periph_state_t *state, uint32_t addr, uint32_t val);

uint8_t rp2350_periph_read8(rp2350_periph_state_t *state, uint32_t addr);
void rp2350_periph_write8(rp2350_periph_state_t *state, uint32_t addr, uint8_t val);

/* RV32 ACCESSCTRL gate (datasheet SS10.6.2 privilege mapping):
 * hart privilege 3 (Machine) needs the endpoint SP bit, privilege
 * !=3 (User) needs NSP+NSU; Machine on hart 1 with FORCE_CORE_NS
 * set needs NSP. 1 = access denied. Used by rv_membus.c; defaults
 * (0xFF-filled) never block. CORE0/CORE1 master bits are stored
 * but, as before, do not gate RV harts in this model. */
int rp2350_periph_accessctrl_blocked(rp2350_periph_state_t *state, uint32_t addr,
                                     int hart, int privilege);

/* POWMAN brown-out stimulus. The host supply rail defaults to
 * 3300mV (or PICOEMU_VDD_MV at rp2350_periph_init) and is compared
 * against the BOD threshold selected from BOD/BOD_LP_ENTRY/
 * BOD_LP_EXIT by power state (SDK powman.h POWMAN_BOD_VSEL:
 * 0x00=473mV, +43mV/step). A trip (comparator enabled and
 * supply_mv < threshold) latches CHIP_RESET.HAD_BOR, asserts the
 * INTR.VREG_OUTPUT_LOW level (bit0 — the only supply-low INTR
 * source; POWMAN_INTR has no BOD bit), pends IRQ44 via the INTS
 * update path, and sets watchdog_reboot_pending (clocks.c). On
 * recovery the INTR level clears; HAD_BOR persists. The set_*
 * injection hooks remain as test shortcuts. */
void rp2350_powman_set_supply_mv(rp2350_powman_state_t *p, uint32_t mv);
uint32_t rp2350_powman_supply_mv(const rp2350_powman_state_t *p);
int rp2350_powman_bod_tripped(const rp2350_powman_state_t *p);
/* POWMAN hardware-event injection shortcuts (latch the silicon
 * status bits directly; the comparator above is the stimulus). */
void rp2350_powman_set_had_bor(rp2350_powman_state_t *p);      /* CHIP_RESET.HAD_BOR */
void rp2350_powman_set_vreg_low(rp2350_powman_state_t *p);     /* INTR.VREG_OUTPUT_LOW */

/* POWMAN sequencer timing (datasheet §3.5 POW_DELAY): step durations
 * derive from the POW_DELAY fields. SRAM_STEP is in powman-tick units
 * (datasheet: ">=1us" per unit, 0 = 1 unit); XIP_STEP/SWCORE_STEP are
 * in lposc periods. The emulator ticks in microseconds, at the
 * datasheet minima: 1 unit = 1us (SRAM) and 1 lposc period = 31us
 * (32.768kHz). Reset POW_DELAY=0x2011 therefore steps SRAM domains in
 * 32us and XIP/SWCORE in 31us. */
#define POWMAN_SEQ_SRAM_TICK_US        1u
#define POWMAN_SEQ_LPOSC_PERIOD_US     31u
/* CURRENT_PWRUP_REQ / LAST_SWCORE_PWRUP source codes (SDK powman.h):
 * 0 chip reset, 1..4 PWRUP0..3, 5 coresight_pwrup, 6 alarm_pwrup. */
#define POWMAN_PWRUP_REQ_CHIP_RESET    0u
#define POWMAN_PWRUP_REQ_CORESIGHT     5u
#define POWMAN_PWRUP_REQ_ALARM         6u
/* PWRUPn SOURCE selections above GPIO47 (SDK powman.h PWRUP0
 * description; datasheet §6.4 PWRUP0): 48 qspi_ss, 49 qspi_sd0,
 * 50 qspi_sd1, 51 qspi_sd2, 52 qspi_sd3, 53 qspi_sclk. The gpio
 * model has no pins 48-53 (NUM_GPIO_PINS=48), so pad levels are
 * sampled live from the QSPI device model (qdev_qspi_pad_level,
 * qspidev.h), driven by QMI direct-mode and XIP activity. */
#define POWMAN_PWRUP_SOURCE_QSPI_SS    48u
#define POWMAN_PWRUP_SOURCE_QSPI_SCLK  53u
/* SEQ_CFG HW_PWRUP_SRAM* bits (SDK powman.h POWMAN_SEQ_CFG):
 * bit1 = HW_PWRUP_SRAM0, bit0 = HW_PWRUP_SRAM1; 0=power-up the
 * SRAM domain on SWCORE power-up from a low-power (P1) state,
 * 1=no change. Same bit positions as STATE CURRENT SRAM0/SRAM1. */
#define POWMAN_SEQ_CFG_HW_PWRUP_SRAM1  0x1u
#define POWMAN_SEQ_CFG_HW_PWRUP_SRAM0  0x2u
/* Wake-request injection (gpio pins are also sampled live on tick when
 * a PWRUP channel is enabled; the alarm path fires from the AON timer
 * itself). The GPIO hook latches the channel edge STATUS like a
 * sampled rising/falling edge; the alarm hook latches the alarm
 * pwrup request (visible while TIMER.ALARM_ENAB+PWRUP_ON_ALARM set,
 * cleared by clearing ALARM_ENAB, as on silicon). A wake asserted
 * while STATE.WAITING also latches PWRUP_WHILE_WAITING. */
void rp2350_powman_inject_gpio_pwrup(rp2350_powman_state_t *p, int channel);
void rp2350_powman_inject_alarm_pwrup(rp2350_powman_state_t *p);
/* Debugger CSYSPWRUPREQ (datasheet §6.2.3.3): asserted = coresight
 * pwrup request (CURRENT_PWRUP_REQ 5, powers all domains on wake,
 * inhibits SW STATE transitions) unless DBG_PWRCFG.IGNORE masks it.
 * Nothing in-tree drives it: the SW-DP stub (swd.c dp_read/dp_write)
 * hardwires CTRL/STAT ack bits 29:28 on readback and masks them on
 * write, never driving CSYSPWRUPREQ to POWMAN — so it is
 * host-injected like the other pwrup hooks; deassert with
 * asserted=0. */
void rp2350_powman_set_coresight_pwrup(rp2350_powman_state_t *p, int asserted);
void rp2350_powman_register_clint(void *clint);       /* RV MEIP bridge sink */
void rp2350_powman_note_watchdog_reset(void);         /* clocks.c WDSEL coupling */
void rp2350_powman_swd_pwrupreq(int asserted);        /* SW-DP CSYSPWRUPREQ */
int rp2350_powman_swd_pwrupack(void);                 /* CSYSPWRUPACK readback */

/* Timer1 tick (called from CLINT tick) */
void rp2350_timer1_tick(rp2350_periph_state_t *state, uint32_t us);

/* Time until the next armed TIMER1 alarm fires, in microseconds.
 * Same contract as timer_next_wakeup_us (1 when already due, 1000 when
 * idle): WFI/WFE fast-forward takes the min so TIMER1-armed sleeps
 * (RP2350 SDK alarm pool) wake on time. Pure: no NVIC side effects. */
uint32_t rp2350_timer1_next_wakeup_us(rp2350_periph_state_t *state);

#endif /* RP2350_PERIPH_H */
