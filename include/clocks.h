#ifndef CLOCKS_H
#define CLOCKS_H

#include <stdint.h>

/* ========================================================================
 * RP2040 Clock-Domain Peripherals
 * Resets, Clocks, XOSC, PLL_SYS, PLL_USB, Watchdog
 * ======================================================================== */

/* Resets Peripheral (0x4000C000 on RP2040, 0x40020000 on RP2350) */
#define RESETS_BASE             0x4000C000
#define RESETS_RESET            (RESETS_BASE + 0x00)  /* Reset control */
#define RESETS_WDSEL            (RESETS_BASE + 0x04)  /* Watchdog select */
#define RESETS_RESET_DONE       (RESETS_BASE + 0x08)  /* Reset done status */

/* Reset bit coverage differs between RP2040 and RP2350. */
#define RP2040_RESETS_ALL_MASK  0x01FFFFFF
#define RP2350_RESETS_ALL_MASK  0x1FFFFFFF

/* Clocks Peripheral (0x40008000 on RP2040, 0x40010000 on RP2350) */
#define CLOCKS_BASE             0x40008000
#define NUM_CLOCK_GENERATORS    10  /* GPOUT0-3, REF, SYS, PERI, USB, ADC, RTC */

/* Clock generator indices */
#define CLK_GPOUT0              0
#define CLK_GPOUT1              1
#define CLK_GPOUT2              2
#define CLK_GPOUT3              3
#define CLK_REF                 4
#define CLK_SYS                 5
#define CLK_PERI                6
#define CLK_USB                 7
#define CLK_ADC                 8
#define CLK_RTC                 9

/* Per-clock register offsets (stride = 0x0C) */
#define CLK_CTRL_OFFSET         0x00
#define CLK_DIV_OFFSET          0x04
#define CLK_SELECTED_OFFSET     0x08

/* Additional clocks registers */
#define CLK_SYS_RESUS_CTRL      (CLOCKS_BASE + 0x78)
#define CLK_SYS_RESUS_STATUS    (CLOCKS_BASE + 0x7C)
#define CLK_FC0_REF_KHZ         (CLOCKS_BASE + 0x80)
#define CLK_FC0_STATUS          (CLOCKS_BASE + 0x98)
#define CLK_FC0_RESULT          (CLOCKS_BASE + 0x9C)

/* RP2350 clock-domain peripheral bases (different from RP2040).
 * These are also defined in rp2350_rv/rp2350_memmap.h; we redefine here
 * with guards to avoid conflicts when both headers are included. */
#ifndef RP2350_RESETS_BASE
#define RP2350_RESETS_BASE      0x40020000
#endif
#ifndef RP2350_CLOCKS_BASE
#define RP2350_CLOCKS_BASE      0x40010000
#endif
#ifndef RP2350_PSM_BASE
#define RP2350_PSM_BASE         0x40018000
#endif
#ifndef RP2350_XOSC_BASE
#define RP2350_XOSC_BASE        0x40048000
#endif
#ifndef RP2350_PLL_SYS_BASE
#define RP2350_PLL_SYS_BASE     0x40050000
#endif
#ifndef RP2350_PLL_USB_BASE
#define RP2350_PLL_USB_BASE     0x40058000
#endif
#ifndef RP2350_WATCHDOG_BASE
#define RP2350_WATCHDOG_BASE    0x400d8000
#endif
#ifndef RP2350_ROSC_BASE
#define RP2350_ROSC_BASE        0x400e8000
#endif

/* ROSC (0x40060000) - Ring Oscillator */
#define ROSC_BASE               0x40060000
#define ROSC_CTRL               (ROSC_BASE + 0x00)
#define ROSC_FREQA              (ROSC_BASE + 0x04)
#define ROSC_FREQB              (ROSC_BASE + 0x08)
#define ROSC_DORMANT            (ROSC_BASE + 0x0C)
#define ROSC_DIV                (ROSC_BASE + 0x10)
#define ROSC_PHASE              (ROSC_BASE + 0x14)
#define ROSC_STATUS             (ROSC_BASE + 0x18)
#define ROSC_RANDOMBIT          (ROSC_BASE + 0x1C)
#define ROSC_COUNT              (ROSC_BASE + 0x20)

/* XOSC (0x40024000) */
#define XOSC_BASE               0x40024000
#define XOSC_CTRL               (XOSC_BASE + 0x00)
#define XOSC_STATUS             (XOSC_BASE + 0x04)
#define XOSC_DORMANT            (XOSC_BASE + 0x08)
#define XOSC_STARTUP            (XOSC_BASE + 0x0C)
#define XOSC_COUNT              (XOSC_BASE + 0x1C)

/* XOSC STATUS bits */
#define XOSC_STATUS_STABLE      (1u << 31)
#define XOSC_STATUS_ENABLED     (1u << 12)

/* PLL_SYS (0x40028000) and PLL_USB (0x4002C000) */
#define PLL_SYS_BASE            0x40028000
#define PLL_USB_BASE            0x4002C000

/* PLL register offsets */
#define PLL_CS_OFFSET           0x00
#define PLL_PWR_OFFSET          0x04
#define PLL_FBDIV_INT_OFFSET    0x08
#define PLL_PRIM_OFFSET         0x0C

/* PLL CS bits */
#define PLL_CS_LOCK             (1u << 31)

/* Watchdog (0x40058000) */
#define WATCHDOG_BASE           0x40058000
#define WATCHDOG_CTRL           (WATCHDOG_BASE + 0x00)
#define WATCHDOG_LOAD           (WATCHDOG_BASE + 0x04)
#define WATCHDOG_REASON         (WATCHDOG_BASE + 0x08)
#define WATCHDOG_SCRATCH0       (WATCHDOG_BASE + 0x0C)
#define WATCHDOG_SCRATCH1       (WATCHDOG_BASE + 0x10)
#define WATCHDOG_SCRATCH2       (WATCHDOG_BASE + 0x14)
#define WATCHDOG_SCRATCH3       (WATCHDOG_BASE + 0x18)
#define WATCHDOG_SCRATCH4       (WATCHDOG_BASE + 0x1C)
#define WATCHDOG_SCRATCH5       (WATCHDOG_BASE + 0x20)
#define WATCHDOG_SCRATCH6       (WATCHDOG_BASE + 0x24)
#define WATCHDOG_SCRATCH7       (WATCHDOG_BASE + 0x28)
#define WATCHDOG_TICK           (WATCHDOG_BASE + 0x2C)

/* Watchdog TICK bits */
#define WATCHDOG_TICK_RUNNING   (1u << 10)
#define WATCHDOG_TICK_ENABLE    (1u << 9)

/* Watchdog CTRL bits (identical offsets on RP2040 and RP2350; only the
 * base address differs). TIME[23:0] is the read-only countdown remainder
 * (the "TIMER" readback); LOAD/TIMELOAD[23:0] is the reload value. */
#define WATCHDOG_CTRL_TRIGGER       (1u << 31)  /* SC: force a watchdog reset */
#define WATCHDOG_CTRL_ENABLE        (1u << 30)  /* RW: 0 = countdown paused */
#define WATCHDOG_CTRL_PAUSE_DBG1    (1u << 26)  /* RW: pause when core1 in debug */
#define WATCHDOG_CTRL_PAUSE_DBG0    (1u << 25)  /* RW: pause when core0 in debug */
#define WATCHDOG_CTRL_PAUSE_JTAG    (1u << 24)  /* RW: pause on JTAG fabric access */
#define WATCHDOG_CTRL_PAUSE_MASK    0x07000000u /* PAUSE_JTAG|DBG0|DBG1 (reset value) */
#define WATCHDOG_CTRL_TIME_MASK     0x00FFFFFFu /* TIME readback field */
#define WATCHDOG_CTRL_RW_MASK       0xC7000000u /* writable/sticky CTRL bits */
#define WATCHDOG_LOAD_MASK          0x00FFFFFFu /* LOAD/TIMELOAD field */
/* RP2350 names for the same registers (TIMELOAD is the LOAD offset). */
#define WATCHDOG_TIMELOAD           (WATCHDOG_BASE + 0x04)

/* Watchdog REASON bits */
#define WATCHDOG_REASON_TIMER       (1u << 0)   /* countdown reached zero */
#define WATCHDOG_REASON_FORCE       (1u << 1)   /* TRIGGER written by software */

/* Number of watchdog scratch registers */
#define WATCHDOG_NUM_SCRATCH    8

/* PSM - Power State Machine (0x40010000) */
#define PSM_BASE                0x40010000
#define PSM_FRCE_ON_OFFSET      0x00
#define PSM_FRCE_OFF_OFFSET     0x04
#define PSM_WDSEL_OFFSET        0x08
#define PSM_DONE_OFFSET         0x0C
#define RP2040_PSM_ALL_MASK             0x0001FFFF
#define RP2040_PSM_FRCE_OFF_PROC1_BITS  (1u << 16)
#define RP2350_PSM_ALL_MASK             0x01FFFFFF
#define RP2350_PSM_FRCE_OFF_PROC1_BITS  (1u << 24)

/* PLL state (shared between PLL_SYS and PLL_USB) */
typedef struct {
    uint32_t cs;
    uint32_t pwr;
    uint32_t fbdiv;
    uint32_t prim;
} pll_state_t;

/* Combined clock-domain peripheral state */
typedef struct {
    /* Resets */
    uint32_t reset;             /* Peripherals held in reset */
    uint32_t wdsel;             /* Watchdog select */

    /* Clocks */
    uint32_t clk_ctrl[NUM_CLOCK_GENERATORS];
    uint32_t clk_div[NUM_CLOCK_GENERATORS];

    /* XOSC */
    uint32_t xosc_ctrl;
    uint32_t xosc_startup;
    uint32_t xosc_count;

    /* PLLs */
    pll_state_t pll_sys;
    pll_state_t pll_usb;

    /* CLK_SYS resuscitation (RESUS_CTRL/STATUS + INTE bit0) */
    uint32_t resus_ctrl;        /* ENABLE/TIMEOUT/FRCE/CLEAR bits as last applied */
    uint32_t resus_status;      /* bit0 RESUSSED */
    uint32_t clocks_inte;       /* INTE bit0 (CLK_SYS_RESUS) */
    uint32_t resus_countdown_us;/* µs until the pending resus event fires */
    uint8_t resus_pending;      /* 1 while a resus detection is counting down */

    /* Watchdog */
    uint32_t wdog_ctrl;         /* ENABLE/PAUSE/TRIGGER bits (TIME composed on read) */
    uint32_t wdog_load;         /* Last TIMELOAD value (also reloaded into wdog_time) */
    uint32_t wdog_time;         /* CTRL.TIME countdown remainder, 1MHz ticks */
    uint32_t wdog_reason;       /* REASON latch (TIMER/FORCE) */
    uint32_t wdog_scratch[WATCHDOG_NUM_SCRATCH];
    uint32_t wdog_tick;
    uint8_t wdog_dbg_paused[2]; /* Debug-hold sources for PAUSE_DBG0/1 */

    /* PSM */
    uint32_t psm_frce_on;
    uint32_t psm_frce_off;
    uint32_t psm_wdsel;

    /* ROSC */
    uint32_t rosc_ctrl;
    uint32_t rosc_freqa;
    uint32_t rosc_freqb;
    uint32_t rosc_div;
    uint32_t rosc_phase;
    uint32_t rosc_count;
    uint32_t rosc_random_state;  /* LFSR for RANDOMBIT */
} clocks_state_t;

/* Functions */
void clocks_init(void);
void clocks_reset(void);
uint32_t clocks_read32(uint32_t addr);
void clocks_write32(uint32_t addr, uint32_t val);
/* CLK_SYS resus detector tick (emulated µs), driven from timer_tick. */
void clocks_resus_tick(uint32_t us);
/* PSM direct access (shared by ARM bus and RV bus; RV must bypass the
 * shared-bus translation whose RP2040 PSM address collides with RP2350
 * CLOCKS). addr is canonical (offset = addr & 0xFFF). */
uint32_t psm_read(uint32_t addr);
void psm_write(uint32_t addr, uint32_t val, uint32_t alias);

/* Watchdog direct access (shared by ARM bus and RV bus; RV must bypass the
 * shared-bus translation whose RP2040 WATCHDOG address collides with RP2350
 * PLL_USB). addr is canonical (offset = addr & 0xFFF). */
uint32_t watchdog_read(uint32_t addr);
void watchdog_write(uint32_t addr, uint32_t val, uint32_t alias);

/* Engine-side watchdog countdown, driven from timer_tick() with emulated
 * microseconds (the WDT tick domain is 1MHz, so 1us == 1 tick; RP2040
 * errata RP2040-E1 decrements twice per tick, RP2350 once). No-ops while
 * CTRL.ENABLE is clear, while a PAUSE_DBG hold is active, or once fired. */
void watchdog_tick(uint32_t us);
/* Debug-hold source for PAUSE_DBG0/1: runners set this while a core is
 * stopped in the debugger (native GDB stops advance no time at all, so
 * they are paused implicitly). Scratch registers stay writable regardless. */
void watchdog_set_debug_paused(int core, int paused);

/* Scratch + REASON survive a watchdog reset on silicon but are cleared by
 * clocks_reset(); reboot paths snapshot before reset_runtime_peripherals()
 * and restore afterwards (fresh firmware loads stay power-on clean). */
typedef struct {
    uint32_t scratch[WATCHDOG_NUM_SCRATCH];
    uint32_t reason;
} watchdog_snapshot_t;
void watchdog_snapshot(watchdog_snapshot_t *snap);
void watchdog_restore(const watchdog_snapshot_t *snap);

extern clocks_state_t clocks_state;

/* Watchdog reboot flag - set when CTRL.TRIGGER is written */
extern int watchdog_reboot_pending;

#endif /* CLOCKS_H */
