#ifndef NVIC_H
#define NVIC_H

#include <stdint.h>

/* ========================================================================
 * ARM Cortex-M0+ NVIC (Nested Vectored Interrupt Controller)
 * ======================================================================== */

/* NVIC Base Address */
#define NVIC_BASE                   0xE000E000

/* NVIC Registers */
#define NVIC_ISER                   (NVIC_BASE + 0x100)   /* Interrupt Set Enable Register */
#define NVIC_ICER                   (NVIC_BASE + 0x180)   /* Interrupt Clear Enable Register */
#define NVIC_ISPR                   (NVIC_BASE + 0x200)   /* Interrupt Set Pending Register */
#define NVIC_ICPR                   (NVIC_BASE + 0x280)   /* Interrupt Clear Pending Register */
#define NVIC_IABR                   (NVIC_BASE + 0x300)  /* IRQ Active Bit Register */
#define NVIC_IPR                    (NVIC_BASE + 0x400)   /* Interrupt Priority Register (0-7) */
#define NVIC_STIR                   (NVIC_BASE + 0xF00)   /* Software Trigger Interrupt Register (M33) */

/* SysTick Registers (0xE000E010 - 0xE000E01F) */
#define SYST_CSR                    (NVIC_BASE + 0x010)   /* SysTick Control and Status */
#define SYST_RVR                    (NVIC_BASE + 0x014)   /* SysTick Reload Value */
#define SYST_CVR                    (NVIC_BASE + 0x018)   /* SysTick Current Value */
#define SYST_CALIB                  (NVIC_BASE + 0x01C)   /* SysTick Calibration */

/* System Handler Base */
#define SCB_BASE                    (NVIC_BASE + 0xD00)
#define SCB_ICSR                    (SCB_BASE + 0x04)     /* Interrupt Control and State Register */
#define SCB_VTOR                    (SCB_BASE + 0x08)     /* Vector Table Offset Register */
#define SCB_AIRCR                   (SCB_BASE + 0x0C)     /* Application Interrupt and Reset Control */
#define SCB_SCR                     (SCB_BASE + 0x10)     /* System Control Register */
#define SCB_CCR                     (SCB_BASE + 0x14)     /* Configuration and Control */
#define SCB_SHPR1                   (SCB_BASE + 0x18)     /* System Handler Priority 1 (MemManage/BusFault/UsageFault, M33) */
#define SCB_SHPR2                   (NVIC_BASE + 0xD1C)   /* System Handler Priority 2 (SVCall) */
#define SCB_SHPR3                   (NVIC_BASE + 0xD20)   /* System Handler Priority 3 (PendSV, SysTick) */
#define SCB_SHCSR                   (SCB_BASE + 0x24)     /* System Handler Control and State (M33 faults) */
#define SCB_CFSR                    (SCB_BASE + 0x28)     /* Configurable Fault Status (M33 MemManage/BusFault/UsageFault) */
#define SCB_HFSR                    (SCB_BASE + 0x2C)     /* HardFault Status (M33) */
#define SCB_MMFAR                   (SCB_BASE + 0x34)     /* MemManage Fault Address (M33) */
#define SCB_BFAR                    (SCB_BASE + 0x38)     /* BusFault Address (M33) */
#define SCB_CPACR                   (SCB_BASE + 0x88)     /* Coprocessor Access Control (M33: CP0..CP7, CP10, CP11) */
#define SCB_NSACR                   (SCB_BASE + 0x8C)     /* Non-secure Access Control (M33: CP0..CP7, CP10, CP11) */
#define SCB_SFSR                    (SCB_BASE + 0xE4)     /* SecureFault Status (M33 TZ; also SAU+0x14) */
#define SCB_SFAR                    (SCB_BASE + 0xE8)     /* SecureFault Address (M33 TZ; also SAU+0x18) */

/* AIRCR bits (CMSIS core_cm33.h) */
#define SCB_AIRCR_BFHFNMINS         (1u << 13)  /* Bus/HardFault escalates to NMI */
#define SCB_AIRCR_PRIS              (1u << 14)

/* CPACR / NSACR (ARMv8-M): ED88 is banked by current world
 * (Secure: CPACR_S, Non-secure: CPACR_NS). Secure software reaches
 * the NS instance explicitly via the Non-secure PPB alias
 * 0xE002ED88 (SCB_NS->CPACR in the ARM docs); the E000ED98 offset
 * sometimes quoted is MPU_RNR, not CPACR_NS. */
#define SCB_CPACR                   (SCB_BASE + 0x88)  /* 0xE000ED88, banked */
#define SCB_NSACR                   (SCB_BASE + 0x8C)  /* 0xE000ED8C */
#define SCB_CPACR_NS                0xE002ED88u        /* NS alias of CPACR */
#define SCB_FPCCR                   (SCB_BASE + 0x234)   /* 0xE000EF34 Floating-Point Context Control (M33) */
#define SCB_FPCCR_NS                0xE002EF34u        /* NS alias of FPCCR */
#define SCB_FPCCR_ASPEN             (1u << 30)         /* Automatic state preservation enable */
#define CPACR_CP11_MASK             (3u << 20)         /* CP11 field [21:20] */
#define CPACR_CP10_MASK             (3u << 22)         /* CP10 field [23:22] */
#define CPACR_FPU_MASK              (CPACR_CP10_MASK | CPACR_CP11_MASK)
#define NSACR_CP11                  (1u << 11)
#define NSACR_CP10                  (1u << 10)
#define NSACR_CP7                   (1u << 7)   /* RCP: enables Non-secure RCP access (datasheet SS3.6.3.2) */
#define NSACR_CP5                   (1u << 5)   /* DCP Non-secure instance (Secure-only encoding, SS3.6.2) */
#define NSACR_CP4                   (1u << 4)   /* DCP current-world instance */

/* SHCSR bits (CMSIS core_cm33.h): ACT bits [11:0], PENDED [21:12]
 * (partial), enables [19:16]. */
#define SHCSR_MEMFAULTACT           (1u << 0)
#define SHCSR_BUSFAULTACT           (1u << 1)
#define SHCSR_HARDFAULTACT          (1u << 2)
#define SHCSR_USGFAULTACT           (1u << 3)
#define SHCSR_SECUREFAULTACT        (1u << 4)
#define SHCSR_USGFAULTPENDED        (1u << 12)
#define SHCSR_MEMFAULTPENDED        (1u << 13)
#define SHCSR_BUSFAULTPENDED        (1u << 14)
#define SHCSR_SVCALLPENDED          (1u << 15)
#define SHCSR_MEMFAULTENA           (1u << 16)
#define SHCSR_BUSFAULTENA           (1u << 17)
#define SHCSR_USGFAULTENA           (1u << 18)
#define SHCSR_SECUREFAULTENA        (1u << 19)
#define SHCSR_SECUREFAULTPENDED     (1u << 20)
#define SHCSR_HARDFAULTPENDED       (1u << 21)

/* SFSR bits (CMSIS SAU_SFSR_*, core_cm33.h) */
#define SFSR_LSERR                  (1u << 7)   /* Lazy state stacking error */
#define SFSR_SFARVALID              (1u << 6)   /* SFAR holds a valid address */
#define SFSR_LSPERR                 (1u << 5)   /* Lazy state preservation error */
#define SFSR_INVTRAN                (1u << 4)   /* Invalid state transition (e.g. SG outside NSC) */
#define SFSR_AUVIOL                 (1u << 3)   /* Attribution violation (SAU/ACCESSCTRL) */
#define SFSR_INVER                  (1u << 2)   /* Invalid exception return */
#define SFSR_INVIS                  (1u << 1)   /* Invalid integrity signal */
#define SFSR_INVEP                  (1u << 0)   /* Invalid entry point (e.g. NSC fetch without SG) */

/* MPU (M33, ARMv8-M, 8 regions; base 0xE000ED90) */
#define MPU_BASE                    (NVIC_BASE + 0xD90)
#define MPU_TYPE                    (MPU_BASE + 0x00)
#define MPU_CTRL                    (MPU_BASE + 0x04)
#define MPU_RNR                     (MPU_BASE + 0x08)
#define MPU_RBAR                    (MPU_BASE + 0x0C)
#define MPU_RLAR                    (MPU_BASE + 0x10)
#define MPU_RBAR_A1                 (MPU_BASE + 0x14)
#define MPU_RLAR_A1                 (MPU_BASE + 0x18)
#define MPU_RBAR_A2                 (MPU_BASE + 0x1C)
#define MPU_RLAR_A2                 (MPU_BASE + 0x20)
#define MPU_RBAR_A3                 (MPU_BASE + 0x24)
#define MPU_RLAR_A3                 (MPU_BASE + 0x28)
#define MPU_MAIR0                   (MPU_BASE + 0x30)
#define MPU_MAIR1                   (MPU_BASE + 0x34)
#define MPU_TYPE_DREGION            8
#define MPU_CTRL_ENABLE             (1u << 0)
#define MPU_CTRL_HFNMIENA           (1u << 1)
#define MPU_CTRL_PRIVDEFENA         (1u << 2)
#define MPU_RLAR_EN                 (1u << 0)

/* SAU (M33 TrustZone address attribution; base 0xE000EDD0, 8 regions) */
#define SAU_BASE                    (NVIC_BASE + 0xDD0)
#define SAU_CTRL                    (SAU_BASE + 0x00)
#define SAU_TYPE                    (SAU_BASE + 0x04)
#define SAU_RNR                     (SAU_BASE + 0x08)
#define SAU_RBAR                    (SAU_BASE + 0x0C)
#define SAU_RLAR                    (SAU_BASE + 0x10)
#define SAU_TYPE_SREGION            8
#define SAU_CTRL_ENABLE             (1u << 0)
#define SAU_CTRL_ALLNS              (1u << 1)
#define SAU_RLAR_ENABLE             (1u << 0)
#define SAU_RLAR_NSC                (1u << 1)
#define SAU_RLAR_ATTRIDX_MASK       (0x7u << 2)  /* ATTRIDX[4:2]: memory-attribute
                                  * select on implementations that provide it
                                  * (stored/read back here; generic CMSIS CM33
                                  * RLAR has no ATTRIDX field — no functional
                                  * effect in this model, like MPU MAIR storage) */

/* M33 fault exceptions (enabled via SHCSR, pended in CFSR/HFSR) */
#define EXC_MEMFAULT                4
#define EXC_BUSFAULT                5
#define EXC_USAGEFAULT              6
#define EXC_SECUREFAULT             7   /* ARMv8-M SecureFault (TrustZone) */

/* System Handlers (Exceptions 0-15) */
#define EXC_RESET                   1
#define EXC_NMI                     2
#define EXC_HARDFAULT               3
#define EXC_SVCALL                  11
#define EXC_PENDSV                  14
#define EXC_SYSTICK                 15

/* Cortex-M0+ Interrupt Sources (16-31) */
#define IRQ_TIMER_IRQ_0             0      /* TIMER_IRQ_0 */
#define IRQ_TIMER_IRQ_1             1      /* TIMER_IRQ_1 */
#define IRQ_TIMER_IRQ_2             2      /* TIMER_IRQ_2 */
#define IRQ_TIMER_IRQ_3             3      /* TIMER_IRQ_3 */
/* RP2350 TIMER0 alarms 0-3 land on NVIC 0-3 (same as RP2040). TIMER1
 * alarms 0-3 land on NVIC 4-7 (TIMER1_IRQ_0..3). The old TIMER1 model
 * fired 4+i (correct per silicon); the TIMER0-via-shared-model path
 * fires 0+i. Both are correct — the bug was the TIMER0 *register*
 * map, not the IRQ numbers. */
#define IRQ_TIMER1_IRQ_0            4      /* RP2350 TIMER1_IRQ_0 */
#define IRQ_TIMER1_IRQ_1            5      /* RP2350 TIMER1_IRQ_1 */
#define IRQ_TIMER1_IRQ_2            6      /* RP2350 TIMER1_IRQ_2 */
#define IRQ_TIMER1_IRQ_3            7      /* RP2350 TIMER1_IRQ_3 */
#define IRQ_PWM_IRQ_WRAP            4      /* PWM_IRQ_WRAP */
#define IRQ_USBCTRL_IRQ_ACPI        5      /* USBCTRL_IRQ */
#define IRQ_XIP_IRQ                 6      /* XIP_IRQ */
#define IRQ_PIO0_IRQ_0              7      /* PIO0_IRQ_0 */
#define IRQ_PIO0_IRQ_1              8      /* PIO0_IRQ_1 */
#define IRQ_PIO1_IRQ_0              9      /* PIO1_IRQ_0 */
#define IRQ_PIO1_IRQ_1              10     /* PIO1_IRQ_1 */
#define IRQ_DMA_IRQ_0               11     /* DMA_IRQ_0 */
#define IRQ_DMA_IRQ_1               12     /* DMA_IRQ_1 */
#define IRQ_IO_IRQ_BANK0            13     /* IO_IRQ_BANK0 */
#define IRQ_IO_IRQ_QSPI             14     /* IO_IRQ_QSPI */
#define IRQ_SIO_IRQ_PROC0           15     /* SIO_IRQ_PROC0 */
#define IRQ_SIO_IRQ_PROC1           16     /* SIO_IRQ_PROC1 */
#define IRQ_CLOCKS_IRQ              17     /* CLOCKS_IRQ */
#define IRQ_SPI0_IRQ                18     /* SPI0_IRQ */
#define IRQ_SPI1_IRQ                19     /* SPI1_IRQ */
#define IRQ_UART0_IRQ               20     /* UART0_IRQ */
#define IRQ_UART1_IRQ               21     /* UART1_IRQ */
#define IRQ_ADC_IRQ_FIFO            22     /* ADC_IRQ_FIFO */
#define IRQ_I2C0_IRQ                23     /* I2C0_IRQ */
#define IRQ_I2C1_IRQ                24     /* I2C1_IRQ */
#define IRQ_RTC_IRQ                 25     /* RTC_IRQ */

/* RP2350 (Cortex-M33) interrupt numbers — full 52-IRQ map from the
 * RP2350 datasheet (hardware/regs/intctrl.h). The first 8 agree with
 * RP2040 (TIMER0 0-3, TIMER1 4-7); everything else moves (notably
 * IO_IRQ_BANK0 13 -> 21). Use these via the nvic_rp2350_irq() helper
 * (or nvic_signal_rp2350_irq) whenever membus_rp2350_mode is set, so
 * RP2350 guests (Arduino M33 attachInterrupt -> NVIC ISER bit 21,
 * TIMER handlers, lwIP pump) arm the IRQ the guest actually enabled.
 * The RP2040 IRQ_* names above stay for the M0+ path. */
#define RP2350_IRQ_TIMER0_IRQ_0     0
#define RP2350_IRQ_TIMER0_IRQ_1     1
#define RP2350_IRQ_TIMER0_IRQ_2     2
#define RP2350_IRQ_TIMER0_IRQ_3     3
#define RP2350_IRQ_TIMER1_IRQ_0     4
#define RP2350_IRQ_TIMER1_IRQ_1     5
#define RP2350_IRQ_TIMER1_IRQ_2     6
#define RP2350_IRQ_TIMER1_IRQ_3     7
#define RP2350_IRQ_PWM_IRQ_WRAP_0   8
#define RP2350_IRQ_PWM_IRQ_WRAP_1   9
#define RP2350_IRQ_DMA_IRQ_0        10
#define RP2350_IRQ_DMA_IRQ_1        11
#define RP2350_IRQ_DMA_IRQ_2        12
#define RP2350_IRQ_DMA_IRQ_3        13
#define RP2350_IRQ_USBCTRL_IRQ      14
#define RP2350_IRQ_PIO0_IRQ_0       15
#define RP2350_IRQ_PIO0_IRQ_1       16
#define RP2350_IRQ_PIO1_IRQ_0       17
#define RP2350_IRQ_PIO1_IRQ_1       18
#define RP2350_IRQ_PIO2_IRQ_0       19
#define RP2350_IRQ_PIO2_IRQ_1       20
#define RP2350_IRQ_IO_IRQ_BANK0     21
#define RP2350_IRQ_IO_IRQ_QSPI      23
#define RP2350_IRQ_SIO_IRQ_FIFO     25
#define RP2350_IRQ_SIO_IRQ_BELL     26
/* Non-secure SIO bank interrupt lines (datasheet §3.1.5/§3.1.6:
 * separate FIFO/doorbell IRQs for the NS bank). */
#define RP2350_IRQ_SIO_IRQ_FIFO_NS  27
#define RP2350_IRQ_SIO_IRQ_BELL_NS  28
#define RP2350_IRQ_CLOCKS_IRQ       30
#define RP2350_IRQ_SPI0_IRQ         31
#define RP2350_IRQ_SPI1_IRQ         32
#define RP2350_IRQ_UART0_IRQ        33
#define RP2350_IRQ_UART1_IRQ        34
#define RP2350_IRQ_ADC_IRQ_FIFO     35
#define RP2350_IRQ_I2C0_IRQ         36
#define RP2350_IRQ_I2C1_IRQ         37
/* POWMAN has two IRQ outputs (datasheet §3.2.1 interrupt list;
 * SDK intctrl.h POWMAN_IRQ_POW/TIMER): IRQ44 aggregates the power
 * sources (INTR VREG_OUTPUT_LOW/STATE_REQ_IGNORED/PWRUP_WHILE_WAITING),
 * IRQ45 is the AON TIMER alarm source (INTR.TIMER). */
#define RP2350_IRQ_POWMAN_POW       44
#define RP2350_IRQ_POWMAN_TIMER     45
#define RP2350_IRQ_COUNT            52

#define NUM_EXTERNAL_IRQS           32     /* 26 wired on RP2040 + user IRQs 26-31
                                           * (software-pended via ISPR; the Pico
                                           * SDK claims them for background tasks
                                           * such as USB tud_task pumping) */
/* M33 RP2350 needs the full 52-IRQ width (ISER1 for IRQs 32-51, IPR
 * bytes to 0xE000E4CC, vector table to 68 entries). The state arrays
 * are sized for the max; the M0+ path only uses the first 32. */
#define NUM_EXTERNAL_IRQS_M33       64
#define NUM_EXCEPTIONS              16     /* System exceptions (0-15) */
#define NUM_TOTAL_IRQS              (NUM_EXCEPTIONS + NUM_EXTERNAL_IRQS)  /* 48 total */

/* Priority levels (Cortex-M0+ supports 4 levels, using bits 6-7 of IPR) */
#define IRQ_PRIORITY_0              0      /* Highest priority */
#define IRQ_PRIORITY_1              1
#define IRQ_PRIORITY_2              2
#define IRQ_PRIORITY_3              3      /* Lowest priority */

/* ICSR Register Bits */
#define ICSR_VECTPENDING_SHIFT      12
#define ICSR_VECTPENDING_MASK       0xFF
#define ICSR_ISRPENDING             (1 << 22)
#define ICSR_ISRPREEMPT             (1 << 23)
#define ICSR_PENDSVSET              (1 << 28)
#define ICSR_PENDSVCLR              (1 << 29)
#define ICSR_PENDSTSET              (1 << 30)
#define ICSR_PENDSTCLR              (1 << 31)

/* SysTick State */
typedef struct {
    uint32_t csr;               /* Control and Status Register */
    uint32_t rvr;               /* Reload Value Register (24-bit) */
    uint32_t cvr;               /* Current Value Register (24-bit) */
    int pending;                /* SysTick exception pending */
    int zero_fired;             /* Reload==0 already fired (fire once, like silicon) */
} systick_state_t;

/* NVIC State Structure. Bit helpers below abstract the two words so
 * IRQs 0-63 work (M33/RP2350 needs 52: ISER1, IPR to 0xE000E4CC,
 * vector table to 68 entries). The M0+ path only uses the first 32. */
typedef struct {
    uint32_t enable[2];               /* ISER - Interrupt enable bits */
    uint32_t pending[2];              /* ISPR - Pending interrupt bits */
    uint8_t priority[NUM_EXTERNAL_IRQS_M33];  /* IPR - Priority for each IRQ */
    uint32_t iabr[2];                 /* IABR - Active Bit Register */
    uint32_t active_exceptions;       /* Bitmask of executing exceptions (<32) */
    uint32_t active_exceptions_hi;    /* Bitmask of executing exceptions (>=32) */
    uint32_t shpr1;                   /* SHPR1 (M33 fault priorities) */
    uint32_t shpr2;                 /* System Handler Priority 2 (SVCall) */
    uint32_t shpr3;                 /* System Handler Priority 3 (PendSV, SysTick) */
    int pendsv_pending;             /* PendSV exception pending */
    int priorities_nondefault;      /* Nonzero if any IRQ priority != 0 (enables fast CTZ path) */
    uint32_t shcsr;                 /* SHCSR: fault exception enables/pended (M33) */
    uint32_t cfsr;                  /* CFSR: MemManage/BusFault/UsageFault status (M33) */
    uint32_t hfsr;                  /* HFSR: HardFault status incl. FORCED (M33) */
    uint32_t mmfar;                 /* MMFAR/BFAR fault addresses (M33) */
    uint32_t bfar;
    uint32_t cpacr;                 /* CPACR Secure bank: per-coprocessor access fields (M33) */
    uint32_t cpacr_ns;              /* CPACR_NS Non-secure bank (per-core; ED88 from NS state, or via E002ED88 alias) */
    uint32_t fpccr;                 /* FPCCR (M33): ASPEN/LSPEN gate extended FP exception frames (cpu.c) */
    uint32_t nsacr;                 /* NSACR: Non-secure coprocessor grants (M33) */
    uint32_t sfsr;                  /* SFSR: SecureFault status (M33 TZ) */
    uint32_t sfar;                  /* SFAR: SecureFault address (M33 TZ) */
    uint32_t aircr_bfhfnmins;       /* AIRCR.BFHFNMINS storage (0/1) */
} nvic_state_t;

/* M33 MPU state: 8 regions, PMSAv8 RBAR/RLAR encoding. */
typedef struct {
    uint32_t ctrl;
    uint32_t rnr;
    uint32_t rbar[8];
    uint32_t rlar[8];
    uint32_t mair[2];
} mpu_state_t;

/* M33 SAU state: 8 regions, attribution only (Secure / Non-secure /
 * Non-secure-callable). Single instance (not per-core banked, like the
 * MPU state above): sau_attr() answers TT, and the membus/fetch gates
 * enforce attribution for Non-secure accesses when SAU is enabled.
 * Secure accesses are never blocked (ARMv8-M: Secure can access
 * Non-secure memory; only NS->Secure crossings fault). */
typedef struct {
    uint32_t ctrl;
    uint32_t rnr;
    uint32_t rbar[8];
    uint32_t rlar[8];
} sau_state_t;

extern mpu_state_t mpu_state;
extern sau_state_t sau_state;

/* MPU check: 0 = access allowed, else fault exception to raise
 * (EXC_MEMFAULT normally, EXC_HARDFAULT when MPU disabled and the access
 * is to the PPB or when PRIVDEFENA denies unprivileged access). */
int mpu_check(uint32_t addr, int is_write, int is_priv, int is_exec);
/* SAU attribution: 0 = Secure, 1 = Non-secure, 2 = NSC. */
int sau_attr(uint32_t addr);

/* TrustZone state helpers (M33). The current world is cpu.is_nonsecure,
 * optionally forced Non-secure for core 1 by ACCESSCTRL.FORCE_CORE_NS
 * (devtools model; the single-core engine reads it via this helper). */
int tz_core_is_nonsecure(void);
/* Pure checks (no side effects); return 1 when the access must fault. */
int tz_data_blocked(uint32_t addr);          /* SAU attribution for a data access */
int tz_fetch_blocked_bits(uint32_t pc, uint16_t instr0, uint16_t instr1,
                          uint32_t *sfsr_bits); /* instruction fetch (+SG peek) */
/* Raise a SecureFault for addr: records SFSR/SFAR, picks SecureFault vs
 * escalated HardFault/NMI (SHCSR.SECUREFAULTENA, faulting world,
 * AIRCR.BFHFNMINS), enters the exception in the Secure world, and arms
 * tz_fault_redirect so cpu_step does not clobber the handler PC. */
void tz_raise_secure_fault(uint32_t addr, uint32_t sfsr_bits);
/* CP10/CP11 (VFP) access permission for the current world/privilege:
 * banked CPACR field (00=none, 01/10=privileged-only, 11=full; 10 is
 * UNPREDICTABLE in the ARM and treated as 01) plus, in Non-secure
 * state, NSACR.CP10/CP11. Default (reset-modeled) is full access in
 * both banks so non-TZ firmware is byte-identical. */
int cpacr_vfp_allowed(void);
extern int tz_fault_redirect;        /* set by tz_raise_secure_fault, consumed by cpu_step */
extern uint32_t tz_fault_handler_pc; /* handler PC captured at raise time */
extern int tz_force_secure_entry;    /* consumed by cpu_exception_entry (cpu.c) */
extern int tz_bypass_depth;          /* >0: TZ gates bypassed (exception entry/return) */
/* TT answer word for a TT/TTT/TTE instruction (I/E/M bits). */
uint32_t tt_answer(uint32_t addr, int alt);
/* Raise an M33 fault: sets CFSR/HFSR bits, pends the exception. */
void nvic_raise_fault(uint32_t exc, uint32_t cfsr_bits);
/* CPACR field for coprocessor cp enabled (nonzero)? RP2350 mode only;
 * callers treat disabled as the NOCP UsageFault case (datasheet
 * SS3.7.4.8.1). 01=privileged-only and 11=priv+unpriv both count as
 * enabled here (no privilege split in the coprocessor gate). In
 * Non-secure state, cp 0..7 additionally require the NSACR.CP{cp} bit
 * (datasheet SS3.6: "Before accessing from the Non-secure state, the
 * corresponding bits in the NSACR and CPACR_NS registers must be
 * set"); CP10/CP11 NSACR enforcement lives in cpacr_vfp_allowed(). */
int nvic_coproc_enabled(int cp);

/* CPUID value (set by architecture overlay) */
extern uint32_t nvic_cpuid_value;

/* Functions */
void nvic_init(void);
void nvic_reset(void);

/* Interrupt control */
void nvic_enable_irq(uint32_t irq);
void nvic_disable_irq(uint32_t irq);
void nvic_set_pending(uint32_t irq);
void nvic_clear_pending(uint32_t irq);
void nvic_set_priority(uint32_t irq, uint8_t priority);
/* Implemented priority bits per byte: RP2350 Cortex-M33 implements the
 * top 4 bits of each priority byte (0xF0; Pico SDK M33_NVIC_IPRn PRI_Nx
 * fields are [31:28]/[23:20]/[15:12]/[7:4]); RP2040 Cortex-M0+ implements
 * the top 2 (0xC0). Guests probe this readback (e.g. FreeRTOS SMP port
 * writes 0xFF to SHPR2 and fatal-errors if bit 0x10 is missing), so the
 * mask must follow the chip mode, not a hard-coded 2-bit constant. */
uint8_t nvic_priority_mask(void);

/* Two-word bit helpers: word = irq>>5, bit = irq&31. All NVIC bit
 * operations (enable/pending/iabr/active) go through these so IRQs
 * 0-63 work uniformly (M0+ path only ever touches word 0). */
static inline void nvic_bit_set(uint32_t *w, uint32_t irq) {
    w[irq >> 5] |= (1u << (irq & 31));
}
static inline void nvic_bit_clear(uint32_t *w, uint32_t irq) {
    w[irq >> 5] &= ~(1u << (irq & 31));
}
static inline int nvic_bit_test(const uint32_t *w, uint32_t irq) {
    return (w[irq >> 5] >> (irq & 31)) & 1u;
}
/* Exception-vector active-bit helpers (vectors <32 in word 0).
 * Vectors >= 16 are external IRQs (vector 16+irq). */
static inline void nvic_exc_set(nvic_state_t *ns, uint32_t vec) {
    if (vec < 32) ns->active_exceptions |= (1u << vec);
    else ns->active_exceptions_hi |= (1u << (vec - 32));
}
static inline void nvic_exc_clear(nvic_state_t *ns, uint32_t vec) {
    if (vec < 32) ns->active_exceptions &= ~(1u << vec);
    else ns->active_exceptions_hi &= ~(1u << (vec - 32));
}
/* Translate an RP2040-map external IRQ number to the RP2350 map when
 * in RP2350 mode (M33/RV32). First 8 (TIMER0/1) agree; the rest move
 * (IO_IRQ_BANK0 13 -> 21, UART0 20 -> 33, ...). Pass-through when the
 * input is already an RP2350 number >= NUM_EXTERNAL_IRQS. */
static inline uint32_t nvic_rp2350_irq(uint32_t irq) {
    extern int membus_rp2350_mode;
    if (!membus_rp2350_mode || irq >= NUM_EXTERNAL_IRQS)
        return irq;
    static const uint8_t rp2040_to_rp2350[32] = {
        0, 1, 2, 3,                         /* TIMER 0-3: same */
        8,                                  /* PWM 4 -> PWM_WRAP_0 8 */
        14,                                 /* USBCTRL 5 -> 14 */
        22,                                 /* XIP 6 -> IO_BANK0_NS 22 (no XIP
                                             * IRQ on RP2350; parks on a valid
                                             * never-signalled bit) */
        15, 16,                             /* PIO0 7,8 -> 15,16 */
        17, 18,                             /* PIO1 9,10 -> 17,18 */
        10, 11,                             /* DMA 11,12 -> 10,11 */
        21,                                 /* IO_BANK0 13 -> 21 */
        23,                                 /* IO_QSPI 14 -> 23 */
        25, 26,                             /* SIO 15,16 -> FIFO 25, BELL 26 */
        30,                                 /* CLOCKS 17 -> 30 */
        31, 32,                             /* SPI 18,19 -> 31,32 */
        33, 34,                             /* UART 20,21 -> 33,34 */
        35,                                 /* ADC 22 -> 35 */
        36, 37,                             /* I2C 23,24 -> 36,37 */
        45,                                 /* RTC 25 -> POWMAN_TIMER 45 (no RTC
                                             * peer; nothing signals it) */
        46, 47, 48, 49, 50, 51              /* user IRQs 26-31 -> SPARE 46-51 */
    };
    return rp2040_to_rp2350[irq & 31];
}
/* Signal an RP2040-map IRQ, translated to the RP2350 map in RP2350
 * mode. Peripheral code that uses RP2040 IRQ_* names calls this so
 * the pending bit lands where the RP2350 guest enabled it. */
static inline void nvic_signal_rp2350_irq(uint32_t irq) {
    extern void nvic_signal_irq(uint32_t irq);
    nvic_signal_irq(nvic_rp2350_irq(irq));
}

/* Interrupt processing */
uint32_t nvic_get_pending_irq(void);
uint32_t nvic_read_register(uint32_t addr);
void nvic_write_register(uint32_t addr, uint32_t val);

/* Signal from peripherals that interrupt occurred */
void nvic_signal_irq(uint32_t irq);
/* Pend an IRQ on ONE core only (core-local lines: SIO FIFO/doorbell).
 * nvic_signal_irq() above pends both cores (shared peripheral lines). */
void nvic_signal_irq_core(int core, uint32_t irq);

/* Get effective priority of an exception vector number */
uint8_t nvic_get_exception_priority(uint32_t vector_num);

/* SysTick functions */
void systick_init(void);
void systick_reset(void);
void systick_tick(uint32_t cycles);
void systick_tick_for_core(int core_id, uint32_t cycles);

/* Per-core NVIC and SysTick (RP2040 has independent NVIC per core) */
extern nvic_state_t nvic_states[2];
extern systick_state_t systick_states[2];

#endif /* NVIC_H */
