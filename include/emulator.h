/*
 * RP2040 Emulator Header (Unified Single & Dual-Core)
 *
 * Consolidated header providing:
 * - Single-core CPU state and operations
 * - Dual-core extensions with shared memory and synchronization
 * - Unified memory access functions
 * - Peripheral interfaces (UART, GPIO, Timer, NVIC)
 * - Firmware loading (UF2 format)
 */

#ifndef EMULATOR_H
#define EMULATOR_H

#include <stdint.h>
#include <stdio.h>

/* ========================================================================
 * Build Configuration
 * ======================================================================== */

/* Select operating mode - define exactly ONE */
//#define SINGLE_CORE_ENABLED
#define DUAL_CORE_ENABLED

/* ========================================================================
 * Memory Layout (RP2040)
 * ======================================================================== */

#define FLASH_BASE      0x10000000
#define FLASH_SIZE_2MB  (2 * 1024 * 1024)    /* RP2040: 2 MB XIP flash */
#define FLASH_SIZE_4MB  (4 * 1024 * 1024)    /* RP2350: 4 MB XIP flash (Pico 2 default) */
#define FLASH_SIZE_16MB (16 * 1024 * 1024)   /* RP2350: 16 MB max */
#define FLASH_SIZE_MAX  FLASH_SIZE_16MB      /* Max static allocation */
#define FLASH_SIZE      FLASH_SIZE_2MB       /* Default (RP2040 compat) */
#define RAM_BASE        0x20000000
#define RAM_SIZE        (264 * 1024)         /* 264 KB on-chip SRAM */
#define RAM_TOP         (RAM_BASE + RAM_SIZE)

/* SRAM alias (mirror at +0x01000000) */
#define SRAM_ALIAS_BASE 0x21000000

/* XIP aliases and cache control */
#define XIP_NOALLOC_BASE     0x11000000  /* XIP non-allocating (uncached read) */
#define XIP_NOCACHE_BASE     0x12000000  /* XIP cache bypass */
#define XIP_NOCACHE_NOALLOC  0x13000000  /* XIP bypass + non-allocating */
#define XIP_CTRL_BASE        0x14000000  /* XIP cache control registers */
#define XIP_SRAM_BASE        0x15000000  /* RP2040 XIP cache as SRAM (16KB) */
#define XIP_SRAM_SIZE        (16 * 1024)
/* RP2350 XIP-SRAM window (16KB at top of cached XIP window; SDK
 * addressmap.h XIP_SRAM_BASE/XIP_SRAM_END, default_locations.ld
 * XIP_RAM_ORIGIN_DEFAULT). Defined in rp2350_memmap.h as
 * RP2350_XIP_SRAM_BASE; mirrored here for membus/loader users that
 * do not include the RP2350 memmap. The window holds the flash
 * cache RAM pinned as SRAM — physically SEPARATE cells from main
 * SRAM (RP2040 datasheet §2.6.2.1/§2.8; RP2350 datasheet §5.9.3.2
 * XIP pinning via LOAD_MAP), not an alias of SRAM end. */
#define RP2350_XIP_SRAM_BASE_U 0x13FFC000u
#define XIP_SSI_BASE         0x18000000  /* XIP SSI (flash serial interface) */

/* Emulator guard (not a hardware boundary) */
#define MEM_END         0x30000000

/* ========================================================================
 * Cycle-Accurate Timing
 *
 * Configurable clock frequency for accurate timer/SysTick behavior.
 * Default: 1 cycle per µs (fast-forward mode, backward compatible).
 * Real RP2040: 125 cycles per µs (125 MHz).
 * ======================================================================== */

typedef struct {
    uint32_t cycles_per_us;     /* Clock cycles per microsecond (1=fast, 125=real) */
    uint32_t cycle_accumulator; /* Accumulated cycles not yet converted to µs */
} timing_config_t;

extern timing_config_t timing_config;

/* Set clock frequency in MHz (e.g., 125 for real RP2040) */
void timing_set_clock_mhz(uint32_t mhz);

/* Advance emulated time by N CPU cycles (DMA start/word latency,
 * XIP fetch latency). Same path as per-instruction timing_tick. */
void timing_advance_cycles(uint32_t cycles);
/* Get instruction cycle cost for a 16-bit Thumb instruction */
uint32_t timing_instruction_cycles(uint16_t instr, int branch_taken);

/* Get cycle cost for a 32-bit Thumb instruction */
uint32_t timing_instruction_cycles_32(uint16_t upper, uint16_t lower);

/* ========================================================================
 * Peripheral Base Addresses
 * ======================================================================== */

/* SIO (Single-cycle I/O) - RP2040 core registers */
#define SIO_BASE        0xD0000000
/* RP2350 Non-secure SIO bank mirror (pico-sdk addressmap.h
 * SIO_NONSEC_BASE; datasheet §3.1.1). Secure accesses here reach
 * the NS bank; NS-executor accesses fault. */
#define SIO_NONSEC_BASE 0xD0020000u

/* Peripherals - see individual headers (uart.h, spi.h, i2c.h, pwm.h) */

/* USB — see usb.h for full register definitions */

/* ========================================================================
 * Single-Core CPU State (Base)
 * ======================================================================== */

typedef struct {
    /* Memory */
    uint8_t flash[FLASH_SIZE_MAX];  /* Instruction & data flash (4MB for RP2350 compat) */
    uint8_t ram[RAM_SIZE];          /* On-chip SRAM */

    /* Registers */
    uint32_t r[16];                 /* R0-R15: R13=SP, R14=LR, R15=PC */
    uint32_t xpsr;                  /* Application Program Status Register */
    uint32_t vtor;                  /* Vector Table Offset Register */

    /* State & Debugging */
    uint32_t step_count;            /* Instruction counter */
    int debug_enabled;              /* Verbose CPU step output (-debug) */
    int debug_asm;                  /* Instruction-level tracing (-asm) */
    uint32_t current_irq;           /* Active interrupt number */
    uint32_t primask;               /* PRIMASK register (1=interrupts disabled) */
    uint32_t faultmask;             /* FAULTMASK register (1=all exceptions masked except NMI) */
    uint32_t control;               /* CONTROL register (SPSEL, nPRIV) */

    /* IT-block (If-Then) predication state, Thumb-2 (M33 mainly).
     * it_len == 0 when not inside an IT block. */
    uint8_t it_base;                /* Base condition code (4 bits) */
    uint8_t it_mask;                /* 4-bit mask field from the IT instruction */
    uint8_t it_pos;                 /* Index of next predicated instruction (0-based) */
    uint8_t it_len;                 /* Total predicated followers (1-4) */
    uint8_t it_suppress;            /* NZCV suppress: 16-bit insn in IT block
                                     * must not update flags (except CMP/CMN/
                                     * TST); set per-step in cpu_step, cleared
                                     * by exempt handlers. Transient. */
    uint32_t vfp_s[32];             /* VFP single-precision reg file (bits) */
    uint32_t vfp_fpscr;             /* FPSCR: NZCV/QC + DN/FZ/RMode + cumulative exception flags */
    /* MVE-Helium vector state (M33, integer subset): 8x128-bit Q regs
     * overlaid on the VFP S file (Q[n] = S[4n..4n+3], little-endian),
     * plus VPR (predication/mask, P0) and FPSCR.QC. Saved across
     * dual-core context switches like the VFP file. */
    uint32_t mve_vpr;               /* VPR: MASK01-23 + P0 NZCV ( Helium ) */
    uint64_t dcp_x, dcp_y, dcp_ef;  /* DCP double-coprocessor operand state */
    uint8_t dcp_from_int;           /* last int write was WXUC/WXIC (RDDS=Id) */
    uint8_t dcp_rmode;              /* 0=truncate (NTDC), 1=round (NRDC) */
    uint64_t dcp_wxms_lo;           /* WXMS-captured low 64 of a mul tail */
    uint8_t dcp_wxms_seen;          /* WXMS preceded the pending WXMO */
    uint8_t dcp_pending_valid;      /* WXMO tail result pending (RDDM reads it) */
    uint64_t dcp_pending;           /* reconstructed packed-double tail result */

    /* TrustZone state (M33): 1 = Non-secure world, mirrored to
     * SCB_ICSR.STTNS on read. Reset (and the default for all pre-TZ
     * firmware) is 0 = Secure, so enforcement is inert until firmware
     * itself enters NS via BXNS/BLXNS, exception return, or SG.
     * Appended at the end so savestate raw-layout loads of older
     * files keep every pre-existing field at its old offset. */
    uint32_t is_nonsecure;

    /* RP2350 DCP Non-secure instance state (CP5), mirroring the Secure
     * (CP4) fields above. Appended at the end (like is_nonsecure) so
     * savestate raw-layout loads keep every pre-existing field at its
     * old offset. */
    uint64_t dcp_ns_x, dcp_ns_y, dcp_ns_ef;
    uint8_t dcp_ns_from_int;           /* last int write was WXUC/WXIC */
    uint8_t dcp_ns_rmode;              /* 0=truncate (NTDC), 1=round (NRDC) */
    uint64_t dcp_ns_wxms_lo;           /* WXMS-captured low 64 of a mul tail */
    uint8_t dcp_ns_wxms_seen;          /* WXMS preceded the pending WXMO */
    uint8_t dcp_ns_pending_valid;      /* WXMO tail result pending */
    uint64_t dcp_ns_pending;           /* reconstructed packed-double tail result */

    /* Banked stack pointers (ARMv6-M/v7-M): cpu.r[13] is the *active*
     * SP (MSP in Handler mode or Thread+SPSEL=0, PSP in Thread+
     * SPSEL=1). sp_msp/sp_psp hold the inactive bank's value (and are
     * refreshed from r[13] every time a stack is switched away from),
     * so MRS/MSR MSP/PSP and exception entry/return can move between
     * the two stacks. Appended at the end for savestate compat. */
    uint32_t sp_msp;
    uint32_t sp_psp;
    /* BASEPRI (ARMv8-M, per core like PRIMASK): nonzero masks
     * configurable exceptions with priority >= basepri. Was a single
     * global (m33_basepri), which let one core's critical section
     * block the other core's IRQs (SliderMC SMP deadlock). */
    uint32_t basepri;

} cpu_state_t;

extern cpu_state_t cpu;

/* RP2350 mode flags and peripheral state */
extern int membus_rp2350_mode;
extern void *membus_rp2350_periph;
extern uint8_t *rp2350_sram_ptr;

/* ========================================================================
 * Dual-Core Configuration
 * ======================================================================== */

#define MAX_CORES               2       /* RP2040 hardware maximum */
#define NUM_CORES               2       /* Compile-time max (array sizing) */
#define CORE0                   0
#define CORE1                   1

/* Runtime-configurable active core count (default: MAX_CORES) */
extern int num_active_cores;

/* Per-core memory allocation (split shared RAM) */
#define CORE_RAM_SIZE           (RAM_SIZE / 2)
#define CORE0_RAM_START         0x20000000
#define CORE0_RAM_END           (CORE0_RAM_START + CORE_RAM_SIZE)
#define CORE1_RAM_START         CORE0_RAM_END
#define CORE1_RAM_END           (CORE1_RAM_START + CORE_RAM_SIZE)

/* Shared RAM for inter-processor communication */
#define SHARED_RAM_BASE         0x20040000
#define SHARED_RAM_SIZE         (64 * 1024)

/* Multicore FIFO configuration. Storage capacity only: the hardware
 * depth is 8 words on RP2040 and 4 words on RP2350 (datasheet §SIO
 * FIFOs) — use sio_fifo_depth() for the live depth. */
#define FIFO_DEPTH              32
#define SIO_FIFO_DEPTH_RP2040   8
#define SIO_FIFO_DEPTH_RP2350   4

/* Exception nesting depth limit */
#define MAX_EXCEPTION_DEPTH     8

/* Hardware spinlock configuration (RP2040) */
#define SPINLOCK_BASE           0xD0000100
#define SPINLOCK_SIZE           32
#define SPINLOCK_LOCKED         0x00000001
#define SPINLOCK_VALID          0x80000000

/* ========================================================================
 * Dual-Core CPU State (Extended)
 * ======================================================================== */

typedef struct {
    /* Per-core private RAM (flash is shared via cpu.flash) */
    uint8_t ram[CORE_RAM_SIZE];     /* Per-core private RAM */
    uint32_t r[16];                 /* R0-R15 */
    uint32_t xpsr;                  /* APSR */
    uint32_t vtor;                  /* Vector Table Offset */
    uint32_t step_count;            /* Instruction counter */
    int debug_enabled;
    int debug_asm;
    uint32_t current_irq;
    uint32_t primask;               /* PRIMASK register (1=interrupts disabled) */
    uint32_t faultmask;             /* FAULTMASK register (1=all exceptions masked except NMI) */
    uint32_t control;               /* CONTROL register (SPSEL, nPRIV) */

    /* IT-block predication state (see cpu_state_t) */
    uint8_t it_base;
    uint8_t it_mask;
    uint8_t it_pos;
    uint8_t it_len;

    /* Saved IT state across exception nesting (parallel to exception_stack) */
    uint32_t it_stack[MAX_EXCEPTION_DEPTH];

    /* Exception nesting (per-core) */
    uint32_t exception_stack[MAX_EXCEPTION_DEPTH];
    int exception_depth;

    /* Dual-core extensions */
    int core_id;                    /* 0 or 1 */
    int is_halted;                  /* Execution state */
    int is_wfi;                     /* Core sleeping (WFI/WFE), skip until interrupt */
    uint32_t exception_sp;          /* Saved SP for exception handling */
    int in_handler_mode;            /* True if currently in ISR */

    /* TrustZone per-core state (appended for savestate layout compat,
     * see cpu_state_t): current world + world saved across exception
     * nesting (parallel to exception_stack, restored on return). */
    uint32_t is_nonsecure;
    uint8_t tz_exc_ns[MAX_EXCEPTION_DEPTH];

    /* Extended coprocessor state (appended at the end, same savestate
     * compat rule as the fields above): VFP/MVE register file and the
     * RP2350 DCP operand state (Secure + Non-secure instances),
     * mirroring cpu_state_t. bind loads these into the global cpu,
     * unbind stores them back here; without per-core storage the
     * bind/unbind context switch discards every DCP/VFP write made
     * while bound (see cpu_bind_core_context in src/cpu.c). */
    uint32_t vfp_s[32];
    uint32_t vfp_fpscr;
    uint32_t mve_vpr;
    uint64_t dcp_x, dcp_y, dcp_ef;
    uint8_t dcp_from_int;
    uint8_t dcp_rmode;
    uint64_t dcp_wxms_lo;
    uint8_t dcp_wxms_seen;
    uint8_t dcp_pending_valid;
    uint64_t dcp_pending;
    uint64_t dcp_ns_x, dcp_ns_y, dcp_ns_ef;
    uint8_t dcp_ns_from_int;
    uint8_t dcp_ns_rmode;
    uint64_t dcp_ns_wxms_lo;
    uint8_t dcp_ns_wxms_seen;
    uint8_t dcp_ns_pending_valid;
    uint64_t dcp_ns_pending;

    /* Banked MSP/PSP (see cpu_state_t); swapped with the global cpu
     * by cpu_bind_core_context/cpu_step_core. */
    uint32_t sp_msp;
    uint32_t sp_psp;
    uint32_t basepri;

    /* WFE event register (ARMv6-M/7-M): set by SEV on every core;
     * consumed by the next WFE on that core (WFE then returns without
     * sleeping). Appended after basepri to preserve savestate offsets
     * of the fields above. */
    int wfe_event;

} cpu_state_dual_t;

extern cpu_state_dual_t cores[NUM_CORES];
extern uint32_t shared_ram[SHARED_RAM_SIZE / 4];
extern uint32_t spinlocks[SPINLOCK_SIZE];
/* Non-secure SIO bank spinlocks (datasheet §3.1.1: duplicated so NS
 * code cannot starve Secure code by holding Secure locks). */
extern uint32_t spinlocks_ns[SPINLOCK_SIZE];

/* ========================================================================
 * Multicore FIFO (MCP: Multicore Protocol)
 * ======================================================================== */

typedef struct {
    uint32_t messages[FIFO_DEPTH];  /* Circular buffer */
    uint32_t write_ptr;
    uint32_t read_ptr;
    uint32_t count;
} multicore_fifo_t;

extern multicore_fifo_t fifo[NUM_CORES];
/* Non-secure SIO bank FIFOs (datasheet §3.1.1/§3.1.5: physically
 * separate mailboxes + IRQ line 27 for the NS bank). */
extern multicore_fifo_t fifo_ns[NUM_CORES];

/* ARM exclusive monitor (LDREX/STREX/LDAEX) */
void arm_excl_set(int core, uint32_t addr);
int arm_excl_store(int core, uint32_t addr);
void arm_excl_clear(int core);
void arm_excl_observe_store(int core, uint32_t addr);

/* Hardware FIFO addresses (SIO, both chips, core-local view) */
#define SIO_FIFO_ST     0xD0000050
#define SIO_FIFO_WR     0xD0000054  /* Write access to this core's TX FIFO */
#define SIO_FIFO_RD     0xD0000058  /* Read access to this core's RX FIFO */

/* Modelled bootrom core1-launch return address ("dead quiet" hang).
 * Silicon RP2040/RP2350 bootroms launch core1 with `blx entry`, so LR
 * points at the low-power hang after the blx (`cpsid i; 1: wfi; b 1b`
 * on RP2350, `b _dead` on RP2040). Any core1 entry that returns normally
 * (SDK core1_wrapper -> user entry; MicroPython core1_entry_wrapper ->
 * thread entry) pops that LR as PC and must park here. The address is a
 * hole at the top of the modelled ROM (rom_image is zero there; cpu_step
 * intercepts it as a WFI park). sio_core1_bootrom_handle_fifo_write()
 * installs it as core1's initial LR. */
#define CORE1_BOOTROM_DEAD_PC   0x00003FF0u

/* ========================================================================
 * Memory Bus Configuration
 * ======================================================================== */

/* Set active RAM pointer for memory bus routing (eliminates per-step memcpy) */
void mem_set_ram_ptr(uint8_t *ram, uint32_t base, uint32_t size);
/* Fast halfword fetch from active RAM (1 if pc inside, else 0) */
int mem_fetch16_ram(uint32_t pc, uint16_t *out);
/* Top of executable RAM (follows the active RAM window) */
uint32_t mem_ram_top(void);

/* pc_updated flag: set by instruction handlers that modify PC */
extern int pc_updated;

/* Debug logging for unmapped peripheral accesses (-debug-mem flag) */
extern int mem_debug_unmapped;
extern int mem_busfault_enable;

/* ========================================================================
 * Memory Access Functions (Single-Core)
 * ======================================================================== */

void mem_write32(uint32_t addr, uint32_t val);
uint32_t mem_read32(uint32_t addr);

/* IO_QSPI / PADS_QSPI direct access (shared by ARM bus and RV bus; RV must
 * bypass the shared-bus translation whose RP2040 targets collide with
 * RP2350 PSM/RESETS natives). Offset is addr & 0xFFF. */
uint32_t io_qspi_read(uint32_t offset);
void io_qspi_write(uint32_t offset, uint32_t val);
uint32_t pads_qspi_read(uint32_t offset);
void pads_qspi_write(uint32_t offset, uint32_t val);

/* RP2350 mode flag: enables RP2350 SYSINFO, peripheral routing, 520KB SRAM */
extern int membus_rp2350_mode;
/* RP2350 peripheral state for M33 mode (set by main.c) — void* to avoid header dependency */
extern void *membus_rp2350_periph;
/* RP2350 SRAM pointer (520KB, set by main.c for M33 mode) */
extern uint8_t *rp2350_sram_ptr;

void mem_write16(uint32_t addr, uint16_t val);
uint16_t mem_read16(uint32_t addr);

void mem_write8(uint32_t addr, uint8_t val);
uint8_t mem_read8(uint32_t addr);

/* ========================================================================
 * Memory Access Functions (Dual-Core)
 * ======================================================================== */

uint32_t mem_read32_dual(int core_id, uint32_t addr);
void mem_write32_dual(int core_id, uint32_t addr, uint32_t val);

uint16_t mem_read16_dual(int core_id, uint32_t addr);
void mem_write16_dual(int core_id, uint32_t addr, uint16_t val);

uint8_t mem_read8_dual(int core_id, uint32_t addr);
void mem_write8_dual(int core_id, uint32_t addr, uint8_t val);

/* Context-aware memory access */
extern int cpu_active_core_id;
static inline int get_active_core(void) { return cpu_active_core_id; }
void set_active_core(int core_id);

/* ========================================================================
 * Instruction Execution
 * ======================================================================== */

void instr_cmp_imm8(uint16_t instr);
void instr_ldrb_reg_offset(uint16_t instr);

/* ========================================================================
 * CPU Control Functions (Single-Core)
 * ======================================================================== */

void cpu_init(void);
void cpu_step(void);
int cpu_is_halted(void);
void cpu_reset_from_flash(void);

/* IT-block predication state (set by instr_it, checked in cpu_step) */
void it_set_state(uint16_t instr);

void cpu_exception_entry(uint32_t vector_num);
void cpu_exception_return(uint32_t lr_value);
/* Banked MSP/PSP access (cpu.r[13] is the active SP): reads return
 * the banked value of the inactive stack; writes update the active
 * SP when that bank is active. cpu_sp_control_write implements MSR
 * CONTROL (bit0 nPRIV, bit1 SPSEL; SPSEL switches the active stack
 * in Thread mode). */
uint32_t cpu_sp_msp_read(void);
uint32_t cpu_sp_psp_read(void);
void cpu_sp_msp_write(uint32_t v);
void cpu_sp_psp_write(uint32_t v);
void cpu_sp_control_write(uint32_t v);
int cpu_sp_active_is_psp(void);

/* Decoded instruction cache */
void icache_init(void);
void icache_enable(int enable);
int icache_is_enabled(void);
void icache_invalidate_addr(uint32_t addr);
void icache_invalidate_range(uint32_t addr, uint32_t size);
void icache_invalidate_all(void);
void icache_report_stats(void);

/* JIT basic block cache */
void jit_init(void);
void jit_stats(uint64_t *execs, uint64_t *compiles, uint64_t *insns_saved, int *enabled);
void jit_fused_stats(uint64_t *execs, uint64_t *insns);
void jit_enable(int enable);
void jit_invalidate_addr(uint32_t addr);
void jit_invalidate_range(uint32_t addr, uint32_t size);
void jit_invalidate_all(void);
void jit_report_stats(void);

/* --expect-bkpt CI signal (state/API in harness.h, implemented in
 * src/harness.c): arm the expectation that the guest executes
 * BKPT #imm (Thumb 0xBE00|imm; 16-bit only, no 32-bit form). While
 * armed a match prints "[expect-bkpt] PASS ..." and sets the sticky
 * hit flag; the CLI then stops through the normal run-loop exit
 * path with code 0, or 2 if emulation ends first. These wrappers
 * arm without exit-on-hit for in-suite tests. */
void emulator_expect_bkpt(int32_t imm);   /* 0..255 arm, -1 disarm+clear */
int  emulator_expect_bkpt_matched(void);  /* 1 once matching BKPT executed */

/* ========================================================================
 * CPU Control Functions (Dual-Core)
 * ======================================================================== */

typedef struct {
    uint32_t r[16];
    uint32_t xpsr;
    uint32_t vtor;
    uint32_t step_count;
    int debug_enabled;
    int debug_asm;
    uint32_t current_irq;
    uint32_t primask;
    uint32_t faultmask;
    uint32_t control;
    uint32_t is_nonsecure;
    uint8_t it_base;
    uint8_t it_mask;
    uint8_t it_pos;
    uint8_t it_len;
    int active_core;
    uint32_t vfp_s[32];
    uint32_t vfp_fpscr;
    uint32_t mve_vpr;
    uint64_t dcp_x, dcp_y, dcp_ef;
    uint8_t dcp_from_int;
    uint8_t dcp_rmode;
    uint64_t dcp_wxms_lo;
    uint8_t dcp_wxms_seen;
    uint8_t dcp_pending_valid;
    uint64_t dcp_pending;
    /* DCP Non-secure instance (CP5), mirroring the fields above. */
    uint64_t dcp_ns_x, dcp_ns_y, dcp_ns_ef;
    uint8_t dcp_ns_from_int;
    uint8_t dcp_ns_rmode;
    uint64_t dcp_ns_wxms_lo;
    uint8_t dcp_ns_wxms_seen;
    uint8_t dcp_ns_pending_valid;
    uint64_t dcp_ns_pending;
    uint32_t sp_msp;
    uint32_t sp_psp;
    uint32_t basepri;
} cpu_bind_context_t;

/* Initialization */
void dual_core_init(void);

/* Per-core execution */
int cpu_bind_core_context(int core_id, cpu_bind_context_t *ctx);
void cpu_unbind_core_context(int core_id, const cpu_bind_context_t *ctx);
void cpu_step_core(int core_id);
void cpu_reset_core(int core_id);
int cpu_is_halted_core(int core_id);

/* Synchronized execution */
void dual_core_step(void);
/* dual_core_step with an instruction quantum per core per call
 * (one bind/unbind per quantum instead of per instruction).
 * Returns the guest cycles EXECUTED by the cores during the call
 * (timing_tick-accounted instruction cycles, excluding any WFI/WFE
 * fast-forward span): the cooperative main loop services the
 * cycle-paced peripherals (PIO/UART/USB) by exactly this many cycles
 * at the quantum boundary (e.g. pio_step_cycles(n)), mirroring the
 * RV32 batched loop, instead of once per call — once-per-call
 * stepping dilated those peripherals by the quantum factor. */
uint64_t dual_core_step_q(int quantum);

/* Host-poll hook run from dual_core_step's WFI/WFE fast-forward path
 * (cooperative mode only). Lets the owner service sockets/TAP during
 * long guest sleeps, when the main loop's step-count polls starve.
 * NULL = disabled (e.g. threaded mode polls from its main thread). */
extern void (*picoemu_ff_poll_hook)(void);

/* RP2350 redundancy coprocessor (RCP, CP7) state (src/thumb32.c).
 * Single instance per core shared by Secure/Non-secure worlds
 * (datasheet SS3.6.3); Non-secure accesses are masked/suppressed
 * per SS3.6.3.2 when NSACR.CP7 + CPACR_NS.CP7 permit them.
 * rcp_reset: chip power-on state (salt invalid on both cores).
 * rcp_bootrom_init: post-bootrom state the emulator boots guests
 * with (salt valid on both cores, deterministic value — the real
 * bootrom seeds from TRNG; canary values only need get/check
 * self-consistency inside one boot). */
extern uint8_t rcp_nmi_pending[2];
void rcp_reset(void);
void rcp_bootrom_init(void);
/* Extra cycles sampled by the last RCP instruction (0..127 for the
 * delayed non-*2 forms, 0 for *2/random_byte): cleared by cpu_step
 * before each Thumb-2 instruction and added to its cycle tick. */
extern uint32_t rcp_delay_cycles;
/* Cycles remaining on core c's RCP delay countdown (SS3.6.3.6
 * abandonment state; 0 = none/expired). */
uint32_t rcp_delay_remaining(int c);
/* Advance shared guest-cycle time by n cycles (timing_tick hook in
 * cpu.c; also ticks timers/SysTick). */
void timing_advance_cycles(uint32_t cycles);

/* ND address-resolution wait window (wall ms, monotonic; 0 = inactive).
 * Armed by cyw43.c when guest transmits an ICMPv6 Neighbor Solicitation;
 * while now is below it, dual_core_step freezes WFE fast-forward (host
 * polls still run) so guest ND timers can't outrun host-speed answers. */
extern uint64_t picoemu_nd_wait_until_ms;

/* Exception handling */
void cpu_exception_entry_dual(int core_id, uint32_t vector_num);
void cpu_exception_return_dual(int core_id, uint32_t lr_value);

/* SIO (Single-Cycle I/O) operations */
uint32_t sio_get_core_id(void);
void sio_set_core1_reset(int assert_reset);
void sio_set_core1_stall(int stall);
int sio_core1_bootrom_handle_fifo_write(uint32_t val);
void sio_bootrom_poll(void);
/* Live inter-core FIFO depth (8 on RP2040, 4 on RP2350). */
int sio_fifo_depth(void);
/* RP2350 chip variants: package/flash distinction guests can observe
 * via SYSINFO_PACKAGE_SEL, GPIO count and ADC channels. */
enum {
    CHIP_RP2040 = 0,
    CHIP_RP2350A = 1,   /* QFN-60, 30 user GPIO, external flash */
    CHIP_RP2350B = 2,   /* QFN-80, 48 GPIO, external flash */
    CHIP_RP2354A = 3,   /* QFN-60, 30 user GPIO, 2MB stacked flash */
    CHIP_RP2354B = 4    /* QFN-80, 48 GPIO, 2MB stacked flash */
};
extern int pico_chip_variant;
void pico_chip_set(int variant);
int pico_chip_get(void);
int pico_chip_is_a(void);       /* QFN-60 package (2350A/2354A) */
int pico_chip_has_flash(void);  /* 2354A/2354B stacked flash */
/* GPIO pin-space bound for PIO internal mapping: RP2040 mode 30;
 * RP2350 B 48; RP2350 A 38 (GPIO0-29 + QSPI pads 32-37). */
int pico_chip_gpio_count(void);
/* Pend the receiving core's SIO FIFO IRQ only (core-local line). */
void sio_signal_fifo_irq(int core);
/* Doorbell bits asserted on `core` (RP2350 SIO_DOORBELL_IN). */
uint32_t sio_doorbell_state(int core);
/* Advance a core's SIO cycle counter (divider compute window). */
void sio_advance_cycles(int core, uint32_t cycles);
/* Re-pend core-local SIO level IRQs (FIFO VLD/WOF/ROE, doorbell) on
 * `core` whose condition still holds; called after NVIC pending
 * clears (exception entry / ICPR) so level-triggered guests that
 * don't ack the source re-fire per datasheet. */
void sio_repend_level_irqs(int core);

/* Boot2 detection */
int cpu_has_boot2(void);
void cpu_set_boot2(int enable);

/* Debugging */
void dual_core_status(void);
void cpu_set_debug_core(int core_id, int enabled);

/* ========================================================================
 * Spinlock Operations (Hardware Synchronization)
 * ======================================================================== */

uint32_t spinlock_acquire(uint32_t lock_num);
void spinlock_release(uint32_t lock_num);
/* Non-secure bank spinlock twins (SIO_NONSEC_BASE / NS-bank accesses). */
uint32_t spinlock_ns_acquire(uint32_t lock_num);
void spinlock_ns_release(uint32_t lock_num);
/* Force the SIO bank for shared-bus accesses: -1 = by executor/address
 * (default), 0 = Secure bank, 1 = Non-secure bank. The RV32 shared-bus
 * bridge (rv_membus.c) pins this to the Secure bank around its
 * mem_read32/mem_write32 calls so RV accesses never leak ARM-core
 * world state (datasheet §3.1.1: RV Machine mode -> Secure bank). */
extern int sio_bank_override;
void sio_set_bank_override(int bank);

/* ========================================================================
 * Multicore FIFO Operations
 * ======================================================================== */

int fifo_is_empty(int core_id);
int fifo_is_full(int core_id);

uint32_t fifo_pop(int core_id);          /* Blocking read */
void fifo_push(int core_id, uint32_t val);  /* Write to other core */

int fifo_try_pop(int core_id, uint32_t *val);     /* Non-blocking read */
int fifo_try_push(int core_id, uint32_t val);     /* Non-blocking write */

/* Non-secure bank FIFO twins (signal IRQ 27 on push, not 25). */
int fifo_ns_is_empty(int core_id);
int fifo_ns_is_full(int core_id);
int fifo_ns_try_pop(int core_id, uint32_t *val);
int fifo_ns_try_push(int core_id, uint32_t val);
void sio_signal_fifo_ns_irq(int core);

/* ========================================================================
 * Firmware Loading
 * ======================================================================== */

/* UF2 family IDs */
#define UF2_FAMILY_RP2040       0xE48BFF56
#define UF2_FAMILY_RP2350_ARM   0xE48BFF59
#define UF2_FAMILY_RP2350_RV    0xE48BFF5A
#define UF2_FAMILY_RP2350_ABS   0xE48BFF57
#define UF2_FLAG_FAMILY_PRESENT 0x00002000

/* Detected firmware architecture (set by loaders) */
#define FW_ARCH_UNKNOWN  0
#define FW_ARCH_ARM_M0P  1  /* Cortex-M0+ (RP2040) */
#define FW_ARCH_ARM_M33  2  /* Cortex-M33 (RP2350 ARM) */
#define FW_ARCH_RV32     3  /* Hazard3 RISC-V (RP2350 RV) */

int load_uf2(const char *filename);
int load_elf(const char *filename);

/* Returns the architecture detected by the last load_uf2/load_elf call */
int loader_detected_arch(void);

/* SRAM-target ("RAM-only" / no-flash) UF2 state from the last
 * load_uf2 call. The RP2350 bootrom accepts UF2 blocks targeting
 * SRAM (REBOOT_TYPE_RAM_IMAGE): the loader writes them into the
 * RAM backing instead of flash. Counters are reset at the start
 * of every load_uf2. */
void loader_clear_ram_load_state(void); /* reset counters (elf.c calls) */
/* RAM-image blocks written (canonical-SRAM + XIP-SRAM windows). */
int loader_ram_block_count(void);
/* XIP-SRAM-window blocks written (subset of loader_ram_block_count). */
int loader_xip_block_count(void);
int loader_flash_block_count(void);     /* flash blocks written */
/* Lowest canonical SRAM address (0x20000000-based) written, or 0
 * when the last load wrote no canonical-SRAM block. */
uint32_t loader_ram_lowest_addr(void);
/* Lowest XIP-SRAM-window address written (arch window base as
 * targeted), or 0 when the last load wrote no XIP-SRAM block. */
uint32_t loader_xip_lowest_addr(void);
/* Bootrom RAM-launch entry address (pico-bootrom virtual_disk.c
 * lowest_addr preference: lowest canonical-SRAM block when present
 * — XIP-cache blocks never win over main RAM — else lowest
 * XIP-SRAM block; 0 when no RAM-image block was written). */
uint32_t loader_ram_entry_addr(void);
/* The 16KB XIP cache-as-SRAM backing (membus.c). RP2040 window
 * 0x15000000 and RP2350 window 0x13FFC000 offset into this one
 * buffer (only one arch window is live at a time); savestate
 * persists it as the XRAM section. */
uint8_t *membus_xip_sram(void);
/* Canonical SRAM backing the last load wrote to (rp2350_sram_ptr
 * when the RP2350 520KB window was used, else cpu.ram), or NULL
 * when the last load had no SRAM blocks. *size_out gets its size. */
uint8_t *loader_sram_backing(uint32_t *size_out);
/* Scan the RAM-image window (lowest_addr..SRAM end in the loader
 * backing) for a picobin IMAGE_DEF for want_riscv (-1/0/1 as in
 * picobin_scan_arch). Returns 1 and fills *out when a block was
 * found; 0 when the last load had no SRAM blocks or none parsed. */
int loader_ram_image_info(int want_riscv, void *out);
/* Resolve the ARM entry for a RAM-target image the way the bootrom
 * launches a RAM window: apply IMAGE_DEF LOAD_MAPs (RAM-window and
 * flash blocks) to sram[], then entry_pc/entry_sp from ENTRY_POINT
 * when present, else SP/PC from the vector table at the IMAGE_DEF
 * VECTOR_TABLE address or the window base (lowest_addr). Returns 1
 * and fills pc_out (thumb bit cleared), sp_out and vtor_out
 * (0 = keep caller's VTOR) on success; 0 when the last load was not
 * a RAM image or no entry could be resolved. */
int loader_apply_ram_image_arm_entry(uint8_t *sram, uint32_t sram_size,
                                     uint32_t *pc_out, uint32_t *sp_out,
                                     uint32_t *vtor_out);
uint32_t elf_entry_point_get(void);
void elf_entry_point_set(uint32_t v);

#endif /* EMULATOR_H */
