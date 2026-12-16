/*
 * Developer Tools for Pico-emu RP2040 Emulator
 *
 * Provides:
 * - ARM semihosting (BKPT #0xAB interception)
 * - Code coverage bitmap (executed PC tracking)
 * - Hotspot profiling (top-N PCs by execution count)
 * - Instruction trace (PC + opcode stream to file)
 * - Exit code hook (read firmware return code from RAM)
 * - Timeout enforcement (wall-clock execution limit)
 */

#ifndef DEVTOOLS_H
#define DEVTOOLS_H

#include <stdint.h>
#include <stdio.h>
#include "emulator.h"

/* ========================================================================
 * ARM Semihosting (BKPT #0xAB)
 *
 * Standard ARM semihosting interface — used by test frameworks (Unity,
 * CppUTest) and newlib's --specs=rdimon.specs to route I/O to the host.
 *
 * Convention: BKPT #0xAB with R0=operation, R1=parameter block pointer.
 * ======================================================================== */

#define SEMIHOST_SYS_OPEN           0x01
#define SEMIHOST_SYS_CLOSE          0x02
#define SEMIHOST_SYS_WRITEC         0x03
#define SEMIHOST_SYS_WRITE0         0x04
#define SEMIHOST_SYS_WRITE          0x05
#define SEMIHOST_SYS_READ           0x06
#define SEMIHOST_SYS_READC          0x07
#define SEMIHOST_SYS_SEEK           0x0A
#define SEMIHOST_SYS_FLEN           0x0C
#define SEMIHOST_SYS_ERRNO          0x13
#define SEMIHOST_SYS_EXIT           0x18
#define SEMIHOST_SYS_EXIT_EXTENDED  0x20
#define SEMIHOST_SYS_ELAPSED        0x30
#define SEMIHOST_SYS_TICKFREQ       0x31

extern int semihosting_enabled;
extern int semihost_exit_requested;
extern int semihost_exit_code;

void semihosting_init(void);

/* Handle a BKPT #0xAB instruction.  Returns 1 if handled, 0 if not semihosting. */
int semihosting_handle(void);

/* RISC-V semihosting: handle an EBREAK instruction via a0/a1 convention.
 * Returns 1 if handled, 0 if the ebreak should be treated as a real breakpoint.
 * 'cpu' is a pointer to rv_cpu_state_t (forward-declared as void* to avoid
 * circular header dependencies). */
int rv_semihosting_handle(void *cpu);

/* ========================================================================
 * Code Coverage
 *
 * Bitmap tracking which 16-bit-aligned addresses have been executed.
 * Covers full flash range (2MB = 1M halfwords = 128KB bitmap).
 * ======================================================================== */

extern int coverage_enabled;

void coverage_init(void);
void coverage_cleanup(void);

/* Record a PC execution (called from cpu_step hot path) */
static inline void coverage_record(uint32_t pc);

/* Dump coverage data to file */
void coverage_dump(const char *path);

/* Print summary statistics */
void coverage_report(void);

/* ========================================================================
 * Hotspot Profiling
 *
 * Per-PC execution counter using a hash map.  Reports top-N addresses
 * by execution count on exit.
 * ======================================================================== */

extern int hotspots_enabled;
extern int hotspots_top_n;

void hotspots_init(void);
void hotspots_cleanup(void);

/* Record a PC execution (called from cpu_step hot path) */
static inline void hotspots_record(uint32_t pc);

/* Print top-N hotspots to stderr */
void hotspots_report(void);

/* ========================================================================
 * Instruction Trace
 *
 * Streams (PC, opcode, cycles) tuples to a binary file for offline
 * analysis.  Format: 4 bytes PC, 2 bytes opcode, 2 bytes cycles.
 * ======================================================================== */

extern int trace_enabled;
extern FILE *trace_file;

void trace_init(const char *path);
void trace_cleanup(void);

/* Record one instruction (called from cpu_step) */
static inline void trace_record(uint32_t pc, uint16_t opcode, uint16_t cycles);

/* ========================================================================
 * Exit Code Hook
 *
 * On halt, read a uint32 from a user-specified RAM address and use it
 * as the process exit code.  Enables CI test result reporting.
 * ======================================================================== */

extern int exit_code_enabled;
extern uint32_t exit_code_addr;

/* ========================================================================
 * Timeout Enforcement
 *
 * Wall-clock timeout in seconds.  If the emulator hasn't halted by then,
 * it is forcefully stopped and returns exit code 124 (like GNU timeout).
 * ======================================================================== */

extern int timeout_seconds;
extern volatile int timeout_expired;

void timeout_start(int seconds);
void timeout_cancel(void);

/* ========================================================================
 * SYSCFG Peripheral (0x40004000)
 *
 * System configuration: processor config, debug control.
 * Mostly read-only on real hardware.
 * ======================================================================== */

#define SYSCFG_BASE     0x40004000
#define SYSCFG_SIZE     0x20

int  syscfg_match(uint32_t addr);
uint32_t syscfg_read(uint32_t offset);
void syscfg_write(uint32_t offset, uint32_t val);

/* ========================================================================
 * TBMAN Peripheral (0x4006C000)
 *
 * Testbench Manager: indicates whether running on real hardware or
 * simulation.  Returns PLATFORM=1 (simulation) for emulator.
 * ======================================================================== */

#define TBMAN_BASE      0x4006C000
#define TBMAN_SIZE      0x08

int  tbman_match(uint32_t addr);
uint32_t tbman_read(uint32_t offset);
void tbman_write(uint32_t offset, uint32_t val);

/* ========================================================================
 * Inline Implementations (must be in header for hot-path inlining)
 * ======================================================================== */

/* Coverage bitmap: 1 bit per halfword in flash (2MB/2 = 1M bits = 128KB) */
#define COVERAGE_FLASH_BITS (FLASH_SIZE / 2)
#define COVERAGE_BITMAP_BYTES ((COVERAGE_FLASH_BITS + 7) / 8)

extern uint8_t *coverage_bitmap;    /* Flash coverage */
extern uint8_t *coverage_ram_bitmap; /* RAM coverage (RAM_SIZE/2 bits) */

static inline void coverage_record(uint32_t pc) {
    if (!coverage_enabled) return;
    if (pc >= FLASH_BASE && pc < FLASH_BASE + FLASH_SIZE) {
        uint32_t idx = (pc - FLASH_BASE) >> 1;
        coverage_bitmap[idx >> 3] |= (1u << (idx & 7));
    } else if (pc >= RAM_BASE && pc < RAM_BASE + RAM_SIZE) {
        uint32_t idx = (pc - RAM_BASE) >> 1;
        coverage_ram_bitmap[idx >> 3] |= (1u << (idx & 7));
    }
}

/* Hotspot hash map: direct-mapped by (PC >> 1) & mask */
#define HOTSPOT_MAP_SIZE    (1 << 18)  /* 256K entries */
#define HOTSPOT_MAP_MASK    (HOTSPOT_MAP_SIZE - 1)

typedef struct {
    uint32_t pc;
    uint32_t count;
} hotspot_entry_t;

extern hotspot_entry_t *hotspot_map;

static inline void hotspots_record(uint32_t pc) {
    if (!hotspots_enabled) return;
    uint32_t idx = (pc >> 1) & HOTSPOT_MAP_MASK;
    hotspot_entry_t *e = &hotspot_map[idx];
    if (e->pc == pc) {
        e->count++;
    } else if (e->count == 0) {
        e->pc = pc;
        e->count = 1;
    } else {
        /* Collision: simple frequency-based eviction */
        e->count++;
        e->pc = pc;
    }
}

static inline void trace_record(uint32_t pc, uint16_t opcode, uint16_t cycles) {
    if (!trace_enabled || !trace_file) return;
    uint8_t rec[8];
    rec[0] = pc & 0xFF; rec[1] = (pc >> 8) & 0xFF;
    rec[2] = (pc >> 16) & 0xFF; rec[3] = (pc >> 24) & 0xFF;
    rec[4] = opcode & 0xFF; rec[5] = (opcode >> 8) & 0xFF;
    rec[6] = cycles & 0xFF; rec[7] = (cycles >> 8) & 0xFF;
    fwrite(rec, 1, 8, trace_file);
}

/* ========================================================================
 * ELF Symbol Table Loading
 *
 * Parses .symtab + .strtab from an ELF32 file to resolve addresses to
 * function names.  Used by hotspots, trace, callgraph, and crash reports.
 * ======================================================================== */

extern int symbols_loaded;

int  symbols_load(const char *elf_path);
void symbols_cleanup(void);
const char *symbols_lookup(uint32_t addr, uint32_t *offset_out);

/* ========================================================================
 * Scripted I/O
 *
 * Feeds timestamped UART/GPIO input from a text file:
 *   100ms: uart0 "hello\n"
 *   200ms: gpio25 1
 * ======================================================================== */

extern int script_enabled;

int  script_init(const char *path);
void script_poll(uint32_t elapsed_us);
void script_cleanup(void);

/* ========================================================================
 * Expected Output Matching
 *
 * Captures stdout and compares against a golden file on exit.
 * Exit 0 on match, exit 1 on diff.
 * ======================================================================== */

extern int expect_enabled;
extern char *expect_path;
extern char *expect_capture_buf;
extern size_t expect_capture_len;
extern size_t expect_capture_cap;

void expect_init(const char *path);
void expect_append(const char *data, size_t len);
int  expect_check(void);
void expect_cleanup(void);

/* ========================================================================
 * Memory Watch Log
 *
 * Logs every read/write to a specified address range to stderr.
 * Lightweight alternative to GDB watchpoints.
 * ======================================================================== */

#define MAX_WATCH_REGIONS 8

typedef struct {
    uint32_t addr;
    uint32_t len;
    int active;
} watch_region_t;

extern watch_region_t watch_regions[MAX_WATCH_REGIONS];
extern int watch_count;

int  watch_add(uint32_t addr, uint32_t len);
void watch_check_write(uint32_t addr, uint32_t val, int width);
void watch_check_read(uint32_t addr, uint32_t val, int width);

/* ========================================================================
 * Call Graph
 *
 * Tracks BL/BLX calls and POP-PC/BX-LR returns to build a caller→callee
 * graph with call counts.  Outputs DOT format.
 * ======================================================================== */

extern int callgraph_enabled;

void callgraph_init(void);
void callgraph_record_call(uint32_t caller_pc, uint32_t target_pc);
void callgraph_dump(const char *path);
void callgraph_cleanup(void);

/* ========================================================================
 * Stack Watermark
 *
 * Tracks SP high-water mark (lowest SP value) per core.
 * Reports stack depth on exit, warns if SP enters danger zone.
 * ======================================================================== */

extern int stack_check_enabled;
extern uint32_t stack_watermark[2]; /* Per-core lowest SP seen */

static inline void stack_check_record(int core, uint32_t sp) {
    if (!stack_check_enabled) return;
    if (sp < stack_watermark[core] && sp >= RAM_BASE) {
        stack_watermark[core] = sp;
    }
}

void stack_check_report(void);

/* ========================================================================
 * IRQ Latency Profiling
 *
 * Measures cycles from nvic_set_pending() to handler entry for each IRQ.
 * ======================================================================== */

#define IRQ_LATENCY_MAX_IRQS 32

typedef struct {
    uint64_t total_cycles;
    uint32_t count;
    uint32_t min_cycles;
    uint32_t max_cycles;
    uint64_t pend_cycle;  /* Cycle count when last pended */
} irq_latency_entry_t;

extern int irq_latency_enabled;
extern irq_latency_entry_t irq_latency[IRQ_LATENCY_MAX_IRQS];
extern uint64_t global_cycle_count;

void irq_latency_pend(uint32_t irq);
void irq_latency_enter(uint32_t irq);
void irq_latency_report(void);

/* ========================================================================
 * Bus Transaction Logging (UART/SPI/I2C)
 * ======================================================================== */

extern int log_uart_enabled;
extern int log_spi_enabled;
extern int log_i2c_enabled;

void bus_log_uart(int num, int is_tx, uint8_t byte);
void bus_log_spi(int num, int is_tx, uint8_t byte);
void bus_log_i2c(int num, int is_write, uint8_t addr, uint8_t byte);

/* ========================================================================
 * GPIO VCD Trace
 *
 * Records GPIO pin changes with cycle-accurate timestamps.
 * Output in Value Change Dump (VCD) format for GTKWave/PulseView.
 * ======================================================================== */

extern int gpio_trace_enabled;

void gpio_trace_init(const char *path);
void gpio_trace_record(uint8_t pin, uint8_t value);
void gpio_trace_cleanup(void);

/* ========================================================================
 * Fault Injection
 *
 * Simulate hardware faults at specified cycle counts:
 *   flash_bitflip:<cycle>:<addr>    Flip a bit in flash
 *   ram_corrupt:<cycle>:<addr>      Write garbage to RAM
 *   brownout:<cycle>                Trigger watchdog reboot
 * ======================================================================== */

#define MAX_FAULT_INJECTIONS 16

typedef enum {
    FAULT_FLASH_BITFLIP,
    FAULT_RAM_CORRUPT,
    FAULT_BROWNOUT,
} fault_type_t;

typedef struct {
    fault_type_t type;
    uint64_t trigger_cycle;
    uint32_t addr;
    int fired;
} fault_injection_t;

extern fault_injection_t fault_injections[MAX_FAULT_INJECTIONS];
extern int fault_count;

int  fault_add(const char *spec);
void fault_check(uint64_t cycle);

/* ========================================================================
 * Cycle Profiling
 *
 * Per-address cycle accounting — tracks total cycles consumed at each PC.
 * Combined with -symbols gives per-function timing.
 * ======================================================================== */

extern int profile_enabled;

void profile_init(void);
void profile_cleanup(void);

static inline void profile_record(uint32_t pc, uint32_t cycles);

void profile_dump(const char *path);
void profile_report(void);

/* Profile map: same structure as hotspots but tracking cycles */
typedef struct {
    uint32_t pc;
    uint32_t total_cycles;
    uint32_t count;
} profile_entry_t;

#define PROFILE_MAP_SIZE    (1 << 18)
#define PROFILE_MAP_MASK    (PROFILE_MAP_SIZE - 1)

extern profile_entry_t *profile_map;

static inline void profile_record(uint32_t pc, uint32_t cycles) {
    if (!profile_enabled) return;
    uint32_t idx = (pc >> 1) & PROFILE_MAP_MASK;
    profile_entry_t *e = &profile_map[idx];
    if (e->pc == pc) {
        e->total_cycles += cycles;
        e->count++;
    } else if (e->count == 0) {
        e->pc = pc;
        e->total_cycles = cycles;
        e->count = 1;
    } else {
        e->total_cycles += cycles;
        e->count++;
        e->pc = pc;
    }
}

/* ========================================================================
 * Memory Access Heatmap
 *
 * Tracks read/write frequency per 256-byte block of the address space.
 * Dumps as raw data for visualization.
 * ======================================================================== */

extern int mem_heatmap_enabled;

void mem_heatmap_init(void);
void mem_heatmap_cleanup(void);

static inline void mem_heatmap_record_read(uint32_t addr);
static inline void mem_heatmap_record_write(uint32_t addr);

void mem_heatmap_dump(const char *path);

/* Heatmap covers RAM region: RAM_SIZE / 256 = ~1K entries */
#define HEATMAP_BLOCK_SHIFT  8
#define HEATMAP_RAM_BLOCKS   (RAM_SIZE >> HEATMAP_BLOCK_SHIFT)

typedef struct {
    uint32_t reads;
    uint32_t writes;
} heatmap_entry_t;

extern heatmap_entry_t *heatmap_ram;

static inline void mem_heatmap_record_read(uint32_t addr) {
    if (!mem_heatmap_enabled) return;
    if (addr >= RAM_BASE && addr < RAM_BASE + RAM_SIZE) {
        uint32_t idx = (addr - RAM_BASE) >> HEATMAP_BLOCK_SHIFT;
        heatmap_ram[idx].reads++;
    }
}

static inline void mem_heatmap_record_write(uint32_t addr) {
    if (!mem_heatmap_enabled) return;
    if (addr >= RAM_BASE && addr < RAM_BASE + RAM_SIZE) {
        uint32_t idx = (addr - RAM_BASE) >> HEATMAP_BLOCK_SHIFT;
        heatmap_ram[idx].writes++;
    }
}

/* ========================================================================
 * RP2350-Specific Peripheral Stubs
 * ======================================================================== */

/* TRNG (True Random Number Generator) — Arm TrustZone RNG block.
 * Register map (from pico-sdk regs/trng.h, base 0x400F0000):
 *   0x100 IMR, 0x104 ISR, 0x108 ICR, 0x10C CONFIG, 0x110 VALID,
 *   0x114-0x128 EHR_DATA0-5 (192-bit entropy holding register),
 *   0x12C RND_SOURCE_ENABLE, 0x130 SAMPLE_CNT1, 0x134 AUTOCORR_STATISTIC,
 *   0x138 DEBUG_CONTROL, 0x140 SW_RESET, 0x1B4 DEBUG_EN, 0x1B8 BUSY,
 *   0x1BC RST_BITS_COUNTER, 0x1C0 VERSION.
 * Model: xorshift128+ stream; EHR_VALID/BUSY behave like silicon
 * (BUSY set until 192 bits collected, then EHR_VALID + optional IRQ 39). */
#define TRNG_BASE   0x400F0000
#define TRNG_SIZE   0x200
#define TRNG_RNG_IMR     0x100
#define TRNG_RNG_ISR     0x104
#define TRNG_RNG_ICR     0x108
#define TRNG_TRNG_CONFIG 0x10C
#define TRNG_TRNG_VALID  0x110
#define TRNG_EHR_DATA0   0x114
#define TRNG_RND_SRC_EN  0x12C
#define TRNG_SAMPLE_CNT1 0x130
#define TRNG_TRNG_BUSY   0x1B8
#define TRNG_RNG_VERSION 0x1C0
#define TRNG_ISR_EHR_VALID (1u << 3)
int  trng_match(uint32_t addr);
uint32_t trng_read(uint32_t offset);
void trng_write(uint32_t offset, uint32_t val);
void trng_init(void);

/* SHA-256 accelerator (base 0x400F8000), RP2350 datasheet §SHA-256 /
 * SDK hardware/regs/sha256.h (CSR reset value 0x00001206):
 *   0x00 CSR: START[0] SC (write 1 = new hash; reads 0),
 *            WDATA_RDY[1] RO, SUM_VLD[2] RO,
 *            ERR_WDATA_NOT_RDY[4] WC (write 1 to clear),
 *            DMA_SIZE[9:8] RW (0=byte, 1=half, 2=word; DREQ pacing),
 *            BSWAP[12] RW (byte-swap committed words; reset 1),
 *   0x04 WDATA (16 message words, then digest runs; byte/halfword
 *            writes assemble little-endian into words),
 *   0x08-0x24 SUM0-7 (digest words, valid when SUM_VLD).
 * Model: real SHA-256 over each 512-bit block (host computed); digest
 * accumulates across blocks until START re-initialises (silicon behavior
 * for multi-block messages via repeated WDATA writes). The 57-cycle
 * WDATA_RDY-low busy window after a block is not modelled (completion
 * is instantaneous), so RDY/SUM_VLD rise together. */
#define SHA256_BASE 0x400F8000
#define SHA256_SIZE 0x28
#define SHA256_CSR       0x00
#define SHA256_WDATA     0x04
#define SHA256_SUM0      0x08
#define SHA256_CSR_START     (1u << 0)
#define SHA256_CSR_WDATA_RDY (1u << 1)
#define SHA256_CSR_SUM_VLD   (1u << 2)
#define SHA256_CSR_ERR_WDATA_NOT_RDY (1u << 4)
#define SHA256_CSR_DMA_SIZE_MASK (3u << 8)
#define SHA256_CSR_BSWAP     (1u << 12)
#define SHA256_CSR_RESET_VALUE 0x1206u
int  sha256_match(uint32_t addr);
uint32_t sha256_read(uint32_t offset);
void sha256_write(uint32_t offset, uint32_t val);
void sha256_wdata_write_sub(uint32_t val, int nbytes);
void sha256_init(void);

/* OTP (One-Time Programmable): erased 0xFF, write-once (AND) bits. */
#define OTP_BASE    0x40120000
#define OTP_SIZE    0x200
int  otp_match(uint32_t addr);
uint32_t otp_read(uint32_t offset);
void otp_write(uint32_t offset, uint32_t val);
void otp_program_word(uint32_t offset, uint32_t val);
void otp_set_unique_id(const uint8_t id8[8]);
void otp_reset(void);
int  stubwin_match(uint32_t addr);
uint32_t stubwin_read(uint32_t addr);
void stubwin_write(uint32_t addr, uint32_t val);
/* CoreSight SoC window (0x40140000) + trace FIFO (0x50700000) models
 * live behind stubwin_match/read/write; ETM + per-core CTI live at
 * core-private 0xE0041000/0xE0042000 behind etm_match/read/write. */
void coresight_init(void);
int  etm_match(uint32_t addr);
uint32_t etm_read(uint32_t addr);
void etm_write(uint32_t addr, uint32_t val);
/* Trace-FIFO producer hook + test level readout. */
void coresight_trace_push_word(uint32_t w);
uint32_t coresight_trace_fifo_level(void);

/* ETMv4 instruction-trace generation (devtools.c). Packets are emitted
 * into the trace FIFO at 0x50700000 when a core's TRCPRGCTLR.EN is set.
 * etm_trace_active is the single zero-cost gate consulted on the M33
 * retirement path in cpu.c (1 = at least one core tracing); the
 * observe_* calls below are only taken when it is set.
 * etm_exc_seq is bumped by the exception entry/return observers so
 * cpu_step can suppress a duplicate branch observation for an
 * instruction that was taken over by an exception (SVC, fault entry,
 * EXC_RETURN via BX/POP LR, tail-chaining). */
extern int etm_trace_active;
extern uint32_t etm_exc_seq;
void etm_observe_retire(int core, uint32_t pc, uint32_t next_pc,
                        uint32_t cycles, uint16_t instr, int is32,
                        uint16_t instr2, int predicated_off);
void etm_observe_exception_entry(int core, uint32_t vector_num,
                                 uint32_t return_pc, uint32_t handler_pc);
void etm_observe_exception_return(int core, uint32_t return_pc);
/* Context packet on a traced-context change (RV32 privilege mapped
 * to EL; see the encoder comment in devtools.c). Emits only when
 * the EL value differs from the last traced one for that core. */
void etm_observe_context_change(int core, uint32_t el);
/* M33 Thread(EL0)<->Handler(EL3) EL context element, called from
 * cpu.c before the exception entry/return observes (IHI0064
 * Table 5-8 Armv8-M column). Same P=1 C=0 V=0 encoding; tracked
 * separately from the RV32 privilege state above. */
void etm_observe_arm_el(int core, uint32_t el);
/* RV32 (Hazard3) retirement observer, used by rv_cpu.c: branches are
 * classified by the caller (cond_branch=1 for BEQ/BNE/... and
 * C.BEQZ/C.BNEZ), taken discontinuities broadcast an Address
 * element (Short/Exact/Long encoding, as on the M33 path) + Atom E,
 * not-taken conditional branches emit Atom N. Trap entry
 * (ECALL/IRQ/fault) is packetised inside rv_trap_enter as an
 * Exception packet and MRET inside rv_trap_return as an Exception
 * Return packet, with the documented TYPE mapping there.
 * etm_observe_rv_retire_ex additionally takes the branch kind
 * (0=other, 1=conditional, 2=direct unconditional JAL/C.J,
 * 3=indirect JALR/C.JR) so the TRCCONFIGR.BB=0 profile can omit
 * address packets for direct taken branches and compress indirect
 * targets (Short/Exact/Long); etm_observe_rv_retire is the legacy
 * wrapper (cond -> 1, other -> 3). See the ETMv4 encoder comment
 * in devtools.c for the BB/Atom-F2/periodic/funnel subset. */
void etm_observe_rv_retire(int core, uint32_t pc, uint32_t next_pc,
                           uint32_t cycles, int size, int cond_branch);
void etm_observe_rv_retire_ex(int core, uint32_t pc, uint32_t next_pc,
                              uint32_t cycles, int size, int kind);
/* WFI fast-forward wake (dual_core_step): the cycle counter stops in
 * low-power, so on wake a Cycle Count F1 U=1 (unknown) packet is
 * emitted instead of the silently-dropped accumulated count. */
void etm_observe_idle_wake(int core);
/* Stall-on-FIFO-full (TRCSTALLCTLR.ISTALL): returns 1 when the calling
 * core must not retire the next instruction yet (tested at the top of
 * cpu_step / rv_cpu_step wrapper). etm_core_enabled reports whether
 * the per-core TRCPRGCTLR.EN bit is set. */
int etm_should_stall(int core);
int etm_core_enabled(int core);
/* Minimal DWT window (0xE0001000, ARM cores only): COMPn/MASKn/
 * FUNCTIONn storage for the four RP2350 comparators -- the state
 * feeding the ETM PE comparator inputs / single-shot resource and
 * the ACTION=0b10 DWT->ITM Match packets (see devtools.c).
 * Performance counters and watchpoint debug events are not
 * modelled. Routed in membus.c only (Hazard3 has no DWT). */
int dwt_match(uint32_t addr);
uint32_t dwt_read(uint32_t addr);
void dwt_write(uint32_t addr, uint32_t val);
/* DWT->ITM trace armed flag (any core): membus entry hooks and the
 * cpu.c JIT bypass gate on it so the untraced hot path pays one
 * predictable branch (same pattern as the ETM retire hooks). */
extern int dwt_itm_any_armed;
/* Data-address DWT comparator observe, called from the membus
 * read/write entry hooks with the accessing instruction's PC
 * (cpu.r[15] sampled at the membus entry) and the transferred
 * value (write value at entry; read value sampled by the read
 * wrappers after the access): emits ITM Data Trace Match packets
 * for ACTION=0b10 and PC Value / Data Value packets for
 * ACTION=0b11 (Armv8-M ARM F1.2.1-F1.2.4; see devtools.c). */
void dwt_observe_data_access(int core, uint32_t addr, uint32_t size,
                             int is_write, uint32_t pc, uint32_t value);
/* Minimal ITM window (0xE0000000, ARM cores only; RP2350 silicon
 * implements an ITM per M33 core — pico-sdk m33.h M33_ITM_*):
 * STIM0-31 stimulus packets into the trace FIFO, TER0/TPR/TCR/
 * ITCTRL storage, ID readbacks. Routed in membus.c (32-bit path
 * plus size-carrying subword paths). See devtools.c for the exact
 * subset (no SYNCENA/TSENA packet generation, no DEMCR gating). */
int itm_match(uint32_t addr);
uint32_t itm_read(uint32_t addr);
void itm_write(uint32_t addr, uint32_t val, int size);

/* ACCESSCTRL (RP2350, base 0x40060000) — M33 TrustZone peripheral gate.
 * Register map + reset values follow pico-sdk hardware/regs/accessctrl.h
 * (datasheet §ACCESSCTRL). Each endpoint register (low byte):
 *   bit0 NSU, bit1 NSP, bit2 SU, bit3 SP,
 *   bit4 CORE0_en, bit5 CORE1_en, bit6 DMA_en, bit7 DBG_en.
 * Defaults: ROM/XIP_MAIN/SRAMn/SYSINFO = 0xFF (open); most APB/AHB
 * peripherals = 0xFC (Secure-only: SP|SU set, NSP|NSU clear);
 * CLOCKS/XOSC/PLL/TICKS/WATCHDOG/PSM/POWMAN/TRNG/SYSCFG/XIP_CTRL/QMI/
 * CORESIGHT = 0xB8, SHA256/XIP_AUX = 0xF8.
 * Violation behaviour (assumption, see devtools.c): a Non-secure core
 * access that fails the check is suppressed (read 0 / write ignored)
 * and raises a SecureFault via the membus TZ gate. */
#define ACCESSCTRL_BASE_AC        0x40060000u
#define ACCESSCTRL_LOCK_OFF       0x00u
#define ACCESSCTRL_FORCE_NS_OFF   0x04u
#define ACCESSCTRL_CFGRESET_OFF   0x08u
#define ACCESSCTRL_GPIO_NSMASK0_OFF 0x0Cu
#define ACCESSCTRL_GPIO_NSMASK1_OFF 0x10u
#define ACCESSCTRL_ROM_OFF        0x14u
#define ACCESSCTRL_XIP_MAIN_OFF   0x18u
#define ACCESSCTRL_SRAM0_OFF      0x1Cu   /* SRAMn: +4 each, n=0..9 */
#define ACCESSCTRL_DMA_OFF        0x44u
#define ACCESSCTRL_USB_OFF        0x48u
#define ACCESSCTRL_PIO0_OFF       0x4Cu
#define ACCESSCTRL_PIO1_OFF       0x50u
#define ACCESSCTRL_PIO2_OFF       0x54u
#define ACCESSCTRL_SYSINFO_OFF    0x60u
#define ACCESSCTRL_RESETS_OFF     0x64u
#define ACCESSCTRL_IOBANK0_OFF    0x68u
#define ACCESSCTRL_BUSCTRL_OFF    0x78u
#define ACCESSCTRL_ADC_OFF        0x7Cu
#define ACCESSCTRL_I2C0_OFF       0x84u
#define ACCESSCTRL_I2C1_OFF       0x88u
#define ACCESSCTRL_PWM_OFF        0x8Cu
#define ACCESSCTRL_SPI0_OFF       0x90u
#define ACCESSCTRL_SPI1_OFF       0x94u
#define ACCESSCTRL_TIMER0_OFF     0x98u
#define ACCESSCTRL_TIMER1_OFF     0x9Cu
#define ACCESSCTRL_UART0_OFF      0xA0u
#define ACCESSCTRL_UART1_OFF      0xA4u
#define ACCESSCTRL_CLOCKS_OFF     0xC0u
#define ACCESSCTRL_WATCHDOG_OFF   0xD8u
#define AC_NSU  (1u << 0)
#define AC_NSP  (1u << 1)
#define AC_SU   (1u << 2)
#define AC_SP   (1u << 3)
#define AC_CORE0_EN (1u << 4)
#define AC_CORE1_EN (1u << 5)
void accessctrl_reset(void);
int  accessctrl_match(uint32_t addr);
uint32_t accessctrl_read32(uint32_t offset);   /* offset in [0,0x100), aliases stripped by caller */
void accessctrl_write32(uint32_t offset, uint32_t val);
int  accessctrl_blocked(uint32_t addr);        /* 1 = NS core access denied by an endpoint reg */
int  accessctrl_endpoint_offset(uint32_t addr); /* ACCESSCTRL reg offset for addr, or -1 */
int  accessctrl_force_core1_ns(void);          /* FORCE_CORE_NS.CORE1 */

/* HSTX (High-Speed TX for DVI, ctrl base 0x400C0000, fifo 0x50600000):
 *   CTRL: CSR (CLKDIV[31:28] CLKPHASE[27:24] N_SHIFTS[20:16]
 *     SHIFT[12:8] COUPLED_SEL[6:5] COUPLED_MODE[4] EXPAND_EN[1] EN[0]),
 *     BIT0-7 output maps, EXPAND_SHIFT (encoded + raw shifters),
 *     EXPAND_TMDS (per-lane NBITS/ROT).
 *   FIFO: STAT (WOF[10] WC, EMPTY[9] RO, FULL[8] RO, LEVEL[7:0]),
 *     FIFO word push (8-deep).
 * Model: functional serializer — CSR/BITx/EXPAND regs read back, FIFO
 * accepts 8 words (FULL/WOF per silicon), EXPAND_EN routes data through
 * shift+TMDS encode into an output shift log; serial output bytes are
 * observable via hstx_pop_tx() (devtools/test hook). */
#define HSTX_BASE   0x400C0000
#define HSTX_SIZE   0x30
#define HSTX_FIFO_BASE 0x50600000
#define HSTX_FIFO_SIZE 0x08
#define HSTX_CSR_OFF      0x00
#define HSTX_BIT_OFF(n)   (0x04 + 4u * (n))
#define HSTX_EXPAND_SHIFT_OFF 0x24
#define HSTX_EXPAND_TMDS_OFF  0x28
#define HSTX_CSR_EN        (1u << 0)
#define HSTX_CSR_EXPAND_EN (1u << 1)
#define HSTX_FIFO_STAT_OFF 0x00
#define HSTX_FIFO_FIFO_OFF 0x04
#define HSTX_FIFO_STAT_WOF   (1u << 10)
#define HSTX_FIFO_STAT_EMPTY (1u << 9)
#define HSTX_FIFO_STAT_FULL  (1u << 8)
#define HSTX_FIFO_DEPTH      8
int  hstx_match(uint32_t addr);
uint32_t hstx_read(uint32_t offset);
void hstx_write(uint32_t offset, uint32_t val);
void hstx_init(void);
/* Test hook: pop one serialized output byte (0 = empty). */
int hstx_pop_tx(void);
uint32_t hstx_tx_level(void);
/* FIFO-block accessors (base 0x50600000). */
uint32_t hstx_fifo_read(uint32_t offset);
void hstx_fifo_write(uint32_t offset, uint32_t val);

/* TICKS — tick generator stub */
#define TICKS_BASE  0x40108000
#define TICKS_SIZE  0x20
int  ticks_match(uint32_t addr);
uint32_t ticks_read(uint32_t offset);
void ticks_write(uint32_t offset, uint32_t val);

/* ========================================================================
 * VREG_AND_CHIP_RESET Peripheral (0x40064000)
 *
 * RP2040 voltage regulator and chip reset control.
 * Registers:
 *   0x00 VREG       - Voltage regulator control (EN, VSEL, ROK)
 *   0x04 BOD        - Brown-out detection control (EN, VSEL)
 *   0x08 CHIP_RESET - Chip reset reason flags (had_por, had_run, had_psm)
 * ======================================================================== */

#define VREG_BASE       0x40064000
#define VREG_SIZE       0x0C

int  vreg_match(uint32_t addr);
uint32_t vreg_read(uint32_t offset);
void vreg_write(uint32_t offset, uint32_t val);

#endif /* DEVTOOLS_H */
