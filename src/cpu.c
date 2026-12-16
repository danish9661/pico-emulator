/*
 * RP2040 Emulator CPU Engine (Unified Single & Dual-Core)
 *
 * Consolidated implementation providing:
 * - Single-core CPU execution (cpu_step) with O(1) dispatch table
 * - Dual-core CPU execution with zero-copy context switching
 * - Exception handling for both cores
 * - PRIMASK-aware interrupt delivery
 */

#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <time.h>
#include "emulator.h"
#include "instructions.h"
#include "thumb32.h"
#include "timer.h"
#include "nvic.h"
#include "rom.h"
#include "rtc.h"
#include "corepool.h"
#include "devtools.h"
#include "rp2350_rv/rp2350_periph.h"
#include "qspidev.h"
#include "rp2350_rv/rp2350_memmap.h"
#include "harness.h"
#include "dma.h"

/* ========================================================================
 * Single-Core Global State
 * ======================================================================== */

cpu_state_t cpu = {0};
int pc_updated = 0;

/* ========================================================================
 * Cycle-Accurate Timing
 * ======================================================================== */

timing_config_t timing_config = {
    .cycles_per_us = 1,         /* Default: 1 cycle = 1 µs (fast-forward) */
    .cycle_accumulator = 0,
};

void timing_set_clock_mhz(uint32_t mhz) {
    if (mhz == 0) mhz = 1;
    timing_config.cycles_per_us = mhz;
    timing_config.cycle_accumulator = 0;
}

/*
 * ARMv6-M (Cortex-M0+) instruction cycle costs.
 * Reference: ARM DDI 0484C, Cortex-M0+ Technical Reference Manual, Table 3-1.
 *
 * Most data processing: 1 cycle
 * Branch (taken): 2 cycles (pipeline refill)
 * Branch (not taken): 1 cycle
 * LDR/STR: 2 cycles
 * LDR Rd, [PC, #]: 2 cycles
 * LDR/STR register-offset: 2 cycles
 * PUSH/POP: 1 + N (N = register count)
 * LDMIA/STMIA: 1 + N
 * BX/BLX: 3 cycles
 * BL (32-bit): 4 cycles
 * MUL: 1 cycle (M0+ has single-cycle multiplier)
 * MSR/MRS: 4 cycles
 * DSB/DMB/ISB: 3 cycles
 */
/*
 * Timing lookup table: base cycle cost per top8 value.
 * Special values: 0 = needs dynamic computation (PUSH/POP/LDM/STM/Bcond).
 * Initialized by timing_init_lut().
 */
static uint8_t timing_lut[256];
static int timing_lut_initialized = 0;

static void timing_init_lut(void) {
    /* Default: 1 cycle */
    memset(timing_lut, 1, sizeof(timing_lut));

    /* BX/BLX register (0x47): 3 cycles */
    timing_lut[0x47] = 3;

    /* Load/store: 2 cycles (0x48-0x9F) */
    for (int i = 0x48; i <= 0x9F; i++) timing_lut[i] = 2;

    /* PUSH/POP: dynamic (0 = compute) */
    timing_lut[0xB4] = 0; timing_lut[0xB5] = 0;
    timing_lut[0xBC] = 0; timing_lut[0xBD] = 0;

    /* STMIA/LDMIA: dynamic */
    for (int i = 0xC0; i <= 0xCF; i++) timing_lut[i] = 0;

    /* Conditional branch: dynamic (depends on taken/not-taken) */
    for (int i = 0xD0; i <= 0xDD; i++) timing_lut[i] = 0;

    /* Unconditional branch: 2 cycles */
    for (int i = 0xE0; i <= 0xE7; i++) timing_lut[i] = 2;

    timing_lut_initialized = 1;
}

uint32_t timing_instruction_cycles(uint16_t instr, int branch_taken) {
    uint8_t top8 = instr >> 8;
    uint8_t base = timing_lut[top8];

    if (__builtin_expect(base != 0, 1)) return base;

    /* Dynamic cases */
    if (top8 == 0xB4 || top8 == 0xB5) {
        /* PUSH: 1 + N */
        return 1 + (uint32_t)__builtin_popcount(instr & 0xFF) + ((instr >> 8) & 1);
    }
    if (top8 == 0xBC || top8 == 0xBD) {
        /* POP: 1 + N (+ 1 if popping PC) */
        int n = __builtin_popcount(instr & 0xFF) + ((instr >> 8) & 1);
        if (instr & 0x100) n++;
        return 1 + (uint32_t)n;
    }
    if (top8 >= 0xC0 && top8 <= 0xCF) {
        /* STMIA/LDMIA: 1 + N */
        return 1 + (uint32_t)__builtin_popcount(instr & 0xFF);
    }
    if (top8 >= 0xD0 && top8 <= 0xDD) {
        /* Conditional branch: 1 not taken, 2 taken */
        return branch_taken ? 2 : 1;
    }

    return 1;
}

uint32_t timing_instruction_cycles_32(uint16_t upper, uint16_t lower) {
    /* BL: 4 cycles */
    if ((upper & 0xF800) == 0xF000 && (lower & 0xD000) == 0xD000)
        return 4;

    /* MSR: 4 cycles */
    if ((upper & 0xFFF0) == 0xF380 && (lower & 0xFF00) == 0x8800)
        return 4;

    /* MRS: 4 cycles */
    if ((upper & 0xFFFF) == 0xF3EF && (lower & 0xF000) == 0x8000)
        return 4;

    /* DSB/DMB/ISB: 3 cycles */
    if ((upper & 0xFFFF) == 0xF3BF && (lower & 0xFF00) == 0x8F00)
        return 3;

    return 2;  /* Default for unknown 32-bit */
}

/* ========================================================================
 * Instruction Dispatch Table
 *
 * 256-entry table indexed by bits [15:8] of 16-bit Thumb instruction.
 * Secondary dispatchers handle entries where multiple instructions
 * share the same top byte.
 * ======================================================================== */

typedef void (*thumb_handler_t)(uint16_t);
static thumb_handler_t dispatch_table[256];
static int dispatch_initialized = 0;

/* Forward declaration for timing (defined after dual-core section) */
static void timing_tick(uint32_t cycles);

static inline uint16_t cpu_fetch16_fast(uint32_t pc) {
    if (pc < ROM_SIZE - 1) {
        uint16_t val;
        memcpy(&val, &rom_image[pc], 2);
        return val;
    }

    if (pc >= FLASH_BASE && pc + 1 < FLASH_BASE + qdev_flash_window_size()) {
        uint16_t val;
        memcpy(&val, &cpu.flash[pc - FLASH_BASE], 2);
        return val;
    }

    /* Active RAM window (520KB SRAM in RP2350/M33 mode). Must go through
     * the active pointer — cpu.ram holds stale zeros in M33 mode. */
    {
        uint16_t val;
        if (mem_fetch16_ram(pc, &val))
            return val;
    }

    return mem_read16(pc);
}

/* ========================================================================
 * Decoded Instruction Cache
 *
 * Direct-mapped cache that stores decoded handler pointers for 16-bit Thumb
 * instructions. Avoids mem_read16 + dispatch_table lookup on cache hits.
 * Indexed by (pc >> 1) & (ICACHE_SIZE - 1). Invalidated on RAM writes.
 * ======================================================================== */

#define ICACHE_SIZE     65536  /* 64K entries, power of 2 */
#define ICACHE_MASK     (ICACHE_SIZE - 1)
#define ICACHE_TAG_EMPTY 0xFFFFFFFF

typedef struct {
    uint32_t pc;            /* Full PC (tag + index) */
    uint16_t instr;         /* Raw 16-bit instruction */
    thumb_handler_t handler; /* Decoded handler */
} icache_entry_t;

static icache_entry_t icache[ICACHE_SIZE];
static int icache_enabled = 0;
static uint64_t icache_hits = 0;
static uint64_t icache_misses = 0;

void icache_init(void) {
    for (int i = 0; i < ICACHE_SIZE; i++) {
        icache[i].pc = ICACHE_TAG_EMPTY;
    }
    icache_hits = 0;
    icache_misses = 0;
    icache_enabled = 1;
}

void icache_enable(int enable) {
    icache_enabled = enable ? 1 : 0;
}

int icache_is_enabled(void) {
    return icache_enabled;
}

void icache_invalidate_addr(uint32_t addr) {
    if (!icache_enabled) return;
    uint32_t idx = (addr >> 1) & ICACHE_MASK;
    icache[idx].pc = ICACHE_TAG_EMPTY;
    /* Also invalidate the adjacent entry (instruction could straddle) */
    icache[(idx + 1) & ICACHE_MASK].pc = ICACHE_TAG_EMPTY;
}

void icache_invalidate_range(uint32_t addr, uint32_t size) {
    if (!icache_enabled) return;
    for (uint32_t a = addr; a < addr + size; a += 2) {
        uint32_t idx = (a >> 1) & ICACHE_MASK;
        icache[idx].pc = ICACHE_TAG_EMPTY;
    }
}

void icache_invalidate_all(void) {
    for (int i = 0; i < ICACHE_SIZE; i++) {
        icache[i].pc = ICACHE_TAG_EMPTY;
    }
}

/* ========================================================================
 * JIT Basic Block Cache
 *
 * Caches sequences of consecutive 16-bit Thumb instructions as "blocks"
 * that can be executed in a tight loop without per-instruction overhead
 * (no PC bounds check, no interrupt check, no dispatch lookup).
 *
 * Blocks terminate at branches, 32-bit instructions, or max length.
 * Only flash/ROM code is compiled (immutable, no invalidation needed
 * unless self-modifying code writes to RAM and jumps there).
 *
 * Interrupt checks happen at block boundaries. Latency bound:
 * a straight-line block is at most JIT_BLOCK_MAX_INSN (256) insns,
 * each costing at most 11 cycles in the timing model (POP with 9
 * registers + PC: 1 + 9 + 1) => <= 2816 cycles before the next
 * interrupt check. Fused loops (below) are capped at
 * JIT_FUSED_MAX_ITERS iterations per execution, <= 12 cycles/iter
 * worst case (kind-4 check+body) => <= 3072 cycles. At the RP2040
 * default 125 MHz both bounds are < 25 us of guest time.
 * ======================================================================== */

#define JIT_BLOCK_MAX_INSN   256
#define JIT_CACHE_BLOCKS     16384
#define JIT_CACHE_BMASK      (JIT_CACHE_BLOCKS - 1)

typedef struct {
    uint32_t start_pc;                       /* Block start address (tag) */
    uint16_t instrs[JIT_BLOCK_MAX_INSN];     /* Pre-fetched instructions */
    uint8_t  cycles[JIT_BLOCK_MAX_INSN];     /* Precomputed cycle cost (0 = dynamic, compute at exec) */
    uint16_t length;                         /* Number of instructions in block */
    uint32_t total_cycles;                   /* Sum of timing_instruction_cycles(insn,0) over block */
    uint8_t  last_taken_extra;               /* +1 iff last insn is a taken Bcond (exec adds when taken) */
    /* Fused counted-loop descriptor (see jit_detect_fused). Kinds:
     * 1 = register latch:  [NOP] SUBS/ADDS Rd,#imm8 [CMP Rd,#imm8|Rm]; Bcond -> top
     * 2 = memory latch:    LDR Rt,[SP,#o]; ADDS Rt,#step; STR Rt,[SP,#o]
     *                      [LDR Rt,[SP,#o]]; CMP Rt,#imm8|Rm; Bcond -> top
     * 3 = kind 2 with an entry check LDR/CMP/Bcond->exit before the latch
     *     (the -O2 shape: check runs once, latch re-tests itself)
     * 4 = memory check-cycle (the -Os shape):
     *     top: LDR Rt,[SP,#o]; CMP Rt,#imm8|Rm; Bcond -> body
     *     exit: (fall-through) ... body at target: LDR/ADDS/STR; B -> top */
    uint16_t fused_kind;                     /* 0 none, 1..4 above */
    uint16_t fused_start;                    /* insn index in block where the loop begins */
    uint32_t fused_top;                      /* resume PC on iteration-cap exit */
    uint32_t fused_exit;                     /* PC on loop completion */
    uint8_t  fused_reg;                      /* Rd (kind 1) / Rt (kinds 2-4) */
    uint8_t  fused_cmp_reg;                  /* Rm for CMP-reg, 0xFF = immediate */
    uint8_t  fused_is_sub;                   /* kind 1: 1 = SUBS, 0 = ADDS */
    uint8_t  fused_has_cmp;                  /* kind 1: CMP present (vs flags from ALU op) */
    uint32_t fused_mem_off;                  /* byte offset from SP (kinds 2-4) */
    uint32_t fused_alu_imm;                  /* kind 1: ALU imm8; kinds 2-4: ADDS step */
    uint32_t fused_cmp_imm;                  /* latch CMP immediate (when fused_cmp_reg == 0xFF) */
    uint8_t  fused_check_cmp_reg;            /* kinds 3-4: check CMP Rm (0xFF = imm) */
    uint32_t fused_check_cmp_imm;            /* kinds 3-4: check CMP immediate */
    uint32_t fused_cond;                     /* latch cond (1-3); continue cond (4) */
    uint32_t fused_check_cond;               /* kind 3: exit cond; kind 4: same as fused_cond */
    uint32_t fused_body_cost;                /* per-iter cycles excl. latch Bcond (k1-3);
                                                kind 4: body incl. unconditional B */
    uint32_t fused_body_insns;               /* per-iter insns incl. latch Bcond (k1-3);
                                                kind 4: body insns excl. check (4) */
    uint32_t fused_check_taken;              /* kind 3: entry-check cost when branch taken (exit);
                                                kind 4: check cost when taken (continue) */
    uint32_t fused_check_notaken;            /* entry/fall-through check cost when not taken */
} jit_block_t;
/* Handlers derived from dispatch_table[instr>>8] (2KB, L1-hot).
 * Cycle costs derived from timing_lut[instr>>8] (256B, L1-hot).
 * Removing __attribute__((packed)) avoids unaligned field access overhead. */

static jit_block_t jit_cache[JIT_CACHE_BLOCKS];
static int jit_enabled = 0;
static uint64_t jit_block_exec = 0;
static uint64_t jit_block_compiles = 0;
static uint64_t jit_insns_saved = 0;  /* Instructions executed via JIT (skipping overhead) */
static uint64_t jit_fused_execs = 0;  /* Fused-loop executions (chunks) */
static uint64_t jit_fused_insns = 0;  /* Instructions retired inside fused loops */

void jit_init(void) {
    for (int i = 0; i < JIT_CACHE_BLOCKS; i++) {
        jit_cache[i].start_pc = ICACHE_TAG_EMPTY;
        jit_cache[i].length = 0;
    }
    jit_enabled = 1;
    jit_block_exec = 0;
    jit_block_compiles = 0;
    jit_insns_saved = 0;
    jit_fused_execs = 0;
    jit_fused_insns = 0;
}

void jit_enable(int enable) {
    jit_enabled = enable;
}

/* JIT statistics for JS/tests (counters exist since block cache). */
void jit_stats(uint64_t *execs, uint64_t *compiles, uint64_t *insns_saved, int *enabled) {
    if (execs) *execs = jit_block_exec;
    if (compiles) *compiles = jit_block_compiles;
    if (insns_saved) *insns_saved = jit_insns_saved;
    if (enabled) *enabled = jit_enabled;
}

/* Fused-loop statistics for tests/diagnostics. */
void jit_fused_stats(uint64_t *execs, uint64_t *insns) {
    if (execs) *execs = jit_fused_execs;
    if (insns) *insns = jit_fused_insns;
}

/* Check if a 16-bit instruction is a branch or control flow change.
 * Uses a 256-bit bitmap for O(1) lookup in the hot path. */
static uint32_t jit_terminal_bitmap[8]; /* 256 bits = 8 x uint32_t */
static int jit_terminal_init_done = 0;

static void jit_terminal_init(void) {
    memset(jit_terminal_bitmap, 0, sizeof(jit_terminal_bitmap));

    /* Helper: set bit for top8 value */
    #define TERM(x) jit_terminal_bitmap[(x) >> 5] |= (1u << ((x) & 31))

    /* Conditional branches: 0xD0-0xDE */
    for (int i = 0xD0; i <= 0xDE; i++) TERM(i);
    /* Unconditional branch: 0xE0-0xE7 */
    for (int i = 0xE0; i <= 0xE7; i++) TERM(i);
    /* BX/BLX register: 0x47 */
    TERM(0x47);
    /* SVC: 0xDF */
    TERM(0xDF);
    /* POP with PC: 0xBD */
    TERM(0xBD);
    /* BKPT: 0xBE */
    TERM(0xBE);
    /* CPS (CPSIE/CPSID): changes interrupt state */
    TERM(0xB6);
    /* CBZ: 0xB1, 0xB3 */
    TERM(0xB1); TERM(0xB3);
    /* CBNZ: 0xB9, 0xBB */
    TERM(0xB9); TERM(0xBB);

    /* WFI/WFE/SEV/YIELD: 0xBF — handled specially below (only non-NOP) */

    #undef TERM
    jit_terminal_init_done = 1;
}

static inline int jit_is_terminal(uint16_t instr) {
    uint8_t top8 = instr >> 8;
    if (jit_terminal_bitmap[top8 >> 5] & (1u << (top8 & 31)))
        return 1;
    /* WFI/WFE/SEV/YIELD hints: 0xBF with non-NOP */
    if (top8 == 0xBF && (instr & 0x00F0) != 0) return 1;
    return 0;
}

/* ---- Fused counted-loop detection/execution ----
 *
 * Detection runs at jit_compile time over the immutable flash/ROM
 * insns starting at each candidate offset in the block. Shapes
 * (verified against GCC -Os/-O2 output for -mcpu=cortex-m0plus;
 * the previous detector required an exact 5-insn block tail ending
 * in CMP-imm, which neither shape has — it never fired on the
 * bench loop):
 *
 *  kind 1 (register latch): [NOP] SUBS/ADDS Rd,#imm8 [CMP Rd,#imm8|Rm]
 *           Bcond -> top. Covers `while(--n)` (SUBS+BNE), the
 *           SUBS/CMP/Bcc countdown, and F4's fused_spin NOP shape.
 *  kind 2 (memory latch): LDR Rt,[SP,#o]; ADDS Rt,#step; STR Rt,[SP,#o];
 *           [LDR Rt,[SP,#o]] (volatile reload); CMP Rt,#imm8|Rm;
 *           Bcond -> top. The optional reload is what -O2 emits.
 *  kind 3 (kind 2 + entry check): LDR/CMP/Bcond->exit, then kind 2
 *           whose exit equals the check target. -O2 shape: the check
 *           executes once per inner loop, the latch self-tests.
 *  kind 4 (check-cycle): top: LDR/CMP/Bcond->body (taken = continue,
 *           fall-through = exit); body at the branch target:
 *           LDR/ADDS/STR/B-uncond -> top. The -Os shape.
 *
 * Exactness (mirrors F4's fused_spin/fused_memcntdn discipline):
 * - Only 16-bit insns, all in flash/ROM (immutable; jit_compile
 *   never compiles RAM code, so no self-modifying-code hazard).
 * - Members are register/SP-relative only: no MMIO in the shapes.
 *   Memory kinds additionally verify at execution time that
 *   SP+off is plain aligned SRAM (else bail to dispatched blocks).
 * - Flags are recomputed with the same formulas as
 *   update_add/sub_flags_fast (instructions.c) and committed
 *   exactly: on completion the flags are those of the last CMP
 *   (or ALU op when no CMP); on an iteration-cap exit the flags
 *   and PC are those at the loop top (latch kinds: last CMP;
 *   kind 4: last ADDS, matching the state after STR/B).
 * - Interrupts: cpu_step checks pending IRQs before a block; a
 *   fused execution retires at most JIT_FUSED_MAX_ITERS iterations
 *   (256) then commits state and returns, so IRQ/entry latency is
 *   bounded (see the latency note at JIT_BLOCK_MAX_INSN).
 *   Not taken in an IT block (cpu.it_len != 0 -> dispatched path).
 * - Shadowed memory: the counter word is read once, stepped in C,
 *   and stored once per chunk. The only agent that could interleave
 *   a write to that exact stack slot mid-chunk would be DMA aimed
 *   at the guest stack; DMA advances in timing_tick at chunk end,
 *   so the next chunk re-reads memory. Documented deviation,
 *   same class as F4's fused executor skipping delivery points.
 * - Cycle accounting is closed-form from timing_instruction_cycles
 *   per member (the interpreter's own costs): latch kinds cost
 *   iters*(body+2 taken) with the final not-taken branch costing
 *   body+1; kind 4 costs iters*(check_taken+body)+check_notaken.
 *   This matches the unfused total exactly for every iteration
 *   count, including zero-iteration entries (kind 3/4 check cost
 *   only). The previous kind-2 cost (6/iter) undercounted the
 *   true 8/iter (LDR2+ADDS1+STR2+CMP1+Btaken2) by 25%; fixed.
 */
#define JIT_FUSED_MAX_ITERS 256

#ifndef FLAG_N
#define FLAG_N 0x80000000u
#define FLAG_Z 0x40000000u
#define FLAG_C 0x20000000u
#define FLAG_V 0x10000000u
#endif
#define JIT_NZCV_MASK (FLAG_N | FLAG_Z | FLAG_C | FLAG_V)

/* Same formulas as update_add/sub_flags_fast in instructions.c,
 * but returning the flag bits instead of writing cpu.xpsr. */
static inline uint32_t jit_nzcv_sub(uint32_t a, uint32_t b, uint32_t r) {
    uint32_t f = 0;
    if (r == 0) f |= FLAG_Z;
    if (r >> 31) f |= FLAG_N;
    if (a >= b) f |= FLAG_C;
    if (((a ^ b) & (a ^ r)) >> 31) f |= FLAG_V;
    return f;
}
static inline uint32_t jit_nzcv_add(uint32_t a, uint32_t b, uint32_t r) {
    uint32_t f = 0;
    if (r == 0) f |= FLAG_Z;
    if (r >> 31) f |= FLAG_N;
    if ((uint64_t)a + (uint64_t)b > 0xFFFFFFFFu) f |= FLAG_C;
    if (((a ^ r) & (b ^ r)) >> 31) f |= FLAG_V;
    return f;
}
static inline void jit_commit_nzcv(uint32_t f) {
    cpu.xpsr = (cpu.xpsr & ~JIT_NZCV_MASK) | f;
}

/* Fetch one candidate loop insn: must be 16-bit and in ROM/flash. */
static int jit_fetch_loop_insn(uint32_t pc, uint16_t *out) {
    if (!((pc < ROM_SIZE) ||
          (pc >= FLASH_BASE && pc < FLASH_BASE + qdev_flash_window_size())))
        return 0;
    uint16_t w = cpu_fetch16_fast(pc);
    if ((w >> 11) >= 0x1D) return 0; /* 32-bit insn: bail */
    *out = w;
    return 1;
}

/* Bcond target with the interpreter's own formula (pc+4+imm8*2).
 * Returns 0 for cond >= 0xE (AL/undefined/SVC space). */
static int jit_bcond_target(uint16_t w, uint32_t pc, uint32_t *tgt, uint32_t *cond) {
    if ((w & 0xF000) != 0xD000) return 0;
    uint32_t c = (w >> 8) & 0xF;
    if (c >= 0xE) return 0;
    int32_t imm = (int32_t)(int8_t)(w & 0xFF);
    *tgt = pc + 4 + (imm << 1);
    *cond = c;
    return 1;
}

static int jit_buncond_target(uint16_t w, uint32_t pc, uint32_t *tgt) {
    if ((w & 0xF800) != 0xE000) return 0;
    int32_t imm = (int32_t)(w & 0x7FF);
    if (imm & 0x400) imm -= 0x800;
    *tgt = pc + 4 + (imm << 1);
    return 1;
}

/* CMP Rn,#imm8 (0x28xx) or CMP Rn,Rm T1 (0x4280) with Rn == expect.
 * cmp_reg returned as 0xFF for the immediate form. */
static int jit_parse_cmp(uint16_t w, int expect_rn, uint8_t *cmp_reg, uint32_t *cmp_imm) {
    if ((w & 0xF800) == 0x2800) {
        if (((w >> 8) & 7) != expect_rn) return 0;
        *cmp_reg = 0xFF;
        *cmp_imm = w & 0xFF;
        return 1;
    }
    if ((w & 0xFFC0) == 0x4280) {
        if ((w & 7) != expect_rn) return 0;
        *cmp_reg = (uint8_t)((w >> 3) & 7);
        *cmp_imm = 0;
        return 1;
    }
    return 0;
}

static int jit_is_ldr_sp(uint16_t w, int *rt, uint32_t *off) {
    if ((w & 0xF800) != 0x9800) return 0;
    *rt = (w >> 8) & 7;
    *off = (w & 0xFF) << 2;
    return 1;
}
static int jit_is_str_sp(uint16_t w, int expect_rt, uint32_t expect_off) {
    if ((w & 0xF800) != 0x9000) return 0;
    if (((w >> 8) & 7) != expect_rt) return 0;
    if (((w & 0xFF) << 2) != expect_off) return 0;
    return 1;
}

/* Temporary descriptor used while probing candidates. */
typedef struct {
    uint16_t kind;
    uint32_t top, exit_pc;
    uint8_t reg, cmp_reg, is_sub, has_cmp;
    uint32_t mem_off, alu_imm, cmp_imm;
    uint8_t check_cmp_reg;
    uint32_t check_cmp_imm;
    uint32_t cond, check_cond, body_cost, body_insns, check_taken, check_notaken;
} jit_fused_desc_t;

/* Kind 2 latch at P. */
static int jit_parse_mem_latch(uint32_t P, jit_fused_desc_t *d) {
    uint16_t w[6];
    int rt; uint32_t off;
    if (!jit_fetch_loop_insn(P, &w[0]) || !jit_is_ldr_sp(w[0], &rt, &off)) return 0;
    if (!jit_fetch_loop_insn(P + 2, &w[1]) || (w[1] & 0xF800) != 0x3000 ||
        ((w[1] >> 8) & 7) != rt) return 0;                    /* ADDS Rt,#step */
    if (!jit_fetch_loop_insn(P + 4, &w[2]) || !jit_is_str_sp(w[2], rt, off)) return 0;
    int n = 3;
    if (jit_fetch_loop_insn(P + 6, &w[3])) {
        int rt2; uint32_t off2;
        if (jit_is_ldr_sp(w[3], &rt2, &off2) && rt2 == rt && off2 == off) n = 4; /* reload */
    }
    if (!jit_fetch_loop_insn(P + 2 * n, &w[n])) return 0;
    uint8_t creg; uint32_t cimm;
    if (!jit_parse_cmp(w[n], rt, &creg, &cimm)) return 0;
    uint32_t bpc = P + 2 * (n + 1), tgt, cond;
    if (!jit_fetch_loop_insn(bpc, &w[n + 1]) ||
        !jit_bcond_target(w[n + 1], bpc, &tgt, &cond) || tgt != P) return 0;
    uint32_t cost = 0;
    for (int k = 0; k <= n; k++) cost += timing_instruction_cycles(w[k], 0);
    memset(d, 0, sizeof(*d));
    d->kind = 2;
    d->top = P;
    d->exit_pc = P + 2 * (uint32_t)(n + 2);
    d->reg = (uint8_t)rt;
    d->cmp_reg = creg;
    d->mem_off = off;
    d->alu_imm = w[1] & 0xFF;
    d->cmp_imm = cimm;
    d->cond = cond;
    d->body_cost = cost;
    d->body_insns = (uint32_t)(n + 2);
    return 1;
}

/* Kind 1 register latch at P. */
static int jit_parse_reg_latch(uint32_t P, jit_fused_desc_t *d) {
    uint16_t w0;
    if (!jit_fetch_loop_insn(P, &w0)) return 0;
    uint32_t pc = P;
    int has_nop = 0;
    if (w0 == 0xBF00) { /* NOP at loop top (F4 fused_spin shape) */
        has_nop = 1;
        pc += 2;
        if (!jit_fetch_loop_insn(pc, &w0)) return 0;
    }
    int is_sub;
    if ((w0 & 0xF800) == 0x3800) is_sub = 1;
    else if ((w0 & 0xF800) == 0x3000) is_sub = 0;
    else return 0;
    int rd = (w0 >> 8) & 7;
    uint16_t w1;
    if (!jit_fetch_loop_insn(pc + 2, &w1)) return 0;
    uint8_t creg = 0xFF; uint32_t cimm = 0; int has_cmp = 0;
    uint32_t bpc = pc + 2; /* SUBS/ADDS at pc, Bcond at pc+2 (no CMP) */
    if (jit_parse_cmp(w1, rd, &creg, &cimm)) { has_cmp = 1; bpc = pc + 4; }
    uint16_t wb;
    if (!jit_fetch_loop_insn(bpc, &wb)) return 0;
    uint32_t tgt, cond;
    if (!jit_bcond_target(wb, bpc, &tgt, &cond) || tgt != P) return 0;
    uint32_t cost = timing_instruction_cycles(w0, 0);
    if (has_nop) cost += timing_instruction_cycles(0xBF00, 0);
    if (has_cmp) cost += timing_instruction_cycles(w1, 0);
    memset(d, 0, sizeof(*d));
    d->kind = 1;
    d->top = P;
    d->exit_pc = bpc + 2;
    d->reg = (uint8_t)rd;
    d->cmp_reg = creg;
    d->is_sub = (uint8_t)is_sub;
    d->has_cmp = (uint8_t)has_cmp;
    d->alu_imm = w0 & 0xFF;
    d->cmp_imm = cimm;
    d->cond = cond;
    d->body_cost = cost;
    d->body_insns = (uint32_t)((has_nop ? 1 : 0) + 1 + (has_cmp ? 1 : 0) + 1);
    return 1;
}

/* Kind 3: entry check at P + kind-2 latch at P+6 exiting at check target. */
static int jit_parse_mem_entry_check(uint32_t P, jit_fused_desc_t *d) {
    uint16_t w0, w1, w2;
    int rt; uint32_t off;
    if (!jit_fetch_loop_insn(P, &w0) || !jit_is_ldr_sp(w0, &rt, &off)) return 0;
    if (!jit_fetch_loop_insn(P + 2, &w1)) return 0;
    uint8_t creg; uint32_t cimm;
    if (!jit_parse_cmp(w1, rt, &creg, &cimm)) return 0;
    uint32_t tgt, cond;
    if (!jit_fetch_loop_insn(P + 4, &w2) || !jit_bcond_target(w2, P + 4, &tgt, &cond)) return 0;
    jit_fused_desc_t latch;
    if (!jit_parse_mem_latch(P + 6, &latch)) return 0;
    if (latch.reg != rt || latch.mem_off != off || latch.exit_pc != tgt) return 0;
    *d = latch;
    d->kind = 3;
    d->top = P + 6; /* latch top: resume PC on cap exit */
    d->check_cmp_reg = creg;
    d->check_cmp_imm = cimm;
    d->check_cond = cond;
    d->check_taken = timing_instruction_cycles(w0, 0) +
                     timing_instruction_cycles(w1, 0) +
                     timing_instruction_cycles(w2, 1);
    d->check_notaken = timing_instruction_cycles(w0, 0) +
                       timing_instruction_cycles(w1, 0) +
                       timing_instruction_cycles(w2, 0);
    return 1;
}

/* Kind 4: check at P (taken -> body at target), body ends B -> P. */
static int jit_parse_mem_check_cycle(uint32_t P, jit_fused_desc_t *d) {
    uint16_t w0, w1, w2;
    int rt; uint32_t off;
    if (!jit_fetch_loop_insn(P, &w0) || !jit_is_ldr_sp(w0, &rt, &off)) return 0;
    if (!jit_fetch_loop_insn(P + 2, &w1)) return 0;
    uint8_t creg; uint32_t cimm;
    if (!jit_parse_cmp(w1, rt, &creg, &cimm)) return 0;
    uint32_t Tb, cond;
    if (!jit_fetch_loop_insn(P + 4, &w2) || !jit_bcond_target(w2, P + 4, &Tb, &cond)) return 0;
    if (Tb <= P + 6 || Tb > P + 80) return 0;
    uint16_t b0, b1, b2, b3;
    int rt2; uint32_t off2;
    if (!jit_fetch_loop_insn(Tb, &b0) || !jit_is_ldr_sp(b0, &rt2, &off2) ||
        rt2 != rt || off2 != off) return 0;
    if (!jit_fetch_loop_insn(Tb + 2, &b1) || (b1 & 0xF800) != 0x3000 ||
        ((b1 >> 8) & 7) != rt) return 0;
    if (!jit_fetch_loop_insn(Tb + 4, &b2) || !jit_is_str_sp(b2, rt, off)) return 0;
    uint32_t tgt;
    if (!jit_fetch_loop_insn(Tb + 6, &b3) || !jit_buncond_target(b3, Tb + 6, &tgt) ||
        tgt != P) return 0;
    memset(d, 0, sizeof(*d));
    d->kind = 4;
    d->top = P;
    d->exit_pc = P + 6;
    d->reg = (uint8_t)rt;
    d->cmp_reg = creg;
    d->mem_off = off;
    d->alu_imm = b1 & 0xFF;
    d->cmp_imm = cimm;
    d->cond = cond;
    d->check_cond = cond;
    d->check_cmp_reg = creg;
    d->check_cmp_imm = cimm;
    d->body_cost = timing_instruction_cycles(b0, 0) +
                   timing_instruction_cycles(b1, 0) +
                   timing_instruction_cycles(b2, 0) +
                   timing_instruction_cycles(b3, 0);
    d->body_insns = 4;
    d->check_taken = timing_instruction_cycles(w0, 0) +
                     timing_instruction_cycles(w1, 0) +
                     timing_instruction_cycles(w2, 1);
    d->check_notaken = timing_instruction_cycles(w0, 0) +
                       timing_instruction_cycles(w1, 0) +
                       timing_instruction_cycles(w2, 0);
    return 1;
}

static void jit_detect_fused(jit_block_t *b) {
    b->fused_kind = 0;
    if (b->length < 2) return;
    for (int s = 0; s < b->length; s++) {
        uint32_t P = b->start_pc + 2u * (uint32_t)s;
        jit_fused_desc_t d;
        int ok = jit_parse_mem_check_cycle(P, &d) ||
                 jit_parse_mem_entry_check(P, &d) ||
                 jit_parse_mem_latch(P, &d) ||
                 jit_parse_reg_latch(P, &d);
        if (!ok) continue;
        b->fused_kind = d.kind;
        b->fused_start = (uint16_t)s;
        b->fused_top = d.top;
        b->fused_exit = d.exit_pc;
        b->fused_reg = d.reg;
        b->fused_cmp_reg = d.cmp_reg;
        b->fused_is_sub = d.is_sub;
        b->fused_has_cmp = d.has_cmp;
        b->fused_mem_off = d.mem_off;
        b->fused_alu_imm = d.alu_imm;
        b->fused_cmp_imm = d.cmp_imm;
        b->fused_check_cmp_reg = d.check_cmp_reg;
        b->fused_check_cmp_imm = d.check_cmp_imm;
        b->fused_cond = d.cond;
        b->fused_check_cond = d.check_cond;
        b->fused_body_cost = d.body_cost;
        b->fused_body_insns = d.body_insns;
        b->fused_check_taken = d.check_taken;
        b->fused_check_notaken = d.check_notaken;
        return;
    }
}
static int jit_cond_true(uint32_t cond, uint32_t flags) {
    int N = (flags >> 31) & 1, Z = (flags >> 30) & 1;
    int C = (flags >> 29) & 1, V = (flags >> 28) & 1;
    switch (cond) {
    case 0: return Z; case 1: return !Z;
    case 2: return C; case 3: return !C;
    case 4: return N; case 5: return !N;
    case 6: return V; case 7: return !V;
    case 8: return C && !Z; case 9: return !(C && !Z);
    case 10: return N == V; case 11: return N != V;
    case 12: return !Z && (N == V); case 13: return Z || (N != V);
    case 14: return 1; default: return 0;
    }
}

/* Compile a basic block starting at the given PC.
 * Returns the block, or NULL if compilation not possible. */
static jit_block_t *jit_compile(uint32_t pc) {
    /* Only compile flash and ROM code (immutable) */
    if (!(pc >= FLASH_BASE && pc < FLASH_BASE + qdev_flash_window_size()) &&
        !(pc < ROM_SIZE)) {
        return NULL;
    }

    uint32_t idx = (pc >> 1) & JIT_CACHE_BMASK;
    jit_block_t *block = &jit_cache[idx];

    block->start_pc = pc;
    block->length = 0;

    uint32_t cur_pc = pc;

    for (int i = 0; i < JIT_BLOCK_MAX_INSN; i++) {
        /* Bounds check: PC must be in flash or ROM range */
        if (!(cur_pc < ROM_SIZE ||
              (cur_pc >= FLASH_BASE && cur_pc < FLASH_BASE + qdev_flash_window_size())))
            break;

        uint16_t instr = cpu_fetch16_fast(cur_pc);

        /* NOP (0x0000) — don't include, let normal path handle */
        if (instr == 0x0000 && i == 0) break;

        /* 32-bit instruction prefix — stop before it */
        uint8_t top5 = instr >> 11;
        if (top5 >= 0x1D) break;

        block->instrs[i] = instr;
        block->cycles[i] = (uint8_t)timing_lut[instr >> 8];
        block->length++;

        /* Terminal instruction ends the block (included as last insn) */
        if (jit_is_terminal(instr)) break;

        cur_pc += 2;
    }

    /* Blocks of 1 instruction aren't worth the overhead */
    if (block->length <= 1) {
        block->start_pc = ICACHE_TAG_EMPTY;
        return NULL;
    }

    /* Precompute the block's total cycle cost at compile time so
     * jit_execute need not consult the per-insn cost table on the
     * straight-line path. timing_instruction_cycles(insn,0) is a
     * pure function of the encoding (PUSH/POP/LDM costs are
     * popcounts), so this is exact for every block; a taken final
     * Bcond adds last_taken_extra at execution. */
    {
        uint32_t tc = 0;
        for (int k = 0; k < block->length; k++)
            tc += timing_instruction_cycles(block->instrs[k], 0);
        block->total_cycles = tc;
        uint16_t last = block->instrs[block->length - 1];
        block->last_taken_extra = (uint8_t)(timing_instruction_cycles(last, 1) -
                                            timing_instruction_cycles(last, 0));
    }

    jit_detect_fused(block);
    jit_block_compiles++;
    return block;
}

/* ---- Closed-form chunk solver for monotone counted loops ----
 * The per-iteration shadow loop below costs ~100ns/iter in WASM,
 * which caps the browser pace far below the fused-loop potential.
 * For the common shapes the iteration count is computable in O(1):
 * the counter moves by a constant delta (mem: +step, reg: ±imm)
 * against a constant bound, and the exit condition is a comparison
 * of the counter against that bound. We solve for the first exit
 * test index k within one monotonic segment (no unsigned wrap for
 * unsigned comparisons; no int32 sign-boundary crossing for signed
 * comparisons — inside a segment the sequence is monotonic in
 * int64). Outside those cases (moving bound, MI/PL/VS/VC/AL conds,
 * zero step) the executor falls back to the per-iteration loop.
 * Chunk size is then capped by cycles (JIT_FUSED_CHUNK_CYCLES),
 * keeping interrupt latency bounded identically to the loop path. */
#define JIT_FUSED_CHUNK_CYCLES 8192

enum { JIT_PRED_EQB = 0, JIT_PRED_NEB, JIT_PRED_LT, JIT_PRED_LE, JIT_PRED_GT, JIT_PRED_GE };

typedef struct {
    int     has_exit;   /* an exit test exists inside the segment */
    int64_t k_exit;     /* test index of first exit (valid if has_exit) */
    int64_t k_seg;      /* segment end: test indices are < k_seg */
} jit_cf_t;

/* Map a continue-condition to (exit predicate, signed-domain?).
 * Returns 1 if the condition has a closed form. */
static int jit_cf_predicate(uint32_t cond, int *pred, int *signed_dom) {
    switch (cond) {
    case 0:  *pred = JIT_PRED_NEB; *signed_dom = 0; return 1; /* EQ -> exit != */
    case 1:  *pred = JIT_PRED_EQB; *signed_dom = 0; return 1; /* NE -> exit == */
    case 2:  *pred = JIT_PRED_LT;  *signed_dom = 0; return 1; /* CS -> exit <  */
    case 3:  *pred = JIT_PRED_GE;  *signed_dom = 0; return 1; /* CC -> exit >= */
    case 8:  *pred = JIT_PRED_LE;  *signed_dom = 0; return 1; /* HI -> exit <= */
    case 9:  *pred = JIT_PRED_GT;  *signed_dom = 0; return 1; /* LS -> exit >  */
    case 10: *pred = JIT_PRED_LT;  *signed_dom = 1; return 1; /* GE -> exit <  */
    case 11: *pred = JIT_PRED_GE;  *signed_dom = 1; return 1; /* LT -> exit >= */
    case 12: *pred = JIT_PRED_LE;  *signed_dom = 1; return 1; /* GT -> exit <= */
    case 13: *pred = JIT_PRED_GT;  *signed_dom = 1; return 1; /* LE -> exit >  */
    default: return 0; /* MI/PL/VS/VC/AL: per-iteration loop */
    }
}

/* Solve first exit test index >= k_start within the segment.
 * x0: counter before test k=0 (kind4) resp. before any iteration
 * (latch kinds: value before the first inc; test k is after k
 * increments). delta: signed per-iteration step (nonzero).
 * Returns 1 if a closed form applies (has_exit may still be 0). */
static int jit_cf_solve(uint32_t x0, int64_t delta, uint32_t bound_u,
                        uint32_t cont_cond, int64_t k_start, jit_cf_t *out) {
    int pred, signed_dom;
    if (delta == 0) return 0;
    if (!jit_cf_predicate(cont_cond, &pred, &signed_dom)) return 0;
    int64_t y0, B, k_seg;
    if (signed_dom) {
        y0 = (int64_t)(int32_t)x0;
        B = (int64_t)(int32_t)bound_u;
        if (delta > 0)
            k_seg = (int64_t)(0x7FFFFFFFll - y0) / delta + 1;
        else
            k_seg = (y0 - (int64_t)(-2147483647ll - 1)) / (-delta) + 1;
    } else {
        y0 = (int64_t)x0;
        B = (int64_t)bound_u;
        if (delta > 0)
            k_seg = (int64_t)(((uint64_t)0x100000000ull - (uint64_t)y0 +
                               (uint64_t)delta - 1) / (uint64_t)delta);
        else
            k_seg = (int64_t)((uint64_t)y0 / (uint64_t)(-delta)) + 1;
    }
    out->k_seg = k_seg;
    out->has_exit = 0;
    out->k_exit = 0;
    if (k_seg <= k_start) return 0; /* no test inside segment: loop fallback */

    /* Reduce to an increasing sequence (negate when delta < 0). */
    int64_t yz = y0, Bz = B, dz = delta;
    int pz = pred;
    if (dz < 0) {
        yz = -y0; Bz = -B; dz = -delta;
        switch (pred) {
        case JIT_PRED_LT: pz = JIT_PRED_GT; break;
        case JIT_PRED_LE: pz = JIT_PRED_GE; break;
        case JIT_PRED_GT: pz = JIT_PRED_LT; break;
        case JIT_PRED_GE: pz = JIT_PRED_LE; break;
        default: break; /* EQB/NEB unchanged */
        }
    }
    int64_t ystart = yz + k_start * dz;
    int64_t k = -1;
    switch (pz) {
    case JIT_PRED_EQB: {
        int64_t diff = Bz - ystart;
        if (diff >= 0 && diff % dz == 0) k = k_start + diff / dz;
        break; }
    case JIT_PRED_NEB:
        k = (ystart == Bz) ? k_start + 1 : k_start;
        break;
    case JIT_PRED_LT:
        if (ystart < Bz) k = k_start;
        break;
    case JIT_PRED_LE:
        if (ystart <= Bz) k = k_start;
        break;
    case JIT_PRED_GT:
        k = (ystart > Bz) ? k_start : k_start + (Bz - ystart) / dz + 1;
        break;
    case JIT_PRED_GE:
        k = (ystart >= Bz) ? k_start
                           : k_start + (Bz - ystart + dz - 1) / dz;
        break;
    }
    if (k >= k_start && k < k_seg) {
        out->has_exit = 1;
        out->k_exit = k;
    }
    return 1;
}

/* Execute the fused loop of a block (prefix insns already ran in
 * jit_execute). Shadow state is stepped in C and committed once:
 * register/memory value, NZCV flags, PC, and one timing_tick with
 * the closed-form cycle total. Returns instructions retired in
 * the fused part. Caller has verified (mem kinds) that the
 * SP-relative counter address is plain aligned SRAM. */
static uint32_t jit_execute_fused(jit_block_t *block) {
    jit_fused_execs++;
    uint32_t insns = 0;

    if (block->fused_kind == 1) {
        const int rd = block->fused_reg;
        const uint32_t imm = block->fused_alu_imm;
        uint32_t v = cpu.r[rd];
        uint32_t iters = 0, fl = 0, cycles = 0;
        const uint32_t bound_reg = (block->fused_cmp_reg != 0xFF &&
                                    block->fused_cmp_reg != rd)
                                       ? cpu.r[block->fused_cmp_reg] : 0;
        /* Closed-form chunk when the bound is constant (see solver). */
        {
            int64_t delta = block->fused_is_sub ? -(int64_t)imm : (int64_t)imm;
            uint32_t bound_u = 0;
            int cf_ok = imm != 0;
            if (block->fused_has_cmp) {
                if (block->fused_cmp_reg == rd) cf_ok = 0;
                else bound_u = (block->fused_cmp_reg == 0xFF)
                                   ? block->fused_cmp_imm : bound_reg;
            } else if (block->fused_cond != 1) {
                cf_ok = 0; /* no-CMP: only BNE (exit when result==0) */
            }
            jit_cf_t cf;
            if (cf_ok && jit_cf_solve(v, delta, bound_u, block->fused_cond, 1, &cf)) {
                uint32_t maxchunk = JIT_FUSED_CHUNK_CYCLES /
                                    (block->fused_body_cost + 2);
                if (!maxchunk) maxchunk = 1;
                int64_t seg_inc = cf.k_seg - 1;
                uint32_t iters = cf.has_exit
                    ? (cf.k_exit < (int64_t)maxchunk ? (uint32_t)cf.k_exit : maxchunk)
                    : (seg_inc < (int64_t)maxchunk ? (uint32_t)seg_inc : maxchunk);
                int exited = cf.has_exit && (int64_t)iters == cf.k_exit;
                uint32_t fv = v + (uint32_t)((int64_t)iters * delta);
                uint32_t fl2;
                if (block->fused_has_cmp) {
                    fl2 = jit_nzcv_sub(fv, bound_u, fv - bound_u);
                } else {
                    uint32_t prev = block->fused_is_sub ? fv + imm : fv - imm;
                    fl2 = block->fused_is_sub ? jit_nzcv_sub(prev, imm, fv)
                                              : jit_nzcv_add(prev, imm, fv);
                }
                uint32_t cyc = exited
                    ? (iters - 1) * (block->fused_body_cost + 2) +
                      (block->fused_body_cost + 1)
                    : iters * (block->fused_body_cost + 2);
                cpu.r[rd] = fv;
                jit_commit_nzcv(fl2);
                cpu.r[15] = exited ? block->fused_exit : block->fused_top;
                insns = iters * block->fused_body_insns;
                timing_tick(cyc);
                jit_fused_insns += insns;
                return insns;
            }
        }
        for (;;) {
            uint32_t old = v;
            v = block->fused_is_sub ? old - imm : old + imm;
            fl = block->fused_is_sub ? jit_nzcv_sub(old, imm, v)
                                     : jit_nzcv_add(old, imm, v);
            if (block->fused_has_cmp) {
                uint32_t bnd = (block->fused_cmp_reg == 0xFF) ? block->fused_cmp_imm
                                 : (block->fused_cmp_reg == rd) ? v : bound_reg;
                fl = jit_nzcv_sub(v, bnd, v - bnd);
            }
            iters++;
            if (!jit_cond_true(block->fused_cond, fl)) {
                /* taken branches: iters-1; final branch not taken (1) */
                cycles = (iters - 1) * (block->fused_body_cost + 2) +
                         (block->fused_body_cost + 1);
                cpu.r[rd] = v;
                jit_commit_nzcv(fl);
                cpu.r[15] = block->fused_exit;
                break;
            }
            if (iters >= JIT_FUSED_MAX_ITERS) {
                cycles = iters * (block->fused_body_cost + 2);
                cpu.r[rd] = v;
                jit_commit_nzcv(fl);
                cpu.r[15] = block->fused_top;
                break;
            }
        }
        insns = iters * block->fused_body_insns;
        timing_tick(cycles);
        jit_fused_insns += insns;
        return insns;
    }

    if (block->fused_kind == 2 || block->fused_kind == 3) {
        const int rt = block->fused_reg;
        const uint32_t addr = cpu.r[13] + block->fused_mem_off;
        const uint32_t step = block->fused_alu_imm;
        uint32_t shadow = mem_read32(addr);
        uint32_t cycles = 0, iters = 0, fl = 0;
        int capped = 0;

        if (block->fused_kind == 3) {
            uint32_t bnd = (block->fused_check_cmp_reg == 0xFF)
                               ? block->fused_check_cmp_imm
                               : (block->fused_check_cmp_reg == rt)
                                     ? shadow
                                     : cpu.r[block->fused_check_cmp_reg];
            fl = jit_nzcv_sub(shadow, bnd, shadow - bnd);
            if (jit_cond_true(block->fused_check_cond, fl)) {
                /* Zero latch iterations: LDR/CMP/Bcond-taken only. */
                cpu.r[rt] = shadow;
                jit_commit_nzcv(fl);
                cpu.r[15] = block->fused_exit;
                timing_tick(block->fused_check_taken);
                jit_fused_insns += 3;
                return 3;
            }
            cycles = block->fused_check_notaken;
            insns = 3;
        }

        const uint32_t bound_reg = (block->fused_cmp_reg != 0xFF &&
                                    block->fused_cmp_reg != rt)
                                       ? cpu.r[block->fused_cmp_reg] : 0;
        /* Closed-form latch chunk (bound must be constant). */
        if (step != 0 && block->fused_cmp_reg != rt) {
            uint32_t bound_u = (block->fused_cmp_reg == 0xFF)
                                   ? block->fused_cmp_imm : bound_reg;
            jit_cf_t cf;
            if (jit_cf_solve(shadow, (int64_t)step, bound_u,
                             block->fused_cond, 1, &cf)) {
                uint32_t maxchunk = JIT_FUSED_CHUNK_CYCLES /
                                    (block->fused_body_cost + 2);
                if (!maxchunk) maxchunk = 1;
                int64_t seg_inc = cf.k_seg - 1;
                uint32_t it2 = cf.has_exit
                    ? (cf.k_exit < (int64_t)maxchunk ? (uint32_t)cf.k_exit : maxchunk)
                    : (seg_inc < (int64_t)maxchunk ? (uint32_t)seg_inc : maxchunk);
                int exited = cf.has_exit && (int64_t)it2 == cf.k_exit;
                uint32_t fv = shadow + it2 * step;
                cycles += exited
                    ? (it2 - 1) * (block->fused_body_cost + 2) +
                      (block->fused_body_cost + 1)
                    : it2 * (block->fused_body_cost + 2);
                mem_write32(addr, fv);
                cpu.r[rt] = fv;
                jit_commit_nzcv(jit_nzcv_sub(fv, bound_u, fv - bound_u));
                cpu.r[15] = exited ? block->fused_exit : block->fused_top;
                insns += it2 * block->fused_body_insns;
                timing_tick(cycles);
                jit_fused_insns += insns;
                return insns;
            }
        }
        for (;;) {
            shadow += step;
            uint32_t bnd = (block->fused_cmp_reg == 0xFF) ? block->fused_cmp_imm
                             : (block->fused_cmp_reg == rt) ? shadow : bound_reg;
            fl = jit_nzcv_sub(shadow, bnd, shadow - bnd);
            iters++;
            if (!jit_cond_true(block->fused_cond, fl)) {
                cycles += (iters - 1) * (block->fused_body_cost + 2) +
                          (block->fused_body_cost + 1);
                break;
            }
            if (iters >= JIT_FUSED_MAX_ITERS) {
                cycles += iters * (block->fused_body_cost + 2);
                capped = 1;
                break;
            }
        }
        /* ADDS flags are overwritten by CMP each iteration (reload
         * LDR does not set flags), so committed flags are the CMP's. */
        mem_write32(addr, shadow);
        cpu.r[rt] = shadow;
        jit_commit_nzcv(fl);
        cpu.r[15] = capped ? block->fused_top : block->fused_exit;
        insns += iters * block->fused_body_insns;
        timing_tick(cycles);
        jit_fused_insns += insns;
        return insns;
    }

    if (block->fused_kind == 4) {
        const int rt = block->fused_reg;
        const uint32_t addr = cpu.r[13] + block->fused_mem_off;
        const uint32_t step = block->fused_alu_imm;
        uint32_t shadow = mem_read32(addr);
        const uint32_t bound_reg = (block->fused_cmp_reg != 0xFF &&
                                    block->fused_cmp_reg != rt)
                                       ? cpu.r[block->fused_cmp_reg] : 0;
        /* Closed-form check-cycle chunk (bound must be constant). */
        if (step != 0 && block->fused_cmp_reg != rt) {
            uint32_t bound_u = (block->fused_cmp_reg == 0xFF)
                                   ? block->fused_cmp_imm : bound_reg;
            jit_cf_t cf;
            if (jit_cf_solve(shadow, (int64_t)step, bound_u,
                             block->fused_cond, 0, &cf)) {
                uint32_t per = block->fused_check_taken + block->fused_body_cost;
                uint32_t maxchunk = JIT_FUSED_CHUNK_CYCLES / per;
                if (!maxchunk) maxchunk = 1;
                uint32_t it2 = cf.has_exit
                    ? (cf.k_exit < (int64_t)maxchunk ? (uint32_t)cf.k_exit : maxchunk)
                    : (cf.k_seg < (int64_t)maxchunk ? (uint32_t)cf.k_seg : maxchunk);
                int exited = cf.has_exit && (int64_t)it2 == cf.k_exit;
                uint32_t fv = shadow + it2 * step;
                uint32_t cyc = it2 * per +
                               (exited ? block->fused_check_notaken : 0);
                uint32_t fl2 = exited
                    ? jit_nzcv_sub(fv, bound_u, fv - bound_u)
                    : jit_nzcv_add(fv - step, step, fv);
                if (it2) mem_write32(addr, fv);
                cpu.r[rt] = fv;
                jit_commit_nzcv(fl2);
                cpu.r[15] = exited ? block->fused_exit : block->fused_top;
                insns = it2 * (3 + block->fused_body_insns) + (exited ? 3 : 0);
                timing_tick(cyc);
                jit_fused_insns += insns;
                return insns;
            }
        }
        uint32_t iters = 0, fl = 0, cycles;
        for (;;) {
            uint32_t bnd = (block->fused_cmp_reg == 0xFF) ? block->fused_cmp_imm
                             : (block->fused_cmp_reg == rt) ? shadow : bound_reg;
            fl = jit_nzcv_sub(shadow, bnd, shadow - bnd);
            if (!jit_cond_true(block->fused_cond, fl)) {
                /* Fall-through exit after the final top check. */
                cycles = iters * (block->fused_check_taken + block->fused_body_cost) +
                         block->fused_check_notaken;
                if (iters) mem_write32(addr, shadow);
                cpu.r[rt] = shadow;
                jit_commit_nzcv(fl);
                cpu.r[15] = block->fused_exit;
                insns = iters * (3 + block->fused_body_insns) + 3;
                break;
            }
            uint32_t old = shadow;
            shadow = old + step;
            uint32_t fl_add = jit_nzcv_add(old, step, shadow);
            iters++;
            if (iters >= JIT_FUSED_MAX_ITERS) {
                /* State after STR (+ unconditional B): flags are the
                 * ADDS flags, PC at the top check. */
                cycles = iters * (block->fused_check_taken + block->fused_body_cost);
                mem_write32(addr, shadow);
                cpu.r[rt] = shadow;
                jit_commit_nzcv(fl_add);
                cpu.r[15] = block->fused_top;
                insns = iters * (3 + block->fused_body_insns);
                break;
            }
        }
        timing_tick(cycles);
        jit_fused_insns += insns;
        return insns;
    }
    return 0;
}

/* Execute a compiled block.
 * Assumes interrupt check already done by caller.
 * Updates cpu.r[15], cpu.step_count, and calls timing_tick(). */
static void __attribute__((hot)) jit_execute(jit_block_t *block) {
    uint32_t pc = block->start_pc;
    uint32_t total_cycles = 0;
    const int len = block->length;
    const uint16_t *instrs = block->instrs;
    int i;

    /* Fused path requires: no IT block active (predication would
     * change member semantics), and for memory kinds a plain
     * aligned SRAM counter address (SP-relative encoding is proven
     * at compile time; the runtime SP value is checked here).
     * Anything else falls through to the dispatched block path. */
    int fused_ok = block->fused_kind != 0 && cpu.it_len == 0;
    if (fused_ok && block->fused_kind >= 2) {
        uint32_t addr = cpu.r[13] + block->fused_mem_off;
        fused_ok = (addr >= RAM_BASE && addr <= RAM_TOP - 4 &&
                    (addr & 3) == 0);
    }
    if (fused_ok) {
        int fused_start = block->fused_start;
        for (i = 0; i < fused_start; i++) {
            const uint16_t instr = instrs[i];
            cpu.r[15] = pc;
            pc_updated = 0;
            dispatch_table[instr >> 8](instr);
            if (__builtin_expect(pc_updated || cpu.r[15] != pc, 0)) {
                total_cycles += block->cycles[i] ? block->cycles[i]
                    : timing_instruction_cycles(instr, cpu.r[15] != pc + 2);
                i++;
                cpu.step_count += (uint32_t)i;
                jit_block_exec++;
                jit_insns_saved += i > 1 ? (uint64_t)(i - 1) : 0;
                timing_tick(total_cycles);
                return;
            }
            total_cycles += block->cycles[i] ? block->cycles[i]
                          : timing_instruction_cycles(instr, 0);
            pc += 2;
        }
        {
            static int jit_trace = -1;
            if (jit_trace < 0) jit_trace = getenv("PICOEMU_JIT_TRACE") != NULL;
            if (jit_trace)
                fprintf(stderr, "[JIT] fused kind=%u top=%08x exit=%08x reg=%u imm=%u cond=%u body_cost=%u len=%u\n",
                        block->fused_kind, block->fused_top, block->fused_exit,
                        block->fused_reg, block->fused_alu_imm, block->fused_cond,
                        block->fused_body_cost, block->length);
            uint32_t done_insns = (uint32_t)i + jit_execute_fused(block);
            cpu.step_count += done_insns;
            jit_block_exec++;
            jit_insns_saved += done_insns > 1 ? (uint64_t)(done_insns - 1) : 0;
            timing_tick(total_cycles);
            return;
        }
    }

    for (i = 0; i < len - 1; i++) {
        /* Non-terminal instructions: no branch check needed.
         * We still detect exceptions via cpu.r[15] changing unexpectedly. */
        const uint16_t instr = instrs[i];
        cpu.r[15] = pc;
        pc_updated = 0;

        dispatch_table[instr >> 8](instr);

        /* If handler or an exception changed the PC, bail out.
         * Rare path: recompute the partial cycle sum for the
         * executed prefix (the fast path uses total_cycles). */
        if (__builtin_expect(pc_updated || cpu.r[15] != pc, 0)) {
            uint32_t part = 0;
            for (int k = 0; k < i; k++)
                part += timing_instruction_cycles(instrs[k], 0);
            part += timing_instruction_cycles(instr, cpu.r[15] != pc + 2);
            total_cycles = part;
            i++;
            goto done;
        }

        pc += 2;
    }

    /* Last instruction (always a terminal or block-end): full handling */
    {
        const uint16_t instr = instrs[i];
        cpu.r[15] = pc;
        pc_updated = 0;

        dispatch_table[instr >> 8](instr);

        int branch_taken = pc_updated ? (cpu.r[15] != pc + 2) : 0;
        /* Precomputed at compile time; +1 iff final Bcond taken. */
        total_cycles = block->total_cycles +
                       (branch_taken ? block->last_taken_extra : 0);
        i++;

        if (!pc_updated && cpu.r[15] == pc)
            cpu.r[15] = pc + 2;
    }

done:
    cpu.step_count += (uint32_t)i;
    jit_block_exec++;
    jit_insns_saved += i > 1 ? (uint64_t)(i - 1) : 0;
    timing_tick(total_cycles);
    /* Adaptive gate: real workloads with 2-4 insn blocks (Thumb-2
     * heavy, branchy) lose to the interpreter because per-block
     * overhead exceeds saved fetch cost. If average executed block
     * length stays low after warmup, stand the JIT down (native
     * -jit users can re-enable; wasm default benefits). */
    if (jit_block_exec == 50000) {
        uint64_t total_insns = jit_insns_saved + jit_block_exec;
        uint64_t avg_x100 = (total_insns * 100) / jit_block_exec;
        /* WASM per-block overhead is higher (dispatch + bind-free but
         * call-heavy), so demand longer average blocks there. */
#ifdef __EMSCRIPTEN__
        const uint64_t min_avg_x100 = 800;
#else
        const uint64_t min_avg_x100 = 300;
#endif
        if (avg_x100 < min_avg_x100) {
            jit_enabled = 0;
            if (getenv("PICOEMU_JIT_TRACE"))
                fprintf(stderr, "[JIT] adaptive off: avg block %.2f insns\n",
                        (double)total_insns / (double)jit_block_exec);
        }
    }
}

/* Invalidate JIT blocks that overlap a written address.
 * JIT only compiles flash/ROM code (immutable), so RAM writes — the
 * overwhelmingly common case — can never affect a compiled block.
 * Without this early-return, every STR/STMIA would scan all 16 K blocks. */
void jit_invalidate_addr(uint32_t addr) {
    if (!jit_enabled) return;
    /* RAM writes: JIT blocks never contain RAM PCs, so nothing to do */
    if (addr >= RAM_BASE && addr < RAM_TOP) return;
    /* Peripheral/other stores can never overlap a compiled block
     * (blocks exist only at flash/ROM PCs) — gating the 16K-entry
     * scan to those windows avoids a full-cache sweep per MMIO
     * store (measured ~100x slowdown on the W6300 guest in WASM). */
    if (!((addr >= FLASH_BASE && addr < FLASH_BASE + qdev_flash_window_size()) ||
          addr < ROM_SIZE))
        return;
    /* Rare: flash/ROM write (e.g. ROM flash_range_program) */
    for (int i = 0; i < JIT_CACHE_BLOCKS; i++) {
        if (jit_cache[i].start_pc == ICACHE_TAG_EMPTY) continue;
        uint32_t end_pc = jit_cache[i].start_pc + (uint32_t)jit_cache[i].length * 2;
        if (addr >= jit_cache[i].start_pc && addr < end_pc) {
            jit_cache[i].start_pc = ICACHE_TAG_EMPTY;
        }
    }
}

void jit_invalidate_range(uint32_t addr, uint32_t size) {
    if (!jit_enabled) return;
    if (addr >= RAM_BASE && addr < RAM_TOP) return;
    if (!((addr >= FLASH_BASE && addr < FLASH_BASE + qdev_flash_window_size()) ||
          (addr + size >= FLASH_BASE && addr < FLASH_BASE + qdev_flash_window_size()) ||
          addr < ROM_SIZE))
        return;
    for (int i = 0; i < JIT_CACHE_BLOCKS; i++) {
        if (jit_cache[i].start_pc == ICACHE_TAG_EMPTY) continue;
        uint32_t blk_end = jit_cache[i].start_pc + (uint32_t)jit_cache[i].length * 2;
        uint32_t range_end = addr + size;
        if (jit_cache[i].start_pc < range_end && blk_end > addr) {
            jit_cache[i].start_pc = ICACHE_TAG_EMPTY;
        }
    }
}

void jit_invalidate_all(void) {
    for (int i = 0; i < JIT_CACHE_BLOCKS; i++) {
        jit_cache[i].start_pc = ICACHE_TAG_EMPTY;
    }
}

void jit_report_stats(void) {
    if (!jit_enabled) return;
    fprintf(stderr, " JIT blocks compiled: %llu\n", (unsigned long long)jit_block_compiles);
    fprintf(stderr, " JIT block executions: %llu\n", (unsigned long long)jit_block_exec);
    fprintf(stderr, " JIT instructions accelerated: %llu\n", (unsigned long long)jit_insns_saved);
    fprintf(stderr, " JIT fused loop executions: %llu (%llu insns)\n",
            (unsigned long long)jit_fused_execs, (unsigned long long)jit_fused_insns);
}

void icache_report_stats(void) {
    if (!icache_enabled) return;
    uint64_t total = icache_hits + icache_misses;
    double hit_rate = total > 0 ? (double)icache_hits / (double)total * 100.0 : 0.0;
    fprintf(stderr, " ICache hits: %llu, misses: %llu (%.1f%% hit rate)\n",
            (unsigned long long)icache_hits, (unsigned long long)icache_misses, hit_rate);
}

/* Secondary dispatchers for ALU block (0x40-0x43) */
static void dispatch_alu_40(uint16_t instr) {
    switch ((instr >> 6) & 0x3) {
        case 0: instr_bitwise_and(instr); break;
        case 1: instr_bitwise_eor(instr); break;
        case 2: instr_lsls_reg(instr); break;
        case 3: instr_lsrs_reg(instr); break;
    }
}

static void dispatch_alu_41(uint16_t instr) {
    switch ((instr >> 6) & 0x3) {
        case 0: instr_asrs_reg(instr); break;
        case 1: instr_adcs(instr); break;
        case 2: instr_sbcs(instr); break;
        case 3: instr_rors_reg(instr); break;
    }
}

static void dispatch_alu_42(uint16_t instr) {
    switch ((instr >> 6) & 0x3) {
        case 0: instr_tst_reg_reg(instr); break;
        case 1: instr_rsbs(instr); break;
        case 2: instr_cmp_alu(instr); break;
        case 3: instr_cmn_reg(instr); break;
    }
}

static void dispatch_alu_43(uint16_t instr) {
    switch ((instr >> 6) & 0x3) {
        case 0: instr_bitwise_orr(instr); break;
        case 1: instr_muls(instr); break;
        case 2: instr_bitwise_bic(instr); break;
        case 3: instr_bitwise_mvn(instr); break;
    }
}

/* Special data processing / branch exchange (0x44-0x47) */
static void dispatch_special_47(uint16_t instr) {
    if (instr & 0x80) {
        instr_blx(instr);
    } else {
        instr_bx(instr);
    }
}

/* Misc 16-bit: ADD/SUB SP (0xB0) */
static void dispatch_sp_b0(uint16_t instr) {
    if (instr & 0x80) {
        instr_sub_sp_imm7(instr);
    } else {
        instr_add_sp_imm7(instr);
    }
}

/* Sign/zero extend (0xB2) */
static void dispatch_extend_b2(uint16_t instr) {
    switch ((instr >> 6) & 0x3) {
        case 0: instr_sxth(instr); break;
        case 1: instr_sxtb(instr); break;
        case 2: instr_uxth(instr); break;
        case 3: instr_uxtb(instr); break;
    }
}

/* CPS instructions (0xB6) */
static void dispatch_cps_b6(uint16_t instr) {
    if (instr & 0x10) {
        instr_cpsid(instr);
    } else {
        instr_cpsie(instr);
    }
}

/* CBZ/CBNZ: 0xB1/0xB3 (CBZ) and 0xB9/0xBB (CBNZ)
 * encoding: bits[15:12]=1011, bit11=op(0=CBZ,1=CBNZ), bit9=i1,
 *           bits[7:3]=imm5, bits[2:0]=Rn
 * offset = ZeroExtend({i1, imm5, 0}) = (i1<<6)|(imm5<<1)
 * target = PC + 4 + offset  (PC = instruction addr + 4 in pipeline) */
static void dispatch_cbz(uint16_t instr) {
    uint32_t i1     = (instr >> 9) & 1;
    uint32_t imm5   = (instr >> 3) & 0x1F;
    uint32_t offset = (i1 << 6) | (imm5 << 1);
    uint8_t  Rn     = instr & 0x7;
    if (cpu.r[Rn] == 0) {
        cpu.r[15] += 4 + offset;
        pc_updated = 1;
    }
}

static void dispatch_cbnz(uint16_t instr) {
    uint32_t i1     = (instr >> 9) & 1;
    uint32_t imm5   = (instr >> 3) & 0x1F;
    uint32_t offset = (i1 << 6) | (imm5 << 1);
    uint8_t  Rn     = instr & 0x7;
    if (cpu.r[Rn] != 0) {
        cpu.r[15] += 4 + offset;
        pc_updated = 1;
    }
}

/* REV instructions (0xBA) */
static void dispatch_rev_ba(uint16_t instr) {
    switch ((instr >> 6) & 0x3) {
        case 0: instr_rev(instr); break;
        case 1: instr_rev16(instr); break;
        case 3: instr_revsh(instr); break;
        default: instr_unimplemented(instr); break;
    }
}

/* Hints (0xBF): low nibble 0 => NOP-compatible hint, else IT.
 * The old code keyed on bits[7:4] alone, so e.g. `it cc` (0xBF38)
 * decoded as WFI and put the core to sleep (littleos_pico2 froze
 * in SDK PLL setup). */
static void dispatch_hints_bf(uint16_t instr) {
    if ((instr & 0x000F) != 0) {
        instr_it(instr);
        return;
    }
    uint8_t op = (instr >> 4) & 0xF;
    switch (op) {
        case 0x0: instr_nop(instr); break;
        case 0x1: instr_yield(instr); break;
        case 0x2: instr_wfe(instr); break;
        case 0x3: instr_wfi(instr); break;
        case 0x4: instr_sev(instr); break;
        default:  instr_nop(instr); break; /* CSDB etc.: treated as NOP */
    }
}

/* ADD Rd, SP, #imm8 (0xA8-0xAF) */
static void dispatch_add_sp_rd(uint16_t instr) {
    uint8_t rd = (instr >> 8) & 0x07;
    uint8_t imm8 = instr & 0xFF;
    cpu.r[rd] = cpu.r[13] + (imm8 << 2);
}

static void init_dispatch_table(void) {
    /* Default all to unimplemented */
    for (int i = 0; i < 256; i++) {
        dispatch_table[i] = instr_unimplemented;
    }

    /* LSLS Rd, Rm, #imm5: 000 00xxx */
    for (int i = 0x00; i <= 0x07; i++) dispatch_table[i] = instr_shift_logical_left;

    /* LSRS Rd, Rm, #imm5: 000 01xxx */
    for (int i = 0x08; i <= 0x0F; i++) dispatch_table[i] = instr_shift_logical_right;

    /* ASRS Rd, Rm, #imm5: 000 10xxx */
    for (int i = 0x10; i <= 0x17; i++) dispatch_table[i] = instr_shift_arithmetic_right;

    /* ADDS Rd, Rn, Rm: 000 110xx */
    dispatch_table[0x18] = instr_adds_reg_reg;
    dispatch_table[0x19] = instr_adds_reg_reg;

    /* SUBS Rd, Rn, Rm: 000 111xx (actually 0x1A-0x1B) */
    dispatch_table[0x1A] = instr_sub_reg_reg;
    dispatch_table[0x1B] = instr_sub_reg_reg;

    /* ADDS Rd, Rn, #imm3: 000 11100-11101 -> 0x1C-0x1D */
    dispatch_table[0x1C] = instr_adds_imm3;
    dispatch_table[0x1D] = instr_adds_imm3;

    /* SUBS Rd, Rn, #imm3: 0x1E-0x1F */
    dispatch_table[0x1E] = instr_subs_imm3;
    dispatch_table[0x1F] = instr_subs_imm3;

    /* MOVS Rd, #imm8: 001 00xxx */
    for (int i = 0x20; i <= 0x27; i++) dispatch_table[i] = instr_movs_imm8;

    /* CMP Rn, #imm8: 001 01xxx */
    for (int i = 0x28; i <= 0x2F; i++) dispatch_table[i] = instr_cmp_imm8;

    /* ADDS Rd, #imm8: 001 10xxx */
    for (int i = 0x30; i <= 0x37; i++) dispatch_table[i] = instr_adds_imm8;

    /* SUBS Rd, #imm8: 001 11xxx */
    for (int i = 0x38; i <= 0x3F; i++) dispatch_table[i] = instr_subs_imm8;

    /* ALU operations: 010000xx */
    dispatch_table[0x40] = dispatch_alu_40;
    dispatch_table[0x41] = dispatch_alu_41;
    dispatch_table[0x42] = dispatch_alu_42;
    dispatch_table[0x43] = dispatch_alu_43;

    /* Special data / branch exchange: 010001xx */
    dispatch_table[0x44] = instr_add_reg_high;
    dispatch_table[0x45] = instr_cmp_reg_reg;
    dispatch_table[0x46] = instr_mov_high_reg;
    dispatch_table[0x47] = dispatch_special_47;

    /* LDR Rd, [PC, #imm8]: 01001xxx */
    for (int i = 0x48; i <= 0x4F; i++) dispatch_table[i] = instr_ldr_pc_imm8;

    /* Register-offset load/store: 0101 xxx */
    dispatch_table[0x50] = instr_str_reg_offset;
    dispatch_table[0x51] = instr_str_reg_offset;
    dispatch_table[0x52] = instr_strh_reg_offset;
    dispatch_table[0x53] = instr_strh_reg_offset;
    dispatch_table[0x54] = instr_strb_reg_offset;
    dispatch_table[0x55] = instr_strb_reg_offset;
    dispatch_table[0x56] = instr_ldrsb_reg_offset;
    dispatch_table[0x57] = instr_ldrsb_reg_offset;
    dispatch_table[0x58] = instr_ldr_reg_offset;
    dispatch_table[0x59] = instr_ldr_reg_offset;
    dispatch_table[0x5A] = instr_ldrh_reg_offset;
    dispatch_table[0x5B] = instr_ldrh_reg_offset;
    dispatch_table[0x5C] = instr_ldrb_reg_offset;
    dispatch_table[0x5D] = instr_ldrb_reg_offset;
    dispatch_table[0x5E] = instr_ldrsh_reg_offset;
    dispatch_table[0x5F] = instr_ldrsh_reg_offset;

    /* STR Rd, [Rn, #imm5]: 0110 0xxx */
    for (int i = 0x60; i <= 0x67; i++) dispatch_table[i] = instr_str_imm5;

    /* LDR Rd, [Rn, #imm5]: 0110 1xxx */
    for (int i = 0x68; i <= 0x6F; i++) dispatch_table[i] = instr_ldr_imm5;

    /* STRB Rd, [Rn, #imm5]: 0111 0xxx */
    for (int i = 0x70; i <= 0x77; i++) dispatch_table[i] = instr_strb_imm5;

    /* LDRB Rd, [Rn, #imm5]: 0111 1xxx */
    for (int i = 0x78; i <= 0x7F; i++) dispatch_table[i] = instr_ldrb_imm5;

    /* STRH Rd, [Rn, #imm5]: 1000 0xxx */
    for (int i = 0x80; i <= 0x87; i++) dispatch_table[i] = instr_strh_imm5;

    /* LDRH Rd, [Rn, #imm5]: 1000 1xxx */
    for (int i = 0x88; i <= 0x8F; i++) dispatch_table[i] = instr_ldrh_imm5;

    /* STR Rd, [SP, #imm8]: 1001 0xxx */
    for (int i = 0x90; i <= 0x97; i++) dispatch_table[i] = instr_str_sp_imm8;

    /* LDR Rd, [SP, #imm8]: 1001 1xxx */
    for (int i = 0x98; i <= 0x9F; i++) dispatch_table[i] = instr_ldr_sp_imm8;

    /* ADR Rd, label: 1010 0xxx */
    for (int i = 0xA0; i <= 0xA7; i++) dispatch_table[i] = instr_adr;

    /* ADD Rd, SP, #imm8: 1010 1xxx */
    for (int i = 0xA8; i <= 0xAF; i++) dispatch_table[i] = dispatch_add_sp_rd;

    /* Miscellaneous 16-bit instructions: 1011 xxxx */
    dispatch_table[0xB0] = dispatch_sp_b0;
    dispatch_table[0xB1] = dispatch_cbz;   /* CBZ i1=0 */
    dispatch_table[0xB2] = dispatch_extend_b2;
    dispatch_table[0xB3] = dispatch_cbz;   /* CBZ i1=1 */
    dispatch_table[0xB4] = instr_push;
    dispatch_table[0xB5] = instr_push;
    dispatch_table[0xB6] = dispatch_cps_b6;
    dispatch_table[0xB9] = dispatch_cbnz;  /* CBNZ i1=0 */
    dispatch_table[0xBA] = dispatch_rev_ba;
    dispatch_table[0xBB] = dispatch_cbnz;  /* CBNZ i1=1 */
    dispatch_table[0xBC] = instr_pop;
    dispatch_table[0xBD] = instr_pop;
    dispatch_table[0xBE] = instr_bkpt;
    dispatch_table[0xBF] = dispatch_hints_bf;

    /* STMIA Rn!, {reglist}: 1100 0xxx */
    for (int i = 0xC0; i <= 0xC7; i++) dispatch_table[i] = instr_stmia;

    /* LDMIA Rn!, {reglist}: 1100 1xxx */
    for (int i = 0xC8; i <= 0xCF; i++) dispatch_table[i] = instr_ldmia;

    /* B{cond}: 1101 cccc (conditions 0-13) */
    for (int i = 0xD0; i <= 0xDD; i++) dispatch_table[i] = instr_bcond;
    /* 0xDE: UDF (permanently undefined) */
    dispatch_table[0xDE] = instr_udf;
    /* 0xDF: SVC */
    dispatch_table[0xDF] = instr_svc;

    /* B (unconditional): 1110 0xxx */
    for (int i = 0xE0; i <= 0xE7; i++) dispatch_table[i] = instr_b_uncond;

    /* 32-bit instruction prefixes (0xE8-0xEF, 0xF0-0xFF) are handled
     * separately in cpu_step before the dispatch table lookup */
}

/* ========================================================================
 * Single-Core Initialization & Reset
 * ======================================================================== */

void cpu_init(void) {
    memset(cpu.r, 0, sizeof(cpu.r));
    cpu.xpsr = 0x01000000; /* Thumb bit */
    cpu.step_count = 0;
    cpu.debug_enabled = 0;
    cpu.current_irq = 0xFFFFFFFF;
    cpu.primask = 0;
    cpu.basepri = 0;
    cpu.control = 0;
    cpu.sp_msp = 0;
    cpu.sp_psp = 0;
    cpu.is_nonsecure = 0; /* TrustZone: reset enters Secure state */
    cpu.it_base = 0;
    cpu.it_mask = 0;
    cpu.it_pos = 0;
    cpu.it_len = 0;
    cpu.it_suppress = 0;
    memset(cpu.vfp_s, 0, sizeof(cpu.vfp_s));
    cpu.vfp_fpscr = 0;
    cpu.mve_vpr = 0;
    cpu.dcp_x = 0;
    cpu.dcp_y = 0;
    cpu.dcp_ef = 0;
    cpu.dcp_from_int = 0;
    cpu.dcp_rmode = 0;
    cpu.dcp_ns_x = 0;
    cpu.dcp_ns_y = 0;
    cpu.dcp_ns_ef = 0;
    cpu.dcp_ns_from_int = 0;
    cpu.dcp_ns_rmode = 0;
    cpu.dcp_ns_wxms_lo = 0;
    cpu.dcp_ns_wxms_seen = 0;
    cpu.dcp_ns_pending_valid = 0;
    cpu.dcp_ns_pending = 0;
    /* Emulator boots at the guest vector table, i.e. after the real
     * bootrom has seeded both RCP salts (SS3.6.3.1). */
    rcp_bootrom_init();
    cpu.vtor = 0x10000100;

    /* Initialize memory bus to use cpu.ram */
    mem_set_ram_ptr(cpu.ram, RAM_BASE, RAM_SIZE);

    /* Initialize timing lookup table */
    if (!timing_lut_initialized) {
        timing_init_lut();
    }

    /* Initialize dispatch table */
    if (!dispatch_initialized) {
        init_dispatch_table();
        dispatch_initialized = 1;
    }

    /* Initialize JIT terminal bitmap */
    if (!jit_terminal_init_done) {
        jit_terminal_init();
    }

    /* Initialize decoded instruction cache */
    icache_init();
}

void cpu_reset_from_flash(void) {
    cpu.vtor = FLASH_BASE + 0x100;

    uint32_t initial_sp = mem_read32(cpu.vtor + 0x00);
    uint32_t reset_vector = mem_read32(cpu.vtor + 0x04);

    if (initial_sp < RAM_BASE || initial_sp > mem_ram_top()) {
        fprintf(stderr, "[Boot] ERROR: Invalid SP 0x%08X (not in RAM 0x%08X-0x%08X)\n",
               initial_sp, RAM_BASE, mem_ram_top());
        cpu.r[15] = 0xFFFFFFFF;
        return;
    }

    if ((reset_vector & 0x1) == 0) {
        fprintf(stderr, "[Boot] ERROR: Invalid reset vector 0x%08X (Thumb bit not set)\n",
               reset_vector);
        cpu.r[15] = 0xFFFFFFFF;
        return;
    }

    cpu.r[13] = initial_sp;
    cpu.sp_msp = initial_sp;
    cpu.sp_psp = initial_sp; /* bootrom leaves PSP = initial SP */
    cpu.basepri = 0;
    cpu.r[15] = reset_vector & ~1u;
    cpu.r[14] = 0xFFFFFFFF;
    cpu.xpsr = 0x01000000;
    cpu.is_nonsecure = 0; /* reset always enters Secure state */

    fprintf(stderr, "[Boot] Reset complete:\n");
    fprintf(stderr, "[Boot] VTOR = 0x%08X\n", cpu.vtor);
    fprintf(stderr, "[Boot] SP = 0x%08X\n", cpu.r[13]);
    fprintf(stderr, "[Boot] PC = 0x%08X\n", cpu.r[15]);
    fprintf(stderr, "[Boot] xPSR = 0x%08X\n", cpu.xpsr);
}

/* Allow execution from both flash and RAM */
int cpu_is_halted(void) {
    uint32_t pc = cpu.r[15];

    if (pc == 0xFFFFFFFF) {
        return 1;
    }

    /* Execute from ROM */
    if (pc < ROM_SIZE) {
        return 0;
    }

    /* Execute from flash */
    if (pc >= FLASH_BASE && pc < FLASH_BASE + qdev_flash_window_size()) {
        return 0;
    }

    /* Execute from RAM (window follows active SRAM size: 520KB on RP2350) */
    if (pc >= RAM_BASE && pc < mem_ram_top()) {
        return 0;
    }

    /* Execute from XIP cache-as-SRAM (arch window, mode-aware) */
    if (!membus_rp2350_mode &&
        pc >= XIP_SRAM_BASE && pc < XIP_SRAM_BASE + XIP_SRAM_SIZE) {
        return 0;
    }
    if (membus_rp2350_mode &&
        pc >= RP2350_XIP_SRAM_BASE_U &&
        pc < RP2350_XIP_SRAM_BASE_U + XIP_SRAM_SIZE) {
        return 0;
    }

    return 1;
}

/* ========================================================================
 * IT-Block (If-Then) Predication Helpers
 *
 * Thumb-2 IT sets predication state consumed by up to 4 following
 * instructions. Straight-line blocks (what compilers emit) are handled
 * exactly; exception entry/return save/restore the state across nesting
 * (handlers run fresh). Taken branches inside a block are not generated
 * by compilers and abandon the block implicitly on real HW; we do not
 * track those (documented limitation).
 * Mask decoding (verified against arm-none-eabi-as: ite hi=0xBF8C,
 * itt hi=0xBF84, itte cc=0xBF3A, itete hi=0xBF8B): block length is
 * 4 - ctz(mask); follower 1 uses the base cond; follower i (i>=2) uses
 * the base cond iff mask bit (4-i) EQUALS firstcond bit 0 (HW shifts the
 * mask bit into cond<0>), else the inverted cond. The old absolute
 * `if (!then_bit)` rule broke even conds (e.g. newlib _sbrk ITE HI).
 * Flag rule (ARM ARM): 16-bit insns in a block do NOT update NZCV,
 * except CMP/CMN/TST; 32-bit insns honor S. Enforced via it_suppress
 * (save/restore NZCV around 16-bit predicated dispatch in cpu_step).
 * ======================================================================== */

/* Clear predication state (fresh block boundary) */
static inline void it_clear(void) {
    cpu.it_base = 0;
    cpu.it_mask = 0;
    cpu.it_pos = 0;
    cpu.it_len = 0;
    cpu.it_suppress = 0;
}

/* Count trailing zeros of a 4-bit mask (block length = 4 - ctz) */
static inline uint32_t it_mask_len(uint32_t mask) {
    uint32_t n = 0;
    while (n < 4 && ((mask & 1) == 0)) {
        mask >>= 1;
        n++;
    }
    return 4 - n;
}

/* Arm predication state from an IT instruction word (called by instr_it) */
void it_set_state(uint16_t instr) {
    cpu.it_base = (instr >> 4) & 0xF;
    cpu.it_mask = instr & 0xF;
    cpu.it_pos = 0;
    cpu.it_len = (uint8_t)it_mask_len(cpu.it_mask);
}

/* Check predication for the instruction at pc. Returns 1 if it must be
 * skipped (condition false). Consumes one IT slot as a side effect. */
static inline int it_check_skip(uint32_t pc) {
    if (cpu.it_len == 0) return 0;
    /* A nested IT restarts predication (UNPREDICTABLE on HW; be lenient) */
    uint16_t iw = cpu_fetch16_fast(pc);
    if ((iw >> 8) == 0xBF && (iw & 0x000F) != 0) return 0;
    uint8_t cond = cpu.it_base;
    if (cpu.it_pos > 0) {
        /* Then/Else is relative to firstcond<0>: "Then" means the mask bit
         * equals firstcond bit 0 (HW shifts the mask bit into cond<0>).
         * `ite hi` (mask 0xC) must give LS for slot 2; the old
         * `if (!then_bit)` form inverted this for even conds and broke
         * newlib _sbrk (ITE HI + STRLS never executed -> malloc NULL). */
        uint8_t te_bit = (cpu.it_mask >> (4 - cpu.it_pos)) & 1;
        if (te_bit != (cpu.it_base & 1)) cond ^= 1;
    }
    int pass = t32_check_cond(cond);
    cpu.it_pos++;
    if (cpu.it_pos >= cpu.it_len) {
        cpu.it_len = 0;
        cpu.it_pos = 0;
    }
    return !pass;
}

/* ========================================================================
 * Single-Core Exception Handling
 * ======================================================================== */

/* Per-core exception nesting: use active core's exception_stack/exception_depth */

/* Callee-saved snapshot across exceptions (see cpu_exception_entry).
 * Indexed by core and nesting slot; written on entry, verified on
 * return-to-thread. */
static uint32_t exc_callee_saved[2][MAX_EXCEPTION_DEPTH][8];
static uint32_t exc_callee_vec[2][MAX_EXCEPTION_DEPTH];
/* Note: no per-slot entry-EXC_RETURN snapshot is kept for tail-chain:
 * the tail-chained handler's LR is the return value that triggered
 * the exception return (see cpu_exception_return), which may differ
 * from the entry LR when a handler switches context. */

/* BASEPRI masking (ARMv8-M): a nonzero BASEPRI blocks configurable
 * exceptions with priority >= BASEPRI. Only modelled in RP2350 mode
 * (M33); M0+ has no BASEPRI. FreeRTOS relies on this during scheduler
 * start (SysTick/PendSV must not fire while BASEPRI is raised). */
static inline int basepri_blocks_pri(uint32_t pri) {
    return membus_rp2350_mode && cpu.basepri != 0 && pri >= cpu.basepri;
}

/* Banked MSP/PSP: r[13] is the active SP. Handler mode always uses
 * MSP; Thread mode uses PSP iff CONTROL.SPSEL (bit1) is set. The
 * inactive bank's value lives in cpu.sp_msp/cpu.sp_psp. CONTROL bit0
 * is nPRIV (ARM spec; this emulator previously used bit1 for nPRIV,
 * which is SPSEL — CONTROL=2 from a real RTOS means privileged+PSP). */
int cpu_sp_active_is_psp(void) {
    return cpu.current_irq == 0xFFFFFFFFu && (cpu.control & 2u) != 0;
}
uint32_t cpu_sp_msp_read(void) {
    return cpu_sp_active_is_psp() ? cpu.sp_msp : cpu.r[13];
}
uint32_t cpu_sp_psp_read(void) {
    return cpu_sp_active_is_psp() ? cpu.r[13] : cpu.sp_psp;
}
void cpu_sp_msp_write(uint32_t v) {
    if (cpu_sp_active_is_psp()) cpu.sp_msp = v; else cpu.r[13] = v;
}
void cpu_sp_psp_write(uint32_t v) {
    if (cpu_sp_active_is_psp()) cpu.r[13] = v; else cpu.sp_psp = v;
}
void cpu_sp_control_write(uint32_t v) {
    uint32_t nv = v & 0x3u;
    /* SPSEL switches the active stack in Thread mode only (in
     * Handler mode the bit is stored but the MSP stays active; a
     * later exception return to Thread overwrites SPSEL from
     * EXC_RETURN[2] anyway). */
    if (cpu.current_irq == 0xFFFFFFFFu &&
        ((cpu.control & 2u) != 0) != ((nv & 2u) != 0)) {
        if (nv & 2u) { cpu.sp_msp = cpu.r[13]; cpu.r[13] = cpu.sp_psp; }
        else         { cpu.sp_psp = cpu.r[13]; cpu.r[13] = cpu.sp_msp; }
    }
    cpu.control = nv;
}

void cpu_exception_entry(uint32_t vector_num) {
    int ac = get_active_core();
    uint32_t etm_ret_pc = cpu.r[15]; /* ETM: preferred exception return PC */
    uint32_t *exception_stack = cores[ac].exception_stack;
    int *p_exception_depth = &cores[ac].exception_depth;
    /* TrustZone: save the interrupted world (restored by
     * cpu_exception_return from tz_exc_ns[slot]). A SecureFault /
     * escalated fault taken from Non-secure state enters its handler
     * in the Secure world (tz_force_secure_entry, set by
     * tz_raise_secure_fault); all other entries keep the interrupted
     * world. The vector fetch + stacking below run with the gates
     * bypassed in Secure state so they cannot themselves fault. */
    /* Interrupted-context stack/mode, captured before current_irq
     * is overwritten below: frame goes on PSP for Thread+SPSEL,
     * MSP otherwise; EXC_RETURN encodes it (F1 handler/MSP,
     * F9 thread/MSP, FD thread/PSP). */
    int src_is_handler = (cpu.current_irq != 0xFFFFFFFFu);
    int src_is_psp = (!src_is_handler && (cpu.control & 2u) != 0);
    /* ARMv8-M extended (FP) frame: on RP2350 with the FPU enabled
     * (CPACR) and automatic FP stacking on (FPCCR.ASPEN — FreeRTOS
     * ARM_CM33 sets it in its SVC scheduler-start handler, whose own
     * stacked-PC read at frame+0x18 assumes the basic frame before
     * that), hardware stacks s0-s15+FPSCR under the basic frame and
     * returns FType=0 in EXC_RETURN (E1/E9/ED). RTOS PendSV handlers key
     * their s16-s31 save/restore off that bit (vstmdbeq/vldmiaeq):
     * with the old always-basic F1/F9/FD here, the guest never saved
     * FP callee-saved regs across task switches, so tasks clobbered
     * each other's s16-s31 in the shared vfp_s array (SliderMC
     * planner dt stuck at 0: task_planner's 0.001f constant in s16
     * was overwritten between iterations). M0+ has no FPU: basic. */
    int ext_frame = membus_rp2350_mode && cpacr_vfp_allowed() &&
                    (nvic_states[ac].fpccr & SCB_FPCCR_ASPEN);
    uint32_t exc_lr = src_is_handler ? 0xFFFFFFF1u
                      : src_is_psp ? 0xFFFFFFFDu : 0xFFFFFFF9u;
    if (ext_frame) exc_lr &= ~0x10u; /* FType=0: E1/E9/ED */
    uint32_t tz_saved_ns = cpu.is_nonsecure;
    uint32_t tz_target_ns = tz_force_secure_entry ? 0 : tz_saved_ns;
    tz_force_secure_entry = 0;
    cpu.is_nonsecure = 0;
    tz_bypass_depth++;
    uint32_t vector_offset = vector_num * 4;
    uint32_t handler_addr = mem_read32(cpu.vtor + vector_offset);

    if (cpu.debug_enabled) {
        printf("[CPU] Exception %u: PC=0x%08X VTOR=0x%08X -> Handler=0x%08X (depth %d)\n",
               vector_num, cpu.r[15], cpu.vtor, handler_addr, *p_exception_depth);
    }

    /* ARMv6-M lockup: fault during HardFault (or equal/higher priority) = lockup.
     * HardFault has fixed priority -1. If we're already in HardFault and another
     * fault occurs, the real Cortex-M0+ enters lockup (core halts). */
    if (vector_num == EXC_HARDFAULT && cpu.current_irq != EXC_HARDFAULT) {
        /* Abnormal event worth one line even outside -debug: helps catch
         * guest crashes (e.g. M33 WiFi-path faults) without full tracing.
         * Extra fields disambiguate corrupt-vector (handler word bogus)
         * from phantom-branch (handler sane, opcode halves innocent):
         * H=vector-table HardFault word, W0/W1=faulting halfwords,
         * IT=base/mask/pos when inside an IT block. */
        uint32_t hf_handler = mem_read32(cpu.vtor + EXC_HARDFAULT * 4);
        uint32_t w0 = mem_read16(cpu.r[15]);
        uint32_t w1 = mem_read16(cpu.r[15] + 2);
        fprintf(stderr, "[CPU] HardFault: PC=0x%08X LR=0x%08X SP=0x%08X VTOR=0x%08X H=0x%08X W=0x%04X,0x%04X IT=%u/%u/%u\n",
                cpu.r[15], cpu.r[14], cpu.r[13], cpu.vtor, hf_handler,
                w0 & 0xFFFFu, w1 & 0xFFFFu,
                cores[ac].it_base, cores[ac].it_mask, cores[ac].it_pos);
    }
    if (vector_num == EXC_HARDFAULT && cpu.current_irq == EXC_HARDFAULT) {
        if (cpu.debug_enabled) {
            printf("[CPU] LOCKUP: double-fault (HardFault during HardFault) at PC=0x%08X\n",
                   cpu.r[15]);
        }
        cores[ac].is_halted = 1;
        { FILE *f = fopen("/tmp/picoemu_arena.bin", "w");
          if (f) {
            for (uint32_t a = 0x20004F2Cu; a < 0x20043A8Cu; a += 4) {
              uint32_t w = mem_read32(a);
              if (w >= 0x20043900u && w <= 0x20045000u) fprintf(f, "%08X: %08X\n", a, w);
            }
            fclose(f);
          } }
        cpu.r[15] = 0xFFFFFFFF;
        tz_bypass_depth--;
        cpu.is_nonsecure = tz_target_ns;
        return;
    }

    if (vector_num < 32) {
        nvic_exc_set(&nvic_states[ac], vector_num);
    } else {
        nvic_states[ac].active_exceptions_hi |= (1u << (vector_num - 32));
    }

    /* Push previous exception onto nesting stack */
    if (*p_exception_depth < MAX_EXCEPTION_DEPTH) {
        exception_stack[*p_exception_depth] = cpu.current_irq;
        cores[ac].tz_exc_ns[*p_exception_depth] = (uint8_t)tz_saved_ns;
        cores[ac].it_stack[*p_exception_depth] =
            (uint32_t)cpu.it_base | ((uint32_t)cpu.it_mask << 4) |
            ((uint32_t)cpu.it_pos << 8) | ((uint32_t)cpu.it_len << 12);
        (*p_exception_depth)++;
    }
    /* Handlers start with fresh predication state */
    it_clear();

    /* Exception entry clears the local exclusive monitor (ARM rule) */
    arm_excl_clear(get_active_core());

    cpu.current_irq = vector_num;

    if (vector_num >= 16 && (vector_num - 16) < NUM_EXTERNAL_IRQS_M33) {
        nvic_bit_set(nvic_states[ac].iabr, vector_num - 16);
    }

    /* src_is_psp/exc_lr were captured at function entry (before
     * current_irq was overwritten). The frame lands on the stack
     * active in the interrupted context, then the handler runs on
     * MSP. Previously entry always pushed on the single SP and
     * always returned F9, so an RTOS task on PSP got its frame on
     * the wrong stack, MRS PSP read 0, and the PendSV context
     * switch saved registers to 0xFFFFFFE0 (SliderMC crash). */
    uint32_t sp = cpu.r[13];

    /* Save old xPSR (with previous IPSR), then update IPSR for the new exception */
    sp -= 4; mem_write32(sp, cpu.xpsr);
    cpu.xpsr = (cpu.xpsr & ~0x1FFu) | (vector_num & 0x1FFu);
    sp -= 4; mem_write32(sp, cpu.r[15]);
    sp -= 4; mem_write32(sp, cpu.r[14]);
    sp -= 4; mem_write32(sp, cpu.r[12]);
    sp -= 4; mem_write32(sp, cpu.r[3]);
    sp -= 4; mem_write32(sp, cpu.r[2]);
    sp -= 4; mem_write32(sp, cpu.r[1]);
    sp -= 4; mem_write32(sp, cpu.r[0]);
    if (ext_frame) {
        /* Extended part below the basic frame: FPSCR, then s15..s0,
         * so the frame reads s0..s15, FPSCR, r0..r12, lr, pc, xPSR
         * ascending from the new SP (25 words total). */
        sp -= 4; mem_write32(sp, cpu.vfp_fpscr);
        for (int i = 15; i >= 0; i--) { sp -= 4; mem_write32(sp, cpu.vfp_s[i]); }
    }

    /* Switch to the handler stack (MSP): if the frame went onto
     * PSP, PSP becomes inactive (banked) and r13 becomes MSP;
     * otherwise MSP stays active at the frame. */
    if (src_is_psp) {
        cpu.sp_psp = sp;
        cpu.r[13] = cpu.sp_msp;
    } else {
        cpu.r[13] = sp;
    }

    if (cpu.debug_enabled) {
        printf("[CPU] Context saved, frame SP=0x%08X handler SP=0x%08X\n", sp, cpu.r[13]);
    }

    /* ================================================================
     * Late-arriving: during stacking, a higher-priority exception may
     * have become pending.  If so, service it instead — the stacked
     * frame is valid for the original return, only the handler changes.
     * ================================================================ */
    if (!cpu.primask && !cpu.faultmask) {
        nvic_state_t *ns = &nvic_states[ac];
        uint8_t our_pri = nvic_get_exception_priority(vector_num);
        uint32_t late_vector = 0xFFFFFFFF;

        uint32_t pending_irq = nvic_get_pending_irq();
        if (pending_irq != 0xFFFFFFFF) {
            uint8_t pri = ns->priority[pending_irq] & nvic_priority_mask();
            if (pri < our_pri && !basepri_blocks_pri(pri)) late_vector = pending_irq + 16;
        }
        if (late_vector == 0xFFFFFFFF && systick_states[ac].pending) {
            uint8_t pri = nvic_get_exception_priority(EXC_SYSTICK);
            if (pri < our_pri && !basepri_blocks_pri(pri)) late_vector = EXC_SYSTICK;
        }

        if (late_vector != 0xFFFFFFFF) {
            /* Late-arriving: switch to higher-priority handler.
             * The stacked frame stays valid; just change which handler runs. */
            nvic_exc_clear(&nvic_states[ac], vector_num);
            if (vector_num >= 16 && (vector_num - 16) < NUM_EXTERNAL_IRQS_M33)
                nvic_bit_clear(nvic_states[ac].iabr, vector_num - 16);

            /* Re-pend the original exception */
            if (vector_num >= 16 && vector_num != EXC_SYSTICK && vector_num != EXC_PENDSV)
                nvic_set_pending(vector_num - 16);
            else if (vector_num == EXC_SYSTICK)
                systick_states[ac].pending = 1;
            else if (vector_num == EXC_PENDSV)
                ns->pendsv_pending = 1;

            /* Clear pending for the late-arriving exception */
            if (late_vector >= 16 && late_vector != EXC_SYSTICK && late_vector != EXC_PENDSV)
                nvic_clear_pending(late_vector - 16);
            else if (late_vector == EXC_SYSTICK)
                systick_states[ac].pending = 0;
            else if (late_vector == EXC_PENDSV)
                ns->pendsv_pending = 0;

            /* Switch to the late-arriving handler */
            cpu.current_irq = late_vector;
            nvic_exc_set(&nvic_states[ac], late_vector);
            if (late_vector >= 16 && (late_vector - 16) < NUM_EXTERNAL_IRQS_M33)
                nvic_bit_set(nvic_states[ac].iabr, late_vector - 16);

            handler_addr = mem_read32(cpu.vtor + late_vector * 4);
            cpu.xpsr = (cpu.xpsr & ~0x1FFu) | (late_vector & 0x1FFu);
            vector_num = late_vector;

            if (cpu.debug_enabled)
                printf("[CPU] LATE-ARRIVING: switched to higher-priority vec %u\n", late_vector);
        }
    }

    cpu.r[15] = handler_addr & ~1u;
    cpu.r[14] = exc_lr;

    /* Entry sequence done: apply the handler's world (see head note). */
    tz_bypass_depth--;
    cpu.is_nonsecure = tz_target_ns;

    /* IRQ latency profiling: record handler entry time */
    if (__builtin_expect(irq_latency_enabled, 0) && vector_num >= 16) {
        irq_latency_enter(vector_num - 16);
    }

    /* Callee-saved integrity snapshot: handlers (compiled code) must
     * preserve r4-r11 across the exception by ABI. Snapshot here;
     * cpu_exception_return compares on real return-to-thread. Any
     * mismatch is an emulator stacking/unstacking or LDM/STM bug, and
     * previously surfaced as a delayed wild branch (M33 I2C HardFault:
     * r6 clobbered across TIMER preemption, faulting much later at
     * `blx r6`). Check is 8 compares per return — negligible. */
    {
        int slot = *p_exception_depth - 1;
        if (slot >= 0 && slot < MAX_EXCEPTION_DEPTH) {
            for (int i = 0; i < 8; i++)
                exc_callee_saved[ac][slot][i] = cpu.r[4 + i];
            exc_callee_vec[ac][slot] = vector_num;
        }
    }

    /* ETM: exception entry packet (vector_num is final after any
     * late-arriving switch; handler is cpu.r[15]). The EL context
     * element (Handler=EL3) precedes it (devtools.c). */
    if (__builtin_expect(etm_trace_active, 0)) {
        etm_observe_arm_el(ac, 3u);
        etm_observe_exception_entry(ac, vector_num, etm_ret_pc, cpu.r[15]);
    }
}

void cpu_exception_return(uint32_t lr_value) {
    int ac = get_active_core();
    uint32_t *exception_stack = cores[ac].exception_stack;
    int *p_exception_depth = &cores[ac].exception_depth;
    uint32_t return_mode = lr_value & 0x0F;

    /* TrustZone: unstacking below must not fault (the frame may sit in
     * memory attributed to the other world); run it bypassed/Secure,
     * then restore the world saved at exception entry (tz_exc_ns).
     * Tail-chaining keeps the current handler world (saved_ns). */
    uint32_t tz_handler_ns = cpu.is_nonsecure;
    tz_bypass_depth++;
    cpu.is_nonsecure = 0;

    if (cpu.debug_enabled) {
        printf("[CPU] >>> EXCEPTION RETURN START: LR=0x%08X mode=0x%X SP=0x%08X\n",
               lr_value, return_mode, cpu.r[13]);
    }

    if (return_mode == 0x9 || return_mode == 0x1 || return_mode == 0xD) {

        /* ================================================================
         * Tail-chaining: before unstacking, check if another exception is
         * pending with sufficient priority.  If so, skip the unstack/restack
         * and jump directly to the new handler — saves 12 cycles on real HW.
         * ================================================================ */
        if (!cpu.primask && !cpu.faultmask) {
            nvic_state_t *ns = &nvic_states[ac];
            /* Determine what our priority will be after returning */
            uint8_t return_pri = 0xFF;
            if (*p_exception_depth > 0) {
                uint32_t prev_irq = exception_stack[*p_exception_depth - 1];
                if (prev_irq != 0xFFFFFFFF)
                    return_pri = nvic_get_exception_priority(prev_irq);
            }

            /* Check for pending exceptions that can preempt the return context */
            uint32_t pending_irq = nvic_get_pending_irq();
            uint32_t tail_vector = 0xFFFFFFFF;

            if (pending_irq != 0xFFFFFFFF) {
                uint8_t pri = ns->priority[pending_irq] & nvic_priority_mask();
                if (pri < return_pri && !basepri_blocks_pri(pri)) tail_vector = pending_irq + 16;
            }
            if (tail_vector == 0xFFFFFFFF && systick_states[ac].pending) {
                uint8_t pri = nvic_get_exception_priority(EXC_SYSTICK);
                if (pri < return_pri && !basepri_blocks_pri(pri)) tail_vector = EXC_SYSTICK;
            }
            if (tail_vector == 0xFFFFFFFF && ns->pendsv_pending) {
                uint8_t pri = nvic_get_exception_priority(EXC_PENDSV);
                if (pri < return_pri && !basepri_blocks_pri(pri)) tail_vector = EXC_PENDSV;
            }

            if (tail_vector != 0xFFFFFFFF) {
                /* Tail-chain: clear current exception, enter new one without unstacking */
                uint32_t cur_vec = cpu.current_irq;
                if (cur_vec >= 16 && (cur_vec - 16) < NUM_EXTERNAL_IRQS_M33)
                    nvic_bit_clear(nvic_states[ac].iabr, cur_vec - 16);
                nvic_exc_clear(&nvic_states[ac], cur_vec);

                /* Clear the pending bit for the tail-chained exception */
                if (tail_vector >= 16 && tail_vector != EXC_SYSTICK && tail_vector != EXC_PENDSV)
                    nvic_clear_pending(tail_vector - 16);
                else if (tail_vector == EXC_SYSTICK)
                    systick_states[ac].pending = 0;
                else if (tail_vector == EXC_PENDSV)
                    ns->pendsv_pending = 0;

                /* Update current exception to the new one (no stack change) */
                cpu.current_irq = tail_vector;
                nvic_exc_set(&nvic_states[ac], tail_vector);
                if (tail_vector >= 16 && (tail_vector - 16) < NUM_EXTERNAL_IRQS_M33)
                    nvic_bit_set(nvic_states[ac].iabr, tail_vector - 16);

                /* Jump to the new handler. LR is the EXC_RETURN value
                 * that triggered this return (lr_value, the PC-load
                 * value), NOT the entry snapshot: a handler may return
                 * to a different context than it interrupted, e.g.
                 * FreeRTOS vPortStartFirstTask (SVC entry LR=F9 on MSP,
                 * bx <first-task LR=FD> after MSR PSP to the task
                 * frame). Hardware tail-chains with that return value,
                 * so the pending handler's eventual return unstacks
                 * the frame the return selected (task PSP frame).
                 * Using the entry LR (F9/MSP) here restored the
                 * abandoned SVC frame (SliderMC scheduler-start
                 * thread, PC=0x10018616) as a task. In the ordinary
                 * case lr_value == entry LR, so this is unchanged.
                 * The callee snapshot stays the interrupted thread's,
                 * only its vec label follows the active handler. */
                {
                    int tslot = *p_exception_depth - 1;
                    cpu.r[14] = lr_value;
                    if (tslot >= 0 && tslot < MAX_EXCEPTION_DEPTH)
                        exc_callee_vec[ac][tslot] = tail_vector;
                }
                uint32_t handler = mem_read32(cpu.vtor + tail_vector * 4);
                cpu.r[15] = handler & ~1u;
                cpu.xpsr = (cpu.xpsr & ~0x1FFu) | (tail_vector & 0x1FFu);

                if (cpu.debug_enabled)
                    printf("[CPU] TAIL-CHAIN: vec %u → vec %u (skip unstack/restack)\n",
                           cur_vec, tail_vector);
                /* ETM: tail-chained entry (no exception-return element);
                 * stacked PC is the preferred return address (frame is
                 * on MSP for F1/F9, on PSP for FD). */
                if (__builtin_expect(etm_trace_active, 0)) {
                    uint32_t frame_sp = (cpu.r[14] & 4u) ? cpu_sp_psp_read() : cpu.r[13];
                    /* Stacked PC offset: basic frame +24, extended +92. */
                    uint32_t pc_off = (cpu.r[14] & 0x10u) ? 24u : 92u;
                    /* Tail-chain stays in Handler mode (EL3->EL3):
                     * the EL observe is a no-change there by design. */
                    etm_observe_arm_el(ac, 3u);
                    etm_observe_exception_entry(ac, tail_vector,
                                                mem_read32(frame_sp + pc_off),
                                                cpu.r[15]);
                }
                tz_bypass_depth--;
                cpu.is_nonsecure = tz_handler_ns;
                return;
            }
        }

        /* Normal exception return: unstack the frame from the stack
         * EXC_RETURN selects (bit2: 1=PSP, 0=MSP) — for a PendSV
         * context switch that is the *new* task's PSP, which the
         * handler set with MSR PSP, not the handler's own MSP. */
        int target_is_psp = (lr_value & 4u) != 0;
        uint32_t handler_msp = cpu_sp_msp_read();
        uint32_t sp = target_is_psp ? cpu_sp_psp_read() : handler_msp;
        int returning_to_thread =
            (cpu.current_irq == 0xFFFFFFFFu) ||
            (*p_exception_depth <= 0) ||
            (exception_stack[*p_exception_depth - 1] == 0xFFFFFFFFu);

        /* Callee-saved integrity: r4-r11 must be bit-identical to entry
         * (see cpu_exception_entry snapshot). Report, don't stop — the
         * guest fault that follows is the real symptom. PendSV (and
         * the SVC first-task launch) are exempt: they intentionally
         * restore another task's r4-r11, so comparing against the
         * interrupted thread's snapshot is a false alarm there. */
        {
            int slot = *p_exception_depth - 1;
            if (slot >= 0 && slot < MAX_EXCEPTION_DEPTH &&
                cpu.current_irq != EXC_PENDSV && cpu.current_irq != EXC_SVCALL) {
                for (int i = 0; i < 8; i++) {
                    if (cpu.r[4 + i] != exc_callee_saved[ac][slot][i]) {
                        fprintf(stderr,
                                "[CPU] CALLEE-CLOBBER vec=%u PC=0x%08X: r%d entry=0x%08X return=0x%08X\n",
                                exc_callee_vec[ac][slot], cpu.r[15], 4 + i,
                                exc_callee_saved[ac][slot][i], cpu.r[4 + i]);
                        break;
                    }
                }
            }
        }

        if (cpu.debug_enabled) {
            printf("[CPU] Popping frame from SP=0x%08X\n", sp);
        }

        /* Extended (FP) frame iff EXC_RETURN.FType==0 (bit4 clear);
         * guest-built first-task frames use basic FD/F9 (bit4 set). */
        int ext_frame = (lr_value & 0x10u) == 0;
        if (ext_frame) {
            for (int i = 0; i < 16; i++) { cpu.vfp_s[i] = mem_read32(sp); sp += 4; }
            cpu.vfp_fpscr = mem_read32(sp); sp += 4;
        }
        uint32_t r0 = mem_read32(sp); sp += 4;
        uint32_t r1 = mem_read32(sp); sp += 4;
        uint32_t r2 = mem_read32(sp); sp += 4;
        uint32_t r3 = mem_read32(sp); sp += 4;
        uint32_t r12 = mem_read32(sp); sp += 4;
        uint32_t lr = mem_read32(sp); sp += 4;
        uint32_t pc = mem_read32(sp); sp += 4;
        uint32_t xpsr = mem_read32(sp); sp += 4;

        if (cpu.debug_enabled) {
            printf("[CPU] Popped: R0=0x%08X R1=0x%08X R2=0x%08X R3=0x%08X\n",
                   r0, r1, r2, r3);
            printf("[CPU] Popped: R12=0x%08X LR=0x%08X PC=0x%08X xPSR=0x%08X\n",
                   r12, lr, pc, xpsr);
        }

        cpu.r[0] = r0;
        cpu.r[1] = r1;
        cpu.r[2] = r2;
        cpu.r[3] = r3;
        cpu.r[12] = r12;
        cpu.r[14] = lr;
        cpu.r[15] = pc & ~1u;
        cpu.xpsr = xpsr;
        /* Active stack after return: Thread gets the EXC_RETURN
         * stack (SPSEL follows bit2); a nested handler stays on MSP.
         * Refresh both banks so the inactive bank always holds the
         * last value of its stack. */
        if (returning_to_thread) {
            cpu.sp_msp = handler_msp;
            if (target_is_psp) cpu.sp_psp = sp;
            else               cpu.sp_msp = sp;
            cpu.r[13] = sp;
            cpu.control = (cpu.control & ~2u) | (target_is_psp ? 2u : 0u);
        } else {
            if (target_is_psp) cpu.sp_psp = sp;
            cpu.r[13] = target_is_psp ? handler_msp : sp;
        }

        if (cpu.debug_enabled) {
            printf("[CPU] RESTORED: PC now=0x%08X SP now=0x%08X\n",
                   cpu.r[15], cpu.r[13]);
        }

        if (cpu.current_irq != 0xFFFFFFFF) {
            uint32_t vector_num = cpu.current_irq;

            if (vector_num >= 16 && (vector_num - 16) < NUM_EXTERNAL_IRQS_M33) {
                nvic_bit_clear(nvic_states[ac].iabr, vector_num - 16);
            }

            nvic_exc_clear(&nvic_states[ac], vector_num);

            /* Pop previous exception from nesting stack */
            if (*p_exception_depth > 0) {
                (*p_exception_depth)--;
                cpu.current_irq = exception_stack[*p_exception_depth];
                uint32_t it = cores[ac].it_stack[*p_exception_depth];
                cpu.it_base = it & 0xF;
                cpu.it_mask = (it >> 4) & 0xF;
                cpu.it_pos = (it >> 8) & 0xF;
                cpu.it_len = (it >> 12) & 0xF;
                /* Restore the world the interrupted context ran in. */
                cpu.is_nonsecure = cores[ac].tz_exc_ns[*p_exception_depth];
            } else {
                cpu.current_irq = 0xFFFFFFFF;
                cpu.is_nonsecure = 0;
            }

            if (cpu.debug_enabled) {
                printf("[CPU] Cleared active exception (vector %u), IABR=0x%X%08X, depth=%d\n",
                       vector_num, nvic_states[ac].iabr[1], nvic_states[ac].iabr[0], *p_exception_depth);
            }
        }

        /* FAULTMASK auto-clears on exception return (ARMv6-M spec) */
        cpu.faultmask = 0;

        if (cpu.debug_enabled) {
            printf("[CPU] <<< EXCEPTION RETURN COMPLETE\n");
        }
        /* ETM: exception return packet + resumed PC (cpu.r[15]).
         * EL context first: Thread (EL0) when this return leaves
         * handler mode, Handler (EL3) when it returns into a
         * still-active outer handler. */
        if (__builtin_expect(etm_trace_active, 0)) {
            etm_observe_arm_el(ac, returning_to_thread ? 0u : 3u);
            etm_observe_exception_return(ac, cpu.r[15]);
        }
        tz_bypass_depth--;

    } else {
        if (cpu.debug_enabled)
            printf("[CPU] ERROR: Unsupported EXC_RETURN mode 0x%X (expected 0x9 or 0x1)\n",
                   return_mode);
        tz_bypass_depth--;
        cpu.is_nonsecure = tz_handler_ns;
    }
}

/* ========================================================================
 * Cycle-Aware Timer/SysTick Ticking
 *
 * Accumulates CPU cycles and converts to microseconds based on clock
 * frequency. At 1 cycles/µs (default), this is 1:1 like before.
 * At 125 cycles/µs (real RP2040), it takes 125 instructions to
 * advance the timer by 1 µs.
 * ======================================================================== */

static void timing_tick(uint32_t cycles);
void timing_advance_cycles(uint32_t cycles) { timing_tick(cycles); }

static void __attribute__((hot)) timing_tick(uint32_t cycles) {
    /* Shared guest-cycle counter: the threaded WFE path (corepool.c) uses
     * deltas of this counter to advance a sleeping core's SysTick by the
     * cycles its peer executed while it slept (real SysTick counters free-
     * run through WFE; a WFE-parked core executes no instructions to tick
     * its own counter). Also feeds irq-latency accounting. */
    global_cycle_count += cycles;
    /* Timer and RTC: advance from Core 0 in the normal case, but let the
     * currently executing core own shared time whenever Core 0 is asleep or
     * halted so dual-core workloads do not starve the system timer. */
    int owner_core = get_active_core();
    int advance_shared_time = (owner_core == CORE0);

    if (!advance_shared_time &&
        (num_active_cores == 1 || cores[CORE0].is_wfi || cores[CORE0].is_halted)) {
        advance_shared_time = 1;
    }

    if (advance_shared_time) {
        uint32_t acc = timing_config.cycle_accumulator + cycles;
        uint32_t cpus = timing_config.cycles_per_us;
        if (acc >= cpus) {
            uint32_t us = acc / cpus;
            timing_config.cycle_accumulator = acc - us * cpus;
            timer_tick(us);
            rtc_tick(us);
            /* RP2350 TIMER1 also advances with shared time (it has no
             * other per-step driver on the native ARM path). */
            if (membus_rp2350_mode && membus_rp2350_periph) {
                rp2350_timer1_tick((rp2350_periph_state_t *)membus_rp2350_periph, us);
            }
        } else {
            timing_config.cycle_accumulator = acc;
        }
    }
    /* SysTick counts in CPU cycles, not microseconds (per-core on real RP2040) */
    systick_tick(cycles);
    /* SIO divider compute window counts executing-core cycles. */
    sio_advance_cycles(owner_core, cycles);
    /* Paced DMA (HSTX / DMA-timer TREQ channels) advances one beat per
     * DREQ pulse earned over these cycles; no-op when none are armed. */
    dma_service_cycles(cycles);
    /* Aged deferred DREQ-paced chain hops (synchronous partners). */
    dma_deferred_step(cycles);
}

/* ========================================================================
 * Single-Core CPU Execution (Dispatch Table)
 * ======================================================================== */

__attribute__((hot)) void cpu_step(void) {
    uint32_t pc = cpu.r[15];
    int in_it_block = 0;

    /* --expect-bkpt sticky stop: once a matching BKPT has retired
     * (instr_bkpt -> emulator_bkpt_check sets the hit flag), later
     * steps are no-ops so run loops exit promptly through their
     * normal path. One predictable branch when nothing matched. */
    if (__builtin_expect(emulator_expect_bkpt_hit, 0)) return;

    /* Bootrom dead-quiet hang (CORE1_BOOTROM_DEAD_PC): a returned core1
     * entry lands here via its launch LR. Silicon executes
     * `cpsid i; 1: wfi; b 1b` (RP2350 varm_dead_quiet): mask IRQs and
     * park in WFI, keeping PC here so any wake re-parks. The modelled
     * ROM hole holds zeros, so this must intercept before fetch (a plain
     * ROM fetch would NOP-slide out of the hole). Relaunch via the SIO
     * FIFO handshake resets LR/SP/PC and clears is_wfi. */
    if (__builtin_expect(pc == CORE1_BOOTROM_DEAD_PC, 0)) {
        int ac = get_active_core();
        if (ac < NUM_CORES) {
            cores[ac].is_wfi = 1;
        }
        cpu.primask = 1; /* cpsid i in varm_dead_quiet */
        timing_tick(1);
        return;
    }

    /* ETM stall-on-FIFO-full (TRCSTALLCTLR.ISTALL): do not retire the
     * next instruction while the trace FIFO is at/over the stall
     * level. PC and timers do not advance; execution resumes once
     * the FIFO is drained below the level (host or another master). */
    if (__builtin_expect(etm_trace_active, 0) &&
        etm_should_stall(get_active_core()))
        return;

    /* Fast path: most PCs are in flash (0x10000000-0x101FFFFF) */
    if (__builtin_expect(pc - FLASH_BASE < FLASH_SIZE, 1)) {
        goto pc_valid;
    }

    /* Secondary paths: ROM, RAM, or invalid */
    if (pc < ROM_SIZE) {
        /* ROM function interception (float/double/flash). Traced like
         * any other retirement when ETM is on: the intercept returns
         * via LR, so the observer sees the taken discontinuity. */
        uint16_t etm_iw = 0;
        if (__builtin_expect(etm_trace_active, 0))
            etm_iw = cpu_fetch16_fast(pc);
        if (rom_intercept(pc)) {
            if (__builtin_expect(etm_trace_active, 0))
                etm_observe_retire(get_active_core(), pc, cpu.r[15], 4,
                                   etm_iw, 0, 0, 0);
            timing_tick(4);
            return;
        }
        goto pc_valid;
    }
    /* RP2350 ROM alias at 0x08000000 (Cortex-M33 system address space) */
    if (membus_rp2350_mode && pc >= 0x08000000 && pc < 0x08000000 + ROM_SIZE) {
        uint16_t etm_iw = 0;
        if (__builtin_expect(etm_trace_active, 0))
            etm_iw = cpu_fetch16_fast(pc);
        if (rom_intercept(pc - 0x08000000)) {
            if (__builtin_expect(etm_trace_active, 0))
                etm_observe_retire(get_active_core(), pc, cpu.r[15], 4,
                                   etm_iw, 0, 0, 0);
            timing_tick(4);
            return;
        }
        goto pc_valid;
    }
    if (pc >= RAM_BASE && pc < mem_ram_top()) goto pc_valid;
    /* XIP cache-as-SRAM is executable (pico-debug MAXRAM core1 runs
     * from 0x15000000; RP2350 pinned lines at 0x13FFC000). */
    if (!membus_rp2350_mode &&
        pc >= XIP_SRAM_BASE && pc < XIP_SRAM_BASE + XIP_SRAM_SIZE)
        goto pc_valid;
    if (membus_rp2350_mode &&
        pc >= RP2350_XIP_SRAM_BASE_U &&
        pc < RP2350_XIP_SRAM_BASE_U + XIP_SRAM_SIZE)
        goto pc_valid;
    if (pc == 0xFFFFFFFF) return;

    /* HardFault: PC out of executable range */
    {
        uint32_t handler = mem_read32(cpu.vtor + EXC_HARDFAULT * 4);
        if (handler && handler != 0xFFFFFFFF) {
            if (cpu.debug_enabled) {
                printf("[CPU] HardFault: PC out of bounds (0x%08X) -> handler 0x%08X\n",
                       pc, handler);
            }
            cpu_exception_entry(EXC_HARDFAULT);
            return;
        }
        if (cpu.debug_enabled)
            printf("[CPU] ERROR: PC out of bounds (0x%08X), no HardFault handler\n", pc);
        cpu.r[15] = 0xFFFFFFFF;
        return;
    }

pc_valid:
    /* RCP fault NMI (RP2350): asserted on both cores by an RCP fault
     * (SS3.6.3.4); taken here for the core that did not raise it
     * (the faulting core also lands here on its next step, which
     * models abandoning the stalled coprocessor access). NMI ignores
     * PRIMASK/FAULTMASK. Flag is only ever set by the RCP model. */
    if (__builtin_expect(rcp_nmi_pending[get_active_core()], 0)) {
        rcp_nmi_pending[get_active_core()] = 0;
        cpu_exception_entry(EXC_NMI);
        timing_tick(1);
        return;
    }
    /* Check for pending interrupts (only if PRIMASK allows) */
    /* FAULTMASK blocks everything except NMI; PRIMASK blocks configurable exceptions */
    if (!cpu.primask && !cpu.faultmask) {
        int ac = get_active_core();
        nvic_state_t *ns = &nvic_states[ac];

        /* Quick check: anything pending at all? */
        int any_pending = (ns->pending[0] & ns->enable[0]) |
                          (ns->pending[1] & ns->enable[1]) |
                          systick_states[ac].pending |
                          ns->pendsv_pending;

        if (any_pending) {
            /* Get active exception priority (0xFF if no active exception) */
            uint8_t active_pri = 0xFF;
            if (cpu.current_irq != 0xFFFFFFFF) {
                active_pri = nvic_get_exception_priority(cpu.current_irq);
            }

            /* Check external IRQs */
            uint32_t pending_irq = nvic_get_pending_irq();
            if (pending_irq != 0xFFFFFFFF) {
                uint8_t pending_pri = ns->priority[pending_irq] & nvic_priority_mask();
                if (pending_pri < active_pri && !basepri_blocks_pri(pending_pri)) {
                    if (cpu.debug_enabled) {
                        printf("[CPU] *** INTERRUPT: IRQ %u (pri=0x%02X) preempting (active_pri=0x%02X) ***\n",
                               pending_irq, pending_pri, active_pri);
                    }
                    nvic_clear_pending(pending_irq);
                    cpu_exception_entry(pending_irq + 16);
                    timing_tick(1);
                    return;
                }
            }

            /* Check SysTick pending (per-core) */
            if (systick_states[ac].pending) {
                uint8_t systick_pri = nvic_get_exception_priority(EXC_SYSTICK);
                if (systick_pri < active_pri && !basepri_blocks_pri(systick_pri)) {
                    systick_states[ac].pending = 0;
                    cpu_exception_entry(EXC_SYSTICK);
                    timing_tick(1);
                    return;
                }
            }

            /* Check PendSV pending (per-core) */
            if (ns->pendsv_pending) {
                uint8_t pendsv_pri = nvic_get_exception_priority(EXC_PENDSV);
                if (pendsv_pri < active_pri && !basepri_blocks_pri(pendsv_pri)) {
                    ns->pendsv_pending = 0;
                    cpu_exception_entry(EXC_PENDSV);
                    timing_tick(1);
                    return;
                }
            }
        }
    }

    /* TrustZone instruction-fetch attribution (M33, RP2350 mode):
     * Non-secure fetch from a Secure region faults; Non-secure fetch
     * from an NSC region faults except the SG veneer pair. Checked
     * before IT predication/JIT/icache so no cached path can bypass
     * it. Secure execution is never gated (byte-identical default).
     * The SG peek uses the raw fetch helper (internal, ungated). */
    if (__builtin_expect(membus_rp2350_mode && tz_core_is_nonsecure(), 0)) {
        uint32_t sf_bits = 0;
        uint16_t i0 = cpu_fetch16_fast(pc);
        uint16_t i1 = (i0 == 0xE97Fu) ? cpu_fetch16_fast(pc + 2) : 0;
        if (tz_fetch_blocked_bits(pc, i0, i1, &sf_bits)) {
            tz_raise_secure_fault(pc, sf_bits);
            tz_fault_redirect = 0; /* entry already set PC; nothing to restore */
            timing_tick(1);
            return;
        }
    }

    /* IT-block predication. MUST run AFTER the pending-interrupt check:
     * it_check_skip consumes one IT slot, and an exception taken after the
     * slot was consumed but before the follower executed would save the
     * already-advanced IT position and restore it on return, so the
     * follower would be re-evaluated as the NEXT slot (or skipped while
     * the following one ran unpredicated). Reproduced on HC-SR04:
     * `ite ne` + movne/moveq returned 0 while the SIO load had bit16 set.
     * Capture block membership BEFORE it_check_skip consumes a slot: the
     * last follower clears it_len but still executes predicated. */
    in_it_block = (cpu.it_len != 0);
    /* ETM: snapshot the exception-event sequence so a mid-instruction
     * exception entry/return (already packetised by its observer)
     * suppresses a duplicate branch observation at retire below.
     * Zero-cost when ETM is disabled: one predictable branch. */
    uint32_t etm_exc0 = 0;
    if (__builtin_expect(etm_trace_active, 0)) etm_exc0 = etm_exc_seq;
    if (__builtin_expect(in_it_block, 0) && it_check_skip(pc)) {
        uint16_t iw = cpu_fetch16_fast(pc);
        cpu.r[15] = pc + (((iw >> 11) >= 0x1D) ? 4 : 2);
        if (__builtin_expect(etm_trace_active, 0))
            etm_observe_retire(get_active_core(), pc, cpu.r[15], 1, iw, 0, 0, 1);
        timing_tick(1);
        return;
    }

    /* JIT block execution: if no interrupts are pending, try executing a
     * pre-compiled basic block before doing any normal fetch/decode work.
     * RP2350 mode (ARM M33) stays interpreted: the block cache assumes
     * 16-bit Thumb-1 straight-line blocks, but M33 code is Thumb-2-heavy
     * (32-bit encodings, IT-block predication the JIT fast path does not
     * honor, ROM-alias intercepts at 0x08000000) — with the JIT on, the
     * RP2350 bootROM derails and the guest produces no output at all.
     * Also bypassed while ETM tracing is active: JIT blocks retire
     * many instructions per cpu_step and would bypass per-instruction
     * trace observation. */
    /* DWT->ITM armed also bypasses the JIT (mirrors the ETM gate):
     * fused blocks would retire many instructions with r[15] not
     * held per-instruction, corrupting the PC sampled at membus
     * entry for ACTION=0b11 packets. */
    if (jit_enabled && !etm_trace_active && !dwt_itm_any_armed &&
        !cpu.debug_enabled && !membus_rp2350_mode) {
        uint32_t jit_idx = (pc >> 1) & JIT_CACHE_BMASK;
        jit_block_t *block = &jit_cache[jit_idx];
        if (block->start_pc == pc && block->length > 1) {
            jit_execute(block);
            return;
        }
        /* Try to compile a new block for this PC */
        if ((pc >= FLASH_BASE && pc < FLASH_BASE + qdev_flash_window_size()) ||
            (pc < ROM_SIZE)) {
            block = jit_compile(pc);
            if (block) {
                jit_execute(block);
                return;
            }
        }
    }

    /* Instruction fetch (with cache for 16-bit Thumb) */
    uint16_t instr;
    thumb_handler_t cached_handler = NULL;

    if (icache_enabled) {
        uint32_t idx = (pc >> 1) & ICACHE_MASK;
        icache_entry_t *entry = &icache[idx];
        if (entry->pc == pc) {
            instr = entry->instr;
            cached_handler = entry->handler;
            icache_hits++;
        } else {
            instr = cpu_fetch16_fast(pc);
            icache_misses++;
        }
    } else {
        instr = cpu_fetch16_fast(pc);
    }
    cpu.step_count++;

    /* --capstone decode cross-check (interpreter path only; the JIT is
     * force-disabled when enabled). Length is the cross-checked
     * quantity; mnemonic text is logged on mismatch. */
    if (__builtin_expect(capstone_check_enabled, 0)) {
        uint8_t tb[4];
        uint32_t ilen = ((instr >> 11) >= 0x1D) ? 4 : 2;
        tb[0] = (uint8_t)(instr & 0xFF); tb[1] = (uint8_t)(instr >> 8);
        tb[2] = tb[3] = 0;
        if (ilen == 4) {
            uint16_t lo = cpu_fetch16_fast(pc + 2);
            tb[2] = (uint8_t)(lo & 0xFF); tb[3] = (uint8_t)(lo >> 8);
        }
        capstone_check_insn(pc, tb, ilen, ilen, 0);
    }

    if (cpu.debug_enabled) {
        printf("[CPU] Step %3u: PC=0x%08X instr=0x%04X\n", cpu.step_count, pc, instr);
    }

    /* NOP: all-zero halfword */
    if (instr == 0x0000) {
        cpu.r[15] = pc + 2;
        if (__builtin_expect(etm_trace_active, 0))
            etm_observe_retire(get_active_core(), pc, cpu.r[15], 1, instr, 0, 0, 0);
        timing_tick(1);
        return;
    }

    /* 32-bit instructions: top 5 bits = 11101/11110/11111 */
    uint8_t top5 = instr >> 11;
    if (top5 >= 0x1D) {  /* 0xE800+ is a 32-bit instruction */
        uint16_t instr2 = cpu_fetch16_fast(pc + 2);
        pc_updated = 0;
        rcp_delay_cycles = 0; /* sampled by t32_rcp for delayed forms */
        /* DWT->ITM PC sampling point (membus entry hooks read
         * cpu.r[15]): hold r[15] at the executing instruction for
         * the handler's duration (already true on the interpreter
         * path; made explicit so the sample cannot go stale). */
        cpu.r[15] = pc;
        if (!thumb32_step(pc, instr, instr2)) {
            /* Unhandled 32-bit instruction -> HardFault */
            if (cpu.debug_enabled)
                fprintf(stderr, "[CPU] Unhandled 32-bit Thumb instr: upper=0x%04X lower=0x%04X @ PC=0x%08X\n",
                       instr, instr2, pc);
            cpu_exception_entry(EXC_HARDFAULT);
        }
        /* A TZ fault raised mid-instruction (membus gate) has already
         * entered its handler; don't let the handler's PC be
         * clobbered by this instruction's completion. */
        if (__builtin_expect(tz_fault_redirect, 0)) {
            tz_fault_redirect = 0;
            cpu.r[15] = tz_fault_handler_pc;
        }
        if (__builtin_expect(trace_enabled, 0))     trace_record(pc, instr, 0);
        {
            uint32_t cyc32 = timing_instruction_cycles_32(instr, instr2) + rcp_delay_cycles;
            if (__builtin_expect(etm_trace_active, 0) && etm_exc_seq == etm_exc0)
                etm_observe_retire(get_active_core(), pc, cpu.r[15], cyc32,
                                   instr, 1, instr2, 0);
            timing_tick(cyc32);
        }
        return;
    }

    /* 16-bit instruction dispatch via table (with cache) */
    pc_updated = 0;
    /* In an IT block, 16-bit insns (except CMP/CMN/TST, which clear
     * it_suppress themselves) must not update NZCV: save and restore
     * around the handler. 32-bit insns honor S and are untouched. */
    uint32_t saved_nzcv = 0;
    int do_suppress = in_it_block;
    if (do_suppress) {
        saved_nzcv = cpu.xpsr & 0xF0000000u;
        cpu.it_suppress = 1;
    }
    thumb_handler_t handler;
    cpu.r[15] = pc; /* DWT->ITM PC sampling point (see 32-bit path) */
    if (cached_handler) {
        handler = cached_handler;
    } else {
        handler = dispatch_table[instr >> 8];
        /* Populate cache for this PC */
        if (icache_enabled) {
            uint32_t idx = (pc >> 1) & ICACHE_MASK;
            icache[idx].pc = pc;
            icache[idx].instr = instr;
            icache[idx].handler = handler;
        }
    }
    handler(instr);
    if (do_suppress && cpu.it_suppress)
        cpu.xpsr = (cpu.xpsr & ~0xF0000000u) | saved_nzcv;
    cpu.it_suppress = 0;

    /* TZ fault entered mid-instruction (membus gate): PC is already
     * the handler; suppress the normal pc+2 advance below. */
    if (__builtin_expect(tz_fault_redirect, 0)) {
        tz_fault_redirect = 0;
        cpu.r[15] = tz_fault_handler_pc;
        pc_updated = 1;
    }

    if (!pc_updated) {
        cpu.r[15] = pc + 2;
    }

    /* Determine if a branch was taken (PC changed to something other than pc+2) */
    int branch_taken = (cpu.r[15] != pc + 2);
    uint32_t cycles = timing_instruction_cycles(instr, branch_taken);
    timing_tick(cycles);

    /* ETM observation (single predictable branch when disabled) */
    if (__builtin_expect(etm_trace_active, 0) && etm_exc_seq == etm_exc0)
        etm_observe_retire(get_active_core(), pc, cpu.r[15], cycles, instr, 0, 0, 0);

    /* Developer tools: coverage, hotspots, trace, profile, heatmap (gated by global flags) */
    if (__builtin_expect(coverage_enabled, 0))  coverage_record(pc);
    if (__builtin_expect(hotspots_enabled, 0))  hotspots_record(pc);
    if (__builtin_expect(trace_enabled, 0))     trace_record(pc, instr, (uint16_t)cycles);
    if (__builtin_expect(profile_enabled, 0))   profile_record(pc, cycles);
    if (__builtin_expect(stack_check_enabled, 0))
        stack_check_record(get_active_core(), cpu.r[13]);
}

/* ========================================================================
 * Dual-Core Initialization
 * ======================================================================== */

cpu_state_dual_t cores[NUM_CORES] = {0};
uint32_t shared_ram[SHARED_RAM_SIZE / 4] = {0};
uint32_t spinlocks[SPINLOCK_SIZE] = {0};
uint32_t spinlocks_ns[SPINLOCK_SIZE] = {0};
multicore_fifo_t fifo[NUM_CORES] = {0};
multicore_fifo_t fifo_ns[NUM_CORES] = {0};
/* SIO bank override for shared-bus bridges (see emulator.h). */
int sio_bank_override = -1;
void sio_set_bank_override(int bank) { sio_bank_override = bank; }

int num_active_cores = 1;  /* Runtime-configurable, default to stable single-core */
int cpu_active_core_id = CORE0;

/* ARM exclusive monitor (LDREX/STREX/LDAEX): per-core reservation.
 * Previously STREX always reported success, so spinlocks never excluded
 * and dual-core firmware (littleOS malloc/arena guards) corrupted shared
 * state. Reservations are exact-address; any store by the other core to
 * the reserved address clears it. */
static uint32_t arm_excl_addr[NUM_CORES] = {0, 0};
static uint8_t arm_excl_valid[NUM_CORES] = {0, 0};

void arm_excl_set(int core, uint32_t addr) {
    if (core < 0 || core >= NUM_CORES) return;
    arm_excl_addr[core] = addr;
    arm_excl_valid[core] = 1;
}

/* Attempt an exclusive store: 1 = success (stored), 0 = failed (no store).
 * Success also invalidates the OTHER cores' reservations for addr
 * (global-monitor semantics): with threaded dual-core execution the
 * loser's STREX check can otherwise run between our check here and the
 * actual mem_write (which observes/clears via arm_excl_observe_store),
 * letting both cores "win" the same spinlock and corrupt shared
 * scheduler state. */
int arm_excl_store(int core, uint32_t addr) {
    if (core < 0 || core >= NUM_CORES) return 0;
    if (arm_excl_valid[core] && arm_excl_addr[core] == addr) {
        arm_excl_valid[core] = 0;
        for (int c = 0; c < NUM_CORES; c++) {
            if (c != core && arm_excl_valid[c] && arm_excl_addr[c] == addr)
                arm_excl_valid[c] = 0;
        }
        return 1;
    }
    return 0;
}

void arm_excl_clear(int core) {
    if (core >= 0 && core < NUM_CORES) arm_excl_valid[core] = 0;
}

/* A store by `core` to `addr` clears the OTHER core's reservation. */
void arm_excl_observe_store(int core, uint32_t addr) {
    for (int c = 0; c < NUM_CORES; c++) {
        if (c != core && arm_excl_valid[c] && arm_excl_addr[c] == addr)
            arm_excl_valid[c] = 0;
    }
}

void set_active_core(int core_id) {
    if (core_id < NUM_CORES) {
        cpu_active_core_id = core_id;
    }
}

/* Forward declaration for Core 1 bootrom launch state (used by dual_core_init) */
typedef struct {
    int waiting_for_launch;
    uint32_t launch_words[6];
    uint32_t launch_count;
} core1_bootrom_state_t;

static core1_bootrom_state_t core1_bootrom = {0};

/* Guest-time of the last bootrom readiness push (see below). */
static uint64_t bootrom_last_push_us = 0;

void dual_core_init(void) {
    /* Reset core states; firmware (re-)launches Core 1 through the FIFO
     * protocol. NOTE: num_active_cores is the user's -cores setting (host
     * thread count), NOT firmware state — resetting it here silently
     * discarded -cores 2 (emulated cores stayed 1). Preserve it. */
    cpu_active_core_id = CORE0;

    /* Initialize core structures */
    for (int i = 0; i < NUM_CORES; i++) {
        memset(&cores[i], 0, sizeof(cpu_state_dual_t));

        cores[i].core_id = i;
        cores[i].is_halted = (i == CORE1) ? 1 : 0;
        cores[i].xpsr = 0x01000000;
        cores[i].vtor = 0x10000100;
        cores[i].current_irq = 0xFFFFFFFF;
        cores[i].primask = 0;

        fprintf(stderr, "[CORE%d] Initialized (halted: %d)\n", i, cores[i].is_halted);
    }

    fprintf(stderr, "[Boot] Firmware in shared flash (%u bytes), SRAM shared across both cores (%u bytes)\n",
           FLASH_SIZE, RAM_SIZE);

    /* Reset instruction cache */
    icache_invalidate_all();

    /* Read vector table from flash */
    uint32_t vector_table = FLASH_BASE + 0x100;
    uint32_t initial_sp = mem_read32(vector_table);
    uint32_t reset_vector = mem_read32(vector_table + 4);

    cores[CORE0].r[13] = initial_sp;
    cores[CORE0].sp_msp = initial_sp;
    cores[CORE0].sp_psp = initial_sp; /* bootrom leaves PSP = initial SP */
    cores[CORE0].basepri = 0;
    cores[CORE0].r[15] = reset_vector & ~1;

    if (initial_sp != 0 || reset_vector != 0) {
        fprintf(stderr, "[Boot] Vector table loaded: SP=0x%08X, PC=0x%08X\n",
               initial_sp, reset_vector & ~1);
    }

    /* Initialize FIFO channels */
    for (int i = 0; i < NUM_CORES; i++) {
        fifo[i].count = 0;
        fifo[i].read_ptr = 0;
        fifo[i].write_ptr = 0;
    }

    /* Reset spinlocks and shared RAM */
    memset(spinlocks, 0, sizeof(spinlocks));
    memset(spinlocks_ns, 0, sizeof(spinlocks_ns));
    memset(fifo_ns, 0, sizeof(fifo_ns));
    memset(shared_ram, 0, sizeof(shared_ram));

    /* Reset Core 1 bootrom launch state machine. Silicon power-on
     * state: core 1 leaves PSM reset into the bootrom launch-wait
     * loop, so firmware may multicore_launch_core1() directly
     * without multicore_reset_core1() first (PocketPico does). */
    core1_bootrom.waiting_for_launch = 1;
    core1_bootrom.launch_count = 0;

    /* Initialize dispatch table if needed */
    if (!dispatch_initialized) {
        init_dispatch_table();
        dispatch_initialized = 1;
    }
}

/* ========================================================================
 * Dual-Core CPU Execution (Zero-Copy Context Switch)
 * ======================================================================== */

/*
 * Bind a specific core's register state into the single-core engine.
 *
 * Register state is per-core, but RP2040 SRAM is shared across both cores.
 * Callers can bind once, execute multiple cpu_step() calls, then unbind to
 * amortize the save/restore overhead in hot dual-core paths.
 */
int cpu_bind_core_context(int core_id, cpu_bind_context_t *ctx) {
    if (!ctx || core_id >= NUM_CORES || cores[core_id].is_halted) {
        return 0;
    }

    memcpy(ctx->r, cpu.r, sizeof(ctx->r));
    ctx->xpsr = cpu.xpsr;
    ctx->vtor = cpu.vtor;
    ctx->step_count = cpu.step_count;
    ctx->debug_enabled = cpu.debug_enabled;
    ctx->debug_asm = cpu.debug_asm;
    ctx->current_irq = cpu.current_irq;
    ctx->primask = cpu.primask;
    ctx->basepri = cpu.basepri;
    ctx->faultmask = cpu.faultmask;
    ctx->control = cpu.control;
    ctx->is_nonsecure = cpu.is_nonsecure;
    ctx->it_base = cpu.it_base;
    ctx->it_mask = cpu.it_mask;
    ctx->it_pos = cpu.it_pos;
    ctx->it_len = cpu.it_len;
    ctx->active_core = get_active_core();
    memcpy(ctx->vfp_s, cpu.vfp_s, sizeof(ctx->vfp_s));
    ctx->vfp_fpscr = cpu.vfp_fpscr;
    ctx->mve_vpr = cpu.mve_vpr;
    ctx->dcp_x = cpu.dcp_x; ctx->dcp_y = cpu.dcp_y; ctx->dcp_ef = cpu.dcp_ef;
    ctx->dcp_from_int = cpu.dcp_from_int; ctx->dcp_rmode = cpu.dcp_rmode;
    ctx->dcp_wxms_lo = cpu.dcp_wxms_lo; ctx->dcp_wxms_seen = cpu.dcp_wxms_seen;
    ctx->dcp_pending_valid = cpu.dcp_pending_valid; ctx->dcp_pending = cpu.dcp_pending;
    ctx->dcp_ns_x = cpu.dcp_ns_x; ctx->dcp_ns_y = cpu.dcp_ns_y; ctx->dcp_ns_ef = cpu.dcp_ns_ef;
    ctx->dcp_ns_from_int = cpu.dcp_ns_from_int; ctx->dcp_ns_rmode = cpu.dcp_ns_rmode;
    ctx->dcp_ns_wxms_lo = cpu.dcp_ns_wxms_lo; ctx->dcp_ns_wxms_seen = cpu.dcp_ns_wxms_seen;
    ctx->dcp_ns_pending_valid = cpu.dcp_ns_pending_valid; ctx->dcp_ns_pending = cpu.dcp_ns_pending;
    ctx->sp_msp = cpu.sp_msp; ctx->sp_psp = cpu.sp_psp;

    memcpy(cpu.r, cores[core_id].r, sizeof(cpu.r));
    cpu.xpsr          = cores[core_id].xpsr;
    cpu.vtor          = cores[core_id].vtor;
    cpu.step_count    = cores[core_id].step_count;
    cpu.debug_enabled = cores[core_id].debug_enabled;
    cpu.debug_asm     = cores[core_id].debug_asm;
    cpu.current_irq   = cores[core_id].current_irq;
    cpu.primask       = cores[core_id].primask;
    cpu.basepri       = cores[core_id].basepri;
    cpu.faultmask     = cores[core_id].faultmask;
    cpu.control       = cores[core_id].control;
    cpu.is_nonsecure  = cores[core_id].is_nonsecure;
    cpu.it_base       = cores[core_id].it_base;
    cpu.it_mask       = cores[core_id].it_mask;
    cpu.it_pos        = cores[core_id].it_pos;
    cpu.it_len        = cores[core_id].it_len;
    /* Extended coprocessor state is per-core too: load this core's
     * VFP/MVE/DCP state (stored by unbind). Without this the bound
     * core inherits the global cpu's stale extended state and every
     * write it makes is discarded at unbind (ctx restore below),
     * which breaks multi-instruction DCP canned sequences when the
     * quantum is one instruction (cooperative dual_core_step). */
    memcpy(cpu.vfp_s, cores[core_id].vfp_s, sizeof(cpu.vfp_s));
    cpu.vfp_fpscr = cores[core_id].vfp_fpscr;
    cpu.mve_vpr = cores[core_id].mve_vpr;
    cpu.dcp_x = cores[core_id].dcp_x; cpu.dcp_y = cores[core_id].dcp_y;
    cpu.dcp_ef = cores[core_id].dcp_ef;
    cpu.dcp_from_int = cores[core_id].dcp_from_int;
    cpu.dcp_rmode = cores[core_id].dcp_rmode;
    cpu.dcp_wxms_lo = cores[core_id].dcp_wxms_lo;
    cpu.dcp_wxms_seen = cores[core_id].dcp_wxms_seen;
    cpu.dcp_pending_valid = cores[core_id].dcp_pending_valid;
    cpu.dcp_pending = cores[core_id].dcp_pending;
    cpu.dcp_ns_x = cores[core_id].dcp_ns_x; cpu.dcp_ns_y = cores[core_id].dcp_ns_y;
    cpu.dcp_ns_ef = cores[core_id].dcp_ns_ef;
    cpu.dcp_ns_from_int = cores[core_id].dcp_ns_from_int;
    cpu.dcp_ns_rmode = cores[core_id].dcp_ns_rmode;
    cpu.dcp_ns_wxms_lo = cores[core_id].dcp_ns_wxms_lo;
    cpu.dcp_ns_wxms_seen = cores[core_id].dcp_ns_wxms_seen;
    cpu.dcp_ns_pending_valid = cores[core_id].dcp_ns_pending_valid;
    cpu.dcp_ns_pending = cores[core_id].dcp_ns_pending;
    cpu.sp_msp = cores[core_id].sp_msp; cpu.sp_psp = cores[core_id].sp_psp;

    /* Use RP2350 SRAM if in RP2350 mode, otherwise RP2040 SRAM */
    if (membus_rp2350_mode && rp2350_sram_ptr) {
        mem_set_ram_ptr(rp2350_sram_ptr, 0x20000000, 520 * 1024);
    } else {
        mem_set_ram_ptr(cpu.ram, RAM_BASE, RAM_SIZE);
    }
    set_active_core(core_id);
    return 1;
}

void cpu_unbind_core_context(int core_id, const cpu_bind_context_t *ctx) {
    if (!ctx || core_id >= NUM_CORES) {
        return;
    }

    memcpy(cores[core_id].r, cpu.r, sizeof(cpu.r));
    cores[core_id].xpsr          = cpu.xpsr;
    cores[core_id].vtor          = cpu.vtor;
    cores[core_id].step_count    = cpu.step_count;
    cores[core_id].debug_enabled = cpu.debug_enabled;
    cores[core_id].debug_asm     = cpu.debug_asm;
    cores[core_id].current_irq   = cpu.current_irq;
    cores[core_id].primask       = cpu.primask;
    cores[core_id].basepri       = cpu.basepri;
    cores[core_id].faultmask     = cpu.faultmask;
    cores[core_id].control       = cpu.control;
    cores[core_id].is_nonsecure  = cpu.is_nonsecure;
    cores[core_id].it_base       = cpu.it_base;
    cores[core_id].it_mask       = cpu.it_mask;
    cores[core_id].it_pos        = cpu.it_pos;
    cores[core_id].it_len        = cpu.it_len;
    cores[core_id].is_halted     = (cpu.r[15] == 0xFFFFFFFF);
    /* Store this core's extended state back before restoring the
     * global cpu's saved state from ctx (see bind). */
    memcpy(cores[core_id].vfp_s, cpu.vfp_s, sizeof(cpu.vfp_s));
    cores[core_id].vfp_fpscr = cpu.vfp_fpscr;
    cores[core_id].mve_vpr = cpu.mve_vpr;
    cores[core_id].dcp_x = cpu.dcp_x; cores[core_id].dcp_y = cpu.dcp_y;
    cores[core_id].dcp_ef = cpu.dcp_ef;
    cores[core_id].dcp_from_int = cpu.dcp_from_int;
    cores[core_id].dcp_rmode = cpu.dcp_rmode;
    cores[core_id].dcp_wxms_lo = cpu.dcp_wxms_lo;
    cores[core_id].dcp_wxms_seen = cpu.dcp_wxms_seen;
    cores[core_id].dcp_pending_valid = cpu.dcp_pending_valid;
    cores[core_id].dcp_pending = cpu.dcp_pending;
    cores[core_id].dcp_ns_x = cpu.dcp_ns_x; cores[core_id].dcp_ns_y = cpu.dcp_ns_y;
    cores[core_id].dcp_ns_ef = cpu.dcp_ns_ef;
    cores[core_id].dcp_ns_from_int = cpu.dcp_ns_from_int;
    cores[core_id].dcp_ns_rmode = cpu.dcp_ns_rmode;
    cores[core_id].dcp_ns_wxms_lo = cpu.dcp_ns_wxms_lo;
    cores[core_id].dcp_ns_wxms_seen = cpu.dcp_ns_wxms_seen;
    cores[core_id].dcp_ns_pending_valid = cpu.dcp_ns_pending_valid;
    cores[core_id].dcp_ns_pending = cpu.dcp_ns_pending;
    cores[core_id].sp_msp = cpu.sp_msp; cores[core_id].sp_psp = cpu.sp_psp;

    memcpy(cpu.r, ctx->r, sizeof(cpu.r));
    cpu.xpsr = ctx->xpsr;
    cpu.vtor = ctx->vtor;
    cpu.step_count = ctx->step_count;
    cpu.debug_enabled = ctx->debug_enabled;
    cpu.debug_asm = ctx->debug_asm;
    cpu.current_irq = ctx->current_irq;
    cpu.primask = ctx->primask;
    cpu.basepri = ctx->basepri;
    cpu.faultmask = ctx->faultmask;
    cpu.control = ctx->control;
    cpu.is_nonsecure = ctx->is_nonsecure;
    cpu.it_base = ctx->it_base;
    cpu.it_mask = ctx->it_mask;
    cpu.it_pos = ctx->it_pos;
    cpu.it_len = ctx->it_len;
    memcpy(cpu.vfp_s, ctx->vfp_s, sizeof(cpu.vfp_s));
    cpu.vfp_fpscr = ctx->vfp_fpscr;
    cpu.mve_vpr = ctx->mve_vpr;
    cpu.dcp_x = ctx->dcp_x; cpu.dcp_y = ctx->dcp_y; cpu.dcp_ef = ctx->dcp_ef;
    cpu.dcp_from_int = ctx->dcp_from_int; cpu.dcp_rmode = ctx->dcp_rmode;
    cpu.dcp_wxms_lo = ctx->dcp_wxms_lo; cpu.dcp_wxms_seen = ctx->dcp_wxms_seen;
    cpu.dcp_pending_valid = ctx->dcp_pending_valid; cpu.dcp_pending = ctx->dcp_pending;
    cpu.dcp_ns_x = ctx->dcp_ns_x; cpu.dcp_ns_y = ctx->dcp_ns_y; cpu.dcp_ns_ef = ctx->dcp_ns_ef;
    cpu.dcp_ns_from_int = ctx->dcp_ns_from_int; cpu.dcp_ns_rmode = ctx->dcp_ns_rmode;
    cpu.dcp_ns_wxms_lo = ctx->dcp_ns_wxms_lo; cpu.dcp_ns_wxms_seen = ctx->dcp_ns_wxms_seen;
    cpu.dcp_ns_pending_valid = ctx->dcp_ns_pending_valid; cpu.dcp_ns_pending = ctx->dcp_ns_pending;
    cpu.sp_msp = ctx->sp_msp; cpu.sp_psp = ctx->sp_psp;

    if (membus_rp2350_mode && rp2350_sram_ptr) {
        mem_set_ram_ptr(rp2350_sram_ptr, 0x20000000, 520 * 1024);
    } else {
        mem_set_ram_ptr(cpu.ram, RAM_BASE, RAM_SIZE);
    }
    /* Preserve the old cpu_step_core() behavior: after a core runs, the
     * active-core routing remains on that core for subsequent NVIC/SIO work. */
    set_active_core(core_id);
}

void cpu_step_core(int core_id) {
    if (core_id >= NUM_CORES || cores[core_id].is_halted) {
        return;
    }

    uint32_t saved_r[16];
    memcpy(saved_r, cpu.r, sizeof(saved_r));
    uint32_t saved_xpsr = cpu.xpsr;
    uint32_t saved_vtor = cpu.vtor;
    uint32_t saved_step = cpu.step_count;
    int saved_debug = cpu.debug_enabled;
    int saved_debug_asm = cpu.debug_asm;
    uint32_t saved_irq = cpu.current_irq;
    uint32_t saved_primask = cpu.primask;
    uint32_t saved_basepri = cpu.basepri;
    uint32_t saved_faultmask = cpu.faultmask;
    uint32_t saved_control = cpu.control;
    uint32_t saved_ns = cpu.is_nonsecure;
    uint32_t saved_vfp_s[32];
    memcpy(saved_vfp_s, cpu.vfp_s, sizeof(saved_vfp_s));
    uint32_t saved_fpscr = cpu.vfp_fpscr;
    uint32_t saved_vpr = cpu.mve_vpr;
    uint64_t saved_dx = cpu.dcp_x, saved_dy = cpu.dcp_y, saved_def = cpu.dcp_ef;
    uint8_t saved_dfi = cpu.dcp_from_int, saved_drm = cpu.dcp_rmode;
    uint64_t saved_dwl = cpu.dcp_wxms_lo, saved_dpd = cpu.dcp_pending;
    uint8_t saved_dws = cpu.dcp_wxms_seen, saved_dpv = cpu.dcp_pending_valid;
    uint64_t saved_ndx = cpu.dcp_ns_x, saved_ndy = cpu.dcp_ns_y, saved_ndef = cpu.dcp_ns_ef;
    uint8_t saved_ndfi = cpu.dcp_ns_from_int, saved_ndrm = cpu.dcp_ns_rmode;
    uint64_t saved_ndwl = cpu.dcp_ns_wxms_lo, saved_ndpd = cpu.dcp_ns_pending;
    uint8_t saved_ndws = cpu.dcp_ns_wxms_seen, saved_ndpv = cpu.dcp_ns_pending_valid;
    uint32_t saved_sp_msp = cpu.sp_msp, saved_sp_psp = cpu.sp_psp;
    uint32_t saved_it = (uint32_t)cpu.it_base | ((uint32_t)cpu.it_mask << 4) |
                        ((uint32_t)cpu.it_pos << 8) | ((uint32_t)cpu.it_len << 12);

    memcpy(cpu.r, cores[core_id].r, sizeof(cpu.r));
    cpu.xpsr = cores[core_id].xpsr;
    cpu.vtor = cores[core_id].vtor;
    cpu.step_count = cores[core_id].step_count;
    cpu.debug_enabled = cores[core_id].debug_enabled;
    cpu.debug_asm = cores[core_id].debug_asm;
    cpu.current_irq = cores[core_id].current_irq;
    cpu.primask = cores[core_id].primask;
    cpu.basepri = cores[core_id].basepri;
    cpu.faultmask = cores[core_id].faultmask;
    cpu.control = cores[core_id].control;
    cpu.is_nonsecure = cores[core_id].is_nonsecure;
    cpu.it_base = cores[core_id].it_base;
    cpu.it_mask = cores[core_id].it_mask;
    cpu.it_pos = cores[core_id].it_pos;
    cpu.it_len = cores[core_id].it_len;
    /* Load this core's extended state (see cpu_bind_core_context). */
    memcpy(cpu.vfp_s, cores[core_id].vfp_s, sizeof(cpu.vfp_s));
    cpu.vfp_fpscr = cores[core_id].vfp_fpscr;
    cpu.mve_vpr = cores[core_id].mve_vpr;
    cpu.dcp_x = cores[core_id].dcp_x; cpu.dcp_y = cores[core_id].dcp_y;
    cpu.dcp_ef = cores[core_id].dcp_ef;
    cpu.dcp_from_int = cores[core_id].dcp_from_int;
    cpu.dcp_rmode = cores[core_id].dcp_rmode;
    cpu.dcp_wxms_lo = cores[core_id].dcp_wxms_lo;
    cpu.dcp_wxms_seen = cores[core_id].dcp_wxms_seen;
    cpu.dcp_pending_valid = cores[core_id].dcp_pending_valid;
    cpu.dcp_pending = cores[core_id].dcp_pending;
    cpu.dcp_ns_x = cores[core_id].dcp_ns_x; cpu.dcp_ns_y = cores[core_id].dcp_ns_y;
    cpu.dcp_ns_ef = cores[core_id].dcp_ns_ef;
    cpu.dcp_ns_from_int = cores[core_id].dcp_ns_from_int;
    cpu.dcp_ns_rmode = cores[core_id].dcp_ns_rmode;
    cpu.dcp_ns_wxms_lo = cores[core_id].dcp_ns_wxms_lo;
    cpu.dcp_ns_wxms_seen = cores[core_id].dcp_ns_wxms_seen;
    cpu.dcp_ns_pending_valid = cores[core_id].dcp_ns_pending_valid;
    cpu.dcp_ns_pending = cores[core_id].dcp_ns_pending;
    cpu.sp_msp = cores[core_id].sp_msp; cpu.sp_psp = cores[core_id].sp_psp;

    if (membus_rp2350_mode && rp2350_sram_ptr) {
        mem_set_ram_ptr(rp2350_sram_ptr, 0x20000000, 520 * 1024);
    } else {
        mem_set_ram_ptr(cpu.ram, RAM_BASE, RAM_SIZE);
    }
    set_active_core(core_id);

    cpu_step();

    memcpy(cores[core_id].r, cpu.r, sizeof(cpu.r));
    cores[core_id].xpsr = cpu.xpsr;
    cores[core_id].vtor = cpu.vtor;
    cores[core_id].step_count = cpu.step_count;
    cores[core_id].current_irq = cpu.current_irq;
    cores[core_id].primask = cpu.primask;
    cores[core_id].basepri = cpu.basepri;
    cores[core_id].faultmask = cpu.faultmask;
    cores[core_id].control = cpu.control;
    cores[core_id].is_nonsecure = cpu.is_nonsecure;
    cores[core_id].it_base = cpu.it_base;
    cores[core_id].it_mask = cpu.it_mask;
    cores[core_id].it_pos = cpu.it_pos;
    cores[core_id].it_len = cpu.it_len;
    /* Store this core's extended state back (see unbind). */
    memcpy(cores[core_id].vfp_s, cpu.vfp_s, sizeof(cpu.vfp_s));
    cores[core_id].vfp_fpscr = cpu.vfp_fpscr;
    cores[core_id].mve_vpr = cpu.mve_vpr;
    cores[core_id].dcp_x = cpu.dcp_x; cores[core_id].dcp_y = cpu.dcp_y;
    cores[core_id].dcp_ef = cpu.dcp_ef;
    cores[core_id].dcp_from_int = cpu.dcp_from_int;
    cores[core_id].dcp_rmode = cpu.dcp_rmode;
    cores[core_id].dcp_wxms_lo = cpu.dcp_wxms_lo;
    cores[core_id].dcp_wxms_seen = cpu.dcp_wxms_seen;
    cores[core_id].dcp_pending_valid = cpu.dcp_pending_valid;
    cores[core_id].dcp_pending = cpu.dcp_pending;
    cores[core_id].dcp_ns_x = cpu.dcp_ns_x; cores[core_id].dcp_ns_y = cpu.dcp_ns_y;
    cores[core_id].dcp_ns_ef = cpu.dcp_ns_ef;
    cores[core_id].dcp_ns_from_int = cpu.dcp_ns_from_int;
    cores[core_id].dcp_ns_rmode = cpu.dcp_ns_rmode;
    cores[core_id].dcp_ns_wxms_lo = cpu.dcp_ns_wxms_lo;
    cores[core_id].dcp_ns_wxms_seen = cpu.dcp_ns_wxms_seen;
    cores[core_id].dcp_ns_pending_valid = cpu.dcp_ns_pending_valid;
    cores[core_id].dcp_ns_pending = cpu.dcp_ns_pending;
    cores[core_id].sp_msp = cpu.sp_msp; cores[core_id].sp_psp = cpu.sp_psp;

    if (cpu.r[15] == 0xFFFFFFFF) {
        cores[core_id].is_halted = 1;
    }

    memcpy(cpu.r, saved_r, sizeof(saved_r));
    cpu.xpsr = saved_xpsr;
    cpu.vtor = saved_vtor;
    cpu.step_count = saved_step;
    cpu.debug_enabled = saved_debug;
    cpu.debug_asm = saved_debug_asm;
    cpu.current_irq = saved_irq;
    cpu.primask = saved_primask;
    cpu.basepri = saved_basepri;
    cpu.faultmask = saved_faultmask;
    cpu.control = saved_control;
    cpu.is_nonsecure = saved_ns;
    memcpy(cpu.vfp_s, saved_vfp_s, sizeof(cpu.vfp_s));
    cpu.vfp_fpscr = saved_fpscr;
    cpu.mve_vpr = saved_vpr;
    cpu.dcp_x = saved_dx; cpu.dcp_y = saved_dy; cpu.dcp_ef = saved_def;
    cpu.dcp_from_int = saved_dfi; cpu.dcp_rmode = saved_drm;
    cpu.dcp_wxms_lo = saved_dwl; cpu.dcp_wxms_seen = saved_dws;
    cpu.dcp_pending_valid = saved_dpv; cpu.dcp_pending = saved_dpd;
    cpu.dcp_ns_x = saved_ndx; cpu.dcp_ns_y = saved_ndy; cpu.dcp_ns_ef = saved_ndef;
    cpu.dcp_ns_from_int = saved_ndfi; cpu.dcp_ns_rmode = saved_ndrm;
    cpu.dcp_ns_wxms_lo = saved_ndwl; cpu.dcp_ns_wxms_seen = saved_ndws;
    cpu.dcp_ns_pending_valid = saved_ndpv; cpu.dcp_ns_pending = saved_ndpd;
    cpu.sp_msp = saved_sp_msp; cpu.sp_psp = saved_sp_psp;
    cpu.it_base = saved_it & 0xF;
    cpu.it_mask = (saved_it >> 4) & 0xF;
    cpu.it_pos = (saved_it >> 8) & 0xF;
    cpu.it_len = (saved_it >> 12) & 0xF;
    if (membus_rp2350_mode && rp2350_sram_ptr) {
        mem_set_ram_ptr(rp2350_sram_ptr, 0x20000000, 520 * 1024);
    } else {
        mem_set_ram_ptr(cpu.ram, RAM_BASE, RAM_SIZE);
    }
}

/* Host-poll hook for the WFI/WFE fast-forward path (see emulator.h).
 * Set by the owner (main.c cooperative loop); NULL in threaded mode. */
void (*picoemu_ff_poll_hook)(void) = NULL;

/* Cooperative WFE-park SysTick accounting (mirrors the threaded
 * corepool_wfe_sleep_* delta scheme): global_cycle_count snapshot taken
 * when a core parks in WFI/WFE and refreshed at each servicing while it
 * stays parked, so the parked core's SysTick free-runs by the cycles its
 * peer actually executed instead of a flat 1 cycle per call. The flat
 * tick was correct only at quantum=1; at quantum=256 the parked core's
 * tick ran 256x slow (SliderMC cooperative pre-banner stall: core0
 * parked in __wfe while core1 busy-spun its idle loop, so core0's
 * SysTick advanced 1 cycle per 256 peer instructions and scheduler
 * delays never expired in any bounded run). */
static uint64_t coop_wfe_sleep_snap[NUM_CORES] = {0, 0};
static int coop_wfe_sleep_valid[NUM_CORES] = {0, 0};

uint64_t dual_core_step_q(int quantum) {
    static int current = 0;
    /* Fast-forwarded microseconds since the last forced WFE re-evaluation
     * wakeup (see below). */
    static uint32_t wfe_wake_acc_us = 0;
    /* Executed-cycle accounting for the caller's cycle-paced peripheral
     * servicing (see emulator.h): global_cycle_count delta minus the
     * WFI fast-forward span added below, which is slept time, not
     * executed instructions. */
    uint64_t start_cycles = global_cycle_count;
    uint64_t ff_cycles = 0;

    for (int i = 0; i < num_active_cores; i++) {
        int c = current % num_active_cores;
        current = (current + 1) % num_active_cores;

        /* Skip cores sleeping in WFI/WFE — wake when interrupt pending */
        if (cores[c].is_wfi) {
            uint32_t ff_us = 0;
            /* If every active core is asleep, fast-forward time to the next
             * timer deadline instead of trickling 1 cycle/iteration (a 1s
             * sleep_ms would otherwise take minutes of wall time). Capped
             * so sub-ms precision and RTC math stay sane. */
            if (c == CORE0 &&
                (num_active_cores == 1 || cores[CORE1].is_wfi || cores[CORE1].is_halted)) {
                uint32_t chunk_us = timer_next_wakeup_us();
                if (chunk_us > 10000)
                    chunk_us = 10000;
                /* ND address-resolution wait: while a guest NS is
                 * unanswered, freeze fast-forward (0-length quanta) so
                 * 1s nd6 timers can't outrun wall-ms peer answers. Host
                 * polls still run every iteration; the pending-IRQ check
                 * below wakes the core as soon as the NA lands. Window
                 * expires on its own (see cyw43.c snoop). */
                if (picoemu_nd_wait_until_ms != 0) {
                    struct timespec ts;
                    clock_gettime(CLOCK_MONOTONIC, &ts);
                    uint64_t now_ms = (uint64_t)ts.tv_sec * 1000u +
                                      (uint64_t)ts.tv_nsec / 1000000u;
                    if (now_ms < picoemu_nd_wait_until_ms) {
                        chunk_us = 0;
                    } else {
                        picoemu_nd_wait_until_ms = 0;
                    }
                }
                /* GDB monitor run-for: a sleeping core must not sleep
                 * past the virtual-time deadline — cap the chunk to
                 * the remaining time so the wake check below (and the
                 * loop-top gdb_should_stop deadline check) fires at
                 * the deadline instead of one FF quantum late. */
                {
                    uint32_t rem_us = 0;
                    if (harness_deadline_remaining_us(&rem_us) &&
                        rem_us < chunk_us)
                        chunk_us = rem_us;
                }
                /* SysTick keeps running while cores are asleep. */
                systick_tick_for_core(CORE0, chunk_us * timing_config.cycles_per_us);
                if (num_active_cores > 1)
                    systick_tick_for_core(CORE1, chunk_us * timing_config.cycles_per_us);
                timer_tick(chunk_us);
                rtc_tick(chunk_us);
                /* Tick RP2350 TIMER1 if active */
                if (membus_rp2350_mode && membus_rp2350_periph) {
                    rp2350_periph_state_t *ps = (rp2350_periph_state_t *)membus_rp2350_periph;
                    rp2350_timer1_tick(ps, chunk_us);
                }
                /* Slept time is guest time: advance the shared cycle
                 * counter (vtime/monitors/script clocks) by the
                 * fast-forwarded span, which timing_tick never sees. */
                ff_cycles += (uint64_t)chunk_us *
                    (timing_config.cycles_per_us ? timing_config.cycles_per_us : 1);
                global_cycle_count += (uint64_t)chunk_us *
                    (timing_config.cycles_per_us ? timing_config.cycles_per_us : 1);
                /* The FF span above already ticked both cores' SysTick;
                 * re-sync park snapshots so the peer-delta path below
                 * does not tick it a second time. */
                for (int sc = 0; sc < NUM_CORES; sc++) {
                    if (coop_wfe_sleep_valid[sc])
                        coop_wfe_sleep_snap[sc] = global_cycle_count;
                }
                /* Service host I/O while the guest sleeps: without this,
                 * the main loop's step-count polls starve across multi-ms
                 * fast-forward chunks (socket accepts/RX delayed seconds). */
                if (picoemu_ff_poll_hook)
                    picoemu_ff_poll_hook();
                ff_us = chunk_us;
            } else {
                /* Peer still running: the parked core's SysTick free-runs
                 * by the peer-executed cycle delta since its last
                 * servicing (see coop_wfe_sleep_snap above). A zero delta
                 * (peer halted / executed nothing) keeps the old 1-cycle
                 * liveness trickle. */
                if (!coop_wfe_sleep_valid[c]) {
                    coop_wfe_sleep_snap[c] = global_cycle_count;
                    coop_wfe_sleep_valid[c] = 1;
                    systick_tick_for_core(c, 1);
                } else {
                    uint64_t now = global_cycle_count;
                    uint64_t delta = now - coop_wfe_sleep_snap[c];
                    coop_wfe_sleep_snap[c] = now;
                    if (delta == 0) {
                        systick_tick_for_core(c, 1);
                    } else {
                        while (delta > 0) {
                            uint32_t chunk = (delta > 0xFFFFFFFFu)
                                ? 0xFFFFFFFFu : (uint32_t)delta;
                            systick_tick_for_core(c, chunk);
                            delta -= chunk;
                        }
                    }
                }
            }

            /* Check for pending interrupt that would wake this core */
            int saved_core = get_active_core();
            set_active_core(c);
            uint32_t pending = nvic_get_pending_irq();
            int wake = (pending != 0xFFFFFFFF) ||
                       systick_states[c].pending ||
                       nvic_states[c].pendsv_pending ||
                       harness_deadline_peek();
            set_active_core(saved_core);
            if (!wake && c == CORE0 && ff_us > 0 && !timer_state.armed) {
                /* Bounded spurious wakeup: real HW wakes WFE on SEV and
                 * other events we don't model (e.g. an alarm-pool
                 * callback whose timer IRQ was never programmed). SDK WFE
                 * loops always re-check their condition, so waking every
                 * ~5ms of fast-forwarded time is harmless and prevents
                 * eternal sleep. Gated on no TIMER alarm being armed:
                 * with an alarm armed the FF chunk above already lands
                 * exactly on its deadline and the IRQ pending check wakes
                 * the core — silicon has no 5ms spurious wakeups, and
                 * pico-sdk's pico_sync_test counts them (≤5 expected;
                 * the unconditional hack produced 7 for a 50ms wait). */
                wfe_wake_acc_us += ff_us;
                if (wfe_wake_acc_us >= 5000) {
                    wfe_wake_acc_us = 0;
                    wake = 1;
                }
            }
            if (!wake) continue;
            cores[c].is_wfi = 0;  /* Wake up */
            coop_wfe_sleep_valid[c] = 0;
            /* WFI fast-forward elapsed time above is low-power time:
             * the ETM cycle counter stops there, so route the wake
             * through the observer (emits a U=1 cycle-count packet
             * when CCI is on) instead of skipping it silently. */
            if (ff_us > 0 && __builtin_expect(etm_trace_active, 0))
                etm_observe_idle_wake(c);
        }

        /* Use bind/unbind to avoid double save/restore overhead of cpu_step_core.
         * Run up to `quantum` instructions under one bind: the bind/unbind
         * pair copies ~80 context fields plus the register/VFP files, so
         * re-binding per instruction (the old quantum=1 cooperative loop)
         * capped throughput at ~6M guest instr/s and made the pico-linux
         * nested-boot workload look like a stall (both ARM cores burning
         * billions of instructions while the nested kernel advanced only
         * ~2k instructions per million dual steps). Callers that need
         * exact one-instruction semantics (tests, TUI single-step, GDB)
         * pass quantum=1 via dual_core_step(). The quantum breaks on
         * WFI entry, halt, or a --expect-bkpt hit so sleep/wake and
         * stop behaviour are unchanged. */
        cpu_bind_context_t ctx;
        if (!cpu_bind_core_context(c, &ctx)) continue;
        if (quantum < 1) quantum = 1;
        for (int q = 0; q < quantum; q++) {
            cpu_step();
            if (cores[c].is_wfi || cpu.r[15] == 0xFFFFFFFFu ||
                __builtin_expect(emulator_expect_bkpt_hit, 0))
                break;
        }
        cpu_unbind_core_context(c, &ctx);
        /* Park snapshot: a core that just slept in WFI/WFE starts its
         * SysTick free-run delta from here (its own executed cycles up
         * to the sleep instruction already ticked its SysTick). */
        if (cores[c].is_wfi) {
            coop_wfe_sleep_snap[c] = global_cycle_count;
            coop_wfe_sleep_valid[c] = 1;
        }
    }
    return (global_cycle_count - start_cycles) - ff_cycles;
}

void dual_core_step(void) {
    dual_core_step_q(1);
}

int cpu_is_halted_core(int core_id) {
    if (core_id >= NUM_CORES) return 1;
    return cores[core_id].is_halted;
}

/* ========================================================================
 * Boot2 Detection
 *
 * RP2040 flash layout: first 256 bytes (offset 0x000-0x0FF) are the
 * second-stage bootloader (boot2).  The application vector table lives
 * at offset 0x100.  If boot2 is present we start execution from
 * 0x10000000 so the real boot2 code configures XIP/SSI before jumping
 * to the application.  Otherwise we skip straight to the app.
 *
 * Detection: boot2 is present when the first flash word is non-trivial
 * (not 0x00000000 or 0xFFFFFFFF) and the vector table at +0x100 also
 * contains a plausible initial SP (in RAM range).
 * ======================================================================== */

static int boot2_detected = 0;

int cpu_has_boot2(void) {
    uint32_t first_word;
    memcpy(&first_word, &cpu.flash[0], 4);

    if (first_word == 0x00000000 || first_word == 0xFFFFFFFF) {
        return 0;
    }

    /* flash[0] is a stack pointer → this IS the vector table (Arduino
     * RP2350 UF2s, RP2040-style images), not boot2. Boot2 starts with
     * Thumb code, never a RAM address. Check FIRST: the old order
     * checked sp100-validity before this and misdetected Arduino
     * images (sp100=0x10000111 garbage) as boot2, forcing PC to
     * FLASH_BASE+boot2-padding instead of the real reset vector. */
    if (first_word >= 0x20000000u && first_word < 0x21000000u) {
        return 0;  /* flash[0] looks like SP → no boot2, app at 0x10000000 */
    }

    /* Also verify the vector table at +0x100 looks valid (generous SRAM range) */
    uint32_t sp_word;
    memcpy(&sp_word, &cpu.flash[0x100], 4);
    if (sp_word < 0x20000000u || sp_word >= 0x21000000u) {
        return 0;
    }

    return 1;
}

void cpu_reset_core(int core_id) {
    if (core_id >= NUM_CORES) return;

    cpu_state_dual_t *c = &cores[core_id];
    set_active_core(core_id);

    memset(c->r, 0, sizeof(c->r));
    c->xpsr = 0x01000000;
    c->step_count = 0;
    c->is_halted = (core_id == CORE1) ? 1 : 0;
    /* Lockstep rule (pico-emu.md): reset clears ALL sticky state
     * synchronously — a WFI/masked/in-handler flag surviving reset
     * desyncs one board's lane forever. (is_wfi was missed here
     * before: a reset during sleep never woke.) */
    c->is_wfi = 0;
    c->wfe_event = 0;
    c->faultmask = 0;
    c->in_handler_mode = 0;
    c->current_irq = 0xFFFFFFFF;
    c->vtor = 0x10000100;
    c->primask = 0;
    c->basepri = 0;
    c->it_base = 0;
    c->it_mask = 0;
    c->it_pos = 0;
    c->it_len = 0;
    c->exception_depth = 0;
    c->control = 0;
    c->sp_msp = 0;
    c->sp_psp = 0;
    c->is_nonsecure = 0; /* reset enters Secure state */
    memset(c->tz_exc_ns, 0, sizeof(c->tz_exc_ns));
    memset(c->exception_stack, 0, sizeof(c->exception_stack));
    memset(c->it_stack, 0, sizeof(c->it_stack));
    /* Extended coprocessor state resets with the core (POR: zero). */
    memset(c->vfp_s, 0, sizeof(c->vfp_s));
    c->vfp_fpscr = 0;
    c->mve_vpr = 0;
    c->dcp_x = 0; c->dcp_y = 0; c->dcp_ef = 0;
    c->dcp_from_int = 0; c->dcp_rmode = 0;
    c->dcp_wxms_lo = 0; c->dcp_wxms_seen = 0;
    c->dcp_pending_valid = 0; c->dcp_pending = 0;
    c->dcp_ns_x = 0; c->dcp_ns_y = 0; c->dcp_ns_ef = 0;
    c->dcp_ns_from_int = 0; c->dcp_ns_rmode = 0;
    c->dcp_ns_wxms_lo = 0; c->dcp_ns_wxms_seen = 0;
    c->dcp_ns_pending_valid = 0; c->dcp_ns_pending = 0;

    if (core_id == CORE0) {
        if (boot2_detected) {
            /* Boot2 present: start from flash base, boot2 sets up XIP
             * and eventually jumps to the application at +0x100.
             * Use top of SRAM as initial SP (boot2 sets its own). */
            c->r[13] = RAM_BASE + RAM_SIZE;
            c->r[15] = FLASH_BASE;
            fprintf(stderr, "[Boot2] Starting boot2 from 0x%08X\n", FLASH_BASE);
        } else {
            /* No boot2 detected.  Determine vector table location:
             * - If flash[0] looks like a stack pointer (in SRAM address
             *   space 0x20000000–0x20FFFFFF), the vector table IS at
             *   0x10000000 (firmware has no boot2 stage).
             * - Otherwise assume the application starts at +0x100
             *   (boot2 was present but not detected, e.g. CRC mismatch). */
            uint32_t sp0;
            memcpy(&sp0, &cpu.flash[0], 4);
            uint32_t vector_table;
            if (sp0 >= 0x20000000u && sp0 < 0x21000000u) {
                vector_table = FLASH_BASE;          /* vector table at base */
                c->vtor = FLASH_BASE;
            } else {
                vector_table = FLASH_BASE + 0x100;  /* vector table at +0x100 */
            }
            uint32_t initial_sp = mem_read32(vector_table);
            uint32_t reset_vector = mem_read32(vector_table + 4);

            c->r[13] = initial_sp;
            c->r[15] = reset_vector & ~1;
        }

        /* Reset SP is the MSP (Thread, SPSEL=0); the bootrom leaves
         * PSP = initial SP as well (an RTOS first PendSV with
         * PSP=0 would save 0xFFFFFFD8 into the idle task's TCB). */
        c->sp_msp = c->r[13];
        c->sp_psp = c->r[13];

        if (c->debug_enabled) {
            printf("[CORE%d] Reset to PC=0x%08X SP=0x%08X\n",
                   core_id, c->r[15], c->r[13]);
        }
    }
}

void cpu_set_boot2(int enable) {
    boot2_detected = enable;
}

/* ========================================================================
 * Dual-Core Exception Handling
 * ======================================================================== */

void cpu_exception_entry_dual(int core_id, uint32_t vector_num) {
    if (core_id >= NUM_CORES) return;

    cpu_state_dual_t *c = &cores[core_id];
    set_active_core(core_id);

    uint32_t vector_offset = vector_num * 4;
    uint32_t handler_addr = mem_read32_dual(core_id, c->vtor + vector_offset);

    if (c->debug_enabled) {
        printf("[CORE%d] Exception %u -> Handler 0x%08X\n",
               core_id, vector_num, handler_addr);
    }

    uint32_t etm_ret_pc = c->r[15];
    uint32_t sp = c->r[13];

    sp -= 4; mem_write32_dual(core_id, sp, c->xpsr);
    sp -= 4; mem_write32_dual(core_id, sp, c->r[15]);
    sp -= 4; mem_write32_dual(core_id, sp, c->r[14]);
    sp -= 4; mem_write32_dual(core_id, sp, c->r[12]);
    sp -= 4; mem_write32_dual(core_id, sp, c->r[3]);
    sp -= 4; mem_write32_dual(core_id, sp, c->r[2]);
    sp -= 4; mem_write32_dual(core_id, sp, c->r[1]);
    sp -= 4; mem_write32_dual(core_id, sp, c->r[0]);

    /* Extended (FP) frame below the basic frame, as in
     * cpu_exception_entry (FType=0 when the FPU is enabled). */
    if (membus_rp2350_mode && cpacr_vfp_allowed() && (nvic_states[core_id].fpccr & SCB_FPCCR_ASPEN)) {
        sp -= 4; mem_write32_dual(core_id, sp, c->vfp_fpscr);
        for (int i = 15; i >= 0; i--) { sp -= 4; mem_write32_dual(core_id, sp, c->vfp_s[i]); }
    }
    /* Banked stacks, as in cpu_exception_entry: frame on the
     * interrupted context's stack, handler on MSP. */
    {
        int src_psp = (c->current_irq == 0xFFFFFFFFu) && (c->control & 2u);
        int src_handler = (c->current_irq != 0xFFFFFFFFu);
        int ext_frame = membus_rp2350_mode && cpacr_vfp_allowed() && (nvic_states[core_id].fpccr & SCB_FPCCR_ASPEN);
        if (src_psp) { c->sp_psp = sp; c->r[13] = c->sp_msp; }
        else c->r[13] = sp;
        c->r[14] = src_handler ? 0xFFFFFFF1u : src_psp ? 0xFFFFFFFDu : 0xFFFFFFF9u;
        if (ext_frame) c->r[14] &= ~0x10u;
    }
    c->r[15] = handler_addr & ~1u;
    c->in_handler_mode = 1;
    c->it_base = 0;
    c->it_mask = 0;
    c->it_pos = 0;
    c->it_len = 0;

    if (__builtin_expect(etm_trace_active, 0)) {
        etm_observe_arm_el(core_id, 3u);
        etm_observe_exception_entry(core_id, vector_num, etm_ret_pc, c->r[15]);
    }
}

void cpu_exception_return_dual(int core_id, uint32_t lr_value) {
    if (core_id >= NUM_CORES) return;

    cpu_state_dual_t *c = &cores[core_id];
    set_active_core(core_id);

    /* Unstack from the EXC_RETURN-selected stack (bit2=PSP). */
    int target_psp = (lr_value & 4u) != 0;
    uint32_t handler_msp = (c->current_irq == 0xFFFFFFFFu && (c->control & 2u))
        ? c->sp_msp : c->r[13];
    uint32_t sp = target_psp
        ? (((c->current_irq == 0xFFFFFFFFu && (c->control & 2u)) ? c->r[13] : c->sp_psp))
        : handler_msp;

    if ((lr_value & 0x10u) == 0) { /* extended frame (FType=0) */
        for (int i = 0; i < 16; i++) { c->vfp_s[i] = mem_read32_dual(core_id, sp); sp += 4; }
        c->vfp_fpscr = mem_read32_dual(core_id, sp); sp += 4;
    }
    uint32_t r0 = mem_read32_dual(core_id, sp); sp += 4;
    uint32_t r1 = mem_read32_dual(core_id, sp); sp += 4;
    uint32_t r2 = mem_read32_dual(core_id, sp); sp += 4;
    uint32_t r3 = mem_read32_dual(core_id, sp); sp += 4;
    uint32_t r12 = mem_read32_dual(core_id, sp); sp += 4;
    uint32_t lr = mem_read32_dual(core_id, sp); sp += 4;
    uint32_t pc = mem_read32_dual(core_id, sp); sp += 4;
    uint32_t xpsr = mem_read32_dual(core_id, sp); sp += 4;

    c->r[0] = r0;
    c->r[1] = r1;
    c->r[2] = r2;
    c->r[3] = r3;
    c->r[12] = r12;
    c->r[14] = lr;
    c->r[15] = pc & ~1u;
    c->xpsr = xpsr;
    if (target_psp) { c->sp_psp = sp; c->sp_msp = handler_msp; c->r[13] = sp; c->control |= 2u; }
    else c->r[13] = sp;
    c->in_handler_mode = 0;

    if (c->debug_enabled) {
        printf("[CORE%d] Exception return to PC=0x%08X\n", core_id, c->r[15]);
    }

    if (__builtin_expect(etm_trace_active, 0)) {
        /* This helper always clears in_handler_mode above (return
         * to Thread), so the EL element is EL0. */
        etm_observe_arm_el(core_id, 0u);
        etm_observe_exception_return(core_id, c->r[15]);
    }
}

int any_core_running(void) {
    for (int i = 0; i < num_active_cores; i++) {
        if (!cores[i].is_halted) {
            return 1;  /* WFI cores still count as running */
        }
    }
    return 0;
}

void dual_core_status(void) {
    fprintf(stderr, "[DUAL-CORE STATUS]\n");
    for (int i = 0; i < NUM_CORES; i++) {
        fprintf(stderr, "[CORE%d] Status: %s\n", i, cores[i].is_halted ? "HALTED" : "RUNNING");
        fprintf(stderr, "[CORE%d] PC=0x%08X SP=0x%08X\n", i, cores[i].r[15], cores[i].r[13]);
        fprintf(stderr, "[CORE%d] Step count: %u\n", i, cores[i].step_count);
    }
}

void cpu_set_debug_core(int core_id, int enabled) {
    if (core_id >= NUM_CORES) return;
    cores[core_id].debug_enabled = enabled;
}

/* ========================================================================
 * SIO (Single-Cycle I/O) Operations
 * ======================================================================== */

uint32_t sio_get_core_id(void) {
    return get_active_core();
}

void sio_set_core1_reset(int assert_reset) {
    if (assert_reset) {
        cores[CORE1].is_halted = 1;
        core1_bootrom.waiting_for_launch = 0;
        core1_bootrom.launch_count = 0;
        memset(&fifo[CORE1], 0, sizeof(fifo[CORE1]));
    } else {
        cores[CORE1].is_halted = 1;
        core1_bootrom.waiting_for_launch = 1;
        core1_bootrom.launch_count = 0;
        memset(&fifo[CORE1], 0, sizeof(fifo[CORE1]));
        fifo_try_push(CORE0, 0);
        bootrom_last_push_us = timer_state.time_us;
    }
}

void sio_set_core1_stall(int stall) {
    (void)stall;
}

int sio_core1_bootrom_handle_fifo_write(uint32_t val) {
    if (!core1_bootrom.waiting_for_launch) {
        return 0;
    }

    /* Bootrom echoes every word back to core0 (readiness/lockout
     * handshakes depend on it), but only the launch cmd_sequence
     * {0,0,1,vtor,sp,entry} (pico-sdk multicore_launch_core1_raw)
     * launches core1. launch_count is the sequence state: 0/1/2 =
     * leading 0s / expecting 1, 3/4/5 = collecting vtor/sp/entry into
     * launch_words[3..5]. Counting arbitrary pre-launch writes (e.g.
     * multicore lockout magics 0x73a8831e during flash ops in guest
     * setup(), before core1 is launched) launched core1 with garbage
     * VTOR/SP/PC and then stopped echoing the real handshake —
     * GP2040-CE deadlocked in multicore_launch_core1's pop, so its
     * tud_task() loop never ran and USB enumeration stalled arming
     * EP0 IN for the first GET_DESCRIPTOR. */
    fifo_try_push(CORE0, val);
    {
        int launch_now = 0;
        switch (core1_bootrom.launch_count) {
        case 0: /* idle: 0 = readiness ping, 1 = launch */
        case 1: /* saw ping(s), expecting launch 1 */
            if (val == 1)
                core1_bootrom.launch_count = 3;
            else
                core1_bootrom.launch_count = (val == 0) ? 1 : 0;
            break;
        case 2:
            core1_bootrom.launch_count = 0;
            break;
        case 3:
            core1_bootrom.launch_words[3] = val;
            core1_bootrom.launch_count = 4;
            break;
        case 4:
            core1_bootrom.launch_words[4] = val;
            core1_bootrom.launch_count = 5;
            break;
        case 5:
            core1_bootrom.launch_words[5] = val;
            launch_now = 1;
            break;
        default:
            core1_bootrom.launch_count = 0;
            break;
        }
        if (!launch_now) return 1;
    }

    {
        memset(cores[CORE1].r, 0, sizeof(cores[CORE1].r));
        cores[CORE1].vtor = core1_bootrom.launch_words[3];
        cores[CORE1].r[13] = core1_bootrom.launch_words[4];
        cores[CORE1].sp_msp = core1_bootrom.launch_words[4];
        cores[CORE1].sp_psp = core1_bootrom.launch_words[4];
        cores[CORE1].control = 0;
        cores[CORE1].current_irq = 0xFFFFFFFFu;
        cores[CORE1].exception_depth = 0;
        cores[CORE1].r[15] = core1_bootrom.launch_words[5] & ~1u;
        /* Bootrom launches with `blx entry`: LR = return address into the
         * bootrom dead-quiet hang (see CORE1_BOOTROM_DEAD_PC). Leaving LR=0
         * (memset above) made returning entries pop PC=0 and execute the
         * modelled ROM at 0 as a NOP slide back into the trampoline with
         * SP climbing +0x80/iteration until a heap/core0-stack word became
         * PC and faulted (MicroPython _thread exit: PC=0x20009830
         * LR=0x1000BB9D SP=0x20081AC0). A fresh launch also clears any
         * WFI park left by the previous incarnation. */
        cores[CORE1].r[14] = CORE1_BOOTROM_DEAD_PC | 1u;
        cores[CORE1].is_wfi = 0;
        cores[CORE1].xpsr = 0x01000000;
        cores[CORE1].current_irq = 0xFFFFFFFF;
        cores[CORE1].primask = 0;
        cores[CORE1].basepri = 0;
        cores[CORE1].control = 0;
        cores[CORE1].is_nonsecure = 0;
        cores[CORE1].is_halted = 0;
        core1_bootrom.waiting_for_launch = 0;
        core1_bootrom.launch_count = 0;

        /* Auto-activate Core 1 so dual_core_step/corepool will step it */
        if (num_active_cores < 2) {
            num_active_cores = 2;
            fprintf(stderr, "[CORE1] Launched by firmware — dual-core now active\n");
            /* If threaded mode is active, start a thread for Core 1 */
            corepool_start_core_thread(CORE1);
        }

        corepool_wake_cores();  /* Wake Core 1 thread */
    }

    return 1;
}

/* Bootrom readiness re-announce: real boot ROM keeps announcing while
 * core1 waits for launch; our single synchronous push gets drained by SDK
 * reset itself, leaving later readiness checks (littleOS supervisor:
 * reset, sleep 10ms, check VLD) empty -> single-core fallback. Re-push
 * if core0's queue ran dry and >1ms passed: fast drain loops (launch
 * handshake, microseconds apart) never trip the gate. */
void sio_bootrom_poll(void) {
    if (!core1_bootrom.waiting_for_launch) return;
    if (fifo[CORE0].count != 0) return;
    uint64_t now = timer_state.time_us;
    if (now - bootrom_last_push_us < 1000) return;
    if (fifo_try_push(CORE0, 0))
        bootrom_last_push_us = now;
}

/* ========================================================================
 * Spinlock Operations
 * ======================================================================== */

uint32_t spinlock_acquire(uint32_t lock_num) {
    if (lock_num >= SPINLOCK_SIZE) return 0;

    if (spinlocks[lock_num] & SPINLOCK_LOCKED) {
        return 0;
    }

    spinlocks[lock_num] = SPINLOCK_VALID | SPINLOCK_LOCKED;
    return 1u << lock_num;
}

void spinlock_release(uint32_t lock_num) {
    if (lock_num >= SPINLOCK_SIZE) return;
    spinlocks[lock_num] = 0;
}

/* Non-secure SIO bank spinlocks: identical claim/release semantics on
 * the duplicated bank (datasheet §3.1.1/§3.1.4). */
uint32_t spinlock_ns_acquire(uint32_t lock_num) {
    if (lock_num >= SPINLOCK_SIZE) return 0;
    if (spinlocks_ns[lock_num] & SPINLOCK_LOCKED) return 0;
    spinlocks_ns[lock_num] = SPINLOCK_VALID | SPINLOCK_LOCKED;
    return 1u << lock_num;
}

void spinlock_ns_release(uint32_t lock_num) {
    if (lock_num >= SPINLOCK_SIZE) return;
    spinlocks_ns[lock_num] = 0;
}

/* ========================================================================
 * Multicore FIFO Operations
 * ======================================================================== */

/* Hardware depth: 8 words (RP2040) / 4 words (RP2350). The circular
 * storage is FIFO_DEPTH entries; only the first sio_fifo_depth()
 * slots are usable, which is what FIFO_ST.RDY/WOF observe. */
int sio_fifo_depth(void) {
    return membus_rp2350_mode ? SIO_FIFO_DEPTH_RP2350 : SIO_FIFO_DEPTH_RP2040;
}

/* Pend the RECEIVING core's FIFO IRQ (core-local line — datasheet: the
 * SIO IRQ for each core is the OR of its FIFO_ST VLD/WOF/ROE). RP2040
 * uses distinct numbers per core (15 = PROC0, 16 = PROC1); RP2350
 * uses one core-local line (25 = SIO_IRQ_FIFO) on both cores. The old
 * nvic_signal_rp2350_irq() call both pended both NVICs and, on RP2350,
 * translated core1's FIFO IRQ to 26 (the doorbell line). */
void sio_signal_fifo_irq(int core) {
    if (core < 0 || core >= NUM_CORES) return;
    uint32_t irq;
    if (membus_rp2350_mode)
        irq = RP2350_IRQ_SIO_IRQ_FIFO;
    else
        irq = (core == CORE0) ? IRQ_SIO_IRQ_PROC0 : IRQ_SIO_IRQ_PROC1;
    nvic_signal_irq_core(core, irq);
}

int fifo_is_empty(int core_id) {
    if (core_id >= NUM_CORES) return 1;
    return fifo[core_id].count == 0;
}

int fifo_is_full(int core_id) {
    if (core_id >= NUM_CORES) return 1;
    return fifo[core_id].count >= (uint32_t)sio_fifo_depth();
}

uint32_t fifo_pop(int core_id) {
    if (core_id >= NUM_CORES) return 0;

    if (fifo[core_id].count == 0) {
        if (cpu.debug_enabled)
            printf("[FIFO] WARNING: Pop on empty FIFO for core %d\n", core_id);
        return 0;
    }


    uint32_t val = fifo[core_id].messages[fifo[core_id].read_ptr];
    fifo[core_id].read_ptr = (fifo[core_id].read_ptr + 1) % FIFO_DEPTH;
    fifo[core_id].count--;

    return val;
}

void fifo_push(int core_id, uint32_t val) {
    if (core_id >= NUM_CORES) return;

    if (fifo_is_full(core_id)) {
        if (cpu.debug_enabled)
            printf("[FIFO] WARNING: Push on full FIFO for core %d, dropping\n", core_id);
        return;
    }

    fifo[core_id].messages[fifo[core_id].write_ptr] = val;
    fifo[core_id].write_ptr = (fifo[core_id].write_ptr + 1) % FIFO_DEPTH;
    fifo[core_id].count++;
}

int fifo_try_pop(int core_id, uint32_t *val) {
    if (core_id >= NUM_CORES) return 0;

    if (fifo[core_id].count == 0) {
        return 0;
    }

    *val = fifo[core_id].messages[fifo[core_id].read_ptr];
    fifo[core_id].read_ptr = (fifo[core_id].read_ptr + 1) % FIFO_DEPTH;
    fifo[core_id].count--;

    return 1;
}

int fifo_try_push(int core_id, uint32_t val) {
    if (core_id >= NUM_CORES) return 0;

    if (fifo_is_full(core_id)) {
        return 0;
    }

    fifo[core_id].messages[fifo[core_id].write_ptr] = val;
    fifo[core_id].write_ptr = (fifo[core_id].write_ptr + 1) % FIFO_DEPTH;
    fifo[core_id].count++;

    /* Signal SIO IRQ for the receiving core (core-local line) */
    sio_signal_fifo_irq(core_id);

    return 1;
}

/* Non-secure bank FIFO twins (datasheet §3.1.1/§3.1.5: separate
 * mailboxes and a separate IRQ line, SIO_IRQ_FIFO_NS = 27). NS pushes
 * never feed the Secure bootrom core1-launch handshake. */
void sio_signal_fifo_ns_irq(int core) {
    if (core < 0 || core >= NUM_CORES) return;
    if (membus_rp2350_mode)
        nvic_signal_irq_core(core, RP2350_IRQ_SIO_IRQ_FIFO_NS);
}

int fifo_ns_is_empty(int core_id) {
    if (core_id >= NUM_CORES) return 1;
    return fifo_ns[core_id].count == 0;
}

int fifo_ns_is_full(int core_id) {
    if (core_id >= NUM_CORES) return 1;
    return fifo_ns[core_id].count >= (uint32_t)sio_fifo_depth();
}

int fifo_ns_try_pop(int core_id, uint32_t *val) {
    if (core_id >= NUM_CORES) return 0;
    if (fifo_ns[core_id].count == 0) return 0;
    *val = fifo_ns[core_id].messages[fifo_ns[core_id].read_ptr];
    fifo_ns[core_id].read_ptr =
        (fifo_ns[core_id].read_ptr + 1) % FIFO_DEPTH;
    fifo_ns[core_id].count--;
    return 1;
}

int fifo_ns_try_push(int core_id, uint32_t val) {
    if (core_id >= NUM_CORES) return 0;
    if (fifo_ns_is_full(core_id)) return 0;
    fifo_ns[core_id].messages[fifo_ns[core_id].write_ptr] = val;
    fifo_ns[core_id].write_ptr =
        (fifo_ns[core_id].write_ptr + 1) % FIFO_DEPTH;
    fifo_ns[core_id].count++;
    sio_signal_fifo_ns_irq(core_id);
    return 1;
}
