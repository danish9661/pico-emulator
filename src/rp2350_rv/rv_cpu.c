/*
 * Hazard3 RISC-V CPU Engine — RV32I Base Integer
 *
 * Phase 1: Complete RV32I (37 instructions)
 *   - R-type: ADD, SUB, SLL, SLT, SLTU, XOR, SRL, SRA, OR, AND
 *   - I-type: ADDI, SLTI, SLTIU, XORI, ORI, ANDI, SLLI, SRLI, SRAI
 *   - I-type loads: LB, LH, LW, LBU, LHU
 *   - S-type stores: SB, SH, SW
 *   - B-type branches: BEQ, BNE, BLT, BGE, BLTU, BGEU
 *   - U-type: LUI, AUIPC
 *   - J-type: JAL, JALR
 *   - System: ECALL, EBREAK, FENCE
 *   - CSR: CSRRW, CSRRS, CSRRC, CSRRWI, CSRRSI, CSRRCI
 */

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include "rp2350_rv/rv_cpu.h"
#include "rp2350_rv/rv_bootrom.h"
#include "rp2350_rv/rv_membus.h"
#include "rp2350_rv/rv_icache.h"
#include "rp2350_rv/rp2350_memmap.h"
#include "emulator.h"
#include "devtools.h"
#include "timer.h"
#include "uart.h"

/* ========================================================================
 * Memory access wrappers — route through RP2350 bus when available,
 * fall back to RP2040 global membus otherwise.
 * ======================================================================== */

/* Fast paths: direct SRAM/flash array access for the common regions
 * (the full membus chain is the per-access cost driver in the RV
 * interpreter). SRAM window 0x20000000..+520K; flash via XIP offset
 * helper is *not* inlined here (alias translation), so flash reads
 * still route through rv_mem_*. */
#define RV_SRAM_FAST_BASE 0x20000000u
static inline int rv_sram_fast(rv_cpu_state_t *cpu, uint32_t addr) {
    return cpu->bus && addr >= RV_SRAM_FAST_BASE &&
           addr < RV_SRAM_FAST_BASE + RV_SRAM_SIZE;
}
/* Record which hart is accessing the bus: the shared SIO model keys
 * per-core state (FIFO ends, CPUID, interpolators) off the executing
 * core, and RV harts otherwise all alias hart 0 there. */
static inline void rv_bus_set_hart(rv_cpu_state_t *cpu) {
    if (cpu->bus) {
        int h = cpu->hart_id;
        ((rv_membus_state_t *)cpu->bus)->current_hart =
            (h >= 0 && h < 2) ? h : 0;
        /* Privilege for SIO banking / ACCESSCTRL (datasheet
         * SS3.1.1 + SS10.6.2): cpu->privilege is 3 (Machine) or
         * 0 (User) on Hazard3/RP2350 (mret maps non-M to U). */
        ((rv_membus_state_t *)cpu->bus)->current_privilege =
            cpu->privilege;
    }
}
/* ACCESSCTRL gate for one endpoint register, inlined mirror of
 * rp2350_periph_accessctrl_blocked() (rp2350_periph.c) for the hot
 * 32-bit fast paths below: Machine mode (privilege 3) needs the SP
 * bit (bit3), or NSP (bit1) on hart1 with FORCE_CORE_NS; User mode
 * needs NSP+NSU (bits1:0). regidx = endpoint_offset >> 2. Defaults
 * are 0xFF-filled, so unprogrammed guests never block (unchanged). */
static inline int rv_ac_blocked_idx(rv_membus_state_t *bus,
                                    rv_cpu_state_t *cpu, uint32_t regidx) {
    uint32_t reg = bus->periph.accessctrl_regs[regidx & 0x3Fu];
    if (cpu->privilege == 3) {
        int h = cpu->hart_id;
        h = (h >= 0 && h < 2) ? h : 0;
        if ((h & 1) && (bus->periph.accessctrl_regs[0x04u >> 2] & 2u))
            return !(reg & 2u); /* NSP */
        return !(reg & 8u);     /* SP */
    }
    return !((reg & 2u) && (reg & 1u)); /* NSU needs NSP+NSU */
}

/* Hot peripheral 32-bit fast paths. Profiled on littleOS RP2350 RV32
 * (native, 30M steps): ~42% of all instructions are non-SRAM 32-bit
 * reads and >99.9% of those target TIMER0 (0x400B0000, TIMERAWL/H
 * poll loops in the scheduler idle path). Each such read previously
 * paid the full rv_mem_read32 chain: rv_ac_blocked() (external call
 * into rp2350_periph_accessctrl_blocked + accessctrl_endpoint_offset
 * linear scan), qdev_psram_size(), rv_xip_offset() and ~15 routing
 * compares before reaching the TIMER0/UART hoists. The blocks below
 * are exactly the hoists already present in rv_mem_read32/rv_mem_
 * write32, reached here directly; their address windows are disjoint
 * from the SRAM/ROM/PSRAM/flash checks that precede the hoists in
 * rv_membus.c, and the ACCESSCTRL endpoint gate is applied inline
 * (blocked read = 0, blocked write = dropped, as in rv_membus.c).
 * Endpoint register indexes: TIMER0 0x98>>2=38, TIMER1 0x9C>>2=39,
 * UART0 0xA0>>2=40, UART1 0xA4>>2=41 (devtools.c endpoint map). */
static inline uint32_t rv_read32(rv_cpu_state_t *cpu, uint32_t addr) {
    if (rv_sram_fast(cpu, addr)) {
        uint32_t v;
        memcpy(&v, &((rv_membus_state_t *)cpu->bus)->sram[addr - RV_SRAM_FAST_BASE], 4);
        return v;
    }
    if (cpu->bus) {
        rv_membus_state_t *bus = (rv_membus_state_t *)cpu->bus;
        uint32_t blk = addr & ~0x3FFFu;
        if (blk == RP2350_TIMER0_BASE || blk == RP2350_TIMER1_BASE ||
            blk == RP2350_UART0_BASE || blk == RP2350_UART1_BASE) {
            rv_bus_set_hart(cpu);
            uint32_t idx = (blk == RP2350_TIMER0_BASE) ? 38u :
                           (blk == RP2350_TIMER1_BASE) ? 39u :
                           (blk == RP2350_UART0_BASE) ? 40u : 41u;
            if (rv_ac_blocked_idx(bus, cpu, idx)) return 0;
            if (blk == RP2350_TIMER0_BASE) {
                /* TIMERAWH/TIMERAWL (offsets 0x24/0x28) are pure reads
                 * of timer_state.time_us in timer_read32() — the SDK
                 * absolute-time poll — inlined here; every other
                 * offset (incl. TIMELR/TIMEHR latch pair) still goes
                 * through timer_read32() unchanged. */
                uint32_t toff = addr & 0xFFFu;
                if (toff == 0x24u) return (uint32_t)(timer_state.time_us >> 32);
                if (toff == 0x28u) return (uint32_t)timer_state.time_us;
                return timer_read32(0x40054000u | toff);
            }
            if (blk == RP2350_TIMER1_BASE)
                return rp2350_periph_read32(&bus->periph, addr);
            return uart_read32(blk == RP2350_UART0_BASE ? 0 : 1, addr & 0xFFFu);
        }
        rv_bus_set_hart(cpu);
        return rv_mem_read32(bus, addr); }
    return mem_read32(addr);
}

static inline void rv_write32(rv_cpu_state_t *cpu, uint32_t addr, uint32_t val) {
    if (rv_sram_fast(cpu, addr)) {
        memcpy(&((rv_membus_state_t *)cpu->bus)->sram[addr - RV_SRAM_FAST_BASE], &val, 4);
        return;
    }
    if (cpu->bus) {
        rv_membus_state_t *bus = (rv_membus_state_t *)cpu->bus;
        uint32_t blk = addr & ~0x3FFFu;
        if (blk == RP2350_TIMER0_BASE || blk == RP2350_TIMER1_BASE ||
            blk == RP2350_UART0_BASE || blk == RP2350_UART1_BASE) {
            rv_bus_set_hart(cpu);
            uint32_t idx = (blk == RP2350_TIMER0_BASE) ? 38u :
                           (blk == RP2350_TIMER1_BASE) ? 39u :
                           (blk == RP2350_UART0_BASE) ? 40u : 41u;
            if (rv_ac_blocked_idx(bus, cpu, idx)) return;
            if (blk == RP2350_TIMER0_BASE) {
                timer_write32(0x40054000u | (addr & 0xFFFu), val);
                return;
            }
            if (blk == RP2350_TIMER1_BASE) {
                rp2350_periph_write32(&bus->periph, addr, val);
                return;
            }
            uart_write32(blk == RP2350_UART0_BASE ? 0 : 1, addr & 0xFFFu, val);
            return;
        }
        rv_bus_set_hart(cpu);
        rv_mem_write32(bus, addr, val); }
    else
        mem_write32(addr, val);
}

static inline uint16_t rv_read16(rv_cpu_state_t *cpu, uint32_t addr) {
    if (rv_sram_fast(cpu, addr)) {
        uint16_t v;
        memcpy(&v, &((rv_membus_state_t *)cpu->bus)->sram[addr - RV_SRAM_FAST_BASE], 2);
        return v;
    }
    if (cpu->bus) { rv_bus_set_hart(cpu);
        return rv_mem_read16((rv_membus_state_t *)cpu->bus, addr); }
    return mem_read16(addr);
}

static inline void rv_write16(rv_cpu_state_t *cpu, uint32_t addr, uint16_t val) {
    if (rv_sram_fast(cpu, addr)) {
        memcpy(&((rv_membus_state_t *)cpu->bus)->sram[addr - RV_SRAM_FAST_BASE], &val, 2);
        return;
    }
    if (cpu->bus) { rv_bus_set_hart(cpu);
        rv_mem_write16((rv_membus_state_t *)cpu->bus, addr, val); }
    else
        mem_write16(addr, val);
}

static inline uint8_t rv_read8(rv_cpu_state_t *cpu, uint32_t addr) {
    if (rv_sram_fast(cpu, addr))
        return ((rv_membus_state_t *)cpu->bus)->sram[addr - RV_SRAM_FAST_BASE];
    if (cpu->bus) { rv_bus_set_hart(cpu);
        return rv_mem_read8((rv_membus_state_t *)cpu->bus, addr); }
    return mem_read8(addr);
}

static inline void rv_write8(rv_cpu_state_t *cpu, uint32_t addr, uint8_t val) {
    if (rv_sram_fast(cpu, addr)) {
        ((rv_membus_state_t *)cpu->bus)->sram[addr - RV_SRAM_FAST_BASE] = val;
        return;
    }
    if (cpu->bus) { rv_bus_set_hart(cpu);
        rv_mem_write8((rv_membus_state_t *)cpu->bus, addr, val); }
    else
        mem_write8(addr, val);
}

/* ========================================================================
 * RV32I Opcode Map (bits [6:0])
 * ======================================================================== */

#define OP_LUI      0x37
#define OP_AUIPC    0x17
#define OP_JAL      0x6F
#define OP_JALR     0x67
#define OP_BRANCH   0x63
#define OP_LOAD     0x03
#define OP_STORE    0x23
#define OP_IMM      0x13
#define OP_REG      0x33
#define OP_FENCE    0x0F
#define OP_AMO      0x2F
#define OP_SYSTEM   0x73
#define OP_CUSTOM0  0x0B
#define OP_LOAD_FP  0x07  /* Zfinx single-float loads (FLW) */
#define OP_STORE_FP 0x27  /* Zfinx single-float stores (FSW) */
#define OP_FMADD    0x43  /* Zfinx fused multiply-add */
#define OP_FMSUB    0x47  /* Zfinx fused multiply-sub */
#define OP_FNMSUB   0x4B  /* Zfinx fused negated multiply-sub */
#define OP_FNMADD   0x4F  /* Zfinx fused negated multiply-add */
#define OP_FP       0x53  /* Zfinx single-float arithmetic */

/* ========================================================================
 * Initialization
 * ======================================================================== */

void rv_cpu_init(rv_cpu_state_t *cpu, int hart_id) {
    memset(cpu, 0, sizeof(*cpu));
    cpu->hart_id = hart_id;
    cpu->is_halted = 1;  /* Start halted until reset */

    /* Initialize misa: RV32IMAC + Zfinx single-float (integer regs).
     * F bit set (single-precision present); Zfinx has no separate D/E/U
     * misa bits — software probes fcsr (0x003) which reads/writes. */
    cpu->csr[CSR_MISA] = (1u << 30)   /* MXL=1 (32-bit) */
                        | (1u << 0)    /* A - Atomics */
                        | (1u << 2)    /* C - Compressed */
                        | (1u << 5)    /* F - Single-float (Zfinx form) */
                        | (1u << 8)    /* I - Base integer */
                        | (1u << 12);  /* M - Multiply/divide */

    /* Hazard3 vendor/arch/impl IDs */
    cpu->csr[CSR_MVENDORID] = 0;       /* Non-commercial */
    cpu->csr[CSR_MARCHID]   = 0;
    cpu->csr[CSR_MIMPID]    = 0;
    cpu->csr[CSR_MHARTID]   = (uint32_t)hart_id;

    /* MEICONTEXT reset: NOIRQ (bit 15) set, everything else clear.
     * SDK startup asserts NOIRQ via csrr+bltz and ebreaks otherwise;
     * reading 0 hung RV32 boot in an ebreak park (RV32_TICK image).
     * Writes store through the generic array (dynamic IRQ-number
     * fields are not tracked — no in-tree guest needs them). */
    cpu->csr[CSR_MEICONTEXT] = 0x8000u;
    cpu->eirq_ctx_noirq = 1;    /* MEICONTEXT reset: NOIRQ, preempt stack 0 */

    /* mstatus: machine mode, interrupts disabled */
    cpu->csr[CSR_MSTATUS] = MSTATUS_MPP;  /* MPP = M-mode */
    cpu->privilege = 3;                   /* reset privilege is M */
}

void rv_cpu_reset(rv_cpu_state_t *cpu, uint32_t entry_pc) {
    cpu->pc = entry_pc;
    cpu->privilege = 3;   /* reset enters in M-mode */
    cpu->is_halted = 0;
    cpu->is_wfi = 0;
    cpu->step_count = 0;
    cpu->cycle_count = 0;
    cpu->instret_count = 0;
    memset(cpu->x, 0, sizeof(cpu->x));

    if (cpu->debug_enabled)
        fprintf(stderr, "[RV-CORE%d] Reset to PC=0x%08X\n", cpu->hart_id, entry_pc);
}

int rv_cpu_is_halted(rv_cpu_state_t *cpu) {
    return cpu->is_halted;
}

/* ========================================================================
 * CSR Access
 * ======================================================================== */

uint32_t rv_csr_read(rv_cpu_state_t *cpu, uint16_t addr) {
    switch (addr) {
    case CSR_MCYCLE:    return (uint32_t)cpu->cycle_count;
    case CSR_MCYCLEH:   return (uint32_t)(cpu->cycle_count >> 32);
    case CSR_MINSTRET:  return (uint32_t)cpu->instret_count;
    case CSR_MINSTRETH: return (uint32_t)(cpu->instret_count >> 32);
    case CSR_MHARTID:   return (uint32_t)cpu->hart_id;

    /* Hazard3 Xh3irq array CSRs (window selected by meiea_index,
     * preset by the CSR execute path from the write data). */
    case CSR_MEIEA: {
        if (cpu->bus && cpu->meiea_index < 4) {
            rv_membus_state_t *bus = (rv_membus_state_t *)cpu->bus;
            int h = cpu->hart_id < 2 ? cpu->hart_id : 0;
            return (uint32_t)(((bus->clint.ext_enable[h] >> (cpu->meiea_index * 16)) & 0xFFFFu) << 16);
        }
        return 0;
    }
    case CSR_MEIPA: {
        if (cpu->bus && cpu->meiea_index < 4) {
            rv_membus_state_t *bus = (rv_membus_state_t *)cpu->bus;
            int h = cpu->hart_id < 2 ? cpu->hart_id : 0;
            uint64_t pend = bus->clint.ext_pending | bus->clint.ext_force[h];
            return (uint32_t)(((pend >> (cpu->meiea_index * 16)) & 0xFFFFu) << 16);
        }
        return 0;
    }
    case CSR_MEIFA: {
        if (cpu->bus && cpu->meiea_index < 4) {
            rv_membus_state_t *bus = (rv_membus_state_t *)cpu->bus;
            int h = cpu->hart_id < 2 ? cpu->hart_id : 0;
            return (uint32_t)(((bus->clint.ext_force[h] >> (cpu->meiea_index * 16)) & 0xFFFFu) << 16);
        }
        return 0;
    }
    case CSR_MEIPRA: {
        if (cpu->meiea_index < 128)
            return (uint32_t)cpu->meipra_windows[cpu->meiea_index] << 16;
        return 0;
    }
    case CSR_MEINEXT: {   /* Next IRQ index <<2, MSB set when none (RO).
        * Samples at or above ppreempt, highest priority wins (ties:
        * lowest number). Any read clears the MEIFA force bit of the
        * returned IRQ (Hazard3 RTL), and stashes the sample for a
        * same-instruction update write (csrrsi meinext,1). */
        uint32_t cand_irq = 0, cand_prio = 0;
        int has = 0;
        if (cpu->bus) {
            rv_membus_state_t *bus = (rv_membus_state_t *)cpu->bus;
            has = rv_eirq_candidate(&bus->clint, cpu, cpu->eirq_ppreempt,
                                    &cand_irq, &cand_prio);
        }
        cpu->meinext_sample_valid = 1;
        cpu->meinext_sample_noirq = has ? 0 : 1;
        cpu->meinext_sample_irq = has ? cand_irq : 0;
        cpu->meinext_sample_prio = has ? cand_prio : 0;
        if (has && cpu->bus) {
            rv_membus_state_t *bus = (rv_membus_state_t *)cpu->bus;
            int h = (cpu->hart_id >= 0 && cpu->hart_id < 2) ? cpu->hart_id : 0;
            bus->clint.ext_force[h] &= ~(1ULL << cand_irq);
            return cand_irq << 2;
        }
        return 0x80000000u;
    }
    case CSR_MEICONTEXT: {  /* EIC context: preempt stack from the tracked
        * fields; NOIRQ/IRQ computed live from the ppreempt candidate
        * (0x8000 reset == NOIRQ; live tracking is what un-hung RV32 SDK
        * boot, which asserts NOIRQ via csrr+bltz). mtiesave/msiesave
        * present the current mie.mtie/msie (the SDK save sequence reads
        * with clearts in the same instruction and restores them on the
        * csrw back). */
        uint32_t irq_field = 0x8000u;
        if (cpu->bus) {
            rv_membus_state_t *bus = (rv_membus_state_t *)cpu->bus;
            uint32_t cand_irq = 0, cand_prio = 0;
            if (rv_eirq_candidate(&bus->clint, cpu, cpu->eirq_ppreempt,
                                  &cand_irq, &cand_prio))
                irq_field = (cand_irq & 0x1FFu) << 4;
        }
        uint32_t mie = cpu->csr[CSR_MIE];
        uint32_t tsave = ((mie >> 7) & 1u) << 3 | ((mie >> 3) & 1u) << 2;
        return ((cpu->eirq_pppreempt & 0xFu) << 28) |
               ((cpu->eirq_ppreempt & 0xFu) << 24) |
               ((cpu->eirq_preempt & 0x1Fu) << 16) |
               irq_field | tsave | (cpu->eirq_mreteirq & 1u);
    }

    /* Stack protection */
    case CSR_MSTACK_BASE:  return cpu->stack_base;
    case CSR_MSTACK_LIMIT: return cpu->stack_limit;

    /* Zfinx float CSRs (fcsr = frm:7-5 + fflags:4-0, stored in csr[]) */
    case CSR_FFLAGS: return cpu->csr[CSR_FCSR] & 0x1Fu;
    case CSR_FRM:    return (cpu->csr[CSR_FCSR] >> 5) & 0x7u;
    case CSR_FCSR:   return cpu->csr[CSR_FCSR] & 0xFFu;

    default:
        if (addr < RV_CSR_COUNT)
            return cpu->csr[addr];
        return 0;
    }
}

void rv_csr_write(rv_cpu_state_t *cpu, uint16_t addr, uint32_t val) {
    switch (addr) {
    case CSR_MCYCLE:    cpu->cycle_count = (cpu->cycle_count & 0xFFFFFFFF00000000ULL) | val; break;
    case CSR_MCYCLEH:   cpu->cycle_count = (cpu->cycle_count & 0xFFFFFFFF) | ((uint64_t)val << 32); break;
    case CSR_MINSTRET:  cpu->instret_count = (cpu->instret_count & 0xFFFFFFFF00000000ULL) | val; break;
    case CSR_MINSTRETH: cpu->instret_count = (cpu->instret_count & 0xFFFFFFFF) | ((uint64_t)val << 32); break;
    case CSR_MHARTID:   break;  /* Read-only */
    case CSR_MISA:      break;  /* Read-only */
    case CSR_MVENDORID: break;  /* Read-only */
    case CSR_MARCHID:   break;  /* Read-only */
    case CSR_MIMPID:    break;  /* Read-only */

    /* Hazard3 Xh3irq array writes: WINDOW[31:16] replaces the
     * 16-bit window selected by meiea_index (preset by the CSR
     * execute path from this instruction's write data). */
    case CSR_MEIEA:
        if (cpu->bus && cpu->meiea_index < 4) {
            rv_membus_state_t *bus = (rv_membus_state_t *)cpu->bus;
            int h = cpu->hart_id < 2 ? cpu->hart_id : 0;
            uint64_t m = 0xFFFFULL << (cpu->meiea_index * 16);
            bus->clint.ext_enable[h] = (bus->clint.ext_enable[h] & ~m) |
                (((uint64_t)(val >> 16) & 0xFFFFu) << (cpu->meiea_index * 16));
        }
        break;
    case CSR_MEIFA:
        if (cpu->bus && cpu->meiea_index < 4) {
            rv_membus_state_t *bus = (rv_membus_state_t *)cpu->bus;
            int h = cpu->hart_id < 2 ? cpu->hart_id : 0;
            uint64_t m = 0xFFFFULL << (cpu->meiea_index * 16);
            bus->clint.ext_force[h] = (bus->clint.ext_force[h] & ~m) |
                (((uint64_t)(val >> 16) & 0xFFFFu) << (cpu->meiea_index * 16));
        }
        break;
    case CSR_MEIPA:   /* Read-only array; write carries only INDEX */
        break;
    case CSR_MEIPRA:
        if (cpu->meiea_index < 128)
            cpu->meipra_windows[cpu->meiea_index] = (uint16_t)(val >> 16);
        break;
    case CSR_MEINEXT: /* Update bit (self-clearing): raise preempt to one
        * level above the sampled IRQ (16 when none), so the sampled
        * level IRQ cannot re-trap the dispatch loop that sampled it.
        * Uses the read sample stashed by this instruction's read half. */
        if (val & 1u) {
            uint32_t noirq, irq_n, prio;
            if (cpu->meinext_sample_valid) {
                noirq = cpu->meinext_sample_noirq;
                irq_n = cpu->meinext_sample_irq;
                prio = cpu->meinext_sample_prio;
            } else {
                noirq = 1; irq_n = 0; prio = 0;
                if (cpu->bus) {
                    rv_membus_state_t *bus = (rv_membus_state_t *)cpu->bus;
                    if (rv_eirq_candidate(&bus->clint, cpu, cpu->eirq_ppreempt,
                                          &irq_n, &prio))
                        noirq = 0;
                }
            }
            cpu->eirq_preempt = noirq ? 16u : (prio + 1 > 16u ? 16u : prio + 1);
            cpu->eirq_ctx_noirq = noirq;
            cpu->eirq_ctx_irq = noirq ? 0 : irq_n;
        }
        break;
    case CSR_MEICONTEXT: {
        /* Preempt stack + stored context fields. clearts (bit1 in the
         * written value, e.g. csrrsi meicontext,2 on handler entry)
         * clears mie.mtie/msie with precedence over mtiesave/msiesave;
         * otherwise mtiesave/msiesave OR back into mie (handler exit
         * csrw of the saved value). */
        cpu->eirq_pppreempt = (val >> 28) & 0xFu;
        cpu->eirq_ppreempt = (val >> 24) & 0xFu;
        cpu->eirq_preempt = (val >> 16) & 0x1Fu;
        cpu->eirq_ctx_noirq = (val >> 15) & 1u;
        cpu->eirq_ctx_irq = (val >> 4) & 0x1FFu;
        cpu->eirq_mreteirq = val & 1u;
        if (val & 2u) {
            cpu->csr[CSR_MIE] &= ~((1u << 7) | (1u << 3)); /* MTIE|MSIE */
        } else {
            if (val & 8u) cpu->csr[CSR_MIE] |= (1u << 7);
            if (val & 4u) cpu->csr[CSR_MIE] |= (1u << 3);
        }
        cpu->csr[CSR_MEICONTEXT] = val;
        break;
    }

    /* Zfinx float CSRs */
    case CSR_FFLAGS:
        cpu->csr[CSR_FCSR] = (cpu->csr[CSR_FCSR] & ~0x1Fu) | (val & 0x1Fu);
        break;
    case CSR_FRM:
        cpu->csr[CSR_FCSR] = (cpu->csr[CSR_FCSR] & ~0xE0u) | ((val & 0x7u) << 5);
        break;
    case CSR_FCSR:
        cpu->csr[CSR_FCSR] = val & 0xFFu;
        break;

    /* Stack protection */
    case CSR_MSTACK_BASE:
        cpu->stack_base = val;
        cpu->stack_guard_enabled = (cpu->stack_base != 0 || cpu->stack_limit != 0);
        break;
    case CSR_MSTACK_LIMIT:
        cpu->stack_limit = val;
        cpu->stack_guard_enabled = (cpu->stack_base != 0 || cpu->stack_limit != 0);
        break;

    default:
        if (addr < RV_CSR_COUNT)
            cpu->csr[addr] = val;
        break;
    }
}

/* ========================================================================
 * Trap Handling
 * ======================================================================== */

void rv_trap_enter(rv_cpu_state_t *cpu, uint32_t cause, uint32_t tval) {
    /* Xh3irq priority-stack push on external-interrupt trap entry
     * (Hazard3 RTL): pppreempt <- ppreempt <- preempt, preempt rises to
     * one level above the top candidate at the old ppreempt, mreteirq
     * set. Any other trap clears mreteirq. Returns via mret restore. */
    if (cause == MCAUSE_MEI) {
        uint32_t cand_irq = 0, cand_prio = 0;
        int has = 0;
        if (cpu->bus) {
            rv_membus_state_t *bus = (rv_membus_state_t *)cpu->bus;
            has = rv_eirq_candidate(&bus->clint, cpu, cpu->eirq_ppreempt,
                                    &cand_irq, &cand_prio);
        }
        (void)cand_irq;
        cpu->eirq_pppreempt = cpu->eirq_ppreempt & 0xFu;
        cpu->eirq_ppreempt = cpu->eirq_preempt & 0xFu;
        cpu->eirq_preempt = has ? (cand_prio + 1 > 16u ? 16u : cand_prio + 1) : 16u;
        cpu->eirq_mreteirq = 1;
    } else {
        cpu->eirq_mreteirq = 0;
    }
    /* Save current state */
    cpu->csr[CSR_MEPC] = cpu->pc;
    cpu->csr[CSR_MCAUSE] = cause;
    cpu->csr[CSR_MTVAL] = tval;

    /* Trap trace (debug builds only -- an ebreak loop here once
     * wrote 6GB in two minutes). */
    if (cpu->debug_enabled)
        fprintf(stderr, "[RV-CORE%d] TRAP: cause=0x%08X mepc=0x%08X tval=0x%08X -> handler=0x%08X\n",
                cpu->hart_id, cause, cpu->csr[CSR_MEPC], tval, cpu->csr[CSR_MTVEC] & ~3u);

    /* Save and clear MIE */
    uint32_t mstatus = cpu->csr[CSR_MSTATUS];
    if (mstatus & MSTATUS_MIE)
        mstatus |= MSTATUS_MPIE;
    else
        mstatus &= ~MSTATUS_MPIE;
    mstatus &= ~MSTATUS_MIE;        /* Disable interrupts */
    /* MPP := previous privilege (privileged spec). This was
     * previously forced to M-mode, so a trap taken from U-mode
     * (TinyOS user ELF threads, timer tick) looked to the guest
     * handler like an M-mode trap: its stack-switch test
     * (mstatus.MPP==0 -> switch to the kernel stack) never fired,
     * the trap frame was built on the user stack, and the guest's
     * kernel-stack bounds check panicked. */
    mstatus = (mstatus & ~MSTATUS_MPP) | ((cpu->privilege & 3u) << 11);
    cpu->privilege = 3;             /* trap entry enters M-mode */
    cpu->csr[CSR_MSTATUS] = mstatus;

    /* Jump to trap handler */
    uint32_t mtvec = cpu->csr[CSR_MTVEC];
    uint32_t mode = mtvec & 3;
    uint32_t base = mtvec & ~3u;

    if (mode == 1 && (cause & MCAUSE_INTERRUPT_BIT)) {
        /* Vectored mode for interrupts */
        cpu->pc = base + (cause & ~MCAUSE_INTERRUPT_BIT) * 4;
    } else {
        /* Direct mode (or exceptions in vectored mode) */
        cpu->pc = base;
    }

    cpu->in_trap = 1;

    /* ETM trace (documented mapping): a RISC-V trap entry is emitted
     * as an ETMv4 Exception packet (IHI0064 §6.4). RV32 has no ARM
     * vector numbering, so TYPE = mcause code for exceptions, or
     * 16+code when the interrupt bit (mcause[31]) is set -- mirroring
     * the ARM convention that external interrupts start at ERR=16.
     * ECALL from M-mode is code 11, timer interrupt 7 (-> TYPE 23),
     * external interrupt 11 (-> TYPE 27). The encoder's TYPE field
     * is 10 bits (5 + extended byte), ample for RV cause codes.
     * preferred-return address = mepc, handler = the mtvec target
     * just computed. Also bumps etm_exc_seq, which the rv_cpu_step
     * wrapper uses to suppress a duplicate retire observation. */
    if (__builtin_expect(etm_trace_active, 0)) {
        uint32_t code = cause & ~MCAUSE_INTERRUPT_BIT;
        uint32_t vec = (cause & MCAUSE_INTERRUPT_BIT) ? (16u + code) : code;
        /* Context element first if the trap changed privilege
         * (privilege was set to M above): EL := new privilege. */
        etm_observe_context_change(cpu->hart_id, cpu->privilege);
        etm_observe_exception_entry(cpu->hart_id, vec,
                                    cpu->csr[CSR_MEPC], cpu->pc);
    }

    if (cpu->debug_enabled)
        fprintf(stderr, "[RV-CORE%d] TRAP: cause=0x%08X mepc=0x%08X -> handler=0x%08X\n",
                cpu->hart_id, cause, cpu->csr[CSR_MEPC], cpu->pc);
}

void rv_trap_return(rv_cpu_state_t *cpu) {
    /* Xh3irq mret restore (Hazard3 RTL): when mreteirq is set, preempt
     * <- ppreempt and pppreempt clears (ppreempt itself unchanged);
     * mreteirq always clears on mret. The SDK handler csrw-restores a
     * saved meicontext before mret, so this lands preempt on the
     * foreground level. */
    if (cpu->eirq_mreteirq) {
        cpu->eirq_preempt = cpu->eirq_ppreempt & 0xFu;
        cpu->eirq_pppreempt = 0;
    }
    cpu->eirq_mreteirq = 0;
    /* Restore state from mepc */
    cpu->pc = cpu->csr[CSR_MEPC];

    /* Privileged-spec mret: privilege := MPP; MIE := MPIE;
     * MPIE := 1; MPP := least-privileged supported mode (U here,
     * Hazard3 has no S). The guest handler may have csrw'd the
     * saved mstatus (e.g. a user frame with MPP=U) just before the
     * mret -- that value is what determines the return privilege,
     * so a following trap sees the correct previous privilege in
     * MPP and ECALL reports ECALL_U vs ECALL_M correctly. */
    uint32_t mstatus = cpu->csr[CSR_MSTATUS];
    uint32_t prev_priv = (mstatus & MSTATUS_MPP) >> 11;
    cpu->privilege = (prev_priv == 3u) ? 3u : 0u;
    if (mstatus & MSTATUS_MPIE)
        mstatus |= MSTATUS_MIE;
    else
        mstatus &= ~MSTATUS_MIE;
    mstatus |= MSTATUS_MPIE;   /* Set MPIE */
    mstatus &= ~MSTATUS_MPP;   /* MPP := U (least privileged) */
    cpu->csr[CSR_MSTATUS] = mstatus;

    cpu->in_trap = 0;

    /* ETM trace: MRET is the RV32 exception return; emit an
     * Exception Return packet with the restored PC (mepc). A
     * privilege change on the return emits its Context element
     * (EL := restored privilege) first. */
    if (__builtin_expect(etm_trace_active, 0)) {
        etm_observe_context_change(cpu->hart_id, cpu->privilege);
        etm_observe_exception_return(cpu->hart_id, cpu->pc);
    }

    if (cpu->debug_enabled)
        fprintf(stderr, "[RV-CORE%d] MRET -> PC=0x%08X\n", cpu->hart_id, cpu->pc);
}

/* ========================================================================
 * Write-back helper (x0 is hardwired to zero)
 * ======================================================================== */

static inline void rv_write_rd(rv_cpu_state_t *cpu, uint32_t rd, uint32_t val) {
    if (rd != 0) cpu->x[rd] = val;
}

/* ========================================================================
 * Zfinx float helpers (host float/double computes IEEE-754 results)
 * Rounding modes: 0 RNE 1 RTZ 2 RDN 3 RUP 4 RMM (+7 dynamic = frm).
 * ======================================================================== */

static float rv_f_round_exact(double d, uint32_t rm, rv_cpu_state_t *cpu) {
    /* Single-round the exact value d to float per rm, with NX/UF/OF.
     * Used by arithmetic ops (fadd/fmul/fdiv/sqrt/fmadd/fcvt.s.w). */
    if (isnan(d)) return (float)d;
    if (isinf(d)) {
        float f = (float)d;
        if (!isinf(f)) { /* overflow to finite? no: double inf -> float inf */
        }
        cpu->csr[CSR_FCSR] |= 0x04u | 0x01u; /* OF+NX */
        return f;
    }
    float f;
    switch (rm & 7u) {
    case 1: { /* RTZ toward zero */
        double t = trunc(d);
        f = (float)t;
        /* trunc at double then cast can double-round near float edges;
         * correct: if |f| > |d|, step back one ulp toward zero */
        if (fabs((double)f) > fabs(d))
            f = nextafterf(f, 0.0f);
        break;
    }
    case 2: /* RDN */
        f = (float)d;
        if ((double)f > d) f = nextafterf(f, -INFINITY);
        break;
    case 3: /* RUP */
        f = (float)d;
        if ((double)f < d) f = nextafterf(f, INFINITY);
        break;
    case 4: { /* RMM half away: nearest, ties away */
        float lo = (float)d;
        double lo_d = (double)lo;
        if (lo_d == d) { f = lo; break; }
        float hi = nextafterf(lo, d > lo_d ? INFINITY : -INFINITY);
        double hi_d = (double)hi;
        double dlo = fabs(d - lo_d), dhi = fabs(hi_d - d);
        if (dlo < dhi) f = lo;
        else if (dhi < dlo) f = hi;
        else f = (fabs((double)lo) > fabs((double)hi)) ? lo : hi;
        break;
    }
    default: /* RNE: default cast is correctly rounded */
        f = (float)d;
        break;
    }
    if ((double)f != d) {
        cpu->csr[CSR_FCSR] |= 0x01u; /* NX */
        if (isinf(f)) cpu->csr[CSR_FCSR] |= 0x04u; /* OF */
        else if (f != 0.0f && fabsf(f) < 1.17549435e-38f)
            cpu->csr[CSR_FCSR] |= 0x04u; /* UF */
    }
    return f;
}

static float rv_f_round(float v, uint32_t rm, rv_cpu_state_t *cpu) {
    (void)rm; (void)cpu;
    return v; /* legacy: arithmetic now uses rv_f_round_exact */
}

static void rv_f_check_nv(float a, float b, rv_cpu_state_t *cpu) {
    /* Inf arithmetic producing NaN (inf-inf, inf*0, 0/0 handled in FDIV):
     * set NV. NaN inputs propagate quietly (FEQ/FMIN rules elsewhere). */
    if ((isinf(a) && isinf(b)) || (isnan(a) && isnan(b) && 0)) {
        /* inf-inf on add/sub, inf*0 on mul */
        cpu->csr[CSR_FCSR] |= 0x10u;
    }
}

static double rv_f_to_round_int(float fa, uint32_t rm) {
    double d = (double)fa;
    switch (rm & 7u) {
    case 1: return trunc(d);
    case 2: return floor(d);
    case 3: return ceil(d);
    case 4: { double t = trunc(d); double f = fabs(d - t);
        return (f > 0.5 || f == 0.5) ? t + (d >= 0 ? 1.0 : -1.0) : t; }
    default: { /* RNE */
        double t = trunc(d);
        double f = fabs(d - t);
        if (f < 0.5) return t;
        if (f > 0.5) return t + (d >= 0 ? 1.0 : -1.0);
        /* halfway: to even */
        if (fmod(t, 2.0) != 0.0) return t + (d >= 0 ? 1.0 : -1.0);
        return t;
    }
    }
}

/* ========================================================================
 * RV32I Instruction Execution
 * ======================================================================== */

/* Inner single-step (the original rv_cpu_step body). The public
 * rv_cpu_step() below wraps it with the ETM retirement observer. */
static int rv_cpu_step_inner(rv_cpu_state_t *cpu) {
    if (cpu->is_halted) return -1;

    uint32_t pc = cpu->pc;

    /* Fetch instruction — try icache first for flash/ROM addresses */
    uint32_t instr;
    uint16_t lo;
    int is_compressed;

    /* Instruction cache: check for flash (0x10xxxxxx) and ROM (< 0x8000) */
    rv_icache_t *icache = (rv_icache_t *)cpu->icache;
    if (icache && (pc < 0x8000 || (pc >= 0x10000000 && pc < 0x10000000 + 0x1000000))) {
        uint8_t isize;
        if (rv_icache_lookup(icache, pc, &instr, &isize)) {
            lo = (uint16_t)instr;
            is_compressed = (isize == 2);
            /* Predecoded fast path (icache entries carry class+fields
             * from insert time). Covered classes execute here;
             * anything else falls through to the full decode below
             * with identical semantics. */
            {
                const rv_icache_entry_t *e =
                    &icache->entries[(pc >> 1) & RV_ICACHE_MASK];
                if (e->tag == pc && e->cls != RVCLS_NONE) {
                    uint32_t npc = pc + e->size;
                    uint32_t rd = e->rd, rs1 = e->rs1, rs2 = e->rs2;
                    int32_t imm = e->imm;
                    switch (e->cls) {
                    case RVCLS_C_ADDI: if (rd) cpu->x[rd] += (uint32_t)imm; break;
                    case RVCLS_C_LI: if (rd) cpu->x[rd] = (uint32_t)imm; break;
                    case RVCLS_C_LUI: if (rd) cpu->x[rd] = (uint32_t)imm; break;
                    case RVCLS_C_ADDI16SP: cpu->x[2] += (uint32_t)imm; break;
                    case RVCLS_C_SRLI: cpu->x[rd] >>= (imm & 0x1F); break;
                    case RVCLS_C_SRAI: cpu->x[rd] = (uint32_t)((int32_t)cpu->x[rd] >> (imm & 0x1F)); break;
                    case RVCLS_C_ANDI: cpu->x[rd] &= (uint32_t)imm; break;
                    case RVCLS_C_SUB: cpu->x[rd] -= cpu->x[rs2]; break;
                    case RVCLS_C_XOR: cpu->x[rd] ^= cpu->x[rs2]; break;
                    case RVCLS_C_OR: cpu->x[rd] |= cpu->x[rs2]; break;
                    case RVCLS_C_AND: cpu->x[rd] &= cpu->x[rs2]; break;
                    case RVCLS_C_LW: {
                        uint32_t addr = cpu->x[rs1] + (uint32_t)imm;
                        if (addr & 3) { rv_trap_enter(cpu, MCAUSE_LOAD_MISALIGNED, addr); return 0; }
                        if (rd) cpu->x[rd] = rv_read32(cpu, addr);
                        break;
                    }
                    case RVCLS_C_SW: {
                        uint32_t addr = cpu->x[rs1] + (uint32_t)imm;
                        if (addr & 3) { rv_trap_enter(cpu, MCAUSE_STORE_MISALIGNED, addr); return 0; }
                        rv_write32(cpu, addr, cpu->x[rs2]);
                        break;
                    }
                    case RVCLS_C_ADDI4SPN:
                        if (rd) cpu->x[rd] = cpu->x[2] + (uint32_t)imm;
                        break;
                    case RVCLS_C_LBU:
                        if (rd) cpu->x[rd] = rv_read8(cpu, cpu->x[rs1] + (uint32_t)imm);
                        break;
                    case RVCLS_C_LHU: {
                        uint32_t addr = cpu->x[rs1] + (uint32_t)imm;
                        if (addr & 1) { rv_trap_enter(cpu, MCAUSE_LOAD_MISALIGNED, addr); return 0; }
                        if (rd) cpu->x[rd] = rv_read16(cpu, addr);
                        break;
                    }
                    case RVCLS_C_LH: {
                        uint32_t addr = cpu->x[rs1] + (uint32_t)imm;
                        if (addr & 1) { rv_trap_enter(cpu, MCAUSE_LOAD_MISALIGNED, addr); return 0; }
                        if (rd) cpu->x[rd] = (uint32_t)(int32_t)(int16_t)rv_read16(cpu, addr);
                        break;
                    }
                    case RVCLS_C_SB:
                        rv_write8(cpu, cpu->x[rs1] + (uint32_t)imm, (uint8_t)cpu->x[rs2]);
                        break;
                    case RVCLS_C_SH: {
                        uint32_t addr = cpu->x[rs1] + (uint32_t)imm;
                        if (addr & 1) { rv_trap_enter(cpu, MCAUSE_STORE_MISALIGNED, addr); return 0; }
                        rv_write16(cpu, addr, (uint16_t)cpu->x[rs2]);
                        break;
                    }
                    case RVCLS_C_LWSP: {
                        uint32_t addr = cpu->x[2] + (uint32_t)imm;
                        if (addr & 3) { rv_trap_enter(cpu, MCAUSE_LOAD_MISALIGNED, addr); return 0; }
                        cpu->x[rd] = rv_read32(cpu, addr);
                        break;
                    }
                    case RVCLS_C_SWSP: {
                        uint32_t addr = cpu->x[2] + (uint32_t)imm;
                        if (addr & 3) { rv_trap_enter(cpu, MCAUSE_STORE_MISALIGNED, addr); return 0; }
                        rv_write32(cpu, addr, cpu->x[rs2]);
                        break;
                    }
                    case RVCLS_C_SLLI: if (rd) cpu->x[rd] <<= (imm & 0x1F); break;
                    case RVCLS_C_MV: if (rd) cpu->x[rd] = cpu->x[rs2]; break;
                    case RVCLS_C_ADD: cpu->x[rd] += cpu->x[rs2]; break;
                    case RVCLS_C_JR: npc = cpu->x[rd] & ~1u; break;
                    case RVCLS_C_JALR: cpu->x[1] = pc + 2; npc = cpu->x[rd] & ~1u; break;
                    case RVCLS_C_BEQZ: if (cpu->x[rs1] == 0) npc = pc + (uint32_t)imm; break;
                    case RVCLS_C_BNEZ: if (cpu->x[rs1] != 0) npc = pc + (uint32_t)imm; break;
                    case RVCLS_C_J: npc = pc + (uint32_t)imm; break;
                    case RVCLS_C_JAL:
                        cpu->x[1] = pc + 2;
                        npc = pc + (uint32_t)imm;
                        if (npc & 1) { rv_trap_enter(cpu, MCAUSE_INSTR_MISALIGNED, npc); return 0; }
                        break;
                    case RVCLS_FENCE: break; /* NOP (icache: flash immutable; RAM uncached) */
                    case RVCLS_OP_LUI: if (rd) cpu->x[rd] = (uint32_t)imm; break;
                    case RVCLS_OP_AUIPC: if (rd) cpu->x[rd] = pc + (uint32_t)imm; break;
                    case RVCLS_OP_JAL:
                        if (rd) cpu->x[rd] = pc + 4;
                        npc = pc + (uint32_t)imm;
                        if (npc & 1) { rv_trap_enter(cpu, MCAUSE_INSTR_MISALIGNED, npc); return 0; }
                        break;
                    case RVCLS_OP_JALR:
                        if (rd) cpu->x[rd] = pc + 4;
                        npc = (cpu->x[rs1] + (uint32_t)imm) & ~1u;
                        break;
                    case RVCLS_OP_BRANCH: {
                        uint32_t a = cpu->x[rs1], b = cpu->x[rs2];
                        int taken;
                        switch (e->f3) {
                        case 0: taken = (a == b); break;
                        case 1: taken = (a != b); break;
                        case 4: taken = ((int32_t)a < (int32_t)b); break;
                        case 5: taken = ((int32_t)a >= (int32_t)b); break;
                        case 6: taken = (a < b); break;
                        case 7: taken = (a >= b); break;
                        default: goto decode;
                        }
                        if (taken) {
                            npc = pc + (uint32_t)imm;
                            if (npc & 1) { rv_trap_enter(cpu, MCAUSE_INSTR_MISALIGNED, npc); return 0; }
                        }
                        break;
                    }
                    case RVCLS_OP_LOAD: {
                        uint32_t addr = cpu->x[rs1] + (uint32_t)imm;
                        uint32_t val;
                        switch (e->f3) {
                        case 0: val = (uint32_t)(int32_t)(int8_t)rv_read8(cpu, addr); break;
                        case 1:
                            if (addr & 1) { rv_trap_enter(cpu, MCAUSE_LOAD_MISALIGNED, addr); return 0; }
                            val = (uint32_t)(int32_t)(int16_t)rv_read16(cpu, addr); break;
                        case 2:
                            if (addr & 3) { rv_trap_enter(cpu, MCAUSE_LOAD_MISALIGNED, addr); return 0; }
                            val = rv_read32(cpu, addr); break;
                        case 4: val = rv_read8(cpu, addr); break;
                        case 5:
                            if (addr & 1) { rv_trap_enter(cpu, MCAUSE_LOAD_MISALIGNED, addr); return 0; }
                            val = rv_read16(cpu, addr); break;
                        default: goto decode;
                        }
                        if (rd) cpu->x[rd] = val;
                        break;
                    }
                    case RVCLS_OP_STORE: {
                        uint32_t addr = cpu->x[rs1] + (uint32_t)imm;
                        if (e->f3 == 0) rv_write8(cpu, addr, (uint8_t)cpu->x[rs2]);
                        else if (e->f3 == 1) {
                            if (addr & 1) { rv_trap_enter(cpu, MCAUSE_STORE_MISALIGNED, addr); return 0; }
                            rv_write16(cpu, addr, (uint16_t)cpu->x[rs2]);
                        } else if (e->f3 == 2) {
                            if (addr & 3) { rv_trap_enter(cpu, MCAUSE_STORE_MISALIGNED, addr); return 0; }
                            rv_write32(cpu, addr, cpu->x[rs2]);
                        } else goto decode;
                        break;
                    }
                    case RVCLS_OP_IMM: {
                        uint32_t src = cpu->x[rs1];
                        uint32_t res;
                        switch (e->f3) {
                        case 0: res = src + (uint32_t)imm; break;
                        case 2: res = ((int32_t)src < imm) ? 1 : 0; break;
                        case 3: res = (src < (uint32_t)imm) ? 1 : 0; break;
                        case 4: res = src ^ (uint32_t)imm; break;
                        case 6: res = src | (uint32_t)imm; break;
                        case 7: res = src & (uint32_t)imm; break;
                        case 1:
                            if (imm < 0 || (imm >> 5) != 0) goto decode; /* SLLI only (f7=0) */
                            res = src << (rs2 & 0x1F); break;
                        case 5: {
                            uint32_t f7 = (uint32_t)imm >> 5;
                            if (f7 == 0) res = src >> (rs2 & 0x1F);
                            else if (f7 == 0x20) res = (uint32_t)((int32_t)src >> (rs2 & 0x1F));
                            else goto decode;
                            break;
                        }
                        default: goto decode;
                        }
                        if (rd) cpu->x[rd] = res;
                        break;
                    }
                    case RVCLS_OP_REG: {
                        uint32_t a = cpu->x[rs1], b = cpu->x[rs2], res;
                        if (imm == 0x20) {
                            switch (e->f3) {
                            case 0: res = a - b; break;
                            case 5: res = (uint32_t)((int32_t)a >> (b & 0x1F)); break;
                            case 4: res = a ^ ~b; break;
                            case 6: res = a | ~b; break;
                            case 7: res = a & ~b; break;
                            default: goto decode;
                            }
                        } else {
                            switch (e->f3) {
                            case 0: res = a + b; break;
                            case 1: res = a << (b & 0x1F); break;
                            case 2: res = ((int32_t)a < (int32_t)b) ? 1 : 0; break;
                            case 3: res = (a < b) ? 1 : 0; break;
                            case 4: res = a ^ b; break;
                            case 5: res = a >> (b & 0x1F); break;
                            case 6: res = a | b; break;
                            case 7: res = a & b; break;
                            default: goto decode;
                            }
                        }
                        if (rd) cpu->x[rd] = res;
                        break;
                    }
                    case RVCLS_OP_REGX: {
                        uint32_t a = cpu->x[rs1], b = cpu->x[rs2], res;
                        uint32_t f7 = (uint32_t)imm;
                        if (f7 == 0x10) { /* Zba */
                            if (e->f3 == 2) res = b + (a << 1);
                            else if (e->f3 == 4) res = b + (a << 2);
                            else if (e->f3 == 6) res = b + (a << 3);
                            else goto decode;
                        } else if (f7 == 0x05) { /* Zbb min/max */
                            if (e->f3 == 4) res = ((int32_t)a < (int32_t)b) ? a : b;
                            else if (e->f3 == 5) res = a < b ? a : b;
                            else if (e->f3 == 6) res = ((int32_t)a > (int32_t)b) ? a : b;
                            else if (e->f3 == 7) res = a > b ? a : b;
                            else goto decode;
                        } else if (f7 == 0x04) { /* Zbkb pack */
                            if (e->f3 == 4) res = (a & 0xFFFFu) | ((b & 0xFFFFu) << 16);
                            else if (e->f3 == 5 || e->f3 == 7) res = (a & 0xFFu) | ((b & 0xFFu) << 8);
                            else goto decode;
                        } else if (f7 == 0x24) { /* Zbs BCLR/BEXT */
                            uint32_t sh = b & 0x1F;
                            if (e->f3 == 1) res = a & ~(1u << sh);
                            else if (e->f3 == 5) res = (a >> sh) & 1;
                            else goto decode;
                        } else if (f7 == 0x14) { /* Zbs BSET */
                            if (e->f3 == 1) res = a | (1u << (b & 0x1F));
                            else goto decode;
                        } else if (f7 == 0x34) { /* Zbs BINV */
                            if (e->f3 == 1) res = a ^ (1u << (b & 0x1F));
                            else goto decode;
                        } else if (f7 == 0x01) { /* M extension */
                            switch (e->f3) {
                            case 0: res = a * b; break;
                            case 1: res = (uint32_t)(((int64_t)(int32_t)a * (int64_t)(int32_t)b) >> 32); break;
                            case 2: res = (uint32_t)(((int64_t)(int32_t)a * (uint64_t)b) >> 32); break;
                            case 3: res = (uint32_t)(((uint64_t)a * (uint64_t)b) >> 32); break;
                            case 4:
                                if (b == 0) res = 0xFFFFFFFF;
                                else if ((int32_t)a == INT32_MIN && (int32_t)b == -1) res = a;
                                else res = (uint32_t)((int32_t)a / (int32_t)b);
                                break;
                            case 5: res = (b == 0) ? 0xFFFFFFFF : a / b; break;
                            case 6:
                                if (b == 0) res = a;
                                else if ((int32_t)a == INT32_MIN && (int32_t)b == -1) res = 0;
                                else res = (uint32_t)((int32_t)a % (int32_t)b);
                                break;
                            case 7: res = (b == 0) ? a : a % b; break;
                            default: goto decode;
                            }
                        } else goto decode;
                        if (rd) cpu->x[rd] = res;
                        break;
                    }
                    case RVCLS_OP_IMMX: {
                        uint32_t src = cpu->x[rs1];
                        uint32_t res;
                        uint32_t f7 = (uint32_t)imm >> 5;
                        uint32_t sh = rs2 & 0x1F;
                        if (e->f3 == 1) {
                            if (f7 == 0x14) res = src | (1u << sh);
                            else if (f7 == 0x24) res = src & ~(1u << sh);
                            else if (f7 == 0x34) res = src ^ (1u << sh);
                            else if (f7 == 0x30) {
                                switch (rs2) {
                                case 0x00: res = src ? (uint32_t)__builtin_clz(src) : 32; break;
                                case 0x01: res = src ? (uint32_t)__builtin_ctz(src) : 32; break;
                                case 0x02: res = (uint32_t)__builtin_popcount(src); break;
                                case 0x04: res = (uint32_t)(int32_t)(int8_t)src; break;
                                case 0x05: res = (uint32_t)(int32_t)(int16_t)src; break;
                                default: goto decode;
                                }
                            } else goto decode;
                        } else if (e->f3 == 5) {
                            if (f7 == 0x24) res = (src >> sh) & 1;
                            else if (f7 == 0x14 && rs2 == 0x07) {
                                res = 0;
                                if (src & 0x000000FFu) res |= 0x000000FFu;
                                if (src & 0x0000FF00u) res |= 0x0000FF00u;
                                if (src & 0x00FF0000u) res |= 0x00FF0000u;
                                if (src & 0xFF000000u) res |= 0xFF000000u;
                            } else if (f7 == 0x30) {
                                res = sh ? ((src >> sh) | (src << (32 - sh))) : src;
                            } else if (f7 == 0x34 && rs2 == 0x18) {
                                res = __builtin_bswap32(src);
                            } else goto decode;
                        } else goto decode;
                        if (rd) cpu->x[rd] = res;
                        break;
                    }
                    case RVCLS_SYSTEM: {
                        /* CSR ops + ECALL/EBREAK/WFI/MRET family:
                         * delegate field semantics to the same helpers
                         * the slow path uses, discriminated by funct3
                         * and imm122 (csr addr / fence bits). */
                        uint32_t f3 = e->f3;
                        if (f3 == 0) {
                            uint32_t imm12 = (uint32_t)imm & 0xFFF;
                            if (instr == 0x00100073) { /* ECALL */
                                goto decode; /* trap entry identical via slow path */
                            } else if (instr == 0x00100073u) {
                                goto decode;
                            } else if (imm12 == 0x001) { /* EBREAK-ish / WFI 0x105 */
                                goto decode;
                            } else if (imm12 == 0x105) { /* WFI */
                                goto decode;
                            } else if (imm12 == 0x302) { /* MRET */
                                goto decode;
                            } else if (imm12 == 0x000) { /* ECALL (0x00000073):
                               * must trap via the slow path like every
                               * other SYSTEM imm12; treating it as
                               * FENCE/NOP (opcode 0x0F, RVCLS_FENCE)
                               * silently NOP'd kernel ecalls executed
                               * from flash (TinyOS ktask_sleep never
                               * blocked, prio-0 USB pump starved the
                               * shell). */
                                goto decode;
                            } else {
                                goto decode;
                            }
                        }
                        {
                            uint16_t csr = (uint16_t)(imm & 0xFFF);
                            uint32_t src = (f3 >= 5) ? rs1 : cpu->x[rs1];
                            if (csr >= CSR_MEIEA && csr <= CSR_MEIPRA)
                                cpu->meiea_index = ((f3 == 1 || f3 == 5) || src != 0)
                                                   ? (src & (csr == CSR_MEIPRA ? 0x7F : 0x1F)) : 0;
                            uint32_t old_val = rv_csr_read(cpu, csr);
                            uint32_t new_val;
                            int do_write = 1;
                            switch (f3) {
                            case 1: new_val = src; break;                        /* CSRRW */
                            case 2: new_val = old_val | src; break;              /* CSRRS */
                            case 3: new_val = old_val & ~src; break;             /* CSRRC */
                            case 5: new_val = src; break;                        /* CSRRWI */
                            case 6: new_val = old_val | src; break;              /* CSRRSI */
                            case 7: new_val = old_val & ~src; break;             /* CSRRCI */
                            default: goto decode;
                            }
                            if (f3 == 2 || f3 == 3 || f3 == 6 || f3 == 7) {
                                if (src == 0 && (f3 == 2 || f3 == 3)) do_write = 0;
                                if (rs1 == 0 && f3 >= 5) do_write = (f3 == 5);
                            }
                            if (do_write) rv_csr_write(cpu, csr, new_val);
                            if (rd) cpu->x[rd] = old_val;
                        }
                        break;
                    }
                    default:
                        goto decode;
                    }
                    cpu->pc = npc;
                    cpu->x[0] = 0;
                    cpu->step_count++; cpu->cycle_count++; cpu->instret_count++;
                    return 0;
                }
            }
            goto decode;
        }
    }

    lo = rv_read16(cpu, pc);
    is_compressed = ((lo & 3) != 3);

    /* Insert into icache if in flash/ROM */
    if (icache && (pc < 0x8000 || (pc >= 0x10000000 && pc < 0x10000000 + 0x1000000))) {
        if (is_compressed) {
            rv_icache_insert(icache, pc, lo, 2);
        } else {
            uint16_t hi = rv_read16(cpu, pc + 2);
            uint32_t full = (uint32_t)lo | ((uint32_t)hi << 16);
            rv_icache_insert(icache, pc, full, 4);
        }
    }

decode:
    if (is_compressed) {
        /* ============================================================
         * RV32C Compressed Instructions (16-bit)
         *
         * Quadrant 0: bits[1:0] = 00
         * Quadrant 1: bits[1:0] = 01
         * Quadrant 2: bits[1:0] = 10
         * ============================================================ */
        uint16_t ci = lo;
        uint32_t quad = ci & 3;
        uint32_t funct3c = (ci >> 13) & 7;

        if (cpu->debug_enabled)
            fprintf(stderr, "[RV-CORE%d] PC=0x%08X C-instr=0x%04X quad=%u f3=%u\n",
                    cpu->hart_id, pc, ci, quad, funct3c);

        /* Compressed register mapping: r' = x(8 + r') for 3-bit reg fields */
        #define CRD_P(ci)   (8 + (((ci) >> 2) & 7))
        #define CRS2_P(ci)  (8 + (((ci) >> 2) & 7))
        #define CRS1_P(ci)  (8 + (((ci) >> 7) & 7))

        /* Full 5-bit register fields */
        #define CRD(ci)     (((ci) >> 7) & 0x1F)
        #define CRS2(ci)    (((ci) >> 2) & 0x1F)

        switch (quad) {
        case 0: /* Quadrant 0 */
            switch (funct3c) {
            case 0: { /* C.ADDI4SPN: addi rd', x2, nzuimm / Zcb: C.LBU, C.LHU, C.SB, C.SH, C.LH */
                uint32_t nzuimm = ((ci >> 1) & 0x3C0) | ((ci >> 7) & 0x30)
                                | ((ci >> 2) & 0x8) | ((ci >> 4) & 0x4);
                if (nzuimm != 0) {
                    rv_write_rd(cpu, CRD_P(ci), cpu->x[2] + nzuimm);
                } else {
                    /* Zcb: C.LBU, C.LHU, C.SB, C.SH, C.LH (rd=0 space) */
                    uint32_t rs1_p = (ci >> 7) & 0x7;
                    uint32_t rs2_p = (ci >> 2) & 0x7;
                    uint32_t op = (ci >> 5) & 0x3;
                    uint32_t addr = cpu->x[8 + rs1_p];
                    switch (op) {
                    case 0: cpu->x[8 + rs2_p] = rv_read8(cpu, addr); break; /* C.LBU */
                    case 1: cpu->x[8 + rs2_p] = rv_read16(cpu, addr); break; /* C.LHU */
                    case 2: cpu->x[8 + rs2_p] = (uint32_t)(int32_t)(int16_t)rv_read16(cpu, addr); break; /* C.LH */
                    default: goto c_illegal;
                    }
                }
                break;
            }
            case 2: { /* C.LW: lw rd', offset(rs1') */
                uint32_t off = ((ci >> 7) & 0x38) | ((ci >> 4) & 0x4) | ((ci << 1) & 0x40);
                uint32_t addr = cpu->x[CRS1_P(ci)] + off;
                if (addr & 3) { rv_trap_enter(cpu, MCAUSE_LOAD_MISALIGNED, addr); return 0; }
                rv_write_rd(cpu, CRD_P(ci), rv_read32(cpu, addr));
                break;
            }
            case 6: { /* C.SW: sw rs2', offset(rs1') */
                uint32_t off = ((ci >> 7) & 0x38) | ((ci >> 4) & 0x4) | ((ci << 1) & 0x40);
                uint32_t addr = cpu->x[CRS1_P(ci)] + off;
                if (addr & 3) { rv_trap_enter(cpu, MCAUSE_STORE_MISALIGNED, addr); return 0; }
                rv_write32(cpu, addr, cpu->x[CRS2_P(ci)]);
                break;
            }
            default: {
                /* Zcb: C.SB, C.SH */
                if (funct3c == 1) { /* C.SB */
                    uint32_t rs1_p = (ci >> 7) & 0x7;
                    uint32_t rs2_p = (ci >> 2) & 0x7;
                    rv_write8(cpu, cpu->x[8 + rs1_p], (uint8_t)cpu->x[8 + rs2_p]);
                    break;
                } else if (funct3c == 3) { /* C.SH */
                    uint32_t rs1_p = (ci >> 7) & 0x7;
                    uint32_t rs2_p = (ci >> 2) & 0x7;
                    rv_write16(cpu, cpu->x[8 + rs1_p], (uint16_t)cpu->x[8 + rs2_p]);
                    break;
                } else if (funct3c == 4) { /* Zcb ratified: C.LBU/LHU/LH/SB/SH */
                    uint32_t rs1_p = (ci >> 7) & 0x7;
                    uint32_t rs2_p = (ci >> 2) & 0x7;
                    uint32_t op1 = (ci >> 11) & 3;   /* 00 load, 01 store */
                    uint32_t b10 = (ci >> 10) & 1;   /* halfword */
                    uint32_t b6 = (ci >> 6) & 1;     /* byte uimm[0] / LH sign */
                    uint32_t off = b10 ? (((ci >> 5) & 1) << 1) : (b6 | (((ci >> 5) & 1) << 1)); /* byte: uimm[1:0]=bits[6:5] */
                    uint32_t addr = cpu->x[8 + rs1_p] + off;
                    if (op1 == 0) {
                        if (!b10) {
                            cpu->x[8 + rs2_p] = rv_read8(cpu, addr);
                        } else {
                            if (addr & 1) { rv_trap_enter(cpu, MCAUSE_LOAD_MISALIGNED, addr); return 0; }
                            uint16_t h = rv_read16(cpu, addr);
                            cpu->x[8 + rs2_p] = b6 ? (uint32_t)(int32_t)(int16_t)h : h;
                        }
                    } else if (op1 == 1) {
                        if (!b10) {
                            rv_write8(cpu, addr, (uint8_t)cpu->x[8 + rs2_p]);
                        } else {
                            if (addr & 1) { rv_trap_enter(cpu, MCAUSE_STORE_MISALIGNED, addr); return 0; }
                            rv_write16(cpu, addr, (uint16_t)cpu->x[8 + rs2_p]);
                        }
                    } else {
                        goto c_illegal;
                    }
                    break;
                }
                goto c_illegal;
            }
            }
            break;

        case 1: /* Quadrant 1 */
            switch (funct3c) {
            case 0: { /* C.ADDI / C.NOP */
                uint32_t rd = CRD(ci);
                int32_t imm = (int32_t)(((ci >> 7) & 0x20) | ((ci >> 2) & 0x1F));
                if (imm & 0x20) imm |= (int32_t)0xFFFFFFC0; /* sign-extend 6-bit */
                if (rd != 0) cpu->x[rd] = cpu->x[rd] + (uint32_t)imm;
                break;
            }
            case 1: { /* C.JAL (RV32 only): jal x1, offset */
                int32_t off = (int32_t)(
                    ((ci >> 1) & 0x800) | ((ci >> 7) & 0x10) | ((ci >> 1) & 0x300)
                    | ((ci << 2) & 0x400) | ((ci >> 1) & 0x40) | ((ci << 1) & 0x80)
                    | ((ci >> 2) & 0xE) | ((ci << 3) & 0x20));
                if (off & 0x800) off |= (int32_t)0xFFFFF000;
                cpu->x[1] = pc + 2;
                cpu->pc = pc + (uint32_t)off;
                cpu->x[0] = 0;
                cpu->step_count++; cpu->cycle_count++; cpu->instret_count++;
                return 0;
            }
            case 2: { /* C.LI: addi rd, x0, imm */
                uint32_t rd = CRD(ci);
                int32_t imm = (int32_t)(((ci >> 7) & 0x20) | ((ci >> 2) & 0x1F));
                if (imm & 0x20) imm |= (int32_t)0xFFFFFFC0;
                rv_write_rd(cpu, rd, (uint32_t)imm);
                break;
            }
            case 3: { /* C.ADDI16SP / C.LUI */
                uint32_t rd = CRD(ci);
                if (rd == 2) {
                    /* C.ADDI16SP: addi x2, x2, nzimm*16 */
                    int32_t imm = (int32_t)(
                        ((ci >> 3) & 0x200) | ((ci >> 2) & 0x10)
                        | ((ci << 1) & 0x40) | ((ci << 4) & 0x180)
                        | ((ci << 3) & 0x20));
                    if (imm & 0x200) imm |= (int32_t)0xFFFFFC00;
                    if (imm == 0) goto c_illegal;
                    cpu->x[2] = cpu->x[2] + (uint32_t)imm;
                } else if (rd != 0) {
                    /* C.LUI: lui rd, nzimm */
                    int32_t imm = (int32_t)(((ci >> 7) & 0x20) | ((ci >> 2) & 0x1F));
                    if (imm & 0x20) imm |= (int32_t)0xFFFFFFC0;
                    if (imm == 0) goto c_illegal;
                    rv_write_rd(cpu, rd, (uint32_t)(imm << 12));
                }
                break;
            }
            case 4: { /* Misc ALU: C.SRLI, C.SRAI, C.ANDI, C.SUB, C.XOR, C.OR, C.AND */
                uint32_t funct2 = (ci >> 10) & 3;
                uint32_t rd = CRS1_P(ci);
                uint32_t shamt = ((ci >> 7) & 0x20) | ((ci >> 2) & 0x1F);
                switch (funct2) {
                case 0: /* C.SRLI */
                    cpu->x[rd] = cpu->x[rd] >> (shamt & 0x1F);
                    break;
                case 1: /* C.SRAI */
                    cpu->x[rd] = (uint32_t)((int32_t)cpu->x[rd] >> (shamt & 0x1F));
                    break;
                case 2: { /* C.ANDI */
                    int32_t imm = (int32_t)(((ci >> 7) & 0x20) | ((ci >> 2) & 0x1F));
                    if (imm & 0x20) imm |= (int32_t)0xFFFFFFC0;
                    cpu->x[rd] = cpu->x[rd] & (uint32_t)imm;
                    break;
                }
                case 3: { /* C.SUB/XOR/OR/AND */
                    uint32_t rs2 = CRD_P(ci);
                    uint32_t funct1 = (ci >> 12) & 1;
                    uint32_t funct2b = (ci >> 5) & 3;
                    if (funct1 == 0) {
                        switch (funct2b) {
                        case 0: cpu->x[rd] = cpu->x[rd] - cpu->x[rs2]; break; /* C.SUB */
                        case 1: cpu->x[rd] = cpu->x[rd] ^ cpu->x[rs2]; break; /* C.XOR */
                        case 2: cpu->x[rd] = cpu->x[rd] | cpu->x[rs2]; break; /* C.OR */
                        case 3: cpu->x[rd] = cpu->x[rd] & cpu->x[rs2]; break; /* C.AND */
                        }
                    } else if (funct2b == 2) {
                        /* Zcb C.MUL: bits[6:5]=10, rs2' in bits[4:2] */
                        cpu->x[rd] = cpu->x[rd] * cpu->x[rs2];
                    } else if (funct2b == 3) {
                        /* Zcb unary: sub-op in bits[4:2] */
                        uint32_t op = (ci >> 2) & 0x7;
                        uint32_t val = cpu->x[rd];
                        switch (op) {
                        case 0: cpu->x[rd] = val & 0xFF; break; /* C.ZEXT.B */
                        case 1: cpu->x[rd] = (uint32_t)(int32_t)(int8_t)val; break; /* C.SEXT.B */
                        case 2: cpu->x[rd] = val & 0xFFFF; break; /* C.ZEXT.H */
                        case 3: cpu->x[rd] = (uint32_t)(int32_t)(int16_t)val; break; /* C.SEXT.H */
                        case 5: cpu->x[rd] = ~val; break; /* C.NOT */
                        default: goto c_illegal;
                        }
                    } else {
                        goto c_illegal;
                    }
                    break;
                }
                }
                break;
            }
            case 5: { /* C.J: jal x0, offset */
                int32_t off = (int32_t)(
                    ((ci >> 1) & 0x800) | ((ci >> 7) & 0x10) | ((ci >> 1) & 0x300)
                    | ((ci << 2) & 0x400) | ((ci >> 1) & 0x40) | ((ci << 1) & 0x80)
                    | ((ci >> 2) & 0xE) | ((ci << 3) & 0x20));
                if (off & 0x800) off |= (int32_t)0xFFFFF000;
                cpu->pc = pc + (uint32_t)off;
                cpu->x[0] = 0;
                cpu->step_count++; cpu->cycle_count++; cpu->instret_count++;
                return 0;
            }
            case 6: { /* C.BEQZ: beq rs1', x0, offset */
                int32_t off = (int32_t)(
                    ((ci >> 4) & 0x100) | ((ci >> 7) & 0x18)
                    | ((ci << 1) & 0x0C0) | ((ci >> 2) & 0x6)
                    | ((ci << 3) & 0x20));
                if (off & 0x100) off |= (int32_t)0xFFFFFE00;
                if (cpu->x[CRS1_P(ci)] == 0) {
                    cpu->pc = pc + (uint32_t)off;
                    cpu->x[0] = 0;
                    cpu->step_count++; cpu->cycle_count++; cpu->instret_count++;
                    return 0;
                }
                break;
            }
            case 7: { /* C.BNEZ: bne rs1', x0, offset */
                int32_t off = (int32_t)(
                    ((ci >> 4) & 0x100) | ((ci >> 7) & 0x18)
                    | ((ci << 1) & 0x0C0) | ((ci >> 2) & 0x6)
                    | ((ci << 3) & 0x20));
                if (off & 0x100) off |= (int32_t)0xFFFFFE00;
                if (cpu->x[CRS1_P(ci)] != 0) {
                    cpu->pc = pc + (uint32_t)off;
                    cpu->x[0] = 0;
                    cpu->step_count++; cpu->cycle_count++; cpu->instret_count++;
                    return 0;
                }
                break;
            }
            default: goto c_illegal;
            }
            break;

        case 2: /* Quadrant 2 */
            switch (funct3c) {
            case 0: { /* C.SLLI */
                uint32_t rd = CRD(ci);
                uint32_t shamt = ((ci >> 7) & 0x20) | ((ci >> 2) & 0x1F);
                if (rd != 0) cpu->x[rd] = cpu->x[rd] << (shamt & 0x1F);
                break;
            }
            case 2: { /* C.LWSP: lw rd, offset(x2) */
                uint32_t rd = CRD(ci);
                if (rd == 0) goto c_illegal;
                uint32_t off = ((ci >> 7) & 0x20) | ((ci >> 2) & 0x1C) | ((ci << 4) & 0xC0);
                uint32_t addr = cpu->x[2] + off;
                if (addr & 3) { rv_trap_enter(cpu, MCAUSE_LOAD_MISALIGNED, addr); return 0; }
                cpu->x[rd] = rv_read32(cpu, addr);
                break;
            }
            case 4: { /* C.MV / C.ADD / C.JR / C.JALR / C.EBREAK */
                uint32_t rd = CRD(ci);
                uint32_t rs2 = CRS2(ci);
                int bit12 = (ci >> 12) & 1;
                if (bit12 == 0) {
                    if (rs2 == 0) {
                        /* C.JR: jalr x0, rs1, 0 */
                        if (rd == 0) goto c_illegal;
                        cpu->pc = cpu->x[rd] & ~1u;
                        cpu->x[0] = 0;
                        cpu->step_count++; cpu->cycle_count++; cpu->instret_count++;
                        return 0;
                    } else {
                        /* C.MV: add rd, x0, rs2 */
                        rv_write_rd(cpu, rd, cpu->x[rs2]);
                    }
                } else {
                    if (rs2 == 0 && rd == 0) {
                        /* C.EBREAK */
                        /* RISC-V semihosting: if enabled, handle via a0/a1 convention */
                        if (semihosting_enabled && rv_semihosting_handle(cpu)) {
                            /* semihosting handled the ebreak, advance PC past it */
                            cpu->pc = pc + 2;
                            cpu->x[0] = 0;
                            cpu->step_count++; cpu->cycle_count++; cpu->instret_count++;
                            return 0;
                        }
                        rv_trap_enter(cpu, MCAUSE_BREAKPOINT, pc);
                        return 0;
                    } else if (rs2 == 0) {
                        /* C.JALR: jalr x1, rs1, 0 */
                        uint32_t target = cpu->x[rd] & ~1u;
                        cpu->x[1] = pc + 2;
                        cpu->pc = target;
                        cpu->x[0] = 0;
                        cpu->step_count++; cpu->cycle_count++; cpu->instret_count++;
                        return 0;
                    } else if (rd == 0) {
                        goto c_illegal; /* C.ADD with rd=x0 is reserved */
                    } else {
                        /* C.ADD: add rd, rd, rs2 */
                        cpu->x[rd] = cpu->x[rd] + cpu->x[rs2];
                    }
                }
                break;
            }
            case 5: { /* Zcmp: cm.push/pop/popret/popretz, cm.mvsa01/mva01s.
                * (Base C.FSD is illegal on RP2350 Hazard3 — no F/D — and
                * these funct3=101 encodings are the Zcmp space. The SDK
                * IRQ handler chain is built on cm.push {ra},-16 (0xB842)
                * and cm.popret {ra},16 (0xBE42); without this, shared-
                * handler IRQs (e.g. TinyUSB USB) illegal-trap on entry.
                * Stack layout per Hazard3 RTL decompress: stores happen
                * at sp-n*4..sp-4 in ra,s0,s1,s2..s11 order, then sp moves
                * by the full stack adjustment. */
                uint32_t op3 = (ci >> 10) & 7; /* bits[12:10] */
                if (op3 == 3) { /* cm.mvsa01 / cm.mva01s */
                    uint32_t sa = (ci >> 5) & 3;
                    /* Operand regnums per RTL: {any, ~any, field} packed
                     * into 5 bits (valid encodings land on s0/s1/a0/a1). */
                    uint32_t f98 = (ci >> 8) & 3, f43 = (ci >> 3) & 3;
                    uint32_t rn1 = ((f98 ? 1u : 0u) << 4) | ((f98 ? 0u : 1u) << 3) | ((ci >> 7) & 7);
                    uint32_t rn2 = ((f43 ? 1u : 0u) << 4) | ((f43 ? 0u : 1u) << 3) | ((ci >> 2) & 7);
                    if (sa == 1) { /* mvsa01: r1s<-a0, r2s<-a1 */
                        cpu->x[rn1] = cpu->x[10];
                        cpu->x[rn2] = cpu->x[11];
                    } else if (sa == 3) { /* mva01s: a0<-r1s, a1<-r2s */
                        cpu->x[10] = cpu->x[rn1];
                        cpu->x[11] = cpu->x[rn2];
                    } else goto c_illegal;
                    cpu->x[0] = 0;
                    break;
                }
                {
                    uint32_t op5 = (ci >> 8) & 0x1F; /* bits[12:8] */
                    int is_push = (op5 == 0x18), is_pop = (op5 == 0x1A);
                    int is_popretz = (op5 == 0x1C), is_popret = (op5 == 0x1E);
                    if (!is_push && !is_pop && !is_popretz && !is_popret)
                        goto c_illegal;
                    uint32_t rlist = (ci >> 4) & 0xF;
                    if (rlist < 4) goto c_illegal;
                    uint32_t n_regs = (rlist == 15) ? 13 : rlist - 3;
                    uint32_t adj_base = (rlist == 15) ? 64 : (rlist >= 12 ? 48 : (rlist >= 8 ? 32 : 16));
                    uint32_t stack_adj = adj_base + (((ci >> 2) & 3) << 4);
                    static const uint32_t zregs[13] = {1, 8, 9, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27};
                    if (is_push) {
                        uint32_t sp0 = cpu->x[2];
                        for (uint32_t i = 0; i < n_regs; i++)
                            rv_write32(cpu, sp0 - (n_regs - i) * 4, cpu->x[zregs[i]]);
                        cpu->x[2] = sp0 - stack_adj;
                    } else {
                        uint32_t sp0 = cpu->x[2];
                        uint32_t base = sp0 + stack_adj - n_regs * 4;
                        for (uint32_t i = 0; i < n_regs; i++)
                            cpu->x[zregs[i]] = rv_read32(cpu, base + i * 4);
                        cpu->x[2] = sp0 + stack_adj;
                        if (is_popret || is_popretz) {
                            if (is_popretz) cpu->x[10] = 0;
                            cpu->pc = cpu->x[1] & ~1u;
                            cpu->x[0] = 0;
                            cpu->step_count++; cpu->cycle_count++; cpu->instret_count++;
                            return 0;
                        }
                    }
                }
                break;
            }
            case 6: { /* C.SWSP: sw rs2, offset(x2) */
                uint32_t off = ((ci >> 7) & 0x3C) | ((ci >> 1) & 0xC0);
                uint32_t addr = cpu->x[2] + off;
                if (addr & 3) { rv_trap_enter(cpu, MCAUSE_STORE_MISALIGNED, addr); return 0; }
                rv_write32(cpu, addr, cpu->x[CRS2(ci)]);
                break;
            }
            default: goto c_illegal;
            }
            break;

        default:
        c_illegal:
            if (cpu->debug_enabled) {
                fprintf(stderr, "[RV-CORE%d] ILLEGAL C-INSTRUCTION at PC=0x%08X: 0x%04X\n",
                        cpu->hart_id, pc, ci);
                fprintf(stderr, "  x0=%08x ra=%08x sp=%08x gp=%08x tp=%08x t0=%08x t1=%08x t2=%08x\n",
                        cpu->x[0], cpu->x[1], cpu->x[2], cpu->x[3], cpu->x[4], cpu->x[5], cpu->x[6], cpu->x[7]);
                fprintf(stderr, "  s0=%08x s1=%08x a0=%08x a1=%08x a2=%08x a3=%08x a4=%08x a5=%08x\n",
                        cpu->x[8], cpu->x[9], cpu->x[10], cpu->x[11], cpu->x[12], cpu->x[13], cpu->x[14], cpu->x[15]);
            }
            rv_trap_enter(cpu, MCAUSE_ILLEGAL_INSTR, ci);
            return 0;
        }

        #undef CRD_P
        #undef CRS2_P
        #undef CRS1_P
        #undef CRD
        #undef CRS2

        /* Compressed instructions advance PC by 2 */
        cpu->pc = pc + 2;
        cpu->x[0] = 0;
        cpu->step_count++;
        cpu->cycle_count++;
        cpu->instret_count++;
        return 0;
    }

    /* 32-bit instruction */
    uint16_t hi = rv_read16(cpu, pc + 2);
    instr = (uint32_t)lo | ((uint32_t)hi << 16);

    uint32_t opcode = RV_OPCODE(instr);
    uint32_t rd     = RV_RD(instr);
    uint32_t funct3 = RV_FUNCT3(instr);
    uint32_t rs1    = RV_RS1(instr);
    uint32_t rs2    = RV_RS2(instr);
    uint32_t funct7 = RV_FUNCT7(instr);

    uint32_t next_pc = pc + 4;

    if (cpu->debug_enabled) {
        fprintf(stderr, "[RV-CORE%d] PC=0x%08X instr=0x%08X op=0x%02X rd=%u rs1=%u rs2=%u f3=%u f7=0x%02X\n",
                cpu->hart_id, pc, instr, opcode, rd, rs1, rs2, funct3, funct7);
    }

    switch (opcode) {

    /* ================================================================
     * LUI: rd = imm_u
     * ================================================================ */
    case OP_LUI:
        rv_write_rd(cpu, rd, (uint32_t)rv_imm_u(instr));
        break;

    /* ================================================================
     * AUIPC: rd = pc + imm_u
     * ================================================================ */
    case OP_AUIPC:
        rv_write_rd(cpu, rd, pc + (uint32_t)rv_imm_u(instr));
        break;

    /* ================================================================
     * JAL: rd = pc + 4; pc = pc + imm_j
     * ================================================================ */
    case OP_JAL:
        rv_write_rd(cpu, rd, pc + 4);
        next_pc = pc + (uint32_t)rv_imm_j(instr);
        if (next_pc & 1) {
            rv_trap_enter(cpu, MCAUSE_INSTR_MISALIGNED, next_pc);
            return 0;
        }
        break;

    /* ================================================================
     * JALR: rd = pc + 4; pc = (rs1 + imm_i) & ~1
     * ================================================================ */
    case OP_JALR:
        if (funct3 != 0) goto illegal;
        {
            uint32_t target = (cpu->x[rs1] + (uint32_t)rv_imm_i(instr)) & ~1u;
            rv_write_rd(cpu, rd, pc + 4);
            next_pc = target;
        }
        break;

    /* ================================================================
     * Branches: BEQ, BNE, BLT, BGE, BLTU, BGEU
     * ================================================================ */
    case OP_BRANCH: {
        int32_t a = (int32_t)cpu->x[rs1];
        int32_t b = (int32_t)cpu->x[rs2];
        uint32_t ua = cpu->x[rs1];
        uint32_t ub = cpu->x[rs2];
        int taken = 0;

        switch (funct3) {
        case 0: taken = (ua == ub); break;  /* BEQ */
        case 1: taken = (ua != ub); break;  /* BNE */
        case 4: taken = (a < b);    break;  /* BLT */
        case 5: taken = (a >= b);   break;  /* BGE */
        case 6: taken = (ua < ub);  break;  /* BLTU */
        case 7: taken = (ua >= ub); break;  /* BGEU */
        default: goto illegal;
        }

        if (taken) {
            next_pc = pc + (uint32_t)rv_imm_b(instr);
            if (next_pc & 1) {
                rv_trap_enter(cpu, MCAUSE_INSTR_MISALIGNED, next_pc);
                return 0;
            }
        }
        break;
    }

    /* ================================================================
     * Loads: LB, LH, LW, LBU, LHU
     * ================================================================ */
    case OP_LOAD: {
        uint32_t addr = cpu->x[rs1] + (uint32_t)rv_imm_i(instr);
        uint32_t val;

        switch (funct3) {
        case 0: /* LB */
            val = (uint32_t)(int32_t)(int8_t)rv_read8(cpu, addr);
            break;
        case 1: /* LH */
            if (addr & 1) { rv_trap_enter(cpu, MCAUSE_LOAD_MISALIGNED, addr); return 0; }
            val = (uint32_t)(int32_t)(int16_t)rv_read16(cpu, addr);
            break;
        case 2: /* LW */
            if (addr & 3) { rv_trap_enter(cpu, MCAUSE_LOAD_MISALIGNED, addr); return 0; }
            val = rv_read32(cpu, addr);
            break;
        case 4: /* LBU */
            val = (uint32_t)rv_read8(cpu, addr);
            break;
        case 5: /* LHU */
            if (addr & 1) { rv_trap_enter(cpu, MCAUSE_LOAD_MISALIGNED, addr); return 0; }
            val = (uint32_t)rv_read16(cpu, addr);
            break;
        default: goto illegal;
        }

        rv_write_rd(cpu, rd, val);
        break;
    }

    /* ================================================================
     * Stores: SB, SH, SW
     * ================================================================ */
    case OP_STORE: {
        uint32_t addr = cpu->x[rs1] + (uint32_t)rv_imm_s(instr);
        uint32_t val = cpu->x[rs2];

        switch (funct3) {
        case 0: /* SB */
            rv_write8(cpu, addr, (uint8_t)val);
            break;
        case 1: /* SH */
            if (addr & 1) { rv_trap_enter(cpu, MCAUSE_STORE_MISALIGNED, addr); return 0; }
            rv_write16(cpu, addr, (uint16_t)val);
            break;
        case 2: /* SW */
            if (addr & 3) { rv_trap_enter(cpu, MCAUSE_STORE_MISALIGNED, addr); return 0; }
            rv_write32(cpu, addr, val);
            break;
        default: goto illegal;
        }
        break;
    }

    /* ================================================================
     * ALU immediate: ADDI, SLTI, SLTIU, XORI, ORI, ANDI, SLLI, SRLI, SRAI
     * ================================================================ */
    case OP_IMM: {
        int32_t imm = rv_imm_i(instr);
        uint32_t src = cpu->x[rs1];
        uint32_t result;

        switch (funct3) {
        case 0: result = src + (uint32_t)imm; break;                    /* ADDI */
        case 2: result = ((int32_t)src < imm) ? 1 : 0; break;          /* SLTI */
        case 3: result = (src < (uint32_t)imm) ? 1 : 0; break;         /* SLTIU */
        case 4: result = src ^ (uint32_t)imm; break;                    /* XORI */
        case 6: result = src | (uint32_t)imm; break;                    /* ORI */
        case 7: result = src & (uint32_t)imm; break;                    /* ANDI */
        case 1: /* SLLI / Zbs: BSETI, BCLRI, BINVI */
            if (funct7 == 0x00) {
                result = src << (rs2 & 0x1F);               /* SLLI */
            } else if (funct7 == 0x14) {
                result = src | (1u << (rs2 & 0x1F));        /* BSETI */
            } else if (funct7 == 0x24) {
                result = src & ~(1u << (rs2 & 0x1F));       /* BCLRI */
            } else if (funct7 == 0x34) {
                result = src ^ (1u << (rs2 & 0x1F));        /* BINVI */
            } else if (funct7 == 0x30) {
                /* Zbb: CLZ, CTZ, CPOP, SEXT.B, SEXT.H */
                switch (rs2) {
                case 0x00: /* CLZ */
                    if (src == 0) result = 32;
                    else result = (uint32_t)__builtin_clz(src);
                    break;
                case 0x01: /* CTZ */
                    if (src == 0) result = 32;
                    else result = (uint32_t)__builtin_ctz(src);
                    break;
                case 0x02: /* CPOP */
                    result = (uint32_t)__builtin_popcount(src);
                    break;
                case 0x04: /* SEXT.B */
                    result = (uint32_t)(int32_t)(int8_t)src;
                    break;
                case 0x05: /* SEXT.H */
                    result = (uint32_t)(int32_t)(int16_t)src;
                    break;
                default:
                    if (cpu->debug_enabled) fprintf(stderr, "[RV-CORE%d] Illegal Zbb rs2=0x%x\n", cpu->hart_id, rs2);
                    goto illegal;
                }
            } else {
                if (cpu->debug_enabled) fprintf(stderr, "[RV-CORE%d] Illegal f3=1 f7=0x%x\n", cpu->hart_id, funct7);
                goto illegal;
            }
            break;
        case 5: /* SRLI / SRAI / Zbs: BEXTI / Zbb: ORC.B / RORI / REV8 */
            if (funct7 == 0x00)
                result = src >> (rs2 & 0x1F);               /* SRLI */
            else if (funct7 == 0x20)
                result = (uint32_t)((int32_t)src >> (rs2 & 0x1F));  /* SRAI */
            else if (funct7 == 0x24)
                result = (src >> (rs2 & 0x1F)) & 1;         /* BEXTI */
            else if (funct7 == 0x14 && rs2 == 0x07) {
                result = 0;                                 /* ORC.B */
                if (src & 0x000000FF) result |= 0x000000FF;
                if (src & 0x0000FF00) result |= 0x0000FF00;
                if (src & 0x00FF0000) result |= 0x00FF0000;
                if (src & 0xFF000000) result |= 0xFF000000;
            }
            else if (funct7 == 0x30) {
                /* Zbb: RORI */
                uint32_t sh = rs2 & 0x1F;
                result = sh ? ((src >> sh) | (src << (32 - sh))) : src;
            } else if (funct7 == 0x34 && rs2 == 0x18) {
                result = __builtin_bswap32(src);            /* REV8 */
            } else goto illegal;
            break;
        default: goto illegal;
        }

        rv_write_rd(cpu, rd, result);
        break;
    }

    /* ================================================================
     * ALU register: ADD, SUB, SLL, SLT, SLTU, XOR, SRL, SRA, OR, AND
     * (Also M extension: MUL, MULH, MULHSU, MULHU, DIV, DIVU, REM, REMU)
     * ================================================================ */
    case OP_REG: {
        uint32_t a = cpu->x[rs1];
        uint32_t b = cpu->x[rs2];
        uint32_t result;

        if (funct7 == 0x10) { /* Zba: sh1add, sh2add, sh3add */
            switch (funct3) {
            case 2: result = cpu->x[rs2] + (a << 1); break; /* SH1ADD */
            case 4: result = cpu->x[rs2] + (a << 2); break; /* SH2ADD */
            case 6: result = cpu->x[rs2] + (a << 3); break; /* SH3ADD */
            default: goto illegal;
            }
        } else if (funct7 == 0x05) { /* Zbb: min, max, minu, maxu */
            if (funct3 == 4) result = (uint32_t)((int32_t)a < (int32_t)b ? a : b); /* MIN */
            else if (funct3 == 5) result = a < b ? a : b; /* MINU */
            else if (funct3 == 6) result = (uint32_t)((int32_t)a > (int32_t)b ? a : b); /* MAX */
            else if (funct3 == 7) result = a > b ? a : b; /* MAXU */
            else goto illegal;
        } else if (funct7 == 0x04) { /* Zbkb: PACK / PACKH / ZEXT.H */
            if (funct3 == 4) {
                result = (a & 0x0000FFFFu) | ((b & 0x0000FFFFu) << 16); /* PACK / ZEXT.H */
            } else if (funct3 == 5 || funct3 == 7) {
                /* The arduino-pico 6.0.0 Hazard3 toolchain encodes
                 * PACKH as funct3=7 (0000100 010000 rs2 rs1 111 rd
                 * 0110011), while older Zbkb drafts used funct3=5.
                 * pico-sdk's __mulsf3 float-helpers use PACKH on the
                 * RV32 path, so without funct3=7 every analogWrite()
                 * that touches float divider math traps with an illegal
                 * instruction at PC 0x20000686 (__halt_on_unhandled_
                 * exception). Both encodings have PACKH semantics. */
                result = (a & 0x000000FFu) | ((b & 0x000000FFu) << 8);  /* PACKH */
            } else {
                goto illegal;
            }
        } else if (funct7 == 0x24) { /* Zbs: BCLR, BEXT */
            uint32_t sh = b & 0x1F;
            if (funct3 == 1) result = a & ~(1u << sh);      /* BCLR */
            else if (funct3 == 5) result = (a >> sh) & 1;   /* BEXT */
            else goto illegal;
        } else if (funct7 == 0x14) { /* Zbs: BSET */
            uint32_t sh = b & 0x1F;
            if (funct3 == 1) result = a | (1u << sh);       /* BSET */
            else goto illegal;
        } else if (funct7 == 0x34) { /* Zbs: BINV */
            uint32_t sh = b & 0x1F;
            if (funct3 == 1) result = a ^ (1u << sh);       /* BINV */
            else goto illegal;
        } else if (funct7 == 0x01) {
            /* M extension */
            switch (funct3) {
            case 0: result = a * b; break;                              /* MUL */
            case 1: result = (uint32_t)((int64_t)(int32_t)a * (int64_t)(int32_t)b >> 32); break; /* MULH */
            case 2: result = (uint32_t)((int64_t)(int32_t)a * (uint64_t)b >> 32); break;  /* MULHSU */
            case 3: result = (uint32_t)((uint64_t)a * (uint64_t)b >> 32); break;          /* MULHU */
            case 4: /* DIV */
                if (b == 0) result = 0xFFFFFFFF;
                else if ((int32_t)a == INT32_MIN && (int32_t)b == -1) result = a;
                else result = (uint32_t)((int32_t)a / (int32_t)b);
                break;
            case 5: /* DIVU */
                result = (b == 0) ? 0xFFFFFFFF : a / b;
                break;
            case 6: /* REM */
                if (b == 0) result = a;
                else if ((int32_t)a == INT32_MIN && (int32_t)b == -1) result = 0;
                else result = (uint32_t)((int32_t)a % (int32_t)b);
                break;
            case 7: /* REMU */
                result = (b == 0) ? a : a % b;
                break;
            default: goto illegal;
            }
        } else if (funct7 == 0x00) {
            switch (funct3) {
            case 0: result = a + b; break;                              /* ADD */
            case 1: result = a << (b & 0x1F); break;                   /* SLL */
            case 2: result = ((int32_t)a < (int32_t)b) ? 1 : 0; break; /* SLT */
            case 3: result = (a < b) ? 1 : 0; break;                   /* SLTU */
            case 4: result = a ^ b; break;                              /* XOR */
            case 5: result = a >> (b & 0x1F); break;                    /* SRL */
            case 6: result = a | b; break;                              /* OR */
            case 7: result = a & b; break;                              /* AND */
            default: goto illegal;
            }
        } else if (funct7 == 0x20) {
            switch (funct3) {
            case 0: result = a - b; break;                              /* SUB */
            case 1: { /* Zbb: ROL */
                uint32_t sh = b & 0x1F;
                result = sh ? ((a << sh) | (a >> (32 - sh))) : a;
                break;
            }
            case 4: result = a ^ ~b; break;                             /* XNOR */
            case 5: result = (uint32_t)((int32_t)a >> (b & 0x1F)); break; /* SRA */
            case 6: result = a | ~b; break;                             /* ORN */
            case 7: result = a & ~b; break;                             /* ANDN */
            default: goto illegal;
            }
        } else if (funct7 == 0x30 && funct3 == 1) { /* Zbb: ROR */
            uint32_t sh = b & 0x1F;
            result = sh ? ((a >> sh) | (a << (32 - sh))) : a;
        } else {
            goto illegal;
        }

        rv_write_rd(cpu, rd, result);
        break;
    }

    /* ================================================================
     * Hazard3 custom-0 instructions
     * Xh3bextm: h3.bextm / h3.bextmi
     * ================================================================ */
    case OP_CUSTOM0: {
        /* Hazard3 Xh3bextm: the SDK encodes BOTH forms under opcode 0x0B:
         *   h3.bextm  .insn r 0x0b, funct3=0, funct7=(nbits-1)<<1
         *   h3.bextmi .insn i 0x0b, funct3=4, imm[8:6]=(nbits-1), imm[4:0]=shamt
         * The old decoder tested `funct3 != 4` then used funct7 to pick
         * R vs I. For bextmi with shamt=23/nbits=8, funct7 is ALSO 0x0E,
         * so it took the R-format branch and read the shift from register
         * rs2 (x23) instead of the immediate. Every pico-sdk float helper
         * (e.g. __mulsf3's exponent unpack `h3.bextmi a2,a0,23,8`) then
         * extracted garbage, making float multiply return 0 — the RV32
         * analogWrite() divider ended up DIV=0/TOP=0xFEFF. Decode by
         * funct3, which is the encoding's actual R/I discriminator. */
        uint32_t result, nbits, shamt;
        if (funct3 == 0) {
            nbits = ((funct7 >> 1) & 0x7) + 1;
            shamt = cpu->x[rs2] & 0x1F;
        } else if (funct3 == 4) {
            uint32_t imm = instr >> 20;
            nbits = ((imm >> 6) & 0x7) + 1;
            shamt = imm & 0x1F;
        } else {
            goto illegal;
        }

        result = (cpu->x[rs1] >> shamt) & ((1u << nbits) - 1u);
        rv_write_rd(cpu, rd, result);
        break;
    }

    /* ================================================================
     * FENCE: memory ordering (NOP in emulator)
     * ================================================================ */
    case OP_FENCE:
        /* No reordering in emulator — treat as NOP */
        break;

    /* ================================================================
     * Atomics (A extension): LR.W, SC.W, AMO*.W
     * All use opcode 0x2F, funct3=010 (word), funct5 in bits[31:27]
     * ================================================================ */
    case OP_AMO: {
        if (funct3 != 2) goto illegal;  /* Only .W (word) supported */
        uint32_t addr = cpu->x[rs1];
        if (addr & 3) { rv_trap_enter(cpu, MCAUSE_STORE_MISALIGNED, addr); return 0; }
        uint32_t funct5 = funct7 >> 2;  /* bits[31:27] */

        switch (funct5) {
        case 0x02: { /* LR.W */
            uint32_t val = rv_read32(cpu, addr);
            rv_write_rd(cpu, rd, val);
            cpu->lr_reservation = addr;
            cpu->lr_valid = 1;
            break;
        }
        case 0x03: { /* SC.W */
            if (cpu->lr_valid && cpu->lr_reservation == addr) {
                rv_write32(cpu, addr, cpu->x[rs2]);
                rv_write_rd(cpu, rd, 0);  /* Success */
            } else {
                rv_write_rd(cpu, rd, 1);  /* Failure */
            }
            cpu->lr_valid = 0;
            break;
        }
        case 0x01: { /* AMOSWAP.W */
            uint32_t old = rv_read32(cpu, addr);
            rv_write32(cpu, addr, cpu->x[rs2]);
            rv_write_rd(cpu, rd, old);
            break;
        }
        case 0x00: { /* AMOADD.W */
            uint32_t old = rv_read32(cpu, addr);
            rv_write32(cpu, addr, old + cpu->x[rs2]);
            rv_write_rd(cpu, rd, old);
            break;
        }
        case 0x0C: { /* AMOAND.W */
            uint32_t old = rv_read32(cpu, addr);
            rv_write32(cpu, addr, old & cpu->x[rs2]);
            rv_write_rd(cpu, rd, old);
            break;
        }
        case 0x08: { /* AMOOR.W */
            uint32_t old = rv_read32(cpu, addr);
            rv_write32(cpu, addr, old | cpu->x[rs2]);
            rv_write_rd(cpu, rd, old);
            break;
        }
        case 0x04: { /* AMOXOR.W */
            uint32_t old = rv_read32(cpu, addr);
            rv_write32(cpu, addr, old ^ cpu->x[rs2]);
            rv_write_rd(cpu, rd, old);
            break;
        }
        case 0x10: { /* AMOMIN.W */
            uint32_t old = rv_read32(cpu, addr);
            int32_t a = (int32_t)old, b = (int32_t)cpu->x[rs2];
            rv_write32(cpu, addr, (uint32_t)(a < b ? a : b));
            rv_write_rd(cpu, rd, old);
            break;
        }
        case 0x14: { /* AMOMAX.W */
            uint32_t old = rv_read32(cpu, addr);
            int32_t a = (int32_t)old, b = (int32_t)cpu->x[rs2];
            rv_write32(cpu, addr, (uint32_t)(a > b ? a : b));
            rv_write_rd(cpu, rd, old);
            break;
        }
        case 0x18: { /* AMOMINU.W */
            uint32_t old = rv_read32(cpu, addr);
            rv_write32(cpu, addr, old < cpu->x[rs2] ? old : cpu->x[rs2]);
            rv_write_rd(cpu, rd, old);
            break;
        }
        case 0x1C: { /* AMOMAXU.W */
            uint32_t old = rv_read32(cpu, addr);
            rv_write32(cpu, addr, old > cpu->x[rs2] ? old : cpu->x[rs2]);
            rv_write_rd(cpu, rd, old);
            break;
        }
        default: goto illegal;
        }
        break;
    }

    /* ================================================================
     * SYSTEM: ECALL, EBREAK, MRET, WFI, CSR instructions
     * ================================================================ */
    case OP_SYSTEM:
        if (funct3 == 0) {
            /* PRIV instructions encoded in imm_i */
            uint32_t funct12 = (instr >> 20) & 0xFFF;
            switch (funct12) {
            case 0x000: /* ECALL: cause differs by privilege (U=8, M=11) */
                rv_trap_enter(cpu, cpu->privilege == 0 ? MCAUSE_ECALL_U
                                                       : MCAUSE_ECALL_M, 0);
                return 0;
            case 0x001: /* EBREAK */
                if (semihosting_enabled && rv_semihosting_handle(cpu)) {
                    cpu->pc = pc + 4;
                    cpu->x[0] = 0;
                    cpu->step_count++; cpu->cycle_count++; cpu->instret_count++;
                    return 0;
                }
                rv_trap_enter(cpu, MCAUSE_BREAKPOINT, pc);
                return 0;
            case 0x302: /* MRET */
                rv_trap_return(cpu);
                return 0;
            case 0x105: /* WFI */
                cpu->is_wfi = 1;
                break;
            default:
                goto illegal;
            }
        } else {
            /* CSR instructions */
            uint16_t csr_addr = (uint16_t)((instr >> 20) & 0xFFF);
            if (csr_addr >= CSR_MEIEA && csr_addr <= CSR_MEIPRA) {
                uint32_t src_pre = (funct3 >= 5) ? (uint32_t)rs1 : cpu->x[rs1];
                cpu->meiea_index = ((funct3 == 1 || funct3 == 5) || src_pre != 0)
                                   ? (src_pre & (csr_addr == CSR_MEIPRA ? 0x7F : 0x1F)) : 0;
            }
            uint32_t old_val = rv_csr_read(cpu, csr_addr);
            uint32_t new_val;

            switch (funct3) {
            case 1: /* CSRRW */
                new_val = cpu->x[rs1];
                rv_csr_write(cpu, csr_addr, new_val);
                rv_write_rd(cpu, rd, old_val);
                break;
            case 2: /* CSRRS */
                if (rs1 != 0)
                    rv_csr_write(cpu, csr_addr, old_val | cpu->x[rs1]);
                rv_write_rd(cpu, rd, old_val);
                break;
            case 3: /* CSRRC */
                if (rs1 != 0)
                    rv_csr_write(cpu, csr_addr, old_val & ~cpu->x[rs1]);
                rv_write_rd(cpu, rd, old_val);
                break;
            case 5: /* CSRRWI */
                rv_csr_write(cpu, csr_addr, rs1);  /* rs1 field is zimm */
                rv_write_rd(cpu, rd, old_val);
                break;
            case 6: /* CSRRSI */
                if (rs1 != 0)
                    rv_csr_write(cpu, csr_addr, old_val | rs1);
                rv_write_rd(cpu, rd, old_val);
                break;
            case 7: /* CSRRCI */
                if (rs1 != 0)
                    rv_csr_write(cpu, csr_addr, old_val & ~rs1);
                rv_write_rd(cpu, rd, old_val);
                break;
            default:
                goto illegal;
            }
        }
        break;

    /* ================================================================
     * Zfinx single-float (integer regs hold the bits; host float/double
     * computes exact IEEE-754 results). Rounding mode from frm (RNE/R TZ/
     * RDN/RUP/RMM); fflags NV/DZ/OF/UF/NX set per RISC-V rules
     * (inexact on every rounded non-exact result, underflow only with
     * tininess+loss, invalid on NaN compare/0/0/inf-inf).
     * ================================================================ */
    case OP_LOAD_FP: { /* FLW */
        if (funct3 != 2) goto illegal;
        uint32_t addr = cpu->x[rs1] + (uint32_t)rv_imm_i(instr);
        if (addr & 3) { rv_trap_enter(cpu, MCAUSE_LOAD_MISALIGNED, addr); return 0; }
        rv_write_rd(cpu, rd, rv_read32(cpu, addr));
        break;
    }

    case OP_STORE_FP: { /* FSW */
        if (funct3 != 2) goto illegal;
        uint32_t addr = cpu->x[rs1] + (uint32_t)rv_imm_s(instr);
        if (addr & 3) { rv_trap_enter(cpu, MCAUSE_STORE_MISALIGNED, addr); return 0; }
        rv_write32(cpu, addr, cpu->x[rs2]);
        break;
    }

    case OP_FMADD:
    case OP_FMSUB:
    case OP_FNMSUB:
    case OP_FNMADD: {
        /* rd = +/-rs1*rs2 +/-rs3 (rs3 = bits[31:27]). rm in funct3
         * (111 = dynamic = frm). Single rounding via host double. */
        uint32_t rs3 = (instr >> 27) & 0x1Fu;
        float fa, fb, fc, fr;
        uint32_t va = cpu->x[rs1], vb = cpu->x[rs2], vc = cpu->x[rs3];
        memcpy(&fa, &va, 4); memcpy(&fb, &vb, 4); memcpy(&fc, &vc, 4);
        uint32_t rm = (funct3 == 7) ? ((cpu->csr[CSR_FCSR] >> 5) & 7u) : funct3;
        double d = (double)fa * (double)fb;
        /* FMADD: +(a*b)+c; FMSUB: +(a*b)-c; FNMSUB: -(a*b)+c; FNMADD: -(a*b)-c */
        if (opcode == OP_FNMSUB || opcode == OP_FNMADD) d = -d;
        if (opcode == OP_FMSUB || opcode == OP_FNMADD) d -= (double)fc;
        else d += (double)fc;
        /* NOTE: sign folds verified against spike vectors (fmadd/fmsub). */
        fr = rv_f_round_exact(d, rm, cpu);
        rv_f_check_nv(fa, fb, cpu);
        uint32_t out; memcpy(&out, &fr, 4);
        rv_write_rd(cpu, rd, out);
        break;
    }

    case OP_FP: {
        uint32_t rm = (funct3 == 7) ? ((cpu->csr[CSR_FCSR] >> 5) & 7u) : funct3;
        float fa, fb, fr;
        uint32_t va = cpu->x[rs1], vb = cpu->x[rs2];
        memcpy(&fa, &va, 4); memcpy(&fb, &vb, 4);
        switch (funct7) {
        case 0x00: /* FADD.S */
            fr = rv_f_round_exact((double)fa + (double)fb, rm, cpu);
            rv_f_check_nv(fa, fb, cpu);
            { uint32_t o; memcpy(&o, &fr, 4); rv_write_rd(cpu, rd, o); }
            break;
        case 0x04: /* FSUB.S */
            fr = rv_f_round_exact((double)fa - (double)fb, rm, cpu);
            rv_f_check_nv(fa, fb, cpu);
            { uint32_t o; memcpy(&o, &fr, 4); rv_write_rd(cpu, rd, o); }
            break;
        case 0x08: /* FMUL.S */
            fr = rv_f_round_exact((double)fa * (double)fb, rm, cpu);
            rv_f_check_nv(fa, fb, cpu);
            { uint32_t o; memcpy(&o, &fr, 4); rv_write_rd(cpu, rd, o); }
            break;
        case 0x0C: /* FDIV.S */
            if ((fa == 0.0f && fb == 0.0f) ||
                (isinf(fa) && isinf(fb)))
                cpu->csr[CSR_FCSR] |= 0x10u; /* NV */
            else if (fb == 0.0f)
                cpu->csr[CSR_FCSR] |= 0x08u; /* DZ */
            fr = rv_f_round_exact((double)fa / (double)fb, rm, cpu);
            { uint32_t o; memcpy(&o, &fr, 4); rv_write_rd(cpu, rd, o); }
            break;
        case 0x2C: /* FSQRT.S */
            if (fa < 0.0f && fa == fa)
                cpu->csr[CSR_FCSR] |= 0x10u; /* NV */
            fr = rv_f_round_exact(sqrt((double)fa), rm, cpu);
            { uint32_t o; memcpy(&o, &fr, 4); rv_write_rd(cpu, rd, o); }
            break;
        case 0x10: /* FSGNJ.S / FSGNJN / FSGNJX */
            {
                uint32_t r = (va & ~(1u << 31)) | (vb & (1u << 31));
                if (rs2 == 0x00) r = (va & ~(1u << 31)) | (vb & (1u << 31));
                else if (rs2 == 0x01) r = (va & ~(1u << 31)) | (~vb & (1u << 31));
                else if (rs2 == 0x02) r = va ^ (vb & (1u << 31));
                else goto illegal;
                rv_write_rd(cpu, rd, r);
            }
            break;
        case 0x14: /* FMIN.S / FMAX.S (rm 000/001 selects; rs2 = 2nd operand) */
            if (funct3 == 0x00 || funct3 == 0x01) {
                int is_max = funct3 == 0x01;
                int an = isnan(fa), bn = isnan(fb);
                if (an && bn) cpu->csr[CSR_FCSR] |= 0x10u;
                else if (an || bn) { /* quiet input NaN still raises NV for min/max */
                    if (!((an ? va : vb) & 0x00400000u))
                        cpu->csr[CSR_FCSR] |= 0x10u;
                }
                float r;
                if (an && bn) { uint32_t c = 0x7FC00000u; rv_write_rd(cpu, rd, c); break; }
                else if (an) r = fb;
                else if (bn) r = fa;
                else r = is_max ? fmaxf(fa, fb) : fminf(fa, fb);
                /* min/max: -0 < +0 */
                if (r == 0.0f && fa == 0.0f && fb == 0.0f) {
                    uint32_t sa = va >> 31, sb = vb >> 31;
                    r = 0.0f;
                    uint32_t o = ((is_max ? (sa | sb) : (sa & sb)) << 31);
                    rv_write_rd(cpu, rd, o);
                } else {
                    uint32_t o; memcpy(&o, &r, 4);
                    rv_write_rd(cpu, rd, o);
                }
            } else goto illegal;
            break;
        case 0x60: /* FCVT.W.S / FCVT.WU.S (rs2 000/001) */
            if (rs2 == 0x00 || rs2 == 0x01) {
                int is_u = rs2 == 0x01;
                if (isnan(fa)) {
                    cpu->csr[CSR_FCSR] |= 0x10u;
                    rv_write_rd(cpu, rd, is_u ? 0xFFFFFFFFu : 0x7FFFFFFFu);
                } else {
                    double dv = rv_f_to_round_int(fa, rm);
                    if (is_u) {
                        if (dv <= 0.0) { if (dv < 0.0 || fa != fa) cpu->csr[CSR_FCSR] |= 0x10u; rv_write_rd(cpu, rd, dv <= 0.0 ? 0u : 0xFFFFFFFFu); }
                        else if (dv >= 4294967296.0) { cpu->csr[CSR_FCSR] |= 0x10u; rv_write_rd(cpu, rd, 0xFFFFFFFFu); }
                        else { rv_write_rd(cpu, rd, (uint32_t)(int64_t)dv); if (dv != (double)fa) cpu->csr[CSR_FCSR] |= 0x01u; }
                    } else {
                        if (dv <= -2147483649.0) { cpu->csr[CSR_FCSR] |= 0x10u; rv_write_rd(cpu, rd, 0x80000000u); }
                        else if (dv >= 2147483648.0) { cpu->csr[CSR_FCSR] |= 0x10u; rv_write_rd(cpu, rd, 0x7FFFFFFFu); }
                        else { rv_write_rd(cpu, rd, (uint32_t)(int32_t)dv); if (dv != (double)fa) cpu->csr[CSR_FCSR] |= 0x01u; }
                    }
                }
            } else goto illegal;
            break;
        case 0x68: /* FCVT.S.W / FCVT.S.WU (rs2 000/001) */
            if (rs2 == 0x00 || rs2 == 0x01) {
                float r = (rs2 == 0x00) ? rv_f_round_exact((double)(int32_t)va, rm, cpu)
                                        : rv_f_round_exact((double)va, rm, cpu);
                uint32_t o; memcpy(&o, &r, 4);
                rv_write_rd(cpu, rd, o);
            } else goto illegal;
            break;
        case 0x70: /* FMV.X.W / FCLASS.S (rs2 000/001) */
            if (rs2 == 0x00) rv_write_rd(cpu, rd, va); /* FMV.X.W */
            else if (rs2 == 0x01) { /* FCLASS.S */
                int neg = (va >> 31) & 1;
                int exp = (va >> 23) & 0xFF;
                int man = va & 0x7FFFFF;
                uint32_t c = 0;
                if (exp == 0xFF) {
                    if (man == 0) c = neg ? (1u << 0) : (1u << 7);
                    else if (man & 0x00400000u) c = 1u << 9;
                    else { c = 1u << 8; cpu->csr[CSR_FCSR] |= 0x10u; }
                } else if (exp == 0) {
                    if (man == 0) c = neg ? (1u << 3) : (1u << 4);
                    else c = neg ? (1u << 2) : (1u << 5);
                } else c = neg ? (1u << 1) : (1u << 6);
                rv_write_rd(cpu, rd, c);
            } else goto illegal;
            break;
        case 0x78: /* FMV.W.X */
            if (rs2 == 0x00) rv_write_rd(cpu, rd, va);
            else goto illegal;
            break;
        case 0x50: /* FCMP: rm selects (000=FLE, 001=FLT, 010=FEQ); rs2 = 2nd operand */
            if (funct3 <= 0x02) {
                int an = isnan(fa), bn = isnan(fb);
                if (an || bn) {
                    /* FEQ raises NV only on signaling NaN; FLT/FLE on any NaN */
                    int snan = ((an && !(va & 0x00400000u)) ||
                                (bn && !(vb & 0x00400000u)));
                    if (funct3 == 0x02) { if (snan) cpu->csr[CSR_FCSR] |= 0x10u; }
                    else cpu->csr[CSR_FCSR] |= 0x10u;
                    rv_write_rd(cpu, rd, 0);
                } else if (funct3 == 0x02) rv_write_rd(cpu, rd, fa == fb);
                else if (funct3 == 0x01) rv_write_rd(cpu, rd, fa < fb);
                else rv_write_rd(cpu, rd, fa <= fb);
            } else goto illegal;
            break;
        default:
            goto illegal;
        }
        break;
    }

    default:
        goto illegal;
    }

    /* Advance PC and counters */
    cpu->pc = next_pc;
    cpu->x[0] = 0;  /* x0 always zero */
    cpu->step_count++;
    cpu->cycle_count++;
    cpu->instret_count++;
    return 0;

illegal:
    if (cpu->debug_enabled) {
        fprintf(stderr, "[RV-CORE%d] ILLEGAL INSTRUCTION at PC=0x%08X: 0x%08X\n",
                cpu->hart_id, pc, instr);
        fprintf(stderr, "  x0=%08x ra=%08x sp=%08x gp=%08x tp=%08x t0=%08x t1=%08x t2=%08x\n",
                cpu->x[0], cpu->x[1], cpu->x[2], cpu->x[3], cpu->x[4], cpu->x[5], cpu->x[6], cpu->x[7]);
        fprintf(stderr, "  s0=%08x s1=%08x a0=%08x a1=%08x a2=%08x a3=%08x a4=%08x a5=%08x\n",
                cpu->x[8], cpu->x[9], cpu->x[10], cpu->x[11], cpu->x[12], cpu->x[13], cpu->x[14], cpu->x[15]);
    }
    rv_trap_enter(cpu, MCAUSE_ILLEGAL_INSTR, instr);
    return 0;
}

/* Public single-step: when this hart's ETM is enabled, observe the
 * retirement (pc -> next pc) after the inner step, mirroring the M33
 * hooks in cpu.c. Conditional branches (opcode 0x63, C.BEQZ/C.BNEZ)
 * are classified here by a pre-fetch of the instruction at pc0; the
 * outcome (taken/not-taken) is derived by the encoder from pc0/next.
 * A trap entry/return inside the step bumps etm_exc_seq (via the
 * observers in rv_trap_enter/rv_trap_return), which suppresses the
 * duplicate retire observation exactly as on the M33 path.
 * TRCSTALLCTLR.ISTALL stalls retire here: the inner step is not
 * executed at all while the trace FIFO is at the stall level. */
int rv_cpu_step(rv_cpu_state_t *cpu) {
    if (!__builtin_expect(etm_trace_active, 0) ||
        cpu->hart_id < 0 || cpu->hart_id > 1 ||
        !etm_core_enabled(cpu->hart_id))
        return rv_cpu_step_inner(cpu);
    int hart = cpu->hart_id;
    if (etm_should_stall(hart)) return 0; /* stalled: pc unchanged */
    uint32_t pc0 = cpu->pc;
    uint16_t lo16 = rv_read16(cpu, pc0);
    int size = ((lo16 & 3) == 3) ? 4 : 2;
    /* Branch kind for the ETM BB=0 profile (devtools.c):
     * 0=other, 1=conditional, 2=direct unconditional, 3=indirect. */
    int kind = 0;
    if (size == 2) {
        uint32_t f3c = (lo16 >> 13) & 7;
        if ((lo16 & 3) == 1) {
            if (f3c == 6 || f3c == 7)
                kind = 1; /* C.BEQZ/C.BNEZ */
            else if (f3c == 1 || f3c == 5)
                kind = 2; /* C.JAL (RV32) / C.J */
            else if (f3c == 4)
                kind = 3; /* C.JR/C.JALR (register-indirect group) */
        }
    } else {
        uint32_t ins = rv_read32(cpu, pc0);
        uint32_t op = ins & 0x7Fu;
        if (op == 0x63)
            kind = 1; /* BEQ/BNE/... */
        else if (op == 0x6F)
            kind = 2; /* JAL */
        else if (op == 0x67)
            kind = 3; /* JALR */
    }
    uint32_t seq0 = etm_exc_seq;
    uint64_t cyc0 = cpu->cycle_count;
    int r = rv_cpu_step_inner(cpu);
    if (r == 0 && etm_exc_seq == seq0 && !cpu->is_halted) {
        uint32_t cyc = (uint32_t)(cpu->cycle_count - cyc0);
        if (!cyc) cyc = 1;
        etm_observe_rv_retire_ex(hart, pc0, cpu->pc, cyc, size, kind);
    }
    return r;
}

/* ========================================================================
 * Block runner + fused countdown (RV32 analogue of the ARM JIT's
 * fused counted-loop fast path). rv_run_block executes up to
 * `budget` instructions in one call, exiting early on trap entry
 * (pc changed into trap vector / in_trap), WFI, halt, or budget
 * exhaustion. The canonical spin shape
 *   addi rd, rs1, -1 ; bnez rs1, top        (32-bit pair, or
 *   c.addi rd',-1   ; c.bnez rd', top       compressed pair)
 * is fused into a single C loop: register committed once at exit,
 * counters charged 2/iteration. Interrupts are checked by callers
 * between blocks (CLINT check cadence already batched), so fusion
 * stays within interrupt latency of one block.
 * Returns instructions executed. */
/* Fetch one instruction for the block fast paths: icache hit first,
 * else direct SRAM read (RAM-resident code is never icached). */
static inline int rv_fetch_insn_fast(rv_cpu_state_t *cpu, rv_icache_t *ic,
                                     uint32_t pc, uint32_t *ins, uint8_t *sz) {
    if (ic) {
        const rv_icache_entry_t *e = &ic->entries[(pc >> 1) & RV_ICACHE_MASK];
        if (e->tag == pc) { *ins = e->instr; *sz = e->size; return 1; }
    }
    if (cpu->bus && pc >= RV_SRAM_FAST_BASE &&
        pc + 4 <= RV_SRAM_FAST_BASE + RV_SRAM_SIZE) {
        rv_membus_state_t *bus = (rv_membus_state_t *)cpu->bus;
        uint16_t lo16;
        memcpy(&lo16, &bus->sram[pc - RV_SRAM_FAST_BASE], 2);
        if ((lo16 & 3) == 3) {
            memcpy(ins, &bus->sram[pc - RV_SRAM_FAST_BASE], 4);
            *sz = 4;
        } else {
            *ins = lo16;
            *sz = 2;
        }
        return 1;
    }
    return 0;
}

int rv_run_block(rv_cpu_state_t *cpu, int budget) {
    int n = 0;
    /* ETM active on this hart: the fused/inline fast paths below
     * retire many instructions per iteration and would bypass the
     * per-instruction observer, so step through rv_cpu_step (which
     * observes each retirement) with the same early-exit conditions
     * as the block runner. */
    if (__builtin_expect(etm_trace_active, 0) &&
        cpu->hart_id >= 0 && cpu->hart_id <= 1 &&
        etm_core_enabled(cpu->hart_id)) {
        while (n < budget) {
            if (cpu->is_halted || cpu->is_wfi) break;
            if (rv_rom_is_stub_pc(cpu->pc)) break;
            int was_in_trap = cpu->in_trap;
            if (rv_cpu_step(cpu) != 0) break;
            n++;
            if (cpu->in_trap != was_in_trap) break; /* trap entered/exited */
        }
        return n;
    }
    while (n < budget) {
        if (cpu->is_halted || cpu->is_wfi) break;
        uint32_t pc = cpu->pc;
        /* Stop before a ROM stub: callers run rv_rom_intercept()
         * between blocks, and executing the stub's RET here would
         * return with result registers untouched (WASM budget>1
         * boots escaped to a ROM sled via the SDK rom_func_lookup
         * wrapper jr'ing to the lookup code 0x5253). The stub test
         * is inlined verbatim from rv_rom_is_stub_pc(): this runs
         * per instruction and the call dominated fetch overhead for
         * flash/SRAM-resident code (all stub PCs are < 0x448). */
        if (pc == RV_ROM_FN_TABLE_LOOKUP ||
            pc == RV_ROM_FN_TABLE_LOOKUP_ENTRY ||
            (pc >= RV_ROM_FN_MEMCPY && pc < RV_ROM_FN_LAST)) break;
        /* Fused countdown peek (icache or direct SRAM fetch). */
        rv_icache_t *ic = (rv_icache_t *)cpu->icache;
        int have_peek = 0; uint32_t peek_ins = 0; uint8_t peek_sz = 0;
        {
            uint32_t i0, i1; uint8_t s0, s1;
            int have0 = rv_fetch_insn_fast(cpu, ic, pc, &i0, &s0);
            if (have0) { have_peek = 1; peek_ins = i0; peek_sz = s0; }
            if (have0) {
                int want1 = (s0 == 4 && (i0 & 0x7F) == 0x13 && RV_FUNCT3(i0) == 0) ||
                            (s0 == 2 && (i0 & 3) == 1 && ((i0 >> 13) & 7) == 0);
                int have1 = want1 && rv_fetch_insn_fast(cpu, ic, pc + s0, &i1, &s1);
                /* 32-bit pair: ADDI rd,rs1,#imm ; Bcond rs1,rs2,pc.
                 * General fused loop: shadow steps by imm until the
                 * branch condition goes false (count-up or down). */
                if (have1 && s0 == 4 && (i0 & 0x7F) == 0x13 && RV_FUNCT3(i0) == 0 &&
                    s1 == 4 &&
                    (i1 & 0x7F) == 0x63 &&
                    (uint32_t)((int32_t)(pc + 4) + rv_imm_b(i1)) == pc) {
                    int rs1 = RV_RS1(i0), rd = RV_RD(i0);
                    int brs1 = RV_RS1(i1), brs2 = RV_RS2(i1);
                    uint32_t bf3 = RV_FUNCT3(i1);
                    int32_t step = rv_imm_i(i0);
                    /* branch compares the *updated* rd (rs1) when it
                     * reads the same register addi wrote */
                    int cmp_is_shadow = (brs1 == rd);
                    uint32_t shadow = cpu->x[rs1];
                    uint32_t other = cmp_is_shadow ? 0 : cpu->x[brs2];
                    uint32_t iters = 0;
                    int exited = 0;
                    while (n < budget) {
                        shadow += (uint32_t)step;
                        iters++; n += 2;
                        int taken;
                        uint32_t a = (brs1 == rd) ? shadow : cpu->x[brs1];
                        uint32_t b = (brs2 == rd) ? shadow : cpu->x[brs2];
                        (void)cmp_is_shadow; (void)other;
                        switch (bf3) {
                        case 0: taken = (a == b); break;
                        case 1: taken = (a != b); break;
                        case 4: taken = ((int32_t)a < (int32_t)b); break;
                        case 5: taken = ((int32_t)a >= (int32_t)b); break;
                        case 6: taken = (a < b); break;
                        case 7: taken = (a >= b); break;
                        default: taken = 0; break;
                        }
                        if (!taken) { exited = 1; break; }
                        if (iters > 0xFFFFFFu) break;
                    }
                    if (rd != 0) cpu->x[rd] = shadow;
                    if (rs1 != rd && cmp_is_shadow) cpu->x[rs1] = cpu->x[rs1];
                    cpu->x[0] = 0;
                    cpu->pc = pc + 8;
                    cpu->step_count += iters * 2;
                    cpu->instret_count += iters * 2;
                    cpu->cycle_count += iters * 3;
                    if (exited) return n;
                    continue;
                }
                /* Compressed pair: C.ADDI rd',#imm6 ; C.BEQZ/BNEZ rd',top.
                 * C.ADDI rd!=rs1' form is handled naturally: shadow is
                 * rs1's value stepped by imm, written to rd at exit. */
                if (have1 && s0 == 2 && (i0 & 3) == 1 && ((i0 >> 13) & 7) == 0 &&
                    s1 == 2 &&
                    (i1 & 3) == 1 && (((i1 >> 13) & 7) == 6 || ((i1 >> 13) & 7) == 7)) {
                    int32_t cimm = (int32_t)(((i0 >> 2) & 0x1F) | (((i0 >> 12) & 1) ? ~0x1Fu : 0));
                    int rdp = 8 + ((i0 >> 7) & 7);
                    int rs1p = 8 + ((i1 >> 7) & 7);
                    int is_bnez = (((i1 >> 13) & 7) == 7);
                    int32_t off = (int32_t)(((i1 >> 2) & 0x3) | (((i1 >> 5) & 0x1) << 2) |
                                  (((i1 >> 10) & 0x7) << 3) | (((i1 >> 12) & 1) << 6) |
                                  (((i1 >> 3) & 0x1) << 7) | (((i1 >> 11) & 1) << 8));
                    if (off & (1 << 8)) off -= (1 << 9);
                    if (rs1p == rdp && (int32_t)(pc + 4 + off) == (int32_t)pc) {
                        uint32_t v = cpu->x[rdp];
                        uint32_t iters = 0;
                        int exited = 0;
                        while (n < budget) {
                            v += (uint32_t)cimm;
                            iters++; n += 2;
                            int taken = is_bnez ? (v != 0) : (v == 0);
                            if (!taken) { exited = 1; break; }
                            if (iters > 0xFFFFFFu) break;
                        }
                        cpu->x[rdp] = v;
                        cpu->x[0] = 0;
                        cpu->pc = pc + 4;
                        cpu->step_count += iters * 2;
                        cpu->instret_count += iters * 2;
                        cpu->cycle_count += iters * 3;
                        if (exited) return n;
                        continue;
                    }
                }
            }
        }
        /* Inline fast path for hot instructions (icache-resident,
         * plus direct SRAM fetch for RAM-resident code which the
         * icache never holds — littleos relocates to RAM).
         * Mirrors rv_cpu_step semantics for the covered subset;
         * anything else falls through to rv_cpu_step below. */
        int fast_done = 0;
        int have_ins = 0;
        uint32_t ins = 0; uint8_t isz = 0;
        if (have_peek) { ins = peek_ins; isz = peek_sz; have_ins = 1; }
        else if (ic) {
            const rv_icache_entry_t *e1 = &ic->entries[(pc >> 1) & RV_ICACHE_MASK];
            if (e1->tag == pc) { ins = e1->instr; isz = e1->size; have_ins = 1; }
        }
        if (!have_ins && cpu->bus && pc >= RV_SRAM_FAST_BASE &&
                 pc + 4 <= RV_SRAM_FAST_BASE + RV_SRAM_SIZE) {
            rv_membus_state_t *bus = (rv_membus_state_t *)cpu->bus;
            uint16_t lo16;
            memcpy(&lo16, &bus->sram[pc - RV_SRAM_FAST_BASE], 2);
            if ((lo16 & 3) == 3) {
                memcpy(&ins, &bus->sram[pc - RV_SRAM_FAST_BASE], 4);
                isz = 4;
            } else {
                ins = lo16; isz = 2;
            }
            have_ins = 1;
        }
        if (have_ins) {
                if (isz == 2) {
                    uint16_t ci = (uint16_t)ins;
                    uint32_t quad = ci & 3, f3c = (ci >> 13) & 7;
                    int32_t off;
                    if (ci == 0x0001) { /* C.NOP */ fast_done = 1; cpu->pc = pc + 2; }
                    else if (quad == 1 && f3c == 0) { /* C.ADDI/NOP */
                        uint32_t rd = (ci >> 7) & 0x1F;
                        int32_t imm = (int32_t)(((ci >> 7) & 0x20) | ((ci >> 2) & 0x1F));
                        if (imm & 0x20) imm |= (int32_t)0xFFFFFFC0;
                        if (rd) cpu->x[rd] += (uint32_t)imm;
                        fast_done = 1; cpu->pc = pc + 2;
                    } else if (quad == 1 && f3c == 2) { /* C.LI */
                        uint32_t rd = (ci >> 7) & 0x1F;
                        int32_t imm = (int32_t)(((ci >> 7) & 0x20) | ((ci >> 2) & 0x1F));
                        if (imm & 0x20) imm |= (int32_t)0xFFFFFFC0;
                        if (rd) cpu->x[rd] = (uint32_t)imm;
                        fast_done = 1; cpu->pc = pc + 2;
                    } else if (quad == 1 && f3c == 3) { /* C.ADDI16SP / C.LUI */
                        uint32_t rd = (ci >> 7) & 0x1F;
                        if (rd == 2) {
                            int32_t imm = (int32_t)(
                                ((ci >> 3) & 0x200) | ((ci >> 2) & 0x10)
                                | ((ci << 1) & 0x40) | ((ci << 4) & 0x180)
                                | ((ci << 3) & 0x20));
                            if (imm & 0x200) imm |= (int32_t)0xFFFFFC00;
                            if (imm != 0) {
                                cpu->x[2] += (uint32_t)imm;
                                fast_done = 1; cpu->pc = pc + 2;
                            }
                        } else if (rd != 0) {
                            int32_t imm = (int32_t)(((ci >> 7) & 0x20) | ((ci >> 2) & 0x1F));
                            if (imm & 0x20) imm |= (int32_t)0xFFFFFFC0;
                            if (imm != 0) {
                                cpu->x[rd] = (uint32_t)(imm << 12);
                                fast_done = 1; cpu->pc = pc + 2;
                            }
                        }
                    } else if (quad == 1 && f3c == 4) { /* C.SRLI/SRAI/ANDI/SUB/XOR/OR/AND */
                        uint32_t funct2 = (ci >> 10) & 3;
                        uint32_t rp = 8 + ((ci >> 7) & 7);
                        if (funct2 == 0) {
                            uint32_t sh = (((ci >> 7) & 0x20) | ((ci >> 2) & 0x1F)) & 0x1F;
                            cpu->x[rp] >>= sh; fast_done = 1; cpu->pc = pc + 2;
                        } else if (funct2 == 1) {
                            uint32_t sh = (((ci >> 7) & 0x20) | ((ci >> 2) & 0x1F)) & 0x1F;
                            cpu->x[rp] = (uint32_t)((int32_t)cpu->x[rp] >> sh);
                            fast_done = 1; cpu->pc = pc + 2;
                        } else if (funct2 == 2) {
                            int32_t imm = (int32_t)(((ci >> 7) & 0x20) | ((ci >> 2) & 0x1F));
                            if (imm & 0x20) imm |= (int32_t)0xFFFFFFC0;
                            cpu->x[rp] &= (uint32_t)imm;
                            fast_done = 1; cpu->pc = pc + 2;
                        } else if (((ci >> 12) & 1) == 0) {
                            uint32_t rs2 = 8 + ((ci >> 2) & 7);
                            uint32_t fb = (ci >> 5) & 3;
                            if (fb == 0) cpu->x[rp] -= cpu->x[rs2];
                            else if (fb == 1) cpu->x[rp] ^= cpu->x[rs2];
                            else if (fb == 2) cpu->x[rp] |= cpu->x[rs2];
                            else cpu->x[rp] &= cpu->x[rs2];
                            fast_done = 1; cpu->pc = pc + 2;
                        } else if (((ci >> 5) & 3) == 2) { /* Zcb C.MUL (mirror slow path) */
                            uint32_t rs2 = 8 + ((ci >> 2) & 7);
                            cpu->x[rp] *= cpu->x[rs2];
                            fast_done = 1; cpu->pc = pc + 2;
                        } else if (((ci >> 5) & 3) == 3) { /* Zcb unary (mirror slow path) */
                            uint32_t op = (ci >> 2) & 0x7;
                            uint32_t val = cpu->x[rp];
                            switch (op) {
                            case 0: cpu->x[rp] = val & 0xFF; fast_done = 1; cpu->pc = pc + 2; break;
                            case 1: cpu->x[rp] = (uint32_t)(int32_t)(int8_t)val; fast_done = 1; cpu->pc = pc + 2; break;
                            case 2: cpu->x[rp] = val & 0xFFFF; fast_done = 1; cpu->pc = pc + 2; break;
                            case 3: cpu->x[rp] = (uint32_t)(int32_t)(int16_t)val; fast_done = 1; cpu->pc = pc + 2; break;
                            case 5: cpu->x[rp] = ~val; fast_done = 1; cpu->pc = pc + 2; break;
                            default: break;
                            }
                        }
                    } else if (quad == 1 && (f3c == 6 || f3c == 7)) { /* C.BEQZ/BNEZ */
                        off = (int32_t)(((ci >> 4) & 0x100) | ((ci >> 7) & 0x18) |
                              ((ci << 1) & 0x0C0) | ((ci >> 2) & 0x6) | ((ci << 3) & 0x20));
                        if (off & 0x100) off |= (int32_t)0xFFFFFE00;
                        uint32_t v = cpu->x[8 + ((ci >> 7) & 7)];
                        int taken = (f3c == 6) ? (v == 0) : (v != 0);
                        cpu->pc = taken ? pc + (uint32_t)off : pc + 2;
                        fast_done = 1;
                    } else if (quad == 0 && f3c == 0) { /* C.ADDI4SPN / Zcb loads */
                        uint32_t nzuimm = ((ci >> 1) & 0x3C0) | ((ci >> 7) & 0x30)
                                        | ((ci >> 2) & 0x8) | ((ci >> 4) & 0x4);
                        uint32_t rdp = 8 + ((ci >> 2) & 7);
                        if (nzuimm != 0) {
                            cpu->x[rdp] = cpu->x[2] + nzuimm;
                            fast_done = 1; cpu->pc = pc + 2;
                        } else {
                            uint32_t op = (ci >> 5) & 3;
                            uint32_t addr = cpu->x[8 + ((ci >> 7) & 7)];
                            if (op == 0) { cpu->x[rdp] = rv_read8(cpu, addr); fast_done = 1; cpu->pc = pc + 2; }
                            else if (op == 1 && !(addr & 1)) { cpu->x[rdp] = rv_read16(cpu, addr); fast_done = 1; cpu->pc = pc + 2; }
                            else if (op == 2 && !(addr & 1)) { cpu->x[rdp] = (uint32_t)(int32_t)(int16_t)rv_read16(cpu, addr); fast_done = 1; cpu->pc = pc + 2; }
                        }
                    } else if (quad == 0 && f3c == 1) { /* C.SB (Zcb) */
                        rv_write8(cpu, cpu->x[8 + ((ci >> 7) & 7)], (uint8_t)cpu->x[8 + ((ci >> 2) & 7)]);
                        fast_done = 1; cpu->pc = pc + 2;
                    } else if (quad == 0 && f3c == 3) { /* C.SH (Zcb) */
                        uint32_t addr = cpu->x[8 + ((ci >> 7) & 7)];
                        if (!(addr & 1)) {
                            rv_write16(cpu, addr, (uint16_t)cpu->x[8 + ((ci >> 2) & 7)]);
                            fast_done = 1; cpu->pc = pc + 2;
                        }
                    } else if (quad == 0 && f3c == 2) { /* C.LW */
                        uint32_t off = ((ci >> 7) & 0x38) | ((ci >> 4) & 0x4) | ((ci << 1) & 0x40);
                        uint32_t addr = cpu->x[8 + ((ci >> 7) & 7)] + off;
                        if (!(addr & 3)) {
                            if (8 + ((ci >> 2) & 7)) cpu->x[8 + ((ci >> 2) & 7)] = rv_read32(cpu, addr);
                            fast_done = 1; cpu->pc = pc + 2;
                        }
                    } else if (quad == 0 && f3c == 6) { /* C.SW */
                        uint32_t off = ((ci >> 7) & 0x38) | ((ci >> 4) & 0x4) | ((ci << 1) & 0x40);
                        uint32_t addr = cpu->x[8 + ((ci >> 7) & 7)] + off;
                        if (!(addr & 3)) {
                            rv_write32(cpu, addr, cpu->x[8 + ((ci >> 2) & 7)]);
                            fast_done = 1; cpu->pc = pc + 2;
                        }
                    } else if (quad == 0 && f3c == 4) { /* Zcb C.LBU/LHU/LH/SB/SH (ratified) */
                        uint32_t op1 = (ci >> 11) & 3;
                        uint32_t b10 = (ci >> 10) & 1;
                        uint32_t b6 = (ci >> 6) & 1;
                        uint32_t off = b10 ? (((ci >> 5) & 1) << 1) : (b6 | (((ci >> 5) & 1) << 1)); /* byte: uimm[1:0]=bits[6:5] */
                        uint32_t addr = cpu->x[8 + ((ci >> 7) & 7)] + off;
                        uint32_t rdp = 8 + ((ci >> 2) & 7);
                        if (op1 == 0) {
                            if (!b10) { cpu->x[rdp] = rv_read8(cpu, addr); fast_done = 1; cpu->pc = pc + 2; }
                            else if (!(addr & 1)) {
                                uint16_t h = rv_read16(cpu, addr);
                                cpu->x[rdp] = b6 ? (uint32_t)(int32_t)(int16_t)h : h;
                                fast_done = 1; cpu->pc = pc + 2;
                            }
                        } else if (op1 == 1) {
                            if (!b10) { rv_write8(cpu, addr, (uint8_t)cpu->x[rdp]); fast_done = 1; cpu->pc = pc + 2; }
                            else if (!(addr & 1)) { rv_write16(cpu, addr, (uint16_t)cpu->x[rdp]); fast_done = 1; cpu->pc = pc + 2; }
                        }
                    } else if (quad == 2 && f3c == 2) { /* C.LWSP */
                        uint32_t rd = (ci >> 7) & 0x1F;
                        uint32_t off = ((ci >> 7) & 0x20) | ((ci >> 2) & 0x1C) | ((ci << 4) & 0xC0);
                        uint32_t addr = cpu->x[2] + off;
                        if (rd && !(addr & 3)) {
                            cpu->x[rd] = rv_read32(cpu, addr);
                            fast_done = 1; cpu->pc = pc + 2;
                        }
                    } else if (quad == 2 && f3c == 6) { /* C.SWSP */
                        uint32_t off = ((ci >> 7) & 0x3C) | ((ci >> 1) & 0xC0);
                        uint32_t addr = cpu->x[2] + off;
                        if (!(addr & 3)) {
                            rv_write32(cpu, addr, cpu->x[(ci >> 2) & 0x1F]);
                            fast_done = 1; cpu->pc = pc + 2;
                        }
                    } else if (quad == 2 && f3c == 0) { /* C.SLLI */
                        uint32_t rd = (ci >> 7) & 0x1F;
                        uint32_t sh = (((ci >> 7) & 0x20) | ((ci >> 2) & 0x1F)) & 0x1F;
                        if (rd) cpu->x[rd] <<= sh;
                        fast_done = 1; cpu->pc = pc + 2;
                    } else if (quad == 2 && f3c == 4 && ((ci >> 12) & 1) == 0 && ((ci >> 2) & 0x1F) != 0) { /* C.MV */
                        uint32_t rd = (ci >> 7) & 0x1F;
                        if (rd) cpu->x[rd] = cpu->x[(ci >> 2) & 0x1F];
                        fast_done = 1; cpu->pc = pc + 2;
                    } else if (quad == 2 && f3c == 4 && ((ci >> 12) & 1) == 1 && ((ci >> 2) & 0x1F) != 0) { /* C.ADD */
                        uint32_t rd = (ci >> 7) & 0x1F;
                        if (rd) cpu->x[rd] += cpu->x[(ci >> 2) & 0x1F];
                        fast_done = 1; cpu->pc = pc + 2;
                    } else if (quad == 2 && f3c == 4 && ((ci >> 12) & 1) == 0 && ((ci >> 2) & 0x1F) == 0) { /* C.JR */
                        uint32_t rd = (ci >> 7) & 0x1F;
                        if (rd) { cpu->pc = cpu->x[rd] & ~1u; fast_done = 1; }
                    } else if (quad == 2 && f3c == 4 && ((ci >> 12) & 1) == 1 && ((ci >> 2) & 0x1F) == 0) { /* C.JALR */
                        uint32_t rd = (ci >> 7) & 0x1F;
                        if (rd) {
                            uint32_t tgt = cpu->x[rd] & ~1u;
                            cpu->x[1] = pc + 2;
                            cpu->pc = tgt;
                            fast_done = 1;
                        }
                    } else if (quad == 1 && f3c == 5) { /* C.J */
                        int32_t off = (int32_t)(
                            ((ci >> 1) & 0x800) | ((ci >> 7) & 0x10) | ((ci >> 1) & 0x300)
                            | ((ci << 2) & 0x400) | ((ci >> 1) & 0x40) | ((ci << 1) & 0x80)
                            | ((ci >> 2) & 0xE) | ((ci << 3) & 0x20));
                        if (off & 0x800) off |= (int32_t)0xFFFFF000;
                        cpu->pc = pc + (uint32_t)off;
                        fast_done = 1;
                    } else if (quad == 1 && f3c == 1) { /* C.JAL */
                        int32_t off = (int32_t)(
                            ((ci >> 1) & 0x800) | ((ci >> 7) & 0x10) | ((ci >> 1) & 0x300)
                            | ((ci << 2) & 0x400) | ((ci >> 1) & 0x40) | ((ci << 1) & 0x80)
                            | ((ci >> 2) & 0xE) | ((ci << 3) & 0x20));
                        if (off & 0x800) off |= (int32_t)0xFFFFF000;
                        cpu->x[1] = pc + 2;
                        cpu->pc = pc + (uint32_t)off;
                        fast_done = 1;
                    }
                } else if (isz == 4) {
                    uint32_t op = ins & 0x7F;
                    uint32_t rd = (ins >> 7) & 0x1F;
                    uint32_t f3 = (ins >> 12) & 7;
                    uint32_t rs1 = (ins >> 15) & 0x1F;
                    uint32_t rs2 = (ins >> 20) & 0x1F;
                    uint32_t f7 = (ins >> 25) & 0x7F;
                    if (op == 0x37) { /* LUI */
                        if (rd) cpu->x[rd] = ins & 0xFFFFF000u;
                        fast_done = 1; cpu->pc = pc + 4;
                    } else if (op == 0x17) { /* AUIPC */
                        if (rd) cpu->x[rd] = pc + (ins & 0xFFFFF000u);
                        fast_done = 1; cpu->pc = pc + 4;
                    } else if (op == 0x13) { /* OP-IMM */
                        uint32_t src = cpu->x[rs1];
                        uint32_t res; int ok = 1;
                        switch (f3) {
                        case 0: res = src + (uint32_t)rv_imm_i(ins); break;
                        case 2: res = ((int32_t)src < rv_imm_i(ins)) ? 1 : 0; break;
                        case 3: res = (src < (uint32_t)rv_imm_i(ins)) ? 1 : 0; break;
                        case 4: res = src ^ (uint32_t)rv_imm_i(ins); break;
                        case 6: res = src | (uint32_t)rv_imm_i(ins); break;
                        case 7: res = src & (uint32_t)rv_imm_i(ins); break;
                        case 1:
                            if (f7 == 0) res = src << (rs2 & 0x1F);
                            else if (f7 == 0x14) res = src | (1u << (rs2 & 0x1F));
                            else if (f7 == 0x24) res = src & ~(1u << (rs2 & 0x1F));
                            else if (f7 == 0x34) res = src ^ (1u << (rs2 & 0x1F));
                            else if (f7 == 0x30) {
                                switch (rs2) {
                                case 0: res = src ? (uint32_t)__builtin_clz(src) : 32; break;
                                case 1: res = src ? (uint32_t)__builtin_ctz(src) : 32; break;
                                case 2: res = (uint32_t)__builtin_popcount(src); break;
                                case 4: res = (uint32_t)(int32_t)(int8_t)src; break;
                                case 5: res = (uint32_t)(int32_t)(int16_t)src; break;
                                default: ok = 0; res = 0; break;
                                }
                            } else ok = 0, res = 0;
                            break;
                        case 5:
                            if (f7 == 0) res = src >> (rs2 & 0x1F);
                            else if (f7 == 0x20) res = (uint32_t)((int32_t)src >> (rs2 & 0x1F));
                            else if (f7 == 0x24) res = (src >> (rs2 & 0x1F)) & 1;
                            else if (f7 == 0x14 && rs2 == 7) {
                                res = 0;
                                if (src & 0x000000FFu) res |= 0x000000FFu;
                                if (src & 0x0000FF00u) res |= 0x0000FF00u;
                                if (src & 0x00FF0000u) res |= 0x00FF0000u;
                                if (src & 0xFF000000u) res |= 0xFF000000u;
                            } else if (f7 == 0x30) {
                                uint32_t sh = rs2 & 0x1F;
                                res = sh ? ((src >> sh) | (src << (32 - sh))) : src;
                            } else if (f7 == 0x34 && rs2 == 0x18) {
                                res = __builtin_bswap32(src);
                            } else ok = 0, res = 0;
                            break;
                        default: ok = 0; res = 0; break;
                        }
                        if (ok) { if (rd) cpu->x[rd] = res; fast_done = 1; cpu->pc = pc + 4; }
                    } else if (op == 0x33 && (f7 == 0 || f7 == 0x20)) { /* OP */
                        uint32_t a = cpu->x[rs1], b = cpu->x[rs2], res;
                        switch (f3) {
                        case 0: res = (f7 == 0x20) ? a - b : a + b; break;
                        case 1: res = a << (b & 0x1F); break;
                        case 2: res = ((int32_t)a < (int32_t)b) ? 1 : 0; break;
                        case 3: res = (a < b) ? 1 : 0; break;
                        case 4: res = a ^ b; break;
                        case 5: res = (f7 == 0x20) ? (uint32_t)((int32_t)a >> (b & 0x1F)) : (a >> (b & 0x1F)); break;
                        case 6: res = (f7 == 0x20) ? (a | ~b) : (a | b); break;
                        case 7: res = (f7 == 0x20) ? (a & ~b) : (a & b); break;
                        default: res = 0; break;
                        }
                        if (rd) cpu->x[rd] = res;
                        fast_done = 1; cpu->pc = pc + 4;
                    } else if (op == 0x33) { /* OP-EXT: Zba/Zbb/Zbs/M (mirrors step fast path) */
                        uint32_t a = cpu->x[rs1], b = cpu->x[rs2], res;
                        int ok = 1;
                        if (f7 == 0x10) {
                            if (f3 == 2) res = b + (a << 1);
                            else if (f3 == 4) res = b + (a << 2);
                            else if (f3 == 6) res = b + (a << 3);
                            else ok = 0, res = 0;
                        } else if (f7 == 0x05) {
                            if (f3 == 4) res = ((int32_t)a < (int32_t)b) ? a : b;
                            else if (f3 == 5) res = a < b ? a : b;
                            else if (f3 == 6) res = ((int32_t)a > (int32_t)b) ? a : b;
                            else if (f3 == 7) res = a > b ? a : b;
                            else ok = 0, res = 0;
                        } else if (f7 == 0x04) {
                            if (f3 == 4) res = (a & 0xFFFFu) | ((b & 0xFFFFu) << 16);
                            else if (f3 == 5 || f3 == 7) res = (a & 0xFFu) | ((b & 0xFFu) << 8);
                            else ok = 0, res = 0;
                        } else if (f7 == 0x24) {
                            uint32_t sh = b & 0x1F;
                            if (f3 == 1) res = a & ~(1u << sh);
                            else if (f3 == 5) res = (a >> sh) & 1;
                            else ok = 0, res = 0;
                        } else if (f7 == 0x14) {
                            if (f3 == 1) res = a | (1u << (b & 0x1F)); else ok = 0, res = 0;
                        } else if (f7 == 0x34) {
                            if (f3 == 1) res = a ^ (1u << (b & 0x1F)); else ok = 0, res = 0;
                        } else if (f7 == 0x01) {
                            switch (f3) {
                            case 0: res = a * b; break;
                            case 1: res = (uint32_t)(((int64_t)(int32_t)a * (int64_t)(int32_t)b) >> 32); break;
                            case 2: res = (uint32_t)(((int64_t)(int32_t)a * (uint64_t)b) >> 32); break;
                            case 3: res = (uint32_t)(((uint64_t)a * (uint64_t)b) >> 32); break;
                            case 4:
                                if (b == 0) res = 0xFFFFFFFF;
                                else if ((int32_t)a == INT32_MIN && (int32_t)b == -1) res = a;
                                else res = (uint32_t)((int32_t)a / (int32_t)b);
                                break;
                            case 5: res = (b == 0) ? 0xFFFFFFFF : a / b; break;
                            case 6:
                                if (b == 0) res = a;
                                else if ((int32_t)a == INT32_MIN && (int32_t)b == -1) res = 0;
                                else res = (uint32_t)((int32_t)a % (int32_t)b);
                                break;
                            case 7: res = (b == 0) ? a : a % b; break;
                            default: ok = 0; res = 0; break;
                            }
                        } else ok = 0, res = 0;
                        if (ok) { if (rd) cpu->x[rd] = res; fast_done = 1; cpu->pc = pc + 4; }
                    } else if (op == 0x63) { /* BRANCH */
                        uint32_t a = cpu->x[rs1], b = cpu->x[rs2];
                        int taken = 0; int ok = 1;
                        switch (f3) {
                        case 0: taken = (a == b); break;
                        case 1: taken = (a != b); break;
                        case 4: taken = ((int32_t)a < (int32_t)b); break;
                        case 5: taken = ((int32_t)a >= (int32_t)b); break;
                        case 6: taken = (a < b); break;
                        case 7: taken = (a >= b); break;
                        default: ok = 0; break;
                        }
                        if (ok) {
                            cpu->pc = taken ? pc + (uint32_t)rv_imm_b(ins) : pc + 4;
                            fast_done = 1;
                        }
                    } else if (op == 0x03) { /* LOAD */
                        uint32_t addr = cpu->x[rs1] + (uint32_t)rv_imm_i(ins);
                        int ok = 1; uint32_t val = 0;
                        switch (f3) {
                        case 0: val = (uint32_t)(int32_t)(int8_t)rv_read8(cpu, addr); break;
                        case 1: if (addr & 1) ok = 0; else val = (uint32_t)(int32_t)(int16_t)rv_read16(cpu, addr); break;
                        case 2: if (addr & 3) ok = 0; else val = rv_read32(cpu, addr); break;
                        case 4: val = rv_read8(cpu, addr); break;
                        case 5: if (addr & 1) ok = 0; else val = rv_read16(cpu, addr); break;
                        default: ok = 0; break;
                        }
                        if (ok) { if (rd) cpu->x[rd] = val; fast_done = 1; cpu->pc = pc + 4; }
                    } else if (op == 0x23) { /* STORE */
                        uint32_t addr = cpu->x[rs1] + (uint32_t)rv_imm_s(ins);
                        int ok = 1;
                        if (f3 == 0) rv_write8(cpu, addr, (uint8_t)cpu->x[rs2]);
                        else if (f3 == 1 && !(addr & 1)) rv_write16(cpu, addr, (uint16_t)cpu->x[rs2]);
                        else if (f3 == 2 && !(addr & 3)) rv_write32(cpu, addr, cpu->x[rs2]);
                        else ok = 0;
                        if (ok) { fast_done = 1; cpu->pc = pc + 4; }
                    } else if (op == 0x6F) { /* JAL */
                        int32_t tgt = (int32_t)(pc + rv_imm_j(ins));
                        if (!(tgt & 1)) {
                            if (rd) cpu->x[rd] = pc + 4;
                            cpu->pc = (uint32_t)tgt;
                            fast_done = 1;
                        }
                    } else if (op == 0x67 && f3 == 0) { /* JALR */
                        uint32_t tgt = (cpu->x[rs1] + (uint32_t)rv_imm_i(ins)) & ~1u;
                        if (rd) cpu->x[rd] = pc + 4;
                        cpu->pc = tgt;
                        fast_done = 1;
                    } else if (op == 0x0F) { /* FENCE / FENCE.I: NOP here */
                        fast_done = 1; cpu->pc = pc + 4;
                    } else if (op == 0x73 && f3 != 0) { /* CSR ops (mirror step fast path) */
                        uint16_t csr = (uint16_t)((ins >> 20) & 0xFFF);
                        uint32_t src = (f3 >= 5) ? rs1 : cpu->x[rs1];
                        if (csr >= CSR_MEIEA && csr <= CSR_MEIPRA)
                            cpu->meiea_index = ((f3 == 1 || f3 == 5) || src != 0)
                                               ? (src & (csr == CSR_MEIPRA ? 0x7F : 0x1F)) : 0;
                        uint32_t old_val = rv_csr_read(cpu, csr);
                        /* immediate forms: zimm is the rs1 field (bits 19:15) */
                        uint32_t new_val;
                        int do_write = 1;
                        switch (f3) {
                        case 1: new_val = src; break;
                        case 2: new_val = old_val | src; break;
                        case 3: new_val = old_val & ~src; break;
                        case 5: new_val = src; break;
                        case 6: new_val = old_val | src; break;
                        case 7: new_val = old_val & ~src; break;
                        default: do_write = 0; new_val = old_val; break;
                        }
                        if ((f3 == 2 || f3 == 3) && src == 0) do_write = 0;
                        if (f3 >= 5 && rs1 == 0) do_write = (f3 == 5);
                        if (do_write) rv_csr_write(cpu, csr, new_val);
                        if (rd) cpu->x[rd] = old_val;
                        fast_done = 1; cpu->pc = pc + 4;
                    }
                }
        }
        if (fast_done) {
            cpu->x[0] = 0;
            cpu->step_count++; cpu->cycle_count++; cpu->instret_count++;
            n++;
            continue;
        }
        int was_in_trap = cpu->in_trap;
        if (rv_cpu_step(cpu) != 0) break;
        n++;
        if (cpu->in_trap != was_in_trap) break; /* trap entered/exited */
    }
    return n;
}
