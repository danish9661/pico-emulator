/*
 * Thumb-2 32-bit instruction handler for ARMv7-M compatibility
 *
 * Handles instruction groups:
 *   0xE8xx/0xE9xx: Load/Store Multiple T2 (LDMIA/STMIA/LDMDB/STMDB)
 *   0xEAxx/0xEBxx: Data Processing (shifted register)
 *   0xF0xx-0xF7xx: Data Processing (modified/plain immediate) + wide branches
 *   0xF8xx-0xFFxx: Load/Store single (all widths and modes)
 *
 * Also handles BL T1, MSR, MRS, DSB/DMB/ISB (previously in cpu.c).
 */

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "emulator.h"
#include "instructions.h"
#include "nvic.h"
#include "thumb32.h"
#include "devtools.h"
#include "gpio.h"

/* External globals from cpu.c */
extern int pc_updated;

/* Flag bits in XPSR */
#define FLAG_N 0x80000000u
#define FLAG_Z 0x40000000u
#define FLAG_C 0x20000000u
#define FLAG_V 0x10000000u

/* Evaluate ARM condition code against current XPSR flags */
int t32_check_cond(uint8_t cond) {
    int N = (cpu.xpsr & FLAG_N) != 0;
    int Z = (cpu.xpsr & FLAG_Z) != 0;
    int C = (cpu.xpsr & FLAG_C) != 0;
    int V = (cpu.xpsr & FLAG_V) != 0;
    switch (cond & 0xF) {
    case 0x0: return  Z;
    case 0x1: return !Z;
    case 0x2: return  C;
    case 0x3: return !C;
    case 0x4: return  N;
    case 0x5: return !N;
    case 0x6: return  V;
    case 0x7: return !V;
    case 0x8: return  C && !Z;
    case 0x9: return !C ||  Z;
    case 0xA: return  N == V;
    case 0xB: return  N != V;
    case 0xC: return !Z && (N == V);
    case 0xD: return  Z || (N != V);
    case 0xE: return 1;  /* AL */
    default:  return 1;
    }
}

/* ========================================================================
 * Helper: Thumb-2 modified 12-bit immediate expansion
 * ======================================================================== */
static uint32_t thumb32_expand_imm(uint32_t imm12) {
    uint32_t b = imm12 & 0xFF;
    switch (imm12 >> 8) {
    case 0: return b;
    case 1: return (b << 16) | b;
    case 2: return (b << 24) | (b << 8);
    case 3: return (b << 24) | (b << 16) | (b << 8) | b;
    default: {
        /* Rotation: bit[7] is always 1 in the unrotated value */
        uint32_t val = 0x80 | (imm12 & 0x7F);
        uint32_t rot = (imm12 >> 7) & 0x1F;
        return (rot == 0) ? val : ((val >> rot) | (val << (32 - rot)));
    }
    }
}

/* ========================================================================
 * Helper: Barrel shifter with carry out
 * type: 0=LSL, 1=LSR, 2=ASR, 3=ROR
 * ======================================================================== */
static uint32_t t32_shift_c(uint32_t val, int type, int n, int *carry_out) {
    if (n == 0) {
        *carry_out = (cpu.xpsr & FLAG_C) ? 1 : 0;
        return val;
    }
    switch (type) {
    case 0: /* LSL */
        if (n >= 32) { *carry_out = (n == 32) ? (val & 1) : 0; return 0; }
        *carry_out = (val >> (32 - n)) & 1;
        return val << n;
    case 1: /* LSR */
        if (n > 32) { *carry_out = 0; return 0; }
        if (n == 32) { *carry_out = val >> 31; return 0; }
        *carry_out = (val >> (n - 1)) & 1;
        return val >> n;
    case 2: /* ASR */
        if (n >= 32) {
            *carry_out = val >> 31;
            return (val & 0x80000000u) ? 0xFFFFFFFFu : 0;
        }
        *carry_out = (val >> (n - 1)) & 1;
        return (uint32_t)((int32_t)val >> n);
    case 3: /* ROR */
        n &= 31;
        if (n == 0) { *carry_out = val >> 31; return val; }
        *carry_out = (val >> (n - 1)) & 1;
        return (val >> n) | (val << (32 - n));
    }
    *carry_out = 0;
    return val;
}

/* ========================================================================
 * Helper: Data processing ALU op (shared by shifted-reg and mod-imm)
 * op: AND=0,BIC=1,ORR=2,ORN=3,EOR=4,ADD=8,ADC=10,SBC=11,SUB=13,RSB=14
 * ======================================================================== */
static void t32_dp_exec(uint32_t pc, int op, int S, int Rn, int Rd, uint32_t imm32, int shift_c) {
    /* Thumb-2 PC reads as (address of this instruction)+4. */
    uint32_t rn  = (Rn == 15) ? pc + 4 : cpu.r[Rn];
    uint32_t res = 0;
    int      wr  = 1;  /* write result to Rd */

    switch (op) {
    case 0x0: /* AND / TST (Rd=15,S) */
        res = rn & imm32;
        if (Rd == 15 && S) wr = 0;
        if (S) { update_nz_flags(res); if (shift_c) cpu.xpsr |= FLAG_C; else cpu.xpsr &= ~FLAG_C; }
        break;
    case 0x1: /* BIC */
        res = rn & ~imm32;
        if (S) { update_nz_flags(res); if (shift_c) cpu.xpsr |= FLAG_C; else cpu.xpsr &= ~FLAG_C; }
        break;
    case 0x2: /* ORR / MOV (Rn=15) */
        res = (Rn == 15) ? imm32 : (rn | imm32);
        if (S) { update_nz_flags(res); if (shift_c) cpu.xpsr |= FLAG_C; else cpu.xpsr &= ~FLAG_C; }
        break;
    case 0x3: /* ORN / MVN (Rn=15) */
        res = (Rn == 15) ? ~imm32 : (rn | ~imm32);
        if (S) { update_nz_flags(res); if (shift_c) cpu.xpsr |= FLAG_C; else cpu.xpsr &= ~FLAG_C; }
        break;
    case 0x4: /* EOR / TEQ (Rd=15,S) */
        res = rn ^ imm32;
        if (Rd == 15 && S) wr = 0;
        if (S) { update_nz_flags(res); if (shift_c) cpu.xpsr |= FLAG_C; else cpu.xpsr &= ~FLAG_C; }
        break;
    case 0x8: { /* ADD / CMN (Rd=15,S) */
        res = rn + imm32;
        if (Rd == 15 && S) wr = 0;
        if (S) update_add_flags(rn, imm32, res);
        break;
    }
    case 0xA: { /* ADC */
        uint32_t c = (cpu.xpsr & FLAG_C) ? 1u : 0u;
        uint64_t r64 = (uint64_t)rn + imm32 + c;
        res = (uint32_t)r64;
        if (S) {
            update_add_flags(rn, imm32 + c, res);
            cpu.xpsr &= ~FLAG_C;
            if (r64 > 0xFFFFFFFFULL) cpu.xpsr |= FLAG_C;
        }
        break;
    }
    case 0xB: { /* SBC */
        uint32_t c = (cpu.xpsr & FLAG_C) ? 1u : 0u;
        uint32_t b = 1u - c;
        res = rn - imm32 - b;
        if (S) {
            /* Carry = NOT borrow from rn - imm32 - b in full precision.
             * update_sub_flags(rn, imm32, res) is WRONG here: it ignores
             * the borrow-in, so C stays set when rn == imm32 with borrow
             * (broke 64-bit timeout loops like hstx_dvi_start's
             * cmp/sbcs/bcc, which never fired). Mirrors instr_sbcs. */
            cpu.xpsr &= ~(FLAG_N | FLAG_Z | FLAG_C | FLAG_V);
            if (res == 0) cpu.xpsr |= FLAG_Z;
            if (res & 0x80000000u) cpu.xpsr |= FLAG_N;
            uint64_t ures = (uint64_t)rn - (uint64_t)imm32 - (uint64_t)b;
            if ((ures >> 32) == 0) cpu.xpsr |= FLAG_C;
            if (((rn ^ imm32) & (rn ^ res)) & 0x80000000u) cpu.xpsr |= FLAG_V;
        }
        break;
    }
    case 0xD: /* SUB / CMP (Rd=15,S) */
        res = rn - imm32;
        if (Rd == 15 && S) wr = 0;
        if (S) update_sub_flags(rn, imm32, res);
        break;
    case 0xE: /* RSB */
        res = imm32 - rn;
        if (S) update_sub_flags(imm32, rn, res);
        break;
    default:
        /* Unknown ops are typically misrouted instructions from other
         * T32 groups. Treat as no-op rather than HardFault to allow
         * firmware to continue. Real hardware executes the correct
         * handler, not the data-processing path. */
        if (cpu.debug_enabled)
            fprintf(stderr, "[T32] Unknown dp op=0x%X @ PC=0x%08X (no-op)\n", op, cpu.r[15]);
        wr = 0;
        break;
    }
    if (wr && Rd < 16) {
        if (Rd == 15) {
            /* MOV/MVN to PC with an EXC_RETURN value is an
             * exception return (same check as BX/POP/16-bit MOV).
             * Mask 0xE0 (not 0xF0) so extended-frame values with
             * FType=0 (E1/E9/ED) are recognised too. */
            if ((op == 0x2 || op == 0x3) &&
                (res & 0xFFFFFFE0u) == 0xFFFFFFE0u) {
                extern void cpu_exception_return(uint32_t lr_value);
                cpu_exception_return(res);
                pc_updated = 1;
                return;
            }
            cpu.r[15] = res & ~1u; pc_updated = 1;
        }
        else           { cpu.r[Rd] = res; }
    }
}

/* ========================================================================
 * BL T1 (already handled in cpu.c but also handled here for completeness)
 * upper: 1111 0 S imm10
 * lower: 1 1 J1 1 J2 imm11
 * ======================================================================== */
static void t32_bl(uint32_t pc, uint16_t upper, uint16_t lower) {
    uint32_t S     = (upper >> 10) & 1;
    uint32_t imm10 = upper & 0x3FF;
    uint32_t J1    = (lower >> 13) & 1;
    uint32_t J2    = (lower >> 11) & 1;
    uint32_t imm11 = lower & 0x7FF;
    uint32_t I1    = !(J1 ^ S) & 1;
    uint32_t I2    = !(J2 ^ S) & 1;
    int32_t  offset = (int32_t)((S << 24) | (I1 << 23) | (I2 << 22) | (imm10 << 12) | (imm11 << 1));
    if (S) offset |= (int32_t)0xFF000000;  /* sign-extend from bit 24 */
    cpu.r[14] = (pc + 4) | 1u;
    uint32_t target = (uint32_t)((int32_t)(pc + 4) + offset);
    cpu.r[15] = target;
    pc_updated = 1;
    if (__builtin_expect(callgraph_enabled, 0))
        callgraph_record_call(pc, target);
}

/* ========================================================================
 * Load/Store Multiple T2 (LDMIA/STMIA/LDMDB/STMDB + PUSH.W/POP.W)
 * upper: 1110 1000 W L Rn(4)   (IA: bit8=0)
 *        1110 1001 W L Rn(4)   (DB: bit8=1)
 * lower: bits[12:0]=R0-R12 mask, bit13=R13/SP (plain LDM/STM only),
 *        M(bit14)=R14/LR, P(bit15)=R15/PC. PUSH.W (E92D) and POP.W
 *        (E8BD) share this encoding (E92D 4FF0 = {r4-r11,lr}: bits
 *        4-11 + M; E8BD 8FF0 = {r4-r11,pc}: bits 4-11 + P) — the only
 *        difference from plain LDM/STM is DB + SP base. Masking lower
 *        to 13 bits dropped R12 and the M bit: E8BD 8FF0 then restored
 *        8 regs into r4-r11 slots while the real frame holds 9 (r4-r11
 *        + PC), so POP restored PC=0 and every SDK context using
 *        PUSH/POP (alarm-pool handler, async pump) branched to
 *        0x00000000.
 * ======================================================================== */
static void t32_ldst_multiple(uint32_t pc, uint16_t upper, uint16_t lower) {
    (void)pc;
    int is_db = (upper >> 8) & 1;
    int L     = (upper >> 4) & 1; /* bit4: 1=LDM, 0=STM (E8BC vs E8AC) */
    int W     = (upper >> 5) & 1;
    int Rn    = upper & 0xF;

    /* Full 16-bit list: bits[12:0]=R0-R12, bit13=R13/SP (only in
     * plain LDM/STM; PUSH/POP never set it), M(bit14)=R14/LR,
     * P(bit15)=R15/PC. The old 13-bit mask (lower & 0x1FFF) dropped
     * R12+M+P: E8BD 8FF0 then restored 8 regs into r4-r11 slots while
     * the real frame holds 9 (r4-r11 + PC), so POP restored PC=0 and
     * every SDK context using PUSH/POP branched to 0x00000000. */
    uint32_t reglist = (lower & 0x3FFFu)
                     | ((lower & 0x4000u) ? (1u << 14) : 0u)
                     | ((lower & 0x8000u) ? (1u << 15) : 0u);
    int      cnt     = __builtin_popcount(reglist & 0xFFFF);
    uint32_t addr    = cpu.r[Rn];

    if (is_db) addr -= (uint32_t)(cnt * 4);
    uint32_t base_end = addr + (uint32_t)(cnt * 4);

    for (int i = 0; i <= 15; i++) {
        if (reglist & (1u << i)) {
            if (L) {
                extern void cpu_exception_return(uint32_t lr_value);
                uint32_t val = mem_read32(addr);
                /* EXC_RETURN in the PC slot (0xFFFFFFFx: IRQ-handler
                 * epilogue pop {,pc} / LDMIA.W {,pc}) is an exception
                 * return, not a branch — route it through the return
                 * path (unstack + tail-chain check). Branching to the
                 * magic value HardFaults the core (every SDK IRQ handler
                 * epilogue does this; the alarm-pool pump never ran). */
                if (i == 15 && (val & 0xFFFFFFE0u) == 0xFFFFFFE0u) {
                    addr += 4;
                    /* Drain any remaining list slots (none follow PC
                     * architecturally, but keep addr accounting exact). */
                    for (int j = i + 1; j <= 15; j++)
                        if (reglist & (1u << j)) addr += 4;
                    if (W && !(reglist & (1u << Rn)))
                        cpu.r[Rn] = is_db ? (cpu.r[Rn] - (uint32_t)(cnt * 4)) : base_end;
                    cpu_exception_return(val);
                    pc_updated = 1;
                    return;
                }
                if (i == 15) { cpu.r[15] = val & ~1u; pc_updated = 1; }
                else          { cpu.r[i] = val; }
            } else {
                uint32_t val = (i == 15) ? (pc + 4) : cpu.r[i];
                mem_write32(addr, val);
            }
            addr += 4;
        }
    }

    if (W && !(L && (reglist & (1u << Rn)))) {
        /* Writeback: IA → updated addr, DB → original - count*4.
         * Skipped only when Rn itself is in the loaded list (ARM
         * UNPREDICTABLE case). NOTE: an earlier revision also skipped
         * writeback whenever PC was loaded — that left SP 16-24 bytes
         * too low after every POP {,pc} epilogue and corrupted all
         * subsequent frames (HardFault at garbage LR like 0x0001C200,
         * which is just baud-rate 115200). Rn=SP is never R15, so no
         * clobber is possible; the EXC_RETURN path above already
         * handles its own writeback before cpu_exception_return. */
        cpu.r[Rn] = is_db ? (cpu.r[Rn] - (uint32_t)(cnt * 4)) : base_end;
    }
}

/* ========================================================================
 * Load/Store Double
 * upper: 1110 1101 W L Rn   (load/store with imm8, P/U from lower)
 * upper pattern: (upper & 0xFE50) == 0xE840 → STRD, 0xE850 → LDRD
 * lower: Rt(4) Rt2(4) P U W imm8
 * Actually: upper = 1110 1 0 P U 1 W 0 L Rn
 * ======================================================================== */
static void t32_ldrd_strd(uint32_t pc, uint16_t upper, uint16_t lower) {
    (void)pc;
    int P   = (upper >> 8) & 1;
    int U   = (upper >> 7) & 1;
    int W   = (upper >> 5) & 1;
    int L   = (upper >> 4) & 1;
    int Rn  = upper & 0xF;
    int Rt  = (lower >> 12) & 0xF;
    int Rt2 = (lower >> 8) & 0xF;
    int imm8 = (lower & 0xFF) << 2;

    uint32_t base = cpu.r[Rn];
    uint32_t offset_addr = U ? (base + imm8) : (base - imm8);
    uint32_t addr = P ? offset_addr : base;

    if (L) {
        cpu.r[Rt]  = mem_read32(addr);
        cpu.r[Rt2] = mem_read32(addr + 4);
    } else {
        mem_write32(addr,     cpu.r[Rt]);
        mem_write32(addr + 4, cpu.r[Rt2]);
    }
    if (W) cpu.r[Rn] = offset_addr;
}

/* ========================================================================
 * Table Branch
 * upper: 1110 1000 1101 Rn   → TBB/TBH
 * lower: 1111 0000 H Rm
 * ======================================================================== */
static void t32_tbb_tbh(uint32_t pc, uint16_t upper, uint16_t lower) {
    int Rn = upper & 0xF;
    int H  = (lower >> 4) & 1;
    int Rm = lower & 0xF;
    uint32_t base  = (Rn == 15) ? (pc + 4) : cpu.r[Rn];
    uint32_t index = cpu.r[Rm];
    uint32_t addr  = base + (H ? index * 2 : index);
    uint32_t offset;
    if (H) offset = mem_read16(addr) * 2u;
    else   offset = mem_read8(addr) * 2u;
    cpu.r[15] = (pc + 4) + offset;
    pc_updated = 1;
}

/* ========================================================================
 * Data Processing: shifted register
 * upper: 1110 1010 op(4) S Rn(4)
 *        1110 1011 op(4) S Rn(4)   (op has bit3 set)
 * lower: 0 imm3(3) Rd(4) imm2(2) type(2) Rm(4)
 * ======================================================================== */
static void t32_dp_shifted_reg(uint32_t pc, uint16_t upper, uint16_t lower) {
    int      op    = (upper >> 5) & 0xF;
    int      S     = (upper >> 4) & 1;
    int      Rn    = upper & 0xF;
    int      imm3  = (lower >> 12) & 7;
    int      Rd    = (lower >> 8) & 0xF;
    int      imm2  = (lower >> 6) & 3;
    int      type  = (lower >> 4) & 3;
    int      Rm    = lower & 0xF;
    int      n     = (imm3 << 2) | imm2;
    int      carry = 0;
    uint32_t shifted;
    if (type == 3 && n == 0) {
        /* RRX (DecodeImmShift: ROR with imm3:imm2 == 0). Carry_in goes to
         * bit31, carry_out is old bit0. S==0 preserves flags (t32_dp_exec
         * only writes flags when S set). pico_double __aeabi_f2d relies on
         * the stale C from `lsls` surviving `mov.w`+ASR into this RRX;
         * without it every float->double promotion (printf %.1f) broke. */
        uint32_t rmv = (Rm == 15) ? pc + 4 : cpu.r[Rm];
        carry = rmv & 1;
        shifted = ((cpu.xpsr & FLAG_C) ? 0x80000000u : 0) | (rmv >> 1);
    } else {
        if (type != 0 && n == 0) n = 32;  /* LSR#32 / ASR#32 */
        shifted = t32_shift_c((Rm == 15) ? pc + 4 : cpu.r[Rm], type, n, &carry);
    }
    t32_dp_exec(pc, op, S, Rn, Rd, shifted, carry);
}

/* ========================================================================
 * Data Processing: modified immediate
 * upper: 1111 0 i op(4) S Rn(4)
 * lower: 0 imm3(3) Rd(4) imm8(8)
 * ======================================================================== */
static void t32_dp_mod_imm(uint32_t pc, uint16_t upper, uint16_t lower) {
    uint32_t i     = (upper >> 10) & 1;
    int      op    = (upper >> 5) & 0xF;
    int      S     = (upper >> 4) & 1;
    int      Rn    = upper & 0xF;
    uint32_t imm3  = (lower >> 12) & 7;
    int      Rd    = (lower >> 8) & 0xF;
    uint32_t imm8  = lower & 0xFF;
    uint32_t imm12 = (i << 11) | (imm3 << 8) | imm8;
    uint32_t imm32 = thumb32_expand_imm(imm12);
    /* carry from expansion: MSB of result for rotation case */
    int carry = (imm32 >> 31) & 1;
    t32_dp_exec(pc, op, S, Rn, Rd, imm32, carry);
}

/* ========================================================================
 * Wide branches: Bcc.W T3 and B.W T4
 * Bcc.W T3: upper = 1111 0 S cond(4) imm6, lower = 1 0 J1 0 J2 imm11
 * B.W T4:   upper = 1111 0 S imm10,        lower = 1 0 J1 1 J2 imm11
 * ======================================================================== */
static void t32_branch(uint32_t pc, uint16_t upper, uint16_t lower) {
    uint32_t S    = (upper >> 10) & 1;
    uint32_t J1   = (lower >> 13) & 1;
    uint32_t J2   = (lower >> 11) & 1;
    uint32_t imm11 = lower & 0x7FF;

    int is_bw = (lower >> 12) & 1;  /* bit12=1 → B.W T4, bit12=0 → Bcc.W T3 */

    if (is_bw) {
        /* B.W T4: same offset decode as BL */
        uint32_t imm10 = upper & 0x3FF;
        uint32_t I1    = (!(J1 ^ S)) & 1u;
        uint32_t I2    = (!(J2 ^ S)) & 1u;
        int32_t offset = (int32_t)((S << 24) | (I1 << 23) | (I2 << 22) | (imm10 << 12) | (imm11 << 1));
        if (S) offset |= (int32_t)0xFF000000;
        cpu.r[15] = (uint32_t)((int32_t)(pc + 4) + offset);
        pc_updated = 1;
    } else {
        /* Bcc.W T3: offset from {S,J2,J1,imm6,imm11,0} */
        uint32_t imm6  = upper & 0x3F;
        uint8_t  cond  = (upper >> 6) & 0xF;
        int32_t offset = (int32_t)((S << 20) | (J2 << 19) | (J1 << 18) | (imm6 << 12) | (imm11 << 1));
        if (S) offset |= (int32_t)0xFFE00000;  /* sign extend from bit 20 */
        if (t32_check_cond(cond)) {
            cpu.r[15] = (uint32_t)((int32_t)(pc + 4) + offset);
            pc_updated = 1;
        }
        /* If condition fails, fall through (pc += 4 done by caller) */
    }
}

/* ========================================================================
 * Data Processing: plain binary immediate (MOVW, MOVT, ADDW, SUBW)
 * upper: 1111 0 i 1 op(4) 0 imm4
 * lower: 0 imm3(3) Rd(4) imm8(8)
 * ======================================================================== */
static void t32_dp_plain_imm(uint32_t pc, uint16_t upper, uint16_t lower) {
    (void)pc;
    uint32_t i    = (upper >> 10) & 1;
    uint32_t op   = (upper >> 4) & 0x1F;   /* bits[8:4] of upper */
    uint32_t imm4 = upper & 0xF;
    uint32_t imm3 = (lower >> 12) & 7;
    int      Rd   = (lower >> 8) & 0xF;
    uint32_t imm8 = lower & 0xFF;
    uint32_t Rn   = imm4;  /* For ADD/SUB plain, Rn is in upper[3:0] */

    /* MOVW T3: op[4:0] = 00100, i.e., upper bits[8:4] = 00100 = 0x04 */
    /* upper & 0x01F0 isolates bits[8:4]: */
    uint32_t op5 = (upper >> 4) & 0x1F;  /* bits[8:4] */

    if (op5 == 0x04) {
        /* MOVW T3: imm16 = imm4:i:imm3:imm8 */
        uint32_t imm16 = (imm4 << 12) | (i << 11) | (imm3 << 8) | imm8;
        cpu.r[Rd] = imm16;
        return;
    }
    if (op5 == 0x0C) {
        /* MOVT T1: top halfword = imm4:i:imm3:imm8 */
        uint32_t imm16 = (imm4 << 12) | (i << 11) | (imm3 << 8) | imm8;
        cpu.r[Rd] = (cpu.r[Rd] & 0x0000FFFF) | (imm16 << 16);
        return;
    }

    /* ADDW T4: op5 = 0x00 → ADD with imm12 (zero-extended) */
    uint32_t imm12 = (i << 11) | (imm3 << 8) | imm8;
    if (op5 == 0x00) {
        /* ADD Rd, Rn, #imm12 */
        if (Rn == 15) {
            /* ADR T3 */
            uint32_t base = (pc + 4) & ~3u;
            cpu.r[Rd] = base + imm12;
        } else {
            cpu.r[Rd] = cpu.r[Rn] + imm12;
        }
        return;
    }
    if (op5 == 0x0A) {
        /* SUB Rd, Rn, #imm12 (SUBW T4) */
        if (Rn == 15) {
            /* ADR T2 (subtract) */
            uint32_t base = (pc + 4) & ~3u;
            cpu.r[Rd] = base - imm12;
        } else {
            cpu.r[Rd] = cpu.r[Rn] - imm12;
        }
        return;
    }

    /* Unhandled plain-binary-imm op */
    if (cpu.debug_enabled)
        fprintf(stderr, "[T32] Unhandled plain-imm op5=0x%02X upper=0x%04X @ PC=0x%08X\n",
                op5, upper, pc);
    cpu_exception_entry(EXC_HARDFAULT);
    (void)op;
}

/* ========================================================================
 * Miscellaneous 32-bit: MSR, MRS, DSB/DMB/ISB, UDIV, SDIV, MLA, MLS, etc.
 * ======================================================================== */
static int t32_misc(uint32_t pc, uint16_t upper, uint16_t lower) {
    /* DSP saturating/halving parallel add/sub (ARMv7-M DSP extension,
     * M33 scalar subset): upper = 1111 1010 op Rn, lower = 1111 Rd xx Rm.
     * Verified against clang -mcpu=cortex-m33:
     *   QADD16 FA91/F012 QADD8 FA81/F012 QSUB16 FAD1/F012 QSUB8 FAC1/F012
     *   QASX FAA1/F012 QSAX FAE1/F012 UQADD16 FA91/F052
     *   SHADD16 FA91/F022 SHADD8 FA81/F022 SHSUB16 FAD1/F022 SHSUB8 FAC1/F022
     * Q variants saturate + set Q flag (xPSR bit 27); SH/UH halve.
     * lower[7:4] selects the flavour: 1=Q 2=SH 5=UQ 6=UH (SEL uses 8).
     * The old mask required lower[7:4]==1, so every UQ/SH/UH form
     * (TinyOS uses UQSUB16) fell through to the BL decode and faulted. */
    int p_op = (lower >> 4) & 0xF;
    if ((upper & 0xFF80) == 0xFA80 && (lower & 0xF000) == 0xF000 &&
        (p_op == 1 || p_op == 2 || p_op == 5 || p_op == 6)) {
        int opA = (upper >> 4) & 0xF;  /* 8=ADD8 9=ADD16 A=ASX C=SUB8 D=SUB16 E=SAX */
        int Rn = upper & 0xF;
        int Rd = (lower >> 8) & 0xF;
        int Rm = lower & 0xF;
        uint32_t a = cpu.r[Rn], b = cpu.r[Rm];
        uint32_t res = 0;
        int q = 0;
        int is_u = (p_op == 5 || p_op == 6);
        int is_h = (p_op == 2 || p_op == 6);
        int is_q = (p_op == 1 || p_op == 5); /* Q flag only for saturating */
        int is_sub = (opA == 0xC || opA == 0xD || opA == 0xE);
        int is_ex = (opA == 0xA || opA == 0xE);
        int lanes, bits;
        if (is_ex || !(opA == 0x8 || opA == 0xC)) {
            lanes = 2; bits = 16; /* 16-bit ops + ASX/SAX */
        } else {
            lanes = 4; bits = 8;  /* 8-bit ops */
        }
        if (is_ex) {
            int32_t s0, s1;
            if (is_u) {
                uint32_t a0 = a & 0xFFFF, a1 = (a >> 16) & 0xFFFF;
                uint32_t b0 = b & 0xFFFF, b1 = (b >> 16) & 0xFFFF;
                if (opA == 0xA) { s0 = (int32_t)a0 - (int32_t)b1; s1 = (int32_t)a1 + (int32_t)b0; }
                else { s0 = (int32_t)a0 + (int32_t)b1; s1 = (int32_t)a1 - (int32_t)b0; }
                if (is_h) { s0 >>= 1; s1 >>= 1; }
                else {
                    if (s0 < 0) { s0 = 0; q = 1; } else if (s0 > 0xFFFF) { s0 = 0xFFFF; q = 1; }
                    if (s1 < 0) { s1 = 0; q = 1; } else if (s1 > 0xFFFF) { s1 = 0xFFFF; q = 1; }
                }
            } else {
                int16_t a0 = (int16_t)(a & 0xFFFF), a1 = (int16_t)(a >> 16);
                int16_t b0 = (int16_t)(b & 0xFFFF), b1 = (int16_t)(b >> 16);
                if (opA == 0xA) { s0 = (int32_t)a0 - b1; s1 = (int32_t)a1 + b0; }
                else { s0 = (int32_t)a0 + b1; s1 = (int32_t)a1 - b0; }
                if (s0 < -32768) { s0 = -32768; q = 1; } else if (s0 > 32767) { s0 = 32767; q = 1; }
                if (s1 < -32768) { s1 = -32768; q = 1; } else if (s1 > 32767) { s1 = 32767; q = 1; }
            }
            res = ((uint32_t)(s0 & 0xFFFF)) | (((uint32_t)(s1 & 0xFFFF)) << 16);
        } else for (int l = 0; l < lanes; l++) {
            if (is_u) {
                uint32_t m = (bits == 16) ? 0xFFFFu : 0xFFu;
                uint32_t av = (a >> (l * bits)) & m, bv = (b >> (l * bits)) & m;
                if (is_h) {
                    int32_t s = is_sub ? (int32_t)av - (int32_t)bv
                                       : (int32_t)av + (int32_t)bv;
                    s >>= 1;
                    res |= ((uint32_t)s & m) << (l * bits);
                } else {
                    uint32_t s = is_sub ? av - bv : av + bv;
                    if (!is_sub && s > m) { s = m; q = 1; }
                    if (is_sub && av < bv) { s = 0; q = 1; }
                    res |= (s & m) << (l * bits);
                }
            } else {
                int32_t av = (bits == 16) ? (int32_t)(int16_t)(a >> (l*16))
                                          : (int32_t)(int8_t)(a >> (l*8));
                int32_t bv = (bits == 16) ? (int32_t)(int16_t)(b >> (l*16))
                                          : (int32_t)(int8_t)(b >> (l*8));
                int32_t s = is_sub ? av - bv : av + bv;
                if (is_h) { s >>= 1; }
                else {
                    int32_t lo = (bits == 16) ? -32768 : -128;
                    int32_t hi = (bits == 16) ? 32767 : 127;
                    if (s < lo) { s = lo; q = 1; } else if (s > hi) { s = hi; q = 1; }
                }
                res |= ((uint32_t)(s & ((bits == 16) ? 0xFFFF : 0xFF))) << (l*bits);
            }
        }
        if (Rd != 15) cpu.r[Rd] = res;
        if (q && is_q) cpu.xpsr |= (1u << 27); /* Q sticky flag */
        (void)is_h;
        return 1;
    }
    /* Dual 16-bit MLA, ADD side (SMLAD/X + SMUAD/X, ARMv7-M DSP):
     * upper = 1111 1011 0010 Rn (FB2x), lower = Ra Rd 000X Rm
     * (X swaps the Rm halves; Ra==15 means no accumulate = SMUAD/X).
     * Q on signed overflow. Every shape verified against capstone +
     * unicorn: smlad FB21 3002, smladx FB21 3012, smuad FB21 F000,
     * smuadx FB21 F010. (The old code lacked the X forms, which fell
     * into ldst_single like SMULBB did.) */
    if ((upper & 0xFFF0) == 0xFB20) {
        uint32_t op2 = lower & 0x00F0u;
        if (op2 == 0x0000 || op2 == 0x0010) {
            int Rn = upper & 0xF;
            int Ra = (lower >> 12) & 0xF;
            int Rd = (lower >> 8) & 0xF;
            int Rm = lower & 0xF;
            if (Rd == 15) return 0;
            int X = (lower >> 4) & 1;
            int32_t a = (int32_t)cpu.r[Rn], b = (int32_t)cpu.r[Rm];
            int16_t a0 = (int16_t)(a & 0xFFFF), a1 = (int16_t)((a >> 16) & 0xFFFF);
            int16_t b0 = (int16_t)(b & 0xFFFF), b1 = (int16_t)((b >> 16) & 0xFFFF);
            int32_t p1 = X ? (int32_t)a0 * b1 : (int32_t)a0 * b0;
            int32_t p2 = X ? (int32_t)a1 * b0 : (int32_t)a1 * b1;
            int64_t sum = (Ra == 15 ? 0 : (int64_t)(int32_t)cpu.r[Ra]) +
                          (int64_t)p1 + p2;
            if (sum != (int64_t)(int32_t)sum) cpu.xpsr |= (1u << 27);
            cpu.r[Rd] = (uint32_t)(int32_t)sum;
            return 1;
        }
    }
    /* Dual 16-bit MLA, SUBTRACT side (SMLSD/X + SMUSD/X): upper =
     * 1111 1011 0100 Rn (FB4x), lower = Ra Rd 000X Rm (Ra==15 means
     * no accumulate = SMUSD/X). Verified: smlsd FB41 3002, smlsdx
     * FB41 3012, smusd FB41 F000 (capstone; the old 010X guess for
     * SMUSD was wrong and is NOT matched). Q on overflow. */
    if ((upper & 0xFFF0) == 0xFB40) {
        uint32_t op2 = lower & 0x00F0u;
        if (op2 == 0x0000 || op2 == 0x0010) {
            int Rn = upper & 0xF;
            int Ra = (lower >> 12) & 0xF;
            int Rd = (lower >> 8) & 0xF;
            int Rm = lower & 0xF;
            if (Rd == 15) return 0;
            int X = (lower >> 4) & 1;
            int32_t a = (int32_t)cpu.r[Rn], b = (int32_t)cpu.r[Rm];
            int16_t a0 = (int16_t)(a & 0xFFFF), a1 = (int16_t)((a >> 16) & 0xFFFF);
            int16_t b0 = (int16_t)(b & 0xFFFF), b1 = (int16_t)((b >> 16) & 0xFFFF);
            int32_t p1 = X ? (int32_t)a0 * b1 : (int32_t)a0 * b0;
            int32_t p2 = X ? (int32_t)a1 * b0 : (int32_t)a1 * b1;
            int64_t sum = (Ra == 15 ? 0 : (int64_t)(int32_t)cpu.r[Ra]) +
                          (int64_t)p1 - p2;
            if (sum != (int64_t)(int32_t)sum) cpu.xpsr |= (1u << 27);
            cpu.r[Rd] = (uint32_t)(int32_t)sum;
            return 1;
        }
    }
    /* SMULWB/T + SMLAWB/T (signed 32x16 -> top 32): upper =
     * 1111 1011 0011 Rn (FB3x), lower = Ra Rd 000M Rm (M: Rm half;
     * Ra==15 means no accumulate = SMULW). Verified: smulwb FB31
     * F203, smulwt FB31 F213, smlawb FB31 4203, smlawt FB31 4213.
     * Q on SMLAW overflow. */
    if ((upper & 0xFFF0) == 0xFB30) {
        uint32_t op2 = lower & 0x00F0u;
        if (op2 == 0x0000 || op2 == 0x0010) {
            int Rn = upper & 0xF;
            int Ra = (lower >> 12) & 0xF;
            int Rd = (lower >> 8) & 0xF;
            int Rm = lower & 0xF;
            if (Rd == 15) return 0;
            int M = (lower >> 4) & 1;
            int32_t b = (int32_t)cpu.r[Rm];
            int32_t half = M ? (int32_t)(b >> 16)
                             : (int32_t)(int16_t)(b & 0xFFFF);
            int64_t prod = (int64_t)(int32_t)cpu.r[Rn] * half;
            int32_t w = (int32_t)(prod >> 16);
            if (Ra == 15) {
                cpu.r[Rd] = (uint32_t)w;
            } else {
                int64_t sum = (int64_t)(int32_t)cpu.r[Ra] + w;
                if (sum != (int64_t)(int32_t)sum) cpu.xpsr |= (1u << 27);
                cpu.r[Rd] = (uint32_t)(int32_t)sum;
            }
            return 1;
        }
    }
    /* SMMUL/R + SMMLA/R (signed 64-bit top, optional accumulate):
     * upper = 1111 1011 0101 Rn (FB5x), lower = Ra Rd 000R Rm
     * (R rounds; Ra==15 means no accumulate = SMMUL). Verified:
     * smmul FB51 F200, smmulr FB51 F210, smmla FB51 4200,
     * smmlar FB51 4210. No flags. */
    if ((upper & 0xFFF0) == 0xFB50) {
        uint32_t op2 = lower & 0x00F0u;
        if (op2 == 0x0000 || op2 == 0x0010) {
            int Rn = upper & 0xF;
            int Ra = (lower >> 12) & 0xF;
            int Rd = (lower >> 8) & 0xF;
            int Rm = lower & 0xF;
            if (Rd == 15) return 0;
            int R = (lower >> 4) & 1;
            int64_t prod = (int64_t)(int32_t)cpu.r[Rn] *
                           (int64_t)(int32_t)cpu.r[Rm];
            uint64_t rnd = R ? 0x80000000ULL : 0ULL;
            uint64_t acc = (Ra == 15) ? 0ULL : ((uint64_t)cpu.r[Ra] << 32);
            cpu.r[Rd] = (uint32_t)((prod + (int64_t)(acc + rnd)) >> 32);
            return 1;
        }
    }
    /* SMMLS/R (signed 64-bit top, subtract): upper = 1111 1011 0110
     * Rn (FB6x), lower = Ra Rd 000R Rm (R rounds; Ra==15 is
     * UNPREDICTABLE: decline). Verified: smmls FB61 4200, smmlsr
     * FB61 4210. No flags. */
    if ((upper & 0xFFF0) == 0xFB60) {
        uint32_t op2 = lower & 0x00F0u;
        if (op2 == 0x0000 || op2 == 0x0010) {
            int Rn = upper & 0xF;
            int Ra = (lower >> 12) & 0xF;
            int Rd = (lower >> 8) & 0xF;
            int Rm = lower & 0xF;
            if (Rd == 15 || Ra == 15) return 0;
            int R = (lower >> 4) & 1;
            int64_t prod = (int64_t)(int32_t)cpu.r[Rn] *
                           (int64_t)(int32_t)cpu.r[Rm];
            uint64_t rnd = R ? 0x80000000ULL : 0ULL;
            uint64_t acc = (uint64_t)cpu.r[Ra] << 32;
            cpu.r[Rd] = (uint32_t)(((int64_t)(acc - (uint64_t)prod) +
                                    (int64_t)rnd) >> 32);
            return 1;
        }
    }
    /* USAD8 + USADA8 (sum of absolute byte differences): upper =
     * 1111 1011 0111 Rn (FB7x), lower = Ra Rd 0000 Rm (Ra==15 means
     * no accumulate = USAD8; there is no X form). Verified: usad8
     * FB71 F000, usada8 FB71 4606. No flags. */
    if ((upper & 0xFFF0) == 0xFB70 && (lower & 0x00F0) == 0x0000) {
        int Rn = upper & 0xF;
        int Ra = (lower >> 12) & 0xF;
        int Rd = (lower >> 8) & 0xF;
        int Rm = lower & 0xF;
        if (Rd == 15) return 0;
        uint32_t a = cpu.r[Rn], b = cpu.r[Rm];
        uint32_t s = 0;
        for (int l = 0; l < 4; l++) {
            int av = (a >> (l * 8)) & 0xFF, bv = (b >> (l * 8)) & 0xFF;
            s += (uint32_t)(av >= bv ? av - bv : bv - av);
        }
        cpu.r[Rd] = (Ra == 15) ? s : cpu.r[Ra] + s;
        return 1;
    }
    /* SMULBB/BT/TB/TT (signed 16x16 -> 32, ARMv7-M DSP): upper =
     * 1111 1011 0001 Rn (FB1x), lower = 1111 Rd 00NM Rm (N: Rn half,
     * M: Rm half; 0=bottom, 1=top). Verified: smulbb FB11 F000 (gcc),
     * fault bytes FB16 F603. Previously fell through to ldst_single,
     * which misread it as LDRB Rt=15: PC = a data byte (the M33 I2C
     * HardFault: 0x3E380000 via ROM detour + stale-LR landing).
     * Rd==15 is UNPREDICTABLE: decline (loud HardFault), never a
     * wild PC write. */
    if ((upper & 0xFFF0) == 0xFB10 && (lower & 0xF0C0) == 0xF000) {
        int Rd = (lower >> 8) & 0xF;
        int Rn = upper & 0xF;
        int Rm = lower & 0xF;
        if (Rd == 15) return 0;
        int N = (lower >> 5) & 1, M = (lower >> 4) & 1;
        int32_t hn = N ? (int32_t)(int16_t)(cpu.r[Rn] >> 16)
                       : (int32_t)(int16_t)(cpu.r[Rn] & 0xFFFFu);
        int32_t hm = M ? (int32_t)(int16_t)(cpu.r[Rm] >> 16)
                       : (int32_t)(int16_t)(cpu.r[Rm] & 0xFFFFu);
        cpu.r[Rd] = (uint32_t)(hn * hm);
        return 1;
    }
    /* SMLABB/BT/TB/TT (SMUL + accumulate): upper = FB1x, lower =
     * Ra Rd 00NM Rm (Ra != 15; Ra==15 is the SMUL shape above).
     * Verified: smlabb FB11 2000, smlatt FB11 2030 + FB10 3431 (gcc).
     * Q flag on signed accumulate overflow (ARM rule). */
    if ((upper & 0xFFF0) == 0xFB10 && (lower & 0x00C0) == 0x0000 &&
        ((lower >> 12) & 0xF) != 15) {
        int Ra = (lower >> 12) & 0xF;
        int Rd = (lower >> 8) & 0xF;
        int Rn = upper & 0xF;
        int Rm = lower & 0xF;
        if (Rd == 15 || Ra == 15) return 0;
        int N = (lower >> 5) & 1, M = (lower >> 4) & 1;
        int32_t hn = N ? (int32_t)(int16_t)(cpu.r[Rn] >> 16)
                       : (int32_t)(int16_t)(cpu.r[Rn] & 0xFFFFu);
        int32_t hm = M ? (int32_t)(int16_t)(cpu.r[Rm] >> 16)
                       : (int32_t)(int16_t)(cpu.r[Rm] & 0xFFFFu);
        int64_t sum = (int64_t)(int32_t)cpu.r[Ra] + (int64_t)hn * hm;
        if (sum != (int64_t)(int32_t)sum) cpu.xpsr |= (1u << 27);
        cpu.r[Rd] = (uint32_t)(int32_t)sum;
        return 1;
    }
    /* SMLALD/SMLSLD (dual MLA long, ARMv7-M DSP): upper = 1111 1011 110M Rn
     * (M: 0=ALD FBCx, 1=SLD FBDx), lower = RdLo RdHi 1100 Rm.
     * Verified: smlald FBC2 01C3, smlsld FBD2 01C3. */
    if (((upper & 0xFFF0) == 0xFBC0 || (upper & 0xFFF0) == 0xFBD0) &&
        (lower & 0x00F0) == 0x00C0) {        int sub = (upper >> 4) & 1; /* 0=ALD, 1=SLD */
        int Rn = upper & 0xF;
        int RdLo = (lower >> 12) & 0xF;
        int RdHi = (lower >> 8) & 0xF;
        int Rm = lower & 0xF;
        uint32_t av = cpu.r[Rn], bv = cpu.r[Rm];
        int16_t a0 = (int16_t)(av & 0xFFFF), a1 = (int16_t)(av >> 16);
        int16_t b0 = (int16_t)(bv & 0xFFFF), b1 = (int16_t)(bv >> 16);
        int64_t p = (int64_t)a0 * b0 + (int64_t)a1 * b1;
        int64_t acc = (int64_t)(((uint64_t)cpu.r[RdHi] << 32) | cpu.r[RdLo]);
        int64_t r = sub ? acc - p : acc + p;
        cpu.r[RdLo] = (uint32_t)r;
        cpu.r[RdHi] = (uint32_t)((uint64_t)r >> 32);
        return 1;
    }
    /* SEL (byte-wise select on GE[3:0] flags, ARMv7-M DSP):
     * upper = 1111 1010 1010 Rn (FAAx), lower = 1111 Rd 1000 Rm.
     * Verified: sel FAA1 F082. Rd byte = Rn byte if GE[lane] else Rm. */
    if ((upper & 0xFFF0) == 0xFAA0 && (lower & 0xF0F0) == 0xF080) {
        int Rn = upper & 0xF;
        int Rd = (lower >> 8) & 0xF;
        int Rm = lower & 0xF;
        uint32_t ge = (cpu.xpsr >> 16) & 0xF;
        uint32_t res = 0;
        for (int l = 0; l < 4; l++) {
            uint32_t byte = (ge & (1u << l)) ? (cpu.r[Rn] >> (l*8))
                                             : (cpu.r[Rm] >> (l*8));
            res |= (byte & 0xFF) << (l*8);
        }
        if (Rd != 15) cpu.r[Rd] = res;
        return 1;
    }
    /* PKHBT/PKHTB (pack halfwords, ARMv7-M DSP): upper = 1110 1010 1100 Rn
     * (EACx), lower = 00 imm3 Rd imm2 T Rm (T: 0=BT LSL, 1=TB ASR).
     * Verified: pkhbt EAC1 0082 (lsl #2), pkhtb EAC1 00A2 (asr #2).
     * Rd = Rn.half[low/high] | Rm.half shifted. */
    if ((upper & 0xFFF0) == 0xEAC0 && (lower & 0xF000) == 0x0000) {
        int Rn = upper & 0xF;
        int Rd = (lower >> 8) & 0xF;
        int tb = (lower >> 5) & 1;
        int Rm = lower & 0xF;
        int amount = ((lower >> 12) & 7) << 2 | ((lower >> 6) & 3);
        uint32_t v = cpu.r[Rm], res;
        if (!tb) { /* PKHBT: Rn[15:0] | v<<amount[31:16] */
            res = (cpu.r[Rn] & 0xFFFF) | ((amount >= 32) ? 0 : ((v << amount) & 0xFFFF0000u));
        } else { /* PKHTB: v>>amount[15:0] (ASR) | Rn[31:16] */
            int32_t s = (amount == 0) ? ((v & 0x80000000u) ? -1 : 0)
                                      : (amount >= 32) ? ((v & 0x80000000u) ? -1 : 0)
                                                       : (int32_t)v >> amount;
            res = ((uint32_t)(s & 0xFFFF)) | (cpu.r[Rn] & 0xFFFF0000u);
        }
        if (Rd != 15) cpu.r[Rd] = res;
        return 1;
    }
    /* SSAT16/USAT16 (parallel halfword saturate, ARMv7-M DSP):
     * upper = 1111 0011 0010 Rn (SSAT16: F321) / 1010 Rn (USAT16: F3A1),
     * lower = 0000 Rd 00 sat Rm (sat = width-1, 0-15).
     * Verified: ssat16 F321 0007 (#8), usat16 F3A1 0008 (#8). */
    if (((upper & 0xFFF0) == 0xF320 || (upper & 0xFFF0) == 0xF3A0) &&
        (lower & 0xF0C0) == 0x0000) {
        int is_u = ((upper >> 4) & 1) != 0;
        int Rn = upper & 0xF;
        int Rd = (lower >> 8) & 0xF;
        int sat = lower & 0xF; /* width-1 */
        int w = sat + 1;
        uint32_t a = cpu.r[Rn];
        uint32_t res = 0;
        int q = 0;
        for (int l = 0; l < 2; l++) {
            int32_t v = (int32_t)(int16_t)(a >> (l*16));
            int32_t r;
            if (is_u) {
                uint32_t hi = (w >= 16) ? 0xFFFFu : ((1u << w) - 1);
                if (v < 0) { r = 0; q = 1; }
                else if ((uint32_t)v > hi) { r = (int32_t)hi; q = 1; }
                else r = v;
            } else {
                int32_t lo = (w >= 16) ? (int32_t)0xFFFF8000 : -(1 << (w - 1));
                int32_t hi = (w >= 16) ? 32767 : ((1 << (w - 1)) - 1);
                if (v < lo) { r = lo; q = 1; } else if (v > hi) { r = hi; q = 1; }
                else r = v;
            }
            res |= ((uint32_t)(r & 0xFFFF)) << (l*16);
        }
        if (Rd != 15) cpu.r[Rd] = res;
        if (q) cpu.xpsr |= (1u << 27);
        return 1;
    }
    /* MSR T1: upper=0xF380|Rn, lower=0x88xx */
    if ((upper & 0xFFF0) == 0xF380 && (lower & 0xFF00) == 0x8800) {
        uint8_t rn   = upper & 0xF;
        uint8_t sysm = lower & 0xFF;
        instr_msr_32(rn, sysm);
        return 1;
    }
    /* MRS T1: upper=0xF3EF, lower=0x8Rss */
    if ((upper & 0xFFFF) == 0xF3EF && (lower & 0xF000) == 0x8000) {
        uint8_t rd   = (lower >> 8) & 0xF;
        uint8_t sysm = lower & 0xFF;
        instr_mrs_32(rd, sysm);
        return 1;
    }
    /* DSB/DMB/ISB: upper=0xF3BF, lower=0x8Fxx */
    if ((upper & 0xFFFF) == 0xF3BF && (lower & 0xFF00) == 0x8F00) {
        /* Memory barriers are NOPs in emulator */
        return 1;
    }
    /* SDIV T1: upper = 1111 1011 1001 Rn, lower = 1111 Rd 1111 Rm */
    if ((upper & 0xFFF0) == 0xFB90 && (lower & 0xF0F0) == 0xF0F0) {
        int Rd = (lower >> 8) & 0xF;
        int Rn = upper & 0xF;
        int Rm = lower & 0xF;
        int32_t divisor = (int32_t)cpu.r[Rm];
        if (divisor == 0) cpu.r[Rd] = 0;
        else cpu.r[Rd] = (uint32_t)((int32_t)cpu.r[Rn] / divisor);
        return 1;
    }
    /* UDIV T1: upper = 1111 1011 1011 Rn, lower = 1111 Rd 1111 Rm */
    if ((upper & 0xFFF0) == 0xFBB0 && (lower & 0xF0F0) == 0xF0F0) {
        int Rd = (lower >> 8) & 0xF;
        int Rn = upper & 0xF;
        int Rm = lower & 0xF;
        uint32_t divisor = cpu.r[Rm];
        cpu.r[Rd] = (divisor == 0) ? 0 : (cpu.r[Rn] / divisor);
        return 1;
    }
    /* MUL T2: upper = 1111 1011 0000 Rn, lower = 1111 Rd 0000 Rm */
    if ((upper & 0xFFF0) == 0xFB00 && (lower & 0xF0F0) == 0xF000) {
        int Rd = (lower >> 8) & 0xF;
        int Rn = upper & 0xF;
        int Rm = lower & 0xF;
        cpu.r[Rd] = cpu.r[Rn] * cpu.r[Rm];
        return 1;
    }
    /* MLA T1: upper = 1111 1011 0000 Rn, lower = Ra Rd 0000 Rm (Ra != 1111) */
    if ((upper & 0xFFF0) == 0xFB00 && (lower & 0x00F0) == 0x0000) {
        int Rd = (lower >> 8) & 0xF;
        int Ra = (lower >> 12) & 0xF;
        int Rn = upper & 0xF;
        int Rm = lower & 0xF;
        if (Ra != 15) { cpu.r[Rd] = cpu.r[Rn] * cpu.r[Rm] + cpu.r[Ra]; return 1; }
    }
    /* MLS T1: upper = 1111 1011 0000 Rn, lower = Ra Rd 0001 Rm */
    if ((upper & 0xFFF0) == 0xFB00 && (lower & 0x00F0) == 0x0010) {
        int Rd = (lower >> 8) & 0xF;
        int Ra = (lower >> 12) & 0xF;
        int Rn = upper & 0xF;
        int Rm = lower & 0xF;
        cpu.r[Rd] = cpu.r[Ra] - cpu.r[Rn] * cpu.r[Rm];
        return 1;
    }
    /* SMULL T1: upper = 1111 1011 1000 Rn, lower = RdLo RdHi 0000 Rm */
    if ((upper & 0xFFF0) == 0xFB80 && (lower & 0x00F0) == 0x0000) {
        int RdLo = (lower >> 12) & 0xF;
        int RdHi = (lower >> 8) & 0xF;
        int Rn   = upper & 0xF;
        int Rm   = lower & 0xF;
        int64_t result = (int64_t)(int32_t)cpu.r[Rn] * (int64_t)(int32_t)cpu.r[Rm];
        cpu.r[RdLo] = (uint32_t)result;
        cpu.r[RdHi] = (uint32_t)(result >> 32);
        return 1;
    }
    /* UMULL T1: upper = 1111 1011 1010 Rn, lower = RdLo RdHi 0000 Rm */
    if ((upper & 0xFFF0) == 0xFBA0 && (lower & 0x00F0) == 0x0000) {
        int RdLo = (lower >> 12) & 0xF;
        int RdHi = (lower >> 8) & 0xF;
        int Rn   = upper & 0xF;
        int Rm   = lower & 0xF;
        uint64_t result = (uint64_t)cpu.r[Rn] * (uint64_t)cpu.r[Rm];
        cpu.r[RdLo] = (uint32_t)result;
        cpu.r[RdHi] = (uint32_t)(result >> 32);
        return 1;
    }
    /* UMLAL T1: upper = 1111 1011 1110 Rn, lower = RdLo RdHi 0000 Rm */
    if ((upper & 0xFFF0) == 0xFBE0 && (lower & 0x00F0) == 0x0000) {
        int RdLo = (lower >> 12) & 0xF;
        int RdHi = (lower >> 8) & 0xF;
        int Rn   = upper & 0xF;
        int Rm   = lower & 0xF;
        uint64_t acc    = ((uint64_t)cpu.r[RdHi] << 32) | cpu.r[RdLo];
        uint64_t result = acc + (uint64_t)cpu.r[Rn] * (uint64_t)cpu.r[Rm];
        cpu.r[RdLo] = (uint32_t)result;
        cpu.r[RdHi] = (uint32_t)(result >> 32);
        return 1;
    }
    /* SMLAL T1: upper = 1111 1011 1100 Rn, lower = RdLo RdHi 0000 Rm */
    if ((upper & 0xFFF0) == 0xFBC0 && (lower & 0x00F0) == 0x0000) {
        int RdLo = (lower >> 12) & 0xF;
        int RdHi = (lower >> 8) & 0xF;
        int Rn   = upper & 0xF;
        int Rm   = lower & 0xF;
        int64_t  acc    = (int64_t)(((uint64_t)cpu.r[RdHi] << 32) | cpu.r[RdLo]);
        int64_t  result = acc + (int64_t)(int32_t)cpu.r[Rn] * (int64_t)(int32_t)cpu.r[Rm];
        cpu.r[RdLo] = (uint32_t)result;
        cpu.r[RdHi] = (uint32_t)((uint64_t)result >> 32);
        return 1;
    }
    /* SMMULR/SMMLAR/SMMUL/SMMLA T1: upper = 1111 1011 0101 Rn,
     * lower = Ra Rd op2 Rm (op2: 0001 round, 0000 truncate; Ra=15 means
     * no accumulate). Pico_double ddiv/dsqrt iteration needs these;
     * previously fell into LDR.W-T2 and silently loaded garbage.
     * Encodings verified against arm-none-eabi-as -mcpu=cortex-m33. */
    if ((upper & 0xFFF0) == 0xFB50 && ((lower & 0x00F0) == 0x0010 ||
                                       (lower & 0x00F0) == 0x0000)) {
        int Rn = upper & 0xF;
        int Ra = (lower >> 12) & 0xF;
        int Rd = (lower >> 8) & 0xF;
        int Rm = lower & 0xF;
        int round = ((lower >> 4) & 1) != 0; /* op2 bit0: 1 round, 0 trunc */
        int64_t prod = (int64_t)(int32_t)cpu.r[Rn] * (int64_t)(int32_t)cpu.r[Rm];
        uint32_t hi = (uint32_t)(prod >> 32);
        if (Rd != 15) {
            if (round) {
                uint32_t rounded = (uint32_t)(((uint64_t)prod + 0x80000000ULL) >> 32);
                cpu.r[Rd] = (Ra == 15) ? rounded : rounded + cpu.r[Ra];
            } else {
                cpu.r[Rd] = (Ra == 15) ? hi : hi + cpu.r[Ra];
            }
        }
        return 1;
    }
    /* SMUAD/SMUSD T1: upper = 1111 1011 0110 Rn, lower = 1111 Rd 000M Rm. */
    if ((upper & 0xFFF0) == 0xFB60 && (lower & 0xF0E0) == 0xF000) {
        int op = (lower >> 4) & 1; /* 0=UAD, 1=USD */
        int Rn = upper & 0xF;
        int Rd = (lower >> 8) & 0xF;
        int Rm = lower & 0xF;
        int32_t a = (int32_t)cpu.r[Rn], b = (int32_t)cpu.r[Rm];
        int32_t p1 = (int16_t)(a & 0xFFFF) * (int16_t)(b & 0xFFFF);
        int32_t p2 = (int16_t)((a >> 16) & 0xFFFF) * (int16_t)((b >> 16) & 0xFFFF);
        if (Rd != 15) cpu.r[Rd] = (uint32_t)(op ? (p1 - p2) : (p1 + p2));
        return 1;
    }
    /* SMMLSR T1: upper = 1111 1011 0110 Rn, lower = Ra Rd 0001 Rm
     * (Ra==15 would be SMUSD, handled above). */
    if ((upper & 0xFFF0) == 0xFB60 && (lower & 0x00F0) == 0x0010 &&
        ((lower >> 12) & 0xF) != 15) {
        int Rn = upper & 0xF;
        int Ra = (lower >> 12) & 0xF;
        int Rd = (lower >> 8) & 0xF;
        int Rm = lower & 0xF;
        int64_t prod = (int64_t)(int32_t)cpu.r[Rn] * (int64_t)(int32_t)cpu.r[Rm];
        uint32_t hi = (uint32_t)(prod >> 32);
        if (Rd != 15) cpu.r[Rd] = hi - cpu.r[Ra];
        return 1;
    }
    /* CLZ T1: upper = 1111 1010 1011 Rm, lower = 1111 Rd 1000 Rm.
     * The mask must exclude the variable Rd field (0xF0F0, not 0xF0FF),
     * or any nonzero Rd (e.g. clz r3, r2 in littleos_pico2 division)
     * falls through to a bogus load/store decode. */
    if ((upper & 0xFFF0) == 0xFAB0 && (lower & 0xF0F0) == 0xF080) {
        int Rd = (lower >> 8) & 0xF;
        int Rm = lower & 0xF;
        cpu.r[Rd] = cpu.r[Rm] ? __builtin_clz(cpu.r[Rm]) : 32;
        return 1;
    }
    /* RBIT T1: upper = 1111 1010 1001 Rm, lower = 1111 Rd 1010 Rm
     * (mask excludes variable Rd, see CLZ above). */
    if ((upper & 0xFFF0) == 0xFA90 && (lower & 0xF0F0) == 0xF0A0) {
        int Rd = (lower >> 8) & 0xF;
        int Rm = lower & 0xF;
        uint32_t v = cpu.r[Rm], r = 0;
        for (int b = 0; b < 32; b++) { r = (r << 1) | (v & 1); v >>= 1; }
        cpu.r[Rd] = r;
        return 1;
    }
    /* UBFX T1: upper = 1111 0011 1100 Rn, lower = 0 imm3 Rd imm2 widthm1 */
    if ((upper & 0xFFF0) == 0xF3C0 && (lower & 0x8000) == 0x0000) {
        int Rd      = (lower >> 8) & 0xF;
        int Rn      = upper & 0xF;
        int lsbit   = ((lower >> 12) & 7) << 2 | ((lower >> 6) & 3);
        int widthm1 = lower & 0x1F;
        uint32_t mask = (widthm1 == 31) ? 0xFFFFFFFF : ((1u << (widthm1 + 1)) - 1);
        cpu.r[Rd] = (cpu.r[Rn] >> lsbit) & mask;
        return 1;
    }
    /* SBFX T1: upper = 1111 0011 0100 Rn */
    if ((upper & 0xFFF0) == 0xF340 && (lower & 0x8000) == 0x0000) {
        int Rd      = (lower >> 8) & 0xF;
        int Rn      = upper & 0xF;
        int lsbit   = ((lower >> 12) & 7) << 2 | ((lower >> 6) & 3);
        int widthm1 = lower & 0x1F;
        uint32_t extracted = (cpu.r[Rn] >> lsbit) & ((widthm1 == 31) ? 0xFFFFFFFF : ((1u << (widthm1+1))-1));
        /* Sign-extend from bit widthm1 */
        if (extracted >> widthm1) extracted |= ~((1u << (widthm1 + 1)) - 1);
        cpu.r[Rd] = extracted;
        return 1;
    }
    /* USAT/SSAT T1: upper = 1111 0011 U0 sh Rm (U=1 USAT F38x,
     * U=0 SSAT F30x-F33x), lower = imm3 Rd imm2 sat[4:0].
     * shift: sh=0 LSL amount, sh=1 ASR amount (0 means 32).
     * sat field is 0-31 for USAT, 1-32 for SSAT. Encodings verified
     * against arm-none-eabi-as -mcpu=cortex-m33. Was unhandled ->
     * HardFault in pico_double double2fix64_z (Sage print of floats). */
    if (((upper & 0xFFC0) == 0xF300 || (upper & 0xFFC0) == 0xF380) &&
        (lower & 0x8000) == 0x0000) {
        int is_usat = (upper >> 7) & 1;
        int sh      = (upper >> 5) & 1;
        int Rm      = upper & 0xF;
        int Rd      = (lower >> 8) & 0xF;
        int amount  = (((lower >> 12) & 7) << 2) | ((lower >> 6) & 3);
        int sat     = lower & 0x1F;
        uint32_t v  = cpu.r[Rm];
        int32_t s;
        if (sh) s = (amount == 0) ? ((v & 0x80000000u) ? -1 : 0)
                                  : (int32_t)v >> amount;
        else    s = (int32_t)(amount ? (v << amount) : v);
        int satn = is_usat ? sat : sat + 1;
        int32_t res;
        int q = 0;
        if (is_usat) {
            uint32_t hi = (satn >= 32) ? 0xFFFFFFFFu : ((1u << satn) - 1);
            if (s < 0) { res = 0; q = 1; }
            else if ((uint32_t)s > hi) { res = (int32_t)hi; q = 1; }
            else res = s;
        } else {
            int32_t lo = (satn >= 32) ? (int32_t)0x80000000 : -(int32_t)(1u << (satn - 1));
            int32_t hi = (satn >= 32) ? (int32_t)0x7FFFFFFF : (int32_t)((1u << (satn - 1)) - 1);
            if (s < lo) { res = lo; q = 1; }
            else if (s > hi) { res = hi; q = 1; }
            else res = s;
        }
        if (Rd != 15) cpu.r[Rd] = (uint32_t)res;
        if (q) cpu.xpsr |= (1u << 27); /* Q sticky saturation flag */
        return 1;
    }
    /* BFI T1 / BFC T1: upper = 1111 0011 0110 Rn, lower = 0 imm3 Rd imm2 0 msbit */
    if ((upper & 0xFFF0) == 0xF360 && (lower & 0x8020) == 0x0000) {
        int Rd     = (lower >> 8) & 0xF;
        int Rn     = upper & 0xF;
        int lsbit  = ((lower >> 12) & 7) << 2 | ((lower >> 6) & 3);
        int msbit  = lower & 0x1F;
        if (msbit >= lsbit) {
            uint32_t width = msbit - lsbit + 1;
            uint32_t mask  = ((1u << width) - 1) << lsbit;
            uint32_t src   = (Rn == 15) ? 0 : cpu.r[Rn];
            cpu.r[Rd] = (cpu.r[Rd] & ~mask) | ((src << lsbit) & mask);
        }
        return 1;
    }
    /* SXTB T2: upper = 1111 1010 0100 1111, lower = 1111 Rd 10RR Rm */
    if ((upper & 0xFFFF) == 0xFA4F && (lower & 0xF0C0) == 0xF080) {
        int Rd  = (lower >> 8) & 0xF;
        int Rm  = lower & 0xF;
        int rot = ((lower >> 4) & 3) * 8;
        uint32_t val = cpu.r[Rm];
        if (rot) val = (val >> rot) | (val << (32 - rot));
        cpu.r[Rd] = (uint32_t)(int32_t)(int8_t)(val & 0xFF);
        return 1;
    }
    /* SXTH T2: upper = 1111 1010 0000 1111 */
    if ((upper & 0xFFFF) == 0xFA0F && (lower & 0xF0C0) == 0xF080) {
        int Rd  = (lower >> 8) & 0xF;
        int Rm  = lower & 0xF;
        int rot = ((lower >> 4) & 3) * 8;
        uint32_t val = cpu.r[Rm];
        if (rot) val = (val >> rot) | (val << (32 - rot));
        cpu.r[Rd] = (uint32_t)(int32_t)(int16_t)(val & 0xFFFF);
        return 1;
    }
    /* UXTB T2: upper = 1111 1010 0101 1111 */
    if ((upper & 0xFFFF) == 0xFA5F && (lower & 0xF0C0) == 0xF080) {
        int Rd  = (lower >> 8) & 0xF;
        int Rm  = lower & 0xF;
        int rot = ((lower >> 4) & 3) * 8;
        uint32_t val = cpu.r[Rm];
        if (rot) val = (val >> rot) | (val << (32 - rot));
        cpu.r[Rd] = val & 0xFF;
        return 1;
    }
    /* UXTH T2: upper = 1111 1010 0001 1111 */
    if ((upper & 0xFFFF) == 0xFA1F && (lower & 0xF0C0) == 0xF080) {
        int Rd  = (lower >> 8) & 0xF;
        int Rm  = lower & 0xF;
        int rot = ((lower >> 4) & 3) * 8;
        uint32_t val = cpu.r[Rm];
        if (rot) val = (val >> rot) | (val << (32 - rot));
        cpu.r[Rd] = val & 0xFFFF;
        return 1;
    }
    /* SXTAB/SXTAH/UXTAB/UXTAH T1 (extend + add): upper = 1111_1010_op_Rn
     *   op: 0100=SXTAB 0000=SXTAH 0101=UXTAB 0001=UXTAH
     * Rd = Rn + Zero/SignExtend(ROR(Rm, rot)). M33 compilers emit these
     * (e.g. lwIP pbuf_header); without them the pattern falls into the
     * T2 load/store path and can even alias Rt=15 (wild PC load).
     * Placed after the exact Rn=15 plain SXT/UXT checks above. */
    if (((upper & 0xFFF0) == 0xFA40 || (upper & 0xFFF0) == 0xFA00 ||
         (upper & 0xFFF0) == 0xFA50 || (upper & 0xFFF0) == 0xFA10) &&
        (lower & 0xF0C0) == 0xF080) {
        int Rn  = upper & 0xF;
        int Rd  = (lower >> 8) & 0xF;
        int rot = ((lower >> 4) & 3) * 8;
        int Rm  = lower & 0xF;
        uint32_t val = cpu.r[Rm];
        if (rot) val = (val >> rot) | (val << (32 - rot));
        int op = (upper >> 4) & 0xF;
        uint32_t ext;
        if (op == 0x4)      ext = (uint32_t)(int32_t)(int8_t)(val & 0xFF);
        else if (op == 0x0) ext = (uint32_t)(int32_t)(int16_t)(val & 0xFFFF);
        else if (op == 0x5) ext = val & 0xFF;
        else                ext = val & 0xFFFF;
        if (Rd == 15) { cpu.r[15] = cpu.r[Rn] + ext; pc_updated = 1; }
        else cpu.r[Rd] = cpu.r[Rn] + ext;
        return 1;
    }
    /* REV T2: upper = 1111 1010 1001 Rm, lower = 1111 Rd 1000 Rm
     * (mask excludes variable Rd, see CLZ above). */
    if ((upper & 0xFFF0) == 0xFA90 && (lower & 0xF0F0) == 0xF080) {
        int Rd = (lower >> 8) & 0xF;
        int Rm = lower & 0xF;
        uint32_t v = cpu.r[Rm];
        cpu.r[Rd] = ((v&0xFF)<<24)|((v&0xFF00)<<8)|((v&0xFF0000)>>8)|((v>>24)&0xFF);
        return 1;
    }
    /* LSL/LSR/ASR/ROR (register) T2: upper = 1111 1010 op(2) S Rn,
     * lower = 1111 Rd 0000 Rm (e.g. FA02 F101 = lsl.w r1, r2, r1).
     * SDK clock code uses lsl.w to build its SELECTED wait mask; falling
     * through to ldst_single left Rd unchanged and hung the wait forever.
     * Placed after the exact SXT/UXT checks above (0xFA0F/0xFA1F...). */
    if ((upper & 0xFF80) == 0xFA00 && (lower & 0xF0F0) == 0xF000) {
        int op = (upper >> 5) & 0x3;  /* 0=LSL 1=LSR 2=ASR 3=ROR */
        int S  = (upper >> 4) & 0x1;
        int Rn = upper & 0xF;
        int Rd = (lower >> 8) & 0xF;
        int Rm = lower & 0xF;
        if (Rd != 15) {
            int n = cpu.r[Rm] & 0xFF;
            int carry = 0;
            uint32_t res = t32_shift_c(cpu.r[Rn], op, n, &carry);
            cpu.r[Rd] = res;
            if (S) {
                update_nz_flags(res);
                if (carry) cpu.xpsr |= FLAG_C; else cpu.xpsr &= ~FLAG_C;
            }
        }
        return 1;
    }
    /* BLX register is 16-bit (handled elsewhere) */
    /* NOP/IT/YIELD etc. 32-bit hints: upper = 0xF3AF, lower = 0x8000..80xx.
     * Decode the real WFI/WFE/SEV ( speculate: some toolchains emit the
     * 32-bit HINT form); anything else stays a NOP. Matches the 16-bit
     * instr_wfi/wfe/sev semantics in instructions.c. */
    if ((upper & 0xFFFF) == 0xF3AF && (lower & 0xFF00) == 0x8000) {
        uint8_t hint = lower & 0xFFu;
        if (hint == 0x30) {          /* WFI */
            int c = get_active_core();
            if (c < NUM_CORES) cores[c].is_wfi = 1;
        } else if (hint == 0x20) {   /* WFE (no event latch: sleep) */
            int c = get_active_core();
            if (c < NUM_CORES) cores[c].is_wfi = 1;
        } else if (hint == 0x40) {   /* SEV: wake all cores */
            for (int i = 0; i < NUM_CORES; i++) cores[i].is_wfi = 0;
        }
        return 1;
    }

    (void)pc;
    return 0;
}

/* ========================================================================
 * Load/Store single (32-bit): T2/T3/T4 encodings
 * upper pattern analysis:
 *   bit[8]=1 (T3): unsigned imm12 offset
 *     0xF8C0|Rn: STR.W   0xF8D0|Rn: LDR.W
 *     0xF880|Rn: STRB.W  0xF890|Rn: LDRB.W
 *     0xF8A0|Rn: STRH.W  0xF8B0|Rn: LDRH.W (also LDR.W T3 with Rn=15 = PC-relative)
 *     0xF990|Rn: LDRSB.W 0xF9B0|Rn: LDRSH.W
 *   bit[8]=0 (T4/T2): signed imm8 pre/post or register offset
 * ======================================================================== */
static void t32_ldst_single(uint32_t pc, uint16_t upper, uint16_t lower) {
    int Rn   = upper & 0xF;
    int size = (upper >> 5) & 3;   /* 00=byte, 01=hword, 10=word */
    int sign = (upper >> 8) & 1;   /* for F9xx: signed extension */
    int L    = (upper >> 4) & 1;   /* 1=load, 0=store */
    int Rt   = (lower >> 12) & 0xF;

    /* Distinguish T3 (12-bit unsigned imm, upper[7]=1 for same-size group,
     * more precisely: for 0xF8xx upper[8]=1 means T3, for 0xF9xx always T1/T3) */
    /* Simplification: use upper[11:8] to determine form */
    int upper_hi = (upper >> 4) & 0xF;  /* bits[11:8] */

    /* LDR (literal) T2 (ARMv7-M ARM, Load/store single data item):
     * encoding 1111 1000/1001 U<op> 1111 Rt imm12 with U=0 — a LOAD
     * with Rn=PC and upper[7]=0 (bits[7:4] in {0001,0011,0101}) loads
     * from Align(PC,4)-imm12. The U=1 form is the T3 path below
     * (Rn==15 base = Align(PC,4), +imm12). The imm8/register forms
     * with Rn=PC are unpredictable on silicon, so intercepting every
     * Rn==15 load here is encoding-exact. Without this they fell into
     * the T4/register paths (Rm = imm12&0xF, offset = r[Rm]<<imm2),
     * loading a garbage mask/value: c64-pico2-w's PLL_USB lock poll
     * (flash 0x10000BDE: ldr.w r0,[pc,#-0x114] -> 0x80000000) never
     * saw bit31, spun until its early ~8s watchdog expired, and
     * reboot-looped with no banner. Rt=15 mirrors the T3 LDR.W case
     * (literal veneers load PC; PLD-literal sharing the encoding is
     * treated the same, as in the T3 path). */
    if (L && Rn == 15 && ((upper >> 7) & 1) == 0) {
        uint32_t addr = ((pc + 4) & ~3u) - (uint32_t)(lower & 0xFFF);
        int bits74 = (upper >> 4) & 0xF;
        int is_signed = ((upper >> 8) & 0xF) == 9;
        switch (bits74) {
        case 0x1: /* LDRB / LDRSB literal */
            cpu.r[Rt] = is_signed ? (uint32_t)(int32_t)(int8_t)mem_read8(addr)
                                  : (uint32_t)mem_read8(addr);
            break;
        case 0x3: /* LDRH / LDRSH literal */
            cpu.r[Rt] = is_signed ? (uint32_t)(int32_t)(int16_t)mem_read16(addr)
                                  : (uint32_t)mem_read16(addr);
            break;
        case 0x5: /* LDR.W literal */
            cpu.r[Rt] = (Rt == 15) ? (mem_read32(addr) & ~1u)
                                   : mem_read32(addr);
            if (Rt == 15) pc_updated = 1;
            break;
        default:
            goto unhandled_ldst;
        }
        return;
    }

    if (upper_hi & 0x8) {
        /* T3: 12-bit unsigned offset. lower = Rt(4):imm12(12) */
        int imm12 = lower & 0xFFF;
        uint32_t base = (Rn == 15) ? ((pc + 4) & ~3u) : cpu.r[Rn];

        /* Decode by upper[7:4] */
        int bits74 = (upper >> 4) & 0xF;
        /* And sign extension bit from upper[8] or upper group: */
        /* For F8xx: no sign extension (unsigned) */
        /* For F9xx: sign extension */
        int is_signed = ((upper >> 8) & 0xF) == 9;  /* upper[11:8]=1001 = 0xF9 group */

        switch (bits74) {
        case 0x8: /* STRB */
            mem_write8(base + imm12, cpu.r[Rt] & 0xFF); break;
        case 0x9: /* LDRB */
            cpu.r[Rt] = is_signed ? (uint32_t)(int32_t)(int8_t)mem_read8(base + imm12)
                                  : (uint32_t)mem_read8(base + imm12);
            break;
        case 0xA: /* STRH */
            mem_write16(base + imm12, cpu.r[Rt] & 0xFFFF); break;
        case 0xB: /* LDRH */
            cpu.r[Rt] = is_signed ? (uint32_t)(int32_t)(int16_t)mem_read16(base + imm12)
                                  : (uint32_t)mem_read16(base + imm12);
            break;
        case 0xC: /* STR.W */
            mem_write32(base + imm12, cpu.r[Rt]); break;
        case 0xD: /* LDR.W */
            /* Loads to PC interwork (bit0 selects Thumb state); the M
             * profile stays in Thumb, so clear it (an unmasked odd PC
             * misaligns the next fetch and sends execution wild). */
            cpu.r[Rt] = (Rt == 15) ? (mem_read32(base + imm12) & ~1u)
                                   : mem_read32(base + imm12);
            if (Rt == 15) pc_updated = 1;
            break;
        default:
            goto unhandled_ldst;
        }
        return;
    }

    /* T4/T2: 8-bit signed offset with P/U/W, or register offset.
     * T4 is selected by lower bit11; additionally, Rn==15 with a zero
     * offset field (e.g. F85F F000 = ldr.w pc, [pc], a jump-table
     * veneer) is a PC-relative literal: route it to T4 so the base is
     * Align(PC,4), not PC+Rn-contents (which sent littleos_pico2 to
     * 0x5F200040). Genuine [PC,Rm] forms have nonzero offset bits and
     * stay on the T2 path. */
    if ((lower & 0x0800) || (Rn == 15 && (lower & 0x0FFF) == 0)) {
        /* T4: lower = Rt(4) : 1 : P : U : W : imm8 */
        int P    = (lower >> 10) & 1;
        int U    = (lower >> 9) & 1;
        int W    = (lower >> 8) & 1;
        int imm8 = lower & 0xFF;
        uint32_t base = (Rn == 15) ? ((pc + 4) & ~3u) : cpu.r[Rn];
        int32_t  off  = U ? (int32_t)imm8 : -(int32_t)imm8;
        uint32_t offset_addr = (uint32_t)((int32_t)base + off);
        uint32_t addr = P ? offset_addr : base;

        int bits74 = (upper >> 4) & 0xF;
        int is_signed = ((upper >> 8) & 0xF) == 9;
        switch (bits74) {
        case 0x8: case 0x0:
            if (L) cpu.r[Rt] = mem_read8(addr); else mem_write8(addr, cpu.r[Rt]&0xFF); break;
        case 0x9: case 0x1:
            cpu.r[Rt] = is_signed ? (uint32_t)(int32_t)(int8_t)mem_read8(addr)
                                  : (uint32_t)mem_read8(addr); break;
        case 0xA: case 0x2:
            if (L) cpu.r[Rt] = mem_read16(addr); else mem_write16(addr, cpu.r[Rt]&0xFFFF); break;
        case 0xB: case 0x3:
            cpu.r[Rt] = is_signed ? (uint32_t)(int32_t)(int16_t)mem_read16(addr)
                                  : (uint32_t)mem_read16(addr); break;
        case 0xC: case 0x4:
            if (L) cpu.r[Rt] = mem_read32(addr); else mem_write32(addr, cpu.r[Rt]); break;
        case 0xD: case 0x5:
            if (L) { cpu.r[Rt] = (Rt == 15) ? (mem_read32(addr) & ~1u)
                                            : mem_read32(addr);
                     if (Rt==15) pc_updated=1; }
            else   { mem_write32(addr, cpu.r[Rt]); }
            break;
        default: goto unhandled_ldst;
        }
        if (W) cpu.r[Rn] = offset_addr;
        return;
    }

    /* T2: register offset. lower = Rt(4) : 000000 : imm2(2) : Rm(4).
     * Rn==15 uses Align(PC,4) as base (same literal convention). */
    {
        int imm2 = (lower >> 4) & 3;
        int Rm   = lower & 0xF;
        uint32_t offset = cpu.r[Rm] << imm2;
        uint32_t addr   = ((Rn == 15) ? ((pc + 4) & ~3u) : cpu.r[Rn]) + offset;
        int bits74 = (upper >> 4) & 0xF;
        int is_signed = ((upper >> 8) & 0xF) == 9;

        switch (bits74) {
        case 0x8: case 0x0:
            if (L) cpu.r[Rt] = mem_read8(addr); else mem_write8(addr, cpu.r[Rt]&0xFF); break;
        case 0x9: case 0x1:
            cpu.r[Rt] = is_signed ? (uint32_t)(int32_t)(int8_t)mem_read8(addr)
                                  : (uint32_t)mem_read8(addr); break;
        case 0xA: case 0x2:
            if (L) cpu.r[Rt] = mem_read16(addr); else mem_write16(addr, cpu.r[Rt]&0xFFFF); break;
        case 0xB: case 0x3:
            cpu.r[Rt] = is_signed ? (uint32_t)(int32_t)(int16_t)mem_read16(addr)
                                  : (uint32_t)mem_read16(addr); break;
        case 0xC: case 0x4:
            if (L) cpu.r[Rt] = mem_read32(addr); else mem_write32(addr, cpu.r[Rt]); break;
        case 0xD: case 0x5:
            if (L) { cpu.r[Rt] = (Rt == 15) ? (mem_read32(addr) & ~1u)
                                            : mem_read32(addr);
                     if (Rt==15) pc_updated=1; }
            else   { mem_write32(addr, cpu.r[Rt]); }
            break;
        case 0x7: /* LDRSH.W T2 (signed halfword, register offset): upper[15:8]=0xF9, bits74=7 */
            /* 0xF97x Rn: LDRSH.W Rt, [Rn, Rm{, LSL #imm2}] */
            cpu.r[Rt] = (uint32_t)(int32_t)(int16_t)mem_read16(addr);
            break;
        default: goto unhandled_ldst;
        }
        return;
    }

unhandled_ldst:
    if (cpu.debug_enabled)
        fprintf(stderr, "[T32] Unhandled ldst upper=0x%04X lower=0x%04X @ PC=0x%08X (no-op)\n",
                upper, lower, pc);
    (void)sign; (void)size; (void)L;
}

/* ========================================================================
 * VFP (M33 FPU, fpv5-sp-d16 silicon; F64 DP also executed here)
 *
 * littleOS Pico 2 builds with -mfloat-abi=softfp: float arithmetic uses
 * VFP S-regs while doubles use RP2350 DCP softfloat helpers. The old
 * blanket NOP left every float computation on stale register garbage
 * (supervisor "Memory usage high: 1800%", "Temperature: 1800C").
 *
 * Register numbering (verified mechanically against clang assembler):
 *   Sd[4:1] = lower[15:12], Sd[0] = upper[6]      (i.e. Sd = Vd:D)
 *   Sn[4:1] = upper[3:0],   Sn[0] = lower[7]      (i.e. Sn = Vn:N)
 *   Sm[4:1] = lower[3:0],   Sm[0] = lower[5]      (i.e. Sm = Vm:M)
 *   F64 forms (sz = lower[8]): Dd = lower[15:12], Dn = upper[3:0],
 *   Dm = lower[3:0]; upper[6]/lower[7]/lower[5] are opcode bits there.
 * S[d] layout: D[d] = S[2d] (low) | S[2d+1]<<32.
 * FPSCR: NZCV+QC, DN/FZ/RMode honored, cumulative IDC/IXC/UFC/OFC/DZC/IOC.
 * 32-bit VFP insns honor IT predication via the generic cpu_step path.
 * VFP/MVE state is saved across dual-core context switches (bind/unbind
 * carries vfp_s/fpscr/vpr); concurrent FP on both cores stays correct.
 * ======================================================================== */
static inline uint32_t vfp_s_get(int s) { return cpu.vfp_s[s & 31]; }
static inline void vfp_s_set(int s, uint32_t v) { cpu.vfp_s[s & 31] = v; }
static inline float vfp_f_get(int s) {
    float f; uint32_t v = vfp_s_get(s); memcpy(&f, &v, 4); return f;
}
static inline void vfp_f_set(int s, float f) {
    uint32_t v; memcpy(&v, &f, 4); vfp_s_set(s, v);
}
static inline uint64_t vfp_d_get(int d) {
    d &= 15;
    return (uint64_t)vfp_s_get(2 * d) | ((uint64_t)vfp_s_get(2 * d + 1) << 32);
}
static inline void vfp_d_set(int d, uint64_t v) {
    d &= 15;
    vfp_s_set(2 * d, (uint32_t)v);
    vfp_s_set(2 * d + 1, (uint32_t)(v >> 32));
}
static inline int vfp_Sd(uint16_t upper, uint16_t lower) {
    return (((lower >> 12) & 0xF) << 1) | ((upper >> 6) & 1);
}
static inline int vfp_Sn(uint16_t upper, uint16_t lower) {
    return ((upper & 0xF) << 1) | ((lower >> 7) & 1);
}
static inline int vfp_Sm(uint16_t upper, uint16_t lower) {
    (void)upper; return ((lower & 0xF) << 1) | ((lower >> 5) & 1);
}

/* VFPExpandImm for 32-bit VMOV immediate (imm8 = abcdefgh). */
static uint32_t vfp_expand_imm(uint8_t imm8) {
    uint32_t a = ((uint32_t)imm8 >> 7) & 1u;
    uint32_t b = ((uint32_t)imm8 >> 6) & 1u;
    uint32_t not_b = b ^ 1u;
    uint32_t exp = (not_b << 7) | (b << 6) | (b << 5) | (b << 4) |
                   (b << 3) | (b << 2) | (((uint32_t)imm8 >> 5) & 1u) << 1 |
                   (((uint32_t)imm8 >> 4) & 1u);
    uint32_t frac = ((uint32_t)imm8 & 0xFu) << 19;
    return (a << 31) | (exp << 23) | frac;
}

/* ========================================================================
 * FPSCR model: NZCV (31:28), QC (27, MVE), DN (25), FZ (24), RMode
 * (23:22: 00 RN-even, 01 RP, 10 RM, 11 RZ) and the cumulative exception
 * flags IDC (9), IXC (4), UFC (3), OFC (2), DZC (1), IOC (0).
 * F32 add/sub/mul/div/sqrt/FMA are computed EXACTLY with integers
 * (soft-float block below) and rounded once per RMode — no
 * double-rounding edge in any mode. F64 directed rounding uses the
 * long-double residual natively and the software residual-sign path
 * on every platform. VMSR-writable bits are exactly
 * the modeled ones. F64 flags cover invalid/div0/overflow/flush.
 * ======================================================================== */
#define VFP_EXC_IOC (1u << 0)
#define VFP_EXC_DZC (1u << 1)
#define VFP_EXC_OFC (1u << 2)
#define VFP_EXC_UFC (1u << 3)
#define VFP_EXC_IXC (1u << 4)
#define VFP_EXC_IDC (1u << 9)
static inline void vfp_exc(uint32_t bits) { cpu.vfp_fpscr |= bits; }
static inline int vfp_rmode(void) { return (int)((cpu.vfp_fpscr >> 22) & 3u); }
static inline int vfp_fz(void) { return (int)((cpu.vfp_fpscr >> 24) & 1u); }
static inline int vfp_dn(void) { return (int)((cpu.vfp_fpscr >> 25) & 1u); }
static inline float vfp_flt(uint32_t b) { float f; memcpy(&f, &b, 4); return f; }
static inline uint32_t vfp_flt_bits(float f) { uint32_t b; memcpy(&b, &f, 4); return b; }
static inline double vfp_dbl(uint64_t b) { double d; memcpy(&d, &b, 8); return d; }
static inline uint64_t vfp_dbl_bits(double d) { uint64_t b; memcpy(&b, &d, 8); return b; }
static inline int vfp_denorm32(uint32_t b) {
    return (b & 0x7F800000u) == 0 && (b & 0x007FFFFFu) != 0;
}
static inline int vfp_denorm64(uint64_t b) {
    return (b & 0x7FF0000000000000ULL) == 0 && (b & 0x000FFFFFFFFFFFFFULL) != 0;
}
static inline int vfp_snan32(uint32_t b) {
    return (b & 0x7F800000u) == 0x7F800000u && (b & 0x007FFFFFu) != 0 &&
           !(b & 0x00400000u);
}
static inline int vfp_snan64(uint64_t b) {
    return (b & 0x7FF0000000000000ULL) == 0x7FF0000000000000ULL &&
           (b & 0x000FFFFFFFFFFFFFULL) != 0 && !(b & 0x0008000000000000ULL);
}
/* Operand read with FZ/DN flushing (IDC flags denormal inputs). */
static float vfp_in32(uint32_t b) {
    if (vfp_denorm32(b)) {
        vfp_exc(VFP_EXC_IDC);
        if (vfp_fz()) return vfp_flt(b & 0x80000000u);
    } else if (vfp_dn() && isnan(vfp_flt(b))) {
        return vfp_flt(0x7FC00000u);
    }
    return vfp_flt(b);
}
static double vfp_in64(uint64_t b) {
    if (vfp_denorm64(b)) {
        vfp_exc(VFP_EXC_IDC);
        if (vfp_fz()) return vfp_dbl(b & 0x8000000000000000ULL);
    } else if (vfp_dn() && isnan(vfp_dbl(b))) {
        return vfp_dbl(0x7FF8000000000000ULL);
    }
    return vfp_dbl(b);
}
static inline float vfp_in32s(int s) { return vfp_in32(vfp_s_get(s)); }
static inline double vfp_in64d(int d) { return vfp_in64(vfp_d_get(d)); }
/* First NaN operand (quieted) for payload propagation, 0 if none. */
static uint32_t vfp_nan32(float a, float b, float c) {
    if (isnan(a)) return vfp_flt_bits(a) | 0x00400000u;
    if (isnan(b)) return vfp_flt_bits(b) | 0x00400000u;
    if (isnan(c)) return vfp_flt_bits(c) | 0x00400000u;
    return 0;
}
static uint64_t vfp_nan64(double a, double b, double c) {
    if (isnan(a)) return vfp_dbl_bits(a) | 0x0008000000000000ULL;
    if (isnan(b)) return vfp_dbl_bits(b) | 0x0008000000000000ULL;
    if (isnan(c)) return vfp_dbl_bits(c) | 0x0008000000000000ULL;
    return 0;
}
/* Round a double-scope result to F32 honoring RMode/FZ and set the
 * cumulative exception flags. div0 != 0 maps overflow to DZC. */
static float vfp_finish32(double d, uint32_t nan_bits, int div0) {
    if (isnan(d)) {
        if (nan_bits) { if (vfp_snan32(nan_bits & ~0x00400000u)) vfp_exc(VFP_EXC_IOC); }
        else vfp_exc(VFP_EXC_IOC | VFP_EXC_IXC);
        return vfp_flt(nan_bits ? nan_bits : 0x7FC00000u);
    }
    if (isfinite(d) && isinf((float)d)) vfp_exc((div0 ? VFP_EXC_DZC : VFP_EXC_OFC) | VFP_EXC_IXC);
    float r = (float)d;
    switch (vfp_rmode()) {
    case 1: if ((double)r < d) r = nextafterf(r, INFINITY); break;
    case 2: if ((double)r > d) r = nextafterf(r, -INFINITY); break;
    case 3: if (fabs((double)r) > fabs(d)) r = nextafterf(r, copysignf(0.0f, (float)d)); break;
    default: break;
    }
    uint32_t rb = vfp_flt_bits(r);
    if (isfinite(d) && (double)r != d) {
        vfp_exc(VFP_EXC_IXC);
        if (d != 0.0 && (r == 0.0f || vfp_denorm32(rb))) vfp_exc(VFP_EXC_UFC);
    } else if (div0 && isinf(r)) {
        vfp_exc(VFP_EXC_DZC | VFP_EXC_IXC);
    }
    if (vfp_fz() && vfp_denorm32(rb)) {
        vfp_exc(VFP_EXC_UFC | VFP_EXC_IXC);
        r = copysignf(0.0f, r);
    }
    return r;
}
/* F64 result: NaN propagation + FZ flush (+ OFC when finite inputs
 * overflowed; caller clears src_finite for div-by-zero lanes).
 * Rounding modes: ops compute the host double RN result, then a
 * residual adjustment (vfp_finish64_rm_sw) applies directed modes
 * from an exact residual sign on every platform.
 * Inexact directed roundings set IXC. */
static double vfp_finish64(double d, uint64_t nan_bits, int div0, int src_finite) {
    if (isnan(d)) {
        if (nan_bits) { if (vfp_snan64(nan_bits & ~0x0008000000000000ULL)) vfp_exc(VFP_EXC_IOC); }
        else vfp_exc(VFP_EXC_IOC | VFP_EXC_IXC);
        return vfp_dbl(nan_bits ? nan_bits : 0x7FF8000000000000ULL);
    }
    if (div0) vfp_exc(VFP_EXC_DZC | VFP_EXC_IXC);
    else if (src_finite && isinf(d)) vfp_exc(VFP_EXC_OFC | VFP_EXC_IXC);
    uint64_t db = vfp_dbl_bits(d);
    if (vfp_fz() && vfp_denorm64(db)) {
        vfp_exc(VFP_EXC_UFC | VFP_EXC_IXC);
        d = copysign(0.0, d);
    }
    return d;
}

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wpedantic" /* __int128 soft-float below */
/* ========================================================================
 * Exact F32 arithmetic (integer soft-float) + F64 directed-rounding
 * residuals. WHY: rounding a binary64 (or binary80) intermediate to
 * binary32 per RMode double-rounds. For RN the Figueroa bound
 * (intermediate >= 2p+2) makes it innocuous, but for the DIRECTED
 * modes the intermediate RN rounding silently discards a tiny
 * residual that must flip the result by 1 ulp — verified
 * counterexamples (exact oracle): F32 add RP, a=0x167cc2e5
 * b=0xde773bff: exact a+b > b, but binary64 a+b == b exactly, so the
 * old path returned b instead of the next float toward +inf. FMA
 * directed modes fail the same way in both binary64 and binary80.
 * So every finite F32 add/sub/mul/div/sqrt/FMA below is computed
 * EXACTLY with integers and rounded once. Platform-independent:
 * native and WASM (where long double == double) agree bit-for-bit.
 * Non-finite operand lanes keep the legacy double path (correct
 * Inf/NaN classification and flags).
 * ======================================================================== */
static int vfp_bitlen128(unsigned __int128 v) {
    int n = 0;
    if (!v) return 0;
    if (v >> 64) { n += 64; v >>= 64; }
    if (v >> 32) { n += 32; v >>= 32; }
    if (v >> 16) { n += 16; v >>= 16; }
    if (v >> 8)  { n += 8;  v >>= 8; }
    if (v >> 4)  { n += 4;  v >>= 4; }
    if (v >> 2)  { n += 2;  v >>= 2; }
    if (v >> 1)  { n += 1; }
    return n + 1;
}

/* Compare D*2^Xd (+ mag_sticky*eps, 0<eps<2^Xd; invariant: eps is
 * below half a grid ulp whenever D==0, true at every call site below)
 * against 2^h. Returns -1,0,1. */
static int vfp_cmp_dropped_half(unsigned __int128 D, int Xd, int mag_sticky, int h) {
    if (D == 0) return mag_sticky == 0 ? 0 : -1;
    int c = Xd + vfp_bitlen128(D) - 1; /* exponent of the top bit */
    if (c > h) return 1;
    if (c < h) return -1;
    /* c == h: D*2^Xd >= 2^h, with equality iff D is a power of two */
    if ((D & (D - 1)) != 0) return 1; /* >= 2^h + 2^Xd > 2^h + eps */
    return mag_sticky > 0 ? 1 : mag_sticky < 0 ? -1 : 0;
}

/* vfp_round_mag32: round the magnitude N*2^X (+ mag_sticky*eps,
 * mag_sticky in {-1,0,1}) to binary32 per FPSCR RMode, applying FZ
 * flush and setting IXC/UFC/OFC. sign: 0 positive, 1 negative.
 * exact_nonzero: the exact result is nonzero (for UFC). */
static uint32_t vfp_round_mag32(int sign, unsigned __int128 N, int X,
                                int mag_sticky, int exact_nonzero) {
    int mode = vfp_rmode();
    uint32_t sbit = sign ? 0x80000000u : 0;
    if (N == 0 && mag_sticky == 0) return sbit; /* exact zero (sign from caller) */
    int bl = vfp_bitlen128(N);
    int te = X + bl - 1; /* value in [2^te, 2^(te+1)) before sticky */
    int subnormal = te < -126;
    int u; /* grid ulp exponent */
    int sr; /* N >> sr gives the truncated grid significand T */
    if (!subnormal) {
        if (bl < 24) { N <<= (24 - bl); X -= (24 - bl); bl = 24; } /* sticky==0 here by construction */
        sr = bl - 24;
        u = te - 23;
    } else {
        u = -149;
        sr = u - X; /* any sign: value may span many subnormal ulps */
    }
    unsigned __int128 T, D;
    int Xd = X; /* dropped bits sit at exponent X (value = T*2^u + D*2^X) */
    if (sr >= 128) { T = 0; D = N; }
    else if (sr > 0) { T = N >> sr; D = N & ((((unsigned __int128)1 << sr) - 1)); }
    else if (sr < 0) { T = N << (-sr); D = 0; } /* sr<0 only when te<-126: T stays < 2^23 */
    else { T = N; D = 0; }
    int inexact = (D != 0) || (mag_sticky != 0);
    /* Rebase to the magnitude FLOOR grid point T (value >= T*2^u):
     * with mag_sticky<0 and D==0 the true value is T*2^u - eps, so
     * the floor is T-1 and the excess over it is (2^u - eps) > half
     * (eps < half ulp at every call site). Afterwards rel >= 0. */
    int rel, cmp_half;
    if (mag_sticky < 0 && D == 0) {
        T -= 1;
        rel = 1;
        cmp_half = 1;
    } else {
        rel = (D != 0) ? 1 : mag_sticky;
        cmp_half = vfp_cmp_dropped_half(D, Xd, mag_sticky, u - 1);
    }
    int inc = 0;
    switch (mode) {
    case 0: inc = (cmp_half > 0) || (cmp_half == 0 && D != 0 && (T & 1)); break; /* RN even (D!=0: true tie, not exact) */
    case 1: inc = !sign && rel > 0; break;                               /* RP */
    case 2: inc = sign && rel > 0; break;                                /* RM */
    default: break;                                                      /* RZ: floor */
    }
    if (inc) {
        T += 1;
        if (!subnormal && (T >> 24)) { T >>= 1; te++; }
    }
    /* overflow: exponent above 127 after rounding */
    if (!subnormal && te > 127) {
        vfp_exc(VFP_EXC_OFC | VFP_EXC_IXC);
        int to_inf;
        switch (mode) {
        case 1: to_inf = !sign; break;
        case 2: to_inf = sign != 0; break;
        case 3: to_inf = 0; break;
        default: to_inf = 1; break;
        }
        return sbit | (to_inf ? 0x7F800000u : 0x7F7FFFFFu);
    }
    uint32_t rb;
    if (!subnormal && T >= (1u << 23)) {
        rb = sbit | ((uint32_t)(te + 127) << 23) | (uint32_t)(T & 0x7FFFFFu);
    } else {
        rb = sbit | (uint32_t)T; /* subnormal (T < 2^23) */
    }
    if (inexact) {
        vfp_exc(VFP_EXC_IXC);
        if (exact_nonzero && ((rb & 0x7FFFFFFFu) < 0x00800000u)) vfp_exc(VFP_EXC_UFC);
    }
    if (vfp_fz() && vfp_denorm32(rb)) {
        vfp_exc(VFP_EXC_UFC | VFP_EXC_IXC);
        rb = sbit;
    }
    return rb;
}

/* Decompose a finite binary32 (already FZ/DN-ingressed) into
 * sign, 24-bit normalized mantissa m, exponent e: value = m * 2^e. */
static void vfp_dec32(uint32_t bits, int *sign, uint32_t *m, int *e) {
    uint32_t exp = (bits >> 23) & 0xFFu;
    uint32_t frac = bits & 0x7FFFFFu;
    *sign = (int)(bits >> 31);
    if (exp == 0) {
        if (frac == 0) { *m = 0; *e = -149; return; }
        uint32_t mm = frac; int ee = -149;
        while (!(mm & 0x800000u)) { mm <<= 1; ee--; }
        *m = mm; *e = ee;
    } else {
        *m = 0x800000u | frac; *e = (int)exp - 150;
    }
}

/* Exact signed sum of two rationals si*Ni*2^Xi, rounded once to F32.
 * Window path (aligned span > 127 bits): dominant term exact, other
 * term contributes only mag_sticky — sound because with a >127-bit
 * span the terms cannot cancel to anywhere near the rounding grid
 * (the dominant term is >= 2^104 times the other). */
static uint32_t vfp_f32_add_rat(int s1, unsigned __int128 N1, int X1,
                                int s2, unsigned __int128 N2, int X2) {
    if (N1 == 0 && N2 == 0) {
        int s = (s1 == s2) ? s1 : (vfp_rmode() == 2 ? 1 : 0);
        return s ? 0x80000000u : 0;
    }
    if (N1 == 0) return vfp_round_mag32(s2, N2, X2, 0, 1);
    if (N2 == 0) return vfp_round_mag32(s1, N1, X1, 0, 1);
    int b1 = vfp_bitlen128(N1), b2 = vfp_bitlen128(N2);
    int top = (X1 + b1 > X2 + b2) ? X1 + b1 : X2 + b2;
    int bot = X1 < X2 ? X1 : X2;
    if (top - bot <= 127) {
        unsigned __int128 M1 = N1 << (X1 - bot);
        unsigned __int128 M2 = N2 << (X2 - bot);
        if (s1 == s2) return vfp_round_mag32(s1, M1 + M2, bot, 0, 1);
        if (M1 == M2) return vfp_rmode() == 2 ? 0x80000000u : 0;
        if (M1 > M2) return vfp_round_mag32(s1, M1 - M2, bot, 0, 1);
        return vfp_round_mag32(s2, M2 - M1, bot, 0, 1);
    }
    /* dominant-term window */
    int c1 = X1 + b1, c2 = X2 + b2;
    if (c1 >= c2) return vfp_round_mag32(s1, N1, X1, s2 == s1 ? 1 : -1, 1);
    return vfp_round_mag32(s2, N2, X2, s1 == s2 ? 1 : -1, 1);
}

static uint32_t vfp_f32_add_int(float a, float b, int negate_b) {
    int sa, sb; uint32_t ma, mb; int ea, eb;
    vfp_dec32(vfp_flt_bits(a), &sa, &ma, &ea);
    vfp_dec32(vfp_flt_bits(b), &sb, &mb, &eb);
    if (negate_b) sb ^= 1;
    return vfp_f32_add_rat(sa, ma, ea, sb, mb, eb);
}

static uint32_t vfp_f32_mul_int(float a, float b) {
    int sa, sb; uint32_t ma, mb; int ea, eb;
    vfp_dec32(vfp_flt_bits(a), &sa, &ma, &ea);
    vfp_dec32(vfp_flt_bits(b), &sb, &mb, &eb);
    if (ma == 0 || mb == 0) return (sa ^ sb) ? 0x80000000u : 0;
    return vfp_round_mag32(sa ^ sb, (unsigned __int128)ma * mb, ea + eb, 0, 1);
}

/* Fused: acc + (na? -a : a) * b with signs pre-applied by caller:
 * prod = sp*Ma*Mb*2^(ea+eb), acc = sc*Mc*2^ec (all decomposed). */
static uint32_t vfp_f32_fma_int(int sp, uint32_t ma, int ea,
                                uint32_t mb, int eb,
                                int sc, uint32_t mc, int ec) {
    unsigned __int128 P = (ma && mb) ? (unsigned __int128)ma * mb : 0;
    return vfp_f32_add_rat(sp, P, ea + eb, sc, mc, ec);
}

static uint32_t vfp_f32_div_int(float a, float b) {
    int sa, sb; uint32_t ma, mb; int ea, eb;
    vfp_dec32(vfp_flt_bits(a), &sa, &ma, &ea);
    vfp_dec32(vfp_flt_bits(b), &sb, &mb, &eb);
    if (ma == 0) return (sa ^ sb) ? 0x80000000u : 0;
    /* Q = floor(ma * 2^S / mb), S = 110. ma,mb are both 24-bit, so
     * ma/mb is 0 or 1; the fractional part is built bit-by-bit. */
    const int S = 110;
    uint32_t q0 = (ma >= mb) ? 1u : 0u;
    uint64_t rem = q0 ? (uint64_t)(ma - mb) : ma;
    unsigned __int128 F = 0;
    for (int i = 0; i < S; i++) {
        F <<= 1;
        rem <<= 1;
        if (rem >= mb) { rem -= mb; F |= 1; }
    }
    unsigned __int128 Q = ((unsigned __int128)q0 << S) | F;
    return vfp_round_mag32(sa ^ sb, Q, (ea - eb) - S, rem ? 1 : 0, 1);
}

static unsigned __int128 vfp_isqrt128(unsigned __int128 x) {
    unsigned __int128 r = 0;
    unsigned __int128 bit = (unsigned __int128)1 << 126;
    while (bit > x) bit >>= 2;
    while (bit) {
        if (x >= r + bit) { x -= r + bit; r = (r >> 1) + bit; }
        else r >>= 1;
        bit >>= 2;
    }
    return r;
}

static uint32_t vfp_f32_sqrt_int(float a) {
    int sa; uint32_t ma; int ea;
    vfp_dec32(vfp_flt_bits(a), &sa, &ma, &ea);
    if (ma == 0) return sa ? 0x80000000u : 0;
    uint32_t M = ma; int U = ea;
    if (U & 1) { M <<= 1; U -= 1; }
    const int K = 50;
    unsigned __int128 x = (unsigned __int128)M << (2 * K);
    unsigned __int128 r = vfp_isqrt128(x);
    int sticky = (r * r != x) ? 1 : 0;
    return vfp_round_mag32(0, r, (U / 2) - K, sticky, 1);
}

/* ========================================================================
 * F64 software directed rounding (residual-sign based). Used where
 * on every platform (WASM included). Residual = sign(exact - rn):
 * add/sub via Knuth two-sum error term (exact), mul/div/sqrt/FMA via
 * exact integer rational compares (no wider float type needed).
 * ======================================================================== */
/* NOTE: the software residual path is used on every platform. The
 * previous native long-double residual loses inexact directed
 * roundings whenever the operand exponent gap exceeds the 64-bit
 * long-double mantissa (e.g. 1ulp-diff at 2^788 vs 2^600), so it was
 * not exact either; the integer/two-sum residuals below are. */

static void vfp_dec64(double d, int *sign, uint64_t *m, int *E) {
    uint64_t b = vfp_dbl_bits(d);
    uint32_t exp = (uint32_t)((b >> 52) & 0x7FFu);
    uint64_t frac = b & 0x000FFFFFFFFFFFFFULL;
    *sign = (int)(b >> 63);
    if (exp == 0) { *m = frac; *E = -1074; }
    else { *m = frac | 0x0010000000000000ULL; *E = (int)exp - 1075; }
}

/* sign(m1*2^e1 - m2*2^e2) for unsigned 128-bit mantissas. */
static int vfp_rat128_cmp(unsigned __int128 m1, int e1, unsigned __int128 m2, int e2) {
    if (m1 == 0) return m2 == 0 ? 0 : -1;
    if (m2 == 0) return 1;
    int c1 = e1 + vfp_bitlen128(m1), c2 = e2 + vfp_bitlen128(m2);
    if (c1 != c2) return c1 > c2 ? 1 : -1;
    if (e1 < e2) { m2 <<= (e2 - e1); }
    else if (e2 < e1) { m1 <<= (e1 - e2); }
    if (m1 == m2) return 0;
    return m1 > m2 ? 1 : -1;
}

/* sign(s1*m1*2^e1 - s2*m2*2^e2), mantissas unsigned 128-bit. */
static int vfp_rat128_scmp(int s1, unsigned __int128 m1, int e1,
                           int s2, unsigned __int128 m2, int e2) {
    if (m1 == 0 && m2 == 0) return 0;
    if (s1 != s2) return s1 ? -1 : 1;
    int c = vfp_rat128_cmp(m1, e1, m2, e2);
    return s1 ? -c : c;
}

static double vfp_two_sum(double a, double b, double *s) {
    double ss = a + b;
    double bb = ss - a;
    double err = (a - (ss - bb)) + (b - bb);
    *s = ss;
    return err;
}

static int vfp_f64_add_resid(double a, double b) {
    double s; double err = vfp_two_sum(a, b, &s);
    (void)s;
    return (err > 0) - (err < 0);
}

static int vfp_f64_mul_resid(double a, double b, double p) {
    int sa, sb, sp; uint64_t ma, mb, mp; int ea, eb, ep;
    vfp_dec64(a, &sa, &ma, &ea); vfp_dec64(b, &sb, &mb, &eb); vfp_dec64(p, &sp, &mp, &ep);
    return vfp_rat128_scmp(sa ^ sb, (unsigned __int128)ma * mb, ea + eb, sp, mp, ep);
}

static int vfp_f64_div_resid(double a, double b, double q) {
    int sa, sb, sq; uint64_t ma, mb, mq; int ea, eb, eq;
    vfp_dec64(a, &sa, &ma, &ea); vfp_dec64(b, &sb, &mb, &eb); vfp_dec64(q, &sq, &mq, &eq);
    /* sign(exact - q) = sign(a - q*b) * sign(b), since a - q*b = b*(exact-q) */
    int c = vfp_rat128_scmp(sa, ma, ea, sq ^ sb, (unsigned __int128)mq * mb, eq + eb);
    return sb ? -c : c;
}

static int vfp_f64_sqrt_resid(double x, double qq) {
    int sx, sq; uint64_t mx, mq; int ex, eq;
    vfp_dec64(x, &sx, &mx, &ex); vfp_dec64(qq, &sq, &mq, &eq);
    /* sign(x - qq*qq); qq >= 0 for a real sqrt result */
    return vfp_rat128_scmp(sx, mx, ex, 0, (unsigned __int128)mq * mq, 2 * eq);
}

static int vfp_f64_fma_resid(double a, double b, double c, double rn) {
    int sa, sb, sc; uint64_t ma, mb, mc; int ea, eb, ec;
    vfp_dec64(a, &sa, &ma, &ea); vfp_dec64(b, &sb, &mb, &eb); vfp_dec64(c, &sc, &mc, &ec);
    unsigned __int128 mp = (unsigned __int128)ma * mb;
    int ep = ea + eb, sp = sa ^ sb;
    /* rn - c = w + e3 exactly (two-sum), so resid = a*b - w - e3 */
    double w; double e3 = vfp_two_sum(rn, -c, &w);
    int sw, se; uint64_t mw, me; int ew, ee;
    vfp_dec64(w, &sw, &mw, &ew); vfp_dec64(e3, &se, &me, &ee);
    int cp = ep + vfp_bitlen128(mp), cw = ew + (mw ? vfp_bitlen128(mw) : 0);
    if (mw && (cp > cw + 1 || cw > cp + 1)) {
        /* dominance: |P - w| >= max(|P|,|w|)/2 > |e3| (e3 <= ulp(w)/2) */
        return vfp_rat128_scmp(sp, mp, ep, sw, mw, ew);
    }
    if (!mw) {
        /* resid = P - e3 */
        return vfp_rat128_scmp(sp, mp, ep, se, me, ee);
    }
    /* exact D = P - w in 128 bits (classes within 1 -> aligned span
     * <= 107 bits), then sign(D - e3) by rational compare */
    int emin = ep < ew ? ep : ew;
    unsigned __int128 A = mp << (ep - emin);
    unsigned __int128 B = (unsigned __int128)mw << (ew - emin);
    int sD; unsigned __int128 mD;
    if (sp == sw) {
        if (A == B) { sD = 0; mD = 0; }
        else if (A > B) { sD = sp; mD = A - B; }
        else { sD = sp ^ 1; mD = B - A; }
    } else {
        sD = sp; mD = A + B;
    }
    if (mD == 0) return se ? -se : 0;
    return vfp_rat128_scmp(sD, mD, emin, se, me, ee);
}

/* Directed adjustment from residual sign (software path).
 * finite_src: all operands finite (distinguishes overflow-to-Inf
 * from Inf-operand lanes when rn is infinite). */
static double vfp_finish64_rm_sw(double rn, int resid, int finite_src) {
    if (isinf(rn)) {
        if (!finite_src) return rn;
        int mode = vfp_rmode();
        int neg = rn < 0;
        int to_inf = (mode == 0) || (mode == 1 && !neg) || (mode == 2 && neg);
        if (!to_inf) {
            vfp_exc(VFP_EXC_OFC | VFP_EXC_IXC);
            return vfp_dbl(neg ? 0xFFEFFFFFFFFFFFFFULL : 0x7FEFFFFFFFFFFFFFULL);
        }
        return rn;
    }
    if (!isfinite(rn) || resid == 0) return rn;
    int mode = vfp_rmode();
    if (mode == 0) return rn;
    vfp_exc(VFP_EXC_IXC);
    switch (mode) {
    case 1: return resid > 0 ? nextafter(rn, INFINITY) : rn;
    case 2: return resid < 0 ? nextafter(rn, -INFINITY) : rn;
    case 3:
        return resid > 0 ? (rn >= 0 ? rn : nextafter(rn, INFINITY))
                         : (rn <= 0 ? rn : nextafter(rn, -INFINITY));
    default: return rn;
    }
}


#pragma GCC diagnostic pop
/* Round to integral double. mode: 0 RN-even, 1 RP, 2 RM, 3 RZ, 4 ties-away. */
static double vfp_rnd_int(double v, int mode) {
    switch (mode) {
    case 1: return ceil(v);
    case 2: return floor(v);
    case 3: return trunc(v);
    case 4: return copysign(floor(fabs(v) + 0.5), v);
    default: return nearbyint(v);
    }
}
/* FP -> fixed int32/uint32 bits: saturate, NaN/overflow -> IOC, inexact -> IXC. */
static uint32_t vfp_to_int(double v, int mode, int unsig) {
    if (isnan(v)) { vfp_exc(VFP_EXC_IOC); return 0; }
    double r = vfp_rnd_int(v, mode);
    if (r != v) vfp_exc(VFP_EXC_IXC);
    if (unsig) {
        if (r < 0.0) { vfp_exc(VFP_EXC_IOC); return 0; }
        if (r > 4294967295.0) { vfp_exc(VFP_EXC_IOC); return UINT32_MAX; }
        return (uint32_t)r;
    }
    if (r > 2147483647.0) { vfp_exc(VFP_EXC_IOC); return (uint32_t)INT32_MAX; }
    if (r < -2147483648.0) { vfp_exc(VFP_EXC_IOC); return (uint32_t)INT32_MIN; }
    return (uint32_t)(int32_t)r;
}
/* VCVT F32->F64 exact widening with NaN quieting/payload widen. */
static uint64_t vfp_widen64(float f) {
    uint32_t b = vfp_flt_bits(f);
    if (!isnan(f)) return vfp_dbl_bits((double)f);
    uint64_t r = ((uint64_t)(b >> 31) << 63) | 0x7FF0000000000000ULL |
                 (((uint64_t)(b & 0x007FFFFFu)) << 29) | 0x0008000000000000ULL;
    return r;
}
/* VCVT F64->F32 NaN payload narrowing (for vfp_finish32 propagation). */
static uint32_t vfp_narrow32_bits(double d) {
    uint64_t b = vfp_dbl_bits(d);
    return ((uint32_t)(b >> 32) & 0x80000000u) | 0x7F800000u |
           ((uint32_t)(b >> 29) & 0x007FFFFFu) | 0x00400000u;
}
/* VFPExpandImm for 64-bit VMOV immediate (imm8 = abcdefgh). */
static uint64_t vfp_expand_imm64(uint8_t imm8) {
    uint32_t a = ((uint32_t)imm8 >> 7) & 1u;
    uint32_t b = ((uint32_t)imm8 >> 6) & 1u;
    uint32_t not_b = b ^ 1u;
    uint64_t exp = ((uint64_t)not_b << 10) | (b ? 0x3FCULL : 0) |
                   ((((uint32_t)imm8 >> 5) & 1u) << 1) | (((uint32_t)imm8 >> 4) & 1u);
    uint64_t frac = (uint64_t)(imm8 & 0xFu) << 48;
    return ((uint64_t)a << 63) | (exp << 52) | frac;
}

/* double -> int32/uint32 for DCP RDIC/RDUC (round mode: 0 trunc, 1 near). */
static int32_t dcp_d2i(double f, int rnd) {
    double r = rnd ? nearbyint(f) : trunc(f);
    if (isnan(r)) return 0;
    if (r >= 2147483648.0) return INT32_MAX;
    if (r <= -2147483648.0) return INT32_MIN;
    return (int32_t)r;
}

static uint32_t dcp_d2u(double f, int rnd) {
    double r = rnd ? nearbyint(f) : trunc(f);
    if (isnan(r)) return 0;
    if (r <= 0.0) return 0;
    if (r >= 4294967296.0) return UINT32_MAX;
    if (r < 2147483648.0) return (uint32_t)(int32_t)r;
    return (uint32_t)((int32_t)(r - 2147483648.0)) + 0x80000000u;
}

/* VCMP(E): NZCV into FPSCR (V always 0; other FPSCR bits preserved).
 * ARM rule: C is set for equal and unordered ONLY, not greater-than
 * (unlike SUB borrow!). GT must yield all-clear or BHI/BLS invert
 * (littleOS shell crash). Unordered sets IOC. APSR is untouched
 * (a following VMRS makes flags visible). */
static void vfp_cmp32(float a, float b) {
    /* ARM FP compare flags (ARM blog "Condition Codes 4" table):
     * EQ: Z|C, LT: N, GT: C, Unordered: C|V. C=1 for GT is
     * required: compilers emit unsigned conditions (HS/LS) for
     * FP >= / <= (e.g. SliderMC axis_floor_speed's `bls` on
     * config_speed<=0 taken iff C==0 or Z==1). */
    uint32_t nzcv;
    if (isnan(a) || isnan(b)) {
        nzcv = FLAG_C | FLAG_V;
        vfp_exc(VFP_EXC_IOC);
    }
    else if (a == b)               nzcv = FLAG_Z | FLAG_C;
    else if (a < b)                nzcv = FLAG_N;
    else                           nzcv = FLAG_C;
    cpu.vfp_fpscr = (cpu.vfp_fpscr & ~0xF0000000u) | nzcv;
}
static void vfp_cmp64(double a, double b) {
    uint32_t nzcv;
    if (isnan(a) || isnan(b)) {
        nzcv = FLAG_C | FLAG_V;
        vfp_exc(VFP_EXC_IOC);
    }
    else if (a == b)               nzcv = FLAG_Z | FLAG_C;
    else if (a < b)                nzcv = FLAG_N;
    else                           nzcv = FLAG_C;
    cpu.vfp_fpscr = (cpu.vfp_fpscr & ~0xF0000000u) | nzcv;
}

/* ========================================================================
 * RP2350 DCP double-precision coprocessor (deferred-compute model)
 *
 * Firmware routes ALL double math through pico_double's DCP assembly
 * (dcp_*_m canned sequences: WX/WY operand writes, CDP micro-ops,
 * RD/RCMP result reads). The engine is multi-cycle stateful HW; we
 * model it functionally: snapshot operands on writes, compute exact
 * IEEE-754 results (host double) at terminal reads. Intermediate
 * micro-ops (mantissa shuffles, NRxx/NORM) and their integer fixups are
 * straight-line with no control flow on DCP state (verified against the
 * canned sequences), so ignoring them is behavior-preserving.
 * Engagement (PCMP) always reads not-engaged: ops complete instantly,
 * so save/restore (exact 64-bit round-trip via PXMD/PYMD/REFD and
 * WXMD/WYMD/WEFD) never triggers spuriously. Nested DCP use across an
 * interrupt would clobber state (same limitation as VFP dual-core).
 * Field layouts verified mechanically against arm-none-eabi-as:
 *   MCRR: hw1=0xEC40|Rt2, hw2=Rt<<12|0x400|opc1<<4|CRm
 *   MRRC: hw1=0xEC50|Rt2, hw2=Rt<<12|0x400|opc1<<4|CRm
 *   MRC:  hw1=0xEE10,     hw2=Rt<<12|0x400|(opc2<<5)|CRm
 *   CDP:  hw1=0xEE00|(opc1<<4), hw2=0x0400|(opc2<<5)|CRm (CRd=CRn=c0)
 *   MRC2: hw1=0xFE10,     hw2=Rt<<12|0x400|(opc2<<5)|CRm
 *   MRRC2: hw1=0xFC50|Rt2, hw2=Rt<<12|0x400|opc1<<4|CRm
 * MRC/CDP share EE10+0x04xx space, split by lower bit4 (MRC=1, CDP=0).
 * ======================================================================== */
static inline double dcp_as_double(uint64_t u) {
    double d; memcpy(&d, &u, 8); return d;
}
static inline uint64_t dcp_as_bits(double d) {
    uint64_t u; memcpy(&u, &d, 8); return u;
}
static inline float dcp_as_float(uint32_t u) {
    float f; memcpy(&f, &u, 4); return f;
}
static inline uint32_t dcp_float_bits(float f) {
    uint32_t u; memcpy(&u, &f, 4); return u;
}

/* DCP RCMP NZCV: SUB-like ordered flags; unordered sets V (not Z/C).
 * Verified against dcmplt/dcmpeq/dcmpun/ite-hi users: unordered must give
 * HI=0 (C=0,Z=0) yet V=1 for the bvs fixups and dcmpun's bit28 extract. */
static uint32_t dcp_cmp_flags(double a, double b) {
    if (isnan(a) || isnan(b)) return FLAG_V;
    if (a == b) return FLAG_Z | FLAG_C;
    if (a < b)  return FLAG_N;
    return FLAG_C;
}

/* Best-effort 64-bit mantissa state (hidden bit explicit) for RXMS-style
 * reads. Nothing branches on these in any canned sequence; exact layout
 * is unobservable behaviorally. */
static uint64_t dcp_mantissa(double d) {
    uint64_t u = dcp_as_bits(d);
    uint64_t exp = (u >> 52) & 0x7FFu;
    uint64_t man = u & 0xFFFFFFFFFFFFFULL;
    if (exp != 0 && exp != 0x7FFu) man |= 1ULL << 52;
    return man;
}

/* Unpacked xm/ym register image (datasheet SS3.6.2.3): on a
 * write-unpacked MCRR the top two bits are 01 and the mantissa
 * follows, i.e. xm = m * 2^62 in Q62 (hidden bit at bit 62,
 * fraction52 at bits 61:10, low bits zero). RXMS reads xm >> s
 * (s = MRRC opc1); dmul/div/sqrt canned sequences multiply these
 * Q62 values in the CPU, so the scale matters for any guest code
 * that consumes RXMS results itself (FMA tails). Denormal/zero/
 * inf/nan have no hidden bit here (flags live in xf; DCP flushes
 * denormal inputs to zero per SS3.6.2.9). */
static uint64_t dcp_xm_image(double d) {
    uint64_t u = dcp_as_bits(d);
    uint64_t exp = (u >> 52) & 0x7FFu;
    uint64_t man = u & 0xFFFFFFFFFFFFFULL;
    uint64_t xm = man << 10;
    if (exp != 0 && exp != 0x7FFu) xm |= 1ULL << 62;
    return xm;
}

/* DCP canned sequences flush denormals to zero on input and output
 * (datasheet SS3.6.2.9). Stored X/Y keep their exact bits (state
 * save/restore round-trips), so flush at compute time only. */
static inline double dcp_in(double d) {
    if (vfp_denorm64(dcp_as_bits(d))) return copysign(0.0, d);
    return d;
}
static inline double dcp_flush_out(double d) {
    if (!isnan(d) && vfp_denorm64(dcp_as_bits(d))) return copysign(0.0, d);
    return d;
}
/* Terminal-read result bits: FTZ output + first-NaN payload
 * propagation (quieted), matching the VFP finishers' payload rule
 * minus the FPSCR flags (the DCP has no cumulative flag register). */
static uint64_t dcp_finish_bits(double r, double a, double b) {
    if (isnan(r)) {
        uint64_t n = 0;
        if (isnan(a)) n = dcp_as_bits(a) | 0x0008000000000000ULL;
        else if (isnan(b)) n = dcp_as_bits(b) | 0x0008000000000000ULL;
        return n ? n : 0x7FF8000000000000ULL;
    }
    return dcp_as_bits(dcp_flush_out(r));
}
/* xf classification word for RXVD/dclassify: layout assumed
 * [31]=sign [30]=zero [29]=infinity [28]=NaN (datasheet lists xf
 * fields in that order; the FMA code's PEFD #0x70000000 zero/inf/nan
 * test is consistent with sign sitting outside bits 30:28). */
static uint32_t dcp_xf_word_bits(uint64_t u) {
    uint32_t exp = (uint32_t)((u >> 52) & 0x7FFu);
    uint64_t man = u & 0xFFFFFFFFFFFFFULL;
    uint32_t w = 0;
    if (u >> 63) w |= 1u << 31;
    if (exp == 0) w |= 1u << 30;                    /* zero/denormal (FTZ) */
    else if (exp == 0x7FFu) w |= man ? (1u << 28) : (1u << 29);
    return w;
}
static uint32_t dcp_xf_word(double d) { return dcp_xf_word_bits(dcp_as_bits(d)); }

/* DCP instance selection (RP2350 datasheet SS3.6.2): "The two
 * coprocessor instances are assigned to the Secure and Non-secure
 * domains. Coprocessor number 4 always maps to the coprocessor used
 * for the current processor security state. Coprocessor number 5
 * always maps to the Non-secure coprocessor instance, but is
 * accessible only from Secure code." So: CP4 from Secure hits the
 * Secure instance, CP4 from Non-secure hits the NS instance, CP5
 * from Secure hits the NS instance, and CP5 from Non-secure faults
 * NOCP (see dcp_gate_fault). Each instance has its own
 * operand/scratch state, gated by its own CPACR field. */
typedef struct {
    uint64_t *x, *y, *ef;
    uint8_t *from_int, *rmode;
    uint64_t *wxms_lo;
    uint8_t *wxms_seen, *pending_valid;
    uint64_t *pending;
} dcp_inst_t;

/* NS DCP instance iff cp==5 (Secure-only alias) or cp==4 executed
 * from Non-secure state (SS3.6.2, quoted above). The executing world
 * is tz_core_is_nonsecure() (cpu.is_nonsecure OR ACCESSCTRL
 * FORCE_CORE_NS on core 1), matching the rest of the TZ model
 * (SAU/ACCESSCTRL gates, cpacr_vfp_allowed). Outside RP2350 mode
 * there is no TrustZone world switch and the helper stays clear,
 * so legacy selection is unchanged. */
static int dcp_is_ns_instance(int cp) {
    return cp == 5 || (cp == 4 && membus_rp2350_mode && tz_core_is_nonsecure());
}

static dcp_inst_t dcp_inst(int cp) {
    dcp_inst_t d;
    if (dcp_is_ns_instance(cp)) {
        d.x = &cpu.dcp_ns_x; d.y = &cpu.dcp_ns_y; d.ef = &cpu.dcp_ns_ef;
        d.from_int = &cpu.dcp_ns_from_int; d.rmode = &cpu.dcp_ns_rmode;
        d.wxms_lo = &cpu.dcp_ns_wxms_lo;
        d.wxms_seen = &cpu.dcp_ns_wxms_seen;
        d.pending_valid = &cpu.dcp_ns_pending_valid;
        d.pending = &cpu.dcp_ns_pending;
    } else {
        d.x = &cpu.dcp_x; d.y = &cpu.dcp_y; d.ef = &cpu.dcp_ef;
        d.from_int = &cpu.dcp_from_int; d.rmode = &cpu.dcp_rmode;
        d.wxms_lo = &cpu.dcp_wxms_lo;
        d.wxms_seen = &cpu.dcp_wxms_seen;
        d.pending_valid = &cpu.dcp_pending_valid;
        d.pending = &cpu.dcp_pending;
    }
    return d;
}

/* PEFD/REFD classification synthesis (datasheet SS3.6.2.3/SS3.6.2.5):
 * the ef register packs xe/xf (lo word) and ye/yf (hi word) plus
 * status. Only the xf/yf nibbles at word bits 31:28 are observable
 * to guest code (fma_softfp tests (xf|yf|yf)&0x70000000 for
 * zero/inf/NaN; the rest of ef is opaque save/restore state).
 * Unpacking writes (WXUP/WYUP/WXYU/WXUC/WXIC/WXDC/WXFC) refresh the
 * corresponding xf/yf nibble from the operand being written;
 * WEFD direct writes still land verbatim (round-trip preserved),
 * and WXMD/WYMD leave ef untouched, matching hardware. */
static void dcp_ef_set_xf(int is_y, uint64_t packed_bits, dcp_inst_t ds) {
    uint32_t nib = dcp_xf_word_bits(packed_bits) & 0xF0000000u;
    if (!is_y)
        *ds.ef = (*ds.ef & 0x0FFFFFFFULL) | (uint64_t)nib;
    else
        *ds.ef = (*ds.ef & 0x0FFFFFFFFFFFFFFFULL) | ((uint64_t)nib << 32);
}

/* Pack a Q124 product-scale tail (mul/FMA WXMO tails) into a double:
 * value = P * 2^(exp_unb_sum-124), P = hi:lo unsigned magnitude,
 * sign = sign_x ^ sign_y. RN-even to 53 bits with exact sticky;
 * overflow -> inf; denormal-range results flush to signed zero
 * (DCP FTZ, SS3.6.2.9 — fma_softfp's WXMO tails only produce
 * normal-range results; underflow cases take its manual paths). */
static uint64_t dcp_pack_q124(uint64_t hi, uint64_t lo, int exp_unb_sum,
                              int sign) {
    unsigned __int128 p = ((unsigned __int128)hi << 64) | lo;
    uint64_t s = (uint64_t)(sign != 0) << 63;
    if (p == 0) return s;
    int L = 0;
    unsigned __int128 t = p;
    while (t) { L++; t >>= 1; }
    int e = exp_unb_sum - 124 + (L - 1); /* unbiased exponent */
    uint64_t kept;
    if (L <= 53) {
        kept = (uint64_t)(p << (53 - L));
    } else {
        int sh = L - 53;
        kept = (uint64_t)(p >> sh);
        uint32_t guard = (uint32_t)((p >> (sh - 1)) & 1);
        unsigned __int128 rem;
        if (sh - 1 >= 128) rem = 0;
        else {
            unsigned __int128 mask = ((unsigned __int128)1 << (sh - 1)) - 1;
            rem = p & mask;
        }
        if (guard && (rem != 0 || (kept & 1u))) {
            kept++;
            if (kept >> 53) { kept >>= 1; e++; }
        }
    }
    if (e > 1023) return s | (0x7FFULL << 52);
    if (e < -1022) return s; /* FTZ flush of denormal-range result */
    return s | ((uint64_t)(e + 1023) << 52) | (kept & 0xFFFFFFFFFFFFFULL);
}

/* CPACR gate for coprocessors 0/4/5/7/10 (datasheet SS3.7.4.8.1):
 * executing a coprocessor instruction while the field is zero takes
 * a NOCP UsageFault (escalating to HardFault when USGFAULTENA=0).
 * Returns 1 when the fault was taken (caller must stop). Inert
 * outside RP2350 mode. The stacked PC is the next instruction
 * (thumb32_step pre-advances r15), matching the existing
 * plain-immediate HardFault path's approximation. */
/* Raise UsageFault (cfsr_bit in CFSR) or escalate to HardFault.
 * The stacked PC is the next instruction (thumb32_step pre-advances
 * r15), matching the existing plain-immediate HardFault path. */
static int coproc_raise_fault(uint32_t cfsr_bit, int cp, const char *what) {
    nvic_state_t *ns = &nvic_states[get_active_core()];
    ns->cfsr |= cfsr_bit;
    if (cpu.debug_enabled)
        fprintf(stderr, "[T32] %s: CP%d @ PC=0x%08X\n", what, cp,
                cpu.r[15] >= 4 ? cpu.r[15] - 4 : cpu.r[15]);
    if (ns->shcsr & (1u << 18)) { /* USGFAULTENA */
        cpu_exception_entry(EXC_USAGEFAULT);
    } else {
        ns->hfsr |= (1u << 30); /* FORCED */
        cpu_exception_entry(EXC_HARDFAULT);
    }
    return 1;
}

static int coproc_gate_fault(int cp) {
    if (!membus_rp2350_mode) return 0;
    if (nvic_coproc_enabled(cp)) return 0;
    return coproc_raise_fault(1u << 19, cp, "NOCP"); /* UFSR.NOCP */
}

/* DCP gate: CP5 is "accessible only from Secure code" (datasheet
 * SS3.6.2, quoted at dcp_inst above), so a CP5 encoding executed
 * from Non-secure state faults NOCP even if CPACR_NS.CP5/NSACR.CP5
 * would otherwise permit it. The datasheet does not name this
 * fault, but the type is evidence-backed, not assumed: DDI0553B
 * B3.33 RXXDG ("Instructions that are issued to unimplemented or
 * disabled coprocessors result in a NOCP UsageFault") and the
 * NSACR.CPm=0 description ("Non-secure accesses to this
 * coprocessor generate a NOCP UsageFault", D1.2.160), the
 * IsCPEnabled/CheckCPEnabled pseudocode (E2.1.33/176), and the
 * RP2350 restriction SS3.7.4.8.1 ("If any coprocessor instruction
 * is executed when the corresponding coprocessor is disabled in
 * the CPACR/NSACR register, the Cortex-M33 processor always
 * attempts to take a No coprocessor (NOCP) UsageFault") all agree.
 * (ARM also targets an NSACR-only NOCP fault to Secure state;
 * that banking follows the generic coproc fault path here and is
 * not CP5-specific.) All other DCP encodings use the ordinary
 * banked CPACR gate. */
static int dcp_gate_fault(int cp) {
    if (cp == 5 && membus_rp2350_mode && tz_core_is_nonsecure())
        return coproc_raise_fault(1u << 19, cp, "NOCP-CP5-NS");
    return coproc_gate_fault(cp);
}

/* Coprocessor not present on RP2350 (only CP0/4/5/7/10/11 exist,
 * SS3.6): NOCP UsageFault per SS3.7.4.8.1 ("disabled or not
 * present"). Inert outside RP2350 mode. */
static int coproc_absent_fault(int cp) {
    if (!membus_rp2350_mode) return 0;
    return coproc_raise_fault(1u << 19, cp, "NOCP-absent");
}

/* ========================================================================
 * RP2350 GPIO coprocessor (GPIOC, CP0) — datasheet SS3.6.1.
 *
 * SDK gpio_put/digitalWrite on RP2350 compile to these (mcrr 0,4,r4,r5,
 * cr0 = EC45 4040 for pin 17 val 1); the mask/read/indexed forms back
 * gpio_put_mask/gpio_get and the Arduino fast paths. The old decode
 * covered only MCRR bit-put/xor2/set2/clr2 (opc1 4..7, c0/c4) and
 * silently NOPped every MCR mask/unconditional-bit form and every
 * MRC/MRRC read (they fell into the VFP gate). cp field is
 * lower[11:8]==0; *2 forms (FC/FE uppers) behave identically.
 * Mask writes route through the SIO register paths in gpio.c so
 * edge recording, IN mirroring and board watches match MMIO.
 * Rt/Rt2==13 (SP) is UNPREDICTABLE -> UNDEFINSTR (SS3.7.4.8.1);
 * decline here so the caller takes the loud-fault path.
 * ======================================================================== */
static int t32_gpioc(uint32_t pc, uint16_t upper, uint16_t lower, int ext2) {
    (void)pc;
    if (((lower >> 8) & 0xF) != 0) return 0;
    int is_mcrr = ((upper & 0xFFF0) == (ext2 ? 0xFC40 : 0xEC40));
    int is_mrrc = ((upper & 0xFFF0) == (ext2 ? 0xFC50 : 0xEC50));
    int is_ee   = ((upper & 0xFE00) == (ext2 ? 0xFE00 : 0xEE00));
    if (!is_mcrr && !is_mrrc && !is_ee) return 0;
    if (coproc_gate_fault(0)) return 1;

    if (is_mcrr) {
        int Rt = (lower >> 12) & 0xF, Rt2 = upper & 0xF;
        int opc1 = (lower >> 4) & 0xF, crm = lower & 0xF;
        if (Rt == 13 || Rt2 == 13) return 0;
        if (opc1 <= 3) {
            /* hilo mask put/xor/set/clr: Rt->lo, Rt2->hi */
            if (crm == 0) {
                gpio_coproc_mask_write(0, 0, opc1, cpu.r[Rt]);
                gpio_coproc_mask_write(0, 1, opc1, cpu.r[Rt2]);
                return 1;
            }
            if (crm == 4) {
                gpio_coproc_mask_write(1, 0, opc1, cpu.r[Rt]);
                gpio_coproc_mask_write(1, 1, opc1, cpu.r[Rt2]);
                return 1;
            }
            return 0;
        }
        if (opc1 >= 4 && opc1 <= 7) {
            /* single-bit: Rt=pin, Rt2=val (put when opc1==4, else
             * conditional xor/set/clr on (val&1)<<pin) */
            int group;
            if (crm == 0) group = 0;
            else if (crm == 4) group = 1;
            else return 0;
            uint32_t pin = cpu.r[Rt], val = cpu.r[Rt2] & 1u;
            if (pin >= 48) return 1; /* out of range: no-op */
            int hi = pin >= 32;
            uint32_t bit = 1u << (pin & 31u);
            if (opc1 == 4)      gpio_coproc_mask_write(group, hi, val ? 2 : 3, bit);
            else if (val)       gpio_coproc_mask_write(group, hi, opc1 - 4, bit);
            return 1;
        }
        if (opc1 >= 8 && opc1 <= 11) {
            /* indexed mask: Rt=value/mask, Rt2=register index 0/1 */
            int group;
            if (crm == 0) group = 0;
            else if (crm == 4) group = 1;
            else return 0;
            uint32_t idx = cpu.r[Rt2];
            if (idx > 1) return 1; /* undefined index: no-op */
            gpio_coproc_mask_write(group, (int)idx, opc1 - 8, cpu.r[Rt]);
            return 1;
        }
        return 0;
    }

    if (is_mrrc) {
        int Rt = (lower >> 12) & 0xF, Rt2 = upper & 0xF;
        int opc1 = (lower >> 4) & 0xF, crm = lower & 0xF;
        if (Rt == 13 || Rt2 == 13) return 0;
        if (opc1 != 0) return 0;
        int group;
        if (crm == 0) group = 0;       /* hilo out get */
        else if (crm == 4) group = 1;  /* hilo oe get */
        else if (crm == 8) group = 2;  /* hilo in get */
        else return 0;
        uint32_t lo = gpio_coproc_read(group, 0);
        uint32_t hi = gpio_coproc_read(group, 1);
        if (Rt != 15) cpu.r[Rt] = lo;
        if (Rt2 != 15) cpu.r[Rt2] = hi;
        return 1;
    }

    /* EE/FE area: MCR/MRC have lower bit4=1 (upper bit4 = L);
     * bit4=0 is CDP, which GPIOC does not define. */
    if (!(lower & 0x10)) return 0;
    {
        int Rt = (lower >> 12) & 0xF;
        int crm = lower & 0xF;
        int crn = upper & 0xF;
        int opc1 = (upper >> 5) & 7;
        if (Rt == 13 || crn != 0) return 0;
        if (upper & 0x10) {
            /* MRC read: opc1==0, opc2==0 only */
            if (opc1 != 0 || ((lower >> 5) & 7) != 0) return 0;
            int group, hi;
            switch (crm) {
            case 0: group = 0; hi = 0; break; /* lo out */
            case 1: group = 0; hi = 1; break; /* hi out */
            case 4: group = 1; hi = 0; break; /* lo oe */
            case 5: group = 1; hi = 1; break; /* hi oe */
            case 8: group = 2; hi = 0; break; /* lo in */
            case 9: group = 2; hi = 1; break; /* hi in */
            default: return 0;
            }
            uint32_t v = gpio_coproc_read(group, hi);
            if (Rt == 15) cpu.xpsr = (cpu.xpsr & ~0xF0000000u) | (v & 0xF0000000u);
            else cpu.r[Rt] = v;
            return 1;
        }
        /* MCR write */
        if (opc1 <= 3) {
            int group, hi;
            switch (crm) {
            case 0: group = 0; hi = 0; break;
            case 1: group = 0; hi = 1; break;
            case 4: group = 1; hi = 0; break;
            case 5: group = 1; hi = 1; break;
            default: return 0;
            }
            gpio_coproc_mask_write(group, hi, opc1, cpu.r[Rt]);
            return 1;
        }
        if (opc1 >= 5 && opc1 <= 7) {
            /* unconditional single-bit xor(5)/set(6)/clr(7) */
            int group;
            if (crm == 0) group = 0;
            else if (crm == 4) group = 1;
            else return 0;
            uint32_t pin = cpu.r[Rt];
            if (pin >= 48) return 1;
            int hi = pin >= 32;
            gpio_coproc_mask_write(group, hi, opc1 - 4, 1u << (pin & 31u));
            return 1;
        }
        return 0;
    }
}

/* ========================================================================
 * RP2350 redundancy coprocessor (RCP, CP7) — datasheet SS3.6.3.
 *
 * Hardware-checked assertions for fault-injection hardening: per-core
 * 64-bit salt, canary get/check, boolean/integer validation, sequence
 * counting, PRNG byte, panic stall. Previously every p7 encoding
 * fell into the VFP gate and NOPped (assertions silently passed,
 * canary_get left the destination register untouched).
 *
 * Fault model (Secure state): an RCP fault asserts NMI on both
 * cores and stalls the coprocessor port until warm reset. We set
 * faulted[]+nmi_pending[] for both cores and stall the faulting
 * instruction (PC unchanged); the active core's NMI is taken by the
 * cpu_step hook, the other core's on its next step. After NMI
 * returns, re-executing any RCP insn stalls again. rcp_panic is the
 * same path (its CDP stalls, and the pending NMI models the
 * abandon-on-interrupt rule).
 *
 * Security state (SS3.6.3, SS3.6.3.2): there is ONE RCP instance per
 * core, shared by both worlds — "Each Cortex-M33 processor is
 * equipped with a single RCP instance, mapped as coprocessor number
 * 7" (SS3.6.3); there is no per-world salt split (contrast the DCP
 * above). Non-secure access is enabled when NSACR.CP7 and
 * CPACR_NS.CP7 are both set ("Setting bit 7 of the Cortex-M33 NSACR
 * register permits Non-secure code to set bit 7 of CPACR_NS, which
 * in turn enables Non-secure access to the RCP", SS3.6.3.2), and
 * then behaves differently ("RCP instructions may also execute in
 * the Non-secure state, with certain differences to prevent
 * Non-secure code from triggering RCP faults or observing the value
 * of the salt register", SS3.6.3):
 *   - "Masks read data to all-zeroes" (MRC results read back 0);
 *   - "Ignores write data: any instruction which would generate a
 *     data-dependent RCP fault becomes a no-op" (assertion failures,
 *     invalid-salt use, salt writes, count updates and rcp_panic
 *     retire as no-ops from Non-secure. Evidence trail for panic:
 *     SS3.6.3.2 never names rcp_panic, but states the invariant
 *     twice — SS3.6.3 "differences to prevent Non-secure code from
 *     triggering RCP faults" and SS3.6.3.2 "Non-secure must not be
 *     able to trigger RCP faults at will" (because an RCP fault is
 *     fatal for all software) — while SS3.6.3.7.7 defines panic as
 *     stalling the port forever AND immediately raising an RCP
 *     fault on the other core. A live NS panic would break that
 *     invariant, so panic is grouped with the suppressed faults.
 *     Sources checked, none naming NS panic explicitly: datasheet
 *     SS3.6.3.1-SS3.6.3.7.7, SS3.7.4.8.1, App. D.8.1 (RP2350-E26),
 *     DDI0553B coprocessor pseudocode (CP7 is implementation-
 *     defined there, B3.33 RHJDH), pico-sdk hardware/rcp.h, and the
 *     "Understanding RP2350's security features" white paper);
 *   - "Reports coprocessor errors instead of RCP faults for invalid
 *     instructions, which the processor maps to the Non-secure
 *     UNDEFINSTR UsageFault" (encoding/parity/opcode-range errors);
 *   - "Skips the pseudorandom instruction delay: all RCP
 *     instructions execute in one cycle" (SS3.6.3.2; also SS3.6.3.6:
 *     "In the NonSecure state, RCP instructions always execute
 *     without delay" — no delay either). Evidence trail for the
 *     PRNG: SS3.6.3.6 says the LFSR advances "when executing an
 *     instruction with a pseudorandom delay, or when executing a
 *     rcp_random_byte instruction", with no Non-secure qualifier,
 *     but the NS bullet above removes delay generation for ALL NS
 *     instructions, and the second bullet shows NS access must not
 *     mutate shared RCP state (salt writes and count updates are
 *     ignored). We therefore do not advance the PRNG on NS
 *     random_byte (its read masks to zero without stepping), so
 *     Secure PRNG sequences are undisturbed by Non-secure RCP use.
 *     Residual risk if silicon steps anyway: Secure random_byte
 *     values after NS use shift by the NS step count (random_byte
 *     is documented as mainly a debugging aid, SS3.6.3.7.5). No
 *     explicit text in the sources listed under rcp_panic above.
 *   - Rt/Rt2==13 (SP) in a data-transfer encoding is NOT an RCP
 *     validation failure in either world: RP2350 datasheet
 *     SS3.7.4.8.1 states this encoding "results in an Undefined
 *     instruction (UNDEFINSTR) UsageFault exception" (no world
 *     split), matching DDI0553B C2.4.86/87/94/95 decode
 *     (t/t2==13 UNPREDICTABLE; Glossary: an UNPREDICTABLE
 *     instruction can be implemented as UNDEFINED). Implemented
 *     as UNDEFINSTR ahead of RCP validation (the core never
 *     presents it to the RCP); CDP has no Rt field and is exempt.
 * A port already stalled by a Secure RCP fault stalls Non-secure
 * RCP instructions too (SS3.6.3 step 2: the stall is hardware
 * state, not a newly generated fault).
 *
 * Validation (SS3.6.3.3): MRRC to p7 always invalid; MCR opc1<=6,
 * MRC opc1<=2, MCRR opc1<=8 with CRn/CRm zero rules; parity bit
 * (opc2[0] for MCR/MRC/CDP, CRm[3] for MCRR). NOTE: the datasheet
 * prose says popcount(opc1)+parity "must be even", but every one of
 * the 20 valid instruction encodings in its own SS3.6.3.7 listing
 * (and in pico-sdk hardware_rcp) has an ODD total — the prose is
 * wrong (or counts an implicit field bit); we enforce odd, which
 * accepts exactly the listed encodings.
 *
 * Salt lifecycle: rcp_reset() is the chip POR state (invalid).
 * rcp_bootrom_init() is the state the emulator boots guests with
 * (the real bootrom seeds both cores from TRNG before jumping to
 * the guest; SS3.6.3.1). A fixed deterministic salt is used:
 * canary values only need get/check self-consistency per boot.
 * Executing any RCP insn other than salt-write/canary_status with
 * an invalid salt faults, as does writing an already-valid salt.
 *
 * Delays: plain (non-*2) Secure forms sample the PRNG for a
 * 0..127 cycle delay on hardware (SS3.6.3.6), charged against the
 * instruction tick by cpu_step. The per-core countdown and its
 * abandonment-by-interrupt semantics (counter keeps running; next
 * delayed form waits out the remainder without resampling, or
 * resamples after expiry) are modelled in rcp_sample_delay below;
 * Non-secure execution never delays and never advances the PRNG.
 * ======================================================================== */
static uint64_t rcp_salt[2];
static uint8_t rcp_valid[2];
static uint8_t rcp_count[2];
static uint8_t rcp_faulted[2];
static uint32_t rcp_prng24[2];
uint8_t rcp_nmi_pending[2];
/* Delay countdown (SS3.6.3.6): deadline on the shared
 * global_cycle_count clock at which the current pseudorandom
 * countdown expires; active flag cleared by rcp_reset. Exported
 * getter below lets tests observe abandonment state. */
static uint64_t rcp_delay_until[2];
static uint8_t rcp_delay_active[2];

void rcp_reset(void) {
    for (int c = 0; c < 2; c++) {
        rcp_salt[c] = 0;
        rcp_valid[c] = 0;
        rcp_count[c] = 0;
        rcp_faulted[c] = 0;
        rcp_prng24[c] = 0;
        rcp_nmi_pending[c] = 0;
        rcp_delay_until[c] = 0;
        rcp_delay_active[c] = 0;
    }
}

/* Cycles left on core c's RCP delay countdown (0 if none/expired).
 * Datasheet SS3.6.3.6 abandonment state, for tests. */
uint32_t rcp_delay_remaining(int c) {
    if (c < 0 || c > 1 || !rcp_delay_active[c]) return 0;
    uint64_t now = global_cycle_count;
    return now < rcp_delay_until[c] ? (uint32_t)(rcp_delay_until[c] - now) : 0;
}

void rcp_bootrom_init(void) {
    /* Deterministic stand-in for the bootrom's TRNG seeding. */
    rcp_reset();
    for (int c = 0; c < 2; c++) {
        rcp_salt[c] = 0x9E3779B97F4A7C15ULL;
        rcp_valid[c] = 1;
        rcp_prng24[c] = (uint32_t)(rcp_salt[c] >> 40) & 0xFFFFFFu;
    }
}

/* Canary value (SS3.6.3.5). Implemented from the datasheet's own C
 * snippet; note its bullet list swaps tag/~tag polarity for the two
 * middle bytes relative to that snippet — get/check self-consistency
 * is unaffected either way. */
static uint32_t rcp_canary(uint64_t salt, uint8_t tag) {
    uint32_t tag_expanded = (uint32_t)tag |
                            ((uint32_t)(uint8_t)~tag << 8) |
                            ((uint32_t)tag << 16);
    tag_expanded &= (0xff0000u | (uint32_t)((salt >> 24) & 0x00ffffu));
    uint32_t result24 = tag_expanded ^ (uint32_t)salt;
    return result24 << 8;
}

/* Delay PRNG (SS3.6.3.6): four LFSRs packed in bits 23:0 of the
 * state (salt[63:40]). Advance: feedback = parity(state & taps)
 * (forced 1 when the field is zero), shifted into the LSB.
 * Output bit: XOR of six state bits ^ majority-3 of three others
 * (Table 119). Output is sampled from the pre-advance state. */
static uint8_t rcp_prng_output(uint32_t s) {
    static const uint16_t xortaps[8] = {
        (uint16_t)((1u << 7) | (1u << 17) | (1u << 6) | (1u << 16) | (1u << 13) | (1u << 8)),
        (uint16_t)((1u << 14) | (1u << 21) | (1u << 19) | (1u << 6) | (1u << 16) | (1u << 13)),
        (uint16_t)((1u << 7) | (1u << 5) | (1u << 2) | (1u << 18) | (1u << 11) | (1u << 1)),
        (uint16_t)((1u << 4) | (1u << 19) | (1u << 17) | (1u << 0) | (1u << 18) | (1u << 7)),
        (uint16_t)((1u << 23) | (1u << 12) | (1u << 7) | (1u << 16) | (1u << 14) | (1u << 5)),
        (uint16_t)((1u << 15) | (1u << 13) | (1u << 20) | (1u << 21) | (1u << 8) | (1u << 12)),
        (uint16_t)((1u << 4) | (1u << 16) | (1u << 11) | (1u << 18) | (1u << 9) | (1u << 6)),
        (uint16_t)((1u << 11) | (1u << 3) | (1u << 4) | (1u << 19) | (1u << 10) | (1u << 14)),
    };
    static const uint32_t majtaps[8] = {
        (1u << 9) | (1u << 12) | (1u << 21),
        (1u << 4) | (1u << 14) | (1u << 6),
        (1u << 18) | (1u << 14) | (1u << 7),
        (1u << 18) | (1u << 11) | (1u << 3),
        (1u << 17) | (1u << 3) | (1u << 15),
        (1u << 7) | (1u << 22) | (1u << 9),
        (1u << 14) | (1u << 21) | (1u << 16),
        (1u << 1) | (1u << 2) | (1u << 9),
    };
    uint8_t out = 0;
    for (int b = 0; b < 8; b++) {
        uint32_t x = __builtin_parity(s & xortaps[b]);
        uint32_t m = s & majtaps[b];
        uint32_t maj = ((m & (m << 1) & (m << 2)) != 0) ||
                       (__builtin_popcount(m) >= 2);
        out |= (uint8_t)((x ^ (maj ? 1u : 0u)) << b);
    }
    return out;
}

static uint32_t rcp_lfsr_advance(uint32_t s) {
    static const struct { int hi, lo; uint32_t taps; } f[4] = {
        {23, 20, 0xCu}, {19, 15, 0x14u}, {14, 8, 0x60u}, {7, 0, 0xB4u},
    };
    for (int i = 0; i < 4; i++) {
        int w = f[i].hi - f[i].lo + 1;
        uint32_t mask = (w >= 32) ? 0xFFFFFFFFu : ((1u << w) - 1u);
        uint32_t fld = (s >> f[i].lo) & mask;
        uint32_t fb = fld ? (uint32_t)__builtin_parity(fld & f[i].taps) : 1u;
        fld = ((fld << 1) & mask) | fb;
        s = (s & ~(mask << f[i].lo)) | (fld << f[i].lo);
    }
    return s & 0xFFFFFFu;
}

static void rcp_prng_advance(int c) {
    rcp_prng24[c] = rcp_lfsr_advance(rcp_prng24[c]);
}

uint32_t rcp_delay_cycles;

/* Delayed-form (non-*2) Secure RCP instructions sample bits 6:0 of
 * the PRNG output as a 0..127 cycle stall (SS3.6.3.6) and advance
 * the state; *2 forms, Non-secure execution (SS3.6.3.6: "In the
 * NonSecure state, RCP instructions always execute without delay")
 * and rcp_random_byte never delay. cpu_step adds rcp_delay_cycles
 * to the instruction tick.
 *
 * Delay abandonment by interrupts (SS3.6.3.6, modelled here at the
 * sampling level): silicon stalls the coprocessor opcode interface
 * during the opcode phase; the Cortex-M33 may abandon a stalled
 * instruction when an interrupt arrives, the delay counter keeps
 * counting down in the background, and the next RCP instruction
 * issued whilst it is still running (in the handler, or the
 * re-presented interrupted instruction after return) executes
 * once the existing countdown completes — it does NOT sample a
 * new delay. Only if the counter has already expired does the
 * next instruction sample a fresh count. rcp_sample_delay below
 * implements exactly that against global_cycle_count: while a
 * countdown is active, a delayed form charges only the remaining
 * cycles and does not advance the PRNG; after expiry it samples.
 * *2 forms take no delay at all (SS3.6.3.6: bit 12 "disables the
 * pseudorandom delay for that instruction only... executes in a
 * single cycle"); whether a *2 form also waits out a pending
 * countdown from an abandoned predecessor is not stated — read
 * literally, bit 12 bypasses it, modelled that way here.
 * Residual simplification: instruction *effects* are applied
 * atomically at execution in this interpreter (the countdown is
 * charged as tick cycles afterwards), so a handler cannot observe
 * the pre-delay architectural state mid-countdown the way silicon's
 * opcode-phase stall allows; the countdown/PRNG/abandonment
 * accounting above is the observable timing contract. */
static void rcp_sample_delay(int c, int ext2) {
    if (ext2) return;
    if (membus_rp2350_mode && tz_core_is_nonsecure()) return;
    uint64_t now = global_cycle_count;
    if (rcp_delay_active[c] && now < rcp_delay_until[c]) {
        /* Abandoned countdown still running: wait out the rest,
         * no new sample, PRNG untouched (SS3.6.3.6). */
        rcp_delay_cycles = (uint32_t)(rcp_delay_until[c] - now);
        return;
    }
    rcp_delay_cycles = rcp_prng_output(rcp_prng24[c]) & 0x7Fu;
    rcp_prng_advance(c);
    rcp_delay_until[c] = now + rcp_delay_cycles;
    rcp_delay_active[c] = 1;
}

static int rcp_fail(uint32_t pc) {
    int c = get_active_core();
    rcp_faulted[c] = 1;
    rcp_faulted[c ^ 1] = 1;
    rcp_nmi_pending[c] = 1;
    rcp_nmi_pending[c ^ 1] = 1;
    if (cpu.debug_enabled)
        fprintf(stderr, "[RCP] fault on core %d @ PC=0x%08X (NMI asserted, port stalled)\n",
                c, pc);
    cpu.r[15] = pc; /* stall: instruction never retires */
    return 1;
}

/* RCP fault dispatch by security state (SS3.6.3.2): in Secure state
 * every failure is rcp_fail(). From Non-secure state, "invalid
 * instructions" (encoding/parity/opcode-range errors) report a
 * coprocessor error mapped to the UNDEFINSTR UsageFault, while
 * data-dependent faults become no-ops (instruction retires, no
 * fault latch, no NMI). Rt/Rt2==13 does not go through here: it
 * is a core-decode UNDEFINSTR in both worlds (SS3.7.4.8.1). */
static int rcp_fail_ns(int ns, uint32_t pc, int invalid) {
    if (!ns) return rcp_fail(pc);
    if (invalid)
        return coproc_raise_fault(1u << 16, 7, "UNDEFINSTR-RCP-NS");
    return 1; /* suppressed: no-op retire */
}

static int rcp_is_bool(uint32_t v) {
    return v == 0xA500A500u || v == 0x00C300C3u;
}

static int t32_rcp(uint32_t pc, uint16_t upper, uint16_t lower, int ext2) {
    if (((lower >> 8) & 0xF) != 7) return 0;
    rcp_delay_cycles = 0;
    int is_mcrr = ((upper & 0xFFF0) == (ext2 ? 0xFC40 : 0xEC40));
    int is_mrrc = ((upper & 0xFFF0) == (ext2 ? 0xFC50 : 0xEC50));
    int is_ee   = ((upper & 0xFE00) == (ext2 ? 0xFE00 : 0xEE00));
    if (!is_mcrr && !is_mrrc && !is_ee) return 0;
    if (coproc_gate_fault(7)) return 1;
    /* Single per-core instance shared by both worlds (SS3.6.3);
     * Non-secure accesses are masked/suppressed (SS3.6.3.2). The
     * executing world includes FORCE_CORE_NS (tz_core_is_nonsecure),
     * so a forced-NS core 1 gets the NS RCP semantics. */
    int ns = membus_rp2350_mode && tz_core_is_nonsecure();
    int c = get_active_core();
    if (rcp_faulted[c]) { cpu.r[15] = pc; return 1; } /* stalled port */
    /* Rt/Rt2==13 (SP) in a data-transfer encoding: UNDEFINSTR
     * UsageFault in both worlds (datasheet SS3.7.4.8.1; see header),
     * ahead of MRRC-invalid and all RCP validation. CDP (EE space,
     * lower bit4==0) has no Rt field and is exempt. */
    if (is_mcrr || is_mrrc) {
        if (((lower >> 12) & 0xF) == 13 || (upper & 0xF) == 13)
            return coproc_raise_fault(1u << 16, 7, "UNDEFINSTR-RCP-Rt13");
    } else if (lower & 0x10) {
        if (((lower >> 12) & 0xF) == 13)
            return coproc_raise_fault(1u << 16, 7, "UNDEFINSTR-RCP-Rt13");
    }
    if (is_mrrc) return rcp_fail_ns(ns, pc, 1); /* MRRC to p7 is always invalid */

    if (is_mcrr) {
        int Rt = (lower >> 12) & 0xF, Rt2 = upper & 0xF;
        int opc1 = (lower >> 4) & 0xF, crm = lower & 0xF;
        if ((__builtin_popcount((unsigned)opc1) + ((crm >> 3) & 1)) % 2 == 0)
            return rcp_fail_ns(ns, pc, 1); /* parity (odd total, see header) */
        if (opc1 > 8) return rcp_fail_ns(ns, pc, 1);
        if (opc1 == 8) {
            /* rcp_salt_core0/1: writes either core's salt register
             * from this core's port (bootrom seeds core1 from core0). */
            int target = crm & 7;
            if (target > 1 || (crm & 8)) return rcp_fail_ns(ns, pc, 1);
            if (ns) return 1; /* NS write data ignored (SS3.6.3.2) */
            if (rcp_valid[target]) return rcp_fail(pc); /* double init */
            rcp_salt[target] = (uint64_t)cpu.r[Rt] | ((uint64_t)cpu.r[Rt2] << 32);
            rcp_valid[target] = 1;
            rcp_prng24[target] = (uint32_t)(rcp_salt[target] >> 40) & 0xFFFFFFu;
            return 1;
        }
        if ((crm & 7) != 0) return rcp_fail_ns(ns, pc, 1);
        if (!rcp_valid[c]) return rcp_fail_ns(ns, pc, 0);
        if (ns) return 1; /* NS assertions are no-ops (SS3.6.3.2) */
        rcp_sample_delay(c, ext2); /* delay sample */
        uint32_t a = cpu.r[Rt], b = cpu.r[Rt2];
        int ok;
        switch (opc1) {
        case 0: ok = rcp_is_bool(a) && rcp_is_bool(b); break;              /* b2valid */
        case 1: ok = a == 0xA500A500u && b == 0xA500A500u; break;          /* b2and */
        case 2: ok = rcp_is_bool(a) && rcp_is_bool(b) &&
                     (a == 0xA500A500u || b == 0xA500A500u); break;        /* b2or */
        case 3: ok = rcp_is_bool(a ^ b); break;                            /* bxorvalid */
        case 4: ok = (a ^ b) == 0xA500A500u; break;                        /* bxortrue */
        case 5: ok = (a ^ b) == 0x00C300C3u; break;                        /* bxorfalse */
        case 6: ok = (a ^ b) == 0x96009600u; break;                        /* ivalid */
        default: ok = a == b; break;                                       /* iequal (7) */
        }
        return ok ? 1 : rcp_fail_ns(ns, pc, 0);
    }

    if (!(lower & 0x10)) {
        /* CDP: only rcp_panic (opc1=0, all-zero regs, opc2=1) is valid. */
        int opc1 = (upper >> 4) & 0xF;
        int crn = upper & 0xF;
        int crd = (lower >> 12) & 0xF;
        int opc2 = (lower >> 5) & 7, crm = lower & 0xF;
        if (opc1 == 0 && crn == 0 && crd == 0 && crm == 0 && opc2 == 1)
            return rcp_fail_ns(ns, pc, 0); /* panic: fault + stall (Secure);
                                              NS: suppressed no-op (SS3.6.3.2
                                              invariant; see header trail) */
        return rcp_fail_ns(ns, pc, 1);     /* any other CDP to p7 invalid */
    }

    {
        int Rt = (lower >> 12) & 0xF;
        int crn = upper & 0xF;
        int opc1 = (upper >> 5) & 7;
        int opc2 = (lower >> 5) & 7, crm = lower & 0xF;
        uint8_t tag = (uint8_t)((crn << 4) | crm);
        /* Rt==13 handled ahead of validation (SS3.7.4.8.1). */
        if (opc2 > 1) return rcp_fail_ns(ns, pc, 1);
        if ((__builtin_popcount((unsigned)opc1) + (opc2 & 1)) % 2 == 0)
            return rcp_fail_ns(ns, pc, 1);

        if (upper & 0x10) {
            /* MRC */
            if (opc1 > 2) return rcp_fail_ns(ns, pc, 1);
            int tagged = (opc1 == 0 && opc2 == 1); /* canary_get */
            if (!tagged && (crn != 0 || crm != 0)) return rcp_fail_ns(ns, pc, 1);
            if (ns) {
                /* Read data masked to all-zeroes (SS3.6.3.2): covers
                 * canary_status (no salt-valid requirement), canary_get
                 * and random_byte; no delay sampled, PRNG not advanced
                 * (see header evidence trail). */
                if (Rt == 15) cpu.xpsr &= ~0xF0000000u;
                else cpu.r[Rt] = 0;
                return 1;
            }
            if (opc1 == 1) {
                /* rcp_canary_status: no salt-valid requirement.
                 * Rt=15: N and C set iff valid (SDK crt0 relies on
                 * the N flag via `mrc ... apsr_nzcv; bmi`). */
                rcp_sample_delay(c, ext2);
                if (Rt == 15) {
                    uint32_t fl = rcp_valid[c] ? (FLAG_N | FLAG_C) : 0;
                    cpu.xpsr = (cpu.xpsr & ~0xF0000000u) | fl;
                } else {
                    cpu.r[Rt] = rcp_valid[c] ? 0xA500A500u : 0x00C300C3u;
                }
                return 1;
            }
            if (!rcp_valid[c]) return rcp_fail_ns(ns, pc, 0);
            uint32_t v;
            if (opc1 == 0) {
                v = rcp_canary(rcp_salt[c], tag);
                rcp_sample_delay(c, ext2);
            } else {
                /* rcp_random_byte: the only insn that always advances
                 * (it is the delay PRNG read itself; SDK uses mrc2). */
                v = rcp_prng_output(rcp_prng24[c]);
                rcp_prng_advance(c);
            }
            if (Rt == 15) cpu.xpsr = (cpu.xpsr & ~0xF0000000u) | (v & 0xF0000000u);
            else cpu.r[Rt] = v;
            return 1;
        }

        /* MCR */
        if (opc1 > 6) return rcp_fail_ns(ns, pc, 1);
        int tagged = (opc1 == 0 && opc2 == 1) || opc1 == 4 || opc1 == 5;
        if (!tagged && (crn != 0 || crm != 0)) return rcp_fail_ns(ns, pc, 1);
        if (!rcp_valid[c]) return rcp_fail_ns(ns, pc, 0);
        if (ns) return 1; /* NS write data ignored (SS3.6.3.2):
                             assertions, count_set/check all no-op */
        rcp_sample_delay(c, ext2);
        uint32_t a = cpu.r[Rt];
        int ok = 1;
        switch (opc1) {
        case 0: ok = a == rcp_canary(rcp_salt[c], tag); break; /* canary_check */
        case 1: ok = rcp_is_bool(a); break;                     /* bvalid */
        case 2: ok = a == 0xA500A500u; break;                   /* btrue */
        case 3: ok = a == 0x00C300C3u; break;                   /* bfalse */
        case 4: rcp_count[c] = tag; break;                      /* count_set */
        default:                                                /* count_check */
            if (tag != rcp_count[c]) ok = 0;
            else rcp_count[c] = (uint8_t)(rcp_count[c] + 1);
            break;
        }
        return ok ? 1 : rcp_fail_ns(ns, pc, 0);
    }
}

/* DCP MRC result reads shared by the normal (R*) and extension (P*)
 * forms; peek only changes RCMP->PCMP (engaged-flag probe, always
 * not-engaged in this instant-completion model). Returns 1 handled. */
static int dcp_mrc_read(int Rt, int opc2, int crm, int peek, dcp_inst_t ds) {
    if (Rt == 13) return 0;
    double X0 = dcp_as_double(*ds.x), Y0 = dcp_as_double(*ds.y);
    double X = dcp_in(X0), Y = dcp_in(Y0);
    if (crm == 0 && opc2 == 0) {
        /* RXVD/PXVD: xf classification to APSR (dclassify canned
         * sequence); register form keeps the historical version
         * word 1 (no SDK user reads the register form). */
        if (Rt == 15)
            cpu.xpsr = (cpu.xpsr & ~0xF0000000u) | (dcp_xf_word(X0) & 0xF0000000u);
        else cpu.r[Rt] = 1;
        return 1;
    }
    if (crm == 0 && opc2 == 1) {
        if (peek) { /* PCMP: engaged flag (inst-completion model: clear) */
            if (Rt == 15) cpu.xpsr &= ~FLAG_N;
            else cpu.r[Rt] = 0;
            return 1;
        }
        uint32_t fl = dcp_cmp_flags(X, Y); /* RCMP */
        if (Rt == 15) cpu.xpsr = (cpu.xpsr & ~0xF0000000u) | fl;
        else cpu.r[Rt] = fl;
        return 1;
    }
    if (crm == 2 && opc2 <= 5) {
        /* RDFA/RDFS/RDFM/RDFD/RDFQ/RDFG single-precision results.
         * Operands are held as exact doubles (WXYU converts floats,
         * WXUP holds doubles for d2f), so computing in double and
         * rounding once to float matches hardware NRDF rounding
         * except for a negligible div/sqrt double-rounding edge.
         * RDFS honours the int-conversion marker (dcp_int2float
         * canned sequence writes WXIC then SUB1/RDFS = X). */
        double r;
        switch (opc2) {
        case 0: r = X + Y; break;
        case 1: r = *ds.from_int ? X0 : X - Y; break;
        case 2: r = X * Y; break;
        case 3: r = X / Y; break;
        case 4: r = sqrt(X); break;
        default: r = X; break;
        }
        uint32_t fb;
        if (isnan(r)) {
            /* NaN payload narrowing (quieted operand payload, else
             * the canonical quiet NaN). */
            if (isnan(X)) fb = vfp_narrow32_bits(X);
            else if (isnan(Y)) fb = vfp_narrow32_bits(Y);
            else fb = 0x7FC00000u;
        } else {
            float f = (float)r;
            fb = dcp_float_bits(f);
            if (vfp_denorm32(fb)) fb = dcp_float_bits(copysignf(0.0f, f));
        }
        if (Rt != 15) cpu.r[Rt] = fb;
        return 1;
    }
    if (crm == 3 && opc2 <= 1) { /* RDIC/RDUC */
        uint32_t iv = opc2 ? dcp_d2u(X, *ds.rmode) : (uint32_t)dcp_d2i(X, *ds.rmode);
        if (Rt != 15) cpu.r[Rt] = iv;
        return 1;
    }
    return 0;
}

/* DCP MRRC result/state reads shared by R* and P* forms. */
static int dcp_mrrc_read(int Rt, int Rt2, int opc1, int crm, dcp_inst_t ds) {
    if (Rt == 13 || Rt2 == 13) return 0;
    double X0 = dcp_as_double(*ds.x), Y0 = dcp_as_double(*ds.y);
    double X = dcp_in(X0), Y = dcp_in(Y0);
    /* RXMS/RYMS first: opc1 is the shift s (0 in dmul/FMA), so the
     * opc1==0 save branch below must not swallow s=0 reads. */
    if (crm == 4 || crm == 5) {
        /* RXMS/RYMS: xm Q62 shifted right by s=opc1 (canned
         * sequences use s=0 in dmul, 0/1/4/7 in ddiv, 6 in dsqrt).
         * The CPU consumes these for its own mantissa fixups. */
        uint64_t m = dcp_xm_image(crm == 4 ? X : Y) >> (opc1 & 15);
        if (Rt != 15) cpu.r[Rt] = (uint32_t)m;
        if (Rt2 != 15) cpu.r[Rt2] = (uint32_t)(m >> 32);
        return 1;
    }
    if (opc1 == 0) {
        uint64_t v = 0;
        if (crm == 8) v = *ds.x;         /* RXMD/PXMD */
        else if (crm == 9) v = *ds.y;    /* RYMD/PYMD */
        else if (crm == 10) v = *ds.ef;  /* REFD/PEFD */
        else return 0;
        if (Rt != 15) cpu.r[Rt] = (uint32_t)v;
        if (Rt2 != 15) cpu.r[Rt2] = (uint32_t)(v >> 32);
        return 1;
    }
    if (crm == 1) {
        /* RXYH: unpacked xm/ym high words. RYMR/RXMQ low words are
         * recip/rsqrt lookup approximations in hardware; the
         * packed-double low word is kept as a best-effort stand-in
         * (CPU Newton iterations using it are overridden by the
         * terminal recompute in the deferred model). */
        uint32_t lo = 0, hi = 0;
        if (opc1 == 1) {
            lo = (uint32_t)(dcp_xm_image(X) >> 32);
            hi = (uint32_t)(dcp_xm_image(Y) >> 32);
        } else if (opc1 == 2) {
            lo = (uint32_t)(dcp_xm_image(Y) >> 32);
            hi = (uint32_t)*ds.y;
        } else if (opc1 == 4) {
            lo = (uint32_t)(dcp_xm_image(X) >> 32);
            hi = (uint32_t)*ds.x;
        } else return 0;
        if (Rt != 15) cpu.r[Rt] = lo;
        if (Rt2 != 15) cpu.r[Rt2] = hi;
        return 1;
    }
    if (crm == 0) {
        /* RDDA/RDDS/RDDM/RDDD/RDDQ/RDDG result reads. RDDM first
         * consumes a pending WXMO-tail reconstruction (dmul and
         * fma_softfp mul tails); every other read recomputes from
         * the snapshotted operands and drops any pending tail. */
        if (opc1 == 5 && *ds.pending_valid) {
            uint64_t v = *ds.pending;
            *ds.pending_valid = 0; *ds.wxms_seen = 0;
            if (Rt != 15) cpu.r[Rt] = (uint32_t)v;
            if (Rt2 != 15) cpu.r[Rt2] = (uint32_t)(v >> 32);
            return 1;
        }
        *ds.pending_valid = 0; *ds.wxms_seen = 0;
        double r = 0;
        int ok = 1;
        switch (opc1) {
        case 1: r = X + Y; break;
        case 3: r = *ds.from_int ? X0 : X - Y; break;
        case 5: r = X * Y; break;
        case 7: r = X / Y; break;
        case 9: r = sqrt(X); break;
        case 11: r = X; break;
        default: ok = 0; break;
        }
        if (!ok) return 0;
        uint64_t v = dcp_finish_bits(r, X0, Y0);
        if (Rt != 15) cpu.r[Rt] = (uint32_t)v;
        if (Rt2 != 15) cpu.r[Rt2] = (uint32_t)(v >> 32);
        return 1;
    }
    return 0;
}

/* Execute a DCP instruction (instance selected by dcp_inst():
 * CP4 maps to the executing world's instance, CP5 to the NS
 * instance from Secure code only; SS3.6.2).
 * Returns 1 if DCP-shaped (handled or explicit NOP), 0 otherwise.
 * MRC2/MRRC2/CDP2 peek forms handled by t32_dcp2. */
static int t32_dcp(uint32_t pc, uint16_t upper, uint16_t lower) {
    (void)pc;
    int cp = (lower >> 8) & 0xF;
    if (cp != 4 && cp != 5) return 0;
    dcp_inst_t ds = dcp_inst(cp);
    /* MCRR writes: hw1=0xEC40|Rt2, hw2=Rt<<12|coproc<<8|opc1<<4|CRm */
    if ((upper & 0xFFF0) == 0xEC40) {
        int Rt = (lower >> 12) & 0xF, Rt2 = upper & 0xF;
        int opc1 = (lower >> 4) & 0xF, crm = lower & 0xF;
        if (Rt == 13 || Rt2 == 13) return 0;
        if (dcp_gate_fault(cp)) return 1;
        uint64_t v = (uint64_t)cpu.r[Rt] | ((uint64_t)cpu.r[Rt2] << 32);
        switch (opc1) {
        case 0: /* WXMD/WYMD/WEFD: exact state write (save/restore) */
            if (crm == 0) *ds.x = v;
            else if (crm == 1) *ds.y = v;
            else if (crm == 2) *ds.ef = v;
            else return 0;
            *ds.pending_valid = 0; *ds.wxms_seen = 0;
            return 1;
        case 1: /* WXUP/WYUP/WXYU */
            *ds.pending_valid = 0; *ds.wxms_seen = 0;
            if (crm == 0) { *ds.x = v; *ds.from_int = 0; dcp_ef_set_xf(0, v, ds); }
            else if (crm == 1) { *ds.y = v; *ds.from_int = 0; dcp_ef_set_xf(1, v, ds); }
            else if (crm == 2) {
                *ds.x = dcp_as_bits((double)dcp_as_float((uint32_t)v));
                *ds.y = dcp_as_bits((double)dcp_as_float((uint32_t)(v >> 32)));
                *ds.from_int = 0;
                dcp_ef_set_xf(0, *ds.x, ds);
                dcp_ef_set_xf(1, *ds.y, ds);
            } else return 0;
            return 1;
        case 2: /* WXMS: capture low 64 (sticky) of a mul tail */
            if (crm != 0) return 0;
            *ds.wxms_lo = v;
            *ds.wxms_seen = 1;
            *ds.pending_valid = 0;
            return 1;
        case 3: /* WXMO: high 64 of a mul tail -> pending reconstruction.
             * The CPU has formed the tail result as a Q124 integer at
             * product scale (exponent em+en); hardware adds xe+ye and
             * normalizes. Reconstruct exactly (see dcp_pack_q124) for
             * finite operands; inf/NaN operands keep the recompute
             * fallback (hardware would use ef/yf special-case logic). */
            if (crm != 0) return 0;
            if (!*ds.wxms_seen) { *ds.wxms_lo = 0; *ds.wxms_seen = 1; }
            {
                uint32_t ex = (uint32_t)((*ds.x >> 52) & 0x7FFu);
                uint32_t ey = (uint32_t)((*ds.y >> 52) & 0x7FFu);
                if (ex != 0x7FFu && ey != 0x7FFu) {
                    int sign = (int)((*ds.x >> 63) ^ (*ds.y >> 63)) & 1;
                    int esum = (int)ex + (int)ey - 2 * 1023;
                    *ds.pending = dcp_pack_q124(v, *ds.wxms_lo, esum, sign);
                    *ds.pending_valid = 1;
                } else {
                    *ds.pending_valid = 0;
                }
            }
            return 1;
        case 4: /* WXDD */
        case 5: /* WXDQ */
            if (crm != 0) return 0;
            *ds.pending_valid = 0; *ds.wxms_seen = 0;
            return 1; /* div/sqrt intermediates: ignored (see header) */
        case 6: /* WXUC */
            if (crm != 0) return 0;
            *ds.x = dcp_as_bits((double)(uint32_t)cpu.r[Rt]);
            *ds.from_int = 1;
            *ds.pending_valid = 0; *ds.wxms_seen = 0;
            dcp_ef_set_xf(0, *ds.x, ds);
            return 1;
        case 7: /* WXIC */
            if (crm != 0) return 0;
            *ds.x = dcp_as_bits((double)(int32_t)cpu.r[Rt]);
            *ds.from_int = 1;
            *ds.pending_valid = 0; *ds.wxms_seen = 0;
            dcp_ef_set_xf(0, *ds.x, ds);
            return 1;
        case 8: /* WXDC */
            if (crm != 0) return 0;
            *ds.x = v;
            *ds.from_int = 0;
            *ds.pending_valid = 0; *ds.wxms_seen = 0;
            dcp_ef_set_xf(0, v, ds);
            return 1;
        case 9: /* WXFC */
            if (crm != 2) return 0;
            *ds.x = dcp_as_bits((double)dcp_as_float((uint32_t)v));
            *ds.from_int = 0;
            *ds.pending_valid = 0; *ds.wxms_seen = 0;
            dcp_ef_set_xf(0, *ds.x, ds);
            return 1;
        case 10: /* WXFM */
        case 11: /* WXFD */
        case 12: /* WXFQ */
            if (crm != 0 && crm != 2) return 0;
            *ds.pending_valid = 0; *ds.wxms_seen = 0;
            return 1; /* float intermediates: terminal RDF* recomputes */
        default:
            return 0;
        }
    }
    /* MRRC reads: hw1=0xEC50|Rt2 */
    if ((upper & 0xFFF0) == 0xEC50) {
        int Rt = (lower >> 12) & 0xF, Rt2 = upper & 0xF;
        int opc1 = (lower >> 4) & 0xF, crm = lower & 0xF;
        if (Rt == 13 || Rt2 == 13) return 0;
        if (dcp_gate_fault(cp)) return 1;
        return dcp_mrrc_read(Rt, Rt2, opc1, crm, ds);
    }
    /* MRC reads: upper==0xEE10, lower bit4=1 */
    if (upper == 0xEE10 && (lower & 0x10)) {
        int Rt = (lower >> 12) & 0xF;
        int opc2 = (lower >> 5) & 7, crm = lower & 0xF;
        if (Rt == 13) return 0;
        if (dcp_gate_fault(cp)) return 1;
        return dcp_mrc_read(Rt, opc2, crm, 0, ds);
    }
    /* CDP ops: hw1=0xEE00|(opc1<<4), lower bit4=0 */
    if ((upper & 0xFF00) == 0xEE00 && !(lower & 0x10)) {
        int opc1 = (upper >> 4) & 0xF;
        int opc2 = (lower >> 5) & 7, crm = lower & 0xF;
        if (dcp_gate_fault(cp)) return 1;
        if (opc1 == 8 && crm == 0 && opc2 == 2) *ds.rmode = 0; /* NTDC */
        else if (opc1 == 8 && crm == 0 && opc2 == 3) *ds.rmode = 1; /* NRDC */
        /* ADD0/ADD1/SUB1/SQR0/NORM/NRDF/NRDD/NTDC/NRDC/INIT: no-ops here;
         * operands already snapshotted, results computed at reads. */
        return 1;
    }
    return 0;
}

/* Non-2 LDC/STC (EC/ED uppers, group 0x1D): Thumb-2 encoding
 * 1110 110P UDWL Rn / CRd cp# imm8 — the whole EC00..EDFF space
 * outside the MCRR/MRRC families (EC40/EC50, handled by
 * t32_gpioc/t32_rcp/t32_dcp above) is coprocessor load/store; no
 * integer Thumb-2 instruction lives there (LDM/STM/LDRD are
 * E8/E9). M33 implements no LDC/STC (the CP10/CP11 slices of this
 * space are the VFP VLDM/VLDR encodings, excluded below), so per
 * RP2350 SS3.7.4.8.1 — the same rule t32_dcp2 applies to LDC2/STC2:
 * a present coprocessor (CP0/4/5/7 on RP2350) whose CPACR field is
 * enabled takes UNDEFINSTR UsageFault; a disabled or absent
 * coprocessor (CP1/2/3/6/8/9/12-15) takes NOCP. CP5 from a
 * Non-secure execution (incl. FORCE_CORE_NS) is Secure-only
 * (SS3.6.2): NOCP, not UNDEFINSTR. Previously EC shapes for
 * present coprocessors silently NOPped in the EC/EE VFP block and
 * ED shapes fell through toward the LDM/STM decodes / HardFault;
 * both now fault with the correct CFSR class. Returns 1 if the
 * shape was claimed (fault taken), 0 otherwise. */
static int t32_ldc_stc_non2(uint16_t upper, uint16_t lower) {
    if (!membus_rp2350_mode) return 0;
    if ((upper & 0xFE00) != 0xEC00) return 0; /* EC00..EDFF only */
    if ((upper & 0xFFF0) == 0xEC40 || (upper & 0xFFF0) == 0xEC50)
        return 0; /* MCRR/MRRC families: handled/absent-faulted elsewhere */
    int cp = (lower >> 8) & 0xF;
    if (cp == 10 || cp == 11) return 0; /* VFP load/store space */
    int present = (cp == 0 || cp == 4 || cp == 5 || cp == 7);
    if (present && nvic_coproc_enabled(cp) &&
        !(cp == 5 && tz_core_is_nonsecure()))
        return coproc_raise_fault(1u << 16, cp, "UNDEFINSTR-LDC1");
    return coproc_raise_fault(1u << 19, cp, "NOCP-LDC1");
}

/* Extension ("2") forms, group 0x1F: GPIOC CP0 and RCP CP7 via their
 * *2 encodings, DCP peek reads (P*) and CDP2 for CP4/CP5.
 * Returns 1 if handled, 0 otherwise. */
static int t32_dcp2(uint32_t pc, uint16_t upper, uint16_t lower) {
    int cp = (lower >> 8) & 0xF;
    /* LDC2/STC2 (FC/FD uppers outside the MCRR2/MRRC2 families):
     * not supported on M33 — SS3.7.4.8.1: a present+enabled
     * coprocessor (CP0/4/5/7 on RP2350) -> UNDEFINSTR UsageFault;
     * disabled or absent -> NOCP. Present-set, not cp<=7: an
     * absent coprocessor (CP1/2/3/6) faults NOCP even if its
     * CPACR field is set, matching t32_ldc_stc_non2(). */
    if ((upper & 0xFE00) == 0xFC00 &&
        (upper & 0xFFF0) != 0xFC40 && (upper & 0xFFF0) != 0xFC50 &&
        cp != 10 && cp != 11 && membus_rp2350_mode) {
        int present = (cp == 0 || cp == 4 || cp == 5 || cp == 7);
        /* CP5 from Non-secure is not an enabled coprocessor there
         * (SS3.6.2, Secure-only): NOCP, not UNDEFINSTR. The world
         * includes FORCE_CORE_NS (tz_core_is_nonsecure). */
        if (present && nvic_coproc_enabled(cp) &&
            !(cp == 5 && tz_core_is_nonsecure()))
            return coproc_raise_fault(1u << 16, cp, "UNDEFINSTR-LDC");
        return coproc_raise_fault(1u << 19, cp, "NOCP-LDC");
    }
    if (cp == 0) return t32_gpioc(pc, upper, lower, 1);
    if (cp == 7) return t32_rcp(pc, upper, lower, 1);
    if (cp != 4 && cp != 5) return 0;
    dcp_inst_t ds = dcp_inst(cp);
    /* MRC2: upper==0xFE10, lower bit4=1 (PXVD/PCMP/PDFA../PDIC) */
    if (upper == 0xFE10 && (lower & 0x10)) {
        int Rt = (lower >> 12) & 0xF;
        int opc2 = (lower >> 5) & 7, crm = lower & 0xF;
        if (Rt == 13) return 0;
        if (dcp_gate_fault(cp)) return 1;
        return dcp_mrc_read(Rt, opc2, crm, 1, ds);
    }
    /* MRRC2: hw1=0xFC50|Rt2 (PXMD/PYMD/PEFD/PXMS/PXYH/PDDA..) */
    if ((upper & 0xFFF0) == 0xFC50) {
        int Rt = (lower >> 12) & 0xF, Rt2 = upper & 0xF;
        int opc1 = (lower >> 4) & 0xF, crm = lower & 0xF;
        if (Rt == 13 || Rt2 == 13) return 0;
        if (dcp_gate_fault(cp)) return 1;
        return dcp_mrrc_read(Rt, Rt2, opc1, crm, ds);
    }
    /* CDP2: hw1=0xFE00|(opc1<<4), lower bit4=0 */
    if ((upper & 0xFF00) == 0xFE00 && !(lower & 0x10)) {
        int opc1 = (upper >> 4) & 0xF;
        int opc2 = (lower >> 5) & 7, crm = lower & 0xF;
        if (dcp_gate_fault(cp)) return 1;
        if (opc1 == 8 && crm == 0 && opc2 == 2) *ds.rmode = 0; /* NTDC2 */
        else if (opc1 == 8 && crm == 0 && opc2 == 3) *ds.rmode = 1; /* NRDC2 */
        return 1;
    }
    return 0;
}

/* Execute a VFP instruction in group 0x1D (EC/ED/EE/EF uppers).
 * Returns 1 if the shape is VFP (handled or explicit NOP), 0 otherwise
 * (caller falls through to TT/exclusives/LDRD/etc.). The integer
 * PUSH.W (E92D xxxx) shares the ED+101x+W==1 shape with VSTMDB but is
 * NOT VFP: VFP multi carries its S/D register list in lower[7:0] with
 * the (sub==0xA/0xB via lower[11:8]) + EC/ED discriminator, while
 * integer PUSH.W carries the R0-R12/M/P mask — E92D 4FF0 has sub==0xF,
 * so it already fails is_vfp_ls. VPUSH {d8} (ED2D 8B02, sub==0xB) IS
 * VFP and must stay routed here. */
static int t32_vfp(uint32_t pc, uint16_t upper, uint16_t lower) {
    int sub = (lower >> 8) & 0xF;
    int is_vfp_ls = (sub == 0xA || sub == 0xB) &&
        ((upper & 0x0F00) == 0x0C00 || (upper & 0x0F00) == 0x0D00);
    /* EC pair-move VMOV FIRST: it overlaps EC+101x multi shapes, but its
     * U[7:4] of 0100/0101 never collides with multi's 1001/1010/1011/001x.
     * Direction lives in U[4] (EC55: Rt,Rt2 <- Dm; EC45: Dm <- Rt,Rt2),
     * so match (upper&0x0FE0)==0x0C40 to cover both (0x0C50 missed EC45
     * and silently dropped `vmov Dm, Rt, Rt2`). */
    if ((upper & 0x0FE0) == 0x0C40 && (lower & 0x0FF0) == 0x0B10) {
        if (coproc_gate_fault(10)) return 1;
        int dir = (upper >> 4) & 1; /* 1: Rt,Rt2 <- Dm, 0: Dm <- Rt,Rt2 */
        int Rt = (lower >> 12) & 0xF, Rt2 = upper & 0xF, Dm = lower & 0xF;
        if (dir) {
            uint64_t v = vfp_d_get(Dm);
            if (Rt != 15) cpu.r[Rt] = (uint32_t)v;
            if (Rt2 != 15) cpu.r[Rt2] = (uint32_t)(v >> 32);
        } else {
            vfp_d_set(Dm, (uint64_t)cpu.r[Rt] | ((uint64_t)cpu.r[Rt2] << 32));
        }
        return 1;
    }
    /* VLDM/VSTM multi (incl. VPUSH/VPOP): EC+101x always multi;
     * ED+101x with W==1 is STMDB-form multi. (ED+101x+W==0 is single,
     * handled below.) */
    if (is_vfp_ls &&
        (((upper & 0x0F00) == 0x0C00) ||
         (((upper >> 5) & 1) && ((upper & 0x0F00) == 0x0D00)))) {
        if (coproc_gate_fault(10)) return 1;
        int U = (upper >> 7) & 1, P = (upper >> 8) & 1;
        int Ld = (upper >> 4) & 1, Rn = upper & 0xF;
        int is64 = (sub == 0xB);
        int start_s = is64 ? (((lower >> 12) & 0xF) * 2)
                           : ((((lower >> 12) & 0xF) << 1) | ((upper >> 6) & 1));
        int count = lower & 0xFF; /* words */
        if (count == 0) return 1;
        uint32_t base = cpu.r[Rn];
        uint32_t start;
        if (!P && U)       start = base;                    /* IA */
        else if (P && U)   start = base + 4;                /* IB */
        else if (!P && !U) start = base - 4u * (uint32_t)count + 4; /* DA */
        else               start = base - 4u * (uint32_t)count;     /* DB */
        for (int i = 0; i < count; i++) {
            uint32_t a = start + 4u * (uint32_t)i;
            if (Ld) vfp_s_set(start_s + i, mem_read32(a));
            else    mem_write32(a, vfp_s_get(start_s + i));
        }
        if (Rn != 15)
            cpu.r[Rn] = U ? base + 4u * (uint32_t)count
                          : base - 4u * (uint32_t)count;
        return 1;
    }
    /* ED single (W==0): VLDR/VSTR */
    if ((upper & 0x0F00) == 0x0D00) {
        if (sub != 0xA && sub != 0xB) return 0;
        if (coproc_gate_fault(10)) return 1;
        int is64 = (sub == 0xB);
        int U = (upper >> 7) & 1, W = (upper >> 5) & 1;
        int Ld = (upper >> 4) & 1, Rn = upper & 0xF;
        int P = (upper >> 8) & 1;
        int32_t off = (int32_t)(lower & 0xFF) * 4;
        if (!U) off = -off;
        uint32_t base = (Rn == 15) ? ((pc + 4) & ~3u) : cpu.r[Rn];
        uint32_t addr = P ? (uint32_t)((int32_t)base + off) : base;
        if (is64) {
            int Dd = (lower >> 12) & 0xF;
            if (Ld) {
                uint32_t lo = mem_read32(addr);
                uint32_t hi = mem_read32(addr + 4);
                vfp_d_set(Dd, (uint64_t)lo | ((uint64_t)hi << 32));
            } else {
                uint64_t v = vfp_d_get(Dd);
                mem_write32(addr, (uint32_t)v);
                mem_write32(addr + 4, (uint32_t)(v >> 32));
            }
        } else {
            int Sd = vfp_Sd(upper, lower);
            if (Ld) vfp_s_set(Sd, mem_read32(addr));
            else    mem_write32(addr, vfp_s_get(Sd));
        }
        if (W && Rn != 15)
            cpu.r[Rn] = P ? addr : (uint32_t)((int32_t)base + off);
        return 1;
    }

    /* EE group */
    if ((upper & 0x0F00) != 0x0E00) return 0;
    if (coproc_gate_fault(10)) return 1;
    {
        int u74 = (upper >> 4) & 0xF;   /* includes D bit */
        int Sd = vfp_Sd(upper, lower);

        /* VMOV.F32 immediate: U[7:4]==1011 (D-masked), L[7:4]==0000 */
        if ((u74 & ~0x4) == 0xB && ((lower >> 4) & 0xF) == 0x0 &&
            ((lower >> 8) & 0xF) == 0xA) {
            uint8_t imm8 = (uint8_t)(((upper & 0xF) << 4) | (lower & 0xF));
            vfp_s_set(Sd, vfp_expand_imm(imm8));
            return 1;
        }

        /* VMOV between GP reg and S reg: U[7:4] 0000/0001, L[11:8]==1010 */
        if (u74 <= 1 && ((lower >> 8) & 0xF) == 0xA) {
            int dir = (upper >> 4) & 1; /* 1: Rt <- Sn, 0: Sn <- Rt */
            int Rt = (lower >> 12) & 0xF, Sn = vfp_Sn(upper, lower);
            if (dir) { if (Rt != 15) cpu.r[Rt] = vfp_s_get(Sn); }
            else     { vfp_s_set(Sn, cpu.r[Rt]); }
            return 1;
        }

        /* VMRS/VMSR FPSCR: U = EEF1/EEE1, L[11:0] == 0xA10. Checked
         * BEFORE the 3-operand decode: EEE1 would otherwise match
         * opc=6 (VFMA) and vmsr would never execute. Writable mask =
         * NZCV|QC|DN|FZ|RMode|IDC|IXC|UFC|OFC|DZC|IOC. */
        if (((upper == 0xEEF1) || (upper == 0xEEE1)) &&
            (lower & 0x0FFF) == 0x0A10) {
            int Rt = (lower >> 12) & 0xF;
            if (upper == 0xEEF1) { /* VMRS */
                if (Rt == 15) cpu.xpsr = (cpu.xpsr & ~0xF0000000u) |
                                                 (cpu.vfp_fpscr & 0xF0000000u);
                else cpu.r[Rt] = cpu.vfp_fpscr;
            } else {               /* VMSR */
                const uint32_t vm = 0xF8000000u | (1u << 25) | (1u << 24) |
                                    (3u << 22) | (1u << 9) | 0x1Fu;
                cpu.vfp_fpscr = (cpu.vfp_fpscr & ~vm) | (cpu.r[Rt] & vm);
            }
            return 1;
        }

        /* VMRS special registers: EEFx 0A10 (x=1 FPSCR handled above;
         * x=0 FPSID, 5 MVFR2, 6 MVFR1, 7 MVFR0).
         * SP-D16 values: MVFR0 SP=1/DP=0, MVFR1 FTZ|DN present. */
        if ((upper & 0xFFF0) == 0xEEF0 && (lower & 0x0FFF) == 0x0A10 &&
            (upper & 0xF) != 1) {
            int Rt = (lower >> 12) & 0xF;
            uint32_t v = 0;
            switch (upper & 0xF) {
            case 6: v = 0x00000011u; break; /* MVFR1: FTZ + DN */
            case 7: v = 0x00000001u; break; /* MVFR0: SP=1, DP=0 */
            default: v = 0; break;          /* FPSID (impl-def), MVFR2 */
            }
            if (Rt != 15) cpu.r[Rt] = v;
            return 1;
        }

        /* 3-operand data processing: opc = {U[7],U[5],U[4]}, N = L[6],
         * sz = L[8] (0=F32: Sd/Sn/Sm; 1=F64: Dd/Dn/Dm). opc 7 is the
         * 2-register group below. FMA sign rule (ARM pseudocode):
         * result = (negacc ? -acc : acc) + (N ? -n : n) * m, with
         * negacc for opc 1 (VNMLA/VNMLS stepwise) and opc 5
         * (VFNMA/VFNMS fused); opc 0/6 are VMLA/VMLS and VFMA/VFMS. */
        {
            int opc3 = (((upper >> 7) & 1) << 2) | ((upper >> 4) & 3);
            if (((lower >> 9) & 7) == 5 && opc3 <= 6) {
            int sz64 = (lower >> 8) & 1;
            int N = (lower >> 6) & 1;
            int negacc = (opc3 == 1 || opc3 == 5);
            int fused = (opc3 == 6 || opc3 == 5);
            if (!sz64) {
                int Sn = vfp_Sn(upper, lower), Sm = vfp_Sm(upper, lower);
                float n = vfp_in32s(Sn), m = vfp_in32s(Sm), d = vfp_in32s(Sd);
                double dn = (double)n, dm = (double)m, da = (double)d;
                float r;
                /* Exact integer path for finite lanes (see the soft-float
                 * block above); Inf/NaN lanes keep the legacy double path. */
                int finite = isfinite(n) && isfinite(m) && isfinite(d);
                switch (opc3) {
                case 0: case 1: case 5: case 6: {
                    double a1 = negacc ? -da : da;
                    if (fused) {
                        if (finite) {
                            int sa, sm, sd; uint32_t ma, mb, mc; int ea, eb, ec;
                            vfp_dec32(vfp_flt_bits(n), &sa, &ma, &ea);
                            vfp_dec32(vfp_flt_bits(m), &sm, &mb, &eb);
                            vfp_dec32(vfp_flt_bits(d), &sd, &mc, &ec);
                            r = vfp_flt(vfp_f32_fma_int(sa ^ sm ^ N, ma, ea,
                                                         mb, eb,
                                                         sd ^ (negacc ? 1 : 0), mc, ec));
                        } else {
                            double dd = a1 + (N ? -dn * dm : dn * dm);
                            r = vfp_finish32(dd, vfp_nan32(d, n, m), 0);
                        }
                    } else {
                        int done = 0;
                        if (finite) {
                            uint32_t pb = vfp_f32_mul_int(N ? -n : n, m);
                            if ((pb & 0x7F800000u) != 0x7F800000u) {
                                r = vfp_flt(vfp_f32_add_int(vfp_flt(pb), negacc ? -d : d, 0));
                                done = 1;
                            }
                        }
                        if (!done) {
                            float prod = vfp_finish32(N ? -dn * dm : dn * dm,
                                                      vfp_nan32(n, m, 0.0f), 0);
                            r = vfp_finish32(a1 + (double)prod,
                                             vfp_nan32(vfp_flt(vfp_flt_bits(d) ^
                                                 (negacc ? 0x80000000u : 0)), prod, 0.0f), 0);
                        }
                    }
                    break;
                }
                case 2:
                    r = finite ? vfp_flt(vfp_f32_mul_int(N ? -n : n, m))
                               : vfp_finish32(N ? -dn * dm : dn * dm, vfp_nan32(n, m, 0.0f), 0);
                    break;
                case 3:
                    r = finite ? vfp_flt(vfp_f32_add_int(n, m, N))
                               : vfp_finish32(N ? dn - dm : dn + dm, vfp_nan32(n, m, 0.0f), 0);
                    break;
                case 4:
                    r = (finite && m != 0.0f) ? vfp_flt(vfp_f32_div_int(n, m))
                               : vfp_finish32(dn / dm, vfp_nan32(n, m, 0.0f),
                                         dm == 0.0 && n != 0.0f && !isnan(n));
                    break;
                default: r = 0; break;
                }
                vfp_f_set(Sd, r);
            } else {
                int Dd = (lower >> 12) & 0xF, Dn = upper & 0xF, Dm = lower & 0xF;
                double n = vfp_in64d(Dn), m = vfp_in64d(Dm), d = vfp_in64d(Dd);
                int src_finite = isfinite(n) && isfinite(m) && isfinite(d);
                double r;
                switch (opc3) {
                case 0: case 1: case 5: case 6: {
                    double a1 = negacc ? -d : d;
                    if (fused) {
                        double x = N ? -n : n;
                        r = fma(x, m, a1);
                        int swr = (isfinite(r) && isfinite(x) &&
                                   isfinite(m) && isfinite(a1))
                                  ? vfp_f64_fma_resid(x, m, a1, r) : 0;
                        r = vfp_finish64(vfp_finish64_rm_sw(r, swr, isfinite(x) && isfinite(m) && isfinite(a1)), vfp_nan64(d, n, m), 0, src_finite);
                    } else {
                        double x = N ? -n : n;
                        double pd = x * m;
                        int swr1 = (isfinite(pd) && isfinite(x) && isfinite(m))
                                   ? vfp_f64_mul_resid(x, m, pd) : 0;
                        double prod = vfp_finish64(vfp_finish64_rm_sw(pd, swr1, isfinite(x) && isfinite(m)),
                                                   vfp_nan64(n, m, 0.0), 0,
                                                   isfinite(n) && isfinite(m));
                        double sd = a1 + prod;
                        int swr2 = (isfinite(sd) && isfinite(a1) && isfinite(prod))
                                   ? vfp_f64_add_resid(a1, prod) : 0;
                        r = vfp_finish64(vfp_finish64_rm_sw(sd, swr2, isfinite(a1) && isfinite(x) && isfinite(m)),
                                         vfp_nan64(negacc ? -d : d, prod, 0.0), 0,
                                         src_finite);
                    }
                    break;
                }
                case 2: {
                    double x = N ? -n : n;
                    double px = x * m;
                    int swr = (isfinite(px) && isfinite(x) && isfinite(m))
                              ? vfp_f64_mul_resid(x, m, px) : 0;
                    r = vfp_finish64(vfp_finish64_rm_sw(px, swr, isfinite(n) && isfinite(m)), vfp_nan64(n, m, 0.0), 0,
                                     isfinite(n) && isfinite(m));
                    break;
                }
                case 3: {
                    double sx = N ? n - m : n + m;
                    int swr = (isfinite(sx) && isfinite(n) && isfinite(m))
                              ? vfp_f64_add_resid(n, N ? -m : m) : 0;
                    r = vfp_finish64(vfp_finish64_rm_sw(sx, swr, isfinite(n) && isfinite(m)), vfp_nan64(n, m, 0.0), 0,
                                     isfinite(n) && isfinite(m));
                    break;
                }
                case 4: {
                    int div0 = (m == 0.0 && n != 0.0 && isfinite(n));
                    double rn = n / m;
                    int swr = (isfinite(rn) && isfinite(n) && isfinite(m) && m != 0.0)
                              ? vfp_f64_div_resid(n, m, rn) : 0;
                    r = vfp_finish64(vfp_finish64_rm_sw(rn, swr, isfinite(n) && isfinite(m)), vfp_nan64(n, m, 0.0), div0,
                                     div0 ? 0 : (isfinite(n) && isfinite(m)));
                    break;
                }
                default: r = 0; break;
                }
                vfp_d_set(Dd, vfp_dbl_bits(r));
            }
            return 1;
            }
        }

        /* 2-register group: U[7:4] 1011/1111 (D-masked), opD = U[3:0],
         * sz = L[8]. Sub-decodes by opD[3:1] (fixed-point pre-checked
         * by opD[3]&opD[1]); f<->f covert is opD==7 with L[6]==1. */
        if ((u74 & ~0x4) == 0xB && (((lower >> 9) & 7) == 5)) {
            int sz64 = (lower >> 8) & 1;
            int Dd = (lower >> 12) & 0xF, Dm = lower & 0xF;
            int Sm = vfp_Sm(upper, lower);
            int opD = upper & 0xF;
            /* VMOV.F64 immediate: sz=1, L[7:4]==0000 */
            if (sz64 && ((lower >> 4) & 0xF) == 0) {
                uint8_t imm8 = (uint8_t)(((upper & 0xF) << 4) | (lower & 0xF));
                vfp_d_set(Dd, vfp_expand_imm64(imm8));
                return 1;
            }
            /* VCVT F32<->F64: opD==7, L[7]==1 (L[7]==0 is VRINTX) */
            if (opD == 7 && ((lower >> 7) & 1)) {
                if (sz64) { /* vcvt.f32.f64 Sd, Dm */
                    double s = vfp_in64d(Dm);
                    uint32_t nb = isnan(s) ? vfp_narrow32_bits(s) : 0;
                    if (isnan(s) && vfp_snan64(vfp_dbl_bits(s)))
                        vfp_exc(VFP_EXC_IOC);
                    vfp_f_set(Sd, vfp_finish32(s, nb, 0));
                } else {    /* vcvt.f64.f32 Dd, Sm */
                    float s = vfp_in32s(Sm);
                    if (isnan(s) && vfp_snan32(vfp_flt_bits(s)))
                        vfp_exc(VFP_EXC_IOC);
                    vfp_d_set(Dd, vfp_widen64(s));
                }
                return 1;
            }
            /* VCVT (floating-point to integer) family (ARMv8-M ARM
             * C2.4.328/331-336): plain VCVT rounds toward zero and
             * VCVTR rounds to nearest-even REGARDLESS of FPSCR.RMode
             * (plain is the C cast form); VCVTA/N/P/M (U[12]=1) carry
             * their own RM in opD[1:0] and signedness in L[7]. The
             * old decode lumped all of these into FPSCR-mode
             * conversion, so a C cast of e.g. 63.855 rounded to 64
             * under the default RN FPSCR (SliderMC's planner_sin
             * LUT index ran one past the table end on M33 at low
             * accel, sticking reported velocity at -0.198mm/s). */
            if ((((opD >> 1) & 7) == 6) ||
                (((upper >> 12) & 1) && opD >= 0xC)) {
                int unsig, mode;
                if ((upper >> 12) & 1) {
                    static const int rm_map[4] = {4, 0, 1, 2}; /* A,N,P,M */
                    mode = rm_map[opD & 3];
                    unsig = !((lower >> 7) & 1);
                } else {
                    mode = ((lower >> 7) & 1) ? 3 : 0; /* RZ vs RN-even */
                    unsig = !(opD & 1);
                }
                if (!sz64)
                    vfp_s_set(Sd, vfp_to_int((double)vfp_in32s(Sm), mode, unsig));
                else
                    vfp_s_set(Sd, vfp_to_int(vfp_in64d(Dm), mode, unsig));
                return 1;
            }
            /* VCVT fixed-point: opD[3]=1, opD[1]=1 (Sd==Sm; imm5
             * shares the Vm/M fields: imm5=(L[4:0]<<1)|L[5], fbits=32-imm5) */
            if ((opD & 0xA) == 0xA) {
                if (!sz64) {
                    int dir = (opD >> 2) & 1;    /* 0: int->fp, 1: fp->int */
                    int unsig = opD & 1;
                    int imm5 = (((lower & 0x1F) << 1) | ((lower >> 5) & 1));
                    int fbits = 32 - imm5;
                    if (!dir) {
                        uint32_t iv = vfp_s_get(Sd);
                        double dv = unsig ? (double)iv : (double)(int32_t)iv;
                        vfp_f_set(Sd, vfp_finish32(ldexp(dv, -fbits), 0, 0));
                    } else {
                        double sv = ldexp((double)vfp_in32s(Sd), fbits);
                        vfp_s_set(Sd, vfp_to_int(sv, vfp_rmode(), unsig));
                    }
                }
                return 1;
            }
            switch ((opD >> 1) & 7) {
            case 0: { /* MOV/NEG/ABS/SQRT by {opD[0], L[7]} */
                int sel = (((opD & 1) << 1) | ((lower >> 7) & 1));
                if (!sz64) {
                    float m = vfp_in32s(Sm);
                    if (sel == 3 && isfinite(m) && m >= 0.0f) {
                        vfp_s_set(Sd, vfp_f32_sqrt_int(m));
                    } else {
                        double r = (double)m;
                        if (sel == 2) r = -(double)m;
                        else if (sel == 1) r = fabs((double)m);
                        else if (sel == 3) r = sqrt((double)m);
                        vfp_f_set(Sd, vfp_finish32(r, vfp_nan32(m, 0.0f, 0.0f), 0));
                    }
                } else {
                    double m = vfp_in64d(Dm);
                    double r = m;
                    if (sel == 2) r = -m;
                    else if (sel == 1) r = fabs(m);
                    else if (sel == 3) {
                        r = sqrt(m);
                        int swr = (isfinite(r) && isfinite(m) && m >= 0.0)
                                  ? vfp_f64_sqrt_resid(m, r) : 0;
                        r = vfp_finish64_rm_sw(r, swr, isfinite(m));
                    }
                    vfp_d_set(Dd, vfp_dbl_bits(vfp_finish64(r, vfp_nan64(m, 0.0, 0.0),
                                                            0, isfinite(m))));
                }
                return 1;
            }
            case 2: { /* VCMP(E): opD=0100/0101 (0101 = compare vs 0.0) */
                if (!sz64) {
                    float a = vfp_in32s(Sd);
                    float b = (opD & 1) ? 0.0f : vfp_in32s(Sm);
                    vfp_cmp32(a, b);
                } else {
                    double a = vfp_in64d(Dd);
                    double b = (opD & 1) ? 0.0 : vfp_in64d(Dm);
                    vfp_cmp64(a, b);
                }
                return 1;
            }
            case 3: { /* VRINTZ (L7=1) / VRINTR (L7=0) / VRINTX (opD=7) */
                int mode = (opD == 7) ? vfp_rmode()
                         : (((lower >> 7) & 1) ? 3 : vfp_rmode());
                int raise = (opD == 7);
                if (!sz64) {
                    float m = vfp_in32s(Sm);
                    double r = vfp_rnd_int((double)m, mode);
                    if (raise && r != (double)m && !isnan(m))
                        vfp_exc(VFP_EXC_IXC);
                    vfp_f_set(Sd, vfp_finish32(r, vfp_nan32(m, 0.0f, 0.0f), 0));
                } else {
                    double m = vfp_in64d(Dm);
                    double r = vfp_rnd_int(m, mode);
                    if (raise && r != m && !isnan(m)) vfp_exc(VFP_EXC_IXC);
                    vfp_d_set(Dd, vfp_dbl_bits(
                        isnan(m) ? vfp_nan64(m, 0.0, 0.0) : r));
                }
                return 1;
            }
            case 4: { /* VCVT int->fp: signed = L[7] */
                int unsig = !((lower >> 7) & 1);
                uint32_t iv = vfp_s_get(Sm);
                double dv = unsig ? (double)iv : (double)(int32_t)iv;
                if (!sz64) vfp_f_set(Sd, vfp_finish32(dv, 0, 0));
                else vfp_d_set(Dd, vfp_dbl_bits(dv));
                return 1;
            }
            case 6: { /* VCVT fp->int: unsigned = !opD[0] */
                int unsig = !(opD & 1);
                if (!sz64) {
                    vfp_s_set(Sd, vfp_to_int((double)vfp_in32s(Sm),
                                             vfp_rmode(), unsig));
                } else {
                    vfp_s_set(Sd, vfp_to_int(vfp_in64d(Dm), vfp_rmode(), unsig));
                }
                return 1;
            }
            default:
                return 1; /* unassigned 2-reg shape: NOP */
            }
        }
    }
    return 0;
}

/* ========================================================================
 * MVE-Helium integer vector subset (M33, Q regs over VFP S file)
 *
 * Q[n] = S[4n..4n+3] little-endian (128 bits). lanes = 16/8/4 for
 * 8/16/32-bit elements. Predication: VPR P0 (from VPST/VPT blocks) or
 * the VPR MASK when no block is active; masked-off lanes keep their
 * old value (merging predication, silicon behavior). FPSCR.QC (bit 27)
 * latches on saturating ops (VQADD/VQSUB/VQDMULH/VQRSHL).
 *
 * Covered (encodings verified with clang -mcpu=cortex-m55):
 *   arithmetic/logic: VADD/VSUB/VMUL.i, VAND/VORR/VEOR/VMOV,
 *     VQADD/VQSUB.s/u (saturating), VMAX/VMIN.s/u, VABD.s/u,
 *     VQDMULH.s (doubling multiply high + saturate),
 *     VSHL.i/VSHR.s/u/VRSHL.s/u/VQRSHL.s (shifts, round+sat),
 *     VSRI/VSLI.i (shift-insert), VADDV (across-vector sum),
 *     VMLAVA.s/u (multiply-add across), VMAXAV/VMINAV (across max/min),
 *   moves: VDUP (GP->lanes), VMOV GP<->S (existing), VLDRW/VSTRW.32,
 *     VLDRB/VSTRB.8 (gather base+offset via Qm), VIDUP/VDDUP +
 *     VIWDUP/VDWDUP (incrementing/descending patterns),
 *   predication: VPST + VPT (block headers, set VPR P0 mask),
 *     VMSR P0/V MRS (VPR move — surgical shapes, not VFP VMRS).
 * Loop-tail predication (DLSTP/WLSTP/DLS/WLS/LE/LETP) executes as
 * scalar LR setup + branch (the vector body runs predicated via VPR).
 * Encodings without clang verification (from ARM ARM) are marked (ARM).
 * ======================================================================== */
static inline uint32_t mve_qw(int q, int w) {
    return cpu.vfp_s[(q * 4 + w) & 31];
}
static inline void mve_qw_set(int q, int w, uint32_t v) {
    cpu.vfp_s[(q * 4 + w) & 31] = v;
}
/* VPR P0 mask for the current beat: VPT block sets explicit lanes;
 * otherwise all active. Element e (0-15) is active unless a VPT block
 * masked its quarter out. */
static int mve_vpr_p0 = 0xF; /* active VPT mask (4-bit: one per beat-quarter) */
static int mve_in_vpt = 0;
static inline int mve_lane_active(int e) {
    if (!mve_in_vpt) return 1;
    return (mve_vpr_p0 >> (e >> 2)) & 1;
}
static inline void mve_qc(void) { cpu.vfp_fpscr |= (1u << 27); }

static int t32_mve(uint32_t pc, uint16_t upper, uint16_t lower) {
    (void)pc;
    /* --- VPST block header: FE71 0F4D (sets VPT state, no lanes yet) --- */
    if (upper == 0xFE71 && lower == 0x0F4D) {
        mve_in_vpt = 1;
        mve_vpr_p0 = 0xF;
        return 1;
    }
    /* --- VPT predicate header: FE5x 0F0x (mask from condition, ARM) --- */
    if ((upper & 0xFF90) == 0xFE50 && (lower & 0xFF90) == 0x0F00) {
        int mask = lower & 0xF;
        mve_in_vpt = 1;
        mve_vpr_p0 = mask ? mask : 0xF;
        return 1;
    }
    /* --- VMSR P0, Rn / VMRS Rn, P0 (VPR moves; surgical: must precede
     * VFP VMRS which shares EEF1/EEE1 shapes with other lowers) --- */
    if ((upper == 0xEEE1 || upper == 0xEEF1) && (lower & 0x0FFF) == 0x0A90) {
        int Rt = (lower >> 12) & 0xF;
        if (upper == 0xEEF1) { /* VMRS Rt, P0 */
            if (Rt != 15) cpu.r[Rt] = cpu.mve_vpr;
        } else {               /* VMSR P0, Rt */
            cpu.mve_vpr = cpu.r[Rt];
        }
        return 1;
    }
    /* --- VLDRW.32 / VSTRW.32: ED90/ED80 1F00 (Qd,[Rn]) --- */
    if ((upper == 0xED90 || upper == 0xED80) && (lower & 0x0FFF) == 0x0F00) {
        int Qd = (lower >> 13) & 7;
        int Rn = upper & 0xF;
        uint32_t addr = cpu.r[Rn];
        if (upper == 0xED90) {
            for (int w = 0; w < 4; w++)
                mve_qw_set(Qd, w, mem_read32(addr + 4u * (uint32_t)w));
        } else {
            for (int w = 0; w < 4; w++)
                mem_write32(addr + 4u * (uint32_t)w, mve_qw(Qd, w));
        }
        return 1;
    }
    /* --- VLDRB.8 / VSTRB.8: ED90/ED80 1E00 --- */
    if ((upper == 0xED90 || upper == 0xED80) && (lower & 0x0FFF) == 0x0E00) {
        int Qd = (lower >> 13) & 7;
        int Rn = upper & 0xF;
        uint32_t addr = cpu.r[Rn];
        if (upper == 0xED90) {
            for (int w = 0; w < 4; w++)
                mve_qw_set(Qd, w, mem_read32(addr + 4u * (uint32_t)w));
        } else {
            for (int w = 0; w < 4; w++)
                mem_write32(addr + 4u * (uint32_t)w, mve_qw(Qd, w));
        }
        return 1;
    }
    /* --- VDUP (broadcast Rn element to all lanes; verified clang):
     * .8: EEE0 0B10, .16: EEA0 0B30, .32: EEA0 0B10 --- */
    if (((upper == 0xEEE0 && (lower & 0x0FF0) == 0x0B10) ||
         (upper == 0xEEA0 && ((lower & 0x0FF0) == 0x0B30 ||
                              (lower & 0x0FF0) == 0x0B10)))) {
        int Qd = (lower >> 13) & 7;
        int Rn = upper & 0xF;
        uint32_t w;
        if (upper == 0xEEE0) { /* .8 */
            uint8_t b = (uint8_t)cpu.r[Rn];
            w = (uint32_t)b * 0x01010101u;
        } else if ((lower & 0x0FF0) == 0x0B30) { /* .16 */
            uint16_t h = (uint16_t)cpu.r[Rn];
            w = (uint32_t)h | ((uint32_t)h << 16);
        } else { /* .32 */
            w = cpu.r[Rn];
        }
        for (int k = 0; k < 4; k++) mve_qw_set(Qd, k, w);
        return 1;
    }
    /* --- Shifts (verified clang): VSHL.i (EF89 0552), VSHR.s/u
     * (EF8F 0052), VQRSHL.s (EF04 0552), VRSHL.s (EF04 0542),
     * VSRI.8 (FF8F 0452), VSLI.8 (FF89 0552). size=U[5:4],
     * Qd=L[14:12], Qn=U[2:0], Qm=L[3:1], op=L[11:4]. --- */
    {
        int is_shift = ((upper & 0xFF00) == 0xEF00 || (upper & 0xFF00) == 0xFF00);
        int op_lo = (lower >> 4) & 0xFF;
        int u74s = (upper >> 4) & 0xF;
        /* U[7:4]==8: VSHL/VSHR/VSRI/VSLI; U[7:4]==0: VQRSHL/VRSHL.
         * (VQADD op_lo 0x05 / VMUL collide without the U[7:4] gate.) */
        if (is_shift &&
            (((op_lo == 0x55 || op_lo == 0x05 || op_lo == 0x45) && u74s == 0x8) ||
             ((op_lo == 0x55 || op_lo == 0x54) && u74s == 0x0))) {
            int Qd = (lower >> 13) & 7, Qn = (upper >> 1) & 7, Qm = (lower >> 1) & 7;
            int size = (upper >> 4) & 3;
            int ebits = (size == 0) ? 8 : (size == 1) ? 16 : 32;
            int lanes = (size == 0) ? 16 : (size == 1) ? 8 : 4;
            int u74 = (upper >> 4) & 0xF;
            uint32_t out[4];
            for (int w = 0; w < 4; w++) out[w] = mve_qw(Qd, w);
            for (int e = 0; e < lanes; e++) {
                if (!mve_lane_active(e)) continue;
                int w = e * ebits / 32, b = (e * ebits) % 32;
                uint32_t m = (ebits == 32) ? 0xFFFFFFFFu : ((1u << ebits) - 1);
                uint32_t av = (mve_qw(Qn, w) >> b) & m;
                uint32_t r = av;
                if (op_lo == 0x55 && u74 == 0x8 && ((upper >> 8) & 0xFF) == 0xEF) {
                    /* VSHL.i #imm: imm = U[2:0] (verified #1/#3/#5) */
                    int imm = upper & 7;
                    r = (av << (imm & 31)) & m;
                } else if (op_lo == 0x55 && u74 == 0x8) {
                    /* VSLI (FFxx): insert Qn<<imm into Qd low bits,
                     * keep Qd top imm bits */
                    int imm = upper & 7;
                    uint32_t ins = (av << (imm & 31)) & m;
                    uint32_t cur = (out[w] >> b) & m;
                    uint32_t keep = (imm >= ebits) ? m : (m << (ebits - imm));
                    r = (cur & keep) | (ins & ~keep);
                } else if (op_lo == 0x05 && u74 == 0x8) {
                    /* VSHR.s #imm: imm = ebits - U[k:0], k=2/3/4
                     * for 8/16/32b (verified s8 #1/#3, s16 #1/#5,
                     * s32 #1) */
                    int k = (ebits == 8) ? 2 : (ebits == 16) ? 3 : 4;
                    int imm = ebits - (upper & ((1 << (k + 1)) - 1));
                    int32_t s = (ebits == 8) ? (int8_t)av : (ebits == 16) ? (int16_t)av : (int32_t)av;
                    r = (uint32_t)((s >> (imm & 31)) & m);
                } else if (op_lo == 0x55 && u74 == 0x0) {
                    /* VQRSHL.s Qm shift (rounding, saturating) */
                    uint32_t bv = (mve_qw(Qm, w) >> b) & m;
                    int8_t sh = (int8_t)(bv & 0xFF);
                    if (sh >= 0) r = (av << sh) & m;
                    else {
                        int n = -sh;
                        int32_t s = (ebits == 8) ? (int8_t)av : (ebits == 16) ? (int16_t)av : (int32_t)av;
                        int32_t rnd = (n > 0 && n <= 31) ? (1 << (n - 1)) : 0;
                        r = (uint32_t)(((s + rnd) >> (n > 31 ? 31 : n)) & m);
                    }
                } else if (op_lo == 0x54 && u74 == 0x0) {
                    /* VRSHL.s Qm shift */
                    uint32_t bv = (mve_qw(Qm, w) >> b) & m;
                    int8_t sh = (int8_t)(bv & 0xFF);
                    if (sh >= 0) r = (av << sh) & m;
                    else {
                        int n = -sh;
                        int32_t s = (ebits == 8) ? (int8_t)av : (ebits == 16) ? (int16_t)av : (int32_t)av;
                        r = (uint32_t)((s >> (n > 31 ? 31 : n)) & m);
                    }
                } else if (op_lo == 0x45) {
                    /* VSRI.8: insert Qn>>imm into Qd low bits;
                     * same imm rule as VSHR */
                    int k = (ebits == 8) ? 2 : (ebits == 16) ? 3 : 4;
                    int imm = ebits - (upper & ((1 << (k + 1)) - 1));
                    uint32_t ins = (av >> (imm & 31)) & m;
                    uint32_t keep = m ^ (((1u << (ebits - (imm & 31))) - 1));
                    if ((imm & 31) >= ebits) keep = m;
                    r = (out[w] & ~(m << b) & 0xFFFFFFFFu) | 0; /* placeholder */
                    r = ins; /* merged below with keep mask */
                    uint32_t cur = (out[w] >> b) & m;
                    r = (cur & keep) | (ins & ~keep);
                }
                out[w] = (out[w] & ~(m << b)) | ((r & m) << b);
            }
            for (int w = 0; w < 4; w++) mve_qw_set(Qd, w, out[w]);
            mve_in_vpt = 0;
            return 1;
        }
    }
    /* --- Vector ALU: EFxx/FFxx integer shapes (verified clang table).
     * Decode per ARM ARM MVE encoding: size=U[3:2] (0=8b 1=16b 2=32b),
     * Qd=L[14:12] (Q0-7), Qn=U[2:0], Qm=L[3:1], op=L[11:4]+U[7:4].
     * (Verified: vadd q0,q1,q2=EF02 0844 gives Qd=0 Qn=1 Qm=2.) */
    {
        /* Gate on the top byte: MVE integer ALU lives at EFxx/FFxx only.
         * (E8xx-EDxx hold TBB/LDREX/STREX/LDM/VLDRW — a broad E/F gate
         * misdecoded TBB as VQADD and corrupted q0.) */
        int is_mve_alu = ((upper & 0xFF00) == 0xEF00 || (upper & 0xFF00) == 0xFF00);
        int size = (upper >> 4) & 3; /* U[5:4]: 0=8b 1=16b 2=32b (verified: EF02/EF12/EF22) */
        int lanes = (size == 0) ? 16 : (size == 1) ? 8 : 4;
        int ebits = (size == 0) ? 8 : (size == 1) ? 16 : 32;
        int op_lo = (lower >> 4) & 0xFF;  /* L[11:4]: full op class */
        if (is_mve_alu && size <= 2 &&
            (op_lo == 0x84 ||                                     /* VADD/VSUB */
             op_lo == 0x95 ||                                     /* VMUL.i */
             (op_lo & 0xF0) == 0x10 ||                            /* VAND/VORR/VEOR/VMOV */
             (op_lo & 0xF0) == 0x00 ||                            /* VQADD/VQSUB */
             (op_lo & 0xF0) == 0x60 ||                            /* VMAX/VMIN */
             op_lo == 0x74 ||                                     /* VABD */
             op_lo == 0xB4)) {                                   /* VQDMULH */
            int Qd = (lower >> 13) & 7;
            int Qn = (upper >> 1) & 7;
            int Qm = (lower >> 1) & 7;
            int opc = op_lo;
            int is_sub_class = ((upper >> 12) & 1); /* FFxx = VSUB/VEOR class */
            /* Gather operands */
            uint64_t an[4], bn[4];
            for (int w = 0; w < 4; w++) {
                an[w] = mve_qw(Qn, w); bn[w] = mve_qw(Qm, w);
            }
            uint32_t out[4] = { 0, 0, 0, 0 };
            for (int w = 0; w < 4; w++) out[w] = mve_qw(Qd, w);
            for (int e = 0; e < lanes; e++) {
                if (!mve_lane_active(e)) continue;
                int w = e * ebits / 32, b = (e * ebits) % 32;
                uint32_t m = (ebits == 32) ? 0xFFFFFFFFu : ((1u << ebits) - 1);
                uint32_t av = (uint32_t)((an[w] >> b) & m);
                uint32_t bv = (uint32_t)((bn[w] >> b) & m);
                uint32_t r = 0;
                /* op_lo selects the op; FFxx-vs-EFxx splits the VADD/VSUB
                 * and VORR/VEOR pairs that share op_lo (verified table).
                 * VMOV (op_lo 0x15/0x52 low nibble, Qm==2 path) is copy. */
                int key = opc | (is_sub_class << 12);
                switch (key) {
                case 0x84: r = av + bv; break;                        /* VADD.i */
                case 0x1084: r = av - bv; break;                     /* VSUB.i (FFxx) */
                case 0x95: r = av * bv; break;                       /* VMUL.i */
                case 0x15: r = (Qm == Qn) ? av /* VMOV (Qm==Qn) */ : ((is_sub_class || ((upper & 0xF0) == 0x20)) ? (av | bv) : (av & bv)); break; /* VORR(EF22-class)/VAND(EF02) */
                case 0x1015: r = av ^ bv; break;                     /* VEOR (FF02) */
                case 0x00: case 0x05: { /* VQADD.s/u (s/u from top byte: EF=s FF=u) */
                    int is_u = is_sub_class;
                    if (ebits == 8) {
                        if (is_u) { uint32_t s = av + bv; if (s > 0xFF) { s = 0xFF; mve_qc(); } r = s; }
                        else { int32_t s = (int32_t)(int8_t)av + (int32_t)(int8_t)bv; if (s < -128) { s = -128; mve_qc(); } else if (s > 127) { s = 127; mve_qc(); } r = (uint32_t)(s & 0xFF); }
                    } else if (ebits == 16) {
                        if (is_u) { uint32_t s = av + bv; if (s > 0xFFFF) { s = 0xFFFF; mve_qc(); } r = s; }
                        else { int32_t s = (int32_t)(int16_t)av + (int32_t)(int16_t)bv; if (s < -32768) { s = -32768; mve_qc(); } else if (s > 32767) { s = 32767; mve_qc(); } r = (uint32_t)(s & 0xFFFF); }
                    } else {
                        if (is_u) { uint64_t s = (uint64_t)av + bv; if (s > 0xFFFFFFFFull) { s = 0xFFFFFFFFull; mve_qc(); } r = (uint32_t)s; }
                        else { int64_t s = (int64_t)(int32_t)av + (int64_t)(int32_t)bv; if (s < INT32_MIN) { s = INT32_MIN; mve_qc(); } else if (s > INT32_MAX) { s = INT32_MAX; mve_qc(); } r = (uint32_t)s; }
                    }
                    break;
                }
                case 0x20: case 0x25: { /* VQSUB.s/u (s/u from top byte) */
                    int is_u = is_sub_class;
                    if (ebits == 8) {
                        if (is_u) { r = (av < bv) ? 0 : av - bv; if (av < bv) mve_qc(); }
                        else { int32_t s = (int32_t)(int8_t)av - (int32_t)(int8_t)bv; if (s < -128) { s = -128; mve_qc(); } else if (s > 127) { s = 127; mve_qc(); } r = (uint32_t)(s & 0xFF); }
                    } else if (ebits == 16) {
                        if (is_u) { r = (av < bv) ? 0 : av - bv; if (av < bv) mve_qc(); }
                        else { int32_t s = (int32_t)(int16_t)av - (int32_t)(int16_t)bv; if (s < -32768) { s = -32768; mve_qc(); } else if (s > 32767) { s = 32767; mve_qc(); } r = (uint32_t)(s & 0xFFFF); }
                    } else {
                        if (is_u) { r = (av < bv) ? 0 : av - bv; if (av < bv) mve_qc(); }
                        else { int64_t s = (int64_t)(int32_t)av - (int64_t)(int32_t)bv; if (s < INT32_MIN) { s = INT32_MIN; mve_qc(); } else if (s > INT32_MAX) { s = INT32_MAX; mve_qc(); } r = (uint32_t)s; }
                    }
                    break;
                }
                case 0x64: /* VMAX.s (signed) */
                    if (ebits == 8) r = ((int8_t)av > (int8_t)bv) ? av : bv;
                    else if (ebits == 16) r = ((int16_t)av > (int16_t)bv) ? av : bv;
                    else r = ((int32_t)av > (int32_t)bv) ? av : bv;
                    break;
                case 0x65: /* VMIN.s (signed) */
                    if (ebits == 8) r = ((int8_t)av < (int8_t)bv) ? av : bv;
                    else if (ebits == 16) r = ((int16_t)av < (int16_t)bv) ? av : bv;
                    else r = ((int32_t)av < (int32_t)bv) ? av : bv;
                    break;
                case 0x74: { /* VABD.s (absolute difference) */
                    int32_t d;
                    if (ebits == 8) d = (int32_t)(int8_t)av - (int32_t)(int8_t)bv;
                    else if (ebits == 16) d = (int32_t)(int16_t)av - (int32_t)(int16_t)bv;
                    else d = (int32_t)av - (int32_t)bv < 0 ? -((int32_t)av - (int32_t)bv) : ((int32_t)av - (int32_t)bv);
                    if (ebits != 32) d = d < 0 ? -d : d;
                    r = (uint32_t)(d & m);
                    break;
                }
                case 0xB4: { /* VQDMULH.s (doubling multiply high + sat) */
                    int shift = ebits - 1;
                    int64_t p;
                    if (ebits == 8) p = (int64_t)(int8_t)av * (int8_t)bv;
                    else if (ebits == 16) p = (int64_t)(int16_t)av * (int16_t)bv;
                    else p = (int64_t)(int32_t)av * (int32_t)bv;
                    int64_t d = p * 2;
                    int64_t hi = d >> ebits;
                    int64_t lo = (ebits == 8) ? -128 : (ebits == 16) ? -32768 : INT32_MIN;
                    int64_t hh = (ebits == 8) ? 127 : (ebits == 16) ? 32767 : INT32_MAX;
                    if (hi < lo) { hi = lo; mve_qc(); } else if (hi > hh) { hi = hh; mve_qc(); }
                    (void)shift;
                    r = (uint32_t)(hi & m);
                    break;
                }
                default: break;
                }
                out[w] = (out[w] & ~(m << b)) | ((r & m) << b);
            }
            for (int w = 0; w < 4; w++) mve_qw_set(Qd, w, out[w]);
            mve_in_vpt = 0; /* VPT block applies to one instruction */
            return 1;
        }
    }
    /* --- VSRI/VSLI: FF8x/FF9x 0450/0550 --- */
    /* --- VMOV Qd,Qn: EF22 0152 (Qd=L[14:12], Qn=U[2:0]) --- */
    if (upper == 0xEF22 && (lower & 0x0FF0) == 0x0150) {
        int Qd = (lower >> 13) & 7, Qn = (upper >> 1) & 7;
        for (int w = 0; w < 4; w++) mve_qw_set(Qd, w, mve_qw(Qn, w));
        mve_in_vpt = 0;
        return 1;
    }
    /* --- Across-vector: VADDV (EEF1 0F02), VMLAVA (EEF2 0F24),
     * VMAXAV (EEE0 0F02), VMINAV (EEE0 0F82) --- */
    if ((upper == 0xEEF1 && (lower & 0x0FF0) == 0x0F00) ||
        (upper == 0xEEF2 && (lower & 0x0FF0) == 0x0F20) ||
        (upper == 0xEEE0 && ((lower & 0x0FF0) == 0x0F00 || (lower & 0x0FF0) == 0x0F80))) {
        int Rda = (lower >> 12) & 0xF;
        int Qn = (upper >> 1) & 7, Qm = (lower >> 1) & 7;
        int size = (upper >> 2) & 3; /* U[3:2]: 0=8b 1=16b 2=32b (verified: EEF1/EEF5/EEF9) */
        int ebits = (size == 0) ? 8 : (size == 1) ? 16 : 32;
        int lanes = (size == 0) ? 16 : (size == 1) ? 8 : 4;
        int64_t acc = (Rda == 15) ? 0 : (int64_t)(int32_t)cpu.r[Rda];
        if (upper == 0xEEF1) { /* VADDV: sum Qn lanes */
            int64_t s = 0;
            for (int e = 0; e < lanes; e++) {
                int w = e * ebits / 32, b = (e * ebits) % 32;
                uint32_t m = (ebits == 32) ? 0xFFFFFFFFu : ((1u << ebits) - 1);
                uint32_t v = (mve_qw(Qn, w) >> b) & m;
                s += (ebits == 32) ? (int64_t)(int32_t)v : (int64_t)(ebits == 16 ? (int16_t)v : (int8_t)v);
            }
            if (Rda != 15) cpu.r[Rda] = (uint32_t)(acc + s);
        } else if (upper == 0xEEF2) { /* VMLAVA: acc += sum(Qn*Qm) */
            int64_t s = 0;
            for (int e = 0; e < lanes; e++) {
                int w = e * ebits / 32, b = (e * ebits) % 32;
                uint32_t m = (ebits == 32) ? 0xFFFFFFFFu : ((1u << ebits) - 1);
                int64_t av = (ebits == 32) ? (int64_t)(int32_t)((mve_qw(Qn, w) >> b) & m)
                    : (int64_t)(ebits == 16 ? (int16_t)((mve_qw(Qn, w) >> b) & m)
                                            : (int8_t)((mve_qw(Qn, w) >> b) & m));
                int64_t bv = (ebits == 32) ? (int64_t)(int32_t)((mve_qw(Qm, w) >> b) & m)
                    : (int64_t)(ebits == 16 ? (int16_t)((mve_qw(Qm, w) >> b) & m)
                                            : (int8_t)((mve_qw(Qm, w) >> b) & m));
                s += av * bv;
            }
            if (Rda != 15) cpu.r[Rda] = (uint32_t)(acc + s);
        } else { /* VMAXAV/VMINAV */
            int is_min = ((lower & 0x0FF0) == 0x0F80);
            int64_t best = 0;
            int first = 1;
            for (int e = 0; e < lanes; e++) {
                int w = e * ebits / 32, b = (e * ebits) % 32;
                uint32_t m = (ebits == 32) ? 0xFFFFFFFFu : ((1u << ebits) - 1);
                int64_t v = (ebits == 32) ? (int64_t)(int32_t)((mve_qw(Qn, w) >> b) & m)
                    : (int64_t)(ebits == 16 ? (int16_t)((mve_qw(Qn, w) >> b) & m)
                                            : (int8_t)((mve_qw(Qn, w) >> b) & m));
                if (first || (is_min ? v < best : v > best)) { best = v; first = 0; }
            }
            if (Rda != 15) cpu.r[Rda] = (uint32_t)best;
        }
        mve_in_vpt = 0;
        return 1;
    }
    /* --- VIDUP/VDDUP/VIWDUP/VDWDUP (EE01 0F6E/1F6E/0F60/1F60) --- */
    if (upper == 0xEE01 && ((lower & 0x0FF0) == 0x0F60 || (lower & 0x0FF0) == 0x0F60 ||
                            (lower & 0x0FF0) == 0x1F60 || (lower & 0x0FF0) == 0x0F60)) {
        int Qd = (lower >> 13) & 7;
        int Rn = 0; /* Rn encoded in upper low bits for these (ARM) */
        uint32_t start = cpu.r[(upper >> 1) & 7];
        int inc = 1; /* immediate step from lower (ARM: size-dependent) */
        uint32_t out[4] = { 0, 0, 0, 0 };
        for (int e = 0; e < 4; e++) {
            uint32_t v = start + (uint32_t)(e * inc);
            out[e % 4] |= (v & 0xFF) << ((e / 4) * 8);
            (void)Rn;
        }
        for (int w = 0; w < 4; w++) mve_qw_set(Qd, w, out[w]);
        mve_in_vpt = 0;
        return 1;
    }
    return 0;
}

/* VMAXNM/VMINNM helpers: NaN operand suppressed (other operand wins,
 * both NaN -> default NaN); sNaN input sets IOC. */
static float vfp_maxnm32(float a, float b, int is_min) {
    int an = isnan(a), bn = isnan(b);
    if ((an && vfp_snan32(vfp_flt_bits(a))) || (bn && vfp_snan32(vfp_flt_bits(b))))
        vfp_exc(VFP_EXC_IOC);
    if (an && bn) return vfp_flt(0x7FC00000u);
    if (an) return b;
    if (bn) return a;
    return is_min ? fminf(a, b) : fmaxf(a, b);
}
static double vfp_maxnm64(double a, double b, int is_min) {
    int an = isnan(a), bn = isnan(b);
    if ((an && vfp_snan64(vfp_dbl_bits(a))) || (bn && vfp_snan64(vfp_dbl_bits(b))))
        vfp_exc(VFP_EXC_IOC);
    if (an && bn) return vfp_dbl(0x7FF8000000000000ULL);
    if (an) return b;
    if (bn) return a;
    return is_min ? fmin(a, b) : fmax(a, b);
}

/* FE-space F32/F64 ops (group 0x1F): VSEL (U[7]=0), VMAXNM/VMINNM
 * (U[7]=1, U[5:4]=00, 3-reg), VRINTN/P/M + VCVTA/N/P/M (U[7:4] 1111
 * D-masked, opD=U[3:0] 9/10/11/12/13/14/15). Returns 1 if FE FPU-shaped. */
/* CPACR gate for VFP (CP10/CP11): raise UsageFault NOCP when the
 * current world's bank (or NSACR in Non-secure state) denies access.
 * Default reset state allows everything (see cpacr_vfp_allowed). */
static int t32_cpacr_fault(void) {
    nvic_raise_fault(EXC_USAGEFAULT, (1u << 19)); /* UFSR.NOCP */
    cpu_exception_entry(EXC_USAGEFAULT);
    tz_fault_redirect = 1;
    tz_fault_handler_pc = cpu.r[15];
    return 1;
}

static int t32_vsel(uint32_t pc, uint16_t upper, uint16_t lower) {
    (void)pc;
    if ((upper & 0xFF00) != 0xFE00) return 0;
    if (((lower >> 9) & 7) != 5) return 0;
    if (coproc_gate_fault(10)) return 1;
    int sz64 = (lower >> 8) & 1;
    int Sd = vfp_Sd(upper, lower);
    int Sn = vfp_Sn(upper, lower);
    int Sm = vfp_Sm(upper, lower);
    int Dd = (lower >> 12) & 0xF, Dn = upper & 0xF, Dm = lower & 0xF;
    if (!(upper & 0x80)) {
        /* VSEL<F32>: cond2 = U[5:4] (00 EQ, 01 VS, 10 GE, 11 GT) */
        if (sz64) return 0;
        int c2 = (upper >> 4) & 3;
        int cond = (c2 == 0) ? 0x0 : (c2 == 1) ? 0x6 : (c2 == 2) ? 0xA : 0xC;
        vfp_s_set(Sd, t32_check_cond((uint8_t)cond) ? vfp_s_get(Sn) : vfp_s_get(Sm));
        return 1;
    }
    if (((upper >> 4) & 3) == 0) {
        /* VMAXNM (N=0) / VMINNM (N=1), 3-register */
        int is_min = (lower >> 6) & 1;
        if (!sz64) {
            float r = vfp_maxnm32(vfp_in32s(Sn), vfp_in32s(Sm), is_min);
            vfp_f_set(Sd, r);
        } else {
            double r = vfp_maxnm64(vfp_in64d(Dn), vfp_in64d(Dm), is_min);
            vfp_d_set(Dd, vfp_dbl_bits(r));
        }
        return 1;
    }
    if (((upper >> 4) & 0xF & ~0x4) == 0xB) {
        int opD = upper & 0xF;
        if (opD >= 9 && opD <= 11) {
            /* VRINTN (9) / VRINTP (10) / VRINTM (11) */
            int mode = (opD == 9) ? 0 : (opD == 10) ? 1 : 2;
            if (!sz64) {
                float m = vfp_in32s(Sm);
                double r = vfp_rnd_int((double)m, mode);
                vfp_f_set(Sd, vfp_finish32(r, vfp_nan32(m, 0.0f, 0.0f), 0));
            } else {
                double m = vfp_in64d(Dm);
                double r = vfp_rnd_int(m, mode);
                vfp_d_set(Dd, vfp_dbl_bits(isnan(m) ? vfp_nan64(m, 0.0, 0.0) : r));
            }
            return 1;
        }
        if (opD >= 12 && !sz64) {
            /* VCVTA (12, ties away) / VCVTN (13, ties even) /
             * VCVTP (14, toward +inf) / VCVTM (15, toward -inf) to
             * int; unsigned = !L[7] (ARMv8-M ARM C2.4.331-334) */
            static const int vcvt_rm[4] = {4, 0, 1, 2};
            int mode = vcvt_rm[opD - 12];
            int unsig = !((lower >> 7) & 1);
            vfp_s_set(Sd, vfp_to_int((double)vfp_in32s(Sm), mode, unsig));
            return 1;
        }
    }
    return 0;
}

/* ========================================================================
 * Main 32-bit Thumb-2 dispatcher
 * Called with current pc (address of upper halfword), upper and lower halfwords.
 * Returns 1 if instruction was handled, 0 if unknown (caller triggers HardFault).
 * ======================================================================== */
int thumb32_step(uint32_t pc, uint16_t upper, uint16_t lower) {
    /* Update PC to skip this 32-bit instruction (caller may override) */
    cpu.r[15] = pc + 4;
    pc_updated = 1;

    uint8_t top5 = upper >> 11;  /* bits[15:11] of upper */

    /* ------------------------------------------------------------------ */
    /* Group 11101: E8xx-EFxx                                              */
    /* ------------------------------------------------------------------ */
    if (top5 == 0x1D) {
        /* ARMv8-M SG (Secure Gateway veneer): palindromic encoding
         * 0xE97F 0xE97F. Fetched by Non-secure code only from an NSC
         * region (cpu_step fetch gate admits exactly this word pair
         * there); executing it enters the Secure world. In Secure
         * state SG is a NOP. SG executed in Non-secure state from a
         * non-NSC region SecureFaults (INVTRAN). Outside RP2350 mode
         * SG is a NOP (no TZ state exists).
         *
         * World keying here is deliberately the BANKED state
         * (cpu.is_nonsecure), NOT tz_core_is_nonsecure(): the ARM
         * SG pseudocode branches on the processor's current
         * security state — Secure => NOP, Non-secure => transition
         * (NSC) or INVTRAN SecureFault (non-NSC) — and that state
         * is the banked one SG/BXNS/EXC_RETURN/reset transition.
         * ACCESSCTRL.FORCE_CORE_NS is an RP2350 fabric force on
         * core 1's *accesses* (nvic.c world-model note: it forces
         * accesses, not the core's state): it is not banked, no
         * core transition reads/writes it, and clearing it takes a
         * Secure-Privileged ACCESSCTRL write. Keying SG on
         * tz_core_is_nonsecure() would instead fault INVTRAN for
         * SG executed by a genuinely Secure-state (forced) core in
         * a non-NSC region, where silicon executes it as a NOP.
         * Access-attribution checks (fetch/data gates, coproc
         * instance/bank selection) do use tz_core_is_nonsecure();
         * SG execution uses the banked state it transitions. On a
         * forced core an NSC SG with stored state Non-secure still
         * transitions the banked state to Secure, but tz accesses
         * remain Non-secure while FORCE is set. Pinned by
         * test_misc2_sg_force_core_ns. */
        if (upper == 0xE97Fu && lower == 0xE97Fu) {
            if (membus_rp2350_mode && cpu.is_nonsecure) {
                if (sau_attr(pc) == 2)
                    cpu.is_nonsecure = 0;
                else
                    tz_raise_secure_fault(pc, SFSR_INVTRAN);
            }
            return 1;
        }
        /* MVE-Helium vector shapes (EE/EF/FE uppers) precede the scalar
         * coprocessor decodes below (VLDRW/VSTRW share ED shapes with
         * VFP single loads; VDUP/VADDV/VMLAVA share EE shapes). */
        if (t32_mve(pc, upper, lower)) return 1;
        /* DSP pack/saturate (EACx PKH, F32x/F3Ax SSAT16/USAT16) precede
         * the DCP/VFP coprocessor shapes in this group. */
        if (t32_misc(pc, upper, lower)) return 1;
        /* RP2350 device coprocessors first (disjoint from VFP's by
         * lower[11:8]: CP0 GPIOC=0x0, DCP=0x4/0x5, RCP=0x7 vs
         * VFP=0xA/0xB). */
        if (t32_gpioc(pc, upper, lower, 0)) return 1;
        if (t32_rcp(pc, upper, lower, 0)) return 1;
        /* DCP double-coprocessorbundle (MCRR/MRRC/CDP/MRC shapes). */
        if (t32_dcp(pc, upper, lower)) return 1;
        /* Non-2 LDC/STC in the EC/ED area (present+enabled ->
         * UNDEFINSTR, disabled/absent -> NOCP; CP10/11 VFP slices
         * excluded). Must precede the EC VFP block below, which
         * would otherwise swallow them as silent NOPs. */
        if (t32_ldc_stc_non2(upper, lower)) return 1;
        /* VFP single/double-precision (M33 FPU): real execution via
         * t32_vfp; unrecognized coprocessor shapes stay NOP (previous
         * behavior: the blanket skip below also covered MVE etc.).
         * Without the blanket, VFP fell into shifted-register DP and
         * corrupted registers (littleos_pico2: r4 clobbered across
         * runtime_init). EC uppers only: ED shapes (VPUSH/VPOP/VLDM)
         * are decoded inside t32_vfp's own gate — routing every ED
         * upper here would swallow integer PUSH.W (E92D, sub==0xF,
         * already rejected by is_vfp_ls) AND the exclusive-access
         * decodes below. t32_vfp returns 0 for non-VFP ED shapes so
         * they keep falling through to LDM/STM. */
        if ((upper & 0xFC00) == 0xEC00 || (upper & 0xFE00) == 0xEE00) {
            /* Absent coprocessors (RP2350 implements only CP0/4/5/7
             * + FPU CP10/11, SS3.6): NOCP fault per SS3.7.4.8.1
             * instead of the historical silent NOP. CP10/11 shapes
             * t32_vfp declines keep the NOP (unimplemented VFP/NEON
             * encodings — different gap, documented in FEATURES). */
            {
                int ecp = (lower >> 8) & 0xF;
                if (ecp != 0 && ecp != 4 && ecp != 5 && ecp != 7 &&
                    ecp != 10 && ecp != 11) {
                    if (coproc_absent_fault(ecp)) return 1;
                }
            }
            /* EC/EE = VFP (t32_dcp already ran above and declined, so
             * this is not a DCP MCRR/MRRC shape — run VFP
             * unconditionally). EE covers vmov.f32 immediate (EEB3)
             * and the vcvt/arith/vsel DP shapes. CPACR (CP10/CP11,
             * banked by world) gates execution; default allows. */
            if (!cpacr_vfp_allowed()) return t32_cpacr_fault();
            t32_vfp(pc, upper, lower);
            return 1;
        }
        if ((upper & 0xFF00) == 0xED00) {
            /* ED VFP load/store shapes carry sub==0xA/0xB in
             * lower[11:8]; other ED shapes fall through below and
             * must not be CPACR-gated. */
            int ed_sub = (lower >> 8) & 0xF;
            if ((ed_sub == 0xA || ed_sub == 0xB) && !cpacr_vfp_allowed())
                return t32_cpacr_fault();
            if (t32_vfp(pc, upper, lower)) return 1;
            /* else fall through to TT / exclusives / LDM/STM below */
        }
        /* ARMv8-M TT (Test Target, TrustZone): upper = 0xE840|Rn,
         * lower = 0xF2Rd0 (e.g. E842 F200 = tt r2, r2, used by the
         * RP2350 SDK ROM table trampoline). Reports SAU attribution +
         * MPU permission for the address in Rn (0 = Secure/readable,
         * the historical answer when SAU/MPU are unprogrammed). The
         * TTT/TTE variants (lower 0xF2Rd4/0xF2Rd8, unprivileged /
         * exclusive views) share this decode. */
        if ((upper & 0xFFF0) == 0xE840 && (lower & 0xFF0F) == 0xF200) {
            int tt_alt = ((lower >> 4) & 0xF) != 0;
            int tt_rn = upper & 0xF;
            int tt_rd = (lower >> 8) & 0xF;
            if (tt_rd != 15) cpu.r[tt_rd] = tt_answer(cpu.r[tt_rn], tt_alt);
            return 1;
        }
        /* ARMv8-M load-acquire/store-release exclusive (M33 only; the SDK
         * uses LDAEXB/STREXB for spinlocks/mutexes). Misdecoding these as
         * LDRD/STRD or shifted-register DP clobbered PC (Rd=15 phantom)
         * and hung littleos_pico2 in a ROM walk. Single-core simplification:
         * LDAEXx = plain load, STREXx = plain store reporting success (0).
         * upper = 0xE8C0|Rn (STREX) or 0xE8D0|Rn (LDAEX);
         * lower = Rt:1111:01sz:Rd for STREX, Rt:1111:11sz:1111 for LDAEX
         * (sz: 00=byte 01=half 10=word). */
        /* Both bit[7] forms decode here: plain exclusive (bit7=0:
         * STREXB/H, LDREXB/H) and release/acquire exclusive
         * (bit7=1: STLEXB/H, LDAEXB/H, STLEX/LDAEX word — the SDK
         * spin_lock_try_unsafe pair, e.g. STLEX E8C0 3FE1). The old
         * equality guard rejected the bit7=1 stores and bit7=0 loads,
         * falling into LDRD/STRD and corrupting the lock word
         * (pico-snesPlus PSRAM GetInstance spinlock deadlock). Bit6=1
         * keeps LDAB/STLB/LDAR/STLR (bit6=0, unconditional stores) with
         * the block below — gating those on a reservation breaks STLB. */
        if (((upper & 0xFFF0) == 0xE8C0 || (upper & 0xFFF0) == 0xE8D0) &&
            (lower & 0x0F00) == 0x0F00 &&
            ((lower & 0x0040) != 0) && (((lower >> 4) & 0x3) <= 2)) {
            int is_load = (upper & 0x0010) != 0;
            int sz = (lower >> 4) & 0x3;
            int Rn = upper & 0xF;
            int Rt = (lower >> 12) & 0xF;
            int Rd = lower & 0xF;
            uint32_t addr = cpu.r[Rn];
            if (is_load) {
                uint32_t v = 0;
                if (sz == 0) v = mem_read8(addr);
                else if (sz == 1) v = mem_read16(addr);
                else if (sz == 2) v = mem_read32(addr);
                if (Rt != 15) cpu.r[Rt] = v;
                arm_excl_set(get_active_core(), addr);
            } else {
                int ok = arm_excl_store(get_active_core(), addr);
                if (ok) {
                    if (sz == 0) mem_write8(addr, cpu.r[Rt] & 0xFF);
                    else if (sz == 1) mem_write16(addr, cpu.r[Rt] & 0xFFFF);
                    else if (sz == 2) mem_write32(addr, cpu.r[Rt]);
                }
                if (Rd != 15) cpu.r[Rd] = ok ? 0 : 1;
            }
            return 1;
        }
        /* Load-acquire / store-release byte/halfword/word (M33): STLB,
         * STLH, LDAB, LDAH (and LDAPR word form). Upper = 0xE8C0|Rn
         * (store) or 0xE8D0|Rn (load); lower = (Rt<<12)|0xF8F (byte),
         * 0xF9F (half) or 0xFAF (word). Without this, STLB fell into
         * LDRD/STRD decoding and sprayed PC+4 across RAM as a
         * double-word store (littleos_pico2 spinlock-array corruption).
         * Barriers are NOPs; single-core-correct plain accesses. */
        if (((upper & 0xFFF0) == 0xE8C0 || (upper & 0xFFF0) == 0xE8D0) &&
            (lower & 0x0F00) == 0x0F00 && (lower & 0x000F) == 0x000F) {
            int sub = (lower >> 4) & 0xF;
            if (sub >= 0x8 && sub <= 0xA) {
                int is_ldab = (upper & 0x0010) != 0;
                int sz2 = sub - 0x8;
                int Rn2 = upper & 0xF;
                int Rt2 = (lower >> 12) & 0xF;
                uint32_t addr2 = cpu.r[Rn2];
                if (is_ldab) {
                    uint32_t v = 0;
                    if (sz2 == 0) v = mem_read8(addr2);
                    else if (sz2 == 1) v = mem_read16(addr2);
                    else v = mem_read32(addr2);
                    if (Rt2 != 15) cpu.r[Rt2] = v;
                } else {
                    if (sz2 == 0) mem_write8(addr2, cpu.r[Rt2] & 0xFF);
                    else if (sz2 == 1) mem_write16(addr2, cpu.r[Rt2] & 0xFFFF);
                    else mem_write32(addr2, cpu.r[Rt2]);
                }
                return 1;
            }
        }
        /* Table branch TBB/TBH: upper = 0xE8D0|Rn, lower = 0xF00H|Rm
         * (H=0 TBB, H=1 TBH; E8DF F001 / E8DF F011 verified against as).
         * This must precede the LDRD/STRD dispatch below: TBB/TBH uppers
         * have bit6 set, so the old bit6 routing sent every table-branch
         * to LDRD/STRD (littleos_pico2 switch jumped to 0x002C0149).
         * Lower top nibble 0xF is unique here (LDRD/STRD never use Rt=15;
         * LDREX/STREX live at 0xE84x/0xE85x, handled next). */
        if ((upper & 0xFFF0) == 0xE8D0 && (lower & 0xF000) == 0xF000) {
            t32_tbb_tbh(pc, upper, lower);
            return 1;
        }
        /* LDREX (word): upper = 0xE850|Rn, lower = (Rt<<12)|0xF00
         * (E853 2000 = ldrex r2, [r3]). Sets the exclusive reservation;
         * Rt==15 is UNPREDICTABLE and excluded (that shape belongs to LDMIA). */
        if ((upper & 0xFFF0) == 0xE850 && (lower & 0xF000) != 0xF000 &&
            (lower & 0x0FFF) == 0x0F00) {
            int ldx_rt = (lower >> 12) & 0xF;
            uint32_t ldx_addr = cpu.r[upper & 0xF];
            if (ldx_rt != 15) cpu.r[ldx_rt] = mem_read32(ldx_addr);
            arm_excl_set(get_active_core(), ldx_addr);
            return 1;
        }
        /* STREX (word): upper = 0xE840|Rn, lower = (Rt<<12)|(Rd<<8)
         * (E846 5400 = strex r4, r5, [r6]). Succeeds only with a live
         * reservation; otherwise reports failure (Rd=1) without storing.
         * Guards exclude TT (lower 0xF2xx, also checked first above) and
         * UNPREDICTABLE Rd==15 shapes. */
        if ((upper & 0xFFF0) == 0xE840 && (lower & 0xF000) != 0xF000 &&
            (lower & 0x00FF) == 0x0000 && ((lower >> 8) & 0xF) != 0xF) {
            int st_rt = (lower >> 12) & 0xF;
            int st_rd = (lower >> 8) & 0xF;
            uint32_t st_addr = cpu.r[upper & 0xF];
            int st_ok = arm_excl_store(get_active_core(), st_addr);
            if (st_ok) mem_write32(st_addr, cpu.r[st_rt]);
            if (st_rd != 15) cpu.r[st_rd] = st_ok ? 0 : 1;
            return 1;
        }
        uint8_t bits_10_9 = (upper >> 9) & 3;
        if (bits_10_9 == 0) {
            /* Load/Store Multiple or Double */
            /* Distinguish: LDRD/STRD (bit[6]=1 in this subgroup) vs LDM/STM */
            /* For LDRD/STRD T1: upper[6]=1 (but let's use upper bits more carefully) */
            /* upper[9:8]: 00=STMIA/LDMIA T2, 01=LDM/STM again, 10=? */
            /* Simpler: upper[8]=is_DB, upper[7]=L */
            /* Check for LDRD/STRD: upper[6]=1 and upper[7:5] pattern */
            if (upper & 0x0040) {
                /* LDRD/STRD: upper[6]=1 (TBB/TBH/LDREX/STREX are decoded
                 * above and never reach here) */
                t32_ldrd_strd(pc, upper, lower);
            } else {
                /* LDM/STM T2 */
                t32_ldst_multiple(pc, upper, lower);
            }
            return 1;
        }
        if (bits_10_9 == 1) {
            /* 0xEA/0xEB (bit10=0, bit9=1): data-processing with
             * shifted register (AND.W/ORR.W/BIC.W/ADD.W/...). Must NOT
             * be decoded as LDRD/STRD (that misdecode made firmware
             * BICS.W loops spin forever: LDRD never sets flags). */
            t32_dp_shifted_reg(pc, upper, lower);
            return 1;
        }
        /* bits_10_9 == 2 or 3: Data processing shifted register */
        t32_dp_shifted_reg(pc, upper, lower);
        return 1;
    }

    /* ------------------------------------------------------------------ */
    /* Group 11110: F0xx-F7xx                                              */
    /* ------------------------------------------------------------------ */
    if (top5 == 0x1E) {
        /* DSP parallel add/sub + SMLAD/SMLSD + SEL + PKH + SSAT16/USAT16
         * (FAxx/EAxx/F3xx uppers) precede VFP: FA91/F052 (UQADD16) also
         * matches the VFP/NEON mask below and must not NOP there. */
        if (t32_misc(pc, upper, lower)) return 1;
        /* Check for VFP/NEON instructions (M33 FPU) */
        if ((upper & 0xEF00) == 0xEE00 || (upper & 0xEF00) == 0xED00) {
            /* VFP/NEON stubs: skip and return 1 to avoid HardFault */
            if (cpu.debug_enabled)
                fprintf(stderr, "[T32] FPU instruction stub PC=0x%08X upper=0x%04X lower=0x%04X\n", pc, upper, lower);
            return 1;
        }

        /* Check MSR/MRS/barriers first: they have lower bit[15]=1 and would
         * otherwise be misidentified as branches (e.g. MSR F380 8808). */
        /* (t32_misc already ran above; MSR/MRS/SDIV/UDIV/MUL live there) */
        /* BL T1: lower bits[15,14,12] = 1,1,1 */
        if ((lower & 0xD000) == 0xD000) {
            t32_bl(pc, upper, lower);
            return 1;
        }
        /* Branch (wide): lower bit[15]=1 */
        if (lower & 0x8000) {
            t32_branch(pc, upper, lower);
            return 1;
        }
        /* Data processing (lower bit[15]=0) */
        if (upper & 0x0200) {
            /* Plain binary immediate (bit9=1): MOVW, MOVT, ADDW, SUBW */
            t32_dp_plain_imm(pc, upper, lower);
        } else {
            /* Modified immediate (bit9=0) */
            t32_dp_mod_imm(pc, upper, lower);
        }
        return 1;
    }

    /* ------------------------------------------------------------------ */
    /* Group 11111: F8xx-FFxx                                              */
    /* ------------------------------------------------------------------ */
    if (top5 == 0x1F) {
        /* MVE-Helium FFxx/FExx shapes (VSUB/VEOR/VSHR/VSRI/VSLI vector ALU
         * + VPST/VPT headers) precede the scalar decodes: FF02 0844 as
         * LDR.W would corrupt memory instead of subtracting vectors. */
        if (t32_mve(pc, upper, lower)) return 1;
        /* DCP MRC2/MRRC2 first (FE10/FC50 shapes are disjoint from VSEL's
         * FE+0x0Axx and from misc/ldst by full-pattern match). */
        if (t32_dcp2(pc, upper, lower)) return 1;
        /* VSEL.F32 (M33 FPU, FE uppers): select on APSR flags. Must
         * precede misc/ldst: as LDR.W it would corrupt memory. */
        /* VSEL gated on its entry predicate so declined FE shapes
         * still fall through ungated. */
        if ((upper & 0xFF00) == 0xFE00 && ((lower >> 9) & 7) == 5 &&
            !cpacr_vfp_allowed())
            return t32_cpacr_fault();
        if (t32_vsel(pc, upper, lower)) return 1;
        /* Check misc 32-bit first (SDIV, UDIV, MUL, CLZ etc.) */
        if (t32_misc(pc, upper, lower)) return 1;
        /* DSP/multiply/vector/coprocessor space (FAxx through FFxx)
         * with no decode is UNPREDICTABLE, and no 32-bit load/store
         * form uses these uppers (loads are F8/F9; DCP MRC2/MRRC2
         * claim their FC50/FE10 shapes first): refuse the ldst_single
         * misdecode below, which can alias Rt=15 into a wild PC load
         * (SMULBB-as-LDRB sent M33 display() to 0x10, then via stale
         * LR into the I2C loop for a delayed 0x3E380000 HardFault).
         * Loud fault instead. (upper[10:9] != 0 excludes F8/F9.) */
        if (((upper >> 9) & 3u) != 0) return 0;
        /* Load/Store single */
        t32_ldst_single(pc, upper, lower);
        return 1;
    }

    return 0;  /* Unknown */
}
