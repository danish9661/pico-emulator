/*
 * RISC-V Instruction Cache for Hazard3
 *
 * Direct-mapped decoded instruction cache for RV32 execution.
 * Caches the fetched instruction word indexed by PC, avoiding
 * repeated memory bus reads for flash/ROM instruction fetches.
 * Entries also carry a predecoded class + fields (computed once at
 * insert) so rv_cpu_step's fast path dispatches without re-decoding
 * bitfields every execution. Classes not covered fall back to the
 * full decoder in rv_cpu_step (unchanged semantics).
 *
 * Only caches flash and ROM addresses (immutable code).
 * SRAM instruction fetches bypass the cache.
 */

#ifndef RV_ICACHE_H
#define RV_ICACHE_H

#include <stdint.h>

#define RV_ICACHE_SIZE  (64 * 1024)  /* 64K entries */
#define RV_ICACHE_MASK  (RV_ICACHE_SIZE - 1)

/* Predecoded classes (fast-path subset; 0 = fallback to full decode) */
enum {
    RVCLS_NONE = 0,
    RVCLS_C_ADDI, RVCLS_C_LI, RVCLS_C_LUI, RVCLS_C_ADDI16SP,
    RVCLS_C_SRLI, RVCLS_C_SRAI, RVCLS_C_ANDI,
    RVCLS_C_SUB, RVCLS_C_XOR, RVCLS_C_OR, RVCLS_C_AND,
    RVCLS_C_LW, RVCLS_C_SW, RVCLS_C_LWSP, RVCLS_C_SWSP,
    RVCLS_C_ADDI4SPN, RVCLS_C_LBU, RVCLS_C_LHU, RVCLS_C_LH,
    RVCLS_C_SB, RVCLS_C_SH,
    RVCLS_C_SLLI, RVCLS_C_MV, RVCLS_C_ADD, RVCLS_C_JR, RVCLS_C_JALR,
    RVCLS_C_BEQZ, RVCLS_C_BNEZ, RVCLS_C_J, RVCLS_C_JAL,
    RVCLS_OP_LUI, RVCLS_OP_AUIPC, RVCLS_OP_JAL, RVCLS_OP_JALR,
    RVCLS_OP_BRANCH, RVCLS_OP_LOAD, RVCLS_OP_STORE,
    RVCLS_OP_IMM, RVCLS_OP_REG,
    RVCLS_OP_REGX,  /* OP with funct7 in {0x01 M-ext, 0x10 Zba, 0x05 Zbb min/max,
                       0x04 Zbkb pack, 0x14/0x24/0x34 Zbs} (f7 in imm) */
    RVCLS_OP_IMMX,  /* OP-IMM Zbb/Zbs shifts (funct7 in imm>>5) */
    RVCLS_SYSTEM,   /* CSR ops + ECALL/EBREAK/WFI/MRET (f3-discriminated) */
    RVCLS_FENCE,    /* MISC-MEM: FENCE / FENCE.I (NOP in this model) */
    RVCLS_COUNT
};

typedef struct {
    uint32_t tag;    /* PC address (0 = invalid) */
    uint32_t instr;  /* Cached instruction (16 or 32 bit, stored in low bits) */
    int32_t  imm;    /* Predecoded immediate (sign-extended per class) */
    uint8_t  size;   /* 2 = compressed, 4 = 32-bit */
    uint8_t  cls;    /* RVCLS_* predecoded class, 0 = fallback */
    uint8_t  rd, rs1, rs2; /* Predecoded register fields (class-specific) */
    uint8_t  f3;     /* funct3 (32-bit) / funct3c (compressed) */
} rv_icache_entry_t;

typedef struct {
    rv_icache_entry_t entries[RV_ICACHE_SIZE];
    uint64_t hits;
    uint64_t misses;
} rv_icache_t;

static inline void rv_icache_init(rv_icache_t *cache) {
    for (uint32_t i = 0; i < RV_ICACHE_SIZE; i++) {
        cache->entries[i].tag = 0xFFFFFFFF;
        cache->entries[i].instr = 0;
        cache->entries[i].size = 0;
        cache->entries[i].cls = 0;
    }
    cache->hits = 0;
    cache->misses = 0;
}

/* Lookup instruction at PC. Returns 1 if hit, 0 if miss. */
static inline int rv_icache_lookup(rv_icache_t *cache, uint32_t pc,
                                    uint32_t *instr, uint8_t *size) {
    uint32_t idx = (pc >> 1) & RV_ICACHE_MASK;
    rv_icache_entry_t *e = &cache->entries[idx];
    if (e->tag == pc) {
        *instr = e->instr;
        *size = e->size;
        cache->hits++;
        return 1;
    }
    cache->misses++;
    return 0;
}

/* Predecode an instruction into (cls, rd, rs1, rs2, f3, imm).
 * Covers the hot subset; anything else stays RVCLS_NONE (fallback). */
static inline void rv_icache_predecode(rv_icache_entry_t *e) {
    uint32_t ins = e->instr;
    e->cls = RVCLS_NONE;
    if (e->size == 2) {
        uint16_t ci = (uint16_t)ins;
        uint32_t quad = ci & 3, f3c = (ci >> 13) & 7;
        e->f3 = (uint8_t)f3c;
        if (ci == 0x0001) { e->cls = RVCLS_C_ADDI; e->rd = 0; e->imm = 0; return; } /* NOP */
        if (quad == 1) {
            int32_t imm = (int32_t)(((ci >> 7) & 0x20) | ((ci >> 2) & 0x1F));
            if (imm & 0x20) imm |= (int32_t)0xFFFFFFC0;
            e->rd = (uint8_t)((ci >> 7) & 0x1F);
            e->imm = imm;
            switch (f3c) {
            case 0: e->cls = RVCLS_C_ADDI; e->rs1 = e->rd; return;
            case 2: e->cls = RVCLS_C_LI; return;
            case 3:
                if (e->rd == 2) {
                    int32_t i16 = (int32_t)(((ci >> 3) & 0x200) | ((ci >> 2) & 0x10) |
                                  ((ci << 1) & 0x40) | ((ci << 4) & 0x180) | ((ci << 3) & 0x20));
                    if (i16 & 0x200) i16 |= (int32_t)0xFFFFFC00;
                    e->imm = i16; e->cls = RVCLS_C_ADDI16SP;
                } else if (e->rd != 0) {
                    e->imm = imm << 12; e->cls = RVCLS_C_LUI;
                }
                return;
            case 4: {
                uint32_t f2 = (ci >> 10) & 3;
                e->rd = (uint8_t)(8 + ((ci >> 7) & 7));
                e->rs1 = e->rd;
                e->rs2 = (uint8_t)(8 + ((ci >> 2) & 7));
                uint32_t sh = (((ci >> 7) & 0x20) | ((ci >> 2) & 0x1F)) & 0x1F;
                if (f2 == 0) { e->cls = RVCLS_C_SRLI; e->imm = (int32_t)sh; }
                else if (f2 == 1) { e->cls = RVCLS_C_SRAI; e->imm = (int32_t)sh; }
                else if (f2 == 2) { e->cls = RVCLS_C_ANDI; }
                else if (((ci >> 12) & 1) == 0) {
                    uint32_t fb = (ci >> 5) & 3;
                    e->cls = (uint8_t)(fb == 0 ? RVCLS_C_SUB : fb == 1 ? RVCLS_C_XOR :
                                       fb == 2 ? RVCLS_C_OR : RVCLS_C_AND);
                }
                return;
            }
            case 1: case 5: { /* C.JAL / C.J */
                int32_t off = (int32_t)(
                    ((ci >> 1) & 0x800) | ((ci >> 7) & 0x10) | ((ci >> 1) & 0x300)
                    | ((ci << 2) & 0x400) | ((ci >> 1) & 0x40) | ((ci << 1) & 0x80)
                    | ((ci >> 2) & 0xE) | ((ci << 3) & 0x20));
                if (off & 0x800) off |= (int32_t)0xFFFFF000;
                e->imm = off;
                e->cls = (uint8_t)(f3c == 1 ? RVCLS_C_JAL : RVCLS_C_J);
                return;
            }
            case 6: case 7: {
                int32_t off = (int32_t)(((ci >> 4) & 0x100) | ((ci >> 7) & 0x18) |
                              ((ci << 1) & 0x0C0) | ((ci >> 2) & 0x6) | ((ci << 3) & 0x20));
                if (off & 0x100) off |= (int32_t)0xFFFFFE00;
                e->imm = off;
                e->rd = (uint8_t)(8 + ((ci >> 7) & 7));
                e->rs1 = e->rd;
                e->cls = (uint8_t)(f3c == 6 ? RVCLS_C_BEQZ : RVCLS_C_BNEZ);
                return;
            }
            default: return;
            }
        }
        if (quad == 0) {
            e->rs1 = (uint8_t)(8 + ((ci >> 7) & 7));
            e->rs2 = (uint8_t)(8 + ((ci >> 2) & 7));
            e->rd = e->rs2;
            if (f3c == 2) {
                e->imm = (int32_t)(((ci >> 7) & 0x38) | ((ci >> 4) & 0x4) | ((ci << 1) & 0x40));
                e->cls = RVCLS_C_LW;
            } else if (f3c == 6) {
                e->imm = (int32_t)(((ci >> 7) & 0x38) | ((ci >> 4) & 0x4) | ((ci << 1) & 0x40));
                e->cls = RVCLS_C_SW;
            } else if (f3c == 0) {
                uint32_t nzuimm = ((ci >> 1) & 0x3C0) | ((ci >> 7) & 0x30) |
                                  ((ci >> 2) & 0x8) | ((ci >> 4) & 0x4);
                if (nzuimm != 0) {
                    e->imm = (int32_t)nzuimm;
                    e->cls = RVCLS_C_ADDI4SPN;
                } else {
                    /* Zcb: op=(ci>>5)&3: 0=C.LBU 1=C.LHU 2=C.LH (3=reserved/SB/SH space) */
                    uint32_t op = (ci >> 5) & 3;
                    if (op == 0) e->cls = RVCLS_C_LBU;
                    else if (op == 1) e->cls = RVCLS_C_LHU;
                    else if (op == 2) e->cls = RVCLS_C_LH;
                }
            } else if (f3c == 1) {
                e->cls = RVCLS_C_SB;
            } else if (f3c == 3) {
                e->cls = RVCLS_C_SH;
            } else if (f3c == 4) {
                /* Zcb ratified encoding: funct3=100, op1[12:11]=00 load /
                 * 01 store, bit10 = halfword, bit6 = byte uimm[0] (and LH
                 * sign), bit5 = halfword uimm[1]. The legacy f3c==0/nzuimm==0
                 * classes above are kept for compatibility. */
                uint32_t op1 = (ci >> 11) & 3;
                uint32_t b10 = (ci >> 10) & 1;
                uint32_t b6 = (ci >> 6) & 1;
                e->imm = b10 ? (int32_t)(((ci >> 5) & 1) << 1) : (int32_t)(b6 | (((ci >> 5) & 1) << 1)); /* byte: uimm[1:0]=bits[6:5] */
                if (op1 == 0)
                    e->cls = (uint8_t)(!b10 ? RVCLS_C_LBU : (b6 ? RVCLS_C_LH : RVCLS_C_LHU));
                else if (op1 == 1)
                    e->cls = (uint8_t)(b10 ? RVCLS_C_SH : RVCLS_C_SB);
            }
            return;
        }
        /* quad == 2 */
        e->rd = (uint8_t)((ci >> 7) & 0x1F);
        e->rs2 = (uint8_t)((ci >> 2) & 0x1F);
        e->rs1 = e->rd;
        if (f3c == 0) {
            e->imm = (int32_t)((((ci >> 7) & 0x20) | ((ci >> 2) & 0x1F)) & 0x1F);
            e->cls = RVCLS_C_SLLI;
        } else if (f3c == 2) {
            e->imm = (int32_t)(((ci >> 7) & 0x20) | ((ci >> 2) & 0x1C) | ((ci << 4) & 0xC0));
            if (e->rd) e->cls = RVCLS_C_LWSP;
        } else if (f3c == 6) {
            e->imm = (int32_t)(((ci >> 7) & 0x3C) | ((ci >> 1) & 0xC0));
            e->cls = RVCLS_C_SWSP;
        } else if (f3c == 4) {
            if (((ci >> 12) & 1) == 0) {
                e->cls = (e->rs2 == 0) ? RVCLS_C_JR : RVCLS_C_MV;
            } else if (e->rs2 != 0) {
                e->cls = RVCLS_C_ADD;
            } else if (e->rd != 0) {
                e->cls = RVCLS_C_JALR; /* jalr x1, rs1(=rd field), 0 */
            }
        }
        return;
    }
    /* 32-bit */
    uint32_t op = ins & 0x7F;
    e->rd = (uint8_t)((ins >> 7) & 0x1F);
    e->f3 = (uint8_t)((ins >> 12) & 7);
    e->rs1 = (uint8_t)((ins >> 15) & 0x1F);
    e->rs2 = (uint8_t)((ins >> 20) & 0x1F);
    switch (op) {
    case 0x37: e->cls = RVCLS_OP_LUI; e->imm = (int32_t)(ins & 0xFFFFF000u); break;
    case 0x17: e->cls = RVCLS_OP_AUIPC; e->imm = (int32_t)(ins & 0xFFFFF000u); break;
    case 0x6F: {
        int32_t imm = (int32_t)(((ins >> 31) & 1) << 20) | (int32_t)(((ins >> 21) & 0x3FF) << 1) |
                      (int32_t)(((ins >> 20) & 1) << 11) | (int32_t)(((ins >> 12) & 0xFF) << 12);
        if (imm & (1 << 20)) imm |= (int32_t)0xFFE00000;
        e->imm = imm; e->cls = RVCLS_OP_JAL; break;
    }
    case 0x67:
        if (e->f3 == 0) {
            int32_t imm = (int32_t)ins >> 20;
            e->imm = imm; e->cls = RVCLS_OP_JALR;
        }
        break;
    case 0x63: {
        int32_t imm = (int32_t)(((ins >> 31) & 1) << 12) | (int32_t)(((ins >> 8) & 0xF) << 1) |
                      (int32_t)(((ins >> 25) & 0x3F) << 5) | (int32_t)(((ins >> 7) & 1) << 11);
        if (imm & (1 << 12)) imm |= (int32_t)0xFFFFE000;
        e->imm = imm; e->cls = RVCLS_OP_BRANCH; break;
    }
    case 0x03: {
        int32_t imm = (int32_t)ins >> 20;
        e->imm = imm; e->cls = RVCLS_OP_LOAD; break;
    }
    case 0x23: {
        int32_t imm = (int32_t)(((ins >> 25) & 0x7F) << 5) | (int32_t)((ins >> 7) & 0x1F);
        if (imm & (1 << 11)) imm |= (int32_t)0xFFFFF000;
        e->imm = imm; e->cls = RVCLS_OP_STORE; break;
    }
    case 0x13: {
        int32_t imm = (int32_t)ins >> 20;
        uint32_t f7 = (uint32_t)imm >> 5;
        e->imm = imm;
        e->cls = RVCLS_OP_IMM;
        /* Zbb/Zbs shift forms (funct3 1/5) get their own class */
        if ((e->f3 == 1 || e->f3 == 5) && f7 != 0 && f7 != 0x20)
            e->cls = RVCLS_OP_IMMX;
        break;
    }
    case 0x33: {
        uint32_t f7 = (ins >> 25) & 0x7F;
        if (f7 == 0 || f7 == 0x20) { e->cls = RVCLS_OP_REG; e->imm = (int32_t)f7; }
        else if (f7 == 0x01 || f7 == 0x10 || f7 == 0x05 || f7 == 0x04 ||
                 f7 == 0x14 || f7 == 0x24 || f7 == 0x34) {
            e->cls = RVCLS_OP_REGX; e->imm = (int32_t)f7;
        }
        break;
    }
    case 0x73: e->imm = (int32_t)(ins >> 20); e->cls = RVCLS_SYSTEM; break;
    case 0x0F: e->cls = RVCLS_FENCE; break; /* FENCE / FENCE.I: NOP here */
    default: break;
    }
}

/* Insert instruction into cache (only for flash/ROM addresses) */
static inline void rv_icache_insert(rv_icache_t *cache, uint32_t pc,
                                     uint32_t instr, uint8_t size) {
    uint32_t idx = (pc >> 1) & RV_ICACHE_MASK;
    rv_icache_entry_t *e = &cache->entries[idx];
    e->tag = pc;
    e->instr = instr;
    e->size = size;
    rv_icache_predecode(e);
}

#endif /* RV_ICACHE_H */
