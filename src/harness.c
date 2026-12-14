/*
 * Test-harness state: expect-bkpt, capstone cross-check, virtual
 * time/run-for, flash-op counting/cut/trace, power-cycle flags.
 * See include/harness.h. Behaviour reimplemented clean-room from
 * the m33mu GDB-monitor concepts; no third-party code.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "harness.h"
#include "emulator.h"
#include "devtools.h"

#ifdef HAVE_CAPSTONE
#include <capstone/capstone.h>
#endif

/* ==================================================================== */
/* --expect-bkpt                                                        */
/* ==================================================================== */
int32_t emulator_expect_bkpt_imm = -1;
int     emulator_expect_bkpt_hit = 0;
int     emulator_expect_bkpt_exit_on_hit = 0;

void emulator_expect_bkpt_set(int32_t imm, int exit_on_hit)
{
    emulator_expect_bkpt_imm = imm;
    emulator_expect_bkpt_hit = 0;
    emulator_expect_bkpt_exit_on_hit = exit_on_hit;
}

int emulator_bkpt_check(uint8_t imm, uint32_t pc)
{
    if (emulator_expect_bkpt_imm < 0) return 0;
    if ((int32_t)imm != emulator_expect_bkpt_imm) return 0;
    emulator_expect_bkpt_hit = 1;
    fprintf(stderr, "[expect-bkpt] PASS bkpt #%u at PC=0x%08X\n",
            (unsigned)imm, (unsigned)pc);
    fflush(stderr);
    if (emulator_expect_bkpt_exit_on_hit) exit(0);
    return 1;
}

/* Spec-facing wrappers (declared in emulator.h): arm without the
 * exit-on-hit shortcut so CLI/tests stop through the normal loop
 * exit path (hit flag + run-loop break + process exit code). */
void emulator_expect_bkpt(int32_t imm)
{
    emulator_expect_bkpt_set(imm, 0);
}

int emulator_expect_bkpt_matched(void)
{
    return emulator_expect_bkpt_hit ? 1 : 0;
}

/* ==================================================================== */
/* --capstone decode cross-check                                        */
/* ==================================================================== */
int      capstone_check_enabled = 0;
uint32_t capstone_check_every = 1;
int      capstone_check_verbose = 0;
static uint32_t cs_checked = 0, cs_mismatched = 0, cs_seen = 0;
static uint32_t cs_mnem_mismatched = 0, cs_skipped = 0;
#define CS_MAX_REPORTS 20

uint32_t capstone_check_count(void)    { return cs_checked; }
uint32_t capstone_mismatch_count(void) { return cs_mismatched; }
uint32_t capstone_mnemonic_mismatch_count(void) { return cs_mnem_mismatched; }
uint32_t capstone_skipped_count(void)  { return cs_skipped; }

/* Our decoded Thumb base mnemonic (ARM syntax without flag-set 's',
 * condition code or .w/.n suffix), for the families classified here;
 * NULL = unclassified (length still cross-checked). 32-bit Thumb is
 * classified only for BL/BLX/B.W. Capstone naming follows the same
 * bases (notably stm/ldm for the T1 multiple transfer, rsb for the
 * NEG encoding, mov for LSL#0). */
const char *capstone_our_mnemonic(uint16_t i0, uint16_t i1, int is32)
{
    if (is32) {
        if ((i0 & 0xF800u) != 0xF000u) return NULL;
        if ((i1 & 0xC000u) == 0xC000u)            /* 11xx: BL / BLX(imm) */
            return (i1 & 0x1000u) ? "bl" : "blx";
        if ((i1 & 0xC000u) == 0x8000u) return "b"; /* 10xx: B.W cond/uncond */
        return NULL;
    }
    {
        uint8_t top8 = (uint8_t)(i0 >> 8);
        uint16_t top5 = (uint16_t)(i0 >> 11);
        if (top8 == 0xBE) return "bkpt";
        if (top8 == 0xDF) return "svc";
        if (top8 == 0xDE) return "udf";
        if (top8 >= 0xE0 && top8 <= 0xE7) return "b";
        if (top8 >= 0xD0 && top8 <= 0xDD) return "b";
        if (top8 >= 0xC8 && top8 <= 0xCF) return "ldm";
        if (top8 >= 0xC0 && top8 <= 0xC7) return "stm";
        if (top8 == 0xB4 || top8 == 0xB5) return "push";
        if (top8 == 0xBC || top8 == 0xBD) return "pop";
        if (top8 == 0xB1 || top8 == 0xB3) return "cbz";
        if (top8 == 0xB9 || top8 == 0xBB) return "cbnz";
        if (top8 == 0xB6) return (i0 & 0x0010u) ? "cpsid" : "cpsie";
        if (top8 == 0xBF) {
            if ((i0 & 0x000Fu) != 0) return "it";
            switch ((i0 >> 4) & 0xFu) {
            case 0x0: return "nop";
            case 0x1: return "yield";
            case 0x2: return "wfe";
            case 0x3: return "wfi";
            case 0x4: return "sev";
            default: return NULL;
            }
        }
        if (top8 == 0xB2) {
            switch ((i0 >> 6) & 0x3u) {
            case 0x0: return "sxth";
            case 0x1: return "sxtb";
            case 0x2: return "uxth";
            default: return "uxtb";
            }
        }
        if (top8 == 0xBA) {
            switch ((i0 >> 6) & 0x3u) {
            case 0x0: return "rev";
            case 0x1: return "rev16";
            case 0x3: return "revsh";
            default: return NULL;
            }
        }
        if (top8 == 0xB0) return (i0 & 0x0080u) ? "sub" : "add"; /* SP imm7 */
        if ((i0 & 0xF800u) == 0xA000u) return "adr";
        if ((i0 & 0xF800u) == 0xA800u) return "add";  /* ADD Rd, SP, #imm8 */
        if ((i0 & 0xFC00u) == 0x4400u) {              /* hi-register ops */
            switch ((i0 >> 8) & 0x3u) {
            case 0x0: return "add";
            case 0x1: return "cmp";
            case 0x2: return "mov";
            default: return (i0 & 0x0080u) ? "blx" : "bx";
            }
        }
        if ((i0 & 0xFC00u) == 0x4000u) {              /* data-processing reg */
            static const char *const dp[16] = {
                "and", "eor", "lsl", "lsr", "asr", "adc", "sbc", "ror",
                "tst", "rsb", "cmp", "cmn", "orr", "mul", "bic", "mvn"
            };
            return dp[(i0 >> 6) & 0xFu];
        }
        if ((i0 & 0xFE00u) == 0x5000u) {              /* load/store reg offset */
            static const char *const ls[8] = {
                "str", "strh", "strb", "ldrsb", "ldr", "ldrh", "ldrb", "ldrsh"
            };
            return ls[(i0 >> 9) & 0x7u];
        }
        switch (top5) {
        case 0x00: return ((i0 >> 6) & 0x1Fu) == 0 ? "mov" : "lsl"; /* LSL#0 alias */
        case 0x01: return "lsr";
        case 0x02: return "asr";
        case 0x03: return (i0 & 0x0400u) ? "sub" : "add"; /* 00011: bit10 sub */
        case 0x04: return "mov";
        case 0x05: return "cmp";
        case 0x06: return "add";
        case 0x07: return "sub";
        case 0x09: return "ldr";   /* literal */
        case 0x0C: return "str";
        case 0x0D: return "ldr";
        case 0x0E: return "strb";
        case 0x0F: return "ldrb";
        case 0x10: return "strh";
        case 0x11: return "ldrh";
        case 0x12: return "str";   /* SP-relative */
        case 0x13: return "ldr";
        default: return NULL;
        }
    }
}

#if defined(HAVE_CAPSTONE)
/* Accept capstone's mnemonic for our base: optional flag-set 's',
 * condition suffix and .w/.n width suffix in any of capstone's
 * orders, plus the it/itt/ite... family. */
static int cap_is_cond2(char a, char b)
{
    static const char conds[][2] = {
        {'e','q'}, {'n','e'}, {'c','s'}, {'h','s'}, {'c','c'}, {'l','o'},
        {'m','i'}, {'p','l'}, {'v','s'}, {'v','c'}, {'h','i'}, {'l','s'},
        {'g','e'}, {'l','t'}, {'g','t'}, {'l','e'}, {'a','l'}
    };
    size_t i;
    for (i = 0; i < sizeof(conds) / sizeof(conds[0]); i++)
        if (conds[i][0] == a && conds[i][1] == b) return 1;
    return 0;
}

static int cap_mnem_match(const char *cap, const char *base)
{
    size_t bl = strlen(base);
    const char *r;
    if (strncmp(cap, base, bl) != 0) return 0;
    r = cap + bl;
    if (strcmp(base, "it") == 0) {
        while (*r == 'e' || *r == 't') r++;
        return *r == '\0';
    }
    if (*r == 's') r++;
    if (cap_is_cond2(r[0], r[1]) && (r[2] == '\0' || r[2] == '.' || r[2] == 's'))
        r += 2;
    if (*r == 's') r++;
    if (r[0] == '.' && (r[1] == 'w' || r[1] == 'n')) r += 2;
    if (*r == 's') r++;
    return *r == '\0';
}
#endif
int      capstone_compiled(void)
{
#ifdef HAVE_CAPSTONE
    return 1;
#else
    return 0;
#endif
}

void capstone_check_insn(uint32_t pc, const uint8_t *bytes,
                         uint32_t avail, uint32_t our_len, int is_riscv)
{
    if (!capstone_check_enabled) return;
    cs_seen++;
    if (capstone_check_every > 1 && (cs_seen % capstone_check_every) != 0)
        return;
    cs_checked++;
#ifdef HAVE_CAPSTONE
    static csh handle = 0;
    static int cs_err_reported = 0;
    if (!handle) {
        cs_arch arch; cs_mode mode;
        if (is_riscv) {
#if defined(CS_ARCH_RISCV)
            arch = CS_ARCH_RISCV; mode = CS_MODE_RISCV32;
#else
            return; /* RISC-V not in this capstone build; ARM-only */
#endif
        } else {
            arch = CS_ARCH_ARM; mode = CS_MODE_THUMB;
        }
        if (cs_open(arch, mode, &handle) != CS_ERR_OK) {
            if (!cs_err_reported) {
                fprintf(stderr, "[capstone] cs_open failed; checks disabled\n");
                cs_err_reported = 1;
            }
            capstone_check_enabled = 0;
            return;
        }
        cs_option(handle, CS_OPT_DETAIL, CS_OPT_OFF);
    }
    cs_insn *insn = NULL;
    size_t n = cs_disasm(handle, bytes, avail, pc, 0, &insn);
    if (n == 0 || (uint32_t)insn[0].size != our_len) {
        cs_mismatched++;
        if (cs_mismatched <= CS_MAX_REPORTS) {
            fprintf(stderr,
                    "[capstone] MISMATCH pc=0x%08X our_len=%u cs_len=%u"
                    " cs=%s %s bytes=%02x %02x %02x %02x\n",
                    (unsigned)pc, (unsigned)our_len,
                    n ? (unsigned)insn[0].size : 0u,
                    n ? insn[0].mnemonic : "(none)",
                    n ? insn[0].op_str : "",
                    avail > 0 ? bytes[0] : 0, avail > 1 ? bytes[1] : 0,
                    avail > 2 ? bytes[2] : 0, avail > 3 ? bytes[3] : 0);
        }
    }
    /* Mnemonic cross-check (ARM Thumb families classified above;
     * RISC-V stays length-only as no RV call site samples today). */
    if (!is_riscv && n != 0 && insn) {
        uint16_t ci0 = (uint16_t)(bytes[0] | ((uint32_t)bytes[1] << 8));
        uint16_t ci1 = (avail >= 4 && our_len >= 4)
            ? (uint16_t)(bytes[2] | ((uint32_t)bytes[3] << 8)) : 0;
        const char *ours = capstone_our_mnemonic(ci0, ci1, our_len >= 4);
        if (!ours) {
            cs_skipped++;
        } else if (!cap_mnem_match(insn[0].mnemonic, ours)) {
            cs_mnem_mismatched++;
            if (cs_mnem_mismatched <= CS_MAX_REPORTS) {
                if (capstone_check_verbose)
                    fprintf(stderr,
                            "[capstone] MNEM-MISMATCH pc=0x%08X bytes=%02x %02x %02x %02x ours=%s cs=%s %s\n",
                            (unsigned)pc, bytes[0], bytes[1],
                            avail > 2 ? bytes[2] : 0, avail > 3 ? bytes[3] : 0,
                            ours, insn[0].mnemonic, insn[0].op_str);
                else
                    fprintf(stderr,
                            "[capstone] MNEM-MISMATCH pc=0x%08X bytes=%02x %02x %02x %02x ours=%s cs=%s\n",
                            (unsigned)pc, bytes[0], bytes[1],
                            avail > 2 ? bytes[2] : 0, avail > 3 ? bytes[3] : 0,
                            ours, insn[0].mnemonic);
            }
        }
    }
    if (insn) cs_free(insn, n);
#else
    (void)pc; (void)bytes; (void)avail; (void)our_len; (void)is_riscv;
    /* Not compiled in: main() warns at startup when --capstone asked. */
#endif
}

/* ==================================================================== */
/* Virtual time + run-for deadline                                      */
/* ==================================================================== */
static uint64_t run_for_deadline = 0;   /* 0 = off */

uint64_t harness_vtime_cycles(void) { return global_cycle_count; }

uint32_t harness_vtime_hz(void)
{
    uint32_t c = timing_config.cycles_per_us;
    return c ? c * 1000000u : 0;
}

void harness_run_for_off(void) { run_for_deadline = 0; }

void harness_run_for_us(uint32_t us)
{
    if (us == 0) { run_for_deadline = 0; return; }
    uint32_t cpu = timing_config.cycles_per_us ? timing_config.cycles_per_us : 1;
    run_for_deadline = global_cycle_count + (uint64_t)us * cpu;
}

int      harness_deadline_armed(void)   { return run_for_deadline != 0; }
uint64_t harness_deadline_cycles(void) { return run_for_deadline; }

int harness_deadline_reached(void)
{
    if (!run_for_deadline) return 0;
    if (global_cycle_count >= run_for_deadline) {
        run_for_deadline = 0;
        return 1;
    }
    return 0;
}

/* Non-consuming peek (WFE fast-forward wake check; gdb_should_stop
 * remains the consuming stop trigger). Re-added after the expect
 * worktree merge — the gdbmon salvage in main needs both helpers. */
int harness_deadline_peek(void)
{
    return run_for_deadline && global_cycle_count >= run_for_deadline;
}

int harness_deadline_remaining_us(uint32_t *out_us)
{
    if (!run_for_deadline) return 0;
    uint32_t cpu = timing_config.cycles_per_us ? timing_config.cycles_per_us : 1;
    if (global_cycle_count >= run_for_deadline) {
        if (out_us) *out_us = 0;
        return 1;
    }
    uint64_t rem = (run_for_deadline - global_cycle_count) / cpu;
    if (out_us) *out_us = rem > 0xFFFFFFFFu ? 0xFFFFFFFFu : (uint32_t)rem;
    return 1;
}

/* ==================================================================== */
/* Flash-op counting / cut / trace                                      */
/* ==================================================================== */
static uint64_t flash_ops = 0;
/* cut modes: 0=off 1=opcount(n) 2=erase-addr */
static int      cut_mode = 0;
static uint64_t cut_op_n = 0;
static uint32_t cut_erase_addr = 0;
/* fired record (persists until next arm/off/power-cycle reset note) */
static int      cut_fired = 0;
static flash_op_kind_t cut_fired_kind = FLASH_OP_ERASE;
static uint32_t cut_fired_addr = 0, cut_fired_len = 0;
static uint64_t cut_fired_op = 0;

static FILE *flash_trace_fp = NULL;
/* Latched when an armed cut fires; cleared only by power-cycle
 * (harness_clear_ram). While set, flash ops are suppressed. */
static int powered_off = 0;

int harness_powered_off(void) { return powered_off; }

const char *harness_flash_kind_name(flash_op_kind_t kind)
{
    switch (kind) {
    case FLASH_OP_ERASE:      return "erase";
    case FLASH_OP_PROGRAM:    return "program";
    case FLASH_OP_CHIP_ERASE: return "chip-erase";
    }
    return "?";
}

uint64_t harness_flash_op_count(void) { return flash_ops; }
void     harness_flash_ops_reset(void) { flash_ops = 0; }

void harness_flash_cut_set_opcount(uint64_t n)
{
    cut_fired = 0;
    if (n == 0) { cut_mode = 0; return; }
    cut_mode = 1; cut_op_n = n;
}

void harness_flash_cut_set_erase(uint32_t addr)
{
    cut_fired = 0;
    cut_mode = 2; cut_erase_addr = addr;
}

void harness_flash_cut_off(void) { cut_mode = 0; cut_op_n = 0; }
int  harness_flash_cut_armed(void) { return cut_mode != 0; }

int harness_flash_cut_status(char *buf, int bufsz)
{
    if (buf && bufsz > 0) {
        if (cut_fired) {
            snprintf(buf, (size_t)bufsz, "fired op=%llu kind=%s addr=0x%08X len=%u%s",
                     (unsigned long long)cut_fired_op,
                     harness_flash_kind_name(cut_fired_kind),
                     (unsigned)cut_fired_addr, (unsigned)cut_fired_len,
                     powered_off ? " powered=off" : "");
        } else if (cut_mode == 1) {
            snprintf(buf, (size_t)bufsz, "armed opcount=%llu (next op=%llu)",
                     (unsigned long long)cut_op_n,
                     (unsigned long long)(flash_ops + 1));
        } else if (cut_mode == 2) {
            snprintf(buf, (size_t)bufsz, "armed erase addr=0x%08X",
                     (unsigned)cut_erase_addr);
        } else {
            snprintf(buf, (size_t)bufsz, "off");
        }
    }
    return cut_fired;
}

int harness_flash_trace_set(const char *path)
{
#ifdef __EMSCRIPTEN__
    (void)path;
    return -1; /* no host filesystem in the browser build */
#else
    if (flash_trace_fp) { fclose(flash_trace_fp); flash_trace_fp = NULL; }
    if (!path) return 0;
    flash_trace_fp = fopen(path, "a");
    return flash_trace_fp ? 0 : -1;
#endif
}

int harness_flash_op_begin(flash_op_kind_t kind, uint32_t addr, uint32_t len)
{
    /* Powered-off dwell: the device is off, so every flash op is
     * suppressed (not counted, not traced) until power-cycle. */
    if (powered_off) return 1;
    uint64_t next_op = flash_ops + 1;
    int fire = 0;
    if (cut_mode == 1 && next_op == cut_op_n) fire = 1;
    if (cut_mode == 2 && (kind == FLASH_OP_ERASE || kind == FLASH_OP_CHIP_ERASE)) {
        uint32_t end = addr + len;
        if (len == 0 || (cut_erase_addr >= addr && cut_erase_addr < end))
            fire = 1;
    }
    if (fire) {
        cut_fired = 1;
        cut_fired_kind = kind;
        cut_fired_addr = addr;
        cut_fired_len = len;
        cut_fired_op = next_op;
        cut_mode = 0; cut_op_n = 0;   /* spent */
        /* Powered-off dwell (NOT an auto power-cycle): the cut
         * aborts this op and latches power off; the run loops stop
         * via gdb_should_stop and stay stopped (continue re-stops)
         * until an explicit monitor power-cycle service. */
        powered_off = 1;
        fprintf(stderr,
                "[flash-cut] power cut before op %llu (%s addr=0x%08X len=%u); device powered off until power-cycle\n",
                (unsigned long long)next_op,
                harness_flash_kind_name(kind),
                (unsigned)addr, (unsigned)len);
        return 1;
    }
    flash_ops = next_op;
    if (flash_trace_fp) {
        fprintf(flash_trace_fp, "op=%llu kind=%s addr=0x%08X len=%u vtime=%llu\n",
                (unsigned long long)flash_ops,
                harness_flash_kind_name(kind), (unsigned)addr,
                (unsigned)len,
                (unsigned long long)global_cycle_count);
        fflush(flash_trace_fp);
    }
    return 0;
}

/* ==================================================================== */
/* Power-cycle                                                          */
/* ==================================================================== */
static int power_cycle_pending = 0;

void harness_request_power_cycle(void) { power_cycle_pending = 1; }

int harness_take_power_cycle(void)
{
    int p = power_cycle_pending;
    power_cycle_pending = 0;
    return p;
}

static void (*power_cycle_hook)(void) = NULL;
void harness_set_power_cycle_hook(void (*fn)(void)) { power_cycle_hook = fn; }

int harness_service_power_cycle(void)
{
    if (!harness_take_power_cycle()) return 0;
    harness_clear_ram();
    if (power_cycle_hook) power_cycle_hook();
    return 1;
}

void harness_clear_ram(void)
{
    memset(cpu.ram, 0, RAM_SIZE);
    if (rp2350_sram_ptr) memset(rp2350_sram_ptr, 0, 520 * 1024);
    memset(membus_xip_sram(), 0, XIP_SRAM_SIZE);
    /* Op counting re-bases on the new boot; an armed cut stays armed
     * (its opcount mode now counts from this power-up), a fired
     * record is kept for `flash cut status`. */
    flash_ops = 0;
    run_for_deadline = 0;
    powered_off = 0;
}
