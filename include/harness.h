/*
 * Test-harness state (m33mu-inspired, clean-room):
 *  - --expect-bkpt CI signal
 *  - --capstone decode cross-check counters
 *  - GDB monitor virtual time / run-for deadline
 *  - flash-op counting, power-cut injection and op tracing
 *  - power-cycle request flag consumed by the run loops
 *
 * All of this is inert when unused: one predictable branch in BKPT
 * handling, one in cpu_step (capstone), deadline checks in
 * gdb_should_stop, and flash-op hooks at the ROM-intercept and
 * QSPI-direct layers (the two layers that mutate cpu.flash).
 */
#ifndef HARNESS_H
#define HARNESS_H

#include <stdint.h>

/* ==================================================================== */
/* --expect-bkpt                                                        */
/* ==================================================================== */
extern int32_t emulator_expect_bkpt_imm;        /* -1 = disabled */
extern int     emulator_expect_bkpt_hit;        /* matched BKPT seen */
extern int     emulator_expect_bkpt_exit_on_hit;/* CLI mode: exit(0) */

void emulator_expect_bkpt_set(int32_t imm, int exit_on_hit);
/* Called from instr_bkpt. Returns 1 when imm matches the expectation
 * (PASS printed, hit flag set; execution of this BKPT is suppressed). */
int  emulator_bkpt_check(uint8_t imm, uint32_t pc);

/* ==================================================================== */
/* --capstone decode cross-check (interpreter path only)                */
/* ==================================================================== */
extern int      capstone_check_enabled;
extern uint32_t capstone_check_every;   /* check every Nth insn; 1=all */
extern int      capstone_check_verbose; /* op_str in mnemonic-mismatch logs */
uint32_t capstone_check_count(void);
uint32_t capstone_mismatch_count(void);        /* length/decode mismatches */
uint32_t capstone_mnemonic_mismatch_count(void); /* mnemonic mismatches */
uint32_t capstone_skipped_count(void);         /* sampled, unclassified */
/* Our decoded base mnemonic for a Thumb instruction (no flag-set
 * 's', condition or .w/.n suffix), or NULL when unclassified
 * (length is still checked). Pure decode: works without libcapstone. */
const char *capstone_our_mnemonic(uint16_t i0, uint16_t i1, int is32);
int      capstone_compiled(void);       /* libcapstone linked in? */
void     capstone_check_insn(uint32_t pc, const uint8_t *bytes,
                             uint32_t avail, uint32_t our_len, int is_riscv);

/* ==================================================================== */
/* Virtual time + run-for deadline (GDB monitor)                        */
/* ==================================================================== */
uint64_t harness_vtime_cycles(void);
uint32_t harness_vtime_hz(void);
void     harness_run_for_us(uint32_t us);  /* us==0 disables */
void     harness_run_for_off(void);
int      harness_deadline_armed(void);
uint64_t harness_deadline_cycles(void);
/* 1 (once) when the armed deadline has been reached. */
int      harness_deadline_reached(void);
/* Non-consuming peek (WFE fast-forward wake check). */
int      harness_deadline_peek(void);
/* Remaining virtual µs to the deadline; 1 if armed, 0 if off. */
int      harness_deadline_remaining_us(uint32_t *out_us);

/* ==================================================================== */
/* Flash-op counting / cut injection / tracing                          */
/* ==================================================================== */
typedef enum {
    FLASH_OP_ERASE = 0,
    FLASH_OP_PROGRAM = 1,
    FLASH_OP_CHIP_ERASE = 2
} flash_op_kind_t;

/* Called BEFORE a flash-mutating op at the ROM-intercept layer
 * (flash_range_erase/program) or the QSPI-direct layer.
 * Returns 1 when an armed cut fires on this op: the caller MUST
 * abort the op (no flash bytes change) and let the run loop act on
 * harness_take_power_cycle(). Otherwise the op counter increments,
 * the op is traced (if enabled) and 0 is returned. */
int      harness_flash_op_begin(flash_op_kind_t kind, uint32_t addr, uint32_t len);
uint64_t harness_flash_op_count(void);
void     harness_flash_ops_reset(void);       /* counter only */
void     harness_flash_cut_set_opcount(uint64_t n);  /* 1-indexed; 0=off */
void     harness_flash_cut_set_erase(uint32_t addr);
void     harness_flash_cut_off(void);
int      harness_flash_cut_armed(void);
/* Fills buf with a status line; returns 1 if a cut has fired. */
int      harness_flash_cut_status(char *buf, int bufsz);
/* Powered-off dwell after a flash cut fires: the device stays off
 * (flash ops suppressed, run loops stop) until a power-cycle.
 * Cleared by harness_clear_ram() as part of power-cycle service. */
int      harness_powered_off(void);
int      harness_flash_trace_set(const char *path);  /* NULL = off */
const char *harness_flash_kind_name(flash_op_kind_t kind);

/* ==================================================================== */
/* Power-cycle                                                          */
/* ==================================================================== */
void harness_request_power_cycle(void);
int  harness_take_power_cycle(void);   /* 1 (once) when requested */
/* Full power-cycle is completed by a host-registered hook (main.c /
 * picoemu_wasm.c own the peripheral+core reset sequence; gdb.c and
 * the run loops only service the flag). Tests register a stub. */
void harness_set_power_cycle_hook(void (*fn)(void));
/* If a power cycle is pending: clear RAM + op counter, invoke the
 * hook (if any), return 1. Otherwise return 0. */
int  harness_service_power_cycle(void);
/* Zero all RAM backings (main SRAM, RP2350 520K window, XIP-SRAM
 * cache-as-RAM). Flash contents are kept. Also resets the flash-op
 * counter (an armed cut stays armed, re-based on the new boot). */
void harness_clear_ram(void);

#endif /* HARNESS_H */
