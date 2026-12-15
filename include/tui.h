/*
 * Native ncurses TUI debugger (--tui, cooperative mode: ARM M0+/M33
 * and RV32 Hazard3; threaded/corepool runs are rejected by main()
 * because the corepool workers have no pause/step handshake — see
 * src/main.c). Returns 0 on clean quit, -1 when ncurses support is
 * not compiled in or the terminal is unusable.
 */
#ifndef TUI_H
#define TUI_H

#include <stdint.h>
#include "rp2350_rv/rv_cpu.h"   /* rv_cpu_state_t for the RV32 snapshot API */

int picoemu_tui_run(void);

/* Optional DWARF ELF for the source pane (src/dwarf_src.c). The
 * parser accepts any ELF32-LE .debug_line (ARM and RV32 ELFs alike;
 * it does not inspect e_machine). */
void picoemu_tui_set_dwarf(const char *elf_path);

/* Arch-neutral snapshot of one viewed core, used by the ncurses
 * draw path and by the test suite (tui_snapshot_* are always
 * compiled, with or without ncurses). For ARM: regs[] = r0..r15,
 * link = LR, xpsr/vtor set, privilege = in_handler_mode ? 1 : 0
 * (Thread/Handler), is_nonsecure = TrustZone world. For RV32:
 * regs[] = x0..x15, regs_hi[] = x16..x31, link = x1 (ra),
 * sp = x2, mtvec/mepc/mcause/mstatus from the CSR file,
 * privilege = rv privilege (0=U, 3=M; Hazard3 has no S-mode). */
typedef struct {
    int is_rv32;
    int core;
    uint32_t pc;
    uint32_t sp;
    uint32_t link;
    uint32_t regs[16];
    uint32_t regs_hi[16];   /* RV32 x16..x31; zero for ARM */
    uint32_t xpsr;          /* ARM only */
    uint32_t vtor;          /* ARM only */
    uint32_t primask;       /* ARM only */
    uint32_t mtvec, mepc, mcause, mstatus;  /* RV32 only */
    uint32_t privilege;
    int is_nonsecure;       /* ARM only */
    int is_wfi;
    int is_halted;
    uint32_t step_count;
} tui_snapshot_t;

/* Fill *out from the ARM cores[] array. Returns 0 ok, -1 bad core. */
int tui_snapshot_arm(int core, tui_snapshot_t *out);
/* Fill *out from an RV32 hart state. Returns 0 ok, -1 NULL input. */
int tui_snapshot_rv(const rv_cpu_state_t *cpu, int core,
                    tui_snapshot_t *out);

/* Register the RV32 harts/bus with the TUI (called by main() after
 * RV setup, before the TUI run loop; resets are captured from the
 * harts' current PC/SP at registration time). is_rv32=0 restores
 * the ARM backend. Pointers must outlive picoemu_tui_run(). */
void picoemu_tui_set_rv(int is_rv32, rv_cpu_state_t *hart0,
                        rv_cpu_state_t *hart1, void *rv_bus);

/* 1 when the TUI backend is RV32 (test-visible state). */
int picoemu_tui_is_rv32(void);

#endif /* TUI_H */
