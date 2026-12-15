/*
 * Native curses TUI debugger (--tui).
 *
 * Panes: registers (both cores viewable), PC halfword window,
 * memory window, breakpoint list (shared with the GDB stub state),
 * Secure/Non-secure + privilege status. Keys:
 *   c  continue (stops on breakpoint; any key pauses)
 *   s  single-step viewed core
 *   b  toggle breakpoint at viewed PC
 *   m  set memory-pane address (hex prompt)
 *   t  switch viewed core (0/1)
 *   r  reset viewed core (ARM: from its vector table; RV32: to the
 *      entry PC/SP captured when main() registered the harts)
 *   q  quit
 *
 * Cooperative mode only (main() enforces): ARM dual_core_step /
 * cpu_step_core drive execution; RV32 harts run through
 * rv_run_block(1) + rv_rom_intercept with the same per-instruction
 * peripheral tick subset as main()'s RV loop (CLINT, UART, PIO,
 * USB, TIMER0/1 bridge, hart1 launch check). Threaded (corepool)
 * runs are rejected by main(): workers execute under emu_lock
 * quanta with no pause/step handshake (include/corepool.h exposes
 * start/stop/wake/lock only), so sampling/stepping would race them.
 * With -dwarf <elf>, a source pane shows the DWARF line-program
 * file/line for the viewed PC plus ±2 lines of host source context
 * (dwarf_src.c; needs >=30 rows). The DWARF parser accepts any
 * ELF32-LE (ARM and RV32 ELFs alike; e_machine is not inspected).
 *
 * Compiled out (stub returning -1) when ncurses was not found at
 * configure time (HAVE_NCURSES) and always in the WASM build. The
 * snapshot helpers (tui_snapshot_*) are compiled unconditionally
 * so the suite can test the sampling path without a terminal.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "tui.h"
#include "emulator.h"
#include "gdb.h"
#include "harness.h"
#include "dwarf_src.h"
#include "rp2350_rv/rv_cpu.h"
#include "rp2350_rv/rv_membus.h"
#include "rp2350_rv/rv_bootrom.h"
#include "rp2350_rv/rv_clint.h"
#include "rp2350_rv/rp2350_periph.h"
#include "timer.h"
#include "uart.h"
#include "pio.h"
#include "usb.h"

/* ---- arch-neutral snapshots (always compiled) ------------------- */

int tui_snapshot_arm(int core, tui_snapshot_t *out) {
    if (!out || core < 0 || core >= NUM_CORES) return -1;
    const cpu_state_dual_t *c = &cores[core];
    memset(out, 0, sizeof(*out));
    out->is_rv32 = 0;
    out->core = core;
    out->pc = c->r[15];
    out->sp = c->r[13];
    out->link = c->r[14];
    for (int i = 0; i < 16; i++) out->regs[i] = c->r[i];
    out->xpsr = c->xpsr;
    out->vtor = c->vtor;
    out->primask = c->primask;
    out->privilege = c->in_handler_mode ? 1u : 0u;
    out->is_nonsecure = (int)c->is_nonsecure;
    out->is_wfi = c->is_wfi;
    out->is_halted = c->is_halted;
    out->step_count = c->step_count;
    return 0;
}

int tui_snapshot_rv(const rv_cpu_state_t *cpu, int core,
                    tui_snapshot_t *out) {
    if (!cpu || !out) return -1;
    memset(out, 0, sizeof(*out));
    out->is_rv32 = 1;
    out->core = core;
    out->pc = cpu->pc;
    out->sp = cpu->x[2];
    out->link = cpu->x[1];
    for (int i = 0; i < 16; i++) out->regs[i] = cpu->x[i];
    for (int i = 0; i < 16; i++) out->regs_hi[i] = cpu->x[16 + i];
    out->mtvec = cpu->csr[CSR_MTVEC];
    out->mepc = cpu->csr[CSR_MEPC];
    out->mcause = cpu->csr[CSR_MCAUSE];
    out->mstatus = cpu->csr[CSR_MSTATUS];
    out->privilege = cpu->privilege;
    out->is_wfi = cpu->is_wfi;
    out->is_halted = cpu->is_halted;
    out->step_count = cpu->step_count;
    return 0;
}

/* ---- RV32 backend registration ---------------------------------- */

static int tui_is_rv = 0;
static rv_cpu_state_t *tui_rv_hart[2] = {NULL, NULL};
static rv_membus_state_t *tui_rv_bus = NULL;
static uint32_t tui_rv_reset_pc[2] = {0, 0};
static uint32_t tui_rv_reset_sp[2] = {0, 0};

void picoemu_tui_set_rv(int is_rv32, rv_cpu_state_t *hart0,
                        rv_cpu_state_t *hart1, void *rv_bus) {
    tui_is_rv = is_rv32 ? 1 : 0;
    tui_rv_hart[0] = hart0;
    tui_rv_hart[1] = hart1;
    tui_rv_bus = (rv_membus_state_t *)rv_bus;
    for (int i = 0; i < 2; i++) {
        tui_rv_reset_pc[i] = tui_rv_hart[i] ? tui_rv_hart[i]->pc : 0;
        tui_rv_reset_sp[i] = tui_rv_hart[i] ? tui_rv_hart[i]->x[2] : 0;
    }
}

int picoemu_tui_is_rv32(void) { return tui_is_rv; }

/* One peripheral tick after an RV instruction, mirroring the subset
 * of main()'s RV loop that keeps firmware making progress (CLINT
 * timer/interrupts, UART/PIO/USB stepping, TIMER0/1 microsecond
 * bridge, hart1 launch mailbox). Keep in sync with main.c. */
static void tui_rv_tick(void) {
    rv_membus_state_t *bus = tui_rv_bus;
    if (!bus) return;
    rv_clint_tick(&bus->clint, 1);
    uart_tick();
    pio_step();
    usb_step();
    rv_usb_irq_bridge(bus);
    if (bus->clint.cycle_accum == 0) {
        uint32_t t0 = timer_state.intr;
        uint32_t t1 = bus->periph.timer1.intr;
        timer_tick(1);
        rp2350_timer1_tick(&bus->periph, 1);
        if ((timer_state.intr & ~t0) != 0)
            rv_clint_timer_fired(&bus->clint, 0);
        if ((bus->periph.timer1.intr & ~t1) != 0)
            rv_clint_timer_fired(&bus->clint, 1);
    }
    if (tui_rv_hart[0]) rv_clint_check_interrupts(&bus->clint, tui_rv_hart[0]);
    if (tui_rv_hart[1] && !tui_rv_hart[1]->is_halted)
        rv_clint_check_interrupts(&bus->clint, tui_rv_hart[1]);
    if (tui_rv_hart[1] && tui_rv_hart[1]->is_halted) {
        uint32_t h1_entry, h1_sp, h1_arg;
        if (rv_membus_check_hart1_launch(bus, &h1_entry, &h1_sp, &h1_arg)) {
            rv_cpu_reset(tui_rv_hart[1], h1_entry);
            tui_rv_hart[1]->x[2] = h1_sp;
            tui_rv_hart[1]->x[10] = h1_arg;
            fprintf(stderr, "[TUI] Hart 1 launched: PC=0x%08X SP=0x%08X a0=0x%08X\n",
                    h1_entry, h1_sp, h1_arg);
        }
    }
}

/* Execute one RV instruction on hart `core` (ROM intercept first,
 * exactly as main()'s loop; a hart in WFI is woken only by the tick
 * interrupt check, then stepped if it left WFI). Returns 0 when an
 * instruction ran, -1 when the hart is halted. */
static int tui_rv_step_one(int core) {
    if (core < 0 || core > 1 || !tui_rv_hart[core]) return -1;
    rv_cpu_state_t *cpu = tui_rv_hart[core];
    if (cpu->is_halted) return -1;
    if (cpu->is_wfi) {
        tui_rv_tick();
        if (cpu->is_wfi) return 0; /* still asleep; tick already ran */
    }
    if (!rv_rom_intercept(cpu))
        rv_run_block(cpu, 1);
    tui_rv_tick();
    return 0;
}

#ifdef HAVE_NCURSES
#include <ncurses.h>

static const char *tui_dwarf_path = NULL;
void picoemu_tui_set_dwarf(const char *elf_path) { tui_dwarf_path = elf_path; }

/* Source-pane cache: re-read the file only when (file,line) changes. */
static char src_cache_file[512] = "";
static uint32_t src_cache_line = 0;
static char src_ctx[5][160];
static int src_ctx_valid = 0;

static void tui_src_refresh(const char *file, uint32_t line) {
    if (src_ctx_valid && line == src_cache_line &&
        strcmp(file, src_cache_file) == 0)
        return;
    snprintf(src_cache_file, sizeof(src_cache_file), "%s", file);
    src_cache_line = line;
    src_ctx_valid = 0;
    for (int i = 0; i < 5; i++) src_ctx[i][0] = '\0';
    FILE *fp = fopen(file, "r");
    if (!fp) return;
    char buf[512];
    uint32_t cur = 0;
    while (fgets(buf, sizeof(buf), fp)) {
        cur++;
        if (cur + 2 < line || cur > line + 2) continue;
        int slot = (int)(cur + 2 - line);   /* 0..4 around current */
        if (slot < 0 || slot > 4) continue;
        size_t len = strlen(buf);
        while (len > 0 && (buf[len-1] == '\n' || buf[len-1] == '\r')) buf[--len] = '\0';
        /* Expand leading tabs crudely for column alignment. */
        snprintf(src_ctx[slot], sizeof(src_ctx[slot]), "%5u %s", (unsigned)cur, buf);
        if (cur >= line + 2) break;
    }
    fclose(fp);
    src_ctx_valid = 1;
}

static int view_core = 0;
static uint32_t mem_addr = 0;
static int mem_addr_init = 0;
static char status_msg[96] = "";

static int tui_bp_at(uint32_t pc) {
    for (int i = 0; i < GDB_MAX_BREAKPOINTS; i++)
        if (gdb.bp_active[i] && gdb.breakpoints[i] == pc) return i;
    return -1;
}

static void tui_toggle_bp(uint32_t pc) {
    int at = tui_bp_at(pc);
    if (at >= 0) {
        gdb.bp_active[at] = 0;
        snprintf(status_msg, sizeof(status_msg), "breakpoint removed 0x%08X", pc);
        return;
    }
    for (int i = 0; i < GDB_MAX_BREAKPOINTS; i++) {
        if (!gdb.bp_active[i]) {
            gdb.bp_active[i] = 1;
            gdb.breakpoints[i] = pc;
            snprintf(status_msg, sizeof(status_msg), "breakpoint set 0x%08X", pc);
            return;
        }
    }
    snprintf(status_msg, sizeof(status_msg), "breakpoint table full");
}

/* Viewed core's PC for breakpoint/source purposes: ARM strips the
 * Thumb bit; RV32 PCs are already 2-byte aligned. */
static uint32_t tui_view_pc(void) {
    if (tui_is_rv) {
        rv_cpu_state_t *c = tui_rv_hart[view_core & 1];
        return c ? c->pc : 0;
    }
    return cores[view_core].r[15] & ~1u;
}

static uint8_t tui_mem_read8(uint32_t addr) {
    if (tui_is_rv && tui_rv_bus) return rv_mem_read8(tui_rv_bus, addr);
    return mem_read8(addr);
}
static uint16_t tui_mem_read16(uint32_t addr) {
    if (tui_is_rv && tui_rv_bus) return rv_mem_read16(tui_rv_bus, addr);
    return mem_read16(addr);
}

static void tui_draw(void) {
    int vc = view_core;
    if (vc < 0 || vc >= NUM_CORES) vc = 0;
    tui_snapshot_t s;
    if (tui_is_rv) {
        if (tui_snapshot_rv(tui_rv_hart[vc], vc, &s) < 0)
            memset(&s, 0, sizeof(s));
    } else {
        tui_snapshot_arm(vc, &s);
    }
    uint32_t pc = s.is_rv32 ? s.pc : (s.pc & ~1u);

    erase();
    if (s.is_rv32) {
        mvprintw(0, 0, "picoemu TUI  hart=%d  RV32  priv=%s  %s  steps=%u  vtime=%llu",
                 vc,
                 s.privilege == 3u ? "M" : "U",
                 s.is_wfi ? "WFI" : (s.is_halted ? "halted" : "running"),
                 (unsigned)s.step_count,
                 (unsigned long long)harness_vtime_cycles());
        mvprintw(1, 0, "mtvec=0x%08X mepc=0x%08X mcause=0x%08X mstatus=0x%08X",
                 (unsigned)s.mtvec, (unsigned)s.mepc,
                 (unsigned)s.mcause, (unsigned)s.mstatus);
        mvprintw(2, 0, "ra(x1)=0x%08X sp(x2)=0x%08X",
                 (unsigned)s.link, (unsigned)s.sp);
    } else {
        mvprintw(0, 0, "picoemu TUI  core=%d  %s  primask=%u  %s  steps=%u  vtime=%llu",
                 vc,
                 s.is_nonsecure ? "Non-secure" : "Secure",
                 (unsigned)s.primask,
                 s.is_wfi ? "WFI" : (s.is_halted ? "halted" : "running"),
                 (unsigned)s.step_count,
                 (unsigned long long)harness_vtime_cycles());
        mvprintw(1, 0, "VTOR=0x%08X XPSR=0x%08X LR=0x%08X SP=0x%08X",
                 (unsigned)s.vtor, (unsigned)s.xpsr,
                 (unsigned)s.link, (unsigned)s.sp);
    }

    if (s.is_rv32) {
        /* Register pane: x0..x31 over rows 4..11 (4 per row). */
        mvprintw(3, 0, "Registers (hart %d, x0..x31):", vc);
        for (int i = 0; i < 32; i++) {
            uint32_t v = i < 16 ? s.regs[i] : s.regs_hi[i - 16];
            mvprintw(4 + i / 4, (i % 4) * 20, "x%-2d=0x%08X", i, (unsigned)v);
        }
        mvprintw(12, 0, "PC window @0x%08X:", (unsigned)pc);
        for (int i = 0; i < 8; i++) {
            uint16_t hw = tui_mem_read16(pc + (uint32_t)i * 2);
            if (i == 0) attron(A_REVERSE);
            mvprintw(13, i * 11, "%04X", hw);
            if (i == 0) attroff(A_REVERSE);
        }
        if (!mem_addr_init) { mem_addr = s.sp & ~0xFu; mem_addr_init = 1; }
        mvprintw(14, 0, "Memory @0x%08X:", (unsigned)mem_addr);
        for (int row = 0; row < 4; row++) {
            mvprintw(15 + row, 0, "0x%08X:", (unsigned)(mem_addr + row * 16));
            for (int i = 0; i < 16; i++)
                mvprintw(15 + row, 12 + i * 3, "%02X",
                         tui_mem_read8(mem_addr + (uint32_t)row * 16 + i));
        }
        mvprintw(19, 0, "Breakpoints:");
        int col = 0;
        for (int i = 0; i < GDB_MAX_BREAKPOINTS; i++) {
            if (!gdb.bp_active[i]) continue;
            mvprintw(20 + col / 3, (col % 3) * 20, "#%d 0x%08X", i,
                     (unsigned)gdb.breakpoints[i]);
            col++;
        }
        if (col == 0) mvprintw(20, 0, "(none)");
    } else {
        cpu_state_dual_t *c = &cores[vc];
        (void)c;
        /* Register pane */
        mvprintw(3, 0, "Registers (core %d):", vc);
        for (int i = 0; i < 12; i++) {
            mvprintw(4 + i / 4, (i % 4) * 20, "r%-2d=0x%08X", i, (unsigned)s.regs[i]);
        }
        mvprintw(7, 0, "r12=0x%08X", (unsigned)s.regs[12]);
        mvprintw(7, 20, "r13(sp)=0x%08X", (unsigned)s.regs[13]);
        mvprintw(7, 40, "r14(lr)=0x%08X", (unsigned)s.regs[14]);
        mvprintw(8, 0, "r15(pc)=0x%08X", (unsigned)s.regs[15]);

        /* PC window */
        mvprintw(9, 0, "PC window @0x%08X:", (unsigned)pc);
        for (int i = 0; i < 8; i++) {
            uint16_t hw = tui_mem_read16(pc + (uint32_t)i * 2);
            if (i == 0) attron(A_REVERSE);
            mvprintw(10, i * 11, "%04X", hw);
            if (i == 0) attroff(A_REVERSE);
        }

        /* Memory pane */
        if (!mem_addr_init) { mem_addr = s.regs[13] & ~0xFu; mem_addr_init = 1; }
        mvprintw(12, 0, "Memory @0x%08X:", (unsigned)mem_addr);
        for (int row = 0; row < 4; row++) {
            mvprintw(13 + row, 0, "0x%08X:", (unsigned)(mem_addr + row * 16));
            for (int i = 0; i < 16; i++)
                mvprintw(13 + row, 12 + i * 3, "%02X",
                         tui_mem_read8(mem_addr + (uint32_t)row * 16 + i));
        }

        /* Breakpoints */
        mvprintw(18, 0, "Breakpoints:");
        int col = 0;
        for (int i = 0; i < GDB_MAX_BREAKPOINTS; i++) {
            if (!gdb.bp_active[i]) continue;
            mvprintw(19 + col / 3, (col % 3) * 20, "#%d 0x%08X", i,
                     (unsigned)gdb.breakpoints[i]);
            col++;
        }
        if (col == 0) mvprintw(19, 0, "(none)");
    }

    /* Source pane (DWARF): rows 24..29 when loaded; keys/status move
     * down accordingly (needs a >=30-row terminal with DWARF on). */
    int key_row = 22, status_row = 23;
    if (dwarf_src_loaded()) {
        char sfile[512];
        uint32_t sline = 0;
        if (dwarf_src_lookup(pc, sfile, sizeof(sfile), &sline)) {
            tui_src_refresh(sfile, sline);
            mvprintw(24, 0, "src: %s:%u", sfile, (unsigned)sline);
            for (int i = 0; i < 5; i++) {
                int row = 25 + i;
                if (i == 2) attron(A_REVERSE);
                mvprintw(row, 0, "%-72.72s", src_ctx[i]);
                if (i == 2) attroff(A_REVERSE);
            }
        } else {
            mvprintw(24, 0, "src: (no DWARF row for PC 0x%08X)", (unsigned)pc);
        }
        key_row = 30;
        status_row = 31;
    }
    mvprintw(key_row, 0, "[c]ontinue [s]tep [b]p-at-pc [m]em-addr [t]core [r]eset [q]uit");
    mvprintw(status_row, 0, "%s", status_msg);
    refresh();
}

static void tui_prompt_mem(void) {
    char buf[32] = "";
    echo();
    mvprintw(23, 0, "memory addr (hex): ");
    clrtoeol();
    if (getstr(buf) == OK && buf[0]) {
        mem_addr = (uint32_t)strtoul(buf, NULL, 16);
        mem_addr_init = 1;
    }
    noecho();
}

int picoemu_tui_run(void) {
    /* Load DWARF before curses starts (load diagnostics go to stderr). */
    if (tui_dwarf_path && dwarf_src_load(tui_dwarf_path) == 0)
        snprintf(status_msg, sizeof(status_msg), "dwarf: %d rows",
                 dwarf_src_entry_count());
    if (initscr() == NULL) return -1;
    noecho();
    raw();
    keypad(stdscr, TRUE);
    curs_set(0);
    timeout(100);

    int quit = 0;
    while (!quit) {
        tui_draw();
        int ch = getch();
        if (ch == ERR) continue;
        unsigned pc_now = (unsigned)tui_view_pc();
        switch (ch) {
        case 'q': case 'Q':
            quit = 1;
            break;
        case 's': case 'S':
            if (tui_is_rv) {
                /* Step over a breakpoint at the current PC (the ARM
                 * path has the same behaviour via cpu_step_core). */
                tui_rv_step_one(view_core);
            } else {
                cpu_step_core(view_core);
            }
            status_msg[0] = '\0';
            break;
        case 'c': case 'C': {
            /* Run in chunks until a breakpoint or any keypress. */
            nodelay(stdscr, TRUE);
            int running = 1;
            while (running) {
                if (tui_is_rv) {
                    for (int i = 0; i < 256; i++) {
                        tui_rv_step_one(0);
                        tui_rv_step_one(1);
                        if (tui_rv_hart[0] && tui_rv_hart[0]->is_halted &&
                            (!tui_rv_hart[1] || tui_rv_hart[1]->is_halted))
                            break;
                    }
                } else {
                    for (int i = 0; i < 1024; i++) dual_core_step();
                }
                uint32_t pc = tui_view_pc();
                if (tui_bp_at(pc) >= 0) {
                    snprintf(status_msg, sizeof(status_msg),
                             "breakpoint hit 0x%08X", (unsigned)pc);
                    running = 0;
                    break;
                }
                int k = getch();
                if (k != ERR) running = 0;   /* any key pauses */
            }
            nodelay(stdscr, FALSE);
            break;
        }
        case 'b': case 'B':
            tui_toggle_bp(pc_now);
            break;
        case 'm': case 'M':
            tui_prompt_mem();
            break;
        case 't': case 'T':
            view_core = (view_core + 1) % NUM_CORES;
            break;
        case 'r': case 'R':
            if (tui_is_rv && tui_rv_hart[view_core]) {
                rv_cpu_reset(tui_rv_hart[view_core],
                             tui_rv_reset_pc[view_core]);
                tui_rv_hart[view_core]->x[2] = tui_rv_reset_sp[view_core];
            } else if (!tui_is_rv) {
                cpu_reset_core(view_core);
            }
            snprintf(status_msg, sizeof(status_msg), "core %d reset", view_core);
            break;
        default:
            break;
        }
    }

    endwin();
    dwarf_src_unload();
    if (tui_is_rv) {
        fprintf(stderr, "[TUI] quit (steps hart0=%u hart1=%u)\n",
                tui_rv_hart[0] ? (unsigned)tui_rv_hart[0]->step_count : 0u,
                tui_rv_hart[1] ? (unsigned)tui_rv_hart[1]->step_count : 0u);
    } else {
        fprintf(stderr, "[TUI] quit (steps core0=%u core1=%u)\n",
                (unsigned)cores[0].step_count,
                NUM_CORES > 1 ? (unsigned)cores[1].step_count : 0u);
    }
    return 0;
}

#else /* !HAVE_NCURSES */

void picoemu_tui_set_dwarf(const char *elf_path) { (void)elf_path; }

int picoemu_tui_run(void) {
    fprintf(stderr, "[TUI] not compiled in (ncurses not found at build)\n");
    return -1;
}

#endif
