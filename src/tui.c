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
 *   r  reset viewed core from its vector table
 *   q  quit
 *
 * ARM cooperative mode only (main() enforces): dual_core_step /
 * cpu_step_core drive execution. With -dwarf <elf>, a source pane
 * shows the DWARF line-program file/line for the viewed PC plus
 * ±2 lines of host source context (dwarf_src.c; needs >=30 rows).
 *
 * Compiled out (stub returning -1) when ncurses was not found at
 * configure time (HAVE_NCURSES) and always in the WASM build.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "tui.h"
#include "emulator.h"
#include "gdb.h"
#include "harness.h"
#include "dwarf_src.h"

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

static void tui_draw(void) {
    int vc = view_core;
    if (vc < 0 || vc >= NUM_CORES) vc = 0;
    cpu_state_dual_t *c = &cores[vc];
    uint32_t pc = c->r[15] & ~1u;

    erase();
    mvprintw(0, 0, "picoemu TUI  core=%d  %s  primask=%u  %s  steps=%u  vtime=%llu",
             vc,
             c->is_nonsecure ? "Non-secure" : "Secure",
             (unsigned)c->primask,
             c->is_wfi ? "WFI" : (c->is_halted ? "halted" : "running"),
             (unsigned)c->step_count,
             (unsigned long long)harness_vtime_cycles());
    mvprintw(1, 0, "VTOR=0x%08X XPSR=0x%08X LR=0x%08X SP=0x%08X",
             (unsigned)c->vtor, (unsigned)c->xpsr,
             (unsigned)c->r[14], (unsigned)c->r[13]);

    /* Register pane */
    mvprintw(3, 0, "Registers (core %d):", vc);
    for (int i = 0; i < 12; i++) {
        mvprintw(4 + i / 4, (i % 4) * 20, "r%-2d=0x%08X", i, (unsigned)c->r[i]);
    }
    mvprintw(7, 0, "r12=0x%08X", (unsigned)c->r[12]);
    mvprintw(7, 20, "r13(sp)=0x%08X", (unsigned)c->r[13]);
    mvprintw(7, 40, "r14(lr)=0x%08X", (unsigned)c->r[14]);
    mvprintw(8, 0, "r15(pc)=0x%08X", (unsigned)c->r[15]);

    /* PC window */
    mvprintw(9, 0, "PC window @0x%08X:", (unsigned)pc);
    for (int i = 0; i < 8; i++) {
        uint16_t hw = mem_read16(pc + (uint32_t)i * 2);
        if (i == 0) attron(A_REVERSE);
        mvprintw(10, i * 11, "%04X", hw);
        if (i == 0) attroff(A_REVERSE);
    }

    /* Memory pane */
    if (!mem_addr_init) { mem_addr = c->r[13] & ~0xFu; mem_addr_init = 1; }
    mvprintw(12, 0, "Memory @0x%08X:", (unsigned)mem_addr);
    for (int row = 0; row < 4; row++) {
        mvprintw(13 + row, 0, "0x%08X:", (unsigned)(mem_addr + row * 16));
        for (int i = 0; i < 16; i++)
            mvprintw(13 + row, 12 + i * 3, "%02X",
                     mem_read8(mem_addr + (uint32_t)row * 16 + i));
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
        unsigned pc_now = (unsigned)cores[view_core].r[15];
        switch (ch) {
        case 'q': case 'Q':
            quit = 1;
            break;
        case 's': case 'S':
            cpu_step_core(view_core);
            status_msg[0] = '\0';
            break;
        case 'c': case 'C': {
            /* Run in chunks until a breakpoint or any keypress. */
            nodelay(stdscr, TRUE);
            int running = 1;
            while (running) {
                for (int i = 0; i < 1024; i++) dual_core_step();
                uint32_t pc = cores[view_core].r[15] & ~1u;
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
            tui_toggle_bp(pc_now & ~1u);
            break;
        case 'm': case 'M':
            tui_prompt_mem();
            break;
        case 't': case 'T':
            view_core = (view_core + 1) % NUM_CORES;
            break;
        case 'r': case 'R':
            cpu_reset_core(view_core);
            snprintf(status_msg, sizeof(status_msg), "core %d reset", view_core);
            break;
        default:
            break;
        }
    }

    endwin();
    dwarf_src_unload();
    fprintf(stderr, "[TUI] quit (steps core0=%u core1=%u)\n",
            (unsigned)cores[0].step_count,
            NUM_CORES > 1 ? (unsigned)cores[1].step_count : 0u);
    return 0;
}

#else /* !HAVE_NCURSES */

void picoemu_tui_set_dwarf(const char *elf_path) { (void)elf_path; }

int picoemu_tui_run(void) {
    fprintf(stderr, "[TUI] not compiled in (ncurses not found at build)\n");
    return -1;
}

#endif
