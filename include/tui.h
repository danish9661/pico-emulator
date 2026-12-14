/*
 * Native ncurses TUI debugger (--tui, ARM cooperative mode only).
 * Returns 0 on clean quit, -1 when ncurses support is not compiled
 * in or the terminal is unusable.
 */
#ifndef TUI_H
#define TUI_H

int picoemu_tui_run(void);

/* Optional DWARF ELF for the source pane (src/dwarf_src.c). */
void picoemu_tui_set_dwarf(const char *elf_path);

#endif /* TUI_H */
