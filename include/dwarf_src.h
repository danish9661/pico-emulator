/*
 * DWARF line-program source mapping for the TUI debugger.
 *
 * Parses the .debug_line section of a 32-bit little-endian ELF
 * (DWARF v2-v5 line programs) into a sorted address -> (file, line)
 * table. Pure host-side tooling: no guest-visible effect.
 *
 * Scope limits (documented in FEATURES.md): ELF32-LE only (RP2040/
 * RP2350 firmware ELFs, ARM EM_ARM=40 and RISC-V EM_RISCV=243 alike
 * — e_machine is not inspected, only the ELF32-LE class), DWARF32/64
 * unit lengths, strx string forms resolve via .debug_str_offsets
 * assuming the first contribution header, lookup = nearest
 * preceding row.
 */
#ifndef DWARF_SRC_H
#define DWARF_SRC_H

#include <stdint.h>

/* Load and parse <elf>. Returns 0 on success, <0 on failure
 * (message on stderr). Frees any previously loaded table. */
int dwarf_src_load(const char *elf_path);
void dwarf_src_unload(void);
int  dwarf_src_loaded(void);
int  dwarf_src_entry_count(void);

/* 1 (found) / 0 (no row at or before addr). file_out may be NULL. */
int  dwarf_src_lookup(uint32_t addr, char *file_out, int file_sz,
                      uint32_t *line_out);

#endif /* DWARF_SRC_H */
