/*
 * Picobin IMAGE_DEF Block Parser for RP2350
 *
 * The RP2350 bootrom uses picobin blocks (IMAGE_DEF) in the first 4KB of
 * flash to determine how to boot the firmware:
 *   - CPU mode: ARM (Cortex-M33) or RISC-V (Hazard3)
 *   - Entry point: initial PC
 *   - Stack pointer: initial SP
 *   - LOAD_MAP: regions to copy flash->SRAM (or clear) before entry
 *     (datasheet §5.9.3.2; used by no-flash/RAM images and XIP-SRAM pinning)
 *
 * Block format:
 *   0xFFFFDED3          - Block start marker
 *   [items...]          - Typed items (IMAGE_TYPE, ENTRY_POINT, LOAD_MAP...)
 *   block_loop_offset   - Offset to next block (0 = single block)
 *   0xAB123579          - Block end marker
 *
 * Item encoding (packed 32-bit word):
 *   bits[7:0]   = type (bit7 = 2-byte-size flag for LAST/IGNORED)
 *   bits[15:8]  = size (in 32-bit words, including header; 1-byte-size items)
 *   bits[31:16] = type-specific flags
 *
 * LOAD_MAP header word: bits[7:0]=0x06, bits[15:8]=size in words
 * (1 + 3*entries), bits[30:24]=entry count, bit31=1 absolute / 0 relative.
 * Each entry is {storage, runtime, size_or_end}:
 *   - relative: storage is relative to the LOAD_MAP item address,
 *     third word is the size in bytes.
 *   - absolute: storage is an absolute address, third word is the
 *     end of the runtime region.
 *   - storage == 0 means CLEAR the runtime region (size bytes).
 */

#ifndef PICOBIN_H
#define PICOBIN_H

#include <stdint.h>

/* Block markers */
#define PICOBIN_BLOCK_START  0xFFFFDED3
#define PICOBIN_BLOCK_END    0xAB123579

/* Item types (1-byte-size encodings, bit7 clear) */
#define PICOBIN_ITEM_IMAGE_TYPE   0x42
#define PICOBIN_ITEM_ENTRY_POINT  0x44
#define PICOBIN_ITEM_VECTOR_TABLE 0x03
#define PICOBIN_ITEM_LOAD_MAP     0x06
#define PICOBIN_ITEM_LAST         0xFF
#define PICOBIN_ITEM_IGNORED      0xFE

/* IMAGE_TYPE flags */
#define PICOBIN_IMAGE_TYPE_EXE     0x0001
#define PICOBIN_IMAGE_TYPE_DATA    0x0002
#define PICOBIN_EXE_CPU_ARM        (0 << 8)
#define PICOBIN_EXE_CPU_RISCV      (1 << 8)
#define PICOBIN_EXE_CHIP_RP2040    (0 << 12)
#define PICOBIN_EXE_CHIP_RP2350    (1 << 12)

/* Max IMAGE_DEF block is 0x180 bytes; a LOAD_MAP-only block fits
 * (0x180/4 - overhead)/3 ≈ 14 entries. */
#define PICOBIN_MAX_LOAD_MAP_ENTRIES 14

typedef struct {
    uint32_t storage_addr; /* resolved absolute; 0 = clear region */
    uint32_t runtime_addr;
    uint32_t size;         /* bytes (absolute-form end resolved to size) */
} picobin_load_entry_t;

/* Parsed IMAGE_DEF result */
typedef struct {
    int found;           /* 1 if a valid block was found */
    int is_riscv;        /* 1 if CPU type is RISC-V */
    int is_arm;          /* 1 if CPU type is ARM */
    int is_rp2350;       /* 1 if chip is RP2350 */
    uint32_t entry_pc;   /* Entry point PC (from ENTRY_POINT item) */
    uint32_t entry_sp;   /* Entry SP (from ENTRY_POINT item) */
    uint32_t vtor;       /* Vector table address (from VECTOR_TABLE item, ARM only) */
    uint32_t block_addr; /* absolute flash address of the block start */
    /* LOAD_MAP of the selected block (empty if none) */
    picobin_load_entry_t load_map[PICOBIN_MAX_LOAD_MAP_ENTRIES];
    int load_map_count;
    int load_map_absolute;
    /* Block-loop-wide summary (universal binaries carry several blocks) */
    int has_riscv_block;
    int has_arm_block;
    uint32_t rv_entry_pc, rv_entry_sp;   /* first RISC-V EXE block */
    uint32_t arm_entry_pc, arm_entry_sp; /* first ARM EXE block */
} picobin_info_t;

/* Scan the first 4KB of flash for a picobin IMAGE_DEF block.
 * Returns the first valid block. flash must be at least scan_size bytes
 * and is assumed to be mapped at RP2350_FLASH_BASE (0x10000000), which
 * holds for every caller (cpu.flash). */
picobin_info_t picobin_scan(const uint8_t *flash, uint32_t scan_size);

/* Like picobin_scan, but selects the first EXE block for the wanted CPU
 * (want_riscv=1: RISC-V, 0: ARM, -1: any/first). Entry/load-map fields
 * describe the selected block; loop-wide flags describe all blocks. */
picobin_info_t picobin_scan_arch(const uint8_t *flash, uint32_t scan_size,
                                 int want_riscv);

/* Emulate the bootrom LOAD_MAP processing for a selected block:
 * copy each entry storage->runtime and clear storage==0 regions.
 * Destinations/sources in flash (0x10000000 window) and SRAM
 * (0x20000000 + alias 0x21000000) are handled directly; other
 * destinations (e.g. XIP-SRAM cache window) are logged and skipped.
 * Returns the number of entries applied. */
int picobin_apply_load_map(const picobin_info_t *info, const uint8_t *flash,
                           uint32_t flash_size, uint8_t *sram,
                           uint32_t sram_size);

#endif /* PICOBIN_H */
