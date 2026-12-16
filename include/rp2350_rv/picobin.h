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
#define PICOBIN_ITEM_HASH_DEF     0x47
#define PICOBIN_ITEM_SIGNATURE    0x09
#define PICOBIN_ITEM_HASH_VALUE   0x4B
#define PICOBIN_ITEM_PARTITION_TABLE 0x0A
#define PICOBIN_ITEM_LAST         0xFF
#define PICOBIN_ITEM_IGNORED      0xFE

/* HASH_DEF / SIGNATURE item payload types (boot/picobin.h) */
#define PICOBIN_HASH_SHA256           0x01
#define PICOBIN_SIGNATURE_SECP256K1   0x01

/* IMAGE_TYPE flags */
#define PICOBIN_IMAGE_TYPE_EXE     0x0001
#define PICOBIN_IMAGE_TYPE_DATA    0x0002
#define PICOBIN_EXE_CPU_ARM        (0 << 8)
#define PICOBIN_EXE_CPU_RISCV      (1 << 8)
#define PICOBIN_EXE_CHIP_RP2040    (0 << 12)
#define PICOBIN_EXE_CHIP_RP2350    (1 << 12)
/* IMAGE_TYPE EXE_SECURITY field bits[5:4] + EXTRA_SECURITY bit11
 * (boot/picobin.h in pico-sdk). */
#define PICOBIN_EXE_SECURITY_UNSPECIFIED  (0u << 4)
#define PICOBIN_EXE_SECURITY_NS           (1u << 4)
#define PICOBIN_EXE_SECURITY_S            (2u << 4)
#define PICOBIN_EXE_SECURITY_MASK         0x0030u
#define PICOBIN_EXE_EXTRA_SECURITY        0x0800u

/* PARTITION_TABLE item (0x0A) per boot/picobin.h + picotool metadata:
 * header byte3 = singleton<<7 | (partition_count & 0xF); next word is
 * the unpartitioned-flags word; each partition then occupies
 *   word0: permissions[31:26] | last_sector[25:13] | first_sector[12:0]
 *   word1: permissions[31:26] (again) | flags[25:0]
 *   [id_lo, id_hi]            if flags & HAS_ID
 *   [extra_family x N]        N = ACCEPTS_NUM_EXTRA_FAMILIES
 *   [name words]              if flags & HAS_NAME (first byte = length,
 *                             then name bytes padded to a word boundary) */
#define PICOBIN_PARTITION_PERMISSIONS_BITS   0xFC000000u
#define PICOBIN_PARTITION_PERM_S_R           0x04000000u
#define PICOBIN_PARTITION_PERM_S_W           0x08000000u
#define PICOBIN_PARTITION_PERM_NS_R          0x10000000u
#define PICOBIN_PARTITION_PERM_NS_W          0x20000000u
#define PICOBIN_PARTITION_PERM_NSBOOT_R      0x40000000u
#define PICOBIN_PARTITION_PERM_NSBOOT_W      0x80000000u
#define PICOBIN_PARTITION_FLAGS_HAS_ID       0x00000001u
#define PICOBIN_PARTITION_LINK_TYPE_MASK     0x00000006u /* bits[2:1] */
#define PICOBIN_PARTITION_LINK_VALUE_MASK    0x00000078u /* bits[6:3] */
#define PICOBIN_PARTITION_LINK_TYPE_NONE     0u
#define PICOBIN_PARTITION_LINK_TYPE_A_PARTITION 1u
#define PICOBIN_PARTITION_LINK_TYPE_OWNER_PARTITION 2u
#define PICOBIN_PARTITION_FLAGS_ACCEPTS_NUM_EXTRA_FAMILIES_SHIFT 7
#define PICOBIN_PARTITION_FLAGS_ACCEPTS_NUM_EXTRA_FAMILIES_MASK  0x00000180u
#define PICOBIN_PARTITION_FLAGS_IGNORED_DURING_ARM_BOOT   0x00000200u
#define PICOBIN_PARTITION_FLAGS_IGNORED_DURING_RISCV_BOOT 0x00000400u
#define PICOBIN_PARTITION_FLAGS_UF2_AB_NON_BOOTABLE_OWNER 0x00000800u
#define PICOBIN_PARTITION_FLAGS_HAS_NAME       0x00001000u
#define PICOBIN_PARTITION_FLAGS_UF2_NO_REBOOT  0x00002000u
#define PICOBIN_PARTITION_ACCEPTS_RP2040       0x00004000u
#define PICOBIN_PARTITION_ACCEPTS_ABSOLUTE     0x00008000u
#define PICOBIN_PARTITION_ACCEPTS_DATA         0x00010000u
#define PICOBIN_PARTITION_ACCEPTS_RP2350_ARM_S  0x00020000u
#define PICOBIN_PARTITION_ACCEPTS_RP2350_RISCV  0x00040000u
#define PICOBIN_PARTITION_ACCEPTS_RP2350_ARM_NS 0x00080000u
#define PICOBIN_PARTITION_ACCEPTS_DEFAULT_FAMILIES_MASK 0x000FC000u
/* Partition sector size in bytes (flash erase sector). */
#define PICOBIN_PARTITION_SECTOR_SIZE 4096u

/* Parsed PARTITION_TABLE entry (variable-length on flash; fixed here). */
#define PICOBIN_MAX_PARTITIONS 8
typedef struct {
    uint32_t permissions;    /* top-6-bit field, already shifted up */
    uint32_t flags;          /* word1 low 26 bits */
    uint16_t first_sector;
    uint16_t last_sector;
    uint32_t link_type;      /* PICOBIN_PARTITION_LINK_TYPE_* */
    uint32_t link_value;     /* linked partition index (A/owner affinity) */
    int has_id;
    uint64_t id;
    int num_extra_families;
} picobin_partition_t;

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
    /* Secure-boot items of THIS block (HASH_DEF / SIGNATURE /
     * HASH_VALUE), as written by picotool seal. Raw payloads are
     * copied verbatim from flash: pubkey = X||Y (64B BE), signature
     * = r||s (64B BE), hash = SHA-256 digest (32B). */
    int has_hash_def;
    uint32_t hash_type;              /* PICOBIN_HASH_SHA256 */
    uint32_t block_words_to_hash;    /* stored HASH_DEF value (0 = default) */
    uint32_t hash_def_end_words;     /* words from block start to end of HASH_DEF item */
    int has_signature;
    uint32_t sig_type;               /* PICOBIN_SIGNATURE_SECP256K1 */
    uint8_t pubkey[64];
    uint8_t signature[64];
    int has_hash_value;
    uint8_t hash_value[32];
    uint16_t image_type_flags;       /* raw IMAGE_TYPE flags (TBYB = 0x8000) */
    /* Byte offset of this block within the scanned flash buffer. */
    uint32_t block_offset;
    /* PARTITION_TABLE summary (from the first table found in the
     * scanned block chain; empty when the image has no table).
     * selected_partition: index chosen by partition-aware selection
     * in picobin_scan_arch, or -1 for the legacy block-loop result. */
    int has_partition_table;
    int partition_singleton;
    uint32_t partition_unpartitioned_flags;
    uint32_t partition_table_offset; /* flash offset of the table block */
    int partition_count;
    picobin_partition_t partitions[PICOBIN_MAX_PARTITIONS];
    int selected_partition;
} picobin_info_t;

/* Scan the first 4KB of flash for a picobin IMAGE_DEF block.
 * Returns the first valid block. flash must be at least scan_size bytes
 * and is assumed to be mapped at RP2350_FLASH_BASE (0x10000000), which
 * holds for every caller (cpu.flash). */
picobin_info_t picobin_scan(const uint8_t *flash, uint32_t scan_size);

/* Like picobin_scan, but selects the first EXE block for the wanted CPU
 * (want_riscv=1: RISC-V, 0: ARM, -1: any/first). Entry/load-map fields
 * describe the selected block; loop-wide flags describe all blocks.
 *
 * Partition-aware selection: if a block in the chain carries a
 * PARTITION_TABLE item, partitions are tried in table order (the
 * bootrom boots the first partition that can boot) — skipping those
 * ignored for the wanted arch, not accepting the wanted arch's
 * default family, or whose IMAGE_DEF at the partition start does not
 * match the wanted CPU/chip (and, for ARM, whose NS security marking
 * the partition does not accept). The first qualifying partition's
 * IMAGE_DEF becomes the selected block (selected_partition = index).
 * A/B link affinity (link_type/link_value) is parsed and reported but
 * does not reorder selection, matching the bootrom. If no partition
 * qualifies (or no table is present), the result is exactly the
 * legacy first-match block-loop selection (selected_partition = -1);
 * for images without a partition table this is byte-identical to the
 * pre-partition behaviour. Partition IMAGE_DEF blocks are only
 * considered inside the caller's scan window. */
picobin_info_t picobin_scan_arch(const uint8_t *flash, uint32_t scan_size,
                                 int want_riscv);

/* Like picobin_scan_arch, but over an arbitrary window whose byte 0
 * sits at base_addr (e.g. an SRAM image window starting at its lowest
 * UF2 target, as the bootrom scans REBOOT_TYPE_RAM_IMAGE windows):
 * block_addr and relative LOAD_MAP storage addresses are resolved
 * against base_addr instead of the flash base, and PARTITION_TABLE
 * selection is disabled (the bootrom never looks for partition
 * tables when launching an image from a RAM window). buf must hold
 * scan_size bytes starting at base_addr. */
picobin_info_t picobin_scan_arch_base(const uint8_t *buf, uint32_t base_addr,
                                      uint32_t scan_size, int want_riscv);

/* Two-phase partition-aware scan for callers that hold the whole flash
 * image in memory but historically only scanned the first 4 KiB:
 *
 *   phase 1 — picobin_scan_arch over the legacy chain window
 *             (chain_scan_size bytes; 0 selects the 4096-byte first
 *             sector), clipped to buffer_size;
 *   phase 2 — only if phase 1 found a PARTITION_TABLE, partition
 *             selection is re-run over the full buffer_size (the
 *             caller-owned flash buffer; never read beyond it),
 *             trying partitions in table order with the same gates
 *             as picobin_scan_arch. The first partition whose
 *             IMAGE_DEF qualifies anywhere in the buffer wins, so
 *             partition images at/after 4 KiB (sector >= 1) become
 *             selectable.
 *
 * When phase 1 finds no table (or no partition qualifies in the
 * buffer), the result is exactly the phase-1 legacy result — for
 * images without a partition table byte-identical to
 * picobin_scan_arch(flash, chain window, want_riscv). Malformed
 * tables (sectors beyond the buffer, inverted ranges) degrade to
 * the same legacy result; loop-wide summary fields
 * (has_riscv_block/arm_entry_*) still describe only the phase-1
 * chain. picobin_scan/picobin_scan_arch semantics are unchanged. */
picobin_info_t picobin_scan_arch_extended(const uint8_t *flash,
                                          uint32_t buffer_size,
                                          uint32_t chain_scan_size,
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

/* ROM get_partition_table_info ('GP') request flags (bootrom_constants.h
 * PT_INFO_*): low 16 bits select the returned word groups; SINGLE_PARTITION
 * narrows the per-partition groups to the partition in bits[31:24].
 * Word 0 of the output echoes the supported subset of the request;
 * PT_INFO then yields [count | has_pt<<8, unpartitioned flags word,
 * unpartitioned flags word] (the resident unpartitioned entry is a single
 * permissions-and-flags word, returned for both the location and flags
 * slots — the pico-examples partition_info guest decodes both from it),
 * followed per partition by LOCATION_AND_FLAGS (w0, w1), ID (lo, hi;
 * only for partitions with HAS_ID) and, on request, FAMILY_IDS
 * (the extra family ids only, no count word — the count is already
 * known from the partition flags; both the partition_info guest and
 * picotool's get_partition_info decode it that way) and NAME
 * (len byte + bytes padded to a word). */
#define PICOBIN_PT_INFO_PT_INFO                        0x0001u
#define PICOBIN_PT_INFO_PARTITION_LOCATION_AND_FLAGS   0x0010u
#define PICOBIN_PT_INFO_PARTITION_ID                   0x0020u
#define PICOBIN_PT_INFO_PARTITION_FAMILY_IDS           0x0040u
#define PICOBIN_PT_INFO_PARTITION_NAME                 0x0080u
#define PICOBIN_PT_INFO_SINGLE_PARTITION               0x8000u
#define PICOBIN_PT_INFO_SUPPORTED_FLAGS \
    (PICOBIN_PT_INFO_PT_INFO | PICOBIN_PT_INFO_PARTITION_LOCATION_AND_FLAGS | \
     PICOBIN_PT_INFO_PARTITION_ID | PICOBIN_PT_INFO_PARTITION_FAMILY_IDS | \
     PICOBIN_PT_INFO_PARTITION_NAME | PICOBIN_PT_INFO_SINGLE_PARTITION)
#define PICOBIN_PT_MAX_PARTITIONS 16
/* Bootrom error codes used by GP/LP (bootrom_constants.h) */
#define PICOBIN_BOOTROM_ERROR_NO_DATA             -3
#define PICOBIN_BOOTROM_ERROR_INVALID_ARG         -5
#define PICOBIN_BOOTROM_ERROR_INSUFFICIENT_RESOURCES -9
#define PICOBIN_BOOTROM_ERROR_BUFFER_TOO_SMALL   -13
#define PICOBIN_BOOTROM_ERROR_NOT_FOUND          -17
/* load_partition_table ('LP') workarea requirement (pico-sdk docs) */
#define PICOBIN_PT_LOAD_WORKAREA_REQUIRED 3264u

/* Build a get_partition_table_info result from the flash block chain:
 * finds the first block in the first 4 KiB, follows LAST link offsets
 * (the PT block picotool appends sits past the image, linked from the
 * IMAGE_DEF block — well beyond the loader's 4 KiB scan window), and
 * parses the first PARTITION_TABLE item raw (id / extra families /
 * name included, entries kept even on a permissions-word mismatch:
 * this is a readout, not boot selection). Writes at most out_words
 * words and returns the word count, or a negative PICOBIN_BOOTROM_ERROR_*.
 * *has_picobin_out (nullable) reports whether any block marker was
 * found, so callers can return NO_DATA for RAM/erased-flash boots
 * where no bootrom resident table was ever loaded. A flash boot with
 * blocks but no table yields an empty table (count 0, has_pt 0). */
int picobin_get_partition_table_info(const uint8_t *flash, uint32_t flash_size,
                                     uint32_t *out, uint32_t out_words,
                                     uint32_t partition_and_flags,
                                     int *has_picobin_out);

/* Scan the whole buffer for picobin blocks (word-aligned marker
 * search, each candidate fully parsed), collecting up to max_blocks
 * parsed blocks into out[]. Returns the number collected. Used by
 * secure-boot verification, whose signed block may sit at the end
 * of the image rather than in the first 4KB. */
int picobin_scan_all(const uint8_t *flash, uint32_t scan_size,
                     picobin_info_t *out, int max_blocks);

#endif /* PICOBIN_H */
