#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include "emulator.h"
#include "rp2350_rv/picobin.h"

/* UF2 Block Structure (512 bytes) */
typedef struct {
    uint32_t magic_start0;
    uint32_t magic_start1;
    uint32_t flags;
    uint32_t target_addr;
    uint32_t payload_size;
    uint32_t block_no;
    uint32_t num_blocks;
    uint32_t file_size;    /* or familyID when flags & 0x2000 */
    uint8_t  data[476];
    uint32_t magic_end;
} __attribute__((packed)) uf2_block_t;

#define UF2_MAGIC_START0 0x0A324655  /* "UF2\n" */
#define UF2_MAGIC_START1 0x9E5D5157
#define UF2_MAGIC_END    0x0AB16F30  /* End marker */

/* Detected architecture from last firmware load (shared with elf.c) */
int detected_arch = FW_ARCH_UNKNOWN;

int loader_detected_arch(void) {
    return detected_arch;
}

static int uf2_block_flash_offset(const uf2_block_t *block, uint32_t *offset_out) {
    if (block->payload_size > sizeof(block->data)) {
        return 0;
    }
    /* L43: UF2 payloads are 256-byte flash pages; reject odd sizes and
     * unaligned targets rather than writing skewed images. */
    if (block->payload_size == 0 || block->payload_size % 256 != 0) {
        return 0;
    }
    if (block->target_addr & 0xFFu) {
        return 0;
    }
    if (block->target_addr < FLASH_BASE) {
        return 0;
    }

    uint32_t offset = block->target_addr - FLASH_BASE;
    if (offset > FLASH_SIZE_MAX) {
        return 0;
    }
    if (block->payload_size > FLASH_SIZE_MAX - offset) {
        return 0;
    }

    *offset_out = offset;
    return 1;
}

static const char *family_id_name(uint32_t id) {
    switch (id) {
    case UF2_FAMILY_RP2040:     return "RP2040 (Cortex-M0+)";
    case UF2_FAMILY_RP2350_ARM: return "RP2350 (Cortex-M33)";
    case UF2_FAMILY_RP2350_RV:  return "RP2350 (Hazard3 RISC-V)";
    case UF2_FAMILY_RP2350_ABS: return "RP2350 (Absolute)";
    default:                    return "Unknown";
    }
}

int load_uf2(const char *filename) {
    FILE *f = fopen(filename, "rb");
    if (!f) {
        perror("[LOADER] Failed to open UF2");
        return 0;
    }

    uf2_block_t block;
    int blocks_loaded = 0;
    int blocks_total = 0;
    uint32_t family_id = 0;
    int family_detected = 0;

    fprintf(stderr, "[LOADER] Starting UF2 load from: %s\n", filename);

    while (fread(&block, 1, 512, f) == 512) {
        blocks_total++;

        /* DEBUG: Print block info */
        if (blocks_total == 1) {
            fprintf(stderr, "[LOADER] Block %d: magic0=0x%08X magic1=0x%08X target=0x%08X size=%u\n",
                   blocks_total, block.magic_start0, block.magic_start1,
                   block.target_addr, block.payload_size);
        }

        /* Validate ALL UF2 magic numbers */
        if (block.magic_start0 != UF2_MAGIC_START0 ||
            block.magic_start1 != UF2_MAGIC_START1 ||
            block.magic_end != UF2_MAGIC_END) {
            fprintf(stderr, "[LOADER] WARNING: Block %d has invalid magic numbers\n", blocks_total);
            continue;
        }

        /* Detect family ID from first valid block that has it */
        if ((block.flags & UF2_FLAG_FAMILY_PRESENT)) {
            uint32_t current_family = block.file_size;
            
            /* If we haven't detected an architecture yet, or if we previously 
             * only saw an ABSOLUTE block but now see a specific arch block, update. */
            if (!family_detected || (family_id == UF2_FAMILY_RP2350_ABS && current_family != UF2_FAMILY_RP2350_ABS)) {
                family_id = current_family;
                family_detected = 1;
                fprintf(stderr, "[LOADER] UF2 family ID: 0x%08X (%s)\n",
                        family_id, family_id_name(family_id));

                switch (family_id) {
                case UF2_FAMILY_RP2040:     detected_arch = FW_ARCH_ARM_M0P; break;
                case UF2_FAMILY_RP2350_ARM: detected_arch = FW_ARCH_ARM_M33; break;
                case UF2_FAMILY_RP2350_RV:  detected_arch = FW_ARCH_RV32;    break;
                case UF2_FAMILY_RP2350_ABS: 
                    /* Absolute blocks don't imply an architecture on their own,
                     * but if it's the only one we see, we might need a fallback.
                     * However, most RP2350 UF2s start with an Absolute block
                     * and then follow with the actual code blocks. */
                     break;
                default:                    detected_arch = FW_ARCH_UNKNOWN;  break;
                }
            }
        }

        /* Bounds check before writing. RP2350 "Absolute" (0xE48BFF57)
         * pad blocks (picotool prepends one 256B block at 0x10FFFF00)
         * carry no family flag and must NOT land at flash[0]: the old
         * offset math (target - FLASH_BASE) wrapped 0x10FFFF00 to
         * flash+0xFFFF00 on 2MB images... and with FLASH_SIZE_MAX sized
         * backing it wrote EF EF EF EF over real flash words, clobbering
         * the vector table (SP=0x20082000 read back as 0x10000111, so
         * boot jumped to +0x100 garbage instead of the reset vector).
         * Skip ONLY that pad block: west/Zephyr UF2s mark every payload
         * block Absolute (0xE48BFF57) at real flash addresses — those
         * must load (arch then comes from the picobin IMAGE_TYPE). */
        if ((block.flags & UF2_FLAG_FAMILY_PRESENT) &&
            block.file_size == UF2_FAMILY_RP2350_ABS &&
            block.target_addr == 0x10FFFF00u) {
            fprintf(stderr, "[LOADER] Skipping RP2350_ABS pad block %d\n",
                    blocks_total);
            continue;
        }
        uint32_t offset;
        if (!uf2_block_flash_offset(&block, &offset)) {
            fprintf(stderr,
                    "[LOADER] WARNING: Block %d target 0x%08X size %u out of Flash bounds\n",
                    blocks_total, block.target_addr, block.payload_size);
            continue;
        }

        /* Write payload to Flash */
        memcpy(&cpu.flash[offset], block.data, block.payload_size);
        blocks_loaded++;

        /* DEBUG: Verify what we wrote */
        if (block.payload_size >= 4) {
            uint32_t verify;
            memcpy(&verify, &cpu.flash[offset], 4);
            fprintf(stderr, "[LOADER] Wrote to flash[0x%08X] = 0x%08X\n", offset, verify);
        }
    }

    fclose(f);
    fprintf(stderr, "[LOADER] Load complete: %d/%d valid blocks processed\n", blocks_loaded, blocks_total);

    if (!family_detected)
        fprintf(stderr, "[LOADER] No family ID found — assuming RP2040\n");

    /* Arch priority: the picobin IMAGE_TYPE in the payload is
     * authoritative over the UF2 family magic. Browser/backend UF2
     * packers emit wrong families for RISC-V images (RP2040
     * 0xE48BFF56, RP2350-ARM) while the payload is RISC-V; the
     * bootrom itself boots by IMAGE_TYPE. Only a single-arch block
     * loop overrides — universal binaries carrying both ARM and
     * RISC-V blocks keep the family-derived arch. (ELF loads get
     * the same priority from e_machine in elf.c.) */
    if (blocks_loaded > 0) {
        /* Two-phase scan: legacy 4 KiB chain window first, then —
         * only if that window carried a PARTITION_TABLE — partition
         * selection over the whole flash backing store, so a
         * partitioned image whose bootable partition starts at
         * sector >= 1 still determines the arch. cpu.flash is
         * FLASH_SIZE_MAX bytes (uf2_block_flash_offset bounds every
         * write likewise); images without a table return the
         * legacy picobin_scan(…, 4096) result unchanged. */
        picobin_info_t pbi = picobin_scan_arch_extended(cpu.flash,
                                                        FLASH_SIZE_MAX,
                                                        4096, -1);
        int picobin_arch = FW_ARCH_UNKNOWN;
        if (pbi.selected_partition >= 0) {
            /* Partition-selected block is authoritative: the legacy
             * chain summary describes only the sector-0 blocks and
             * may name the other arch (a chained legacy block must
             * not outvote the partition that would actually boot). */
            if (pbi.is_riscv) {
                picobin_arch = FW_ARCH_RV32;
            } else if (pbi.is_arm) {
                picobin_arch = pbi.is_rp2350 ? FW_ARCH_ARM_M33 : FW_ARCH_ARM_M0P;
            }
        } else if (pbi.has_riscv_block && !pbi.has_arm_block) {
            picobin_arch = FW_ARCH_RV32;
        } else if (pbi.has_arm_block && !pbi.has_riscv_block) {
            picobin_arch = pbi.is_rp2350 ? FW_ARCH_ARM_M33 : FW_ARCH_ARM_M0P;
        }
        if (picobin_arch != FW_ARCH_UNKNOWN && picobin_arch != detected_arch) {
            fprintf(stderr,
                    "[LOADER] Picobin IMAGE_TYPE overrides UF2 family arch %d -> %d\n",
                    detected_arch, picobin_arch);
            detected_arch = picobin_arch;
        }
    }

    /* DEBUG: Show first words of flash */
    uint32_t flash0, flash4;
    memcpy(&flash0, &cpu.flash[0], 4);
    memcpy(&flash4, &cpu.flash[4], 4);
    fprintf(stderr, "[LOADER] Flash[0x00000000] = 0x%08X\n", flash0);
    fprintf(stderr, "[LOADER] Flash[0x00000004] = 0x%08X\n", flash4);
    return (blocks_loaded > 0);
}
