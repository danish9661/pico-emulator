/*
 * Picobin IMAGE_DEF Block Parser for RP2350
 *
 * Scans the first 4KB of flash for picobin blocks (following the block
 * loop) and extracts CPU type, entry point, stack pointer and the
 * LOAD_MAP segment-copy/clear list the bootrom applies before entry
 * (datasheet §5.9.3.2, bootrom s_varm_crit_ram_trash_verify_block).
 */

#include <string.h>
#include <stdio.h>
#include "rp2350_rv/picobin.h"
#include "rp2350_rv/rp2350_memmap.h"

#define PICOBIN_FLASH_BASE RP2350_FLASH_BASE

static uint32_t rd32(const uint8_t *p) {
    uint32_t v;
    memcpy(&v, p, 4);
    return v;
}

/* Parse one block at flash offset pos. On success fills *blk (entry,
 * image type, load map) and *link_out (signed byte offset of the next
 * block from this block's start; 0 = loop to self), returns 1. */
static int picobin_parse_block(const uint8_t *flash, uint32_t scan_size,
                               uint32_t pos, picobin_info_t *blk,
                               int32_t *link_out) {
    memset(blk, 0, sizeof(*blk));
    blk->block_addr = PICOBIN_FLASH_BASE + pos;

    uint32_t item_pos = pos + 4;
    int first_item = 1;
    int saw_last = 0;

    while (item_pos + 4 <= scan_size) {
        uint32_t item_word = rd32(&flash[item_pos]);
        uint8_t type = item_word & 0xFF;
        uint32_t size = (item_word >> 8) & 0xFF; /* 1BS size in words */
        uint16_t flags = (uint16_t)(item_word >> 16);

        if (type == PICOBIN_ITEM_LAST) {
            saw_last = 1;
            break;
        }
        if (type == PICOBIN_ITEM_IGNORED) {
            /* 2BS item: size is the 16-bit field in bytes 1..2. */
            size = (item_word >> 8) & 0xFFFF;
            if (size == 0) return 0;
            first_item = 0;
            if (item_pos + size * 4 > scan_size) return 0;
            item_pos += size * 4;
            continue;
        }
        if (size == 0 || item_pos + size * 4 > scan_size) return 0;

        /* IMAGE_DEF blocks must start with IMAGE_TYPE (bootrom rule). */
        if (first_item && type != PICOBIN_ITEM_IMAGE_TYPE) return 0;

        switch (type) {
        case PICOBIN_ITEM_IMAGE_TYPE:
            if (flags & PICOBIN_IMAGE_TYPE_EXE) {
                uint32_t cpu = (flags >> 8) & 0x7;
                uint32_t chip = (flags >> 12) & 0x7;
                blk->is_riscv = (cpu == 1);
                blk->is_arm = (cpu == 0);
                blk->is_rp2350 = (chip == 1);
            }
            break;

        case PICOBIN_ITEM_ENTRY_POINT:
            /* size=3: header + entry_pc + entry_sp (4 adds sp_limit) */
            if (size >= 3) {
                blk->entry_pc = rd32(&flash[item_pos + 4]);
                blk->entry_sp = rd32(&flash[item_pos + 8]);
            }
            break;

        case PICOBIN_ITEM_VECTOR_TABLE:
            /* size=2: header + vtor address */
            if (size >= 2) {
                blk->vtor = rd32(&flash[item_pos + 4]);
            }
            break;

        case PICOBIN_ITEM_LOAD_MAP: {
            /* Header: byte3 = entry count | absolute<<7. */
            uint32_t count = (item_word >> 24) & 0x7F;
            int absolute = (int)(item_word >> 31) & 1;
            uint32_t avail = (size - 1) / 3;
            if (count > avail) count = avail;
            if (count > PICOBIN_MAX_LOAD_MAP_ENTRIES) {
                fprintf(stderr, "[PICOBIN] LOAD_MAP has %u entries, keeping first %d\n",
                        count, PICOBIN_MAX_LOAD_MAP_ENTRIES);
                count = PICOBIN_MAX_LOAD_MAP_ENTRIES;
            }
            blk->load_map_absolute = absolute;
            blk->load_map_count = (int)count;
            for (uint32_t i = 0; i < count; i++) {
                uint32_t epos = item_pos + 4 + i * 12;
                uint32_t storage_rel = rd32(&flash[epos]);
                uint32_t runtime = rd32(&flash[epos + 4]);
                uint32_t size_raw = rd32(&flash[epos + 8]);
                picobin_load_entry_t *e = &blk->load_map[i];
                e->runtime_addr = runtime;
                if (storage_rel == 0) {
                    e->storage_addr = 0; /* clear */
                } else if (absolute) {
                    e->storage_addr = storage_rel;
                } else {
                    /* Relative to the LOAD_MAP item address. */
                    e->storage_addr = PICOBIN_FLASH_BASE + item_pos + storage_rel;
                }
                if (absolute) {
                    /* Third word is the end of the runtime region. */
                    e->size = (size_raw >= runtime) ? (size_raw - runtime) : 0;
                } else {
                    e->size = size_raw;
                }
            }
            break;
        }

        default:
            break;
        }

        first_item = 0;
        item_pos += size * 4;
    }

    if (!saw_last) return 0;
    /* After LAST: link word (signed offset to next block), then END. */
    if (item_pos + 12 > scan_size) return 0;
    if (rd32(&flash[item_pos + 8]) != PICOBIN_BLOCK_END) return 0;
    *link_out = (int32_t)rd32(&flash[item_pos + 4]);
    return 1;
}

picobin_info_t picobin_scan_arch(const uint8_t *flash, uint32_t scan_size,
                                 int want_riscv) {
    picobin_info_t info;
    memset(&info, 0, sizeof(info));
    if (scan_size < 8) return info;

    int have_first = 0;
    int selected = 0;
    uint32_t first_pos = 0;
    uint32_t pos = 0;
    int found_any = 0;

    for (int iter = 0; iter < 16; iter++) {
        /* Find next block-start marker at or after pos. */
        uint32_t bpos = scan_size;
        for (uint32_t p = pos; p + 4 <= scan_size; p += 4) {
            if (rd32(&flash[p]) == PICOBIN_BLOCK_START) { bpos = p; break; }
        }
        if (bpos == scan_size) break;

        picobin_info_t blk;
        int32_t link = 0;
        if (!picobin_parse_block(flash, scan_size, bpos, &blk, &link)) {
            if (have_first) break; /* bad later block: stop the loop */
            pos = bpos + 4;        /* keep searching for the first block */
            continue;
        }

        if (!have_first) {
            have_first = 1;
            first_pos = bpos;
            fprintf(stderr, "[PICOBIN] Found block marker at flash offset 0x%04X\n", bpos);
            if (blk.is_riscv || blk.is_arm) {
                fprintf(stderr, "[PICOBIN] IMAGE_TYPE: %s on %s\n",
                        blk.is_riscv ? "RISC-V" : "ARM",
                        blk.is_rp2350 ? "RP2350" : "RP2040");
            }
            if (blk.entry_pc) {
                fprintf(stderr, "[PICOBIN] ENTRY_POINT: PC=0x%08X SP=0x%08X\n",
                        blk.entry_pc, blk.entry_sp);
            }
            if (blk.load_map_count) {
                fprintf(stderr, "[PICOBIN] LOAD_MAP: %d entr%s (%s)\n",
                        blk.load_map_count,
                        blk.load_map_count == 1 ? "y" : "ies",
                        blk.load_map_absolute ? "absolute" : "relative");
            }
        }
        found_any = 1;

        if (blk.is_riscv && !info.has_riscv_block) {
            info.has_riscv_block = 1;
            info.rv_entry_pc = blk.entry_pc;
            info.rv_entry_sp = blk.entry_sp;
        }
        if (blk.is_arm && !info.has_arm_block) {
            info.has_arm_block = 1;
            info.arm_entry_pc = blk.entry_pc;
            info.arm_entry_sp = blk.entry_sp;
        }

        int matches = (want_riscv < 0) ||
                      (want_riscv == 1 && blk.is_riscv) ||
                      (want_riscv == 0 && blk.is_arm);
        if (!selected && matches) {
            /* Keep loop-wide summary fields; take entry/load-map from
             * the selected block. */
            int has_rv = info.has_riscv_block, has_arm = info.has_arm_block;
            uint32_t rvpc = info.rv_entry_pc, rvsp = info.rv_entry_sp;
            uint32_t arpc = info.arm_entry_pc, arsp = info.arm_entry_sp;
            info = blk;
            info.has_riscv_block = has_rv;
            info.has_arm_block = has_arm;
            info.rv_entry_pc = rvpc; info.rv_entry_sp = rvsp;
            info.arm_entry_pc = arpc; info.arm_entry_sp = arsp;
            info.found = 1;
            selected = 1;
        }

        if (link == 0) break;
        uint32_t next = (uint32_t)((int32_t)bpos + link);
        if (next <= first_pos || next + 4 > scan_size) break;
        pos = next;
    }

    if (found_any) {
        fprintf(stderr, "[PICOBIN] Block parsed successfully\n");
    } else {
        fprintf(stderr, "[PICOBIN] No picobin block found in first %u bytes\n", scan_size);
    }
    return info;
}

picobin_info_t picobin_scan(const uint8_t *flash, uint32_t scan_size) {
    return picobin_scan_arch(flash, scan_size, -1);
}

/* Resolve an address to a direct pointer into flash or SRAM buffers.
 * Returns NULL for unhandled windows. *is_flash set for flash hits. */
static uint8_t *picobin_resolve(uint32_t addr, uint32_t size,
                                const uint8_t *flash, uint32_t flash_size,
                                uint8_t *sram, uint32_t sram_size,
                                int *is_flash) {
    uint64_t end = (uint64_t)addr + size;
    *is_flash = 0;
    if (addr >= PICOBIN_FLASH_BASE && addr < RP2350_XIP_END &&
        addr < RP2350_XIP_SRAM_BASE) {
        if (flash_size == 0) return NULL;
        uint32_t off = addr - PICOBIN_FLASH_BASE;
        if (off >= flash_size) {
            /* XIP mirrors past the mounted size (hardware repeats
             * the image); the segment must fit in one mirror. */
            off %= flash_size;
        }
        if (size > flash_size - off) return NULL;
        *is_flash = 1;
        return (uint8_t *)flash + off;
    }
    if (addr >= RP2350_SRAM_BASE && end <= (uint64_t)RP2350_SRAM_BASE + sram_size &&
        end <= RP2350_SRAM_END) {
        return sram + (addr - RP2350_SRAM_BASE);
    }
    if (addr >= RP2350_SRAM_ALIAS_BASE &&
        end <= (uint64_t)RP2350_SRAM_ALIAS_BASE + sram_size) {
        return sram + (addr - RP2350_SRAM_ALIAS_BASE);
    }
    return NULL;
}

int picobin_apply_load_map(const picobin_info_t *info, const uint8_t *flash,
                           uint32_t flash_size, uint8_t *sram,
                           uint32_t sram_size) {
    if (!info->found || !info->load_map_count) return 0;
    int applied = 0;
    for (int i = 0; i < info->load_map_count; i++) {
        const picobin_load_entry_t *e = &info->load_map[i];
        if (e->size == 0) continue;
        int dst_flash = 0, src_flash = 0;
        uint8_t *dst = picobin_resolve(e->runtime_addr, e->size, flash,
                                       flash_size, sram, sram_size, &dst_flash);
        if (!dst) {
            fprintf(stderr, "[PICOBIN] LOAD_MAP[%d] skipped: runtime 0x%08X+%u not in flash/SRAM\n",
                    i, e->runtime_addr, e->size);
            continue;
        }
        if (e->storage_addr == 0) {
            if (dst_flash) {
                fprintf(stderr, "[PICOBIN] LOAD_MAP[%d] skipped: clear of flash runtime 0x%08X\n",
                        i, e->runtime_addr);
                continue;
            }
            memset(dst, 0, e->size);
            fprintf(stderr, "[PICOBIN] LOAD_MAP[%d] clear 0x%08X + %u\n",
                    i, e->runtime_addr, e->size);
            applied++;
            continue;
        }
        uint8_t *src = picobin_resolve(e->storage_addr, e->size, flash,
                                       flash_size, sram, sram_size, &src_flash);
        if (!src) {
            fprintf(stderr, "[PICOBIN] LOAD_MAP[%d] skipped: storage 0x%08X+%u not in flash/SRAM\n",
                    i, e->storage_addr, e->size);
            continue;
        }
        if (dst == src) continue; /* already in place (flash runtime) */
        /* Copy via a temp when both ends are in the same buffer and
         * could overlap (flash->flash distinct offsets, sram->sram). */
        if ((dst_flash && src_flash) ||
            (!dst_flash && !src_flash)) {
            memmove(dst, src, e->size);
        } else {
            memcpy(dst, src, e->size);
        }
        fprintf(stderr, "[PICOBIN] LOAD_MAP[%d] copy 0x%08X + %u -> 0x%08X\n",
                i, e->storage_addr, e->size, e->runtime_addr);
        applied++;
    }
    return applied;
}
