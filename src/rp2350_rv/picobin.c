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

/* 16KB XIP cache-as-SRAM backing (membus.c; RP2040 window base). */
extern uint8_t *membus_xip_sram(void);
#define PICOBIN_XIP_SRAM_BASE_RP2040 0x15000000u
#define PICOBIN_XIP_SRAM_SIZE_U      (16 * 1024)

static uint32_t rd32(const uint8_t *p) {
    uint32_t v;
    memcpy(&v, p, 4);
    return v;
}

/* Parse one block at flash offset pos. On success fills *blk (entry,
 * image type, load map) and *link_out (signed byte offset of the next
 * block from this block's start; 0 = loop to self), returns 1. */
static int picobin_parse_block(const uint8_t *flash, uint32_t scan_size,
                               uint32_t pos, uint32_t base_addr,
                               picobin_info_t *blk,
                               int32_t *link_out) {
    memset(blk, 0, sizeof(*blk));
    blk->selected_partition = -1;
    blk->block_addr = base_addr + pos;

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

        /* IMAGE_DEF blocks must start with IMAGE_TYPE (bootrom rule).
         * Signature blocks (picotool seal) start with LOAD_MAP or
         * HASH_DEF instead — accept those so verification can find
         * them; they carry no IMAGE_TYPE so boot selection below
         * never mistakes them for an executable image block. */
        if (first_item && type != PICOBIN_ITEM_IMAGE_TYPE &&
            type != PICOBIN_ITEM_LOAD_MAP && type != PICOBIN_ITEM_HASH_DEF &&
            type != PICOBIN_ITEM_PARTITION_TABLE)
            return 0;

        switch (type) {
        case PICOBIN_ITEM_IMAGE_TYPE:
            blk->image_type_flags = (uint16_t)(item_word >> 16);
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
                    e->storage_addr = base_addr + item_pos + storage_rel;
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

        case PICOBIN_ITEM_HASH_DEF:
            /* size=2: header (hash_type in top byte) + words-to-hash */
            blk->has_hash_def = 1;
            blk->hash_type = (item_word >> 24) & 0xFF;
            blk->block_words_to_hash = (size >= 2) ? rd32(&flash[item_pos + 4]) : 0;
            blk->hash_def_end_words = (item_pos - pos) / 4 + 2;
            break;

        case PICOBIN_ITEM_SIGNATURE:
            /* size=0x21: header (sig_type in top byte) + pubkey[64] + sig[64] */
            if (size >= 33) {
                blk->has_signature = 1;
                blk->sig_type = (item_word >> 24) & 0xFF;
                memcpy(blk->pubkey, &flash[item_pos + 4], 64);
                memcpy(blk->signature, &flash[item_pos + 68], 64);
            }
            break;

        case PICOBIN_ITEM_PARTITION_TABLE: {
            /* size words: header + unpartitioned_flags + entries.
             * Only the first table in a block is kept. Entries are
             * bounds-checked against the item end; a permissions
             * mismatch between word0/word1 (picotool asserts equality)
             * makes that entry unusable but parsing continues at the
             * next entry boundary computed from its flags. */
            if (!blk->has_partition_table && size >= 2) {
                uint32_t hdr_count = (item_word >> 24) & 0x0F;
                uint32_t item_end = item_pos + size * 4;
                uint32_t cur = item_pos + 8; /* skip unpartitioned_flags */
                blk->has_partition_table = 1;
                blk->partition_singleton = (int)((item_word >> 31) & 1u);
                blk->partition_unpartitioned_flags = rd32(&flash[item_pos + 4]);
                blk->partition_table_offset = pos;
                blk->partition_count = 0;
                for (uint32_t i = 0; i < hdr_count; i++) {
                    if (cur + 8 > item_end || cur + 8 > scan_size) break;
                    uint32_t w0 = rd32(&flash[cur]);
                    uint32_t w1 = rd32(&flash[cur + 4]);
                    cur += 8;
                    uint32_t flags = w1 & ~PICOBIN_PARTITION_PERMISSIONS_BITS;
                    int perms_match =
                        ((w0 & PICOBIN_PARTITION_PERMISSIONS_BITS) ==
                         (w1 & PICOBIN_PARTITION_PERMISSIONS_BITS));
                    picobin_partition_t part;
                    memset(&part, 0, sizeof(part));
                    part.permissions = w0 & PICOBIN_PARTITION_PERMISSIONS_BITS;
                    part.flags = flags;
                    part.first_sector = (uint16_t)(w0 & 0x1FFFu);
                    part.last_sector = (uint16_t)((w0 >> 13) & 0x1FFFu);
                    part.link_type = (flags & PICOBIN_PARTITION_LINK_TYPE_MASK) >> 1;
                    part.link_value = (flags & PICOBIN_PARTITION_LINK_VALUE_MASK) >> 3;
                    part.num_extra_families = (int)(
                        (flags & PICOBIN_PARTITION_FLAGS_ACCEPTS_NUM_EXTRA_FAMILIES_MASK)
                        >> PICOBIN_PARTITION_FLAGS_ACCEPTS_NUM_EXTRA_FAMILIES_SHIFT);
                    if (flags & PICOBIN_PARTITION_FLAGS_HAS_ID) {
                        if (cur + 8 > item_end || cur + 8 > scan_size) break;
                        part.has_id = 1;
                        part.id = (uint64_t)rd32(&flash[cur]) |
                                  ((uint64_t)rd32(&flash[cur + 4]) << 32);
                        cur += 8;
                    }
                    if (part.num_extra_families > 0) {
                        uint32_t need = (uint32_t)part.num_extra_families * 4;
                        if (cur + need > item_end || cur + need > scan_size) break;
                        cur += need;
                    }
                    if (flags & PICOBIN_PARTITION_FLAGS_HAS_NAME) {
                        if (cur + 4 > item_end || cur + 4 > scan_size) break;
                        uint32_t name_len = flash[cur] & 0xFF;
                        uint32_t need = 4 * (1 + name_len / 4);
                        if (cur + need > item_end || cur + need > scan_size) break;
                        cur += need;
                    }
                    if (perms_match &&
                        blk->partition_count < PICOBIN_MAX_PARTITIONS) {
                        blk->partitions[blk->partition_count++] = part;
                    }
                }
            }
            break;
        }

        case PICOBIN_ITEM_HASH_VALUE:
            /* size=9: header + SHA-256 digest */
            if (size >= 9) {
                blk->has_hash_value = 1;
                memcpy(blk->hash_value, &flash[item_pos + 4], 32);
            }
            break;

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

/* Does blk's IMAGE_TYPE boot under the wanted arch from this
 * partition? Chip must be RP2350; CPU must match want_riscv (-1:
 * either); an ARM image marked Non-secure (EXE_SECURITY=NS) only
 * boots from a partition that accepts the RP2350 ARM_NS family. */
static int picobin_block_matches_want(const picobin_info_t *blk,
                                      const picobin_partition_t *part,
                                      int want_riscv) {
    if (!blk->is_arm && !blk->is_riscv) return 0;
    if (!blk->is_rp2350) return 0;
    if (want_riscv == 1 && !blk->is_riscv) return 0;
    if (want_riscv == 0 && !blk->is_arm) return 0;
    if (want_riscv == 0 &&
        (blk->image_type_flags & PICOBIN_EXE_SECURITY_MASK) ==
            PICOBIN_EXE_SECURITY_NS &&
        !(part->flags & PICOBIN_PARTITION_ACCEPTS_RP2350_ARM_NS))
        return 0;
    return 1;
}

/* Family gate: no default-family bits (or extra families present,
 * which this scan cannot evaluate without a UF2 family context)
 * accepts anything; otherwise the wanted arch's family bit must be
 * set. want_riscv=-1 (any-arch scan) never rejects on family. */
static int picobin_partition_accepts_family(const picobin_partition_t *part,
                                            int want_riscv) {
    if (part->num_extra_families > 0) return 1;
    uint32_t fam = part->flags & PICOBIN_PARTITION_ACCEPTS_DEFAULT_FAMILIES_MASK;
    if (!fam || want_riscv < 0) return 1;
    if (want_riscv == 1)
        return (fam & PICOBIN_PARTITION_ACCEPTS_RP2350_RISCV) != 0;
    return (fam & (PICOBIN_PARTITION_ACCEPTS_RP2350_ARM_S |
                   PICOBIN_PARTITION_ACCEPTS_RP2350_ARM_NS)) != 0;
}

/* Find the first IMAGE_DEF block inside [first_sector, last_sector]
 * (clipped to scan_size) that boots for want_riscv from part.
 * Returns 1 and fills out/out_off on success. */
static int picobin_parse_partition_image(const uint8_t *flash,
                                         uint32_t scan_size,
                                         const picobin_partition_t *part,
                                         int want_riscv,
                                         picobin_info_t *out,
                                         uint32_t *out_off) {
    uint64_t start64 = (uint64_t)part->first_sector * PICOBIN_PARTITION_SECTOR_SIZE;
    uint64_t end64 = (uint64_t)(part->last_sector + 1) * PICOBIN_PARTITION_SECTOR_SIZE;
    if (start64 + 4 > scan_size) return 0;
    uint32_t start = (uint32_t)start64;
    uint32_t end = end64 > scan_size ? scan_size : (uint32_t)end64;
    for (uint32_t p = start; p + 4 <= end; p += 4) {
        if (rd32(&flash[p]) != PICOBIN_BLOCK_START) continue;
        picobin_info_t blk;
        int32_t link = 0;
        if (!picobin_parse_block(flash, scan_size, p, PICOBIN_FLASH_BASE,
                                 &blk, &link)) continue;
        if (!picobin_block_matches_want(&blk, part, want_riscv)) continue;
        *out = blk;
        *out_off = p;
        return 1;
    }
    return 0;
}

/* Try tbl's partitions in table order against flash[0..bound):
 * arch-ignored and family-mismatched partitions are skipped, then
 * the first whose IMAGE_DEF boots for want_riscv from that partition
 * (see picobin_block_matches_want) wins. Returns the partition
 * index and fills out_blk/out_off, or -1 when none qualifies. */
static int picobin_try_partitions(const uint8_t *flash, uint32_t bound,
                                  const picobin_info_t *tbl, int want_riscv,
                                  picobin_info_t *out_blk,
                                  uint32_t *out_off) {
    for (int i = 0; i < tbl->partition_count; i++) {
        const picobin_partition_t *part = &tbl->partitions[i];
        if (want_riscv == 0 &&
            (part->flags & PICOBIN_PARTITION_FLAGS_IGNORED_DURING_ARM_BOOT))
            continue;
        if (want_riscv == 1 &&
            (part->flags & PICOBIN_PARTITION_FLAGS_IGNORED_DURING_RISCV_BOOT))
            continue;
        if (!picobin_partition_accepts_family(part, want_riscv))
            continue;
        if (picobin_parse_partition_image(flash, bound, part,
                                          want_riscv, out_blk, out_off))
            return i;
    }
    return -1;
}

static picobin_info_t picobin_scan_arch_impl(const uint8_t *flash,
                                             uint32_t scan_size,
                                             int want_riscv,
                                             uint32_t base_addr,
                                             int allow_partitions) {
    picobin_info_t info;
    memset(&info, 0, sizeof(info));
    info.selected_partition = -1;
    if (scan_size < 8) return info;

    int have_first = 0;
    int selected = 0;
    uint32_t first_pos = 0;
    uint32_t pos = 0;
    int found_any = 0;
    /* Chain blocks kept for partition-table discovery (the legacy
     * selection below is unchanged; stored copies carry offsets). */
    picobin_info_t chain_blocks[8];
    int chain_count = 0;
    int table_index = -1;

    for (int iter = 0; iter < 16; iter++) {
        /* Find next block-start marker at or after pos. */
        uint32_t bpos = scan_size;
        for (uint32_t p = pos; p + 4 <= scan_size; p += 4) {
            if (rd32(&flash[p]) == PICOBIN_BLOCK_START) { bpos = p; break; }
        }
        if (bpos == scan_size) break;

        picobin_info_t blk;
        int32_t link = 0;
        if (!picobin_parse_block(flash, scan_size, bpos, base_addr, &blk, &link)) {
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

        if (chain_count < 8) {
            chain_blocks[chain_count] = blk;
            chain_blocks[chain_count].block_offset = bpos;
            if (blk.has_partition_table && table_index < 0)
                table_index = chain_count;
            chain_count++;
        }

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

    /* Partition-aware selection (only when the chain carried a
     * PARTITION_TABLE; images without one keep the legacy result
     * above byte-for-byte). Partitions are tried in table order —
     * the bootrom boots the first partition that can boot — skipping
     * arch-ignored partitions, family mismatches, and partitions
     * whose IMAGE_DEF does not match the wanted arch/security. If no
     * partition qualifies, the legacy selection stands (robustness
     * deviation: the bootrom would halt) with the table summary
     * attached for diagnosis. */
    if (allow_partitions && table_index >= 0) {
        const picobin_info_t *tbl = &chain_blocks[table_index];
        int part_selected = -1;
        picobin_info_t part_blk;
        uint32_t part_off = 0;
        memset(&part_blk, 0, sizeof(part_blk));
        part_selected = picobin_try_partitions(flash, scan_size, tbl,
                                               want_riscv, &part_blk,
                                               &part_off);
        if (part_selected >= 0) {
            int has_rv = info.has_riscv_block, has_arm = info.has_arm_block;
            uint32_t rvpc = info.rv_entry_pc, rvsp = info.rv_entry_sp;
            uint32_t arpc = info.arm_entry_pc, arsp = info.arm_entry_sp;
            info = part_blk;
            info.has_riscv_block = has_rv;
            info.has_arm_block = has_arm;
            info.rv_entry_pc = rvpc; info.rv_entry_sp = rvsp;
            info.arm_entry_pc = arpc; info.arm_entry_sp = arsp;
            info.found = 1;
            info.block_offset = part_off;
            info.selected_partition = part_selected;
            fprintf(stderr,
                    "[PICOBIN] Partition %d selected (sectors %u..%u, link type %u/%u) at flash offset 0x%04X\n",
                    part_selected,
                    tbl->partitions[part_selected].first_sector,
                    tbl->partitions[part_selected].last_sector,
                    tbl->partitions[part_selected].link_type,
                    tbl->partitions[part_selected].link_value,
                    part_off);
        }
        /* Attach the table summary either way (part_blk from
         * picobin_parse_block carries no table of its own). */
        info.has_partition_table = 1;
        info.partition_singleton = tbl->partition_singleton;
        info.partition_unpartitioned_flags = tbl->partition_unpartitioned_flags;
        info.partition_table_offset = tbl->partition_table_offset;
        info.partition_count = tbl->partition_count;
        memcpy(info.partitions, tbl->partitions, sizeof(info.partitions));
        if (part_selected < 0)
            info.selected_partition = -1;
    }

    if (found_any) {
        fprintf(stderr, "[PICOBIN] Block parsed successfully\n");
    } else {
        fprintf(stderr, "[PICOBIN] No picobin block found in first %u bytes\n", scan_size);
    }
    return info;
}

picobin_info_t picobin_scan_arch(const uint8_t *flash, uint32_t scan_size,
                                 int want_riscv) {
    return picobin_scan_arch_impl(flash, scan_size, want_riscv,
                                  PICOBIN_FLASH_BASE, 1);
}

picobin_info_t picobin_scan_arch_base(const uint8_t *buf, uint32_t base_addr,
                                      uint32_t scan_size, int want_riscv) {
    if (!buf) {
        picobin_info_t info;
        memset(&info, 0, sizeof(info));
        info.selected_partition = -1;
        return info;
    }
    return picobin_scan_arch_impl(buf, scan_size, want_riscv, base_addr, 0);
}

picobin_info_t picobin_scan_arch_extended(const uint8_t *flash,
                                          uint32_t buffer_size,
                                          uint32_t chain_scan_size,
                                          int want_riscv) {
    picobin_info_t info;
    memset(&info, 0, sizeof(info));
    info.selected_partition = -1;
    if (!flash || buffer_size < 8) return info;

    /* Phase 1: legacy chain scan in the caller's window (4096 by
     * default), clipped to the buffer the caller actually holds. */
    uint32_t window = chain_scan_size ? chain_scan_size
                                      : PICOBIN_PARTITION_SECTOR_SIZE;
    if (window > buffer_size) window = buffer_size;
    info = picobin_scan_arch(flash, window, want_riscv);

    /* No table in the window (the overwhelmingly common case), or
     * the buffer ends at the window: the legacy result stands
     * byte-identical. Phase 2 never invents a table by scanning
     * outside the chain window. */
    if (!info.has_partition_table || buffer_size <= window) return info;

    /* Phase 2: re-run partition selection over the whole buffer.
     * Partitions are tried in table order, so a partition whose
     * IMAGE_DEF sat at/after the window (invisible to phase 1) now
     * wins over a later partition phase 1 had already selected;
     * per-partition ranges are clipped to buffer_size inside
     * picobin_parse_partition_image, and malformed sectors simply
     * never qualify. */
    picobin_info_t part_blk;
    uint32_t part_off = 0;
    memset(&part_blk, 0, sizeof(part_blk));
    int part_selected = picobin_try_partitions(flash, buffer_size, &info,
                                               want_riscv, &part_blk,
                                               &part_off);
    if (part_selected < 0) return info; /* legacy fallback stands */

    picobin_info_t tbl = info; /* table summary + loop-wide fields */
    info = part_blk;
    info.has_riscv_block = tbl.has_riscv_block;
    info.has_arm_block = tbl.has_arm_block;
    info.rv_entry_pc = tbl.rv_entry_pc; info.rv_entry_sp = tbl.rv_entry_sp;
    info.arm_entry_pc = tbl.arm_entry_pc; info.arm_entry_sp = tbl.arm_entry_sp;
    info.found = 1;
    info.block_offset = part_off;
    info.selected_partition = part_selected;
    info.has_partition_table = 1;
    info.partition_singleton = tbl.partition_singleton;
    info.partition_unpartitioned_flags = tbl.partition_unpartitioned_flags;
    info.partition_table_offset = tbl.partition_table_offset;
    info.partition_count = tbl.partition_count;
    memcpy(info.partitions, tbl.partitions, sizeof(info.partitions));
    fprintf(stderr,
            "[PICOBIN] Partition %d selected (extended scan beyond %u-byte window, sectors %u..%u, link type %u/%u) at flash offset 0x%04X\n",
            part_selected, window,
            tbl.partitions[part_selected].first_sector,
            tbl.partitions[part_selected].last_sector,
            tbl.partitions[part_selected].link_type,
            tbl.partitions[part_selected].link_value,
            part_off);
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
    /* XIP cache-as-SRAM windows (RP2350 0x13FFC000 pinned lines,
     * RP2040 0x15000000): resolve into the membus 16KB backing so
     * LOAD_MAP flash->XIP copies land where the guest executes,
     * and storage==runtime pinning entries hit the src==dst skip. */
    {
        uint8_t *xip = membus_xip_sram();
        if (addr >= RP2350_XIP_SRAM_BASE &&
            end <= (uint64_t)RP2350_XIP_SRAM_BASE + PICOBIN_XIP_SRAM_SIZE_U) {
            return xip + (addr - RP2350_XIP_SRAM_BASE);
        }
        if (addr >= PICOBIN_XIP_SRAM_BASE_RP2040 &&
            end <= (uint64_t)PICOBIN_XIP_SRAM_BASE_RP2040 + PICOBIN_XIP_SRAM_SIZE_U) {
            return xip + (addr - PICOBIN_XIP_SRAM_BASE_RP2040);
        }
    }
    return NULL;
}

/* ========================================================================
 * ROM get_partition_table_info ('GP') support.
 *
 * The bootrom loads a resident copy of the partition table during the
 * flash boot by following the block chain: the first block is found in
 * the first 4 KiB, then LAST link offsets are followed wherever they
 * point (picotool appends the PARTITION_TABLE block after the image —
 * e.g. the partition_info example's PT block at flash 0x6B70, linked
 * 0x6A24 from its IMAGE_DEF at 0x138 via an empty intermediate block).
 * The loader's 4 KiB chain window never sees that block, which is why
 * guests calling GP previously got garbage/empty tables. This helper
 * re-walks the chain at call time (the emulator's flash is static
 * between LP force-reloads; the silicon resident-hash check is not
 * modelled) and builds the exact GP output words.
 * ======================================================================== */

typedef struct {
    uint32_t w0; /* permissions | last_sector<<13 | first_sector */
    uint32_t w1; /* permissions | flags */
    uint64_t id;
    uint32_t extra_family_ids[3];
    int num_extra_families;
    char name[128];
    uint32_t name_len;
} pt_raw_part_t;

static void picobin_pt_parse_chain(const uint8_t *flash, uint32_t flash_size,
                                   pt_raw_part_t *parts, int *count_out,
                                   uint32_t *unpartitioned_out,
                                   int *has_pt_out, int *has_block_out) {
    int count = 0, has_pt = 0, has_block = 0;
    uint32_t unpartitioned = 0;
    *count_out = 0;
    *unpartitioned_out = 0;
    *has_pt_out = 0;
    *has_block_out = 0;
    if (!flash || flash_size < 8) return;

    uint32_t window = flash_size < PICOBIN_PARTITION_SECTOR_SIZE
                          ? flash_size : PICOBIN_PARTITION_SECTOR_SIZE;
    uint32_t first_pos = window;
    for (uint32_t p = 0; p + 4 <= window; p += 4) {
        if (rd32(&flash[p]) == PICOBIN_BLOCK_START) { first_pos = p; break; }
    }
    if (first_pos == window) return;
    has_block = 1;

    uint32_t pos = first_pos;
    for (int iter = 0; iter < 16; iter++) {
        uint32_t item_pos = pos + 4;
        int32_t link = 0;
        int block_ok = 0;
        while (item_pos + 4 <= flash_size) {
            uint32_t item_word = rd32(&flash[item_pos]);
            uint8_t type = item_word & 0xFF;
            uint32_t size = (item_word >> 8) & 0xFF;
            if (type == PICOBIN_ITEM_LAST) {
                if (item_pos + 12 <= flash_size &&
                    rd32(&flash[item_pos + 8]) == PICOBIN_BLOCK_END) {
                    link = (int32_t)rd32(&flash[item_pos + 4]);
                    block_ok = 1;
                }
                break;
            }
            if (type == PICOBIN_ITEM_IGNORED) {
                size = (item_word >> 8) & 0xFFFF;
                if (size == 0 || item_pos + size * 4 > flash_size) break;
                item_pos += size * 4;
                continue;
            }
            if (size == 0 || item_pos + size * 4 > flash_size) break;
            if (type == PICOBIN_ITEM_PARTITION_TABLE && !has_pt) {
                uint32_t hdr_count = (item_word >> 24) & 0x0F;
                uint32_t item_end = item_pos + size * 4;
                uint32_t cur = item_pos + 4;
                has_pt = 1;
                if (cur + 4 <= item_end) {
                    unpartitioned = rd32(&flash[cur]);
                    cur += 4;
                }
                for (uint32_t i = 0; i < hdr_count &&
                                    count < PICOBIN_PT_MAX_PARTITIONS; i++) {
                    if (cur + 8 > item_end) break;
                    pt_raw_part_t part;
                    memset(&part, 0, sizeof(part));
                    part.w0 = rd32(&flash[cur]);
                    part.w1 = rd32(&flash[cur + 4]);
                    cur += 8;
                    uint32_t flags = part.w1 & ~PICOBIN_PARTITION_PERMISSIONS_BITS;
                    if (flags & PICOBIN_PARTITION_FLAGS_HAS_ID) {
                        if (cur + 8 > item_end) break;
                        part.id = (uint64_t)rd32(&flash[cur]) |
                                  ((uint64_t)rd32(&flash[cur + 4]) << 32);
                        cur += 8;
                    }
                    part.num_extra_families = (int)(
                        (flags & PICOBIN_PARTITION_FLAGS_ACCEPTS_NUM_EXTRA_FAMILIES_MASK)
                        >> PICOBIN_PARTITION_FLAGS_ACCEPTS_NUM_EXTRA_FAMILIES_SHIFT);
                    if (part.num_extra_families > 3 ||
                        cur + (uint32_t)part.num_extra_families * 4 > item_end) break;
                    for (int e = 0; e < part.num_extra_families; e++)
                        part.extra_family_ids[e] = rd32(&flash[cur + e * 4]);
                    cur += (uint32_t)part.num_extra_families * 4;
                    if (flags & PICOBIN_PARTITION_FLAGS_HAS_NAME) {
                        if (cur + 4 > item_end) break;
                        uint32_t name_len = flash[cur] & 0x7F;
                        uint32_t need = 4 * (1 + name_len / 4);
                        if (cur + need > item_end) break;
                        part.name_len = name_len;
                        memcpy(part.name, &flash[cur + 1], name_len);
                        part.name[name_len] = '\0';
                        cur += need;
                    }
                    parts[count++] = part;
                }
                /* First table in the chain wins (boot selection does
                 * the same); no need to walk further links. */
                *count_out = count;
                *unpartitioned_out = unpartitioned;
                *has_pt_out = has_pt;
                *has_block_out = has_block;
                return;
            }
            item_pos += size * 4;
        }
        if (!block_ok || link == 0) break;
        uint32_t next = (uint32_t)((int32_t)pos + link);
        if (next <= first_pos || next + 4 > flash_size) break;
        pos = next;
    }
    *count_out = count;
    *unpartitioned_out = unpartitioned;
    *has_pt_out = has_pt;
    *has_block_out = has_block;
}

int picobin_get_partition_table_info(const uint8_t *flash, uint32_t flash_size,
                                     uint32_t *out, uint32_t out_words,
                                     uint32_t partition_and_flags,
                                     int *has_picobin_out) {
    if (has_picobin_out) *has_picobin_out = 0;
    if (!out || out_words == 0) return PICOBIN_BOOTROM_ERROR_INVALID_ARG;

    pt_raw_part_t parts[PICOBIN_PT_MAX_PARTITIONS];
    int count = 0, has_pt = 0, has_block = 0;
    uint32_t unpartitioned = 0;
    picobin_pt_parse_chain(flash, flash_size, parts, &count, &unpartitioned,
                           &has_pt, &has_block);
    if (has_picobin_out) *has_picobin_out = has_block;

    uint32_t included = partition_and_flags & PICOBIN_PT_INFO_SUPPORTED_FLAGS;
    int single = (partition_and_flags & PICOBIN_PT_INFO_SINGLE_PARTITION) != 0;
    uint32_t single_index = (partition_and_flags >> 24) & 0xFF;
    int range_first = 0, range_count = count;
    if (single) {
        if (single_index >= (uint32_t)count)
            return PICOBIN_BOOTROM_ERROR_NOT_FOUND;
        range_first = (int)single_index;
        range_count = 1;
    }

    /* Needed-word count first: an undersized guest buffer is an error
     * before anything is written (BUFFER_TOO_SMALL). */
    uint32_t needed = 1;
    if (included & PICOBIN_PT_INFO_PT_INFO) needed += 3;
    for (int i = range_first; i < range_first + range_count; i++) {
        const pt_raw_part_t *part = &parts[i];
        uint32_t flags = part->w1 & ~PICOBIN_PARTITION_PERMISSIONS_BITS;
        if (included & PICOBIN_PT_INFO_PARTITION_LOCATION_AND_FLAGS) needed += 2;
        if ((included & PICOBIN_PT_INFO_PARTITION_ID) &&
            (flags & PICOBIN_PARTITION_FLAGS_HAS_ID)) needed += 2;
        if (included & PICOBIN_PT_INFO_PARTITION_FAMILY_IDS)
            needed += (uint32_t)part->num_extra_families;
        if ((included & PICOBIN_PT_INFO_PARTITION_NAME) &&
            (flags & PICOBIN_PARTITION_FLAGS_HAS_NAME))
            needed += (part->name_len + 1 + 3) / 4;
    }
    if (needed > out_words) return PICOBIN_BOOTROM_ERROR_BUFFER_TOO_SMALL;

    uint32_t n = 0;
    out[n++] = included;
    if (included & PICOBIN_PT_INFO_PT_INFO) {
        out[n++] = (uint32_t)(count & 0xFF) | (has_pt ? 0x100u : 0u);
        out[n++] = unpartitioned;
        out[n++] = unpartitioned;
    }
    for (int i = range_first; i < range_first + range_count; i++) {
        const pt_raw_part_t *part = &parts[i];
        uint32_t flags = part->w1 & ~PICOBIN_PARTITION_PERMISSIONS_BITS;
        if (included & PICOBIN_PT_INFO_PARTITION_LOCATION_AND_FLAGS) {
            out[n++] = part->w0;
            out[n++] = part->w1;
        }
        if ((included & PICOBIN_PT_INFO_PARTITION_ID) &&
            (flags & PICOBIN_PARTITION_FLAGS_HAS_ID)) {
            out[n++] = (uint32_t)(part->id & 0xFFFFFFFFu);
            out[n++] = (uint32_t)(part->id >> 32);
        }
        if (included & PICOBIN_PT_INFO_PARTITION_FAMILY_IDS) {
            for (int e = 0; e < part->num_extra_families; e++)
                out[n++] = part->extra_family_ids[e];
        }
        if ((included & PICOBIN_PT_INFO_PARTITION_NAME) &&
            (flags & PICOBIN_PARTITION_FLAGS_HAS_NAME)) {
            uint8_t tmp[128];
            uint32_t words = (part->name_len + 1 + 3) / 4;
            memset(tmp, 0, sizeof(tmp));
            tmp[0] = (uint8_t)(part->name_len & 0x7F);
            memcpy(tmp + 1, part->name, part->name_len);
            for (uint32_t w = 0; w < words; w++) {
                uint32_t word;
                memcpy(&word, tmp + w * 4, 4);
                out[n++] = word;
            }
        }
    }
    return (int)n;
}

int picobin_scan_all(const uint8_t *flash, uint32_t scan_size,
                     picobin_info_t *out, int max_blocks) {
    int n = 0;
    if (!flash || !out || max_blocks <= 0 || scan_size < 8) return 0;
    for (uint32_t p = 0; p + 4 <= scan_size && n < max_blocks; p += 4) {
        if (rd32(&flash[p]) != PICOBIN_BLOCK_START) continue;
        picobin_info_t blk;
        int32_t link = 0;
        if (!picobin_parse_block(flash, scan_size, p, PICOBIN_FLASH_BASE,
                                 &blk, &link)) continue;
        /* Skip duplicate hits inside an already-collected block. */
        int dup = 0;
        for (int i = 0; i < n; i++)
            if (out[i].block_offset == p) { dup = 1; break; }
        if (dup) continue;
        blk.found = 1;
        blk.block_offset = p;
        out[n++] = blk;
    }
    return n;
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
