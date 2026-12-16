#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include "emulator.h"
#include "rp2350_rv/picobin.h"
#include "rp2350_rv/rp2350_memmap.h"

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

/* ------------------------------------------------------------------ */
/* SRAM-target ("RAM-only") UF2 blocks.                                 */
/*                                                                      */
/* The RP2040/RP2350 bootrom UF2 downloader accepts blocks whose       */
/* target is in SRAM as well as flash (RP2350: REBOOT_TYPE_RAM_IMAGE,  */
/* window = lowest target .. SRAM_END, then a picobin/vector launch    */
/* from that window). pico-debug/pico2-debug are the canonical users:  */
/* every block lands at the top of SRAM and nothing is written to      */
/* flash. The loader therefore routes SRAM targets into the RAM        */
/* backing instead of rejecting them as out of flash bounds:           */
/*   - RP2040 window  0x20000000..+264KB  -> cpu.ram                    */
/*   - RP2350 window  0x20000000..+520KB  -> rp2350_sram_ptr when a      */
/*     caller installed one (WASM M33 init, tests), else the           */
/*     loader-owned 520KB buffer below, adopted into                   */
/*     rp2350_sram_ptr so late M33/RV init in main.c/wasm (which       */
/*     historically allocated+zeroed a fresh buffer AFTER load)        */
/*     keeps the loaded image instead of zeroing over it.              */
/* The SRAM alias window (+0x01000000) maps onto the same backing      */
/* with the canonical 0x20000000-based address recorded.               */
/*                                                                      */
/* XIP-SRAM windows (cache-as-SRAM) are a SEPARATE 16KB backing, not    */
/* an alias of main SRAM: the flash cache RAM itself (RP2040 datasheet */
/* §2.6.2.1 "If flash XIP caching is disabled, the cache becomes       */
/* available as a 16kB memory starting at 0x15000000", bootrom RAM-only */
/* binary windows §2.8; RP2350 SDK addressmap XIP_SRAM_BASE 0x13FFC000 */
/* ..XIP_SRAM_END 0x14000000, pinning cache lines as RAM). Loader       */
/* blocks there land in membus_xip_sram() — the same cells guest        */
/* accesses at the window decode to — and do NOT alias cpu.ram /        */
/* rp2350_sram_ptr offsets. pico-debug MAXRAM shoehorns itself into     */
/* this window precisely so all main SRAM stays free for user code.     */
/* Entry preference mirrors pico-bootrom virtual_disk.c: lowest_addr    */
/* never picks XIP-cache over main RAM when both are present.           */
/* ------------------------------------------------------------------ */

#define UF2_RP2350_SRAM_SIZE RP2350_SRAM_SIZE /* 520KB */

static uint8_t uf2_owned_sram[UF2_RP2350_SRAM_SIZE];

static int loader_ram_blocks;        /* canonical-SRAM + XIP-SRAM blocks */
static int loader_xip_blocks;
static int loader_flash_blocks;
static uint32_t loader_ram_lowest;       /* canonical; 0 = none */
static uint32_t loader_xip_lowest;       /* as targeted; 0 = none */
static uint8_t *loader_sram_used;        /* backing chosen last load */
static uint32_t loader_sram_used_size;

int loader_ram_block_count(void) { return loader_ram_blocks; }
int loader_xip_block_count(void) { return loader_xip_blocks; }
int loader_flash_block_count(void) { return loader_flash_blocks; }
uint32_t loader_ram_lowest_addr(void) { return loader_ram_lowest; }
uint32_t loader_xip_lowest_addr(void) { return loader_xip_lowest; }
uint32_t loader_ram_entry_addr(void) {
    return loader_ram_lowest ? loader_ram_lowest : loader_xip_lowest;
}

uint8_t *loader_sram_backing(uint32_t *size_out) {
    if (size_out) *size_out = 0;
    if (!loader_ram_blocks || !loader_sram_used) return NULL;
    if (size_out) *size_out = loader_sram_used_size;
    return loader_sram_used;
}

/* Reset per-load RAM/Flash accounting. Called at load_uf2 entry so
 * counters always describe the LAST load. The loader-owned RP2350
 * buffer is zeroed here when already adopted (fresh image, no stale
 * bytes past the loaded blocks); caller-owned backings (installed
 * rp2350_sram_ptr / cpu.ram) are left alone — their owners zero them
 * at init (WASM M33 init, cpu_init/reset paths). */
static void loader_reset_ram_state(void) {
    loader_ram_blocks = 0;
    loader_xip_blocks = 0;
    loader_flash_blocks = 0;
    loader_ram_lowest = 0;
    loader_xip_lowest = 0;
    loader_sram_used = NULL;
    loader_sram_used_size = 0;
    if (rp2350_sram_ptr == uf2_owned_sram)
        memset(uf2_owned_sram, 0, sizeof(uf2_owned_sram));
    /* XIP cache RAM is loader/membus-owned (no caller installs it):
     * zero it per load so a fresh image has no stale bytes. */
    memset(membus_xip_sram(), 0, XIP_SRAM_SIZE);
}

void loader_clear_ram_load_state(void) { loader_reset_ram_state(); }

/* Decide (once per load) and return the SRAM backing for a canonical
 * offset, or NULL when offset is outside the backing's window.
 * rp2350_ctx: family/RAM-size hint that this load is an RP2350 image. */
static uint8_t *loader_choose_sram_backing(int rp2350_ctx,
                                           uint32_t offset,
                                           uint32_t payload,
                                           uint32_t *size_out) {
    if (loader_sram_used) {
        if (offset > loader_sram_used_size ||
            payload > loader_sram_used_size - offset)
            return NULL;
        *size_out = loader_sram_used_size;
        return loader_sram_used;
    }
    if (rp2350_ctx) {
        if (!rp2350_sram_ptr) {
            rp2350_sram_ptr = uf2_owned_sram;
            memset(uf2_owned_sram, 0, sizeof(uf2_owned_sram));
        }
        loader_sram_used = rp2350_sram_ptr;
        loader_sram_used_size = UF2_RP2350_SRAM_SIZE;
    } else {
        loader_sram_used = cpu.ram;
        loader_sram_used_size = RAM_SIZE;
    }
    if (offset > loader_sram_used_size ||
        payload > loader_sram_used_size - offset)
        return NULL;
    *size_out = loader_sram_used_size;
    return loader_sram_used;
}

/* Canonical SRAM offset for a target in the SRAM window or its
 * +0x01000000 alias; 1 on hit. */
static int uf2_block_sram_offset(uint32_t target, uint32_t *offset_out) {
    if (target >= RAM_BASE && target < RAM_BASE + UF2_RP2350_SRAM_SIZE) {
        *offset_out = target - RAM_BASE;
        return 1;
    }
    if (target >= SRAM_ALIAS_BASE &&
        target < SRAM_ALIAS_BASE + UF2_RP2350_SRAM_SIZE) {
        *offset_out = target - SRAM_ALIAS_BASE;
        return 1;
    }
    return 0;
}

/* Offset into the 16KB XIP-SRAM backing for either arch window;
 * 1 on hit. Pure address math (loader side is mode-independent:
 * the buffer offsets are identical, only the live window base
 * differs by arch). */
static int uf2_xip_window_offset(uint32_t target, uint32_t *offset_out) {
    if (target >= XIP_SRAM_BASE && target < XIP_SRAM_BASE + XIP_SRAM_SIZE) {
        *offset_out = target - XIP_SRAM_BASE;
        return 1;
    }
    if (target >= RP2350_XIP_SRAM_BASE_U &&
        target < RP2350_XIP_SRAM_BASE_U + XIP_SRAM_SIZE) {
        *offset_out = target - RP2350_XIP_SRAM_BASE_U;
        return 1;
    }
    return 0;
}

/* Arch-gated XIP offset for a UF2 block: RP2040-family images use
 * the 0x15000000 window only, RP2350/ABS images 0x13FFC000 only,
 * unknown family (no family flag seen yet) either — the address
 * itself disambiguates the 16KB window. */
static int uf2_block_xip_offset(uint32_t target, int family_detected,
                                uint32_t family_id, uint32_t *offset_out) {
    int rp2040_win = target >= XIP_SRAM_BASE &&
                     target < XIP_SRAM_BASE + XIP_SRAM_SIZE;
    int rp2350_win = target >= RP2350_XIP_SRAM_BASE_U &&
                     target < RP2350_XIP_SRAM_BASE_U + XIP_SRAM_SIZE;
    if (!rp2040_win && !rp2350_win) return 0;
    if (family_detected && family_id == UF2_FAMILY_RP2040) {
        if (!rp2040_win) return 0;
    } else if (family_detected &&
               (family_id == UF2_FAMILY_RP2350_ARM ||
                family_id == UF2_FAMILY_RP2350_RV ||
                family_id == UF2_FAMILY_RP2350_ABS)) {
        if (!rp2350_win) return 0;
    }
    return uf2_xip_window_offset(target, offset_out);
}

/* Scan the RAM-image window in the loader backing (lowest target ..
 * backing end) for a picobin block, mirroring the bootrom's RAM
 * window search. out must point at a picobin_info_t. */
int loader_ram_image_info(int want_riscv, void *out) {
    picobin_info_t *pbi = (picobin_info_t *)out;
    uint32_t size = 0;
    uint8_t *backing = loader_sram_backing(&size);
    if (backing && loader_ram_lowest) {
        uint32_t off = loader_ram_lowest - RAM_BASE;
        if (off < size) {
            *pbi = picobin_scan_arch_base(backing + off, loader_ram_lowest,
                                          size - off, want_riscv);
            if (pbi->found) return 1;
        }
    }
    /* XIP-SRAM window fallback (XIP-only images, or a picobin that
     * lives in the cache-RAM window). */
    if (loader_xip_blocks && loader_xip_lowest) {
        uint32_t xoff = 0;
        if (uf2_xip_window_offset(loader_xip_lowest, &xoff) &&
            xoff < XIP_SRAM_SIZE) {
            *pbi = picobin_scan_arch_base(membus_xip_sram() + xoff,
                                          loader_xip_lowest,
                                          XIP_SRAM_SIZE - xoff, want_riscv);
            return pbi->found ? 1 : 0;
        }
    }
    return 0;
}

static int ram_window_read32(const uint8_t *sram, uint32_t sram_size,
                             uint32_t addr, uint32_t *out) {
    uint32_t base = addr;
    if (addr >= SRAM_ALIAS_BASE &&
        addr < SRAM_ALIAS_BASE + UF2_RP2350_SRAM_SIZE)
        base = RAM_BASE + (addr - SRAM_ALIAS_BASE);
    if (base >= RAM_BASE && base < RAM_BASE + sram_size &&
        (base - RAM_BASE) + 4 <= sram_size) {
        memcpy(out, sram + (base - RAM_BASE), 4);
        return 1;
    }
    {
        uint32_t xoff = 0;
        if (uf2_xip_window_offset(base, &xoff) && xoff + 4 <= XIP_SRAM_SIZE) {
            memcpy(out, membus_xip_sram() + xoff, 4);
            return 1;
        }
    }
    if (base >= FLASH_BASE && base < FLASH_BASE + FLASH_SIZE_MAX) {
        uint32_t off = base - FLASH_BASE;
        if (off + 4 <= FLASH_SIZE_MAX) {
            memcpy(out, &cpu.flash[off], 4);
            return 1;
        }
    }
    return 0;
}

static int loadmap_entries_equal(const picobin_info_t *a,
                                 const picobin_info_t *b) {
    if (a->load_map_count != b->load_map_count) return 0;
    for (int i = 0; i < a->load_map_count; i++) {
        if (a->load_map[i].storage_addr != b->load_map[i].storage_addr ||
            a->load_map[i].runtime_addr != b->load_map[i].runtime_addr ||
            a->load_map[i].size != b->load_map[i].size)
            return 0;
    }
    return 1;
}

/* Bootrom RAM-window launch resolution for ARM (see emulator.h).
 * LOAD_MAP application is double-copy safe by construction:
 * picobin_apply_load_map bounds-checks every src/dst against the
 * buffers handed in, skips exact src==dst entries, and memmoves
 * same-buffer overlaps — flash-resident segments are (re)copied
 * flash->SRAM, SRAM-resident (UF2-loaded) segments are already in
 * place, and storage==0 clears only memset the .bss runtime ranges
 * a LOAD_MAP names, exactly as the bootrom does at verify time. */
int loader_apply_ram_image_arm_entry(uint8_t *sram, uint32_t sram_size,
                                     uint32_t *pc_out, uint32_t *sp_out,
                                     uint32_t *vtor_out) {
    if (pc_out) *pc_out = 0;
    if (sp_out) *sp_out = 0;
    if (vtor_out) *vtor_out = 0;
    if (!loader_ram_blocks || !sram || !sram_size)
        return 0;
    if (!loader_ram_lowest && !loader_xip_lowest)
        return 0;
    uint32_t win_off = loader_ram_lowest ? loader_ram_lowest - RAM_BASE : 0;
    int have_main_win = loader_ram_lowest && win_off < sram_size;
    /* Window whose picobin/vector the bootrom would use: the
     * canonical-SRAM window when the scan hits there, else the
     * XIP-SRAM window (XIP-only images). */
    uint32_t window_base = loader_ram_lowest ? loader_ram_lowest
                                             : loader_xip_lowest;

    picobin_info_t rpbi;
    memset(&rpbi, 0, sizeof(rpbi));
    rpbi.selected_partition = -1;
    if (have_main_win)
        rpbi = picobin_scan_arch_base(sram + win_off, loader_ram_lowest,
                                      sram_size - win_off, 0);
    if (!rpbi.found && loader_xip_blocks && loader_xip_lowest) {
        uint32_t xoff = 0;
        if (uf2_xip_window_offset(loader_xip_lowest, &xoff) &&
            xoff < XIP_SRAM_SIZE) {
            picobin_info_t xpbi = picobin_scan_arch_base(
                membus_xip_sram() + xoff, loader_xip_lowest,
                XIP_SRAM_SIZE - xoff, 0);
            if (xpbi.found) {
                rpbi = xpbi;
                window_base = loader_xip_lowest;
            }
        }
    }
    picobin_info_t fpbi;
    memset(&fpbi, 0, sizeof(fpbi));
    fpbi.selected_partition = -1;
    fpbi = picobin_scan_arch(cpu.flash, 4096, 0);

    if (rpbi.found && rpbi.load_map_count)
        picobin_apply_load_map(&rpbi, cpu.flash, FLASH_SIZE_MAX,
                               sram, sram_size);
    if (fpbi.found && fpbi.load_map_count &&
        !(rpbi.found && loadmap_entries_equal(&rpbi, &fpbi)))
        picobin_apply_load_map(&fpbi, cpu.flash, FLASH_SIZE_MAX,
                               sram, sram_size);

    uint32_t pc = 0, sp = 0, vtor = 0;
    if (rpbi.found && rpbi.entry_pc != 0) {
        pc = rpbi.entry_pc;
        sp = rpbi.entry_sp;
        /* Bootrom default: no VECTOR_TABLE item -> window base. */
        vtor = rpbi.vtor ? rpbi.vtor : window_base;
    } else if (rpbi.found) {
        /* No ENTRY_POINT (e.g. pico2-debug): SP/PC from the vector
         * table at VECTOR_TABLE or, by default, the window base —
         * the bootrom's rolled_vector_table_addr defaulting. */
        vtor = rpbi.vtor ? rpbi.vtor : window_base;
        if (!ram_window_read32(sram, sram_size, vtor, &sp) ||
            !ram_window_read32(sram, sram_size, vtor + 4, &pc) || pc == 0)
            return 0;
    } else if (fpbi.found && fpbi.entry_pc != 0) {
        pc = fpbi.entry_pc;
        sp = fpbi.entry_sp;
        vtor = fpbi.vtor;
    } else if (loader_detected_arch() == FW_ARCH_ARM_M0P) {
        /* No picobin anywhere: RP2040 bootrom RAM launch. The
         * RP2040 UF2 downloader reboots with
         * safe_reboot(lowest_addr, SRAM_END) — watchdog scratch
         * handoff PC=lowest/SP=SRAM_END — and the image-base code
         * (SDK run-from-ram crt0, pico-debug preboot) installs its
         * own SP/VTOR. The bootrom does NOT read a vector table
         * at the image base (pico-bootrom-rp2040 #6). RP2350
         * images always carry a picobin block, so this fallback
         * is RP2040-only; M33 with no picobin keeps the caller's
         * flash reset state. */
        /* Bootrom lowest preference: main-RAM lowest wins over
         * XIP-cache lowest (pico-bootrom virtual_disk.c). For
         * pico-debug MAXRAM that is the 0x2003C000 stub, which
         * reads the XIP-resident vector table itself. */
        pc = loader_ram_entry_addr();
        sp = RAM_BASE + sram_size;
        vtor = 0; /* bootrom leaves VTOR at its ROM default */
    } else {
        return 0;
    }
    if (pc == 0) return 0;
    if (pc_out) *pc_out = pc & ~1u;
    if (sp_out) *sp_out = sp;
    if (vtor_out) *vtor_out = vtor;
    fprintf(stderr,
            "[LOADER] RAM image boot: PC=0x%08X SP=0x%08X VTOR=0x%08X "
            "(%s, %d SRAM blocks, lowest 0x%08X)\n",
            pc & ~1u, sp, vtor,
            rpbi.found ? "picobin RAM window" :
            fpbi.found ? "picobin flash ENTRY_POINT" : "RP2040 RAM base entry",
            loader_ram_blocks, loader_ram_entry_addr());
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
    uint32_t uf2_expected_blocks = 0; /* header numBlocks (non-pad blocks) */

    loader_reset_ram_state();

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

        /* Header block total (excludes the RP2350 pad block, whose
         * numBlocks counts only itself): used after the loop to spot
         * a truncated image, whose missing flash regions stay erased
         * and fault where the missing code was copied/executed
         * (Campaign C pico-galagino: a 1 MiB-truncated UF2 whose crt0
         * RAM-copy source lay past the loaded blocks, so the RAM
         * spinlock code was 0xFF-filled and fetch of 0xFFFFFFFF
         * HardFaulted at step 378074). */
        if ((block.flags & UF2_FLAG_FAMILY_PRESENT) &&
            block.target_addr < 0x10FFFF00u &&
            block.num_blocks > uf2_expected_blocks)
            uf2_expected_blocks = block.num_blocks;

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
        uint8_t *dest = NULL;
        int dest_is_sram = 0;
        int dest_is_xip = 0;
        if (uf2_block_flash_offset(&block, &offset)) {
            dest = &cpu.flash[offset];
        } else if (block.payload_size != 0 &&
                   block.payload_size % 256 == 0 &&
                   block.payload_size <= sizeof(block.data) &&
                   !(block.target_addr & 0xFFu) &&
                   uf2_block_xip_offset(block.target_addr, family_detected,
                                        family_id, &offset) &&
                   block.payload_size <= XIP_SRAM_SIZE - offset) {
            /* XIP cache-as-SRAM window (arch-gated): separate 16KB
             * backing, same cells the guest bus decodes. */
            dest = membus_xip_sram() + offset;
            dest_is_xip = 1;
        } else {
            /* Not a flash block: try the SRAM windows (canonical
             * 0x20000000 and its alias). Payload/alignment rules are
             * the same 256-byte-page UF2 rules as flash. */
            uint32_t sram_off = 0;
            if (block.payload_size == 0 ||
                block.payload_size % 256 != 0 ||
                block.payload_size > sizeof(block.data) ||
                (block.target_addr & 0xFFu) ||
                !uf2_block_sram_offset(block.target_addr, &sram_off)) {
                fprintf(stderr,
                        "[LOADER] WARNING: Block %d target 0x%08X size %u out of Flash/SRAM bounds\n",
                        blocks_total, block.target_addr, block.payload_size);
                continue;
            }
            /* RP2350 context for the backing decision: an installed
             * 520KB backing or RP2350 membus mode, an RP2350/ABS
             * family (possibly from an earlier block), or a target
             * past the RP2040 window (impossible on an RP2040). */
            int rp2350_ctx =
                rp2350_sram_ptr != NULL || membus_rp2350_mode ||
                (family_detected &&
                 (family_id == UF2_FAMILY_RP2350_ARM ||
                  family_id == UF2_FAMILY_RP2350_RV ||
                  family_id == UF2_FAMILY_RP2350_ABS)) ||
                (!family_detected && sram_off >= RAM_SIZE);
            uint32_t sram_size = 0;
            uint8_t *backing = loader_choose_sram_backing(
                rp2350_ctx, sram_off, block.payload_size, &sram_size);
            if (!backing) {
                fprintf(stderr,
                        "[LOADER] WARNING: Block %d target 0x%08X size %u out of Flash/SRAM bounds\n",
                        blocks_total, block.target_addr, block.payload_size);
                continue;
            }
            offset = sram_off;
            dest = backing + sram_off;
            dest_is_sram = 1;
        }

        /* Write payload to flash or SRAM backing */
        memcpy(dest, block.data, block.payload_size);
        blocks_loaded++;
        if (dest_is_xip) {
            loader_ram_blocks++;
            loader_xip_blocks++;
            if (!loader_xip_lowest || block.target_addr < loader_xip_lowest)
                loader_xip_lowest = block.target_addr;
        } else if (dest_is_sram) {
            uint32_t canon = RAM_BASE + offset;
            loader_ram_blocks++;
            if (!loader_ram_lowest || canon < loader_ram_lowest)
                loader_ram_lowest = canon;
        } else {
            loader_flash_blocks++;
        }

        /* DEBUG: Verify what we wrote */
        if (block.payload_size >= 4) {
            uint32_t verify;
            memcpy(&verify, dest, 4);
            fprintf(stderr, "[LOADER] Wrote to %s[0x%08X] = 0x%08X\n",
                    dest_is_xip ? "XIP_SRAM" :
                    dest_is_sram ? "SRAM" : "flash", offset, verify);
        }
    }

    fclose(f);
    fprintf(stderr, "[LOADER] Load complete: %d/%d valid blocks processed\n", blocks_loaded, blocks_total);
    if (uf2_expected_blocks && (uint32_t)blocks_loaded < uf2_expected_blocks)
        fprintf(stderr, "[LOADER] WARNING: truncated UF2 image: %d of %u header blocks present; "
                        "missing flash regions remain erased (0xFF) and will fault if executed/copied\n",
                blocks_loaded, uf2_expected_blocks);
    if (loader_ram_blocks > 0) {
        uint32_t sram_size = 0;
        (void)loader_sram_backing(&sram_size);
        fprintf(stderr,
                "[LOADER] SRAM (RAM-image) blocks: %d, flash blocks: %d, "
                "lowest SRAM target 0x%08X, SRAM backing %u bytes\n",
                loader_ram_blocks, loader_flash_blocks,
                loader_ram_lowest, sram_size);
        if (loader_xip_blocks > 0)
            fprintf(stderr,
                    "[LOADER] XIP-SRAM blocks: %d, lowest XIP target 0x%08X, "
                    "entry (bootrom lowest) 0x%08X\n",
                    loader_xip_blocks, loader_xip_lowest,
                    loader_ram_entry_addr());
    }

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
        if (picobin_arch == FW_ARCH_UNKNOWN && loader_ram_blocks > 0) {
            /* SRAM-only image: no flash picobin to consult (flash
             * stayed erased), so take the arch from the RAM window
             * the same way — this is also the only source for
             * Absolute-family RAM images. */
            picobin_info_t rpbi;
            if (loader_ram_image_info(-1, &rpbi)) {
                if (rpbi.has_riscv_block && !rpbi.has_arm_block) {
                    picobin_arch = FW_ARCH_RV32;
                } else if (rpbi.has_arm_block && !rpbi.has_riscv_block) {
                    picobin_arch = rpbi.is_rp2350 ? FW_ARCH_ARM_M33
                                                  : FW_ARCH_ARM_M0P;
                }
            }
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
