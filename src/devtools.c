/*
 * Developer Tools for Pico-emu RP2040 Emulator
 *
 * Implementation of semihosting, coverage, hotspots, trace,
 * SYSCFG, and TBMAN peripherals.
 */

#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <unistd.h>
#include "emulator.h"
#include "devtools.h"
#include "pio.h"
#include "nvic.h"
#include "timer.h"

/* ========================================================================
 * ARM Semihosting
 * ======================================================================== */

int semihosting_enabled = 0;
int semihost_exit_requested = 0;
int semihost_exit_code = 0;

void semihosting_init(void) {
    semihosting_enabled = 1;
    semihost_exit_requested = 0;
    semihost_exit_code = 0;
}

/* Read a uint32 from guest memory at addr */
static uint32_t sh_read32(uint32_t addr) {
    return mem_read32(addr);
}

/* Read a byte from guest memory */
static uint8_t sh_read8(uint32_t addr) {
    return mem_read8(addr);
}

int semihosting_handle(void) {
    if (!semihosting_enabled) return 0;

    uint32_t op = cpu.r[0];
    uint32_t param = cpu.r[1];

    switch (op) {
    case SEMIHOST_SYS_WRITEC: {
        /* R1 points to a single character */
        char c = (char)sh_read8(param);
        fputc(c, stdout);
        fflush(stdout);
        cpu.r[0] = 0;
        break;
    }
    case SEMIHOST_SYS_WRITE0: {
        /* R1 points to a null-terminated string */
        for (int i = 0; i < 4096; i++) {
            char c = (char)sh_read8(param + (uint32_t)i);
            if (c == '\0') break;
            fputc(c, stdout);
        }
        fflush(stdout);
        cpu.r[0] = 0;
        break;
    }
    case SEMIHOST_SYS_WRITE: {
        /* param[0]=fd, param[1]=data_ptr, param[2]=len */
        uint32_t fd   = sh_read32(param);
        uint32_t data = sh_read32(param + 4);
        uint32_t len  = sh_read32(param + 8);
        FILE *out = (fd == 1) ? stdout : (fd == 2) ? stderr : stdout;
        for (uint32_t i = 0; i < len && i < 65536; i++) {
            fputc(sh_read8(data + i), out);
        }
        fflush(out);
        cpu.r[0] = 0;  /* 0 = all bytes written */
        break;
    }
    case SEMIHOST_SYS_READC: {
        int c = fgetc(stdin);
        cpu.r[0] = (c == EOF) ? (uint32_t)-1 : (uint32_t)c;
        break;
    }
    case SEMIHOST_SYS_EXIT: {
        /* ADP_Stopped_ApplicationExit = 0x20026 */
        semihost_exit_code = (param == 0x20026) ? 0 : (int)param;
        semihost_exit_requested = 1;
        cpu.r[15] = 0xFFFFFFFF;  /* Halt the core */
        break;
    }
    case SEMIHOST_SYS_EXIT_EXTENDED: {
        /* param[0] = reason, param[1] = exit code */
        semihost_exit_code = (int)sh_read32(param + 4);
        semihost_exit_requested = 1;
        cpu.r[15] = 0xFFFFFFFF;
        break;
    }
    case SEMIHOST_SYS_ERRNO:
        cpu.r[0] = 0;
        break;
    case SEMIHOST_SYS_ELAPSED:
        /* Return emulated time in centiseconds */
        cpu.r[0] = 0;
        break;
    case SEMIHOST_SYS_TICKFREQ:
        cpu.r[0] = 100;  /* 100 Hz */
        break;
    case SEMIHOST_SYS_OPEN:
    case SEMIHOST_SYS_CLOSE:
    case SEMIHOST_SYS_READ:
    case SEMIHOST_SYS_SEEK:
    case SEMIHOST_SYS_FLEN:
        /* Unimplemented file ops: return -1 */
        cpu.r[0] = (uint32_t)-1;
        break;
    default:
        /* Unknown operation */
        cpu.r[0] = (uint32_t)-1;
        break;
    }

    /* Advance PC past the BKPT instruction */
    cpu.r[15] += 2;
    return 1;
}

/* ========================================================================
 * RISC-V Semihosting
 *
 * The Pico SDK uses the ebreak instruction with a0=x10 holding the
 * operation number and a1=x11 holding the parameter.  This follows
 * the same ARM semihosting conventions (SYS_* operation codes).
 * ======================================================================== */

#include "rp2350_rv/rv_cpu.h"

int rv_semihosting_handle(void *cpu_ptr) {
    rv_cpu_state_t *cpu = (rv_cpu_state_t *)cpu_ptr;
    if (!semihosting_enabled) return 0;

    uint32_t op = cpu->x[10];    /* a0 = operation */
    uint32_t param = cpu->x[11]; /* a1 = parameter */

    switch (op) {
    case SEMIHOST_SYS_WRITEC: {
        char c = (char)sh_read8(param);
        fputc(c, stdout);
        fflush(stdout);
        cpu->x[0] = 0;
        return 1;
    }
    case SEMIHOST_SYS_WRITE0: {
        for (int i = 0; i < 4096; i++) {
            char c = (char)sh_read8(param + (uint32_t)i);
            if (c == '\0') break;
            fputc(c, stdout);
        }
        fflush(stdout);
        cpu->x[0] = 0;
        return 1;
    }
    case SEMIHOST_SYS_WRITE: {
        uint32_t fd   = sh_read32(param);
        uint32_t data = sh_read32(param + 4);
        uint32_t len  = sh_read32(param + 8);
        FILE *out = (fd == 1) ? stdout : (fd == 2) ? stderr : stdout;
        for (uint32_t i = 0; i < len && i < 65536; i++) {
            fputc(sh_read8(data + i), out);
        }
        fflush(out);
        cpu->x[0] = 0;
        return 1;
    }
    case SEMIHOST_SYS_READC: {
        int c = fgetc(stdin);
        cpu->x[0] = (c == EOF) ? (uint32_t)-1 : (uint32_t)c;
        return 1;
    }
    case SEMIHOST_SYS_EXIT: {
        semihost_exit_code = (param == 0x20026) ? 0 : (int)param;
        semihost_exit_requested = 1;
        return 1;
    }
    case SEMIHOST_SYS_EXIT_EXTENDED: {
        semihost_exit_code = (int)sh_read32(param + 4);
        semihost_exit_requested = 1;
        return 1;
    }
    case SEMIHOST_SYS_ERRNO:
        cpu->x[0] = 0;
        return 1;
    case SEMIHOST_SYS_ELAPSED:
        cpu->x[0] = 0;
        return 1;
    case SEMIHOST_SYS_TICKFREQ:
        cpu->x[0] = 100;
        return 1;
    case SEMIHOST_SYS_OPEN:
    case SEMIHOST_SYS_CLOSE:
    case SEMIHOST_SYS_READ:
    case SEMIHOST_SYS_SEEK:
    case SEMIHOST_SYS_FLEN:
        cpu->x[0] = (uint32_t)-1;
        return 1;
    default:
        return 0;  /* Not a semihosting call */
    }
}

/* ========================================================================
 * Code Coverage
 * ======================================================================== */

int coverage_enabled = 0;
uint8_t *coverage_bitmap = NULL;
uint8_t *coverage_ram_bitmap = NULL;

void coverage_init(void) {
    coverage_bitmap = calloc(1, COVERAGE_BITMAP_BYTES);
    coverage_ram_bitmap = calloc(1, (RAM_SIZE / 2 + 7) / 8);
    if (coverage_bitmap && coverage_ram_bitmap) {
        coverage_enabled = 1;
    } else {
        free(coverage_bitmap);
        free(coverage_ram_bitmap);
        coverage_bitmap = NULL;
        coverage_ram_bitmap = NULL;
    }
}

void coverage_cleanup(void) {
    free(coverage_bitmap);
    free(coverage_ram_bitmap);
    coverage_bitmap = NULL;
    coverage_ram_bitmap = NULL;
    coverage_enabled = 0;
}

void coverage_dump(const char *path) {
    if (!coverage_bitmap) return;
    FILE *f = fopen(path, "wb");
    if (!f) {
        fprintf(stderr, "[Coverage] Failed to open %s for writing\n", path);
        return;
    }
    /* Header: magic, flash_base, flash_size, ram_base, ram_size */
    uint32_t hdr[5] = { 0x434F5642, FLASH_BASE, FLASH_SIZE, RAM_BASE, RAM_SIZE }; /* "BVOC" */
    fwrite(hdr, 4, 5, f);
    fwrite(coverage_bitmap, 1, COVERAGE_BITMAP_BYTES, f);
    fwrite(coverage_ram_bitmap, 1, (RAM_SIZE / 2 + 7) / 8, f);
    fclose(f);
    fprintf(stderr, "[Coverage] Written to %s\n", path);
}

void coverage_report(void) {
    if (!coverage_bitmap) return;
    uint32_t flash_covered = 0;
    for (uint32_t i = 0; i < COVERAGE_BITMAP_BYTES; i++) {
        flash_covered += (uint32_t)__builtin_popcount(coverage_bitmap[i]);
    }
    uint32_t flash_total = FLASH_SIZE / 2;
    uint32_t ram_covered = 0;
    uint32_t ram_bytes = (RAM_SIZE / 2 + 7) / 8;
    for (uint32_t i = 0; i < ram_bytes; i++) {
        ram_covered += (uint32_t)__builtin_popcount(coverage_ram_bitmap[i]);
    }
    fprintf(stderr, " Coverage: %u/%u flash halfwords (%.1f%%), %u RAM halfwords executed\n",
            flash_covered, flash_total,
            flash_total > 0 ? (double)flash_covered / flash_total * 100.0 : 0.0,
            ram_covered);
}

/* ========================================================================
 * Hotspot Profiling
 * ======================================================================== */

int hotspots_enabled = 0;
int hotspots_top_n = 20;
hotspot_entry_t *hotspot_map = NULL;

void hotspots_init(void) {
    hotspot_map = calloc(HOTSPOT_MAP_SIZE, sizeof(hotspot_entry_t));
    if (hotspot_map) {
        hotspots_enabled = 1;
    }
}

void hotspots_cleanup(void) {
    free(hotspot_map);
    hotspot_map = NULL;
    hotspots_enabled = 0;
}

/* Comparison for qsort (descending by count) */
static int hotspot_cmp(const void *a, const void *b) {
    const hotspot_entry_t *ha = a, *hb = b;
    if (hb->count > ha->count) return 1;
    if (hb->count < ha->count) return -1;
    return 0;
}

void hotspots_report(void) {
    if (!hotspot_map) return;

    /* Collect non-zero entries */
    int count = 0;
    for (int i = 0; i < HOTSPOT_MAP_SIZE; i++) {
        if (hotspot_map[i].count > 0) count++;
    }
    if (count == 0) return;

    /* Copy to sortable array */
    int n = count < hotspots_top_n ? count : hotspots_top_n;
    hotspot_entry_t *sorted = malloc((size_t)count * sizeof(hotspot_entry_t));
    if (!sorted) return;

    int si = 0;
    for (int i = 0; i < HOTSPOT_MAP_SIZE; i++) {
        if (hotspot_map[i].count > 0) {
            sorted[si++] = hotspot_map[i];
        }
    }
    qsort(sorted, (size_t)count, sizeof(hotspot_entry_t), hotspot_cmp);

    fprintf(stderr, " Hotspots (top %d of %d unique PCs):\n", n, count);
    fprintf(stderr, "   %-12s  %-12s  %s\n", "Address", "Count", "Region");
    for (int i = 0; i < n; i++) {
        const char *region = "???";
        uint32_t pc = sorted[i].pc;
        if (pc >= FLASH_BASE && pc < FLASH_BASE + FLASH_SIZE)
            region = "flash";
        else if (pc >= RAM_BASE && pc < RAM_BASE + RAM_SIZE)
            region = "ram";
        else if (pc < 0x4000)
            region = "rom";
        fprintf(stderr, "   0x%08X  %-12u  %s\n", pc, sorted[i].count, region);
    }
    free(sorted);
}

/* ========================================================================
 * Instruction Trace
 * ======================================================================== */

int trace_enabled = 0;
FILE *trace_file = NULL;

void trace_init(const char *path) {
    trace_file = fopen(path, "wb");
    if (trace_file) {
        trace_enabled = 1;
        /* Write header: magic + version */
        uint32_t hdr[2] = { 0x54524342, 1 }; /* "BCRT" v1 */
        fwrite(hdr, 4, 2, trace_file);
        fprintf(stderr, "[Trace] Writing instruction trace to %s\n", path);
    } else {
        fprintf(stderr, "[Trace] Failed to open %s\n", path);
    }
}

void trace_cleanup(void) {
    if (trace_file) {
        fclose(trace_file);
        trace_file = NULL;
    }
    trace_enabled = 0;
}

/* ========================================================================
 * Exit Code Hook
 * ======================================================================== */

int exit_code_enabled = 0;
uint32_t exit_code_addr = 0;

/* ========================================================================
 * Timeout Enforcement
 * ======================================================================== */

int timeout_seconds = 0;
volatile int timeout_expired = 0;

static void timeout_handler(int sig) {
    (void)sig;
    timeout_expired = 1;
}

void timeout_start(int seconds) {
    timeout_seconds = seconds;
    timeout_expired = 0;
    signal(SIGALRM, timeout_handler);
    alarm((unsigned)seconds);
    fprintf(stderr, "[Init] Timeout: %d seconds\n", seconds);
}

void timeout_cancel(void) {
    alarm(0);
    signal(SIGALRM, SIG_DFL);
}

/* ========================================================================
 * SYSCFG Peripheral (0x40004000)
 *
 * RP2040 datasheet section 2.22. Registers:
 *   0x00 PROC0_NMI_MASK      R/W  NMI mask for proc0
 *   0x04 PROC1_NMI_MASK      R/W  NMI mask for proc1
 *   0x08 PROC_CONFIG          RO   Processor configuration
 *   0x0C PROC_IN_SYNC_BYPASS  R/W  Input sync bypass
 *   0x10 PROC_IN_SYNC_BYPASS_HI R/W
 *   0x14 DBGFORCE             R/W  Debug force
 *   0x18 MEMPOWERDOWN         R/W  Memory power-down control
 * ======================================================================== */

static uint32_t syscfg_regs[SYSCFG_SIZE / 4];

int syscfg_match(uint32_t addr) {
    uint32_t base = addr & ~0x3000u;
    return (base >= SYSCFG_BASE && base < SYSCFG_BASE + SYSCFG_SIZE);
}

uint32_t syscfg_read(uint32_t offset) {
    offset &= 0xFFF;
    if (offset >= SYSCFG_SIZE) return 0;
    if (offset == 0x08) {
        /* PROC_CONFIG: both processors out of reset */
        return 0x00000000;
    }
    return syscfg_regs[offset / 4];
}

void syscfg_write(uint32_t offset, uint32_t val) {
    offset &= 0xFFF;
    if (offset >= SYSCFG_SIZE) return;
    if (offset == 0x08) return; /* PROC_CONFIG is read-only */
    syscfg_regs[offset / 4] = val;
}

/* ========================================================================
 * TBMAN Peripheral (0x4006C000)
 *
 * RP2040 datasheet section 2.21. Registers:
 *   0x00 PLATFORM   RO  Bit 0 = ASIC, Bit 1 = FPGA
 *
 * In a real chip, PLATFORM reads 0x01 (ASIC). In simulation/emulation
 * it should read 0x02 (FPGA/sim) or a custom value.  We return 0x01
 * to match real hardware behavior (firmware expects ASIC).
 * ======================================================================== */

int tbman_match(uint32_t addr) {
    uint32_t base = addr & ~0x3000u;
    return (base >= TBMAN_BASE && base < TBMAN_BASE + TBMAN_SIZE);
}

uint32_t tbman_read(uint32_t offset) {
    offset &= 0xFFF;
    if (offset == 0x00) {
        return 0x01;  /* ASIC platform */
    }
    return 0;
}

void tbman_write(uint32_t offset, uint32_t val) {
    (void)offset;
    (void)val;
    /* All TBMAN registers are read-only */
}

/* ========================================================================
 * ELF Symbol Table Loading
 * ======================================================================== */

int symbols_loaded = 0;

/* ELF32 section and symbol structures (local to this file) */
typedef struct { uint32_t sh_name, sh_type, sh_flags, sh_addr, sh_offset, sh_size;
                 uint32_t sh_link, sh_info, sh_addralign, sh_entsize; } elf32_shdr_t;
typedef struct { uint32_t st_name, st_value, st_size; uint8_t st_info, st_other;
                 uint16_t st_shndx; } elf32_sym_t;

#define SHT_SYMTAB 2
#define STT_FUNC   2

typedef struct {
    uint32_t addr;
    uint32_t size;
    char name[64];
} sym_entry_t;

static sym_entry_t *sym_table = NULL;
static int sym_count = 0;
static int sym_cap = 0;

static int sym_cmp(const void *a, const void *b) {
    const sym_entry_t *sa = a, *sb = b;
    if (sa->addr < sb->addr) return -1;
    if (sa->addr > sb->addr) return 1;
    return 0;
}

int symbols_load(const char *elf_path) {
    FILE *f = fopen(elf_path, "rb");
    if (!f) return 0;

    uint8_t ident[16];
    if (fread(ident, 1, 16, f) != 16 || ident[0] != 0x7f || ident[1] != 'E') {
        fclose(f); return 0;
    }

    /* Read ELF header fields we need */
    fseek(f, 32, SEEK_SET); /* e_shoff */
    uint32_t e_shoff; if (fread(&e_shoff, 4, 1, f) != 1) { fclose(f); return 0; }
    fseek(f, 46, SEEK_SET);
    uint16_t e_shentsize, e_shnum, e_shstrndx;
    if (fread(&e_shentsize, 2, 1, f) != 1 ||
        fread(&e_shnum, 2, 1, f) != 1 ||
        fread(&e_shstrndx, 2, 1, f) != 1) { fclose(f); return 0; }

    if (e_shnum == 0 || e_shentsize < 40) { fclose(f); return 0; }

    /* Read all section headers */
    elf32_shdr_t *shdrs = calloc(e_shnum, sizeof(elf32_shdr_t));
    if (!shdrs) { fclose(f); return 0; }
    fseek(f, (long)e_shoff, SEEK_SET);
    for (int i = 0; i < e_shnum; i++) {
        if (fread(&shdrs[i], sizeof(elf32_shdr_t), 1, f) != 1) break;
        if (e_shentsize > sizeof(elf32_shdr_t))
            fseek(f, e_shentsize - sizeof(elf32_shdr_t), SEEK_CUR);
    }

    /* Find .symtab */
    for (int i = 0; i < e_shnum; i++) {
        if (shdrs[i].sh_type != SHT_SYMTAB) continue;

        uint32_t strtab_idx = shdrs[i].sh_link;
        if (strtab_idx >= e_shnum) continue;

        /* Load string table */
        uint32_t str_size = shdrs[strtab_idx].sh_size;
        char *strtab = malloc(str_size);
        if (!strtab) continue;
        fseek(f, (long)shdrs[strtab_idx].sh_offset, SEEK_SET);
        if (fread(strtab, 1, str_size, f) != str_size) { free(strtab); continue; }

        /* Load symbols */
        uint32_t nsyms = shdrs[i].sh_size / sizeof(elf32_sym_t);
        fseek(f, (long)shdrs[i].sh_offset, SEEK_SET);

        sym_cap = 1024;
        sym_table = malloc((size_t)sym_cap * sizeof(sym_entry_t));
        sym_count = 0;

        for (uint32_t s = 0; s < nsyms; s++) {
            elf32_sym_t sym;
            if (fread(&sym, sizeof(sym), 1, f) != 1) break;
            if ((sym.st_info & 0xF) != STT_FUNC) continue;
            if (sym.st_value == 0) continue;
            if (sym.st_name >= str_size) continue;

            if (sym_count >= sym_cap) {
                sym_cap *= 2;
                sym_table = realloc(sym_table, (size_t)sym_cap * sizeof(sym_entry_t));
            }
            sym_entry_t *e = &sym_table[sym_count++];
            e->addr = sym.st_value & ~1u; /* Clear Thumb bit */
            e->size = sym.st_size;
            strncpy(e->name, &strtab[sym.st_name], sizeof(e->name) - 1);
            e->name[sizeof(e->name) - 1] = '\0';
        }

        free(strtab);
        break;
    }

    free(shdrs);
    fclose(f);

    if (sym_count > 0) {
        qsort(sym_table, (size_t)sym_count, sizeof(sym_entry_t), sym_cmp);
        symbols_loaded = 1;
        fprintf(stderr, "[Symbols] Loaded %d function symbols from %s\n", sym_count, elf_path);
    }
    return sym_count;
}

void symbols_cleanup(void) {
    free(sym_table);
    sym_table = NULL;
    sym_count = 0;
    symbols_loaded = 0;
}

const char *symbols_lookup(uint32_t addr, uint32_t *offset_out) {
    if (!symbols_loaded || sym_count == 0) return NULL;
    /* Binary search for largest addr <= target */
    int lo = 0, hi = sym_count - 1, best = -1;
    while (lo <= hi) {
        int mid = (lo + hi) / 2;
        if (sym_table[mid].addr <= addr) {
            best = mid;
            lo = mid + 1;
        } else {
            hi = mid - 1;
        }
    }
    if (best < 0) return NULL;
    uint32_t off = addr - sym_table[best].addr;
    if (sym_table[best].size > 0 && off >= sym_table[best].size) return NULL;
    if (offset_out) *offset_out = off;
    return sym_table[best].name;
}

/* ========================================================================
 * Scripted I/O
 * ======================================================================== */

int script_enabled = 0;

typedef struct {
    uint32_t time_us;
    int type;     /* 0=uart, 1=gpio */
    int channel;  /* uart num or gpio pin */
    uint8_t data[256];
    int data_len;
    int gpio_val;
    int fired;
} script_event_t;

static script_event_t *script_events = NULL;
static int script_event_count = 0;
static int script_event_cap = 0;

int script_init(const char *path) {
    FILE *f = fopen(path, "r");
    if (!f) { fprintf(stderr, "[Script] Failed to open %s\n", path); return -1; }

    script_event_cap = 64;
    script_events = calloc((size_t)script_event_cap, sizeof(script_event_t));
    script_event_count = 0;

    char line[512];
    while (fgets(line, sizeof(line), f)) {
        if (line[0] == '#' || line[0] == '\n') continue;

        uint32_t ms;
        char cmd[32], arg[256];
        if (sscanf(line, "%ums: %31s %255[^\n]", &ms, cmd, arg) < 2) continue;

        if (script_event_count >= script_event_cap) {
            script_event_cap *= 2;
            script_events = realloc(script_events, (size_t)script_event_cap * sizeof(script_event_t));
        }
        script_event_t *ev = &script_events[script_event_count++];
        memset(ev, 0, sizeof(*ev));
        ev->time_us = ms * 1000;

        if (strncmp(cmd, "uart", 4) == 0) {
            ev->type = 0;
            ev->channel = cmd[4] - '0';
            /* Parse string: strip quotes, handle \n */
            int di = 0;
            int in_str = 0;
            for (int i = 0; arg[i] && di < 255; i++) {
                if (arg[i] == '"') { in_str = !in_str; continue; }
                if (arg[i] == '\\' && arg[i+1] == 'n') { ev->data[di++] = '\r'; i++; continue; }
                if (arg[i] == '\\' && arg[i+1] == 'r') { ev->data[di++] = '\r'; i++; continue; }
                ev->data[di++] = (uint8_t)arg[i];
            }
            ev->data_len = di;
        } else if (strncmp(cmd, "gpio", 4) == 0) {
            ev->type = 1;
            ev->channel = atoi(cmd + 4);
            ev->gpio_val = atoi(arg);
        }
    }
    fclose(f);
    script_enabled = 1;
    fprintf(stderr, "[Script] Loaded %d events from %s\n", script_event_count, path);
    return 0;
}

void script_poll(uint32_t elapsed_us) {
    if (!script_enabled) return;
    extern int uart_rx_push(int uart_num, uint8_t byte);
    extern void gpio_set_input_pin(uint8_t pin, uint8_t value);

    for (int i = 0; i < script_event_count; i++) {
        script_event_t *ev = &script_events[i];
        if (ev->fired || elapsed_us < ev->time_us) continue;
        ev->fired = 1;

        if (ev->type == 0) {
            for (int d = 0; d < ev->data_len; d++) {
                uart_rx_push(ev->channel, ev->data[d]);
            }
        } else if (ev->type == 1) {
            gpio_set_input_pin((uint8_t)ev->channel, (uint8_t)ev->gpio_val);
        }
    }
}

void script_cleanup(void) {
    free(script_events);
    script_events = NULL;
    script_event_count = 0;
    script_enabled = 0;
}

/* ========================================================================
 * Expected Output Matching
 * ======================================================================== */

int expect_enabled = 0;
char *expect_path = NULL;
char *expect_capture_buf = NULL;
size_t expect_capture_len = 0;
size_t expect_capture_cap = 0;

void expect_init(const char *path) {
    expect_path = strdup(path);
    expect_capture_cap = 4096;
    expect_capture_buf = malloc(expect_capture_cap);
    expect_capture_len = 0;
    expect_enabled = 1;
}

void expect_append(const char *data, size_t len) {
    if (!expect_enabled || !expect_capture_buf) return;
    while (expect_capture_len + len > expect_capture_cap) {
        expect_capture_cap *= 2;
        expect_capture_buf = realloc(expect_capture_buf, expect_capture_cap);
    }
    memcpy(expect_capture_buf + expect_capture_len, data, len);
    expect_capture_len += len;
}

int expect_check(void) {
    if (!expect_enabled || !expect_path) return 0;

    FILE *f = fopen(expect_path, "rb");
    if (!f) {
        fprintf(stderr, "[Expect] Cannot open golden file: %s\n", expect_path);
        return 1;
    }
    fseek(f, 0, SEEK_END);
    long fsize = ftell(f);
    fseek(f, 0, SEEK_SET);

    char *golden = malloc((size_t)fsize);
    size_t nread = fread(golden, 1, (size_t)fsize, f);
    fclose(f);
    if ((long)nread != fsize) { free(golden); return 1; }

    int match = ((size_t)fsize == expect_capture_len &&
                 memcmp(golden, expect_capture_buf, expect_capture_len) == 0);

    if (match) {
        fprintf(stderr, "[Expect] Output matches golden file (%zu bytes)\n", expect_capture_len);
    } else {
        fprintf(stderr, "[Expect] Output DIFFERS from golden file\n");
        fprintf(stderr, "[Expect]   Expected: %ld bytes, Got: %zu bytes\n",
                fsize, expect_capture_len);
        /* Show first difference */
        size_t min_len = (size_t)fsize < expect_capture_len ? (size_t)fsize : expect_capture_len;
        for (size_t i = 0; i < min_len; i++) {
            if (golden[i] != expect_capture_buf[i]) {
                fprintf(stderr, "[Expect]   First diff at byte %zu: expected 0x%02X got 0x%02X\n",
                        i, (uint8_t)golden[i], (uint8_t)expect_capture_buf[i]);
                break;
            }
        }
    }
    free(golden);
    return match ? 0 : 1;
}

void expect_cleanup(void) {
    free(expect_path);
    free(expect_capture_buf);
    expect_path = NULL;
    expect_capture_buf = NULL;
    expect_enabled = 0;
}

/* ========================================================================
 * Memory Watch Log
 * ======================================================================== */

watch_region_t watch_regions[MAX_WATCH_REGIONS];
int watch_count = 0;

int watch_add(uint32_t addr, uint32_t len) {
    if (watch_count >= MAX_WATCH_REGIONS) return -1;
    watch_regions[watch_count].addr = addr;
    watch_regions[watch_count].len = len;
    watch_regions[watch_count].active = 1;
    watch_count++;
    fprintf(stderr, "[Watch] Monitoring 0x%08X..0x%08X\n", addr, addr + len);
    return 0;
}

void watch_check_write(uint32_t addr, uint32_t val, int width) {
    for (int i = 0; i < watch_count; i++) {
        if (!watch_regions[i].active) continue;
        if (addr >= watch_regions[i].addr &&
            addr < watch_regions[i].addr + watch_regions[i].len) {
            const char *sym = symbols_lookup(cpu.r[15], NULL);
            fprintf(stderr, "[Watch] WRITE%d 0x%08X = 0x%08X (PC=0x%08X%s%s)\n",
                    width * 8, addr, val, cpu.r[15],
                    sym ? " " : "", sym ? sym : "");
        }
    }
}

void watch_check_read(uint32_t addr, uint32_t val, int width) {
    for (int i = 0; i < watch_count; i++) {
        if (!watch_regions[i].active) continue;
        if (addr >= watch_regions[i].addr &&
            addr < watch_regions[i].addr + watch_regions[i].len) {
            const char *sym = symbols_lookup(cpu.r[15], NULL);
            fprintf(stderr, "[Watch] READ%d  0x%08X → 0x%08X (PC=0x%08X%s%s)\n",
                    width * 8, addr, val, cpu.r[15],
                    sym ? " " : "", sym ? sym : "");
        }
    }
}

/* ========================================================================
 * Call Graph
 * ======================================================================== */

int callgraph_enabled = 0;

typedef struct {
    uint32_t caller;
    uint32_t callee;
    uint32_t count;
} callgraph_edge_t;

#define CALLGRAPH_MAP_SIZE (1 << 16)
#define CALLGRAPH_MAP_MASK (CALLGRAPH_MAP_SIZE - 1)

static callgraph_edge_t *cg_map = NULL;

void callgraph_init(void) {
    cg_map = calloc(CALLGRAPH_MAP_SIZE, sizeof(callgraph_edge_t));
    if (cg_map) callgraph_enabled = 1;
}

void callgraph_record_call(uint32_t caller_pc, uint32_t target_pc) {
    if (!callgraph_enabled) return;
    uint32_t hash = ((caller_pc >> 1) ^ (target_pc >> 1) ^ (caller_pc >> 17)) & CALLGRAPH_MAP_MASK;
    callgraph_edge_t *e = &cg_map[hash];
    if (e->caller == caller_pc && e->callee == target_pc) {
        e->count++;
    } else if (e->count == 0) {
        e->caller = caller_pc;
        e->callee = target_pc;
        e->count = 1;
    } else {
        /* Collision — overwrite (frequency bias) */
        e->caller = caller_pc;
        e->callee = target_pc;
        e->count++;
    }
}

void callgraph_dump(const char *path) {
    if (!cg_map) return;
    FILE *f = fopen(path, "w");
    if (!f) { fprintf(stderr, "[CallGraph] Failed to open %s\n", path); return; }

    fprintf(f, "digraph callgraph {\n");
    fprintf(f, "  rankdir=LR;\n");
    fprintf(f, "  node [shape=box, fontsize=10];\n");

    for (int i = 0; i < CALLGRAPH_MAP_SIZE; i++) {
        if (cg_map[i].count == 0) continue;
        const char *caller_name = symbols_lookup(cg_map[i].caller, NULL);
        const char *callee_name = symbols_lookup(cg_map[i].callee, NULL);

        if (caller_name && callee_name) {
            fprintf(f, "  \"%s\" -> \"%s\" [label=\"%u\"];\n",
                    caller_name, callee_name, cg_map[i].count);
        } else {
            fprintf(f, "  \"0x%08X\" -> \"0x%08X\" [label=\"%u\"];\n",
                    cg_map[i].caller, cg_map[i].callee, cg_map[i].count);
        }
    }
    fprintf(f, "}\n");
    fclose(f);
    fprintf(stderr, "[CallGraph] Written to %s\n", path);
}

void callgraph_cleanup(void) {
    free(cg_map);
    cg_map = NULL;
    callgraph_enabled = 0;
}

/* ========================================================================
 * Stack Watermark
 * ======================================================================== */

int stack_check_enabled = 0;
uint32_t stack_watermark[2] = { 0xFFFFFFFF, 0xFFFFFFFF };

void stack_check_report(void) {
    if (!stack_check_enabled) return;
    for (int c = 0; c < 2; c++) {
        if (stack_watermark[c] == 0xFFFFFFFF) continue;
        uint32_t stack_top = RAM_BASE + RAM_SIZE;
        uint32_t used = stack_top - stack_watermark[c];
        fprintf(stderr, " Stack Core %d: low watermark 0x%08X (peak %u bytes used)\n",
                c, stack_watermark[c], used);
        if (stack_watermark[c] < RAM_BASE + 1024) {
            fprintf(stderr, " WARNING: Core %d stack within 1KB of RAM base!\n", c);
        }
    }
}

/* ========================================================================
 * IRQ Latency Profiling
 * ======================================================================== */

int irq_latency_enabled = 0;
irq_latency_entry_t irq_latency[IRQ_LATENCY_MAX_IRQS];
uint64_t global_cycle_count = 0;

void irq_latency_pend(uint32_t irq) {
    if (!irq_latency_enabled || irq >= IRQ_LATENCY_MAX_IRQS) return;
    irq_latency[irq].pend_cycle = global_cycle_count;
}

void irq_latency_enter(uint32_t irq) {
    if (!irq_latency_enabled || irq >= IRQ_LATENCY_MAX_IRQS) return;
    if (irq_latency[irq].pend_cycle == 0) return;

    uint32_t lat = (uint32_t)(global_cycle_count - irq_latency[irq].pend_cycle);
    irq_latency_entry_t *e = &irq_latency[irq];
    e->total_cycles += lat;
    e->count++;
    if (lat < e->min_cycles || e->min_cycles == 0) e->min_cycles = lat;
    if (lat > e->max_cycles) e->max_cycles = lat;
    e->pend_cycle = 0;
}

void irq_latency_report(void) {
    if (!irq_latency_enabled) return;
    fprintf(stderr, " IRQ Latency (cycles):\n");
    fprintf(stderr, "   %-6s  %-8s  %-8s  %-8s  %-8s\n",
            "IRQ", "Count", "Min", "Avg", "Max");
    for (int i = 0; i < IRQ_LATENCY_MAX_IRQS; i++) {
        if (irq_latency[i].count == 0) continue;
        uint32_t avg = (uint32_t)(irq_latency[i].total_cycles / irq_latency[i].count);
        fprintf(stderr, "   %-6d  %-8u  %-8u  %-8u  %-8u\n",
                i, irq_latency[i].count, irq_latency[i].min_cycles,
                avg, irq_latency[i].max_cycles);
    }
}

/* ========================================================================
 * Bus Transaction Logging
 * ======================================================================== */

int log_uart_enabled = 0;
int log_spi_enabled = 0;
int log_i2c_enabled = 0;

void bus_log_uart(int num, int is_tx, uint8_t byte) {
    if (!log_uart_enabled) return;
    char printable = (byte >= 0x20 && byte < 0x7F) ? (char)byte : '.';
    fprintf(stderr, "[UART%d] %s 0x%02X '%c'\n", num, is_tx ? "TX" : "RX", byte, printable);
}

void bus_log_spi(int num, int is_tx, uint8_t byte) {
    if (!log_spi_enabled) return;
    fprintf(stderr, "[SPI%d] %s 0x%02X\n", num, is_tx ? "MOSI" : "MISO", byte);
}

void bus_log_i2c(int num, int is_write, uint8_t addr7, uint8_t byte) {
    if (!log_i2c_enabled) return;
    fprintf(stderr, "[I2C%d] addr=0x%02X %s 0x%02X\n",
            num, addr7, is_write ? "W" : "R", byte);
}

/* ========================================================================
 * GPIO VCD Trace
 * ======================================================================== */

int gpio_trace_enabled = 0;
static FILE *vcd_file = NULL;
static uint32_t vcd_prev_pins = 0;

void gpio_trace_init(const char *path) {
    vcd_file = fopen(path, "w");
    if (!vcd_file) { fprintf(stderr, "[VCD] Failed to open %s\n", path); return; }

    /* VCD header */
    fprintf(vcd_file, "$timescale 1us $end\n");
    fprintf(vcd_file, "$scope module gpio $end\n");
    for (int i = 0; i < 30; i++) {
        fprintf(vcd_file, "$var wire 1 %c gpio%d $end\n", (char)('!' + i), i);
    }
    fprintf(vcd_file, "$upscope $end\n");
    fprintf(vcd_file, "$enddefinitions $end\n");
    fprintf(vcd_file, "#0\n");
    /* Initial state: all low */
    for (int i = 0; i < 30; i++) {
        fprintf(vcd_file, "0%c\n", (char)('!' + i));
    }

    vcd_prev_pins = 0;
    gpio_trace_enabled = 1;
    fprintf(stderr, "[VCD] GPIO trace → %s\n", path);
}

void gpio_trace_record(uint8_t pin, uint8_t value) {
    if (!gpio_trace_enabled || !vcd_file || pin >= 30) return;

    uint32_t mask = 1u << pin;
    uint32_t new_pins = (vcd_prev_pins & ~mask) | ((value ? 1u : 0u) << pin);
    if (new_pins == vcd_prev_pins) return;

    /* Timestamp in microseconds from global cycle count */
    uint32_t us = (timing_config.cycles_per_us > 0)
        ? (uint32_t)(global_cycle_count / timing_config.cycles_per_us)
        : (uint32_t)global_cycle_count;

    fprintf(vcd_file, "#%u\n%d%c\n", us, value ? 1 : 0, (char)('!' + pin));
    vcd_prev_pins = new_pins;
}

void gpio_trace_cleanup(void) {
    if (vcd_file) fclose(vcd_file);
    vcd_file = NULL;
    gpio_trace_enabled = 0;
}

/* ========================================================================
 * Fault Injection
 * ======================================================================== */

fault_injection_t fault_injections[MAX_FAULT_INJECTIONS];
int fault_count = 0;

int fault_add(const char *spec) {
    if (fault_count >= MAX_FAULT_INJECTIONS) return -1;

    fault_injection_t *fi = &fault_injections[fault_count];
    memset(fi, 0, sizeof(*fi));

    char type[32];
    uint64_t cycle;
    uint32_t addr = 0;

    if (sscanf(spec, "%31[^:]:%lu:%x", type, &cycle, &addr) < 2) {
        fprintf(stderr, "[Fault] Invalid spec: %s\n", spec);
        return -1;
    }

    if (strcmp(type, "flash_bitflip") == 0) {
        fi->type = FAULT_FLASH_BITFLIP;
        fi->addr = addr;
    } else if (strcmp(type, "ram_corrupt") == 0) {
        fi->type = FAULT_RAM_CORRUPT;
        fi->addr = addr;
    } else if (strcmp(type, "brownout") == 0) {
        fi->type = FAULT_BROWNOUT;
    } else {
        fprintf(stderr, "[Fault] Unknown type: %s\n", type);
        return -1;
    }

    fi->trigger_cycle = cycle;
    fi->fired = 0;
    fault_count++;
    fprintf(stderr, "[Fault] Scheduled %s at cycle %lu\n", type, (unsigned long)cycle);
    return 0;
}

void fault_check(uint64_t cycle) {
    extern int watchdog_reboot_pending;
    for (int i = 0; i < fault_count; i++) {
        fault_injection_t *fi = &fault_injections[i];
        if (fi->fired || cycle < fi->trigger_cycle) continue;
        fi->fired = 1;

        switch (fi->type) {
        case FAULT_FLASH_BITFLIP:
            if (fi->addr < FLASH_SIZE) {
                cpu.flash[fi->addr] ^= 0x01;
                fprintf(stderr, "[Fault] Flash bit flip at 0x%08X (cycle %lu)\n",
                        FLASH_BASE + fi->addr, (unsigned long)cycle);
            }
            break;
        case FAULT_RAM_CORRUPT:
            if (fi->addr >= RAM_BASE && fi->addr < RAM_BASE + RAM_SIZE) {
                uint32_t off = fi->addr - RAM_BASE;
                cpu.ram[off] = 0xDE;
                fprintf(stderr, "[Fault] RAM corruption at 0x%08X (cycle %lu)\n",
                        fi->addr, (unsigned long)cycle);
            }
            break;
        case FAULT_BROWNOUT:
            watchdog_reboot_pending = 1;
            fprintf(stderr, "[Fault] Brownout reset (cycle %lu)\n", (unsigned long)cycle);
            break;
        }
    }
}

/* ========================================================================
 * Cycle Profiling
 * ======================================================================== */

int profile_enabled = 0;
profile_entry_t *profile_map = NULL;

void profile_init(void) {
    profile_map = calloc(PROFILE_MAP_SIZE, sizeof(profile_entry_t));
    if (profile_map) profile_enabled = 1;
}

void profile_cleanup(void) {
    free(profile_map);
    profile_map = NULL;
    profile_enabled = 0;
}

static int profile_cmp(const void *a, const void *b) {
    const profile_entry_t *pa = a, *pb = b;
    if (pb->total_cycles > pa->total_cycles) return 1;
    if (pb->total_cycles < pa->total_cycles) return -1;
    return 0;
}

void profile_dump(const char *path) {
    if (!profile_map) return;
    FILE *f = fopen(path, "w");
    if (!f) { fprintf(stderr, "[Profile] Failed to open %s\n", path); return; }

    fprintf(f, "address,cycles,count,avg_cycles,function\n");
    for (int i = 0; i < PROFILE_MAP_SIZE; i++) {
        if (profile_map[i].count == 0) continue;
        uint32_t off = 0;
        const char *name = symbols_lookup(profile_map[i].pc, &off);
        fprintf(f, "0x%08X,%u,%u,%u,%s+0x%X\n",
                profile_map[i].pc, profile_map[i].total_cycles,
                profile_map[i].count,
                profile_map[i].total_cycles / profile_map[i].count,
                name ? name : "???", off);
    }
    fclose(f);
    fprintf(stderr, "[Profile] Written to %s\n", path);
}

void profile_report(void) {
    if (!profile_map) return;

    /* Collect and sort top 20 */
    int count = 0;
    for (int i = 0; i < PROFILE_MAP_SIZE; i++) {
        if (profile_map[i].count > 0) count++;
    }
    if (count == 0) return;

    int n = count < 20 ? count : 20;
    profile_entry_t *sorted = malloc((size_t)count * sizeof(profile_entry_t));
    if (!sorted) return;

    int si = 0;
    for (int i = 0; i < PROFILE_MAP_SIZE; i++) {
        if (profile_map[i].count > 0) sorted[si++] = profile_map[i];
    }
    qsort(sorted, (size_t)count, sizeof(profile_entry_t), profile_cmp);

    fprintf(stderr, " Cycle Profile (top %d of %d):\n", n, count);
    fprintf(stderr, "   %-12s  %-12s  %-8s  %s\n", "Address", "Cycles", "Count", "Function");
    for (int i = 0; i < n; i++) {
        uint32_t off = 0;
        const char *name = symbols_lookup(sorted[i].pc, &off);
        if (name) {
            fprintf(stderr, "   0x%08X  %-12u  %-8u  %s+0x%X\n",
                    sorted[i].pc, sorted[i].total_cycles, sorted[i].count, name, off);
        } else {
            fprintf(stderr, "   0x%08X  %-12u  %-8u\n",
                    sorted[i].pc, sorted[i].total_cycles, sorted[i].count);
        }
    }
    free(sorted);
}

/* ========================================================================
 * Memory Access Heatmap
 * ======================================================================== */

int mem_heatmap_enabled = 0;
heatmap_entry_t *heatmap_ram = NULL;

void mem_heatmap_init(void) {
    heatmap_ram = calloc(HEATMAP_RAM_BLOCKS, sizeof(heatmap_entry_t));
    if (heatmap_ram) mem_heatmap_enabled = 1;
}

void mem_heatmap_cleanup(void) {
    free(heatmap_ram);
    heatmap_ram = NULL;
    mem_heatmap_enabled = 0;
}

void mem_heatmap_dump(const char *path) {
    if (!heatmap_ram) return;
    FILE *f = fopen(path, "w");
    if (!f) { fprintf(stderr, "[Heatmap] Failed to open %s\n", path); return; }

    fprintf(f, "block_addr,reads,writes,total\n");
    for (uint32_t i = 0; i < HEATMAP_RAM_BLOCKS; i++) {
        if (heatmap_ram[i].reads == 0 && heatmap_ram[i].writes == 0) continue;
        fprintf(f, "0x%08X,%u,%u,%u\n",
                RAM_BASE + (i << HEATMAP_BLOCK_SHIFT),
                heatmap_ram[i].reads, heatmap_ram[i].writes,
                heatmap_ram[i].reads + heatmap_ram[i].writes);
    }
    fclose(f);
    fprintf(stderr, "[Heatmap] Written to %s\n", path);
}

/* ========================================================================
 * VREG_AND_CHIP_RESET Peripheral (0x40064000)
 *
 * RP2040 datasheet section 2.10. Three registers:
 *   0x00 VREG:       bit 12 = ROK (read-only, regulator OK), bits[7:4] = VSEL,
 *                    bit 1 = HIZ (high impedance), bit 0 = EN
 *   0x04 BOD:        bits[7:4] = VSEL, bit 0 = EN
 *   0x08 CHIP_RESET: bit 20 = had_psm, bit 16 = had_run, bit 8 = had_por
 *                    (all W1C — write 1 to clear)
 * ======================================================================== */

static uint32_t vreg_regs[VREG_SIZE / 4];
static int vreg_initialized = 0;

static void vreg_init_defaults(void) {
    if (vreg_initialized) return;
    /* VREG: enabled, VSEL=0xB (1.10V default), ROK=1 */
    vreg_regs[0] = (1u << 12) | (0xBu << 4) | 1u;
    /* BOD: enabled, VSEL=0x9 */
    vreg_regs[1] = (0x9u << 4) | 1u;
    /* CHIP_RESET: had_por=1 (we just powered on) */
    vreg_regs[2] = (1u << 8);
    vreg_initialized = 1;
}

int vreg_match(uint32_t addr) {
    uint32_t base = addr & ~0x3000u;
    return (base >= VREG_BASE && base < VREG_BASE + VREG_SIZE);
}

uint32_t vreg_read(uint32_t offset) {
    vreg_init_defaults();
    offset &= 0xFFF;
    if (offset >= VREG_SIZE) return 0;
    return vreg_regs[offset / 4];
}

void vreg_write(uint32_t offset, uint32_t val) {
    vreg_init_defaults();
    offset &= 0xFFF;
    if (offset >= VREG_SIZE) return;

    if (offset == 0x08) {
        /* CHIP_RESET: W1C — writing 1 clears the bit */
        vreg_regs[2] &= ~val;
    } else {
        vreg_regs[offset / 4] = val;
        /* Keep ROK always set when VREG is enabled */
        if (offset == 0x00 && (val & 1))
            vreg_regs[0] |= (1u << 12);
    }
}

/* ========================================================================
 * RP2350 Peripheral Stubs
 * ======================================================================== */

/* ========================================================================
 * RP2350 TRNG / SHA-256 / HSTX functional models
 * Register maps from pico-sdk regs/{trng,sha256,hstx_ctrl,hstx_fifo}.h.
 * ======================================================================== */

/* TRNG: Arm TrustZone RNG block. xorshift128+ entropy stream feeds a
 * 192-bit EHR (6 words). RND_SOURCE_ENABLE starts collection; when 6
 * words are ready VALID/EHR_VALID set, ISR EHR_VALID sets, IRQ 39 fires
 * if unmasked in IMR. Reading EHR words consumes them (new collection
 * starts if the source is still enabled). SW_RESET clears everything. */
static uint64_t trng_s[2] = { 0x9E3779B97F4A7C15ULL, 0xDEADBEEFCAFEBABEULL };
static uint32_t trng_imr = 0xFu; /* all masked at reset (no IRQs) */
static uint32_t trng_isr = 0;
static uint32_t trng_config = 0;
static uint32_t trng_src_en = 0;
static uint32_t trng_ehr[6] = { 0, 0, 0, 0, 0, 0 };
static int trng_ehr_valid = 0;
static int trng_ehr_idx = 0;

void trng_init(void) {
    trng_s[0] = 0x9E3779B97F4A7C15ULL;
    trng_s[1] = 0xDEADBEEFCAFEBABEULL;
    trng_imr = 0xFu;
    trng_isr = 0;
    trng_config = 0;
    trng_src_en = 0;
    trng_ehr_valid = 0;
    trng_ehr_idx = 0;
    memset(trng_ehr, 0, sizeof(trng_ehr));
}

static uint32_t trng_next(void) {
    /* xorshift128+ */
    uint64_t x = trng_s[0];
    uint64_t y = trng_s[1];
    trng_s[0] = y;
    x ^= x << 23;
    trng_s[1] = x ^ y ^ (x >> 17) ^ (y >> 26);
    return (uint32_t)(trng_s[1] + y);
}

static void trng_collect(void) {
    for (int i = 0; i < 6; i++) trng_ehr[i] = trng_next();
    trng_ehr_valid = 1;
    trng_ehr_idx = 0;
    trng_isr |= TRNG_ISR_EHR_VALID;
    if (!(trng_imr & (1u << 3)))
        nvic_signal_irq(39); /* TRNG_IRQ on RP2350 */
}

int trng_match(uint32_t addr) {
    uint32_t base = addr & ~0x3000u;
    return (base >= TRNG_BASE && base < TRNG_BASE + TRNG_SIZE);
}

uint32_t trng_read(uint32_t offset) {
    offset &= 0xFFF;
    switch (offset) {
    case TRNG_RNG_IMR: return trng_imr;
    case TRNG_RNG_ISR: return trng_isr;
    case TRNG_TRNG_CONFIG: return trng_config;
    case TRNG_TRNG_VALID: return trng_ehr_valid ? 1u : 0u;
    case TRNG_RND_SRC_EN: return trng_src_en;
    case TRNG_SAMPLE_CNT1: return 0;
    case TRNG_TRNG_BUSY: return (!trng_ehr_valid && trng_src_en) ? 1u : 0u;
    case TRNG_RNG_VERSION: return 0x00000000u;
    default: break;
    }
    if (offset >= TRNG_EHR_DATA0 && offset < TRNG_EHR_DATA0 + 24 &&
        ((offset - TRNG_EHR_DATA0) % 4) == 0) {
        int idx = (int)((offset - TRNG_EHR_DATA0) / 4);
        if (!trng_ehr_valid) {
            /* Reading before valid: return current word (silicon holds
             * stale data); do not advance. */
            return trng_ehr[idx];
        }
        uint32_t v = trng_ehr[idx];
        if (idx == 5) {
            /* Last word consumed: clear valid, start next collection
             * if the source is still enabled. */
            trng_ehr_valid = 0;
            trng_isr &= ~TRNG_ISR_EHR_VALID;
            if (trng_src_en) trng_collect();
        }
        return v;
    }
    return 0;
}

void trng_write(uint32_t offset, uint32_t val) {
    offset &= 0xFFF;
    switch (offset) {
    case TRNG_RNG_IMR: trng_imr = val & 0xFu; break;
    case TRNG_RNG_ICR:
        trng_isr &= ~val; /* W1C */
        break;
    case TRNG_TRNG_CONFIG: trng_config = val; break;
    case TRNG_RND_SRC_EN:
        trng_src_en = val & 1u;
        if (trng_src_en && !trng_ehr_valid) trng_collect();
        break;
    case 0x140: { /* TRNG_SW_RESET */
        uint32_t keep_imr = trng_imr;
        trng_init();
        trng_imr = keep_imr;
        break;
    }
    default: break;
    }
}

/* ---- SHA-256: real digest engine (FIPS 180-4, host computed) ---- */

static uint32_t sha256_h[8];
static uint32_t sha256_w[16];
static int sha256_nw = 0;
static uint32_t sha256_csr = SHA256_CSR_WDATA_RDY;
static int sha256_bswap = 1;

void sha256_init(void) {
    /* Initial hash values (fractional parts of square roots of primes) */
    sha256_h[0] = 0x6a09e667; sha256_h[1] = 0xbb67ae85;
    sha256_h[2] = 0x3c6ef372; sha256_h[3] = 0xa54ff53a;
    sha256_h[4] = 0x510e527f; sha256_h[5] = 0x9b05688c;
    sha256_h[6] = 0x1f83d9ab; sha256_h[7] = 0x5be0cd19;
    sha256_nw = 0;
    /* START forces WDATA_RDY and SUM_VLD high (silicon behavior). */
    sha256_csr = SHA256_CSR_WDATA_RDY | SHA256_CSR_SUM_VLD;
    sha256_bswap = 1;
}

static uint32_t sha256_rotr(uint32_t x, int n) {
    return (x >> n) | (x << (32 - n));
}

static void sha256_compress_block(void) {
    static const uint32_t K[64] = {
        0x428a2f98,0x71374491,0xb5c0fbcf,0xe9b5dba5,0x3956c25b,0x59f111f1,0x923f82a4,0xab1c5ed5,
        0xd807aa98,0x12835b01,0x243185be,0x550c7dc3,0x72be5d74,0x80deb1fe,0x9bdc06a7,0xc19bf174,
        0xe49b69c1,0xefbe4786,0x0fc19dc6,0x240ca1cc,0x2de92c6f,0x4a7484aa,0x5cb0a9dc,0x76f988da,
        0x983e5152,0xa831c66d,0xb00327c8,0xbf597fc7,0xc6e00bf3,0xd5a79147,0x06ca6351,0x14292967,
        0x27b70a85,0x2e1b2138,0x4d2c6dfc,0x53380d13,0x650a7354,0x766a0abb,0x81c2c92e,0x92722c85,
        0xa2bfe8a1,0xa81a664b,0xc24b8b70,0xc76c51a3,0xd192e819,0xd6990624,0xf40e3585,0x106aa070,
        0x19a4c116,0x1e376c08,0x2748774c,0x34b0bcb5,0x391c0cb3,0x4ed8aa4a,0x5b9cca4f,0x682e6ff3,
        0x748f82ee,0x78a5636f,0x84c87814,0x8cc70208,0x90befffa,0xa4506ceb,0xbef9a3f7,0xc67178f2
    };
    uint32_t w[64];
    for (int i = 0; i < 16; i++) w[i] = sha256_w[i];
    for (int i = 16; i < 64; i++) {
        uint32_t s0 = sha256_rotr(w[i-15], 7) ^ sha256_rotr(w[i-15], 18) ^ (w[i-15] >> 3);
        uint32_t s1 = sha256_rotr(w[i-2], 17) ^ sha256_rotr(w[i-2], 19) ^ (w[i-2] >> 10);
        w[i] = w[i-16] + s0 + w[i-7] + s1;
    }
    uint32_t a = sha256_h[0], b = sha256_h[1], c = sha256_h[2], d = sha256_h[3];
    uint32_t e = sha256_h[4], f = sha256_h[5], g = sha256_h[6], h = sha256_h[7];
    for (int i = 0; i < 64; i++) {
        uint32_t S1 = sha256_rotr(e, 6) ^ sha256_rotr(e, 11) ^ sha256_rotr(e, 25);
        uint32_t ch = (e & f) ^ (~e & g);
        uint32_t t1 = h + S1 + ch + K[i] + w[i];
        uint32_t S0 = sha256_rotr(a, 2) ^ sha256_rotr(a, 13) ^ sha256_rotr(a, 22);
        uint32_t mj = (a & b) ^ (a & c) ^ (b & c);
        uint32_t t2 = S0 + mj;
        h = g; g = f; f = e; e = d + t1;
        d = c; c = b; b = a; a = t1 + t2;
    }
    sha256_h[0] += a; sha256_h[1] += b; sha256_h[2] += c; sha256_h[3] += d;
    sha256_h[4] += e; sha256_h[5] += f; sha256_h[6] += g; sha256_h[7] += h;
}

int sha256_match(uint32_t addr) {
    uint32_t base = addr & ~0x3000u;
    return (base >= SHA256_BASE && base < SHA256_BASE + SHA256_SIZE);
}

uint32_t sha256_read(uint32_t offset) {
    offset &= 0xFFF;
    if (offset == SHA256_CSR) return sha256_csr;
    if (offset >= SHA256_SUM0 && offset < SHA256_SUM0 + 32 &&
        ((offset - SHA256_SUM0) % 4) == 0)
        return sha256_h[(offset - SHA256_SUM0) / 4];
    return 0;
}

void sha256_write(uint32_t offset, uint32_t val) {
    offset &= 0xFFF;
    if (offset == SHA256_CSR) {
        if (val & SHA256_CSR_START) sha256_init();
        /* BSWAP/DMA_SIZE accepted; ERR bit is W1C */
        if (val & SHA256_CSR_ERR_WDATA_NOT_RDY)
            sha256_csr &= ~SHA256_CSR_ERR_WDATA_NOT_RDY;
        return;
    }
    if (offset == SHA256_WDATA) {
        if (sha256_nw >= 16) {
            sha256_csr |= SHA256_CSR_ERR_WDATA_NOT_RDY;
            return;
        }
        uint32_t w = val;
        if (sha256_bswap)
            w = ((w >> 24) & 0xFF) | ((w >> 8) & 0xFF00) |
                ((w << 8) & 0xFF0000) | ((w << 24) & 0xFF000000);
        if (sha256_nw == 0) sha256_csr &= ~SHA256_CSR_SUM_VLD;
        sha256_w[sha256_nw++] = w;
        if (sha256_nw == 16) {
            sha256_compress_block();
            sha256_nw = 0;
            sha256_csr |= SHA256_CSR_SUM_VLD;
        }
        return;
    }
}

/* OTP (RP2350): programmable storage, 64 rows x 8 bytes of ECC words
 * exposed as 48-bit data + 16-bit ECC packed to 64-bit/word reads.
 * Model: storage words start erased (0xFFFFFFFF); guest writes are
 * write-once per bit (bits only clear: new = old & val, OTP physics);
 * ECC_READ returns the raw stored word. Unique-ID area (row 0x40,
 * offset 0x200 in the full 4KB window the SDK maps) is programmable
 * via otp_set_unique_id() for board-id guests. The modelled window
 * here is the first OTP_SIZE bytes; reads beyond return erased. */
static uint32_t otp_words[OTP_SIZE / 4];
static int otp_inited;

int otp_match(uint32_t addr) {
    uint32_t base = addr & ~0x3000u;
    return (base >= OTP_BASE && base < OTP_BASE + OTP_SIZE);
}

static void otp_ensure_init(void) {
    if (!otp_inited) {
        memset(otp_words, 0xFF, sizeof(otp_words));
        otp_inited = 1;
    }
}

uint32_t otp_read(uint32_t offset) {
    otp_ensure_init();
    offset &= 0xFFF;
    if (offset >= OTP_SIZE) return 0xFFFFFFFFu;
    return otp_words[offset / 4];
}

void otp_write(uint32_t offset, uint32_t val) {
    otp_ensure_init();
    offset &= 0xFFF;
    if (offset >= OTP_SIZE) return;
    otp_words[offset / 4] &= val;  /* OTP: bits only clear */
}

void otp_program_word(uint32_t offset, uint32_t val) {
    otp_write(offset, val);
}

void otp_set_unique_id(const uint8_t id8[8]) {
    /* Row 0x40 offset within window is beyond OTP_SIZE; store into
     * scratch test hook area used by boards: keep simple — program
     * words 0..1 (first row) when id present (documented test hook). */
    if (!id8) return;
    uint32_t lo = (uint32_t)id8[0] | id8[1] << 8 | id8[2] << 16 | id8[3] << 24;
    uint32_t hi = (uint32_t)id8[4] | id8[5] << 8 | id8[6] << 16 | id8[7] << 24;
    otp_write(0x00, lo);
    otp_write(0x04, hi);
}

void otp_reset(void) {
    memset(otp_words, 0xFF, sizeof(otp_words));
    otp_inited = 1;
}

/* HSTX: functional serializer. CTRL regs (CSR/BIT0-7/EXPAND_*) read
 * back; the 8-deep command FIFO accepts words (FULL/WOF per silicon);
 * with EN set, popped FIFO words run through the optional command
 * expander (encoded/raw shifters + TMDS encoder) and the main shifter
 * (N_SHIFTS x SHIFT rotate-refills), and the resulting serial bits are
 * logged byte-wise into an output ring observable via hstx_pop_tx().
 * BITx CLK/INV/SEL mapping and coupled mode select which lanes consume
 * the stream; the model serializes lane 0 (LSB-first bit stream) which
 * is what DVI firmware validates with a logic probe. */
static uint32_t hstx_csr = 0x10050600u; /* silicon reset value */
static uint32_t hstx_bit[8] = { 0, 0, 0, 0, 0, 0, 0, 0 };
static uint32_t hstx_expand_shift = 0;
static uint32_t hstx_expand_tmds = 0;
static uint32_t hstx_fifo[HSTX_FIFO_DEPTH];
static int hstx_fifo_count = 0;
static int hstx_fifo_wof = 0;
/* Serialized output log (bytes, LSB-first bit packing of lane 0). */
static uint8_t hstx_tx[1024];
static int hstx_tx_wr = 0, hstx_tx_rd = 0, hstx_tx_n = 0;

void hstx_init(void) {
    hstx_csr = 0x10050600u;
    memset(hstx_bit, 0, sizeof(hstx_bit));
    hstx_expand_shift = 0;
    hstx_expand_tmds = 0;
    hstx_fifo_count = 0;
    hstx_fifo_wof = 0;
    hstx_tx_wr = hstx_tx_rd = hstx_tx_n = 0;
}

/* DVI TMDS encode of one 8-bit payload (10-bit symbol, running
 * disparity kept across calls like silicon), per DVI 1.0 §3.2
 * Fig.3-5 — same algorithm as the SIO encoder in membus.c. (The
 * previous HSTX-local version inverted bit9 in every branch and
 * flipped bit8 on same-sign disparity; a Python transpile of it
 * differed from the standard encoder on 256/256 inputs at disp=0,
 * hence the replacement.) */
static int hstx_tmds_disp = 0;
static uint16_t hstx_tmds_encode(uint8_t d) {
    int n1 = __builtin_popcount(d);
    int use_xor = !(n1 > 4 || (n1 == 4 && !(d & 1u)));
    uint8_t q_m = (uint8_t)(d & 1u);
    uint8_t prev = q_m;
    for (int i = 1; i < 8; i++) {
        uint8_t bit = (uint8_t)((d >> i) & 1u);
        prev = use_xor ? (uint8_t)(prev ^ bit) : (uint8_t)(~(prev ^ bit) & 1u);
        q_m |= (uint8_t)(prev << i);
    }
    int balance = 2 * __builtin_popcount((unsigned)q_m) - 8;
    int inv = (hstx_tmds_disp == 0 || balance == 0)
                  ? !use_xor
                  : ((hstx_tmds_disp > 0 && balance > 0) ||
                     (hstx_tmds_disp < 0 && balance < 0));
    uint16_t sym = (uint16_t)((inv << 9) | (use_xor << 8) |
                              (inv ? (uint8_t)~q_m : q_m));
    hstx_tmds_disp += 2 * __builtin_popcount((unsigned)sym) - 10;
    return sym;
}

static void hstx_tx_push_byte(uint8_t b) {
    if (hstx_tx_n >= (int)sizeof(hstx_tx)) return; /* drop when full */
    hstx_tx[hstx_tx_wr] = b;
    hstx_tx_wr = (hstx_tx_wr + 1) % (int)sizeof(hstx_tx);
    hstx_tx_n++;
}

int hstx_pop_tx(void) {
    if (hstx_tx_n == 0) return 0;
    int v = hstx_tx[hstx_tx_rd];
    hstx_tx_rd = (hstx_tx_rd + 1) % (int)sizeof(hstx_tx);
    hstx_tx_n--;
    return v ? v : 1; /* 0 byte reported as 1 to distinguish empty */
}

uint32_t hstx_tx_level(void) { return (uint32_t)hstx_tx_n; }

/* Run one FIFO word through the shifter + optional expander, logging
 * lane-0 serial bytes. Called on FIFO push while EN is set. */
static void hstx_serialize_word(uint32_t word) {
    uint32_t shift = (hstx_csr >> 8) & 0x1Fu;
    uint32_t n_shifts = (hstx_csr >> 16) & 0x1Fu;
    if (n_shifts == 0) n_shifts = 32;
    int expand = (hstx_csr & HSTX_CSR_EXPAND_EN) != 0;
    uint32_t sr = word;
    uint32_t acc = 0;
    int acc_n = 0;
    for (uint32_t s = 0; s < n_shifts; s++) {
        uint32_t out;
        if (expand) {
            /* Encoded path: low 8 bits of the rotated shifter feed
             * the TMDS encoder; symbol bits stream out. */
            uint8_t payload = (uint8_t)(sr & 0xFF);
            uint16_t sym = hstx_tmds_encode(payload);
            out = sym; /* 10 bits */
            for (int b = 0; b < 10; b++) {
                acc |= ((uint32_t)((out >> b) & 1)) << acc_n++;
                if (acc_n == 8) { hstx_tx_push_byte((uint8_t)acc); acc = 0; acc_n = 0; }
            }
        } else {
            out = (sr >> 31) & 1u; /* MSB-first raw lane bit */
            acc |= out << acc_n++;
            if (acc_n == 8) { hstx_tx_push_byte((uint8_t)acc); acc = 0; acc_n = 0; }
        }
        /* Rotate right by SHIFT (SHIFT=0 with expand = byte consume). */
        uint32_t r = expand ? 8u : (shift ? shift : 32u);
        r &= 31u;
        if (r) sr = (sr >> r) | (sr << (32 - r));
    }
    if (acc_n) hstx_tx_push_byte((uint8_t)acc);
}

int hstx_match(uint32_t addr) {
    uint32_t base = addr & ~0x3000u;
    if (base >= HSTX_BASE && base < HSTX_BASE + HSTX_SIZE) return 1;
    return (base >= HSTX_FIFO_BASE && base < HSTX_FIFO_BASE + HSTX_FIFO_SIZE);
}

uint32_t hstx_read(uint32_t offset) {
    /* FIFO block reads use the high base; callers pass addr & 0xFFF so
     * distinguish by size: offsets here are within-block. The membus
     * routes 0x50600xxx here too — STAT at +0, data writes at +4. */
    offset &= 0xFFF;
    if (offset == HSTX_FIFO_STAT_OFF + 0x00 && hstx_fifo_count >= 0 &&
        offset < HSTX_SIZE) {
        /* Ambiguous +0: CTRL CSR lives at +0 and FIFO STAT at +0 of the
         * other block. Reads via the CTRL base return CSR; the FIFO
         * STAT is only reachable via the FIFO base (handled by checking
         * the caller's block in hstx_match — keep CSR here). */
    }
    if (offset == HSTX_CSR_OFF) return hstx_csr;
    if (offset >= 0x04 && offset <= 0x20 && ((offset - 0x04) % 4) == 0)
        return hstx_bit[(offset - 0x04) / 4];
    if (offset == HSTX_EXPAND_SHIFT_OFF) return hstx_expand_shift;
    if (offset == HSTX_EXPAND_TMDS_OFF) return hstx_expand_tmds;
    return 0;
}

/* FIFO-block read (STAT). Separate entry so the +0 ambiguity above
 * resolves by block base, not offset. */
uint32_t hstx_fifo_read(uint32_t offset) {
    offset &= 0xFFF;
    if (offset == HSTX_FIFO_STAT_OFF) {
        uint32_t v = (uint32_t)(hstx_fifo_count & 0xFF);
        if (hstx_fifo_count == 0) v |= HSTX_FIFO_STAT_EMPTY;
        if (hstx_fifo_count >= HSTX_FIFO_DEPTH) v |= HSTX_FIFO_STAT_FULL;
        if (hstx_fifo_wof) v |= HSTX_FIFO_STAT_WOF;
        return v;
    }
    return 0;
}

void hstx_write(uint32_t offset, uint32_t val) {
    offset &= 0xFFF;
    if (offset == HSTX_CSR_OFF) { hstx_csr = val; return; }
    if (offset >= 0x04 && offset <= 0x20 && ((offset - 0x04) % 4) == 0) {
        hstx_bit[(offset - 0x04) / 4] = val;
        return;
    }
    if (offset == HSTX_EXPAND_SHIFT_OFF) { hstx_expand_shift = val; return; }
    if (offset == HSTX_EXPAND_TMDS_OFF) { hstx_expand_tmds = val; return; }
}

/* FIFO-block write (data push / WOF clear). */
void hstx_fifo_write(uint32_t offset, uint32_t val) {
    offset &= 0xFFF;
    if (offset == HSTX_FIFO_STAT_OFF) {
        if (val & HSTX_FIFO_STAT_WOF) hstx_fifo_wof = 0;
        return;
    }
    if (offset == HSTX_FIFO_FIFO_OFF) {
        if (hstx_fifo_count >= HSTX_FIFO_DEPTH) { hstx_fifo_wof = 1; return; }
        hstx_fifo[hstx_fifo_count++] = val;
        if (hstx_csr & HSTX_CSR_EN) {
            /* Shift out immediately (functional model: no clock
             * gating — data appears in the TX log at write time). */
            hstx_fifo_count--;
            memmove(hstx_fifo, hstx_fifo + 1,
                    (size_t)hstx_fifo_count * sizeof(uint32_t));
            hstx_serialize_word(val);
        }
        return;
    }
}

/* Stub-window register models (RP2350): ACCESSCTRL, GLITCH_DETECTOR
 * (simple readback storage, as before), plus register-level
 * CoreSight models below. Sources, in decreasing authority for each
 * value: RP2350 datasheet (DS-2) §3.5 debug topology + trace FIFO
 * registers and §3.7 M33 ETM/CTI tables (reset values quoted inline);
 * Pico SDK addressmap (CORESIGHT_*_BASE) and Linux CoreSight drivers
 * (coresight-funnel.c FUNCTL/PRICLT, coresight-tpiu.c SSPSR..FFCR,
 * coresight-cti.h offsets); czietz/etm-trace-rp2350 trace.gdb for
 * RP2350-silicon-proven programming sequences (timestamp-gen
 * 0x40146000 CNTCR/CNT, funnel port bits, TPIU CSPSR=0x80000000,
 * ETM at core-private 0xE0041000). PIDR part numbers for the SoC-600
 * funnel/TPIU/timestamp/AP blocks are NOT verified against silicon
 * (datasheet defers them to the SoC-600M TRM); those read designer
 * ARM (JEDEC 0x43B) with part 0 and are flagged "UNVERIFIED" at use.
 * The ROM-table CIDR/PIDR previously returned here (0x0B0B0B0B /
 * 0x0E00C00C / 0 / 0x0D) fails the ARM valid-CIDR check
 * (assembled & ~class == 0xB105000D, OpenOCD arm_coresight.h) and is
 * replaced with spec values. */
static uint32_t stubwin_regs[3][16];

/* ---- CoreSight SoC window (0x40140000) + trace FIFO (0x50700000) -- */
#define CS_BASE        0x40140000u
#define CS_TRACE_BASE  0x50700000u
/* generic storage per 4K subwindow, offsets <0x100 */
static uint32_t cs_store[16][64];
static uint8_t cs_locked[16]; /* LAR/LSR lock state per subwindow */
/* timestamp generator state */
static uint32_t ts_cntcr;
static uint64_t ts_cnt_latch, ts_cnt_last_us;
static int ts_inited;
/* CTI instances: slot 0 = SoC CTI (0x40149000), 1..2 = per-core CTI */
typedef struct {
    uint32_t app, gate, inen[8], outen[8];
    uint32_t trigin, trigout_latched, chout, chin_it, trigout_it;
    uint32_t claimset;
    int locked;
} cti_state_t;
static cti_state_t cti_st[3];
/* trace capture FIFO (0x50700000): CTRL_STATUS + 8x32 FIFO */
static uint32_t cs_trace_ctrl = 1; /* FLUSH reset = 1 (datasheet T.96) */
static uint32_t cs_trace_fifo[8];
static int cs_trace_wr, cs_trace_rd, cs_trace_n;
/* ETM (per M33 core, 0xE0041000) + per-core CTI (0xE0042000) */
static uint32_t etm_regs[2][1024];
static uint8_t etm_locked[2];
static int cs_reset_done;
/* ETM trace encoder state (full comment at the encoder below). */
int etm_trace_active;
uint32_t etm_exc_seq;
typedef struct {
    uint32_t cc_accum;
    int need_addr;
    /* Address-compression queue (IHI0064 §6.4.12): the three most
     * recently emitted addresses (IS1 in this model; queue reset by
     * every Trace Info packet to addr=0/IS0). Only consulted for
     * branch-target address elements when TRCCONFIGR.BB=0. */
    uint32_t addr_q[3];
    uint8_t addr_q_is[3];
    uint32_t sync_bytes; /* TRCSYNCPR.PERIOD byte counter */
    int pend_atom;       /* held Atom (Atom F2 batching): -1 none, 0=N, 1=E */
} etm_enc_t;
static etm_enc_t etm_enc[2];
static int etm_on[2];
static int etm_overflow_pending;
static uint32_t etm_word;
static int etm_word_n;
/* Funnel staging (dual-core only): when both ETMs are on, generated
 * bytes are staged per core and released to the FIFO word packer by
 * etm_funnel_drain() one packet at a time (ATB-funnel-style
 * arbitration; see the encoder comment). Single-core generation
 * bypasses staging entirely and is byte-identical to the pre-funnel
 * model. */
#define ETM_STAGE_SIZE 512
static uint8_t etm_stage[2][ETM_STAGE_SIZE];
static int etm_stage_len[2];
static int etm_funnel_last; /* last core drained, -1 = none */
static int etm_funnel_hold; /* packets drained from etm_funnel_last in a row */
static int etm_out_core;    /* last core whose bytes entered the word packer */
static int etm_atom_guard;  /* !=0 while emitting a held Atom (reentrancy) */

static void cti_recompute(cti_state_t *c) {
    uint32_t chan = c->app;
    for (int n = 0; n < 8; n++)
        if ((c->trigin >> n) & 1u) chan |= c->inen[n];
    chan |= c->chin_it;
    chan &= c->gate & 0xFu;
    c->chout = chan;
    uint32_t out = c->trigout_latched | c->trigout_it;
    for (int n = 0; n < 8; n++)
        if (c->outen[n] & chan) out |= 1u << n;
    c->trigout_latched = out;
}

void coresight_init(void) {
    memset(cs_store, 0, sizeof(cs_store));
    memset(cs_locked, 0, sizeof(cs_locked));
    memset(&cti_st, 0, sizeof(cti_st));
    for (int i = 0; i < 3; i++) cti_st[i].gate = 0xFu; /* CTIGATE reset */
    cs_store[7][0] = 0x700u; /* FUNCTL HOLDTIME=7 reset (Linux funnel) */
    memset(etm_regs, 0, sizeof(etm_regs));
    memset(etm_locked, 0, sizeof(etm_locked));
    etm_regs[0][0xFA0 / 4] = etm_regs[1][0xFA0 / 4] = 0xFu; /* CLAIMSET */
    ts_cntcr = 0; ts_cnt_latch = 0; ts_cnt_last_us = timer_state.time_us;
    ts_inited = 1;
    cs_trace_ctrl = 1;
    cs_trace_wr = cs_trace_rd = cs_trace_n = 0;
    memset(cs_trace_fifo, 0, sizeof(cs_trace_fifo));
    memset(etm_enc, 0, sizeof(etm_enc));
    etm_enc[0].pend_atom = etm_enc[1].pend_atom = -1;
    etm_regs[0][0x034 / 4] = etm_regs[1][0x034 / 4] = 0x0Au; /* TRCSYNCPR reset (datasheet RO value, see etm_write) */
    etm_on[0] = etm_on[1] = 0;
    etm_trace_active = 0;
    etm_overflow_pending = 0;
    etm_word = 0;
    etm_word_n = 0;
    etm_stage_len[0] = etm_stage_len[1] = 0;
    etm_funnel_last = -1;
    etm_funnel_hold = 0;
    etm_out_core = -1;
    etm_atom_guard = 0;
    etm_exc_seq = 0;
    cs_reset_done = 1;
}
static void cs_ensure_init(void) { if (!cs_reset_done) coresight_init(); }

void coresight_trace_push_word(uint32_t w) {
    cs_ensure_init();
    if (cs_trace_ctrl & 1u) return; /* FLUSH held: drop, no overflow */
    if (cs_trace_n >= 8) { cs_trace_ctrl |= 2u; return; } /* OVERFLOW */
    cs_trace_fifo[cs_trace_wr] = w;
    cs_trace_wr = (cs_trace_wr + 1) & 7;
    cs_trace_n++;
}
uint32_t coresight_trace_fifo_level(void) {
    cs_ensure_init();
    return (uint32_t)cs_trace_n;
}

/* ========================================================================
 * ETMv4 instruction trace generation (subset)
 *
 * Packet formats follow the ARM Embedded Trace Macrocell Architecture
 * Specification ETMv4 (ARM IHI0064): A-Sync (extension packet 0x00 0x00
 * + ten 0x00 payload bytes + 0x80), Trace Info (0x01; PLCTL INFO|CYCT,
 * INFO bit0 = cycle counting enabled, CYCT = TRCCCCTLR threshold as a
 * continuation field), Long Address IS1 (0x9B; IS1 = Thumb-2, payload
 * addr[7:1], addr[15:8], addr[23:16], addr[31:24]), Atom Format 1
 * (0xF6 = N, 0xF7 = E), Exception (0x06; TYPE[4:0] in bits[5:1],
 * [E1:E0]=01 in bits[6]/[0] meaning an address indicating the
 * preferred exception return address follows, extended byte when
 * TYPE>31), Exception Return (0x07), Cycle Count Format 1 (0x0E,
 * COMMOPT=1 per TRCIDR0 0x280006E1 so no COMMIT field; COUNT is a
 * continuation field holding accumulated-minus-threshold; the U=1
 * variant of the same packet is header 0x0F with no payload),
 * Timestamp (0x02/0x03), Overflow/Discard extension packets
 * (0x00 0x05 / 0x00 0x03).
 *
 * Subset decisions (internally consistent, decodable):
 * - Address elements follow TRCCONFIGR.BB (bit3; a RW field because
 *   TRCIDR0.TRCBB=1 in the 0x280006E1 readback -- IHI0064 TRCCONFIGR:
 *   "BB, bit[3] When TRCIDR0.TRCBB == 1: 0 = disabled, 1 = enabled").
 *   BB=1 (the pre-existing tests' programming): taken targets are
 *   broadcast as Long Address packets, byte-identical to the earlier
 *   model. BB=0: a taken DIRECT branch (B/Bcond/BL/BLX-imm/CBZ/CBNZ
 *   on M33; cond/JAL on RV32) emits no address packet (the decoder
 *   derives the target from the binary -- that is what BB=0 means),
 *   and a taken INDIRECT branch (BX/MOV-PC/LDR-PC/POP-PC/... on M33;
 *   JALR/other discontinuities on RV32, see etm_observe_rv_retire_ex)
 *   emits a compressed address: Exact Match (IHI0064 §6.4.12, header
 *   0b1001000x/0b10010010 = 0x90|QE for queue entry QE of the three
 *   most recent addresses, queue reset by Trace Info) when the
 *   target matches a queue entry, else Short Address IS1 (header
 *   0x96; payload byte0 = C:A[7:1] with C=bit7, optional byte1 =
 *   A[15:8] carrying bits[15:1] over address_regs[0]) when bits
 *   above 15 match address_regs[0], else Long Address IS1 (0x9B).
 *   The initial/resume address after a sync and exception-entry/
 *   -return addresses stay Long in both modes (required address
 *   elements; the Exception packet's addr-interp field selects the
 *   following Long form in this subset). Not-taken outcomes are
 *   Atom N only, as before.
 * - Atom Format 1 per branch by default; Atom Format 2 batching
 *   (IHI0064 §6.4.13, header 0b110110xx = 0xD8|A with A0 = oldest
 *   atom, 1=E/0=N) is used only in the non-broadcast (BB=0) profile
 *   for consecutive atoms with no intervening packet: the first
 *   such atom is held pending and paired with the next. The spec
 *   defines no configuration bit for atom packet format -- the
 *   format choice is the trace unit's (formats F1-F6 are all legal
 *   encodings of the same element sequence) -- so the gate chosen
 *   here is BB itself: BB=1 streams (addresses between atoms) stay
 *   byte-identical F1, BB=0 direct-branch streams batch. A held
 *   atom is flushed as F1 before any intervening packet (address,
 *   cycle-count, timestamp, Trace Info, sync, exception, disable),
 *   so the decoded E/N sequence is unchanged. No TRCVICTLR bit is
 *   (ab)used: TRCVICTLR is the ViewInst control register, unrelated
 *   to atom encoding (ETM-M33 TRM register map).
 * - Cycle counting only when TRCCONFIGR.CCI (bit4) is set: accumulated
 *   per-instruction cycles are flushed as a Format-1 packet after a
 *   branch/exception event once the accumulator reaches the
 *   TRCCCCTLR threshold (and forcibly before the field would exceed
 *   3 continuation bytes). After a FIFO overflow the resync emits a
 *   Cycle Count Format 1 packet with U=1 (header 0x0F, COUNT field
 *   absent; IHI0064 §6.4 Cycle Count Format 1: U bit is header[1],
 *   COMMOPT=1 means no COMMIT section, so the packet is one byte)
 *   before the accumulator restarts, and a WFI fast-forward wake
 *   emits the same U=1 packet (the cycle counter stops in WFI).
 * - A-Sync + Trace Info at enable, on disable a Discard packet, and
 *   at the next observation after a FIFO overflow/FLUSH drop (once
 *   the FIFO has room again) an Overflow (0x00 0x05) + Discard
 *   (0x00 0x03) extension pair then A-Sync + Trace Info. The
 *   conditional-flush (F) element the brief asks about IS spec'd
 *   on this path, but as an element implied by decoding the
 *   extension packets, not as extra wire bytes: IHI0064
 *   OverflowPacket() = "emit(overflow_element());
 *   emit(discard_element()); emit(conditional_flush_element())"
 *   and DiscardPacket() = "emit(discard_element());
 *   emit(conditional_flush_element())", so the 00 05 / 00 03 pair
 *   already encodes Overflow+Discard+F; there is no separate 0x43
 *   Conditional Flush packet on the wire for this (and the ETM-M33
 *   TRM §1.2.3.5 states conditional tracing packets are not
 *   supported by this macrocell at all). The separate Discard
 *   extension after Overflow is retained from the earlier model
 *   (harmless duplicate Discard+F decode) to keep the stream
 *   byte-identical for existing decoders.
 * - Periodic synchronisation (TRCSYNCPR, IHI0064 §7.3.73: PERIOD
 *   bits[4:0], 0 = disabled, 8..20 = sync request after 2^PERIOD
 *   bytes of trace, other values reserved): generated bytes per
 *   core are counted since the last sync; at an observe/exception
 *   packet boundary past the threshold a periodic sync (A-Sync +
 *   Trace Info, preceded by FSYNC+TraceID when the formatter is
 *   on) is emitted and the counter restarts. Like the overflow
 *   resync, a periodic sync restarts the cycle-count accumulator
 *   and reports the discarded remainder as a U=1 packet (documented
 *   model choice: the remainder below threshold is not carried
 *   across a TraceInfo). RP2350 silicon value: the datasheet tables
 *   TRCSYNCPR as RO 0x0A (1024 bytes); this model resets to 0x0A
 *   but accepts writes of spec-valid encodings (0, 8..20) --
 *   documented deviation, IHI0064 permits RW PERIOD when
 *   TRCIDR3.SYNCPR=0 -- so the period is programmable in tests.
 *   Reserved encodings (1..7, 21..31) are ignored on write
 *   (previous PERIOD retained; stricter than the spec's
 *   CONSTRAINED UNPREDICTABLE options for reserved PERIOD).
 * - Trace Info re-emission: IHI0064 requires TRCCONFIGR/TRCCCCTLR be
 *   programmed while the trace unit is disabled. This model instead
 *   re-emits a Trace Info packet when TRCCONFIGR changes, or
 *   TRCCCCTLR changes while CCI is set, with TRCPRGCTLR.EN=1 already
 *   set -- a documented deviation so a decoder's threshold/CC-enable
 *   state tracks the new values mid-stream.
 * - Funnel/TPIU: when only one core traces, packets go directly to
 *   the trace FIFO (bytes packed little-endian into 32-bit words;
 *   partial word at disable/resync zero-padded) -- byte-identical
 *   to the earlier model. When BOTH cores trace, generated bytes
 *   are staged per core and released by etm_funnel_drain() one
 *   whole packet at a time under ATB-funnel arbitration
 *   (CoreSight SoC funnel TRM, Arbitration: round-robin between
 *   equal-priority ports, fixed priority by FUNCTL/PRICLT
 *   otherwise -- PRICLT level 0 highest, hold time = FUNCTL
 *   HOLDTIME+1 transactions; here a transaction is one ETM packet,
 *   per the brief's packet-boundary rule rather than ATB words).
 *   Port enables are honoured only when FUNCTL.EnS is programmed
 *   nonzero (the model's reset FUNCTL=0x700 has no enables set and
 *   the historical stub ignored the funnel, so zero keeps the
 *   both-ports-enabled behaviour existing streams assume). This
 *   emulator generates the two sources sequentially, so a source
 *   that has data pending while the other is generated is drained
 *   round-robin packet-by-packet; a source generated while the
 *   other queue is empty is not artificially delayed (what
 *   hardware would do with no competing ATVALID). When the
 *   formatter is on, a source switch inserts that source's
 *   TraceID word (word-aligned, zero-padded flush first) so a
 *   decoder can demultiplex -- software must program distinct
 *   TRCTRACEIDR values per core for this to distinguish sources.
 *   Formatter subset (only when TPIU FFCR.EnFmt=1): at each A-Sync
 *   boundary a 32-bit-aligned FSYNC word (0x7FFFFFFF, bytes
 *   FF FF FF 7F) is inserted before the A-Sync, at an overflow
 *   resync an HSYNC word (0x7FFF7FFF, two halfword syncs 0x7FFF =
 *   bytes FF 7F) precedes the resync, and after the FSYNC a Trace ID
 *   word ((TRCTRACEIDR<<1)|1 in the low byte, zero above) is
 *   inserted when TRCTRACEIDR is programmed nonzero. These are the
 *   IHI0029 (CoreSight Architecture, Trace Formatter) sync patterns
 *   as recognised by the OpenCSD deformatter
 *   (FSYNC_PATTERN 0x7FFFFFFF, HSYNC_PATTERN 0x7FFF), but emitted as
 *   aligned marker words in the unframed packet stream. Alignment
 *   note: IHI0029 D4.2.2 requires only that "Frame synchronization
 *   packets and frame data are always multiples of 32-bits" (they
 *   "do not always start on a 32-bit boundary" once halfword syncs
 *   occur) -- there is no 64-bit alignment mandate in D4, so the
 *   flush-to-32-bit-word alignment used here is the spec'd
 *   granularity for this 32-bit-word FIFO model. NOT implemented,
 *   with reasons: (a) the full 16-byte formatter framing of
 *   IHI0029 D4.2 (7 data bytes + 8 mixed ID/data bytes + 1 aux
 *   byte per frame) -- the FIFO here is the RP2350 trace-FIFO
 *   register capture (0x50700000), whose established contract
 *   (etm/etm2 tests) is the unframed packet stream with aligned
 *   marker words; reframing every byte would break that contract
 *   and is a sink-side (TPIU pin) transform, not a FIFO transform;
 *   (b) CSPSR width repacking -- TPIU_CSPSR.CWIDTH[m] selects a
 *   parallel trace-port width of m+1 wires (1/2/4/... bit symbols
 *   with control), which has no meaning for a 32-bit-word FIFO
 *   capture with no pins to serialise onto; the register remains
 *   storage/readback in the TPIU window; (c) TPIU FSCR frame-count
 *   periodic FSYNC -- with no 16-byte frames there is nothing to
 *   count; periodic FSYNC here rides the TRCSYNCPR periodic
 *   A-Sync above, which is the ETM-side periodic mechanism.
 * - Timestamps: emitted when TRCCONFIGR.TS (bit11) is set,
 *   TRCTSCTLR.EVENT (TYPE bit7 / SEL bits[4:0]) is programmed
 *   nonzero, and the SoC timestamp generator is enabled (CNTCR
 *   bit0 at 0x40146000). Format is IHI0064 §6.4 Timestamp packet,
 *   header 0x02 (N=0) / 0x03 (N=1, cycle-count bytes present;
 *   note 0x10-0x1F is Cycle Count Format 3, not timestamp), TS in
 *   7-bit continuation groups (9th group is the full TS[63:56]
 *   byte), emitted up to the highest set bit -- a decoder replaces
 *   the low bits received and keeps the rest, resetting to zero at
 *   Trace Info. COUNT (only with CCI) is the raw accumulated cycle
 *   count, not threshold-offset and not subtracted from the
 *   cumulative total (IHI0064 note). Emission points in this
 *   subset: after the Trace Info at enable/resync, and after an
 *   exception-entry / exception-return packet. Resource-selector
 *   programming (TRCRSCTLR) behind TRCTSCTLR.EVENT is not modelled;
 *   any nonzero EVENT field counts as enabled.
 * - Stall-on-FIFO-full: when TRCSTALLCTLR.ISTALL (bit8) is set the
 *   retirement hooks are gated by etm_should_stall() before the
 *   next instruction executes (cpu_step top, rv_cpu_step wrapper),
 *   so the core stops retiring instead of overflowing the FIFO and
 *   resumes when the host/another master drains it. LEVEL
 *   (bits[3:2]) maps to a reserve of 3+LEVEL FIFO words (spec
 *   leaves the thresholds implementation-defined; higher LEVEL is
 *   more invasive/earlier). A single observation can still burst
 *   past the reserve (e.g. an exception packet sequence); that
 *   residual overflow takes the normal resync path.
 * - RV32 cores are traced through etm_observe_rv_retire() (see
 *   devtools.h); rv_trap_enter maps a RISC-V trap to an Exception
 *   packet with TYPE = exception code, or 16+code for interrupts
 *   (bit31 of mcause set), and rv_trap_return (MRET) to an
 *   Exception Return packet. RISC-V has no exception-return atom
 *   equivalence and no Thumb IS1; the Long Address IS1 encoding is
 *   reused for RV addresses (2-byte aligned, bit0 always 0).
 * - Not traced / not implemented: JIT blocks (disabled while ETM
 *   is active, see cpu.c), IT-block-internal branches
 *   (unpredictable on M33), data trace, context/context-ID
 *   packets, event packets, Q packets, conditional-instruction
 *   packets (incl. standalone Conditional Flush 0x43 -- see the
 *   overflow note above; ETM-M33 TRM §1.2.3.5 lists conditional
 *   tracing packets as unsupported), speculation/Cancel/Commit
 *   packets (TRCIDR8.MAXSPEC reads 0 in this model, in-order
 *   commit), Atom Formats 3-6 (F2 pairing only, BB=0 profile),
 *   Short/Exact compression for exception-entry/return and
 *   sync-resume addresses (always Long, see above), IS0/64-bit
 *   address forms (this model is IS1/32-bit only), and the full
 *   16-byte formatter framing / CSPSR repacking (see funnel note).
 * ======================================================================== */
#define ETM_CC_FIELD_MAX 0x1FFFFFu /* 3 continuation bytes (Format 1) */

static int etm_cci(int core) {
    return (etm_regs[core][0x010 / 4] >> 4) & 1u;
}
static uint32_t etm_cc_threshold(int core) {
    return etm_regs[core][0x038 / 4] & 0xFFFu;
}

static int etm_bb(int core) {
    return (etm_regs[core][0x010 / 4] >> 3) & 1u; /* CONFIGR.BB */
}
static int etm_staging_active(void) {
    return etm_on[0] && etm_on[1];
}

/* Low-level output: pack one generated byte into the 32-bit FIFO
 * word stream (the pre-funnel direct path). */
static void etm_out_byte(int core, uint8_t b) {
    if (core < 0 || core > 1) core = 0;
    etm_out_core = core;
    if (etm_overflow_pending) return;
    etm_word |= (uint32_t)b << (8 * etm_word_n);
    etm_word_n++;
    if (etm_word_n == 4) {
        uint32_t w = etm_word;
        etm_word = 0;
        etm_word_n = 0;
        if ((cs_trace_ctrl & 1u) || cs_trace_n >= 8) {
            if (!(cs_trace_ctrl & 1u)) cs_trace_ctrl |= 2u;
            etm_overflow_pending = 1;
            return;
        }
        coresight_trace_push_word(w);
    }
}
static void etm_out_flush(void) {
    if (!etm_word_n) return;
    uint32_t w = etm_word;
    etm_word = 0;
    etm_word_n = 0;
    if ((cs_trace_ctrl & 1u) || cs_trace_n >= 8) {
        if (!(cs_trace_ctrl & 1u)) cs_trace_ctrl |= 2u;
        etm_overflow_pending = 1;
        return;
    }
    coresight_trace_push_word(w);
}

static void etm_put_byte(int core, uint8_t b);
static void etm_flush_pending_atom(int core) {
    int a = etm_enc[core].pend_atom;
    if (a < 0) return;
    etm_enc[core].pend_atom = -1;
    etm_atom_guard = 1;
    etm_put_byte(core, a ? 0xF7u : 0xF6u); /* Atom F1 */
    etm_atom_guard = 0;
}

/* Generation entry point: count the byte for TRCSYNCPR, flush any
 * held (batched) atom first so it stays ahead of this packet, then
 * stage (dual-core) or emit directly (single-core). */
static void etm_put_byte(int core, uint8_t b) {
    if (core < 0 || core > 1) core = 0;
    if (!etm_atom_guard && etm_enc[core].pend_atom >= 0)
        etm_flush_pending_atom(core);
    etm_enc[core].sync_bytes++;
    if (etm_staging_active()) {
        if (etm_stage_len[core] >= ETM_STAGE_SIZE) {
            etm_overflow_pending = 1; /* staged residue dropped at drain */
            return;
        }
        etm_stage[core][etm_stage_len[core]++] = b;
        return;
    }
    if (etm_overflow_pending) return;
    etm_out_byte(core, b);
}

/* Generation-time word flush: meaningful only on the direct path;
 * in staging mode alignment is handled by the drain. */
static void etm_flush_word(void) {
    if (etm_staging_active()) return;
    etm_out_flush();
}

static void etm_put_cont(int core, uint32_t v) {
    for (;;) {
        uint8_t b = (uint8_t)(v & 0x7Fu);
        v >>= 7;
        if (v) b |= 0x80u;
        etm_put_byte(core, b);
        if (!v) break;
    }
}

/* ---- funnel drain (staged packets -> FIFO word packer) ----------- */
static int etm_ts_enabled(int core);
static int etm_fmt_enabled(void);
static void etm_emit_timestamp(int core);
static void etm_emit_cc_unknown(int core);
static void etm_emit_fmt_word(int core, uint32_t w);

static uint32_t etm_stage_le32(const uint8_t *b) {
    return (uint32_t)b[0] | ((uint32_t)b[1] << 8) |
           ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
}
static int etm_stage_is_fmt_word(const uint8_t *b, int n) {
    if (n < 4) return 0;
    uint32_t w = etm_stage_le32(b);
    if (w == 0x7FFFFFFFu || w == 0x7FFF7FFFu) return 1;
    /* TraceID word: ((id<<1)|1) in the low byte, zero above; only
     * emitted immediately before an A-Sync in the sync sequence. */
    if ((w & ~0xFFu) == 0 && (w & 1u) && ((w >> 1) & 0x7Fu) &&
        ((w >> 1) & 0x7Fu) < 0x7Fu && n >= 5 && b[4] == 0x00u)
        return 1;
    return 0;
}
static int etm_stage_cont_len(const uint8_t *b, int n) {
    int len = 0;
    while (len < n) {
        uint8_t c = b[len++];
        if (!(c & 0x80u)) break;
    }
    return len;
}
/* Length of the first staged packet (model-generated subset only --
 * staged bytes are produced solely by the emitters in this file). */
static int etm_stage_pkt_len(const uint8_t *b, int n) {
    if (n <= 0) return 0;
    if (etm_stage_is_fmt_word(b, n)) return 4;
    uint8_t h = b[0];
    if (h == 0x00u) { /* A-Sync (12) or Discard/Overflow extension (2) */
        if (n >= 12) {
            int z = 0;
            while (z < 11 && b[z] == 0x00u) z++;
            if (z == 11 && b[11] == 0x80u) return 12;
        }
        return 2;
    }
    if (h == 0x01u) { /* Trace Info */
        if (n < 2) return n;
        int len = 2;
        uint8_t plctl = b[1];
        for (int bit = 0; bit < 3; bit++)
            if (plctl & (1u << bit))
                len += etm_stage_cont_len(b + len, n - len);
        if (plctl & 0x08u)
            len += etm_stage_cont_len(b + len, n - len);
        return len <= n ? len : n;
    }
    if (h == 0x02u || h == 0x03u) { /* Timestamp */
        int len = 1;
        for (int g = 0; g < 9 && len < n; g++) {
            uint8_t c = b[len++];
            if (g == 8) break;
            if (!(c & 0x80u)) break;
        }
        if ((h & 1u) && len < n)
            len += etm_stage_cont_len(b + len, n - len);
        return len <= n ? len : n;
    }
    if (h == 0x06u) /* Exception: extended byte when byte1 bit7 set */
        return (n > 1 && (b[1] & 0x80u)) ? 3 : 2;
    if (h == 0x0Eu) /* Cycle Count F1 with COUNT */
        return 1 + etm_stage_cont_len(b + 1, n - 1);
    if (h == 0x96u) /* Short Address IS1: C bit = byte1 bit7 */
        return (n > 1 && (b[1] & 0x80u)) ? 3 : 2;
    if (h == 0x9Bu) return 5;               /* Long Address IS1 */
    if ((h & ~0x03u) == 0xD8u) return 1;    /* Atom Format 2 */
    return 1; /* Atom F1, CC U=1, Exact Match, ExReturn, CondFlush */
}

static int etm_funnel_pick(int cand0, int cand1) {
    uint32_t functl = cs_store[7][0];
    uint32_t ens = functl & 0xFFu;
    if (ens) { /* honour programmed port enables (see encoder note) */
        cand0 = cand0 && (ens & 1u);
        cand1 = cand1 && (ens & 2u);
    }
    if (!cand0 && !cand1) return -1;
    if (cand0 && !cand1) return 0;
    if (cand1 && !cand0) return 1;
    uint32_t pri0 = cs_store[7][1] & 7u;         /* PRICLT port0 */
    uint32_t pri1 = (cs_store[7][1] >> 3) & 7u;  /* PRICLT port1 */
    int last = etm_funnel_last;
    if (last == 0 || last == 1) {
        uint32_t lp = last == 0 ? pri0 : pri1;
        uint32_t op = last == 0 ? pri1 : pri0;
        int hold_limit = (int)((functl >> 8) & 0xFu) + 1;
        if (lp < op) return last;                       /* higher priority stays */
        if (lp == op && etm_funnel_hold < hold_limit) return last;
        if (pri0 != pri1) return pri0 < pri1 ? 0 : 1;   /* fixed priority */
        return 1 - last;                                /* round-robin */
    }
    if (pri0 != pri1) return pri0 < pri1 ? 0 : 1;
    return 0;
}

static void etm_funnel_drain(void) {
    while ((etm_stage_len[0] > 0 || etm_stage_len[1] > 0)) {
        int pick = etm_funnel_pick(etm_stage_len[0] > 0, etm_stage_len[1] > 0);
        if (pick < 0) break; /* all staged ports funnel-disabled: hold */
        int len = etm_stage_pkt_len(etm_stage[pick], etm_stage_len[pick]);
        if (len <= 0) len = 1;
        if (len > etm_stage_len[pick]) len = etm_stage_len[pick];
        int is_fmt = etm_stage_is_fmt_word(etm_stage[pick], len);
        if (is_fmt) {
            etm_out_flush(); /* word-align the marker word */
        } else if (etm_out_core >= 0 && etm_out_core != pick &&
                   etm_fmt_enabled()) {
            uint32_t tid = etm_regs[pick][0x040 / 4] & 0x7Fu;
            if (tid) { /* TraceID word on source switch (demux) */
                uint32_t w = (tid << 1) | 1u;
                etm_out_flush();
                etm_out_byte(pick, (uint8_t)(w & 0xFFu));
                etm_out_byte(pick, (uint8_t)((w >> 8) & 0xFFu));
                etm_out_byte(pick, (uint8_t)((w >> 16) & 0xFFu));
                etm_out_byte(pick, (uint8_t)((w >> 24) & 0xFFu));
                etm_out_flush();
                if (etm_overflow_pending) break;
            }
        }
        for (int i = 0; i < len; i++)
            etm_out_byte(pick, etm_stage[pick][i]);
        if (is_fmt) etm_out_flush();
        memmove(etm_stage[pick], etm_stage[pick] + len,
                (size_t)(etm_stage_len[pick] - len));
        etm_stage_len[pick] -= len;
        if (pick != etm_funnel_last) etm_funnel_hold = 0;
        etm_funnel_last = pick;
        etm_funnel_hold++;
        if (etm_overflow_pending) break;
    }
    if (etm_overflow_pending) {
        /* FIFO could not take the staged bytes: drop them, exactly
         * as the direct path drops bytes while overflow is pending.
         * The next observe resyncs (etm_maybe_resync). */
        etm_stage_len[0] = etm_stage_len[1] = 0;
    }
}

static void etm_emit_async_ex(int core, int flush_first) {
    if (flush_first)
        etm_flush_word(); /* zero-pad any partial word from the old stream */
    etm_overflow_pending = 0;
    for (int i = 0; i < 11; i++) etm_put_byte(core, 0x00);
    etm_put_byte(core, 0x80);
}

static void etm_emit_trace_info(int core) {
    etm_flush_pending_atom(core);
    int cci = etm_cci(core);
    etm_put_byte(core, 0x01);
    etm_put_byte(core, cci ? 0x09u : 0x01u); /* PLCTL: INFO | (CYCT if CCI) */
    etm_put_byte(core, cci ? 0x01u : 0x00u); /* INFO[0] = cycle count enabled */
    if (cci) etm_put_cont(core, etm_cc_threshold(core));
    /* Trace Info resets the address-compression queue (IHI0064
     * §6.4.12: all entries addr=0, IS=IS0). */
    etm_enc[core].addr_q[0] = etm_enc[core].addr_q[1] = etm_enc[core].addr_q[2] = 0;
    etm_enc[core].addr_q_is[0] = etm_enc[core].addr_q_is[1] =
        etm_enc[core].addr_q_is[2] = 0;
}

static void etm_sync_stream_ex2(int core, int from_overflow, int periodic) {
    etm_flush_pending_atom(core);
    int fmt = etm_fmt_enabled();
    if (from_overflow) {
        etm_flush_word();
        etm_overflow_pending = 0; /* allow the resync sequence through */
        if (fmt) etm_emit_fmt_word(core, 0x7FFF7FFFu); /* HSYNC halfwords */
        etm_put_byte(core, 0x00u);
        etm_put_byte(core, 0x05u); /* Overflow extension */
        etm_put_byte(core, 0x00u);
        etm_put_byte(core, 0x03u); /* Discard extension */
    }
    if (fmt) {
        etm_emit_fmt_word(core, 0x7FFFFFFFu); /* FSYNC at A-Sync boundary */
        uint32_t traceid = etm_regs[core][0x040 / 4] & 0x7Fu; /* TRCTRACEIDR */
        if (traceid)
            etm_emit_fmt_word(core, (traceid << 1) | 1u);
    }
    /* Periodic syncs do not zero-pad before the A-Sync (the pattern
     * self-synchronises; pad zeros would alias extension headers).
     * Enable/overflow syncs keep the historical flush. */
    etm_emit_async_ex(core, !periodic);
    etm_emit_trace_info(core);
    etm_enc[core].need_addr = 1;
    /* Every sync sequence (enable/overflow/periodic) restarts the
     * cycle-count accumulator; overflow and periodic syncs report
     * the discarded remainder as U=1 unknown (the enable case has
     * no remainder). This keeps a periodic sync's tail decodable
     * exactly like an overflow resync tail. */
    etm_enc[core].cc_accum = 0;
    etm_enc[core].sync_bytes = 0;
    if ((from_overflow || periodic) && etm_cci(core)) etm_emit_cc_unknown(core);
    if (etm_ts_enabled(core)) etm_emit_timestamp(core);
}
static void etm_sync_stream_ex(int core, int from_overflow) {
    etm_sync_stream_ex2(core, from_overflow, 0);
}
static void etm_sync_stream(int core) { etm_sync_stream_ex(core, 0); }

/* TRCSYNCPR periodic synchronisation request (packet boundary). */
static void etm_periodic_maybe(int core) {
    if (core < 0 || core > 1 || !etm_on[core]) return;
    uint32_t p = etm_regs[core][0x034 / 4] & 0x1Fu; /* PERIOD */
    if (p < 8u || p > 20u) return; /* 0 and reserved: disabled */
    if (etm_enc[core].sync_bytes < (1u << p)) return;
    etm_sync_stream_ex2(core, 0, 1);
}

static void etm_maybe_resync(int core) {
    if (!etm_overflow_pending || !etm_on[core]) return;
    if (cs_trace_ctrl & 1u) return; /* FLUSH held: nowhere to resync into */
    if (cs_trace_n > 2) return;     /* need room for A-sync+TraceInfo+Addr */
    etm_sync_stream_ex(core, 1);
}

static void etm_addrq_push(int core, uint32_t addr) {
    etm_enc_t *e = &etm_enc[core];
    e->addr_q[2] = e->addr_q[1];
    e->addr_q_is[2] = e->addr_q_is[1];
    e->addr_q[1] = e->addr_q[0];
    e->addr_q_is[1] = e->addr_q_is[0];
    e->addr_q[0] = addr & ~1u;
    e->addr_q_is[0] = 1; /* IS1 */
}

static void etm_emit_long_addr(int core, uint32_t addr) {
    uint32_t a = addr & ~1u;
    etm_flush_pending_atom(core);
    etm_put_byte(core, 0x9Bu); /* Long Address, 32-bit, IS1 (Thumb) */
    etm_put_byte(core, (uint8_t)((a >> 1) & 0x7Fu));
    etm_put_byte(core, (uint8_t)((a >> 8) & 0xFFu));
    etm_put_byte(core, (uint8_t)((a >> 16) & 0xFFu));
    etm_put_byte(core, (uint8_t)((a >> 24) & 0xFFu));
    etm_enc[core].need_addr = 0;
    etm_addrq_push(core, a);
}

/* BB=0 compressed target address: Exact Match, else Short IS1 when
 * bits above 15 match address_regs[0], else Long IS1 (IHI0064
 * §6.4.12). The caller has already established this target needs an
 * address element (indirect branch); direct taken branches in BB=0
 * emit none. */
static void etm_emit_addr_compressed(int core, uint32_t addr) {
    uint32_t a = addr & ~1u;
    etm_flush_pending_atom(core);
    for (int qe = 0; qe < 3; qe++) {
        if (etm_enc[core].addr_q_is[qe] == 1 &&
            etm_enc[core].addr_q[qe] == a) {
            etm_put_byte(core, (uint8_t)(0x90u | (uint32_t)qe)); /* Exact */
            etm_enc[core].need_addr = 0;
            etm_addrq_push(core, a);
            return;
        }
    }
    uint32_t q0 = etm_enc[core].addr_q[0];
    if ((a & ~0xFFFFu) == (q0 & ~0xFFFFu)) {
        etm_put_byte(core, 0x96u); /* Short Address IS1 */
        if ((a & 0xFF00u) == (q0 & 0xFF00u)) {
            etm_put_byte(core, (uint8_t)((a >> 1) & 0x7Fu)); /* C=0 */
        } else {
            etm_put_byte(core, (uint8_t)(((a >> 1) & 0x7Fu) | 0x80u)); /* C=1 */
            etm_put_byte(core, (uint8_t)((a >> 8) & 0xFFu));
        }
        etm_enc[core].need_addr = 0;
        etm_addrq_push(core, a);
        return;
    }
    etm_emit_long_addr(core, a);
}

/* Taken-branch target address element: Long broadcast in BB=1,
 * compressed in BB=0. */
static void etm_emit_branch_addr(int core, uint32_t addr) {
    if (etm_bb(core))
        etm_emit_long_addr(core, addr);
    else
        etm_emit_addr_compressed(core, addr);
}

/* Atom element. batchable=1: hold/paired as Atom F2 when BB=0
 * (see encoder comment); flushes any held atom first otherwise. */
static void etm_emit_atom_ex(int core, int is_e, int batchable) {
    if (batchable && !etm_bb(core)) {
        if (etm_enc[core].pend_atom < 0) {
            etm_enc[core].pend_atom = is_e;
            return;
        }
        int first = etm_enc[core].pend_atom;
        etm_enc[core].pend_atom = -1;
        etm_atom_guard = 1;
        etm_put_byte(core, (uint8_t)(0xD8u /* Atom F2: 0b110110xx */
                                     | (uint32_t)first
                                     | ((uint32_t)is_e << 1)));
        etm_atom_guard = 0;
        return;
    }
    etm_flush_pending_atom(core);
    etm_put_byte(core, is_e ? 0xF7u : 0xF6u); /* Atom Format 1 */
}

static void etm_emit_cc(int core) {
    etm_flush_pending_atom(core);
    uint32_t thresh = etm_cc_threshold(core);
    uint32_t field = etm_enc[core].cc_accum - thresh;
    etm_put_byte(core, 0x0Eu); /* Cycle Count Format 1, COUNT present */
    etm_put_cont(core, field > ETM_CC_FIELD_MAX ? ETM_CC_FIELD_MAX : field);
    etm_enc[core].cc_accum = 0;
}

static void etm_cc_maybe_flush(int core) {
    if (!etm_cci(core) || !etm_enc[core].cc_accum) return;
    if (etm_enc[core].cc_accum >= etm_cc_threshold(core))
        etm_emit_cc(core);
}

/* ---- formatter subset, timestamps, unknown cycle count ------------- */
static uint64_t ts_now(void); /* defined with the TSGEN model below */

static int etm_ts_enabled(int core) {
    if (!((etm_regs[core][0x010 / 4] >> 11) & 1u)) return 0; /* CONFIGR.TS */
    if (!(etm_regs[core][0x030 / 4] & 0x9Fu)) return 0; /* TSCTLR EVENT */
    return (ts_cntcr & 1u) != 0;                      /* TSGEN CNTCR.EN */
}
static int etm_fmt_enabled(void) {
    return (cs_store[8][0x304 / 4] & 1u) != 0; /* TPIU FFCR.EnFmt */
}

/* Emit one 32-bit-aligned formatter marker word (FSYNC/HSYNC/TraceID
 * subset; see the encoder comment). Zero-pads any partial word first
 * exactly like etm_emit_async_ex() does at a resync. */
static void etm_emit_fmt_word(int core, uint32_t w) {
    etm_flush_word();
    etm_put_byte(core, (uint8_t)(w & 0xFFu));
    etm_put_byte(core, (uint8_t)((w >> 8) & 0xFFu));
    etm_put_byte(core, (uint8_t)((w >> 16) & 0xFFu));
    etm_put_byte(core, (uint8_t)((w >> 24) & 0xFFu));
    etm_flush_word();
}

/* Timestamp packet (IHI0064 §6.4): header 0x02|N, N=1 when cycle
 * counting is on (COUNT section follows the TS section). */
static void etm_emit_timestamp(int core) {
    etm_flush_pending_atom(core);
    uint64_t ts = ts_now();
    int cci = etm_cci(core);
    etm_put_byte(core, cci ? 0x03u : 0x02u);
    for (int shift = 0;; shift += 7) {
        if (shift == 56) { /* 9th group: full TS[63:56] byte, no C bit */
            etm_put_byte(core, (uint8_t)((ts >> 56) & 0xFFu));
            break;
        }
        uint8_t b = (uint8_t)((ts >> shift) & 0x7Fu);
        if ((ts >> (shift + 7)) != 0) {
            etm_put_byte(core, (uint8_t)(b | 0x80u));
        } else {
            etm_put_byte(core, b);
            break;
        }
    }
    if (cci) /* COUNT: raw accumulator, not threshold-offset, and the
              * cumulative total is untouched (IHI0064 note) */
        etm_put_cont(core, etm_enc[core].cc_accum);
}

/* Cycle Count Format 1 with U=1 (unknown): single byte 0x0F because
 * COMMOPT=1 (no COMMIT section) and U=1 (no COUNT section). */
static void etm_emit_cc_unknown(int core) {
    etm_flush_pending_atom(core);
    etm_put_byte(core, 0x0Fu);
}

int etm_core_enabled(int core) {
    if (core < 0 || core > 1) return 0;
    return etm_on[core];
}

int etm_should_stall(int core) {
    if (core < 0 || core > 1 || !etm_on[core]) return 0;
    uint32_t sc = etm_regs[core][0x02C / 4]; /* TRCSTALLCTLR */
    if (!(sc & 0x100u)) return 0;            /* ISTALL */
    int level = (int)((sc >> 2) & 3u);
    int eff = cs_trace_n + (etm_word_n ? 1 : 0);
    int thresh = 5 - level; /* reserve 3+LEVEL words of the 8-word FIFO */
    if (thresh < 2) thresh = 2;
    return eff >= thresh;
}

void etm_observe_idle_wake(int core) {
    if (core < 0 || core > 1 || !etm_on[core]) return;
    etm_maybe_resync(core);
    etm_cc_maybe_flush(core);
    if (etm_cci(core)) etm_emit_cc_unknown(core);
    etm_enc[core].cc_accum = 0;
    if (etm_ts_enabled(core)) etm_emit_timestamp(core);
    /* no word flush: keep packing (a pad zero would alias an
     * extension packet header for a following Discard/A-Sync) */
    etm_funnel_drain();
}

/* 0 = other, 1 = conditional branch */
static int etm_classify(uint16_t up, uint16_t lo, int is32) {
    if (!is32) {
        if ((up & 0xF000u) == 0xD000u && ((up >> 8) & 0xFu) < 14u) return 1;
        if ((up & 0xF500u) == 0xB100u) return 1; /* CBZ/CBNZ */
        return 0;
    }
    if ((up & 0xF800u) == 0xF000u && (lo & 0xD000u) == 0x8000u &&
        ((lo >> 12) & 1u) == 0 && ((up >> 6) & 0xFu) < 14u)
        return 1; /* Bcond T3 (T4 B/BL/BLX have bit12 = 1) */
    return 0;
}

/* Direct (target derivable from the encoding alone) vs indirect
 * taken discontinuity, for the BB=0 profile. Conservative: anything
 * not recognised here is treated as indirect (address emitted). */
static int etm_is_direct_branch(uint16_t up, uint16_t lo, int is32) {
    if (!is32) {
        if ((up & 0xF000u) == 0xD000u && ((up >> 8) & 0xFu) < 14u)
            return 1; /* Bcond */
        if ((up & 0xF500u) == 0xB100u) return 1; /* CBZ/CBNZ */
        if ((up & 0xF800u) == 0xE000u) return 1; /* B (unconditional) */
        return 0;
    }
    if ((up & 0xF800u) == 0xF000u &&
        ((lo & 0xC000u) == 0x8000u || (lo & 0xC000u) == 0xC000u))
        return 1; /* Bcond.W / B.W / BL / BLX-immediate (hw1 11110) */
    return 0;
}

void etm_observe_retire(int core, uint32_t pc, uint32_t next_pc,
                        uint32_t cycles, uint16_t instr, int is32,
                        uint16_t instr2, int predicated_off) {
    if (core < 0 || core > 1 || !etm_on[core]) return;
    etm_maybe_resync(core);
    etm_enc[core].cc_accum += cycles;
    if (etm_enc[core].need_addr)
        etm_emit_long_addr(core, pc);
    if (etm_cci(core) &&
        etm_enc[core].cc_accum >= etm_cc_threshold(core) &&
        etm_enc[core].cc_accum - etm_cc_threshold(core) > ETM_CC_FIELD_MAX)
        etm_emit_cc(core);
    if (predicated_off) {
        etm_periodic_maybe(core);
        etm_funnel_drain();
        return;
    }
    uint32_t seq = pc + (is32 ? 4u : 2u);
    int taken_discont = (next_pc != seq && next_pc != pc);
    int bb = etm_bb(core);
    if (etm_classify(instr, instr2, is32)) {
        if (taken_discont) {
            if (bb) etm_emit_long_addr(core, next_pc); /* broadcast */
            /* BB=0 direct taken: no address packet (decoder-side) */
            etm_emit_atom_ex(core, 1, 1);
        } else if (next_pc == seq) {
            etm_emit_atom_ex(core, 0, 1);
        } else {
            etm_periodic_maybe(core);
            etm_funnel_drain();
            return; /* stalled/repeated: not retired */
        }
    } else if (taken_discont) {
        /* Unconditional direct/indirect branch, load/pop/mov to PC,
         * BL/BLX/BX and function returns all land here. */
        int direct = etm_is_direct_branch(instr, instr2, is32);
        if (bb || !direct)
            etm_emit_branch_addr(core, next_pc);
        etm_emit_atom_ex(core, 1, direct && !bb);
    } else {
        etm_periodic_maybe(core);
        etm_funnel_drain();
        return;
    }
    etm_cc_maybe_flush(core);
    etm_periodic_maybe(core);
    etm_funnel_drain();
}

/* RV32 retirement (rv_cpu.c wrapper): same packet subset as the M33
 * path, with the branch class supplied by the caller (RISC-V has no
 * Thumb encoding to classify from here). Addresses reuse the IS1
 * Long Address encoding; RV PCs are 2-byte aligned so addr[0]=0.
 * kind (etm_observe_rv_retire_ex): 0 = other discontinuity (address
 * emitted), 1 = conditional branch, 2 = direct unconditional
 * (JAL/C.J/C.JAL), 3 = indirect (JALR/C.JR/C.JALR/return). In BB=0,
 * kinds 1/2 taken emit no address (direct, decoder-derived) and
 * kinds 0/3 emit a compressed address. */
void etm_observe_rv_retire_ex(int core, uint32_t pc, uint32_t next_pc,
                              uint32_t cycles, int size, int kind) {
    if (core < 0 || core > 1 || !etm_on[core]) return;
    etm_maybe_resync(core);
    etm_enc[core].cc_accum += cycles;
    if (etm_enc[core].need_addr)
        etm_emit_long_addr(core, pc);
    if (etm_cci(core) &&
        etm_enc[core].cc_accum >= etm_cc_threshold(core) &&
        etm_enc[core].cc_accum - etm_cc_threshold(core) > ETM_CC_FIELD_MAX)
        etm_emit_cc(core);
    uint32_t seq = pc + (uint32_t)size;
    int taken_discont = (next_pc != seq && next_pc != pc);
    int bb = etm_bb(core);
    if (kind == 1) { /* conditional */
        if (taken_discont) {
            if (bb) etm_emit_long_addr(core, next_pc);
            etm_emit_atom_ex(core, 1, 1);
        } else if (next_pc == seq) {
            etm_emit_atom_ex(core, 0, 1);
        } else {
            etm_periodic_maybe(core);
            etm_funnel_drain();
            return; /* stalled/repeated: not retired */
        }
    } else if (taken_discont) {
        int direct = (kind == 2);
        if (bb || !direct)
            etm_emit_branch_addr(core, next_pc);
        etm_emit_atom_ex(core, 1, direct && !bb);
    } else {
        etm_periodic_maybe(core);
        etm_funnel_drain();
        return;
    }
    etm_cc_maybe_flush(core);
    etm_periodic_maybe(core);
    etm_funnel_drain();
}

/* Legacy wrapper: cond_branch=1 -> conditional, else indirect/other
 * (address emitted in both BB modes, as before this extension). */
void etm_observe_rv_retire(int core, uint32_t pc, uint32_t next_pc,
                           uint32_t cycles, int size, int cond_branch) {
    etm_observe_rv_retire_ex(core, pc, next_pc, cycles, size,
                             cond_branch ? 1 : 3);
}

void etm_observe_exception_entry(int core, uint32_t vector_num,
                                 uint32_t return_pc, uint32_t handler_pc) {
    etm_exc_seq++;
    if (core < 0 || core > 1 || !etm_on[core]) return;
    etm_maybe_resync(core);
    etm_cc_maybe_flush(core);
    etm_put_byte(core, 0x06u); /* Exception */
    int ext = vector_num > 31u;
    etm_put_byte(core, (uint8_t)(((vector_num & 0x1Fu) << 1) | 0x01u |
                                (ext ? 0x80u : 0u)));
    if (ext) etm_put_byte(core, (uint8_t)((vector_num >> 5) & 0x1Fu));
    etm_emit_long_addr(core, return_pc);  /* preferred exception return */
    etm_emit_long_addr(core, handler_pc);
    if (etm_ts_enabled(core)) etm_emit_timestamp(core);
    etm_cc_maybe_flush(core);
    etm_periodic_maybe(core);
    etm_funnel_drain();
}

void etm_observe_exception_return(int core, uint32_t return_pc) {
    etm_exc_seq++;
    if (core < 0 || core > 1 || !etm_on[core]) return;
    etm_maybe_resync(core);
    etm_cc_maybe_flush(core);
    etm_flush_pending_atom(core);
    etm_put_byte(core, 0x07u); /* Exception Return */
    etm_emit_long_addr(core, return_pc);
    if (etm_ts_enabled(core)) etm_emit_timestamp(core);
    etm_cc_maybe_flush(core);
    etm_periodic_maybe(core);
    etm_funnel_drain();
}

static void etm_set_on(int core, int on) {
    etm_on[core] = on;
    etm_trace_active = etm_on[0] || etm_on[1];
}

/* ID block (0xFA0..0xFFC) for SoC-window components.
 * kind: 0=ROM table, 1=generic class-9, 2=CTI (per-core datasheet
 * values; SoC CTI use is UNVERIFIED). Returns 1 if handled. */
static int cs_id_read(int kind, uint32_t off, uint32_t *out) {
    static const uint8_t cidr9[4] = {0x0D, 0x90, 0x05, 0xB1};
    static const uint8_t cidr_rom[4] = {0x0D, 0x10, 0x05, 0xB1}; /* class 1 */
    switch (off) {
    case 0xFA0: *out = 0; return 1;                  /* CLAIMSET */
    case 0xFA4: *out = 0; return 1;                  /* CLAIMCLR */
    case 0xFB4: *out = 0; return 1;                  /* LSR (unlocked) */
    case 0xFB8: /* AUTHSTATUS: ROM TRM summary reset 0x8; others the
                  standard all-levels-enabled encoding 0xAA (UNVERIFIED) */
        *out = (kind == 0) ? 0x08u : 0xAAu; return 1;
    case 0xFBC: /* DEVARCH */
        *out = (kind == 0) ? 0x47700AF7u : 0; return 1;
    case 0xFC8: *out = (kind == 0) ? 0x20u : 0; return 1; /* DEVID */
    case 0xFCC: /* DEVTYPE */
        *out = (kind == 2) ? 0x14u : 0; return 1;
    case 0xFD0: *out = 0x04u; return 1;              /* PIDR4 DES_2=4 */
    case 0xFD4: case 0xFD8: case 0xFDC: *out = 0; return 1; /* PIDR5-7 */
    case 0xFE0: /* PIDR0 */
        *out = (kind == 0) ? 0xE3u : (kind == 2) ? 0x21u : 0u; return 1;
    case 0xFE4: /* PIDR1: DES_0=0xB; rom part hi 4, CTI part hi 0xD */
        *out = (kind == 0) ? 0xB4u : (kind == 2) ? 0xBDu : 0xB0u; return 1;
    case 0xFE8: /* PIDR2: JEDEC=1, DES_1=3, REVISION (rom 7 per TRM
                   summary, CTI 0 per datasheet, generic 0 UNVERIFIED) */
        *out = (kind == 0) ? 0x7Bu : 0x0Bu; return 1;
    case 0xFEC: *out = 0; return 1;                  /* PIDR3 */
    case 0xFF0: case 0xFF4: case 0xFF8: case 0xFFC:
        *out = (kind == 0 ? cidr_rom : cidr9)[(off - 0xFF0) / 4];
        return 1;
    default: return 0;
    }
}

static uint32_t cti_read(cti_state_t *c, uint32_t off) {
    switch (off) {
    case 0x000: return 0; /* CTICONTROL GLBEN storage is in cs_store */
    case 0x014: return c->app & 0xFu;
    case 0x018: case 0x01C: case 0x010: return 0;
    case 0x130: return c->trigin & 0xFFu;
    case 0x134: return c->trigout_latched & 0xFFu;
    case 0x138: return (c->chin_it | c->app) & 0xFu;
    case 0x13C: return c->chout & 0xFu;
    case 0x140: return c->gate & 0xFu;
    case 0xEE4: return c->chin_it & 0xFu;   /* ITCHOUT reads driven ch */
    case 0xEF4: return c->chin_it & 0xFu;
    case 0xEF8: return c->trigin & 0xFFu;
    default:
        if (off >= 0x020 && off < 0x040) return c->inen[(off - 0x020) / 4] & 0xFu;
        if (off >= 0x0A0 && off < 0x0C0) return c->outen[(off - 0x0A0) / 4] & 0xFu;
        return 0;
    }
}
static void cti_write(cti_state_t *c, uint32_t off, uint32_t val) {
    switch (off) {
    case 0x010: /* INTACK: clear acked trigout bits */
        c->trigout_latched &= ~(val & 0xFFu); break;
    case 0x014: c->app |= val & 0xFu; cti_recompute(c); break;
    case 0x018: c->app &= ~(val & 0xFu); cti_recompute(c); break;
    case 0x01C: { /* APPPULSE: transient channel pulse -> trigouts */
        uint32_t save = c->app; c->app |= val & 0xFu; cti_recompute(c);
        c->app = save; break; }
    case 0x130: case 0x134: case 0x138: case 0x13C: break; /* RO status */
    case 0x140: c->gate = val & 0xFu; cti_recompute(c); break;
    case 0xEE4: c->chin_it = val & 0xFu; cti_recompute(c); break;
    case 0xEF4: c->chin_it = val & 0xFu; cti_recompute(c); break;
    case 0xEF8: c->trigin = val & 0xFFu; cti_recompute(c); break;
    default:
        if (off >= 0x020 && off < 0x040) { c->inen[(off - 0x020) / 4] = val & 0xFu; cti_recompute(c); }
        else if (off >= 0x0A0 && off < 0x0C0) { c->outen[(off - 0x0A0) / 4] = val & 0xFu; cti_recompute(c); }
        break;
    }
}

static uint64_t ts_now(void) {
    if (!ts_inited) return ts_cnt_latch;
    if (!(ts_cntcr & 1u)) return ts_cnt_latch;
    if (timer_state.time_us < ts_cnt_last_us) {
        ts_cnt_last_us = timer_state.time_us;
        return ts_cnt_latch;
    }
    return ts_cnt_latch + (timer_state.time_us - ts_cnt_last_us);
}
static void ts_latch(void) {
    ts_cnt_latch = ts_now();
    ts_cnt_last_us = timer_state.time_us;
}

static uint32_t cs_window_read(uint32_t addr) {
    uint32_t off_all = addr - CS_BASE;
    int sub = (int)(off_all >> 12);
    uint32_t off = off_all & 0xFFFu;
    uint32_t v;
    switch (sub) {
    case 0: /* ROM table */
        if (off < 0x40) { /* ROMENTRYs for Fig.10 topology offsets */
            static const uint16_t ent_off[7] = {0x2000,0x4000,0x6000,0x7000,0x8000,0x9000,0xA000};
            int i = (int)(off / 4);
            return i < 7 ? (uint32_t)ent_off[i] | 1u : 0;
        }
        if (off == 0xC00) return 1; /* PRIDR0 (ARM ROM TRM summary) */
        if (cs_id_read(0, off, &v)) return v;
        return 0;
    case 6: /* timestamp generator */
        if (!ts_inited) { ts_cnt_last_us = timer_state.time_us; ts_inited = 1; }
        switch (off) {
        case 0x000: return ts_cntcr;
        case 0x004: return 0; /* CNTSR */
        case 0x008: return (uint32_t)ts_now();
        case 0x00C: return (uint32_t)(ts_now() >> 32);
        default: break;
        }
        if (cs_id_read(1, off, &v)) return v;
        return 0;
    case 7: /* ATB funnel */
        if (off == 0x000) return cs_store[sub][0];      /* FUNCTL */
        if (cs_id_read(1, off, &v)) return v;
        return off < 0x100 ? cs_store[sub][off / 4] : 0; /* PRICLT etc */
    case 8: /* TPIU */
        if (off == 0x000) return 0x8000000Bu; /* SSPSR sizes 32,4,2,1; bit map UNVERIFIED */
        if (off == 0x300) /* FFSR: FT_STOPPED bit1 when formatter off */
            return (cs_store[sub][0x304/4] & 1u) ? 0 : 2u;
        if (cs_id_read(1, off, &v)) return v;
        if (off == 0x304) return cs_store[sub][0x304/4]; /* FFCR */
        return off < 0x500 ? cs_store[sub][(off / 4) & 63] : 0;
    case 9: /* SoC CTI */
        if (off == 0x000) return cs_store[sub][0]; /* CTICONTROL */
        if (off >= 0xFA0) {
            if (off == 0xFA0) return cti_st[0].claimset & 0xFu;
            if (cs_id_read(2, off, &v)) return v;
            return 0;
        }
        return cti_read(&cti_st[0], off);
    default: /* AHB-APs (2,4), RV APB-AP (10), reserved: storage + IDs */
        if (off >= 0xFA0 && cs_id_read(1, off, &v)) return v;
        return off < 0x100 ? cs_store[sub][off / 4] : 0;
    }
}

static void cs_window_write(uint32_t addr, uint32_t val) {
    uint32_t off_all = addr - CS_BASE;
    int sub = (int)(off_all >> 12);
    uint32_t off = off_all & 0xFFFu;
    switch (sub) {
    case 0: return; /* ROM table entries + ID are RO */
    case 6:
        if (!ts_inited) { ts_cnt_last_us = timer_state.time_us; ts_inited = 1; }
        switch (off) {
        case 0x000: ts_latch(); ts_cntcr = val & 3u; break; /* ENABLE|DIGEN-ish */
        case 0x004: break;
        case 0x008: ts_latch(); ts_cnt_latch = (ts_cnt_latch & ~0xFFFFFFFFull) | val;
            ts_cnt_last_us = timer_state.time_us; break;
        case 0x00C: ts_latch(); ts_cnt_latch = (ts_cnt_latch & 0xFFFFFFFFull) | ((uint64_t)val << 32);
            ts_cnt_last_us = timer_state.time_us; break;
        default: break;
        }
        return;
    case 7:
        if (off == 0x000) cs_store[sub][0] = val & 0xFFFu; /* FUNCTL */
        else if (off < 0x100) cs_store[sub][off / 4] = val;
        return;
    case 8:
        if (off == 0x000) return; /* SSPSR RO */
        if (off == 0x304) cs_store[sub][0x304/4] = val & 0x1073u; /* FFCR */
        else if (off < 0x500 && off < 0x100) cs_store[sub][off / 4] = val;
        else if (off >= 0x100 && off < 0x500) cs_store[sub][(off >> 2) & 63] = val;
        return;
    case 9:
        if (off == 0x000) cs_store[sub][0] = val & 1u;
        else if (off < 0xFA0) cti_write(&cti_st[0], off, val);
        else if (off == 0xFB0) cs_locked[sub] = (val != 0xC5ACCE55u);
        else if (off == 0xFA0) cti_st[0].claimset |= val & 0xFu;
        else if (off == 0xFA4) cti_st[0].claimset &= ~(val & 0xFu);
        else if (off == 0xFB4) cs_locked[sub] = (val & 2u) != 0;
        return;
    default:
        if (off < 0x100) cs_store[sub][off / 4] = val;
        return;
    }
}

/* ---- ETM (ETMv4 "Teal"/M33, core-private 0xE0041000) ------------- *
 * Reset/ID values from RP2350 datasheet §3.7 Tables 275-327
 * (offsets there are E0000000-relative; subtract 0x41000).
 * TRCSTATR.IDLE/PMSTABLE are dynamic: IDLE=1 & PMSTABLE=1 while
 * TRCPRGCTLR.EN=0 (czietz polls IDLE after stopping), PMSTABLE
 * stays 1 in this model. Implemented: control/config storage with
 * datasheet masks, ID/auth/arch readbacks, LAR/LSR lock basics,
 * claim tags. Trace packet generation IS implemented for the M33
 * retirement path (separate subset; see the ETMv4 encoder comment
 * above coresight_trace_fifo_level() for the exact packet subset
 * and omitted funnel/TPIU formatter transforms): enabling
 * TRCPRGCTLR emits A-sync + Trace Info into the trace FIFO, taken
 * branches/exceptions are broadcast, and the FIFO FLUSH bit still
 * gates capture (FLUSH resets held, so enabling before clearing
 * FLUSH drops packets and resyncs once FLUSH clears). Implemented
 * since: stall-on-FIFO-full (TRCSTALLCTLR.ISTALL), timestamp
 * packets (TRCCONFIGR.TS + TRCTSCTLR + TSGEN-gated), U=1 cycle
 * count after overflow/WFI wake, formatter FSYNC/HSYNC/TraceID
 * marker subset (FFCR.EnFmt-gated), Trace Info re-emission on
 * CONFIGR/CCCCTLR change while enabled (documented deviation),
 * ROM-intercept and WFI-wake tracing, and RV32-core tracing via
 * the rv_cpu.c retirement wrapper. Also implemented: periodic
 * A-Sync via TRCSYNCPR.PERIOD, Short/Exact-Match compression and
 * Atom F2 batching in the TRCCONFIGR.BB=0 profile, and dual-core
 * funnel staging/arbitration with TraceID-on-switch (see the
 * encoder comment for the exact subset and gates). NOT
 * implemented: OS-programme-flow/external-output signalling,
 * data trace, context packets, full 16-byte formatter framing
 * / CSPSR repacking, Atom F3-F6, compression of exception/sync
 * addresses (see the encoder comment). ITM stimulus at
 * 0xE0000000 is likewise unmodelled. */
int etm_match(uint32_t addr) {
    return (addr >= 0xE0041000u && addr < 0xE0042000u) ||
           (addr >= 0xE0042000u && addr < 0xE0043000u);
}

static int etm_id_read(uint32_t off, uint32_t *out) {
    switch (off) {
    case 0x180: case 0x184: case 0x188: case 0x18C: *out = 0; return 1;
    case 0x190: *out = 1; return 1; /* TRCIDR12 NUMCONDKEY */
    case 0x194: *out = 0; return 1; /* TRCIDR13 */
    case 0x1C0: *out = 0; return 1; /* TRCIMSPEC */
    case 0x1E0: *out = 0x280006E1u; return 1; /* TRCIDR0 T.293 */
    case 0x1E4: *out = 0x4100F421u; return 1; /* TRCIDR1 T.294 */
    case 0x1E8: *out = 0x00000004u; return 1; /* TRCIDR2 T.295 */
    case 0x1EC: *out = 0x0F090004u; return 1; /* TRCIDR3 T.296 */
    case 0x1F0: *out = 0x00114000u; return 1; /* TRCIDR4 T.297 */
    case 0x1F4: *out = 0x90CC0004u; return 1; /* TRCIDR5 T.298 */
    case 0x1F8: case 0x1FC: *out = 0; return 1; /* TRCIDR6/7 reserved */
    case 0xFA0: case 0xFA4: case 0xFB0: case 0xFB4:
    case 0xFB8: case 0xFBC: case 0xFC8: case 0xFCC:
    case 0xFD0: case 0xFD4: case 0xFD8: case 0xFDC:
    case 0xFE0: case 0xFE4: case 0xFE8: case 0xFEC:
    case 0xFF0: case 0xFF4: case 0xFF8: case 0xFFC: {
        /* shared ID offsets; values handled by caller for FA0/FB4 */
        static const uint32_t idtab[][2] = {
            {0xFB8, 0x00000000u}, /* AUTHSTATUS T.312 (all fields 0) */
            {0xFBC, 0x47724A13u}, /* DEVARCH T.313 */
            {0xFC8, 0x00000000u}, /* DEVID T.314: reserved in M33 ETM */
            {0xFCC, 0x00000013u}, /* DEVTYPE T.315 */
            {0xFD0, 0x00000004u}, {0xFD4, 0}, {0xFD8, 0}, {0xFDC, 0},
            {0xFE0, 0x00000021u}, {0xFE4, 0x000000BDu},
            {0xFE8, 0x0000002Bu}, {0xFEC, 0},
            {0xFF0, 0x0Du}, {0xFF4, 0x90u}, {0xFF8, 0x05u}, {0xFFC, 0xB1u},
        };
        for (size_t i = 0; i < sizeof(idtab)/sizeof(idtab[0]); i++)
            if (idtab[i][0] == off) { *out = idtab[i][1]; return 1; }
        return 0;
    }
    default: return 0;
    }
}

static int etm_core(void) {
    int c = get_active_core();
    return (c < 0 || c > 1) ? 0 : c;
}

uint32_t etm_read(uint32_t addr) {
    cs_ensure_init();
    uint32_t off = addr & 0xFFFu;
    if (addr >= 0xE0042000u) { /* per-core CTI: datasheet §3.7 CTI */
        int slot = 1 + etm_core();
        if (off >= 0xFA0) {
            uint32_t v;
            if (off == 0xFA0) return cti_st[slot].claimset & 0xFu;
            if (off == 0xFBC) return 0x47701A14u; /* DEVARCH T.344 */
            if (off == 0xFC8) return 0x00040800u; /* DEVID T.345 */
            if (cs_id_read(2, off, &v)) return v;
            return 0;
        }
        if (off == 0x000) return cs_store[1 + etm_core()][0];
        return cti_read(&cti_st[slot], off);
    }
    int core = etm_core();
    if (off == 0x00C) /* TRCSTATR */
        return 2u | ((etm_regs[core][0x004/4] & 1u) ? 0u : 1u);
    if (off == 0x034) return etm_regs[core][0x034 / 4] & 0x1Fu; /* TRCSYNCPR PERIOD (reset 0x0A, datasheet T.282; writable in this model, see encoder comment) */
    if (off == 0xFB4) return etm_locked[core] ? 2u : 0u; /* TRCOSLSR-ish LSR */
    if (off == 0xFA4) return etm_regs[core][0xFA4/4];
    uint32_t v;
    if (etm_id_read(off, &v)) return v;
    if (off == 0xFF0) return 0x0Du;
    return etm_regs[core][off / 4];
}

void etm_write(uint32_t addr, uint32_t val) {
    cs_ensure_init();
    uint32_t off = addr & 0xFFFu;
    if (addr >= 0xE0042000u) {
        int slot = 1 + etm_core();
        if (off == 0x000) cs_store[1 + etm_core()][0] = val & 1u;
        else if (off < 0xFA0) cti_write(&cti_st[slot], off, val);
        else if (off == 0xFB0) etm_locked[etm_core()] = (val != 0xC5ACCE55u);
        else if (off == 0xFA0) cti_st[slot].claimset |= val & 0xFu;
        else if (off == 0xFA4) cti_st[slot].claimset &= ~(val & 0xFu);
        return;
    }
    int core = etm_core();
    uint32_t v;
    if (etm_id_read(off, &v) && off >= 0x180) {
        if (off == 0xFA0) etm_regs[core][off/4] |= val & 0xFu;
        else if (off == 0xFA4) etm_regs[core][0xFA0/4] &= ~(val & 0xFu);
        else if (off == 0xFB0) etm_locked[core] = (val != 0xC5ACCE55u);
        return; /* ID/LAR-class regs: no plain storage */
    }
    switch (off) {
    case 0x004: { /* TRCPRGCTLR: 0->1 syncs the stream, 1->0 discards+flushes */
        uint32_t old_en = etm_regs[core][off / 4] & 1u;
        uint32_t new_en = val & 1u;
        etm_regs[core][off / 4] = new_en;
        if (!old_en && new_en) {
            etm_set_on(core, 1);
            etm_overflow_pending = 0;
            etm_enc[core].pend_atom = -1;
            if (etm_on[0] && etm_on[1]) etm_stage_len[core] = 0;
            etm_sync_stream(core);
            etm_funnel_drain();
        } else if (old_en && !new_en) {
            etm_cc_maybe_flush(core);
            etm_flush_pending_atom(core);
            etm_funnel_drain(); /* release staged bytes while still dual-on */
            etm_set_on(core, 0);
            if (!etm_overflow_pending) {
                etm_put_byte(core, 0x00u);
                etm_put_byte(core, 0x03u); /* Discard (extension) */
                etm_flush_word();
            }
            etm_enc[core].cc_accum = 0;
            etm_enc[core].need_addr = 0;
            etm_enc[core].pend_atom = -1;
            etm_enc[core].sync_bytes = 0;
        }
        break;
    }
    case 0x010: { /* CONFIGR: re-emit Trace Info if changed while on
                   * (documented deviation; see encoder comment) */
        uint32_t oldv = etm_regs[core][off / 4];
        uint32_t newv = val & 0x1FF8u;
        etm_regs[core][off / 4] = newv;
        if (etm_on[core] && newv != oldv) {
            etm_maybe_resync(core);
            etm_emit_trace_info(core); /* no word flush: a pad zero here
                                        * would alias an extension header */
            etm_funnel_drain();
        }
        break;
    }
    case 0x034: { /* TRCSYNCPR.PERIOD: accept spec-valid encodings
                   * (0 = disabled, 8..20); reserved encodings are
                   * ignored (previous value retained -- this also
                   * preserves the datasheet RO-0x0A readback when
                   * software probes the register with 0x1FF). */
        uint32_t p = val & 0x1Fu;
        if (p == 0 || (p >= 8u && p <= 20u))
            etm_regs[core][off / 4] = p;
        break;
    }
    case 0x02C: etm_regs[core][off / 4] = val & 0x10Cu; break;   /* STALLCTLR */
    case 0x038: { /* CCCCTLR: same re-emit rule (threshold is in the
                   * Trace Info CYCT section only when CCI is set) */
        uint32_t oldv = etm_regs[core][off / 4];
        uint32_t newv = val & 0xFFFu;
        etm_regs[core][off / 4] = newv;
        if (etm_on[core] && newv != oldv && etm_cci(core)) {
            etm_maybe_resync(core);
            etm_emit_trace_info(core); /* no word flush (see CONFIGR) */
            etm_funnel_drain();
        }
        break;
    }
    case 0x140: etm_regs[core][off/4] = val & 0xFFFFu; break;  /* CNTRLDVR0 */
    case 0x310: etm_regs[core][off/4] = val & 0x8u; break;     /* PDCR.PU */
    default: etm_regs[core][off/4] = val; break;
    }
}

/* ---- stubwin dispatch (ACCESSCTRL/GLITCH keep old storage) ------ */
int stubwin_match(uint32_t addr) {
    uint32_t base = addr & ~0xFFFFu;
    if (base == 0x40060000u || base == 0x40158000u) return 1;
    if (base == 0x40140000u) return 1; /* whole CORESIGHT_PERIPH window */
    return (addr >= CS_TRACE_BASE && addr < CS_TRACE_BASE + 0x1000u);
}

uint32_t stubwin_read(uint32_t addr) {
    cs_ensure_init();
    if (addr >= CS_TRACE_BASE && addr < CS_TRACE_BASE + 0x1000u) {
        uint32_t off = addr & 0xFFFu;
        if (off == 0x000) return cs_trace_ctrl & 3u;
        if (off == 0x004) {
            if (!cs_trace_n) return 0;
            uint32_t w = cs_trace_fifo[cs_trace_rd];
            cs_trace_rd = (cs_trace_rd + 1) & 7;
            cs_trace_n--;
            return w;
        }
        return 0;
    }
    uint32_t base = addr & ~0xFFFFu;
    if (base == 0x40140000u) return cs_window_read(addr);
    int w = (base == 0x40060000u) ? 0 : 1;
    return stubwin_regs[w][((addr & 0xFFFu) >> 2) & 0xF];
}

void stubwin_write(uint32_t addr, uint32_t val) {
    cs_ensure_init();
    if (addr >= CS_TRACE_BASE && addr < CS_TRACE_BASE + 0x1000u) {
        uint32_t off = addr & 0xFFFu;
        if (off == 0x000) {
            if (val & 2u) cs_trace_ctrl &= ~2u; /* OVERFLOW W1C */
            cs_trace_ctrl = (cs_trace_ctrl & 2u) | (val & 1u);
        }
        return;
    }
    uint32_t base = addr & ~0xFFFFu;
    if (base == 0x40140000u) { cs_window_write(addr, val); return; }
    int w = (base == 0x40060000u) ? 0 : 1;
    stubwin_regs[w][((addr & 0xFFFu) >> 2) & 0xF] = val;
}

/* ========================================================================
 * ACCESSCTRL (RP2350 @ 0x40060000) — TrustZone peripheral access control
 *
 * Register map/reset values from pico-sdk hardware/regs/accessctrl.h
 * (generated from the RP2350 datasheet ACCESSCTRL chapter). The M33
 * membus path routes this window here in RP2350 mode (before the
 * clocks/ROSC match at the same RP2040 address and the rp2350_periph
 * copy); the stubwin window above remains the non-RP2350 readback stub.
 *
 * Programming rules modelled:
 *   - Endpoint/GPIO_NSMASK/FORCE regs: writable only by Secure
 *     Privileged core accesses; the NSU bit of an endpoint reg is also
 *     NS-Privileged-writable when NSP is set (datasheet rule).
 *   - LOCK: Secure-Privileged only, bits only ever 0->1; a locked-out
 *     master's writes are silently ignored.
 *   - CFGRESET: Secure-Privileged write-1 restores endpoint defaults
 *     (LOCK/FORCE_CORE_NS preserved), per the header description.
 * Enforcement (accessctrl_blocked, called from the membus TZ gate):
 *   - Secure core accesses are never filtered on this path
 *     (simplification: SP/SU/master sub-bits are stored faithfully but
 *     only the Non-secure NSP/NSU + CORE-master bits gate core loads/
 *     stores; DMA/DBG are separate masters not on this path).
 *   - A blocked Non-secure access never reaches the peripheral: the
 *     membus suppresses it (read 0 / write dropped) and raises a
 *     SecureFault. ASSUMPTION: silicon presents the violation as a
 *     fabric bus error that the core takes as a (escalated) fault; the
 *     exact exception flavour is not stated in the generated register
 *     header, so we fault conservatively (never leak or accept data)
 *     and record SFSR/SFAR like an SAU attribution violation.
 *   - GPIO_NSMASK per-pin SIO filtering and IO_BANK1 are not enforced
 *     (the emulator has a single SIO window); IP_BANK0 endpoint is.
 * ======================================================================== */

static uint32_t ac_regs[64]; /* block offsets 0x00..0xFC, index = off/4 */
static int ac_inited = 0;

static void ac_load_defaults(int preserve_lock_force) {
    uint32_t lock = ac_regs[0], force = ac_regs[1];
    memset(ac_regs, 0, sizeof(ac_regs));
    ac_regs[0x00 >> 2] = 0x04;            /* LOCK: DMA locked at reset */
    /* FORCE_CORE_NS, CFGRESET, GPIO_NSMASK0/1: reset 0 */
    ac_regs[0x14 >> 2] = 0xFF;            /* ROM */
    ac_regs[0x18 >> 2] = 0xFF;            /* XIP_MAIN */
    for (int n = 0; n < 10; n++)          /* SRAM0..9 */
        ac_regs[(0x1C + 4 * n) >> 2] = 0xFF;
    ac_regs[0x44 >> 2] = 0xFC;            /* DMA */
    ac_regs[0x48 >> 2] = 0xFC;            /* USBCTRL */
    ac_regs[0x4C >> 2] = 0xFC;            /* PIO0 */
    ac_regs[0x50 >> 2] = 0xFC;            /* PIO1 */
    ac_regs[0x54 >> 2] = 0xFC;            /* PIO2 */
    ac_regs[0x58 >> 2] = 0xB8;            /* CORESIGHT_TRACE */
    ac_regs[0x5C >> 2] = 0xB8;            /* CORESIGHT_PERIPH */
    ac_regs[0x60 >> 2] = 0xFF;            /* SYSINFO */
    ac_regs[0x64 >> 2] = 0xFC;            /* RESETS */
    ac_regs[0x68 >> 2] = 0xFC;            /* IO_BANK0 */
    ac_regs[0x6C >> 2] = 0xFC;            /* IO_BANK1 */
    ac_regs[0x70 >> 2] = 0xFC;            /* PADS_BANK0 */
    ac_regs[0x74 >> 2] = 0xFC;            /* PADS_QSPI */
    ac_regs[0x78 >> 2] = 0xFC;            /* BUSCTRL */
    ac_regs[0x7C >> 2] = 0xFC;            /* ADC */
    ac_regs[0x80 >> 2] = 0xFC;            /* HSTX */
    ac_regs[0x84 >> 2] = 0xFC;            /* I2C0 */
    ac_regs[0x88 >> 2] = 0xFC;            /* I2C1 */
    ac_regs[0x8C >> 2] = 0xFC;            /* PWM */
    ac_regs[0x90 >> 2] = 0xFC;            /* SPI0 */
    ac_regs[0x94 >> 2] = 0xFC;            /* SPI1 */
    ac_regs[0x98 >> 2] = 0xFC;            /* TIMER0 */
    ac_regs[0x9C >> 2] = 0xFC;            /* TIMER1 */
    ac_regs[0xA0 >> 2] = 0xFC;            /* UART0 */
    ac_regs[0xA4 >> 2] = 0xFC;            /* UART1 */
    ac_regs[0xA8 >> 2] = 0xFC;            /* OTP */
    ac_regs[0xAC >> 2] = 0xFC;            /* TBMAN */
    ac_regs[0xB0 >> 2] = 0xB8;            /* POWMAN */
    ac_regs[0xB4 >> 2] = 0xB8;            /* TRNG */
    ac_regs[0xB8 >> 2] = 0xF8;            /* SHA256 */
    ac_regs[0xBC >> 2] = 0xB8;            /* SYSCFG */
    ac_regs[0xC0 >> 2] = 0xB8;            /* CLOCKS */
    ac_regs[0xC4 >> 2] = 0xB8;            /* XOSC */
    ac_regs[0xC8 >> 2] = 0xB8;            /* ROSC */
    ac_regs[0xCC >> 2] = 0xB8;            /* PLL_SYS */
    ac_regs[0xD0 >> 2] = 0xB8;            /* PLL_USB */
    ac_regs[0xD4 >> 2] = 0xB8;            /* TICKS */
    ac_regs[0xD8 >> 2] = 0xB8;            /* WATCHDOG */
    ac_regs[0xDC >> 2] = 0xB8;            /* PSM */
    ac_regs[0xE0 >> 2] = 0xB8;            /* XIP_CTRL */
    ac_regs[0xE4 >> 2] = 0xB8;            /* XIP_QMI */
    ac_regs[0xE8 >> 2] = 0xF8;            /* XIP_AUX */
    if (preserve_lock_force) {
        ac_regs[0] = lock;
        ac_regs[1] = force;
    }
}

/* ACCESSCTRL PIO pin gating (datasheet 11.1.1): a PIO block whose
 * endpoint NSP bit is set is NS-accessible, so it may only observe/
 * drive GPIOs marked in GPIO_NSMASK0/1. Secure-only endpoints
 * (NSP=0, the reset state) place no limit on pin IO — the membus
 * tz_gate already blocks NS register access to such blocks. */
static int ac_pio_gpio_blocked(int pio, int gpio) {
    if (pio < 0 || pio > 2 || gpio < 0 || gpio >= 48) return 0;
    uint32_t ep = ac_regs[(0x4Cu + 4u * (uint32_t)pio) >> 2];
    if (!(ep & AC_NSP)) return 0;
    uint32_t m = (gpio < 32) ? ac_regs[0x0Cu >> 2] : ac_regs[0x10u >> 2];
    return !((m >> (gpio & 31)) & 1u);
}

static void ac_ensure_init(void) {
    if (!ac_inited) {
        ac_load_defaults(0);
        pio_set_gpio_security_hook(ac_pio_gpio_blocked);
        ac_inited = 1;
    }
}

void accessctrl_reset(void) {
    ac_load_defaults(0);
    pio_set_gpio_security_hook(ac_pio_gpio_blocked);
    ac_inited = 1;
}

int accessctrl_match(uint32_t addr) {
    uint32_t base = addr & ~0x3000u;
    return base >= ACCESSCTRL_BASE_AC && base < ACCESSCTRL_BASE_AC + 0x100;
}

uint32_t accessctrl_read32(uint32_t offset) {
    ac_ensure_init();
    if (offset >= 0x100) return 0;
    return ac_regs[(offset >> 2) & 0x3F];
}

/* Privilege follows the emulator's CONTROL convention (bit 1 = nPRIV,
 * as in tt_answer); handler mode is always privileged. */
static int ac_privileged(void) {
    if (cpu.current_irq != 0xFFFFFFFF) return 1;
    return !(cpu.control & 2);
}

void accessctrl_write32(uint32_t offset, uint32_t val) {
    ac_ensure_init();
    if (offset >= 0x100) return;
    int idx = (offset >> 2) & 0x3F;
    int secure_priv = !tz_core_is_nonsecure() && ac_privileged();
    int locked_out = (get_active_core() == 1) ? (ac_regs[0] & 2u) : (ac_regs[0] & 1u);
    switch (offset) {
    case 0x00: /* LOCK: Secure-Privileged only, bits only 0->1 */
        if (secure_priv) ac_regs[0] |= (val & 0xFu);
        return;
    case 0x04: /* FORCE_CORE_NS */
        if (secure_priv && !locked_out) ac_regs[1] = val & 2u;
        return;
    case 0x08: /* CFGRESET (self-clearing; reads 0) */
        if ((val & 1u) && secure_priv && !locked_out)
            ac_load_defaults(1);
        return;
    case 0x0C: /* GPIO_NSMASK0 */
    case 0x10: /* GPIO_NSMASK1 */
        if (secure_priv && !locked_out) ac_regs[idx] = val;
        return;
    default:
        break;
    }
    /* Endpoint registers (0x14..0xE8 step 4): low byte only. */
    if (locked_out) return;
    if (secure_priv) {
        ac_regs[idx] = val & 0xFFu;
    } else if (tz_core_is_nonsecure() && ac_privileged() &&
               (ac_regs[idx] & AC_NSP)) {
        /* NSU-bit exception: NS-Privileged may clear/set NSU when NSP set */
        ac_regs[idx] = (ac_regs[idx] & ~1u) | (val & 1u);
    }
    /* All other writes silently ignored (datasheet: registers are
     * writable only from Secure Privileged code, LOCK aside). */
}

int accessctrl_force_core1_ns(void) {
    ac_ensure_init();
    return (ac_regs[1] >> 1) & 1u;
}

/* Map a peripheral address to its ACCESSCTRL endpoint register offset,
 * or -1 when the address has no endpoint. RP2350 bases only (the check
 * runs in RP2350/M33 mode); APB windows are alias-normalised. Exported
 * for the RV32 membus gate (rp2350_periph.c), which applies the same
 * endpoint map to the RV bus's own accessctrl register storage. */
int accessctrl_endpoint_offset(uint32_t addr) {
    uint32_t a = addr & ~0x3000u;
    /* Memory endpoints (full-window ranges, no alias stripping) */
    if (addr < 0x00008000u) return 0x14;                       /* ROM */
    if (addr >= 0x08000000u && addr < 0x08008000u) return 0x14; /* ROM alias */
    if (addr >= 0x10000000u && addr < 0x14000000u) return 0x18; /* XIP_MAIN */
    if (addr >= 0x20000000u && addr < 0x200A0000u) {            /* SRAM0..9 */
        uint32_t bank = (addr - 0x20000000u) >> 16;
        if (bank > 9) bank = 9;
        return 0x1C + (int)(bank * 4);
    }
    /* AHB endpoints */
    if (addr >= 0x50000000u && addr < 0x50100000u) return 0x44; /* DMA */
    if (addr >= 0x50100000u && addr < 0x50200000u) return 0x48; /* USBCTRL */
    if (addr >= 0x50200000u && addr < 0x50300000u) return 0x4C; /* PIO0 */
    if (addr >= 0x50300000u && addr < 0x50400000u) return 0x50; /* PIO1 */
    if (addr >= 0x50400000u && addr < 0x50500000u) return 0x54; /* PIO2 */
    if (addr >= 0x50500000u && addr < 0x50600000u) return 0xE8; /* XIP_AUX */
    /* APB endpoints (4KB block, alias-normalised) */
    if ((a & ~0xFFFu) == 0x40000000u) return 0x60; /* SYSINFO */
    if ((a & ~0xFFFu) == 0x40008000u) return 0xBC; /* SYSCFG */
    if ((a & ~0xFFFu) == 0x40010000u) return 0xC0; /* CLOCKS */
    if ((a & ~0xFFFu) == 0x40018000u) return 0xDC; /* PSM */
    if ((a & ~0xFFFu) == 0x40020000u) return 0x64; /* RESETS */
    if ((a & ~0xFFFu) == 0x40028000u) return 0x68; /* IO_BANK0 */
    if ((a & ~0xFFFu) == 0x40038000u) return 0x70; /* PADS_BANK0 */
    if ((a & ~0xFFFu) == 0x40040000u) return 0x74; /* PADS_QSPI */
    if ((a & ~0xFFFu) == 0x40048000u) return 0xC4; /* XOSC */
    if ((a & ~0xFFFu) == 0x40050000u) return 0xCC; /* PLL_SYS */
    if ((a & ~0xFFFu) == 0x40058000u) return 0xD0; /* PLL_USB */
    if ((a & ~0xFFFu) == 0x40068000u) return 0x78; /* BUSCTRL(RP2350) */
    if ((a & ~0xFFFu) == 0x40070000u) return 0xA0; /* UART0 */
    if ((a & ~0xFFFu) == 0x40078000u) return 0xA4; /* UART1 */
    if ((a & ~0xFFFu) == 0x40080000u) return 0x90; /* SPI0 */
    if ((a & ~0xFFFu) == 0x40088000u) return 0x94; /* SPI1 */
    if ((a & ~0xFFFu) == 0x40090000u) return 0x84; /* I2C0 */
    if ((a & ~0xFFFu) == 0x40098000u) return 0x88; /* I2C1 */
    if ((a & ~0xFFFu) == 0x400A0000u) return 0x7C; /* ADC */
    if ((a & ~0xFFFu) == 0x400A8000u) return 0x8C; /* PWM */
    if ((a & ~0xFFFu) == 0x400B0000u) return 0x98; /* TIMER0 */
    if ((a & ~0xFFFu) == 0x400B8000u) return 0x9C; /* TIMER1 */
    if ((a & ~0xFFFu) == 0x400C0000u) return 0x80; /* HSTX */
    if ((a & ~0xFFFu) == 0x400C8000u) return 0xE0; /* XIP_CTRL */
    if ((a & ~0xFFFu) == 0x400D0000u) return 0xE4; /* XIP_QMI */
    if ((a & ~0xFFFu) == 0x400D8000u) return 0xD8; /* WATCHDOG */
    if ((a & ~0xFFFu) == 0x400E8000u) return 0xC8; /* ROSC */
    if ((a & ~0xFFFu) == 0x400F0000u) return 0xB4; /* TRNG */
    if ((a & ~0xFFFu) == 0x400F8000u) return 0xB8; /* SHA256 */
    if (a == 0x40100000u) return 0xB0; /* POWMAN */
    if (a == 0x40108000u) return 0xD4; /* TICKS */
    if ((a & ~0xFFFu) == 0x40120000u || (a & ~0xFFFu) == 0x40130000u) return 0xA8; /* OTP(+data) */
    if (a == 0x40140000u) return 0x58; /* CORESIGHT */
    if (a == 0x40160000u) return 0xAC; /* TBMAN (memmap base) */
    return -1;
}

int accessctrl_blocked(uint32_t addr) {
    ac_ensure_init();
    if (!membus_rp2350_mode) return 0;
    /* Secure core accesses are not filtered on this path (see the
     * simplification note above); only Non-secure masters are gated. */
    if (!tz_core_is_nonsecure()) return 0;
    int off = accessctrl_endpoint_offset(addr);
    if (off < 0) return 0;
    uint32_t reg = ac_regs[off >> 2];
    if (!(reg & (get_active_core() == 1 ? AC_CORE1_EN : AC_CORE0_EN)))
        return 1; /* this core is not an enabled master for the endpoint */
    if (ac_privileged())
        return !(reg & AC_NSP);
    /* Unprivileged NS needs NSP *and* NSU (datasheet field semantics) */
    return !((reg & AC_NSP) && (reg & AC_NSU));
}

/* TICKS (RP2350): eight 1MHz tick-generator counters. Each gen has
 * CTRL (ENABLE + COUNT_WIDTH[11:8] -> mask = (1<<width)-1), COUNT_L/H
 * (counter read: 64-bit, hi in COUNT with hi-word at +4) and CYCLES
 * (reads return the configured counting period: 1MHz => 1 cycle/us of
 * timer_state.time_us). Counters advance with emulated time while
 * enabled; disabled counters return their frozen count. */
static uint32_t ticks_ctrl[8];
static uint64_t ticks_count[8];   /* frozen latched count per gen */
static uint64_t ticks_last_us[8]; /* time_us at last latch */
static uint32_t ticks_cycles_reg[8]; /* configured CYCLES (period) */

int ticks_match(uint32_t addr) {
    uint32_t base = addr & ~0x3000u;
    return (base >= TICKS_BASE && base < TICKS_BASE + TICKS_SIZE);
}

static uint64_t ticks_now_us(int gen) {
    if (!(ticks_ctrl[gen] & 1u)) return ticks_count[gen];
    if (timer_state.time_us < ticks_last_us[gen]) {
        /* Emulated time was reset (cpu reset): rebase the latch. */
        ticks_last_us[gen] = timer_state.time_us;
        return ticks_count[gen];
    }
    return ticks_count[gen] + (timer_state.time_us - ticks_last_us[gen]);
}
static void ticks_latch(int gen) {
    ticks_count[gen] = ticks_now_us(gen);
    ticks_last_us[gen] = timer_state.time_us;
}

uint32_t ticks_read(uint32_t offset) {
    offset &= 0xFFF;
    if (offset >= TICKS_SIZE) return 0;
    int gen = (offset >> 4) & 7;
    int reg = offset & 3;
    uint32_t width = (ticks_ctrl[gen] >> 8) & 0xF;
    uint32_t mask = width >= 32 ? 0xFFFFFFFFu : ((1u << width) - 1u);
    if (width == 0) mask = 0xFFFFFFFFu; /* width 0 = 32-bit (full) */
    uint64_t cnt = ticks_now_us(gen) & mask;
    switch (offset & 0xF) {
    case 0x0: return ticks_ctrl[gen];
    case 0x4: return (uint32_t)cnt;
    case 0x8: return (uint32_t)(cnt >> 32);
    case 0xC: return ticks_cycles_reg[gen] ? ticks_cycles_reg[gen] : 1;
    default: break;
    }
    (void)gen; (void)reg;
    return 0;
}

void ticks_write(uint32_t offset, uint32_t val) {
    offset &= 0xFFF;
    if (offset >= TICKS_SIZE) return;
    int gen = (offset >> 4) & 7;
    switch (offset & 0xF) {
    case 0x0: {
        uint32_t was_en = ticks_ctrl[gen] & 1u;
        ticks_latch(gen);
        ticks_ctrl[gen] = val & 0xF01u;
        if (!was_en && (val & 1u)) ticks_last_us[gen] = timer_state.time_us;
        break;
    }
    case 0xC: ticks_cycles_reg[gen] = val; break;
    default: break; /* COUNT/CYCLES read-only-ish; COUNT writes ignored */
    }
}
