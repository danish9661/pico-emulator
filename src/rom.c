#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "rom.h"
#include "emulator.h"
#include "storage.h"
#include "fuse_mount.h"
#include "devtools.h"
#include "harness.h"
#include "rp2350_rv/picobin.h"

/* ROM image buffer */
uint8_t rom_image[ROM_SIZE];

/* load_partition_table ('LP') has been called since the last ROM
 * (re)patch: on silicon a flash boot loads the resident table during
 * boot, but a RAM/erased-flash boot has none (GP then returns NO_DATA
 * until LP). Tracked here only for the no-picobin-at-all case; when a
 * flash block chain exists GP parses it at call time. */
static int rom_pt_loaded;

/*
 * ROM Layout:
 *   0x0010: Magic ('M', 'u', 0x01)
 *   0x0014: 16-bit pointer to function table (0x0100)
 *   0x0016: 16-bit pointer to data table (0x0180)
 *   0x0018: 16-bit pointer to lookup function (0x0201, Thumb bit set)
 *   0x0100: Function table entries [16-bit code, 16-bit func_ptr] ...
 *   0x0180: Data table entries [16-bit code, 16-bit data_ptr] ...
 *   0x0200: Lookup function (Thumb code)
 *   0x0300: memcpy (Thumb code)
 *   0x0320: memset (Thumb code)
 *   0x0340: popcount32 (Thumb code)
 *   0x0360: clz32 (Thumb code)
 *   0x0380: ctz32 (Thumb code)
 *   0x03A0: reverse32 (intercepted, BX LR stub)
 *   0x03B0: Flash function stubs
 *   0x0400: soft_float_table (array of 32-bit function pointers, V2 order;
 *           16-bit size-in-words header at 0x03FE)
 *   0x0490: soft_double_table (array of 32-bit function pointers, V2 order;
 *           size-in-words header at 0x048E)
 *   0x0520: Float function stubs (BX LR every 4 bytes, intercepted by cpu_step)
 *   0x05A0: Double function stubs (BX LR every 4 bytes, intercepted by cpu_step)
 */

/* Helper: write a 16-bit value at a ROM offset (little-endian) */
static void rom_write16(uint32_t offset, uint16_t val) {
    rom_image[offset]     = val & 0xFF;
    rom_image[offset + 1] = (val >> 8) & 0xFF;
}

/* Place Thumb code for the table lookup function at ROM offset 0x0200.
 *
 * rom_table_lookup(uint16_t *table, uint32_t code):
 *   r0 = table pointer, r1 = code to find
 *   Returns function pointer in r0 (or 0 if not found)
 *
 * 0x0200: ldrh r2, [r0, #0]     ; Load entry code
 * 0x0202: cmp  r2, #0           ; End of table?
 * 0x0204: beq  not_found        ; -> 0x0212
 * 0x0206: cmp  r2, r1           ; Match?
 * 0x0208: beq  found            ; -> 0x020E
 * 0x020A: adds r0, #4           ; Next entry
 * 0x020C: b    loop             ; -> 0x0200
 * found:
 * 0x020E: ldrh r0, [r0, #2]     ; Load function pointer
 * 0x0210: bx   lr
 * not_found:
 * 0x0212: movs r0, #0
 * 0x0214: bx   lr
 */
static void rom_place_lookup_fn(void) {
    rom_write16(0x0200, 0x8802);  /* ldrh r2, [r0, #0] */
    rom_write16(0x0202, 0x2A00);  /* cmp r2, #0 */
    rom_write16(0x0204, 0xD005);  /* beq +5 -> 0x0212 */
    rom_write16(0x0206, 0x428A);  /* cmp r2, r1 */
    rom_write16(0x0208, 0xD001);  /* beq +1 -> 0x020E */
    rom_write16(0x020A, 0x3004);  /* adds r0, #4 */
    rom_write16(0x020C, 0xE7F8);  /* b -8 -> 0x0200 */
    rom_write16(0x020E, 0x8840);  /* ldrh r0, [r0, #2] */
    rom_write16(0x0210, 0x4770);  /* bx lr */
    rom_write16(0x0212, 0x2000);  /* movs r0, #0 */
    rom_write16(0x0214, 0x4770);  /* bx lr */
}

/* memcpy at 0x0300: r0=dst, r1=src, r2=count (bytes). Returns r0=dst. */
static void rom_place_memcpy(void) {
    rom_write16(0x0300, 0xB510);  /* push {r4, lr} */
    rom_write16(0x0302, 0x0003);  /* lsls r3, r0, #0 (movs r3, r0) */
    rom_write16(0x0304, 0x2A00);  /* cmp r2, #0 */
    rom_write16(0x0306, 0xDD05);  /* ble +5 -> 0x0314 */
    rom_write16(0x0308, 0x780C);  /* ldrb r4, [r1, #0] */
    rom_write16(0x030A, 0x701C);  /* strb r4, [r3, #0] */
    rom_write16(0x030C, 0x3301);  /* adds r3, #1 */
    rom_write16(0x030E, 0x3101);  /* adds r1, #1 */
    rom_write16(0x0310, 0x3A01);  /* subs r2, #1 */
    rom_write16(0x0312, 0xDCF9);  /* bgt -7 -> 0x0308 */
    rom_write16(0x0314, 0xBD10);  /* pop {r4, pc} */
}

/* memset at 0x0320: r0=dst, r1=value, r2=count (bytes). Returns r0=dst. */
static void rom_place_memset(void) {
    rom_write16(0x0320, 0x0003);  /* lsls r3, r0, #0 (movs r3, r0) */
    rom_write16(0x0322, 0x2A00);  /* cmp r2, #0 */
    rom_write16(0x0324, 0xDD03);  /* ble +3 -> 0x032E */
    rom_write16(0x0326, 0x7019);  /* strb r1, [r3, #0] */
    rom_write16(0x0328, 0x3301);  /* adds r3, #1 */
    rom_write16(0x032A, 0x3A01);  /* subs r2, #1 */
    rom_write16(0x032C, 0xDCFB);  /* bgt -5 -> 0x0326 */
    rom_write16(0x032E, 0x4770);  /* bx lr */
}

/* popcount32 at 0x0340 */
static void rom_place_popcount(void) {
    rom_write16(0x0340, 0x2100);
    rom_write16(0x0342, 0x2800);
    rom_write16(0x0344, 0xD004);
    rom_write16(0x0346, 0x0002);
    rom_write16(0x0348, 0x3A01);
    rom_write16(0x034A, 0x4010);
    rom_write16(0x034C, 0x3101);
    rom_write16(0x034E, 0xE7F8);
    rom_write16(0x0350, 0x0008);
    rom_write16(0x0352, 0x4770);
}

/* clz32 at 0x0360 */
static void rom_place_clz(void) {
    rom_write16(0x0360, 0x2100);
    rom_write16(0x0362, 0x2800);
    rom_write16(0x0364, 0xD005);
    rom_write16(0x0366, 0x0040);
    rom_write16(0x0368, 0xD201);
    rom_write16(0x036A, 0x3101);
    rom_write16(0x036C, 0xE7FB);
    rom_write16(0x036E, 0x0008);
    rom_write16(0x0370, 0x4770);
    rom_write16(0x0372, 0x2020);
    rom_write16(0x0374, 0x4770);
}

/* ctz32 at 0x0380 */
static void rom_place_ctz(void) {
    rom_write16(0x0380, 0x2100);
    rom_write16(0x0382, 0x2800);
    rom_write16(0x0384, 0xD007);
    rom_write16(0x0386, 0x2201);
    rom_write16(0x0388, 0x4210);
    rom_write16(0x038A, 0xD102);
    rom_write16(0x038C, 0x0840);
    rom_write16(0x038E, 0x3101);
    rom_write16(0x0390, 0xE7F9);
    rom_write16(0x0392, 0x0008);
    rom_write16(0x0394, 0x4770);
    rom_write16(0x0396, 0x2020);
    rom_write16(0x0398, 0x4770);
}

/* reverse32 stub at 0x03A0: BX LR, intercepted by rom_intercept()
 * (full 32-bit reversal in C). This was previously a return-0 stub
 * ("not commonly needed"), which made the SDK ROM __rev() always
 * return 0: pico-sdk's pico_stdlib_test bitops checksum then came
 * out at the no-REV value (2611007) instead of the hardware
 * 1475508680. Note the ARM REV instruction alone is only a byte
 * swap — bootrom reverse32 reverses all 32 bits. */
static void rom_place_reverse_stub(void) {
    rom_write16(0x03A0, 0x4770);  /* bx lr (intercepted) */
}

/* Flash function stubs.
 * connect_internal_flash, flash_exit_xip, flash_flush_cache,
 * flash_enter_cmd_xip: just 'bx lr' (no-ops).
 * flash_range_erase and flash_range_program: also 'bx lr' but
 * intercepted by rom_intercept() to modify cpu.flash[]. */
static void rom_place_flash_stubs(void) {
    for (uint32_t addr = 0x03B0; addr <= 0x03C4; addr += 4) {
        rom_write16(addr, 0x4770);  /* bx lr */
    }
    /* reset_usb_boot park stub at 0x03C8: 'b .' -- the ROM function
     * never returns on silicon (it reboots into USB boot mode); the
     * emulator has no USB-MSC reboot target, so park like the bootrom
     * waits for USB instead of returning into the caller's literal
     * pool (flash_nuke fall-through looped in xosc_init). */
    rom_write16(0x03C8, 0xE7FE);  /* b . */
}

/* ========================================================================
 * Soft-Float / Soft-Double Function Tables and Stubs
 *
 * The SDK looks up these tables via rom_data_lookup('SF'/'SD'), then
 * copies them WORD-WISE into sf/sd_table (V2: 0x80 bytes = 32 words —
 * the ROM reports version 2, below). Each table entry is therefore a
 * 32-bit routine address (Thumb bit set); stubs sit 4 bytes apart so
 * index = (pc-BASE)/4. The old 16-bit layout made the SDK concatenate
 * entry pairs into garbage pointers (e.g. 0x050B0508) — every
 * fmul/fdiv jumped into ROM zeros and Arduino analogWrite() never
 * returned. Each table is preceded by a 16-bit size-in-words header
 * (the SDK asserts header*4 >= SF_TABLE_V2_SIZE for version >= 2).
 * The actual function stubs are BX LR, but rom_intercept()
 * catches execution at these addresses and performs the operation
 * natively in C using host float/double.
 * ======================================================================== */

static void rom_place_float_double_tables(void) {
    /* soft_float_table: array of 32-bit pointers (V2 order) */
    rom_write16(ROM_FLOAT_TABLE_BASE - 2, ROM_FLOAT_FUNC_COUNT);
    for (int i = 0; i < ROM_FLOAT_FUNC_COUNT; i++) {
        uint32_t addr = ROM_FLOAT_FUNC_BASE + (i * 4);
        uint32_t val = addr | 1u;  /* Thumb bit */
        rom_write16(ROM_FLOAT_TABLE_BASE + i * 4, (uint16_t)(val & 0xFFFFu));
        rom_write16(ROM_FLOAT_TABLE_BASE + i * 4 + 2, (uint16_t)(val >> 16));
    }

    /* soft_double_table: array of 32-bit pointers (V2 order), placed
     * clear of the float table's last entry and header. */
    rom_write16(ROM_DOUBLE_TABLE_BASE - 2, ROM_DOUBLE_FUNC_COUNT);
    for (int i = 0; i < ROM_DOUBLE_FUNC_COUNT; i++) {
        uint32_t addr = ROM_DOUBLE_FUNC_BASE + (i * 4);
        uint32_t val = addr | 1u;  /* Thumb bit */
        rom_write16(ROM_DOUBLE_TABLE_BASE + i * 4, (uint16_t)(val & 0xFFFFu));
        rom_write16(ROM_DOUBLE_TABLE_BASE + i * 4 + 2, (uint16_t)(val >> 16));
    }

    /* Place BX LR at each float stub address (4-byte stride) */
    for (int i = 0; i < ROM_FLOAT_FUNC_COUNT; i++) {
        rom_write16(ROM_FLOAT_FUNC_BASE + i * 4, 0x4770);
    }

    /* Place BX LR at each double stub address (4-byte stride) */
    for (int i = 0; i < ROM_DOUBLE_FUNC_COUNT; i++) {
        rom_write16(ROM_DOUBLE_FUNC_BASE + i * 4, 0x4770);
    }
}

/* Build the function table at 0x0100.
 * Each entry: [16-bit code][16-bit func_ptr with Thumb bit] */
static void rom_build_func_table(void) {
    uint32_t off = 0x0100;

    rom_write16(off, ROM_FUNC_MEMCPY);    rom_write16(off + 2, 0x0301); off += 4;
    rom_write16(off, ROM_FUNC_MEMCPY44);  rom_write16(off + 2, 0x0301); off += 4;
    rom_write16(off, ROM_FUNC_MEMSET);    rom_write16(off + 2, 0x0321); off += 4;
    rom_write16(off, ROM_FUNC_MEMSET4);   rom_write16(off + 2, 0x0321); off += 4;
    rom_write16(off, ROM_FUNC_POPCOUNT32); rom_write16(off + 2, 0x0341); off += 4;
    rom_write16(off, ROM_FUNC_CLZ32);     rom_write16(off + 2, 0x0361); off += 4;
    rom_write16(off, ROM_FUNC_CTZ32);     rom_write16(off + 2, 0x0381); off += 4;
    rom_write16(off, ROM_FUNC_REVERSE32); rom_write16(off + 2, 0x03A1); off += 4;
    rom_write16(off, ROM_FUNC_CONNECT_INTERNAL_FLASH); rom_write16(off + 2, 0x03B1); off += 4;
    rom_write16(off, ROM_FUNC_FLASH_EXIT_XIP);         rom_write16(off + 2, 0x03B5); off += 4;
    rom_write16(off, ROM_FUNC_FLASH_RANGE_ERASE);      rom_write16(off + 2, 0x03B9); off += 4;
    rom_write16(off, ROM_FUNC_FLASH_RANGE_PROGRAM);    rom_write16(off + 2, 0x03BD); off += 4;
    rom_write16(off, ROM_FUNC_FLASH_FLUSH_CACHE);      rom_write16(off + 2, 0x03C1); off += 4;
    rom_write16(off, ROM_FUNC_FLASH_ENTER_CMD_XIP);    rom_write16(off + 2, 0x03C5); off += 4;
    rom_write16(off, ROM_FUNC_RESET_USB_BOOT);         rom_write16(off + 2, 0x03C9); off += 4;
    /* End marker */
    rom_write16(off, 0x0000);             rom_write16(off + 2, 0x0000);
}

/* Build data table at 0x0180 with soft_float and soft_double entries */
static void rom_build_data_table(void) {
    uint32_t off = 0x0180;

    /* soft_float_table ('SF') */
    rom_write16(off, ROM_DATA_SOFT_FLOAT);  rom_write16(off + 2, ROM_FLOAT_TABLE_BASE); off += 4;
    /* soft_double_table ('SD') */
    rom_write16(off, ROM_DATA_SOFT_DOUBLE); rom_write16(off + 2, ROM_DOUBLE_TABLE_BASE); off += 4;
    /* End marker */
    rom_write16(off, 0x0000);               rom_write16(off + 2, 0x0000);
}

/* Initialize ROM image */
void rom_init(void) {
    rom_pt_loaded = 0;
    memset(rom_image, 0, ROM_SIZE);

    /* Magic at offset 0x10: 'M', 'u', version at 0x13 (B1=2).
     * NOTE: rp2040_rom_version() reads 0x13, NOT 0x12. Reporting 0
     * left every ROM-routed float slot NULL (sf/sd_table never
     * populated), so the first fmul/fdiv jumped to address 0 and
     * executed ROM zeros as a NOP-slide — Arduino analogWrite()
     * (float clkdiv loop) never returned and no serial ever flushed.
     * Report B1 (version 2) with full V2 tables: reporting B0 (1)
     * made SDK guests copy only the 21-entry V1 table and fill the
     * V2-only slots (FLOAT2DOUBLE etc.) with their missing-function
     * panic shim — ble_temp_sensor's poll_temp() panicked on its
     * first __aeabi_f2d under a B0 report. The V1/V2 content
     * sentinels below cover whichever init branch a guest takes. */
    rom_image[0x10] = 'M';
    rom_image[0x11] = 'u';
    rom_image[0x12] = 0x01;
    rom_image[0x13] = 0x02;

    /* Content sentinels: real-silicon halfwords the SDK's float/
     * double init asserts before trusting the table (active unless
     * NDEBUG). Without these, version-1 guests panic("") at boot
     * and version-2 guests panic(NULL) in double init. */
    rom_write16(0x29ee, 0x0fc4);
    rom_write16(0x29c0, 0x0dc2);
    rom_write16(0x2b96, 0xb5c0);
    rom_write16(0x2b18, 0x2500);
    rom_write16(0x2acc, 0xb510);
    rom_write16(0x2cfc, 0xed51);
    rom_write16(0x2cfe, 0x6487);
    rom_write16(0x3854, 0xb500);
    rom_write16(0x38d8, 0x4649);
    rom_write16(0x389c, 0x4659);

    /* Pointers at 0x14/0x16/0x18 */
    rom_write16(ROM_FUNC_TABLE_PTR, 0x0100);
    rom_write16(ROM_DATA_TABLE_PTR, 0x0180);
    rom_write16(ROM_LOOKUP_FN_PTR,  0x0201);

    /* Build tables */
    rom_build_func_table();
    rom_build_data_table();

    /* Place Thumb code stubs */
    rom_place_lookup_fn();
    rom_place_memcpy();
    rom_place_memset();
    rom_place_popcount();
    rom_place_clz();
    rom_place_ctz();
    rom_place_reverse_stub();
    rom_place_flash_stubs();
    rom_place_float_double_tables();

    fprintf(stderr, "[ROM] Initialized function table with 15 entries + float/double tables\n");
}

/* ========================================================================
 * ROM Function Interception
 *
 * Called from cpu_step before executing an instruction at a ROM address.
 * Handles: float/double operations (native C), flash erase/program.
 * Returns 1 if intercepted (caller should skip normal execution).
 * ======================================================================== */

/* Helper: reinterpret uint32_t as float */
static inline float u2f(uint32_t u) { float f; memcpy(&f, &u, 4); return f; }
static inline uint32_t f2u(float f) { uint32_t u; memcpy(&u, &f, 4); return u; }

/* Helper: reinterpret uint32_t pair as double */
static inline double u2d(uint32_t lo, uint32_t hi) {
    uint64_t bits = (uint64_t)hi << 32 | lo;
    double d; memcpy(&d, &bits, 8); return d;
}
static inline void d2u(double d, uint32_t *lo, uint32_t *hi) {
    uint64_t bits; memcpy(&bits, &d, 8);
    *lo = (uint32_t)bits;
    *hi = (uint32_t)(bits >> 32);
}
/* H2: safe 2^n scale without UB for n>=31 (uses ldexp, saturates like HW) */
static inline float rom_scale_f(uint32_t n) {
    if (n > 60) n = 60;
    return ldexpf(1.0f, (int)n);
}
static inline double rom_scale_d(uint32_t n) {
    if (n > 60) n = 60;
    return ldexp(1.0, (int)n);
}

/* Set NZCV from a 3-way float comparison (cmp: -1 a<b, 0 a==b, 1 a>b,
 * 2 unordered/NaN) for the ROM fcmp_fast/fcmp_basic slots, whose
 * result is delivered in the CPSR flags. */
static void rom_set_cmp_flags(int cmp) {
    uint32_t f = cpu.xpsr & ~0xF0000000u;
    if (cmp == 0)       f |= 0x60000000u; /* Z|C */
    else if (cmp < 0)   f |= 0x80000000u; /* N */
    else if (cmp == 1)  f |= 0x20000000u; /* C */
    else                f |= 0x50000000u; /* unordered: Z|V */
    cpu.xpsr = f;
}

static int rom_cmp_f(float a, float b) {
    if (a != a || b != b) return 2;
    if (a < b) return -1;
    if (a > b) return 1;
    return 0;
}

static int rom_cmp_d(double a, double b) {
    if (a != a || b != b) return 2;
    if (a < b) return -1;
    if (a > b) return 1;
    return 0;
}

static uint64_t rom_f2i64(double v) {
    if (v != v) return 0;
    if (v >= 9223372036854775807.0) return (uint64_t)INT64_MAX;
    if (v <= -9223372036854775808.0) return (uint64_t)INT64_MIN;
    return (uint64_t)(int64_t)v;
}

static uint64_t rom_f2u64(double v) {
    if (v != v || v <= 0) return 0;
    if (v >= 18446744073709551616.0) return UINT64_MAX;
    return (uint64_t)v;
}

static int rom_intercept_float(int idx) {
    float a, b, result;

    switch (idx) {
    case ROM_FLOAT_FCMP_FAST:
    case ROM_FLOAT_FCMP_FAST_FLAGS:
        a = u2f(cpu.r[0]); b = u2f(cpu.r[1]);
        rom_set_cmp_flags(rom_cmp_f(a, b));
        if (idx == ROM_FLOAT_FCMP_FAST_FLAGS)
            cpu.r[0] = cpu.xpsr & 0xF0000000u;
        return 1;
    case ROM_FLOAT_FADD:
        a = u2f(cpu.r[0]); b = u2f(cpu.r[1]);
        cpu.r[0] = f2u(a + b);
        return 1;
    case ROM_FLOAT_FSUB:
        a = u2f(cpu.r[0]); b = u2f(cpu.r[1]);
        cpu.r[0] = f2u(a - b);
        return 1;
    case ROM_FLOAT_FMUL:
        a = u2f(cpu.r[0]); b = u2f(cpu.r[1]);
        cpu.r[0] = f2u(a * b);
        return 1;
    case ROM_FLOAT_FDIV:
        a = u2f(cpu.r[0]); b = u2f(cpu.r[1]);
        cpu.r[0] = f2u(a / b);
        return 1;
    case ROM_FLOAT_FSQRT:
        a = u2f(cpu.r[0]);
        cpu.r[0] = f2u(sqrtf(a));
        return 1;
    case ROM_FLOAT_FLOAT2INT:
        a = u2f(cpu.r[0]);
        cpu.r[0] = (uint32_t)(int32_t)a;
        return 1;
    case ROM_FLOAT_FLOAT2FIX:
        a = u2f(cpu.r[0]);
        result = a * rom_scale_f(cpu.r[1]);
        cpu.r[0] = (uint32_t)(int32_t)result;
        return 1;
    case ROM_FLOAT_FLOAT2UINT:
        a = u2f(cpu.r[0]);
        cpu.r[0] = (a < 0) ? 0 : (uint32_t)a;
        return 1;
    case ROM_FLOAT_FLOAT2UFIX:
        a = u2f(cpu.r[0]);
        result = a * rom_scale_f(cpu.r[1]);
        cpu.r[0] = (result < 0) ? 0 : (uint32_t)result;
        return 1;
    case ROM_FLOAT_INT2FLOAT:
        cpu.r[0] = f2u((float)(int32_t)cpu.r[0]);
        return 1;
    case ROM_FLOAT_FIX2FLOAT:
        cpu.r[0] = f2u((float)(int32_t)cpu.r[0] / rom_scale_f(cpu.r[1]));
        return 1;
    case ROM_FLOAT_UINT2FLOAT:
        cpu.r[0] = f2u((float)cpu.r[0]);
        return 1;
    case ROM_FLOAT_UFIX2FLOAT:
        cpu.r[0] = f2u((float)cpu.r[0] / rom_scale_f(cpu.r[1]));
        return 1;
    case ROM_FLOAT_FCOS:
        cpu.r[0] = f2u(cosf(u2f(cpu.r[0])));
        return 1;
    case ROM_FLOAT_FSIN:
        cpu.r[0] = f2u(sinf(u2f(cpu.r[0])));
        return 1;
    case ROM_FLOAT_FTAN:
        cpu.r[0] = f2u(tanf(u2f(cpu.r[0])));
        return 1;
    case ROM_FLOAT_FEXP:
        cpu.r[0] = f2u(expf(u2f(cpu.r[0])));
        return 1;
    case ROM_FLOAT_FLN:
        cpu.r[0] = f2u(logf(u2f(cpu.r[0])));
        return 1;
    /* ---- V2-only slots (ROM version >= 2 tables) ---- */
    case ROM_FLOAT_FCMP_BASIC:
        a = u2f(cpu.r[0]); b = u2f(cpu.r[1]);
        rom_set_cmp_flags(rom_cmp_f(a, b));
        return 1;
    case ROM_FLOAT_FATAN2:
        cpu.r[0] = f2u(atan2f(u2f(cpu.r[0]), u2f(cpu.r[1])));
        return 1;
    case ROM_FLOAT_INT642FLOAT: {
        int64_t v = (int64_t)(((uint64_t)cpu.r[1] << 32) | cpu.r[0]);
        cpu.r[0] = f2u((float)v);
        return 1;
    }
    case ROM_FLOAT_FIX642FLOAT: {
        int64_t v = (int64_t)(((uint64_t)cpu.r[1] << 32) | cpu.r[0]);
        cpu.r[0] = f2u((float)((double)v / rom_scale_d(cpu.r[2])));
        return 1;
    }
    case ROM_FLOAT_UINT642FLOAT: {
        uint64_t v = ((uint64_t)cpu.r[1] << 32) | cpu.r[0];
        cpu.r[0] = f2u((float)v);
        return 1;
    }
    case ROM_FLOAT_UFIX642FLOAT: {
        uint64_t v = ((uint64_t)cpu.r[1] << 32) | cpu.r[0];
        cpu.r[0] = f2u((float)((double)v / rom_scale_d(cpu.r[2])));
        return 1;
    }
    case ROM_FLOAT_FLOAT2INT64: {
        uint64_t v = rom_f2i64((double)u2f(cpu.r[0]));
        cpu.r[0] = (uint32_t)v;
        cpu.r[1] = (uint32_t)(v >> 32);
        return 1;
    }
    case ROM_FLOAT_FLOAT2FIX64: {
        double v = (double)u2f(cpu.r[0]) * rom_scale_d(cpu.r[1]);
        uint64_t r = rom_f2i64(v);
        cpu.r[0] = (uint32_t)r;
        cpu.r[1] = (uint32_t)(r >> 32);
        return 1;
    }
    case ROM_FLOAT_FLOAT2UINT64: {
        uint64_t v = rom_f2u64((double)u2f(cpu.r[0]));
        cpu.r[0] = (uint32_t)v;
        cpu.r[1] = (uint32_t)(v >> 32);
        return 1;
    }
    case ROM_FLOAT_FLOAT2UFIX64: {
        double v = (double)u2f(cpu.r[0]) * rom_scale_d(cpu.r[1]);
        uint64_t r = rom_f2u64(v);
        cpu.r[0] = (uint32_t)r;
        cpu.r[1] = (uint32_t)(r >> 32);
        return 1;
    }
    case ROM_FLOAT_FLOAT2DOUBLE:
        d2u((double)u2f(cpu.r[0]), &cpu.r[0], &cpu.r[1]);
        return 1;
    default:
        return 0;
    }
}

static int rom_intercept_double(int idx) {
    double a, b, result;

    switch (idx) {
    case ROM_FLOAT_FADD:
        a = u2d(cpu.r[0], cpu.r[1]); b = u2d(cpu.r[2], cpu.r[3]);
        d2u(a + b, &cpu.r[0], &cpu.r[1]);
        return 1;
    case ROM_FLOAT_FSUB:
        a = u2d(cpu.r[0], cpu.r[1]); b = u2d(cpu.r[2], cpu.r[3]);
        d2u(a - b, &cpu.r[0], &cpu.r[1]);
        return 1;
    case ROM_FLOAT_FMUL:
        a = u2d(cpu.r[0], cpu.r[1]); b = u2d(cpu.r[2], cpu.r[3]);
        d2u(a * b, &cpu.r[0], &cpu.r[1]);
        return 1;
    case ROM_FLOAT_FDIV:
        a = u2d(cpu.r[0], cpu.r[1]); b = u2d(cpu.r[2], cpu.r[3]);
        d2u(a / b, &cpu.r[0], &cpu.r[1]);
        return 1;
    case ROM_FLOAT_FSQRT:
        a = u2d(cpu.r[0], cpu.r[1]);
        d2u(sqrt(a), &cpu.r[0], &cpu.r[1]);
        return 1;
    case ROM_FLOAT_FLOAT2INT:
        a = u2d(cpu.r[0], cpu.r[1]);
        cpu.r[0] = (uint32_t)(int32_t)a;
        return 1;
    case ROM_FLOAT_FLOAT2FIX:
        a = u2d(cpu.r[0], cpu.r[1]);
        result = a * rom_scale_d(cpu.r[2]);
        cpu.r[0] = (uint32_t)(int32_t)result;
        return 1;
    case ROM_FLOAT_FLOAT2UINT:
        a = u2d(cpu.r[0], cpu.r[1]);
        cpu.r[0] = (a < 0) ? 0 : (uint32_t)a;
        return 1;
    case ROM_FLOAT_FLOAT2UFIX:
        a = u2d(cpu.r[0], cpu.r[1]);
        result = a * rom_scale_d(cpu.r[2]);
        cpu.r[0] = (result < 0) ? 0 : (uint32_t)result;
        return 1;
    case ROM_FLOAT_INT2FLOAT:
        d2u((double)(int32_t)cpu.r[0], &cpu.r[0], &cpu.r[1]);
        return 1;
    case ROM_FLOAT_FIX2FLOAT:
        d2u((double)(int32_t)cpu.r[0] / rom_scale_d(cpu.r[1]),
            &cpu.r[0], &cpu.r[1]);
        return 1;
    case ROM_FLOAT_UINT2FLOAT:
        d2u((double)cpu.r[0], &cpu.r[0], &cpu.r[1]);
        return 1;
    case ROM_FLOAT_UFIX2FLOAT:
        d2u((double)cpu.r[0] / rom_scale_d(cpu.r[1]),
            &cpu.r[0], &cpu.r[1]);
        return 1;
    case ROM_FLOAT_FCOS:
        d2u(cos(u2d(cpu.r[0], cpu.r[1])), &cpu.r[0], &cpu.r[1]);
        return 1;
    case ROM_FLOAT_FSIN:
        d2u(sin(u2d(cpu.r[0], cpu.r[1])), &cpu.r[0], &cpu.r[1]);
        return 1;
    case ROM_FLOAT_FTAN:
        d2u(tan(u2d(cpu.r[0], cpu.r[1])), &cpu.r[0], &cpu.r[1]);
        return 1;
    case ROM_FLOAT_FEXP:
        d2u(exp(u2d(cpu.r[0], cpu.r[1])), &cpu.r[0], &cpu.r[1]);
        return 1;
    case ROM_FLOAT_FLN:
        d2u(log(u2d(cpu.r[0], cpu.r[1])), &cpu.r[0], &cpu.r[1]);
        return 1;
    /* ---- V2-only slots (sd_table shares the SF offsets) ---- */
    case ROM_FLOAT_FCMP_FAST:
    case ROM_FLOAT_FCMP_FAST_FLAGS:
    case ROM_FLOAT_FCMP_BASIC:
        rom_set_cmp_flags(rom_cmp_d(u2d(cpu.r[0], cpu.r[1]),
                                    u2d(cpu.r[2], cpu.r[3])));
        if (idx == ROM_FLOAT_FCMP_FAST_FLAGS)
            cpu.r[0] = cpu.xpsr & 0xF0000000u;
        return 1;
    case ROM_FLOAT_FATAN2:
        d2u(atan2(u2d(cpu.r[0], cpu.r[1]), u2d(cpu.r[2], cpu.r[3])),
            &cpu.r[0], &cpu.r[1]);
        return 1;
    case ROM_FLOAT_INT642FLOAT: {
        int64_t v = (int64_t)(((uint64_t)cpu.r[1] << 32) | cpu.r[0]);
        d2u((double)v, &cpu.r[0], &cpu.r[1]);
        return 1;
    }
    case ROM_FLOAT_FIX642FLOAT: {
        int64_t v = (int64_t)(((uint64_t)cpu.r[1] << 32) | cpu.r[0]);
        d2u((double)v / rom_scale_d(cpu.r[2]), &cpu.r[0], &cpu.r[1]);
        return 1;
    }
    case ROM_FLOAT_UINT642FLOAT: {
        uint64_t v = ((uint64_t)cpu.r[1] << 32) | cpu.r[0];
        d2u((double)v, &cpu.r[0], &cpu.r[1]);
        return 1;
    }
    case ROM_FLOAT_UFIX642FLOAT: {
        uint64_t v = ((uint64_t)cpu.r[1] << 32) | cpu.r[0];
        d2u((double)v / rom_scale_d(cpu.r[2]), &cpu.r[0], &cpu.r[1]);
        return 1;
    }
    case ROM_FLOAT_FLOAT2INT64: {
        uint64_t v = rom_f2i64(u2d(cpu.r[0], cpu.r[1]));
        cpu.r[0] = (uint32_t)v;
        cpu.r[1] = (uint32_t)(v >> 32);
        return 1;
    }
    case ROM_FLOAT_FLOAT2FIX64: {
        double v = u2d(cpu.r[0], cpu.r[1]) * rom_scale_d(cpu.r[2]);
        uint64_t r = rom_f2i64(v);
        cpu.r[0] = (uint32_t)r;
        cpu.r[1] = (uint32_t)(r >> 32);
        return 1;
    }
    case ROM_FLOAT_FLOAT2UINT64: {
        uint64_t v = rom_f2u64(u2d(cpu.r[0], cpu.r[1]));
        cpu.r[0] = (uint32_t)v;
        cpu.r[1] = (uint32_t)(v >> 32);
        return 1;
    }
    case ROM_FLOAT_FLOAT2UFIX64: {
        double v = u2d(cpu.r[0], cpu.r[1]) * rom_scale_d(cpu.r[2]);
        uint64_t r = rom_f2u64(v);
        cpu.r[0] = (uint32_t)r;
        cpu.r[1] = (uint32_t)(r >> 32);
        return 1;
    }
    case ROM_FLOAT_FLOAT2DOUBLE: /* DOUBLE2FLOAT in sd_table */
        cpu.r[0] = f2u((float)u2d(cpu.r[0], cpu.r[1]));
        return 1;
    default:
        return 0;
    }
}

static int rom_intercept_flash(uint32_t pc) {
    if (pc == ROM_FLASH_RANGE_ERASE_ADDR) {
        uint32_t offs = cpu.r[0];
        uint32_t count = cpu.r[1];
        if (offs < FLASH_SIZE_MAX && count <= FLASH_SIZE_MAX - offs) {
            /* Harness flash-op counting/cut (returns 1 = power cut:
             * abort this op untouched, run loop power-cycles). */
            if (!harness_flash_op_begin(FLASH_OP_ERASE, offs, count)) {
                pthread_mutex_lock(&fuse_flash_mutex);
                memset(&cpu.flash[offs], 0xFF, count);
                flash_persist_sync(offs, count);
                pthread_mutex_unlock(&fuse_flash_mutex);
            }
        }
        return 1;
    }

    if (pc == ROM_FLASH_RANGE_PROGRAM_ADDR) {
        uint32_t offs = cpu.r[0];
        uint32_t src = cpu.r[1];
        uint32_t count = cpu.r[2];
        { /* PICOEMU_FLASH_PROG_DUMP=1: hexdump guest program buffers
           * (e.g. lfs superblock block_size/block_count diagnosis). */
            static int pd = -1;
            if (pd < 0) pd = getenv("PICOEMU_FLASH_PROG_DUMP") ? 1 : 0;
            if (pd) {
                fprintf(stderr, "[FLASH-PROG] off=0x%08x src=0x%08x n=%u:", offs, src, count);
                uint32_t dn = count < 64 ? count : 64;
                for (uint32_t i = 0; i < dn; i++) fprintf(stderr, " %02x", mem_read8(src + i));
                fprintf(stderr, "\n");
            }
        }
        if (offs < FLASH_SIZE_MAX && count <= FLASH_SIZE_MAX - offs) {
            if (!harness_flash_op_begin(FLASH_OP_PROGRAM, offs, count)) {
                pthread_mutex_lock(&fuse_flash_mutex);
                for (uint32_t i = 0; i < count; i++) {
                    cpu.flash[offs + i] = mem_read8(src + i);
                }
                flash_persist_sync(offs, count);
                pthread_mutex_unlock(&fuse_flash_mutex);
            }
        }
        return 1;
    }

    return 0;
}

int rom_intercept(uint32_t pc) {
    /* Optional trace (PICOEMU_ROM_TRACE=1): large ROM memcpy/memset
     * calls and flash_range_erase/program, with caller LR. */
    {
        static int rom_tr = -1;
        if (rom_tr < 0) rom_tr = getenv("PICOEMU_ROM_TRACE") ? 1 : 0;
        if (rom_tr && ((pc == 0x0300 || pc == 0x0320) && cpu.r[2] > 4096)) {
            fprintf(stderr, "[ROM-TRACE] pc=%04x %s dst=%08x src/val=%08x n=%u lr=%08x step=%llu\n",
                    pc, pc == 0x0300 ? "memcpy" : "memset", cpu.r[0], cpu.r[1], cpu.r[2],
                    cpu.r[14], (unsigned long long)cpu.step_count);
        } else if (rom_tr && (pc == ROM_FLASH_RANGE_ERASE_ADDR ||
                              pc == ROM_FLASH_RANGE_PROGRAM_ADDR)) {
            fprintf(stderr, "[ROM-TRACE] flash pc=%04x r0=%08x r1=%08x r2=%08x lr=%08x step=%llu\n",
                    pc, cpu.r[0], cpu.r[1], cpu.r[2], cpu.r[14],
                    (unsigned long long)cpu.step_count);
        }
    }
    /* reverse32 interception at 0x03A0: full bit reversal of r0
     * (bootrom 'R3' routine; SDK __rev dispatches here). */
    if (pc == 0x03A0) {
        uint32_t v = cpu.r[0];
        v = ((v & 0x55555555u) << 1) | ((v >> 1) & 0x55555555u);
        v = ((v & 0x33333333u) << 2) | ((v >> 2) & 0x33333333u);
        v = ((v & 0x0F0F0F0Fu) << 4) | ((v >> 4) & 0x0F0F0F0Fu);
        v = ((v & 0x00FF00FFu) << 8) | ((v >> 8) & 0x00FF00FFu);
        v = (v << 16) | (v >> 16);
        cpu.r[0] = v;
        cpu.r[15] = cpu.r[14] & ~1u;
        cpu.step_count++;
        return 1;
    }

    /* Float function interception (4-byte stub stride, V1 order) */
    if (pc >= ROM_FLOAT_FUNC_BASE &&
        pc < ROM_FLOAT_FUNC_BASE + ROM_FLOAT_FUNC_COUNT * 4) {
        int idx = (pc - ROM_FLOAT_FUNC_BASE) / 4;
        if (rom_intercept_float(idx)) {
            /* Simulate BX LR */
            cpu.r[15] = cpu.r[14] & ~1u;
            cpu.step_count++;
            return 1;
        }
    }

    /* Double function interception (4-byte stub stride, V1 order) */
    if (pc >= ROM_DOUBLE_FUNC_BASE &&
        pc < ROM_DOUBLE_FUNC_BASE + ROM_DOUBLE_FUNC_COUNT * 4) {
        int idx = (pc - ROM_DOUBLE_FUNC_BASE) / 4;
        if (rom_intercept_double(idx)) {
            cpu.r[15] = cpu.r[14] & ~1u;
            cpu.step_count++;
            return 1;
        }
    }

    /* Flash function interception */
    if (pc == ROM_FLASH_RANGE_ERASE_ADDR ||
        pc == ROM_FLASH_RANGE_PROGRAM_ADDR) {
        if (rom_intercept_flash(pc)) {
            /* Let the BX LR execute normally */
            return 0;
        }
    }

    /* RP2350 get_sys_info ('GS') stub at 0x07E8 (new) / 0x07D8, 0x0750 (legacy) */
    if (membus_rp2350_mode && (pc == 0x07E8 || pc == 0x07D8 || pc == 0x07C8 || pc == 0x0750)) {
        /* r0 = out_addr, r1 = out_words, r2 = flags.
         * Honor the flag mask like silicon: only the requested groups
         * are written (word 0 echoes the request flags). The old stub
         * always wrote all 18 words, so a 9-word CHIP_INFO caller
         * (pico_get_unique_board_id) overran its stack buffer and the
         * derived MAC/board-ID came out as garbage (M33 DHCP DISCOVER
         * chaddr 02:01:23:52:00:01 never matched the OFFER path). */
        uint32_t out_addr = cpu.r[0];
        uint32_t out_words = cpu.r[1];
        uint32_t flags = cpu.r[2];
        uint32_t buf[16];
        uint32_t count = 0;
        buf[count++] = flags;
        if (flags & 0x0001u) {  /* SYS_INFO_CHIP_INFO */
            buf[count++] = 0x00000000; /* package */
            buf[count++] = 0x23500001; /* device_id_lo */
            buf[count++] = 0x00000001; /* device_id_hi */
        }
        if (flags & 0x0002u) buf[count++] = 0x00000B08; /* CRITICAL */
        if (flags & 0x0004u) buf[count++] = 0x01000200; /* CPU_INFO */
        if (flags & 0x0008u) buf[count++] = 0x0000A204; /* FLASH_DEV_INFO */
        if (flags & 0x0010u) {  /* BOOT_RANDOM */
            buf[count++] = 0x2350C0DE;
            buf[count++] = 0x12345678;
            buf[count++] = 0x89ABCDEF;
            buf[count++] = 0x0BADF00D;
        }
        if (flags & 0x0020u) {  /* NONCE */
            buf[count++] = 0x10203040;
            buf[count++] = 0x50607080;
        }
        if (flags & 0x0040u) {  /* BOOT_INFO */
            buf[count++] = 0x00000000;
            buf[count++] = 0x00000000;
            buf[count++] = 0x00000000;
            buf[count++] = 0x00000000;
        }
        /* Cap writes to caller's buffer size to avoid stack corruption */
        if (count > out_words) count = out_words;
        for (uint32_t i = 0; i < count; i++) {
            mem_write32(out_addr + i * 4, buf[i]);
        }
        cpu.r[0] = count; /* return word count */
        cpu.r[15] = cpu.r[14] & ~1u; /* BX LR */
        cpu.step_count++;
        return 1;
    }

    /* RP2350 reboot ('RB') stub at 0x07EA (new) / 0x07DA, 0x0752 (legacy) */
    if (membus_rp2350_mode && (pc == 0x07EA || pc == 0x07DA || pc == 0x07CA || pc == 0x0752)) {
        /* Reboot not implemented; trigger semihosting exit */
        semihost_exit_requested = 1;
        semihost_exit_code = 0;
        cpu.r[15] = 0xFFFFFFFF;
        return 1;
    }

    /* RP2350 get_partition_table_info ('GP') stub at 0x07EE.
     * r0 = out_buffer, r1 = out_buffer_word_size, r2 = flags.
     * Returns the word count, or a negative BOOTROM_ERROR_*. The PT
     * block is found by following the flash block chain (picobin.c),
     * so tables appended past the 4 KiB loader window resolve here
     * exactly as the bootrom's resident load does. With no picobin
     * block in flash at all (RAM/erased boot) and no prior LP call,
     * returns BOOTROM_ERROR_NO_DATA (-3) like silicon. */
    if (membus_rp2350_mode && pc == 0x07EE) {
        uint32_t out_addr = cpu.r[0];
        uint32_t out_words = cpu.r[1];
        uint32_t flags = cpu.r[2];
        /* Host scratch: the largest possible result (16 partitions x
         * 40 words + header) is well under this; the guest's own
         * word limit is passed to the helper, which errors before
         * writing more than that. */
        uint32_t *buf = (uint32_t *)malloc(4096 * sizeof(uint32_t));
        if (!buf) {
            cpu.r[0] = (uint32_t)PICOBIN_BOOTROM_ERROR_INSUFFICIENT_RESOURCES;
        } else {
            int has_block = 0;
            int rc = picobin_get_partition_table_info(cpu.flash, FLASH_SIZE_MAX,
                                                      buf, out_words, flags,
                                                      &has_block);
            if (rc == PICOBIN_BOOTROM_ERROR_NO_DATA || (!has_block && !rom_pt_loaded && rc >= 0)) {
                cpu.r[0] = (uint32_t)PICOBIN_BOOTROM_ERROR_NO_DATA;
            } else {
                if (rc > 0) {
                    for (int i = 0; i < rc; i++)
                        mem_write32(out_addr + (uint32_t)i * 4, buf[i]);
                }
                cpu.r[0] = (uint32_t)rc;
            }
            free(buf);
        }
        cpu.r[15] = cpu.r[14] & ~1u; /* BX LR */
        cpu.step_count++;
        return 1;
    }

    /* RP2350 load_partition_table ('LP') stub at 0x07F0.
     * r0 = workarea_base, r1 = workarea_size, r2 = force_reload.
     * The workarea is scratch on silicon (3264 bytes required); the
     * emulator parses at GP call time, so a large-enough area simply
     * marks the resident table loaded and returns BOOTROM_OK. */
    if (membus_rp2350_mode && pc == 0x07F0) {
        if (cpu.r[1] < PICOBIN_PT_LOAD_WORKAREA_REQUIRED) {
            cpu.r[0] = (uint32_t)PICOBIN_BOOTROM_ERROR_INSUFFICIENT_RESOURCES;
        } else {
            rom_pt_loaded = 1;
            cpu.r[0] = 0; /* BOOTROM_OK */
        }
        cpu.r[15] = cpu.r[14] & ~1u; /* BX LR */
        cpu.step_count++;
        return 1;
    }

    return 0;
}

/* ========================================================================
 * RP2350 ARM ROM Patch
 *
 * In RP2350/M33 mode, the ROM must use RP2350 format:
 * - Magic at 0x10: 'R','P',0x02 (vs RP2040 'M','u',0x01)
 * - 32-bit pointers at 0x14/0x18/0x1C (vs 16-bit)
 * - 32-bit function table entries (vs 16-bit)
 * - RP2350-specific function codes: get_sys_info ('GS'), reboot ('RB')
 *
 * Called from M33 init path after rom_init().
 * ======================================================================== */
void rom_patch_rp2350_arm(void) {
    rom_pt_loaded = 0;
    /* Patch magic to RP2350 format */
    rom_image[0x10] = 'R';
    rom_image[0x11] = 'P';
    rom_image[0x12] = 0x02;
    /* Bootrom version byte (datasheet Table 464: 2=A2, 3=A3, 4=A4).
     * SDK inline rom_func_lookup dispatches on it: version==2 -> the
     * lookup_val helper pointer at 0x16, otherwise the lookup_entry
     * pointer at 0x18. With 0x00 here, SDK 2.1-era firmware (rp2040-doom
     * defcon32) took the 0x18 path and BX'd into our RP2040-layout data
     * table at 0x0180, corrupting callee-saved regs in the init_array
     * loop and deadlocking on an uninitialised spinlock. Model A2. */
    rom_image[0x13] = 0x02;

    /* RP2350 ROM header pointers (datasheet Table 464):
     * 0x14-0x15: 16-bit pointer to ROM entry table → keep 0x0100
     * 0x16-0x17: 16-bit pointer to rom_table_lookup_val() → 0x0701
     *            (bx target selected by SDK when version byte 0x13 == 2)
     * 0x18-0x19: 16-bit pointer to rom_table_lookup_entry() → keep 0x0180
     *            (RP2040-layout data table; not dispatched to on A2) */
    rom_image[0x14] = 0x00;
    rom_image[0x15] = 0x01;
    rom_image[0x16] = 0x01;
    rom_image[0x17] = 0x07;
    rom_image[0x18] = 0x80;
    rom_image[0x19] = 0x01;
    rom_image[0x1A] = 0x00;
    rom_image[0x1B] = 0x00;
    rom_image[0x1C] = 0x00;
    rom_image[0x1D] = 0x00;
    rom_image[0x1E] = 0x00;
    rom_image[0x1F] = 0x00;

    /* Place 32-bit entry lookup at 0x0700. r0=requested code, r1=ignored.
     * Uses PC-relative load to get table base from literal at 0x0720. */
    rom_write16(0x0700, 0xB430); /* push {r4, r5} */
    rom_write16(0x0702, 0x4C07); /* ldr r4, [pc, #28]  ; -> 0x0720 */
    rom_write16(0x0704, 0x6825); /* ldr r5, [r4, #0]   ; entry code */
    rom_write16(0x0706, 0x2D00); /* cmp r5, #0 */
    rom_write16(0x0708, 0xD007); /* beq 0x071A          ; not found */
    rom_write16(0x070A, 0x42A8); /* cmp r0, r5          ; match? */
    rom_write16(0x070C, 0xD102); /* bne 0x0714          ; next */
    rom_write16(0x070E, 0x6860); /* ldr r0, [r4, #4]    ; func ptr */
    rom_write16(0x0710, 0xBC30); /* pop {r4, r5} */
    rom_write16(0x0712, 0x4770); /* bx lr */
    rom_write16(0x0714, 0x3408); /* adds r4, #8         ; next entry */
    rom_write16(0x0716, 0xE7F5); /* b 0x0704            ; loop */
    rom_write16(0x0718, 0xBF00); /* nop */
    rom_write16(0x071A, 0x2000); /* movs r0, #0         ; not found */
    rom_write16(0x071C, 0xBC30); /* pop {r4, r5} */
    rom_write16(0x071E, 0x4770); /* bx lr */

    /* Literal: table base at 0x0740 */
    rom_write16(0x0720, 0x0740);
    rom_write16(0x0722, 0x0000);

    /* Place RP2350 function table at 0x0740: entries [code(4)][addr(4)] */
    #define RP2350_ADD_FUNC(off, code, addr) do { \
        rom_write16((off),     (uint16_t)(code)); \
        rom_write16((off)+2,   0x0000);           \
        rom_write16((off)+4,   (uint16_t)(addr)); \
        rom_write16((off)+6,   0x0000);           \
    } while(0)

    uint32_t t = 0x0740;
    RP2350_ADD_FUNC(t, ROM_FUNC_MEMCPY,     0x0301); t += 8;
    RP2350_ADD_FUNC(t, ROM_FUNC_MEMCPY44,   0x0301); t += 8;
    RP2350_ADD_FUNC(t, ROM_FUNC_MEMSET,     0x0321); t += 8;
    RP2350_ADD_FUNC(t, ROM_FUNC_MEMSET4,    0x0321); t += 8;
    RP2350_ADD_FUNC(t, ROM_FUNC_POPCOUNT32, 0x0341); t += 8;
    RP2350_ADD_FUNC(t, ROM_FUNC_CLZ32,      0x0361); t += 8;
    RP2350_ADD_FUNC(t, ROM_FUNC_CTZ32,      0x0381); t += 8;
    RP2350_ADD_FUNC(t, ROM_FUNC_REVERSE32,  0x03A1); t += 8;
    RP2350_ADD_FUNC(t, ROM_FUNC_CONNECT_INTERNAL_FLASH, 0x03B1); t += 8;
    RP2350_ADD_FUNC(t, ROM_FUNC_FLASH_EXIT_XIP,         0x03B5); t += 8;
    RP2350_ADD_FUNC(t, ROM_FUNC_FLASH_RANGE_ERASE,      0x03B9); t += 8;
    RP2350_ADD_FUNC(t, ROM_FUNC_FLASH_RANGE_PROGRAM,    0x03BD); t += 8;
    RP2350_ADD_FUNC(t, ROM_FUNC_FLASH_FLUSH_CACHE,      0x03C1); t += 8;
    RP2350_ADD_FUNC(t, ROM_FUNC_FLASH_ENTER_CMD_XIP,    0x03C5); t += 8;
    RP2350_ADD_FUNC(t, ROM_FUNC_RESET_USB_BOOT,         0x03C9); t += 8;
    RP2350_ADD_FUNC(t, 0x5347 /* GS */, 0x07E9); t += 8;
    RP2350_ADD_FUNC(t, ROM_FUNC_REBOOT /* RB (0x4252) */, 0x07EB); t += 8;
    RP2350_ADD_FUNC(t, ROM_FUNC_BOOTROM_STATE_RESET /* SR */, 0x07ED); t += 8;
    /* 'FD' FLASH_DEVINFO16 data (pico-sdk flash_devinfo_ptr()): lookup
     * returns the address of a ROM pointer literal, which points at the
     * devinfo16 word. Missing here made Zephyr's flash driver assert()
     * (abort -> SVC #2 kernel oops -> CPU halt) on first flash access. */
    RP2350_ADD_FUNC(t, ROM_DATA_FLASH_DEVINFO16_PTR, 0x0724); t += 8;
    RP2350_ADD_FUNC(t, ROM_FUNC_GET_PARTITION_TABLE_INFO /* GP */, 0x07EF); t += 8;
    RP2350_ADD_FUNC(t, ROM_FUNC_LOAD_PARTITION_TABLE /* LP */, 0x07F1); t += 8;
    /* End marker */
    rom_write16(t,     0x0000); rom_write16(t+2, 0x0000);
    rom_write16(t+4,   0x0000); rom_write16(t+6, 0x0000);
    #undef RP2350_ADD_FUNC

    /* FLASH_DEVINFO16 pointer literal (0x0724) -> word (0x0728):
     * CS0 size code 0xA (4MB, bits 11:8), CS1 NONE (bits 15:12),
     * D8H erase supported (bit 7) — mirrors rv_rom_flash_devinfo_word()
     * for RP2350_FLASH_DEFAULT (4MB) in the RISC-V bootrom. */
    rom_write16(0x0724, 0x0728); rom_write16(0x0726, 0x0000);
    rom_write16(0x0728, 0x0A80);

    /* Place stub functions outside table range, after the end marker
     * (table now ends at 0x07E0; was 0x07D8..7DC until the GP/LP entries
     * needed their slots, before that 0x0750/0x0752 inside the table) */
    rom_write16(0x07E8, 0x4770);  /* bx lr - get_sys_info */
    rom_write16(0x07EA, 0x4770);  /* bx lr - reboot */
    rom_write16(0x07EC, 0x4770);  /* bx lr - bootrom_state_reset (no-op: no secure state) */
    rom_write16(0x07EE, 0x4770);  /* bx lr - get_partition_table_info */
    rom_write16(0x07F0, 0x4770);  /* bx lr - load_partition_table */
}

/* Read from ROM */
uint32_t rom_read32(uint32_t addr) {
    uint32_t off = addr & (ROM_SIZE - 1);
    if (off + 3 >= ROM_SIZE) return 0;
    return rom_image[off] |
           ((uint32_t)rom_image[off + 1] << 8) |
           ((uint32_t)rom_image[off + 2] << 16) |
           ((uint32_t)rom_image[off + 3] << 24);
}

uint16_t rom_read16(uint32_t addr) {
    uint32_t off = addr & (ROM_SIZE - 1);
    if (off + 1 < ROM_SIZE) {
        return rom_image[off] | ((uint16_t)rom_image[off + 1] << 8);
    }
    return 0;
}

uint8_t rom_read8(uint32_t addr) {
    uint32_t off = addr & (ROM_SIZE - 1);
    if (off < ROM_SIZE) {
        return rom_image[off];
    }
    return 0;
}
