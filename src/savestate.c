/* Save-states: serialize/restore full machine state (rp2350js-style
 * chip.serialize). Format "PES1": header {magic, version, arch flags,
 * section count} then sections {fourcc, u32 len, payload...}.
 * Sections: CPU0 (cpu_state_t minus flash/ram arrays), CORE (both
 * dual cores + shared ram + spinlocks), MEMR (single-core RAM),
 * MEMD (per-core RAM), FLASH (only when dirty vs pristine copy),
 * TICK (timer_state), DMA, NVIC, UART, SPI, I2C, PWM, GPIO, XRAM
 * (XIP SRAM), END. Sizes are recorded so the format tolerates struct
 * growth across versions (load clamps to min(slot, saved)). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stddef.h>
#include "emulator.h"
#include "timer.h"
#include "dma.h"
#include "nvic.h"
#include "uart.h"
#include "spi.h"
#include "i2c.h"
#include "pwm.h"
#include "gpio.h"

/* Sections larger than this are skipped on load with a warning. */
#define SS_MAX_SECTION (32u * 1024u * 1024u)

typedef struct {
    uint8_t *buf;
    size_t len, cap;
} ss_buf_t;

static int ss_put(ss_buf_t *b, const void *p, size_t n) {
    if (b->len + n > b->cap) {
        size_t nc = (b->len + n) * 2 + 65536;
        uint8_t *nb = realloc(b->buf, nc);
        if (!nb) return 0;
        b->buf = nb;
        b->cap = nc;
    }
    memcpy(b->buf + b->len, p, n);
    b->len += n;
    return 1;
}

static int ss_section(ss_buf_t *b, const char tag[4], const void *p, size_t n) {
    uint32_t len = (uint32_t)n;
    if (!ss_put(b, tag, 4)) return 0;
    if (!ss_put(b, &len, 4)) return 0;
    return ss_put(b, p, n);
}

/* Pristine flash copy taken at first save; FLASH section emitted
 * only when current flash differs (keeps states small, ~0.3-0.6MiB
 * class like rp2350js). */
static uint8_t *ss_flash_pristine;
static void ss_snapshot_flash(void) {
    if (!ss_flash_pristine) {
        ss_flash_pristine = malloc(FLASH_SIZE_MAX);
        if (ss_flash_pristine)
            memcpy(ss_flash_pristine, cpu.flash, FLASH_SIZE_MAX);
    }
}

size_t savestate_size(void) {
    /* Measure with a probe save into a scratch buffer sized
     * conservatively (sections are deterministic; RAM dominates). */
    static uint8_t probe[1 << 20];
    /* FLASH section may appear when flash is dirty (up to 16MiB);
     * size() must be exact enough for callers allocating that much:
     * compute components directly instead of probing. */
    size_t n = 16; /* header */
    n += 8 + (sizeof(cpu_state_t) - offsetof(cpu_state_t, r));
    n += 8 + sizeof(cores);
    if (num_active_cores <= 1) {
        n += 8 + RAM_SIZE;
    } else {
        n += 8 + sizeof(cores[0].ram) * NUM_CORES;
        n += 8 + sizeof(shared_ram);
    }
    ss_snapshot_flash();
    if (ss_flash_pristine &&
        memcmp(ss_flash_pristine, cpu.flash, FLASH_SIZE_MAX) != 0)
        n += 8 + FLASH_SIZE_MAX;
    n += 8 + sizeof(timer_state);
    n += 8 + sizeof(dma_state);
    n += 8 + sizeof(nvic_states);
    n += 8 + sizeof(uart_state);
    n += 8 + sizeof(spi_state);
    n += 8 + sizeof(i2c_state);
    n += 8 + sizeof(pwm_state);
    n += 8 + sizeof(gpio_state);
    n += 8 + XIP_SRAM_SIZE;
    n += 8; /* END */
    (void)probe;
    return n;
}

int savestate_save(void *out, size_t cap, size_t *out_len) {
    ss_buf_t b = {0};
    uint8_t hdr[16] = {'P','E','S','1', 1,0,0,0,
                       (uint8_t)(membus_rp2350_mode ? 1 : 0), 0,0,0, 0,0,0,0};
    if (!ss_put(&b, hdr, 16)) { free(b.buf); return 0; }
    {
        const uint8_t *base = (const uint8_t *)&cpu;
        size_t off = offsetof(cpu_state_t, r);
        if (!ss_section(&b, "CPU0", base + off, sizeof(cpu_state_t) - off)) goto fail;
    }
    if (!ss_section(&b, "CORE", cores, sizeof(cores))) goto fail;
    if (num_active_cores <= 1) {
        uint32_t len = RAM_SIZE;
        if (!ss_put(&b, "MEMR", 4) || !ss_put(&b, &len, 4) ||
            !ss_put(&b, cpu.ram, RAM_SIZE)) goto fail;
    } else {
        uint32_t len = (uint32_t)sizeof(cores[0].ram) * NUM_CORES;
        if (!ss_put(&b, "MEMD", 4) || !ss_put(&b, &len, 4)) goto fail;
        for (int i = 0; i < NUM_CORES; i++)
            if (!ss_put(&b, cores[i].ram, sizeof(cores[i].ram))) goto fail;
        uint32_t sl = (uint32_t)sizeof(shared_ram);
        if (!ss_put(&b, "SHRD", 4) || !ss_put(&b, &sl, 4) ||
            !ss_put(&b, shared_ram, sizeof(shared_ram))) goto fail;
    }
    ss_snapshot_flash();
    if (ss_flash_pristine &&
        memcmp(ss_flash_pristine, cpu.flash, FLASH_SIZE_MAX) != 0 &&
        !ss_section(&b, "FLSH", cpu.flash, FLASH_SIZE_MAX)) goto fail;
    if (!ss_section(&b, "TICK", &timer_state, sizeof(timer_state))) goto fail;
    if (!ss_section(&b, "DMA ", &dma_state, sizeof(dma_state))) goto fail;
    if (!ss_section(&b, "NVIC", nvic_states, sizeof(nvic_states))) goto fail;
    if (!ss_section(&b, "UART", uart_state, sizeof(uart_state))) goto fail;
    if (!ss_section(&b, "SPI ", spi_state, sizeof(spi_state))) goto fail;
    if (!ss_section(&b, "I2C ", i2c_state, sizeof(i2c_state))) goto fail;
    if (!ss_section(&b, "PWM ", &pwm_state, sizeof(pwm_state))) goto fail;
    if (!ss_section(&b, "GPIO", &gpio_state, sizeof(gpio_state))) goto fail;
    {
        extern uint8_t *membus_xip_sram(void);
        if (!ss_section(&b, "XRAM", membus_xip_sram(), XIP_SRAM_SIZE)) goto fail;
    }
    if (!ss_section(&b, "END ", "", 0)) goto fail;
    if (b.len > cap) { free(b.buf); return 0; }
    memcpy(out, b.buf, b.len);
    if (out_len) *out_len = b.len;
    free(b.buf);
    return 1;
fail:
    free(b.buf);
    return 0;
}

int savestate_load(const void *in, size_t len) {
    const uint8_t *p = (const uint8_t *)in;
    if (len < 16 || memcmp(p, "PES1", 4) != 0) return 0;
    if (p[4] != 1) return 0; /* version */
    p += 16; len -= 16;
    int saw_end = 0;
    while (len >= 8) {
        char tag[5];
        memcpy(tag, p, 4); tag[4] = 0;
        uint32_t slen;
        memcpy(&slen, p + 4, 4);
        p += 8; len -= 8;
        if (slen > len) return 0;
        if (slen > SS_MAX_SECTION) { p += slen; len -= slen; continue; }
        if (!memcmp(tag, "END ", 4)) { saw_end = 1; break; }
        else if (!memcmp(tag, "CPU0", 4)) {
            size_t off = offsetof(cpu_state_t, r);
            size_t dst = sizeof(cpu_state_t) - off;
            memcpy((uint8_t *)&cpu + off, p, slen < dst ? slen : dst);
        } else if (!memcmp(tag, "CORE", 4)) {
            memcpy(cores, p, slen < sizeof(cores) ? slen : sizeof(cores));
        } else if (!memcmp(tag, "MEMR", 4)) {
            memcpy(cpu.ram, p, slen < RAM_SIZE ? slen : RAM_SIZE);
            /* keep RAM pointer binding used by membus single path */
            mem_set_ram_ptr(cpu.ram, RAM_BASE, RAM_SIZE);
        } else if (!memcmp(tag, "MEMD", 4)) {
            size_t each = sizeof(cores[0].ram);
            size_t total = slen < each * NUM_CORES ? slen : each * NUM_CORES;
            for (size_t i = 0; i < NUM_CORES; i++) {
                size_t chunk = total > i * each ? each : 0;
                if (chunk > total - i * each) chunk = total - i * each;
                memcpy(cores[i].ram, p + i * each, chunk);
            }
        } else if (!memcmp(tag, "SHRD", 4)) {
            memcpy(shared_ram, p, slen < sizeof(shared_ram) ? slen : sizeof(shared_ram));
        } else if (!memcmp(tag, "FLSH", 4)) {
            memcpy(cpu.flash, p, slen < FLASH_SIZE_MAX ? slen : FLASH_SIZE_MAX);
        } else if (!memcmp(tag, "TICK", 4)) {
            memcpy(&timer_state, p, slen < sizeof(timer_state) ? slen : sizeof(timer_state));
        } else if (!memcmp(tag, "DMA ", 4)) {
            memcpy(&dma_state, p, slen < sizeof(dma_state) ? slen : sizeof(dma_state));
        } else if (!memcmp(tag, "NVIC", 4)) {
            memcpy(nvic_states, p, slen < sizeof(nvic_states) ? slen : sizeof(nvic_states));
        } else if (!memcmp(tag, "UART", 4)) {
            memcpy(uart_state, p, slen < sizeof(uart_state) ? slen : sizeof(uart_state));
        } else if (!memcmp(tag, "SPI ", 4)) {
            memcpy(spi_state, p, slen < sizeof(spi_state) ? slen : sizeof(spi_state));
        } else if (!memcmp(tag, "I2C ", 4)) {
            memcpy(i2c_state, p, slen < sizeof(i2c_state) ? slen : sizeof(i2c_state));
        } else if (!memcmp(tag, "PWM ", 4)) {
            memcpy(&pwm_state, p, slen < sizeof(pwm_state) ? slen : sizeof(pwm_state));
        } else if (!memcmp(tag, "GPIO", 4)) {
            memcpy(&gpio_state, p, slen < sizeof(gpio_state) ? slen : sizeof(gpio_state));
        } else if (!memcmp(tag, "XRAM", 4)) {
            extern uint8_t *membus_xip_sram(void);
            memcpy(membus_xip_sram(), p, slen < XIP_SRAM_SIZE ? slen : XIP_SRAM_SIZE);
        }
        /* unknown tags skipped */
        p += slen; len -= slen;
    }
    return saw_end;
}

int savestate_save_file(const char *path) {
    size_t need = savestate_size();
    void *buf = malloc(need);
    size_t n = 0;
    if (!buf) return 0;
    if (!savestate_save(buf, need, &n)) { free(buf); return 0; }
    FILE *f = fopen(path, "wb");
    if (!f) { free(buf); return 0; }
    int ok = fwrite(buf, 1, n, f) == n;
    fclose(f);
    free(buf);
    return ok;
}

int savestate_load_file(const char *path) {
    FILE *f = fopen(path, "rb");
    if (!f) return 0;
    if (fseek(f, 0, SEEK_END) != 0) { fclose(f); return 0; }
    long sz = ftell(f);
    if (sz < 0) { fclose(f); return 0; }
    rewind(f);
    void *buf = malloc((size_t)sz);
    if (!buf) { fclose(f); return 0; }
    size_t rd = fread(buf, 1, (size_t)sz, f);
    fclose(f);
    int ok = rd == (size_t)sz && savestate_load(buf, rd);
    free(buf);
    return ok;
}
