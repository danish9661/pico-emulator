/* Save-states: serialize/restore full machine state (rp2350js-style
 * chip.serialize). Format "PES1": header {magic, version, arch flags,
 * section count} then sections {fourcc, u32 len, payload...}.
 * Sections: CPU0 (cpu_state_t minus flash/ram arrays), CORE (both
 * dual cores + shared ram + spinlocks), MEMR (single-core RAM),
 * MEMD (per-core RAM), FLASH (only when dirty vs pristine copy),
 * TICK (timer_state), DMA, NVIC, UART, SPI, I2C, PWM, GPIO, XRAM
 * (XIP SRAM), PSRM (only when PSRAM is configured, see below), END.
 * Sizes are recorded so the format tolerates struct growth across
 * versions (load clamps to min(slot, saved)).
 *
 * PSRM chunk (optional, version stays 1: old loaders skip unknown
 * tags, so a PSRM-bearing state still loads in older builds):
 *   payload = {u32 psram_bytes, u32 flags, u32 flash_bytes,
 *              u32 xip_ctrl} followed by psram_bytes raw backing
 *   bytes. flags bit0 = XIP_CTRL.WRITABLE_M1 gate at save time
 *   (guest-visible: SDK PSRAM init opens it and the resumed guest
 *   writes the 0x11000000 window without re-init; xip_ctrl is the
 *   full RP2350 XIP_CTRL word it derives from). flash_bytes is the
 *   qdev JEDEC-capacity flash size (guest-visible via JEDEC ID),
 *   restored when non-zero.
 * Load semantics (documented choice):
 *   - chunk absent (pre-PSRM save, or PSRAM disabled at save): load
 *     succeeds; a configured PSRAM buffer is zeroed and the
 *     WRITABLE_M1 gate/XIP_CTRL cleared (fresh-boot state).
 *   - chunk present, no PSRAM configured (size 0): auto-configure
 *     PSRAM to the saved size (least surprising: `-load-state`
 *     alone restores the machine as saved; no explicit -psram
 *     needed). Allocation failure leaves PSRAM disabled + warning.
 *   - chunk present, configured size < saved size: contents are
 *     TRUNCATED to the configured size with a stderr warning (the
 *     configured size also keeps the direct-mode EID identity
 *     consistent); load still succeeds.
 *   - chunk present, configured size > saved size: saved bytes are
 *     restored and the tail zeroed.
 *   - saved size > QDEV_PSRAM_XIP_MAX (16 MiB): malformed -> load
 *     rejected (return 0) with a stderr message. A chunk shorter
 *     than the 16-byte header is skipped with a warning.
 *   The chunk is emitted only when PSRAM is configured, so save
 *   size is unchanged (byte-identical sections) for users without
 *   -psram. */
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
#include "qspidev.h"

/* Sections larger than this are skipped on load with a warning. */
#define SS_MAX_SECTION (32u * 1024u * 1024u)

/* PSRM payload header: {psram_bytes, flags, flash_bytes, xip_ctrl}. */
#define SS_PSRM_HDR_BYTES 16u
#define SS_PSRM_FLAG_WRITABLE_M1 0x1u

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
    if (qdev_psram_size())
        n += 8 + SS_PSRM_HDR_BYTES + qdev_psram_size();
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
    {
        uint32_t psz = qdev_psram_size();
        if (psz) {
            uint32_t hdr[4];
            uint32_t len = SS_PSRM_HDR_BYTES + psz;
            hdr[0] = psz;
            hdr[1] = qdev_writable_m1() ? SS_PSRM_FLAG_WRITABLE_M1 : 0;
            hdr[2] = qdev_flash_size();
            hdr[3] = qdev_xip_ctrl_read32(0);
            if (!ss_put(&b, "PSRM", 4) || !ss_put(&b, &len, 4) ||
                !ss_put(&b, hdr, sizeof(hdr)) ||
                !ss_put(&b, qdev_psram_data(), psz)) goto fail;
        }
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
    int saw_psrm = 0;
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
            /* Pre-CPACR saves have no cpacr/nsacr fields (zero-filled
             * tail): restore the nvic_reset defaults so coprocessor
             * instructions do not NOCP after loading an old state. */
            if (slen < sizeof(nvic_states)) {
                for (int c = 0; c < 2; c++) {
                    nvic_states[c].cpacr = (3u << 0) | (3u << 8) | (3u << 10) |
                                           (3u << 14) | (3u << 20) | (3u << 22);
                    nvic_states[c].nsacr = (1u << 7);
                }
            }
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
        } else if (!memcmp(tag, "PSRM", 4)) {
            saw_psrm = 1;
            if (slen < SS_PSRM_HDR_BYTES) {
                fprintf(stderr,
                        "[SaveState] WARNING: PSRM chunk truncated (%u bytes), contents ignored\n",
                        slen);
            } else {
                uint32_t claimed, flags, flash_bytes, xip_ctrl;
                memcpy(&claimed, p, 4);
                memcpy(&flags, p + 4, 4);
                memcpy(&flash_bytes, p + 8, 4);
                memcpy(&xip_ctrl, p + 12, 4);
                if (claimed > QDEV_PSRAM_XIP_MAX) {
                    fprintf(stderr,
                            "[SaveState] ERROR: PSRM chunk claims %u bytes PSRAM (max %u), rejecting save-state\n",
                            claimed, QDEV_PSRAM_XIP_MAX);
                    return 0;
                }
                uint32_t avail = slen - SS_PSRM_HDR_BYTES;
                uint32_t want = claimed < avail ? claimed : avail;
                if (!qdev_psram_size() && claimed) {
                    /* Least surprising: restore the machine as saved
                     * even without an explicit -psram on the command
                     * line (see header comment). */
                    if (qdev_psram_configure(claimed))
                        fprintf(stderr,
                                "[SaveState] PSRAM auto-configured to %u bytes from save-state\n",
                                claimed);
                    else
                        fprintf(stderr,
                                "[SaveState] WARNING: could not allocate %u bytes PSRAM from save-state, PSRAM disabled\n",
                                claimed);
                }
                if (qdev_psram_size() && qdev_psram_data()) {
                    uint32_t cur = qdev_psram_size();
                    uint32_t ncopy = want < cur ? want : cur;
                    if (want > cur)
                        fprintf(stderr,
                                "[SaveState] WARNING: save-state PSRAM %u bytes exceeds configured %u bytes, truncating\n",
                                want, cur);
                    memset(qdev_psram_data(), 0, cur);
                    memcpy(qdev_psram_data(), p + SS_PSRM_HDR_BYTES, ncopy);
                } else if (want) {
                    fprintf(stderr,
                            "[SaveState] WARNING: %u bytes PSRAM contents skipped (PSRAM disabled)\n",
                            want);
                }
                /* Guest-visible state adjacent to the backing store:
                 * flash JEDEC size and the WRITABLE_M1/XIP_CTRL gate
                 * the resumed guest probes/relies on. Restoring
                 * xip_ctrl derives writable_m1 from bit 11; the saved
                 * flag then wins so a direct qdev_set_writable_m1()
                 * state (no matching XIP_CTRL write) also survives. */
                if (flash_bytes)
                    qdev_set_flash_size(flash_bytes);
                qdev_xip_ctrl_write32(0, xip_ctrl);
                if ((flags & SS_PSRM_FLAG_WRITABLE_M1) != ((xip_ctrl >> 11) & 1u))
                    qdev_set_writable_m1((flags & SS_PSRM_FLAG_WRITABLE_M1) != 0);
            }
        }
        /* unknown tags skipped */
        p += slen; len -= slen;
    }
    if (saw_end && !saw_psrm) {
        /* Pre-PSRM save (or PSRAM was disabled at save time): the
         * snapshot carries no PSRAM contents, so a configured buffer
         * loads zeroed with the write gate closed (fresh-boot state;
         * at CLI boot the buffer is calloc-zero anyway). Flash size
         * is deliberately left alone: it is re-detected from the
         * firmware image before the state loads (main.c). */
        if (qdev_psram_size() && qdev_psram_data())
            memset(qdev_psram_data(), 0, qdev_psram_size());
        qdev_xip_ctrl_write32(0, 0);
        qdev_set_writable_m1(0);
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
