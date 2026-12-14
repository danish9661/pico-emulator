#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <emscripten.h>
#include "emulator.h"
#include "gpio.h"
#include "timer.h"
#include "nvic.h"
#include "clocks.h"
#include "adc.h"
#include "rom.h"
#include "uart.h"
#include "spi.h"
#include "i2c.h"
#include "pwm.h"
#include "dma.h"
#include "pio.h"
#include "usb.h"
#include "rtc.h"
#include "storage.h"
#include "sdcard.h"
#include "emmc.h"
#include "w5500.h"
#include "w6300.h"
#include "enc28j60.h"
#include "vnet.h"
#include "sdd.h"
#include "devtools.h"
#include "gdb.h"
#include "netbridge.h"
#include "wire.h"
#include "cyw43.h"
#include "clocks.h"
#include "rp2350_rv/rv_cpu.h"
#include "rp2350_rv/rv_clint.h"
#include "rp2350_rv/rv_membus.h"
#include "rp2350_rv/rv_bootrom.h"
#include "rp2350_rv/rp2350_periph.h"
#include "rp2350_rv/rv_icache.h"
#include "rp2350_rv/rp2350_memmap.h"
#include "rp2350_rv/picobin.h"
#include "secureboot.h"
#include "qspidev.h"
#include "swd.h"
#include "harness.h"
#include "rp2350_arm/m33_cpu.h"

/* Harness power-cycle hook (defined with the watchdog reboot below). */
static void picoemu_power_cycle(void);

/* Cooperative corepool + net shims implemented in wasm_net.c */
extern int wasm_corepool_num_cores(void);
extern void wasm_corepool_set_num_cores(int n);
extern void corepool_set_step_quantum(int q);
extern int picoemu_net_pop_rx(uint8_t *out, int maxlen);
extern void picoemu_wire_push_rx(const uint8_t *data, int len);

/* UF2 block structure (copied from uf2.c) */
typedef struct {
    uint32_t magic_start0;
    uint32_t magic_start1;
    uint32_t flags;
    uint32_t target_addr;
    uint32_t payload_size;
    uint32_t block_no;
    uint32_t num_blocks;
    uint32_t file_size;
    uint8_t  data[476];
    uint32_t magic_end;
} __attribute__((packed)) uf2_block_t;

#define UF2_MAGIC_START0 0x0A324655
#define UF2_MAGIC_START1 0x9E5D5157
#define UF2_MAGIC_END    0x0AB16F30

typedef enum { ARCH_M0PLUS, ARCH_RV32, ARCH_M33 } arch_t;

static rv_cpu_state_t rv_cores[2];
static rv_membus_state_t rv_bus;
static rv_icache_t rv_icache;
static int current_arch = 1;

/* WASM device instances (defined early for picoemu_step polling) */
static sdcard_t wasm_sdcard;
static int wasm_sdcard_on = 0;
static emmc_t wasm_emmc;
static int wasm_emmc_on = 0;
static w5500_t wasm_w5500;
static int wasm_w5500_on = 0;
static w6300_t wasm_w6300;
static int wasm_w6300_on = 0;
static int wasm_vnet_on = 0;

/* UART TX buffer: firmware → browser */
#define UART_TX_BUF_SIZE 4096
static uint8_t uart_tx_buf[UART_TX_BUF_SIZE];
static int uart_tx_head = 0;
static int uart_tx_tail = 0;

/* UART RX buffer: browser → firmware */
static uint8_t uart_rx_buf[256];
static int uart_rx_head = 0;
static int uart_rx_tail = 0;

static void reset_runtime_peripherals(void) {
    gpio_init();
    timer_init();
    nvic_init();
    rom_init();
    uart_init();
    spi_init();
    qdev_psram_spi_reattach(); /* spi_init cleared the device slots */
    i2c_init();
    pwm_init();
    dma_init();
    pio_init();
    clocks_init();
    adc_init();
    trng_init();
    sha256_init();
    hstx_init();
    usb_init();
    rtc_init();
}

/* Override putchar to capture UART TX output from emulator */
int __attribute__((used)) putchar(int c) {
    uint8_t ch = (uint8_t)c;
    int next = (uart_tx_head + 1) % UART_TX_BUF_SIZE;
    if (next != uart_tx_tail) {
        uart_tx_buf[uart_tx_head] = ch;
        uart_tx_head = next;
    }
    return c;
}

int picoemu_init(int arch) {
    current_arch = arch;
    harness_set_power_cycle_hook(picoemu_power_cycle);
    cpu_init();
    memset(cpu.flash, 0xFF, FLASH_SIZE_MAX);
    timing_set_clock_mhz(1);
    reset_runtime_peripherals();
    /* A fresh init drops all boards (loadFirmware calls init per file). */
    w5500_board_detach();
    w6300_board_detach();
    enc28j60_board_detach();
    dual_core_init();
    jit_init();  /* zero block cache at boot (runner may also toggle) */

    memset(&rv_cores[0], 0, sizeof(rv_cpu_state_t));
    memset(&rv_cores[1], 0, sizeof(rv_cpu_state_t));

    if (arch == ARCH_RV32) {
        membus_rp2350_mode = 1;
        rv_membus_init(&rv_bus, cpu.flash, FLASH_SIZE_MAX, timing_config.cycles_per_us);
        rv_bootrom_init(rv_bus.rom, rv_bus.rom_size, RP2350_FLASH_BASE, RP2350_SRAM_END);
        rv_icache_init(&rv_icache);
        rv_cpu_init(&rv_cores[0], 0);
        rv_cpu_init(&rv_cores[1], 1);
        rv_cores[0].bus = &rv_bus;
        rv_cores[1].bus = &rv_bus;
        rv_cores[0].icache = &rv_icache;
        rv_cores[1].icache = &rv_icache;
        gdb_is_riscv = 1;
        gdb_rv_harts[0] = &rv_cores[0];
        gdb_rv_harts[1] = &rv_cores[1];
    } else {
        membus_rp2350_mode = (arch == ARCH_M33) ? 1 : 0;
        gdb_is_riscv = 0;
        /* M33 overlay (mirrors main.c): without the 520KB SRAM, RP2350
         * peripherals and ROM patch, RP2350 firmware dies instantly with
         * zero output (SP=0x20082000 is outside the default 264KB). */
        if (arch == ARCH_M33) {
            m33_init_overlay();
            rom_patch_rp2350_arm();
            static uint8_t wasm_m33_sram[520 * 1024];
            /* A RAM-target UF2 loaded before this init (some runners
             * load first) already populated the loader's adopted
             * 520KB backing in rp2350_sram_ptr: keep it instead of
             * zeroing a fresh buffer over the image. Normal
             * init->load order zeroes as before (the loader then
             * writes into this buffer). */
            if (rp2350_sram_ptr != NULL && loader_ram_block_count() > 0) {
                mem_set_ram_ptr(rp2350_sram_ptr, 0x20000000, 520 * 1024);
            } else {
                memset(wasm_m33_sram, 0, sizeof(wasm_m33_sram));
                rp2350_sram_ptr = wasm_m33_sram;
                mem_set_ram_ptr(wasm_m33_sram, 0x20000000, 520 * 1024);
            }
            static rp2350_periph_state_t wasm_m33_periph;
            rp2350_periph_init(&wasm_m33_periph, 1);
            membus_rp2350_periph = &wasm_m33_periph;
        }
    }

    uart_tx_head = 0;
    uart_tx_tail = 0;
    uart_rx_head = 0;
    uart_rx_tail = 0;

    return 1;
}

/* Secure boot (opt-in): verify picobin HASH_DEF/SIGNATURE metadata
 * after each load; a failed verification makes the load return -1.
 * otp_hex may be NULL (no OTP pubkey-hash binding) or 64 hex chars. */
EMSCRIPTEN_KEEPALIVE
void picoemu_set_secure_boot(int enabled, const char *otp_hex) {
    secureboot_set_enabled(enabled);
    if (otp_hex && secureboot_set_otp_pubkey_hash_hex(otp_hex)) {
        /* configured */
    }
}

EMSCRIPTEN_KEEPALIVE
int picoemu_secure_boot_status(void) { return secureboot_last_status(); }

/* Chip variant: 0=rp2040 1=rp2350a 2=rp2350b 3=rp2354a 4=rp2354b.
 * Affects SYSINFO PACKAGE_SEL/CHIP_ID and GPIO pin counts. */
EMSCRIPTEN_KEEPALIVE
void picoemu_set_chip(int variant) { pico_chip_set(variant); }

/* SWD debug responder on SIO pins (clk,dio); -1 detaches. */
EMSCRIPTEN_KEEPALIVE
void picoemu_swd_attach(int clk_pin, int io_pin) {
    if (clk_pin < 0 || io_pin < 0) swd_detach();
    else swd_attach(clk_pin, io_pin);
}

/* Attach QSPI PSRAM (MB of backing RAM at XIP 0x11000000; 0 = none). */
EMSCRIPTEN_KEEPALIVE
int picoemu_psram_set_size(int mb) {
    return qdev_psram_configure(mb > 0 ? (uint32_t)mb << 20 : 0);
}

static int wasm_secureboot_gate(void) {
    char err[128];
    qdev_detect_flash_size(cpu.flash, FLASH_SIZE_MAX);
    if (secureboot_gate(cpu.flash, FLASH_SIZE_MAX, err, sizeof(err))) {
        fprintf(stderr, "[SECBOOT] verification failed: %s (refusing boot)\n", err);
        return -1;
    }
    return 0;
}

int picoemu_load_uf2(const uint8_t *data, int len) {
    FILE *f = fopen("/tmp/fw.uf2", "wb");
    if (!f) return 0;
    fwrite(data, 1, len, f);
    fclose(f);
    elf_entry_point_set(0); /* UF2 boots via picobin, not the ELF entry */
    /* Snapshot flash when secure boot is armed: a refused image must
     * not remain in flash (a following reset would boot it). */
    uint8_t *bak = NULL;
    if (secureboot_enabled()) {
        bak = (uint8_t *)malloc(FLASH_SIZE_MAX);
        if (bak) memcpy(bak, cpu.flash, FLASH_SIZE_MAX);
    }
    int ret = load_uf2("/tmp/fw.uf2");
    /* load_uf2 sets detected_arch (picobin IMAGE_TYPE overrides the
     * UF2 family inside the loader); sync membus mode if RP2350. */
    if (loader_detected_arch() == FW_ARCH_RV32 ||
        loader_detected_arch() == FW_ARCH_ARM_M33)
        membus_rp2350_mode = 1;
    if (ret > 0 && wasm_secureboot_gate() != 0) {
        if (bak) memcpy(cpu.flash, bak, FLASH_SIZE_MAX);
        /* A refused RAM-target image must not remain in SRAM either
         * (a following reset would boot it via the RAM window). */
        uint32_t lsize = 0;
        uint8_t *lback = loader_sram_backing(&lsize);
        if (lback) memset(lback, 0, lsize);
        free(bak);
        return -1;
    }
    free(bak);
    return ret;
}

int picoemu_load_elf(const uint8_t *data, int len) {
    FILE *f = fopen("/tmp/fw.elf", "wb");
    if (!f) return 0;
    fwrite(data, 1, len, f);
    fclose(f);
    uint8_t *bak = NULL;
    if (secureboot_enabled()) {
        bak = (uint8_t *)malloc(FLASH_SIZE_MAX);
        if (bak) memcpy(bak, cpu.flash, FLASH_SIZE_MAX);
    }
    int ret = load_elf("/tmp/fw.elf");
    /* load_elf sets detected_arch from e_machine (priority over any
     * UF2 family); sync membus mode if RP2350. */
    if (loader_detected_arch() == FW_ARCH_RV32 ||
        loader_detected_arch() == FW_ARCH_ARM_M33)
        membus_rp2350_mode = 1;
    if (ret > 0 && wasm_secureboot_gate() != 0) {
        if (bak) memcpy(cpu.flash, bak, FLASH_SIZE_MAX);
        free(bak);
        return -1;
    }
    free(bak);
    return ret;
}

void picoemu_reset(void) {
    /* PIO block state (program words, FIFOs, scratch X/Y, PC, enables) is
     * synchronous machine state and must return to quiescence on reboot —
     * otherwise a prior PIO scenario leaks its program words and X/Y into
     * the next one (a Y-counted loop inheriting Y=1 strands its 3rd TX word
     * with FLEVEL=0x21, pc parked at the stale slot-29 park: the pico-pio
     * e2e). Deliberately PIO-only, not the full native-reboot peripheral
     * reset: rom_init() would undo the RP2350 patch that M33 boots need,
     * and i2c/spi/adc_init() would drop pre-reset SDD attachments
     * (jsmirror/spimirror taps) that the runner and harnesses attach
     * before reset. Only flash/boards/devices persist, as on silicon. */
    pio_init();
    /* Output-edge ring is synchronous state too: a reboot must not replay
     * the previous boot's pending pin edges into component models. */
    gpio_edges_reset();
    /* Observation rings are synchronous state: a reset clears pending
     * events without detaching devices (cross-cutting lockstep rule). */
    jsmirror_reset();
    spimirror_reset();
    if (current_arch == ARCH_RV32) {
        /* Select the RISC-V block of the picobin loop (universal
         * binaries carry ARM+RISC-V blocks); its LOAD_MAP is the
         * bootrom's copy/clear list applied before entry. This
         * replaces build24's blind 16KB flash->SRAM pre-copy, which
         * is not bootrom behavior and clobbers low SRAM (<16KB)
         * belonging to .data/.bss: verified unnecessary — SDK
         * flash images self-copy via crt0, RAM images need only
         * their LOAD_MAP regions. */
        /* Two-phase: 4 KiB chain window, then partition selection
         * over the RV bus's flash view (FLASH_SIZE_MAX here) when the
         * window carried a PARTITION_TABLE, so a bootable partition
         * beyond 4 KiB drives ENTRY_POINT/LOAD_MAP/block_addr.
         * No table -> legacy result unchanged. */
        picobin_info_t pbi = picobin_scan_arch_extended(cpu.flash,
                                                        rv_bus.flash_size,
                                                        4096, 1);
        /* RAM-target UF2 blocks live in the loader SRAM backing,
         * not rv_bus.sram: sync them in before any LOAD_MAP below
         * (user reset semantics — re-boot the loaded image). */
        if (!elf_entry_point_get() && loader_ram_block_count() > 0) {
            uint32_t lsize = 0;
            uint8_t *lback = loader_sram_backing(&lsize);
            if (lback)
                memcpy(rv_bus.sram, lback,
                       lsize < RV_SRAM_SIZE ? lsize : RV_SRAM_SIZE);
        }
        if (elf_entry_point_get()) {
            /* ELF-loaded RISC-V image: boot crt0 at ELF entry directly
             * (the picobin second stage in flash crashes without full
             * bootrom handoff/QSPI emulation; crt0 self-initializes).
             * load_elf placed RAM segments in cpu.ram — sync them into
             * the RV SRAM the hart actually executes from, then let any
             * picobin LOAD_MAP (no-flash images) copy/clear on top. */
            memcpy(rv_bus.sram, cpu.ram, RAM_SIZE < RV_SRAM_SIZE ? RAM_SIZE : RV_SRAM_SIZE);
            if (pbi.found)
                picobin_apply_load_map(&pbi, cpu.flash, FLASH_SIZE_MAX,
                                       rv_bus.sram, RV_SRAM_SIZE);
            rv_cpu_reset(&rv_cores[0], elf_entry_point_get());
            if (pbi.found && pbi.entry_sp != 0) rv_cores[0].x[2] = pbi.entry_sp;
        } else if (pbi.found && pbi.entry_pc != 0) {
            picobin_apply_load_map(&pbi, cpu.flash, FLASH_SIZE_MAX,
                                   rv_bus.sram, RV_SRAM_SIZE);
            rv_cpu_reset(&rv_cores[0], pbi.entry_pc);
            if (pbi.entry_sp != 0) rv_cores[0].x[2] = pbi.entry_sp;
            /* RP2350 bootrom handoff: a0 = boot flags (0), a1 = picobin
             * block address in flash (second stage may consult it). */
            rv_cores[0].x[10] = 0;
            rv_cores[0].x[11] = pbi.block_addr;
        } else if (loader_ram_block_count() > 0) {
            /* RAM-target RV image: SRAM-window picobin entry, or
             * the window-base default; loader blocks were copied
             * into rv_bus.sram above. */
            picobin_info_t rpbi;
            uint32_t ram_pc = loader_ram_entry_addr(), ram_sp = 0;
            int have_ram_picobin = loader_ram_image_info(1, &rpbi);
            if (pbi.found)
                picobin_apply_load_map(&pbi, cpu.flash, FLASH_SIZE_MAX,
                                       rv_bus.sram, RV_SRAM_SIZE);
            if (have_ram_picobin && rpbi.entry_pc != 0)
                ram_pc = rpbi.entry_pc, ram_sp = rpbi.entry_sp;
            if (have_ram_picobin)
                picobin_apply_load_map(&rpbi, cpu.flash, FLASH_SIZE_MAX,
                                       rv_bus.sram, RV_SRAM_SIZE);
            rv_cpu_reset(&rv_cores[0], ram_pc);
            if (ram_sp != 0) rv_cores[0].x[2] = ram_sp;
            rv_cores[0].x[10] = 0;
            rv_cores[0].x[11] = have_ram_picobin ? rpbi.block_addr : 0;
        } else {
            rv_cpu_reset(&rv_cores[0], 0x00000000);
        }
        rv_cpu_reset(&rv_cores[1], 0x00000000);
        rv_cores[1].is_halted = 1;
        rv_cores[0].bus = &rv_bus;
        rv_cores[1].bus = &rv_bus;
        rv_cores[0].icache = &rv_icache;
        rv_cores[1].icache = &rv_icache;
    } else {
        cpu_reset_core(CORE0);
        cpu_reset_core(CORE1);
        /* Partitioned M33 images: cpu_reset_core took SP/PC from the
         * flash-base vector table (the sector-0 partition-table
         * block). When extended partition selection picked a
         * partition, boot it instead — LOAD_MAP applied, then
         * ENTRY_POINT/VTOR from its IMAGE_DEF. Gated on
         * selected_partition >= 0 so no-table images keep the
         * legacy vector boot unchanged. */
        if (current_arch == ARCH_M33) {
            picobin_info_t pbi = picobin_scan_arch_extended(cpu.flash,
                                                            FLASH_SIZE_MAX,
                                                            4096, 0);
            if (pbi.found && pbi.selected_partition >= 0 && pbi.entry_pc != 0) {
                uint8_t *sram = rp2350_sram_ptr ? rp2350_sram_ptr : cpu.ram;
                uint32_t sram_size = rp2350_sram_ptr ? 520 * 1024 : RAM_SIZE;
                picobin_apply_load_map(&pbi, cpu.flash, FLASH_SIZE_MAX,
                                       sram, sram_size);
                cores[CORE0].r[13] = pbi.entry_sp ? pbi.entry_sp : cores[CORE0].r[13];
                cores[CORE0].r[15] = pbi.entry_pc & ~1u;
                if (pbi.vtor != 0)
                    cores[CORE0].vtor = pbi.vtor & 0xFFFFFF80u;
            } else if (loader_ram_block_count() > 0) {
                uint8_t *sram = rp2350_sram_ptr ? rp2350_sram_ptr : cpu.ram;
                uint32_t sram_size = rp2350_sram_ptr ? 520 * 1024 : RAM_SIZE;
                uint32_t pc = 0, sp = 0, vtor = 0;
                if (loader_apply_ram_image_arm_entry(sram, sram_size,
                                                     &pc, &sp, &vtor)) {
                    if (sp != 0) cores[CORE0].r[13] = sp;
                    cores[CORE0].r[15] = pc;
                    cores[CORE0].sp_msp = cores[CORE0].r[13];
                    cores[CORE0].sp_psp = cores[CORE0].r[13];
                    if (vtor != 0)
                        cores[CORE0].vtor = vtor & 0xFFFFFF80u;
                }
            }
        } else if (loader_ram_block_count() > 0) {
            /* RP2040 RAM-only image on the 264KB backing. */
            uint32_t pc = 0, sp = 0, vtor = 0;
            if (loader_apply_ram_image_arm_entry(cpu.ram, RAM_SIZE,
                                                 &pc, &sp, &vtor)) {
                if (sp != 0) cores[CORE0].r[13] = sp;
                cores[CORE0].r[15] = pc;
                cores[CORE0].sp_msp = cores[CORE0].r[13];
                cores[CORE0].sp_psp = cores[CORE0].r[13];
                if (vtor != 0)
                    cores[CORE0].vtor = vtor & 0xFFFFFF80u;
            }
        }
    }
}

void picoemu_set_clock(int freq_mhz) {
    timing_set_clock_mhz((uint32_t)freq_mhz);
    /* RV CLINT latches its rate at init; keep it in sync so the clock
     * dropdown affects RV32 timer/mtime too (ARM paths read the global
     * cycles_per_us live). */
    rv_bus.clint.cycles_per_us =
        timing_config.cycles_per_us ? timing_config.cycles_per_us : 1;
}

/* Read one byte from UART TX buffer (firmware output). Returns -1 if empty. */
int picoemu_read_uart(void) {
    if (uart_tx_tail != uart_tx_head) {
        int ch = uart_tx_buf[uart_tx_tail];
        uart_tx_tail = (uart_tx_tail + 1) % UART_TX_BUF_SIZE;
        return ch;
    }
    return -1;
}

/* Read up to max_len bytes from UART TX buffer. Returns bytes read. */
int picoemu_read_uart_bulk(uint8_t *dest, int max_len) {
    int count = 0;
    while (count < max_len && uart_tx_tail != uart_tx_head) {
        dest[count++] = uart_tx_buf[uart_tx_tail];
        uart_tx_tail = (uart_tx_tail + 1) % UART_TX_BUF_SIZE;
    }
    return count;
}

/* Push a byte into UART RX FIFO (firmware input). */
void picoemu_write_uart(int ch) {
    int next = (uart_rx_head + 1) % 256;
    if (next != uart_rx_tail) {
        uart_rx_buf[uart_rx_head] = (uint8_t)ch;
        uart_rx_head = next;
    }
}

/* Targeted console input: UART0 / UART1 / USB CDC.
 * The legacy picoemu_write_uart() queues bytes and feed_uart_rx() routes
 * them (USB-when-enumerated else UART0 with CR->LF). These exports bypass
 * the queue and push straight at the selected port so the browser Send box
 * can address UART1 or USB explicitly. */
static int port_saw_cr[2] = {0, 0};

void picoemu_write_uart_port(int uart_num, int ch) {
    if (uart_num < 0 || uart_num > 1) return;
    uint8_t b = (uint8_t)ch;
    if (b == '\r') {
        uart_rx_push(uart_num, (uint8_t)'\n');
        port_saw_cr[uart_num] = 1;
    } else if (b == '\n') {
        if (port_saw_cr[uart_num]) { port_saw_cr[uart_num] = 0; return; }
        uart_rx_push(uart_num, b);
    } else {
        port_saw_cr[uart_num] = 0;
        uart_rx_push(uart_num, b);
    }
}

int picoemu_write_usb(int ch) {
    return usb_cdc_rx_push((uint8_t)ch);
}

/* Port availability probes for the browser port dropdown. UART counts as
 * available once firmware enables it (UARTEN) or has emitted TX traffic;
 * USB counts once CDC is enumerated with both bulk endpoints found. */
int picoemu_uart_active(int uart_num) {
    if (uart_num < 0 || uart_num > 1) return 0;
    if (uart_state[uart_num].tx_activity > 0) return 1;
    if (uart_state[uart_num].cr & UART_CR_UARTEN) return 1;
    return 0;
}

int picoemu_usb_active(void) {
    return usb_cdc_stdio_active();
}

/* Called periodically by the step loop to feed UART RX from our buffer. */
static void feed_uart_rx(void) {
    /* Route like native stdin_pending_flush: USB CDC preferred when enumerated,
     * else UART0. USB gets raw bytes (MicroPython wants CR); UART normalizes
     * CR/CRLF to LF (littleOS shells). */
    static int wasm_saw_cr = 0;
    int usb_active = usb_cdc_stdio_active();
    while (uart_rx_tail != uart_rx_head) {
        int ch = uart_rx_buf[uart_rx_tail];
        uart_rx_tail = (uart_rx_tail + 1) % 256;
        if (usb_active) {
            wasm_saw_cr = 0;
            if (!usb_cdc_rx_push((uint8_t)ch))
                uart_rx_push(0, (uint8_t)ch);
        } else if (ch == '\r') {
            uart_rx_push(0, (uint8_t)'\n');
            wasm_saw_cr = 1;
        } else if (ch == '\n') {
            if (wasm_saw_cr) { wasm_saw_cr = 0; continue; }
            uart_rx_push(0, (uint8_t)ch);
        } else {
            wasm_saw_cr = 0;
            uart_rx_push(0, (uint8_t)ch);
        }
    }
    /* Drain WebSocket net RX queue into guest console as well */
    {
        uint8_t tmp[256];
        int n = picoemu_net_pop_rx(tmp, sizeof(tmp));
        for (int i = 0; i < n; i++) {
            if (usb_cdc_stdio_active()) {
                if (!usb_cdc_rx_push((uint8_t)tmp[i]))
                    uart_rx_push(0, tmp[i]);
            } else {
                uart_rx_push(0, tmp[i]);
            }
        }
    }
}

int picoemu_get_gpio(int pin) {
    return gpio_get_pin((uint8_t)pin);
}

int picoemu_get_gpio_raw(int pin) {
    if (pin < 0 || pin >= 48) return 0;
    if (pin < 32) return (int)((gpio_state.gpio_out >> (uint32_t)pin) & 1u);
    return (int)((gpio_state.gpio_out_hi >> (uint32_t)(pin - 32)) & 1u);
}

uint32_t picoemu_get_gpio_out(void) {
    return gpio_state.gpio_out;
}

uint32_t picoemu_get_gpio_oe(void) {
    return gpio_state.gpio_oe;
}

void picoemu_set_gpio(int pin, int val) {
    gpio_set_pin((uint8_t)pin, (uint8_t)val);
}

/* Guest-visible IN-latch injection (board lines + component-driven pins,
 * e.g. 1-Wire presence pulses). Native counterpart of the devtools script
 * path ("<ms>ms: gpio<pin> <level>" -> script_poll -> gpio_set_input_pin),
 * synchronous and without the 1024-instruction poll latency. */
void picoemu_set_gpio_input(int pin, int val) {
    gpio_set_input_pin((uint8_t)pin, (uint8_t)(val ? 1u : 0u));
}

uint32_t picoemu_mem_read32(uint32_t addr) {
    if (current_arch == ARCH_RV32)
        return rv_mem_read32(&rv_bus, addr);
    return mem_read32(addr);
}

void picoemu_mem_write32(uint32_t addr, uint32_t val) {
    if (current_arch == ARCH_RV32) {
        rv_mem_write32(&rv_bus, addr, val);
        return;
    }
    mem_write32(addr, val);
}

/* Bootrom picobin re-entry after watchdog reset (mirrors the
 * initial-boot blocks in picoemu_reset): partitioned ARM images
 * re-apply LOAD_MAP + partition ENTRY_POINT/VTOR; RV images re-apply
 * LOAD_MAP and boot at the picobin/ELF entry with a0/a1 handoff.
 * A bare vector-table / PC=0 reset faults partitioned ARM images
 * (PicoMite RP2350) and spins RV harts at PC=0. */
static void wasm_bootrom_reapply_arm_partition(void) {
    picobin_info_t pbi = picobin_scan_arch_extended(cpu.flash,
                                                    FLASH_SIZE_MAX,
                                                    4096, 0);
    if (pbi.found && pbi.selected_partition >= 0 && pbi.entry_pc != 0) {
        uint8_t *sram = rp2350_sram_ptr ? rp2350_sram_ptr : cpu.ram;
        uint32_t sram_size = rp2350_sram_ptr ? 520 * 1024 : RAM_SIZE;
        picobin_apply_load_map(&pbi, cpu.flash, FLASH_SIZE_MAX,
                               sram, sram_size);
        cores[CORE0].r[13] = pbi.entry_sp ? pbi.entry_sp : cores[CORE0].r[13];
        cores[CORE0].r[15] = pbi.entry_pc & ~1u;
        if (pbi.vtor != 0)
            cores[CORE0].vtor = pbi.vtor & 0xFFFFFF80u;
    } else if (loader_ram_block_count() > 0) {
        uint8_t *sram = rp2350_sram_ptr ? rp2350_sram_ptr : cpu.ram;
        uint32_t sram_size = rp2350_sram_ptr ? 520 * 1024 : RAM_SIZE;
        uint32_t pc = 0, sp = 0, vtor = 0;
        if (loader_apply_ram_image_arm_entry(sram, sram_size,
                                             &pc, &sp, &vtor)) {
            if (sp != 0) cores[CORE0].r[13] = sp;
            cores[CORE0].r[15] = pc;
            cores[CORE0].sp_msp = cores[CORE0].r[13];
            cores[CORE0].sp_psp = cores[CORE0].r[13];
            if (vtor != 0)
                cores[CORE0].vtor = vtor & 0xFFFFFF80u;
        }
    }
}

static void wasm_bootrom_reapply_rv_entry(void) {
    picobin_info_t pbi = picobin_scan_arch_extended(cpu.flash,
                                                    rv_bus.flash_size,
                                                    4096, 1);
    if (elf_entry_point_get()) {
        memcpy(rv_bus.sram, cpu.ram,
               RAM_SIZE < RV_SRAM_SIZE ? RAM_SIZE : RV_SRAM_SIZE);
        if (pbi.found)
            picobin_apply_load_map(&pbi, cpu.flash, FLASH_SIZE_MAX,
                                   rv_bus.sram, RV_SRAM_SIZE);
        rv_cpu_reset(&rv_cores[0], elf_entry_point_get());
        if (pbi.found && pbi.entry_sp != 0) rv_cores[0].x[2] = pbi.entry_sp;
    } else if (pbi.found && pbi.entry_pc != 0) {
        picobin_apply_load_map(&pbi, cpu.flash, FLASH_SIZE_MAX,
                               rv_bus.sram, RV_SRAM_SIZE);
        rv_cpu_reset(&rv_cores[0], pbi.entry_pc);
        if (pbi.entry_sp != 0) rv_cores[0].x[2] = pbi.entry_sp;
        rv_cores[0].x[10] = 0;                /* a0 = boot flags */
        rv_cores[0].x[11] = pbi.block_addr;   /* a1 = picobin block */
    } else if (loader_ram_block_count() > 0) {
        /* RAM-window entry on the persistent hart SRAM (watchdog:
         * no loader-image re-copy, LOAD_MAPs re-applied only). */
        picobin_info_t rpbi;
        uint32_t ram_pc = loader_ram_entry_addr(), ram_sp = 0;
        int have_ram_picobin = loader_ram_image_info(1, &rpbi);
        if (pbi.found)
            picobin_apply_load_map(&pbi, cpu.flash, FLASH_SIZE_MAX,
                                   rv_bus.sram, RV_SRAM_SIZE);
        if (have_ram_picobin && rpbi.entry_pc != 0)
            ram_pc = rpbi.entry_pc, ram_sp = rpbi.entry_sp;
        if (have_ram_picobin)
            picobin_apply_load_map(&rpbi, cpu.flash, FLASH_SIZE_MAX,
                                   rv_bus.sram, RV_SRAM_SIZE);
        rv_cpu_reset(&rv_cores[0], ram_pc);
        if (ram_sp != 0) rv_cores[0].x[2] = ram_sp;
        rv_cores[0].x[10] = 0;
        rv_cores[0].x[11] = have_ram_picobin ? rpbi.block_addr : 0;
    } else {
        rv_cpu_reset(&rv_cores[0], 0x00000000);
    }
    rv_cpu_reset(&rv_cores[1], 0x00000000);
    rv_cores[1].is_halted = 1;
}

/* WASM watchdog reboot (mirrors main.c reboot_from_watchdog, minus CLI paths) */
static void picoemu_watchdog_reboot(void) {
    /* Scratch+REASON survive a silicon watchdog reset (clocks_init in the
     * reset below would clear them); snapshot/restore around it. The
     * legacy runner poll stays harmless here: its TRIGGER writes are
     * idempotent (watchdog_fire) and it backs off once TRIGGER reads set. */
    watchdog_snapshot_t wdog_snap;
    watchdog_snapshot(&wdog_snap);
    watchdog_reboot_pending = 0;
    clocks_state.wdog_ctrl &= ~(1u << 31);
    reset_runtime_peripherals();
    watchdog_restore(&wdog_snap);
    /* As native: rom_init in the reset above restored the RP2040 ROM
     * format; re-apply the RP2350 patch (mirrors initial boot). */
    if (current_arch == ARCH_M33) {
        m33_init_overlay();
        rom_patch_rp2350_arm();
    }
    w5500_board_reattach();  /* spi_init cleared slots; board keeps state */
    enc28j60_board_reattach();
    w6300_board_reattach();
    dual_core_init();
    if (current_arch == ARCH_RV32) {
        wasm_bootrom_reapply_rv_entry();
    } else {
        cpu_reset_core(CORE0);
        if (wasm_corepool_num_cores() > 1) cpu_reset_core(CORE1);
        if (current_arch == ARCH_M33 || loader_ram_block_count() > 0)
            wasm_bootrom_reapply_arm_partition();
    }
}

/* Harness power-cycle (GDB monitor power-cycle / flash-cut): like the
 * watchdog reboot below but WITHOUT the scratch snapshot/restore —
 * a power-on clears watchdog scratch/REASON. RAM clearing + flash-op
 * re-basing already happened in harness_service_power_cycle(). */
static void picoemu_power_cycle(void) {
    watchdog_reboot_pending = 0;
    if (current_arch == ARCH_RV32) memset(rv_bus.sram, 0, RV_SRAM_SIZE);
    reset_runtime_peripherals();   /* clocks_init clears watchdog scratch */
    if (current_arch == ARCH_M33) {
        m33_init_overlay();
        rom_patch_rp2350_arm();
    }
    w5500_board_reattach();
    enc28j60_board_reattach();
    w6300_board_reattach();
    dual_core_init();
    /* Bootrom stage 1: QSPI flash sizing (mirrors native re-entry). */
    qdev_detect_flash_size_ex(cpu.flash, FLASH_SIZE_MAX, membus_rp2350_mode);
    fprintf(stderr, "[BOOTROM] stage=flash-size detected=0x%08X window=0x%08X\n",
            (unsigned)qdev_flash_size(),
            (unsigned)qdev_flash_window_size());
    if (current_arch == ARCH_RV32) {
        wasm_bootrom_reapply_rv_entry();
    } else {
        cpu_reset_core(CORE0);
        if (wasm_corepool_num_cores() > 1) cpu_reset_core(CORE1);
        if (current_arch == ARCH_M33 || loader_ram_block_count() > 0)
            wasm_bootrom_reapply_arm_partition();
    }
}

/* GDB stop state for UI polling (non-blocking RSP via picoemu_gdb_poll) */
static int wasm_gdb_enabled = 0;
static int wasm_gdb_hit = 0;
static int wasm_gdb_hit_core = 0;

int picoemu_gdb_enable(int on) {
    wasm_gdb_enabled = on ? 1 : 0;
    if (on) {
        picoemu_gdb_start();
        picoemu_gdb_notify_stop();
    } else {
        picoemu_gdb_stop();
        wasm_gdb_hit = 0;
    }
    return wasm_gdb_enabled;
}
void picoemu_jit_stats(uint64_t *execs, uint64_t *compiles, uint64_t *insns_saved, int *enabled) {
    jit_stats(execs, compiles, insns_saved, enabled);
}
unsigned picoemu_jit_fused_execs(void) {
    uint64_t e = 0, i = 0;
    jit_fused_stats(&e, &i);
    return (unsigned)e;
}
int picoemu_gdb_is_hit(void) { return wasm_gdb_hit; }
int picoemu_gdb_hit_core(void) { return wasm_gdb_hit_core; }
void picoemu_gdb_break(void) {
    if (wasm_gdb_enabled && gdb.active) {
        /* Inject Ctrl-C like native 'pkt[0]==0x03' path */
        uint8_t c = 0x03;
        picoemu_gdb_push_rx(&c, 1);
    }
}
/* Called each picoemu_step while stopped: drain one RSP packet.
 * Returns 0=resume, 1=resume+single-step once, 2=stay stopped, -1=detached. */
static int picoemu_gdb_service_stopped(void) {
    int r = picoemu_gdb_poll();
    if (r == 0) { wasm_gdb_hit = 0; return 0; }
    if (r == 1) { wasm_gdb_hit = 0; return 1; }
    if (r == -1) { wasm_gdb_hit = 0; wasm_gdb_enabled = 0; return 0; }
    return 2;
}

int picoemu_step(int n_instructions) {
    if (timing_config.cycles_per_us == 0)
        timing_set_clock_mhz(1);
    int ncores = wasm_corepool_num_cores();
    if (ncores < 1) ncores = 1;
    if (ncores > 2) ncores = 2;
    /* PAUSE_ON_DEBUG source: while the debugger holds a core stopped, the
     * engine watchdog countdown for that core's PAUSE_DBG bit is held
     * (re-synced at the watchdog polls below as hits come and go). */
    watchdog_set_debug_paused(0, wasm_gdb_hit && wasm_gdb_hit_core == 0);
    watchdog_set_debug_paused(1, wasm_gdb_hit && wasm_gdb_hit_core == 1);

    if (current_arch == ARCH_RV32) {
        int total = 0;
        uint32_t poll_ctr = 0;
        /* Guest-time ticking is driven by executed hart0 cycles
         * (delta below), matching native main.c's per-instruction
         * rv_clint_tick(1)+µs timers. The old (total&0xF) gating
         * starved CLINT/TIMER1 whenever block advances were
         * 16-aligned, hanging SDK timer-deadline waits (hart1
         * launch handshake) for ~10^4x too many instructions. */
        uint64_t last_rv_cycles = rv_cores[0].cycle_count;
        while (total < n_instructions) {
            /* If stopped on breakpoint, service RSP without advancing */
            if (wasm_gdb_hit) {
                int svc = picoemu_gdb_service_stopped();
                if (svc == 2) break; /* still stopped */
                if (svc == 1) {
                    /* single-step once then re-stop */
                    if (!rv_rom_intercept(&rv_cores[0])) rv_cpu_step(&rv_cores[0]);
                    total++;
                    wasm_gdb_hit = 1;
                    picoemu_gdb_notify_stop();
                    break;
                }
                /* svc==0 resumed */
            }
            /* GDB non-blocking stop check (breakpoints/watchpoints/step) */
            if (wasm_gdb_enabled && gdb.active && !wasm_gdb_hit) {
                if (gdb_should_stop(rv_cores[0].pc, 0)) {
                    wasm_gdb_hit = 1; wasm_gdb_hit_core = 0; gdb.stop_core = 0;
                    picoemu_gdb_notify_stop();
                    break;
                }
                if (wasm_corepool_num_cores() > 1 && !rv_cores[1].is_halted &&
                    gdb_should_stop(rv_cores[1].pc, 1)) {
                    wasm_gdb_hit = 1; wasm_gdb_hit_core = 1; gdb.stop_core = 1;
                    picoemu_gdb_notify_stop();
                    break;
                }
            }
            if (rv_cpu_is_halted(&rv_cores[0]))
                break;
            if (!rv_cores[0].is_wfi) {
                /* Block runner: up to 1024 insns/call (fused countdowns
                 * included); rom-intercept checked once at entry. */
                if (!rv_rom_intercept(&rv_cores[0])) {
                    int budget = n_instructions - total;
                    if (budget > 4096) budget = 4096;
                    if (budget < 1) budget = 1;
                    int adv = rv_run_block(&rv_cores[0], budget);
                    total += adv > 0 ? adv : 1;
                }
            } else {
                /* WFI fast-forward (ARM-path parity): jump guest time
                 * to the next timer deadline instead of spinning.
                 * Without it, littleos-class guests idle-spin and
                 * realtime collapses (measured 0.24-0.5x). Skipped
                 * cycles count against the step budget. */
                int c1gone = (ncores <= 1 || rv_cores[1].is_halted || rv_cores[1].is_wfi);
                if (c1gone) {
                    uint32_t chunk_us = timer_next_wakeup_us();
                    {
                        uint32_t t1 = rp2350_timer1_next_wakeup_us(&rv_bus.periph);
                        if (t1 < chunk_us) chunk_us = t1;
                    }
                    if (chunk_us > 10000) chunk_us = 10000;
                    if (chunk_us == 0) chunk_us = 1;
                    uint32_t cpus = timing_config.cycles_per_us ?
                        timing_config.cycles_per_us : 1;
                    rv_clint_tick(&rv_bus.clint, chunk_us * cpus);
                    timer_tick(chunk_us);
                    rtc_tick(chunk_us);
                    rp2350_timer1_tick(&rv_bus.periph, chunk_us);
                    rv_clint_check_interrupts(&rv_bus.clint, &rv_cores[0]);
                    /* Bounded spurious wakeup (~5ms): SDK WFI loops
                     * always re-check their condition. */
                    static uint32_t rv_wfe_acc_us = 0;
                    rv_wfe_acc_us += chunk_us;
                    if (rv_wfe_acc_us >= 5000 && rv_cores[0].is_wfi) {
                        rv_wfe_acc_us = 0;
                        rv_cores[0].is_wfi = 0;
                    }
                    /* host-clocked pumps stay alive while asleep */
                    cyw43_bt_beacon_poll();
                    cyw43_bt_hci_poll();
                    cyw43_ndp_ra_poll();
                    total += (int)(chunk_us * cpus);
                } else {
                    static uint32_t wfi_poll_ctr = 0;
                    if ((++wfi_poll_ctr & 0x3FF) == 0) {
                        cyw43_bt_beacon_poll();
                        cyw43_bt_hci_poll();
                        cyw43_ndp_ra_poll();
                    }
                }
            }
            if (ncores > 1 && !rv_cores[1].is_halted && !rv_cores[1].is_wfi) {
                if (!rv_rom_intercept(&rv_cores[1]))
                    rv_run_block(&rv_cores[1], 1024);
            }
            /* PIO every iteration (W6300 PIO-QSPI bridge depends on
             * per-step SM progression; batching it starved DMA
             * completion — measured eth6300 guest stuck). USB/UART
             * batched every 64th (ARM-path parity). */
            pio_step();
            if ((total & 0x3F) == 0) {
                usb_step();
                rv_usb_irq_bridge(&rv_bus);
                uart_tick();
            }
            /* Tick CLINT + TIMER0/TIMER1 by the cycles hart0 actually
             * executed this block (native parity: 1µs per
             * cycles_per_us executed cycles). */
            {
                uint64_t now_cycles = rv_cores[0].cycle_count;
                uint32_t delta = (uint32_t)(now_cycles - last_rv_cycles);
                last_rv_cycles = now_cycles;
                if (delta) {
                    uint64_t mt_before = rv_bus.clint.mtime;
                    rv_clint_tick(&rv_bus.clint, delta);
                    uint32_t us = (uint32_t)(rv_bus.clint.mtime - mt_before);
                    if (us) {
                        uint32_t t0 = timer_state.intr;
                        uint32_t t1 = rv_bus.periph.timer1.intr;
                        timer_tick(us);
                        rp2350_timer1_tick(&rv_bus.periph, us);
                        /* TIMER alarms have no CLINT line: bridge fresh
                         * edges so SDK alarm-pool sleep (TIMER + WFI)
                         * can wake the hart. */
                        if ((timer_state.intr & ~t0) != 0)
                            rv_clint_timer_fired(&rv_bus.clint, 0);
                        if ((rv_bus.periph.timer1.intr & ~t1) != 0)
                            rv_clint_timer_fired(&rv_bus.clint, 1);
                    }
                }
            }
            rv_clint_check_interrupts(&rv_bus.clint, &rv_cores[0]);
            if (ncores > 1 && !rv_cores[1].is_halted)
                rv_clint_check_interrupts(&rv_bus.clint, &rv_cores[1]);
            if (ncores > 1 && rv_cores[1].is_halted) {
                uint32_t h1_entry, h1_sp, h1_arg;
                if (rv_membus_check_hart1_launch(&rv_bus, &h1_entry, &h1_sp, &h1_arg)) {
                    rv_cpu_reset(&rv_cores[1], h1_entry);
                    rv_cores[1].x[2] = h1_sp;
                    rv_cores[1].x[10] = h1_arg;
                }
            }
            if ((total & 0x3FF) == 0) {
                feed_uart_rx();
                net_bridge_poll();
                wire_poll();
                cyw43_tap_poll();
                if (wasm_vnet_on) vnet_poll();
                cyw43_bt_beacon_poll();
                cyw43_bt_hci_bridge_poll();  /* no-op in browser, keeps parity */
                cyw43_bt_hci_poll();
                cyw43_ndp_ra_poll();
                if (wasm_w5500_on) w5500_poll(&wasm_w5500);
                if (wasm_w6300_on) w6300_poll(&wasm_w6300);
                if ((total & 0xFFF) == 0) {
                    w5500_board_poll();  /* no-op unless pico-eth on */
                    enc28j60_board_poll();  /* no-op unless pico-enc on */
                    w6300_board_poll();  /* no-op unless pico-w6300 on */
                }
                if (fault_count > 0) fault_check(rv_cores[0].cycle_count);
                if (script_enabled) script_poll((uint32_t)(rv_cores[0].cycle_count / (timing_config.cycles_per_us ? timing_config.cycles_per_us : 1)));
            }
            if (++poll_ctr >= 0xFFFFF) {
                poll_ctr = 0;
                if (wasm_sdcard_on) sdcard_flush(&wasm_sdcard);
                if (wasm_emmc_on) emmc_flush(&wasm_emmc);
            }
            watchdog_set_debug_paused(0, wasm_gdb_hit && wasm_gdb_hit_core == 0);
            watchdog_set_debug_paused(1, wasm_gdb_hit && wasm_gdb_hit_core == 1);
            if (watchdog_reboot_pending) picoemu_watchdog_reboot();
            if (rv_cores[0].csr[CSR_MCAUSE] == MCAUSE_BREAKPOINT && rv_cores[0].x[10] == 0x20026)
                break;
            if (total >= n_instructions)
                break;
        }
        feed_uart_rx();
        return total;
    } else {
        int total = 0;
        uint32_t poll_ctr = 0;
        extern cpu_state_dual_t cores[2];
        while (total < n_instructions) {
            if (wasm_gdb_hit) {
                int svc = picoemu_gdb_service_stopped();
                if (svc == 2) break;
                if (svc == 1) {
                    cpu_step_core((int)wasm_gdb_hit_core);
                    total++;
                    wasm_gdb_hit = 1;
                    picoemu_gdb_notify_stop();
                    break;
                }
            }
            if (wasm_gdb_enabled && gdb.active && !wasm_gdb_hit) {
                int stop = 0;
                for (int gc = 0; gc < ncores; gc++) {
                    if (!cores[gc].is_halted && gdb_should_stop(cores[gc].r[15], gc)) {
                        wasm_gdb_hit = 1; wasm_gdb_hit_core = gc; gdb.stop_core = gc;
                        picoemu_gdb_notify_stop();
                        stop = 1; break;
                    }
                }
                if (stop) break;
            }
            if (cpu_is_halted_core(0))
                break;
            /* WFI fast-forward (native dual_core_step mirror): when every
             * active core is asleep, jump guest time to the next timer
             * deadline instead of spinning. Skipped cycles count against
             * the budget so picoemu_step(n) keeps its contract. */
            extern cpu_state_dual_t cores[2];
            int c0sleep = cores[0].is_wfi;
            int c1gone = (ncores <= 1 || cpu_is_halted_core(1) || cores[1].is_wfi);
            if (c0sleep && c1gone) {
                uint32_t chunk_us = timer_next_wakeup_us();
                /* TIMER1 (RP2350 SDK alarm-pool home) has its own
                 * deadline: without the min() the chunk overshoots
                 * TIMER1 alarms, and without the tick below the HW
                 * alarm never fires in-browser, so alarm-pool sleeps
                 * (MicroPython time.sleep) never wake via IRQ. */
                if (membus_rp2350_mode && membus_rp2350_periph) {
                    uint32_t t1 = rp2350_timer1_next_wakeup_us(
                        (rp2350_periph_state_t *)membus_rp2350_periph);
                    if (t1 < chunk_us) chunk_us = t1;
                }
                if (chunk_us > 10000) chunk_us = 10000;
                if (chunk_us == 0) chunk_us = 1;
                uint32_t cpus = timing_config.cycles_per_us ?
                    timing_config.cycles_per_us : 1;
                systick_tick_for_core(0, chunk_us * cpus);
                if (ncores > 1) systick_tick_for_core(1, chunk_us * cpus);
                timer_tick(chunk_us);
                rtc_tick(chunk_us);
                if (membus_rp2350_mode && membus_rp2350_periph) {
                    rp2350_timer1_tick((rp2350_periph_state_t *)membus_rp2350_periph,
                                       chunk_us);
                }
                for (int c = 0; c < ncores; c++) {
                    if (!cores[c].is_wfi) continue;
                    int saved = get_active_core();
                    set_active_core(c);
                    uint32_t pending = nvic_get_pending_irq();
                    set_active_core(saved);
                    if (pending != 0xFFFFFFFF ||
                        systick_states[c].pending ||
                        nvic_states[c].pendsv_pending)
                        cores[c].is_wfi = 0;
                }
                /* Bounded spurious wakeup (native mirror): SDK WFE loops
                 * always re-check their condition, so waking core0 every
                 * ~5ms of fast-forwarded time is harmless and prevents
                 * eternal sleep when no IRQ was ever programmed. */
                static uint32_t wasm_wfe_acc_us = 0;
                wasm_wfe_acc_us += chunk_us;
                if (wasm_wfe_acc_us >= 5000 && cores[0].is_wfi) {
                    wasm_wfe_acc_us = 0;
                    cores[0].is_wfi = 0;
                }
                total += chunk_us * cpus;
            } else {
                /* Bind once per 64-step chunk (native corepool
                 * pattern): cpu_step_core() copies the full register
                 * file + VFP state per call — per-instruction binds
                 * cost more than the JIT blocks save (measured: wasm
                 * JIT 3.5x slower than interp with per-insn binds;
                 * per-chunk binds recover most of it). Peripheral
                 * ticks already batch at this granularity below. */
                cpu_bind_context_t bctx;
                if (!cores[0].is_wfi && cpu_bind_core_context(0, &bctx)) {
                    uint32_t sc0 = cpu.step_count;
                    int run = n_instructions - total;
                    if (run > 64) run = 64;
                    for (int k = 0; k < run && !cores[0].is_wfi; k++) {
                        cpu_step();
                        if (cpu.r[15] == 0xFFFFFFFF) break;
                    }
                    int adv = (int)(cpu.step_count - sc0);
                    total += adv > 0 ? adv : run;
                    cpu_unbind_core_context(0, &bctx);
                } else {
                    total++;
                }
                if (ncores > 1 && !cpu_is_halted_core(1) && !cores[1].is_wfi) {
                    cpu_bind_context_t bctx1;
                    if (cpu_bind_core_context(1, &bctx1)) {
                        int run1 = n_instructions - total;
                        if (run1 > 64) run1 = 64;
                        for (int k = 0; k < run1 && !cores[1].is_wfi; k++) {
                            cpu_step();
                            if (cpu.r[15] == 0xFFFFFFFF) break;
                        }
                        cpu_unbind_core_context(1, &bctx1);
                    }
                }
            }
            /* PIO every iteration (W6300 PIO-QSPI bridge needs
             * per-step SM progression — batching starved DMA
             * completion, measured eth6300 stuck). USB/UART batched. */
            pio_step();
            if ((total & 0x3F) == 0) {
                usb_step();
                uart_tick();
            }
            if ((total & 0x3FF) == 0) {
                feed_uart_rx();
                net_bridge_poll();
                wire_poll();
                cyw43_tap_poll();
                if (wasm_vnet_on) vnet_poll();
                cyw43_bt_beacon_poll();
                cyw43_bt_hci_bridge_poll();  /* no-op in browser, keeps parity */
                cyw43_bt_hci_poll();
                cyw43_ndp_ra_poll();
                if (wasm_w5500_on) w5500_poll(&wasm_w5500);
                if (wasm_w6300_on) w6300_poll(&wasm_w6300);
                if ((total & 0xFFF) == 0) {
                    w5500_board_poll();  /* no-op unless pico-eth on */
                    enc28j60_board_poll();  /* no-op unless pico-enc on */
                    w6300_board_poll();  /* no-op unless pico-w6300 on */
                }
                if (fault_count > 0) fault_check(global_cycle_count);
                if (script_enabled) {
                    uint32_t eus = timing_config.cycles_per_us ?
                        (uint32_t)(global_cycle_count / timing_config.cycles_per_us) : 0;
                    script_poll(eus);
                }
            }
            if (++poll_ctr >= 0xFFFFF) {
                poll_ctr = 0;
                if (wasm_sdcard_on) sdcard_flush(&wasm_sdcard);
                if (wasm_emmc_on) emmc_flush(&wasm_emmc);
            }
            watchdog_set_debug_paused(0, wasm_gdb_hit && wasm_gdb_hit_core == 0);
            watchdog_set_debug_paused(1, wasm_gdb_hit && wasm_gdb_hit_core == 1);
            if (watchdog_reboot_pending) picoemu_watchdog_reboot();
            if (total >= n_instructions)
                break;
        }
        feed_uart_rx();
        return total;
    }
}

int picoemu_is_halted(void) {
    if (current_arch == ARCH_RV32)
        return rv_cpu_is_halted(&rv_cores[0]);
    return cpu_is_halted_core(0);
}

void picoemu_get_core_state(int core, uint32_t *pc, uint32_t *sp) {
    if (current_arch == ARCH_RV32) {
        if (core == 0) { *pc = rv_cores[0].pc; *sp = rv_cores[0].x[2]; }
        else { *pc = rv_cores[1].pc; *sp = rv_cores[1].x[2]; }
    } else {
        extern cpu_state_dual_t cores[2];
        if (core == 0) { *pc = cores[0].r[15]; *sp = cores[0].r[13]; }
        else { *pc = cores[1].r[15]; *sp = cores[1].r[13]; }
    }
}

/* Sim-time stamp for the runner (multi-board lockstep edge stamps +
 * skew/pace accounting): total retired cycles on core 0. Exact as a
 * double below 2^53. Synchronous with picoemu_step.
 *
 * The ARM value is derived from the guest timer (time_us) plus the
 * sub-microsecond cycle remainder, NOT global_cycle_count: the fast ARM
 * step path advances timer/cycle accounting without incrementing that
 * devtools counter, so the two drifted ~22% apart (measured: a 9 ms
 * scheduled component pulse read 10.97 ms from micros()). Deriving from
 * timer_state makes micros() and this counter the same clock by
 * construction, which is what sub-tick component edge scheduling needs. */
/* Guest µs clock (TIMER0) as a double, for host diagnostics that must
 * compare the schedule domain (cycles) against the clock the guest reads. */
double picoemu_time_us(void) {
    return (double)timer_state.time_us
         + (double)timing_config.cycle_accumulator
           / (double)(timing_config.cycles_per_us ? timing_config.cycles_per_us : 1);
}

double picoemu_cycle_count(void) {
    extern uint64_t global_cycle_count;
    if (current_arch == ARCH_RV32)
        return (double)rv_cores[0].cycle_count;
    return (double)timer_state.time_us
             * (double)(timing_config.cycles_per_us ? timing_config.cycles_per_us : 1)
         + (double)timing_config.cycle_accumulator;
}

uint8_t *picoemu_get_flash_ptr(void) {
    return cpu.flash;
}

uint8_t *picoemu_get_sram_ptr(void) {
    return rv_bus.sram;
}

/* USB comprehesion probe: (enum<<16)|ctrl_state, for diagnosing stalls */
uint32_t picoemu_usb_state32(void) {
    extern int usb_enum_state_dbg(void);
    extern int usb_ctrl_state_dbg(void);
    return ((uint32_t)(uint32_t)usb_enum_state_dbg() << 16) |
           (uint32_t)(uint32_t)usb_ctrl_state_dbg();
}

/* ============ Completed WASM controls (cores/JIT/debug/flash/SD/net) ============ */

void picoemu_set_cores(int n) {
    wasm_corepool_set_num_cores(n);
    if (n == 1) num_active_cores = 1;
    else if (n == 2) num_active_cores = 2;
}
int picoemu_get_cores(void) { return wasm_corepool_num_cores(); }
void picoemu_set_quantum(int q) { corepool_set_step_quantum(q); }
void picoemu_set_jit(int on) { jit_enable(on ? 1 : 0); }
void picoemu_set_debug(int on, int core) {
    extern cpu_state_dual_t cores[2];
    if (core < 0 || core > 1) {
        cores[0].debug_enabled = on ? 1 : 0;
        cores[1].debug_enabled = on ? 1 : 0;
        rv_cores[0].debug_enabled = on ? 1 : 0;
        rv_cores[1].debug_enabled = on ? 1 : 0;
    } else if (current_arch == ARCH_RV32) {
        rv_cores[core].debug_enabled = on ? 1 : 0;
    } else {
        cores[core].debug_enabled = on ? 1 : 0;
    }
}
void picoemu_set_semihosting(int on) { semihosting_enabled = on ? 1 : 0; }
/* RVDIAG-TEMP: hart0 register peek for boot tracing (remove after). */

/* Flash persistence via MEMFS (/flash.bin + /persist for IDBFS) */
int picoemu_flash_save(void) {
    FILE *f = fopen("/flash.bin", "wb");
    if (!f) return 0;
    size_t n = fwrite(cpu.flash, 1, FLASH_SIZE_MAX, f);
    fclose(f);
    EM_ASM({ try { if (typeof FS !== 'undefined' && FS.syncfs) FS.syncfs(function(){}); } catch(e) {} });
    return (int)n;
}
int picoemu_flash_load(void) {
    FILE *f = fopen("/flash.bin", "rb");
    if (!f) f = fopen("/persist/picoemu_flash.bin", "rb");
    if (!f) return 0;
    size_t n = fread(cpu.flash, 1, FLASH_SIZE_MAX, f);
    fclose(f);
    return (int)n;
}
int picoemu_flash_write(const uint8_t *data, int len, int offset) {
    if (!data || len <= 0) return 0;
    if (offset < 0) offset = 0;
    if ((uint32_t)offset >= FLASH_SIZE_MAX) return 0;
    if ((uint32_t)len > FLASH_SIZE_MAX - (uint32_t)offset) len = (int)(FLASH_SIZE_MAX - (uint32_t)offset);
    memcpy(cpu.flash + offset, data, (size_t)len);
    return len;
}

/* SD/eMMC images from JS buffers -> MEMFS -> native init + SPI attach */
int picoemu_sdcard_load(const uint8_t *data, int len, int spi_num) {
    if (!data || len <= 0) return -1;
    FILE *f = fopen("/sdcard.img", "wb");
    if (!f) return -1;
    fwrite(data, 1, (size_t)len, f);
    fclose(f);
    if (wasm_sdcard_on) { sdcard_flush(&wasm_sdcard); sdcard_cleanup(&wasm_sdcard); wasm_sdcard_on = 0; }
    size_t mb = ((size_t)len + (1024*1024-1)) / (1024*1024);
    if (mb < 1) mb = 1;
    if (sdcard_init(&wasm_sdcard, "/sdcard.img", mb * 1024 * 1024) < 0) return -1;
    spi_attach_device(spi_num, sdcard_spi_xfer, sdcard_spi_cs, &wasm_sdcard);
    sdcard_watch_attach(&wasm_sdcard);
    wasm_sdcard_on = 1;
    return 0;
}
int picoemu_emmc_load(const uint8_t *data, int len, int spi_num) {
    if (!data || len <= 0) return -1;
    FILE *f = fopen("/emmc.img", "wb");
    if (!f) return -1;
    fwrite(data, 1, (size_t)len, f);
    fclose(f);
    if (wasm_emmc_on) { emmc_flush(&wasm_emmc); emmc_cleanup(&wasm_emmc); wasm_emmc_on = 0; }
    size_t mb = ((size_t)len + (1024*1024-1)) / (1024*1024);
    if (mb < 1) mb = 1;
    if (emmc_init(&wasm_emmc, "/emmc.img", mb * 1024 * 1024) < 0) return -1;
    spi_attach_device(spi_num, emmc_spi_xfer, emmc_spi_cs, &wasm_emmc);
    wasm_emmc_on = 1;
    return 0;
}

/* Virtual net + W5500 + SDD + pico-eth board */
int picoemu_net_enable(int live) {
    if (!wasm_vnet_on) { vnet_init(); wasm_vnet_on = 1; }
    if (live && !wasm_w5500_on) {
        w5500_init(&wasm_w5500);
        w5500_set_live(&wasm_w5500, 1);
        wasm_w5500_on = 1;
    }
    return 1;
}
/* Called by w5500_macraw_attach() (shared with native): the MACRAW path
 * brought vnet up itself, so mark the WASM flag — otherwise picoemu_step
 * skips vnet_poll() and gateway frames never arrive. */
void w5500_macraw_vnet_mark(void) {
    wasm_vnet_on = 1;
}
/* Same for the W6300 MACRAW path. */
void w6300_macraw_vnet_mark(void) {
    wasm_vnet_on = 1;
}
/* Single-gateway switch for the browser/Node UI (default ON). */
void picoemu_w5500_gw_enable(int on) {
    w5500_gw_enable_set(on);
}
/* pico-eth board (WIZnet W5500-EVB-Pico) for the browser/Node builds.
 * on=0 detaches; live=1 mirrors SEND to the WS proxy like -net-live. */
int picoemu_board_eth(int on, int live, int spi) {
    if (!on) { w5500_board_detach(); return 0; }
    if (spi < 0 || spi > 1) spi = 0;
    if (w5500_board_enabled()) {
        w5500_board_set_live(live);
        return 1;
    }
    w5500_board_attach(spi, live);
    return 1;
}
/* pico-enc board (ENC28J60 module): raw MAC over SPI0, CS17/INT21. */
int picoemu_board_enc(int on, int spi) {
    if (!on) { enc28j60_board_detach(); return 0; }
    if (spi < 0 || spi > 1) spi = 0;
    if (enc28j60_board_enabled()) return 1;
    enc28j60_board_attach(spi);
    return 1;
}
/* pico-w6300 board (WIZnet W6300-EVB-Pico): QSPI-single on the same
 * PL022 path; CSn=16/RSTn=22/INTn=15. */
int picoemu_board_eth6300(int on, int live, int spi) {
    if (!on) { w6300_board_detach(); return 0; }
    if (spi < 0 || spi > 1) spi = 0;
    if (w6300_board_enabled()) {
        w6300_board_set_live(live);
        return 1;
    }
    w6300_board_attach(spi, live);
    return 1;
}
/* W6300 live floating device + gateway switch (mirrors W5500 pair). */
int picoemu_net_enable6300(int live) {
    if (!wasm_vnet_on) { vnet_init(); wasm_vnet_on = 1; }
    if (live && !wasm_w6300_on) {
        w6300_init(&wasm_w6300);
        w6300_set_live(&wasm_w6300, 1);
        wasm_w6300_on = 1;
    }
    return 1;
}
void picoemu_w6300_gw_enable(int on) {
    w6300_gw_enable_set(on);
}
/* Boards are direct SPI attaches, not registry members: a clean-slate
 * detach wipes them, so put enabled boards back onto empty slots only.
 * An explicit spimirror that claimed the bus keeps it. */
static void sdd_reattach_boards(void) {
    if (w5500_board_enabled() &&
        spi_state[w5500_board_spi()].device.xfer == NULL)
        w5500_board_reattach();
    if (w6300_board_enabled() &&
        spi_state[w6300_board_spi()].device.xfer == NULL)
        w6300_board_reattach();
    if (enc28j60_board_enabled() &&
        spi_state[enc28j60_board_dev()->board_spi].device.xfer == NULL)
        enc28j60_board_reattach();
    qdev_psram_spi_reattach_if_empty(); /* PL022 PSRAM (same pattern) */
}

/* Explicit clean slate: detaches every device (I2C + SPI) and the mirrors.
 * The JS host calls this once per boot, then adds all of its mirrors with
 * `picoemu_sdd_add_keep` so they coexist. */
void picoemu_sdd_reset(void) {
    sdd_init();
    sdd_reattach_boards();
}

/* Additive attach: register one more SDD without resetting the registry.
 * The old single-call API below resets on every call, so attaching an I2C
 * mirror and then an SPI mirror detached the I2C one (observed: FT6206 at
 * 0x38 stopped ACKing whenever the same circuit also had an SPI model). */
int picoemu_sdd_add_keep(const char *arg) {
    if (!arg) return -1;
    int rc = sdd_create_from_arg((char*)arg);
    sdd_reattach_boards();
    return rc;
}

/* Legacy single-shot attach: reset + add (kept for callers that expect the
 * clean slate). The runner uses _reset + _add_keep. */
int picoemu_sdd_add(const char *arg) {
    if (!arg) return -1;
    picoemu_sdd_reset();
    int rc = sdd_create_from_arg((char*)arg);
    sdd_reattach_boards();
    return rc;
}
/* ETH mesh RX from BroadcastChannel/WebSocket proxy -> vnet */
/* Guard: don't mirror the injected gateway frame back to the gateway.
 * Pointer identity — NOT a boolean around the whole delivery — matters:
 * the CYW43 room GATT responder (cyw43_vnet_rx, ethertype 0x88B6) builds
 * its ATT reply synchronously INSIDE this delivery. A boolean guard would
 * silently drop that reply (BLE ADV beacons are emitted from the poll loop,
 * so they escaped the bug); the pointer check suppresses only the original
 * injected buffer and lets the newly-allocated reply reach the WS uplink. */
static const uint8_t *eth_from_gateway_ptr = 0;
static int eth_from_gateway_len = 0;
int picoemu_eth_push_rx(const uint8_t *data, int len) {
    if (!data || len < 14 || len > 1522) return -1;
    if (!wasm_vnet_on) { vnet_init(); wasm_vnet_on = 1; }
    eth_from_gateway_ptr = data;
    eth_from_gateway_len = len;
    vnet_tx_frame(-1, data, len);
    eth_from_gateway_ptr = 0;
    eth_from_gateway_len = 0;
    return 0;
}

/* WS gateway uplink: ring of guest-originated ETH frames for the browser
 * to forward (raw) to the Go gateway. Enabled via picoemu_eth_set_uplink. */
#define WS_UPLINK_N 32
#define WS_UPLINK_MTU 1522
static uint8_t ws_up_buf[WS_UPLINK_N][WS_UPLINK_MTU];
static int ws_up_len[WS_UPLINK_N];
static int ws_up_head = 0, ws_up_tail = 0, ws_up_on = 0;

static void ws_uplink_mirror(const uint8_t *frame, int len) {
    if (!ws_up_on) return;
    if (frame && frame == eth_from_gateway_ptr && len == eth_from_gateway_len) return;
    if (!frame || len < 14 || len > WS_UPLINK_MTU) return;
    int n = (ws_up_head + 1) % WS_UPLINK_N;
    if (n == ws_up_tail) return;  /* full: drop oldest? no, drop newest */
    memcpy(ws_up_buf[ws_up_head], frame, (size_t)len);
    ws_up_len[ws_up_head] = len;
    ws_up_head = n;
}

void picoemu_eth_set_uplink(int on) {
    ws_up_on = on ? 1 : 0;
    if (on) {
        if (!wasm_vnet_on) { vnet_init(); wasm_vnet_on = 1; }
        vnet_ws_mirror = ws_uplink_mirror;
    } else {
        vnet_ws_mirror = NULL;
        ws_up_head = ws_up_tail = 0;
    }
}

/* CYW43 WiFi enable (mirrors native -wifi/-nodhcp): powers the gSPI
 * model and attaches its vnet port. nodhcp=1 disables the fake
 * DHCP/DNS/ARP/ICMP/NDP server so a WS gateway provides them. */
static int wifi_inited = 0;
static void wifi_ensure_init(void) {
    cyw43.enabled = 1;
    if (!wifi_inited) {
        wifi_inited = 1;
        cyw43_init();  /* pio_num=-1 for autodetect + default scan APs */
    }
    if (!wasm_vnet_on) { vnet_init(); wasm_vnet_on = 1; }
    cyw43_vnet_attach();
}
int picoemu_wifi_enable(int nodhcp) {
    if (nodhcp) cyw43_no_fake_dhcp = 1;
    wifi_ensure_init();
    return 1;
}

/* Drain one queued frame into out[], up to maxlen. Returns frame length,
 * 0 when empty, -1 when the frame doesn't fit (retry with bigger buffer). */
int picoemu_eth_pop_tx(uint8_t *out, int maxlen) {
    if (ws_up_head == ws_up_tail) return 0;
    int len = ws_up_len[ws_up_tail];
    if (!out || len > maxlen) return -1;
    memcpy(out, ws_up_buf[ws_up_tail], (size_t)len);
    ws_up_tail = (ws_up_tail + 1) % WS_UPLINK_N;
    return len;
}

/* Per-instance CYW43 MAC (browser parity with native -mac). Without this,
 * every board in a shared room uses DE:AD:BE:EF:CA:FE, so a BLE ADV from
 * one peer is filtered by another peer's `memcmp(frame+14, own_mac, 6)`
 * in cyw43_vnet_rx. Set before _wifi_enable / first step. */
int picoemu_set_mac(const uint8_t *mac) {
    if (!mac) return -1;
    cyw43_set_mac(mac);
    memcpy(cyw43.mac_addr, mac, 6);
    memcpy(cyw43.bt_local_addr, mac, 6);
    return 0;
}

/* BLE HCI uplink for browsers (mirrors --bt-hci without sockets):
 * enable JS H4 ring, drain guest->controller packets, inject replies. */
/* CYW43 chip-GPIO output state (WL_GPIO0 = Pico W onboard LED). */
EMSCRIPTEN_KEEPALIVE
uint32_t picoemu_cyw43_gpio_out(void) { return cyw43_chip_gpio_out_state(); }

int picoemu_bt_hci_enable(int on) {
    wifi_ensure_init();
    cyw43_bt_hci_js_enable(on);
    return 1;
}
int picoemu_bt_hci_pop_tx(uint8_t *out, int maxlen) {
    return cyw43_bt_hci_js_pop(out, maxlen);
}
int picoemu_bt_hci_push_rx(const uint8_t *data, int len) {
    if (!data || len < 2 || len > 1088) return -1;
    cyw43_bt_hci_js_push(data, len);
    return 0;
}
/* Guest-DB bridge: host registers one guest GATT attribute (handle/UUID/
 * props/value) with the HCI ATT responder before a central connects. Guest
 * rows survive bt_gatt_db_reset(), so Bumble reads the guest table, not the
 * engine's static DB. The same table can be registered by the guest itself
 * with vendor HCI command 0xFCD2. */
int picoemu_gatt_register_attr(uint16_t handle, uint16_t uuid, uint8_t props,
                               const uint8_t *val, int vlen) {
    if (vlen > 0 && !val) return 0;
    return bt_gatt_register_attr(handle, uuid, props, val, vlen);
}
/* 128-bit UUID variant: uuid128 points at 16 bytes (little-endian as on
 * the air). Same preservation semantics as the 16-bit export. */
int picoemu_gatt_register_attr128(uint16_t handle, const uint8_t *uuid128,
                                  uint8_t props, const uint8_t *val, int vlen) {
    if (!uuid128 || (vlen > 0 && !val)) return 0;
    return bt_gatt_register_attr128(handle, uuid128, props, val, vlen);
}
/* W5500 proxy RX into live device(s). The pico-eth board owns its own
 * instance; when it is on, the proxy targets it (same 8-socket model). */
int picoemu_w5500_push_rx(int sock, const uint8_t *data, int len) {
    extern int picoemu_w5500_dev_push_rx(w5500_t *dev, int sock, const uint8_t *data, int len);
    if (w5500_board_enabled())
        return picoemu_w5500_dev_push_rx(w5500_board_dev(), sock, data, len);
    if (!wasm_w5500_on) return -1;
    return picoemu_w5500_dev_push_rx(&wasm_w5500, sock, data, len);
}
int picoemu_w5500_push_status(int sock, int code) {
    extern int picoemu_w5500_dev_push_status(w5500_t *dev, int sock, int code);
    if (w5500_board_enabled())
        return picoemu_w5500_dev_push_status(w5500_board_dev(), sock, code);
    if (!wasm_w5500_on) return -1;
    return picoemu_w5500_dev_push_status(&wasm_w5500, sock, code);
}
/* W6300 proxy RX into live device(s). The pico-w6300 board owns its own
 * instance; when it is on, the proxy targets it (same 8-socket model). */
int picoemu_w6300_push_rx(int sock, const uint8_t *data, int len) {
    extern int picoemu_w6300_dev_push_rx(w6300_t *dev, int sock, const uint8_t *data, int len);
    if (w6300_board_enabled())
        return picoemu_w6300_dev_push_rx(w6300_board_dev(), sock, data, len);
    if (!wasm_w6300_on) return -1;
    return picoemu_w6300_dev_push_rx(&wasm_w6300, sock, data, len);
}
int picoemu_w6300_push_status(int sock, int code) {
    extern int picoemu_w6300_dev_push_status(w6300_t *dev, int sock, int code);
    if (w6300_board_enabled())
        return picoemu_w6300_dev_push_status(w6300_board_dev(), sock, code);
    if (!wasm_w6300_on) return -1;
    return picoemu_w6300_dev_push_status(&wasm_w6300, sock, code);
}

/* Devtools: all 18 tools over MEMFS (tmp bins) + query hooks */
int picoemu_coverage_start(void) { coverage_init(); coverage_enabled = 1; return 1; }
int picoemu_coverage_dump(void) { coverage_dump("/coverage.bin"); coverage_report(); return 1; }
int picoemu_trace_start(void) { trace_init("/trace.bin"); return 1; }
void picoemu_trace_stop(void) { trace_cleanup(); }
int picoemu_hotspots_start(int n) { hotspots_init(); hotspots_enabled = 1; hotspots_top_n = n > 0 ? n : 20; return 1; }
int picoemu_hotspots_report(void) { hotspots_report(); return 1; }
int picoemu_profile_start(void) { profile_init(); profile_enabled = 1; return 1; }
int picoemu_profile_dump(void) { profile_dump("/profile.csv"); profile_report(); return 1; }
int picoemu_callgraph_start(void) { callgraph_init(); callgraph_enabled = 1; return 1; }
int picoemu_callgraph_dump(void) { callgraph_dump("/callgraph.dot"); return 1; }
int picoemu_gpiotrace_start(void) { gpio_trace_init("/gpio.vcd"); return 1; }
void picoemu_gpiotrace_stop(void) { gpio_trace_cleanup(); }
int picoemu_irqlat_start(void) { irq_latency_enabled = 1; return 1; }
int picoemu_irqlat_report(void) { irq_latency_report(); return 1; }
int picoemu_stackcheck_start(void) { stack_check_enabled = 1; return 1; }
int picoemu_stackcheck_report(void) { stack_check_report(); return 1; }
int picoemu_symbols_load(const char *path) { return symbols_load(path); }
int picoemu_watch_add(uint32_t addr, uint32_t len) { return watch_add(addr, len); }
int picoemu_fault_add(const char *spec) { return fault_add(spec); }
int picoemu_script_load(const uint8_t *data, int len) {
    if (!data || len <= 0) return -1;
    FILE *f = fopen("/script.txt", "wb");
    if (!f) return -1;
    fwrite(data, 1, (size_t)len, f);
    fclose(f);
    return script_init("/script.txt");
}
int picoemu_expect_start(const char *path) { expect_init(path); return 1; }
int picoemu_expect_check(void) { return expect_check(); }
int picoemu_heatmap_start(void) { mem_heatmap_init(); mem_heatmap_enabled = 1; return 1; }
int picoemu_heatmap_dump(void) { mem_heatmap_dump("/heatmap.csv"); return 1; }
void picoemu_set_buslog(int uart, int spi, int i2c) {
    log_uart_enabled = uart ? 1 : 0;
    log_spi_enabled = spi ? 1 : 0;
    log_i2c_enabled = i2c ? 1 : 0;
}

