/* Pico-emu RP2040 Emulator - Unified Main (Single & Dual-Core)
 *
 * This main.c handles both single-core and dual-core emulation modes.
 * Detects hardware based on emulator.h definitions.
 *
 * Features:
 *   - Automatic single/dual-core detection
 *   - Vector table at FLASH_BASE (0x10000000) with 0x100 offset to code
 *   - Unified peripheral initialization
 *   - Debug mode support for both cores
 *   - Status monitoring and statistics
 *   - Non-blocking stdin polling for UART Rx (-stdin flag)
 *   - GDB remote debugging support (-gdb flag)
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <errno.h>
#include "devtools.h"
#include "rp2350_rv/rv_cpu.h"
#include "rp2350_rv/rv_clint.h"
#include "rp2350_rv/rv_membus.h"
#include "rp2350_rv/rv_bootrom.h"
#include "rp2350_rv/rv_icache.h"
#include "rp2350_rv/rp2350_periph.h"
#include "rp2350_rv/rp2350_memmap.h"
#include "rp2350_rv/picobin.h"
#include "secureboot.h"
#include "qspidev.h"
#include "swd.h"
#include "harness.h"
#include "tui.h"
#include "rp2350_arm/m33_cpu.h"

/* Architecture selection */
typedef enum { ARCH_M0PLUS, ARCH_RV32, ARCH_M33 } arch_t;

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
#include "gdb.h"
#include "usb.h"
#include "rtc.h"
#include "netbridge.h"
#include "wire.h"
#include "storage.h"
#include "sdcard.h"
#include "emmc.h"
#include "fuse_mount.h"
#include "corepool.h"
#include "cyw43.h"
#include "savestate.h"
#include "usbdev.h"
#include "vnet.h"
#include "sdd.h"
#include "w5500.h"
#include "w6300.h"
#include "enc28j60.h"


int any_core_running(void);

/* ============================================================================
 * UART Stdin Polling
 *
 * When enabled with -stdin, polls stdin for input and stages bytes until the
 * guest console that can actually consume them is ready. Uses non-blocking
 * I/O to avoid stalling the emulator.
 * ============================================================================ */

static int stdin_enabled = 0;
static int stdin_saved_flags = -1;
static int stdin_is_tty = 0;
static int stdin_termios_saved = 0;
static struct termios stdin_saved_termios;

#define STDIN_PENDING_SIZE 1024

typedef enum {
    STDIN_TARGET_NONE = 0,
    STDIN_TARGET_UART0,
    STDIN_TARGET_USB_CDC,
} stdin_target_t;

static uint8_t stdin_pending[STDIN_PENDING_SIZE];
static size_t stdin_pending_head = 0;
static size_t stdin_pending_tail = 0;
static size_t stdin_pending_count = 0;
static int stdin_pending_overflow_reported = 0;
static int stdin_saw_cr = 0;

/* RISC-V runtime state lives at file scope so execution and final status
 * reporting can reference the same harts and bus. */
static rv_cpu_state_t rv_cores[2];
static rv_membus_state_t rv_bus;
static rv_icache_t rv_icache;

static int stdin_pending_push(uint8_t byte) {
    if (stdin_pending_count >= STDIN_PENDING_SIZE) {
        if (!stdin_pending_overflow_reported) {
            fprintf(stderr, "[stdin] Host input queue full, dropping bytes\n");
            stdin_pending_overflow_reported = 1;
        }
        return 0;
    }

    stdin_pending[stdin_pending_head] = byte;
    stdin_pending_head = (stdin_pending_head + 1) % STDIN_PENDING_SIZE;
    stdin_pending_count++;
    return 1;
}

static int stdin_pending_peek(uint8_t *byte) {
    if (stdin_pending_count == 0) {
        return 0;
    }

    *byte = stdin_pending[stdin_pending_tail];
    return 1;
}

static void stdin_pending_pop(void) {
    if (stdin_pending_count == 0) {
        return;
    }

    stdin_pending_tail = (stdin_pending_tail + 1) % STDIN_PENDING_SIZE;
    stdin_pending_count--;
}

static int stdin_uart0_rx_ready(void) {
    uint32_t uart0_cr = uart_state[0].cr;
    return (uart0_cr & UART_CR_UARTEN) && (uart0_cr & UART_CR_RXE);
}

static int stdin_uart0_console_active(void) {
    return stdin_uart0_rx_ready() && uart_stdio_active(0);
}

static void uart_stdin_init(void) {
    stdin_is_tty = isatty(STDIN_FILENO);
    stdin_pending_head = 0;
    stdin_pending_tail = 0;
    stdin_pending_count = 0;
    stdin_pending_overflow_reported = 0;
    stdin_saw_cr = 0;

    /* Set stdin to non-blocking mode */
    int flags = fcntl(STDIN_FILENO, F_GETFL, 0);
    if (flags != -1) {
        stdin_saved_flags = flags;
        fcntl(STDIN_FILENO, F_SETFL, flags | O_NONBLOCK);
    }

    /* Interactive terminal input should behave like a serial console:
     * disable local echo and canonical line buffering, but keep ISIG so
     * Ctrl-C still works as expected on the host. */
    if (stdin_is_tty && tcgetattr(STDIN_FILENO, &stdin_saved_termios) == 0) {
        struct termios raw = stdin_saved_termios;
        raw.c_lflag &= ~(ECHO | ICANON);
        raw.c_iflag &= ~(IXON | ICRNL);
        raw.c_cc[VMIN] = 0;
        raw.c_cc[VTIME] = 0;
        if (tcsetattr(STDIN_FILENO, TCSANOW, &raw) == 0) {
            stdin_termios_saved = 1;
        }
    }
}

static void uart_stdin_cleanup(void) {
    if (stdin_termios_saved) {
        tcsetattr(STDIN_FILENO, TCSANOW, &stdin_saved_termios);
        stdin_termios_saved = 0;
    }

    if (stdin_saved_flags != -1) {
        fcntl(STDIN_FILENO, F_SETFL, stdin_saved_flags);
        stdin_saved_flags = -1;
    }
}

/* Select the most likely guest input target for stdin.
 * USB CDC wins when viable: a guest with enumerated CDC + armed OUT
 * buffers is interactively reading USB (MP REPL). UART TX alone (e.g.
 * MP's boot banner on UART0, which nothing reads) must not steal its
 * input. Guests without USB (littleOS) fall through to UART untouched. */
static stdin_target_t stdin_select_target(void) {
    int usb_ready = usb_cdc_stdout_enabled && usb_cdc_stdio_active();
    int uart_ready = stdin_uart0_rx_ready();
    int uart_console_ready = stdin_uart0_console_active();

    if (usb_ready) {
        return STDIN_TARGET_USB_CDC;
    }

    if (uart_console_ready) {
        return STDIN_TARGET_UART0;
    }

    if (uart_ready) {
        return STDIN_TARGET_UART0;
    }

    return STDIN_TARGET_NONE;
}

static void stdin_pending_flush(void) {
    stdin_target_t target = stdin_select_target();
    uint8_t byte;

    while (target != STDIN_TARGET_NONE && stdin_pending_peek(&byte)) {
        int pushed = 0;

        if (target == STDIN_TARGET_USB_CDC) {
            /* USB CDC (MicroPython REPL): pass bytes through unchanged.
             * The REPL treats CR as Enter; translating to LF breaks line
             * submission (input echoes but never executes). */
            pushed = usb_cdc_rx_push(byte);
        } else {
            /* UART shells (littleOS): normalize CR/CRLF to LF so Enter
             * reliably submits a single line. */
            if (byte == '\r') {
                pushed = uart_rx_push(0, '\n');
                stdin_saw_cr = 1;
            } else if (byte == '\n') {
                if (stdin_saw_cr) {
                    stdin_saw_cr = 0;
                    stdin_pending_pop();
                    continue;
                }
                pushed = uart_rx_push(0, byte);
            } else {
                stdin_saw_cr = 0;
                pushed = uart_rx_push(0, byte);
            }
        }

        if (!pushed) {
            break;
        }

        stdin_pending_pop();
    }
}

/* Poll stdin and push any available bytes into the guest console.
 * Bytes stay buffered until the chosen guest console is ready. */
static void uart_stdin_poll(void) {
    struct pollfd pfd = { .fd = STDIN_FILENO, .events = POLLIN };
    if (poll(&pfd, 1, 0) > 0 && (pfd.revents & POLLIN)) {
        uint8_t buf[16];
        ssize_t n = read(STDIN_FILENO, buf, sizeof(buf));
        if (n > 0) {
            for (ssize_t i = 0; i < n; i++) {
                /* Queue raw bytes; CR/LF normalization happens per-target
                 * in stdin_pending_flush (USB wants raw CR, UART wants LF). */
                stdin_pending_push(buf[i]);
            }
        }
    }

    stdin_pending_flush();
}

static void attach_spi_devices(sdcard_t *sdcard, const char *sdcard_path, int sdcard_spi,
                               emmc_t *emmc_dev, const char *emmc_path, int emmc_spi) {
    if (sdcard_path) {
        spi_attach_device(sdcard_spi, sdcard_spi_xfer, sdcard_spi_cs, sdcard);
        sdcard_watch_attach(sdcard);
    }
    if (emmc_path) {
        spi_attach_device(emmc_spi, emmc_spi_xfer, emmc_spi_cs, emmc_dev);
    }
}

static void reset_runtime_peripherals(const char *tap_name) {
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

    if (cyw43.enabled) {
        cyw43_init();
        fprintf(stderr, "[WiFi] CYW43439 emulation enabled\n");
        if (tap_name && cyw43.tap_fd < 0) {
            if (cyw43_tap_open(tap_name) < 0) {
                fprintf(stderr, "[WiFi] Failed to open TAP interface '%s'\n", tap_name);
            }
        }
    }
}

/* Bootrom re-entry on watchdog reset (ARM): the bootrom re-parses
 * the picobin every reset, so a partitioned image must re-apply its
 * LOAD_MAP + partition ENTRY_POINT/VTOR. cpu_reset_core() alone takes
 * SP/PC from the flash-base vector table, which for partitioned
 * images is the sector-0 partition-table block (PicoMite RP2350
 * intentional-reboot faulted at PC=0x10000110 / ASCII). Mirrors the
 * initial-boot block in main(); no-op when no partition selected. */
/* Power-cycle plumbing (harness hook targets; set in main() once the
 * CLI locals exist). g_main_is_rv mirrors the resolved arch. */
static int g_main_is_rv = 0;
static const char *g_pc_tap_name = NULL;
static sdcard_t *g_pc_sdcard = NULL;
static const char *g_pc_sdcard_path = NULL;
static int g_pc_sdcard_spi = 1;
static emmc_t *g_pc_emmc = NULL;
static const char *g_pc_emmc_path = NULL;
static int g_pc_emmc_spi = 0;
static void bootrom_stage_reentry(int is_rv);

static void bootrom_reapply_arm_partition(void) {
    picobin_info_t pbi = picobin_scan_arch_extended(cpu.flash,
                                                    FLASH_SIZE_MAX,
                                                    4096, 0);
    if (pbi.found && pbi.selected_partition >= 0 && pbi.entry_pc != 0) {
        uint8_t *sram = rp2350_sram_ptr ? rp2350_sram_ptr : cpu.ram;
        uint32_t sram_size = rp2350_sram_ptr ? 520 * 1024 : RAM_SIZE;
        picobin_apply_load_map(&pbi, cpu.flash, FLASH_SIZE_MAX,
                               sram, sram_size);
        cores[CORE0].r[13] = pbi.entry_sp ? pbi.entry_sp : cores[CORE0].r[13];
        cores[CORE0].r[15] = pbi.entry_pc & ~1u; /* Thumb bit via xPSR.T */
        if (pbi.vtor != 0)
            cores[CORE0].vtor = pbi.vtor & 0xFFFFFF80u;
        fprintf(stderr,
                "[M33] Partition %d boot: PC=0x%08X SP=0x%08X VTOR=0x%08X (block at flash offset 0x%04X)\n",
                pbi.selected_partition, cores[CORE0].r[15],
                cores[CORE0].r[13], cores[CORE0].vtor, pbi.block_offset);
    } else if (loader_ram_block_count() > 0) {
        /* RAM-target image (bootrom REBOOT_TYPE_RAM_IMAGE): the
         * flash vector cpu_reset_core just took is meaningless
         * (erased flash); resolve LOAD_MAP + ENTRY_POINT/vector
         * from the SRAM window instead. Gated on RAM blocks so
         * flash images keep the legacy boot byte-identical. */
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
            fprintf(stderr,
                    "[M33] RAM image boot (watchdog re-entry): PC=0x%08X SP=0x%08X VTOR=0x%08X\n",
                    cores[CORE0].r[15], cores[CORE0].r[13], cores[CORE0].vtor);
        }
    }
}

/* Bootrom re-entry on watchdog reset (RV32): re-apply the picobin
 * LOAD_MAP and boot at the IMAGE_DEF entry with the bootrom handoff
 * (a0=0 boot flags, a1=block address), mirroring initial RV boot.
 * Resetting to PC=0 instead left the hart fetching ROM/null space
 * (TinyOS RV watchdog reboot spun at PC=0x4). Raw-image boots have
 * no picobin/ELF entry here and keep the legacy reset-to-0. */
static void bootrom_reapply_rv_entry(void) {
    picobin_info_t pbi = picobin_scan_arch_extended(cpu.flash,
                                                    rv_bus.flash_size,
                                                    4096, 1);
    if (pbi.found && pbi.entry_pc != 0) {
        picobin_apply_load_map(&pbi, cpu.flash, rv_bus.flash_size,
                               rv_bus.sram, RV_SRAM_SIZE);
        rv_cpu_reset(&rv_cores[0], pbi.entry_pc);
        if (pbi.entry_sp != 0)
            rv_cores[0].x[2] = pbi.entry_sp;  /* SP */
        rv_cores[0].x[10] = 0;                /* a0 = boot flags */
        rv_cores[0].x[11] = pbi.block_addr;   /* a1 = picobin block */
        fprintf(stderr, "[RV] Picobin boot: PC=0x%08X SP=0x%08X (%s)\n",
                pbi.entry_pc, pbi.entry_sp,
                pbi.is_riscv ? "RISC-V" : "ARM");
    } else if (loader_ram_block_count() > 0) {
        /* RAM-target RV image: entry from the SRAM-window picobin
         * (or the window base default), LOAD_MAPs applied onto the
         * hart SRAM that survived the watchdog reset (no re-copy
         * of the loader image here — the guest's SRAM persists). */
        picobin_info_t rpbi;
        uint32_t ram_pc = loader_ram_entry_addr(), ram_sp = 0;
        int have_ram_picobin = loader_ram_image_info(1, &rpbi);
        if (pbi.found)
            picobin_apply_load_map(&pbi, cpu.flash, rv_bus.flash_size,
                                   rv_bus.sram, RV_SRAM_SIZE);
        if (have_ram_picobin && rpbi.entry_pc != 0)
            ram_pc = rpbi.entry_pc, ram_sp = rpbi.entry_sp;
        if (have_ram_picobin)
            picobin_apply_load_map(&rpbi, cpu.flash, rv_bus.flash_size,
                                   rv_bus.sram, RV_SRAM_SIZE);
        rv_cpu_reset(&rv_cores[0], ram_pc);
        if (ram_sp != 0)
            rv_cores[0].x[2] = ram_sp;
        rv_cores[0].x[10] = 0;
        rv_cores[0].x[11] = have_ram_picobin ? rpbi.block_addr : 0;
        fprintf(stderr, "[RV] RAM image boot: PC=0x%08X SP=0x%08X\n",
                ram_pc, ram_sp);
    } else if (elf_entry_point_get()) {
        memcpy(rv_bus.sram, cpu.ram,
               RAM_SIZE < RV_SRAM_SIZE ? RAM_SIZE : RV_SRAM_SIZE);
        if (pbi.found)
            picobin_apply_load_map(&pbi, cpu.flash, rv_bus.flash_size,
                                   rv_bus.sram, RV_SRAM_SIZE);
        rv_cpu_reset(&rv_cores[0], elf_entry_point_get());
        if (pbi.found && pbi.entry_sp != 0)
            rv_cores[0].x[2] = pbi.entry_sp;  /* SP */
        fprintf(stderr, "[RV] ELF boot: PC=0x%08X\n", elf_entry_point_get());
    } else {
        rv_cpu_reset(&rv_cores[0], 0x00000000);
    }
    rv_cpu_reset(&rv_cores[1], 0x00000000);
    rv_cores[1].is_halted = 1;
}

static void reboot_from_watchdog(const char *tap_name,
                                 sdcard_t *sdcard, const char *sdcard_path, int sdcard_spi,
                                 emmc_t *emmc_dev, const char *emmc_path, int emmc_spi) {
    fprintf(stderr, "[Watchdog] Reboot triggered\n");
    /* Scratch+REASON survive a silicon watchdog reset (clocks_init in the
     * reset below would clear them); snapshot/restore around it. */
    watchdog_snapshot_t wdog_snap;
    watchdog_snapshot(&wdog_snap);
    watchdog_reboot_pending = 0;
    clocks_state.wdog_ctrl &= ~(1u << 31);

    reset_runtime_peripherals(tap_name);
    watchdog_restore(&wdog_snap);
    /* reset_runtime_peripherals re-inits the ROM in RP2040 format
     * (rom_init): on RP2350 the ROM header/lookup-fn pointers must be
     * re-patched exactly as at initial boot, or SDK ROM trampolines
     * branch to the RP2040 lookup stub (PicoMite RP2350 post-reboot
     * HardFault). SRAM sizing persists (not re-allocated here), as on
     * silicon the 520KB window survives a watchdog reset. */
    if (membus_rp2350_mode) {
        m33_init_overlay();
        rom_patch_rp2350_arm();
    }
    /* spi_init cleared the slots; the board keeps its state, storage
     * re-attaches explicitly below (explicit flags win on conflict). */
    w5500_board_reattach();
    w6300_board_reattach();
    enc28j60_board_reattach();
    attach_spi_devices(sdcard, sdcard_path, sdcard_spi, emmc_dev, emmc_path, emmc_spi);

    /* dual_core_init resets num_active_cores to 1 and clears Core 1 bootrom
     * state. Firmware must re-launch Core 1 through the FIFO protocol. */
    dual_core_init();
    cpu_reset_core(CORE0);
    bootrom_stage_reentry(0);
}

/* Unified bootrom re-entry stage (watchdog reboot, power-cycle and
 * flash-cut restart all funnel here, mirroring silicon: the bootrom
 * re-runs from its reset vector on every reset cause).
 *   Stage 1: QSPI flash sizing — JEDEC-capacity detect with the
 *            RP2350 4 MiB floor (qdev_detect_flash_size_ex), before
 *            any picobin scan, like the bootrom's flash init.
 *   Stage 2: picobin scan + LOAD_MAP + partition/RAM-image entry
 *            (existing per-arch reapply paths). */
static void bootrom_stage_reentry(int is_rv) {
    qdev_detect_flash_size_ex(cpu.flash, FLASH_SIZE_MAX, membus_rp2350_mode);
    fprintf(stderr, "[BOOTROM] stage=flash-size detected=0x%08X window=0x%08X\n",
            (unsigned)qdev_flash_size(),
            (unsigned)qdev_flash_window_size());
    if (is_rv) {
        bootrom_reapply_rv_entry();
    } else {
        bootrom_reapply_arm_partition();
    }
    fprintf(stderr, "[BOOTROM] stage=entry %s\n", is_rv ? "rv32" : "arm");
}

/* Full power-cycle (contrast watchdog reboot: RAM did NOT survive,
 * watchdog scratch/REASON did NOT survive — clocks_init in
 * reset_runtime_peripherals clears them; no snapshot/restore here).
 * RAM clearing + flash-op re-basing happen in harness_service_power_cycle
 * (or the threaded loop's take-site) before this hook runs; flash
 * contents are kept. Registered via harness_set_power_cycle_hook. */
void emulator_power_cycle(void) {
    fprintf(stderr, "[POWER] power-cycle: RAM cleared, flash kept, cores reset\n");
    if (g_main_is_rv) memset(rv_bus.sram, 0, RV_SRAM_SIZE);
    reset_runtime_peripherals(g_pc_tap_name);
    if (membus_rp2350_mode) {
        m33_init_overlay();
        rom_patch_rp2350_arm();
    }
    w5500_board_reattach();
    w6300_board_reattach();
    enc28j60_board_reattach();
    if (g_pc_sdcard)
        attach_spi_devices(g_pc_sdcard, g_pc_sdcard_path, g_pc_sdcard_spi,
                           g_pc_emmc, g_pc_emmc_path, g_pc_emmc_spi);
    dual_core_init();
    if (g_main_is_rv) {
        bootrom_stage_reentry(1);
    } else {
        cpu_reset_core(CORE0);
        bootrom_stage_reentry(0);
    }
}

/* ============================================================================
 * Main Entry Point
 * ============================================================================ */

/* Host-I/O poll for dual_core_step's WFE fast-forward path (cooperative
 * mode only; threaded mode polls from its main thread). Mirrors the main
 * loop's periodic polls so sockets/TAP don't starve during long sleeps. */
static int ff_vnet_enabled = 0;
static int ff_w5500_live = 0;
static w5500_t *ff_w5500_dev = NULL;
static w6300_t *ff_w6300_dev = NULL;
static void ff_host_poll(void) {
    net_bridge_poll();
    wire_poll();
    cyw43_tap_poll();
    if (ff_vnet_enabled) vnet_poll();
    cyw43_bt_beacon_poll();
    cyw43_bt_hci_bridge_poll();
    /* Drain the guest->controller H2B ring even when the guest is stuck
     * in WFE delay loops (BT bring-up): without this the 8x0c03 burst
     * never reaches the bridge until much later. */
    cyw43_bt_hci_poll();
    cyw43_ndp_ra_poll();
    if (ff_w5500_live && ff_w5500_dev) w5500_poll(ff_w5500_dev);
    if (ff_w6300_dev) w6300_poll(ff_w6300_dev);
    w5500_board_poll();  /* no-op unless -board pico-eth */
    enc28j60_board_poll();  /* no-op unless -board pico-enc */
    w6300_board_poll();  /* no-op unless -board pico-w6300 */
    /* MicroPython REPL input must also drain during WFE fast-forward:
     * b.active(True) ends in mp_event_wait_indefinite (WFE loop) and
     * never returns to the REPL, so main-loop stdin polls starve and
     * later REPL lines sit in the host pipe forever. Poll here too —
     * uart_stdin_poll is side-effect-free when no bytes are ready. */
    if (stdin_enabled) uart_stdin_poll();
}

/* MIPS rate for -status (wall-clock). Throttled to ~1Hz. */
static unsigned long long status_last_inst = 0;
static uint64_t status_last_ms = 0;
static uint64_t status_now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000u + (uint64_t)ts.tv_nsec / 1000000u;
}
static void status_mips(unsigned long long inst) {
    uint64_t now = status_now_ms();
    uint64_t dt = now - status_last_ms;
    if (status_last_ms != 0 && dt >= 1000) {
        double mips = (double)(inst - status_last_inst) / (double)dt / 1000.0;
        fprintf(stderr, "[Status] %.1f MIPS (%lluM total, wall %llus)\n",
                mips, inst / 1000000u, now / 1000u);
        status_last_inst = inst;
        status_last_ms = now;
    } else if (status_last_ms == 0) {
        status_last_ms = now;
        status_last_inst = inst;
    }
}

int main(int argc, char **argv) {
    if (argc < 2) {
        fprintf(stderr, "Usage: %s <firmware.uf2> [options]\n", argv[0]);
        fprintf(stderr, "\nArchitecture:\n");
        fprintf(stderr, "  -arch <m0+|rv32>    CPU architecture (default: m0+ for RP2040)\n");
        fprintf(stderr, "                      m0+  = ARM Cortex-M0+ (RP2040)\n");
        fprintf(stderr, "                      rv32 = RISC-V Hazard3 RV32IMAC (RP2350)\n");
        fprintf(stderr, "\nOptions:\n");
        fprintf(stderr, "  -debug     Enable debug output (single-core) or Core 0 (dual-core)\n");
        fprintf(stderr, "  -debug1    Enable debug output for Core 1 (dual-core only)\n");
        fprintf(stderr, "  -asm       Show assembly instruction tracing\n");
        fprintf(stderr, "  -status    Print periodic status updates\n");
        fprintf(stderr, "  -stdin     Enable stdin polling for guest console input\n");
        fprintf(stderr, "  -gdb [port] Start GDB server (default port: %d)\n", GDB_DEFAULT_PORT);
        fprintf(stderr, "  -clock <MHz> Set CPU clock frequency (default: 1, real: 125)\n");
        fprintf(stderr, "  -cores <N|auto> Active cores per instance (1, 2, or auto; default: 1)\n");
        fprintf(stderr, "  -thread-quantum <N> Guest instructions per threaded timeslice (default: 64)\n");
        fprintf(stderr, "  -no-boot2  Skip boot2 even if detected in firmware\n");
        fprintf(stderr, "  -debug-mem Log unmapped peripheral accesses\n");
        fprintf(stderr, "  -flash <path> Persistent flash storage (2MB file)\n");
        fprintf(stderr, "  -secure-boot  Verify picobin HASH_DEF/SIGNATURE metadata; refuse boot on failure\n");
        fprintf(stderr, "  -chip <rp2040|rp2350a|rp2350b|rp2354a|rp2354b>  Chip variant (SYSPACKAGE_SEL/GPIO count; default rp2350b in RP2350 mode)\n");
        fprintf(stderr, "  -psram <MB>  Attach QSPI PSRAM at XIP 0x11000000 (MB of backing RAM; default none)\n");
        fprintf(stderr, "  -swd [clk[,dio]]  Enable SWD debug responder on SIO pins (default 30,31)\n");
        fprintf(stderr, "  -otp-pubkey-hash <hex64>  Expected SHA-256(public key) for secure boot (implies -secure-boot)\n");
        fprintf(stderr, "  -mount <dir>  Mount flash FAT filesystem via FUSE (requires -flash, may need sudo)\n");
        fprintf(stderr, "  -mount-offset <hex>  Flash offset of FAT region (default: auto-scan)\n");
        fprintf(stderr, "\nStorage:\n");
        fprintf(stderr, "  -sdcard <path>              Attach SD card image to SPI1\n");
        fprintf(stderr, "  -sdcard-spi <0|1>           SPI bus for SD card (default: 1)\n");
        fprintf(stderr, "  -sdcard-cs <pin>             SD card CS GPIO pin (default: PICOEMU_SD_CS env or 10)\n");
        fprintf(stderr, "  -sdcard-size <MB>           SD card size in MB (default: 64)\n");
        fprintf(stderr, "  -emmc <path>                Attach eMMC image to SPI0\n");
        fprintf(stderr, "  -emmc-spi <0|1>             SPI bus for eMMC (default: 0)\n");
        fprintf(stderr, "  -emmc-size <MB>             eMMC size in MB (default: 128)\n");
        fprintf(stderr, "\nNetworking:\n");
        fprintf(stderr, "  -net-uart0 <port>           Bridge UART0 to TCP server on port\n");
        fprintf(stderr, "  -net-uart1 <port>           Bridge UART1 to TCP server on port\n");
        fprintf(stderr, "  -net-uart0-connect <h:p>    Connect UART0 to remote host:port\n");
        fprintf(stderr, "  -net-uart1-connect <h:p>    Connect UART1 to remote host:port\n");
        fprintf(stderr, "\nMulti-Device Wiring:\n");
        fprintf(stderr, "  -wire-uart0 <path>          Wire UART0 to peer via Unix socket\n");
        fprintf(stderr, "  -wire-uart1 <path>          Wire UART1 to peer via Unix socket\n");
        fprintf(stderr, "  -wire-gpio <path>           Wire GPIO pins to peer via Unix socket\n");
        fprintf(stderr, "  -wire-eth <path>            Wire Ethernet frames to peer via Unix socket\n");
        fprintf(stderr, "\nWiFi (Pico W):\n");
        fprintf(stderr, "  -wifi                       Enable CYW43 WiFi chip emulation\n");
        fprintf(stderr, "  -wifi-ap SSID[:auth[:ch[:pass]]]  Add a fake AP (auth 0=open,3=WPA2)\n");
        fprintf(stderr, "  -bond-file <path>             Persistent SMP bond store (or PICOEMU_BONDS env)\n");
        fprintf(stderr, "  -psram <MB>                 Attach QSPI PSRAM at XIP 0x11000000 (MB of backing RAM; default none; persisted in save-states)\n");
        fprintf(stderr, "  -load-state <path>            Restore save-state at boot (after firmware load; PSRAM auto-configured from state if absent)\n");
        fprintf(stderr, "  -save-state <path>            Write save-state at exit                   \n");
        fprintf(stderr, "  -raw <path> <addr>            Load raw binary at addr (RV32 Linux Image)\n");
        fprintf(stderr, "  -dtb <path>                   Load DTB at 0x20080000, hand off in a1      \n");
        fprintf(stderr, "  -usb-keys <text>              HID keyboard keystrokes to guest device  \n");
        fprintf(stderr, "  -usb-msc <file>               MSC device for guest-as-HOST fw: guest sends CBWs, sectors served from file\n");
        fprintf(stderr, "  -usb-msc-host <file>          MSC host initiation vs guest-as-DEVICE (e.g. CircuitPython): emulator sends BOT CBWs, READs guest volume into file\n");
        fprintf(stderr, "  -usb-msc-host-write <file>    like -usb-msc-host but WRITEs file blocks to the guest (synced + read back)\n");
        fprintf(stderr, "  -tap <ifname>               Bridge WiFi to TAP interface (implies -wifi, sudo)\n");
        fprintf(stderr, "  -nodhcp                     Bridge DHCP/DNS to vnet/TAP (gateway provides them)\n");
        fprintf(stderr, "  -mac AA:BB:CC:DD:EE:FF      Override CYW43 MAC (implies -wifi)\n");
        fprintf(stderr, "\nVirtual Network:\n");
        fprintf(stderr, "  -net                        Create TAP + NAT for internet bridge (auto-sudo)\n");
        fprintf(stderr, "  -net-peer <path>            Mesh with another Pico-emu instance via Unix socket\n");
        fprintf(stderr, "  -net-live                   Enable W5500 live host sockets\n");
        fprintf(stderr, "  -net-live6300               Enable W6300 live host sockets\n");
        fprintf(stderr, "  -bt-hci <path>              Forward guest HCI to host controller (Bumble/BlueZ) via Unix socket\n");
        fprintf(stderr, "\nBoards (separate SPI hardware, off = zero cost):\n");
        fprintf(stderr, "  -board pico-eth             WIZnet W5500-EVB-Pico (RP2040): W5500 on SPI0\n");
        fprintf(stderr, "  -board pico-eth2            WIZnet W5500-EVB-Pico2 (RP2350): same W5500\n");
        fprintf(stderr, "                              wiring (SCK18/MOSI19/MISO16, CSn=GPIO17,\n");
        fprintf(stderr, "                              RSTn=GPIO20, INTn=GPIO21); identical model,\n");
        fprintf(stderr, "                              RP2350 SPI bases routed on M33/RV32\n");
        fprintf(stderr, "  -board pico-w6300           WIZnet W6300-EVB-Pico (RP2040): W6300 QSPI-single on SPI0\n");
        fprintf(stderr, "  -board pico-w6300-2         WIZnet W6300-EVB-Pico2 (RP2350): same W6300\n");
        fprintf(stderr, "  -board pico-enc             ENC28J60 module: ENC28J60 on SPI0 (CS17/INT21)\n");
        fprintf(stderr, "                              wiring (SCLK17/IO0=18/IO1=19, CSn=GPIO16,\n");
        fprintf(stderr, "                              RSTn=GPIO22, INTn=GPIO15); RP2350 SPI bases routed\n");
        fprintf(stderr, "  -board-spi <0|1>            SPI bus for the board (default: 0)\n");
        fprintf(stderr, "  -board-live                 Board dials real host TCP/UDP sockets\n");
        fprintf(stderr, "  -board6300-live             W6300 board dials real host TCP/UDP sockets\n");
        fprintf(stderr, "  -no-eth-gw                  Isolate eth from gateway (debug; default: single gateway)\n");
        fprintf(stderr, "\nSoftware-Defined Devices:\n");
        fprintf(stderr, "  -sdd <type[:opts]>          Attach a software-defined device\n");
        fprintf(stderr, "                              Types: thermometer[:temp=25,i2c=0,addr=0x48]\n");
        fprintf(stderr, "\nPerformance:\n");
        fprintf(stderr, "  -jit        Enable JIT basic block compilation for hot loops\n");
        fprintf(stderr, "\nDeveloper Tools:\n");
        fprintf(stderr, "  -semihosting          Enable ARM semihosting (BKPT #0xAB)\n");
        fprintf(stderr, "  -expect-bkpt <imm>    CI signal (alias --expect-bkpt): exit 0 ([expect-bkpt] PASS) when guest executes BKPT #imm (0..255); exit 2 if emulation ends first. While armed the exit code overrides -timeout/-expect/semihost codes. Non-matching BKPT keeps semihosting/HardFault behaviour. ARM Thumb only (BKPT has no 32-bit form)\n");
        fprintf(stderr, "  -capstone             Cross-check decode vs libcapstone: length + mnemonic on classified families (alias --capstone [stride]; interpreter only, JIT bypassed; needs lib+headers at build)\n");
        fprintf(stderr, "  -capstone-every <n>   Check every Nth instruction (default 1; alias --capstone-every)\n");
        fprintf(stderr, "  -capstone-verbose     Operand strings in mnemonic-mismatch logs (implies -capstone; alias --capstone-verbose)\n");
        fprintf(stderr, "  -tui                  Native ncurses TUI debugger (ARM/RV32 cooperative mode)\n");
        fprintf(stderr, "  -dwarf <elf>          DWARF ELF for TUI source pane (32-bit LE, .debug_line)\n");
        fprintf(stderr, "  -coverage <file>      Write code coverage bitmap on exit\n");
        fprintf(stderr, "  -hotspots [N]         Print top N PCs by execution count (default: 20)\n");
        fprintf(stderr, "  -trace <file>         Write instruction trace to binary file\n");
        fprintf(stderr, "  -exit-code <addr>     Read exit code from RAM address on halt\n");
        fprintf(stderr, "  -timeout <seconds>    Kill emulator after N seconds (exit 124)\n");
        fprintf(stderr, "  -max-steps <N>      Safety step cap (default 1000000000, 0=unlimited)\n");
        fprintf(stderr, "  -symbols <elf>        Load ELF symbols for readable reports\n");
        fprintf(stderr, "  -script <file>        Scripted I/O (timestamped UART/GPIO input)\n");
        fprintf(stderr, "  -expect <file>        Compare stdout against golden file (exit 0/1)\n");
        fprintf(stderr, "  -watch <addr[:len]>   Log reads/writes to address range\n");
        fprintf(stderr, "  -callgraph <file>     Write call graph in DOT format\n");
        fprintf(stderr, "  -stack-check          Track per-core stack watermark\n");
        fprintf(stderr, "  -irq-latency          Measure IRQ delivery latency (cycles)\n");
        fprintf(stderr, "  -log-uart             Log UART TX/RX bytes\n");
        fprintf(stderr, "  -log-spi              Log SPI MOSI/MISO bytes\n");
        fprintf(stderr, "  -log-i2c              Log I2C transactions\n");
        fprintf(stderr, "  -gpio-trace <file>    Record GPIO changes as VCD (GTKWave format)\n");
        fprintf(stderr, "  -inject-fault <spec>  Inject fault (flash_bitflip:cycle:addr, etc.)\n");
        fprintf(stderr, "  -profile <file>       Per-PC cycle profiling (CSV output)\n");
        fprintf(stderr, "  -mem-heatmap <file>   Memory access heatmap (CSV output)\n");
        return EXIT_FAILURE;
    }

    /* Parse command line arguments */
    char *firmware_path = argv[1];
    int debug_mode = 0;
    int debug1_mode = 0;
    int show_status = 0;
    int gdb_enabled = 0;
    int gdb_port = GDB_DEFAULT_PORT;
    int no_boot2 = 0;
    char *flash_path = NULL;
    const char *load_state_path = NULL;
    const char *save_state_path = NULL;
    const char *raw_path = NULL;
    uint32_t raw_addr = 0;
    const char *dtb_path = NULL;
    char *mount_path = NULL;
    uint32_t mount_offset = 0x100000; /* Default: CircuitPython 1MB offset */
    int mount_offset_set = 0;
    char *sdcard_path = NULL;
    int sdcard_spi = 1;
    int sdcard_cs_pin = -1;
    size_t sdcard_size = SD_DEFAULT_SIZE;
    char *emmc_path = NULL;
    int emmc_spi = 0;
    size_t emmc_size = EMMC_DEFAULT_SIZE;
    char *tap_name = NULL;
    int tap_explicit = 0;  /* -tap asks for a real TAP device (needs root) */
    int jit_mode = 0;
    int tui_mode = 0;
    char *dwarf_path_arg = NULL;
    int semihosting_mode = 0;
    char *coverage_path = NULL;
    int hotspots_mode = 0;
    int hotspots_n = 20;
    char *trace_path = NULL;
    char *exit_code_arg = NULL;
    int timeout_secs = 0;
    uint64_t max_steps = 1000000000ULL; /* Safety step cap (0 = unlimited) */
    char *symbols_path = NULL;
    char *script_path = NULL;
    char *expect_file = NULL;
    char *callgraph_path = NULL;
    char *gpio_trace_path = NULL;
    char *profile_path = NULL;
    char *mem_heatmap_path = NULL;
    arch_t arch = ARCH_M0PLUS;
    int arch_explicit = 0;   /* User explicitly set -arch */
    int threaded_mode = 0;   /* Use pthread-per-core execution */
    int cores_auto = 0;     /* -cores auto requested */
    int thread_quantum = 0;
    int thread_quantum_set = 0;
    static sdcard_t sdcard;
    static emmc_t emmc_dev;
    static w5500_t w5500_dev;
    static w6300_t w6300_dev;
    int vnet_enabled = 0;
    /* -wifi-ap SSID[:auth[:channel[:password]]] specs, applied after
     * cyw43_init (init resets the scan list). */
    const char *wifi_ap_specs[16];
    int wifi_ap_count = 0;
    int net_peer_added = 0;     /* -net-peer given: peer uplink (gateway_bridge
                                 * / mesh) needs no TAP — suppress the default
                                 * -net TAP so `-net -net-peer` stays rootless.
                                 * An explicit -tap still attaches. */
    int w5500_live = 0;
    int w6300_live = 0;
    int board_eth = 0;        /* -board pico-eth requested */
    int board_w6300 = 0;      /* -board pico-w6300 requested */
    int board_enc = 0;        /* -board pico-enc requested */
    int board_eth_spi = 0;    /* SPI bus for the eth boards */
    int board_eth_live = 0;   /* live host sockets for the w5500 board */
    int board_w6300_live = 0; /* live host sockets for the w6300 board */
    int sdd_count = 0;

    for (int i = 2; i < argc; i++) {
        if (strcmp(argv[i], "-debug") == 0) {
            debug_mode = 1;
        } else if (strcmp(argv[i], "-debug1") == 0) {
            debug1_mode = 1;
        } else if (strcmp(argv[i], "-asm") == 0) {
            /* Reserved for future use */
        } else if (strcmp(argv[i], "-status") == 0) {
            show_status = 1;
        } else if (strcmp(argv[i], "-stdin") == 0) {
            stdin_enabled = 1;
            usb_cdc_stdout_enabled = 1;
        } else if (strcmp(argv[i], "-gdb") == 0) {
            gdb_enabled = 1;
            if (i + 1 < argc && argv[i + 1][0] != '-') {
                gdb_port = atoi(argv[++i]);
            }
        } else if (strcmp(argv[i], "-clock") == 0) {
            if (i + 1 < argc) {
                uint32_t mhz = (uint32_t)atoi(argv[++i]);
                timing_set_clock_mhz(mhz);
            }
        } else if (strcmp(argv[i], "-cores") == 0) {
            if (i + 1 < argc) {
                i++;
                if (strcmp(argv[i], "auto") == 0) {
                    cores_auto = 1;
                    threaded_mode = 1;
                } else {
                    int n = atoi(argv[i]);
                    if (n >= 1 && n <= MAX_CORES) {
                        num_active_cores = n;
                    } else {
                        fprintf(stderr, "[Error] -cores must be 1, 2, or auto\n");
                        return EXIT_FAILURE;
                    }
                    threaded_mode = 1;
                }
            }
        } else if (strcmp(argv[i], "-thread-quantum") == 0) {
            if (i + 1 < argc) {
                thread_quantum = atoi(argv[++i]);
                thread_quantum_set = 1;
            }
        } else if (strcmp(argv[i], "-no-boot2") == 0) {
            no_boot2 = 1;
        } else if (strcmp(argv[i], "-debug-mem") == 0) {
            mem_debug_unmapped = 1;
        } else if (strcmp(argv[i], "-busfaults") == 0) {
            mem_busfault_enable = 1;
        } else if (strcmp(argv[i], "-psram") == 0) {
            if (i + 1 < argc) {
                uint32_t mb = (uint32_t)strtoul(argv[++i], NULL, 0);
                if (!qdev_psram_configure(mb << 20))
                    fprintf(stderr, "[PSRAM] failed to allocate %u MB PSRAM\n", mb);
                else if (mb)
                    fprintf(stderr, "[PSRAM] %u MiB attached at XIP 0x%08X\n", mb, QDEV_PSRAM_XIP_BASE);
            }
        } else if (strcmp(argv[i], "-swd") == 0) {
            int clk = 30, dio = 31;
            if (i + 1 < argc && argv[i+1][0] != '-') {
                const char *spec = argv[++i];
                const char *comma = strchr(spec, ',');
                clk = atoi(spec);
                if (comma) dio = atoi(comma + 1);
            }
            swd_attach(clk, dio);
            fprintf(stderr, "[SWD] responder attached: SWCLK=GP%d SWDIO=GP%d\n", clk, dio);
        } else if (strcmp(argv[i], "-secure-boot") == 0) {
            secureboot_set_enabled(1);
        } else if (strcmp(argv[i], "-chip") == 0) {
            if (i + 1 < argc) {
                const char *cn = argv[++i];
                int v = -1;
                if (!strcmp(cn, "rp2040")) v = CHIP_RP2040;
                else if (!strcmp(cn, "rp2350a")) v = CHIP_RP2350A;
                else if (!strcmp(cn, "rp2350b")) v = CHIP_RP2350B;
                else if (!strcmp(cn, "rp2354a")) v = CHIP_RP2354A;
                else if (!strcmp(cn, "rp2354b")) v = CHIP_RP2354B;
                if (v < 0) {
                    fprintf(stderr, "[CHIP] unknown variant '%s' (rp2040|rp2350a|rp2350b|rp2354a|rp2354b)\n", cn);
                    return EXIT_FAILURE;
                }
                pico_chip_set(v);
                if (!arch_explicit)
                    arch = (v == CHIP_RP2040) ? ARCH_M0PLUS : ARCH_M33;
            }
        } else if (strcmp(argv[i], "-otp-pubkey-hash") == 0) {
            if (i + 1 < argc) {
                if (!secureboot_set_otp_pubkey_hash_hex(argv[++i])) {
                    fprintf(stderr, "[SECBOOT] -otp-pubkey-hash needs 64 hex chars\n");
                    return EXIT_FAILURE;
                }
                secureboot_set_enabled(1);
            }
        } else if (strcmp(argv[i], "-flash") == 0) {
            if (i + 1 < argc) {
                flash_path = argv[++i];
            }
        } else if (strcmp(argv[i], "-mount") == 0) {
            if (i + 1 < argc) {
                mount_path = argv[++i];
            }
        } else if (strcmp(argv[i], "-mount-offset") == 0) {
            if (i + 1 < argc) {
                mount_offset = (uint32_t)strtoul(argv[++i], NULL, 0);
                mount_offset_set = 1;
            }
        } else if (strcmp(argv[i], "-sdcard") == 0) {
            if (i + 1 < argc) {
                sdcard_path = argv[++i];
            }
        } else if (strcmp(argv[i], "-sdcard-spi") == 0) {
            if (i + 1 < argc) {
                sdcard_spi = atoi(argv[++i]);
            }
        } else if (strcmp(argv[i], "-sdcard-cs") == 0) {
            if (i + 1 < argc) {
                sdcard_cs_pin = atoi(argv[++i]);
            }
        } else if (strcmp(argv[i], "-sdcard-size") == 0) {
            if (i + 1 < argc) {
                sdcard_size = (size_t)atoi(argv[++i]) * 1024 * 1024;
            }
        } else if (strcmp(argv[i], "-emmc") == 0) {
            if (i + 1 < argc) {
                emmc_path = argv[++i];
            }
        } else if (strcmp(argv[i], "-emmc-spi") == 0) {
            if (i + 1 < argc) {
                emmc_spi = atoi(argv[++i]);
            }
        } else if (strcmp(argv[i], "-emmc-size") == 0) {
            if (i + 1 < argc) {
                emmc_size = (size_t)atoi(argv[++i]) * 1024 * 1024;
            }
        } else if (strcmp(argv[i], "-net-uart0") == 0) {
            if (i + 1 < argc) {
                net_bridge.uart[0].mode = NET_MODE_LISTEN;
                net_bridge.uart[0].port = atoi(argv[++i]);
            }
        } else if (strcmp(argv[i], "-net-uart1") == 0) {
            if (i + 1 < argc) {
                net_bridge.uart[1].mode = NET_MODE_LISTEN;
                net_bridge.uart[1].port = atoi(argv[++i]);
            }
        } else if (strcmp(argv[i], "-net-uart0-connect") == 0) {
            if (i + 1 < argc) {
                char *arg = argv[++i];
                char *colon = strrchr(arg, ':');
                if (colon) {
                    *colon = '\0';
                    strncpy(net_bridge.uart[0].host, arg, sizeof(net_bridge.uart[0].host) - 1);
                    net_bridge.uart[0].remote_port = atoi(colon + 1);
                    net_bridge.uart[0].mode = NET_MODE_CONNECT;
                    *colon = ':';
                }
            }
        } else if (strcmp(argv[i], "-net-uart1-connect") == 0) {
            if (i + 1 < argc) {
                char *arg = argv[++i];
                char *colon = strrchr(arg, ':');
                if (colon) {
                    *colon = '\0';
                    strncpy(net_bridge.uart[1].host, arg, sizeof(net_bridge.uart[1].host) - 1);
                    net_bridge.uart[1].remote_port = atoi(colon + 1);
                    net_bridge.uart[1].mode = NET_MODE_CONNECT;
                    *colon = ':';
                }
            }
        } else if (strcmp(argv[i], "-wire-uart0") == 0) {
            if (i + 1 < argc) {
                wire_add_link(argv[++i], WIRE_MSG_UART_DATA, 0);
            }
        } else if (strcmp(argv[i], "-wire-uart1") == 0) {
            if (i + 1 < argc) {
                wire_add_link(argv[++i], WIRE_MSG_UART_DATA, 1);
            }
        } else if (strcmp(argv[i], "-wire-gpio") == 0) {
            if (i + 1 < argc) {
                wire_add_link(argv[++i], WIRE_MSG_GPIO_PIN, 0);
            }
        } else if (strcmp(argv[i], "-wire-eth") == 0) {
            if (i + 1 < argc) {
                wire_add_link(argv[++i], WIRE_MSG_ETH_FRAME, 0);
            }
        } else if (strcmp(argv[i], "-wifi") == 0) {
            cyw43.enabled = 1;
        } else if (strcmp(argv[i], "-raw") == 0) {
            if (i + 2 < argc) {
                raw_path = argv[++i];
                raw_addr = (uint32_t)strtoul(argv[++i], NULL, 0);
            }
        } else if (strcmp(argv[i], "-dtb") == 0) {
            if (i + 1 < argc) dtb_path = argv[++i];
        } else if (strcmp(argv[i], "-usb-keys") == 0) {
            if (i + 1 < argc) usbhost_set_keys(argv[++i]);
        } else if (strcmp(argv[i], "-usb-msc") == 0) {
            if (i + 1 < argc && !usbhost_open_msc(argv[++i]))
                fprintf(stderr, "[USB] WARNING: -usb-msc file open failed\n");
        } else if (strcmp(argv[i], "-psram") == 0) {
            if (i + 1 < argc) {
                uint32_t mb = (uint32_t)strtoul(argv[++i], NULL, 0);
                if (!qdev_psram_configure(mb << 20))
                    fprintf(stderr, "[PSRAM] failed to allocate %u MB PSRAM\n", mb);
                else if (mb)
                    fprintf(stderr, "[PSRAM] %u MiB attached at XIP 0x%08X\n", mb, QDEV_PSRAM_XIP_BASE);
            }
        } else if (strcmp(argv[i], "-usb-msc-host") == 0) {
            /* guest-as-device: emulator is BOT host, reads guest MSC
             * volume into the image (INQUIRY/TUR/READCAP/READ(10)) */
            if (i + 1 < argc && !usbhost_open_msc_devhost(argv[++i], 0))
                fprintf(stderr, "[USB] WARNING: -usb-msc-host file open failed\n");
        } else if (strcmp(argv[i], "-usb-msc-host-write") == 0) {
            /* guest-as-device: emulator is BOT host, WRITEs image
             * blocks to the guest volume then reads them back */
            if (i + 1 < argc && !usbhost_open_msc_devhost(argv[++i], 1))
                fprintf(stderr, "[USB] WARNING: -usb-msc-host-write file open failed\n");
        } else if (strcmp(argv[i], "-load-state") == 0) {
            if (i + 1 < argc) load_state_path = argv[++i];
        } else if (strcmp(argv[i], "-save-state") == 0) {
            if (i + 1 < argc) save_state_path = argv[++i];
        } else if (strcmp(argv[i], "-bond-file") == 0) {
            if (i + 1 < argc)
                bt_bond_set_file(argv[++i]);  /* persistent SMP bonds */
        } else if (strcmp(argv[i], "-wifi-ap") == 0) {
            if (i + 1 < argc && wifi_ap_count < 16) {
                wifi_ap_specs[wifi_ap_count++] = argv[++i];
                cyw43.enabled = 1;  /* an AP list only matters with WiFi on */
            }
        } else if (strcmp(argv[i], "-nodhcp") == 0) {
            cyw43_no_fake_dhcp = 1;  /* bridge DHCP/DNS to vnet/TAP */
            cyw43.enabled = 1;
        } else if (strcmp(argv[i], "-mac") == 0) {
            if (i + 1 < argc) {
                unsigned m[6];
                if (sscanf(argv[++i], "%x:%x:%x:%x:%x:%x",
                           &m[0], &m[1], &m[2], &m[3], &m[4], &m[5]) == 6) {
                    uint8_t mac[6];
                    for (int k = 0; k < 6; k++) mac[k] = (uint8_t)m[k];
                    cyw43_set_mac(mac);
                    cyw43.enabled = 1;
                } else {
                    fprintf(stderr, "[Error] Bad -mac (want AA:BB:CC:DD:EE:FF)\n");
                    return EXIT_FAILURE;
                }
            }
        } else if (strcmp(argv[i], "-tap") == 0) {
            if (i + 1 < argc) {
                tap_name = argv[++i];
                tap_explicit = 1;
                cyw43.enabled = 1;  /* -tap implies -wifi */
            }
        } else if (strcmp(argv[i], "-net") == 0) {
            vnet_enabled = 1;
            if (!tap_name) tap_name = "picoemu0";
        } else if (strcmp(argv[i], "-net-peer") == 0) {
            if (i + 1 < argc) {
                vnet_enabled = 1;
                net_peer_added = 1;
                vnet_add_peer(argv[++i]);
            }
        } else if (strcmp(argv[i], "-bt-hci") == 0) {
            if (i + 1 < argc) {
                cyw43.enabled = 1;  /* -bt-hci implies -wifi */
                cyw43_bt_hci_attach(argv[++i]);
            }
        } else if (strcmp(argv[i], "-net-live") == 0) {
            vnet_enabled = 1;
            w5500_live = 1;
        } else if (strcmp(argv[i], "-net-live6300") == 0) {
            vnet_enabled = 1;
            w6300_live = 1;
        } else if (strcmp(argv[i], "-board") == 0) {
            if (i + 1 < argc) {
                i++;
                if (strcmp(argv[i], "pico-eth") == 0 ||
                    strcmp(argv[i], "pico-eth2") == 0) {
                    board_eth = 1;
                } else if (strcmp(argv[i], "pico-w6300") == 0 ||
                           strcmp(argv[i], "pico-w6300-2") == 0) {
                    board_w6300 = 1;
                } else if (strcmp(argv[i], "pico-enc") == 0) {
                    board_enc = 1;
                } else {
                    fprintf(stderr, "[Error] Unknown board: %s (use pico-eth|pico-eth2|pico-w6300|pico-w6300-2|pico-enc)\n", argv[i]);
                    return EXIT_FAILURE;
                }
            } else {
                fprintf(stderr, "[Error] -board needs a name (pico-eth|pico-eth2|pico-w6300|pico-w6300-2)\n");
                return EXIT_FAILURE;
            }
        } else if (strcmp(argv[i], "-board-spi") == 0) {
            if (i + 1 < argc) {
                board_eth_spi = atoi(argv[++i]);
                if (board_eth_spi < 0 || board_eth_spi > 1) {
                    fprintf(stderr, "[Error] -board-spi must be 0 or 1\n");
                    return EXIT_FAILURE;
                }
            }
        } else if (strcmp(argv[i], "-board-live") == 0) {
            board_eth_live = 1;
            board_eth = 1;  /* implies the board */
        } else if (strcmp(argv[i], "-board6300-live") == 0) {
            board_w6300_live = 1;
            board_w6300 = 1;  /* implies the w6300 board */
        } else if (strcmp(argv[i], "-no-eth-gw") == 0) {
            w5500_gw_enable_set(0);  /* isolate eth from gateway (debug) */
            w6300_gw_enable_set(0);
        } else if (strcmp(argv[i], "-sdd") == 0) {
            if (i + 1 < argc) {
                sdd_count++;
                /* Defer creation until after init — just record the arg index */
                /* We'll parse them in a second pass below */
            }
        } else if (strcmp(argv[i], "-arch") == 0) {
            if (i + 1 < argc) {
                i++;
                if (strcmp(argv[i], "rv32") == 0 || strcmp(argv[i], "riscv") == 0) {
                    arch = ARCH_RV32;
                    arch_explicit = 1;
                } else if (strcmp(argv[i], "m33") == 0) {
                    arch = ARCH_M33;
                    arch_explicit = 1;
                } else if (strcmp(argv[i], "m0+") == 0 || strcmp(argv[i], "arm") == 0) {
                    arch = ARCH_M0PLUS;
                    arch_explicit = 1;
                } else {
                    fprintf(stderr, "[Error] Unknown architecture: %s (use m0+, m33, or rv32)\n", argv[i]);
                    return EXIT_FAILURE;
                }
            }
        } else if (strcmp(argv[i], "-jit") == 0) {
            jit_mode = 1;
        } else if (strcmp(argv[i], "-semihosting") == 0) {
            semihosting_mode = 1;
        } else if (strcmp(argv[i], "-expect-bkpt") == 0 ||
                   strcmp(argv[i], "--expect-bkpt") == 0) {
            /* Strict: a silently ignored/misparsed value would be a
             * false CI pass. exit_on_hit stays 0 so the hit stops the
             * run loops through the normal completion path. */
            if (i + 1 >= argc) {
                fprintf(stderr, "[Error] --expect-bkpt needs an immediate (0..255)\n");
                return EXIT_FAILURE;
            }
            char *bkpt_end = NULL;
            long bkpt_v = strtol(argv[++i], &bkpt_end, 0);
            if (!bkpt_end || *bkpt_end != '\0' || bkpt_end == argv[i] ||
                bkpt_v < 0 || bkpt_v > 255) {
                fprintf(stderr, "[Error] --expect-bkpt bad immediate '%s' (want 0..255)\n", argv[i]);
                return EXIT_FAILURE;
            }
            emulator_expect_bkpt_set((int32_t)bkpt_v, 0);
        } else if (strcmp(argv[i], "-capstone") == 0 ||
                   strcmp(argv[i], "--capstone") == 0) {
            capstone_check_enabled = 1;
            if (i + 1 < argc) {
                char *cap_end = NULL;
                long cap_v = strtol(argv[i + 1], &cap_end, 0);
                if (cap_end && *cap_end == '\0' && cap_end != argv[i + 1] &&
                    cap_v >= 1 && cap_v <= 1000000) {
                    capstone_check_every = (uint32_t)cap_v;
                    i++;
                }
            }
        } else if (strcmp(argv[i], "-capstone-every") == 0 ||
                   strcmp(argv[i], "--capstone-every") == 0) {
            capstone_check_enabled = 1;
            if (i + 1 < argc) {
                uint32_t n = (uint32_t)strtoul(argv[++i], NULL, 0);
                if (n) capstone_check_every = n;
            }
        } else if (strcmp(argv[i], "-capstone-verbose") == 0 ||
                   strcmp(argv[i], "--capstone-verbose") == 0) {
            capstone_check_enabled = 1;
            capstone_check_verbose = 1;
        } else if (strcmp(argv[i], "-tui") == 0) {
            tui_mode = 1;
        } else if (strcmp(argv[i], "-dwarf") == 0) {
            if (i + 1 < argc) dwarf_path_arg = argv[++i];
        } else if (strcmp(argv[i], "-coverage") == 0) {
            if (i + 1 < argc) {
                coverage_path = argv[++i];
            }
        } else if (strcmp(argv[i], "-hotspots") == 0) {
            hotspots_mode = 1;
            if (i + 1 < argc && argv[i + 1][0] != '-') {
                hotspots_n = atoi(argv[++i]);
                if (hotspots_n <= 0) hotspots_n = 20;
            }
        } else if (strcmp(argv[i], "-trace") == 0) {
            if (i + 1 < argc) {
                trace_path = argv[++i];
            }
        } else if (strcmp(argv[i], "-exit-code") == 0) {
            if (i + 1 < argc) {
                exit_code_arg = argv[++i];
            }
        } else if (strcmp(argv[i], "-timeout") == 0) {
            if (i + 1 < argc) {
                timeout_secs = atoi(argv[++i]);
            }
        } else if (strcmp(argv[i], "-max-steps") == 0) {
            if (i + 1 < argc) {
                max_steps = strtoull(argv[++i], NULL, 0);
            }
        } else if (strcmp(argv[i], "-symbols") == 0) {
            if (i + 1 < argc) symbols_path = argv[++i];
        } else if (strcmp(argv[i], "-script") == 0) {
            if (i + 1 < argc) script_path = argv[++i];
        } else if (strcmp(argv[i], "-expect") == 0) {
            if (i + 1 < argc) expect_file = argv[++i];
        } else if (strcmp(argv[i], "-watch") == 0) {
            if (i + 1 < argc) {
                char *arg = argv[++i];
                uint32_t waddr = 0; uint32_t wlen = 4;
                char *colon = strchr(arg, ':');
                if (colon) { *colon = '\0'; wlen = (uint32_t)strtoul(colon + 1, NULL, 0); }
                waddr = (uint32_t)strtoul(arg, NULL, 0);
                watch_add(waddr, wlen);
            }
        } else if (strcmp(argv[i], "-callgraph") == 0) {
            if (i + 1 < argc) callgraph_path = argv[++i];
        } else if (strcmp(argv[i], "-stack-check") == 0) {
            stack_check_enabled = 1;
        } else if (strcmp(argv[i], "-irq-latency") == 0) {
            irq_latency_enabled = 1;
        } else if (strcmp(argv[i], "-log-uart") == 0) {
            log_uart_enabled = 1;
        } else if (strcmp(argv[i], "-log-spi") == 0) {
            log_spi_enabled = 1;
        } else if (strcmp(argv[i], "-log-i2c") == 0) {
            log_i2c_enabled = 1;
        } else if (strcmp(argv[i], "-gpio-trace") == 0) {
            if (i + 1 < argc) gpio_trace_path = argv[++i];
        } else if (strcmp(argv[i], "-inject-fault") == 0) {
            if (i + 1 < argc) fault_add(argv[++i]);
        } else if (strcmp(argv[i], "-profile") == 0) {
            if (i + 1 < argc) profile_path = argv[++i];
        } else if (strcmp(argv[i], "-mem-heatmap") == 0) {
            if (i + 1 < argc) mem_heatmap_path = argv[++i];
        }
    }

    /* ========================================================================
     * Privilege Escalation (sudo re-exec for TAP, FUSE, etc.)
     *
     * Some features require superuser privileges:
     *   -tap <ifname>   TAP/TUN device creation (CAP_NET_ADMIN)
     *   -mount <dir>    FUSE filesystem mount (CAP_SYS_ADMIN)
     *
     * If a privileged flag is used and we're not root, prompt the user
     * and re-exec via sudo. The PICOEMU_ESCALATED env var prevents
     * infinite re-exec loops.
     * ======================================================================== */

    {
        /* -net peers / CYW43 vnet work rootless; only a real TAP device
         * (explicit -tap, or -net without -wifi which uplinks via TAP)
         * or a FUSE mount needs privilege. */
        int needs_privilege = tap_explicit ||
                              (mount_path != NULL) ||
                              (vnet_enabled && tap_name && !cyw43.enabled &&
                               !net_peer_added);
        if (needs_privilege && geteuid() != 0 && getenv("PICOEMU_ESCALATED") == NULL) {
            /* Explain why we need elevated privileges */
            fprintf(stderr, "\n[Privilege] The following features require superuser access:\n");
            if (tap_name)
                fprintf(stderr, "  -tap %s      (TAP/TUN network device creation)\n", tap_name);
            if (mount_path)
                fprintf(stderr, "  -mount %s    (FUSE filesystem mount)\n", mount_path);
            fprintf(stderr, "[Privilege] Re-launching with sudo...\n\n");

            /* Build argv for sudo re-exec:
             * sudo -E PICOEMU_ESCALATED=1 /path/to/picoemu [original args...] */
            char **sudo_argv = calloc((size_t)argc + 4, sizeof(char *));
            if (!sudo_argv) {
                fprintf(stderr, "[Error] Failed to allocate memory for sudo re-exec\n");
                return EXIT_FAILURE;
            }

            /* Resolve the full path to this executable */
            char exe_path[4096];
            ssize_t len = readlink("/proc/self/exe", exe_path, sizeof(exe_path) - 1);
            if (len <= 0) {
                /* Fallback to argv[0] */
                strncpy(exe_path, argv[0], sizeof(exe_path) - 1);
                exe_path[sizeof(exe_path) - 1] = '\0';
            } else {
                exe_path[len] = '\0';
            }

            int si = 0;
            sudo_argv[si++] = "sudo";
            sudo_argv[si++] = "-E";                  /* Preserve environment */
            sudo_argv[si++] = "PICOEMU_ESCALATED=1"; /* Prevent re-exec loop */
            sudo_argv[si++] = exe_path;
            for (int i = 1; i < argc; i++) {
                sudo_argv[si++] = argv[i];
            }
            sudo_argv[si] = NULL;

            execvp("sudo", sudo_argv);

            /* execvp only returns on failure */
            fprintf(stderr, "[Error] Failed to execute sudo: %s\n", strerror(errno));
            fprintf(stderr, "[Hint] Run manually: sudo %s", exe_path);
            for (int i = 1; i < argc; i++) fprintf(stderr, " %s", argv[i]);
            fprintf(stderr, "\n");
            free(sudo_argv);
            return EXIT_FAILURE;
        }
    }

    /* ========================================================================
     * Initialization Phase
     * ======================================================================== */

    /* Initialize core pool (detect host CPUs, set up threading) */
    corepool_init();
    if (thread_quantum_set) {
        corepool_set_step_quantum(thread_quantum);
    }

    if (cores_auto) {
        num_active_cores = corepool_query_cores();
        fprintf(stderr, "[CorePool] Auto-detected: %d core(s) for this instance\n",
                num_active_cores);
    }

    fprintf(stderr,"[Init] Loading firmware: %s\n", firmware_path);

    /* ========================================================================
     * Firmware Loading (auto-detect UF2 or ELF format)
     * ======================================================================== */

    /* Initialize CPU and peripherals */
    cpu_init();
    /* Flash starts erased (all 0xFF) on real hardware */
    memset(cpu.flash, 0xFF, FLASH_SIZE_MAX);
    reset_runtime_peripherals(tap_name);

    /* Extra fake APs: SSID[:auth[:channel[:password]]] (auth default 3
     * = WPA2, channel 6, password empty = accept any key). */
    for (int ai = 0; ai < wifi_ap_count; ai++) {
        char spec[CYW43_MAX_SSID_LEN * 2 + 40];
        snprintf(spec, sizeof(spec), "%s", wifi_ap_specs[ai]);
        char *auth_s = strchr(spec, ':');
        char *ch_s = NULL, *pass_s = NULL;
        int auth = 3, ch = 6;
        if (auth_s) { *auth_s++ = '\0'; ch_s = strchr(auth_s, ':'); }
        if (ch_s) { *ch_s++ = '\0'; pass_s = strchr(ch_s, ':'); }
        if (pass_s) *pass_s++ = '\0';
        if (auth_s && *auth_s) auth = atoi(auth_s);
        if (ch_s && *ch_s) ch = atoi(ch_s);
        cyw43_add_scan_result_ex(spec, -50, ch, auth, pass_s);
    }

    int loaded = 0;
    size_t path_len = strlen(firmware_path);

    /* Raw binary load (e.g. RISC-V Linux Image) at explicit address */
    if (raw_path) {
        FILE *rf = fopen(raw_path, "rb");
        if (!rf) { perror("[RAW] open"); return EXIT_FAILURE; }
        size_t rn = fread(cpu.flash, 1, FLASH_SIZE_MAX, rf);
        fclose(rf);
        /* rebase: image loaded at raw_addr in flash window */
        uint32_t flash_off = raw_addr - FLASH_BASE;
        if (raw_addr < FLASH_BASE || flash_off + rn > FLASH_SIZE_MAX) {
            fprintf(stderr, "[RAW] image does not fit flash window\n");
            return EXIT_FAILURE;
        }
        memmove(cpu.flash + flash_off, cpu.flash, rn);
        fprintf(stderr, "[RAW] loaded %zu bytes at 0x%08X\n", rn, raw_addr);
        loaded = 1;
    } else if (path_len > 4 && strcmp(firmware_path + path_len - 4, ".elf") == 0) {
        loaded = load_elf(firmware_path);
    } else {
        loaded = load_uf2(firmware_path);
    }

    if (!loaded) {
        fprintf(stderr, "[Error] FATAL: Failed to load firmware\n");
        return EXIT_FAILURE;
    }

    /* Auto-detect architecture from firmware if user didn't specify -arch.
     * Runs before the QSPI flash sizing below: the JEDEC-capacity floor
     * (2 MiB RP2040 / 4 MiB RP2350) must follow the firmware's chip, and
     * membus_rp2350_mode is not set until the M33 overlay init much
     * later. Sizing an RP2350 image as 2 MiB made PicoMite RP2350
     * persist FlashSize=2 MiB < TOP_OF_SYSTEM_FLASH (0x241000), so its
     * littlefs block_count wrapped and format died NOSPC. */
    if (!arch_explicit) {
        int fw_arch = loader_detected_arch();
        if (fw_arch == FW_ARCH_RV32) {
            arch = ARCH_RV32;
            fprintf(stderr, "[Init] Auto-detected RISC-V firmware — switching to -arch rv32\n");
        } else if (fw_arch == FW_ARCH_ARM_M33) {
            arch = ARCH_M33;
            fprintf(stderr, "[Init] Auto-detected Cortex-M33 firmware — switching to -arch m33\n");
        }
    }
    const int flash_is_rp2350 =
        (arch == ARCH_M33 || arch == ARCH_RV32 ||
         loader_detected_arch() == FW_ARCH_ARM_M33 ||
         loader_detected_arch() == FW_ARCH_RV32);
    (void)flash_is_rp2350;

    /* Harness power-cycle plumbing: capture arch + storage locals and
     * register the full-reset hook used by the GDB monitor
     * `power-cycle` command and by flash-cut injection. */
    g_main_is_rv = (arch == ARCH_RV32);
    g_pc_tap_name = tap_name;
    g_pc_sdcard = &sdcard;
    g_pc_sdcard_path = sdcard_path;
    g_pc_sdcard_spi = sdcard_spi;
    if (sdcard_cs_pin >= 0) sdcard_watch_set_pin(sdcard_cs_pin);
    g_pc_emmc = &emmc_dev;
    g_pc_emmc_path = emmc_path;
    g_pc_emmc_spi = emmc_spi;
    harness_set_power_cycle_hook(emulator_power_cycle);

    /* Secure boot gate (opt-in): verify picobin HASH_DEF/SIGNATURE
     * metadata over the loaded flash image, like the RP2350 bootrom. */
    if (secureboot_enabled()) {
        char sb_err[160];
        if (secureboot_gate(cpu.flash, FLASH_SIZE_MAX, sb_err, sizeof(sb_err))) {
            fprintf(stderr, "[SECBOOT] verification FAILED: %s (refusing boot)\n", sb_err);
            return EXIT_FAILURE;
        }
        if (secureboot_last_status() == SB_OK)
            fprintf(stderr, "[SECBOOT] signed metadata verified\n");
        else
            fprintf(stderr, "[SECBOOT] no signed metadata found (nothing to verify)\n");
    }

    /* QSPI flash sizing for JEDEC-ID responses (direct-mode). */
    qdev_detect_flash_size_ex(cpu.flash, FLASH_SIZE_MAX, flash_is_rp2350);

    fprintf(stderr,"[Init] Firmware loaded successfully\n");

    /* QSPI flash sizing for JEDEC-ID responses (direct-mode). Runs
     * before the -load-state restore below, so a PSRM chunk's saved
     * flash size (if any) wins over the firmware-derived one. The
     * rp2350 floor flag is explicit (see flash_is_rp2350 above):
     * membus_rp2350_mode is still 0 here. */
    qdev_detect_flash_size_ex(cpu.flash, FLASH_SIZE_MAX, flash_is_rp2350);

    /* Display banner (after arch auto-detection) */
    fprintf(stderr,"\n╔════════════════════════════════════════════════════════════╗\n");
    if (arch == ARCH_RV32) {
        fprintf(stderr,"║    Pico-emu RP2350 Emulator - Hazard3 RV32IMAC              ║\n");
    } else if (arch == ARCH_M33) {
        fprintf(stderr,"║    Pico-emu RP2350 Emulator - Cortex-M33 (ARMv8-M)          ║\n");
    } else {
        fprintf(stderr,"║    Pico-emu RP2040 Emulator - %s Mode%s          ║\n",
                num_active_cores == 1 ? "Single-Core" : "Dual-Core",
                threaded_mode ? " (threaded)" : "          ");
    }
    fprintf(stderr,"╚════════════════════════════════════════════════════════════╝\n\n");

    /* Flash persistence: restore non-firmware sectors from flash file */
    if (flash_path) {
        /* Determine which 4KB sectors contain firmware data */
        uint8_t fw_sectors[FLASH_SIZE / 4096];
        for (int i = 0; i < (int)(FLASH_SIZE / 4096); i++) {
            fw_sectors[i] = 0;
            for (int j = 0; j < 4096; j++) {
                if (cpu.flash[i * 4096 + j] != 0xFF) {
                    fw_sectors[i] = 1;
                    break;
                }
            }
        }
        /* Load flash file and restore non-firmware sectors */
        FILE *ff = fopen(flash_path, "rb");
        if (ff) {
            uint8_t sector[4096];
            for (int i = 0; i < (int)(FLASH_SIZE / 4096); i++) {
                size_t n = fread(sector, 1, 4096, ff);
                if (n < 4096) break;
                if (!fw_sectors[i]) {
                    memcpy(&cpu.flash[i * 4096], sector, 4096);
                }
            }
            fclose(ff);
            fprintf(stderr,"[Init] Flash file loaded: %s (non-firmware sectors restored)\n", flash_path);
        }
        /* Enable write-through persistence */
        flash_persist_set_path(flash_path);
        flash_persist_open();
        /* Re-detect flash size after restore: a guest-created FS
         * beyond the UF2 image extent (e.g. CircuitPython pico2 FS
         * at 0x100000) must count toward the JEDEC capacity or the
         * guest rejects the FS as outside the flash. */
        qdev_detect_flash_size_ex(cpu.flash, FLASH_SIZE_MAX, flash_is_rp2350);
    }

    /* FUSE mount: expose flash filesystem as host directory.
     * Scans cpu.flash[] (UF2/ELF firmware + persisted flash data) for a FAT
     * partition.  Works with or without -flash: without -flash the mount is
     * volatile (lost on exit); with -flash changes persist across runs.  */
    if (mount_path) {
        uint32_t fs_offset = mount_offset;

        /* Auto-scan: if user didn't specify -mount-offset, scan the loaded
         * flash image (firmware + restored data) for a FAT boot signature. */
        if (!mount_offset_set) {
            uint32_t found = 0;
            for (uint32_t off = 0; off + 512 <= FLASH_SIZE; off += 512) {
                if (cpu.flash[off + 510] != 0x55 || cpu.flash[off + 511] != 0xAA)
                    continue;
                /* Validate BPB fields */
                uint16_t bps = (uint16_t)cpu.flash[off + 11] |
                               ((uint16_t)cpu.flash[off + 12] << 8);
                uint8_t spc  = cpu.flash[off + 13];
                uint8_t nfats = cpu.flash[off + 16];
                uint16_t ts  = (uint16_t)cpu.flash[off + 19] |
                               ((uint16_t)cpu.flash[off + 20] << 8);
                if (bps == 512 && spc > 0 && nfats > 0 && ts > 0) {
                    fs_offset = off;
                    found = 1;
                    fprintf(stderr, "[FUSE] Auto-detected FAT partition at flash offset 0x%06X\n", off);
                    break;
                }
            }
            if (!found) {
                fprintf(stderr, "[FUSE] No FAT partition found in flash (scanned UF2 + persisted data).\n");
                fprintf(stderr, "[FUSE] The filesystem may be created on first boot — re-run after.\n");
                if (!flash_path)
                    fprintf(stderr, "[FUSE] Hint: use -flash <path> to persist the filesystem across runs.\n");
                fprintf(stderr, "[FUSE] Or specify offset manually: -mount-offset <hex>\n");
                goto skip_fuse;
            }
        }

        if (!flash_path) {
            fprintf(stderr, "[FUSE] Warning: no -flash file — mount is volatile (changes lost on exit)\n");
        }

        uint32_t fs_size = FLASH_SIZE - fs_offset;
        fuse_set_flash_offset(fs_offset);
        int fuse_rc = fuse_mount_start(&cpu.flash[fs_offset], fs_size, mount_path);
        if (fuse_rc < 0) {
            fprintf(stderr, "[FUSE] Mount failed at offset 0x%X.\n", fs_offset);
            if (flash_path)
                fprintf(stderr, "[FUSE] The -flash file is still live-synced for direct host access.\n");
        }
    }
skip_fuse:

    /* Detect boot2 in firmware */
    if (!no_boot2 && cpu_has_boot2()) {
        cpu_set_boot2(1);
        fprintf(stderr,"[Init] Boot2 detected in firmware (first 256 bytes)\n");
    }

    fprintf(stderr,"[Init] Initializing dual-core RP2040 emulator...\n");
    dual_core_init();

    if (load_state_path) {
        if (savestate_load_file(load_state_path))
            fprintf(stderr, "[Init] Save-state loaded: %s\n", load_state_path);
        else
            fprintf(stderr, "[Init] WARNING: save-state load failed: %s\n", load_state_path);
    }

    /* --capstone samples every executed instruction, which the JIT
     * block path cannot guarantee, so it stays interpreter-only.
     * --expect-bkpt needs no such restriction: the check lives in
     * instr_bkpt(), reached identically from the interpreter
     * dispatch and from JIT blocks (BKPT is terminal). */
    if (capstone_check_enabled && !capstone_compiled()) {
        fprintf(stderr, "[capstone] capstone support not compiled in (libcapstone not found: headers/library missing at build); checks disabled\n");
        capstone_check_enabled = 0;
    }
    if (capstone_check_enabled && jit_mode) {
        fprintf(stderr, "[Init] JIT disabled (--capstone needs the interpreter path)\n");
        jit_mode = 0;
    }
    if (emulator_expect_bkpt_imm >= 0) {
        fprintf(stderr, "[Init] expect-bkpt armed: BKPT #%d (0x%02X) -> PASS/exit 0 on match, exit 2 if unreached (ARM Thumb; RV32 cannot match)\n",
                (int)emulator_expect_bkpt_imm, (unsigned)emulator_expect_bkpt_imm);
    }

    /* JIT basic block compilation */
    if (jit_mode) {
        jit_init();
        fprintf(stderr,"[Init] JIT basic block compilation enabled\n");
    }

    /* ========================================================================
     * Boot Configuration
     * ======================================================================== */

    /* Dual-core: dual_core_init() already handles vector table loading */
    if (debug_mode) {
        cpu_set_debug_core(CORE0, 1);
        fprintf(stderr,"[Init] Debug output enabled for Core 0\n");
    }
    if (debug1_mode) {
        cpu_set_debug_core(CORE1, 1);
        fprintf(stderr,"[Init] Debug output enabled for Core 1\n");
    }

    if (timing_config.cycles_per_us != 1) {
        fprintf(stderr,"[Init] Clock: %u MHz (%u cycles/µs)\n",
               timing_config.cycles_per_us, timing_config.cycles_per_us);
    }

    if (stdin_enabled) {
        uart_stdin_init();
        fprintf(stderr,"[Init] Stdin polling enabled for UART0 Rx\n");
    }

    /* Network bridge initialization */
    if (net_bridge_init() < 0) {
        fprintf(stderr, "[Error] Failed to initialize network bridge\n");
        return EXIT_FAILURE;
    }

    /* Wire protocol initialization */
    if (wire_init() < 0) {
        fprintf(stderr, "[Error] Failed to initialize wire protocol\n");
        return EXIT_FAILURE;
    }

    /* Virtual network bus initialization */
    if (vnet_enabled) {
        vnet_init();
        if (tap_name && !cyw43.enabled && (tap_explicit || !net_peer_added)) {
            /* -net without -wifi: attach TAP to vnet directly. Skipped
             * when a -net-peer uplink is present (gateway_bridge/mesh is
             * the uplink then) unless -tap was given explicitly. */
            if (vnet_attach_tap(tap_name) < 0) {
                fprintf(stderr, "[Error] Failed to attach TAP '%s' to vnet\n", tap_name);
            }
        }
        if (cyw43.enabled) {
            /* CYW43 Ethernet -> vnet (native gateway path) */
            cyw43_vnet_attach();
        }
    }

    /* W5500 live networking (legacy floating device, no board pins) */
    if (w5500_live) {
        w5500_init(&w5500_dev);
        w5500_set_live(&w5500_dev, 1);
    }

    /* W6300 live networking (legacy floating device, no board pins) */
    if (w6300_live) {
        w6300_init(&w6300_dev);
        w6300_set_live(&w6300_dev, 1);
    }

    /* pico-eth board: separate SPI board variant. Must attach BEFORE the
     * SD/eMMC devices so explicit storage flags win the SPI slot on
     * conflict (documented, deterministic). */
    if (board_eth) {
        w5500_board_attach(board_eth_spi, board_eth_live || w5500_live);
        fprintf(stderr, "[Init] pico-eth board on SPI%d%s\n", board_eth_spi,
                (board_eth_live || w5500_live) ? " (live)" : " (stub)");
    }

    /* pico-w6300 board (W6300-EVB-Pico): same slot rules as pico-eth. */
    if (board_w6300) {
        w6300_board_attach(board_eth_spi, board_w6300_live || w6300_live);
        fprintf(stderr, "[Init] pico-w6300 board on SPI%d%s\n", board_eth_spi,
                (board_w6300_live || w6300_live) ? " (live)" : " (stub)");
    }

    /* pico-enc board (ENC28J60 module): raw MAC over SPI0, CS17/INT21,
     * same vnet/gateway uplink as the other boards. */
    if (board_enc) {
        enc28j60_board_attach(board_eth_spi);
        fprintf(stderr, "[Init] pico-enc board on SPI%d (ENC28J60)\n",
                board_eth_spi);
    }

    /* Software-Defined Devices: second pass to create from -sdd arguments */
    sdd_init();
    for (int i = 2; i < argc; i++) {
        if (strcmp(argv[i], "-sdd") == 0 && i + 1 < argc) {
            sdd_create_from_arg(argv[++i]);
        }
    }

    /* Boards attach directly to SPI (not via the SDD registry), so the
     * sdd_init() clean-slate detach above wiped their bus callbacks.
     * Put enabled boards back — but only onto empty slots: an explicit
     * -sdd device (e.g. spimirror) that claimed the bus keeps it.
     * SD/eMMC attach next and still win on conflict, as documented. */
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

    /* SD card initialization */
    if (sdcard_path) {
        if (sdcard_init(&sdcard, sdcard_path, sdcard_size) < 0) {
            fprintf(stderr, "[Error] Failed to initialize SD card\n");
            return EXIT_FAILURE;
        }
        fprintf(stderr, "[Init] SD card (%zu MB) on SPI%d: %s\n",
                sdcard_size / (1024 * 1024), sdcard_spi, sdcard_path);
    }

    /* eMMC initialization */
    if (emmc_path) {
        if (emmc_init(&emmc_dev, emmc_path, emmc_size) < 0) {
            fprintf(stderr, "[Error] Failed to initialize eMMC\n");
            /* L36: release the SD card initialized above */
            if (sdcard_path) sdcard_cleanup(&sdcard);
            return EXIT_FAILURE;
        }
        fprintf(stderr, "[Init] eMMC (%zu MB) on SPI%d: %s\n",
                emmc_size / (1024 * 1024), emmc_spi, emmc_path);
    }

    attach_spi_devices(&sdcard, sdcard_path, sdcard_spi, &emmc_dev, emmc_path, emmc_spi);

    fprintf(stderr,"[Boot] Starting Core 0 from flash...\n");
    cpu_reset_core(CORE0);
    fprintf(stderr,"[Boot] Core 0 SP = 0x%08X\n", cores[CORE0].r[13]);
    fprintf(stderr,"[Boot] Core 0 PC = 0x%08X\n", cores[CORE0].r[15]);
    if (num_active_cores > 1) {
        cpu_reset_core(CORE1);
        fprintf(stderr,"[Boot] Core 1 SP = 0x%08X\n", cores[CORE1].r[13]);
        fprintf(stderr,"[Boot] Core 1 PC = 0x%08X\n", cores[CORE1].r[15]);
    }
    fprintf(stderr,"\n");

    /* Register with core pool for multi-instance coordination */
    corepool_register(num_active_cores);

    /* GDB server initialization */
    if (gdb_enabled) {
        if (gdb_init(gdb_port) < 0) {
            fprintf(stderr, "[Error] Failed to start GDB server\n");
            return EXIT_FAILURE;
        }
        /* Initial stop: let GDB inspect state before execution */
        gdb_handle();
    }

    /* ========================================================================
     * Developer Tools Initialization
     * ======================================================================== */

    if (semihosting_mode) {
        semihosting_init();
        fprintf(stderr, "[Init] ARM semihosting enabled (BKPT #0xAB)\n");
    }
    if (coverage_path) {
        coverage_init();
        fprintf(stderr, "[Init] Code coverage enabled → %s\n", coverage_path);
    }
    if (hotspots_mode) {
        hotspots_top_n = hotspots_n;
        hotspots_init();
        fprintf(stderr, "[Init] Hotspot profiling enabled (top %d)\n", hotspots_n);
    }
    if (trace_path) {
        trace_init(trace_path);
    }
    if (exit_code_arg) {
        exit_code_addr = (uint32_t)strtoul(exit_code_arg, NULL, 0);
        exit_code_enabled = 1;
        fprintf(stderr, "[Init] Exit code hook at 0x%08X\n", exit_code_addr);
    }
    if (timeout_secs > 0) {
        timeout_start(timeout_secs);
    }
    if (symbols_path) {
        symbols_load(symbols_path);
    }
    if (script_path) {
        script_init(script_path);
    }
    if (expect_file) {
        expect_init(expect_file);
    }
    if (callgraph_path) {
        callgraph_init();
        fprintf(stderr, "[Init] Call graph enabled → %s\n", callgraph_path);
    }
    if (stack_check_enabled) {
        fprintf(stderr, "[Init] Stack watermark tracking enabled\n");
    }
    if (irq_latency_enabled) {
        memset(irq_latency, 0, sizeof(irq_latency));
        fprintf(stderr, "[Init] IRQ latency profiling enabled\n");
    }
    if (gpio_trace_path) {
        gpio_trace_init(gpio_trace_path);
    }
    if (profile_path) {
        profile_init();
        fprintf(stderr, "[Init] Cycle profiling enabled → %s\n", profile_path);
    }
    if (mem_heatmap_path) {
        mem_heatmap_init();
        fprintf(stderr, "[Init] Memory heatmap enabled → %s\n", mem_heatmap_path);
    }

    /* M33 overlay: apply Cortex-M33 specific state if in M33 mode */
    if (arch == ARCH_M33) {
        m33_init_overlay();
        /* Enable RP2350 mode in shared membus */
        membus_rp2350_mode = 1;
        /* Patch ROM for RP2350 format (32-bit pointers, RP2350 functions) */
        rom_patch_rp2350_arm();
        /* Set up 520KB SRAM: allocate static buffer and redirect ARM membus.
         * RAM-target UF2s were already loaded by load_uf2 (before arch
         * auto-detection set M33 mode) into the loader's adopted
         * 520KB backing (rp2350_sram_ptr when populated) or cpu.ram:
         * adopt/copy that image instead of zeroing a fresh buffer
         * over it. With no RAM blocks this is the legacy path. */
        static uint8_t m33_sram[520 * 1024];
        if (rp2350_sram_ptr != NULL && loader_ram_block_count() > 0) {
            mem_set_ram_ptr(rp2350_sram_ptr, 0x20000000, 520 * 1024);
            fprintf(stderr,
                    "[M33] SRAM expanded to 520KB (0x20000000-0x20082000), RAM UF2 image adopted (%d blocks)\n",
                    loader_ram_block_count());
        } else {
            memset(m33_sram, 0, sizeof(m33_sram));
            if (loader_ram_block_count() > 0) {
                uint32_t lsize = 0;
                uint8_t *lback = loader_sram_backing(&lsize);
                if (lback)
                    memcpy(m33_sram, lback,
                           lsize < sizeof(m33_sram) ? lsize : sizeof(m33_sram));
            }
            rp2350_sram_ptr = m33_sram;
            mem_set_ram_ptr(m33_sram, 0x20000000, 520 * 1024);
            fprintf(stderr, "[M33] SRAM expanded to 520KB (0x20000000-0x20082000)\n");
        }
        /* Set up RP2350 peripherals for M33 mode */
        static rp2350_periph_state_t m33_periph;
        rp2350_periph_init(&m33_periph, 1);
        membus_rp2350_periph = &m33_periph;
        fprintf(stderr, "[M33] RP2350 peripherals enabled\n");
    }

    /* Partitioned ARM images: cpu_reset_core() above took SP/PC
     * from the flash-base vector table, which for a partitioned
     * image points into the sector-0 partition-table block, not at
     * executable code. When a PARTITION_TABLE selected a partition
     * (possibly beyond the first 4 KiB), boot that partition
     * instead: apply its LOAD_MAP and take ENTRY_POINT/VTOR from
     * its IMAGE_DEF. Gated on selected_partition so images without
     * a table (and tables with no qualifying partition) keep the
     * legacy vector-table boot byte-identical. */
    if (arch == ARCH_M33) {
        picobin_info_t pbi = picobin_scan_arch_extended(cpu.flash,
                                                        FLASH_SIZE_MAX,
                                                        4096, 0);
        if (pbi.found && pbi.selected_partition >= 0 && pbi.entry_pc != 0) {
            uint8_t *sram = rp2350_sram_ptr ? rp2350_sram_ptr : cpu.ram;
            uint32_t sram_size = rp2350_sram_ptr ? 520 * 1024 : RAM_SIZE;
            picobin_apply_load_map(&pbi, cpu.flash, FLASH_SIZE_MAX,
                                   sram, sram_size);
            cores[CORE0].r[13] = pbi.entry_sp ? pbi.entry_sp : cores[CORE0].r[13];
            cores[CORE0].r[15] = pbi.entry_pc & ~1u; /* Thumb bit via xPSR.T */
            if (pbi.vtor != 0)
                cores[CORE0].vtor = pbi.vtor & 0xFFFFFF80u;
            fprintf(stderr,
                    "[M33] Partition %d boot: PC=0x%08X SP=0x%08X VTOR=0x%08X (block at flash offset 0x%04X)\n",
                    pbi.selected_partition, cores[CORE0].r[15],
                    cores[CORE0].r[13], cores[CORE0].vtor, pbi.block_offset);
        } else if (loader_ram_block_count() > 0) {
            /* RAM-target image: no (valid) flash vector exists;
             * resolve LOAD_MAP + ENTRY_POINT/RAM vector table via
             * the bootrom RAM-window launch. Gated on RAM blocks
             * so flash images keep the legacy boot byte-identical. */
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
                fprintf(stderr,
                        "[M33] RAM image boot: PC=0x%08X SP=0x%08X VTOR=0x%08X\n",
                        cores[CORE0].r[15], cores[CORE0].r[13],
                        cores[CORE0].vtor);
            }
        }
    } else if (arch == ARCH_M0PLUS && loader_ram_block_count() > 0) {
        /* RP2040 RAM-only images (pico-debug style): same RAM
         * window launch on the 264KB cpu.ram backing. */
        uint32_t pc = 0, sp = 0, vtor = 0;
        if (loader_apply_ram_image_arm_entry(cpu.ram, RAM_SIZE,
                                             &pc, &sp, &vtor)) {
            if (sp != 0) cores[CORE0].r[13] = sp;
            cores[CORE0].r[15] = pc;
            cores[CORE0].sp_msp = cores[CORE0].r[13];
            cores[CORE0].sp_psp = cores[CORE0].r[13];
            if (vtor != 0)
                cores[CORE0].vtor = vtor & 0xFFFFFF80u;
            fprintf(stderr,
                    "[Boot] RAM image boot: PC=0x%08X SP=0x%08X VTOR=0x%08X\n",
                    cores[CORE0].r[15], cores[CORE0].r[13],
                    cores[CORE0].vtor);
        }
    }

    /* RV32 mode also enables RP2350 in shared membus (for fallthrough reads) */
    if (arch == ARCH_RV32) {
        membus_rp2350_mode = 1;
    }

    /* ========================================================================
     * Execution Phase
     * ======================================================================== */

    fprintf(stderr,"\n");
    fprintf(stderr,"═══════════════════════════════════════════════════════════\n");
    fprintf(stderr,"Executing...\n");
    fprintf(stderr,"═══════════════════════════════════════════════════════════\n\n");

    /* Native TUI debugger owns the run loop in cooperative mode:
     * ARM here, RV32 further down (after the RV setup the TUI
     * registration needs). Threaded/corepool runs stay gated: the
     * workers execute guest cores under emu_lock quanta
     * (include/corepool.h: start/stop/wake/lock only, no
     * pause-for-debugger or step-under-lock handshake, WFI sleepers
     * on wfi_cond), so TUI sampling/stepping would race them. */
    if (tui_mode && threaded_mode) {
        fprintf(stderr, "[TUI] requires cooperative mode (threaded/corepool workers have no pause/step handshake)\n");
        return EXIT_FAILURE;
    }
    if (tui_mode && arch != ARCH_RV32) {
        picoemu_tui_set_dwarf(dwarf_path_arg);
        return picoemu_tui_run() == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
    }

    /* Execution loop */
    uint32_t instruction_count = 0;
    uint32_t step_count = 0;

    if (arch == ARCH_RV32) {
        /* ====== RISC-V Hazard3 execution ====== */
        /* Initialize RP2350 memory bus with 520KB SRAM */
        rv_membus_init(&rv_bus, cpu.flash, FLASH_SIZE,
                       timing_config.cycles_per_us);
        /* RAM-target UF2 blocks were loaded into the loader SRAM
         * backing (rv_membus_init just zeroed rv_bus.sram): sync
         * them in BEFORE any LOAD_MAP application below, so
         * SRAM-resident segments are present (and flash->SRAM
         * LOAD_MAP copies then land on the real image). */
        if (loader_ram_block_count() > 0) {
            uint32_t lsize = 0;
            uint8_t *lback = loader_sram_backing(&lsize);
            if (lback)
                memcpy(rv_bus.sram, lback,
                       lsize < RV_SRAM_SIZE ? lsize : RV_SRAM_SIZE);
        }

        /* Initialize bootrom in RP2350 ROM */
        rv_bootrom_init(rv_bus.rom, rv_bus.rom_size,
                        RP2350_FLASH_BASE, RP2350_SRAM_END);

        /* RV instruction cache */
        rv_icache_init(&rv_icache);

        /* Initialize both harts */
        rv_cpu_init(&rv_cores[0], 0);
        rv_cpu_init(&rv_cores[1], 1);

        /* Set up RISC-V GDB support */
        gdb_rv_harts[0] = &rv_cores[0];
        gdb_rv_harts[1] = &rv_cores[1];
        gdb_is_riscv = 1;

        /* Attach memory bus and icache to both harts */
        rv_cores[0].bus = &rv_bus;
        rv_cores[1].bus = &rv_bus;
        rv_cores[0].icache = &rv_icache;
        rv_cores[1].icache = &rv_icache;

        /* Enable debug if requested */
        if (debug_mode) {
            rv_cores[0].debug_enabled = 1;
            rv_cores[1].debug_enabled = 1;
        }

        /* Scan for the RISC-V picobin IMAGE_DEF block to get entry
         * point + LOAD_MAP. Bootrom semantics: apply the block's
         * LOAD_MAP (copy flash->SRAM per segment, clear storage==0
         * regions) before jumping to the entry point with the
         * bootrom handoff regs (a0=boot flags, a1=block address).
         * Replaces build24's blind 16KB flash->SRAM pre-copy (not
         * bootrom behavior; SDK flash images self-copy via crt0). */
        /* Two-phase: 4 KiB chain window, then partition selection
         * over the RV bus's flash view when the window carried a
         * PARTITION_TABLE — a selected partition beyond 4 KiB now
         * drives ENTRY_POINT/LOAD_MAP/block_addr here exactly as an
         * in-window block did. No table -> legacy result. */
        picobin_info_t pbi = picobin_scan_arch_extended(cpu.flash,
                                                        rv_bus.flash_size,
                                                        4096, 1);
        if (pbi.found && pbi.entry_pc != 0) {
            picobin_apply_load_map(&pbi, cpu.flash, rv_bus.flash_size,
                                   rv_bus.sram, RV_SRAM_SIZE);
            rv_cpu_reset(&rv_cores[0], pbi.entry_pc);
            if (pbi.entry_sp != 0)
                rv_cores[0].x[2] = pbi.entry_sp;  /* SP */
            rv_cores[0].x[10] = 0;                /* a0 = boot flags */
            rv_cores[0].x[11] = pbi.block_addr;   /* a1 = picobin block */
            fprintf(stderr, "[RV] Picobin boot: PC=0x%08X SP=0x%08X (%s)\n",
                    pbi.entry_pc, pbi.entry_sp,
                    pbi.is_riscv ? "RISC-V" : "ARM");
        } else if (loader_ram_block_count() > 0) {
            /* RAM-target RV image (no flash ENTRY_POINT): resolve
             * from the SRAM-window picobin, defaulting PC to the
             * window base (bootrom RAM launch default). The loader
             * blocks were already copied into rv_bus.sram above;
             * apply any flash/RAM LOAD_MAPs on top. */
            picobin_info_t rpbi;
            uint32_t ram_pc = loader_ram_entry_addr(), ram_sp = 0;
            int have_ram_picobin = loader_ram_image_info(1, &rpbi);
            if (pbi.found)
                picobin_apply_load_map(&pbi, cpu.flash, rv_bus.flash_size,
                                       rv_bus.sram, RV_SRAM_SIZE);
            if (have_ram_picobin && rpbi.entry_pc != 0)
                ram_pc = rpbi.entry_pc, ram_sp = rpbi.entry_sp;
            if (have_ram_picobin)
                picobin_apply_load_map(&rpbi, cpu.flash, rv_bus.flash_size,
                                       rv_bus.sram, RV_SRAM_SIZE);
            rv_cpu_reset(&rv_cores[0], ram_pc);
            if (ram_sp != 0)
                rv_cores[0].x[2] = ram_sp;
            rv_cores[0].x[10] = 0;
            rv_cores[0].x[11] = have_ram_picobin ? rpbi.block_addr : 0;
            fprintf(stderr, "[RV] RAM image boot: PC=0x%08X SP=0x%08X\n",
                    ram_pc, ram_sp);
        } else if (raw_path) {
            /* Raw image boot (Linux): entry = raw_addr, a0=hartid,
             * a1=DTB physical address (RISC-V boot protocol). */
            rv_cpu_reset(&rv_cores[0], raw_addr);
            rv_cores[0].x[10] = 0; /* a0 = hartid */
            uint32_t dtb_addr = 0;
            if (dtb_path) {
                FILE *df = fopen(dtb_path, "rb");
                if (df) {
                    dtb_addr = 0x20080000u; /* RAM near top */
                    size_t dn = fread(cpu.ram + (dtb_addr - RAM_BASE), 1,
                                      RAM_SIZE - (dtb_addr - RAM_BASE), df);
                    fclose(df);
                    fprintf(stderr, "[DTB] loaded %zu bytes at 0x%08X\n", dn, dtb_addr);
                } else {
                    perror("[DTB] open");
                }
            }
            rv_cores[0].x[11] = dtb_addr; /* a1 */
            fprintf(stderr, "[RV] Raw boot: PC=0x%08X a0=0 a1=0x%08X\n", raw_addr, dtb_addr);
        } else if (elf_entry_point_get()) {
            /* ELF-loaded RISC-V image (no picobin entry): sync the
             * ELF RAM segments load_elf placed in cpu.ram into the
             * RV SRAM, apply any LOAD_MAP, boot at the ELF entry. */
            memcpy(rv_bus.sram, cpu.ram,
                   RAM_SIZE < RV_SRAM_SIZE ? RAM_SIZE : RV_SRAM_SIZE);
            if (pbi.found)
                picobin_apply_load_map(&pbi, cpu.flash, rv_bus.flash_size,
                                       rv_bus.sram, RV_SRAM_SIZE);
            rv_cpu_reset(&rv_cores[0], elf_entry_point_get());
            if (pbi.found && pbi.entry_sp != 0)
                rv_cores[0].x[2] = pbi.entry_sp;  /* SP */
            fprintf(stderr, "[RV] ELF boot: PC=0x%08X\n", elf_entry_point_get());
        } else {
            /* Fallback: boot from ROM (bootrom sets SP and jumps to flash) */
            rv_cpu_reset(&rv_cores[0], 0x00000000);
            fprintf(stderr, "[RV] ROM boot (no picobin found)\n");
        }
        /* Hart 1 stays halted until launched by firmware */

        fprintf(stderr, "[RV] Hazard3 Hart 0 booting\n");
        fprintf(stderr, "[RV] SRAM: %uKB, Flash: %uKB, ROM: %uKB\n",
                RP2350_SRAM_SIZE / 1024, FLASH_SIZE / 1024,
                rv_bus.rom_size / 1024);

        /* Native TUI debugger owns the run loop (cooperative RV32;
         * threaded rejected above). Registration captures each
         * hart's reset PC/SP for the TUI 'r' (reset) key. */
        if (tui_mode) {
            picoemu_tui_set_rv(1, &rv_cores[0], &rv_cores[1], &rv_bus);
            picoemu_tui_set_dwarf(dwarf_path_arg);
            return picoemu_tui_run() == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
        }

        while (!rv_cpu_is_halted(&rv_cores[0])) {
            /* Adaptive quantum (measured; see FEATURES.md perf section):
             * hart blocks run up to RV_BLOCK_BUDGET instructions, then
             * the per-iteration peripheral servicing below catches up
             * by the exact number of instructions executed — CLINT/
             * TIMER guest time, UART RX-timeout countdowns and PIO
             * system cycles all advance 1 per guest instruction just
             * as the old budget-1 loop did, only in bursts at block
             * boundaries. (The earlier "larger budgets starved the
             * CYW43 join" measurement was on a naive budget bump that
             * kept the servicing at 1 tick per block, dilating guest
             * time and PIO cycles by the budget factor; with catch-up
             * servicing the wifi_join_rv32 handshake passes at this
             * budget.) Interrupt checks are batched per block, the
             * same latency class the WASM loop already runs at 1024. */
            enum { RV_BLOCK_BUDGET = 256 };
            uint32_t block_insns = 0;
            if (!rv_cores[0].is_wfi) {
                if (!rv_rom_intercept(&rv_cores[0]))
                    block_insns += (uint32_t)rv_run_block(&rv_cores[0],
                                                          RV_BLOCK_BUDGET);
            }

            /* Step hart 1 if active */
            if (!rv_cores[1].is_halted && !rv_cores[1].is_wfi) {
                if (!rv_rom_intercept(&rv_cores[1]))
                    block_insns += (uint32_t)rv_run_block(&rv_cores[1],
                                                          RV_BLOCK_BUDGET);
            }

            /* step_count still counts guest instructions (max-steps
             * semantics and the 1024-step poll cadences below are
             * unchanged); a fully WFI/halted block still ticks once,
             * as the budget-1 loop did. */
            uint32_t tick_insns = block_insns ? block_insns : 1;
            step_count += tick_insns;

            /* Advance CLINT timer plus RP2350 TIMER0/TIMER1 microsecond counters */
            {
                uint64_t mtime0 = rv_bus.clint.mtime;
                rv_clint_tick(&rv_bus.clint, tick_insns);
                uart_tick_cycles(tick_insns);
                /* L40: RV firmware can use PIO/USB too — step them like the ARM loop */
                pio_step_cycles(tick_insns);
                for (uint32_t us_i = 0; us_i < tick_insns; us_i++)
                    usb_step();
                rv_usb_irq_bridge(&rv_bus); /* USB IRQs land on ARM NVIC only otherwise */
                /* One TIMER0/TIMER1 microsecond per elapsed guest µs
                 * (the old accum==0 gate only fired once per µs when
                 * ticking 1 cycle/iteration; with catch-up ticks the
                 * elapsed count is the CLINT mtime delta). */
                uint64_t dus = rv_bus.clint.mtime - mtime0;
                for (uint64_t us_i = 0; us_i < dus; us_i++) {
                    uint32_t t0 = timer_state.intr;
                    uint32_t t1 = rv_bus.periph.timer1.intr;
                    timer_tick(1);
                    rp2350_timer1_tick(&rv_bus.periph, 1);
                    /* TIMER alarms have no CLINT line: bridge fresh edges so
                     * SDK alarm-pool sleep (TIMER + WFI) can wake the hart. */
                    if ((timer_state.intr & ~t0) != 0)
                        rv_clint_timer_fired(&rv_bus.clint, 0);
                    if ((rv_bus.periph.timer1.intr & ~t1) != 0)
                        rv_clint_timer_fired(&rv_bus.clint, 1);
                }
            }

            /* Check and deliver interrupts to both harts */
            rv_clint_check_interrupts(&rv_bus.clint, &rv_cores[0]);
            if (!rv_cores[1].is_halted)
                rv_clint_check_interrupts(&rv_bus.clint, &rv_cores[1]);

            /* Check hart 1 launch mailbox */
            if (rv_cores[1].is_halted) {
                uint32_t h1_entry, h1_sp, h1_arg;
                if (rv_membus_check_hart1_launch(&rv_bus, &h1_entry, &h1_sp, &h1_arg)) {
                    rv_cpu_reset(&rv_cores[1], h1_entry);
                    rv_cores[1].x[2] = h1_sp;   /* SP */
                    rv_cores[1].x[10] = h1_arg;  /* a0 */
                    fprintf(stderr, "[RV] Hart 1 launched: PC=0x%08X SP=0x%08X a0=0x%08X\n",
                            h1_entry, h1_sp, h1_arg);
                }
            }

            /* RISC-V semihosting check (EBREAK with a0=0x20026) */
            if (rv_cores[0].csr[CSR_MCAUSE] == MCAUSE_BREAKPOINT) {
                if (rv_cores[0].x[10] == 0x20026) {
                    /* SYS_EXIT: exit emulator */
                    semihost_exit_requested = 1;
                }
            }

            /* H16: GDB stop check in RV path */
            /* M28: skip the breakpoint scan unless a session is active */
            if (gdb_enabled && gdb.active) {
                if (gdb_should_stop(rv_cores[0].pc, 0) ||
                    (!rv_cores[1].is_halted && gdb_should_stop(rv_cores[1].pc, 1))) {
                    if (gdb_handle() < 0) break;
                }
            }

            /* H17: watchdog, fault injection, script, storage flush */
            if (watchdog_reboot_pending) {
                reboot_from_watchdog(tap_name, &sdcard, sdcard_path, sdcard_spi,
                                     &emmc_dev, emmc_path, emmc_spi);
                /* re-init RV harts after reboot (bootrom picobin
                 * re-entry, mirroring initial RV boot) */
                bootrom_stage_reentry(1);
            }
            /* Harness power-cycle (flash-cut fired / monitor request) */
            if (harness_service_power_cycle()) {
                /* hook performed the full reset incl. RV re-entry */
            }
            fault_check(rv_cores[0].cycle_count);
            /* 1024-instruction poll cadence: fires on the block that
             * crosses a 1024-boundary (block increments no longer land
             * exactly on the boundary every time). */
            int poll_due = ((step_count - tick_insns) & ~0x3FFu) !=
                           (step_count & ~0x3FFu);
            if (poll_due) {
                /* Monotonic elapsed µs (mirrors the ARM loop's eus and
                 * picoemu_wasm.c's RV call): script_poll compares against
                 * absolute event times, so a constant 1024 meant any
                 * event scheduled past 1ms never fired on this path. */
                uint32_t eus = (timing_config.cycles_per_us > 0)
                    ? (uint32_t)(rv_cores[0].cycle_count /
                                 timing_config.cycles_per_us) : 0;
                script_poll(eus);
                if (sdcard_path) sdcard_flush(&sdcard);
                if (emmc_path) emmc_flush(&emmc_dev);
            }

            /* Poll stdin and peripherals periodically */
            if (stdin_enabled && poll_due)
                uart_stdin_poll();
            if (poll_due) {
                net_bridge_poll();
                wire_poll();
                if (vnet_enabled) vnet_poll();
                cyw43_bt_beacon_poll();
    cyw43_bt_hci_bridge_poll();
    /* RV32 path has no WFE fast-forward hook: poll the H2B ring here
     * so guest HCI (incl. H2B ACL for loopback GATT) drains promptly. */
    cyw43_bt_hci_poll();
    cyw43_ndp_ra_poll();
                if (w5500_live) w5500_poll(&w5500_dev);
                if (w6300_live) w6300_poll(&w6300_dev);
                w5500_board_poll();  /* no-op unless -board pico-eth */
    enc28j60_board_poll();  /* no-op unless -board pico-enc */
                w6300_board_poll();  /* no-op unless -board pico-w6300 */
            }

            /* Timeout and semihosting */
            if (timeout_expired || semihost_exit_requested) break;

            /* Safety limit */
            if (!stdin_enabled && max_steps > 0 && step_count > max_steps) {
                fprintf(stderr, "[Warning] Instruction limit reached (%llu)\n",
                        (unsigned long long)max_steps);
                break;
            }
        }

        instruction_count = rv_cores[0].step_count;
        fprintf(stderr, "\n[RV] Hart 0: PC=0x%08X SP=0x%08X RA=0x%08X SavedRA=0x%08X, %u instructions, %lu cycles\n",
                rv_cores[0].pc, rv_cores[0].x[2], rv_cores[0].x[1],
                rv_mem_read32(&rv_bus, rv_cores[0].x[2] + 28), rv_cores[0].step_count,
                (unsigned long)rv_cores[0].cycle_count);
        if (!rv_cores[1].is_halted)
            fprintf(stderr, "[RV] Hart 1: PC=0x%08X SP=0x%08X RA=0x%08X SavedRA=0x%08X, %u instructions, %lu cycles\n",
                    rv_cores[1].pc, rv_cores[1].x[2], rv_cores[1].x[1],
                    rv_mem_read32(&rv_bus, rv_cores[1].x[2] + 28), rv_cores[1].step_count,
                    (unsigned long)rv_cores[1].cycle_count);
        fprintf(stderr, "[RV] CLINT mtime: %lu\n",
                (unsigned long)rv_bus.clint.mtime);
        if (rv_icache.hits + rv_icache.misses > 0)
            fprintf(stderr, "[RV] ICache: %lu hits, %lu misses (%.1f%% hit rate)\n",
                    (unsigned long)rv_icache.hits, (unsigned long)rv_icache.misses,
                    100.0 * rv_icache.hits / (rv_icache.hits + rv_icache.misses));

    } else if (threaded_mode && !gdb_enabled) {
        /* ====== Threaded execution: one host pthread per emulated core ====== */
        fprintf(stderr, "[CorePool] Host CPUs: %d, emulated cores: %d\n",
                corepool.host_cpus, num_active_cores);
        fprintf(stderr, "[CorePool] Thread quantum: %d guest instructions\n",
                corepool.step_quantum);

        corepool_start_threads();

        /* Main thread handles I/O polling and watchdog */
        while (any_core_running() && corepool.running) {
            usleep(1000);  /* 1ms polling interval */

            /* Poll stdin */
            if (stdin_enabled) {
                corepool_lock();
                uart_stdin_poll();
                corepool_unlock();
            }

            /* Poll network, wire, vnet, and WiFi TAP */
            corepool_lock();
            /* Scripted I/O (coop loop polls this; threaded mode never
             * did, so -script GPIO/UART injection was dead here). */
            if (script_enabled) {
                uint32_t eus = (timing_config.cycles_per_us > 0)
                    ? (uint32_t)(global_cycle_count / timing_config.cycles_per_us) : 0;
                script_poll(eus);
            }
            net_bridge_poll();
            wire_poll();
            cyw43_tap_poll();
            if (vnet_enabled) vnet_poll();
            cyw43_bt_beacon_poll();
    cyw43_bt_hci_bridge_poll();
    cyw43_ndp_ra_poll();
            if (w5500_live) w5500_poll(&w5500_dev);
            if (w6300_live) w6300_poll(&w6300_dev);
            w5500_board_poll();  /* no-op unless -board pico-eth */
    enc28j60_board_poll();  /* no-op unless -board pico-enc */
            w6300_board_poll();  /* no-op unless -board pico-w6300 */
            corepool_unlock();

            /* Periodic storage flush */
            step_count++;
            if ((step_count & 0x3FF) == 0) {
                if (sdcard_path) sdcard_flush(&sdcard);
                if (emmc_path) emmc_flush(&emmc_dev);
            }

            /* Harness power-cycle (flash-cut / monitor): stop the
             * core threads first, then the full reset sequence. */
            if (harness_take_power_cycle()) {
                corepool_stop_threads();
                harness_clear_ram();
                emulator_power_cycle();
                corepool_start_threads();
                instruction_count = 0;
                step_count = 0;
            }

            /* Watchdog reboot */
            if (watchdog_reboot_pending) {
                corepool_stop_threads();
                reboot_from_watchdog(tap_name, &sdcard, sdcard_path, sdcard_spi,
                                     &emmc_dev, emmc_path, emmc_spi);
                corepool_start_threads();
                /* L41: reset counters so the safety limit restarts clean */
                instruction_count = 0;
                step_count = 0;
            }

            /* Status reporting */
            if (show_status && (step_count % 1000 == 0)) {
                fprintf(stderr,"[Status] Core 0: PC=0x%08X %s%s  Core 1: PC=0x%08X %s%s\n",
                       cores[CORE0].r[15],
                       cores[CORE0].is_halted ? "halted" : "run",
                       cores[CORE0].is_wfi ? "/wfi" : "",
                       cores[CORE1].r[15],
                       cores[CORE1].is_halted ? "halted" : "run",
                       cores[CORE1].is_wfi ? "/wfi" : "");
                status_mips(cores[CORE0].step_count + cores[CORE1].step_count);
            }

            /* Timeout check */
            if (timeout_expired) {
                fprintf(stderr, "[Timeout] %d second limit reached\n", timeout_seconds);
                break;
            }

            /* Semihosting exit */
            if (semihost_exit_requested) break;

            /* expect-bkpt match: stop promptly, clean exit 0 below */
            if (emulator_expect_bkpt_hit) break;

            /* Safety limit */
            if (!stdin_enabled && max_steps > 0 && step_count > 1000000) {
                /* Approximate: each poll ~= 1000 instructions */
                instruction_count = cores[CORE0].step_count + cores[CORE1].step_count;
                if (instruction_count > max_steps) {
                    fprintf(stderr,"[Warning] Instruction limit reached (%llu)\n",
                            (unsigned long long)max_steps);
                    break;
                }
            }
        }

        corepool_stop_threads();
        instruction_count = cores[CORE0].step_count + cores[CORE1].step_count;

    } else {
        /* ====== Cooperative execution: original single-threaded round-robin ====== */
        ff_vnet_enabled = vnet_enabled;
        ff_w5500_live = w5500_live;
        ff_w5500_dev = &w5500_dev;
        ff_w6300_dev = w6300_live ? &w6300_dev : NULL;
        picoemu_ff_poll_hook = ff_host_poll;
        while (any_core_running()) {

            /* GDB: check for breakpoint/watchpoint on both cores */
            if (gdb_enabled && gdb.active) {
                int should_stop = 0;
                for (int gc = 0; gc < num_active_cores; gc++) {
                    if (!cores[gc].is_halted &&
                        gdb_should_stop(cores[gc].r[15], gc)) {
                        gdb.stop_core = gc;
                        should_stop = 1;
                        break;
                    }
                }
                if (should_stop) {
                    int result = gdb_handle();
                    if (result < 0) {
                        gdb_enabled = 0;  /* Detached or killed */
                    }
                }
            }

            /* Batched quantum: one bind/unbind per 256 instructions per
             * core instead of per instruction (see dual_core_step_q in
             * cpu.c). GDB sessions keep quantum=1 so breakpoint checks
             * at the loop top stay per-instruction.
             *
             * Cycle-paced peripheral servicing (audit at quantum 256):
             * TIMER/RTC/SysTick/TIMER1/SIO-divider already advance
             * per executed cycle inside timing_tick(), so they need no
             * catch-up here. PIO, UART RX-timeout and USB do: they were
             * stepped ONCE per loop iteration, so at quantum 256 the
             * STEP PIO clock (SliderMC) ran ~512x slow in guest time
             * (1 system cycle per pio_step() call vs up to 512 guest
             * cycles executed per call) and USB enumeration/UART
             * timeouts dilated likewise. Service them by the executed
             * cycle count dual_core_step_q() returns, exactly like the
             * RV32 loop above (pio_step_cycles(tick_insns) +
             * uart_tick_cycles + usb_step per cycle); a fully parked
             * quantum (executed==0, e.g. both cores in WFI fast-forward)
             * keeps the old 1-cycle liveness step. Host polls below
             * (stdin/net/wire/vnet/CYW43/W5500) are wall-paced, not
             * cycle-paced, and keep their step_count cadence. */
            {
                uint64_t coop_cycles =
                    dual_core_step_q((gdb_enabled && gdb.active) ? 1 : 256);
                uint32_t svc_cycles = coop_cycles
                    ? (coop_cycles > 0xFFFFFFFFu ? 0xFFFFFFFFu
                                                 : (uint32_t)coop_cycles)
                    : 1;
                pio_step_cycles(svc_cycles);
                for (uint32_t usb_i = 0; usb_i < svc_cycles; usb_i++)
                    usb_step();
                uart_tick_cycles(svc_cycles);
            }
            step_count++;

            /* Fault injection and scripted I/O */
            if (__builtin_expect(fault_count > 0, 0))
                fault_check(global_cycle_count);
            if (__builtin_expect(script_enabled, 0)) {
                uint32_t eus = (timing_config.cycles_per_us > 0)
                    ? (uint32_t)(global_cycle_count / timing_config.cycles_per_us) : 0;
                script_poll(eus);
            }

            /* Poll stdin for UART Rx data every 1024 steps */
            if (stdin_enabled && (step_count & 0x3FF) == 0) {
                uart_stdin_poll();
            }

            /* Poll network bridges, wire links, and WiFi TAP every 1024 steps */
            if ((step_count & 0x3FF) == 0) {
                net_bridge_poll();
                wire_poll();
                cyw43_tap_poll();
                if (vnet_enabled) vnet_poll();
                cyw43_bt_beacon_poll();
    cyw43_bt_hci_bridge_poll();
    cyw43_ndp_ra_poll();
                if (w5500_live) w5500_poll(&w5500_dev);
                if (w6300_live) w6300_poll(&w6300_dev);
                w5500_board_poll();  /* no-op unless -board pico-eth */
    enc28j60_board_poll();  /* no-op unless -board pico-enc */
                w6300_board_poll();  /* no-op unless -board pico-w6300 */
            }

            /* Flush dirty storage devices every ~1M steps */
            if ((step_count & 0xFFFFF) == 0) {
                if (sdcard_path) sdcard_flush(&sdcard);
                if (emmc_path) emmc_flush(&emmc_dev);
            }

            if (show_status && (step_count % 1000 == 0)) {
                instruction_count = cores[CORE0].step_count + cores[CORE1].step_count;
                fprintf(stderr,"[Status] Step %u (Inst %u)\n", step_count, instruction_count);
                status_mips(instruction_count);
                fprintf(stderr," Core 0: PC=0x%08X SP=0x%08X %s%s\n",
                       cores[CORE0].r[15], cores[CORE0].r[13],
                       cores[CORE0].is_halted ? "(halted)" : "(running)",
                       cores[CORE0].is_wfi ? " [WFI]" : "");
                if (num_active_cores > 1) {
                    fprintf(stderr," Core 1: PC=0x%08X SP=0x%08X %s%s\n",
                           cores[CORE1].r[15], cores[CORE1].r[13],
                           cores[CORE1].is_halted ? "(halted)" : "(running)",
                           cores[CORE1].is_wfi ? " [WFI]" : "");
                }
                fprintf(stderr," FIFO0: %u messages, FIFO1: %u messages\n",
                       fifo[CORE0].count, fifo[CORE1].count);
                fprintf(stderr,"\n");
            }

            /* Harness power-cycle (flash-cut / monitor) */
            if (harness_service_power_cycle()) {
                instruction_count = 0;
                step_count = 0;
                continue;
            }

            /* Watchdog reboot: reset all cores and re-start from flash */
            if (watchdog_reboot_pending) {
                reboot_from_watchdog(tap_name, &sdcard, sdcard_path, sdcard_spi,
                                     &emmc_dev, emmc_path, emmc_spi);
                instruction_count = 0;
                step_count = 0;
                continue;
            }

            /* Timeout check */
            if (timeout_expired) {
                fprintf(stderr, "[Timeout] %d second limit reached\n", timeout_seconds);
                break;
            }

            /* Semihosting exit */
            if (semihost_exit_requested) break;

            /* expect-bkpt match: stop promptly, clean exit 0 below */
            if (emulator_expect_bkpt_hit) break;

            /* Safety limit: prevent infinite loops (disabled in interactive/GDB mode) */
            instruction_count = cores[CORE0].step_count + cores[CORE1].step_count;
            if (!gdb_enabled && !stdin_enabled && max_steps > 0 &&
                instruction_count > max_steps) {
                fprintf(stderr,"[Warning] Instruction limit reached (%llu)\n",
                        (unsigned long long)max_steps);
                break;
            }
        }
        picoemu_ff_poll_hook = NULL;
    }

    /* ========================================================================
     * Completion Phase (Dual-Core)
     * ======================================================================== */

    if (gdb_enabled) {
        gdb_cleanup();
    }

    if (stdin_enabled) {
        uart_stdin_cleanup();
    }

    net_bridge_cleanup();
    wire_cleanup();
    cyw43_tap_close();
    if (vnet_enabled) vnet_cleanup();
    w5500_board_detach();
    enc28j60_board_detach();
    w6300_board_detach();
    sdd_cleanup();

    /* Unmount FUSE filesystem */
    if (mount_path) {
        fuse_mount_stop();
    }

    /* Flush and cleanup storage devices */
    if (sdcard_path) {
        sdcard_cleanup(&sdcard);
    }
    if (emmc_path) {
        emmc_cleanup(&emmc_dev);
    }

    /* Save flash and close persistence */
    if (flash_path) {
        flash_persist_save_all();
        flash_persist_close();
    }

    /* Core pool cleanup */
    corepool_cleanup();

    fprintf(stderr,"\n");
    fprintf(stderr,"═══════════════════════════════════════════════════════════\n");
    if (save_state_path) {
        if (savestate_save_file(save_state_path))
            fprintf(stderr, "[Init] Save-state written: %s\n", save_state_path);
        else
            fprintf(stderr, "[Init] WARNING: save-state write failed: %s\n", save_state_path);
    }
    fprintf(stderr,"Execution Complete\n");
    fprintf(stderr,"═══════════════════════════════════════════════════════════\n\n");

    if (arch == ARCH_RV32) {
        fprintf(stderr, "[RV HART STATUS]\n");
        for (int i = 0; i < 2; i++) {
            fprintf(stderr, "[HART%d] Status: %s%s\n", i, rv_cores[i].is_halted ? "HALTED" : "RUNNING",
                    rv_cores[i].is_wfi ? " [WFI]" : "");
            fprintf(stderr, "[HART%d] PC=0x%08X SP=0x%08X RA=0x%08X SavedRA=0x%08X\n",
                    i, rv_cores[i].pc, rv_cores[i].x[2], rv_cores[i].x[1],
                    rv_mem_read32(&rv_bus, rv_cores[i].x[2] + 28));
            fprintf(stderr, "[HART%d] Step count: %u\n", i, rv_cores[i].step_count);
        }
    } else {
        dual_core_status();
    }

    fprintf(stderr,"═══════════════════════════════════════════════════════════\n");
    fprintf(stderr,"Statistics:\n");
    fprintf(stderr," Total Instructions: %u\n", instruction_count);
    fprintf(stderr," Total Steps: %u\n", step_count);
    if (arch == ARCH_RV32) {
        fprintf(stderr," Hart 0 Steps: %u\n", rv_cores[0].step_count);
        fprintf(stderr," Hart 1 Steps: %u\n", rv_cores[1].step_count);
    } else {
        fprintf(stderr," Core 0 Steps: %u\n", cores[CORE0].step_count);
        fprintf(stderr," Core 1 Steps: %u\n", cores[CORE1].step_count);
        icache_report_stats();
    }
    if (jit_mode) {
        jit_report_stats();
    }
    if (coverage_enabled) {
        coverage_report();
    }
    if (hotspots_enabled) {
        hotspots_report();
    }
    fprintf(stderr,"═══════════════════════════════════════════════════════════\n");

    /* Developer tools cleanup and output */
    if (coverage_path) {
        coverage_dump(coverage_path);
        coverage_cleanup();
    }
    if (hotspots_enabled) hotspots_cleanup();
    if (trace_enabled) trace_cleanup();
    if (timeout_secs > 0) timeout_cancel();
    if (callgraph_path) {
        callgraph_dump(callgraph_path);
        callgraph_cleanup();
    }
    if (stack_check_enabled) stack_check_report();
    if (irq_latency_enabled) irq_latency_report();
    if (gpio_trace_path) gpio_trace_cleanup();
    if (profile_path) {
        profile_dump(profile_path);
        profile_report();
        profile_cleanup();
    }
    if (mem_heatmap_path) {
        mem_heatmap_dump(mem_heatmap_path);
        mem_heatmap_cleanup();
    }
    if (script_enabled) script_cleanup();
    if (symbols_loaded) symbols_cleanup();
    if (capstone_check_enabled) {
        fprintf(stderr, "[capstone] checked=%u len_mismatch=%u mnem_mismatch=%u skipped_unclassified=%u stride=%u compiled_in=%d\n",
                (unsigned)capstone_check_count(), (unsigned)capstone_mismatch_count(),
                (unsigned)capstone_mnemonic_mismatch_count(), (unsigned)capstone_skipped_count(),
                (unsigned)capstone_check_every, capstone_compiled());
    }

    /* Determine exit code */
    int result = EXIT_SUCCESS;
    if (expect_enabled) {
        result = expect_check();
        expect_cleanup();
    } else if (timeout_expired) {
        result = 124;  /* Match GNU timeout convention */
    } else if (semihost_exit_requested) {
        result = semihost_exit_code;
    } else if (exit_code_enabled) {
        result = (int)mem_read32(exit_code_addr);
        fprintf(stderr, "[Exit] Code from 0x%08X: %d\n", exit_code_addr, result);
    }
    /* --expect-bkpt while armed: hit -> 0 (PASS already printed by
     * emulator_bkpt_check; loops stopped on the hit flag), unreached
     * -> 2 with a FAIL line, overriding timeout (124), -expect,
     * semihost and -exit-code results computed above. */
    if (emulator_expect_bkpt_imm >= 0) {
        if (emulator_expect_bkpt_hit) {
            result = 0;
        } else {
            fprintf(stderr, "[expect-bkpt] FAIL: BKPT #%d never executed\n",
                    (int)emulator_expect_bkpt_imm);
            result = 2;
        }
    }

    return result;
}
