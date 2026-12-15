/*
 * RP2350 Memory Bus for RISC-V Hazard3
 *
 * Thin layer over the shared membus that handles RP2350-specific differences:
 *   - 520KB SRAM (vs 264KB on RP2040)
 *   - CLINT registers in SIO space
 *   - RP2350-specific peripherals (TICKS, POWMAN, QMI, OTP, TIMER1, etc.)
 *   - Hart 1 launch mailbox in SIO space
 *   - RP2350 SIO (CPUID, GPIO_HI for pins 32-47)
 *
 * Most peripherals share the same addresses as RP2040, so reads/writes
 * to UART, SPI, I2C, GPIO, etc. route through the existing membus.
 */

#ifndef RV_MEMBUS_H
#define RV_MEMBUS_H

#include <stdint.h>
#include "rp2350_rv/rv_clint.h"
#include "rp2350_rv/rv_cpu.h"
#include "rp2350_rv/rp2350_periph.h"

/* RP2350 SRAM: 520KB (10 banks of 64KB + 8KB scratch) */
#define RV_SRAM_SIZE    (520 * 1024)

/* Hart launch mailbox (in SIO space) */
#define RV_SIO_CPUID              0x00
#define RV_SIO_HART1_BOOT_ENTRY   0x1C0  /* Hart 1 entry point */
#define RV_SIO_HART1_BOOT_SP      0x1C4  /* Hart 1 stack pointer */
#define RV_SIO_HART1_BOOT_ARG     0x1C8  /* Hart 1 argument (a0) */
#define RV_SIO_HART1_BOOT_LAUNCH  0x1CC  /* Write 1 to launch hart 1 */

typedef struct {
    /* RP2350 SRAM (520KB, separate from RP2040 RAM) */
    uint8_t sram[RV_SRAM_SIZE];

    /* CLINT interrupt controller */
    rv_clint_state_t clint;

    /* RP2350-specific peripherals */
    rp2350_periph_state_t periph;

    /* Pointer to flash (shared with main emulator) */
    uint8_t *flash;
    uint32_t flash_size;

    /* ROM (32KB for RP2350) */
    uint8_t rom[32 * 1024];
    uint32_t rom_size;

    /* Hart 1 launch mailbox */
    uint32_t hart1_entry;
    uint32_t hart1_sp;
    uint32_t hart1_arg;
    int hart1_launch_pending;

    /* RP2350 SIO extra state */
    uint32_t gpio_hi_out;     /* GPIO pins 32-47 output */
    uint32_t gpio_hi_oe;      /* GPIO pins 32-47 output enable */
    uint32_t gpio_hi_in;      /* GPIO pins 32-47 input */
    uint32_t mtime_ctrl;      /* SIO MTIME_CTRL (reset 0xD) */

    /* Architecture mode flag (for SIO CPUID) */
    int is_riscv;

    /* Hart whose access is currently being serviced (set by the RV
     * cpu wrappers from cpu->hart_id). The shared SIO model keys
     * per-core state (FIFO ends, interpolators, divider, CPUID) off
     * the ARM active-core global; rv_mem_* translates this field to
     * that global around shared-bus SIO accesses. Direct rv_mem_*
     * callers (tests/DMA) may set it explicitly. */
    int current_hart;

    /* Privilege of the access currently being serviced (3 = Machine,
     * 0 = User; set by the RV cpu wrappers from cpu->privilege,
     * defaults to Machine). Datasheet SS3.1.1: RISC-V Machine mode
     * accesses the Secure SIO bank, User mode the Non-secure bank.
     * SS10.6.2: Machine is the SP security level, User is NSU. */
    int current_privilege;
} rv_membus_state_t;

/* Initialize RP2350 memory bus */
void rv_membus_init(rv_membus_state_t *bus, uint8_t *flash, uint32_t flash_size, uint32_t cycles_per_us);

/* Memory access */
uint32_t rv_mem_read32(rv_membus_state_t *bus, uint32_t addr);
void rv_mem_write32(rv_membus_state_t *bus, uint32_t addr, uint32_t val);
uint16_t rv_mem_read16(rv_membus_state_t *bus, uint32_t addr);
void rv_mem_write16(rv_membus_state_t *bus, uint32_t addr, uint16_t val);
uint8_t rv_mem_read8(rv_membus_state_t *bus, uint32_t addr);
void rv_mem_write8(rv_membus_state_t *bus, uint32_t addr, uint8_t val);

/* USB IRQ bridge: mirror usb INTS level onto CLINT ext pending bit
 * RP2350_IRQ_USBCTRL_IRQ (14). RV loops call after usb_step(). */
void rv_usb_irq_bridge(rv_membus_state_t *bus);

/* Check if hart 1 launch was requested (called from main loop) */
int rv_membus_check_hart1_launch(rv_membus_state_t *bus, uint32_t *entry, uint32_t *sp, uint32_t *arg);

#endif /* RV_MEMBUS_H */
