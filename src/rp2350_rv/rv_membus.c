/*
 * RP2350 Memory Bus for RISC-V Hazard3
 *
 * Routes memory accesses for the RISC-V execution path.
 * RP2350-specific regions (520KB SRAM, CLINT, RP2350 peripherals, SIO)
 * are handled here. Shared peripherals fall through to the RP2040 membus.
 */
#include <string.h>
#include <stdio.h>
#include "rp2350_rv/rv_membus.h"
#include "qspidev.h"
#include "rp2350_rv/rp2350_memmap.h"
#include "clocks.h"
#include "emulator.h"
#include "gpio.h"
#include "i2c.h"
#include "pwm.h"
#include "spi.h"
#include "timer.h"
#include "uart.h"
#include "usb.h"
#include "nvic.h"   /* RP2350_IRQ_USBCTRL_IRQ */

/* pico-eth CSn lives on the PL022 device callback model (w5500.c owns
 * the SPI frame state machine): RV32 SIO writes must reach BOTH the
 * shared GPIO model (effective-pin levels for the CS/RST watch) AND
 * the attached SPI device's CS line. The ARM path gets the device CS
 * via gpio.c's watch -> w5500_board_gpio_write; the RV32 SIO path
 * bypasses gpio_write32, so report CS through both channels here.
 * w5500.c is always linked (native, tests, WASM). */
void w5500_board_gpio_write(uint32_t pin, uint32_t value);
int w5500_board_enabled(void);
void w6300_board_gpio_write(uint32_t pin, uint32_t value);
int w6300_board_enabled(void);

#define RV_SHARED_RP2040_SYSCFG_BASE     0x40004000u
#define RV_SHARED_RP2040_CLOCKS_BASE     0x40008000u
#define RV_SHARED_RP2040_PSM_BASE        0x40010000u
#define RV_SHARED_RP2040_RESETS_BASE     0x4000C000u
#define RV_SHARED_RP2040_IO_BANK0_BASE   0x40014000u
#define RV_SHARED_RP2040_IO_QSPI_BASE    0x40018000u
#define RV_SHARED_RP2040_PADS_BANK0_BASE 0x4001C000u
#define RV_SHARED_RP2040_PADS_QSPI_BASE  0x40020000u
#define RV_SHARED_RP2040_XOSC_BASE       0x40024000u
#define RV_SHARED_RP2040_PLL_SYS_BASE    0x40028000u
#define RV_SHARED_RP2040_PLL_USB_BASE    0x4002C000u
#define RV_SHARED_RP2040_BUSCTRL_BASE    0x40030000u
#define RV_SHARED_RP2040_UART0_BASE      0x40034000u
#define RV_SHARED_RP2040_UART1_BASE      0x40038000u
#define RV_SHARED_RP2040_SPI0_BASE       0x4003C000u
#define RV_SHARED_RP2040_SPI1_BASE       0x40040000u
#define RV_SHARED_RP2040_I2C0_BASE       0x40044000u
#define RV_SHARED_RP2040_I2C1_BASE       0x40048000u
#define RV_SHARED_RP2040_ADC_BASE        0x4004C000u
#define RV_SHARED_RP2040_PWM_BASE        0x40050000u
#define RV_SHARED_RP2040_TIMER0_BASE     0x40054000u
#define RV_SHARED_RP2040_WATCHDOG_BASE   0x40058000u
#define RV_SHARED_RP2040_ROSC_BASE       0x40060000u
#define RV_SHARED_RP2040_TBMAN_BASE      0x4006C000u

static uint32_t rv_translate_shared_addr(uint32_t addr) {
    uint32_t block = addr & ~0x3FFFu;
    uint32_t tail = addr & 0x3FFFu;

    switch (block) {
    case RP2350_SYSCFG_BASE:      return RV_SHARED_RP2040_SYSCFG_BASE | tail;
    case RP2350_CLOCKS_BASE:      return RV_SHARED_RP2040_CLOCKS_BASE | tail;
    case RP2350_PSM_BASE:         return RV_SHARED_RP2040_PSM_BASE | tail;
    case RP2350_RESETS_BASE:      return RV_SHARED_RP2040_RESETS_BASE | tail;
    case RP2350_IO_BANK0_BASE:    return RV_SHARED_RP2040_IO_BANK0_BASE | tail;
    case RP2350_IO_QSPI_BASE:     return RV_SHARED_RP2040_IO_QSPI_BASE | tail;
    case RP2350_PADS_BANK0_BASE:  return RV_SHARED_RP2040_PADS_BANK0_BASE | tail;
    case RP2350_PADS_QSPI_BASE:   return RV_SHARED_RP2040_PADS_QSPI_BASE | tail;
    case RP2350_XOSC_BASE:        return RV_SHARED_RP2040_XOSC_BASE | tail;
    case RP2350_PLL_SYS_BASE:     return RV_SHARED_RP2040_PLL_SYS_BASE | tail;
    case RP2350_PLL_USB_BASE:     return RV_SHARED_RP2040_PLL_USB_BASE | tail;
    case RP2350_BUSCTRL_BASE:     return RV_SHARED_RP2040_BUSCTRL_BASE | tail;
    case RP2350_UART0_BASE:       return RV_SHARED_RP2040_UART0_BASE | tail;
    case RP2350_UART1_BASE:       return RV_SHARED_RP2040_UART1_BASE | tail;
    case RP2350_SPI0_BASE:        return RV_SHARED_RP2040_SPI0_BASE | tail;
    case RP2350_SPI1_BASE:        return RV_SHARED_RP2040_SPI1_BASE | tail;
    case RP2350_I2C0_BASE:        return RV_SHARED_RP2040_I2C0_BASE | tail;
    case RP2350_I2C1_BASE:        return RV_SHARED_RP2040_I2C1_BASE | tail;
    case RP2350_ADC_BASE:         return RV_SHARED_RP2040_ADC_BASE | tail;
    case RP2350_PWM_BASE:         return RV_SHARED_RP2040_PWM_BASE | tail;
    case RP2350_TIMER0_BASE:      return RV_SHARED_RP2040_TIMER0_BASE | tail;
    case RP2350_WATCHDOG_BASE:    return RV_SHARED_RP2040_WATCHDOG_BASE | tail;
    case RP2350_ROSC_BASE:        return RV_SHARED_RP2040_ROSC_BASE | tail;
    case RP2350_TBMAN_BASE:       return RV_SHARED_RP2040_TBMAN_BASE | tail;
    default:
        return addr;
    }
}

/* ========================================================================
 * Initialization
 * ======================================================================== */

void rv_membus_init(rv_membus_state_t *bus, uint8_t *flash, uint32_t flash_size,
                    uint32_t cycles_per_us) {
    memset(bus->sram, 0, RV_SRAM_SIZE);
    memset(bus->rom, 0, sizeof(bus->rom));
    bus->flash = flash;
    bus->flash_size = flash_size;
    bus->rom_size = 32 * 1024;
    bus->is_riscv = 1;
    bus->current_hart = 0;
    bus->current_privilege = 3;   /* Machine mode (reset privilege) */
    /* Hart-launch mailbox storage is keyed to THIS bus (personality),
     * never the ARM-path TMDS statics in membus.c; reset it here so a
     * reused bus struct cannot inherit a stale launch image. */
    bus->hart1_entry = 0;
    bus->hart1_sp = 0;
    bus->hart1_arg = 0;
    bus->hart1_launch_pending = 0;
    bus->gpio_hi_in = 0x3E;  /* CS high + data pulled up (same as RP2040 QSPI) */
    bus->mtime_ctrl = 0xD;   /* SIO MTIME_CTRL reset (DBGPAUSE both cores + EN) */
    /* Point the shared bus at RV32 SRAM so shared models (DMA engine,
     * CYW43 backplane buffers, etc.) read/write the RV32 address space
     * instead of stale ARM RAM. Without this, RV32 DMA pushes zeros. */
    mem_set_ram_ptr(bus->sram, RP2350_SRAM_BASE, RV_SRAM_SIZE);
    rv_clint_init(&bus->clint, cycles_per_us);
    rp2350_periph_init(&bus->periph, 0);
    rp2350_powman_register_clint(&bus->clint); /* POWMAN IRQ44/45 -> MEIP */
}

/* ========================================================================
 * Hart 1 Launch Check
 * ======================================================================== */

int rv_membus_check_hart1_launch(rv_membus_state_t *bus, uint32_t *entry,
                                  uint32_t *sp, uint32_t *arg) {
    if (!bus->hart1_launch_pending) return 0;
    bus->hart1_launch_pending = 0;
    *entry = bus->hart1_entry;
    *sp = bus->hart1_sp;
    *arg = bus->hart1_arg;
    return 1;
}

/* USB IRQ bridge: usb.c signals only the ARM NVIC
 * (nvic_signal_rp2350_irq), which an RV32 hart never observes. Mirror
 * the level (INTS = (INTR|INTF) & INTE, computed by usb_read32) onto
 * the CLINT external-pending bit for RP2350 IRQ 14 (USBCTRL_IRQ);
 * delivery then follows the guest's MEIE CSR enable exactly like
 * other ext sources. Called from the RV main/WASM loops after
 * usb_step(), and after RV-side USB register writes. */
void rv_usb_irq_bridge(rv_membus_state_t *bus) {
    if (usb_read32(USBCTRL_REGS_BASE + USB_INTS))
        rv_clint_set_ext_pending(&bus->clint, RP2350_IRQ_USBCTRL_IRQ);
    else
        rv_clint_clear_ext_pending(&bus->clint, RP2350_IRQ_USBCTRL_IRQ);
}

/* ========================================================================
 * RP2350 SIO Handler (0xD0000000)
 * Different from RP2040 SIO: CPUID returns RP2350, hart launch mailbox,
 * GPIO_HI for pins 32-47, additional spinlocks (0-31 instead of 0-31).
 * ======================================================================== */

static uint32_t rv_sio_read(rv_membus_state_t *bus, uint32_t offset) {
    /* RP2350 interleaved GPIO map: silicon 0x14=HI_OUT, 0x34=HI_OE
     * (shadow-filtered readbacks, synced from gpio_state on every
     * HI write), and 0x30/38/40/48 are the low OE family (delegate
     * to gpio_read32, which translates to the engine map). The
     * RP2040-offset cases below (0x30/38/40 = HI_*) apply only in
     * non-RP2350 mode. */
    if (membus_rp2350_mode) {
        switch (offset) {
        case 0x14: return bus->gpio_hi_out & 0xFFFFu;
        case 0x34: return bus->gpio_hi_oe & 0xFFFFu;
        case 0x30: case 0x38: case 0x40: case 0x48:
            return gpio_read32(SIO_BASE + offset);
        default: break;
        }
    }
    switch (offset) {
    case RV_SIO_CPUID:
        /* CPUID is the executing hart number (0/1) on both chips —
         * this previously returned the chip id 2 for every hart. */
        return (uint32_t)(bus->current_hart & 1);

    /* GPIO low (pins 0-31) — fall through to RP2040 */
    case 0x04: /* GPIO_IN */
    case 0x08: /* GPIO_HI_IN */
    case 0x10: /* GPIO_OUT */
    case 0x20: /* GPIO_OE */
        break;  /* Will fall through */

    /* GPIO high (pins 32-47) — RP2350-specific */
    case 0x30: return bus->gpio_hi_out;   /* GPIO_HI_OUT */
    case 0x40: return bus->gpio_hi_oe;    /* GPIO_HI_OE */
    case 0x38: return bus->gpio_hi_in;    /* GPIO_HI_IN (same offset as RP2040 QSPI in) */

    /* Hart 1 launch mailbox */
    case RV_SIO_HART1_BOOT_ENTRY:  return bus->hart1_entry;
    case RV_SIO_HART1_BOOT_SP:     return bus->hart1_sp;
    case RV_SIO_HART1_BOOT_ARG:    return bus->hart1_arg;
    case RV_SIO_HART1_BOOT_LAUNCH: return 0;

    /* SIO machine timer (datasheet SIO_MTIME*): MTIME shared between
     * harts (backed by clint.mtime, ticked by rv_clint_tick),
     * MTIMECMP core-local (banked by executing hart). */
    case 0x1A4: return bus->mtime_ctrl;
    case 0x1B0: return (uint32_t)bus->clint.mtime;
    case 0x1B4: return (uint32_t)(bus->clint.mtime >> 32);
    case 0x1B8: return (uint32_t)bus->clint.mtimecmp[bus->current_hart & 1];
    case 0x1BC: return (uint32_t)(bus->clint.mtimecmp[bus->current_hart & 1] >> 32);

    /* RISCV_SOFTIRQ (0x1A0): SET bits 0/1 and CLR bits 8/9 both read
     * back the corresponding hart's MSIP flag. */
    case 0x1A0: {
        uint32_t v = 0;
        if (bus->clint.msip[0] & 1u) v |= (1u << 0) | (1u << 8);
        if (bus->clint.msip[1] & 1u) v |= (1u << 1) | (1u << 9);
        return v;
    }

    default: break;
    }
    /* Fall through for standard SIO registers (L8: return 0 for unhandled
     * offsets — callers only use this value for known offsets and fall
     * through to the shared SIO bus otherwise). */
    return 0;
}

static int rv_sio_write(rv_membus_state_t *bus, uint32_t offset, uint32_t val) {
    /* RP2350 erratum E2 (datasheet Appendix E): writes to SIO offsets
     * 0x180..0x1FC also release spinlock (offset-0x180)/4, in addition
     * to the register's own effect. The RV path services mailbox /
     * MTIME / SOFTIRQ writes locally (never reaching the shared
     * membus E2 site), so apply it here for those; fallthrough writes
     * (doorbells/TMDS) get it from sio_write32_bank via the shared
     * path. Release is idempotent, and handled offsets never reach
     * the shared path, so each write releases exactly once. Reads
     * never alias (erratum is writes-only). */
    if (membus_rp2350_mode && offset >= 0x180 && offset <= 0x1FC &&
        (offset & 3u) == 0)
        spinlock_release((offset - 0x180) / 4);
    /* Secure-SIO-only timer/softirq block (0x1A0-0x1BC): User-mode
     * accesses fall through to the shared NS bank (no such regs
     * there), per SS3.1.1/MTIME_CTRL description. */
    if (bus->current_privilege != 3 && offset >= 0x1A0 && offset <= 0x1BC)
        return 0;
    /* RP2350 INTERLEAVES the SIO GPIO map: 0x30/0x38/0x40/0x48 are
     * OE/OE_SET/OE_CLR/OE_XOR for GPIO0-31; the HI GPIO OE registers
     * sit at 0x34/0x3C/0x44/0x4C. The legacy switch below uses RP2040
     * HI offsets (0x30-0x4C), so in RP2350 mode every OE_SET from an
     * RV32 guest was swallowed as HI_OUT_CLR — OUT latched but OE
     * never moved and the guest could not drive a pin. Route the
     * low-GPIO OE aliases through gpio_write32 (which maps RP2350
     * offsets into the engine's RP2040 slots) in RP2350 mode. */
    if (membus_rp2350_mode) {
        switch (offset) {
        case 0x30: gpio_write32(SIO_BASE + 0x30, val); return 1; /* OE       */
        case 0x38: gpio_write32(SIO_BASE + 0x38, val); return 1; /* OE_SET   */
        case 0x40: gpio_write32(SIO_BASE + 0x40, val); return 1; /* OE_CLR   */
        case 0x48: gpio_write32(SIO_BASE + 0x48, val); return 1; /* OE_XOR   */
        /* HI_OE (0x34/3C/44/4C) routes through gpio_write32 like the
         * low OE aliases above: the engine's HI path records edges
         * in the hi ring (incl. the kind=1 OE-release restore edge
         * DHT/1-Wire timing consumes on GP32-47) and latches IRQ
         * bits. Previously this wrote only the RV-local shadow, so
         * an RV32 guest's GP40 OE release produced no edge at all.
         * The shadow is re-synced from gpio_state for readback. */
        case 0x34: gpio_write32(SIO_BASE + 0x34, val);
                   bus->gpio_hi_oe = gpio_state.gpio_oe_hi & 0xFFFFu; return 1;
        case 0x3C: gpio_write32(SIO_BASE + 0x3C, val);
                   bus->gpio_hi_oe = gpio_state.gpio_oe_hi & 0xFFFFu; return 1;
        case 0x44: gpio_write32(SIO_BASE + 0x44, val);
                   bus->gpio_hi_oe = gpio_state.gpio_oe_hi & 0xFFFFu; return 1;
        case 0x4C: gpio_write32(SIO_BASE + 0x4C, val);
                   bus->gpio_hi_oe = gpio_state.gpio_oe_hi & 0xFFFFu; return 1;
        default: break;
        }
    }

    switch (offset) {
    /* GPIO high (pins 32-47), RP2040 map only */
    case 0x30: if (!membus_rp2350_mode) { bus->gpio_hi_out = val & 0xFFFF; return 1; } break;
    case 0x34: if (!membus_rp2350_mode) { bus->gpio_hi_out |= (val & 0xFFFF); return 1; } break;
    case 0x38: if (!membus_rp2350_mode) { bus->gpio_hi_out &= ~(val & 0xFFFF); return 1; } break;
    case 0x3C: if (!membus_rp2350_mode) { bus->gpio_hi_out ^= (val & 0xFFFF); return 1; } break;
    case 0x40: if (!membus_rp2350_mode) { bus->gpio_hi_oe = val & 0xFFFF; return 1; } break;
    case 0x44: if (!membus_rp2350_mode) { bus->gpio_hi_oe |= (val & 0xFFFF); return 1; } break;
    case 0x48: if (!membus_rp2350_mode) { bus->gpio_hi_oe &= ~(val & 0xFFFF); return 1; } break;
    case 0x4C: if (!membus_rp2350_mode) { bus->gpio_hi_oe ^= (val & 0xFFFF); return 1; } break;

    /* Hart 1 launch mailbox */
    case RV_SIO_HART1_BOOT_ENTRY: bus->hart1_entry = val; return 1;
    case RV_SIO_HART1_BOOT_SP:    bus->hart1_sp = val; return 1;
    case RV_SIO_HART1_BOOT_ARG:   bus->hart1_arg = val; return 1;
    case RV_SIO_HART1_BOOT_LAUNCH:
        if (val & 1) {
            bus->hart1_launch_pending = 1;
            fprintf(stderr, "[RV-SIO] Hart 1 launch: entry=0x%08X SP=0x%08X arg=0x%08X\n",
                    bus->hart1_entry, bus->hart1_sp, bus->hart1_arg);
        }
        return 1;

    /* SIO machine timer registers (see rv_sio_read). */
    case 0x1A4: bus->mtime_ctrl = val & 0xFu; return 1;
    case 0x1B0:
        bus->clint.mtime = (bus->clint.mtime & 0xFFFFFFFF00000000ULL) | val;
        return 1;
    case 0x1B4:
        bus->clint.mtime = (bus->clint.mtime & 0xFFFFFFFFULL) | ((uint64_t)val << 32);
        return 1;
    case 0x1B8:
        bus->clint.mtimecmp[bus->current_hart & 1] =
            (bus->clint.mtimecmp[bus->current_hart & 1] & 0xFFFFFFFF00000000ULL) | val;
        return 1;
    case 0x1BC:
        bus->clint.mtimecmp[bus->current_hart & 1] =
            (bus->clint.mtimecmp[bus->current_hart & 1] & 0xFFFFFFFFULL) | ((uint64_t)val << 32);
        return 1;

    /* RISCV_SOFTIRQ (0x1A0): write 1 to SET bits to assert a hart's
     * MSIP, CLR bits to deassert; set wins if both in one write. */
    case 0x1A0:
        if (val & (1u << 8)) bus->clint.msip[0] = 0;
        if (val & (1u << 9)) bus->clint.msip[1] = 0;
        if (val & (1u << 0)) bus->clint.msip[0] = 1;
        if (val & (1u << 1)) bus->clint.msip[1] = 1;
        return 1;

    default: break;
    }
    return 0;  /* Not handled — fall through to RP2040 SIO */
}

/* ========================================================================
 * 32-bit Access
 * ======================================================================== */

/* M7: any XIP alias in [FLASH_BASE, XIP_SRAM_BASE) reads the same flash;
 * addresses past the mounted size mirror (hardware repeats the image). */
static int rv_xip_offset(rv_membus_state_t *bus, uint32_t addr, uint32_t *off) {
    if (addr < RP2350_FLASH_BASE || addr >= RP2350_XIP_SRAM_BASE ||
        bus->flash_size == 0)
        return 0;
    uint32_t o = addr - RP2350_FLASH_BASE;
    if (o >= bus->flash_size)
        o %= bus->flash_size;
    *off = o;
    return 1;
}

/* Shared-bus SIO accesses key per-core state (FIFO ends, CPUID,
 * interpolators, divider) off the ARM active-core global. Translate
 * the RV current hart around those accesses; RV harts previously all
 * aliased core 0 there (hart1 FIFO reads popped core0's queue, hart1
 * FIFO writes landed in core1's queue, hart1 interp state was core0's). */
/* Personality pinning for the shared bridge: the SIO bank follows
 * the executing RV privilege per datasheet SS3.1.1 ("accesses from
 * ... RISC-V Machine mode will access the Secure SIO bank, and
 * accesses from ... RISC-V User mode will access the Non-secure
 * SIO bank"): duplicated hardware (mailbox FIFOs, doorbells,
 * spinlocks, IRQ lines) and the PERI_NONSEC-attached INTERP/TMDS
 * then follow the shared ARM model's bank logic. The hart-launch
 * mailbox range is NEVER forwarded to the ARM bus in either
 * privilege — its storage is keyed to this rv_membus_state_t, so
 * RV mailbox writes cannot clobber ARM TMDS_CTRL (and vice versa:
 * ARM-path TMDS writes land in membus.c statics, unreachable from
 * here). GPIO registers are shared (not banked, SS3.1.1) and are
 * handled by the local paths / shared NS filtering as before. */
#ifndef RV_SIO_NONSEC_BASE
#define RV_SIO_NONSEC_BASE 0xD0020000u
#endif
static int rv_sio_bank_ns(rv_membus_state_t *bus) {
    /* Machine (3) -> Secure bank (0); User (0; Hazard3 has no S
     * mode on RP2350) -> Non-secure bank (1). */
    return bus->current_privilege == 3 ? 0 : 1;
}
static uint32_t rv_sio_shared_read32(rv_membus_state_t *bus, uint32_t addr) {
    uint32_t off = addr - RP2350_SIO_BASE;
    if (addr < RV_SIO_NONSEC_BASE &&
        off >= RV_SIO_HART1_BOOT_ENTRY && off <= RV_SIO_HART1_BOOT_LAUNCH)
        return rv_sio_read(bus, off);
    int saved = get_active_core();
    int saved_bank = sio_bank_override;
    set_active_core(bus->current_hart & 1);
    sio_set_bank_override(rv_sio_bank_ns(bus));
    uint32_t v = mem_read32(addr);
    sio_set_bank_override(saved_bank);
    set_active_core(saved);
    return v;
}

static void rv_sio_shared_write32(rv_membus_state_t *bus, uint32_t addr,
                                  uint32_t val) {
    uint32_t off = addr - RP2350_SIO_BASE;
    if (addr < RV_SIO_NONSEC_BASE &&
        off >= RV_SIO_HART1_BOOT_ENTRY && off <= RV_SIO_HART1_BOOT_LAUNCH) {
        rv_sio_write(bus, off, val);
        return;
    }
    int saved = get_active_core();
    int saved_bank = sio_bank_override;
    set_active_core(bus->current_hart & 1);
    sio_set_bank_override(rv_sio_bank_ns(bus));
    mem_write32(addr, val);
    sio_set_bank_override(saved_bank);
    set_active_core(saved);
}

/* Bridge core-local SIO IRQs to this hart's CLINT external lines:
 * 25 (SIO_IRQ_FIFO) while the hart's RX FIFO is non-empty, 26
 * (SIO_IRQ_BELL) while any doorbell bit is asserted on this hart.
 * Polling guests observe the same state via FIFO_ST/DOORBELL_IN;
 * this only drives interrupt delivery (level-style re-assertion on
 * every SIO access by this hart). */
static void rv_sio_sync_irqs(rv_membus_state_t *bus) {
    int h = bus->current_hart & 1;
    if (fifo_is_empty(h))
        rv_clint_clear_ext_pending(&bus->clint, 25);
    else
        rv_clint_set_ext_pending(&bus->clint, 25);
    if (sio_doorbell_state(h))
        rv_clint_set_ext_pending(&bus->clint, 26);
    else
        rv_clint_clear_ext_pending(&bus->clint, 26);
}

/* ACCESSCTRL gate for RV harts (see rp2350_periph_accessctrl_blocked
 * in rp2350_periph.c): privilege-aware per datasheet SS10.6.2
 * (Machine = SP level, User = NSU level). Defaults are open (0xFF),
 * so unprogrammed RV firmware/tests are unchanged. Checked before
 * every fast path (SRAM/ROM/flash/peripherals) on all widths; the
 * ACCESSCTRL window itself has no endpoint and stays programmable.
 * Instruction fetch shares these helpers, so fetch from a denied
 * endpoint reads back 0 (documented simplification — no load-fault
 * injection on the RV bus). */
static int rv_ac_blocked(rv_membus_state_t *bus, uint32_t addr) {
    return rp2350_periph_accessctrl_blocked(&bus->periph, addr,
                                            bus->current_hart,
                                            bus->current_privilege);
}

uint32_t rv_mem_read32(rv_membus_state_t *bus, uint32_t addr) {
    uint32_t val;

    if (rv_ac_blocked(bus, addr)) return 0;

    /* SRAM: 0x20000000 - 0x20082000 (520KB) */
    if (addr >= RP2350_SRAM_BASE && addr < RP2350_SRAM_END) {
        memcpy(&val, &bus->sram[addr - RP2350_SRAM_BASE], 4);
        return val;
    }

    /* SRAM alias: 0x21000000 */
    if (addr >= RP2350_SRAM_ALIAS_BASE && addr < RP2350_SRAM_ALIAS_BASE + RV_SRAM_SIZE) {
        memcpy(&val, &bus->sram[addr - RP2350_SRAM_ALIAS_BASE], 4);
        return val;
    }

    /* ROM: 0x00000000 - 0x00007FFF (32KB) */
    if (addr < bus->rom_size) {
        memcpy(&val, &bus->rom[addr], 4);
        return val;
    }

    /* PSRAM XIP window (0x11000000+, QMI CS1) when configured */
    if (qdev_psram_size() && addr >= QDEV_PSRAM_XIP_BASE &&
        addr < QDEV_PSRAM_XIP_BASE + QDEV_PSRAM_XIP_MAX) {
        uint32_t v = 0;
        if (qdev_psram_contains(addr))
            memcpy(&v, qdev_psram_data() + (addr - QDEV_PSRAM_XIP_BASE), 4);
        return v;
    }

    /* Flash: 0x10000000+ (all XIP aliases, M7) */
    {
        uint32_t off;
        if (rv_xip_offset(bus, addr, &off)) {
            memcpy(&val, &bus->flash[off], 4);
            return val;
        }
    }

    /* Hot peripheral fast paths (kernel poll loops hit these constantly;
     * hoisted above the long routing chain). TIMER1 has its own handler;
     * TIMER0/UART route to the same shared-bus targets the translation
     * below reaches. */
    if ((addr & ~0x3FFFu) == RP2350_TIMER1_BASE)
        return rp2350_periph_read32(&bus->periph, addr);
    if ((addr & ~0x3FFFu) == RP2350_TIMER0_BASE)
        return timer_read32(RV_SHARED_RP2040_TIMER0_BASE | (addr & 0xFFFu));
    if ((addr & ~0x3FFFu) == RP2350_UART0_BASE)
        return uart_read32(0, addr & 0xFFFu);
    if ((addr & ~0x3FFFu) == RP2350_UART1_BASE)
        return uart_read32(1, addr & 0xFFFu);

    /* CLINT registers (in SIO space) */
    if (rv_clint_match(addr))
        return rv_clint_read(&bus->clint, addr - RV_CLINT_BASE);

    /* PSM (0x40018000, 16KB with aliases): route straight to the shared
     * PSM logic. Must NOT use the shared-bus translation: RP2040 PSM
     * (0x40010000) collides with RP2350 CLOCKS on the ARM bus, so the
     * translated FRCE writes land in the clocks domain and core1 reset
     * never fires (RV littleOS hung in multicore_reset_core1's pop). */
    if ((addr & ~0x3FFFu) == RP2350_PSM_BASE)
        return psm_read(addr);

    /* Shadowed-translation bypasses: these RP2350 blocks translate to
     * RP2040 targets that alias DIFFERENT RP2350 natives, which the
     * shared bus (in RP2350 mode) claims first:
     *   IO_QSPI  -> 0x40018000 (= RP2350 PSM, clocks handler wins)
     *   PADS_QSPI-> 0x40020000 (= RP2350 RESETS, clocks handler wins)
     *   I2C1     -> 0x40048000 (= RP2350 XOSC, clocks handler wins)
     *   PWM      -> 0x40050000 (= RP2350 PLL_SYS, clocks handler wins)
     *   WATCHDOG -> 0x40058000 (= RP2350 PLL_USB, clocks handler wins)
     * Route straight to the RP2040-semantics handlers (PSM pattern). */
    if ((addr & ~0x3FFFu) == RP2350_IO_QSPI_BASE)
        return io_qspi_read(addr & 0xFFFu);
    if ((addr & ~0x3FFFu) == RP2350_PADS_QSPI_BASE)
        return pads_qspi_read(addr & 0xFFFu);
    if ((addr & ~0x3FFFu) == RP2350_I2C1_BASE)
        return i2c_read32(1, addr & 0xFFFu);
    if ((addr & ~0x3FFFu) == RP2350_PWM_BASE)
        return pwm_read32(addr & 0xFFFu);
    if ((addr & ~0x3FFFu) == RP2350_WATCHDOG_BASE)
        return watchdog_read(RV_SHARED_RP2040_WATCHDOG_BASE | (addr & 0xFFFu));

    /* USB controller (DPRAM 0x50100000 + REGS 0x50110000): route
     * explicitly to the shared model, mirroring the ARM membus
     * dispatch (membus.c usb_match/usb_read32). The generic
     * fallthrough below also reached it (rv_translate_shared_addr is
     * identity here), but that made RV USB host enumeration depend
     * on ARM dispatch order and gave no place to bridge IRQs.
     * All USB buffers live in usb_state.dpram[] (emulator-owned);
     * there is no guest-memory DMA in usb.c/usbdev.c to translate. */
    if (usb_match(addr))
        return usb_read32(addr);

    /* RP2350-specific peripherals */
    if (rp2350_periph_match(addr))
        return rp2350_periph_read32(&bus->periph, addr);

    /* Clock-domain peripherals (RP2350 natives: RESETS/CLOCKS/XOSC/
     * PLL_SYS/PLL_USB/WATCHDOG/PSM/ROSC): route to the shared clocks
     * logic, NOT through rv_translate_shared_addr (which maps e.g.
     * RP2350 PLL_SYS 0x40050000 to RP2040 PWM 0x40050000 — the PWM
     * handler wins on the shared bus and PLL CS/STATUS spins never
     * complete, hanging RV32 wifi_join in pll_init). Mirrors the
     * write-path bypass below. */
    if (membus_rp2350_mode) {
        uint32_t cbase = addr & ~0x3FFFu;
        if (cbase == RP2350_RESETS_BASE || cbase == RP2350_CLOCKS_BASE ||
            cbase == RP2350_XOSC_BASE || cbase == RP2350_PLL_SYS_BASE ||
            cbase == RP2350_PLL_USB_BASE || cbase == RP2350_WATCHDOG_BASE ||
            cbase == RP2350_PSM_BASE || cbase == RP2350_ROSC_BASE) {
            return clocks_read32(addr);
        }
    }

    /* SPI0/SPI1: route DIRECT to the shared PL022 (spi_match is
     * RP2350-aware via membus_rp2350_mode, which main.c sets for RV32).
     * The generic shared-bus translation maps RP2350 SPI0 0x40080000 to
     * RP2040 SPI0 0x4003C000 — same device, but bypassing keeps this on
     * the proven path even if the translation table drifts. */
    {
        extern int spi_match(uint32_t addr);
        extern uint32_t spi_read32(int spi_num, uint32_t offset);
        int spi_num = spi_match(addr);
        if (spi_num >= 0)
            return spi_read32(spi_num, addr & 0xFFFu);
    }

    /* SIO NS mirror window (0xD0020000, SS3.1.1): Machine-mode
     * (Secure) accesses reach the NS bank via the shared model;
     * User-mode (Non-secure) mirror accesses bus-fault (read 0). */
    if (addr >= RV_SIO_NONSEC_BASE && addr < RV_SIO_NONSEC_BASE + 0x200) {
        if (bus->current_privilege != 3) return 0;
        { uint32_t v = rv_sio_shared_read32(bus, addr);
          rv_sio_sync_irqs(bus);
          return v; }
    }

    /* SIO: handle RP2350-specific registers, fall through for standard */
    if (addr >= RP2350_SIO_BASE && addr < RP2350_SIO_BASE + 0x200) {
        uint32_t offset = addr - RP2350_SIO_BASE;
        uint32_t sio_val = rv_sio_read(bus, offset);
        /* If CPUID or GPIO_HI or hart launch, return directly.
         * MTIME/MTIMECMP/MTIME_CTRL/RISCV_SOFTIRQ (0x1A0-0x1BC) are
         * Secure-SIO-only (SS3.1.1: MTIME "present only in the
         * Secure SIO"; MTIME_CTRL register description: accessible
         * only to RISC-V Machine mode) — in User mode they fall
         * through to the shared NS bank, which has no such regs. */
        if (offset == RV_SIO_CPUID ||
            (bus->current_privilege == 3 && offset >= 0x1A0 && offset <= 0x1BC) || offset == 0x30 ||
            offset == 0x38 || offset == 0x40 ||
            (membus_rp2350_mode && (offset == 0x14 || offset == 0x34 || offset == 0x48)) ||
            (offset >= RV_SIO_HART1_BOOT_ENTRY && offset <= RV_SIO_HART1_BOOT_LAUNCH))
            return sio_val;
        /* Standard SIO (FIFO/interp/spinlock/doorbell) lives in the
         * shared model; run it as the current hart. (The synthetic
         * CLINT window moved to SIO+0x1000, so spinlocks 0-31 are
         * reachable here; real timers are the MTIME regs above.) */
        { uint32_t v = rv_sio_shared_read32(bus, addr);
          rv_sio_sync_irqs(bus);
          return v; }
    }

    /* Fall through to shared RP2040 peripheral bus */
    return mem_read32(rv_translate_shared_addr(addr));
}

void rv_mem_write32(rv_membus_state_t *bus, uint32_t addr, uint32_t val) {
    if (rv_ac_blocked(bus, addr)) return;
    /* SRAM */
    if (addr >= RP2350_SRAM_BASE && addr < RP2350_SRAM_END) {
        memcpy(&bus->sram[addr - RP2350_SRAM_BASE], &val, 4);
        return;
    }
    if (addr >= RP2350_SRAM_ALIAS_BASE && addr < RP2350_SRAM_ALIAS_BASE + RV_SRAM_SIZE) {
        memcpy(&bus->sram[addr - RP2350_SRAM_ALIAS_BASE], &val, 4);
        return;
    }

    /* PSRAM XIP window: writes gated by XIP_CTRL.WRITABLE_M1 */
    if (qdev_psram_size() && addr >= QDEV_PSRAM_XIP_BASE &&
        addr < QDEV_PSRAM_XIP_BASE + QDEV_PSRAM_XIP_MAX) {
        if (qdev_writable_m1() && qdev_psram_contains(addr)) {
            uint32_t off = addr - QDEV_PSRAM_XIP_BASE;
            uint32_t n = 4;
            if (off + n > qdev_psram_size()) n = qdev_psram_size() - off;
            memcpy(qdev_psram_data() + off, &val, n);
        }
        return;
    }

    /* ROM and flash are read-only (flash: whole XIP window, M7) */
    if (addr < bus->rom_size) return;
    if (addr >= RP2350_FLASH_BASE && addr < RP2350_XIP_SRAM_BASE) return;

    /* CLINT */
    if (rv_clint_match(addr)) {
        rv_clint_write(&bus->clint, addr - RV_CLINT_BASE, val);
        return;
    }

    /* Hot peripheral fast paths (write twins of the read hoists).
     * Atomic aliases: TIMER0/UART shared-bus handlers own alias
     * handling via their base addresses; pass the translated base
     * address through unchanged. */
    if ((addr & ~0x3FFFu) == RP2350_TIMER1_BASE) {
        rp2350_periph_write32(&bus->periph, addr, val);
        return;
    }
    if ((addr & ~0x3FFFu) == RP2350_TIMER0_BASE) {
        timer_write32(RV_SHARED_RP2040_TIMER0_BASE | (addr & 0xFFFu), val);
        return;
    }
    if ((addr & ~0x3FFFu) == RP2350_UART0_BASE) {
        uart_write32(0, addr & 0xFFFu, val);
        return;
    }
    if ((addr & ~0x3FFFu) == RP2350_UART1_BASE) {
        uart_write32(1, addr & 0xFFFu, val);
        return;
    }

    /* PSM: direct to shared logic (see read path for why translation
     * cannot be used here). */
    if ((addr & ~0x3FFFu) == RP2350_PSM_BASE) {
        psm_write(addr, val, (addr >> 12) & 3);
        return;
    }

    /* Shadowed-translation bypasses (see read path). Atomic aliases
     * (+0x1000 XOR/+0x2000 SET/+0x3000 CLR) mirror the shared bus. */
    if ((addr & ~0x3FFFu) == RP2350_IO_QSPI_BASE) {
        uint32_t alias = addr & 0x3000u, off = addr & 0xFFFu;
        if (alias == 0x0000) io_qspi_write(off, val);
        else if (alias == 0x2000) io_qspi_write(off, io_qspi_read(off) | val);
        else if (alias == 0x3000) io_qspi_write(off, io_qspi_read(off) & ~val);
        else io_qspi_write(off, io_qspi_read(off) ^ val);
        return;
    }
    if ((addr & ~0x3FFFu) == RP2350_PADS_QSPI_BASE) {
        uint32_t alias = addr & 0x3000u, off = addr & 0xFFFu;
        if (alias == 0x0000) pads_qspi_write(off, val);
        else if (alias == 0x2000) pads_qspi_write(off, pads_qspi_read(off) | val);
        else if (alias == 0x3000) pads_qspi_write(off, pads_qspi_read(off) & ~val);
        else pads_qspi_write(off, pads_qspi_read(off) ^ val);
        return;
    }
    if ((addr & ~0x3FFFu) == RP2350_I2C1_BASE) {
        uint32_t alias = addr & 0x3000u, off = addr & 0xFFFu;
        if (alias == 0x0000) i2c_write32(1, off, val);
        else if (alias == 0x2000) i2c_write32(1, off, i2c_read32(1, off) | val);
        else if (alias == 0x3000) i2c_write32(1, off, i2c_read32(1, off) & ~val);
        else i2c_write32(1, off, i2c_read32(1, off) ^ val);
        return;
    }
    if ((addr & ~0x3FFFu) == RP2350_PWM_BASE) {
        uint32_t alias = addr & 0x3000u, off = addr & 0xFFFu;
        if (alias == 0x0000) pwm_write32(off, val);
        else if (alias == 0x2000) pwm_write32(off, pwm_read32(off) | val);
        else if (alias == 0x3000) pwm_write32(off, pwm_read32(off) & ~val);
        else pwm_write32(off, pwm_read32(off) ^ val);
        return;
    }
    if ((addr & ~0x3FFFu) == RP2350_WATCHDOG_BASE) {
        watchdog_write(RV_SHARED_RP2040_WATCHDOG_BASE | (addr & 0xFFFu),
                       val, (addr >> 12) & 3);
        return;
    }

    /* USB controller (see read path): explicit route + IRQ bridge so
     * INTE writes take effect at the CLINT immediately; usb_step()
     * in the RV loops re-bridges every iteration regardless. */
    if (usb_match(addr)) {
        usb_write32(addr, val);
        rv_usb_irq_bridge(bus);
        return;
    }

    /* RP2350-specific peripherals */
    if (rp2350_periph_match(addr)) {
        rp2350_periph_write32(&bus->periph, addr, val);
        return;
    }

    /* Clock-domain peripherals (RP2350 natives: RESETS/CLOCKS/XOSC/
     * PLL_SYS/PLL_USB/WATCHDOG/PSM/ROSC): route to the shared clocks
     * logic, NOT through rv_translate_shared_addr (which maps e.g.
     * RP2350 PLL_SYS 0x40050000 to RP2040 PWM 0x40050000 — the PWM
     * handler wins on the shared bus and PLL CS/STATUS spins never
     * complete, hanging RV32 wifi_join in pll_init). Same shadow
     * pattern as IO_QSPI/PADS_QSPI/I2C1/PWM/WATCHDOG on the read
     * path. Atomic aliases mirror the shared bus. */
    if (membus_rp2350_mode) {
        uint32_t cbase = addr & ~0x3FFFu;
        if (cbase == RP2350_RESETS_BASE || cbase == RP2350_CLOCKS_BASE ||
            cbase == RP2350_XOSC_BASE || cbase == RP2350_PLL_SYS_BASE ||
            cbase == RP2350_PLL_USB_BASE || cbase == RP2350_WATCHDOG_BASE ||
            cbase == RP2350_PSM_BASE || cbase == RP2350_ROSC_BASE) {
            uint32_t alias = addr & 0x3000u;
            uint32_t base = addr & ~0x3000u;
            if (alias == 0x0000) { clocks_write32(addr, val); return; }
            /* Read-modify-write via shared bus for SET/CLR/XOR. */
            uint32_t cur = mem_read32(base);
            if (alias == 0x2000) clocks_write32(base, cur | val);
            else if (alias == 0x3000) clocks_write32(base, cur & ~val);
            else clocks_write32(base, cur ^ val);
            return;
        }
    }

    /* SPI0/SPI1: route DIRECT to the shared PL022 (see read path). */
    {
        extern int spi_match(uint32_t addr);
        extern void spi_write32(int spi_num, uint32_t offset, uint32_t val);
        int spi_num = spi_match(addr);
        if (spi_num >= 0) {
            spi_write32(spi_num, addr & 0xFFFu, val);
            return;
        }
    }

    /* SIO NS mirror window (SS3.1.1): Machine-mode writes reach
     * the NS bank; User-mode mirror writes bus-fault (dropped). */
    if (addr >= RV_SIO_NONSEC_BASE && addr < RV_SIO_NONSEC_BASE + 0x200) {
        if (bus->current_privilege == 3) {
            rv_sio_shared_write32(bus, addr, val);
            rv_sio_sync_irqs(bus);
        }
        return;
    }

    /* SIO: try RP2350-specific first */
    if (addr >= RP2350_SIO_BASE && addr < RP2350_SIO_BASE + 0x200) {
        uint32_t offset = addr - RP2350_SIO_BASE;
        if (rv_sio_write(bus, offset, val)) {
            /* CSn/RSTn watch: the RV32 eth guest bit-bangs these via
             * OUT_SET/OUT_CLR exactly like the ARM guests, but through
             * this RV32 SIO path — report to the board watch directly
             * (shared gpio_write32 never sees these writes). OE_SET
             * also matters: without OE the effective-pin level never
             * moves and CS stays idle-high forever. CS additionally
             * reaches the PL022 device callback (the board's SPI frame
             * state machine has no GPIO line of its own). */
            /* RP2350 SIO map: OUT_SET=0x18, OUT_CLR=0x20, OE_SET=0x38. */
            if ((offset == 0x18 || offset == 0x20 || offset == 0x38) &&
                w5500_board_enabled()) {
                uint32_t eff = gpio_effective_pins();
                uint32_t cs = (eff >> 17) & 1u;
                w5500_board_gpio_write(17, cs);
                w5500_board_gpio_write(20, (eff >> 20) & 1u);
                spi_device_cs(0, cs ? 0 : 1);
            }
            if ((offset == 0x18 || offset == 0x20 || offset == 0x38) &&
                w6300_board_enabled()) {
                uint32_t eff = gpio_effective_pins();
                uint32_t cs = (eff >> 16) & 1u;
                w6300_board_gpio_write(16, cs);
                w6300_board_gpio_write(22, (eff >> 22) & 1u);
                spi_device_cs(0, cs ? 0 : 1);
            }
            return;
        }
        /* Fall through to RP2040 SIO (gpio_write32 carries the
         * pico-eth CSn/RSTn watch + OE-gated effective-pin model;
         * rv_sio_write only handles HART1/HI regs). */
    }

    /* Fall through to shared peripheral bus.
     * SIO aliases to the RP2040 SIO base 1:1 (same 0xD0000000 map). */
    if (addr >= RP2350_SIO_BASE && addr < RP2350_SIO_BASE + 0x200) {
        uint32_t offset = addr - RP2350_SIO_BASE;
        rv_sio_shared_write32(bus, addr, val);
        rv_sio_sync_irqs(bus);
        /* HI_OUT writes reach gpio_write32 via the shared path;
         * keep the RV-local shadow (HI_OUT/HI_OE readbacks) in
         * sync with the engine state. */
        if (membus_rp2350_mode) {
            bus->gpio_hi_out = gpio_state.gpio_out_hi & 0xFFFFu;
            bus->gpio_hi_oe = gpio_state.gpio_oe_hi & 0xFFFFu;
        }
        /* Same CSn/RSTn watch for the shared-path SIO writes. */
        /* RP2350 SIO map: OUT_SET=0x18, OUT_CLR=0x20, OE_SET=0x38. */
        if ((offset == 0x18 || offset == 0x20 || offset == 0x38) &&
            w5500_board_enabled()) {
            uint32_t eff = gpio_effective_pins();
            uint32_t cs = (eff >> 17) & 1u;
            w5500_board_gpio_write(17, cs);
            w5500_board_gpio_write(20, (eff >> 20) & 1u);
            spi_device_cs(0, cs ? 0 : 1);
        }
        if ((offset == 0x18 || offset == 0x20 || offset == 0x38) &&
            w6300_board_enabled()) {
            uint32_t eff = gpio_effective_pins();
            uint32_t cs = (eff >> 16) & 1u;
            w6300_board_gpio_write(16, cs);
            w6300_board_gpio_write(22, (eff >> 22) & 1u);
            spi_device_cs(0, cs ? 0 : 1);
        }
    } else
        mem_write32(rv_translate_shared_addr(addr), val);
}

/* ========================================================================
 * 16-bit Access
 * ======================================================================== */

uint16_t rv_mem_read16(rv_membus_state_t *bus, uint32_t addr) {
    uint16_t val;
    if (rv_ac_blocked(bus, addr)) return 0;
    if (addr >= RP2350_SRAM_BASE && addr < RP2350_SRAM_END) {
        memcpy(&val, &bus->sram[addr - RP2350_SRAM_BASE], 2);
        return val;
    }
    if (addr >= RP2350_SRAM_ALIAS_BASE && addr < RP2350_SRAM_ALIAS_BASE + RV_SRAM_SIZE) {
        memcpy(&val, &bus->sram[addr - RP2350_SRAM_ALIAS_BASE], 2);
        return val;
    }
    if (addr < bus->rom_size) {
        memcpy(&val, &bus->rom[addr], 2);
        return val;
    }
    {
        uint32_t off;
        if (rv_xip_offset(bus, addr, &off)) {
            memcpy(&val, &bus->flash[off], 2);
            return val;
        }
    }
    /* M6: 16-bit CLINT/SIO access composes via the 32-bit path so halfword
     * firmware accesses see the same registers as word accesses. */
    if (rv_clint_match(addr & ~3u) ||
        (addr >= RP2350_SIO_BASE && addr < RP2350_SIO_BASE + 0x200) ||
        (addr >= RV_SIO_NONSEC_BASE && addr < RV_SIO_NONSEC_BASE + 0x200)) {
        uint32_t w = rv_mem_read32(bus, addr & ~3u);
        return (uint16_t)((w >> ((addr & 2) * 8)) & 0xFFFF);
    }
    /* USB DPRAM/register halfwords (TinyUSB buf_ctrl is 16-bit):
     * compose via the 32-bit USB model, mirroring ARM mem_read16. */
    if (usb_match(addr)) {
        uint32_t w = usb_read32(addr & ~3u);
        return (uint16_t)((w >> ((addr & 2) * 8)) & 0xFFFF);
    }
    return mem_read16(rv_translate_shared_addr(addr));
}

void rv_mem_write16(rv_membus_state_t *bus, uint32_t addr, uint16_t val) {
    if (rv_ac_blocked(bus, addr)) return;
    if (addr >= RP2350_SRAM_BASE && addr < RP2350_SRAM_END) {
        memcpy(&bus->sram[addr - RP2350_SRAM_BASE], &val, 2);
        return;
    }
    if (addr >= RP2350_SRAM_ALIAS_BASE && addr < RP2350_SRAM_ALIAS_BASE + RV_SRAM_SIZE) {
        memcpy(&bus->sram[addr - RP2350_SRAM_ALIAS_BASE], &val, 2);
        return;
    }
    if (addr < bus->rom_size) return;
    if (addr >= RP2350_FLASH_BASE && addr < RP2350_XIP_SRAM_BASE) return;
    /* M6: 16-bit CLINT/SIO stores are read-modify-write through the 32-bit
     * path (same rule as the ARM H7 subword fix). */
    if (rv_clint_match(addr & ~3u) ||
        (addr >= RP2350_SIO_BASE && addr < RP2350_SIO_BASE + 0x200) ||
        (addr >= RV_SIO_NONSEC_BASE && addr < RV_SIO_NONSEC_BASE + 0x200)) {
        uint32_t base = addr & ~3u;
        uint32_t shift = (addr & 2) * 8;
        uint32_t w = rv_mem_read32(bus, base);
        w = (w & ~(0xFFFFu << shift)) | ((uint32_t)val << shift);
        rv_mem_write32(bus, base, w);
        return;
    }
    /* USB halfword write: RMW compose via usb_read32/usb_write32,
     * mirroring ARM mem_write16 (W1C regs keep ARM-path semantics:
     * usb_write32 clears sie/buff status by the composed value). */
    if (usb_match(addr)) {
        uint32_t base = addr & ~3u;
        uint32_t shift = (addr & 2) * 8;
        uint32_t w = usb_read32(base);
        w = (w & ~(0xFFFFu << shift)) | ((uint32_t)val << shift);
        usb_write32(base, w);
        rv_usb_irq_bridge(bus);
        return;
    }
    mem_write16(rv_translate_shared_addr(addr), val);
}

/* ========================================================================
 * 8-bit Access
 * ======================================================================== */

uint8_t rv_mem_read8(rv_membus_state_t *bus, uint32_t addr) {
    if (rv_ac_blocked(bus, addr)) return 0;
    if (addr >= RP2350_SRAM_BASE && addr < RP2350_SRAM_END)
        return bus->sram[addr - RP2350_SRAM_BASE];
    if (addr >= RP2350_SRAM_ALIAS_BASE && addr < RP2350_SRAM_ALIAS_BASE + RV_SRAM_SIZE)
        return bus->sram[addr - RP2350_SRAM_ALIAS_BASE];
    if (addr < bus->rom_size)
        return bus->rom[addr];
    {
        uint32_t off;
        if (rv_xip_offset(bus, addr, &off))
            return bus->flash[off];
    }
    /* RP2350 peripherals byte access */
    if (rp2350_periph_match(addr))
        return rp2350_periph_read8(&bus->periph, addr);
    /* M6: byte CLINT/SIO access composes via the 32-bit path. */
    if (rv_clint_match(addr & ~3u) ||
        (addr >= RP2350_SIO_BASE && addr < RP2350_SIO_BASE + 0x200) ||
        (addr >= RV_SIO_NONSEC_BASE && addr < RV_SIO_NONSEC_BASE + 0x200)) {
        uint32_t w = rv_mem_read32(bus, addr & ~3u);
        return (uint8_t)((w >> ((addr & 3) * 8)) & 0xFF);
    }
    if (usb_match(addr)) {
        uint32_t w = usb_read32(addr & ~3u);
        return (uint8_t)((w >> ((addr & 3) * 8)) & 0xFF);
    }
    return mem_read8(rv_translate_shared_addr(addr));
}

void rv_mem_write8(rv_membus_state_t *bus, uint32_t addr, uint8_t val) {
    if (rv_ac_blocked(bus, addr)) return;
    if (addr >= RP2350_SRAM_BASE && addr < RP2350_SRAM_END) {
        bus->sram[addr - RP2350_SRAM_BASE] = val;
        return;
    }
    if (addr >= RP2350_SRAM_ALIAS_BASE && addr < RP2350_SRAM_ALIAS_BASE + RV_SRAM_SIZE) {
        bus->sram[addr - RP2350_SRAM_ALIAS_BASE] = val;
        return;
    }
    if (addr < bus->rom_size) return;
    if (addr >= RP2350_FLASH_BASE && addr < RP2350_XIP_SRAM_BASE) return;
    /* RP2350 peripherals byte access */
    if (rp2350_periph_match(addr)) {
        rp2350_periph_write8(&bus->periph, addr, val);
        return;
    }
    /* M6: byte CLINT/SIO stores are read-modify-write through the 32-bit path. */
    if (rv_clint_match(addr & ~3u) ||
        (addr >= RP2350_SIO_BASE && addr < RP2350_SIO_BASE + 0x200) ||
        (addr >= RV_SIO_NONSEC_BASE && addr < RV_SIO_NONSEC_BASE + 0x200)) {
        uint32_t base = addr & ~3u;
        uint32_t shift = (addr & 3) * 8;
        uint32_t w = rv_mem_read32(bus, base);
        w = (w & ~(0xFFu << shift)) | ((uint32_t)val << shift);
        rv_mem_write32(bus, base, w);
        return;
    }
    if (usb_match(addr)) {
        uint32_t base = addr & ~3u;
        uint32_t shift = (addr & 3) * 8;
        uint32_t w = usb_read32(base);
        w = (w & ~(0xFFu << shift)) | ((uint32_t)val << shift);
        usb_write32(base, w);
        rv_usb_irq_bridge(bus);
        return;
    }
    mem_write8(rv_translate_shared_addr(addr), val);
}
