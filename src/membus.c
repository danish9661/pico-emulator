#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "emulator.h"
#include "qspidev.h"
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
#include "gdb.h"
#include "devtools.h"
#include "qspidev.h"

/* ========================================================================
 * XIP Cache Control State (0x14000000)
 *
 * Stub implementation: cache is always "ready" and "empty".
 * Real RP2040 has 16KB XIP cache that caches flash reads.
 * ======================================================================== */

#define XIP_CTRL_OFFSET    0x00  /* Cache enable (bit 3=POWER_DOWN, bit 1=ERR_BADWRITE, bit 0=EN) */
#define XIP_FLUSH_OFFSET   0x04  /* Write 1 to flush (strobe, self-clearing) */
#define XIP_STAT_OFFSET    0x08  /* bit 2=FIFO_EMPTY, bit 1=FLUSH_READY */
#define XIP_CTR_HIT_OFFSET 0x0C  /* Cache hit counter */
#define XIP_CTR_ACC_OFFSET 0x10  /* Cache access counter */
#define XIP_STREAM_ADDR    0x14  /* Stream address */
#define XIP_STREAM_CTR     0x18  /* Stream counter */
#define XIP_STREAM_FIFO    0x1C  /* Stream FIFO (read-only) */

static uint32_t xip_ctrl_reg = 0x00000003;  /* EN=1, ERR_BADWRITE=1 (RP2040 default) */

static uint32_t xip_ctr_hit = 0;
static uint32_t xip_ctr_acc = 0;
static uint32_t xip_stream_addr = 0;
static uint32_t xip_stream_ctr = 0;

/* XIP SRAM: 16KB cache memory usable as SRAM. Physically the flash
 * cache array used as RAM — SEPARATE cells from main SRAM, addressed
 * at RP2040 0x15000000 or RP2350 0x13FFC000 (pinned cache lines).
 * Loader UF2 blocks targeting either window land here. */
uint8_t xip_sram[XIP_SRAM_SIZE];
uint8_t *membus_xip_sram(void) { return xip_sram; }

/* Debug logging for unmapped peripheral accesses */
int mem_debug_unmapped = 0;  /* Set via -debug-mem flag */
/* Optional bus-fault raising on unmapped accesses (default off:
 * hardware faults, but many guests probe windows; enable with
 * -busfaults / PICOEMU_BUSFAULTS=1 for debugging). */
int mem_busfault_enable = 0;
static void mem_raise_busfault(uint32_t addr, int is_write) {
    (void)is_write;
    if (!mem_busfault_enable) return;
    {
        nvic_state_t *ns = &nvic_states[get_active_core()];
        /* BFARVALID (bit15 of BusFault substatus in CFSR[15:8]) + STKERR/PRECISERR bits */
        ns->cfsr |= (1u << 15) | (1u << 9); /* BFARVALID | PRECISERR */
        ns->mmfar = addr;                  /* shared BFAR/MMFAR slot */
        ns->shcsr |= (1u << 17);           /* BUSFAULTENA pending bit slot */
    }
    if (membus_rp2350_mode)
        nvic_raise_fault(EXC_BUSFAULT, (1u << 15) | (1u << 9));
    else
        cpu_exception_entry(EXC_HARDFAULT);
}

/* RP2350 mode: when set, SYSINFO returns RP2350 chip ID and
 * RP2350-specific peripherals are routed through rp2350_periph.
 * Set by main.c when -arch m33 or -arch rv32. */
int membus_rp2350_mode = 0;

/* Mode-aware XIP-SRAM window decode: RP2040 window in RP2040 mode,
 * RP2350 window in RP2350 mode (the other arch's window keeps its
 * flash-mirror meaning). 1 + buffer offset on hit. */
static int xip_sram_offset(uint32_t addr, uint32_t *off_out) {
    if (!membus_rp2350_mode) {
        if (addr >= XIP_SRAM_BASE && addr < XIP_SRAM_BASE + XIP_SRAM_SIZE) {
            *off_out = addr - XIP_SRAM_BASE;
            return 1;
        }
        return 0;
    }
    if (addr >= RP2350_XIP_SRAM_BASE_U &&
        addr < RP2350_XIP_SRAM_BASE_U + XIP_SRAM_SIZE) {
        *off_out = addr - RP2350_XIP_SRAM_BASE_U;
        return 1;
    }
    return 0;
}

/* TrustZone gate for guest data accesses (M33/RP2350 mode only).
 * Returns 1 when the access is suppressed (fault already raised).
 * Inert unless the executing core is Non-secure (Secure accesses are
 * never gated), and bypassed during exception entry/return stacking
 * (tz_bypass_depth) — so default Secure firmware paths are unchanged.
 * Order: SAU attribution first, then ACCESSCTRL endpoint permission;
 * both present as a SecureFault with SFSR.AUVIOL + SFAR (see the
 * assumption note in devtools.c for the ACCESSCTRL flavour). */
static int tz_gate(uint32_t addr) {
    if (!membus_rp2350_mode || tz_bypass_depth > 0) return 0;
    if (!tz_core_is_nonsecure()) return 0;
    if (tz_data_blocked(addr) || accessctrl_blocked(addr)) {
        tz_raise_secure_fault(addr, SFSR_AUVIOL);
        return 1;
    }
    return 0;
}

/* RP2350 peripheral state pointer (set by main.c for M33 mode) */
#include "rp2350_rv/rp2350_periph.h"
#include "rp2350_rv/rp2350_memmap.h"
void *membus_rp2350_periph = NULL;
uint8_t *rp2350_sram_ptr = NULL;

/* Helper to cast the void* to typed pointer */
static inline rp2350_periph_state_t *get_rp2350_periph(void) {
    return (rp2350_periph_state_t *)membus_rp2350_periph;
}

/* ========================================================================
 * SYSINFO Registers (0x40000000)
 *
 * Returns chip identification information.
 * ======================================================================== */

#define SYSINFO_BASE        0x40000000
#define SYSINFO_CHIP_ID     0x00
#define SYSINFO_PACKAGE_SEL 0x04  /* RP2350: 0=QFN80, 1=QFN60 (RP2040: PLATFORM) */
#define SYSINFO_PLATFORM    0x08  /* RP2350 platform (RP2040: at 0x04, see below) */
#define SYSINFO_GITREF      0x40  /* ROM version git hash */

/* RP2040-B2: REVISION=2, PART=0x0002, MANUFACTURER field=0x493
 * (JEDEC code 0x927 >> 1; silicon reads 0x20002927). */
#define RP2040_CHIP_ID      ((2u << 28) | (0x0002u << 12) | (0x493u << 1) | 1u)
#define RP2040_PLATFORM     0x00000002  /* ASIC=1, FPGA=0 */

/* RP2350: REVISION=2 (A2 silicon readback 0x20004927), PART=0x0004.
 * Package variant lives in PACKAGE_SEL, not CHIP_ID. */
#define RP2350_CHIP_ID_VAL  ((2u << 28) | (0x0004u << 12) | (0x493u << 1) | 1u)

int pico_chip_variant = CHIP_RP2350B;
void pico_chip_set(int variant) {
    if (variant >= CHIP_RP2040 && variant <= CHIP_RP2354B)
        pico_chip_variant = variant;
}
int pico_chip_get(void) { return pico_chip_variant; }
int pico_chip_is_a(void) {
    return pico_chip_variant == CHIP_RP2350A || pico_chip_variant == CHIP_RP2354A;
}
int pico_chip_has_flash(void) {
    return pico_chip_variant == CHIP_RP2354A || pico_chip_variant == CHIP_RP2354B;
}
int pico_chip_gpio_count(void) {
    if (!membus_rp2350_mode) return NUM_GPIO_PINS_RP2040;
    return pico_chip_is_a() ? 38 : NUM_GPIO_PINS;
}

static uint32_t sysinfo_read(uint32_t offset) {
    switch (offset) {
    case SYSINFO_CHIP_ID:
        return membus_rp2350_mode ? RP2350_CHIP_ID_VAL : RP2040_CHIP_ID;
    case SYSINFO_PACKAGE_SEL:
        /* RP2350: package select. RP2040: PLATFORM at this offset. */
        return membus_rp2350_mode ? (pico_chip_is_a() ? 1u : 0u) : RP2040_PLATFORM;
    case SYSINFO_PLATFORM:
        return 0; /* production ASIC, non-SIM (both chips) */
    case SYSINFO_GITREF:   return 0x00000001;
    default:               return 0;
    }
}

/* ========================================================================
 * BUSCTRL Registers (0x40030000)
 *
 * Bus fabric priority and performance counters.
 * Used by pico_rand for entropy seeding.
 * ======================================================================== */

#define BUSCTRL_BASE 0x40030000
/* RP2350 moved BUSCTRL to 0x40068000; 0x40030000 is IO_QSPI there
 * (routed above in RP2350 mode). */
#define BUSCTRL_BASE_RP2350 0x40068000

static uint32_t busctrl_bus_priority = 0;
static uint32_t busctrl_perfsel[4] = {0x1F, 0x1F, 0x1F, 0x1F};  /* Reset value */
static uint32_t busctrl_perfctr[4] = {0, 0, 0, 0};

static int busctrl_match(uint32_t addr) {
    uint32_t base = addr & ~0x3000;
    extern int membus_rp2350_mode;
    if (membus_rp2350_mode)
        return base >= BUSCTRL_BASE_RP2350 && base < BUSCTRL_BASE_RP2350 + 0x1000;
    return base >= BUSCTRL_BASE && base < BUSCTRL_BASE + 0x1000;
}

static uint32_t busctrl_read(uint32_t offset) {
    switch (offset) {
    case 0x00: return busctrl_bus_priority;
    case 0x04: return 0;  /* BUS_PRIORITY_ACK */
    case 0x08: return busctrl_perfctr[0];
    case 0x0C: return busctrl_perfsel[0];
    case 0x10: return busctrl_perfctr[1];
    case 0x14: return busctrl_perfsel[1];
    case 0x18: return busctrl_perfctr[2];
    case 0x1C: return busctrl_perfsel[2];
    case 0x20: return busctrl_perfctr[3];
    case 0x24: return busctrl_perfsel[3];
    default:   return 0;
    }
}

static void busctrl_write(uint32_t offset, uint32_t val) {
    switch (offset) {
    case 0x00: busctrl_bus_priority = val & 0x1111; break;
    case 0x08: busctrl_perfctr[0] = 0; break;  /* W1C: any write clears */
    case 0x0C: busctrl_perfsel[0] = val & 0x1F; break;
    case 0x10: busctrl_perfctr[1] = 0; break;
    case 0x14: busctrl_perfsel[1] = val & 0x1F; break;
    case 0x18: busctrl_perfctr[2] = 0; break;
    case 0x1C: busctrl_perfsel[2] = val & 0x1F; break;
    case 0x20: busctrl_perfctr[3] = 0; break;
    case 0x24: busctrl_perfsel[3] = val & 0x1F; break;
    default: break;
    }
}

/* ========================================================================
 * IO_QSPI Registers (0x40018000)
 *
 * Minimal stub for QSPI pad GPIO control (6 pins: SCLK, SS, SD0-SD3).
 * Each pin has STATUS (read-only) + CTRL (read/write) = 8 bytes per pin.
 * Total pin registers: 6 * 8 = 48 bytes (0x00-0x2F)
 * Plus INTR/INTE/INTF/INTS at 0x30-0x3C
 * ======================================================================== */

#define IO_QSPI_BASE        0x40018000
#define IO_QSPI_BLOCK_SIZE  0x60
/* RP2350 moved IO_QSPI to 0x40030000 (RP2040 BUSCTRL's address!);
 * without arch-aware routing, RP2350 guests hit the BUSCTRL stub
 * (all-zero) and MicroPython hangs polling QSPI SD1 STATUS. */
#define IO_QSPI_BASE_RP2350 0x40030000

/* Store CTRL registers for 6 QSPI GPIOs + interrupt registers */
static uint32_t io_qspi_ctrl[6];     /* CTRL for SCLK, SS, SD0-SD3 */
static uint32_t io_qspi_inte;
static uint32_t io_qspi_intf;

static uint32_t io_qspi_active_base(void) {
    extern int membus_rp2350_mode;
    return membus_rp2350_mode ? IO_QSPI_BASE_RP2350 : IO_QSPI_BASE;
}

static int io_qspi_match(uint32_t addr) {
    uint32_t base = addr & ~0x3000;
    uint32_t qbase = io_qspi_active_base();
    return (base >= qbase && base < qbase + IO_QSPI_BLOCK_SIZE);
}

/* IO_QSPI GPIO STATUS from pad control state. OUTTOPAD = driven output
 * level: explicit override wins, else the peripheral/SIO output, which
 * idles high on the flash bus (pulled MISO). OETOPAD likewise from
 * OEOVER (0 unless forced); INFROMPAD reads pulled-high. This is what
 * lets RP2350 flash/QMI bring-up poll QSPI SD1 STATUS instead of
 * hanging on a hard-zero stub. */
static uint32_t io_qspi_status(int pin) {
    uint32_t ctrl = (pin >= 0 && pin < 6) ? io_qspi_ctrl[pin] : 0;
    uint32_t outover = (ctrl >> 12) & 3u;
    uint32_t oeover = (ctrl >> 14) & 3u;
    uint32_t out;
    if (outover == 3) out = 1;
    else if (outover == 2) out = 0;
    else {
        out = 1;  /* peripheral/SIO output idles high */
        if (outover == 1) out ^= 1u;
    }
    uint32_t oe = (oeover == 3) ? 1u : 0u;
    uint32_t v = 0;
    if (out) v |= (1u << 9);   /* OUTTOPAD */
    if (oe) v |= (1u << 13);   /* OETOPAD */
    v |= (1u << 17);           /* INFROMPAD: pulled high */
    return v;
}

uint32_t io_qspi_read(uint32_t offset) {
    /* Pin registers: each pin has STATUS at +0, CTRL at +4, 8 bytes apart */
    if (offset < 0x30) {
        uint32_t pin = offset / 8;
        uint32_t reg = offset % 8;
        if (pin < 6) {
            if (reg == 0) return io_qspi_status((int)pin);
            if (reg == 4) return io_qspi_ctrl[pin];
        }
        return 0;
    }
    switch (offset) {
    case 0x30: return 0;              /* INTR (raw) */
    case 0x34: return io_qspi_inte;   /* INTE */
    case 0x38: return io_qspi_intf;   /* INTF */
    case 0x3C: return 0;              /* INTS */
    default:   return 0;
    }
}

void io_qspi_write(uint32_t offset, uint32_t val) {
    if (offset < 0x30) {
        uint32_t pin = offset / 8;
        uint32_t reg = offset % 8;
        if (pin < 6 && reg == 4) {
            io_qspi_ctrl[pin] = val;
        }
        return;
    }
    switch (offset) {
    case 0x34: io_qspi_inte = val; break;
    case 0x38: io_qspi_intf = val; break;
    default: break;
    }
}

/* ========================================================================
 * PADS_QSPI Registers (0x40020000 on RP2040, 0x40040000 on RP2350)
 *
 * Minimal stub for QSPI pad electrical control.
 * ======================================================================== */

#define PADS_QSPI_BASE_RP2040      0x40020000
#define PADS_QSPI_BASE_RP2350      0x40040000
#define PADS_QSPI_BLOCK_SIZE       0x20

static uint32_t pads_qspi_regs[8];  /* VOLTAGE_SELECT + 6 pads + spare */

static uint32_t pads_qspi_active_base(void) {
    return membus_rp2350_mode ? PADS_QSPI_BASE_RP2350 : PADS_QSPI_BASE_RP2040;
}

static int pads_qspi_match(uint32_t addr) {
    uint32_t base = addr & ~0x3000;
    uint32_t pbase = pads_qspi_active_base();
    return (base >= pbase && base < pbase + PADS_QSPI_BLOCK_SIZE);
}

/* PADS_BANK0 moved on RP2350 (0x40038000, 48 pins) vs RP2040
 * (0x4001C000, 30 pins). The guest's gpio_set_function writes the
 * RP2350 address; without this the write lands on the UART1 alias
 * (same 0x40038000 base) and pads stay default — CS17 OE never
 * asserts and the W5500 never sees a frame (M33 eth.begin FAIL). */
#define PADS_BANK0_BASE_RP2350  0x40038000
#define PADS_BANK0_BLOCK_RP2350 0xC0

static uint32_t pads_bank0_active_base(void) {
    return membus_rp2350_mode ? PADS_BANK0_BASE_RP2350 : PADS_BANK0_BASE;
}

static uint32_t pads_bank0_active_size(void) {
    return membus_rp2350_mode ? PADS_BANK0_BLOCK_RP2350 : 0x80;
}

/* IO_BANK0 moved on RP2350 (0x40028000, IRQ block to +0x2D8) vs RP2040
 * (0x40014000, IRQ block to +0x160). The guest's gpio_set_irq_enabled
 * writes the RP2350 base; without this the write misses gpio_bus_match
 * (window too small / wrong base), lands in the clocks stub (RP2040
 * PLL_SYS shares 0x40028000) and GPIO21 never arms — the M33 OFFER
 * IRQ never reaches the guest so DHCP stalls after DISCOVER. */
static uint32_t io_bank0_active_base(void) {
    return membus_rp2350_mode ? IO_BANK0_BASE_RP2350 : IO_BANK0_BASE;
}

static uint32_t io_bank0_active_size(void) {
    return membus_rp2350_mode ? IO_BANK0_BLOCK_RP2350 : IO_BANK0_BLOCK_RP2040;
}

static int gpio_bus_match(uint32_t addr) {
    uint32_t pbase = pads_bank0_active_base();
    uint32_t psize = pads_bank0_active_size();
    uint32_t pbase_a = addr & ~0x3000u;
    int pads_hit = (pbase_a >= pbase && pbase_a < pbase + psize);
    uint32_t iobase = io_bank0_active_base();
    uint32_t iosize = io_bank0_active_size();
    return ((addr >= iobase && addr < iobase + iosize) ||
            (addr >= iobase + REG_ALIAS_XOR_BITS && addr < iobase + REG_ALIAS_XOR_BITS + iosize) ||
            (addr >= iobase + REG_ALIAS_SET_BITS && addr < iobase + REG_ALIAS_SET_BITS + iosize) ||
            (addr >= iobase + REG_ALIAS_CLR_BITS && addr < iobase + REG_ALIAS_CLR_BITS + iosize) ||
            pads_hit ||
            /* SIO GPIO incl. atomic-alias window (gpio_* canonicalize) */
            (addr >= SIO_BASE_GPIO && addr < SIO_BASE_GPIO + 0x4000u &&
             ((addr - SIO_BASE_GPIO) & 0xFFFu) >= 0x04u &&
             ((addr - SIO_BASE_GPIO) & 0xFFFu) <= 0x4Cu));
}

uint32_t pads_qspi_read(uint32_t offset) {
    if (offset < sizeof(pads_qspi_regs)) return pads_qspi_regs[offset / 4];
    return 0;
}

void pads_qspi_write(uint32_t offset, uint32_t val) {
    if (offset < sizeof(pads_qspi_regs)) pads_qspi_regs[offset / 4] = val;
}

/* ========================================================================
 * XIP SSI State (0x18000000)
 *
 * This is a minimal emulation of the RP2040 flash serial interface. It only
 * models the register and FIFO behavior needed by Pico SDK flash_do_cmd()
 * and by boot2's XIP re-entry sequence.
 * ======================================================================== */

#define XIP_SSI_FIFO_DEPTH           16

#define XIP_SSI_CTRLR0_OFFSET        0x00
#define XIP_SSI_CTRLR1_OFFSET        0x04
#define XIP_SSI_SSIENR_OFFSET        0x08
#define XIP_SSI_SER_OFFSET           0x10
#define XIP_SSI_BAUDR_OFFSET         0x14
#define XIP_SSI_TXFLR_OFFSET         0x20
#define XIP_SSI_RXFLR_OFFSET         0x24
#define XIP_SSI_SR_OFFSET            0x28
#define XIP_SSI_DR0_OFFSET           0x60
#define XIP_SSI_RX_SAMPLE_DLY_OFFSET 0xF0
#define XIP_SSI_SPI_CTRLR0_OFFSET    0xF4

#define XIP_SSI_SR_RFF               (1u << 4)
#define XIP_SSI_SR_RFNE              (1u << 3)
#define XIP_SSI_SR_TFE               (1u << 2)
#define XIP_SSI_SR_TFNF              (1u << 1)
#define XIP_SSI_SR_BUSY              (1u << 0)

#define FLASH_CMD_READ_STATUS1       0x05
#define FLASH_CMD_WRITE_ENABLE       0x06
#define FLASH_CMD_WRITE_STATUS       0x01
#define FLASH_CMD_READ_STATUS2       0x35
#define FLASH_CMD_READ_UNIQUE_ID     0x4B
#define FLASH_CMD_FAST_READ_QUAD_IO  0xEB

typedef struct {
    uint32_t ctrlr0;
    uint32_t ctrlr1;
    uint32_t ssienr;
    uint32_t ser;
    uint32_t baudr;
    uint32_t rx_sample_dly;
    uint32_t spi_ctrlr0;
    uint32_t rx_fifo[XIP_SSI_FIFO_DEPTH];
    uint8_t rx_head;
    uint8_t rx_tail;
    uint8_t rx_count;
    uint8_t command;
    uint8_t phase;
    uint8_t status_reg1;
    uint8_t status_reg2;
    bool write_enable_latched;
    bool transaction_active;
} xip_ssi_state_t;

static xip_ssi_state_t xip_ssi = {
    .ssienr = 1,
    .ser = 1,
    .baudr = 2,
    .status_reg2 = 0x02, /* Report QE already set so boot2 skips SR programming */
};

static const uint8_t xip_ssi_unique_id[8] = {
    0x50, 0x45, 0x4D, 0x55, 0x30, 0x31, 0x00, 0x01
};

static void xip_ssi_reset_transaction(void) {
    xip_ssi.transaction_active = false;
    xip_ssi.command = 0;
    xip_ssi.phase = 0;
}

static void xip_ssi_clear_rx_fifo(void) {
    xip_ssi.rx_head = 0;
    xip_ssi.rx_tail = 0;
    xip_ssi.rx_count = 0;
}

static void xip_ssi_enqueue_rx(uint32_t val) {
    if (xip_ssi.rx_count >= XIP_SSI_FIFO_DEPTH) {
        return;
    }
    xip_ssi.rx_fifo[xip_ssi.rx_tail] = val;
    xip_ssi.rx_tail = (uint8_t)((xip_ssi.rx_tail + 1) % XIP_SSI_FIFO_DEPTH);
    xip_ssi.rx_count++;
}

static uint32_t xip_ssi_dequeue_rx(void) {
    uint32_t val;

    if (!xip_ssi.rx_count) {
        return 0;
    }

    val = xip_ssi.rx_fifo[xip_ssi.rx_head];
    xip_ssi.rx_head = (uint8_t)((xip_ssi.rx_head + 1) % XIP_SSI_FIFO_DEPTH);
    xip_ssi.rx_count--;
    return val;
}

static uint8_t xip_ssi_expected_writes(uint8_t command) {
    switch (command) {
    case FLASH_CMD_READ_STATUS1:
    case FLASH_CMD_READ_STATUS2:
        return 2;
    case 0x9F: /* JEDEC ID: cmd + dummy clocks + ID stream */
        return 8;
    case 0x5A: /* SFDP: cmd + 3 addr + dummy + table stream */
        return 64;
    case FLASH_CMD_WRITE_ENABLE:
        return 1;
    case FLASH_CMD_WRITE_STATUS:
        return 3;
    case FLASH_CMD_READ_UNIQUE_ID:
        return 13; /* cmd + 4 dummy + 8 data clocks */
    case FLASH_CMD_FAST_READ_QUAD_IO:
        return 2;  /* boot2 issues command + address/mode word */
    default:
        return 1;
    }
}

static uint32_t xip_ssi_exchange_byte(uint8_t tx) {
    { static int st = -1; if (st < 0) st = getenv("PICOEMU_QDEV_TRACE") ? 1 : 0;
      if (st) fprintf(stderr, "[SSI] ser=%u tx=%02x phase=%u active=%d\n", xip_ssi.ser, tx, xip_ssi.phase, xip_ssi.transaction_active); }
    uint8_t command;
    uint8_t phase;
    uint32_t rx = 0;

    if (!xip_ssi.transaction_active) {
        xip_ssi.transaction_active = true;
        xip_ssi.command = tx;
        xip_ssi.phase = 0;
    }

    command = xip_ssi.command;
    phase = xip_ssi.phase;

    switch (command) {
    case FLASH_CMD_READ_STATUS1:
        rx = (phase == 1) ? xip_ssi.status_reg1 : 0;
        break;
    case FLASH_CMD_READ_STATUS2:
        rx = (phase == 1) ? xip_ssi.status_reg2 : 0;
        break;
    case FLASH_CMD_WRITE_ENABLE:
        xip_ssi.write_enable_latched = true;
        rx = 0;
        break;
    case FLASH_CMD_WRITE_STATUS:
        if (phase == 1 && xip_ssi.write_enable_latched) {
            xip_ssi.status_reg1 = tx;
        } else if (phase == 2 && xip_ssi.write_enable_latched) {
            xip_ssi.status_reg2 = tx;
            xip_ssi.write_enable_latched = false;
        }
        rx = 0;
        break;
    case FLASH_CMD_READ_UNIQUE_ID:
        if (phase >= 5 && phase < 13) {
            rx = xip_ssi_unique_id[phase - 5];
        }
        break;
    case FLASH_CMD_FAST_READ_QUAD_IO:
        rx = 0;
        break;
    case 0x9F: /* JEDEC ID: 0xEF, 0x40, capacity (log2 bytes) */
        if (phase >= 1 && phase <= 3) {
            static const uint8_t jedec_hdr[2] = { 0xEF, 0x40 };
            rx = (phase <= 2) ? jedec_hdr[phase - 1]
                              : (uint8_t)(31 - __builtin_clz(qdev_flash_size()));
        }
        break;
    case 0x5A: /* SFDP: header + density; phases 0=cmd,1-3=addr,4=dummy */
        if (phase >= 5) {
            uint32_t off = phase - 5;
            if (off < 8) {
                static const uint8_t sfdp_hdr[8] = { 'S', 'F', 'D', 'P', 0x00, 0x01, 0x00, 0xFF };
                rx = sfdp_hdr[off];
            } else if (off < 12) {
                uint32_t density = qdev_flash_size() * 8u;
                rx = (uint8_t)(density >> ((off - 8) * 8));
            }
        }
        break;
    default:
        rx = 0;
        break;
    }

    xip_ssi.phase++;
    if (xip_ssi.phase >= xip_ssi_expected_writes(command)) {
        xip_ssi_reset_transaction();
    }

    return rx;
}

static uint32_t xip_ssi_read(uint32_t offset) {
    uint32_t status = XIP_SSI_SR_TFE | XIP_SSI_SR_TFNF;

    switch (offset) {
    case XIP_SSI_CTRLR0_OFFSET:
        return xip_ssi.ctrlr0;
    case XIP_SSI_CTRLR1_OFFSET:
        return xip_ssi.ctrlr1;
    case XIP_SSI_SSIENR_OFFSET:
        return xip_ssi.ssienr;
    case XIP_SSI_SER_OFFSET:
        return xip_ssi.ser;
    case XIP_SSI_BAUDR_OFFSET:
        return xip_ssi.baudr;
    case XIP_SSI_TXFLR_OFFSET:
        return 0;
    case XIP_SSI_RXFLR_OFFSET:
        return xip_ssi.rx_count;
    case XIP_SSI_SR_OFFSET:
        if (xip_ssi.rx_count) {
            status |= XIP_SSI_SR_RFNE;
        }
        if (xip_ssi.rx_count >= XIP_SSI_FIFO_DEPTH) {
            status |= XIP_SSI_SR_RFF;
        }
        return status;
    case XIP_SSI_DR0_OFFSET:
        return xip_ssi_dequeue_rx();
    case XIP_SSI_RX_SAMPLE_DLY_OFFSET:
        return xip_ssi.rx_sample_dly;
    case XIP_SSI_SPI_CTRLR0_OFFSET:
        return xip_ssi.spi_ctrlr0;
    default:
        return 0;
    }
}

static void xip_ssi_write(uint32_t offset, uint32_t val) {
    switch (offset) {
    case XIP_SSI_CTRLR0_OFFSET:
        xip_ssi.ctrlr0 = val;
        xip_ssi_reset_transaction();
        break;
    case XIP_SSI_CTRLR1_OFFSET:
        xip_ssi.ctrlr1 = val;
        break;
    case XIP_SSI_SSIENR_OFFSET:
        xip_ssi.ssienr = val & 1u;
        if (!xip_ssi.ssienr) {
            xip_ssi_clear_rx_fifo();
            xip_ssi_reset_transaction();
        }
        break;
    case XIP_SSI_SER_OFFSET:
        xip_ssi.ser = val & 1u;
        break;
    case XIP_SSI_BAUDR_OFFSET:
        xip_ssi.baudr = val & 0xFFFFu;
        break;
    case XIP_SSI_DR0_OFFSET:
        if (xip_ssi.ssienr) {
            xip_ssi_enqueue_rx(xip_ssi_exchange_byte((uint8_t)val));
        }
        break;
    case XIP_SSI_RX_SAMPLE_DLY_OFFSET:
        xip_ssi.rx_sample_dly = val;
        break;
    case XIP_SSI_SPI_CTRLR0_OFFSET:
        xip_ssi.spi_ctrlr0 = val;
        break;
    default:
        break;
    }
}

/* RP2040 XIP cache counter model (datasheet §4.12 / xip.h):
 * CTR_ACC is a saturating counter incremented on every XIP access
 * (cacheable and non-cacheable aliases alike); CTR_HIT increments when
 * a cacheable access hits a resident 64-byte line. Writes to a
 * CTR register clear it (any value). A direct-mapped tag store stands
 * in for the 16KB cache for counter purposes only -- read data still
 * comes straight from the flash backing store, and writes through the
 * cacheable alias invalidate the line without allocating (matching
 * the pico-sdk flash/cache_perfctr sequence). RP2350 has its own
 * XIP_CTRL at 0x400C8000 (qdev) and no counting here. */
static uint32_t xip_cache_tag[256];
static uint8_t xip_cache_valid[256];

static void xip_cache_count_access(uint32_t addr, int cacheable) {
    if (membus_rp2350_mode) return;
    if (xip_ctr_acc != 0xFFFFFFFFu) xip_ctr_acc++;
    if (!cacheable) return;
    uint32_t line = addr >> 6;
    uint32_t idx = line & 0xFFu;
    if (xip_cache_valid[idx] && xip_cache_tag[idx] == line) {
        if (xip_ctr_hit != 0xFFFFFFFFu) xip_ctr_hit++;
    } else {
        xip_cache_tag[idx] = line;
        xip_cache_valid[idx] = 1;
    }
}

static void xip_cache_invalidate_line(uint32_t addr) {
    if (membus_rp2350_mode) return;
    xip_cache_valid[(addr >> 6) & 0xFFu] = 0;
}

static uint32_t xip_ctrl_read(uint32_t offset) {
    switch (offset) {
    case XIP_CTRL_OFFSET:    return xip_ctrl_reg;
    case XIP_FLUSH_OFFSET:   return 0;  /* Always reads as 0 (strobe register) */
    case XIP_STAT_OFFSET:    return 0x03;  /* FLUSH_READY=bit0, FIFO_EMPTY=bit1 (xip.h) */
    case XIP_CTR_HIT_OFFSET: return xip_ctr_hit;
    case XIP_CTR_ACC_OFFSET: return xip_ctr_acc;
    case XIP_STREAM_ADDR:    return xip_stream_addr;
    case XIP_STREAM_CTR:     return xip_stream_ctr;
    case XIP_STREAM_FIFO:    return 0;  /* No stream data */
    default: return 0;
    }
}

static void xip_ctrl_write(uint32_t offset, uint32_t val) {
    switch (offset) {
    case XIP_CTRL_OFFSET:    xip_ctrl_reg = val & 0x0B; break;  /* EN, ERR_BADWRITE, POWER_DOWN */
    case XIP_FLUSH_OFFSET:   memset(xip_cache_valid, 0, sizeof(xip_cache_valid)); break;
    case XIP_CTR_HIT_OFFSET: xip_ctr_hit = 0; break;   /* WC: any write clears */
    case XIP_CTR_ACC_OFFSET: xip_ctr_acc = 0; break;   /* WC: any write clears */
    case XIP_STREAM_ADDR:    xip_stream_addr = val; break;
    case XIP_STREAM_CTR:     xip_stream_ctr = val; break;
    default: break;
    }
}

/* ========================================================================
 * SRAM Alias Translation
 *
 * RP2040 mirrors SRAM at 0x21000000 (same as 0x20000000).
 * Translate alias addresses to canonical SRAM addresses.
 * ======================================================================== */

static inline uint32_t sram_alias_translate(uint32_t addr) {
    if (addr >= SRAM_ALIAS_BASE && addr < SRAM_ALIAS_BASE + RAM_SIZE) {
        return addr - SRAM_ALIAS_BASE + RAM_BASE;
    }
    return addr;
}

/* ========================================================================
 * Active RAM pointer for zero-copy dual-core context switching
 *
 * In single-core mode: points to cpu.ram (full 264KB)
 * In dual-core mode: points to cores[active_core].ram (per-core 132KB)
 * ======================================================================== */

static uint8_t *active_ram = NULL;
static uint32_t active_ram_base = RAM_BASE;
static uint32_t active_ram_size = RAM_SIZE;

void mem_set_ram_ptr(uint8_t *ram, uint32_t base, uint32_t size) {
    /* Bind/unbind call this per instruction in the cooperative loop;
     * skip the stores when the window is unchanged. */
    if (active_ram == ram && active_ram_base == base &&
        active_ram_size == size)
        return;
    active_ram = ram;
    active_ram_base = base;
    active_ram_size = size;
}

/* Lazy init: ensure active_ram is set before first use */
static inline uint8_t *get_ram(void) {
    if (!active_ram) active_ram = cpu.ram;
    return active_ram;
}

/* Fast halfword fetch from active RAM for instruction fetching.
 * Returns 1 and stores the halfword if pc is inside the active RAM
 * window (520KB SRAM in RP2350/M33 mode, cpu.ram otherwise), else 0.
 * cpu_fetch16_fast must use this — reading cpu.ram directly executes
 * stale zeros once RAM code runs in M33 mode. */
int mem_fetch16_ram(uint32_t pc, uint16_t *out) {
    if (pc >= active_ram_base && pc + 1 < active_ram_base + active_ram_size) {
        uint8_t *ram = active_ram ? active_ram : cpu.ram;
        memcpy(out, &ram[pc - active_ram_base], 2);
        return 1;
    }
    return 0;
}

/* Top of executable RAM: follows the active RAM window so code in
 * RP2350 upper SRAM (above the RP2040 264KB boundary) is recognized
 * as executable. Defaults are correct even before the first
 * mem_set_ram_ptr call. */
uint32_t mem_ram_top(void) {
    return active_ram_base + active_ram_size;
}

/* ========================================================================
 * Clock-Domain Peripheral Address Check
 *
 * RP2040 peripherals have atomic register aliases at +0x1000/+0x2000/+0x3000.
 * Each 4KB peripheral occupies a 16KB block. We check the 16KB-aligned base.
 * ======================================================================== */

static int is_clocks_addr(uint32_t addr) {
    uint32_t base = addr & ~0x3FFF; /* 16KB-aligned base */
    if (base == RESETS_BASE  || base == CLOCKS_BASE ||
        base == XOSC_BASE   || base == PLL_SYS_BASE ||
        base == PLL_USB_BASE || base == WATCHDOG_BASE ||
        base == PSM_BASE    || base == ROSC_BASE)
        return 1;
    if (membus_rp2350_mode) {
        if (base == RP2350_RESETS_BASE  || base == RP2350_CLOCKS_BASE ||
            base == RP2350_XOSC_BASE   || base == RP2350_PLL_SYS_BASE ||
            base == RP2350_PLL_USB_BASE || base == RP2350_WATCHDOG_BASE ||
            base == RP2350_PSM_BASE    || base == RP2350_ROSC_BASE)
            return 1;
    }
    return 0;
}

/* RP2350 moved I2C0/I2C1 to 0x40090000/0x40098000 (same Synopsys DW core
 * layout underneath). Without this remap, M33 firmware I2C hits unmapped
 * space and every address NACKs (observed live: endTransmission(0x3C) == 2
 * on Pico 2, green on Pico 1). Mirrors the RV membus remap
 * (rp2350_rv/rv_membus.c) and the ADC precedent below. */
static uint32_t i2c_remap_rp2350(uint32_t addr) {
    if (!membus_rp2350_mode) return addr;
    uint32_t base = addr & ~0x3FFFu;
    uint32_t tail = addr & 0x3FFFu;
    if (base == 0x40090000u) return 0x40044000u | tail; /* I2C0 */
    if (base == 0x40098000u) return 0x40048000u | tail; /* I2C1 */
    return addr;
}

static int is_adc_addr(uint32_t addr) {
    if ((addr & ~0x3FFF) == ADC_BASE) return 1;
    /* RP2350 moved ADC to 0x400A0000 (same layout); without this,
     * adc_init spins forever on CS.READY (littleos_pico2 hung in
     * supervisor_init single-core fallback). */
    if (membus_rp2350_mode && (addr & ~0x3FFF) == RP2350_ADC_BASE) return 1;
    return 0;
}

/* ========================================================================
 * SIO Core-Local State
 * ======================================================================== */

#define SIO_CPUID_OFFSET               0x00
#define SIO_GPIO_IN_OFFSET             0x04
#define SIO_GPIO_HI_IN_OFFSET          0x08
#define SIO_GPIO_OUT_OFFSET            0x10
#define SIO_GPIO_OUT_SET_OFFSET        0x14
#define SIO_GPIO_OUT_CLR_OFFSET        0x18
#define SIO_GPIO_OUT_XOR_OFFSET        0x1C
#define SIO_GPIO_OE_OFFSET             0x20
#define SIO_GPIO_OE_SET_OFFSET         0x24
#define SIO_GPIO_OE_CLR_OFFSET         0x28
#define SIO_GPIO_OE_XOR_OFFSET         0x2C
#define SIO_FIFO_ST_OFFSET             0x50
#define SIO_FIFO_WR_OFFSET             0x54
#define SIO_FIFO_RD_OFFSET             0x58
#define SIO_SPINLOCK_ST_OFFSET         0x5C
#define SIO_DIV_UDIVIDEND_OFFSET       0x60
#define SIO_DIV_UDIVISOR_OFFSET        0x64
#define SIO_DIV_SDIVIDEND_OFFSET       0x68
#define SIO_DIV_SDIVISOR_OFFSET        0x6C
#define SIO_DIV_QUOTIENT_OFFSET        0x70
#define SIO_DIV_REMAINDER_OFFSET       0x74
#define SIO_DIV_CSR_OFFSET             0x78

/* SIO Interpolators (2 per core) */
#define SIO_INTERP0_ACCUM0             0x80
#define SIO_INTERP0_ACCUM1             0x84
#define SIO_INTERP0_BASE0              0x88
#define SIO_INTERP0_BASE1              0x8C
#define SIO_INTERP0_BASE2              0x90
#define SIO_INTERP0_POP_LANE0          0x94
#define SIO_INTERP0_POP_LANE1          0x98
#define SIO_INTERP0_POP_FULL           0x9C
#define SIO_INTERP0_PEEK_LANE0         0xA0
#define SIO_INTERP0_PEEK_LANE1         0xA4
#define SIO_INTERP0_PEEK_FULL          0xA8
#define SIO_INTERP0_CTRL_LANE0         0xAC
#define SIO_INTERP0_CTRL_LANE1         0xB0
#define SIO_INTERP0_ACCUM0_ADD         0xB4
#define SIO_INTERP0_ACCUM1_ADD         0xB8
#define SIO_INTERP0_BASE_1AND0         0xBC

#define SIO_INTERP1_ACCUM0             0xC0
#define SIO_INTERP1_ACCUM1             0xC4
#define SIO_INTERP1_BASE0              0xC8
#define SIO_INTERP1_BASE1              0xCC
#define SIO_INTERP1_BASE2              0xD0
#define SIO_INTERP1_POP_LANE0          0xD4
#define SIO_INTERP1_POP_LANE1          0xD8
#define SIO_INTERP1_POP_FULL           0xDC
#define SIO_INTERP1_PEEK_LANE0         0xE0
#define SIO_INTERP1_PEEK_LANE1         0xE4
#define SIO_INTERP1_PEEK_FULL          0xE8
#define SIO_INTERP1_CTRL_LANE0         0xEC
#define SIO_INTERP1_CTRL_LANE1         0xF0
#define SIO_INTERP1_ACCUM0_ADD         0xF4
#define SIO_INTERP1_ACCUM1_ADD         0xF8
#define SIO_INTERP1_BASE_1AND0         0xFC

#define SIO_FIFO_ST_ROE                (1u << 3)
#define SIO_FIFO_ST_WOF                (1u << 2)
#define SIO_FIFO_ST_RDY                (1u << 1)
#define SIO_FIFO_ST_VLD                (1u << 0)

#define SIO_DIV_CSR_DIRTY              (1u << 1)
#define SIO_DIV_CSR_READY              (1u << 0)

/* UDIVIDEND/SDIVIDEND (and UDIVISOR/SDIVISOR) are aliases of the same
 * internal operand registers — the alias written selects signed vs
 * unsigned for the calculation that write starts (datasheet). */
typedef struct {
    uint32_t dividend;
    uint32_t divisor;
    uint32_t quotient;
    uint32_t remainder;
    uint32_t csr;
    /* 8-cycle compute model (RP2040 datasheet §2.3.1.5): an operand
     * write starts a calculation whose result lands in QUOTIENT/
     * REMAINDER 8 cycles later; CSR_READY reads 0 until then and
     * result reads before that return the previous (stale) results
     * (contents are datasheet-undefined while READY is low). */
    uint32_t pend_q;
    uint32_t pend_r;
    uint64_t deadline;  /* sio_cycles[core] value when result is ready */
    int busy;
} sio_divider_state_t;

static sio_divider_state_t sio_dividers[NUM_CORES] = {
    [0] = { .csr = SIO_DIV_CSR_READY },
    [1] = { .csr = SIO_DIV_CSR_READY },
};

/* ========================================================================
 * SIO Interpolator State
 *
 * Each core has 2 interpolators (INTERP0, INTERP1). Each interpolator has:
 *   - 2 accumulators (ACCUM0, ACCUM1)
 *   - 3 base values (BASE0, BASE1, BASE2)
 *   - 2 control registers (CTRL_LANE0, CTRL_LANE1)
 *
 * Lane datapath (see interp_compute below): CROSS_INPUT mux, shift
 * (RP2040) / rotate (RP2350), mask, sign extension, ADD_RAW bypass,
 * BASE add (or BLEND/CLAMP units), FORCE_MSB on presentation only.
 * POP writes both lane results back to the accumulators.
 * ======================================================================== */

/* Forward declaration (defined below in SIO section) */
static inline int sio_current_core(void);

typedef struct {
    uint32_t accum0;
    uint32_t accum1;
    uint32_t base0;
    uint32_t base1;
    uint32_t base2;
    uint32_t ctrl0;  /* CTRL_LANE0 */
    uint32_t ctrl1;  /* CTRL_LANE1 */
} interp_state_t;

static interp_state_t sio_interp[NUM_CORES][2];

/* Interpolator lane datapath (datasheet §2.3.1.6 / RP2350 §3.1.10):
 *   input = CROSS_INPUT ? other lane's ACCUM : own ACCUM
 *   sm    = shift/rotate(input) masked to [MASK_LSB..MASK_MSB],
 *           sign-extended from MASK_MSB if SIGNED
 *   lane  = BASE[lane] + (ADD_RAW ? input : sm)          (normal mode)
 *   FULL  = BASE2 + sm0 + sm1   (ADD_RAW/CLAMP/FORCE_MSB don't affect it)
 * FORCE_MSB is ORed into bits 29:28 of the presented lane result only
 * (no effect on the internal datapath / POP writeback). */
typedef struct {
    uint32_t input;  /* post-CROSS_INPUT accumulator value */
    uint32_t sm;     /* shift/rotate + mask (+ sign extension) result */
    int overf;       /* any bit above MASK_MSB set in the shifted value */
} interp_lane_calc_t;

typedef struct {
    interp_lane_calc_t calc[2];
    uint32_t internal[2];   /* lane results before FORCE_MSB (POP feedback) */
    uint32_t presented[2];  /* lane results as read by the processor */
    uint32_t full;          /* FULL result */
} interp_results_t;

static void interp_calc_lane(interp_state_t *interp, int lane,
                             interp_lane_calc_t *out) {
    uint32_t ctrl = lane ? interp->ctrl1 : interp->ctrl0;
    uint32_t shift = ctrl & 0x1F;            /* bits [4:0]   SHIFT */
    uint32_t mask_lsb = (ctrl >> 5) & 0x1F;  /* bits [9:5]   MASK_LSB */
    uint32_t mask_msb = (ctrl >> 10) & 0x1F; /* bits [14:10] MASK_MSB */
    int sign_ext = (ctrl >> 15) & 1;         /* bit 15: SIGNED */
    int cross_input = (ctrl >> 16) & 1;      /* bit 16: CROSS_INPUT */

    out->input = cross_input ? (lane ? interp->accum0 : interp->accum1)
                             : (lane ? interp->accum1 : interp->accum0);

    /* RP2040 SHIFT is a logical right shift; RP2350 SHIFT is a right
     * rotate (RP2350 datasheet CTRL_LANE0_SHIFT description). */
    uint32_t shifted;
    if (membus_rp2350_mode)
        shifted = shift ? ((out->input >> shift) |
                           (out->input << (32u - shift))) : out->input;
    else
        shifted = out->input >> shift;

    /* Mask window [MASK_LSB..MASK_MSB]; empty window (msb < lsb) = 0. */
    uint32_t window = 0;
    if (mask_msb >= mask_lsb) {
        uint64_t w = ((1ULL << (mask_msb + 1)) - 1) & ~((1ULL << mask_lsb) - 1);
        window = (uint32_t)w;
    }
    uint32_t val = shifted & window;

    /* OVERF: any masked-off MSB (bits above MASK_MSB) set. */
    uint32_t lowbits = (uint32_t)(((1ULL << (mask_msb + 1)) - 1) &
                                  0xFFFFFFFFULL);
    out->overf = (shifted & ~lowbits) != 0;

    /* Sign extension from MASK_MSB (bit31: nothing above to fill). */
    if (sign_ext && ((shifted >> mask_msb) & 1u) && mask_msb < 31)
        val |= ~0u << (mask_msb + 1);

    out->sm = val;
}

static void interp_compute(interp_state_t *interp, int interp_idx,
                           interp_results_t *r) {
    uint32_t ctrl0 = interp->ctrl0;
    uint32_t ctrl1 = interp->ctrl1;
    /* BLEND only on INTERP0 lane0, CLAMP only on INTERP1 lane0. */
    int blend = (interp_idx == 0) && ((ctrl0 >> 21) & 1u);
    int clamp = (interp_idx == 1) && ((ctrl0 >> 22) & 1u);

    interp_calc_lane(interp, 0, &r->calc[0]);
    interp_calc_lane(interp, 1, &r->calc[1]);
    uint32_t sm0 = r->calc[0].sm;
    uint32_t sm1 = r->calc[1].sm;
    uint32_t alpha = sm1 & 0xFFu;  /* 8 LSBs of lane1 shift+mask value */

    uint32_t lane0, lane1;
    if (blend) {
        /* LANE0 = alpha (no BASE0 add). LANE1 = linear interpolation
         * BASE0 + alpha/256 * (BASE1-BASE0); signedness (incl. the
         * shift direction) from LANE1 SIGNED. 64-bit product. */
        lane0 = alpha;
        if ((ctrl1 >> 15) & 1u) {
            int64_t diff = (int64_t)(int32_t)interp->base1 -
                           (int64_t)(int32_t)interp->base0;
            lane1 = interp->base0 + (uint32_t)(((int64_t)alpha * diff) >> 8);
        } else {
            uint64_t diff = (uint64_t)interp->base1 -
                            (uint64_t)interp->base0;
            lane1 = interp->base0 +
                    (uint32_t)(((uint64_t)alpha * diff) >> 8);
        }
    } else if (clamp) {
        lane1 = interp->base1 +
                (((ctrl1 >> 18) & 1u) ? r->calc[1].input : sm1);
        if ((ctrl0 >> 15) & 1u) {
            int32_t v = (int32_t)sm0;
            int32_t lo = (int32_t)interp->base0;
            int32_t hi = (int32_t)interp->base1;
            lane0 = (uint32_t)(v < lo ? lo : (v > hi ? hi : v));
        } else {
            lane0 = sm0 < interp->base0 ? interp->base0
                      : (sm0 > interp->base1 ? interp->base1 : sm0);
        }
    } else {
        lane0 = interp->base0 +
                (((ctrl0 >> 18) & 1u) ? r->calc[0].input : sm0);
        lane1 = interp->base1 +
                (((ctrl1 >> 18) & 1u) ? r->calc[1].input : sm1);
    }

    r->internal[0] = lane0;
    r->internal[1] = lane1;
    r->full = interp->base2 + sm0 + (blend ? 0u : sm1);
    /* FORCE_MSB applies to presented lane results (blend lane0 = alpha
     * is presented unforced: bits 31:24 read as zero in blend mode). */
    r->presented[0] = blend ? alpha
                            : lane0 | (((ctrl0 >> 19) & 3u) << 28);
    r->presented[1] = lane1 | (((ctrl1 >> 19) & 3u) << 28);
}

/* POP: write lane results back to both accumulators (CROSS_RESULT
 * per lane selects the opposite lane's result). Feedback uses the
 * internal (unforced) results. */
static void interp_pop_writeback(interp_state_t *interp,
                                 const interp_results_t *r) {
    uint32_t new0 = ((interp->ctrl0 >> 17) & 1u) ? r->internal[1]
                                                  : r->internal[0];
    uint32_t new1 = ((interp->ctrl1 >> 17) & 1u) ? r->internal[0]
                                                  : r->internal[1];
    interp->accum0 = new0;
    interp->accum1 = new1;
}

static uint32_t sio_interp_read(int interp_idx, uint32_t reg_offset) {
    int core = sio_current_core();
    interp_state_t *interp = &sio_interp[core][interp_idx];

    switch (reg_offset) {
    case 0x00: return interp->accum0;
    case 0x04: return interp->accum1;
    case 0x08: return interp->base0;
    case 0x0C: return interp->base1;
    case 0x10: return interp->base2;
    case 0x14: /* POP_LANE0: presented lane0 result + writeback both accums */
    {
        interp_results_t r;
        interp_compute(interp, interp_idx, &r);
        interp_pop_writeback(interp, &r);
        return r.presented[0];
    }
    case 0x18: /* POP_LANE1 */
    {
        interp_results_t r;
        interp_compute(interp, interp_idx, &r);
        interp_pop_writeback(interp, &r);
        return r.presented[1];
    }
    case 0x1C: /* POP_FULL */
    {
        interp_results_t r;
        interp_compute(interp, interp_idx, &r);
        interp_pop_writeback(interp, &r);
        return r.full;
    }
    case 0x20: { interp_results_t r; interp_compute(interp, interp_idx, &r); return r.presented[0]; }
    case 0x24: { interp_results_t r; interp_compute(interp, interp_idx, &r); return r.presented[1]; }
    case 0x28: { interp_results_t r; interp_compute(interp, interp_idx, &r); return r.full; }
    case 0x2C: { /* CTRL_LANE0: RO OVERF bits computed live */
        interp_lane_calc_t c0, c1;
        interp_calc_lane(interp, 0, &c0);
        interp_calc_lane(interp, 1, &c1);
        uint32_t v = interp->ctrl0;
        if (c0.overf) v |= (1u << 23);
        if (c1.overf) v |= (1u << 24);
        if (c0.overf || c1.overf) v |= (1u << 25);
        return v;
    }
    case 0x30: return interp->ctrl1;
    /* ACCUMx_ADD read = raw shift/mask value (BASE not added) */
    case 0x34: { interp_lane_calc_t c; interp_calc_lane(interp, 0, &c); return c.sm; }
    case 0x38: { interp_lane_calc_t c; interp_calc_lane(interp, 1, &c); return c.sm; }
    /* BASE_1AND0 is write-only on silicon (datasheet register type WO
     * on both RP2040 and RP2350; the SDK struct field is io_wo_32).
     * Decision: reads return 0 (not a composed BASE1:BASE0 readback) —
     * no SDK or guest code can legitimately read it, and a fabricated
     * readback would only mask guest bugs vs. hardware observability. */
    case 0x3C: return 0;
    default: return 0;
    }
}

static void sio_interp_write(int interp_idx, uint32_t reg_offset, uint32_t val) {
    int core = sio_current_core();
    interp_state_t *interp = &sio_interp[core][interp_idx];

    switch (reg_offset) {
    case 0x00: interp->accum0 = val; break;
    case 0x04: interp->accum1 = val; break;
    case 0x08: interp->base0 = val; break;
    case 0x0C: interp->base1 = val; break;
    case 0x10: interp->base2 = val; break;
    /* CTRL masks: BLEND (bit21) only INTERP0 lane0, CLAMP (bit22) only
     * INTERP1 lane0; OVERF bits are RO (computed on read). */
    case 0x2C: interp->ctrl0 = val & (interp_idx == 0 ? 0x003FFFFFu
                                                      : 0x005FFFFFu); break;
    case 0x30: interp->ctrl1 = val & 0x001FFFFFu; break;
    /* ACCUMx_ADD write: 24-bit field atomically added to the accumulator. */
    case 0x34: interp->accum0 += val & 0x00FFFFFFu; break;
    case 0x38: interp->accum1 += val & 0x00FFFFFFu; break;
    case 0x3C: { /* BASE_1AND0: halves sign-extended per lane SIGNED;
                  * in blend mode BASE0 extension follows LANE1 SIGNED. */
        uint32_t lo = val & 0xFFFFu;
        uint32_t hi = (val >> 16) & 0xFFFFu;
        int blend = (interp_idx == 0) && ((interp->ctrl0 >> 21) & 1u);
        int sign0 = blend ? (int)((interp->ctrl1 >> 15) & 1u)
                          : (int)((interp->ctrl0 >> 15) & 1u);
        int sign1 = (int)((interp->ctrl1 >> 15) & 1u);
        interp->base0 = (sign0 && (lo & 0x8000u)) ? (lo | 0xFFFF0000u) : lo;
        interp->base1 = (sign1 && (hi & 0x8000u)) ? (hi | 0xFFFF0000u) : hi;
        break;
    }
    default: break;
    }
}

static uint32_t sio_fifo_sticky[NUM_CORES] = {0};

/* RP2350 doorbells: 8 flags per direction, core-local interrupt
 * (SIO_IRQ_BELL, IRQ 26) on the receiving core. */
static uint8_t sio_doorbell_in[NUM_CORES] = {0};
/* Non-secure SIO bank (datasheet §3.1.1, SIO_NONSEC_BASE 0xD0020000 in
 * pico-sdk hardware/regs/addressmap.h): mailbox FIFOs, doorbells,
 * spinlocks and their IRQ lines (27 FIFO_NS / 28 BELL_NS) are
 * duplicated per bank so NS and Secure message passing cannot snoop
 * or starve each other. Bank selection per access: mirror-window
 * address => NS bank; SIO_BASE address => bank of the executing
 * world (NS ARM state, overridable to Secure by the RV shared-bus
 * bridge via sio_bank_override). */
#ifndef SIO_NONSEC_BASE
#define SIO_NONSEC_BASE 0xD0020000u
#endif
static uint8_t sio_doorbell_in_ns[NUM_CORES] = {0};
static uint32_t sio_fifo_sticky_ns[NUM_CORES] = {0};
/* PERI_NONSEC (0x190) storage per core (datasheet register table 78:
 * bit0 INTERP0, bit1 INTERP1, bit5 TMDS; per-core, present only on
 * the Secure SIO). A set bit detaches that core-local peripheral
 * from the Secure SIO and attaches it to the NS SIO; accessing it
 * from the wrong bank is a bus error (modelled here as read-0 /
 * write-dropped, the emulator's unimplemented-register behaviour). */
static uint32_t sio_peri_nonsec[NUM_CORES] = {0};

static int sio_peri_access_ok(int core_id, int bit, int ns_bank) {
    int attached_ns = (sio_peri_nonsec[core_id] >> bit) & 1u;
    return attached_ns == (ns_bank != 0);
}

/* ACCESSCTRL GPIO_NSMASK0/1 filter for the shared GPIO registers in
 * the NS view (datasheet §3.1.3 + register list: NS reads return 0
 * for Secure-only pins, NS writes to them are ignored). HI offsets
 * use NSMASK1 (its layout matches GPIO_HI_*), the rest NSMASK0. */
static uint32_t sio_ns_gpio_mask(uint32_t offset) {
    switch (offset) {
    case 0x08: case 0x14: case 0x1C: case 0x24: case 0x2C:
    case 0x34: case 0x3C: case 0x44: case 0x4C:
        return accessctrl_read32(0x10u); /* GPIO_NSMASK1 */
    default:
        return accessctrl_read32(0x0Cu); /* GPIO_NSMASK0 */
    }
}

uint32_t sio_doorbell_state(int core) {
    if (core < 0 || core >= NUM_CORES) return 0;
    return sio_doorbell_in[core];
}

static void sio_signal_bell_irq_bank(int core, int ns_bank) {
    if (membus_rp2350_mode)
        nvic_signal_irq_core(core, ns_bank ? RP2350_IRQ_SIO_IRQ_BELL_NS
                                           : RP2350_IRQ_SIO_IRQ_BELL);
}

/* Level re-pend: the SIO FIFO IRQ is the OR of this core's FIFO_ST
 * VLD/WOF/ROE and the bell IRQ is the OR of asserted doorbell bits —
 * both are level lines. If software clears the NVIC pending bit
 * (exception entry, ICPR write, tail-chain clear) without clearing
 * the source condition, hardware re-asserts immediately. Called
 * from those clear points in nvic.c. */
void sio_repend_level_irqs(int core) {
    if (core < 0 || core >= NUM_CORES) return;
    if (!fifo_is_empty(core) ||
        (sio_fifo_sticky[core] & (SIO_FIFO_ST_WOF | SIO_FIFO_ST_ROE)))
        sio_signal_fifo_irq(core);
    if (membus_rp2350_mode && sio_doorbell_in[core])
        sio_signal_bell_irq_bank(core, 0);
    /* NS bank level lines (FIFO_NS 27 / BELL_NS 28), same rule. */
    if (membus_rp2350_mode &&
        (!fifo_ns_is_empty(core) ||
         (sio_fifo_sticky_ns[core] & (SIO_FIFO_ST_WOF | SIO_FIFO_ST_ROE))))
        sio_signal_fifo_ns_irq(core);
    if (membus_rp2350_mode && sio_doorbell_in_ns[core])
        sio_signal_bell_irq_bank(core, 1);
}

/* RP2350 TMDS encoder (SIO 0x1C0..0x1E4), ARM path.
 * Register fields per RP2350 datasheet §3.1 (Tables 84-93) / Pico SDK
 * hardware/regs/sio.h (SIO_TMDS_CTRL_*): CLEAR_BALANCE bit28 (SC),
 * PIX2_NOSHIFT bit27, PIX_SHIFT bits26:24, INTERLEAVE bit23,
 * L2/L1/L0_NBITS bits20:18/17:15/14:12, L2/L1/L0_ROT bits11:8/7:4/3:0.
 * Lane byte extraction: right-rotate the low 16 bits of the colour
 * accumulator by L*_ROT, keep the top L*_NBITS+1 bits (LSBs masked 0).
 * 8b/10b encode per DVI 1.0 §3.2 Fig.3-5 (XOR/XNOR transition
 * minimisation + running-disparity inversion, disparity updated by
 * the emitted symbol's ones-minus-zeros). PEEK aliases do NOT shift
 * the colour register but DO advance running disparity (datasheet
 * Tables 86,88,90,92 verbatim) — that is what makes pixel-doubling
 * PEEKs emit distinct second symbols; POP aliases additionally shift
 * the colour register by PIX_SHIFT (x2 for POP_DOUBLE without
 * PIX2_NOSHIFT, truncated to 5 bits so 32 means no shift).
 * PIX_SHIFT codes 6/7 are unenumerated in the datasheet (0..5 listed);
 * modelled as shift-by-32 (i.e. none after truncation), flagged.
 * RP2350 only; RP2040 reads 0. Erratum RP2350-E2 aliasing IS
 * emulated in sio_write32_bank (datasheet Appendix E + §3.1.4 note:
 * the spinlock write decoder keys on address bit 8, so writes to
 * 0x180..0x1FC also release spinlock (offset-0x180)/4; reads are
 * unaffected). Personality keying at 0x1C0: this ARM-path TMDS
 * storage (sio_tmds_*) is keyed by the ARM bus in membus.c, while
 * the RV hart-launch mailbox (ENTRY/SP/ARG/LAUNCH at 0x1C0..0x1CC)
 * lives in rv_membus_state_t and is serviced by rv_membus.c before
 * any shared-bus fallthrough — the two storages never alias even
 * though the guest-visible offsets coincide. */
static uint32_t sio_tmds_ctrl[NUM_CORES] = {0};
static uint32_t sio_tmds_wdata[NUM_CORES] = {0};
static int32_t sio_tmds_disp[NUM_CORES][3] = {{0, 0, 0}, {0, 0, 0}};
#define SIO_TMDS_CTRL_MASK        0x1F9FFFFFu
#define SIO_TMDS_CLEAR_BALANCE    (1u << 28)

static uint32_t tmds_pix_shift_amount(uint32_t ctrl) {
    static const uint8_t amt[8] = {0, 1, 2, 4, 8, 16, 32, 32};
    return amt[(ctrl >> 24) & 7u] & 31u;
}

static uint8_t tmds_lane_byte(uint32_t acc, uint32_t ctrl, int lane) {
    uint32_t rot = (ctrl >> (4 * lane)) & 0xFu;
    uint32_t nbits = ((ctrl >> (12 + 3 * lane)) & 7u) + 1u; /* 1..8 */
    uint16_t low = (uint16_t)(acc & 0xFFFFu);
    uint16_t r = rot ? (uint16_t)((low >> rot) | (low << (16u - rot)))
                     : low;
    return (uint8_t)(r & (0xFFu << (8u - nbits)));
}

static uint16_t tmds_encode8(int32_t *disp, uint8_t d) {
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
    int inv;
    if (*disp == 0 || balance == 0)
        inv = !use_xor;
    else
        inv = ((*disp > 0 && balance > 0) || (*disp < 0 && balance < 0));
    uint16_t sym = (uint16_t)((inv << 9) | (use_xor << 8) |
                              (inv ? (uint8_t)~q_m : q_m));
    *disp += 2 * __builtin_popcount((unsigned)sym) - 10;
    return sym;
}

static uint32_t tmds_encode_single(int core_id, uint32_t acc) {
    uint32_t ctrl = sio_tmds_ctrl[core_id];
    uint16_t sym[3];
    for (int lane = 0; lane < 3; lane++)
        sym[lane] = tmds_encode8(&sio_tmds_disp[core_id][lane],
                                 tmds_lane_byte(acc, ctrl, lane));
    if (ctrl & (1u << 23)) { /* INTERLEAVE: 5 chunks of 3 lanes x 2 bits */
        uint32_t out = 0;
        for (int k = 0; k < 5; k++)
            for (int lane = 0; lane < 3; lane++)
                out |= (uint32_t)((sym[lane] >> (2 * k)) & 3u) << (6 * k + 2 * lane);
        return out;
    }
    return sym[0] | ((uint32_t)sym[1] << 10) | ((uint32_t)sym[2] << 20);
}

static uint32_t tmds_encode_double(int core_id, uint32_t acc, int lane) {
    uint32_t ctrl = sio_tmds_ctrl[core_id];
    uint32_t amt = tmds_pix_shift_amount(ctrl);
    uint32_t acc1 = (ctrl & (1u << 27)) ? acc : (amt ? (acc >> amt) : acc);
    uint16_t s0 = tmds_encode8(&sio_tmds_disp[core_id][lane],
                               tmds_lane_byte(acc, ctrl, lane));
    uint16_t s1 = tmds_encode8(&sio_tmds_disp[core_id][lane],
                               tmds_lane_byte(acc1, ctrl, lane));
    return s0 | ((uint32_t)s1 << 10);
}

static inline int sio_current_core(void) {
    int core_id = get_active_core();
    if (core_id < 0 || core_id >= NUM_CORES) {
        return CORE0;
    }
    return core_id;
}

static inline sio_divider_state_t *sio_active_divider(void) {
    return &sio_dividers[sio_current_core()];
}

/* Per-core cycle counters for the divider compute window, advanced
 * from the CPU timing path (cpu.c timing_tick -> sio_advance_cycles). */
static uint64_t sio_cycles[NUM_CORES] = {0, 0};

void sio_advance_cycles(int core, uint32_t cycles) {
    if (core >= 0 && core < NUM_CORES)
        sio_cycles[core] += cycles;
}

/* Commit a pending result whose 8-cycle window has elapsed. */
static void sio_divider_poll(sio_divider_state_t *div) {
    if (!div->busy) return;
    if (sio_cycles[sio_current_core()] < div->deadline) return;
    div->quotient = div->pend_q;
    div->remainder = div->pend_r;
    div->busy = 0;
    div->csr |= SIO_DIV_CSR_READY;  /* DIRTY stays set until QUOTIENT read */
}

/* Compute into the pending result regs and start the 8-cycle window:
 * CSR_READY=0, CSR_DIRTY=1 (any register write sets DIRTY). Writing
 * an operand while busy restarts the calculation (datasheet). */
static void sio_divider_start(sio_divider_state_t *div, uint32_t quotient,
                              uint32_t remainder) {
    div->pend_q = quotient;
    div->pend_r = remainder;
    div->busy = 1;
    div->deadline = sio_cycles[sio_current_core()] + 8;
    div->csr = SIO_DIV_CSR_DIRTY;
}

static void sio_divider_run(sio_divider_state_t *div, int is_signed) {
    if (!is_signed) {
        if (div->divisor == 0) {
            sio_divider_start(div, 0xFFFFFFFFu, div->dividend);
            return;
        }
        sio_divider_start(div,
                          div->dividend / div->divisor,
                          div->dividend % div->divisor);
        return;
    }

    int32_t dividend = (int32_t)div->dividend;
    int32_t divisor = (int32_t)div->divisor;

    if (divisor == 0) {
        sio_divider_start(div, 0xFFFFFFFFu, (uint32_t)dividend);
        return;
    }

    /* INT32_MIN / -1 is undefined in C but wraps on RP2040 hardware */
    if (dividend == INT32_MIN && divisor == -1) {
        sio_divider_start(div, 0x80000000u, 0);
        return;
    }

    sio_divider_start(div,
                      (uint32_t)(dividend / divisor),
                      (uint32_t)(dividend % divisor));
}

static void sio_write_divider(uint32_t offset, uint32_t val) {
    /* No SIO divider on RP2350 (registers 0x60-0x78 reserved there;
     * both cores have divide instructions instead). */
    if (membus_rp2350_mode) return;
    sio_divider_state_t *div = sio_active_divider();

    switch (offset) {
    case SIO_DIV_UDIVIDEND_OFFSET:
        div->dividend = val;
        sio_divider_run(div, 0);
        break;
    case SIO_DIV_UDIVISOR_OFFSET:
        div->divisor = val;
        sio_divider_run(div, 0);
        break;
    case SIO_DIV_SDIVIDEND_OFFSET:
        div->dividend = val;
        sio_divider_run(div, 1);
        break;
    case SIO_DIV_SDIVISOR_OFFSET:
        div->divisor = val;
        sio_divider_run(div, 1);
        break;
    case SIO_DIV_QUOTIENT_OFFSET:
        /* Writing a result reg halts any in-progress calculation and
         * sets READY+DIRTY (datasheet). */
        div->busy = 0;
        div->quotient = val;
        div->csr = SIO_DIV_CSR_READY | SIO_DIV_CSR_DIRTY;
        break;
    case SIO_DIV_REMAINDER_OFFSET:
        div->busy = 0;
        div->remainder = val;
        div->csr = SIO_DIV_CSR_READY | SIO_DIV_CSR_DIRTY;
        break;
    default:
        break;
    }
}

static uint32_t sio_read_divider(uint32_t offset) {
    if (membus_rp2350_mode) return 0;  /* reserved on RP2350 */
    sio_divider_state_t *div = sio_active_divider();

    switch (offset) {
    case SIO_DIV_UDIVIDEND_OFFSET:
    case SIO_DIV_SDIVIDEND_OFFSET:
        return div->dividend;
    case SIO_DIV_UDIVISOR_OFFSET:
    case SIO_DIV_SDIVISOR_OFFSET:
        return div->divisor;
    case SIO_DIV_QUOTIENT_OFFSET:
        sio_divider_poll(div);
        div->csr &= ~SIO_DIV_CSR_DIRTY;
        return div->quotient;
    case SIO_DIV_REMAINDER_OFFSET:
        sio_divider_poll(div);
        return div->remainder;
    case SIO_DIV_CSR_OFFSET:
        sio_divider_poll(div);
        return div->csr;
    default:
        return 0;
    }
}

static uint32_t sio_spinlock_state_bitmap_bank(int ns_bank) {
    uint32_t bits = 0;
    const uint32_t *locks = ns_bank ? spinlocks_ns : spinlocks;
    for (uint32_t i = 0; i < SPINLOCK_SIZE; i++) {
        if (locks[i] & SPINLOCK_LOCKED) {
            bits |= 1u << i;
        }
    }
    return bits;
}

static uint32_t sio_fifo_status_bank(int core_id, int ns_bank) {
    uint32_t status = ns_bank ? sio_fifo_sticky_ns[core_id]
                              : sio_fifo_sticky[core_id];
    int other_core = (core_id == CORE0) ? CORE1 : CORE0;

    /* VLD: this core's RX FIFO (fifo[core_id]) is not empty.
     * RDY: this core's TX FIFO (fifo[other_core]) is not full.
     * (Previously RDY tested the RX queue — a guest spinning on RDY
     * before FIFO_WR could overrun a full TX FIFO and lose words.)
     * NS bank reads the duplicated queues (fifo_ns) instead. */
    if (ns_bank ? !fifo_ns_is_empty(core_id) : !fifo_is_empty(core_id)) {
        status |= SIO_FIFO_ST_VLD;
    }
    if (ns_bank ? !fifo_ns_is_full(other_core) : !fifo_is_full(other_core)) {
        status |= SIO_FIFO_ST_RDY;
    }

    return status;
}

/* Bank-aware SIO write (ns_bank: 0 = Secure bank, 1 = NS bank;
 * datasheet §3.1.1). The Secure-bank wrapper sio_write32() below
 * preserves the pre-NS-bank behaviour for existing callers. */
static void sio_write32_bank(uint32_t offset, uint32_t val, int ns_bank) {
    /* GPIO offsets in SIO space - delegate to gpio module.
     * NOTE: 0x10-0x2C are OUT/OUT_SET/OUT_CLR/OUT_XOR and OE aliases;
     * they must reach gpio_write32, not fall into the switch below
     * (which would silently drop them — real firmware bit-bangs SPI
     * CS/RST through exactly these registers). GPIO registers are
     * shared between banks (datasheet §3.1.1); in the NS view writes
     * are filtered by ACCESSCTRL GPIO_NSMASK0/1 (§3.1.3). */
    if ((offset >= SIO_GPIO_OUT_OFFSET && offset <= SIO_GPIO_OE_XOR_OFFSET) ||
        (offset >= 0x30 && offset <= 0x4C)) {
        if (ns_bank && membus_rp2350_mode)
            val &= sio_ns_gpio_mask(offset);
        gpio_write32(SIO_BASE + offset, val);
        return;
    }
    int core_id = sio_current_core();
    int other_core = (core_id == CORE0) ? CORE1 : CORE0;

    /* Interpolator writes (0x80-0xBF = INTERP0, 0xC0-0xFF = INTERP1).
     * PERI_NONSEC bit0/bit1 attach each interpolator to one bank;
     * wrong-bank access is a bus error (write dropped here). */
    if (offset >= 0x80 && offset <= 0xFC) {
        int interp_idx = (offset >= 0xC0) ? 1 : 0;
        if (!sio_peri_access_ok(core_id, interp_idx, ns_bank))
            return;
        uint32_t reg = (offset - (interp_idx ? 0xC0 : 0x80));
        sio_interp_write(interp_idx, reg, val);
        return;
    }

    /* RP2350 erratum E2 (datasheet Appendix E, §3.1.4 note): the
     * spinlock write decoder keys on address bit 8 only, so ANY
     * write to offsets 0x180..0x1FC also releases spinlock
     * (offset-0x180)/4 in the SAME bank — in addition to the normal
     * register write (doorbells/TMDS/PERI_NONSEC/MTIME all alias).
     * Affects A2 silicon (fixed by documentation; SDK avoids the
     * aliased lock numbers / uses atomics). Reads never alias. */
    if (membus_rp2350_mode && offset >= 0x180 && offset <= 0x1FC &&
        (offset & 3u) == 0) {
        uint32_t lock_num = (offset - 0x180) / 4;
        if (ns_bank)
            spinlock_ns_release(lock_num);
        else
            spinlock_release(lock_num);
    }

    switch (offset) {
    case SIO_FIFO_ST_OFFSET:
        if (ns_bank)
            sio_fifo_sticky_ns[core_id] &=
                ~(val & (SIO_FIFO_ST_ROE | SIO_FIFO_ST_WOF));
        else
            sio_fifo_sticky[core_id] &=
                ~(val & (SIO_FIFO_ST_ROE | SIO_FIFO_ST_WOF));
        break;
    case SIO_FIFO_WR_OFFSET:
        { static int ftr = -1; static int fcnt = 0;
          if (ftr < 0) ftr = getenv("PICOEMU_SIO_TRACE") ? 1 : 0;
          if (ftr && fcnt < 300) { fcnt++; fprintf(stderr, "[SIO-FIFO] WR core%d val=%08x\n", core_id, val); } }
        if (ns_bank) {
            /* NS mailbox: duplicated queue, no bootrom launch feed. */
            if (!fifo_ns_try_push(other_core, val)) {
                sio_fifo_sticky_ns[core_id] |= SIO_FIFO_ST_WOF;
                sio_signal_fifo_ns_irq(core_id);
            }
            break;
        }
        if (other_core == CORE1 && sio_core1_bootrom_handle_fifo_write(val)) {
            break;
        }
        if (!fifo_try_push(other_core, val)) {
            /* TX full: write dropped, sticky WOF on the WRITER + its IRQ
             * (writer's FIFO IRQ is the OR of its VLD/WOF/ROE). */
            sio_fifo_sticky[core_id] |= SIO_FIFO_ST_WOF;
            sio_signal_fifo_irq(core_id);
        }
        break;
    /* RP2350 doorbells (0x180-0x18C) + PERI_NONSEC storage (0x190) are
     * handled in the extended SIO window in mem_write32/mem_read32 via
     * the cases below in the sio_write32_bank switch. Offsets
     * 0x194..0x1BF (RISCV_SOFTIRQ/MTIME*) fall to default: on the ARM
     * path they are Secure-only registers with no ARM-side storage
     * in this model (RV path owns them, always Secure bank). */
    case 0x180: /* DOORBELL_OUT_SET */
        if (membus_rp2350_mode) {
            if (ns_bank)
                sio_doorbell_in_ns[other_core] |= (uint8_t)(val & 0xFFu);
            else
                sio_doorbell_in[other_core] |= (uint8_t)(val & 0xFFu);
            sio_signal_bell_irq_bank(other_core, ns_bank);
        }
        break;
    case 0x184: /* DOORBELL_OUT_CLR */
        if (membus_rp2350_mode) {
            if (ns_bank)
                sio_doorbell_in_ns[other_core] &= (uint8_t)~(val & 0xFFu);
            else
                sio_doorbell_in[other_core] &= (uint8_t)~(val & 0xFFu);
        }
        break;
    case 0x188: /* DOORBELL_IN_SET */
        if (membus_rp2350_mode) {
            if (ns_bank)
                sio_doorbell_in_ns[core_id] |= (uint8_t)(val & 0xFFu);
            else
                sio_doorbell_in[core_id] |= (uint8_t)(val & 0xFFu);
            sio_signal_bell_irq_bank(core_id, ns_bank);
        }
        break;
    case 0x18C: /* DOORBELL_IN_CLR */
        if (membus_rp2350_mode) {
            if (ns_bank)
                sio_doorbell_in_ns[core_id] &= (uint8_t)~(val & 0xFFu);
            else
                sio_doorbell_in[core_id] &= (uint8_t)~(val & 0xFFu);
        }
        break;
    case 0x190: /* PERI_NONSEC: present only on the Secure SIO */
        if (membus_rp2350_mode && !ns_bank)
            sio_peri_nonsec[core_id] = val & 0x23u;
        break;
    case 0x1C0: /* TMDS_CTRL (RP2350 only; PERI_NONSEC bit5 attach) */
        if (membus_rp2350_mode && sio_peri_access_ok(core_id, 5, ns_bank)) {
            if (val & SIO_TMDS_CLEAR_BALANCE)
                sio_tmds_disp[core_id][0] = sio_tmds_disp[core_id][1] =
                    sio_tmds_disp[core_id][2] = 0;
            sio_tmds_ctrl[core_id] = val & SIO_TMDS_CTRL_MASK &
                                     ~SIO_TMDS_CLEAR_BALANCE;
        }
        break;
    case 0x1C4: /* TMDS_WDATA: colour data latch */
        if (membus_rp2350_mode && sio_peri_access_ok(core_id, 5, ns_bank))
            sio_tmds_wdata[core_id] = val;
        break;
    case SIO_DIV_UDIVIDEND_OFFSET:
    case SIO_DIV_UDIVISOR_OFFSET:
    case SIO_DIV_SDIVIDEND_OFFSET:
    case SIO_DIV_SDIVISOR_OFFSET:
    case SIO_DIV_QUOTIENT_OFFSET:
    case SIO_DIV_REMAINDER_OFFSET:
        sio_write_divider(offset, val);
        break;
    default:
        break;
    }
}

static uint32_t sio_read32_bank(uint32_t offset, int ns_bank) {
    int core_id = sio_current_core();
    uint32_t val = 0;

    /* Interpolator reads (0x80-0xBF = INTERP0, 0xC0-0xFF = INTERP1);
     * wrong-bank (PERI_NONSEC) access reads 0, no state change. */
    if (offset >= 0x80 && offset <= 0xFC) {
        int interp_idx = (offset >= 0xC0) ? 1 : 0;
        if (!sio_peri_access_ok(core_id, interp_idx, ns_bank))
            return 0;
        uint32_t reg = (offset - (interp_idx ? 0xC0 : 0x80));
        return sio_interp_read(interp_idx, reg);
    }

    /* GPIO offsets in SIO space - delegate to gpio module. In the
     * NS view, Secure-only pins (per ACCESSCTRL GPIO_NSMASK0/1) read
     * as zero (datasheet §3.1.3/register list). */
    if ((offset >= SIO_GPIO_IN_OFFSET && offset <= 0x2C) ||
        (offset >= 0x30 && offset <= 0x4C)) {
        /* 0x04-0x2C = GPIO bank 0, 0x30-0x4C = GPIO_HI (QSPI) */
        /* GPIO_HI_IN delegates to gpio.c (RP2040: static 0x3E QSPI
         * idle; RP2350: live QSPI pads at bits 31:26 + GPIO32-47 —
         * CP10 boot2 polls HI_IN[27] QSPI_CSN). */
        val = gpio_read32(SIO_BASE + offset);
        if (ns_bank && membus_rp2350_mode)
            val &= sio_ns_gpio_mask(offset);
        return val;
    }

    switch (offset) {
    case SIO_CPUID_OFFSET:
        return (uint32_t)core_id;
    case SIO_FIFO_ST_OFFSET:
        if (!ns_bank)
            sio_bootrom_poll();
        return sio_fifo_status_bank(core_id, ns_bank);
    case SIO_FIFO_RD_OFFSET:
        if (ns_bank) {
            if (!fifo_ns_try_pop(core_id, &val)) {
                sio_fifo_sticky_ns[core_id] |= SIO_FIFO_ST_ROE;
                sio_signal_fifo_ns_irq(core_id);
                return 0;
            }
            return val;
        }
        { static int ftr2 = -1; static int fcnt2 = 0;
          if (ftr2 < 0) ftr2 = getenv("PICOEMU_SIO_TRACE") ? 1 : 0;
          if (ftr2 && fcnt2 < 300) { fcnt2++; fprintf(stderr, "[SIO-FIFO] RD core%d peek=%08x cnt=%u\n", core_id, fifo[core_id].count ? fifo[core_id].messages[fifo[core_id].read_ptr] : 0u, fifo[core_id].count); } }
        if (!fifo_try_pop(core_id, &val)) {
            /* RX empty: read ignored, sticky ROE + this core's FIFO IRQ */
            sio_fifo_sticky[core_id] |= SIO_FIFO_ST_ROE;
            sio_signal_fifo_irq(core_id);
            return 0;
        }
        return val;
    /* RP2350 doorbells: OUT_* read the opposite core's DOORBELL_IN,
     * IN_* read this core's (bank-selected arrays). PERI_NONSEC is
     * present only on the Secure SIO: reads back stored bits there,
     * 0 in the NS bank. */
    case 0x180:
    case 0x184:
        if (!membus_rp2350_mode) return 0;
        return ns_bank ? sio_doorbell_in_ns[(core_id == CORE0) ? CORE1 : CORE0]
                       : sio_doorbell_in[(core_id == CORE0) ? CORE1 : CORE0];
    case 0x188:
    case 0x18C:
        if (!membus_rp2350_mode) return 0;
        return ns_bank ? sio_doorbell_in_ns[core_id]
                       : sio_doorbell_in[core_id];
    case 0x190:
        return (membus_rp2350_mode && !ns_bank) ? sio_peri_nonsec[core_id] : 0;
    case 0x1C0: /* TMDS_CTRL */
        if (!membus_rp2350_mode || !sio_peri_access_ok(core_id, 5, ns_bank))
            return 0;
        return sio_tmds_ctrl[core_id];
    case 0x1C4: /* TMDS_WDATA is WO */
        return 0;
    case 0x1C8: /* TMDS_PEEK_SINGLE: advance disparity, no colour shift */
        if (!membus_rp2350_mode || !sio_peri_access_ok(core_id, 5, ns_bank))
            return 0;
        return tmds_encode_single(core_id, sio_tmds_wdata[core_id]);
    case 0x1CC: { /* TMDS_POP_SINGLE: also shift colour register */
        if (!membus_rp2350_mode || !sio_peri_access_ok(core_id, 5, ns_bank))
            return 0;
        uint32_t r = tmds_encode_single(core_id, sio_tmds_wdata[core_id]);
        uint32_t amt = tmds_pix_shift_amount(sio_tmds_ctrl[core_id]);
        if (amt) sio_tmds_wdata[core_id] >>= amt;
        return r;
    }
    case 0x1D0: case 0x1D8: case 0x1E0: { /* TMDS_PEEK_DOUBLE_L0/L1/L2 */
        if (!membus_rp2350_mode || !sio_peri_access_ok(core_id, 5, ns_bank))
            return 0;
        int lane = (offset - 0x1D0) / 8;
        return tmds_encode_double(core_id, sio_tmds_wdata[core_id], lane);
    }
    case 0x1D4: case 0x1DC: case 0x1E4: { /* TMDS_POP_DOUBLE_L0/L1/L2 */
        if (!membus_rp2350_mode || !sio_peri_access_ok(core_id, 5, ns_bank))
            return 0;
        int lane = (offset - 0x1D4) / 8;
        uint32_t ctrl = sio_tmds_ctrl[core_id];
        uint32_t r = tmds_encode_double(core_id, sio_tmds_wdata[core_id], lane);
        uint32_t amt = tmds_pix_shift_amount(ctrl);
        if (!(ctrl & (1u << 27))) amt = (amt * 2u) & 31u;
        if (amt) sio_tmds_wdata[core_id] >>= amt;
        return r;
    }
    case SIO_SPINLOCK_ST_OFFSET:
        return sio_spinlock_state_bitmap_bank(ns_bank);
    case SIO_DIV_UDIVIDEND_OFFSET:
    case SIO_DIV_UDIVISOR_OFFSET:
    case SIO_DIV_SDIVIDEND_OFFSET:
    case SIO_DIV_SDIVISOR_OFFSET:
    case SIO_DIV_QUOTIENT_OFFSET:
    case SIO_DIV_REMAINDER_OFFSET:
    case SIO_DIV_CSR_OFFSET:
        return sio_read_divider(offset);
    default:
        return 0;
    }
}

/* SIO bank for an address in the SIO windows (RP2350 only):
 * mirror-window address => NS bank; SIO_BASE address => executing
 * world (or the RV shared-bus override). */
static int sio_bank_ns_for_addr(uint32_t addr) {
    if (!membus_rp2350_mode) return 0;
    if (addr >= SIO_NONSEC_BASE) return 1;
    if (sio_bank_override >= 0) return sio_bank_override;
    return tz_core_is_nonsecure() ? 1 : 0;
}

/* Datasheet §3.1.1: NS code accessing the SIO_NONSEC_BASE mirror
 * range generates a bus fault (modelled as drop/read-0 here; the
 * tz_gate above it already faults when SAU attributes the mirror
 * Secure). Suppressed under the RV override (no NS ARM executor). */
static int sio_mirror_access_blocked(uint32_t addr) {
    return membus_rp2350_mode && addr >= SIO_NONSEC_BASE &&
           sio_bank_override < 0 && tz_core_is_nonsecure();
}

/* ========================================================================
 * Single-Core Memory Access Functions
 * ======================================================================== */

void mem_write32(uint32_t addr, uint32_t val) {
    if (__builtin_expect(gdb.active, 0))
        gdb_check_watchpoint_write(addr, 4);
    /* DWT->ITM sampling point (ACTION=0b11 PC/value forms): gate on
     * the armed flag so the untraced path is one predictable branch;
     * PC is cpu.r[15] (the executing instruction), value is the
     * write data. */
    if (__builtin_expect(dwt_itm_any_armed, 0))
        dwt_observe_data_access(get_active_core(), addr, 4, 1,
                                cpu.r[15], val);

    /* Exclusive monitor: a store clears the other core's reservation */
    arm_excl_observe_store(get_active_core(), addr);

    /* SRAM alias translation (0x21xxxxxx -> 0x20xxxxxx) */
    addr = sram_alias_translate(addr);

    /* ACCESSCTRL window (RP2350): routed before the TZ gate — the
     * registers are readable by any code and writes are policed by
     * the model itself (Secure-Privileged programming rules). */
    if (membus_rp2350_mode && accessctrl_match(addr)) {
        uint32_t alias = addr & 0x3000u;
        uint32_t off = (addr & ~0x3000u) - ACCESSCTRL_BASE_AC;
        if (alias == 0x2000u) accessctrl_write32(off, accessctrl_read32(off) | val);
        else if (alias == 0x3000u) accessctrl_write32(off, accessctrl_read32(off) & ~val);
        else if (alias == 0x1000u) accessctrl_write32(off, accessctrl_read32(off) ^ val);
        else accessctrl_write32(off, val);
        return;
    }
    /* CPACR_NS alias (0xE002ED88): explicit NS-bank access, routed
     * before the gate (the E002 PPB-alias window is otherwise
     * unmodeled; reach the nvic switch with the alias address). */
    if (membus_rp2350_mode && addr == SCB_CPACR_NS) {
        nvic_write_register(addr, val);
        return;
    }
    if (tz_gate(addr)) return;

    /* XIP SRAM window first: on RP2350, 0x13FFC000 falls inside the
     * legacy 0x13000000 flash-mirror range below, which must not
     * preempt the cache-as-SRAM decode. */
    {
        uint32_t offset;
        if (xip_sram_offset(addr, &offset)) {
            memcpy(&xip_sram[offset], &val, 4);
            icache_invalidate_addr(addr);
            jit_invalidate_addr(addr);
            return;
        }
    }

    /* Fast path: RAM writes are the most common case */
    if (addr >= active_ram_base && addr < active_ram_base + active_ram_size) {
        uint32_t offset = addr - active_ram_base;
        memcpy(&get_ram()[offset], &val, 4);
        icache_invalidate_addr(addr);
        jit_invalidate_addr(addr);
        if (__builtin_expect(watch_count > 0, 0)) watch_check_write(addr, val, 4);
        if (__builtin_expect(mem_heatmap_enabled, 0)) mem_heatmap_record_write(addr);
        return;
    }

    /* PSRAM XIP window (RP2350 QMI CS1, 0x11000000+): writes gated by
     * XIP_CTRL.WRITABLE_M1 (SDK psram init sets it); reads beyond the
     * configured PSRAM size return dropped/zero. */
    if (qdev_psram_size() &&
        ((addr >= QDEV_PSRAM_XIP_BASE && addr < QDEV_PSRAM_XIP_BASE + QDEV_PSRAM_XIP_MAX) ||
         (addr >= QDEV_PSRAM_XIP_BASE2 && addr < QDEV_PSRAM_XIP_BASE2 + QDEV_PSRAM_XIP_MAX))) {
        if (qdev_writable_m1() && qdev_psram_contains(addr)) {
            uint32_t off = addr - (addr >= QDEV_PSRAM_XIP_BASE2 ? QDEV_PSRAM_XIP_BASE2 : QDEV_PSRAM_XIP_BASE);
            uint32_t n = 4;
            if (off + n > qdev_psram_size()) n = qdev_psram_size() - off;
            memcpy(qdev_psram_data() + off, &val, n);
        }
        return;
    }

    /* Writes to XIP flash (and uncached aliases) are ignored, but a
     * cacheable-alias write invalidates the cache line (datasheet). */
    if (addr >= FLASH_BASE && addr < FLASH_BASE + qdev_flash_window_size()) {
        xip_cache_invalidate_line(addr);
        return;
    }
    if (addr >= XIP_NOALLOC_BASE && addr < XIP_NOALLOC_BASE + qdev_flash_window_size()) return;
    if (addr >= XIP_NOCACHE_BASE && addr < XIP_NOCACHE_BASE + qdev_flash_window_size()) return;
    if (addr >= XIP_NOCACHE_NOALLOC && addr < XIP_NOCACHE_NOALLOC + qdev_flash_window_size()) return;
    /* RP2350: 0x14000000 is the nocache-noalloc XIP alias window
     * (flash), NOT XIP_CTRL (moved to APB 0x400C8000). Writes ignored. */
    if (membus_rp2350_mode && addr >= 0x14000000 && addr < 0x14000000 + qdev_flash_window_size()) return;

    /* RP2350 XIP_CTRL (0x400C8000, incl. atomic aliases): WRITABLE_M1
     * gates PSRAM writes. The SDK sets it via hw_set_bits, i.e. a store
     * to the SET alias (0x400CA000); a plain-range check alone missed
     * that store, WRITABLE_M1 never latched, and every PSRAM XIP write
     * was dropped (PSRAM-heap objects silently corrupt: PicoPeanutGB's
     * RomLister DIR failed FatFs validate()). Apply alias RMW. */
    if (membus_rp2350_mode && (addr & ~0x3000u) >= 0x400C8000u &&
        (addr & ~0x3000u) < 0x400C8020u) {
        uint32_t off = (addr & ~0x3000u) & 0xFFFu;
        uint32_t alias = addr & 0x3000u;
        uint32_t cur = qdev_xip_ctrl_read32(off);
        uint32_t nv = (alias == 0x1000u) ? (cur ^ val) :
                      (alias == 0x2000u) ? (cur | val) :
                      (alias == 0x3000u) ? (cur & ~val) : val;
        qdev_xip_ctrl_write32(off, nv);
        return;
    }

    /* RP2350 QMI (0x400D0000): direct-mode flash/PSRAM + M0/M1 regs */
    if (membus_rp2350_mode && addr >= 0x400D0000u && addr < 0x400D1000u) {
        qdev_qmi_write32(addr - 0x400D0000u, val);
        return;
    }

    /* RP2350 QMI (0x400D0000): direct-mode flash/PSRAM + M0/M1 regs */
    if (membus_rp2350_mode && addr >= 0x400D0000u && addr < 0x400D1000u) {
        qdev_qmi_write32(addr - 0x400D0000u, val);
        return;
    }

    /* XIP cache control registers */
    if (addr >= XIP_CTRL_BASE && addr < XIP_CTRL_BASE + 0x20) {
        xip_ctrl_write(addr - XIP_CTRL_BASE, val);
        return;
    }

    /* XIP SRAM (cache as SRAM) */
    {
        uint32_t offset;
        if (xip_sram_offset(addr, &offset)) {
            memcpy(&xip_sram[offset], &val, 4);
            icache_invalidate_addr(addr);
            jit_invalidate_addr(addr);
            return;
        }
    }

    /* XIP SSI registers (including atomic aliases: XOR +0x1000, SET +0x2000, CLR +0x3000) */
    if (addr >= XIP_SSI_BASE && addr < XIP_SSI_BASE + 0x4000) {
        uint32_t alias = (addr - XIP_SSI_BASE) & 0x3000;
        uint32_t offset = (addr - XIP_SSI_BASE) & 0xFFF;
        if (alias == 0x0000) {
            xip_ssi_write(offset, val);
        } else if (offset == XIP_SSI_DR0_OFFSET) {
            /* M3: DR0 is a FIFO (read pops RX, write pushes TX) — atomic
             * aliases must not RMW it; treat as a direct write. */
            xip_ssi_write(offset, val);
        } else if (alias == 0x2000) {  /* SET */
            uint32_t cur = xip_ssi_read(offset);
            xip_ssi_write(offset, cur | val);
        } else if (alias == 0x3000) {  /* CLR */
            uint32_t cur = xip_ssi_read(offset);
            xip_ssi_write(offset, cur & ~val);
        } else {  /* XOR 0x1000 */
            uint32_t cur = xip_ssi_read(offset);
            xip_ssi_write(offset, cur ^ val);
        }
        return;
    }

    /* (RAM handled in fast path above) */

    /* UART registers (including atomic aliases) */
    {
        int uart_num = uart_match(addr);
        if (uart_num >= 0) {
            uint32_t alias = addr & 0x3000;
            uint32_t offset = (addr & 0xFFF);
            if (alias == 0x0000) {
                uart_write32(uart_num, offset, val);
            } else if (alias == 0x2000) {  /* SET */
                uint32_t cur = uart_read32(uart_num, offset);
                uart_write32(uart_num, offset, cur | val);
            } else if (alias == 0x3000) {  /* CLR */
                uint32_t cur = uart_read32(uart_num, offset);
                uart_write32(uart_num, offset, cur & ~val);
            } else {  /* XOR 0x1000 */
                uint32_t cur = uart_read32(uart_num, offset);
                uart_write32(uart_num, offset, cur ^ val);
            }
            return;
        }
    }

    /* NVIC registers (0xE000E000 - 0xE000EFFF) */
    if (addr >= NVIC_BASE && addr < NVIC_BASE + 0x1000) {
        nvic_write_register(addr, val);
        return;
    }

    /* RP2350 TIMER0/TIMER1 writes (M33/RV32). Mirrors the read routing:
     * checked FIRST so the shifted RP2350 map wins over the legacy
     * RP2040 TIMER_BASE offsets (see read path). */
    if (membus_rp2350_mode && membus_rp2350_periph) {
        uint32_t tbase = addr & ~0x3FFFu;
        if ((tbase == 0x400B0000u || tbase == 0x400B8000u) &&
            (addr & 0xFFFu) < 0x100) {
            rp2350_periph_write32(
                (rp2350_periph_state_t *)membus_rp2350_periph, addr, val);
            return;
        }
    }

    /* Timer registers (including atomic aliases: XOR +0x1000, SET +0x2000, CLR +0x3000) */
    if (addr >= TIMER_BASE && addr < TIMER_BASE + 0x4000) {
        uint32_t alias = (addr - TIMER_BASE) & 0x3000;
        uint32_t reg_addr = TIMER_BASE + ((addr - TIMER_BASE) & 0xFFF);
        if (alias == 0x0000) {
            timer_write32(reg_addr, val);
        } else if (reg_addr == TIMER_INTR) {
            /* M4: INTR is W1C — alias RMW would clear (cur|val) instead of
             * val; route all aliases as a direct W1C write. */
            timer_write32(reg_addr, val);
        } else if (alias == 0x2000) {  /* SET */
            uint32_t cur = timer_read32(reg_addr);
            timer_write32(reg_addr, cur | val);
        } else if (alias == 0x3000) {  /* CLR */
            uint32_t cur = timer_read32(reg_addr);
            timer_write32(reg_addr, cur & ~val);
        } else {  /* XOR 0x1000 */
            uint32_t cur = timer_read32(reg_addr);
            timer_write32(reg_addr, cur ^ val);
        }
        return;
    }

    /* SIO Non-secure bank mirror window (RP2350, datasheet §3.1.1):
     * Secure accesses via SIO_NONSEC_BASE reach the NS bank;
     * NS-executor accesses to the mirror are dropped (bus fault). */
    if (membus_rp2350_mode && addr >= SIO_NONSEC_BASE &&
        addr < SIO_NONSEC_BASE + 0x200) {
        if (sio_mirror_access_blocked(addr)) return;
        uint32_t off = addr - SIO_NONSEC_BASE;
        if (off >= 0x100 && off < 0x180) {
            spinlock_ns_release((off - 0x100) / 4);
            return;
        }
        sio_write32_bank(off, val, 1);
        return;
    }

    /* SIO core-local registers (bank = executing world, RP2350) */
    if (addr >= SIO_BASE && addr < SIO_BASE + 0x100) {
        sio_write32_bank(addr - SIO_BASE, val, sio_bank_ns_for_addr(addr));
        return;
    }

    /* GPIO registers - IO_BANK0 base + atomic alias regions for interrupt registers.
     * Aliases at +0x1000 (XOR), +0x2000 (SET), +0x3000 (CLR) used by hw_set_bits/hw_clear_bits. */
    if (gpio_bus_match(addr)) {
        gpio_write32(addr, val);
        return;
    }

    /* SIO spinlocks (bank-selected: NS executor -> NS locks) */
    if (addr >= SPINLOCK_BASE && addr < SPINLOCK_BASE + SPINLOCK_SIZE * 4) {
        uint32_t lock_num = (addr - SPINLOCK_BASE) / 4;
        if (sio_bank_ns_for_addr(addr))
            spinlock_ns_release(lock_num);
        else
            spinlock_release(lock_num);
        return;
    }

    /* RP2350 SIO extended window 0x180-0x1FF: doorbells + PERI_NONSEC
     * (0x180-0x190), RISCV_SOFTIRQ/MTIME (0x1A0-0x1BC, Secure-only,
     * ignored on this ARM path), TMDS encoder (0x1C0-0x1E4). The
     * whole range is routed through sio_write32_bank so erratum
     * RP2350-E2 spinlock aliasing (writes 0x180..0x1FC) applies. */
    if (membus_rp2350_mode && addr >= SIO_BASE + 0x180 &&
        addr < SIO_BASE + 0x200) {
        sio_write32_bank(addr - SIO_BASE, val, sio_bank_ns_for_addr(addr));
        return;
    }

    /* Clock-domain peripherals (Resets, Clocks, XOSC, PLLs, Watchdog) */
    if (is_clocks_addr(addr)) {
        clocks_write32(addr, val);
        return;
    }

    /* ADC */
    if (is_adc_addr(addr)) {
        adc_write32(addr, val);
        return;
    }

    /* SPI peripherals */
    {
        int spi_num = spi_match(addr);
        if (spi_num >= 0) {
            uint32_t alias = addr & 0x3000;
            uint32_t off = addr & 0xFFF;
            if (alias == 0x0000) {
                spi_write32(spi_num, off, val);
            } else if (alias == 0x2000) {
                spi_write32(spi_num, off, spi_read32(spi_num, off) | val);
            } else if (alias == 0x3000) {
                spi_write32(spi_num, off, spi_read32(spi_num, off) & ~val);
            } else {
                spi_write32(spi_num, off, spi_read32(spi_num, off) ^ val);
            }
            return;
        }
    }

    /* I2C peripherals */
    {
        addr = i2c_remap_rp2350(addr);
        int i2c_num = i2c_match(addr);
        if (i2c_num >= 0) {
            uint32_t alias = addr & 0x3000;
            uint32_t off = addr & 0xFFF;
            if (alias == 0x0000) {
                i2c_write32(i2c_num, off, val);
            } else if (alias == 0x2000) {
                i2c_write32(i2c_num, off, i2c_read32(i2c_num, off) | val);
            } else if (alias == 0x3000) {
                i2c_write32(i2c_num, off, i2c_read32(i2c_num, off) & ~val);
            } else {
                i2c_write32(i2c_num, off, i2c_read32(i2c_num, off) ^ val);
            }
            return;
        }
    }

    /* PWM */
    if (pwm_match(addr)) {
        uint32_t alias = addr & 0x3000;
        uint32_t off = addr & 0xFFF;
        if (alias == 0x0000) {
            pwm_write32(off, val);
        } else if (alias == 0x2000) {
            pwm_write32(off, pwm_read32(off) | val);
        } else if (alias == 0x3000) {
            pwm_write32(off, pwm_read32(off) & ~val);
        } else {
            pwm_write32(off, pwm_read32(off) ^ val);
        }
        return;
    }

    /* DMA controller */
    if (dma_match(addr)) {
        uint32_t alias = addr & 0x3000;
        uint32_t off = addr & 0xFFF;
        if (alias == 0x0000) {
            dma_write32(off, val);
        } else if (alias == 0x2000) {
            dma_write32(off, dma_read32(off) | val);
        } else if (alias == 0x3000) {
            dma_write32(off, dma_read32(off) & ~val);
        } else {
            dma_write32(off, dma_read32(off) ^ val);
        }
        return;
    }

    /* PIO */
    {
        int pio_num = pio_match(addr);
        if (pio_num >= 0) {
            uint32_t alias = addr & 0x3000;
            uint32_t off = addr & 0xFFF;
            if (alias == 0x0000) {
                pio_write32(pio_num, off, val);
            } else if (alias == 0x2000) {
                pio_write32(pio_num, off, pio_read32(pio_num, off) | val);
            } else if (alias == 0x3000) {
                pio_write32(pio_num, off, pio_read32(pio_num, off) & ~val);
            } else {
                pio_write32(pio_num, off, pio_read32(pio_num, off) ^ val);
            }
            return;
        }
    }

    /* USB controller */
    if (usb_match(addr)) {
        usb_write32(addr, val);
        return;
    }

    /* RTC */
    if (rtc_match(addr)) {
        uint32_t alias = addr & 0x3000;
        uint32_t off = addr & 0xFFF;
        if (alias == 0x0000) {
            rtc_write32(off, val);
        } else if (alias == 0x2000) {
            rtc_write32(off, rtc_read32(off) | val);
        } else if (alias == 0x3000) {
            rtc_write32(off, rtc_read32(off) & ~val);
        } else {
            rtc_write32(off, rtc_read32(off) ^ val);
        }
        return;
    }

    /* SYSINFO (read-only, writes ignored) */
    if (addr >= SYSINFO_BASE && addr < SYSINFO_BASE + 0x4000) return;

    /* IO_QSPI registers (including atomic aliases) */
    if (io_qspi_match(addr)) {
        uint32_t alias = addr & 0x3000;
        uint32_t offset = addr & 0xFFF;
        if (alias == 0x0000) {
            io_qspi_write(offset, val);
        } else if (alias == 0x2000) {
            io_qspi_write(offset, io_qspi_read(offset) | val);
        } else if (alias == 0x3000) {
            io_qspi_write(offset, io_qspi_read(offset) & ~val);
        } else {
            io_qspi_write(offset, io_qspi_read(offset) ^ val);
        }
        return;
    }

    /* PADS_QSPI registers (including atomic aliases) */
    if (pads_qspi_match(addr)) {
        uint32_t alias = addr & 0x3000;
        uint32_t offset = addr & 0xFFF;
        if (alias == 0x0000) {
            pads_qspi_write(offset, val);
        } else if (alias == 0x2000) {
            pads_qspi_write(offset, pads_qspi_read(offset) | val);
        } else if (alias == 0x3000) {
            pads_qspi_write(offset, pads_qspi_read(offset) & ~val);
        } else {
            pads_qspi_write(offset, pads_qspi_read(offset) ^ val);
        }
        return;
    }

    /* BUSCTRL */
    if (busctrl_match(addr)) {
        uint32_t alias = addr & 0x3000;
        uint32_t offset = addr & 0xFFF;
        if (alias == 0x0000) {
            busctrl_write(offset, val);
        } else if (alias == 0x2000) {
            busctrl_write(offset, busctrl_read(offset) | val);
        } else if (alias == 0x3000) {
            busctrl_write(offset, busctrl_read(offset) & ~val);
        } else {
            busctrl_write(offset, busctrl_read(offset) ^ val);
        }
        return;
    }

    /* VREG_AND_CHIP_RESET (0x40064000) */
    if (vreg_match(addr)) {
        uint32_t alias = addr & 0x3000;
        uint32_t offset = addr & 0xFFF;
        if (alias == 0x0000) {
            vreg_write(offset, val);
        } else if (alias == 0x2000) {
            vreg_write(offset, vreg_read(offset) | val);
        } else if (alias == 0x3000) {
            vreg_write(offset, vreg_read(offset) & ~val);
        } else {
            vreg_write(offset, vreg_read(offset) ^ val);
        }
        return;
    }

    /* SYSCFG (0x40004000) */
    if (syscfg_match(addr)) {
        uint32_t alias = addr & 0x3000;
        uint32_t offset = addr & 0xFFF;
        if (alias == 0x0000) {
            syscfg_write(offset, val);
        } else if (alias == 0x2000) {
            syscfg_write(offset, syscfg_read(offset) | val);
        } else if (alias == 0x3000) {
            syscfg_write(offset, syscfg_read(offset) & ~val);
        } else {
            syscfg_write(offset, syscfg_read(offset) ^ val);
        }
        return;
    }

    /* TBMAN (0x4006C000) */
    if (tbman_match(addr)) {
        tbman_write(addr & 0xFFF, val);
        return;
    }

    /* RP2350-specific peripherals (both shared stubs and M33-mode routing) */
    if (sha256_match(addr)) {
        uint32_t soff = addr & 0xFFF;
        uint32_t salias = addr & 0x3000;
        /* CSR is configured with hw_set_bits/hw_clear_bits (SET/CLR
         * atomic aliases) by the SDK: resolve the alias RMW against the
         * current CSR here, as the rp2350_periph path does generically.
         * WDATA writes are never aliased (data, not a config register). */
        if (soff == SHA256_CSR && salias != 0) {
            uint32_t cur = sha256_read(soff);
            val = (salias == 0x2000) ? (cur | val) :
                  (salias == 0x3000) ? (cur & ~val) : (cur ^ val);
        }
        sha256_write(soff, val);
        return;
    }
    if (hstx_match(addr)) {
        uint32_t base = addr & ~0x3000u;
        if (base >= HSTX_FIFO_BASE && base < HSTX_FIFO_BASE + HSTX_FIFO_SIZE)
            hstx_fifo_write(addr & 0xFFF, val);
        else
            hstx_write(addr & 0xFFF, val);
        return;
    }
    if (trng_match(addr)) { trng_write(addr & 0xFFF, val); return; }
    if (otp_match(addr)) { otp_write(addr & 0xFFF, val); return; }
    if (etm_match(addr)) { etm_write(addr, val); return; }
    if (dwt_match(addr)) { dwt_write(addr, val); return; }
    if (itm_match(addr)) { itm_write(addr, val, 4); return; }
    if (stubwin_match(addr)) { stubwin_write(addr, val); return; }
    if (ticks_match(addr)) { ticks_write(addr & 0xFFF, val); return; }

    /* RP2350 M33 mode: route RP2350-specific peripherals */
    if (membus_rp2350_mode && get_rp2350_periph()) {
        if (rp2350_periph_match(addr)) {
            rp2350_periph_write32(get_rp2350_periph(), addr, val);
            return;
        }
    }

    /* ROM area writes (0x00000000-0x00007FFF) — silently ignore */
    if (addr < 0x00008000) return;

    /* RP2350 ROM alias at 0x08000000 — silently ignore writes */
    if (membus_rp2350_mode && addr >= 0x08000000 && addr < 0x08000000 + ROM_SIZE)
        return;

    /* Stub out other peripheral writes for now. */
    if (addr >= 0x40000000 && addr < 0x50000000) {
        if (mem_debug_unmapped)
            fprintf(stderr, "[MEM] unmapped write32: 0x%08X = 0x%08X\n", addr, val);
        mem_raise_busfault(addr, 1);
        return;
    }
    if ((addr >= SIO_BASE && addr < SIO_BASE + 0x1000) ||
        (addr >= SIO_NONSEC_BASE && addr < SIO_NONSEC_BASE + 0x1000)) {
        if (mem_debug_unmapped)
            fprintf(stderr, "[MEM] unmapped SIO write32: 0x%08X = 0x%08X\n", addr, val);
        return;
    }

    if (mem_debug_unmapped)
        fprintf(stderr, "[MEM] unmapped write32: 0x%08X = 0x%08X\n", addr, val);
    mem_raise_busfault(addr, 1);
}

void mem_write16(uint32_t addr, uint16_t val) {
    if (__builtin_expect(gdb.active, 0))
        gdb_check_watchpoint_write(addr, 2);
    if (__builtin_expect(dwt_itm_any_armed, 0))
        dwt_observe_data_access(get_active_core(), addr, 2, 1,
                                cpu.r[15], val);
    arm_excl_observe_store(get_active_core(), addr);
    addr = sram_alias_translate(addr);
    if (tz_gate(addr)) return;
    /* ITM stimulus ports are size-sensitive (packet size = access
     * size): route halfword writes here, the 32-bit path cannot. */
    if (itm_match(addr)) { itm_write(addr, val, 2); return; }

    /* SHA-256 WDATA accepts halfword writes (little-endian assembly
     * into message words; datasheet), incl. DMA-fed byte/half streams. */
    if (sha256_match(addr) && (addr & 0xFFF) == SHA256_WDATA) {
        sha256_wdata_write_sub(val, 2);
        return;
    }

    /* XIP SRAM window first (see mem_write32). */
    {
        uint32_t offset;
        if (xip_sram_offset(addr, &offset)) {
            memcpy(&xip_sram[offset], &val, 2);
            icache_invalidate_addr(addr);
            jit_invalidate_addr(addr);
            return;
        }
    }

    /* PSRAM XIP window (RP2350 QMI CS1, 0x11000000+): subword accesses
     * take the same WRITABLE_M1 gate as the 32-bit path (mem_write32).
     * Without this branch, byte/halfword STRB/STRH to PSRAM were
     * silently dropped: TLSF-backed guest heaps (pico-lutionX dx_heap
     * Header) store their per-block header fields with byte stores, so
     * the fields stayed at the 0xFF memset fill, the pool field read
     * back 0xFF, and dx_free took the RefBlock recursion path on
     * interior pointers -- walking a string pointer as a child count
     * until the stack overwrote the malloc spinlock ticket
     * (pico-lutionX early spinlock deadlock, Campaign C). */
    if (qdev_psram_size() &&
        ((addr >= QDEV_PSRAM_XIP_BASE && addr < QDEV_PSRAM_XIP_BASE + QDEV_PSRAM_XIP_MAX) ||
         (addr >= QDEV_PSRAM_XIP_BASE2 && addr < QDEV_PSRAM_XIP_BASE2 + QDEV_PSRAM_XIP_MAX))) {
        if (qdev_writable_m1() && qdev_psram_contains(addr)) {
            uint32_t off = addr - (addr >= QDEV_PSRAM_XIP_BASE2 ? QDEV_PSRAM_XIP_BASE2 : QDEV_PSRAM_XIP_BASE);
            uint32_t n = 2;
            if (off + n > qdev_psram_size()) n = qdev_psram_size() - off;
            memcpy(qdev_psram_data() + off, &val, n);
        }
        return;
    }

    if (addr >= FLASH_BASE && addr < FLASH_BASE + qdev_flash_window_size()) {
        xip_cache_invalidate_line(addr);
        return;
    }

    /* XIP SRAM */
    {
        uint32_t offset;
        if (xip_sram_offset(addr, &offset)) {
            memcpy(&xip_sram[offset], &val, 2);
            icache_invalidate_addr(addr);
            jit_invalidate_addr(addr);
            return;
        }
    }

    if (addr >= active_ram_base && addr < active_ram_base + active_ram_size) {
        uint32_t offset = addr - active_ram_base;
        memcpy(&get_ram()[offset], &val, 2);
        icache_invalidate_addr(addr);
        jit_invalidate_addr(addr);
        return;
    }

    /* NVIC registers - align to 32-bit boundary for subword access */
    if (addr >= NVIC_BASE && addr < NVIC_BASE + 0x1000) {
        uint32_t addr32 = addr & ~0x3;
        uint32_t current = nvic_read_register(addr32);
        uint8_t offset = addr & 0x3;
        uint32_t mask = 0xFFFF << (offset * 8);
        uint32_t new_val = (current & ~mask) | ((uint32_t)val << (offset * 8));
        nvic_write_register(addr32, new_val);
        return;
    }

    /* USB DPRAM/registers - subword access support */
    if (usb_match(addr)) {
        uint32_t a32 = addr & ~0x3;
        uint32_t cur = usb_read32(a32);
        uint32_t bo = addr & 0x2;  /* halfword offset: 0 or 2 */
        uint32_t mask = 0xFFFF << (bo * 8);
        uint32_t new_val = (cur & ~mask) | ((uint32_t)val << (bo * 8));
        usb_write32(a32, new_val);
        return;
    }

    /* GPIO (H7: read-modify-write for subword, don't clobber) */
    if (gpio_bus_match(addr)) {
        uint32_t a32 = addr & ~0x3u;
        if (a32 >= SIO_BASE_GPIO && a32 < SIO_BASE_GPIO + 0x4000u)
            a32 = SIO_BASE_GPIO + ((a32 - SIO_BASE_GPIO) & 0xFFFu); /* canonicalize SIO alias: RMW already merged */
        uint32_t cur = gpio_read32(a32);
        uint32_t bo = addr & 0x2u;  /* 0 or 2 */
        uint32_t mask = 0xFFFFu << (bo * 8u);
        uint32_t new_val = (cur & ~mask) | ((uint32_t)val << (bo * 8u));
        gpio_write32(a32, new_val);
        return;
    }

    /* UART registers: DR writes push TX (low byte only, no RMW read that
     * would pop RX); other registers RMW like GPIO. */
    {
        int uart_num = uart_match(addr);
        if (uart_num >= 0) {
            uint32_t off = addr & 0xFFFu;
            uint32_t bo = addr & 0x2u;
            if (off < 4u) {
                uart_write32(uart_num, 0u, (uint32_t)val & 0xFFu);
            } else {
                uint32_t cur = uart_read32(uart_num, off);
                uint32_t mask = 0xFFFFu << (bo * 8u);
                uart_write32(uart_num, off, (cur & ~mask) | ((uint32_t)val << (bo * 8u)));
            }
            return;
        }
    }

    /* SPI registers: DR writes push one frame (width follows CR0.DSS
     * in spi_write32 — pass the full 16-bit halfword through; the old
     * low-byte-only split desyncs 16-bit guests, pico-eth VERSIONR
     * reads 0xFF... on M0+/M33 and eth.begin fails). Other registers
     * RMW like GPIO. */
    {
        int spi_num = spi_match(addr);
        if (spi_num >= 0) {
            uint32_t off = addr & 0xFFFu;
            uint32_t bo = addr & 0x2u;
            if (off == SPI_SSPDR) {
                spi_write32(spi_num, off, bo ? ((uint32_t)val & 0xFFFF0000u) >> 16
                                             : (uint32_t)val & 0xFFFFu);
            } else {
                uint32_t cur = spi_read32(spi_num, off);
                uint32_t mask = 0xFFFFu << (bo * 8u);
                spi_write32(spi_num, off, (cur & ~mask) | ((uint32_t)val << (bo * 8u)));
            }
            return;
        }
    }

    /* DMA controller (byte/halfword path — the W6300 Arduino driver does
     * 8-bit DMA into PIO TXF; without this the QSPI command stream never
     * lands and the driver wedges). */
    if (dma_match(addr)) {
        uint32_t a32 = addr & ~0x3u;
        uint32_t cur = dma_read32(a32 & 0xFFFu);
        uint32_t bo = addr & 0x3u;
        uint32_t mask8 = 0xFFu << (bo * 8u);
        dma_write32(a32 & 0xFFFu, (cur & ~mask8) | ((uint32_t)val << (bo * 8u)));
        return;
    }

    /* PIO (byte path — DMA-fed TXF command/data bytes for the W6300
     * PIO-QSPI program). */
    {
        int pio_num = pio_match(addr);
        if (pio_num >= 0) {
            uint32_t a32 = addr & ~0x3u;
            uint32_t off = a32 & 0xFFFu;
            uint32_t cur = pio_read32(pio_num, off);
            uint32_t bo = addr & 0x3u;
            uint32_t mask8 = 0xFFu << (bo * 8u);
            pio_write32(pio_num, off, (cur & ~mask8) | ((uint32_t)val << (bo * 8u)));
            return;
        }
    }

    /* SIO: read-modify-write via the 32-bit path (dual-path parity). */
    if (addr >= SIO_BASE && addr < SIO_BASE + 0x1000) {
        uint32_t a32 = addr & ~3u;
        uint32_t cur = mem_read32(a32);
        uint32_t bo = addr & 2u;
        uint32_t mask = 0xFFFFu << (bo * 8u);
        mem_write32(a32, (cur & ~mask) | ((uint32_t)val << (bo * 8u)));
        return;
    }

    /* Stub out peripheral writes for now. */
    if (addr >= 0x40000000 && addr < 0x50000000) return;   /* APB/AHB peripherals */
}

void mem_write8(uint32_t addr, uint8_t val) {
    if (__builtin_expect(gdb.active, 0))
        gdb_check_watchpoint_write(addr, 1);
    if (__builtin_expect(dwt_itm_any_armed, 0))
        dwt_observe_data_access(get_active_core(), addr, 1, 1,
                                cpu.r[15], val);
    arm_excl_observe_store(get_active_core(), addr);
    addr = sram_alias_translate(addr);
    if (tz_gate(addr)) return;
    /* ITM stimulus: byte writes are the printf-style common case. */
    if (itm_match(addr)) { itm_write(addr, val, 1); return; }

    /* SHA-256 WDATA accepts byte writes (little-endian assembly into
     * message words; the SDK DMA path streams bytes here). */
    if (sha256_match(addr) && (addr & 0xFFF) == SHA256_WDATA) {
        sha256_wdata_write_sub(val, 1);
        return;
    }

    /* XIP SRAM window first (see mem_write32). */
    {
        uint32_t offset;
        if (xip_sram_offset(addr, &offset)) {
            xip_sram[offset] = val;
            icache_invalidate_addr(addr);
            jit_invalidate_addr(addr);
            return;
        }
    }

    /* PSRAM XIP window (see mem_write32) */
    if (qdev_psram_size() &&
        ((addr >= QDEV_PSRAM_XIP_BASE && addr < QDEV_PSRAM_XIP_BASE + QDEV_PSRAM_XIP_MAX) ||
         (addr >= QDEV_PSRAM_XIP_BASE2 && addr < QDEV_PSRAM_XIP_BASE2 + QDEV_PSRAM_XIP_MAX))) {
        if (qdev_writable_m1() && qdev_psram_contains(addr)) {
            uint32_t off = addr - (addr >= QDEV_PSRAM_XIP_BASE2 ? QDEV_PSRAM_XIP_BASE2 : QDEV_PSRAM_XIP_BASE);
            qdev_psram_data()[off] = val;
        }
        return;
    }

    if (addr >= FLASH_BASE && addr < FLASH_BASE + qdev_flash_window_size()) {
        xip_cache_invalidate_line(addr);
        return;  /* Flash writes ignored */
    }

    /* PSRAM XIP window (RP2350 QMI CS1, 0x11000000+): subword accesses
     * take the same WRITABLE_M1 gate as the 32-bit path (mem_write32).
     * Without this branch, byte/halfword STRB/STRH to PSRAM were
     * silently dropped: TLSF-backed guest heaps (pico-lutionX dx_heap
     * Header) store their per-block header fields with byte stores, so
     * the fields stayed at the 0xFF memset fill, the pool field read
     * back 0xFF, and dx_free took the RefBlock recursion path on
     * interior pointers -- walking a string pointer as a child count
     * until the stack overwrote the malloc spinlock ticket
     * (pico-lutionX early spinlock deadlock, Campaign C). */
    if (qdev_psram_size() &&
        ((addr >= QDEV_PSRAM_XIP_BASE && addr < QDEV_PSRAM_XIP_BASE + QDEV_PSRAM_XIP_MAX) ||
         (addr >= QDEV_PSRAM_XIP_BASE2 && addr < QDEV_PSRAM_XIP_BASE2 + QDEV_PSRAM_XIP_MAX))) {
        if (qdev_writable_m1() && qdev_psram_contains(addr)) {
            uint32_t off = addr - (addr >= QDEV_PSRAM_XIP_BASE2 ? QDEV_PSRAM_XIP_BASE2 : QDEV_PSRAM_XIP_BASE);
            uint32_t n = 1;
            if (off + n > qdev_psram_size()) n = qdev_psram_size() - off;
            memcpy(qdev_psram_data() + off, &val, n);
        }
        return;
    }

    /* XIP SRAM */
    {
        uint32_t offset;
        if (xip_sram_offset(addr, &offset)) {
            xip_sram[offset] = val;
            icache_invalidate_addr(addr);
            jit_invalidate_addr(addr);
            return;
        }
    }

    if (addr >= active_ram_base && addr < active_ram_base + active_ram_size) {
        get_ram()[addr - active_ram_base] = val;
        icache_invalidate_addr(addr);
        jit_invalidate_addr(addr);
        return;
    }

    /* USB DPRAM/registers - subword access support */
    if (usb_match(addr)) {
        uint32_t a32 = addr & ~0x3;
        uint32_t cur = usb_read32(a32);
        uint32_t bo = addr & 0x3;
        uint32_t mask8 = 0xFF << (bo * 8);
        uint32_t new_val = (cur & ~mask8) | ((uint32_t)val << (bo * 8));
        usb_write32(a32, new_val);
        return;
    }

    /* NVIC registers - align to 32-bit boundary for byte access */
    if (addr >= NVIC_BASE && addr < NVIC_BASE + 0x1000) {
        uint32_t addr32 = addr & ~0x3;
        uint32_t current = nvic_read_register(addr32);
        uint8_t offset = addr & 0x3;
        uint32_t mask = 0xFF << (offset * 8);
        uint32_t new_val = (current & ~mask) | ((uint32_t)val << (offset * 8));
        nvic_write_register(addr32, new_val);
        return;
    }

    /* GPIO (H7: read-modify-write for byte) */
    if (gpio_bus_match(addr)) {
        uint32_t a32 = addr & ~0x3u;
        if (a32 >= SIO_BASE_GPIO && a32 < SIO_BASE_GPIO + 0x4000u)
            a32 = SIO_BASE_GPIO + ((a32 - SIO_BASE_GPIO) & 0xFFFu); /* canonicalize SIO alias: RMW already merged */
        uint32_t cur = gpio_read32(a32);
        uint32_t bo = addr & 0x3u;
        uint32_t mask8 = 0xFFu << (bo * 8u);
        uint32_t new_val = (cur & ~mask8) | ((uint32_t)val << (bo * 8u));
        gpio_write32(a32, new_val);
        return;
    }

    /* UART registers: DR writes push TX (same no-RMW rule as halfword). */
    {
        int uart_num = uart_match(addr);
        if (uart_num >= 0) {
            uint32_t off = addr & 0xFFFu;
            uint32_t bo = addr & 0x3u;
            if (off < 4u) {
                uart_write32(uart_num, 0u, (uint32_t)val & 0xFFu);
            } else {
                uint32_t a32 = off & ~0x3u;
                uint32_t cur = uart_read32(uart_num, a32);
                uint32_t mask8 = 0xFFu << (bo * 8u);
                uart_write32(uart_num, a32, (cur & ~mask8) | ((uint32_t)val << (bo * 8u)));
            }
            return;
        }
    }

    /* PIO (byte path — DMA-fed TXF command/data bytes for the W6300
     * PIO-QSPI program). mem_write16 already routes the paired
     * halfword lane; mem_write8 must hit the same byte lane here —
     * the DMA engine's size-8 path calls mem_write8 for every QSPI
     * stream byte. */
    {
        int pio_num = pio_match(addr);
        if (pio_num >= 0) {
            uint32_t a32 = addr & ~0x3u;
            uint32_t off = a32 & 0xFFFu;
            uint32_t cur = pio_read32(pio_num, off);
            uint32_t bo = addr & 0x3u;
            uint32_t mask8 = 0xFFu << (bo * 8u);
            pio_write32(pio_num, off, (cur & ~mask8) | ((uint32_t)val << (bo * 8u)));
            return;
        }
    }

    /* SPI registers: DR writes push one frame (mirror the mem_write16
     * rule — width follows CR0.DSS inside spi_write32). */
    {
        int spi_num = spi_match(addr);
        if (spi_num >= 0) {
            uint32_t off = addr & 0xFFFu;
            if (off == SPI_SSPDR) {
                spi_write32(spi_num, off, (uint32_t)val & 0xFFu);
            } else {
                uint32_t a32 = off & ~0x3u;
                uint32_t cur = spi_read32(spi_num, a32);
                uint32_t bo = addr & 0x3u;
                uint32_t mask8 = 0xFFu << (bo * 8u);
                spi_write32(spi_num, a32, (cur & ~mask8) | ((uint32_t)val << (bo * 8u)));
            }
            return;
        }
    }

    /* SIO: read-modify-write via the 32-bit path (dual-path parity). */
    if (addr >= SIO_BASE && addr < SIO_BASE + 0x1000) {
        uint32_t a32 = addr & ~3u;
        uint32_t cur = mem_read32(a32);
        uint32_t bo = addr & 3u;
        uint32_t mask = 0xFFu << (bo * 8u);
        mem_write32(a32, (cur & ~mask) | ((uint32_t)val << (bo * 8u)));
        return;
    }

    /* Stub out peripheral writes for now. */
    if (addr >= 0x40000000 && addr < 0x50000000) return;   /* APB/AHB peripherals */
}

static uint32_t mem_read32_impl(uint32_t addr) {

    if (__builtin_expect(gdb.active, 0))
        gdb_check_watchpoint_read(addr, 4);
    /* SRAM alias translation */
    addr = sram_alias_translate(addr);

    /* ACCESSCTRL window (RP2350): before the TZ gate, see write path. */
    if (membus_rp2350_mode && accessctrl_match(addr))
        return accessctrl_read32((addr & ~0x3000u) - ACCESSCTRL_BASE_AC);
    /* CPACR_NS alias: see write path */
    if (membus_rp2350_mode && addr == SCB_CPACR_NS)
        return nvic_read_register(addr);
    if (tz_gate(addr)) return 0;

    /* XIP SRAM window first (see mem_write32). */
    {
        uint32_t offset;
        if (xip_sram_offset(addr, &offset)) {
            uint32_t v;
            memcpy(&v, &xip_sram[offset], 4);
            return v;
        }
    }

    /* Fast path: RAM reads are extremely common */
    if (addr >= active_ram_base && addr < active_ram_base + active_ram_size) {
        uint32_t offset = addr - active_ram_base;
        uint32_t val;
        memcpy(&val, &get_ram()[offset], 4);
        if (__builtin_expect(watch_count > 0, 0)) watch_check_read(addr, val, 4);
        if (__builtin_expect(mem_heatmap_enabled, 0)) mem_heatmap_record_read(addr);
        return val;
    }

    /* ROM (0x00000000 - 0x00000FFF) */
    if (addr < ROM_SIZE) {
        return rom_read32(addr);
    }

    /* RP2350 ROM alias at 0x08000000 (Cortex-M33 system address space) */
    if (membus_rp2350_mode && addr >= 0x08000000 && addr < 0x08000000 + ROM_SIZE) {
        return rom_read32(addr - 0x08000000);
    }

    /* PSRAM XIP window (see write path) */
    if (qdev_psram_size() &&
        ((addr >= QDEV_PSRAM_XIP_BASE && addr < QDEV_PSRAM_XIP_BASE + QDEV_PSRAM_XIP_MAX) ||
         (addr >= QDEV_PSRAM_XIP_BASE2 && addr < QDEV_PSRAM_XIP_BASE2 + QDEV_PSRAM_XIP_MAX))) {
        uint32_t val = 0;
        if (qdev_psram_contains(addr))
            memcpy(&val, qdev_psram_data() + (addr - (addr >= QDEV_PSRAM_XIP_BASE2 ? QDEV_PSRAM_XIP_BASE2 : QDEV_PSRAM_XIP_BASE)), 4);
        return val;
    }

    /* XIP flash (and uncached aliases read from same backing store) */
    if (addr >= FLASH_BASE && addr < FLASH_BASE + 0x1000000u) {
        uint32_t offset = (addr - FLASH_BASE) & (qdev_flash_window_size() - 1);
        uint32_t val;
        memcpy(&val, &cpu.flash[offset], 4);
        xip_cache_count_access(addr, 1);
        timing_advance_cycles(2); /* XIP cache-miss class latency */
        return val;
    }
    if (addr >= XIP_NOALLOC_BASE && addr < XIP_NOALLOC_BASE + 0x1000000u) {
        uint32_t offset = (addr - XIP_NOALLOC_BASE) & (qdev_flash_window_size() - 1);
        uint32_t val;
        memcpy(&val, &cpu.flash[offset], 4);
        xip_cache_count_access(addr, 0);
        return val;
    }
    if (addr >= XIP_NOCACHE_BASE && addr < XIP_NOCACHE_BASE + 0x1000000u) {
        uint32_t offset = (addr - XIP_NOCACHE_BASE) & (qdev_flash_window_size() - 1);
        uint32_t val;
        memcpy(&val, &cpu.flash[offset], 4);
        xip_cache_count_access(addr, 0);
        return val;
    }
    if (addr >= XIP_NOCACHE_NOALLOC && addr < XIP_NOCACHE_NOALLOC + 0x1000000u) {
        uint32_t offset = (addr - XIP_NOCACHE_NOALLOC) & (qdev_flash_window_size() - 1);
        uint32_t val;
        memcpy(&val, &cpu.flash[offset], 4);
        xip_cache_count_access(addr, 0);
        return val;
    }

    /* RP2350 XIP_CTRL (0x400C8000; alias reads return the base value) */
    if (membus_rp2350_mode && (addr & ~0x3000u) >= 0x400C8000u &&
        (addr & ~0x3000u) < 0x400C8020u) {
        return qdev_xip_ctrl_read32((addr & ~0x3000u) & 0xFFFu);
    }

    /* RP2350 QMI (0x400D0000) */
    if (membus_rp2350_mode && addr >= 0x400D0000u && addr < 0x400D1000u) {
        return qdev_qmi_read32(addr - 0x400D0000u);
    }

    /* RP2350 nocache-noalloc flash alias at 0x14000000 (see write path).
     * CircuitPython Pico2 reads its flash-resident tables through this
     * window; returning 0/HardFault-adjacent garbage wedged boot. */
    if (membus_rp2350_mode && addr >= 0x14000000 && addr < 0x18000000) {
        uint32_t offset = (addr - 0x14000000) & (qdev_flash_window_size() - 1);
        uint32_t val;
        memcpy(&val, &cpu.flash[offset], 4);
        return val;
    }

    /* XIP cache control registers */
    if (addr >= XIP_CTRL_BASE && addr < XIP_CTRL_BASE + 0x20) {
        return xip_ctrl_read(addr - XIP_CTRL_BASE);
    }

    /* XIP SRAM */
    {
        uint32_t offset;
        if (xip_sram_offset(addr, &offset)) {
            uint32_t val;
            memcpy(&val, &xip_sram[offset], 4);
            return val;
        }
    }

    /* XIP SSI registers (including atomic aliases) */
    if (addr >= XIP_SSI_BASE && addr < XIP_SSI_BASE + 0x4000) {
        uint32_t offset = (addr - XIP_SSI_BASE) & 0xFFF;
        return xip_ssi_read(offset);
    }

    /* (RAM handled in fast path above) */

    /* UART registers (including atomic aliases) */
    {
        int uart_num = uart_match(addr);
        if (uart_num >= 0) {
            uint32_t offset = addr & 0xFFF;
            return uart_read32(uart_num, offset);
        }
    }

    /* NVIC registers (0xE000E000 - 0xE000EFFF) */
    if (addr >= NVIC_BASE && addr < NVIC_BASE + 0x1000) {
        return nvic_read_register(addr);
    }

    /* RP2350 TIMER0/TIMER1 (M33/RV32): full models in rp2350_periph
     * (TIMER0 shares the RP2040 time base; TIMER1 is independent).
     * Without this, RP2350 firmware spinning on TIMERAWH/AWL hangs.
     * Checked BEFORE the legacy RP2040 TIMER_BASE window: on RP2350 the
     * TIMER0/1 maps are shifted by +8 (LOCKED/SOURCE at +0x34/+0x38),
     * so the legacy +0x34..+0x40 INTR/INTE/INTF/INTS offsets alias the
     * wrong RP2350 registers (guest INTE write at +0x40 swallowed as
     * read-only INTS, INTF write at +0x44 dropped) and alarm-pool IRQs
     * never dispatch. */
    if (membus_rp2350_mode && membus_rp2350_periph) {
        uint32_t tbase = addr & ~0x3FFFu;
        if ((tbase == 0x400B0000u || tbase == 0x400B8000u) &&
            (addr & 0xFFFu) < 0x100) {
            uint32_t vv = rp2350_periph_read32(
                (rp2350_periph_state_t *)membus_rp2350_periph, addr);
            return vv;
        }
    }

    /* Timer registers (including atomic aliases) */
    if (addr >= TIMER_BASE && addr < TIMER_BASE + 0x4000) {
        uint32_t reg_addr = TIMER_BASE + ((addr - TIMER_BASE) & 0xFFF);
        return timer_read32(reg_addr);
    }

    /* SIO Non-secure bank mirror window (see mem_write32). */
    if (membus_rp2350_mode && addr >= SIO_NONSEC_BASE &&
        addr < SIO_NONSEC_BASE + 0x200) {
        if (sio_mirror_access_blocked(addr)) return 0;
        uint32_t off = addr - SIO_NONSEC_BASE;
        if (off >= 0x100 && off < 0x180)
            return spinlock_ns_acquire((off - 0x100) / 4);
        return sio_read32_bank(off, 1);
    }

    /* SIO core-local registers (bank = executing world, RP2350) */
    if (addr >= SIO_BASE && addr < SIO_BASE + 0x100) {
        return sio_read32_bank(addr - SIO_BASE, sio_bank_ns_for_addr(addr));
    }

    /* GPIO registers */
    if (gpio_bus_match(addr)) {
        return gpio_read32(addr);
    }

    /* SIO spinlock lock registers (L10: 0x5C state is handled by
     * sio_read32_bank above; no separate check needed here).
     * Bank-selected: NS executor -> NS locks. */
    if (addr >= SPINLOCK_BASE && addr < SPINLOCK_BASE + SPINLOCK_SIZE * 4) {
        uint32_t lock_num = (addr - SPINLOCK_BASE) / 4;
        if (sio_bank_ns_for_addr(addr))
            return spinlock_ns_acquire(lock_num);
        return spinlock_acquire(lock_num);
    }

    /* RP2350 SIO extended window 0x180-0x1FF (see mem_write32).
     * Reads do not alias spinlocks (RP2350-E2 is writes-only). */
    if (membus_rp2350_mode && addr >= SIO_BASE + 0x180 &&
        addr < SIO_BASE + 0x200) {
        return sio_read32_bank(addr - SIO_BASE, sio_bank_ns_for_addr(addr));
    }

    /* Clock-domain peripherals (Resets, Clocks, XOSC, PLLs, Watchdog) */
    if (is_clocks_addr(addr)) {
        return clocks_read32(addr);
    }

    /* ADC */
    if (is_adc_addr(addr)) {
        return adc_read32(addr);
    }

    /* SPI peripherals */
    {
        int spi_num = spi_match(addr);
        if (spi_num >= 0) {
            return spi_read32(spi_num, addr & 0xFFF);
        }
    }

    /* I2C peripherals */
    {
        addr = i2c_remap_rp2350(addr);
        int i2c_num = i2c_match(addr);
        if (i2c_num >= 0) {
            return i2c_read32(i2c_num, addr & 0xFFF);
        }
    }

    /* PWM */
    if (pwm_match(addr)) {
        return pwm_read32(addr & 0xFFF);
    }

    /* DMA controller */
    if (dma_match(addr)) {
        return dma_read32(addr & 0xFFF);
    }

    /* PIO */
    {
        int pio_num = pio_match(addr);
        if (pio_num >= 0) {
            return pio_read32(pio_num, addr & 0xFFF);
        }
    }

    /* USB controller */
    if (usb_match(addr)) {
        /* L3: one-time probe print, only when unmapped-debug is on */
        static int usb_read_hit = 0;
        if (mem_debug_unmapped && usb_read_hit < 5) {
            fprintf(stderr, "[MEM] USB read addr=0x%08X\n", addr);
            usb_read_hit++;
        }
        return usb_read32(addr);
    }

    /* RTC */
    if (rtc_match(addr)) {
        return rtc_read32(addr & 0xFFF);
    }

    /* SYSINFO */
    if (addr >= SYSINFO_BASE && addr < SYSINFO_BASE + 0x4000) {
        return sysinfo_read(addr & 0xFFF);
    }

    /* IO_QSPI */
    if (io_qspi_match(addr)) {
        return io_qspi_read(addr & 0xFFF);
    }

    /* PADS_QSPI */
    if (pads_qspi_match(addr)) {
        return pads_qspi_read(addr & 0xFFF);
    }

    /* BUSCTRL */
    if (busctrl_match(addr)) {
        return busctrl_read(addr & 0xFFF);
    }

    /* VREG_AND_CHIP_RESET (0x40064000) */
    if (vreg_match(addr)) {
        return vreg_read(addr & 0xFFF);
    }

    /* SYSCFG (0x40004000) */
    if (syscfg_match(addr)) {
        return syscfg_read(addr & 0xFFF);
    }

    /* TBMAN (0x4006C000) */
    if (tbman_match(addr)) {
        return tbman_read(addr & 0xFFF);
    }

    /* RP2350 M33 mode: route RP2350-specific peripherals FIRST */
    if (membus_rp2350_mode && get_rp2350_periph()) {
        if (rp2350_periph_match(addr))
            return rp2350_periph_read32(get_rp2350_periph(), addr);
    }

    /* Shared stubs */
    if (trng_match(addr)) return trng_read(addr & 0xFFF);
    if (sha256_match(addr)) return sha256_read(addr & 0xFFF);
    if (otp_match(addr)) return otp_read(addr & 0xFFF);
    if (etm_match(addr)) return etm_read(addr);
    if (dwt_match(addr)) return dwt_read(addr);
    if (itm_match(addr)) return itm_read(addr);
    if (stubwin_match(addr)) return stubwin_read(addr);
    if (hstx_match(addr)) {
        uint32_t base = addr & ~0x3000u;
        if (base >= HSTX_FIFO_BASE && base < HSTX_FIFO_BASE + HSTX_FIFO_SIZE)
            return hstx_fifo_read(addr & 0xFFF);
        return hstx_read(addr & 0xFFF);
    }
    if (ticks_match(addr)) return ticks_read(addr & 0xFFF);

    /* Stub peripheral reads: return 0 for now. */
    if ((addr >= SIO_BASE && addr < SIO_BASE + 0x1000) ||
        (addr >= SIO_NONSEC_BASE && addr < SIO_NONSEC_BASE + 0x1000)) {
        if (mem_debug_unmapped)
            fprintf(stderr, "[MEM] unmapped SIO read32: 0x%08X\n", addr);
        return 0;
    }
    if (addr >= 0x40000000 && addr < 0x50000000) {
        if (mem_debug_unmapped)
            fprintf(stderr, "[MEM] unmapped read32: 0x%08X\n", addr);
        mem_raise_busfault(addr, 0);
        return 0;
    }

    if (mem_debug_unmapped)
        fprintf(stderr, "[MEM] unmapped read32: 0x%08X\n", addr);
    mem_raise_busfault(addr, 0);
    return 0;
}

/* Public read32: DWT->ITM sampling wrapper. When tracing is armed
 * the PC is sampled at entry (cpu.r[15] = executing instruction)
 * and the observe runs after the access with the read value —
 * the ACTION=0b11 Data Value form needs the transferred value,
 * which only exists post-access. Unarmed: one predictable branch
 * (plus the extra call layer) over the impl. */
uint32_t mem_read32(uint32_t addr) {
    if (__builtin_expect(dwt_itm_any_armed, 0)) {
        uint32_t pc = cpu.r[15];
        uint32_t v = mem_read32_impl(addr);
        dwt_observe_data_access(get_active_core(), addr, 4, 0, pc, v);
        return v;
    }
    return mem_read32_impl(addr);
}

static uint16_t mem_read16_impl(uint32_t addr) {
    if (__builtin_expect(gdb.active, 0))
        gdb_check_watchpoint_read(addr, 2);
    addr = sram_alias_translate(addr);
    if (tz_gate(addr)) return 0;
    if (itm_match(addr))
        return (uint16_t)((itm_read(addr & ~3u) >> ((addr & 3u) * 8u)) & 0xFFFFu);

    /* XIP SRAM window first (see mem_write32). */
    {
        uint32_t offset;
        if (xip_sram_offset(addr, &offset)) {
            uint16_t v;
            memcpy(&v, &xip_sram[offset], 2);
            return v;
        }
    }

    /* ROM */
    if (addr < ROM_SIZE) {
        return rom_read16(addr);
    }
    if (membus_rp2350_mode && addr >= 0x08000000 && addr < 0x08000000 + ROM_SIZE) {
        return rom_read16(addr - 0x08000000);
    }

    if (addr >= FLASH_BASE && addr < FLASH_BASE + 0x1000000u) {
        uint32_t offset = (addr - FLASH_BASE) & (qdev_flash_window_size() - 1);
        uint16_t val;
        memcpy(&val, &cpu.flash[offset], 2);
        xip_cache_count_access(addr, 1);
        return val;
    }
    /* PSRAM XIP window (see mem_read32_impl): subword reads returned
     * the unmapped value (0xFF byte / 0 halfword) before this branch,
     * which made guest TLSF header fields in PSRAM read as 0xFF. */
    if (qdev_psram_size() &&
        ((addr >= QDEV_PSRAM_XIP_BASE && addr < QDEV_PSRAM_XIP_BASE + QDEV_PSRAM_XIP_MAX) ||
         (addr >= QDEV_PSRAM_XIP_BASE2 && addr < QDEV_PSRAM_XIP_BASE2 + QDEV_PSRAM_XIP_MAX))) {
        uint16_t v = 0;
        if (qdev_psram_contains(addr))
            memcpy(&v, qdev_psram_data() + (addr - (addr >= QDEV_PSRAM_XIP_BASE2 ? QDEV_PSRAM_XIP_BASE2 : QDEV_PSRAM_XIP_BASE)), 2);
        return v;
    }

    if (membus_rp2350_mode && addr >= 0x14000000 && addr < 0x18000000) {
        uint16_t val;
        memcpy(&val, &cpu.flash[(addr - 0x14000000) & (qdev_flash_window_size() - 1)], 2);
        return val;
    }

    /* XIP SRAM */
    {
        uint32_t offset;
        if (xip_sram_offset(addr, &offset)) {
            uint16_t val;
            memcpy(&val, &xip_sram[offset], 2);
            return val;
        }
    }

    if (addr >= active_ram_base && addr < active_ram_base + active_ram_size) {
        uint32_t offset = addr - active_ram_base;
        uint16_t val;
        memcpy(&val, &get_ram()[offset], 2);
        return val;
    }

    /* NVIC registers - align to 32-bit boundary for subword access */
    if (addr >= NVIC_BASE && addr < NVIC_BASE + 0x1000) {
        uint32_t addr32 = addr & ~0x3;
        uint32_t val32 = nvic_read_register(addr32);
        uint8_t offset = addr & 0x3;
        return (uint16_t)((val32 >> (offset * 8)) & 0xFFFF);
    }

    /* GPIO (H8: respect halfword offset; use full addr&3 shift so odd
     * halves read right — word-align-and-shift drops bit0 like
     * mem_read16_dual did before its fix). */
    if (gpio_bus_match(addr)) {
        uint32_t val32 = gpio_read32(addr & ~0x3u);
        uint32_t bo = addr & 0x3u;
        return (uint16_t)((val32 >> (bo * 8u)) & 0xFFFFu);
    }

    /* USB DPRAM/registers */
    if (usb_match(addr)) {
        uint32_t val32 = usb_read32(addr & ~0x3);
        uint32_t bo = addr & 0x3u;
        return (uint16_t)((val32 >> (bo * 8u)) & 0xFFFFu);
    }

    /* UART registers */
    {
        int uart_num = uart_match(addr);
        if (uart_num >= 0) {
            uint32_t val32 = uart_read32(uart_num, addr & 0xFFFu);
            uint32_t bo = addr & 0x3u;
            return (uint16_t)((val32 >> (bo * 8u)) & 0xFFFFu);
        }
    }

    /* DMA controller (halfword path — W6300 PIO-QSPI driver polls
     * TRANS_COUNT via 16-bit reads; without this it spins forever). */
    if (dma_match(addr)) {
        uint32_t val32 = dma_read32((addr & ~0x3u) & 0xFFFu);
        uint32_t bo = addr & 0x3u;
        return (uint16_t)((val32 >> (bo * 8u)) & 0xFFFFu);
    }

    /* PIO (halfword path — same driver family). */
    {
        int pio_num = pio_match(addr);
        if (pio_num >= 0) {
            uint32_t val32 = pio_read32(pio_num, (addr & ~0x3u) & 0xFFFu);
            uint32_t bo = addr & 0x3u;
            return (uint16_t)((val32 >> (bo * 8u)) & 0xFFFFu);
        }
    }

    /* SIO: compose via the 32-bit path (same rule as the dual-core
     * halfword path; previously SIO halfword reads returned 0). */
    if (addr >= SIO_BASE && addr < SIO_BASE + 0x1000) {
        uint32_t w = mem_read32(addr & ~3u);
        return (uint16_t)((w >> ((addr & 2u) * 8u)) & 0xFFFFu);
    }

    /* No 16-bit peripheral emulation yet. */
    return 0;
}

uint16_t mem_read16(uint32_t addr) {
    if (__builtin_expect(dwt_itm_any_armed, 0)) {
        uint32_t pc = cpu.r[15];
        uint16_t v = mem_read16_impl(addr);
        dwt_observe_data_access(get_active_core(), addr, 2, 0, pc, v);
        return v;
    }
    return mem_read16_impl(addr);
}

static uint8_t mem_read8_impl(uint32_t addr) {
    if (__builtin_expect(gdb.active, 0))
        gdb_check_watchpoint_read(addr, 1);
    addr = sram_alias_translate(addr);
    if (tz_gate(addr)) return 0;
    if (itm_match(addr))
        return (uint8_t)((itm_read(addr & ~3u) >> ((addr & 3u) * 8u)) & 0xFFu);

    /* XIP SRAM window first (see mem_write32). */
    {
        uint32_t offset;
        if (xip_sram_offset(addr, &offset))
            return xip_sram[offset];
    }

    /* ROM */
    if (addr < ROM_SIZE) {
        return rom_read8(addr);
    }
    if (membus_rp2350_mode && addr >= 0x08000000 && addr < 0x08000000 + ROM_SIZE) {
        return rom_read8(addr - 0x08000000);
    }

    if (addr >= FLASH_BASE && addr < FLASH_BASE + 0x1000000u) {
        xip_cache_count_access(addr, 1);
        return cpu.flash[(addr - FLASH_BASE) & (qdev_flash_window_size() - 1)];
    }
    /* PSRAM XIP window (see mem_read32_impl): subword reads returned
     * the unmapped value (0xFF byte / 0 halfword) before this branch,
     * which made guest TLSF header fields in PSRAM read as 0xFF. */
    if (qdev_psram_size() &&
        ((addr >= QDEV_PSRAM_XIP_BASE && addr < QDEV_PSRAM_XIP_BASE + QDEV_PSRAM_XIP_MAX) ||
         (addr >= QDEV_PSRAM_XIP_BASE2 && addr < QDEV_PSRAM_XIP_BASE2 + QDEV_PSRAM_XIP_MAX))) {
        uint8_t v = 0;
        if (qdev_psram_contains(addr))
            memcpy(&v, qdev_psram_data() + (addr - (addr >= QDEV_PSRAM_XIP_BASE2 ? QDEV_PSRAM_XIP_BASE2 : QDEV_PSRAM_XIP_BASE)), 1);
        return v;
    }

    if (membus_rp2350_mode && addr >= 0x14000000 && addr < 0x18000000) {
        return cpu.flash[(addr - 0x14000000) & (qdev_flash_window_size() - 1)];
    }

    /* XIP SRAM */
    {
        uint32_t offset;
        if (xip_sram_offset(addr, &offset))
            return xip_sram[offset];
    }

    if (addr >= active_ram_base && addr < active_ram_base + active_ram_size) {
        return get_ram()[addr - active_ram_base];
    }

    /* NVIC registers - align to 32-bit boundary for byte access */
    if (addr >= NVIC_BASE && addr < NVIC_BASE + 0x1000) {
        uint32_t addr32 = addr & ~0x3;
        uint32_t val32 = nvic_read_register(addr32);
        uint8_t offset = addr & 0x3;
        return (uint8_t)((val32 >> (offset * 8)) & 0xFF);
    }

    /* GPIO */
    if (gpio_bus_match(addr)) {
        uint32_t val32 = gpio_read32(addr & ~0x3);
        uint8_t byte_offset = addr & 0x3;
        return (uint8_t)((val32 >> (byte_offset * 8)) & 0xFF);
    }

    /* USB DPRAM/registers */
    if (usb_match(addr)) {
        uint32_t val32 = usb_read32(addr & ~0x3);
        uint32_t bo = addr & 0x3;
        return (uint8_t)((val32 >> (bo * 8)) & 0xFF);
    }

    /* UART registers */
    {
        int uart_num = uart_match(addr);
        if (uart_num >= 0) {
            uint32_t val32 = uart_read32(uart_num, addr & 0xFFFu);
            uint32_t bo = addr & 0x3u;
            return (uint8_t)((val32 >> (bo * 8u)) & 0xFFu);
        }
    }

    /* DMA controller (byte path — W6300 PIO-QSPI driver). */
    if (dma_match(addr)) {
        uint32_t val32 = dma_read32((addr & ~0x3u) & 0xFFFu);
        uint32_t bo = addr & 0x3u;
        return (uint8_t)((val32 >> (bo * 8u)) & 0xFFu);
    }

    /* PIO (byte path — same driver family). */
    {
        int pio_num = pio_match(addr);
        if (pio_num >= 0) {
            uint32_t val32 = pio_read32(pio_num, (addr & ~0x3u) & 0xFFFu);
            uint32_t bo = addr & 0x3u;
            return (uint8_t)((val32 >> (bo * 8u)) & 0xFFu);
        }
    }

    /* SIO: compose via the 32-bit path (dual-path parity). */
    if (addr >= SIO_BASE && addr < SIO_BASE + 0x1000) {
        uint32_t w = mem_read32(addr & ~3u);
        return (uint8_t)((w >> ((addr & 3u) * 8u)) & 0xFFu);
    }

    return 0xFF;  /* Unmapped reads return 0xFF */
}

uint8_t mem_read8(uint32_t addr) {
    if (__builtin_expect(dwt_itm_any_armed, 0)) {
        uint32_t pc = cpu.r[15];
        uint8_t v = mem_read8_impl(addr);
        dwt_observe_data_access(get_active_core(), addr, 1, 0, pc, v);
        return v;
    }
    return mem_read8_impl(addr);
}

/* ========================================================================
 * Dual-Core Memory Access Functions
 * ======================================================================== */

void mem_write32_dual(int core_id, uint32_t addr, uint32_t val) {
    (void)core_id;
    addr = sram_alias_translate(addr);
    if (tz_gate(addr)) return;

    if (addr >= FLASH_BASE && addr < FLASH_BASE + qdev_flash_window_size()) {
        xip_cache_invalidate_line(addr);
        return;  /* Flash writes ignored */
    }

    if (addr >= active_ram_base && addr < active_ram_base + active_ram_size) {
        uint32_t offset = addr - active_ram_base;
        memcpy(&get_ram()[offset], &val, 4);
        icache_invalidate_addr(addr);
        jit_invalidate_addr(addr);
        return;
    }

    /* Route peripheral writes through single-core memory bus */
    mem_write32(addr, val);
}

uint16_t mem_read16_dual(int core_id, uint32_t addr) {
    /* Unaligned halfword (odd addr) spans two bytes — compose from bytes
     * (the old word-align-and-shift path dropped bit0 and returned the
     * wrong half: LDRH r3,[r3,#22] with r3=0x20001E81 read 0xAB00
     * instead of 0xCDAB, zeroing the ROM-trampoline function select and
     * sending every SDK ROM call (alarm pool, lwIP pump) to address 0).
     * Aligned fast path first; odd addresses compose from mem_read8. */
    if (addr & 1u) {
        uint16_t lo = mem_read8_dual(core_id, addr);
        uint16_t hi = mem_read8_dual(core_id, addr + 1);
        return (uint16_t)(lo | (hi << 8));
    }
    uint32_t word = mem_read32_dual(core_id, addr & ~3);
    if (addr & 2) {
        return (word >> 16) & 0xFFFF;
    } else {
        return word & 0xFFFF;
    }
}

void mem_write16_dual(int core_id, uint32_t addr, uint16_t val) {
    /* Odd-address halfword store: byte-wise (mirrors the read fix). */
    if (addr & 1u) {
        mem_write8_dual(core_id, addr, (uint8_t)(val & 0xFF));
        mem_write8_dual(core_id, addr + 1, (uint8_t)((val >> 8) & 0xFF));
        return;
    }
    uint32_t word = mem_read32_dual(core_id, addr & ~3);
    if (addr & 2) {
        word = (word & 0xFFFF) | ((uint32_t)val << 16);
    } else {
        word = (word & 0xFFFF0000) | val;
    }
    mem_write32_dual(core_id, addr & ~3, word);
}

uint8_t mem_read8_dual(int core_id, uint32_t addr) {
    uint32_t word = mem_read32_dual(core_id, addr & ~3);
    return (word >> ((addr & 3) * 8)) & 0xFF;
}

void mem_write8_dual(int core_id, uint32_t addr, uint8_t val) {
    uint32_t word = mem_read32_dual(core_id, addr & ~3);
    uint32_t shift = (addr & 3) * 8;
    word = (word & ~(0xFF << shift)) | ((uint32_t)val << shift);
    mem_write32_dual(core_id, addr & ~3, word);
}

uint32_t mem_read32_dual(int core_id, uint32_t addr) {
    (void)core_id;
    addr = sram_alias_translate(addr);
    if (tz_gate(addr)) return 0;

    /* ROM */
    if (addr < ROM_SIZE) {
        return rom_read32(addr);
    }

    /* Flash is shared across all cores (stored in cpu.flash) */
    if (addr >= FLASH_BASE && addr < FLASH_BASE + 0x1000000u) {
        uint32_t offset = (addr - FLASH_BASE) & (qdev_flash_window_size() - 1);
        uint32_t val = 0;
        memcpy(&val, &cpu.flash[offset], 4);
        xip_cache_count_access(addr, 1);
        return val;
    }

    if (addr >= active_ram_base && addr < active_ram_base + active_ram_size) {
        uint32_t offset = addr - active_ram_base;
        uint32_t val = 0;
        memcpy(&val, &get_ram()[offset], 4);
        return val;
    }

    /* Route peripheral reads through single-core memory bus */
    return mem_read32(addr);
}
