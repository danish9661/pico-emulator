#ifndef GPIO_H
#define GPIO_H

#include <stdint.h>

/* GPIO Base Addresses (RP2040) */
#define IO_BANK0_BASE       0x40014000  /* GPIO 0-29 control (RP2040) */
/* RP2350 moved IO_BANK0 to 0x40028000 (48 pins). Guests compiled for
 * RP2350 (Arduino M33, SDK gpio_set_irq_enabled/attachInterrupt) use
 * this base. Use the active base at each use site (same pattern as
 * the pads_bank0_active_base() helper in membus.c):
 *   (membus_rp2350_mode ? IO_BANK0_BASE_RP2350 : IO_BANK0_BASE)
 * Without this, RP2350 GPIO-IRQ setup writes land in the clocks stub
 * (same 0x40028000 as RP2040 PLL_SYS) and GPIO IRQs never arm. */
#define IO_BANK0_BASE_RP2350 0x40028000
/* IO_BANK0 window: per-pin config + IRQ regs (RP2040 IRQ ends 0x160,
 * RP2350 IRQ ends 0x2D8, so the RP2350 window must be 0x400). */
#define IO_BANK0_BLOCK_RP2040 0x200
#define IO_BANK0_BLOCK_RP2350 0x400
#define PADS_BANK0_BASE     0x4001C000  /* GPIO pad controls */
#define SIO_BASE_GPIO       0xD0000000  /* SIO for direct GPIO access */

/* Register Alias Offsets for Atomic Operations */
#define REG_ALIAS_RW_BITS   0x0000      /* Normal read/write */
#define REG_ALIAS_XOR_BITS  0x1000      /* Atomic XOR */
#define REG_ALIAS_SET_BITS  0x2000      /* Atomic SET (write 1s to set bits) */
#define REG_ALIAS_CLR_BITS  0x3000      /* Atomic CLEAR (write 1s to clear bits) */

/* SIO GPIO Registers (fast GPIO access) */
#define SIO_GPIO_IN         (SIO_BASE_GPIO + 0x004)  /* GPIO input values */
#define SIO_GPIO_HI_IN      (SIO_BASE_GPIO + 0x008)  /* QSPI GPIO input values (6 pins) */
#define SIO_GPIO_OUT        (SIO_BASE_GPIO + 0x010)  /* GPIO output values */
#define SIO_GPIO_OUT_SET    (SIO_BASE_GPIO + 0x014)  /* Atomic bit set */
#define SIO_GPIO_OUT_CLR    (SIO_BASE_GPIO + 0x018)  /* Atomic bit clear */
#define SIO_GPIO_OUT_XOR    (SIO_BASE_GPIO + 0x01C)  /* Atomic bit toggle */
#define SIO_GPIO_OE         (SIO_BASE_GPIO + 0x020)  /* Output enable */
#define SIO_GPIO_OE_SET     (SIO_BASE_GPIO + 0x024)  /* Atomic OE set */
#define SIO_GPIO_OE_CLR     (SIO_BASE_GPIO + 0x028)  /* Atomic OE clear */
#define SIO_GPIO_OE_XOR     (SIO_BASE_GPIO + 0x02C)  /* Atomic OE toggle */

/* IO_BANK0 Registers (per-pin configuration) */
#define GPIO_STATUS_OFFSET  0x000  /* GPIO status register */
#define GPIO_CTRL_OFFSET    0x004  /* GPIO control register */

/* Number of GPIO pins (48 on RP2350, 30 used on RP2040) */
#define NUM_GPIO_PINS       48
#define NUM_GPIO_PINS_RP2040 30

/* GPIO Function Select Values */
#define GPIO_FUNC_XIP       0
#define GPIO_FUNC_SPI       1
#define GPIO_FUNC_UART      2
#define GPIO_FUNC_I2C       3
#define GPIO_FUNC_PWM       4
#define GPIO_FUNC_SIO       5  /* Software controlled I/O */
#define GPIO_FUNC_PIO0      6
#define GPIO_FUNC_PIO1      7
#define GPIO_FUNC_CLOCK     8
#define GPIO_FUNC_USB       9
#define GPIO_FUNC_NULL      0x1F

/* GPIO Interrupt Types */
#define GPIO_INTR_LEVEL_LOW   0x1
#define GPIO_INTR_LEVEL_HIGH  0x2
#define GPIO_INTR_EDGE_LOW    0x4
#define GPIO_INTR_EDGE_HIGH   0x8

/* GPIO State Structure */
typedef struct {
    /* SIO registers (fast access) - low 32 pins */
    uint32_t gpio_in;        /* Current input values (pins 0-31) */
    uint32_t gpio_out;       /* Output values (pins 0-31) */
    uint32_t gpio_oe;        /* Output enable mask (pins 0-31) */
    /* SIO high registers for RP2350 pins 32-47 (16 bits used) */
    uint32_t gpio_in_hi;     /* Input values pins 32-47 (bits 0-15) */
    uint32_t gpio_out_hi;    /* Output values pins 32-47 */
    uint32_t gpio_oe_hi;     /* Output enable pins 32-47 */

    /* Per-pin configuration (IO_BANK0) */
    struct {
        uint32_t status;     /* GPIO status register */
        uint32_t ctrl;       /* GPIO control register */
    } pins[NUM_GPIO_PINS];

    /* Interrupt registers (6 regs: 8 pins per reg, 48 pins total) */
    uint32_t intr[6];        /* Raw interrupt status (8 pins per register) */
    uint32_t proc0_inte[6];  /* Interrupt enable for processor 0 */
    uint32_t proc0_intf[6];  /* Interrupt force for processor 0 */
    uint32_t proc0_ints[6];  /* Interrupt status for processor 0 */
    uint32_t proc1_inte[6];  /* Interrupt enable for processor 1 */
    uint32_t proc1_intf[6];  /* Interrupt force for processor 1 */
    uint32_t proc1_ints[6];  /* Interrupt status for processor 1 */

    /* Pad control registers */
    uint32_t pads[NUM_GPIO_PINS];
    uint32_t voltage_select; /* L5: PADS_BANK0 VOLTAGE_SELECT (bit0: 0=1V8,1=3V3) */
} gpio_state_t;

/* GPIO Functions */
void gpio_init(void);
void gpio_reset(void);

uint32_t gpio_read32(uint32_t addr);
void gpio_write32(uint32_t addr, uint32_t val);

/* GPIO pin operations */
void gpio_set_pin(uint8_t pin, uint8_t value);
uint8_t gpio_get_pin(uint8_t pin);
/* Non-destructive read of the latched GPIO INTR edge bit for a pin
 * (rising=1: EDGE_HIGH latch, 0: EDGE_LOW latch). POWMAN uses this
 * as sub-tick pwrup evidence: the INTR latch is set on every
 * effective-pin transition (gpio_detect_events / hi detect), so a
 * pulse that rises and falls between POWMAN ticks is still visible.
 * The latch is NOT cleared here (it belongs to the GPIO IRQ path). */
uint8_t gpio_pin_edge_latched(uint8_t pin, uint8_t rising);
void gpio_set_input_pin(uint8_t pin, uint8_t value);
void gpio_set_direction(uint8_t pin, uint8_t output);
void gpio_set_function(uint8_t pin, uint8_t func);
/* Effective pin levels (OUT iff OE, else IN; driven inputs always IN).
 * Needed by the RV32 SIO path for the pico-eth CSn/RSTn watch. */
uint32_t gpio_effective_pins(void);
/* Mark a pin as emulator-driven input (W5500 INTn, CYW43 HOST_WAKE):
 * guest OE/OUT writes can no longer clobber its driven level. */
void gpio_mark_driven(uint8_t pin);
void gpio_unmark_driven(uint8_t pin);
/* Slave-driven line level (bit-bang I2C ACK/data): force the IN latch
 * without edge/IRQ side effects. Skips emulator-driven board lines so
 * a slave can never fight W5500 INTn / CYW43 HOST_WAKE. */
void gpio_inject_level(uint8_t pin, uint8_t value);

/* RP2350 GPIO coprocessor (CP0) accessors, used by the Thumb-2
 * coprocessor decode in thumb32.c. group: 0=GPIO_OUT, 1=GPIO_OE,
 * 2=GPIO_IN (reads only). hi: 0=low 32 pins, 1=high pins 32..47.
 * op (writes): 0=put, 1=xor, 2=set, 3=clr. These route through the
 * normal SIO register read/write paths (RP2350 interleaved map
 * included) so edge recording, IN mirroring and board watches all
 * behave exactly as for MMIO accesses. */
void gpio_coproc_mask_write(int group, int hi, int op, uint32_t mask);
uint32_t gpio_coproc_read(int group, int hi);

/* Guest output edge ring (wasm surface): every transition of
 * (gpio_out & gpio_oe) with its engine cycle stamp, so sub-tick pulse
 * protocols survive the host's coarse step budget. */
void gpio_edges_reset(void);
int  picoemu_gpio_edge_pending(void);
int  picoemu_gpio_edge_pop(void);
uint32_t picoemu_gpio_edge_mask(void);
uint32_t picoemu_gpio_edge_kind(void); /* 0=normal, 1=OE-release restore edge */
uint32_t picoemu_gpio_edge_high(void);
double   picoemu_gpio_edge_cycle(void);
uint32_t picoemu_gpio_edge_drops(void);
/* Hi companion ring (pins 32-47 as bits 0-15); same pop/publish
 * semantics as the low ring. Low-ring ABI above is unchanged. */
int  picoemu_gpio_edge_hi_pending(void);
int  picoemu_gpio_edge_hi_pop(void);
uint32_t picoemu_gpio_edge_hi_mask(void);
uint32_t picoemu_gpio_edge_hi_high(void);
double   picoemu_gpio_edge_hi_cycle(void);
uint32_t picoemu_gpio_edge_hi_kind(void);
uint32_t picoemu_gpio_edge_hi_drops(void);

/* External state */
extern gpio_state_t gpio_state;

#endif /* GPIO_H */
