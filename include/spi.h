#ifndef SPI_H
#define SPI_H

#include <stdint.h>

/* ========================================================================
 * RP2040 PL022 SPI Controller
 *
 * Two SPI instances with 8-deep TX/RX FIFOs and device callback support.
 * Attach external device models via spi_attach_device().
 * ======================================================================== */

/* RP2040 has two PL022 SPI controllers */
#define SPI0_BASE       0x4003C000
#define SPI1_BASE       0x40040000
#define SPI_BLOCK_SIZE  0x1000

/* RP2350 moved both SPIs (same PL022, same 4KB block + aliases) */
#ifndef RP2350_SPI0_BASE
#define RP2350_SPI0_BASE      0x40080000
#endif
#ifndef RP2350_SPI1_BASE
#define RP2350_SPI1_BASE      0x40088000
#endif

/* PL022 register offsets */
#define SPI_SSPCR0      0x000   /* Control register 0 */
#define SPI_SSPCR1      0x004   /* Control register 1 */
#define SPI_SSPDR       0x008   /* Data register */
#define SPI_SSPSR       0x00C   /* Status register */
#define SPI_SSPCPSR     0x010   /* Clock prescale register */
#define SPI_SSPIMSC     0x014   /* Interrupt mask */
#define SPI_SSPRIS      0x018   /* Raw interrupt status */
#define SPI_SSPMIS      0x01C   /* Masked interrupt status */
#define SPI_SSPICR      0x020   /* Interrupt clear register */
#define SPI_SSPDMACR    0x024   /* DMA control register */
#define SPI_PERIPHID0   0xFE0
#define SPI_PERIPHID1   0xFE4
#define SPI_PERIPHID2   0xFE8
#define SPI_PERIPHID3   0xFEC

/* Status register bits */
#define SPI_SSPSR_TFE   (1u << 0)   /* TX FIFO empty */
#define SPI_SSPSR_TNF   (1u << 1)   /* TX FIFO not full */
#define SPI_SSPSR_RNE   (1u << 2)   /* RX FIFO not empty */
#define SPI_SSPSR_RFF   (1u << 3)   /* RX FIFO full */
#define SPI_SSPSR_BSY   (1u << 4)   /* SPI busy */

/* Interrupt bits */
#define SPI_INT_ROR     (1u << 0)   /* RX overrun */
#define SPI_INT_RT      (1u << 1)   /* RX timeout */
#define SPI_INT_RX      (1u << 2)   /* RX FIFO half-full */
#define SPI_INT_TX      (1u << 3)   /* TX FIFO half-empty */

/* CR1 bits */
#define SPI_CR1_LBM     (1u << 0)   /* Loopback mode: MOSI feeds MISO internally */
#define SPI_CR1_SSE     (1u << 1)   /* SPI enable */

#define SPI_FIFO_SIZE   8   /* PL022 has 8-deep FIFOs */

/* SPI device callback: called on each SPI transfer (full-duplex byte exchange)
 * Returns the MISO byte for the given MOSI byte.
 * cs_active: 1 when CS is asserted (transfer active), 0 when deasserted */
typedef uint8_t (*spi_device_xfer_fn)(void *ctx, uint8_t mosi);
typedef void    (*spi_device_cs_fn)(void *ctx, int cs_active);

typedef struct {
    spi_device_xfer_fn xfer;   /* Full-duplex byte exchange */
    spi_device_cs_fn   cs;     /* CS assert/deassert notification */
    void *ctx;                 /* Opaque device context */
} spi_device_t;

/* Per-SPI state */
typedef struct {
    uint32_t cr0;       /* Control register 0 (frame format, clock rate) */
    uint32_t cr1;       /* Control register 1 (enable, mode) */
    uint32_t cpsr;      /* Clock prescale */
    uint32_t imsc;      /* Interrupt mask */
    uint32_t ris;       /* Raw interrupt status */
    uint32_t dmacr;     /* DMA control */

    /* TX FIFO */
    uint16_t tx_fifo[SPI_FIFO_SIZE];
    int tx_head, tx_tail, tx_count;

    /* RX FIFO */
    uint16_t rx_fifo[SPI_FIFO_SIZE];
    int rx_head, rx_tail, rx_count;

    /* Attached device (NULL = no device, TX discarded, RX returns 0) */
    spi_device_t device;
} spi_state_t;

extern spi_state_t spi_state[2];

void spi_init(void);
uint32_t spi_read32(int spi_num, uint32_t offset);
void spi_write32(int spi_num, uint32_t offset, uint32_t val);
int spi_match(uint32_t addr);

/* Attach an external device to an SPI bus */
void spi_attach_device(int spi_num, spi_device_xfer_fn xfer,
                        spi_device_cs_fn cs, void *ctx);
/* Clear both buses' device slots (SDD re-provisioning; see
 * i2c_detach_all_devices for why RESETS-preserve does not apply). */
void spi_detach_all_devices(void);
void spi_detach_device_if(int spi_num, void *ctx);
/* Report a CS line change to the attached device (for guests whose
 * GPIO path bypasses the shared gpio_write32 watch, e.g. RV32 SIO). */
void spi_device_cs(int spi_num, int cs_active);
/* True when the gpio.c SS-pad watch should mirror GP17 CS into the
 * attached device: a CS callback exists AND it is not the SPI mirror's
 * (mirror CS framing is runner-side; firing it on every SIO write
 * pushed CS events for parallel-LCD data pins, e.g. GP17=D4, and
 * corrupted HD44780 decode). */
int spi_device_watch_cs(int spi_num);

#endif /* SPI_H */
