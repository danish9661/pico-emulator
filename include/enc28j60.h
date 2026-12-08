/*
 * ENC28J60 Ethernet Controller (SPI Device Plugin)
 *
 * Register-level model of the Microchip ENC28J60 10BASE-T MAC+PHY
 * (DS39662), in the same emulator role as the W5500/W6300 models:
 * the chip is a raw MAC with an 8K packet buffer RAM, so unlike the
 * WIZnet parts it has no socket offload — every frame goes through
 * the shared vnet bus (same single gateway as CYW43/W5500/W6300).
 *
 * Guest-visible hardware:
 * - SPI framing: control-register ops (RCR/WCR/BFS/BFC with the
 *   5-bit address in the opcode byte, ECON1.BSEL bank select, a
 *   dummy byte before MAC/MII register reads), buffer ops
 *   RBM/WBM through ERDPT/EWRPT, SRC soft reset.
 * - 4 register banks + the all-bank ECON/EIE/EIR/ESTAT block,
 *   MII management for the built-in PHY (link up, full duplex).
 * - RX ring: [next-ptr][RSV len+status][frame][CRC] entries in
 *   packet RAM between ERXST/ERXND, EPKTCNT + PKTIF interrupts,
 *   ERXFCON unicast/broadcast/multicast filtering.
 * - TX: control byte + frame at ETXST..ETXND, ECON1.TXRTS starts
 *   transmission, 7-byte TSV appended after the frame, TXIF set.
 * - DMA copy EDMAST..EDMAND -> EDMADST.
 *
 * Board variant (-board pico-enc): SPI0 with CSn=GPIO17 (bit-banged
 * by firmware, watched like pico-eth), INTn=GPIO21 (active-low chip
 * interrupt output, driven by the model). No RST pin (SRC opcode).
 */

#ifndef ENC28J60_H
#define ENC28J60_H

#include <stdint.h>

#define ENC28J60_MAX_PACKET 1518
#define ENC28J60_BUF_SIZE   8192

typedef struct {
    uint8_t mem[ENC28J60_BUF_SIZE];
    /* Per-bank register storage (addr 0x00-0x1F, only low 5 bits used).
     * Common regs 0x1B-0x1F are mirrored in every bank's slot array but
     * backed by the dedicated fields below. */
    uint8_t bank_regs[4][0x20];
    uint16_t phy[32];
    uint8_t mac[6];

    /* All-bank registers */
    uint8_t econ1;
    uint8_t econ2;
    uint8_t eie;
    uint8_t eir;
    int epktcnt;

    /* RX ring accounting for PKTDEC space reclaim */
    uint16_t rx_lens[255];
    int rx_q_head;   /* pop index */
    int rx_q_tail;   /* push index */
    uint32_t rx_used;

    /* SPI frame state machine */
    int cs_active;
    int phase;       /* 0=opcode, 1=reg data, 2=buf read, 3=buf write, 4=ignore */
    uint8_t reg_addr;
    int reg_dummy_pending;
    int reg_op;      /* 0=read, 1=write, 2=BFS, 3=BFC */
    int reg_done;    /* write op already applied this CS frame */
    uint16_t buf_ptr;

    /* vnet uplink (-1 = detached) */
    int vnet_port;

    /* Board presence (zero-cost guard for the GPIO watch) */
    int board_on;
    int board_spi;
} enc28j60_t;

/* Reset to power-on state (also the SRC soft-reset semantics). */
void enc28j60_init(enc28j60_t *dev);

/* SPI device callbacks (attach via spi_attach_device). */
uint8_t enc28j60_spi_xfer(void *ctx, uint8_t mosi);
void enc28j60_spi_cs(void *ctx, int cs_active);

/* Board variant (pico-enc on SPI0, CS17/INT21). */
void enc28j60_board_attach(int spi_num);
void enc28j60_board_detach(void);
void enc28j60_board_reattach(void);
int enc28j60_board_enabled(void);
enc28j60_t *enc28j60_board_dev(void);
void enc28j60_board_gpio_write(uint32_t pin, uint32_t value);
void enc28j60_board_poll(void);
/* Refresh INTn (GPIO21, active-low) from EIR&EIE. */
void enc28j60_board_update_int(void);

#endif /* ENC28J60_H */
