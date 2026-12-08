/*
 * ENC28J60 Ethernet Controller (SPI Device Plugin) — see enc28j60.h.
 *
 * Register map after Microchip DS39662:
 * - All-bank: EIE 0x1B, EIR 0x1C, ESTAT 0x1D, ECON2 0x1E, ECON1 0x1F.
 * - Bank 0: ERDPT/EWRPT/ETXST/ETXND/ERXST/ERXND/ERXRDPT/ERXWRPT/
 *   EDMAST/EDMAND/EDMADST/EDMACS pointers (0x00-0x17).
 * - Bank 1: EHT0-7, EPMM0-7, EPMCS, EPMO, EWOLIE/IR, ERXFCON 0x18,
 *   EPKTCNT 0x19.
 * - Bank 2 (MAC, dummy byte on read): MACON1..4, MABBIPG, MAIPG,
 *   MACLCON1/2, MAMXFL, MAPHSUP, MICON, MICMD, MIREGADR, MIWR, MIRD.
 * - Bank 3: MAADR (dummy byte), EBST*, MISTAT (dummy), EREVID 0x12,
 *   ECOCON 0x15, EFLOCON 0x17, EPAUS 0x18/0x19.
 * Bank select is ECON1.BSEL1:0; the SPI opcode byte carries only the
 * 5-bit register address.
 */

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "enc28j60.h"
#include "vnet.h"
#include "spi.h"
#include "gpio.h"

/* Trace: PICOEMU_ENC28J60_TRACE=1 (frames + TX/RX decisions). */
static int enc_tr_enabled(void) {
    static int cached = -1;
    if (cached < 0) cached = getenv("PICOEMU_ENC28J60_TRACE") ? 1 : 0;
    return cached;
}
#define ENC_TR(...) do { if (enc_tr_enabled()) \
    fprintf(stderr, "[ENC28J60] " __VA_ARGS__); } while (0)

/* Register addresses (5-bit) */
#define R_EIE    0x1B
#define R_EIR    0x1C
#define R_ESTAT  0x1D
#define R_ECON2  0x1E
#define R_ECON1  0x1F

#define ECON1_TXRST 0x80
#define ECON1_RXRST 0x40
#define ECON1_DMAST 0x20
#define ECON1_TXRTS 0x08
#define ECON1_RXEN  0x04

#define ECON2_AUTOINC 0x80
#define ECON2_PKTDEC  0x40

#define EIR_PKTIF   0x40
#define EIR_DMAIF   0x20
#define EIR_TXIF    0x08
#define EIR_TXERIF  0x02
#define EIR_RXERIF  0x01

#define RX_BUF_MASK 0x1FFFu

static int enc_bank(const enc28j60_t *d) { return d->econ1 & 0x03; }

static uint16_t enc_rd16(const enc28j60_t *d, int bank, int addr_lo) {
    return (uint16_t)d->bank_regs[bank][addr_lo] |
           ((uint16_t)d->bank_regs[bank][addr_lo + 1] << 8);
}
static void enc_wr16(enc28j60_t *d, int bank, int addr_lo, uint16_t v) {
    d->bank_regs[bank][addr_lo] = (uint8_t)(v & 0xFF);
    d->bank_regs[bank][addr_lo + 1] = (uint8_t)(v >> 8);
}

/* MAC/MII registers return one dummy byte before the data byte:
 * all of bank 2, plus bank 3 MAADR (0x00-0x05) and MISTAT (0x0A). */
static int enc_is_mac_mii(const enc28j60_t *d, int addr) {
    int bank = enc_bank(d);
    if (bank == 2) return addr < R_EIE;
    if (bank == 3) return addr <= 0x05 || addr == 0x0A;
    return 0;
}

static uint8_t enc_read_reg(enc28j60_t *d, int addr) {
    int bank = enc_bank(d);
    switch (addr) {
    case R_ECON1: return d->econ1;
    case R_ECON2: return d->econ2;
    case R_EIE:   return d->eie;
    case R_EIR:   return d->eir;
    case R_ESTAT: {
        uint8_t v = 0x01;                       /* CLKRDY */
        if (d->eir & d->eie) v |= 0x80;         /* INT */
        return v;
    }
    default: break;
    }
    if (bank == 3 && addr == 0x12) return 0x02; /* EREVID rev B7 */
    if (bank == 1 && addr == 0x19) return (uint8_t)d->epktcnt;
    if (bank == 3 && addr == 0x0A) return 0x00; /* MISTAT: never busy */
    return d->bank_regs[bank][addr & 0x1F];
}

/* ---- TX ------------------------------------------------------------- */

static void enc_tx_start(enc28j60_t *d) {
    uint16_t st = enc_rd16(d, 0, 0x04);         /* ETXST */
    uint16_t nd = enc_rd16(d, 0, 0x06);         /* ETXND */
    int len = (int)nd - (int)st;                /* minus control byte */
    if (len < 14 || len > ENC28J60_MAX_PACKET) {
        d->eir |= EIR_TXERIF;
        ENC_TR("TX drop len=%d st=%04x nd=%04x\n", len, st, nd);
        return;
    }
    uint8_t frame[ENC28J60_MAX_PACKET];
    for (int i = 0; i < len; i++)
        frame[i] = d->mem[(st + 1 + i) & RX_BUF_MASK];
    ENC_TR("TX %dB dst=%02x:%02x:%02x:%02x:%02x:%02x\n", len,
           frame[0], frame[1], frame[2], frame[3], frame[4], frame[5]);
    if (vnet.enabled && d->vnet_port >= 0)
        vnet_tx_frame(d->vnet_port, frame, len);
    /* Transmit status vector at ETXND+1 (7 bytes). */
    uint16_t tp = (uint16_t)((nd + 1) & RX_BUF_MASK);
    for (int i = 0; i < 7; i++) d->mem[(tp + i) & RX_BUF_MASK] = 0;
    d->mem[tp] = (uint8_t)(len & 0xFF);
    d->mem[(tp + 1) & RX_BUF_MASK] = (uint8_t)(len >> 8);
    d->mem[(tp + 2) & RX_BUF_MASK] = 0x80;      /* TXDONE */
    d->mem[(tp + 3) & RX_BUF_MASK] =
        (uint8_t)(((frame[0] == 0xFF) ? 0x02 : 0) |
                  ((frame[0] & 0x01) && frame[0] != 0xFF ? 0x01 : 0));
    d->mem[(tp + 4) & RX_BUF_MASK] = (uint8_t)(len & 0xFF);
    d->mem[(tp + 5) & RX_BUF_MASK] = (uint8_t)(len >> 8);
    d->eir |= EIR_TXIF;
}

/* ---- register writes ------------------------------------------------ */

static void enc_rx_reset(enc28j60_t *d) {
    uint16_t st = enc_rd16(d, 0, 0x08);         /* ERXST */
    enc_wr16(d, 0, 0x0E, st);                   /* ERXWRPT = ERXST */
    d->epktcnt = 0;
    d->rx_q_head = d->rx_q_tail = 0;
    d->rx_used = 0;
    d->eir &= (uint8_t)~(EIR_PKTIF | EIR_RXERIF);
}

static void enc_dma_copy(enc28j60_t *d) {
    uint16_t src = enc_rd16(d, 0, 0x10);
    uint16_t end = enc_rd16(d, 0, 0x12);
    uint16_t dst = enc_rd16(d, 0, 0x14);
    uint16_t n = (uint16_t)(end - src + 1);
    for (uint16_t i = 0; i < n; i++)
        d->mem[(dst + i) & RX_BUF_MASK] = d->mem[(src + i) & RX_BUF_MASK];
    d->eir |= EIR_DMAIF;
}

static void enc_pkt_dec(enc28j60_t *d) {
    if (d->epktcnt <= 0) return;
    d->epktcnt--;
    if (d->rx_q_head != d->rx_q_tail) {
        d->rx_used -= d->rx_lens[d->rx_q_head];
        d->rx_q_head = (d->rx_q_head + 1) % 255;
    }
    if (d->epktcnt == 0) d->eir &= (uint8_t)~EIR_PKTIF;
}

void enc28j60_board_update_int(void);

static void enc_write_reg(enc28j60_t *d, int addr, uint8_t val) {
    int bank = enc_bank(d);
    switch (addr) {
    case R_ECON1: {
        uint8_t v = val;
        if (v & ECON1_RXRST) { enc_rx_reset(d); v &= (uint8_t)~ECON1_RXRST; }
        if (v & ECON1_TXRST) { v &= (uint8_t)~ECON1_TXRST; }  /* TX logic reset */
        if (v & ECON1_DMAST) { enc_dma_copy(d); v &= (uint8_t)~ECON1_DMAST; }
        d->econ1 = v;
        if (v & ECON1_TXRTS) {
            enc_tx_start(d);
            d->econ1 &= (uint8_t)~ECON1_TXRTS;  /* instant completion */
            d->eir |= EIR_TXIF;
        }
        break;
    }
    case R_ECON2:
        d->econ2 = (uint8_t)(val & ~ECON2_PKTDEC);
        if (val & ECON2_PKTDEC) enc_pkt_dec(d);
        break;
    case R_EIE:
        d->eie = val;
        break;
    case R_EIR:
    case R_ESTAT:
        break;                                /* hardware-owned */
    default:
        d->bank_regs[bank][addr & 0x1F] = val;
        /* Writing ERXST high byte latches ERXWRPT := ERXST (datasheet). */
        if (bank == 0 && addr == 0x09)
            enc_wr16(d, 0, 0x0E, enc_rd16(d, 0, 0x08));
        /* MAC address programming (bank 3 MAADR wire addresses). */
        if (bank == 3 && addr <= 0x05) {
            static const int maadr_slot[6] = {4, 5, 2, 3, 0, 1};
            d->mac[maadr_slot[addr]] = val;
            if (d->vnet_port >= 0) vnet_update_port_mac(d->vnet_port, d->mac);
        }
        /* MII write completes on the high byte. */
        if (bank == 2 && addr == 0x17) {
            uint8_t pa = d->bank_regs[2][0x14] & 0x1F;
            d->phy[pa] = (uint16_t)d->bank_regs[2][0x16] |
                         ((uint16_t)val << 8);
        }
        /* MII read starts on MICMD.MIIRD. */
        if (bank == 2 && addr == 0x12 && (val & 0x01)) {
            uint8_t pa = d->bank_regs[2][0x14] & 0x1F;
            d->bank_regs[2][0x18] = (uint8_t)(d->phy[pa] & 0xFF);
            d->bank_regs[2][0x19] = (uint8_t)(d->phy[pa] >> 8);
        }
        break;
    }
    enc28j60_board_update_int();
}

static void enc_bfs(enc28j60_t *d, int addr, uint8_t mask, int set) {
    if (addr == R_EIR) {
        if (!set) d->eir &= (uint8_t)~mask;
        enc28j60_board_update_int();
        return;
    }
    if (addr == R_ESTAT) return;
    uint8_t cur = enc_read_reg(d, addr);
    enc_write_reg(d, addr, set ? (uint8_t)(cur | mask) : (uint8_t)(cur & ~mask));
}

/* ---- reset / init --------------------------------------------------- */

static const uint8_t enc_default_mac[6] = {0x02, 0x11, 0x22, 0x33, 0x44, 0x66};

void enc28j60_init(enc28j60_t *d) {
    int board_on = d->board_on;
    int board_spi = d->board_spi;
    int port = d->vnet_port;
    memset(d, 0, sizeof(*d));
    d->board_on = board_on;
    d->board_spi = board_spi;
    d->vnet_port = port;
    memcpy(d->mac, enc_default_mac, 6);
    d->vnet_port = -1;                        /* re-registered by attach */
    /* PHY defaults: link up, full duplex. */
    d->phy[0x01] = 0x0004;                    /* PHSTAT1 LLSTAT */
    d->phy[0x11] = (uint16_t)((1 << 10) | (1 << 9)); /* PHSTAT2 LSTAT|DPXSTAT */
    d->phy[0x02] = 0x0000;                    /* PHHID1 */
    d->phy[0x03] = 0x0000;                    /* PHHID2 */
}

static void enc_soft_reset(enc28j60_t *d) {
    int port = d->vnet_port;
    enc28j60_init(d);
    d->vnet_port = port;
    if (port >= 0) vnet_update_port_mac(port, d->mac);
    ENC_TR("SRC soft reset\n");
}

/* ---- RX injection (vnet -> chip) ------------------------------------- */

static void enc_vnet_rx(void *ctx, const uint8_t *frame, int len) {
    enc28j60_t *d = (enc28j60_t *)ctx;
    if (!d || len < 14 || len > ENC28J60_MAX_PACKET) return;
    if (!(d->econ1 & ECON1_RXEN)) { ENC_TR("RX drop RXEN off\n"); return; }
    if (!(d->bank_regs[2][0x00] & 0x01)) { ENC_TR("RX drop MARXEN off\n"); return; }
    uint16_t maxfl = enc_rd16(d, 2, 0x0A);
    if (maxfl && len > maxfl) { ENC_TR("RX drop len %d > MAMXFL %d\n", len, maxfl); return; }

    int bcast = frame[0] == 0xFF && frame[1] == 0xFF && frame[2] == 0xFF &&
                frame[3] == 0xFF && frame[4] == 0xFF && frame[5] == 0xFF;
    int mcast = (frame[0] & 0x01) && !bcast;
    int ucast = !memcmp(frame, d->mac, 6);
    uint8_t fcon = d->bank_regs[1][0x18];       /* ERXFCON */
    int accept;
    if (fcon == 0) accept = 1;                  /* promiscuous */
    /* Broadcast is accepted with BCEN set; the Arduino lwIP driver
     * never sets BCEN (UCEN|CRCEN|MCEN only) yet DHCPs against normal
     * broadcast-OFFER servers on real silicon, so UCEN alone also
     * admits broadcast in this model. */
    else accept = (ucast && (fcon & 0x80)) ||
                  (bcast && (fcon & 0x01 || fcon & 0x80)) ||
                  (mcast && (fcon & 0x02));
    if (!accept) {
        ENC_TR("RX drop filter dst=%02x:%02x:%02x:%02x:%02x:%02x fcon=%02x\n",
               frame[0], frame[1], frame[2], frame[3], frame[4], frame[5], fcon);
        return;
    }

    uint16_t erxst = enc_rd16(d, 0, 0x08);
    uint16_t erxnd = enc_rd16(d, 0, 0x0A);
    uint32_t ring = (uint32_t)erxnd - erxst + 1;
    if (ring == 0 || ring > ENC28J60_BUF_SIZE) return;
    uint32_t needed = 6 + (uint32_t)len + 4;
    if (d->epktcnt >= 255 || d->rx_used + needed > ring) {
        d->eir |= EIR_RXERIF;
        enc28j60_board_update_int();
        return;
    }
    uint16_t wr = enc_rd16(d, 0, 0x0E);         /* ERXWRPT */
    uint16_t start = wr;
    /* Silicon pads the stored packet (header+frame+CRC) to an even
     * total, so the next-packet pointer is start+total+(total&1).
     * Guest drivers (Arduino lwIP) stream exactly header+len+(len&1)
     * bytes and rely on ERDPT landing on _next for the next frame. */
    uint32_t padded = needed + (needed & 1);
    if ((uint32_t)start + padded > (uint32_t)erxnd + 1) start = erxst;
    uint32_t next = (uint32_t)start + padded;
    if (next > (uint32_t)erxnd + 1)
        next = erxst + (next - ((uint32_t)erxnd + 1));

    uint16_t total = (uint16_t)(len + 4);        /* incl. CRC field */
    d->mem[start] = (uint8_t)(next & 0xFF);
    d->mem[(start + 1) & RX_BUF_MASK] = (uint8_t)(next >> 8);
    d->mem[(start + 2) & RX_BUF_MASK] = (uint8_t)(total & 0xFF);
    d->mem[(start + 3) & RX_BUF_MASK] = (uint8_t)(total >> 8);
    d->mem[(start + 4) & RX_BUF_MASK] = 0x80;    /* RSV_RXOK */
    d->mem[(start + 5) & RX_BUF_MASK] =
        (uint8_t)(bcast ? 0x02 : (mcast ? 0x01 : 0x00));
    for (int i = 0; i < len; i++)
        d->mem[(start + 6 + i) & RX_BUF_MASK] = frame[i];
    /* 4-byte CRC appended by hardware (value unused by guests). */
    for (int i = 0; i < 4; i++)
        d->mem[(start + 6 + len + i) & RX_BUF_MASK] = 0;

    uint32_t used = next - start;
    if ((int32_t)used <= 0) used = needed;
    d->rx_lens[d->rx_q_tail] = (uint16_t)used;
    d->rx_q_tail = (d->rx_q_tail + 1) % 255;
    d->rx_used += used;
    d->epktcnt++;
    d->eir |= EIR_PKTIF;
    enc_wr16(d, 0, 0x0E, (uint16_t)next);       /* ERXWRPT */
    ENC_TR("RX %dB at %04x epktcnt=%d\n", len, start, d->epktcnt);
    enc28j60_board_update_int();
}

/* ---- SPI slave -------------------------------------------------------- */

enum {
    PH_OPCODE = 0,
    PH_REG = 1,
    PH_BUF_READ = 2,
    PH_BUF_WRITE = 3,
    PH_IGNORE = 4
};

void enc28j60_spi_cs(void *ctx, int cs_active) {
    enc28j60_t *d = (enc28j60_t *)ctx;
    if (!d) return;
    d->cs_active = cs_active ? 1 : 0;
    if (cs_active) {
        d->phase = PH_OPCODE;
        d->reg_done = 0;
        d->reg_dummy_pending = 0;
    }
}

uint8_t enc28j60_spi_xfer(void *ctx, uint8_t mosi) {
    enc28j60_t *d = (enc28j60_t *)ctx;
    if (!d || !d->cs_active) return 0xFF;

    switch (d->phase) {
    case PH_OPCODE: {
        int addr = mosi & 0x1F;
        if (mosi == 0xFF) {                       /* SRC */
            enc_soft_reset(d);
            d->phase = PH_IGNORE;
            return 0xFF;
        }
        if (mosi == 0x3A) {                       /* RBM */
            d->buf_ptr = enc_rd16(d, 0, 0x00);
            d->phase = PH_BUF_READ;
            return 0xFF;
        }
        if (mosi == 0x7A) {                       /* WBM */
            d->buf_ptr = enc_rd16(d, 0, 0x02);
            d->phase = PH_BUF_WRITE;
            return 0xFF;
        }
        int op = mosi & 0xE0;
        if (op == 0x00 || op == 0x40 || op == 0x80 || op == 0xA0) {
            d->reg_addr = (uint8_t)addr;
            d->reg_op = (op == 0x00) ? 0 : (op == 0x40) ? 1 : (op == 0x80) ? 2 : 3;
            d->reg_dummy_pending =
                (d->reg_op == 0 && enc_is_mac_mii(d, addr)) ? 1 : 0;
            d->reg_done = 0;
            d->phase = PH_REG;
            return 0xFF;
        }
        d->phase = PH_IGNORE;                     /* SVCR (0x03) and junk */
        return 0xFF;
    }
    case PH_REG: {
        if (d->reg_op == 0) {                     /* RCR */
            if (d->reg_dummy_pending) {
                d->reg_dummy_pending = 0;
                return 0xFF;
            }
            return enc_read_reg(d, d->reg_addr);
        }
        if (!d->reg_done) {
            d->reg_done = 1;
            if (d->reg_op == 1) enc_write_reg(d, d->reg_addr, mosi);
            else enc_bfs(d, d->reg_addr, mosi, d->reg_op == 2);
        }
        return 0xFF;
    }
    case PH_BUF_READ: {
        uint8_t v = d->mem[d->buf_ptr];
        d->buf_ptr = (uint16_t)((d->buf_ptr + 1) & RX_BUF_MASK);
        if (d->econ2 & ECON2_AUTOINC) enc_wr16(d, 0, 0x00, d->buf_ptr);
        return v;
    }
    case PH_BUF_WRITE:
        d->mem[d->buf_ptr] = mosi;
        d->buf_ptr = (uint16_t)((d->buf_ptr + 1) & RX_BUF_MASK);
        if (d->econ2 & ECON2_AUTOINC) enc_wr16(d, 0, 0x02, d->buf_ptr);
        return 0xFF;
    default:
        return 0xFF;
    }
}

/* ---- Board (pico-enc) ------------------------------------------------- */

#define ENC_BOARD_CS_PIN  17
#define ENC_BOARD_INT_PIN 21

static enc28j60_t enc_board_dev;
static int enc_board_prev_cs = 1;

void enc28j60_board_update_int(void) {
    enc28j60_t *d = &enc_board_dev;
    if (!d->board_on) return;
    int pending = (d->eir & d->eie) != 0;
    gpio_set_direction(ENC_BOARD_INT_PIN, 0);
    gpio_mark_driven(ENC_BOARD_INT_PIN);
    gpio_set_input_pin(ENC_BOARD_INT_PIN, pending ? 0 : 1);
}

int enc28j60_board_enabled(void) { return enc_board_dev.board_on; }
enc28j60_t *enc28j60_board_dev(void) { return &enc_board_dev; }

void enc28j60_board_gpio_write(uint32_t pin, uint32_t value) {
    enc28j60_t *d = &enc_board_dev;
    if (!d->board_on || pin != ENC_BOARD_CS_PIN) return;
    value = value ? 1 : 0;
    if (enc_tr_enabled())
        fprintf(stderr, "[ENC28J60] CS -> %u\n", value);
    if (value == enc_board_prev_cs) return;
    enc_board_prev_cs = (int)value;
    enc28j60_spi_cs(d, value ? 0 : 1);          /* active low */
}

void enc28j60_board_poll(void) {
    if (!enc_board_dev.board_on) return;
    enc28j60_board_update_int();
}

void enc28j60_board_attach(int spi_num) {
    enc28j60_t *d = &enc_board_dev;
    if (spi_num < 0 || spi_num > 1) spi_num = 0;
    enc28j60_init(d);
    d->board_on = 1;
    d->board_spi = spi_num;
    spi_attach_device(spi_num, enc28j60_spi_xfer, enc28j60_spi_cs, d);
    if (vnet.enabled) {
        d->vnet_port = vnet_register_port("enc28j60", VNET_PORT_CUSTOM,
                                          d->mac, enc_vnet_rx, d);
    }
    /* INTn: input to the SoC, idle high (see w5500 board notes). */
    gpio_set_direction(ENC_BOARD_INT_PIN, 0);
    gpio_mark_driven(ENC_BOARD_INT_PIN);
    gpio_set_input_pin(ENC_BOARD_INT_PIN, 1);
    /* CS idle high through the normal SIO path (notifies the watch). */
    gpio_write32(SIO_BASE_GPIO + 0x24, (1u << ENC_BOARD_CS_PIN));
    gpio_write32(SIO_BASE_GPIO + 0x14, (1u << ENC_BOARD_CS_PIN));
    enc_board_prev_cs = 1;
    enc28j60_spi_cs(d, 0);
    enc28j60_board_update_int();
    fprintf(stderr, "[ENC28J60] pico-enc board on SPI%d (CS17/INT21)\n",
            spi_num);
}

void enc28j60_board_detach(void) {
    enc28j60_t *d = &enc_board_dev;
    if (!d->board_on) return;
    d->board_on = 0;
    gpio_unmark_driven(ENC_BOARD_INT_PIN);
    if (d->vnet_port >= 0) {
        vnet_unregister_port(d->vnet_port);
        d->vnet_port = -1;
    }
    if (d->board_spi >= 0 && d->board_spi <= 1 &&
        spi_state[d->board_spi].device.ctx == d &&
        spi_state[d->board_spi].device.xfer == enc28j60_spi_xfer) {
        spi_state[d->board_spi].device.xfer = NULL;
        spi_state[d->board_spi].device.cs = NULL;
        spi_state[d->board_spi].device.ctx = NULL;
    }
}

void enc28j60_board_reattach(void) {
    enc28j60_t *d = &enc_board_dev;
    if (!d->board_on) return;
    spi_attach_device(d->board_spi, enc28j60_spi_xfer, enc28j60_spi_cs, d);
}
