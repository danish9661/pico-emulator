/*
 * RP2040 DMA Controller Emulation
 *
 * Implements 12 DMA channels with immediate (synchronous) transfers.
 * When a channel is triggered (CTRL_TRIG written with EN=1, or via alias
 * trigger registers), the transfer executes immediately within the write call.
 *
 * Supports:
 * - READ_ADDR / WRITE_ADDR with optional increment
 * - DATA_SIZE: byte, halfword, word
 * - TRANS_COUNT transfers per trigger
 * - CHAIN_TO: automatically triggers another channel on completion
 * - IRQ_QUIET: suppress interrupt on completion
 * - Global INTR/INTE/INTF/INTS interrupt registers
 * - All 4 alias register layouts per channel
 */

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "dma.h"
#include "emulator.h"
#include "nvic.h"
#include "pio.h"
#include "spi.h"

dma_state_t dma_state;

/* ========================================================================
 * Initialization
 * ======================================================================== */

void dma_init(void) {
    memset(&dma_state, 0, sizeof(dma_state));
    /* Default CHAIN_TO = self (no chaining) for each channel */
    int rp2350 = membus_rp2350_mode;
    for (int i = 0; i < DMA_NUM_CHANNELS; i++) {
        dma_state.ch[i].ctrl = (uint32_t)i <<
            (rp2350 ? DMA_CTRL_RP2350_CHAIN_TO_SHIFT : DMA_CTRL_CHAIN_TO_SHIFT);
    }
}

/* ========================================================================
 * Address Matching
 * ======================================================================== */

int dma_match(uint32_t addr) {
    uint32_t base = addr & ~0x3000;  /* Strip atomic alias bits */
    return (base >= DMA_BASE && base < DMA_BASE + DMA_BLOCK_SIZE) ? 1 : 0;
}

/* ========================================================================
 * DMA Transfer Engine
 *
 * Performs an immediate synchronous transfer for the given channel.
 * This is called when a trigger register is written.
 * ======================================================================== */

/* DMA sniffer CRC engines (RP2040 datasheet 2.5.6): CALC selects
 * CRC32 (IEEE), CRC32C (Castagnoli), CRC16-CCITT or CRC16-XMODEM.
 * The engine processes each transferred word's bytes little-endian
 * (byte lanes of the written value); results compared against
 * Python zlib.crc32 / google-crc32c reference values in tests. */
static uint32_t dma_sniff_feed(uint32_t crc, uint32_t val, int bytes, int calc) {
    for (int b = 0; b < bytes; b++) {
        uint32_t byte = (val >> (8 * b)) & 0xFF;
        if (calc == 0) {        /* CRC32 IEEE, reflected */
            crc ^= byte;
            for (int k = 0; k < 8; k++)
                crc = (crc >> 1) ^ ((crc & 1) ? 0xEDB88320u : 0);
        } else if (calc == 1) { /* CRC32C, reflected */
            crc ^= byte;
            for (int k = 0; k < 8; k++)
                crc = (crc >> 1) ^ ((crc & 1) ? 0x82F63B78u : 0);
        } else {                /* CRC16 CCITT/XMODEM, MSB-first */
            crc ^= byte << 8;
            for (int k = 0; k < 8; k++)
                crc = (crc & 0x8000) ? ((crc << 1) ^ 0x1021) : (crc << 1);
            crc &= 0xFFFF;
        }
    }
    return crc;
}

/* Streaming SPI-RX DMA: channels whose read address is an SPI DR
 * register must not snapshot the RX FIFO at trigger time (the guest
 * clocks response bytes *after* arming RX DMA — synchronous model
 * drained only 0xFF echoes and SdFat never saw R1). Such channels
 * register here and are fed byte-by-byte from spi.c as transfers
 * complete, modelling hardware pacing. TX-to-DR stays synchronous. */
static void dma_do_transfer(int ch_idx);
static int dma_spi_rx_pending[2] = {-1, -1}; /* per SPI bus: channel or -1 */
static uint8_t dma_spi_rx_acc[4];
static int dma_spi_rx_acc_len;
static int dma_spi_rx_bus = -1;

static int dma_spi_dr_bus(uint32_t addr) {
    /* PL022 DR is at +0x08 within each SPI block; match on the block
     * window (RP2040 0x4003C000/0x40040000, RP2350 0x40080000/0x40084000
     * via the same matched bases spi_match uses). */
    extern int spi_match(uint32_t addr);
    int n = spi_match(addr);
    if (n < 0) return -1;
    uint32_t off = addr & 0xFFFu;
    if (off < 8 || off > 0xC) return -1; /* DR at +8 (+aliases */
    return n;
}

static int dma_spi_rx_feed_one(int spi_num, uint8_t byte) {
    int ch = (spi_num >= 0 && spi_num < 2) ? dma_spi_rx_pending[spi_num] : -1;
    if (ch < 0) return 0;
    dma_channel_t *c = &dma_state.ch[ch];
    int rp2350 = membus_rp2350_mode;
    int data_size = (c->ctrl & DMA_CTRL_DATA_SIZE_MASK) >> DMA_CTRL_DATA_SIZE_SHIFT;
    int step = (data_size == DMA_SIZE_BYTE) ? 1 : (data_size == DMA_SIZE_HALFWORD) ? 2 : 4;
    dma_spi_rx_acc[dma_spi_rx_acc_len++] = byte;
    if ((uint32_t)dma_spi_rx_acc_len < (uint32_t)step) return 1;
    /* one beat complete */
    uint32_t v = 0;
    for (int i = 0; i < step && i < dma_spi_rx_acc_len; i++)
        v |= (uint32_t)dma_spi_rx_acc[i] << (8 * i);
    dma_spi_rx_acc_len = 0;
    uint32_t dst = c->write_addr;
    if (step == 1) mem_write8(dst, (uint8_t)v);
    else if (step == 2) mem_write16(dst, (uint16_t)v);
    else mem_write32(dst, v);
    int incr_write = (c->ctrl & (rp2350 ? DMA_CTRL_RP2350_INCR_WRITE
                                        : DMA_CTRL_INCR_WRITE)) != 0;
    if (incr_write) c->write_addr = dst + step;
    if (c->trans_count > 0) c->trans_count--;
    if (c->trans_count == 0) {
        dma_spi_rx_pending[spi_num] = -1;
        if (!(c->ctrl & (rp2350 ? DMA_CTRL_RP2350_IRQ_QUIET : DMA_CTRL_IRQ_QUIET))) {
            dma_state.intr |= (1u << ch);
            if (dma_state.inte0 & (1u << ch))
                nvic_signal_rp2350_irq(IRQ_DMA_IRQ_0);
            if (dma_state.inte1 & (1u << ch))
                nvic_signal_rp2350_irq(IRQ_DMA_IRQ_1);
        }
        int chain_to = (c->ctrl & (rp2350 ? DMA_CTRL_RP2350_CHAIN_TO_MASK
                                          : DMA_CTRL_CHAIN_TO_MASK)) >>
                       (rp2350 ? DMA_CTRL_RP2350_CHAIN_TO_SHIFT
                               : DMA_CTRL_CHAIN_TO_SHIFT);
        timing_advance_cycles(4);
        if (chain_to != ch && chain_to < DMA_NUM_CHANNELS)
            dma_do_transfer(chain_to);
    }
    return 1;
}

/* Drain bytes already sitting in the SPI RX FIFO into the pending
 * RX channel (transfers that executed before the channel registered
 * landed in the FIFO; on hardware the channel would drain them). */
static void dma_spi_rx_drain_fifo(int bus) {
    spi_state_t *sp = &spi_state[bus];
    int wide = ((sp->cr0 & 0xF) >= 8);
    while (dma_spi_rx_pending[bus] >= 0 && sp->rx_count > 0) {
        uint16_t v = sp->rx_fifo[sp->rx_tail];
        sp->rx_tail = (sp->rx_tail + 1) % SPI_FIFO_SIZE;
        sp->rx_count--;
        if (wide) {
            dma_spi_rx_feed_one(bus, (uint8_t)(v >> 8));
            if (dma_spi_rx_pending[bus] >= 0)
                dma_spi_rx_feed_one(bus, (uint8_t)(v & 0xFF));
        } else {
            dma_spi_rx_feed_one(bus, (uint8_t)(v & 0xFF));
        }
    }
}

/* Adopt an armed-but-never-triggered SPI RX channel. pico-sdk
 * async_spi (CircuitPython MacroPad boot) arms the RX channel with
 * EN=1 + TREQ_SEL=DREQ_SPI_RX and never writes a trigger register:
 * hardware starts it on RX DREQ. Our synchronous model only
 * registered channels on trigger-write, so RX bytes were pushed to
 * the 8-deep FIFO and dropped and the completion IRQ never fired
 * (MacroPad stage-0 hang at the async_spi done-flag poll). A channel
 * with EN=1, trans_count>0 and READ_ADDR = this bus's DR can only be
 * such an armed RX channel. */
static int dma_spi_rx_adopt(int bus) {
    int rp2350 = membus_rp2350_mode;
    for (int i = 0; i < DMA_NUM_CHANNELS; i++) {
        dma_channel_t *c = &dma_state.ch[i];
        if (!(c->ctrl & DMA_CTRL_EN)) continue;
        uint32_t cnt = rp2350 ? (c->trans_count & 0x0FFFFFFFu) : c->trans_count;
        if (cnt == 0) continue;
        if (dma_spi_dr_bus(c->read_addr) != bus) continue;
        dma_spi_rx_pending[bus] = i;
        dma_spi_rx_bus = bus;
        dma_spi_rx_acc_len = 0;
        dma_spi_rx_drain_fifo(bus);
        return dma_spi_rx_pending[bus] >= 0;
    }
    return 0;
}

int dma_spi_rx_feed(int spi_num, uint8_t byte) {
    if (spi_num < 0 || spi_num >= 2) return 0;
    if (dma_spi_rx_pending[spi_num] < 0 && !dma_spi_rx_adopt(spi_num))
        return 0;
    return dma_spi_rx_feed_one(spi_num, byte);
}

static int dma_run_one(int ch_idx) {
    dma_channel_t *c = &dma_state.ch[ch_idx];

    if (!(c->ctrl & DMA_CTRL_EN))
        return -1;

    /* Streaming RX: source is an SPI DR register → defer to feed. */
    {
        int bus = dma_spi_dr_bus(c->read_addr);
        if (bus >= 0) {
            dma_spi_rx_pending[bus] = ch_idx;
            dma_spi_rx_bus = bus;
            dma_spi_rx_acc_len = 0;
            dma_spi_rx_drain_fifo(bus);
            return -1;
        }
    }

    /* RP2350 moved several CTRL fields (BSWAP 22->24, IRQ_QUIET 21->23,
     * INCR_WRITE 5->6, CHAIN_TO 14:11->16:13, ...). Decode by arch. */
    int rp2350 = membus_rp2350_mode;

    uint32_t count = c->trans_count;
    if (rp2350)
        count &= 0x0FFFFFFFu;  /* TRANS_COUNT is 28-bit + MODE[31:28] on RP2350 */
    if (count == 0)
        return -1;

    int data_size = (c->ctrl & DMA_CTRL_DATA_SIZE_MASK) >> DMA_CTRL_DATA_SIZE_SHIFT;    int incr_read  = (c->ctrl & DMA_CTRL_INCR_READ)  ? 1 : 0;
    int incr_write = (c->ctrl & (rp2350 ? DMA_CTRL_RP2350_INCR_WRITE
                                        : DMA_CTRL_INCR_WRITE)) ? 1 : 0;
    int bswap      = (c->ctrl & (rp2350 ? DMA_CTRL_RP2350_BSWAP
                                        : DMA_CTRL_BSWAP))      ? 1 : 0;
    { static int den = -1; if (den < 0) den = getenv("PICOEMU_CYW43_TRACE") ? 1 : 0;
      if (den) fprintf(stderr, "[DMA-TRACE] ch=%d count=%u ctrl=0x%08X size=%d r=%d w=%d swap=%d src=0x%08X dst=0x%08X\n",
                       ch_idx, count, c->ctrl, data_size, incr_read, incr_write, bswap, c->read_addr, c->write_addr); }
    { static int wtr = -1; if (wtr < 0) wtr = getenv("PICOEMU_W6300_TRACE") ? 1 : 0;
      if (wtr) {
          int p = pio_match(c->write_addr);
          int pr = pio_match(c->read_addr);
          if (p >= 0 || pr >= 0)
              fprintf(stderr, "[W6300-QSPI] DMA ch=%d count=%u size=%d r=%d w=%d src=0x%08X%s dst=0x%08X%s\n",
                      ch_idx, count, data_size, incr_read, incr_write,
                      c->read_addr, pr >= 0 ? " (PIO)" : "",
                      c->write_addr, p >= 0 ? " (PIO)" : "");
      } }

    uint32_t src = c->read_addr;
    uint32_t dst = c->write_addr;
    uint32_t step;


    switch (data_size) {
    case DMA_SIZE_BYTE:     step = 1; break;
    case DMA_SIZE_HALFWORD: step = 2; break;
    default:                step = 4; break;  /* DMA_SIZE_WORD */
    }

    /* Sniffer: when enabled, feed every transferred word (post-bswap,
     * as written) through the CRC32/CRC32C engine selected in
     * SNIFF_CTRL.CALC. SNIFF_DATA holds the running result. */
    int sniff_en = (c->ctrl & (rp2350 ? DMA_CTRL_RP2350_SNIFF_EN
                                      : DMA_CTRL_SNIFF_EN)) != 0;
    uint32_t sniff_calc = (dma_state.sniff_ctrl >> 1) & 3; /* 0=CRC32,1=CRC32C,2=CRC16_CCITT,3=CRC16_XMODEM */
    for (uint32_t i = 0; i < count; i++) {
        switch (data_size) {
        case DMA_SIZE_BYTE: {
            uint8_t val = mem_read8(src);
            if (sniff_en) dma_state.sniff_data = dma_sniff_feed(dma_state.sniff_data, val, 1, sniff_calc);
            mem_write8(dst, val);
            break;
        }
        case DMA_SIZE_HALFWORD: {
            uint16_t val = mem_read16(src);
            if (bswap) val = (uint16_t)((val >> 8) | (val << 8));
            if (sniff_en) dma_state.sniff_data = dma_sniff_feed(dma_state.sniff_data, val, 2, sniff_calc);
            mem_write16(dst, val);
            break;
        }
        default: {  /* WORD */
            uint32_t val = mem_read32(src);
            if (bswap) val = ((val >> 24) & 0xFF) | ((val >> 8) & 0xFF00) |
                             ((val << 8) & 0xFF0000) | ((val << 24) & 0xFF000000);
            if (sniff_en) dma_state.sniff_data = dma_sniff_feed(dma_state.sniff_data, val, 4, sniff_calc);
            mem_write32(dst, val);
            break;
        }
        }

        if (incr_read)  src += step;
        if (incr_write) dst += step;
    }

    /* DMA timing model (RP2350 shared-engine class): charge start
     * latency + one cycle per transferred beat + chain turnaround
     * when the chained channel runs its own transfer. This keeps
     * trigger-to- completion intervals in the right cycle class. */
    timing_advance_cycles(4 + count);
    /* Update addresses to final positions */
    c->read_addr = src;
    c->write_addr = dst;
    c->trans_count = 0;  /* Transfer complete */

    /* Set interrupt if not IRQ_QUIET */
    if (!(c->ctrl & (rp2350 ? DMA_CTRL_RP2350_IRQ_QUIET : DMA_CTRL_IRQ_QUIET))) {
        dma_state.intr |= (1u << ch_idx);
        /* Signal NVIC if enabled in INTE0 or INTE1 */
        if (dma_state.inte0 & (1u << ch_idx))
            nvic_signal_rp2350_irq(IRQ_DMA_IRQ_0);
        if (dma_state.inte1 & (1u << ch_idx))
            nvic_signal_rp2350_irq(IRQ_DMA_IRQ_1);
    }

    /* Chain: if CHAIN_TO != self, trigger the chained channel */
    int chain_to = (c->ctrl & (rp2350 ? DMA_CTRL_RP2350_CHAIN_TO_MASK
                                      : DMA_CTRL_CHAIN_TO_MASK)) >>
                   (rp2350 ? DMA_CTRL_RP2350_CHAIN_TO_SHIFT
                           : DMA_CTRL_CHAIN_TO_SHIFT);
    if (chain_to != ch_idx && chain_to < DMA_NUM_CHANNELS) {
        return chain_to;
    }
    return -1;
}
/* Top-level transfer entry: chase the CHAIN_TO graph iteratively
 * with a per-trigger budget. Hardware paces chained peripheral
 * transfers (e.g. PicoDVI scanout A<->B ping-pong) by DREQ; this
 * synchronous model executes beats instantly, so an unbounded
 * chain would recurse forever (host stack overflow, pico-smsplus
 * SIGSEGV). Re-entrant triggers raised by register writes during
 * beats (ping-pong via CTRL_TRIG destinations) are deferred into
 * dma_pending_mask and processed by this outermost loop instead of
 * recursing. The budget stops a perpetual burst at the top level;
 * guest IRQ/DREQ retriggers resume pacing on later host steps. */
static int dma_active_depth;
static uint32_t dma_pending_mask;

static void dma_do_transfer(int ch_idx) {
    if (dma_active_depth > 0) {
        if (ch_idx >= 0 && ch_idx < DMA_NUM_CHANNELS)
            dma_pending_mask |= (1u << ch_idx);
        return;
    }
    dma_active_depth++;
    int budget = 100000;
    int cur = ch_idx;
    while (cur >= 0) {
        int next = dma_run_one(cur);
        if (dma_pending_mask) {
            cur = __builtin_ctz(dma_pending_mask);
            dma_pending_mask &= ~(1u << cur);
        } else {
            cur = next;
        }
        if (cur < 0 || --budget <= 0) {
            dma_pending_mask = 0;
            break;
        }
    }
    dma_active_depth--;
}

/* ========================================================================
 * Channel Register Access Helpers
 *
 * Each channel has 4 alias layouts (0x00-0x3F within the channel block).
 * All aliases access the same 4 fields (CTRL, READ_ADDR, WRITE_ADDR,
 * TRANS_COUNT) but in different orders. The last register in each alias
 * is the "trigger" register — writing it starts a transfer.
 *
 * Alias 0: READ_ADDR, WRITE_ADDR, TRANS_COUNT, CTRL_TRIG
 * Alias 1: CTRL, READ_ADDR, WRITE_ADDR, TRANS_COUNT_TRIG
 * Alias 2: CTRL, TRANS_COUNT, READ_ADDR, WRITE_ADDR_TRIG
 * Alias 3: CTRL, WRITE_ADDR, TRANS_COUNT, READ_ADDR_TRIG
 * ======================================================================== */

/* Map alias register offset (0x00-0x3F) to field + is_trigger */
enum dma_field { F_CTRL, F_READ, F_WRITE, F_COUNT };

static void ch_field_write(int ch, enum dma_field f, uint32_t val, int trigger) {
    dma_channel_t *c = &dma_state.ch[ch];
    switch (f) {
    case F_CTRL:
        /* Preserve read-only bits; handle W1C for error flags.
         * BUSY position is arch-dependent (RP2040:24, RP2350:26) —
         * using the wrong mask silently strips RP2350 BSWAP (bit 24). */
        {
            uint32_t w1c = val & (DMA_CTRL_WRITE_ERROR | DMA_CTRL_READ_ERROR);
            c->ctrl &= ~w1c;  /* Clear error flags that are written as 1 */
            /* Write all other writable bits */
            uint32_t busy = membus_rp2350_mode ? DMA_CTRL_RP2350_BUSY : DMA_CTRL_BUSY;
            uint32_t writable = ~(busy | DMA_CTRL_AHB_ERROR |
                                  DMA_CTRL_WRITE_ERROR | DMA_CTRL_READ_ERROR);
            c->ctrl = (c->ctrl & ~writable) | (val & writable);
        }
        break;
    case F_READ:  c->read_addr = val; break;
    case F_WRITE: c->write_addr = val; break;
    case F_COUNT: c->trans_count = val; break;
    }
    if (trigger) {
        dma_do_transfer(ch);
    }
}

static uint32_t ch_field_read(int ch, enum dma_field f) {
    dma_channel_t *c = &dma_state.ch[ch];
    switch (f) {
    case F_CTRL:  return c->ctrl;
    case F_READ:  return c->read_addr;
    case F_WRITE: return c->write_addr;
    case F_COUNT: return c->trans_count;
    }
    return 0;
}

/* Alias layout tables: [alias][reg_within_alias] -> field */
static const enum dma_field alias_layout[4][4] = {
    /* Alias 0 */ { F_READ,  F_WRITE, F_COUNT, F_CTRL  },
    /* Alias 1 */ { F_CTRL,  F_READ,  F_WRITE, F_COUNT },
    /* Alias 2 */ { F_CTRL,  F_COUNT, F_READ,  F_WRITE },
    /* Alias 3 */ { F_CTRL,  F_WRITE, F_COUNT, F_READ  },
};

/* ========================================================================
 * Register Read
 * ======================================================================== */

uint32_t dma_read32(uint32_t offset) {
    /* Per-channel registers: 12 channels * 0x40 = 0x300 */
    if (offset < DMA_NUM_CHANNELS * DMA_CH_STRIDE) {
        int ch = offset / DMA_CH_STRIDE;
        int reg = offset % DMA_CH_STRIDE;
        int alias = reg / 0x10;         /* 0-3 */
        int field_idx = (reg % 0x10) / 4;  /* 0-3 */
        return ch_field_read(ch, alias_layout[alias][field_idx]);
    }

    /* Global registers */
    switch (offset) {
    case DMA_INTR:  return dma_state.intr;
    case DMA_INTE0: return dma_state.inte0;
    case DMA_INTF0: return dma_state.intf0;
    case DMA_INTS0: return (dma_state.intr | dma_state.intf0) & dma_state.inte0;
    case DMA_INTE1: return dma_state.inte1;
    case DMA_INTF1: return dma_state.intf1;
    case DMA_INTS1: return (dma_state.intr | dma_state.intf1) & dma_state.inte1;
    case DMA_TIMER0: return dma_state.timer[0];
    case DMA_TIMER1: return dma_state.timer[1];
    case DMA_TIMER2: return dma_state.timer[2];
    case DMA_TIMER3: return dma_state.timer[3];
    case DMA_MULTI_CHAN_TRIGGER: return 0;  /* Write-only */
    case DMA_SNIFF_CTRL: return dma_state.sniff_ctrl;
    case DMA_SNIFF_DATA: return dma_state.sniff_data;
    case DMA_FIFO_LEVELS: return 0;  /* All FIFOs empty */
    case DMA_CHAN_ABORT: return 0;    /* Write-only */
    case DMA_N_CHANNELS: return DMA_NUM_CHANNELS;
    default: return 0;
    }
}

/* ========================================================================
 * Register Write
 * ======================================================================== */

void dma_write32(uint32_t offset, uint32_t val) {
    /* Per-channel registers */
    if (offset < DMA_NUM_CHANNELS * DMA_CH_STRIDE) {
        int ch = offset / DMA_CH_STRIDE;
        int reg = offset % DMA_CH_STRIDE;
        int alias = reg / 0x10;
        int field_idx = (reg % 0x10) / 4;
        /* Last register in each alias block is the trigger */
        int is_trigger = (field_idx == 3);
        ch_field_write(ch, alias_layout[alias][field_idx], val, is_trigger);
        return;
    }

    /* Global registers */
    switch (offset) {
    case DMA_INTR:
        /* Write-1-to-clear */
        dma_state.intr &= ~val;
        break;
    case DMA_INTE0:
        dma_state.inte0 = val & ((1u << DMA_NUM_CHANNELS) - 1);
        break;
    case DMA_INTF0:
        dma_state.intf0 = val & ((1u << DMA_NUM_CHANNELS) - 1);
        break;
    case DMA_INTE1:
        dma_state.inte1 = val & ((1u << DMA_NUM_CHANNELS) - 1);
        break;
    case DMA_INTF1:
        dma_state.intf1 = val & ((1u << DMA_NUM_CHANNELS) - 1);
        break;
    case DMA_TIMER0: dma_state.timer[0] = val; break;
    case DMA_TIMER1: dma_state.timer[1] = val; break;
    case DMA_TIMER2: dma_state.timer[2] = val; break;
    case DMA_TIMER3: dma_state.timer[3] = val; break;
    case DMA_MULTI_CHAN_TRIGGER:
        /* Trigger all channels indicated by set bits. SPI-RX-source
         * channels register first so TX beats in the same trigger
         * feed them (hardware arms both before any beat flows). */
        for (int pass = 0; pass < 2; pass++) {
            for (int i = 0; i < DMA_NUM_CHANNELS; i++) {
                if (!(val & (1u << i))) continue;
                int is_rx = dma_spi_dr_bus(dma_state.ch[i].read_addr) >= 0;
                if ((pass == 0) == is_rx)
                    dma_do_transfer(i);
            }
        }
        break;
    case DMA_SNIFF_CTRL:
        dma_state.sniff_ctrl = val;
        break;
    case DMA_SNIFF_DATA:
        dma_state.sniff_data = val;
        break;
    case DMA_CHAN_ABORT:
        /* Abort channels - for our synchronous model, transfers are already complete.
         * Just clear trans_count for indicated channels. */
        for (int i = 0; i < DMA_NUM_CHANNELS; i++) {
            if (val & (1u << i)) {
                dma_state.ch[i].trans_count = 0;
            }
        }
        break;
    default:
        break;
    }
}
