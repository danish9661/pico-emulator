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

/* RP2350 DMA global-register layout (datasheet register list; SDK
 * hardware/regs/dma.h): INTR/INTE0..INTS1 keep the RP2040 offsets
 * (0x400-0x41F), but RP2350 adds INTE2/3-class registers at
 * 0x420-0x43F, shifting TIMER0..N_CHANNELS up by 0x20 (TIMER0 0x440,
 * MULTI_CHAN_TRIGGER 0x450, SNIFF_CTRL 0x454, FIFO_LEVELS 0x460,
 * CHAN_ABORT 0x464, N_CHANNELS 0x468). Firmware compiled for RP2350
 * therefore triggers channels via MULTI_CHAN_TRIG at 0x450; decoding
 * it at the RP2040 offset (0x430) dropped the trigger on the floor —
 * streaming PIO-fed DMA (frank-c64 OL HDMI TMDS) never started, its
 * DMA_IRQ_0 row interrupt never fired, and core0 hung in video_init
 * until the watchdog reboot loop. Translate the shifted window back
 * to the internal RP2040 offsets when in RP2350 mode. (INTE2/INTF2/
 * INTS2/3 at guest 0x420-0x43F stay unmodelled, as before.) */
static uint32_t dma_global_offset_rp2350(uint32_t offset) {
    if (!membus_rp2350_mode) return offset;
    if (offset >= 0x440 && offset <= 0x468)
        return offset - 0x20;
    /* Guest 0x420..0x43F is the RP2350 INTE2/INTF2/INTS2/INTS3 group:
     * those internal offsets spell TIMER0/MULTI_CHAN_TRIGGER on the
     * RP2040 layout, so map the window to an unimplemented offset
     * (reads 0) rather than letting it alias the trigger. */
    if (offset >= 0x420 && offset < 0x440)
        return 0x4C0;
    return offset;
}

/* ========================================================================
 * Initialization
 * ======================================================================== */

/* Deferred chain hops into synchronous DREQ-paced partners
 * (SPI/QSPI-class TREQ, treq>=16, PERMANENT excluded, and no
 * modelled pace generator — HSTX/DMA-timer partners go through
 * the paced-beat path instead).  On hardware such a partner runs
 * over peripheral time while the completion handler reprograms
 * the sibling; running it instantly inside the trigger write
 * (the synchronous model's chain chase) consumes the hop on a
 * stale count=0 channel before the handler runs (PicoPeanutGB
 * HSTX watchdog loop).  Defer until the handler's reprogramming
 * lands (next DMA access flushes ready hops) or a bounded cycle
 * age elapses via dma_deferred_step() from timing_tick. */
static uint32_t dma_deferred_chain_mask;
static uint32_t dma_deferred_age_cycles;
static int dma_in_deferred_process;

void dma_init(void) {
    memset(&dma_state, 0, sizeof(dma_state));
    dma_deferred_chain_mask = 0;
    dma_deferred_age_cycles = 0;
    dma_in_deferred_process = 0;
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

/* ========================================================================
 * Paced (DREQ) streaming transfers
 *
 * Datasheet semantics (RP2350 SDK hardware/regs/dma.h, CTRL_TRIG):
 * TREQ_SEL selects the transfer-request signal that paces the channel:
 * "0x0 to 0x3a -> select DREQ n as TREQ" (one beat per DREQ assertion),
 * "0x3f -> Permanent request, for unpaced transfers". CHAIN_TO triggers
 * the next channel when this one completes; BUSY (bit 26 RP2350 /
 * bit 24 RP2040) reads 1 while a transfer is in flight; with
 * IRQ_QUIET clear, each completed transfer block asserts the channel
 * interrupt (no BLOCK_IRQ register exists on RP2350 — the per-block
 * IRQ is the completion IRQ unless IRQ_QUIET defers it to the end of
 * a control-block chain).
 *
 * This model paces the two rate-based TREQ sources — DREQ_HSTX (52,
 * RP2350) and the fractional DMA pacing timers (59-62, "produces TREQ
 * assertions at a rate set by ((X/Y) * sys_clk)", regs/dma.h
 * DMA_TIMER0) — driven by dma_service_cycles() from the CPU timing
 * tick. Channels paced by FIFO-ready DREQs (PIO/SPI/UART/PWM/I2C/ADC/
 * XIP) keep the pre-existing synchronous behaviour above (SPI-RX
 * already streams byte-wise via dma_spi_rx_feed). Synchronous models
 * complete a whole transfer inside the trigger write, which breaks
 * chained ping-pong guests (frank-c64/murm OL: the handler reprograms
 * the just-completed channel *without triggering it*, expecting the
 * sibling's chain trigger two rows later — with instant completion
 * both channels finish before the handler runs and nothing ever
 * re-triggers).
 * ======================================================================== */

/* HSTX control-block readback (devtools.c): CSR at offset 0. */
extern uint32_t hstx_read(uint32_t offset);

static int dma_treq_sel(const dma_channel_t *c) {
    int rp2350 = membus_rp2350_mode;
    return (int)((c->ctrl & (rp2350 ? DMA_CTRL_RP2350_TREQ_SEL_MASK
                                     : DMA_CTRL_TREQ_SEL_MASK)) >>
                 (rp2350 ? DMA_CTRL_RP2350_TREQ_SEL_SHIFT
                         : DMA_CTRL_TREQ_SEL_SHIFT));
}

static uint32_t dma_remaining(const dma_channel_t *c) {
    /* RP2350 TRANS_COUNT is 28-bit COUNT + MODE[31:28]. */
    return membus_rp2350_mode ? (c->trans_count & 0x0FFFFFFFu)
                              : c->trans_count;
}

/* Pace source for a channel, or -1 if its TREQ_SEL has no modelled
 * pace generator (synchronous completion, as before). */
static int dma_pace_source(const dma_channel_t *c) {
    int treq = dma_treq_sel(c);
    if (treq == DMA_TREQ_HSTX && membus_rp2350_mode) return treq;
    if (treq >= DMA_TREQ_DMA_TIMER0 && treq <= DMA_TREQ_DMA_TIMER0 + 3)
        return treq;
    return -1;
}

/* Transfers left for a paced channel: live counter while active,
 * reload value while idle (a trigger copies reload -> live). */
static uint32_t dma_paced_remaining(const dma_channel_t *c) {
    return c->paced_active ? c->live_count : c->reload_count;
}

static void dma_arm_paced(int ch_idx) {
    dma_channel_t *c = &dma_state.ch[ch_idx];
    c->paced_active = 1;
    c->pace_credit = 0;
    c->live_count = c->reload_count;
    c->live_read = c->read_addr;
    c->live_write = c->write_addr;
    dma_state.paced_mask |= (1u << ch_idx);
}

static void dma_disarm_paced(int ch_idx) {
    dma_channel_t *c = &dma_state.ch[ch_idx];
    if (c->paced_active) {
        /* Commit live pointers/counter to the architectural regs. */
        c->read_addr = c->live_read;
        c->write_addr = c->live_write;
        c->trans_count = membus_rp2350_mode
            ? ((c->trans_count & 0xF0000000u) | c->live_count)
            : c->live_count;
    }
    c->paced_active = 0;
    c->pace_credit = 0;
    dma_state.paced_mask &= ~(1u << ch_idx);
}

/* One transfer beat of a paced channel: identical data path to the
 * synchronous loop in dma_run_one (size/Bswap/sniffer feed, incr
 * rules), updating the live channel registers per beat. */
static void dma_do_beat(int ch_idx) {
    dma_channel_t *c = &dma_state.ch[ch_idx];
    int rp2350 = membus_rp2350_mode;
    int data_size = (c->ctrl & DMA_CTRL_DATA_SIZE_MASK) >> DMA_CTRL_DATA_SIZE_SHIFT;
    int incr_read  = (c->ctrl & DMA_CTRL_INCR_READ)  ? 1 : 0;
    int incr_write = (c->ctrl & (rp2350 ? DMA_CTRL_RP2350_INCR_WRITE
                                        : DMA_CTRL_INCR_WRITE)) ? 1 : 0;
    int bswap      = (c->ctrl & (rp2350 ? DMA_CTRL_RP2350_BSWAP
                                        : DMA_CTRL_BSWAP))      ? 1 : 0;
    uint32_t step = (data_size == DMA_SIZE_BYTE) ? 1
                  : (data_size == DMA_SIZE_HALFWORD) ? 2 : 4;
    int sniff_en = (c->ctrl & (rp2350 ? DMA_CTRL_RP2350_SNIFF_EN
                                      : DMA_CTRL_SNIFF_EN)) != 0;
    uint32_t sniff_calc = (dma_state.sniff_ctrl >> 1) & 3;
    uint32_t src = c->live_read;
    uint32_t dst = c->live_write;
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
    default: {
        uint32_t val = mem_read32(src);
        if (bswap) val = ((val >> 24) & 0xFF) | ((val >> 8) & 0xFF00) |
                         ((val << 8) & 0xFF0000) | ((val << 24) & 0xFF000000);
        if (sniff_en) dma_state.sniff_data = dma_sniff_feed(dma_state.sniff_data, val, 4, sniff_calc);
        mem_write32(dst, val);
        break;
    }
    }
    if (incr_read)  c->live_read = src + step;
    if (incr_write) c->live_write = dst + step;
    /* Count down the live counter (RP2350 MODE=ENDLESS never does). */
    if (!(rp2350 && ((c->trans_count >> 28) == 0xFu))) {
        if (c->live_count) c->live_count--;
    }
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

    /* Paced channels (TREQ = HSTX / DMA_TIMERn): arm here; beats are
     * driven by dma_service_cycles() from the timing tick, one beat
     * per DREQ pulse, so completion/IRQ/chain happen in guest-cycle
     * time — not inside this trigger write. */
    if (dma_pace_source(c) >= 0 && dma_paced_remaining(c) > 0) {
        dma_arm_paced(ch_idx);
        return -1;
    }

    /* RP2350 moved several CTRL fields (BSWAP 22->24, IRQ_QUIET 21->23,
     * INCR_WRITE 5->6, CHAIN_TO 14:11->16:13, ...). Decode by arch. */
    int rp2350 = membus_rp2350_mode;

    /* Reload model (RP2040/RP2350 datasheets, DMA_CH_TRANS_COUNT):
     * writing TRANS_COUNT sets the RELOAD value; each trigger copies
     * it into the live counter, so a channel "can be started multiple
     * times" by a bare READ_ADDR/WRITE_ADDR/CTRL trigger write (the
     * SDK dma_channel_set_read_addr(..., true) restart idiom used by
     * pico-examples dma/channel_irq). The synchronous completion path
     * below zeroes trans_count, so copy reload -> live here whenever
     * the live counter is exhausted. The paced path above already
     * reloads via dma_arm_paced. */
    if (c->trans_count == 0 && c->reload_count > 0) {
        c->trans_count = rp2350
            ? ((c->trans_count & 0xF0000000u) | c->reload_count)
            : c->reload_count;
    }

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
    /* Transfer complete: live counter exhausted (reload value kept
     * for the next trigger, above); on RP2350 the MODE field in
     * TRANS_COUNT[31:28] survives completion, as in the paced path. */
    c->trans_count = rp2350 ? (c->trans_count & 0xF0000000u) : 0;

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

/* Partner is DREQ-paced in hardware time but synchronous in this
 * model (no pace generator): chain hops into it defer. */
static int dma_chain_defer_partner(int ch_idx) {
    dma_channel_t *c = &dma_state.ch[ch_idx];
    int treq = dma_treq_sel(c);
    if (treq < 16 || treq == 0x3F) return 0;
    if (dma_pace_source(c) >= 0) return 0; /* paced beats arm it */
    return 1;
}

static void dma_process_deferred(uint32_t mask, int require_programmed) {
    if (!mask || dma_active_depth > 0 || dma_in_deferred_process) return;
    mask &= dma_deferred_chain_mask;
    if (!mask) return;
    if (require_programmed) {
        uint32_t ready = 0;
        for (int i = 0; i < DMA_NUM_CHANNELS; i++) {
            if (!(mask & (1u << i))) continue;
            dma_channel_t *c = &dma_state.ch[i];
            uint32_t cnt = membus_rp2350_mode ? (c->trans_count & 0x0FFFFFFFu)
                                              : c->trans_count;
            if ((c->ctrl & DMA_CTRL_EN) && cnt > 0) ready |= (1u << i);
        }
        mask = ready;
        if (!mask) return;
    }
    dma_deferred_chain_mask &= ~mask;
    dma_in_deferred_process = 1;
    for (int i = 0; i < DMA_NUM_CHANNELS; i++) {
        if (mask & (1u << i))
            dma_do_transfer(i);
    }
    dma_in_deferred_process = 0;
    if (!dma_deferred_chain_mask) dma_deferred_age_cycles = 0;
}

/* Per-instruction fallback (cpu.c timing_tick): deferred hops whose
 * guest never writes DMA registers again still run after a bounded
 * age (~4096 cycles: generous vs an IRQ-entry + reprogram window,
 * short vs a scanline). */
void dma_deferred_step(uint32_t cycles) {
    if (!dma_deferred_chain_mask) {
        dma_deferred_age_cycles = 0;
        return;
    }
    if (dma_active_depth > 0 || dma_in_deferred_process) return;
    dma_deferred_age_cycles += cycles;
    if (dma_deferred_age_cycles >= 4096)
        dma_process_deferred(dma_deferred_chain_mask, 0);
}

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
        int from_chain = 0;
        if (dma_pending_mask) {
            cur = __builtin_ctz(dma_pending_mask);
            dma_pending_mask &= ~(1u << cur);
        } else {
            cur = next;
            from_chain = 1;
        }
        if (from_chain && cur >= 0 && dma_chain_defer_partner(cur)) {
            dma_deferred_chain_mask |= (1u << cur);
            break;
        }
        if (cur < 0 || --budget <= 0) {
            dma_pending_mask = 0;
            break;
        }
    }
    dma_active_depth--;
}

/* Paced-beat service: advance every armed HSTX/DMA-timer-paced channel
 * by the DREQ pulses earned in `cycles` guest cycles. Generator rates:
 * - DMA_TIMERn: (X/Y) TREQs per sys_clk cycle (fractional Bresenham
 *   accumulator; Y=0 or X=0 earns no pulses).
 * - HSTX: one word drained per N_SHIFTS HSTX cycles while CSR.EN=1
 *   (SDK hstx_ctrl.h CSR fields; devtools serialize uses the same
 *   N_SHIFTS decode, 0 meaning 32). HSTX cycles are charged as sys
 *   cycles here — the emulator tracks no separate HSTX clock domain,
 *   so the exact sys:HSTX ratio is approximated 1:1. The 8-deep FIFO
 *   burst credit is likewise folded into the rate (no instant beats).
 * Called from cpu.c timing_tick() and directly by unit tests. Pulses
 * earned while a synchronous transfer is executing (its cycle charge
 * re-enters timing_tick) are dropped, matching the sync model's
 * best-effort cycle accounting; the service re-entry guard prevents
 * recursive beat execution from inside a beat's own bus writes. */
static int dma_service_depth;

void dma_service_cycles(uint32_t cycles) {
    if (!cycles || !dma_state.paced_mask) return;
    if (dma_service_depth || dma_active_depth > 0) return;
    dma_service_depth++;

    uint32_t pulses_hstx = 0;
    uint32_t pulses_timer[4] = {0, 0, 0, 0};
    int need_hstx = 0;
    int need_timer[4] = {0, 0, 0, 0};
    for (int ch = 0; ch < DMA_NUM_CHANNELS; ch++) {
        if (!(dma_state.paced_mask & (1u << ch))) continue;
        int src = dma_pace_source(&dma_state.ch[ch]);
        if (src == DMA_TREQ_HSTX) need_hstx = 1;
        else if (src >= DMA_TREQ_DMA_TIMER0 && src <= DMA_TREQ_DMA_TIMER0 + 3)
            need_timer[src - DMA_TREQ_DMA_TIMER0] = 1;
    }
    if (need_hstx) {
        uint32_t csr = hstx_read(0);
        if (csr & 1u) { /* CSR_EN: shifter drains the FIFO */
            uint32_t interval = (csr >> 16) & 0x1Fu;
            if (!interval) interval = 32;
            uint64_t acc = (uint64_t)dma_state.hstx_acc + cycles;
            pulses_hstx = (uint32_t)(acc / interval);
            dma_state.hstx_acc = (uint32_t)(acc % interval);
            if (pulses_hstx > 1000000u) pulses_hstx = 1000000u;
        }
    }
    for (int n = 0; n < 4; n++) {
        if (!need_timer[n]) continue;
        uint32_t x = (dma_state.timer[n] >> 16) & 0xFFFFu;
        uint32_t y = dma_state.timer[n] & 0xFFFFu;
        if (!x || !y) continue;
        uint64_t acc = (uint64_t)dma_state.timer_acc[n] + (uint64_t)cycles * x;
        uint64_t pulses = acc / y;
        dma_state.timer_acc[n] = (uint32_t)(acc % y);
        pulses_timer[n] = pulses > 1000000u ? 1000000u : (uint32_t)pulses;
    }

    /* Distribute pulses as beat credit (capped at what the channel
     * can still consume; ENDLESS-mode excess is dropped). */
    for (int ch = 0; ch < DMA_NUM_CHANNELS; ch++) {
        if (!(dma_state.paced_mask & (1u << ch))) continue;
        dma_channel_t *c = &dma_state.ch[ch];
        int src = dma_pace_source(c);
        uint32_t pulses = 0;
        if (src == DMA_TREQ_HSTX) pulses = pulses_hstx;
        else if (src >= DMA_TREQ_DMA_TIMER0 && src <= DMA_TREQ_DMA_TIMER0 + 3)
            pulses = pulses_timer[src - DMA_TREQ_DMA_TIMER0];
        if (!pulses) continue;
        uint64_t credit = (uint64_t)c->pace_credit + pulses;
        int endless = membus_rp2350_mode && ((c->trans_count >> 28) == 0xFu);
        uint32_t cap = endless ? 100000u : c->live_count;
        if (credit > cap) credit = cap;
        c->pace_credit = (uint32_t)credit;
    }

    /* Run beats. Register writes caused by beats (e.g. a beat landing
     * on a CTRL_TRIG) defer through dma_pending_mask as in the
     * synchronous path; completions raise IRQ (unless IRQ_QUIET) and
     * collect their CHAIN_TO target to arm/run after this tick. */
    int chain_targets[DMA_NUM_CHANNELS];
    int nchain = 0;
    dma_active_depth++;
    uint32_t active_snapshot = dma_state.paced_mask;
    for (int ch = 0; ch < DMA_NUM_CHANNELS; ch++) {
        if (!(active_snapshot & (1u << ch))) continue;
        dma_channel_t *c = &dma_state.ch[ch];
        while (c->paced_active && c->pace_credit > 0) {
            c->pace_credit--;
            dma_do_beat(ch);
            int endless = membus_rp2350_mode &&
                          ((c->trans_count >> 28) == 0xFu);
            if (!endless && c->live_count == 0) {
                int rp2350 = membus_rp2350_mode;
                dma_disarm_paced(ch);
                if (!(c->ctrl & (rp2350 ? DMA_CTRL_RP2350_IRQ_QUIET
                                        : DMA_CTRL_IRQ_QUIET))) {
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
                if (chain_to != ch && chain_to < DMA_NUM_CHANNELS &&
                    nchain < DMA_NUM_CHANNELS)
                    chain_targets[nchain++] = chain_to;
                /* RP2350 TRANS_COUNT MODE=TRIGGER_SELF: re-trigger
                 * itself (reload -> live) in addition to CHAIN_TO. */
                if (rp2350 && ((c->trans_count >> 28) == 0x1u) &&
                    c->reload_count > 0)
                    dma_arm_paced(ch);
                break;
            }
        }
    }
    dma_active_depth--;
    while (dma_pending_mask) {
        int p = __builtin_ctz(dma_pending_mask);
        dma_pending_mask &= ~(1u << p);
        dma_do_transfer(p);
    }
    for (int i = 0; i < nchain; i++)
        dma_do_transfer(chain_targets[i]);
    dma_service_depth--;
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
            /* Clearing EN stops a paced transfer in flight. */
            if (c->paced_active && !(c->ctrl & DMA_CTRL_EN))
                dma_disarm_paced(ch);
        }
        break;
    case F_READ:  c->read_addr = val; break;
    case F_WRITE: c->write_addr = val; break;
    case F_COUNT:
        c->trans_count = val;
        /* Datasheet reload model: the write sets the reload value
         * copied into the live counter at the next trigger. */
        c->reload_count = membus_rp2350_mode ? (val & 0x0FFFFFFFu) : val;
        break;
    }
    if (trigger) {
        dma_do_transfer(ch);
    }
}

static uint32_t ch_field_read(int ch, enum dma_field f) {
    dma_channel_t *c = &dma_state.ch[ch];
    switch (f) {
    case F_CTRL: {
        /* BUSY reads 1 while a paced transfer is in flight (the
         * synchronous model never asserts it). */
        uint32_t busy = membus_rp2350_mode ? DMA_CTRL_RP2350_BUSY
                                           : DMA_CTRL_BUSY;
        return c->ctrl | (c->paced_active ? busy : 0);
    }
    /* While a paced transfer is active, the address/count registers
     * show the live (in-flight) values; writes by the guest update
     * the architectural registers harvested at the next arming. */
    case F_READ:  return c->paced_active ? c->live_read  : c->read_addr;
    case F_WRITE: return c->paced_active ? c->live_write : c->write_addr;
    case F_COUNT:
        if (c->paced_active)
            return membus_rp2350_mode
                ? ((c->trans_count & 0xF0000000u) | c->live_count)
                : c->live_count;
        return c->trans_count;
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

static uint32_t dma_read32_inner(uint32_t offset) {
    offset = dma_global_offset_rp2350(offset);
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

static void dma_write32_inner(uint32_t offset, uint32_t val) {
    offset = dma_global_offset_rp2350(offset);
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
        /* Abort channels: clear trans_count (synchronous transfers are
         * already complete) and disarm any paced transfer in flight
         * (BUSY clears with it, per the CHAN_ABORT register text). */
        for (int i = 0; i < DMA_NUM_CHANNELS; i++) {
            if (val & (1u << i)) {
                dma_state.ch[i].trans_count = 0;
                if (dma_state.ch[i].paced_active)
                    dma_disarm_paced(i);
            }
        }
        break;
    default:
        break;
    }
}

uint32_t dma_read32(uint32_t offset) {
    /* Run chains deferred before this read (polling guests observe
     * the post-transfer state); chains deferred by a transfer this
     * read triggers are not in the snapshot and stay deferred. */
    dma_process_deferred(dma_deferred_chain_mask, 1);
    return dma_read32_inner(offset);
}

void dma_write32(uint32_t offset, uint32_t val) {
    /* Snapshot chains deferred before this write: run them after
     * the write lands, so a handler's reprogramming write to a
     * channel is visible to the chain hop it unblocks. Chains
     * deferred by this write's own transfer wait for the next
     * guest DMA access. */
    uint32_t before = dma_deferred_chain_mask;
    dma_write32_inner(offset, val);
    dma_process_deferred(before, 1);
}
