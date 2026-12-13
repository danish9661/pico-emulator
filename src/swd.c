/*
 * SWD Debug Port + MEM-AP stub (pin-level responder). See swd.h for
 * the modelled/not-modelled scope and the dedicated-pad -> SIO-pin
 * mapping simplification.
 */
#include <string.h>
#include <stdlib.h>
#include "swd.h"
#include "gpio.h"
#include "emulator.h"   /* mem_read32/mem_write32 for AP DRW;
                           membus_rp2350_mode */

static int swd_on;
static int swd_clk_pin = SWD_DEFAULT_CLK_PIN;
static int swd_io_pin  = SWD_DEFAULT_IO_PIN;

/* DP/AP register state (exposed in swd.h for tests). These globals
 * are target 0's register bank: with a single responder they are
 * the whole model (unchanged behaviour); with N responders the
 * wire FSM mirrors target 0 into/out of them around every packet
 * (sync_in/out below), so existing single-target tests/probes that
 * poke swd_ap_wait_next etc. keep working. */
uint32_t swd_select_reg;
uint32_t swd_ctrl_stat_stored;
uint32_t swd_rdbuff_reg;
int      swd_sticky_err;
uint32_t swd_ap_csw;
uint32_t swd_ap_tar;

/* Dormancy state, TARGETSEL latch and AP back-pressure knobs
 * (exposed in swd.h). swd_dp_state starts DORMANT (0). */
int      swd_dp_state;
uint32_t swd_targetsel_reg;
int      swd_ap_wait_next;
int      swd_ap_fault_next;

/* One responder on the shared SWCLK/SWDIO bus. idcode 0 selects the
 * mode DPIDR (swd_dpidr()); explicit ids come from swd_add_target()
 * or the synthetic attach_n/env formula (see swd.h). */
typedef struct {
    uint32_t idcode;
    int state;
    uint32_t targetsel;
    uint32_t select_reg, ctrl_stat_stored, rdbuff;
    int sticky;
    uint32_t ap_csw, ap_tar, ap_storage[4];
    int wait_next, fault_next;
} swd_tgt_t;

static swd_tgt_t swd_tgts[SWD_MAX_TARGETS];
static int swd_ntgts = 1;
static int swd_cur = -1; /* executing target idx; -1 = none */

static void tgt_sync_in(swd_tgt_t *t) {
    if (t != &swd_tgts[0]) return;
    t->state = swd_dp_state;
    t->targetsel = swd_targetsel_reg;
    t->select_reg = swd_select_reg;
    t->ctrl_stat_stored = swd_ctrl_stat_stored;
    t->rdbuff = swd_rdbuff_reg;
    t->sticky = swd_sticky_err;
    t->ap_csw = swd_ap_csw;
    t->ap_tar = swd_ap_tar;
    t->wait_next = swd_ap_wait_next;
    t->fault_next = swd_ap_fault_next;
}
static void tgt_sync_out(swd_tgt_t *t) {
    if (t != &swd_tgts[0]) return;
    swd_dp_state = t->state;
    swd_targetsel_reg = t->targetsel;
    swd_select_reg = t->select_reg;
    swd_ctrl_stat_stored = t->ctrl_stat_stored;
    swd_rdbuff_reg = t->rdbuff;
    swd_sticky_err = t->sticky;
    swd_ap_csw = t->ap_csw;
    swd_ap_tar = t->ap_tar;
    swd_ap_wait_next = t->wait_next;
    swd_ap_fault_next = t->fault_next;
}

uint32_t swd_dpidr(void) {
    return membus_rp2350_mode ? SWD_DPIDR_RP2350 : SWD_DPIDR_RP2040;
}
static uint32_t tgt_idcode(const swd_tgt_t *t) {
    return t->idcode ? t->idcode : swd_dpidr();
}
static swd_tgt_t *tgt_cur(void) {
    return (swd_cur >= 0 && swd_cur < swd_ntgts) ? &swd_tgts[swd_cur] : NULL;
}

void swd_proto_reset(void); /* defined with the wire state machine below */

/* ========================================================================
 * DP/AP register semantics (executed when a valid packet is received)
 * ======================================================================== */

static uint32_t dp_read(swd_tgt_t *t, uint32_t addr2) {
    switch (addr2) {
    case 0: return tgt_idcode(t);
    case 1: { /* CTRL/STAT: CSYSPWRUPACK (bit29) follows the POWMAN
               * coresight wake source; CDBGPWRUPACK (bit28) hardwired
               * (no separate debug-domain power model). */
        extern int rp2350_powman_swd_pwrupack(void);
        return t->ctrl_stat_stored | 0x10000000u |
               (rp2350_powman_swd_pwrupack() ? 0x20000000u : 0u) |
               (t->sticky ? (1u << 19) : 0u);
    }
    case 2: return t->select_reg;
    default: return t->rdbuff;
    }
}

static void dp_write(swd_tgt_t *t, uint32_t addr2, uint32_t val) {
    switch (addr2) {
    case 0: /* ABORT: clear sticky error (real ABORT also clears
             * other sticky bits; this stub has only STICKYERR). */
        t->sticky = 0;
        break;
    case 1:
        t->ctrl_stat_stored = val & ~0x30000000u;
        /* CSYSPWRUPREQ (bit30) drives the POWMAN coresight wake
         * source on the active POWMAN instance. */
        { extern void rp2350_powman_swd_pwrupreq(int asserted);
          rp2350_powman_swd_pwrupreq((int)((val >> 30) & 1u)); }
        break;
    case 2: t->select_reg = val; break;
    default: break; /* RDBUFF is read-only */
    }
}

static void ap_post_inc(swd_tgt_t *t) {
    if (((t->ap_csw >> 4) & 3u) == 1u) t->ap_tar += 4u;
}

static uint32_t ap_read(swd_tgt_t *t, uint32_t reg) {
    uint32_t bank = (reg >> 4) & 0xFu;
    if (bank == 0xFu) {
        if (reg == 0xFCu) return SWD_AP_IDR;
        if (reg == 0xF8u) return SWD_AP_BASE;
        return 0;
    }
    if (bank != 0) return 0;
    switch (reg & 0xFu) {
    case 0x0: return t->ap_csw;
    case 0x4: return t->ap_tar;
    case 0xC: { /* DRW: routed through the guest membus */
        uint32_t v = mem_read32(t->ap_tar);
        ap_post_inc(t);
        return v;
    }
    default: return t->ap_storage[(reg >> 2) & 3u];
    }
}

static void ap_write(swd_tgt_t *t, uint32_t reg, uint32_t val) {
    uint32_t bank = (reg >> 4) & 0xFu;
    if (bank != 0) return; /* IDR/BASE and other banks: read-only here */
    switch (reg & 0xFu) {
    case 0x0: t->ap_csw = val; break;
    case 0x4: t->ap_tar = val; break;
    case 0xC: mem_write32(t->ap_tar, val); ap_post_inc(t); break;
    default: t->ap_storage[(reg >> 2) & 3u] = val; break;
    }
}

/* ========================================================================
 * Wire protocol state machine (SW-DP packet framing)
 *
 * Master samples SWDIO on SWCLK rising edges; target presents its
 * ACK/data bits on SWCLK falling edges. Phases:
 *   START/PACKET -> TURN_REQ -> ACK -> (DATA_WR | TURN_RDB -> DATA_RD)
 *   -> END -> START
 * Line reset: >=50 consecutive ones sampled in START/PACKET.
 * ======================================================================== */

enum swd_phase {
    PH_START, PH_PACKET, PH_TURN_REQ, PH_ACK, PH_TURN_RDB,
    PH_DATA_RD, PH_DATA_WR, PH_END
};

static enum swd_phase phase = PH_START;
static int pkt_idx;          /* bits sampled in current packet (0=start) */
static uint32_t pkt_bits;    /* start,apndp,rnw,a2,a3,par,stop,park by idx */
static int ones_count;
static int ack_cnt;          /* ACK bits sampled by master */
static int data_cnt;         /* data bits sampled (PKT data phases) */
static uint32_t data_shift;  /* write data being received */
static uint32_t read_value;  /* read data being driven out */
static int xfer_is_read;
static int turn_sampled;
static int xfer_apndp;
static uint32_t xfer_reg;    /* DP addr2, or full AP reg address */
static uint32_t ack_value;   /* OK (001), WAIT (010) or FAULT (100) */
static int xfer_is_targetsel;

/* Register-file reset shared by power-on reset and wire line reset.
 * Wire line reset preserves the dormancy state, the TARGETSEL latch,
 * the WAIT/FAULT knobs and any pattern capture in progress. */
static void tgt_regs_reset(swd_tgt_t *t) {
    t->select_reg = 0;
    t->ctrl_stat_stored = 0;
    t->rdbuff = 0;
    t->sticky = 0;
    t->ap_csw = 0;
    t->ap_tar = 0;
    memset(t->ap_storage, 0, sizeof(t->ap_storage));
}
static void swd_regs_reset(void) {
    for (int i = 0; i < swd_ntgts; i++) tgt_regs_reset(&swd_tgts[i]);
    tgt_sync_out(&swd_tgts[0]);
}

void swd_proto_reset(void) {
    phase = PH_START;
    pkt_idx = 0;
    ones_count = 0;
    ack_cnt = 0;
    data_cnt = 0;
    turn_sampled = 0;
}

/* Dormancy wake / JTAG-switch pattern detector. Fed with host bits
 * sampled in the START/PACKET phases (the only phases in which the
 * host drives SWDIO outside a data phase). A run of >=50 ones arms
 * capture; the next 16 bits, assembled LSB-first, are compared
 * against the wake pattern (0xE79E, multidrop) and the JTAG-to-SWD
 * switch pattern (0x79E7). Hosts send exactly 50 ones before a
 * pattern (the spec sequence length); extra ones would be captured
 * as pattern bits. A plain line reset (ones then low flush) simply
 * captures a non-matching pattern and changes nothing. */
#define SWD_WAKE_PAT   0xE79Eu
#define SWD_JTAG_PAT   0x79E7u
enum swd_seq { SEQ_IDLE, SEQ_CAPTURE };
static enum swd_seq seq_state = SEQ_IDLE;
static int seq_ones;
static int seq_cnt;
static uint32_t seq_pat;

static void swd_seq_reset(void) {
    seq_state = SEQ_IDLE;
    seq_ones = 0;
    seq_cnt = 0;
    seq_pat = 0;
}

static void swd_seq_feed(int io) {
    if (seq_state == SEQ_IDLE) {
        if (io) {
            if (++seq_ones >= 50) {
                seq_state = SEQ_CAPTURE;
                seq_cnt = 0;
                seq_pat = 0;
            }
        } else {
            seq_ones = 0;
        }
        return;
    }
    if (io) seq_pat |= (1u << (uint32_t)seq_cnt);
    if (++seq_cnt >= 16) {
        if (seq_pat == SWD_WAKE_PAT) {
            /* Every dormant responder on the shared bus wakes. */
            for (int i = 0; i < swd_ntgts; i++)
                if (swd_tgts[i].state == SWD_STATE_DORMANT)
                    swd_tgts[i].state = SWD_STATE_AWAKE;
        } else if (seq_pat == SWD_JTAG_PAT) {
            if (swd_ntgts == 1) {
                if (swd_tgts[0].state != SWD_STATE_ACTIVE)
                    swd_tgts[0].state = SWD_STATE_ACTIVE;
            } else {
                /* Multidrop JTAG switch: wake all to AWAKE for a
                 * TARGETSEL selection instead of contending ACTIVE
                 * responders on the shared line. */
                for (int i = 0; i < swd_ntgts; i++)
                    if (swd_tgts[i].state != SWD_STATE_ACTIVE)
                        swd_tgts[i].state = SWD_STATE_AWAKE;
            }
        }
        seq_state = SEQ_IDLE;
        seq_ones = 0;
        seq_cnt = 0;
        seq_pat = 0;
    }
}

void swd_dp_reset(void) {
    swd_regs_reset();
    for (int i = 0; i < swd_ntgts; i++) {
        swd_tgts[i].state = SWD_STATE_DORMANT;
        swd_tgts[i].targetsel = 0;
        swd_tgts[i].wait_next = 0;
        swd_tgts[i].fault_next = 0;
    }
    swd_cur = -1;
    tgt_sync_out(&swd_tgts[0]); /* target-0 globals (count/ids kept) */
    swd_seq_reset();
    swd_proto_reset();
}

/* Wire line reset (>=50 ones): registers reset, pattern capture
 * preserved. Single-target (n==1) dormancy state is preserved
 * (point-to-point semantics, incl. ACTIVE — unchanged). With
 * multiple responders a line reset deselects the ACTIVE target
 * (back to DORMANT, ADI multidrop: the host then re-wakes and
 * re-selects with TARGETSEL) but preserves AWAKE — the wake
 * sequence itself ends with a line reset before TARGETSEL, and
 * just-woken responders must survive it. A previously selected
 * target can thus never contend with the next selection. */
static void swd_wire_line_reset(void) {
    swd_regs_reset();
    if (swd_ntgts > 1)
        for (int i = 0; i < swd_ntgts; i++)
            if (swd_tgts[i].state == SWD_STATE_ACTIVE)
                swd_tgts[i].state = SWD_STATE_DORMANT;
    tgt_sync_out(&swd_tgts[0]);
    swd_proto_reset();
}

static void swd_drive(int bit) {
    gpio_inject_level((uint8_t)swd_io_pin, bit ? 1u : 0u);
}

static int parity_even32(uint32_t v) {
    v ^= v >> 16; v ^= v >> 8; v ^= v >> 4; v &= 0xF;
    return (0x6996 >> v) & 1; /* 1 => odd number of set bits */
}

/* Valid packet received: decide ACK and (for reads) the data value.
 * xfer_is_targetsel is set by the caller for the one packet an
 * AWAKE (not yet ACTIVE) DP answers: a DP write to byte 0x04
 * (A[3:2]=01) carrying the TARGETSEL/IDCODE value. AP WAIT/FAULT
 * back-pressure is decided here, before any execution, so a WAIT
 * retry or a FAULTed attempt has no side effects (no read, no TAR
 * post-increment, no RDBUFF update, no write). */
static void swd_execute_packet(void) {
    uint32_t a2 = (pkt_bits >> 3) & 1u;
    uint32_t a3 = (pkt_bits >> 4) & 1u;
    xfer_apndp = (int)((pkt_bits >> 1) & 1u);
    xfer_is_read = (int)((pkt_bits >> 2) & 1u);
    ack_value = 1; /* OK = 0b001, driven LSB-first */
    swd_tgt_t *t = tgt_cur();
    if (xfer_is_targetsel) {
        xfer_reg = 4u; /* DP byte 0x04 slot while AWAKE */
        read_value = 0;
    } else if (!xfer_apndp) {
        xfer_reg = (a3 << 3) | (a2 << 2); /* DP addr [3:2] -> byte addr */
        /* DP reads are direct (unposted) and never latch RDBUFF. */
        if (xfer_is_read && t) read_value = dp_read(t, xfer_reg >> 2);
    } else {
        uint32_t apbank = (t ? (t->select_reg >> 4) & 0xFu : 0u);
        xfer_reg = (apbank << 4) | (a3 << 3) | (a2 << 2);
        if (t && t->fault_next) {
            t->fault_next = 0;
            ack_value = 4; /* FAULT = 0b100 */
            t->sticky = 1;
        } else if (t && t->wait_next > 0) {
            t->wait_next--;
            ack_value = 2; /* WAIT = 0b010 */
        } else if (xfer_is_read && t) {
            /* Posted read: perform the access now (including DRW
             * post-increment), put the *previous* RDBUFF contents
             * on the wire, and latch the fresh value for the next
             * read (DP RDBUFF read or next AP read data phase). */
            uint32_t fresh = ap_read(t, xfer_reg);
            read_value = t->rdbuff;
            t->rdbuff = fresh;
        }
        /* AP writes execute on data-phase completion (below). */
    }
    ack_cnt = 0;
    data_cnt = 0;
    data_shift = 0;
}

/* Write data fully received (32 bits + parity validated by caller). */
static void swd_apply_write(uint32_t val) {
    if (xfer_is_targetsel) {
        /* Every AWAKE responder compares the shared TARGETSEL data
         * against its own IDCODE: the match goes ACTIVE (and
         * becomes the sole answering responder), the rest fall
         * back to DORMANT/silent. */
        for (int i = 0; i < swd_ntgts; i++) {
            swd_tgt_t *t = &swd_tgts[i];
            if (t->state != SWD_STATE_AWAKE) continue;
            t->targetsel = val;
            t->state = (val == tgt_idcode(t)) ? SWD_STATE_ACTIVE
                                              : SWD_STATE_DORMANT;
        }
    } else {
        swd_tgt_t *t = tgt_cur();
        if (!t) return;
        if (!xfer_apndp) dp_write(t, xfer_reg >> 2, val);
        else ap_write(t, xfer_reg, val);
    }
}

static void swd_on_rising(int io) {
    switch (phase) {
    case PH_START:
        swd_seq_feed(io);
        if (io) {
            ones_count++;
            if (ones_count >= 50) { /* line reset */
                swd_wire_line_reset();
                return;
            }
            pkt_bits = 1u; /* start bit at idx 0 */
            pkt_idx = 1;
            phase = PH_PACKET;
        } else {
            ones_count = 0;
        }
        break;
    case PH_PACKET:
        swd_seq_feed(io);
        if (io) {
            ones_count++;
            if (ones_count >= 50) {
                swd_wire_line_reset();
                return;
            }
        } else {
            ones_count = 0;
        }
        pkt_bits |= ((uint32_t)io << pkt_idx);
        if (pkt_idx == 7) {
            /* bits: [1]apndp [2]rnw [3]a2 [4]a3 [5]par [6]stop [7]park */
            int par = (int)((pkt_bits >> 5) & 1u);
            int pb = (int)(((pkt_bits >> 1) & 1u) + ((pkt_bits >> 2) & 1u) +
                           ((pkt_bits >> 3) & 1u) + ((pkt_bits >> 4) & 1u));
            int stop = (int)((pkt_bits >> 6) & 1u);
            int park = (int)((pkt_bits >> 7) & 1u);
            if (stop == 0 && park == 1 && par == (pb & 1)) {
                /* Dormancy gate (shared bus): the single ACTIVE
                 * responder (if any) answers every valid packet;
                 * with none ACTIVE, AWAKE responders answer only
                 * the TARGETSEL write (APnDP=0, RnW=0, A[3:2]=01,
                 * ACKed identically by every AWAKE DP); DORMANT
                 * responders answer nothing. Silent packets never
                 * enter the turnaround/ACK phases, so the
                 * host-bit sampling phases (and the pattern
                 * detector) stay in sync. */
                int apndp = (int)((pkt_bits >> 1) & 1u);
                int rnw = (int)((pkt_bits >> 2) & 1u);
                int a2b = (int)((pkt_bits >> 3) & 1u);
                int a3b = (int)((pkt_bits >> 4) & 1u);
                int active_idx = -1, any_awake = 0;
                for (int i = 0; i < swd_ntgts; i++) {
                    if (swd_tgts[i].state == SWD_STATE_ACTIVE && active_idx < 0)
                        active_idx = i;
                    if (swd_tgts[i].state == SWD_STATE_AWAKE)
                        any_awake = 1;
                }
                xfer_is_targetsel = (active_idx < 0 && any_awake &&
                                     !apndp && !rnw && a2b && !a3b);
                swd_cur = xfer_is_targetsel ? -1 : active_idx;
                if (active_idx >= 0 || xfer_is_targetsel) {
                    swd_execute_packet();
                    phase = PH_TURN_REQ;
                } else {
                    phase = PH_START; /* dormant/awake: stay silent */
                }
            } else {
                phase = PH_START; /* invalid packet: target stays silent */
            }
            pkt_idx = 0;
        } else {
            pkt_idx++;
        }
        break;
    case PH_TURN_REQ:
        /* Turnaround cycle sampled (master released SWDIO). Stay in
         * PH_TURN_REQ: ACK bit 0 is presented on the falling edge
         * ending this cycle (see swd_on_falling). */
        turn_sampled = 1;
        break;
    case PH_ACK:
        ack_cnt++;
        if (ack_cnt >= 3) {
            /* WAIT/FAULT ACKs have no data phase: the host must
             * not send (or sample) data and retries the identical
             * packet -- nothing was executed. */
            phase = (ack_value != 1) ? PH_END
                    : xfer_is_read ? PH_TURN_RDB : PH_DATA_WR;
            data_cnt = 0;
            data_shift = 0;
        }
        break;
    case PH_TURN_RDB:
        phase = PH_DATA_RD; /* turnaround sampled; data bit0 is driven
                               * on the falling edge ending this cycle */
        break;
    case PH_DATA_RD:
        data_cnt++;
        if (data_cnt >= 33) { /* 32 data bits + parity sampled */
            phase = PH_END;
        }
        break;
    case PH_DATA_WR:
        if (data_cnt < 32) {
            if (io) data_shift |= (1u << data_cnt);
        } else {
            /* parity bit */
            if (io == parity_even32(data_shift)) {
                swd_apply_write(data_shift);
            } else {
                /* Bad parity: write discarded, STICKYERR set on the
                 * executing responder(s). A TARGETSEL selection is
                 * aborted: every AWAKE responder falls dormant. */
                if (xfer_is_targetsel) {
                    for (int i = 0; i < swd_ntgts; i++)
                        if (swd_tgts[i].state == SWD_STATE_AWAKE) {
                            swd_tgts[i].sticky = 1;
                            swd_tgts[i].state = SWD_STATE_DORMANT;
                        }
                } else if (tgt_cur()) {
                    tgt_cur()->sticky = 1;
                }
            }
            phase = PH_END;
        }
        data_cnt++;
        break;
    case PH_END:
        break;
    }
}

static void swd_on_falling(void) {
    switch (phase) {
    case PH_TURN_REQ:
        /* End of host turnaround cycle: present ACK bit 0. */
        if (turn_sampled) {
            phase = PH_ACK;
            ack_cnt = 0;
            turn_sampled = 0;
            swd_drive((ack_value >> 0) & 1u);
        }
        break;
    case PH_ACK:
        if (ack_cnt < 3) swd_drive((ack_value >> ack_cnt) & 1u);
        else swd_drive(1); /* released (pull-up) */
        break;
    case PH_TURN_RDB:
        swd_drive(1); /* released during turnaround */
        break;
    case PH_DATA_RD:
        if (data_cnt < 32) swd_drive((read_value >> data_cnt) & 1u);
        else if (data_cnt == 32) swd_drive(parity_even32(read_value));
        else swd_drive(1);
        break;
    case PH_END:
        swd_drive(1); /* release the line */
        phase = PH_START;
        ones_count = 0;
        break;
    default:
        break;
    }
}

/* ========================================================================
 * Attach / observe
 * ======================================================================== */

/* Synthetic IDCODE for responder i>0 created by swd_attach_n() /
 * the PICOEMU_SWD_TARGETS env count: distinct bits above the mode
 * DPIDR's low byte so TARGETSEL values are predictable (documented
 * in swd.h). Tests that need specific IDs use swd_add_target(). */
static uint32_t swd_synth_id(int idx) {
    return (swd_dpidr() & 0xFFFF0000u) | ((uint32_t)idx << 8) | 0x77u;
}

void swd_attach_n(int clk_pin, int io_pin, int count) {
    if (clk_pin < 0 || clk_pin > 31 || io_pin < 0 || io_pin > 31) return;
    swd_clk_pin = clk_pin;
    swd_io_pin = io_pin;
    swd_on = 1;
    if (count < 1) count = 1;
    if (count > SWD_MAX_TARGETS) count = SWD_MAX_TARGETS;
    swd_ntgts = count;
    for (int i = 0; i < SWD_MAX_TARGETS; i++) {
        memset(&swd_tgts[i], 0, sizeof(swd_tgts[i]));
        swd_tgts[i].idcode = (i == 0) ? 0 : swd_synth_id(i);
    }
    swd_dp_reset();
    phase = PH_START;
    pkt_idx = 0;
    ones_count = 0;
    ack_cnt = 0;
    data_cnt = 0;
}

void swd_attach(int clk_pin, int io_pin) {
    /* Count from the environment (trivial CLI/env knob for the
     * multidrop bus; absent/invalid => single target, the
     * historical behaviour). */
    int count = 1;
    const char *env = getenv("PICOEMU_SWD_TARGETS");
    if (env && *env) {
        int n = atoi(env);
        if (n >= 2 && n <= SWD_MAX_TARGETS) count = n;
    }
    swd_attach_n(clk_pin, io_pin, count);
}

int swd_add_target(uint32_t idcode) {
    if (!swd_on || swd_ntgts >= SWD_MAX_TARGETS) return -1;
    swd_tgt_t *t = &swd_tgts[swd_ntgts];
    memset(t, 0, sizeof(*t));
    t->idcode = idcode;
    t->state = SWD_STATE_DORMANT;
    return swd_ntgts++;
}

int swd_target_count(void) { return swd_ntgts; }

int swd_target_state_get(int idx) {
    if (idx < 0 || idx >= swd_ntgts) return -1;
    if (idx == 0) tgt_sync_in(&swd_tgts[0]);
    return swd_tgts[idx].state;
}

uint32_t swd_target_dpidr_get(int idx) {
    if (idx < 0 || idx >= swd_ntgts) return 0;
    return tgt_idcode(&swd_tgts[idx]);
}

void swd_set_target_idcode(int idx, uint32_t idcode) {
    if (idx < 0 || idx >= swd_ntgts) return;
    swd_tgts[idx].idcode = idcode;
}

void swd_set_target_wait(int idx, int count) {
    if (idx < 0 || idx >= swd_ntgts) return;
    swd_tgts[idx].wait_next = count > 0 ? count : 0;
    if (idx == 0) tgt_sync_out(&swd_tgts[0]); /* keep legacy global in step */
}
void swd_set_target_fault(int idx, int count) {
    if (idx < 0 || idx >= swd_ntgts) return;
    swd_tgts[idx].fault_next = count > 0 ? count : 0;
    if (idx == 0) tgt_sync_out(&swd_tgts[0]);
}
int swd_target_wait_get(int idx) {
    if (idx < 0 || idx >= swd_ntgts) return 0;
    if (idx == 0) tgt_sync_in(&swd_tgts[0]);
    return swd_tgts[idx].wait_next;
}
int swd_target_fault_get(int idx) {
    if (idx < 0 || idx >= swd_ntgts) return 0;
    if (idx == 0) tgt_sync_in(&swd_tgts[0]);
    return swd_tgts[idx].fault_next;
}

void swd_detach(void) {
    swd_on = 0;
}

int swd_attached(void) {
    return swd_on;
}

void swd_observe(uint32_t old_eff, uint32_t new_eff) {
    if (!swd_on) return;
    uint32_t clk_mask = 1u << (uint32_t)swd_clk_pin;
    int old_clk = (old_eff & clk_mask) != 0;
    int new_clk = (new_eff & clk_mask) != 0;
    if (old_clk == new_clk) return;
    int io = (new_eff >> swd_io_pin) & 1u;
    /* Target-0 globals are the compat mirror: pull any test pokes
     * (WAIT/FAULT knobs) in before the edge, push results back out
     * after it. No-op semantically for targets 1..N. */
    tgt_sync_in(&swd_tgts[0]);
    if (!old_clk && new_clk) {
        /* The turnaround->ACK and turnaround->data transitions present
         * their first bit on the falling edge that ends the turnaround
         * cycle, i.e. in swd_on_falling() while still in PH_TURN_*.
         * A rising edge here only samples. */
        swd_on_rising(io);
    } else {
        swd_on_falling();
    }
    tgt_sync_out(&swd_tgts[0]);
}
