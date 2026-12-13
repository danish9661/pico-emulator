#ifndef SWD_H
#define SWD_H

#include <stdint.h>

/* ========================================================================
 * SWD Debug Port (DP) + MEM-AP stub, pin-level responder.
 *
 * Silicon note: on RP2040/RP2350 the SWCLK/SWDIO pads are dedicated
 * pads (RP2040 PADS_BANK0 SWCLK at +0x7C, SWDIO at +0x80), not GPIO
 * pins. This emulator has no dedicated-pad input path, so the stub
 * maps SWCLK/SWDIO onto two SIO GPIO pins (defaults 30/31: nonexistent
 * as GPIO on RP2040, so zero conflict there; on RP2350 they are real
 * GPIOs, hence the responder is OFF until swd_attach()). The host /
 * test harness bit-bangs those pins through the normal SIO GPIO
 * registers and samples SWDIO from SIO_GPIO_IN while the master has
 * released the pin (OE clear); the target drives SWDIO via the IN
 * latch (gpio_inject_level) on SWCLK falling edges.
 *
 * Dormancy / multidrop:
 *   The DP powers up (swd_attach()/swd_dp_reset(), hence also
 *   gpio_reset()) in the DORMANT state: it drives nothing and ignores
 *   all SWD packets, including a bare line reset + DPIDR read.
 *   Two sequences leave dormancy, both recognised only after a run
 *   of >=50 SWDIO ones (line-reset run) sampled in the idle phases:
 *
 *   - Multidrop wake: the 16-bit pattern 0xE79E transmitted LSB-first
 *     (the "wake-up sequence"), followed by a line reset, puts the DP
 *     in the AWAKE state. In AWAKE it answers only a TARGETSEL packet
 *     (DP write, APnDP=0/RnW=0, A[3:2]=01 -- the pre-activation DP
 *     slot at byte 0x04; in the active ADIv5 map that slot is
 *     CTRL/STAT, and in ADIv6 it is TARGETSEL). The packet is ACKed
 *     OK like a normal write; if its 32-bit data equals this DP's
 *     DPIDR (its IDCODE) the DP becomes ACTIVE, otherwise it falls
 *     back to DORMANT and stays silent. This matches a multidrop
 *     bus where every awake DP ACKs the shared selection packet and
 *     only the addressed one activates: the host confirms selection
 *     by reading DPIDR afterwards.
 *   - JTAG-to-SWD switch: the 16-bit pattern 0x79E7 transmitted
 *     LSB-first (time-reverse of the wake pattern) after the >=50
 *     ones run transitions a JTAG-mode DP to SW-DP and, in this
 *     single-target point-to-point model, straight to ACTIVE (the
 *     host follows with a line reset/idle and normal packets).
 *
 *   A wire line reset (>=50 ones) resets the DP/AP registers in any
 *   state but by itself never leaves DORMANT/AWAKE and never
 *   deactivates an ACTIVE DP (point-to-point semantics retained).
 *
 *   Multiple responders (multidrop): N responders (1..SWD_MAX_TARGETS,
 *   default 1) can share the same SWCLK/SWDIO pin pair via
 *   swd_attach_n()/swd_add_target() (or the PICOEMU_SWD_TARGETS env
 *   count, read by swd_attach()). Each responder has its own
 *   DP/AP register bank and its own IDCODE (target 0 = the mode
 *   DPIDR; attach_n targets i>0 get the synthetic id
 *   (DPIDR & 0xFFFF0000) | (i<<8) | 0x77; swd_add_target() takes an
 *   explicit id). The wake sequence wakes every dormant responder;
 *   the TARGETSEL write is ACKed by every AWAKE responder and
 *   activates exactly the responder whose IDCODE matches (the rest
 *   fall back to DORMANT/silent). Only the ACTIVE responder answers
 *   normal packets (DPIDR reads route to it). With N>1 a wire line
 *   reset deselects the ACTIVE responder back to DORMANT (ADI
 *   multidrop) while preserving AWAKE responders (the wake
 *   sequence ends with a line reset), so the host re-wakes +
 *   re-selects to move the selection; with N==1 the historical
 *   point-to-point line-reset semantics above are kept
 *   byte-identical. Complication noted: a multidrop JTAG-to-SWD
 *   switch wakes all responders to AWAKE (no TARGETSEL id known)
 *   rather than activating them all into contention.
 *
 * Modelled: line reset (>=50 SWDIO ones), packet framing
 * (start/APnDP/RnW/A[3:2]/parity/stop/park), ACK OK, DP registers
 * DPIDR/ABORT/CTRL-STAT/SELECT/RDBUFF, one MEM-AP (any APSEL selects
 * it; documented simplification) with CSW/TAR storage, IDR/BASE
 * readbacks and DRW routed through the guest membus (TAR auto-
 * increment when CSW.AddrInc==01).
 *
 * Posted AP reads (ARM APB-AP model): an AP read transaction
 * returns the *previous* RDBUFF contents in its data phase and
 * latches the newly read value into RDBUFF, so the fresh data is
 * available on the next read -- architecturally a DP RDBUFF read
 * (direct, unposted), or the data phase of a following AP read.
 * DP reads (DPIDR/CTRL-STAT/SELECT/RDBUFF) are direct and do not
 * overwrite RDBUFF; only AP reads latch it.
 *
 * WAIT/FAULT back-pressure (AP transactions only): two injection
 * knobs (see swd_ap_wait_next/swd_ap_fault_next below) let a host /
 * test exercise the retry/fault paths. While WAITs remain, AP
 * packets are ACKed WAIT (010) with no data phase and no side
 * effects; the host retries the identical packet until OK, when it
 * executes exactly once. A queued FAULT ACKs FAULT (100) once, sets
 * STICKYERR in CTRL/STAT (cleared by an ABORT write), executes
 * nothing and updates neither TAR nor RDBUFF. DPIDR is deliberately
 * unchanged: the silicon RP2040/RP2350 DPIDR values are reported
 * verbatim, and the ADIv5 DPIDR layout (MINDP/VERSION/DESIGNER/
 * PARTNO/REVISION) has no WAITRESP/FAULTRESP capability field to
 * set without corrupting those fields, so WAIT/FAULT generation is
 * a modelled behaviour that is not advertised in DPIDR. (A host
 * must retry on WAIT regardless; FAULT surfaces via STICKYERR.)
 * FAULT is injection-modelled only: there is no natural bus-fault
 * decoding of DRW addresses (the guest membus answers every
 * address), and bad data parity remains the other STICKYERR source.
 *
 * Not modelled: multi-AP (APSEL>0 aliasing the one MEM-AP, above),
 * natural DRW bus faults, ETM trace output. (Multi-target
 * responders on one pin pair ARE modelled, see above.)
 * ======================================================================== */

/* Debug Port identification (DPIDR) readbacks. RP2040 0x01002927 is
 * the OpenOCD rp2040.cfg CPUTAPID; RP2350 0x4c013477 is the DPIDR
 * reported by OpenOCD (raspberrypi/openocd issue #120). Selected by
 * membus_rp2350_mode at read time. */
#define SWD_DPIDR_RP2040    0x01002927u
#define SWD_DPIDR_RP2350    0x4C013477u

/* MEM-AP identification: RP2040 AHB-AP IDR reported by OpenOCD
 * ("AP[0]: AHB-AP (IDR: 0x04770031)"). RP2350's exact AP IDR is not
 * used here (same stub value, by mode-independent simplification). */
#define SWD_AP_IDR          0x04770031u
/* AP BASE (debug ROM table address, PRESENT|FORMAT set). Modelled
 * value; the ROM table it would point at is not implemented. */
#define SWD_AP_BASE         0xE00FD003u

/* DP dormancy states (swd_dp_state). */
#define SWD_STATE_DORMANT   0   /* silent; wake/JTAG-switch only */
#define SWD_STATE_AWAKE     1   /* woken; TARGETSEL packet only */
#define SWD_STATE_ACTIVE    2   /* fully selected; normal packets */

/* Default SIO pin mapping (see header note). */
#define SWD_DEFAULT_CLK_PIN 30
#define SWD_DEFAULT_IO_PIN  31

/* Attach/detach the responder on the given SIO pins (0-31). Attach
 * resets the DP state (to DORMANT). Detach stops observing (pin
 * levels frozen). swd_attach() honours the PICOEMU_SWD_TARGETS env
 * count (2..SWD_MAX_TARGETS) for a multidrop bus; absent = 1. */
void swd_attach(int clk_pin, int io_pin);
void swd_detach(void);
int  swd_attached(void);

/* Multidrop: maximum responders sharing one pin pair, and the
 * explicit-count attach. Target 0 uses the mode DPIDR; targets
 * i>0 get synthetic IDCODEs (see header note) unless overridden
 * with swd_set_target_idcode()/swd_add_target(). */
#define SWD_MAX_TARGETS 8
void swd_attach_n(int clk_pin, int io_pin, int count);
/* Append a responder with an explicit IDCODE (sharing the attached
 * pins, DORMANT). Returns its index, or -1 when full/detached. */
int  swd_add_target(uint32_t idcode);
int  swd_target_count(void);
int  swd_target_state_get(int idx);   /* SWD_STATE_* or -1 */
uint32_t swd_target_dpidr_get(int idx);
void swd_set_target_idcode(int idx, uint32_t idcode);
/* Per-target AP back-pressure injection (the multidrop form of
 * swd_ap_wait_next/swd_ap_fault_next below, which remain the
 * target-0 legacy globals): arm `count` WAIT ACKs / one FAULT ACK
 * on responder idx's AP packets only. Getters return the counts
 * remaining (0 = disarmed/consumed). */
void swd_set_target_wait(int idx, int count);
void swd_set_target_fault(int idx, int count);
int  swd_target_wait_get(int idx);
int  swd_target_fault_get(int idx);

/* Full state reset (power-on semantics for the DP/AP registers and
 * the wire protocol state machine: DP returns to DORMANT and the
 * WAIT/FAULT injection knobs clear). Attachment/pin choice kept.
 * Called from gpio_reset(). A wire line reset is different: it
 * resets the registers but preserves the dormancy state. */
void swd_dp_reset(void);

/* Pin observer: feed effective-pin transitions (pins 0-31). No-op
 * unless attached. Hooked from gpio_write32/gpio_set_pin/
 * gpio_set_input_pin (ARM SIO path; RV SIO writes that funnel into
 * gpio_write32 also reach it). */
void swd_observe(uint32_t old_eff, uint32_t new_eff);

/* Current DPIDR for the active chip mode (debug/test aid). */
uint32_t swd_dpidr(void);

/* State exposed for tests/debug probes. With N>1 responders these
 * globals mirror target 0 only; use swd_target_state_get() /
 * swd_target_dpidr_get() for the other responders. */
extern uint32_t swd_select_reg;
extern uint32_t swd_ctrl_stat_stored;
extern uint32_t swd_rdbuff_reg;
extern int      swd_sticky_err;
extern uint32_t swd_ap_csw;
extern uint32_t swd_ap_tar;
/* Dormancy state (SWD_STATE_*), last TARGETSEL value received
 * while AWAKE, and the AP back-pressure injection knobs:
 *   swd_ap_wait_next  >0: that many upcoming AP packets ACK WAIT
 *                         (decremented per WAIT; no execution)
 *   swd_ap_fault_next !=0: next AP packet ACKs FAULT once (flag
 *                         cleared, STICKYERR set, no execution)
 * FAULT takes precedence over WAIT if both are queued. Both knobs
 * clear on swd_dp_reset() and are ignored by DP (APnDP=0) packets. */
extern int      swd_dp_state;
extern uint32_t swd_targetsel_reg;
extern int      swd_ap_wait_next;
extern int      swd_ap_fault_next;

#endif /* SWD_H */
