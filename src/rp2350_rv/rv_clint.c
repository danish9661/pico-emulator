/*
 * RISC-V CLINT (Core Local Interruptor) for RP2350 Hazard3
 *
 * Provides machine timer, software interrupts, and external interrupt
 * aggregation for dual Hazard3 RISC-V harts.
 */

#include <string.h>
#include <stdio.h>
#include "rp2350_rv/rv_clint.h"

/* ========================================================================
 * Initialization
 * ======================================================================== */

void rv_clint_init(rv_clint_state_t *clint, uint32_t cycles_per_us) {
    memset(clint, 0, sizeof(*clint));
    /* Default: timer compare at max so no immediate interrupt */
    clint->mtimecmp[0] = UINT64_MAX;
    clint->mtimecmp[1] = UINT64_MAX;
    clint->cycles_per_us = cycles_per_us > 0 ? cycles_per_us : 1;
    clint->tick_us = 1;
}

/* ========================================================================
 * Timer Tick
 * ======================================================================== */

void rv_clint_tick(rv_clint_state_t *clint, uint32_t cycles) {
    clint->cycle_accum += cycles;
    if (clint->cycle_accum >= clint->cycles_per_us) {
        uint32_t us = clint->cycle_accum / clint->cycles_per_us;
        clint->mtime += us;
        clint->cycle_accum %= clint->cycles_per_us;
    }
}

/* ========================================================================
 * Address Matching
 * ======================================================================== */

int rv_clint_match(uint32_t addr) {
    return addr >= RV_CLINT_BASE && addr < RV_CLINT_BASE + RV_CLINT_SIZE;
}

/* ========================================================================
 * Register Access
 * ======================================================================== */

uint32_t rv_clint_read(rv_clint_state_t *clint, uint32_t offset) {
    switch (offset) {
    case RV_CLINT_MTIME_LO:     return (uint32_t)clint->mtime;
    case RV_CLINT_MTIME_HI:     return (uint32_t)(clint->mtime >> 32);
    case RV_CLINT_MTIMECMP0_LO: return (uint32_t)clint->mtimecmp[0];
    case RV_CLINT_MTIMECMP0_HI: return (uint32_t)(clint->mtimecmp[0] >> 32);
    case RV_CLINT_MTIMECMP1_LO: return (uint32_t)clint->mtimecmp[1];
    case RV_CLINT_MTIMECMP1_HI: return (uint32_t)(clint->mtimecmp[1] >> 32);
    case RV_CLINT_MSIP0:        return clint->msip[0] & 1;
    case RV_CLINT_MSIP1:        return clint->msip[1] & 1;
    default: return 0;
    }
}

void rv_clint_write(rv_clint_state_t *clint, uint32_t offset, uint32_t val) {
    switch (offset) {
    case RV_CLINT_MTIME_LO:
        clint->mtime = (clint->mtime & 0xFFFFFFFF00000000ULL) | val;
        break;
    case RV_CLINT_MTIME_HI:
        clint->mtime = (clint->mtime & 0xFFFFFFFF) | ((uint64_t)val << 32);
        break;
    case RV_CLINT_MTIMECMP0_LO:
        clint->mtimecmp[0] = (clint->mtimecmp[0] & 0xFFFFFFFF00000000ULL) | val;
        break;
    case RV_CLINT_MTIMECMP0_HI:
        clint->mtimecmp[0] = (clint->mtimecmp[0] & 0xFFFFFFFF) | ((uint64_t)val << 32);
        break;
    case RV_CLINT_MTIMECMP1_LO:
        clint->mtimecmp[1] = (clint->mtimecmp[1] & 0xFFFFFFFF00000000ULL) | val;
        break;
    case RV_CLINT_MTIMECMP1_HI:
        clint->mtimecmp[1] = (clint->mtimecmp[1] & 0xFFFFFFFF) | ((uint64_t)val << 32);
        break;
    case RV_CLINT_MSIP0:
        clint->msip[0] = val & 1;
        break;
    case RV_CLINT_MSIP1:
        clint->msip[1] = val & 1;
        break;
    default:
        break;
    }
}

/* ========================================================================
 * External Interrupt Management
 * ======================================================================== */

void rv_clint_set_ext_pending(rv_clint_state_t *clint, uint32_t irq_num) {
    if (irq_num < RV_NUM_EXT_IRQS)
        clint->ext_pending |= (1ULL << irq_num);
}
void rv_clint_clear_ext_pending(rv_clint_state_t *clint, uint32_t irq_num) {
    if (irq_num < RV_NUM_EXT_IRQS)
        clint->ext_pending &= ~(1ULL << irq_num);
}

/* TIMER alarm bridge: the RP2040 TIMER0 / RP2350 TIMER1 blocks have no
 * CLINT line of their own, so RV loops call this when a fresh alarm
 * edge fires (see main.c / picoemu_wasm.c RV step paths). The source is
 * hardwired, so pending and both harts' enables are set together —
 * RV firmware has no CLINT-enable MMIO to program. Without this,
 * SDK alarm-pool sleep (TIMER + WFI) hangs the hart forever: the
 * alarm only ever signalled the ARM NVIC. */
void rv_clint_timer_fired(rv_clint_state_t *clint, int timer_no) {
    uint64_t bit = (timer_no == 1) ? 2ULL : 1ULL;
    clint->ext_pending |= bit;
    clint->ext_enable[0] |= bit;
    clint->ext_enable[1] |= bit;
}

uint32_t rv_eirq_priority(const rv_cpu_state_t *hart, uint32_t irq_num) {
    uint32_t win = irq_num / 4;
    if (!hart || win >= 128) return 0;
    return (hart->meipra_windows[win] >> (4 * (irq_num % 4))) & 0xFu;
}

int rv_eirq_candidate(const rv_clint_state_t *clint, const rv_cpu_state_t *hart,
                      uint32_t threshold, uint32_t *irq_out, uint32_t *prio_out) {
    if (!clint || !hart || hart->hart_id < 0 || hart->hart_id > 1) return 0;
    int h = hart->hart_id;
    uint64_t pend = (clint->ext_pending | clint->ext_force[h]) &
                    clint->ext_enable[h];
    int best = -1;
    uint32_t best_prio = 0;
    for (uint32_t i = 0; i < 64; i++) {
        if (!(pend & (1ULL << i))) continue;
        uint32_t prio = rv_eirq_priority(hart, i);
        if (prio < threshold) continue;
        if (best < 0 || prio > best_prio) { best = (int)i; best_prio = prio; }
    }
    if (best < 0) return 0;
    if (irq_out) *irq_out = (uint32_t)best;
    if (prio_out) *prio_out = best_prio;
    return 1;
}

/* ========================================================================
 * Interrupt Delivery
 *
 * Checks all interrupt sources and delivers the highest-priority pending
 * interrupt to the hart if mstatus.MIE is set and the source is enabled.
 * ======================================================================== */

int rv_clint_check_interrupts(rv_clint_state_t *clint, rv_cpu_state_t *hart) {
    uint32_t mstatus = hart->csr[CSR_MSTATUS];
    uint32_t mie_csr = hart->csr[CSR_MIE];
    uint32_t mip = 0;
    int hart_id = hart->hart_id;

    /* Compute mip from hardware state */

    /* Timer interrupt: mtime >= mtimecmp */
    if (hart_id < 2 && clint->mtime >= clint->mtimecmp[hart_id])
        mip |= MIP_MTIP;

    /* Software interrupt */
    if (hart_id < 2 && clint->msip[hart_id])
        mip |= MIP_MSIP;

    /* External interrupt: Xh3irq mip.meip asserts only for an enabled+
     * pending IRQ at or above meicontext.preempt. After meinext.update
     * raises preempt past the sampled IRQ, that still-pending level IRQ
     * must not re-trap inside its own dispatch loop. */
    if (hart_id < 2) {
        uint32_t cand_irq, cand_prio;
        if (rv_eirq_candidate(clint, hart, hart->eirq_preempt,
                              &cand_irq, &cand_prio))
            mip |= MIP_MEIP;
    }

    /* Update mip CSR so firmware can read it */
    hart->csr[CSR_MIP] = mip;

    /* WFI wake does not need MIE: a pending+enabled interrupt resumes
     * the hart (which re-sleeps if it has nothing to deliver, exactly
     * like the ARM wake check that ignores PRIMASK). Gating the wake
     * on MIE hung MicroPython time.sleep() with interrupts briefly
     * disabled across the WFI. */
    if (!(mstatus & MSTATUS_MIE)) {
        if (hart->is_wfi && (mip & mie_csr))
            hart->is_wfi = 0;
        return 0;
    }

    /* WFI wake: any pending+enabled interrupt wakes the hart */
    if (hart->is_wfi && (mip & mie_csr)) {
        hart->is_wfi = 0;
        /* Fall through to deliver if MIE is set */
    }

    /* Determine which interrupt to deliver (priority: MEI > MSI > MTI) */
    uint32_t deliverable = mip & mie_csr;
    if (!deliverable)
        return 0;

    /* Deliver highest-priority interrupt */
    if (deliverable & MIP_MEIP) {
        rv_trap_enter(hart, MCAUSE_MEI, 0);
        return 1;
    }
    if (deliverable & MIP_MSIP) {
        rv_trap_enter(hart, MCAUSE_MSI, 0);
        return 1;
    }
    if (deliverable & MIP_MTIP) {
        rv_trap_enter(hart, MCAUSE_MTI, 0);
        return 1;
    }

    return 0;
}
