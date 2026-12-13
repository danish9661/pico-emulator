#ifndef COREPOOL_H
#define COREPOOL_H

#include <pthread.h>
#include <stdint.h>

/* ========================================================================
 * Core Pool — Host-Threaded Execution & Multi-Instance Coordination
 *
 * Each emulated RP2040 core runs in its own host pthread for true
 * parallel execution on multi-core host CPUs.
 *
 * Thread model:
 *   - One pthread per active emulated core
 *   - Big lock (mutex) protects shared peripheral state
 *   - WFI/WFE cores sleep on a condition variable (zero CPU usage)
 *   - Interrupt delivery signals the condvar to wake sleeping cores
 *
 * Multi-instance coordination:
 *   - Shared registry file tracks running picoemu instances
 *   - Each instance registers its PID and core count
 *   - Dynamic allocation: new instances check available host CPUs
 *     and adjust core count to avoid oversubscription
 *   - `-cores auto` queries the pool for optimal allocation
 *
 * Usage:
 *   ./picoemu firmware.uf2 -cores 2          # Explicit 2 cores
 *   ./picoemu firmware.uf2 -cores 1          # Single-core mode
 *   ./picoemu firmware.uf2 -cores auto       # Auto-detect from pool
 * ======================================================================== */

#define COREPOOL_REGISTRY_PATH  "/tmp/picoemu-corepool.reg"
#define COREPOOL_REGISTRY_ENV   "PICOEMU_COREPOOL_REGISTRY"
#define COREPOOL_MAX_INSTANCES  16

/* Per-instance registration entry */
typedef struct {
    pid_t pid;              /* Process ID */
    int num_cores;          /* Cores allocated to this instance */
    int active;             /* 1 = running, 0 = stale entry */
} corepool_entry_t;

/* Core pool state (per-process) */
typedef struct {
    /* Threading */
    pthread_t threads[2];           /* One per emulated core */
    int thread_active[2];           /* Thread is running */
    pthread_mutex_t emu_lock;       /* Big lock for peripheral access */
    pthread_cond_t wfi_cond;        /* WFI/WFE sleep condition */
    volatile int running;           /* Global run flag */

    /* Coordination */
    int registered;                 /* Instance registered in pool */
    int auto_cores;                 /* -cores auto requested */
    int host_cpus;                  /* Detected host CPU count */
    int step_quantum;               /* Guest instructions per lock hold in threaded mode */
} corepool_state_t;

extern corepool_state_t corepool;

/* Initialize core pool (detect host CPUs, create mutex/condvar) */
void corepool_init(void);

/* Register this instance in the shared pool registry */
void corepool_register(int num_cores);

/* Unregister this instance from the pool */
void corepool_unregister(void);

/* Query optimal core count for a new instance (based on host CPUs and existing instances) */
int corepool_query_cores(void);

/* Start threaded execution: spawns a pthread per active core */
void corepool_start_threads(void);

/* Start a thread for a specific core (for dynamic Core 1 launch) */
void corepool_start_core_thread(int core_id);

/* Stop all core threads and join */
void corepool_stop_threads(void);

/* Signal sleeping cores to wake (call after NVIC pend, SysTick, etc.) */
void corepool_wake_cores(void);

/* Acquire/release the big emulator lock (for peripheral access from threads) */
void corepool_lock(void);
void corepool_unlock(void);

/* Cleanup mutex/condvar */
void corepool_cleanup(void);

/* Detect number of host CPU cores */
int corepool_detect_host_cpus(void);

/* Configure threaded execution quantum (clamped to a safe range). */
void corepool_set_step_quantum(int quantum);

/* WFE/WFI sleep SysTick accounting (threaded mode): a core parked in WFE
 * executes no instructions, so its per-core SysTick would never advance
 * through timing_tick(). corepool_wfe_sleep_begin() snapshots the shared
 * guest-cycle counter when the core goes to sleep;
 * corepool_wfe_sleep_advance() advances that core's SysTick by the cycles
 * its peer executed during the sleep (SysTick free-runs through WFE on
 * silicon) and re-arms the snapshot; returns the cycle delta (0 if the
 * core was not sleeping). corepool_wfe_sleep_wake() clears the snapshot
 * when the core wakes. Caller must hold the emu lock (as the thread loop
 * does); the shared counter is only updated under that lock. */
void corepool_wfe_sleep_begin(int core_id);
uint64_t corepool_wfe_sleep_advance(int core_id);
void corepool_wfe_sleep_wake(int core_id);

#endif /* COREPOOL_H */
