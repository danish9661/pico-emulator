/*
 * Core Pool — Host-Threaded Execution & Multi-Instance Coordination
 *
 * Provides pthread-per-core execution model so each emulated RP2040 core
 * runs on its own host CPU thread. Uses a big lock for shared state and
 * condition variables for WFI/WFE sleep optimization.
 *
 * Multi-instance coordination uses a shared file registry so multiple
 * picoemu processes can detect each other and avoid oversubscribing
 * the host CPU.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <signal.h>
#include <errno.h>
#include <fcntl.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <time.h>
#include "corepool.h"
#include "emulator.h"
#include "uart.h"
#include "nvic.h"
#include "pio.h"
#include "rtc.h"
#include "timer.h"
#include "usb.h"
#include "devtools.h"
#include "rp2350_rv/rp2350_periph.h"

/*
 * Each host thread keeps the big lock for a short burst of guest work before
 * yielding. This cuts mutex/scheduler overhead without changing interrupt
 * checks inside cpu_step_core().
 */
#define COREPOOL_STEP_QUANTUM_DEFAULT 64
#define COREPOOL_STEP_QUANTUM_MIN     1
#define COREPOOL_STEP_QUANTUM_MAX     4096

corepool_state_t corepool = {0};

static uint32_t corepool_elapsed_us_from_wait(const struct timespec *start,
                                              const struct timespec *end) {
    uint64_t start_ns = (uint64_t)start->tv_sec * 1000000000ull + (uint64_t)start->tv_nsec;
    uint64_t end_ns = (uint64_t)end->tv_sec * 1000000000ull + (uint64_t)end->tv_nsec;

    if (end_ns <= start_ns) {
        return 0;
    }

    uint32_t elapsed_us = (uint32_t)((end_ns - start_ns) / 1000ull);
    return elapsed_us;
}

/* ========================================================================
 * Host CPU Detection
 * ======================================================================== */

int corepool_detect_host_cpus(void) {
    long n = sysconf(_SC_NPROCESSORS_ONLN);
    if (n < 1) n = 1;
    return (int)n;
}

/* ========================================================================
 * Initialization
 * ======================================================================== */

void corepool_init(void) {
    pthread_mutex_init(&corepool.emu_lock, NULL);

    pthread_condattr_t attr;
    pthread_condattr_init(&attr);
    pthread_condattr_setclock(&attr, CLOCK_MONOTONIC);
    pthread_cond_init(&corepool.wfi_cond, &attr);
    pthread_condattr_destroy(&attr);

    corepool.running = 0;
    corepool.registered = 0;
    corepool.host_cpus = corepool_detect_host_cpus();
    corepool.step_quantum = COREPOOL_STEP_QUANTUM_DEFAULT;
    memset(corepool.thread_active, 0, sizeof(corepool.thread_active));
}

void corepool_set_step_quantum(int quantum) {
    if (quantum < COREPOOL_STEP_QUANTUM_MIN) {
        quantum = COREPOOL_STEP_QUANTUM_MIN;
    } else if (quantum > COREPOOL_STEP_QUANTUM_MAX) {
        quantum = COREPOOL_STEP_QUANTUM_MAX;
    }
    corepool.step_quantum = quantum;
}

/* ========================================================================
 * Multi-Instance Registry
 *
 * A simple file-based registry at /tmp/picoemu-corepool.reg.
 * Each line: PID CORES ACTIVE
 * File-locked (flock) during read/write for process safety.
 * Stale entries (dead PIDs) are cleaned on each access.
 * ======================================================================== */

static int is_pid_alive(pid_t pid) {
    return kill(pid, 0) == 0 || errno == EPERM;
}

static const char *corepool_registry_path(void) {
    const char *path = getenv(COREPOOL_REGISTRY_ENV);
    if (path && path[0]) {
        return path;
    }
    return COREPOOL_REGISTRY_PATH;
}

static FILE *registry_open_locked(int lock_type, int *fd_out) {
    /* L42: refuse symlinked registry paths (multi-user /tmp races) */
    struct stat lst;
    if (lstat(corepool_registry_path(), &lst) == 0 && S_ISLNK(lst.st_mode)) {
        fprintf(stderr, "[CorePool] refusing symlinked registry %s\n",
                corepool_registry_path());
        return NULL;
    }
    FILE *f = fopen(corepool_registry_path(), "r+");
    if (!f) {
        f = fopen(corepool_registry_path(), "w+");
    }
    if (!f) {
        return NULL;
    }

    int fd = fileno(f);
    if (flock(fd, lock_type) < 0) {
        fclose(f);
        return NULL;
    }

    *fd_out = fd;
    return f;
}

static void registry_close_locked(FILE *f, int fd) {
    flock(fd, LOCK_UN);
    fclose(f);
}

static int registry_read_file(FILE *f, corepool_entry_t *entries, int max_entries) {
    rewind(f);
    int count = 0;
    while (count < max_entries) {
        int pid, cores, active;
        if (fscanf(f, "%d %d %d", &pid, &cores, &active) != 3) break;
        if (active && is_pid_alive((pid_t)pid)) {
            entries[count].pid = (pid_t)pid;
            entries[count].num_cores = cores;
            entries[count].active = 1;
            count++;
        }
    }
    clearerr(f);
    return count;
}

static void registry_write_file(FILE *f, int fd,
                                corepool_entry_t *entries, int count) {
    if (fflush(f) != 0) {
        return;
    }
    if (ftruncate(fd, 0) != 0) {
        return;
    }
    rewind(f);

    for (int i = 0; i < count; i++) {
        if (entries[i].active) {
            fprintf(f, "%d %d %d\n", (int)entries[i].pid,
                    entries[i].num_cores, entries[i].active);
        }
    }
    fflush(f);
    fsync(fd);
}

void corepool_register(int cores) {
    int fd;
    FILE *f = registry_open_locked(LOCK_EX, &fd);
    if (!f) {
        fprintf(stderr, "[CorePool] Failed to open registry: %s\n", strerror(errno));
        return;
    }

    corepool_entry_t entries[COREPOOL_MAX_INSTANCES];
    int count = registry_read_file(f, entries, COREPOOL_MAX_INSTANCES);

    /* Remove any existing entry for this PID */
    pid_t my_pid = getpid();
    for (int i = 0; i < count; i++) {
        if (entries[i].pid == my_pid) {
            entries[i] = entries[count - 1];
            count--;
            i--;
        }
    }

    /* Add our entry */
    if (count < COREPOOL_MAX_INSTANCES) {
        entries[count].pid = my_pid;
        entries[count].num_cores = cores;
        entries[count].active = 1;
        count++;
    }

    registry_write_file(f, fd, entries, count);
    registry_close_locked(f, fd);
    corepool.registered = 1;

    fprintf(stderr, "[CorePool] Registered PID %d with %d core(s) (host: %d CPUs)\n",
            (int)my_pid, cores, corepool.host_cpus);
}

void corepool_unregister(void) {
    if (!corepool.registered) return;

    int fd;
    FILE *f = registry_open_locked(LOCK_EX, &fd);
    if (!f) {
        fprintf(stderr, "[CorePool] Failed to open registry: %s\n", strerror(errno));
        corepool.registered = 0;
        return;
    }

    corepool_entry_t entries[COREPOOL_MAX_INSTANCES];
    int count = registry_read_file(f, entries, COREPOOL_MAX_INSTANCES);

    pid_t my_pid = getpid();
    for (int i = 0; i < count; i++) {
        if (entries[i].pid == my_pid) {
            entries[i] = entries[count - 1];
            count--;
            i--;
        }
    }

    registry_write_file(f, fd, entries, count);
    registry_close_locked(f, fd);
    corepool.registered = 0;
}

int corepool_query_cores(void) {
    int fd;
    FILE *f = registry_open_locked(LOCK_EX, &fd);
    if (!f) {
        return 1;
    }

    corepool_entry_t entries[COREPOOL_MAX_INSTANCES];
    int count = registry_read_file(f, entries, COREPOOL_MAX_INSTANCES);
    registry_write_file(f, fd, entries, count);
    registry_close_locked(f, fd);

    /* Sum cores already allocated across all active instances */
    int total_allocated = 0;
    for (int i = 0; i < count; i++) {
        total_allocated += entries[i].num_cores;
    }

    int available = corepool.host_cpus - total_allocated;

    /* Always allocate at least 1 core, up to MAX_CORES */
    if (available >= MAX_CORES) return MAX_CORES;
    if (available >= 1) return available;
    return 1;
}

/* ========================================================================
 * WFE Sleep SysTick Accounting
 *
 * A core parked in WFE executes no instructions, so the per-instruction
 * timing_tick() never ticks its SysTick. On silicon SysTick free-runs
 * through WFE and wakes the core every tick period; the guest idle loop
 * (e.g. FreeRTOS SMP idle calling __wfe) depends on that to ever leave
 * WFE. While the core sleeps, advance its SysTick by the shared guest
 * cycles its peer executed (global_cycle_count deltas, updated only
 * under emu_lock). The host-elapsed trickle in the thread loop remains
 * as the fallback when no peer is executing (all cores asleep).
 * ======================================================================== */

static uint64_t wfe_sleep_snap_cycles[2] = {0, 0};
static int wfe_sleep_snap_valid[2] = {0, 0};

void corepool_wfe_sleep_begin(int core_id) {
    if (core_id < 0 || core_id >= NUM_CORES || wfe_sleep_snap_valid[core_id]) return;
    wfe_sleep_snap_cycles[core_id] = global_cycle_count;
    wfe_sleep_snap_valid[core_id] = 1;
}

uint64_t corepool_wfe_sleep_advance(int core_id) {
    if (core_id < 0 || core_id >= NUM_CORES || !wfe_sleep_snap_valid[core_id]) return 0;
    uint64_t now = global_cycle_count;
    uint64_t total = now - wfe_sleep_snap_cycles[core_id];
    uint64_t delta = total;
    wfe_sleep_snap_cycles[core_id] = now; /* re-arm for the next wait */
    while (delta > 0) {
        uint32_t chunk = (delta > 0xFFFFFFFFu) ? 0xFFFFFFFFu : (uint32_t)delta;
        systick_tick_for_core(core_id, chunk);
        delta -= chunk;
    }
    return total;
}

void corepool_wfe_sleep_wake(int core_id) {
    if (core_id < 0 || core_id >= NUM_CORES) return;
    wfe_sleep_snap_valid[core_id] = 0;
}

/* ========================================================================
 * Core Thread Entry Point
 *
 * Each thread runs one emulated core in a tight loop:
 *   1. Acquire big lock
 *   2. Check if core is in WFI → sleep on condvar
 *   3. Step one instruction
 *   4. Release big lock
 *   5. Yield to let other core thread run
 * ======================================================================== */

static void *core_thread_fn(void *arg) {
    int core_id = (int)(intptr_t)arg;

    while (corepool.running) {
        pthread_mutex_lock(&corepool.emu_lock);

        /* Check if emulator should stop */
        if (!corepool.running || cores[core_id].is_halted) {
            /* L32: snapshot halt state under the lock (it is held here) */
            int halted = cores[core_id].is_halted;
            pthread_mutex_unlock(&corepool.emu_lock);
            if (halted) {
                /* Halted core: sleep briefly then re-check (may be re-launched) */
                struct timespec ts;
                clock_gettime(CLOCK_MONOTONIC, &ts);
                ts.tv_nsec += 1000000;  /* 1ms */
                if (ts.tv_nsec >= 1000000000) {
                    ts.tv_sec++;
                    ts.tv_nsec -= 1000000000;
                }
                pthread_mutex_lock(&corepool.emu_lock);
                pthread_cond_timedwait(&corepool.wfi_cond, &corepool.emu_lock, &ts);
                pthread_mutex_unlock(&corepool.emu_lock);
                continue;
            }
            break;
        }

        /* WFI/WFE sleep: wait on condition variable until interrupt pending */
        if (cores[core_id].is_wfi) {
            /* Check for pending interrupt before sleeping */
            set_active_core(core_id);
            uint32_t pending = nvic_get_pending_irq();
            int wake = (pending != 0xFFFFFFFF) ||
                       systick_states[core_id].pending ||
                       nvic_states[core_id].pendsv_pending;

            if (!wake) {
                /* Keep peripherals progressing while cores sleep (mirrors the
                 * cooperative loop's unconditional pio_step/usb_step): USB
                 * enumeration only advances inside stepping quanta, so a WFI
                 * wait on a USB interrupt would otherwise deadlock
                 * (M33 -cores 2 stalled deterministically in USB boot). */
                if (core_id == CORE0) {
                    pio_step();
                    usb_step();
                }
                set_active_core(core_id);
                pending = nvic_get_pending_irq();
                wake = (pending != 0xFFFFFFFF) ||
                       systick_states[core_id].pending ||
                       nvic_states[core_id].pendsv_pending;
            }

            if (!wake) {
                /* Sleep with 1ms timeout (for periodic checks) */
                struct timespec start;
                struct timespec ts;
                struct timespec end;

                corepool_wfe_sleep_begin(core_id);
                clock_gettime(CLOCK_MONOTONIC, &start);
                ts = start;
                ts.tv_nsec += 1000000;  /* 1ms */
                if (ts.tv_nsec >= 1000000000) {
                    ts.tv_sec++;
                    ts.tv_nsec -= 1000000000;
                }
                int wrc = pthread_cond_timedwait(&corepool.wfi_cond, &corepool.emu_lock, &ts);
                (void)wrc;

                clock_gettime(CLOCK_MONOTONIC, &end);
                uint32_t elapsed_us = corepool_elapsed_us_from_wait(&start, &end);

                /* SysTick free-runs through WFE: advance this core's tick
                 * by the guest cycles its peer executed while it slept.
                 * Only fall back to the host-elapsed trickle when no peer
                 * cycles were observed (all cores asleep/halted). */
                uint64_t wfe_guest_delta = corepool_wfe_sleep_advance(core_id);

                if (wfe_guest_delta == 0 && elapsed_us > 0) {
                    uint64_t elapsed_cycles = (uint64_t)elapsed_us * timing_config.cycles_per_us;
                    if (elapsed_cycles > 0xFFFFFFFFu) {
                        elapsed_cycles = 0xFFFFFFFFu;
                    }
                    systick_tick_for_core(core_id, (uint32_t)elapsed_cycles);
                }

                /* If every active core is sleeping/halted, fast-forward time
                 * to the next timer deadline (mirrors the cooperative loop)
                 * instead of trickling host-elapsed microseconds: a
                 * far-future sleep_until would otherwise take minutes of
                 * wall time. Bounded spurious wakeup (~5ms) covers waits
                 * whose IRQ was never programmed (SDK alarm-pool
                 * callbacks): real HW wakes WFE on SEV and the loops always
                 * re-check, so this is harmless. */
                static uint32_t wfe_wake_acc_us[2] = {0, 0};
                if (core_id == CORE0 &&
                    (num_active_cores == 1 || cores[CORE1].is_wfi || cores[CORE1].is_halted)) {
                    uint32_t chunk_us = timer_next_wakeup_us();
                    if (chunk_us > 10000) chunk_us = 10000;
                    uint32_t tick_us = (chunk_us > elapsed_us) ? chunk_us : elapsed_us;
                    if (tick_us > 0) {
                        /* SysTick already got elapsed_us above; add only the
                         * fast-forward extra. Timer/RTC get the full chunk
                         * (they received nothing yet on this path). */
                        uint32_t extra_us = tick_us - elapsed_us;
                        if (extra_us > 0 && wfe_guest_delta == 0) {
                            uint64_t extra_cycles = (uint64_t)extra_us * timing_config.cycles_per_us;
                            if (extra_cycles > 0xFFFFFFFFu) extra_cycles = 0xFFFFFFFFu;
                            systick_tick_for_core(core_id, (uint32_t)extra_cycles);
                        }
                        timer_tick(tick_us);
                        rtc_tick(tick_us);
                        if (membus_rp2350_mode && membus_rp2350_periph) {
                            rp2350_timer1_tick((rp2350_periph_state_t *)membus_rp2350_periph,
                                               tick_us);
                        }
                    }
                    wfe_wake_acc_us[core_id] += tick_us;
                    if (wfe_wake_acc_us[core_id] >= 5000) {
                        wfe_wake_acc_us[core_id] = 0;
                        cores[core_id].is_wfi = 0;
                        corepool_wfe_sleep_wake(core_id);
                    }
                }
                /* NOTE: when other cores are active, the guest-cycle delta
                 * above already advanced this core's SysTick by the peer's
                 * executed cycles; shared timer/RTC advanced via the peer's
                 * own timing_tick. */

                pthread_mutex_unlock(&corepool.emu_lock);
                continue;
            }
            cores[core_id].is_wfi = 0;
            corepool_wfe_sleep_wake(core_id);
        }

        cpu_bind_context_t bind_ctx;
        int bound = cpu_bind_core_context(core_id, &bind_ctx);
        if (bound) {
            for (int steps = 0; steps < corepool.step_quantum; steps++) {
                if (!corepool.running || cores[core_id].is_wfi) {
                    break;
                }

                cpu_step();

                /* Shared peripheral progression stays tied to guest instruction flow. */
                if (core_id == CORE0) {
                    pio_step();
                    usb_step();
                }

                if (cpu.r[15] == 0xFFFFFFFF) {
                    break;
                }
            }

            cpu_unbind_core_context(core_id, &bind_ctx);
        }

        pthread_mutex_unlock(&corepool.emu_lock);

        /* Brief yield to allow other core thread to acquire lock */
        sched_yield();
    }

    return NULL;
}

/* ========================================================================
 * Thread Lifecycle
 * ======================================================================== */

void corepool_start_threads(void) {
    corepool.running = 1;

    int started = 0;
    for (int i = 0; i < num_active_cores; i++) {
        if (pthread_create(&corepool.threads[i], NULL,
                           core_thread_fn, (void *)(intptr_t)i) == 0) {
            corepool.thread_active[i] = 1;
            started++;
            fprintf(stderr, "[CorePool] Started thread for Core %d\n", i);
        } else {
            fprintf(stderr, "[CorePool] Failed to start thread for Core %d\n", i);
            corepool.thread_active[i] = 0;
        }
    }
    /* L33: no threads at all means no execution — don't spin forever */
    if (started == 0) {
        fprintf(stderr, "[CorePool] No threads started, disabling threaded mode\n");
        corepool.running = 0;
    }
}

void corepool_start_core_thread(int core_id) {
    if (core_id < 0 || core_id >= NUM_CORES) return;
    if (corepool.thread_active[core_id]) return; /* Already running */
    if (!corepool.running) return; /* Not in threaded mode */

    if (pthread_create(&corepool.threads[core_id], NULL,
                       core_thread_fn, (void *)(intptr_t)core_id) == 0) {
        corepool.thread_active[core_id] = 1;
        fprintf(stderr, "[CorePool] Started thread for Core %d (dynamic launch)\n", core_id);
    } else {
        fprintf(stderr, "[CorePool] Failed to start thread for Core %d\n", core_id);
    }
}

void corepool_stop_threads(void) {
    corepool.running = 0;

    /* Wake any sleeping threads */
    pthread_cond_broadcast(&corepool.wfi_cond);

    for (int i = 0; i < NUM_CORES; i++) {
        if (corepool.thread_active[i]) {
            pthread_join(corepool.threads[i], NULL);
            corepool.thread_active[i] = 0;
            fprintf(stderr, "[CorePool] Joined thread for Core %d\n", i);
        }
    }
}

/* ========================================================================
 * Wake / Lock Utilities
 * ======================================================================== */

void corepool_wake_cores(void) {
    pthread_cond_broadcast(&corepool.wfi_cond);
}

void corepool_lock(void) {
    pthread_mutex_lock(&corepool.emu_lock);
}

void corepool_unlock(void) {
    pthread_mutex_unlock(&corepool.emu_lock);
}

void corepool_cleanup(void) {
    if (corepool.running) {
        corepool_stop_threads();
    }
    corepool_unregister();
    pthread_mutex_destroy(&corepool.emu_lock);
    pthread_cond_destroy(&corepool.wfi_cond);
}
