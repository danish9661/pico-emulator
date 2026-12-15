/*
 * RP2040 PIO (Programmable I/O) Emulation
 *
 * Two PIO blocks (PIO0, PIO1), each with:
 * - 4 state machines (SM0-SM3)
 * - 32-word shared instruction memory
 * - Per-SM: CLKDIV, EXECCTRL, SHIFTCTRL, ADDR, INSTR, PINCTRL
 * - Per-SM: TX/RX FIFOs (4-deep each)
 * - Global: CTRL, FSTAT, FDEBUG, FLEVEL, IRQ, IRQ_FORCE
 *
 * This is a register-level implementation that allows SDK code to
 * configure PIO without crashing. Actual PIO instruction execution
 * is not emulated — FIFOs accept writes and return 0 on reads.
 */

#ifndef PIO_H
#define PIO_H

#include <stdint.h>

/* Chip-variant GPIO bound (membus.c; declared here to avoid pulling
 * emulator.h into pio.c, whose static fifo helpers collide with it). */
int pico_chip_gpio_count(void);

/* ========================================================================
 * PIO Base Addresses
 * ======================================================================== */

#define PIO0_BASE           0x50200000
#define PIO1_BASE           0x50300000
#define PIO2_BASE           0x50400000  /* RP2350 only */
#define PIO_BLOCK_SIZE      0x1000
#define PIO_NUM_BLOCKS      3  /* PIO0, PIO1, PIO2 (PIO2 is RP2350 only) */
#define PIO_NUM_SM           4
#define PIO_INSTR_MEM_SIZE  32

/* ========================================================================
 * Register Offsets (from PIO base)
 * ======================================================================== */

#define PIO_CTRL            0x000
#define PIO_FSTAT           0x004
#define PIO_FDEBUG          0x008
#define PIO_FLEVEL          0x00C
#define PIO_TXF0            0x010
#define PIO_TXF1            0x014
#define PIO_TXF2            0x018
#define PIO_TXF3            0x01C
#define PIO_RXF0            0x020
#define PIO_RXF1            0x024
#define PIO_RXF2            0x028
#define PIO_RXF3            0x02C
#define PIO_IRQ             0x030
#define PIO_IRQ_FORCE       0x034
#define PIO_INPUT_SYNC_BYPASS 0x038
#define PIO_DBG_PADOUT      0x03C
#define PIO_DBG_PADOE       0x040
#define PIO_DBG_CFGINFO     0x044
#define PIO_INSTR_MEM0      0x048  /* 32 words: 0x048-0x0C4 */

/* Per-SM register offsets (SM0 base = 0x0C8, stride = 0x18) */
#define PIO_SM0_CLKDIV      0x0C8
#define PIO_SM0_EXECCTRL     0x0CC
#define PIO_SM0_SHIFTCTRL    0x0D0
#define PIO_SM0_ADDR         0x0D4
#define PIO_SM0_INSTR        0x0D8
#define PIO_SM0_PINCTRL      0x0DC
#define PIO_SM_STRIDE        0x018  /* 6 registers * 4 bytes */

/* Interrupt registers (RP2040 map) */
#define PIO_INTR            0x128
#define PIO_IRQ0_INTE       0x12C
#define PIO_IRQ0_INTF       0x130
#define PIO_IRQ0_INTS       0x134
#define PIO_IRQ1_INTE       0x138
#define PIO_IRQ1_INTF       0x13C
#define PIO_IRQ1_INTS       0x140

/* RP2350 (PIO version 1) additions: RX FIFO PUTGET storage registers sit
 * at 0x128..0x167, GPIOBASE at 0x168, and the interrupt registers move. */
#define PIO_RXF_PUTGET_BASE 0x128   /* 16 regs: SMx entry y at +x*0x10+y*4 */
#define PIO_GPIOBASE        0x168
#define PIO_INTR_RP2350     0x16C
#define PIO_IRQ0_INTE_RP2350 0x170
#define PIO_IRQ0_INTF_RP2350 0x174
#define PIO_IRQ0_INTS_RP2350 0x178
#define PIO_IRQ1_INTE_RP2350 0x17C
#define PIO_IRQ1_INTF_RP2350 0x180
#define PIO_IRQ1_INTS_RP2350 0x184

/* CTRL bits (RP2350 NEXTPREV cross-block operations) */
#define PIO_CTRL_PREV_PIO_MASK_SHIFT   16
#define PIO_CTRL_NEXT_PIO_MASK_SHIFT   20
#define PIO_CTRL_NEXTPREV_SM_ENABLE    (1u << 24)
#define PIO_CTRL_NEXTPREV_SM_DISABLE   (1u << 25)
#define PIO_CTRL_NEXTPREV_CLKDIV_RESTART (1u << 26)

/* FDEBUG sticky flag shifts (per-SM bit = (1 << (shift+sm))) */
#define PIO_FDEBUG_RXSTALL_SHIFT  0
#define PIO_FDEBUG_RXUNDER_SHIFT  8
#define PIO_FDEBUG_TXOVER_SHIFT   16
#define PIO_FDEBUG_TXSTALL_SHIFT  24

/* ========================================================================
 * CTRL bits
 * ======================================================================== */

#define PIO_CTRL_SM_ENABLE_MASK     0x0F
#define PIO_CTRL_SM_RESTART_MASK    (0x0F << 4)
#define PIO_CTRL_CLKDIV_RESTART_MASK (0x0F << 8)

/* ========================================================================
 * FSTAT bits (per-SM FIFO status, 4 bits each)
 * ======================================================================== */

#define PIO_FSTAT_TXFULL_SHIFT  16
#define PIO_FSTAT_TXEMPTY_SHIFT 24
#define PIO_FSTAT_RXFULL_SHIFT  0
#define PIO_FSTAT_RXEMPTY_SHIFT 8

/* ========================================================================
 * PIO Instruction Encoding
 * ======================================================================== */

/* Opcodes (bits [15:13]) */
#define PIO_OP_JMP   0
#define PIO_OP_WAIT  1
#define PIO_OP_IN    2
#define PIO_OP_OUT   3
#define PIO_OP_PUSH_PULL 4
#define PIO_OP_MOV   5
#define PIO_OP_IRQ   6
#define PIO_OP_SET   7

/* FIFO depth per SM (unjoined). Joined FIFOs are 8 deep; see SHIFTCTRL
 * FJOIN_TX/FJOIN_RX in pio.c -- storage is sized for the joined case. */
#define PIO_FIFO_DEPTH  4
#define PIO_FIFO_MAX_DEPTH 8

/* ========================================================================
 * Per-SM FIFO
 * ======================================================================== */

typedef struct {
    uint32_t data[PIO_FIFO_MAX_DEPTH];
    uint8_t  rd;
    uint8_t  wr;
    uint8_t  count;
    /* Effective depth synced from SHIFTCTRL joins: -1 = unset (plain 4),
     * 0 = FIFO disabled by a join (push always fails, pop always fails,
     * reads as both full and empty), 8 = joined. */
    int8_t   eff_depth;
} pio_fifo_t;

/* ========================================================================
 * Per-SM State
 * ======================================================================== */

typedef struct {
    /* Configuration registers (written by CPU) */
    uint32_t clkdiv;
    uint32_t execctrl;
    uint32_t shiftctrl;
    uint32_t addr;          /* Current PC (read-only to CPU) */
    uint32_t instr;         /* SM_INSTR register (force-exec) */
    uint32_t pinctrl;

    /* Runtime state (PIO execution engine) */
    uint32_t x;             /* Scratch register X */
    uint32_t y;             /* Scratch register Y */
    uint32_t isr;           /* Input shift register */
    uint32_t osr;           /* Output shift register */
    uint8_t  isr_count;     /* Bits shifted into ISR */
    uint8_t  osr_count;     /* Bits remaining in OSR */
    uint8_t  pc;             /* Program counter (0-31) */
    uint8_t  stalled;        /* SM is stalled (waiting) */
    uint8_t  exec_pending;   /* Force-exec instruction pending (mirror of latch kind 1) */
    uint8_t  delay_count;    /* Delay cycles remaining (delay/side-set field) */

    /* Latched instruction (SM_INSTR writes and OUT/MOV EXEC executees share
     * one latch on silicon; an SM_INSTR write overwrites an EXEC latch). */
    uint16_t exec_latch_instr;
    uint8_t  exec_latch_kind; /* 0=none, 1=SM_INSTR write (bypasses clkdiv/delay), 2=EXEC executee */

    /* IRQ WAIT waiting state: once an IRQ WAIT instruction has set its flag
     * and stalled, retries must not re-set it (datasheet 11.2.5/11.4.11). */
    uint8_t  irq_wait_active;
    uint8_t  irq_wait_pio;
    uint8_t  irq_wait_flag;

    /* RP2350 PUT/GET random-access RX FIFO storage (SHIFTCTRL
     * FJOIN_RX_PUT/GET); exposed to the system via RXFx_PUTGETy regs. */
    uint32_t rxfifo_putget[4];

    /* Input synchronizer state (datasheet 11.5.6.3): two pipeline stages
     * of pad levels sampled in PIO-internal pin space (bit i = internal
     * pin i). Advanced once per instruction-execution cycle (including
     * stall retries); the first advance after reset seeds both stages
     * from the pads (flops assumed settled while the SM was set up).
     * INPUT_SYNC_BYPASS bits (per system GPIO 0-31) skip the pipeline. */
    uint32_t sync_stage1;
    uint32_t sync_stage2;
    uint8_t  sync_seeded;

    /* OUT_STICKY: most recent OUT/SET PINS write, re-asserted every SM
     * cycle (system-pin masks; pins 0-47, hi half in bits 32-63). */
    uint64_t sticky_pins_mask;
    uint64_t sticky_pins_data;
    uint64_t sticky_pindirs_mask;
    uint64_t sticky_pindirs_data;

    /* FIFOs */
    pio_fifo_t tx_fifo;     /* TX: CPU writes, SM pulls */
    pio_fifo_t rx_fifo;     /* RX: SM pushes, CPU reads */

    /* Clock divider accumulator (16.8 fixed-point) */
    uint32_t clk_frac_acc;
} pio_sm_t;

/* ========================================================================
 * Per-PIO Block State
 * ======================================================================== */

typedef struct {
    uint32_t ctrl;
    uint32_t fdebug;
    uint32_t irq;
    uint32_t irq_force;
    uint32_t input_sync_bypass;
    uint32_t gpio_base;       /* RP2350 GPIOBASE: 0 or 16 (bit 4) */

    /* Instruction memory */
    uint32_t instr_mem[PIO_INSTR_MEM_SIZE];

    /* State machines */
    pio_sm_t sm[PIO_NUM_SM];

    /* Interrupt registers */
    uint32_t irq0_inte;
    uint32_t irq0_intf;
    uint32_t irq1_inte;
    uint32_t irq1_intf;
} pio_block_t;

extern pio_block_t pio_state[PIO_NUM_BLOCKS];

/* ========================================================================
 * API
 * ======================================================================== */

void     pio_init(void);
int      pio_match(uint32_t addr);  /* Returns 0/1 for PIO block, -1 if not */
uint32_t pio_read32(int pio_num, uint32_t offset);
void     pio_write32(int pio_num, uint32_t offset, uint32_t val);

/* Step all enabled state machines in all PIO blocks (call from main loop) */
void     pio_step(void);
/* Advance PIO by n system cycles: exact batched equivalent of n
 * pio_step() calls (idle blocks accrue their clock dividers in one
 * step; active blocks loop). Used by the RV cooperative loop's
 * catch-up servicing after a multi-instruction block. */
void     pio_step_cycles(uint32_t n);

/* JS taps: FIFO observe/inject + state readback for PIO cells
 * (I2S audio, WS2812, sensors). Any out-param may be NULL.
 * Returns 0 ok, -1 on bad index (push: also full; pop: also empty). */
int picoemu_pio_tx_push(int block, int sm, uint32_t word);
int picoemu_pio_rx_pop(int block, int sm, uint32_t *word);
int picoemu_pio_state(int block, int sm, uint32_t *pc, uint32_t *txlevel,
                      uint32_t *rxlevel, int *stalled);

/* Execute one PIO instruction on a specific SM */
void     pio_sm_exec(int pio_num, int sm_num, uint16_t instr);

/* RP2350 ACCESSCTRL security hook (datasheet 11.1.1): when installed,
 * the callback reports whether PIO block `pio_num` must not observe or
 * drive system GPIO `gpio` (1 = blocked: reads return 0, writes are
 * dropped) -- i.e. the block is Non-secure-accessible (ACCESSCTRL
 * endpoint NSP set) and the GPIO is Secure (not in GPIO_NSMASK).
 * NULL (default) = no gating. The main tree installs its devtools.c
 * ACCESSCTRL implementation through this setter; pio.c itself keeps no
 * TrustZone state. See the integration note in pio.c. */
typedef int (*pio_gpio_security_hook_t)(int pio_num, int gpio);
void     pio_set_gpio_security_hook(pio_gpio_security_hook_t fn);

#endif /* PIO_H */
