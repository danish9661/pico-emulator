// PIO streaming-loop fixture shared by tests/e2e/pico-pio.spec.js.
//
// Canonical 3-word TX->RX streaming loop placed at a nonzero origin,
// mimicking pio_add_program() reuse (program does NOT start at 0, so a
// fall-through or wrap fault lands on a distinctive off-program PC).
//
// Layout (PIO0 SM0, origin 24, wrap 24-28):
//   24: PULL block      (0x80A0)  consume one TX word -> OSR
//   25: OUT  X, 32      (0x6020)  OSR -> X
//   26: IN   X, 32      (0x4020)  X -> ISR
//   27: PUSH block      (0x8020)  ISR -> RX
//   28: JMP  24         (0x0018)  loop
// Slot 29 is intentionally left unwritten (off-program).
//
// Correct behavior: 3 pushed words stream through (TX drains to 0,
// RX fills with the same 3 words, PC stays inside 24-28).
export const PIO0 = 0x50200000;
export const ORIGIN = 24;
export const WRAP_TOP = 28;

export const PROG = [
  0x80A0, // 24: PULL block
  0x6020, // 25: OUT X, 32
  0x4020, // 26: IN X, 32
  0x8020, // 27: PUSH block
  0x0018, // 28: JMP 24
];

// [R, G, B] color vectors: the 3rd word (B) is the one that strands
// when the SM escapes its program.
export const WORDS = [0x00ff0000, 0x0000ff00, 0x000000ff];

export const EXECCTRL_WRAP = (WRAP_TOP << 12) | (ORIGIN << 7);
export const SHIFTCTRL_PLAIN = (1 << 18) | (1 << 19); // IN-SHR | OUT-SHR
export const CLKDIV_1 = 1 << 16;
