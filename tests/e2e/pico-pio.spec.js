#!/usr/bin/env node
// E2E: PIO SM must sustain a 3-word TX->RX streaming loop, and chip
// reset must return PIO to quiescence.
//
// Field report this locks: pushing [R, G, B] to TXF0, the SM stops
// after 2 pushes — FLEVEL shows TX=1 stranded, SM PC (ADDR) parks at
// 29 (the off-program slot past wrap-top 28), and RXF0 drains exactly
// [R, G]. The 3rd word strands positionally (any value), deterministically
// across firmwares, so the fault is in the PIO engine, not the driver.
//
// Measured geometry (probe battery F1: Y-counted loop 24-28 with a
// JMP-self park at slot 29, default wrap, Y preset 1, 3 words pushed):
//   FLEVEL = 0x21 (TX level 1, RX level 2),
//   SMPC (ADDR) = 29,
//   RXF0 pops = [R, G] (0x00ff0000, 0x0000ff00).
// With Y preset 2 the same setup drains fully (TX=0, RX=3, pc=29 done),
// so the strand is governed by stale loop-counter state: the WASM
// `picoemu_reset()` reset only the CPU cores and leaked the entire PIO
// block (program words incl. slot 29, FIFOs, X/Y) into the next scenario,
// while the native `reset_cpu()` (and native reboot) runs `pio_init()`.
// A suite that resets (not re-inits) between PIO scenarios inherits Y=1
// + the stale park and strands the 3rd word exactly as reported.
//
// Phase A locks the streaming contract (must fully drain).
// Phase B locks the reset contract: after dirtying PIO and resetting,
// FLEVEL/ADDR/CTRL/program-slot-29 must read back quiescent.
import PicoemuModule from '../../web/picoemu.wasm.js';
import { PIO0, ORIGIN, PROG, WORDS, EXECCTRL_WRAP, SHIFTCTRL_PLAIN, CLKDIV_1 } from './pico-pio.fixture.js';

const mod = await PicoemuModule({ print: () => {}, printErr: () => {} });
let failures = 0;
const ok = (c, m) => { console.log((c ? 'ok' : 'FAIL') + ': ' + m); if (!c) failures++; };

const W = (off, v) => mod._picoemu_mem_write32(PIO0 + off, v);
const R = (off) => mod._picoemu_mem_read32(PIO0 + off) >>> 0;

const TXF0 = 0x010, RXF0 = 0x020, FLEVEL = 0x00c, CTRL = 0x000;
const INSTR = 0x048, CLKDIV = 0x0c8, EXECCTRL = 0x0cc, SHIFTCTRL = 0x0d0, ADDR = 0x0d4;
const SM_INSTR = 0x0d8; // force-exec register

mod._picoemu_init(0); // RP2040 M0+
mod._picoemu_set_clock(125);

// A live (never-halting) CPU is required: picoemu_step breaks out when
// core0 is halted, which would starve pio_step. All sweep guests end in
// bkpt->HardFault->halt, so embed a minimal spin guest instead: vector
// table (SP + Reset) + `b .` at 0x10000108. It never touches PIO.
function spinUf2() {
  const payload = new Uint8Array(256);
  const dv = new DataView(payload.buffer);
  dv.setUint32(0, 0x20042000, true); // SP
  dv.setUint32(4, 0x10000109, true); // Reset (thumb)
  dv.setUint16(8, 0xe7fe, true); // b .
  const blk = new Uint8Array(512);
  const bdv = new DataView(blk.buffer);
  bdv.setUint32(0, 0x0a324655, true);
  bdv.setUint32(4, 0x9e5d5157, true);
  bdv.setUint32(8, 0x00002000, true); // flags: familyID present
  bdv.setUint32(12, 0x10000100, true); // targetAddr
  bdv.setUint32(16, 256, true); // payloadSize
  bdv.setUint32(20, 0, true); // blockNo
  bdv.setUint32(24, 1, true); // numBlocks
  bdv.setUint32(28, 0xe48bff56, true); // RP2040 family
  blk.set(payload, 32);
  bdv.setUint32(512 - 4, 0x0ab16f30, true);
  return blk;
}
{
  const uf2 = spinUf2();
  const ptr = mod._malloc(uf2.length);
  mod.HEAPU8.set(uf2, ptr);
  const nb = mod._picoemu_load_uf2(ptr, uf2.length);
  mod._free(ptr);
  ok(nb === 1, `spin guest loads (${nb} blocks)`);
  mod._picoemu_reset();
  mod._picoemu_step(10);
  ok(!mod._picoemu_is_halted(), 'guest CPU spinning (pio_step alive)');
}

// Phase A: streaming contract — the wrapped echo loop must fully drain.
{
  // Program the loop at origin 24 + wrap 24-28.
  PROG.forEach((w, i) => W(INSTR + (ORIGIN + i) * 4, w));
  W(CLKDIV, CLKDIV_1);
  W(EXECCTRL, EXECCTRL_WRAP);
  W(SHIFTCTRL, SHIFTCTRL_PLAIN);
  W(CTRL, 0x01); // enable SM0
  W(SM_INSTR, 0x0018); // force-exec JMP 24 (what pio_sm_init does)

  // Push [R, G, B].
  for (const w of WORDS) W(TXF0, w);

  // Run: 3 iterations x 5 instrs need 15 SM steps; allow wide margin.
  mod._picoemu_step(2000);

  const fl = R(FLEVEL);
  const tx = fl & 0x0f, rx = (fl >> 4) & 0x0f;
  const pc = R(ADDR);
  ok(tx === 0, `A: FLEVEL TX drained (tx=${tx}, want 0; bug strands TX=1)`);
  ok(rx === 3, `A: FLEVEL RX filled (rx=${rx}, want 3; bug leaves RX=2)`);
  ok(pc >= ORIGIN && pc <= ORIGIN + PROG.length - 1,
    `A: SM PC inside program (pc=${pc}, want 24..28; bug parks at 29)`);

  const got = [];
  for (let i = 0; i < 3; i++) {
    got.push(R(RXF0));
    const lvl = (R(FLEVEL) >> 4) & 0x0f;
    ok(lvl === 2 - i, `A: FLEVEL RX drains 3->0 (after pop ${i}, rx=${lvl}, want ${2 - i})`);
  }
  ok(got[0] === WORDS[0] && got[1] === WORDS[1] && got[2] === WORDS[2],
    `A: RX drains [R,G,B] (got [${got.map((v) => '0x' + v.toString(16)).join(', ')}]; bug drains [R,G], B stranded)`);
}

// Phase B: reset contract — dirty PIO like a prior suite scenario would
// (Y-counted loop 24-28 + JMP-self park at slot 29, default wrap, Y=1),
// confirm the reported strand geometry, then reset and require quiescence.
{
  const LOOP = [0x80a0, 0x6020, 0x4020, 0x8020, 0x0098, 0x001d]; // PULL,OUT,IN,PUSH,JMP Y--,24,JMP 29
  LOOP.forEach((w, i) => W(INSTR + (ORIGIN + i) * 4, w));
  W(CLKDIV, CLKDIV_1);
  W(EXECCTRL, (31 << 12) | (0 << 7)); // default wrap (escape to 29 allowed)
  W(SHIFTCTRL, SHIFTCTRL_PLAIN);
  W(CTRL, 0x01);
  W(SM_INSTR, 0xe041); mod._picoemu_step(2); // SET Y,1 (dest 2=Y per pio_src_dest; stale-counter stand-in)
  W(SM_INSTR, 0x0018); mod._picoemu_step(2); // JMP 24
  for (const w of WORDS) W(TXF0, w);
  mod._picoemu_step(2000);

  const fl = R(FLEVEL), tx = fl & 0x0f, rx = (fl >> 4) & 0x0f, pc = R(ADDR);
  const pre = [R(RXF0), R(RXF0)];
  ok(tx === 1 && rx === 2 && pc === 29,
    `B: setup reproduces report (FLEVEL=0x${fl.toString(16)} pc=${pc} rx=[${pre.map((v) => '0x' + v.toString(16)).join(', ')}]; want TX=1 RX=2 pc=29 [R,G])`);

  mod._picoemu_reset(); // chip reset: must clear PIO like native reboot does

  const fl2 = R(FLEVEL), pc2 = R(ADDR), ctrl2 = R(CTRL), slot29 = R(INSTR + 29 * 4);
  ok(fl2 === 0, `B: reset drains FIFOs (FLEVEL=0x${fl2.toString(16)}, want 0x0)`);
  ok(pc2 === 0, `B: reset parks PC (ADDR=${pc2}, want 0)`);
  ok(ctrl2 === 0, `B: reset disables SMs (CTRL=0x${ctrl2.toString(16)}, want 0x0)`);
  ok(slot29 === 0, `B: reset clears program (slot29=0x${slot29.toString(16)}, want 0x0)`);
}

console.log(failures ? 'RESULT: FAIL' : 'RESULT: PASS');
process.exit(failures ? 1 : 0);
