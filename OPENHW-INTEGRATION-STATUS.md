# Pico-emu Integration Status

Checkpoint written at STOP-ALL-WORK directive (main session). Branch of
record in all three repos: `test/pico-engfixes`. Nothing pushed by this
lane; main session merges.

## HEAD commits per repo

| Repo | Worktree | HEAD | Notes |
|---|---|---|---|
| Engine (pico-emu) | `wt-pico-eng` | `40b533a` wip CHECKPOINT build24 | on `8a9683d` docs, `97dc853` W6300 test fix, `e0628f7` ELF-entry fallback |
| Frontend (OpenHW Studio) | `wt-pico` | `7341f15c` build24 mirrors CHECKPOINT | on `53904234` (md merge), `c083df4c` build22 mirrors, `e5f25fc7` kind-tag plumbing |
| Emulator (components) | `wt-pico-emu` | `882ce10` Merge md | on `84a39de` engfix batch |

Build24 mirrors==owner verified at checkpoint: js and wasm sha256
identical across `wt-pico-eng/web`, `wt-pico/src/engines/pico-emu`,
`wt-pico/public/vendor/board-engines/pico-emu`. **Build24 contains a
TEMP diag export `_picoemu_rv_reg` (picoemu_wasm.c + build_wasm.sh
EXPORTS) — remove before next release build.**

## Integrated-to-md status

- Engfixes batch integrated+pushed by main earlier: FE `md 53904234`,
  EMU `md 882ce10`, ENG `main 908b2da` (build19).
- NOT yet integrated (awaiting main merge after this round):
  eng `97dc853` (native 547/547), `e0628f7` (RV ELF-entry fallback),
  `8a9683d` (FEATURES), `40b533a` (build24 checkpoint);
  FE `c083df4c`, `7341f15c` (build22/build24 mirrors).
- This lane did not merge `md` itself this round (per instruction).

## Working & proven (evidence)

- **LCD parallel garble FIXED (root-caused by bisect ladder):**
  OE-release restore edges (kind=1 in edge ring) corrupted HD44780
  decode; runner suppresses kind=1 only for parallel-HD44780
  endpoints. LCD PASS ×2 deterministic (`pico1-lcdiag`, since stripped)
  + `lcd2004-parallel` regression cell PASS. Builds 18/19/24 lineage.
- **Browser suites on final-form trees:** isolates 8/8, engproof 7/7
  (MFRC522 VER:92/MODE:83, NRF24, CC1101, SD raw protocol byte-exact,
  INMP441/SPH0645 mics, I2S tap exact samples), missing batches PASS
  (DHT-library re-verified 22 sane/0 inf post kind-tagging),
  regression subset 16/16, DHT-raw PASS, DS18B20 PASS.
- **Native engine suite 547/547** (`97dc853`): the one long-standing
  failure (`test_spi_rp2350_base_routes_spi0_w6300`) was a test bug —
  CS driven via `mem_write32` at RP2040 SIO offsets while
  `membus_rp2350_mode=1` rebases them; fixed to `gpio_write32` with
  RP2350 interleaved offsets. Engine routing was correct.
- **Variants:** picow 4/4, pico2w 4/4 (led/mpu6050/servo/neopixel);
  pico2rv fixed-firmware proof PASS (`RV32_TICK`, pico2-rv32.spec).
- **FE production build green** on final tree; scaffolding stripped
  (vite exclude is LOCAL-ONLY again during dev-test campaigns — see
  Resume; HEAD config intentionally lacks `wt-pico-emu` exclude).
- **Baselines:** RV ~160 MIPS, M33 ~35 MIPS (sleep-inclusive), engine
  RSS ~90–160MB node / ~0.8GB browser renderer (FEATURES.md).

## Missing features to implement NEXT (prioritized)

1. **RV32 SDK-image boot (pico2rv comp cells)** — picobin second-stage
   segment-load emulation in `rv_membus` reset path. Traced: boot2
   copy loops complete, then jalr to SRAM helper `0x200022f8` escapes
   to sled (PC `0x53a0`/`0xdf9c`); bootrom 16KB pre-copy added in
   build24 (unverified end-to-end — checkpoint stopped mid-trace).
   Also: toolchain UF2 family magic mismatch (browser pack emits
   RP2040 `0xE48BFF56`, backend emits RP2350-ARM `0xE48BFF57` for
   `arch=riscv` FQBN; payload ELF is RISC-V) — engine must boot by
   ELF machine type / picobin IMAGE_TYPE, not UF2 family. Evidence:
   node probe `/tmp/opencode/rv-trace.mjs` (regenerate; /tmp wiped on
   reboot), hart0 PC trajectory, segment table @flash+0x9c.
2. **pico2-eth-lan TCP stall** — both guests IP-up
   (192.168.4.20 LISTEN / .21 START), TCP never completes; gateway
   :5030 is WS-only (no HTTP trace). Next: gateway frame tap or
   engine W5500 Sn_SR poll trace to name stall point (SYN TX? RX
   delivery? gateway relay?). Spec header documents the stall.
3. **SdFat DMA bulk-mount** — raw SPI wire protocol proven byte-exact
   (engproof SD cell); SdFat library path (DMA-paced bulk reads)
   unproven. Next: dedicated SdFat diag cell (mount + bulk read),
   DMA pacing trace vs raw baseline, fix at engine DMA model.
4. **HSTX/QSPI audit residue** — HSTX is functional (`devtools.c`
   CSR/FIFO/TMDS + `hstx_pop_tx` ring); PIO decode complete (all 8
   opcodes); QSPI IO/pads handlers present. Remaining: HSTX
   end-to-end cell (TMDS byte stream → display model) if a board
   type/demanded cell requires it.

## Deferred testing

Component re-test sweep is **deferred until the engine is mature**
(user directive). Do not re-run full catalogs per engine change;
targeted cells only (the cell that proves the fix + nearest
regression neighbour).

## Exact resume steps

1. `git status` in all three worktrees; confirm clean (eng may show
   untracked `.vite/`, `build-native/` — ignore, do not commit).
2. Re-add LOCAL vite exclude `/wt-pico-emu[\\\/].*/` to
   `wt-pico/vite.config.js` react `exclude:` (uncommitted) before any
   dev-mode browser run — without it the sim worker dies at eval
   (`window is not defined`, react-refresh injection). Revert before
   final commit/build verification.
3. Restart backend :5000 only if `/api/health` fails; Vite only
   inside claimed runs on :5219 with `OPENHW_ENGINE_FROM=snapshot`,
   killed at run end. RAM gate: `free` avail ≥3GB before heavy spawns.
4. Remove TEMP `_picoemu_rv_reg` (picoemu_wasm.c + EXPORTS), rebuild
   (build25), mirror byte-identical + sha256 ×6, commit.
5. RV32: rerun node trace (recreate probe from this file's evidence:
   init(1) → load UF2 → reset → step(1) PC/x1 sampling around
   0x10000072/76), verify build24 boot2-copy effect, then implement
   picobin LOAD_SEGMENT copy + app-entry jump in reset
   (`picoemu_wasm.c` + `main.c` parity). Gate: pico2rv led comp cell
   PASS + pico2-rv32.spec stays green.
6. Eth-lan: add frame tap (gateway WS debug or engine Sn_SR trace),
   fix stall point, gate: `pico2-eth-lan.spec.js` PASS.
7. SdFat: write diag cell (SdFat mount + read), trace DMA pacing,
   fix, gate: cell PASS + engproof SD-raw stays green.
8. Refresh baselines in FEATURES.md post-fix; FE build re-verify;
   strip local vite exclude; final commits ×3.

## Blockers / risks

- Host instability: repeated OpenChamber crashes (broken NVIDIA
  driver GPU fatal, RAM+swap exhaustion from parallel lanes) and a
  full machine reboot 18:17 wiped `/tmp` probe scripts/logs
  (results survive in commits above + this file). Keep heavy runs
  serial (workers=1, one page), kill Vite at run end.
- Dev-mode worker fragility: vite react exclude (step 2) is load-
  bearing for ALL browser cells; production build unaffected.
- RV32 SDK boot is the deepest open item (boot2/ROM-function/QSPI
  emulation fidelity); eth-lan needs a frame tap neither side
  currently exposes; SdFat needs a new diag cell before pacing work.
- Build24 TEMP export must not ship (step 4).
