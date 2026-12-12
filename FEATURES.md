# What pico-emu Emulates

This page lists what works on each chip and what is not emulated yet. The
browser build (`web/picoemu.wasm.js` / `web/picoemu.wasm.wasm`, built by
`build_wasm.sh`) is what the OpenHW Studio simulator loads; the frontend
keeps byte-identical mirrors in `src/engines/pico-emu/` and
`public/vendor/board-engines/pico-emu/` (sha256 in the build commit).

## Support matrix

<!-- chip-matrix:begin -->
✅ works &nbsp;·&nbsp; ⏳ on the chip, not emulated yet &nbsp;·&nbsp; — not on this chip

| | RP2040 (M0+) | RP2350 (M33) | RP2350 (RV32/Hazard3) |
|---|:---:|:---:|:---:|
| CPU | ✅ | ✅ | ✅ |
| **Buses and storage** | | | |
| GPIO (SIO) · UART · I2C · SPI | ✅ | ✅ | ✅ |
| PIO (SM0–3 ×2 blocks) | ✅ | ✅ | ✅ |
| HSTX (RP2350 TMDS/FIFO) | — | ✅ | — |
| PWM (8 slices) | ✅ | ✅ | ✅ |
| ADC (4 ch + temp) | ✅ | ✅ | ✅ |
| DMA (12 ch) | ✅ | ✅ | ✅ |
| Timers · Watchdog · RTC | ✅ | ✅ | ✅ |
| USB device (CDC) | ✅ | ✅ | ✅ |
| SD/eMMC (SPI device) | ✅ | ✅ | ✅ |
| **Wireless and network** | | | |
| Wi-Fi via CYW43 (Pico W / 2 W boards) | ✅ | ✅ | — |
| Bluetooth LE via CYW43 | ✅ | ✅ | — |
| Ethernet via W5500 (Pico-Eth boards) | ✅ | ✅ | — |
| **Analog and audio** | | | |
| I2S (no HW block; PIO-based) | ✅ | ✅ | ✅ |
| **Clocks** | | | |
| PLL · clocks/YAML freq | ✅ | ✅ | ✅ |
| Flash load (UF2/ELF, bounds-checked) | ✅ | ✅ | ✅ |
<!-- chip-matrix:end -->

- Pico W / Pico 2 W carry the CYW43 Wi-Fi/BLE chip; plain Pico / Pico 2 do
  not. Pico-Eth boards carry a W5500 Ethernet controller on SPI.
- RP2040/RP2350 have **no hardware I2S peripheral**: I2S is PIO-based on
  silicon, and the simulator taps PIO/GPIO pin streams to decode it (see
  I2S below).
- There is **no LTDC (or any parallel-RGB LCD controller) on RP2040 or
  RP2350 silicon** — that peripheral is STM32-only and not emulated here.

## Chips

| Chip | CPU | Notes |
|------|-----|-------|
| RP2040 | Cortex-M0+ ×2 @ up to 200 MHz (sim) | Pico, Pico W, Pico-Eth boards. Dual-core PIO, 8×PWM, 4×ADC (GP26–29). |
| RP2350 (ARM) | Cortex-M33 ×2 @ up to 150 MHz (sim) | Pico 2, Pico 2 W, Pico 2-Eth. M33 VFP FPU emulated (single-precision DP, loads/stores, VCVT incl. fixed-point, VRINT, VMAXNM/VMINNM, VSEL; F64 DP also executed). SDK softfp doubles run via the RP2350 DCP coprocessor model. |
| RP2350 (RISC-V) | Hazard3 RV32IMA(Zicsr) ×2 | Alternate personality of the same silicon; `arch=rv32` board attr. |

Every chip starts the way real silicon does: the bootrom image loads from
flash (UF2/ELF), the vector table from flash[0] is honoured, and app code
runs from SRAM/flash as linked. Firmware that relies on absolute-address
RP2350 “pad” blocks is handled by the UF2 loader (skipped, bounds-checked).

## CPU and memory

- **M0+** (`cpu.c`/`instructions.c`): O(1) dispatch, thumb-1 + selected
  thumb-2, SIO atomic bit-band aliases, WFI fast-forward (counted in cycle
  units). Integrated cache + optional JIT (`-jit` native; browser build
  uses the fused-loop JIT paths in `picoemu_wasm.c`).
- **M33** (`rp2350_arm/m33_cpu.c`): Thumb-2, NVIC, MPU, VFP FPU
  (`thumb32.c`): F32 data processing (incl. fused/negated FMA),
  VLDM/VSTM/VPUSH/VPOP, VLDR/VSTR, VMOV (imm/reg/GP-pair), VCMP(E)
  (incl. `#0.0`), VCVT int↔fp / F32↔F64 / fixed-point / VCVTA,N,
  VRINTN/P/M/Z/R/X, VMAXNM/VMINNM, VSEL, VMRS/VMSR (FPSCR with
  DN/FZ/RMode + cumulative exception flags, MVFR0/1/2), plus F64
  data processing executed over the D registers and the MVE-Helium
  integer subset. See known limitations for rounding approximations.
- **RV32** (`rp2350_rv/`): Hazard3 RV32IMAC(Zicsr) + Zba/Zbb/Zbs/Zcb
  subsets, CLINT, picobin LOAD_MAP segment-load emulation in the reset
  path (SDK images boot to crt0/app entry; arch detected from picobin
  IMAGE_TYPE / ELF machine type, not UF2 family), own membus/periph
  layer for the RP2350 memory map.
- **Interrupts**: NVIC models with correct IRQ numbering per chip
  (e.g. IO-BANK0 on IRQ21 for RP2350 vs 13 for RP2040).

## PIO

- Both PIO blocks with full instruction execution (SM0–3 each), pin
  direction/value/funcmux, IRQ flag/tx/rx FIFOs (`pio.c`).
- The simulator runner pumps PIO state machines that drive WS2812-style
  single-wire protocols via the RX-FIFO mirror (NeoPixel cells pass).

## Timers, PWM, watchdog, RTC

- 4× 64-bit timers with alarms, xosc/llp clocks (`timer.c`/`clocks.c`);
  the runner pins the guest clock at boot (reboots reset it to the 1 MHz
  fast-forward default otherwise).
- 8 PWM slices (fractional divider, phase-correct) — servo/buzzer cells
  pass via hardware-PWM register programming.
- Watchdog: engine-side countdown in `clocks.c`, ticked by emulated time
  (`timer_tick`, 1 MHz WDT domain; the RP2040 errata RP2040-E1 double
  rate is modelled). `LOAD` writes reload `CTRL.TIME` (the SDK feed
  path); clearing `CTRL.ENABLE` pauses with the remainder retained, and
  `PAUSE_ON_DEBUG` holds the countdown while a core is stopped in the
  debugger. Expiry — or a forced `TRIGGER` write — sets `CTRL.TRIGGER`,
  latches `REASON`, and raises the reboot request the native/wasm
  runners consume for a true reboot; scratch registers and `REASON`
  survive that reboot. The browser runner's legacy WDT poll is now a
  harmless backstop: reads return live `CTRL.TIME`/last `LOAD`,
  repeated `TRIGGER` writes are idempotent, and it stands down while
  `TRIGGER` is set.

## ADC

- 4-channel SAR + temperature sensor (`adc.c`); the runner injects GP26–28
  levels per tick (`_picoemu_adc_set`). GP29 is the internal temp channel.

## I2C · SPI · UART

- Dual DW-apb I2C and dual PL022 SPI (`i2c.c`, `spi.c`): transfers execute
  synchronously at DR/FIFO writes; attached SDD devices answer in-byte.
- **JS mirrors (browser build)**: `sdd_jsmirror.c` (I2C slaves) and
  `sdd_spimirror.c` (SPI slave) expose ring buffers + a synchronous JS
  exchange hook to the runner, so host component models answer in the
  same byte the guest clocks. The I2C mirror supports three addressing
  models per address — legacy byte-stream (1-byte registers), register
  map with stride (`picoemu_jsmirror_set_regmap`, multi-byte registers),
  and pointer-less stream (command devices) — selected per device by the
  runner from the component's declared mirror mode.
- Dual PL011 UART with RX/TX fifos; USB-CDC device mode via `usbdev.c`.

## USB stdio

- USB device controller + CDC (`usbdev.c`): Pico USB-Serial (`Serial`)
  enumerates when the board attr `usbCdc` is set; host input injects into
  the CDC OUT endpoint.

## Wireless (CYW43) status

- The CYW43 model (`cyw43.c`, SPI to the PSoC) is in the engine; the
  runner enables it for Pico W boards and relays traffic to the unified
  gateway (`netLink`, `pico-runner.ts`). With a gateway room configured,
  static-IP STA joins and TCP echo pass (`pico-wifi-lan.spec.js`).
- BLE: full in-engine stack over the CYW43 bus — GATT responder
  (loopback + room), legacy + Secure Connections (P-256 ECDH, f4/f5/f6)
  + OOB SMP pairing with file-backed bonding (`-bond-file`), and HCI
  forwarding to external controllers (RootCanal/Bumble/physical/VHCI/
  Zephyr verified). The runner's HCI uplink is opt-in (board attr
  `ble: hci`). No gateway ⇒ no RF peer — cells must not be marked
  passed on association alone.

## I2S tap

- There is no I2S hardware block on RP2040/RP2350; firmware bit-bangs or
  PIO-generates I2S. The runner decodes BCK/WS/DATA pin-edge streams
  (edge ring) into frames for MAX98357/PCM5102 models, and mic models
  (INMP441/SPH0645) drive SD/DOUT on SCK falling edges at replay
  granularity. Proven by bit-bang cells (`pico1-engproof.spec.js`:
  exact sample values 0x40000000 → 0.5, frame counts).

## Clocks / PLL

- XOSC/PLL models (`clocks.c`); `_picoemu_set_clock` pins the active
  clock (200 MHz RP2040 / 150 MHz RP2350 / tickMHz override). Tick
  budgeting is in retired cycles (`_picoemu_cycle_count`) so guest
  `micros()` timing matches cycle-accurate expectations.

## Flash / UF2 loading

- UF2 loader bounds-checks every block (magic, payload ≤256 B page,
  256 B alignment, target inside flash with overflow-safe arithmetic);
  RP2350 Absolute pad blocks are skipped. ELF loader checks program-header
  table and segment file ranges against the file size and validates
  destination regions before copying.

## Known limitations

- **M33 FPU rounding approximations**: F32 results are computed in host
  double and rounded per FPSCR RMode (a rare double-rounding edge is
  possible for div/sqrt/FMA sums); F64 directed rounding (RP/RM/RZ)
  applies natively via long-double residuals (WASM keeps RN — no
  wider type there) and its IXC covers overflow/flush/div0/invalid
  plus directed inexactness. Not implemented: FP16 conversions/DP
  (absent on FPv5-SP-D16 silicon), banked-register transfers, and
  non-MVE NEON shapes (NOP). Proven by the VFP unit tests in
  `tests/test_suite.c` (`test_vfp_*`).
- **SD over SPI works end-to-end with the SdFat library**: CS is
  driven from the guest's GPIO (pin-scoped watch), R1 responses carry
  the spec fill byte, CMD12 stops multi-block streams mid-flight,
  CMD59-gated real CRC16-CCITT data blocks, and SPI-RX DMA is
  streaming (byte-paced) rather than snapshot-at-trigger. Diag guest
  `test-firmware/arduino/sdfatdiag` mounts + reads (MOUNT-OK,
  READ=23); raw-protocol cells remain green.
- **DHT-family timing** now works on Pico (OE-release edges recorded
  kind=1 in the edge ring; the runner suppresses kind=1 edges only for
  parallel-HD44780 endpoints, whose init OE toggles otherwise corrupt
  nibble decode; + stamp-forwarding + fine slicing); on Pico 2
  (RP2350) it is covered by the variant sweep.
- **SPI byte order is firmware-driver dependent**: browser-pack firmware
  arrives bit-reversed in the mirror (pack SPI driver reverses in
  software); the runner compensates when the compile source is the
  browser pack. Backend-compiled firmware arrives correct. Do not apply
  a global reversal.
- **LTDC display is N/A-BY-SILICON** on RP2040/RP2350 (no such peripheral;
  the model is an STM32F4-runner framebuffer sink with only VCC/GND pins).

## Performance baselines (measured 2026-12-12, host node, engine wasm only)

- Browser module (Node, unpaced step throughput): RV32 littleos
  ~144 MIPS; paced realtime at 1x throttle: M0+ littleos ~1.2x,
  M33 littleos ~0.9x, RV32 littleos ~0.5x (simple RV32 loop guests
  ~0.8x), MicroPython ~1.0x. The 2x throttle delivers >1x on ARM
  heavy guests (M33 ~1.8x). Native bench (`picoemu_bench`):
  interpreter ~75 MIPS, block JIT ~125 MIPS, fused loops ~840
  MIPS on synthetic compute loops.
- Engine process RSS (node, wasm module + one boot): ~90–160 MB.
  Full simulator page + Pico run in Chromium: ~0.8 GB renderer
  (watchdog-observed) — within the ≤512 MB engine / ≤2 GB page
  budgets. Fine-slice edge replay caps per-slice work at 512
  instructions; edge ring is fixed 8192 entries with drop-oldest.

## Build and test pointers

- Browser build: `bash build_wasm.sh` (pinned Emscripten in
  `emsdk-version`; output `web/picoemu.wasm.js` + `web/picoemu.wasm.wasm`).
- Native tests: `cmake -S . -B build-native && cmake --build build-native -j2 && ctest --test-dir build-native`.
- Simulator cells: frontend `tests/e2e/pico-components.spec.js`,
  `pico1-missing.spec.js`, `pico1-isolates.spec.js`, `pico1-engproof.spec.js`.

## Version and mirrors

- Engine HEAD: see `git log` in this repo (branch of record per release).
- Browser mirrors (byte-identical, sha256-verified at publish time):
  frontend `src/engines/pico-emu/` (primary) and
  `public/vendor/board-engines/pico-emu/` (runtime fallback).
