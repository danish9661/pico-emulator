# What pico-emu Emulates

This page lists what works on each chip and what is not emulated yet. The
browser build (`web/picoemu.wasm.js` / `web/picoemu.wasm.wasm`, built by
`build_wasm.sh`) is what the OpenHW Studio simulator loads; the frontend
keeps byte-identical mirrors in `src/engines/pico-emu/` and
`public/vendor/board-engines/pico-emu/` (sha256 in the build commit).

## Support matrix

<!-- chip-matrix:begin -->
✅ works &nbsp;·&nbsp; ❌ on the chip, not emulated yet &nbsp;·&nbsp; N/A not on this chip/board

| | RP2040 (M0+) | RP2350 (M33) | RP2350 (RV32/Hazard3) |
|---|:---:|:---:|:---:|
| CPU | ✅ | ✅ | ✅ |
| **Buses and storage** | | | |
| GPIO (SIO) · UART · I2C · SPI | ✅ | ✅ | ✅ |
| PIO (SM0–3; RP2350 adds a 3rd block, PIO2) | ✅ | ✅ | ✅ |
| HSTX (RP2350 TMDS/FIFO) | N/A | ✅ | ✅ |
| PWM (8 slices) | ✅ | ✅ | ✅ |
| ADC (4 ch + temp) | ✅ | ✅ | ✅ |
| DMA (12 ch) | ✅ | ✅ | ✅ |
| Timers · Watchdog · RTC | ✅ | ✅ | ✅ |
| USB device (CDC) | ✅ | ✅ | ✅ |
| USB host (CDC/HID/MSC/vendor) | ✅ | ✅ | ✅ |
| Dual-core SIO (spinlocks · FIFOs · interpolators) | ✅ | ✅ | ✅ |
| TRNG · SHA-256 accelerator (RP2350) | N/A | ✅ | ✅ |
| SYSINFO (chip/platform ID) | ✅ | ✅ | ✅ |
| OTP (one-time programmable) | N/A | ✅ | ✅ |
| TICKS (RP2350 counter) | N/A | ✅ | ✅ |
| POWMAN/PSM (power sequencing) | N/A | ✅ | ✅ |
| TrustZone (SAU + ACCESSCTRL enforcement) | N/A | ✅ | ✅ |
| Secure boot (signature verification) | N/A | ✅ | ✅ |
| Coprocessors (DCP · GPIO/CP0, CPACR gating) | N/A | ✅ | N/A |
| SD/eMMC (SPI device) | ✅ | ✅ | ✅ |
| QSPI PSRAM window (0x11000000) | N/A | ✅ | ✅ |
| **Wireless and network** | | | |
| Wi-Fi via CYW43 (Pico W / 2 W boards) | ✅ | ✅ | ✅ |
| Bluetooth LE + Classic (BR/EDR) via CYW43 | ✅ | ✅ | ✅ |
| Ethernet via W5500 (Pico-Eth boards) | ✅ | ✅ | ✅ |
| Ethernet via W6300 (Wiznet W6300-EVB-Pico/-Pico2) | ✅ | ✅ | ✅ |
| Ethernet via ENC28J60 (Pico-Enc module) | ✅ | ✅ | ✅ |
| **Analog and audio** | | | |
| I2S (no HW block; PIO-based) | ✅ | ✅ | ✅ |
| **Clocks** | | | |
| PLL · clocks/YAML freq | ✅ | ✅ | ✅ |
| Flash load (UF2/ELF, bounds-checked) | ✅ | ✅ | ✅ |
| **Debug** | | | |
| SWD debug responder | ✅ | ✅ | ✅ |
| GDB monitor harness (`vtime`/`run-for`/`power-cycle`/`flash cut`) | ✅ | ✅ | ✅ |
| TUI debugger (`--tui`, ARM/RV32 cooperative) | ✅ | ✅ | ✅ |
| CoreSight ETM trace generation | N/A | ✅ | ✅ |
| **Speed at 1× throttle — heavy guest** | ~1.23× (MicroPython) | ~0.39× (MicroPython); ~0.44× (LittleOS) | ~0.41× est. (LittleOS RV32; timer-read fast-path, native A/B +13–19%) |
| **Speed at 2× throttle — heavy guest** | ~2.43× (MicroPython) | ~0.54× (MicroPython); ~0.51× (LittleOS) | ~0.55× est. (LittleOS RV32) |
<!-- chip-matrix:end -->

- **Speed rows:** guest-time advanced per wall-second in the current WASM
  build under the worker's 2.5M-request/16 ms pacing cadence (1×), doubled
  at 2×. Values >1.00× exceed nominal guest-clock realtime because idle
  fast-forward can advance guest time without executing every cycle; the
  RP2350 figures are execution-bound on this host. See Performance
  baselines for the dated measurement set.

- Pico W / Pico 2 W carry the CYW43 Wi-Fi/BLE chip; plain Pico / Pico 2 do
  not. Pico-Eth boards carry a W5500 Ethernet controller on SPI.
- **Ethernet board family** (all MACRAW socket-0 through the one
  gateway, plus live host-socket offload modes):
  - **Pico-Eth / Pico-Eth2** (`-board pico-eth` / `pico-eth2`): W5500 on
    SPI0 (CS17/RST20/INT21). Register-level model (`w5500.c`): MACRAW,
    TCP/UDP/IPRAW client+server sockets, DHCP offload registers,
    live modes dial host sockets directly (`-net-live`).
  - **Wiznet W6300-EVB-Pico / -Pico2** (`-board pico-w6300` /
    `pico-w6300-2`): W6300 dual-stack IPv4/IPv6 offload chip on
    QSPI-single (CS16/RST22/INT15, PIO+DMA bridged at the register
    layer). IPv4+IPv6 sockets, TCP6/UDP6/IPRAW6 live paths, SLAAC
    capture (SLCR_RS), WOL, KPALVTR keepalive probes.
  - **Pico-Enc** (`-board pico-enc`): ENC28J60 module (SPI, BANK-switched
    register file, 8K packet RAM ring) — the cheap single-chip option
    where the guest runs lwIP in software over MACRAW frames.
- RP2040/RP2350 have **no hardware I2S peripheral**: I2S is PIO-based on
  silicon, and the simulator taps PIO/GPIO pin streams to decode it (see
  I2S below).
- There is **no LTDC (or any parallel-RGB LCD controller) on RP2040 or
  RP2350 silicon** — that peripheral is STM32-only and not emulated here.

## Chips

| Chip | CPU | Notes |
|------|-----|-------|
| RP2040 | Cortex-M0+ ×2 @ up to 200 MHz (sim), 264 KB SRAM | Pico, Pico W, Pico-Eth boards. Dual-core PIO, 8×PWM, 4×ADC (GP26–29). |
| RP2350 (ARM) | Cortex-M33 ×2 @ up to 150 MHz (sim), 520 KB SRAM | Pico 2, Pico 2 W, Pico 2-Eth. M33 VFP FPU emulated (single-precision DP, loads/stores, VCVT incl. fixed-point, VRINT, VMAXNM/VMINNM, VSEL; F64 DP also executed). SDK softfp doubles run via the RP2350 DCP coprocessor model. |
| RP2350 (RISC-V) | Hazard3 RV32IMA(Zicsr) ×2, 520 KB SRAM | Alternate personality of the same silicon; `arch=rv32` board attr. Zcb compressed byte/halfword decodes implemented (legacy + ratified encodings). CoreMark-RP2350-RISCV (protik09 v2.2.0) boots, prints its banner and accepts the start keypress (`Run 1 of 3`); a 900 s attempt under heavy host load (~30) did not complete Run 1 — no Iter/Sec validated report yet (partial). |

Every chip starts the way real silicon does: the bootrom image loads from
flash (UF2/ELF), the vector table from flash[0] is honoured, and app code
runs from SRAM/flash as linked. Firmware that relies on absolute-address
RP2350 “pad” blocks is handled by the UF2 loader (skipped, bounds-checked).
The RP2040 bootrom reports version 2 (B1) at 0x13 with full 32-entry
V2 soft-float/soft-double tables (including the V2-only slots:
FCMP_BASIC, FATAN2, int64 conversions, FLOAT2DOUBLE/DOUBLE2FLOAT),
each preceded by its size-in-words header, all intercepted natively —
reporting B0 formerly left those slots as the SDK's missing-function
panic shim (`test_rom_float_table_v2`).

### RP2350 chip variants

All four RP2350 variants are selectable (`-chip rp2350a|rp2350b|rp2354a|
rp2354b` natively, `_picoemu_set_chip()` in WASM; default **RP2350B** so
existing behaviour is unchanged):

| Variant | Package | GPIO | ADC inputs | Flash |
|---|---|---|---|---|
| RP2350A | QFN-60 | 30 user (0–29) + QSPI pads | 4 (+temp) | external |
| RP2350B | QFN-80 | 48 (0–47) | 8 (+temp) | external |
| RP2354A | QFN-60 | 30 user + QSPI pads | 4 (+temp) | 2 MB stacked |
| RP2354B | QFN-80 | 48 | 8 (+temp) | 2 MB stacked |

Guest-visible behaviour modelled per variant: SYSINFO CHIP_ID
(REVISION=2, PART=4, manufacturer field 0x493 — silicon reads
`0x20004927`) and **PACKAGE_SEL** (0=QFN80/B, 1=QFN60/A); on A variants
SIO HI pads 38–47 do not exist (HI registers masked to the QSPI pads
32–37) and the PIO internal pin bound is 38 instead of 48. The ADC
model already carries 9 channels (B adds GP40–43 inputs); RP2354 flash
is the normal XIP window (2 MB default).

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
  integer subset. Rounding is exact (see Known limitations).
- **RV32** (`rp2350_rv/`): Hazard3 RV32IMAC(Zicsr) + Zba/Zbb/Zbs/Zcb
  subsets, CLINT, picobin LOAD_MAP segment-load emulation in the reset
  path (SDK images boot to crt0/app entry; arch detected from picobin
  IMAGE_TYPE / ELF machine type, not UF2 family), own membus/periph
  layer for the RP2350 memory map. Zcb follows the ratified encoding
  in all three decode paths (slow, icache-classified, block fast
  path): funct3=100 loads/stores with bits[12:11]=load/store,
  bit10=halfword, byte uimm[1:0]=bits[6:5] (the pre-ratification
  offset-less C.SB mis-stored TinyUSB EP0 prep bytes and deadlocked
  SDK 2.3.1 RV32 firmware in `spin_lock_blocking` — CoreMark-RP2350-RISCV
  and MicroPython-RV32 class guests), quadrant-1 C.MUL
  (bits[6:5]=10) / unary ops (bits[6:5]=11), and RP2350 CLK_SYS
  SELECTED as the 2-bit SRC. Tests: `test_rv_zcb_byte_offsets`,
  `test_rv_zcb_load_store_ratified`, `test_rv_zcb_mul_unary_ratified`,
  `test_rv_clocks_selected_sys_rp2350`.
- **Interrupts**: NVIC models with correct IRQ numbering per chip
  (e.g. IO-BANK0 on IRQ21 for RP2350 vs 13 for RP2040).

## PIO

- Both PIO blocks with full instruction execution (SM0–3 each), pin
  direction/value/funcmux, IRQ flag/tx/rx FIFOs (`pio.c`).
- RP2350 PIO deltas modelled: per-block GPIOBASE pin windows (all pin
  paths), MOV PINDIRS + PUT/GET encodings, MOV STATUS (incl. v1 IRQ-flag
  mode), WAIT JMPPIN source, NEXTPREV block control, relocated IRQ
  registers, PIO2 enable gating, joined TX/RX FIFOs (8-deep when joined,
  4-deep otherwise), FDEBUG stall/over/under flags, EXEC/SM_INSTR
  next-cycle latch semantics, unconditional JMP X--/Y-- decrement, and
  datasheet SM_RESTART (PC/X/Y/OSR/FIFOs preserved).
  `INPUT_SYNC_BYPASS` models the 2-flop synchronizer (per-GPIO bypass
  bits; pipeline advances per SM execution cycle — silicon flops are
  sysclk-clocked, so clkdiv>1 lag differs in phase detail).
  INLINE_OUT_EN × OUT_STICKY deassert is modelled. Pin priority is
  highest-SM-wins per block (sequential stepping reproduces it);
  cross-block FUNCSEL pad mux is not gated (shared-latch model).
  ACCESSCTRL PIO pin gating is installed: an NS-accessible PIO
  (endpoint NSP=1) may only observe/drive GPIO_NSMASK-marked pins
  (datasheet 11.1.1); secure-only endpoints (the reset state) place
  no limit.
- The simulator runner pumps PIO state machines that drive WS2812-style
  single-wire protocols via the RX-FIFO mirror (NeoPixel cells pass;
  in-engine WS2812 program cell streams 6 pixels through the joined
  FIFO with autopull-24).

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
  `TRIGGER` is set. RP2350 sequencing pinned by
  `test_watchdog_trigger_readback_rp2350` (datasheet §12.9: TIME is in
  µs on the TICKS-block 1 MHz tick, §8.5; TRIGGER latches readable at
  expiry before the runner consumes the reboot). Note the
  c64-pico2-w reboot loop initially blamed here was not a watchdog
  fault: its flash-0x10000BD2 poll is PLL_USB `CS.LOCK` (0x40058000 on
  RP2350), stuck by a Thumb-2 negative-literal `LDR.W` misdecode in
  `thumb32.c` (now fixed, `test_thumb2_ldr_literal_negative`); the
  firmware's legitimate ~8 s early watchdog then expired into the
  loop on schedule. It still needs `-clock 150` — its hardcoded
  150 MHz-calibrated delays inflate ~150× in guest time under the
  default 1 cycle/µs fast-forward model.

## ADC

- 4-channel SAR + temperature sensor (`adc.c`); the runner injects GP26–28
  levels per tick (`_picoemu_adc_set`). GP29 is the internal temp channel.
  On QFN-80 (B) variants ADC4–7 (GP40–43) are additionally modelled
  (9-channel store, temp on ADC8); on QFN-60 (A) variants channel 4 is
  the temp sensor and channels 5–7 read 0. Frontend injection via
  `_picoemu_adc_set(ch, raw)` covers all channels.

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
- **CircuitPython boots to a working USB-CDC REPL** on Raspberry Pi
  Pico (RP2040) and Pico 2 (RP2350/M33) — verified with the real
  Adafruit CircuitPython 9.2.9 UF2s (`test-firmware/scripts/
  circuitpy_repl_test.py`: banner, `1+1 → 2`, marker print; internal
  littlefs mounts via ROM flash functions). Two emulator bugs were
  fixed for TinyUSB composite enumeration: phantom OUT completions on
  HID/audio endpoints (a real host NAKs empty OUT tokens) and CDC
  setup requests being skipped on composite devices. **MSC host
  initiation is implemented** (`-usb-msc-host <img>` reads the guest
  volume into a host image, `-usb-msc-host-write <img>` writes it
  back): verified against real CircuitPython — host-written files
  appear in the REPL (`open('hello.txt').read()`), and replacing
  `code.py` host-side triggers CircuitPython's autoreload
  ("Code stopped by auto-reload" → new code runs). The guest-host
  personality (`-usb-msc`) is a separate mode and unchanged.
- USB **host** emulation (same controller, host role): descriptor-driven
  endpoint registry with generic interface-class pumps — CDC stdio,
  HID boot keyboard, MSC Bulk-Only Transport against a host file
  (`-usb-msc`), and a vendor loopback — selected/proven via
  `-usb-keys` / `-usb-msc`. The reverse personality (emulator as BOT
  host initiating transfers to a guest MSC device) is implemented via
  `-usb-msc-host` / `-usb-msc-host-write`. RV32: register/DPRAM routing
  complete with CLINT IRQ bridging; MicroPython RPI_PICO2-RISCV v1.29.0
  enumerates and boots to a USB-CDC REPL under `-arch rv32`, via
  Xh3irq `meinext.update`/`meicontext` preemption and SDK handler-chain
  Zcmp push/popret. The host pump ACK-consumes guest-as-device
  interrupt-IN (HID) reports so device report-complete callbacks fire,
  instead of overwriting/NAK-ing them. **Guest-as-host virtual boot
  keyboard** (`-usb-keys`): when the guest firmware is itself a TinyUSB
  host (PicoPeanutGB, pico-infonesPlus), the emulator presents a
  full-speed boot-HID keyboard on the guest's bus — attach IRQ
  (HOST_CONN_DIS + SPEED=FS), EP0 enumeration answered in the EPX
  buffer idiom (data staged at host `epx_data` DPRAM+0x180, RX
  completion FULL=1 / TX completion FULL=0), and EP1 interrupt-IN
  reports delivered paced to the endpoint interval via the async
  interrupt-endpoint slots. Verified live: PicoPeanutGB enumerates
  (GET_DESCRIPTOR → SET_ADDRESS → SET_CONFIGURATION → HID
  SET_IDLE/SET_PROTOCOL → report descriptor), mounts the keyboard
  (VID 1209/PID 0001, protocol Keyboard), and scripted keys drive the
  menu (`z` = A button; Enter is unmapped by this guest). Two
  underlying model bugs surfaced on the way: RP2350 DMA global
  registers (MULTI_CHAN_TRIGGER 0x450 etc.) were decoded at RP2040
  offsets so HSTX ping-pong DMA never triggered, and DREQ-paced
  DMA chain hops must defer to the guest IRQ handler's reprogramming
  window instead of completing synchronously inside the trigger.
- **CoreMark-RP2350-RISCV USB enumeration fixed** (was: stall at
  GET_CONFIG_DATA `enum=8 ctrl=2`, packet 2 never re-armed — *not* an
  RV USB routing/IRQ/cadence bug; `rv_membus.c` USB DPRAM/REG routing,
  the CLINT IRQ bridge and the per-instruction `usb_step()` cadence
  were all verified correct). Root cause was a ratified-Zcb decode bug
  in the RV core: C.SB/C.LBU byte offset is `bits[6:5]` (uimm[1:0] =
  bit6 + 2*bit5, range 0..3); we decoded bit6 alone (offsets 2->0,
  3->1) at all three decode sites (slow path + icache classifier in
  `rv_icache.h` + `rv_run_block` fast path). TinyUSB's EP0 prep store
  `sb a2,3(a0)` (DATA_PID byte3 toggle) landed on byte1 (the is_rx
  flag), so the EP0 sync memcpy'd DPRAM over SRAM including the tusb
  spinlock word and the hart deadlocked in `spin_lock_blocking`
  (AMOOR loop at SRAM 0x20000E44; lock word at 0x20003A1C stuck at
  0x00008101). The base for this work (e82e101) also predates the
  Campaign A ratified-Zcb fixes (C.LHU funct3=100, C.MUL bits[6:5]=10,
  icache imm for C.LBU/LHU/LH/SB/SH), applied here identically.
  Regression: `test_rv_zcb_byte_offsets` (slow + icache-class + fast
  paths; suite 921/921 on this base). Live (bounded 120 s,
  `-arch rv32 -stdin`): enumeration completes (post-fix trace:
  GET_CONFIG_DATA wLength=84, packet1 LEN=64 picked up, packet2
  re-armed LEN=20, ctrl->WAIT_STATUS_OUT), CoreMark banner prints and
  Run 1 of 3 executes (2.0B instructions in 120 s; full 3-run report
  needs a longer bound than the interpreter's ~17 MIPS here).
  `docs/FIRMWARE_COVERAGE.md` does not exist on this base — its
  CoreMark RP2350 RISC-V row (main tree, line 317) should flip to
  RUNS-PASS (banner + Run 1 in progress under `-stdin -timeout 120`;
  no more `still waiting` lines) when this merges.

## Wireless (CYW43) status

- The CYW43 model (`cyw43.c`, SPI to the PSoC) is in the engine; the
  runner enables it for Pico W boards and relays traffic to the unified
  gateway (`netLink`, `pico-runner.ts`). With a gateway room configured,
  static-IP STA joins and TCP echo pass (`pico-wifi-lan.spec.js`).
- CYW43 chip GPIOs: the `gpioout` iovar (mask/value) drives WL_GPIO0–2
  — WL_GPIO0 is the Pico W / Pico 2 W onboard LED; output state is
  exposed to the runner (`_picoemu_cyw43_gpio_out`), and chip inputs
  (e.g. WL_GPIO1 VBUS-style sense) can be injected by the frontend.
- **Classic Bluetooth (BR/EDR)** is implemented on the same model:
  dual-mode feature advertisement, Inquiry/Extended Inquiry from a
  fake-peer registry, connection/authentication with **spec BR
  cryptography**: SAFER+ Hash/E1/E21/E22/E3 legacy PIN (all 30 Part G
  vectors), BR-SSP f1/g/f2/f3 over P-256 ECDH + HMAC-SHA-256 with
  all four association models (Just-Works, Numeric Comparison,
  Passkey Entry 20-round commitment, OOB) at spec event shapes
  (IO Capability Request 0x31, User Confirmation 0x33), and E0
  encryption for ACL **and** SCO/eSCO (Kc via E3 at the negotiated
  key size 1–16 per §4.1, session key via GF(2) Table 4.4,
  per-packet keystream counters — verified over the Part G E0
  traces, ciphered RFCOMM/SCO loopback tested end-to-end;
  Refresh_Encryption_Key + Switch_Role implemented). LMP secrets
  are generated fresh per reset (a deterministic mode exists for
  exact-key test assertions). With Secure Connections host support
  (HCI 0x0C7A) enabled on both sides, encryption switches to
  AES-CCM (Part H §9: f2 link key, h3/h4/h5 session derivation;
  ACL with MIC, eSCO clock-nonce, plain SCO rejected under CCM),
  link-key types follow the association model (JW unauthenticated,
  NC/PE/OOB authenticated, P-256 0x07/0x08 under SC), and Passkey
  Entry emits Keypress_Notification sequences. Model limits: in
  internal-responder mode the HCI stream itself carries the
  ciphered representation (E0 or AES-CCM; a real controller ciphers
  only on air; external-controller forwarding stays plaintext at
  HCI), CCM AAD uses a fixed model baseband header, the eSCO nonce
  clock is a packet counter (no wall clock, no §9.5 refresh), and
  stored-link-key reconnects use E0, L2CAP
  signaling with MTU negotiation, SDP records for SPP/HID/A2DP with
  continuation, RFCOMM SPP (TS 07.10 framing, virtual-serial loopback
  and room relay on ethertype 0x88B7), A2DP signaling with SBC media
  decoded to interleaved s16 PCM (spec frame parse/CRC, joint-stereo
  uncoupling, SNR+ loudness bit allocation, synthesis filterbank —
  sample-exact against an independent Python reference and FFmpeg
  oracles; negotiation-mismatched/mSBC frames dropped with counters;
  the raw SBC ring is retained alongside). Decoder state is per-link
  (simultaneous streams independent), frames split across AVDTP
  packets reassemble, AVDTP RECONFIGURE updates the negotiated
  config, and forward sequence gaps get one attenuated-repeat PLC
  frame (A2DP prescribes no concealment algorithm; the RTP-SBC draft
  recommends one), and minimal HIDP handshake/report forwarding.
  SCO/eSCO is implemented: Add/Accept/Setup Synchronous
  Connection with the HV/EV packet-type negotiation table, Sync
  Connection Complete/Changed events, and a synchronous PCM data
  path (H2B type 0x03 into a drainable ring; codec bytes passthrough,
  no decode). BR link power modes are implemented: sniff (with
  subrating), hold, and park with Mode Change/Max Slots Change
  events; while a link is low-power, ACL traffic is batch-queued and
  flushed at sniff anchors/hold expiry/park beacons on a virtual
  slot clock. External-controller forwarding (HCI socket/JS H4)
  carries classic traffic verbatim when enabled. L2CAP ERTM is
  implemented when the peer offers it (RFC option negotiation,
  SAR segmentation/reassembly to MPS, go-back-N + SREJ retransmission
  on poll-tick timers, RR/RNR flow control, MaxTransmit disconnect;
  basic-mode channels byte-identical to before). All L2CAP channel
  modes are implemented: Retransmission (mode 1, FCS mandatory),
  Flow Control (mode 2), ERTM (mode 3), Streaming (mode 4), with
  FCS compute/verify when negotiated (§3.3.5, corrupt FCS dropped;
  the classic ACL framing now uses the spec PDU Length convention —
  octets after the CID field only, §3.3.1, matching the §3.3.5
  worked examples and the LE path — so the FCS covers the Basic
  header exactly as a real controller transmits it; the E0/CCM
  cipher test vectors were regenerated for the corrected length
  octet, CCM ones by an independent Python replica validated
  byte-exact against the previous vectors)
  and Extended Window Size (option 0x07, §5.7): ≤63 keeps the
  Enhanced Control Field byte-identical; ERTM 64..0x3FFF switches
  both directions to the Extended Control Field (§3.3.2, 14-bit
  TxSeq/ReqSeq) with the option value as the send window (echoed in
  the positive Configure Response; in-flight retention is a
  1024-frame ring per channel — 528 B/frame, measured cyw43.o BSS
  delta 5,681,088 B for 128→1024 across the 8 link channels plus
  the 4-channel SBC-feed scratch link, ~5.4 MiB in a 256 MiB-max
  WASM module, in place of the full 0x3FFF which would cost
  ~8.6 MiB per channel; windows above 1024 keep the excess pending
  with 14-bit arithmetic still exact — a window=200/160-in-flight
  case is covered by test_btlink2_extwin_bigwindow_inflight);
  >0x3FFF, modes 1/2 >63 and
  Streaming nonzero are rejected result=1 with the option repeated,
  Streaming ExtWin=0 enables the Extended field. The synchronous-
  setup family (legacy 0x0428/0x0429 and Enhanced Setup/Accept
  Synchronous Connection 0x043D/0x043E, BT5 coding formats) acks
  HCI_Command_Status per §7.1.26/27/45/46 (completion rides the
  Synchronous Connection Complete/Changed events), creates/modifies
  eSCO links with Air_Mode reporting, and SCO data relays between
  instances (op 0xC3 on 0x88B7). Mode-1 idle MonitorTimer RR
  S-frames (§8.4.1/§8.4.4) are generated while no I-frames are
  outstanding. The §5.4 mode-precedence dance is implemented for
  the ranked modes (state 1: Basic > Enhanced Retransmission >
  Streaming; §5.4 ranks no order for the directional legacy modes
  1/2, which keep their per-direction handling — including the
  mode-1 idle monitor above, which the dance never gates):
  part-2 negative Configure Responses proposing our desired mode
  (explicit mode-0 RFC option for Basic), part-1 second Configure
  Requests adopting the guest's proposed mode, OPEN→CONFIG
  reconfiguration gating (channel data suspended until the dance
  completes), and disconnects on a wrong second Request, on a
  negative Response during part 2, and on a Request/Response mode
  mismatch; ExtWin negotiation composes with the dance (an
  accepted guest-direction ExtWin >63 / Streaming ExtWin=0 still
  selects the Extended Control Field, and a mode-0 second Request
  clears it). The §6.1.5 outgoing-SDU completion precondition is
  modelled where observable: a Configure Request received while
  OPEN is deferred (channel stays OPEN, data keeps flowing, no
  Response sent) while our TX window holds unacked/pending
  I-frames, and reprocessed verbatim once the window drains
  (test_btlink2_open_cfg_outgoing_gate). The §6.2.1 RTX timer is
  modelled for our Configure Requests: init 500 ticks (5 s at the
  model's 10 ms poll tick, inside the spec's 1..60 s initial
  bound), verbatim retransmission (same identifier) with the
  interval at least doubled, at most 3 retransmissions, and
  Disconnect Request + channel close no later than 60 s total
  (test_btlink2_rtx_cfgreq_retransmit_terminate); any Configure
  Response disarms it. Sniff anchors are computed from a per-link
  master CLK (Vol 2 Part B 1.1/2.2.4/8.7: 28-bit clock, CLK27-1 at
  slot granularity, Dsniff even, init-1/2 selection by CLK27):
  Central links use the native clock (offset 0), Peripheral links
  take the peer's inquiry clock_offset (HCI bits[16:2], 1 LSB = 2
  slots) at allocation and refresh it live on later clock-offset
  updates for that peer (a sniffing link re-anchors on the
  corrected CLK), and anchor processing re-anchors across the
  2^27 day wrap so the CLK residue survives it
  (test_bt54_clk_offset_update_and_day_wrap). The FHS-reception-slot
  derivation is now carried for links created from a scripted FHS
  reception (`bt_classic_test_fhs_reception`, test hook): the
  Central's CLK27-1 at the reception slot is the FHS CLK27-2 field
  (sender native CLK[27:2] sampled at access-code transmission,
  Vol 2 Part B 6.5.1.4) shifted left by 1 (CLK1=0: the Central
  transmits in even slots only), and peripheral_clock_offset is
  that minus our native CLK27-1 at the reception slot (mod 2^27,
  2.2.4); the registry clock_offset stands in only as the fallback
  for synthetic links created without an FHS reception
  (test_bt54_fhs_offset_and_drift). Per-link drift is modelled as
  a residue correction on the shared slot clock (test hook
  `bt_classic_test_set_peer_clock_drift_ppm`; this packet model
  has no clock-manipulation wire source, so the ppm comes from the
  hook/registry snapshot): each link's effective CLK adds
  (slot - epoch) * ppm / 1e6 to its base offset, and a drifted
  Peripheral's sniff anchors are placed by residue search on the
  drifted clock (slot spacing shortened/lengthened by the rate
  error, Dsniff preserved in CLK space), while the global virtual
  slot clock stays shared. Remaining limit: negotiated windows
  above the 1024-frame ring leave the excess pending (above).
- BLE: full in-engine stack over the CYW43 bus — GATT responder
  (loopback + room), legacy + Secure Connections (P-256 ECDH, f4/f5/f6)
  + OOB SMP pairing with file-backed bonding (`-bond-file`), and HCI
  forwarding to external controllers (RootCanal/Bumble/physical/VHCI/
  Zephyr verified). The runner's HCI uplink is opt-in (board attr
  `ble: hci`). No gateway ⇒ no RF peer — cells must not be marked
  passed on association alone.

## Ethernet boards (W5500 / W6300 / ENC28J60)

Three wired-Ethernet personalities share the vnet/gateway path
(MACRAW socket 0 = L2 hub to the unified gateway; offload sockets =
guest TCP/IP in chip hardware, bridged to either the gateway room
or real host sockets):

| Board | Flag | Chip | Bus (CS/RST/INT) | Modes |
|---|---|---|---|---|
| Pico-Eth | `-board pico-eth` | W5500 | SPI0 17/20/21 | MACRAW + offload TCP/UDP/IPRAW (v4) |
| Pico-Eth2 | `-board pico-eth2` | W5500 | SPI0 17/20/21 | same, RP2350 |
| W6300-EVB-Pico | `-board pico-w6300` | W6300 | QSPI-single 16/22/15 | MACRAW + dual-stack v4/v6 offload |
| W6300-EVB-Pico2 | `-board pico-w6300-2` | W6300 | QSPI-single 16/22/15 | same, RP2350 (PIO+DMA QSPI bridged) |
| Pico-Enc | `-board pico-enc` | ENC28J60 | SPI 17/—/— | MACRAW only (guest lwIP) |

Proof surface: in-tree `eth_dhcp`/`eth_http` (+6300 variants) guests
on all three cores (DORA + HTTP), Arduino `Wiznet5500lwIP` /
`W6300lwIP` live DORA + TCP echo through the gateway room, native
suite W5500/W6300/ENC28J60 register+socket tests. Live host-socket
modes: `-net-live` (W5500), `-net-live6300` (W6300).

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

## QSPI devices (flash JEDEC + PSRAM XIP)

- **QMI direct-mode protocol** (`qspidev.c`, shared by the ARM membus
  QMI window at 0x400D0000 and the RV32 peripheral layer): full-duplex
  byte clocking with per-chip-select command state machines. NOR flash
  answers JEDEC ID (0x9F: Winbond EF/40/capacity-by-flash-size), status
  registers (0x05/0x35/0x15), a minimal SFDP header (0x5A, NPH=0 →
  SDK defaults), release-ID (0xAB), quad-enable/reset, plus direct
  read (0x03/0x0B), page program (0x02) and sector/block/chip erase
  against the flash buffer. Flash size is auto-detected from the
  loaded image extent (512 KiB–16 MiB, power-of-two) so the capacity
  byte matches board configs (2 MB Pico/W, 4 MB Pico 2, …).
- **PSRAM XIP window**: boards wiring a QSPI PSRAM on CS1 (e.g.
  APS6404L) get a RAM backing store at **0x11000000** (XIP_BASE + the
  16 MiB flash aperture, as the SDK computes it), enabled with
  `-psram <MB>` (native) or `_picoemu_psram_set_size(MB)` (WASM).
  Writes are gated by XIP_CTRL.WRITABLE_M1 (0x400C8000 on RP2350,
  shared model on both paths); reads beyond the configured size
  return 0. All access widths (32/16/8-bit) go through the window —
  subword STRB/STRH/LDRB/LDRH included (previously dropped/unmapped,
  which deadlocked pico-lutionX: its TLSF dx_heap Header fields in
  PSRAM are byte-stored, read back 0xFF, and dx_free recursed into a
  RefBlock walk that overwrote the malloc spinlock ticket; regression
  test `test_psram_subword_access`). Direct-mode PSRAM identification follows the SDK
  auto-detect stream (READ_ID 0x9F → KGD 0x5D at rx[5], EID at rx[6]
  by size: 2 MiB/4 MiB/8 MiB/16 MiB encodings), and SPI-mode
  read/write (0x03/0x02) stream against the backing store. Boards
  wiring PSRAM chips to a PL022 SPI bus with GPIO chip-selects
  (e.g. pico-linux: SPI1, CS GP21/GP22, 2×8 MiB, also bitbanged-GPIO
  variants) are served by a PL022-attached device sharing the same
  backing store (`PICOEMU_PSRAM_SPI/CS1/CS2/CK/TX/RX` env);
  verified end-to-end by that firmware (PSRAM init + kernel image
  load from SD). PSRAM contents persist in save-states (`PSRM`).
  Re-verified 2026-12-14 with the ElectroBoy404NotFound/pico-linux
  v1.0.0 release UF2 (`pico_rv32ima_2PSRAM_16MB.uf2`) + partitioned
  FAT32 image carrying the 6.1.14 kernel as `Image` (command:
  `PICOEMU_SD_CS=20 picoemu pico-linux.uf2 -sdcard sd.img
  -sdcard-spi 0 -psram 16 -clock 125`; the SD CS watch pin
  defaults to GP10, this board wires GP20): PSRAM init, RAM test
  and image load pass, and the nested RV32 Linux kernel boots
  through Memory/SLUB/clint/clocksource/calibration/devtmpfs.
  It then appeared to stall before the `workingset:` line (no new
  kernel output over 250–500 s wall while both ARM cores execute
  billions of instructions; at the default `-clock 1` it stalls
  even earlier). Deep re-investigation 2026-12-15 (temporary
  nested-state tracing of the guest `MiniRV32IMAState` struct in
  outer SRAM, plus a DTB-bootargs-patched `initcall_debug loglevel=8`
  UF2) rules out the nested CLINT contract: `mtime` advances at
  the ARM-TIMER/3 rate the DTB timebase (1 MHz) expects,
  `timermatch` is programmed ~now+12–16k ticks, MTIP fires
  (mcause 0x80000007), and `mie` toggles 0x88↔0x08 as the handler
  reprograms — scaling, compare-latch and level/edge delivery are
  all intact. `initcall_debug` shows steady initcall progress
  with no hang, except initcall `0x801789c4`, which itself waits
  12,579,744 µs of nested time (12 entries × ~1 s timeouts):
  legitimate on hardware, but in the old cooperative loop virtual
  time only advances while the host executes guest instructions,
  stretching that one wait past 170 s wall. Root cause was
  throughput, not a timer deadlock: `dual_core_step()` bound and
  unbound the full core context (~80 fields plus register/VFP
  files) around *every* instruction (~6M guest instr/s), and
  pico-linux needs ~500 ARM instructions per nested instruction,
  so the nested kernel advanced only ~2k instructions per
  million dual steps. Fixed with `dual_core_step_q(quantum)`
  (`src/cpu.c`): the cooperative main loop now runs 256
  instructions per core under one bind (quantum=1 under GDB;
  break on WFI/halt/bkpt), reaching ~65M instr/s (200M in 3.1 s
  measured). Re-verified with the stock v1.0.0 UF2 + partitioned
  FAT32 SD image: boot passes `workingset: timestamp_bits=30
  max_order=12 bucket_order=0` within a bounded 300 s run
  (devtmpfs at ~60 s wall under host load) and continues into
  further initcalls past it. Regression test
  `test_dual_core_step_quantum` covers exact-quantum execution,
  the quantum=1 wrapper, and WFI breaking the quantum.

## Flash / UF2 loading

- UF2 loader bounds-checks every block (magic, payload ≤256 B page,
  256 B alignment, target inside flash with overflow-safe arithmetic);
  RP2350 Absolute pad blocks are skipped. If fewer blocks arrived than
  the header total, present blocks still load (missing regions stay
  erased) and a `truncated UF2 image` warning names the shortfall —
  a truncated pico-galagino image otherwise HardFaults fetching
  0xFFFFFFFF copied from erased flash (tests
  `test_uf2_truncated_image_erased_flash`,
  `test_undefined_ffff_faults_to_hardfault`). ELF loader checks program-header
  table and segment file ranges against the file size and validates
  destination regions before copying.
- RP2350 bootrom header models A2 silicon (datasheet Table 464): version
  byte at ROM 0x13 = 2, and the `rom_table_lookup_val` helper pointer at
  0x16 selects the implemented 32-bit lookup table (`rom_func_lookup`
  codes such as `SR`/`GS`/`FD`). SDK inline dispatch that branches on the
  version byte (==2 → 0x16, else lookup_entry at 0x18) therefore lands on
  a working helper instead of executing data-table bytes as code.

## Dual-core + SIO

- Both cores step cooperatively (native dual-core and the browser
  build); core 1 launch follows the SDK multicore flow.
- **Spinlocks** (32): a read of `SPINLOCKn` acquires — returns
  `1 << lock-number` on success, 0 when already held (by either core,
  incl. self); any write releases; `SPINLOCK_ST` bitmap reports
  ownership. One shared SIO model serves the ARM and RV32 peripheral
  paths, keyed by the executing hart/core.
- **Inter-core FIFOs**: `FIFO_WR/RD` with `FIFO_ST` VLD/RDY/WOF/ROE —
  usable depth 8 on RP2040, 4 on RP2350; the receiving core's SIO FIFO
  IRQ is core-local (OR of its VLD/WOF/ROE), never the doorbell line.
  RP2350 **doorbells** (`DOORBELL_OUT/IN_SET/CLR`, BELL IRQ 26 to the
  receiving core) and `RISCV_SOFTIRQ` on the RV32 path are modelled.
- **Interpolators** INTERP0/INTERP1: full lane datapath (per-lane
  shift — logical on RP2040, rotate on RP2350 — mask/sign windows,
  BASE adds, ADD_RAW, CROSS_INPUT/CROSS_RESULT, BLEND on INTERP0
  lane 0, CLAMP on INTERP1 lane 0, FORCE_MSB presentation, OVERF
  flags, POP writeback to both accumulators, `ACCUM_ADD` raw reads).
- **Fractional divider** (RP2040 only — RP2350 has none; its SIO
  divider window reads 0): UDIVIDEND/SDIVIDEND and
  UDIVISOR/SDIVISOR alias one operand pair, signedness from the alias
  written; 8-cycle CSR_READY busy window modelled (stale results
  while busy, halt-on-result-write, restart-on-operand-write).
  RP2350 **TMDS encoder** is implemented on the ARM path: TMDS_CTRL
  field packing (PIX_SHIFT/INTERLEAVE/L*_NBITS/L*_ROT), per-lane
  8b/10b encoding with running disparity (datasheet §3.1 algorithm;
  PEEK also advances disparity as on silicon), POP_SINGLE/DOUBLE
  colour shifting, CLEAR_BALANCE reset. FIFO/doorbell IRQs are level-triggered:
  clearing NVIC pending without acking the source re-asserts.
  BASE_1AND0 is write-only on silicon and reads 0 here.
- RV32 timers follow silicon: SIO **MTIME** (shared 64-bit counter,
  backed by the CLINT tick engine) and core-local **MTIMECMP** plus
  MTIME_CTRL are modelled at their datasheet offsets (SIO+0x1A4/
  0x1B0–0x1BF), and all 32 spinlocks are reachable on the RV
  personality (the synthetic CLINT window moved to SIO+0x1000, off
  the spinlock block). RP2350 erratum **E2 is emulated** (datasheet
  Appendix E + §3.1.4 note; pico-sdk `hardware/sync.h` workaround
  note): the spinlock write decoder keys on address bit 8, so any
  write to SIO offsets 0x180–0x1FC also releases spinlock
  (offset−0x180)/4 in the same bank, in addition to the register's
  own effect; reads never alias. Applies on both the ARM and RV
  buses in RP2350 mode; RP2040 unaffected. The **NS SIO bank is
  emulated** (datasheet §3.1.1; `SIO_NONSEC_BASE` 0xD0020000 per
  pico-sdk `hardware/regs/addressmap.h`): mailbox FIFOs, doorbells,
  spinlocks and IRQ lines (27 FIFO_NS / 28 BELL_NS) are duplicated
  per bank; SIO_BASE accesses bank by executing security state and
  Secure code reaches the NS bank via the mirror window (NS-executor
  mirror accesses are dropped). GPIO registers stay shared, filtered
  in the NS view by ACCESSCTRL GPIO_NSMASK0/1 (§3.1.3); INTERP0/1
  and TMDS attach to one bank at a time via PERI_NONSEC (wrong-bank
  access reads 0 / drops writes — the emulator's bus-error
  approximation); MTIME/MTIMECMP/MTIME_CTRL and RISCV_SOFTIRQ stay
  Secure-bank only. The RV path banks by hart privilege
  (datasheet §3.1.1: RISC-V Machine mode -> Secure SIO bank,
  RISC-V User mode -> Non-secure bank; `rv_cpu` publishes
  `cpu->privilege` to the membus per access): duplicated
  FIFO/doorbell/spinlock windows, PERI_NONSEC-attached INTERP/TMDS
  and the Secure-only MTIME/RISCV_SOFTIRQ block follow the bank,
  the `SIO_NONSEC_BASE` mirror is Machine-only (User mirror
  accesses fault-drop), and the RV ACCESSCTRL endpoint gate uses
  the §10.6.2 RISC-V mapping (Machine = SP level, User = NSU
  level, Machine on hart 1 under FORCE_CORE_NS = NSP) —
  `test_rv_user_mode_sio_banking` + the rewritten
  `test_rv_accessctrl_endpoints` pin the table. The RV
  hart-launch mailbox at SIO+0x1C0–0x1CC and ARM TMDS_CTRL at the
  same offsets now have **personality-keyed separate storages**
  (`rv_membus_state_t` vs the membus TMDS statics, with the RV
  shared-bus bridge banked by privilege (above) and never forwarding
  the mailbox range), so neither side's writes clobber the other.

## DMA

- 12 channels used on RP2040, 16 on RP2350 (upper channels unused on
  RP2040): chained transfers, pacing/DREQ sources, byte/half/word
  widths, ring wrap. RP2350 global-register offsets (TIMER0 at 0x440,
  MULTI_CHAN_TRIGGER at 0x450, …) are translated back to the internal
  RP2040 offsets in RP2350 mode so SDK `MULTI_CHAN_TRIG` writes land.
- **Sniffer** CRC32 / CRC32C / CRC16 calculation over transferred data.
- Optional timing charges (DMA/XIP) behind the cycle model; streaming
  SPI-RX DMA is byte-paced (see SD limitation note below).
- **Paced streaming beats** (`dma_service_cycles`, driven from the
  CPU timing tick): channels whose `TREQ_SEL` selects a rate-based
  DREQ — HSTX (52, RP2350) or a fractional DMA pacing timer (59–62,
  `(X/Y)·sys_clk` TREQs per the DMA_TIMERn register text) — advance
  **one beat per DREQ pulse** instead of completing synchronously
  inside the trigger write. HSTX words drain at one per `N_SHIFTS`
  HSTX cycles while `CSR.EN=1` (charged as sys cycles; the model
  tracks no separate HSTX clock domain, and the 8-deep FIFO burst
  credit is folded into that rate). Completion asserts the channel
  IRQ (unless `IRQ_QUIET` — RP2350 has no per-block `BLOCK_IRQ`
  register; the completion IRQ is the per-block IRQ) and fires
  `CHAIN_TO` at the sibling, in guest-cycle time. `TRANS_COUNT`
  follows the datasheet reload model for paced channels: writes set
  the reload value, each trigger copies reload → live counter, and
  address registers are snapshotted at arm time — so a handler that
  reprograms the just-completed channel while its sibling is still
  transferring (the murm/frank ping-pong shape) takes effect on the
  next chain trigger exactly as on silicon, even when emulator
  scheduling runs the handler late. `BUSY` reads high while a paced
  transfer is in flight; `CHAN_ABORT` and clearing `EN` disarm it.
  RP2350 `TRANS_COUNT.MODE`: NORMAL and TRIGGER_SELF (re-arm from
  reload plus chain) and ENDLESS (never completes) are modelled.
  FIFO-ready DREQ channels (PIO/SPI/UART/PWM/I2C/ADC/XIP) keep the
  synchronous model (SPI-RX already streams byte-wise). Regression
  tests: `test_dma_timer_paced_beats`,
  `test_dma_hstx_paced_chain_restart`,
  `test_dma_paced_abort_stops_beats`.

## Security blocks (RP2350) + SYSINFO/OTP

- **TRNG** (`devtools.c`): functional entropy block feeding the
  EHR registers (xorshift128+ stream in this model), routed on the ARM
  membus and on the RV32 peripheral layer.
- **SHA-256 accelerator** (`devtools.c`): register-level hash engine
  with digest readout, routed on both paths. CSR follows the
  datasheet bit map (START[0] self-clearing, WDATA_RDY[1], SUM_VLD[2],
  ERR_WDATA_NOT_RDY[4] W1C, DMA_SIZE[9:8], BSWAP[12]; reset 0x1206):
  BSWAP/DMA_SIZE writes are retained across START (plain and
  SET/CLR-alias accesses alike), SUM_VLD drops on the first WDATA
  word of a block, and WDATA accepts byte/halfword little-endian
  assembly as well as words. Verified live: ticktrace rp-asm
  `sha256_demo` (M33) hashes "abc" to completion; SDK-style
  `hw_set_bits` START and byte-stream DMA feeding are covered by
  `test_sha256_csr_datasheet_bits`.
- **SYSINFO**: chip ID / platform / ROM gitref readback on all three
  personalities (RP2040 values in RP2040 mode, RP2350 in RP2350 mode).
- **OTP**: programmable OTP data window (unprogrammed = all-ones) on
  the RP2350 paths. The RP2040 N/A is permanent, not a missing model:
  RP2040 silicon has no OTP peripheral visible to guests — no MMIO
  window (no OTP block in the RP2040 datasheet memory map) and no
  ROM API (pico-sdk `bootrom.h` exposes `otp_access` and
  `get_sys_info` only under `#if !PICO_RP2040`; the RP2040 bootrom
  function/data tables contain no OTP or sysinfo entry). RP2040
  SYSINFO CHIP_ID/PLATFORM are fixed JEDEC/platform constants, and
  the SDK board unique ID on RP2040 is read from the external NOR
  flash's own 64-bit ID — pico-sdk `pico_unique_id` states RP2040
  instances "are identical and have no persistent state" — while
  RP2350 unique IDs come from OTP. RP2040 boot configuration
  (boot2, watchdog-scratch boot, BOOTSEL) likewise lives in flash
  and watchdog scratch registers, not OTP. There is therefore no
  guest-visible OTP surface to emulate on RP2040, and no fake
  window is modelled; **TICKS** tick-counter registers for the
  timer/watchdog clock domains.
- **POWMAN · QMI · GLITCH · CORESIGHT** windows are modelled in the
  RP2350 peripheral layer (`rp2350_periph.c`) for the RV32 personality,
  with readback windows on the ARM side (`devtools.c`).
- **TrustZone (M33)**: SAU registers (CTRL with ENABLE/ALLNS, RNR,
  RBAR/RLAR incl. ATTRIDX storage) plus the RP2350 IDAU fixed NSC
  window at the top of mask ROM. Attribution is enforced on the M33
  data path and instruction fetch for Non-secure execution: Secure
  attributions fault (SFSR.AUVIOL/SFAR, escalating to HardFault — or
  NMI with AIRCR.BFHFNMINS — taken in the Secure world), NSC regions
  admit only the **SG** veneer instruction (else SFSR.INVEP), and
  **ACCESSCTRL** endpoint gating (secure-only endpoints, NSP/NSU
  privilege split) blocks Non-secure peripheral/SRAM accesses the same
  way. Secure accesses are never gated, so SAU-off firmware is
  unchanged. **CPACR is banked by world** (ED88 follows the executing
  world; 0xE002ED88 aliases the NS bank; NSACR additionally gates NS
  FPU access). The RV32 personality enforces ACCESSCTRL endpoints too
  with the §10.6.2 RISC-V privilege mapping (Machine = SP, User =
  NSU, forced-NS hart1 Machine = NSP; denied accesses read 0 /
  drop writes, no fault injection on the RV bus).
- **Secure boot** (`secureboot.c`, opt-in `-secure-boot` /
  `-otp-pubkey-hash <hex64>`, WASM `_picoemu_set_secure_boot`):
  verifies picobin HASH_DEF metadata exactly as the bootrom/picotool
  do — SHA-256 over the signed block's load-map storage regions
  (CLEAR entries contribute their size word) followed by the block's
  first `block_words_to_hash` words (TBYB flag cleared), compared
  against HASH_VALUE when present and verified as ECDSA-secp256k1
  (SIGNATURE item, X‖Y / r‖s) when present; SHA-256(public_key) must
  match the configured OTP hash when one is set, and an OTP-bound
  boot with no signed metadata is refused. Off by default, so
  unsigned images boot exactly as before. **A/B partition selection**
  is implemented in the loader: picobin PARTITION_TABLEs are parsed
  and the first partition that can boot for the selected arch
  (family/CPU/security gates, IGNORED_DURING_*_BOOT flags) supplies
  the entry point — including partitions beyond the legacy 4 KiB
  scan window (two-phase extended scan bounded by the flash buffer);
  images without a table keep the legacy block-loop result
  byte-identical. On ARM the selected partition's ENTRY_POINT/VTOR
  override the sector-0 vector table (gated on a partition actually
  being selected).
  **ROM partition-table API** (`GP` get_partition_table_info / `LP`
  load_partition_table, ARM + RV32): the bootrom resident-table
  readout parsed by following the flash block chain (first block in
  the first 4 KiB, then LAST links anywhere in flash — picotool
  appends the PARTITION_TABLE block past the image, beyond the
  loader's 4 KiB window), returning flags-echo / PT_INFO
  (count|has_pt, unpartitioned word twice) / per-partition
  location+flags, id, extra family ids (no count word) and name, with
  BUFFER_TOO_SMALL / NOT_FOUND (single index) / NO_DATA (no picobin
  block in flash until LP) errors and LP's 3264-byte workarea check
  (`picobin_get_partition_table_info`, `src/rom.c` + `rv_bootrom.c`
  intercepts). Verified live against pico-examples `partition_info`
  (RP2350): prints the embedded table (unpartitioned S(rw) NSBOOT(rw)
  NS(rw) absolute; Firmware 0x0-0x80000 id 1 with 0x12345678 extra
  family, Data, Read only Data) instead of the previous
  NULL-lookup garbage ("the partition table is empty", rp2040
  family). Tests: `test_rom_rp2350_get_partition_table_info`,
  `test_rv_rom_get_partition_table_info`. Not modelled: the resident
  hash-change check (GP re-parses flash at call time), the `PT` data
  pointer, and A/B `PA` pick_ab / `GB` get_b_partition (the encrypted
  A/B bootloader example remains BLOCKED on those plus its signed
  image set; `uart_boot` still waits on its second-chip UART knock
  handshake, which precedes its GP call).
- **Coprocessors**: per-core banked **CPACR/NSACR** (there is no
  ACCESSCTRL assignment mechanism on RP2350 — each M33 core's CPACR
  RMW is the whole story, as the bootrom/SDK program it); reset state
  is the post-boot state guests observe (CP0/CP4/CP5/CP7/CP10/CP11
  enabled). Executing an instruction for a coprocessor whose field is
  zero raises UFSR.NOCP, escalating per USGFAULTENA.
  - **DCP (CP4/CP5)**: canned-sequence double ops via the DCP
    engine — per-opcode float results (RDFA–RDFQ), peek/poke reads,
    RXVD NZCV classification, FTZ denormal flush in/out, NaN payload
    propagation, PEFD classification synthesis from operand classes,
    and bit-exact WXMS/WXMO tail reconstruction (SDK `fma_softfp`
    canned sequence verified over 77 oracle vectors). Instance
    selection follows the datasheet (§3.6.2): CP4 maps to the
    executing security state's instance, CP5 is the Non-secure
    instance accessible only from Secure code (CP5-from-NS raises
    NOCP; NS execution additionally requires NSACR+CPACR_NS bits).
    Absent coprocessors (CP1/2/3/6/8/9/12–15) raise
    NOCP; LDC2/STC2 raise UNDEFINSTR (present+enabled) or NOCP, and
    non-2 LDC/STC (the EC/ED space) fault the same way. Coprocessor
    world selection follows the TZ model's `is_nonsecure()` — i.e.
    it honours ACCESSCTRL FORCE_CORE_NS on core 1.
  - **GPIO coprocessor (GPIOC, CP0)**: complete decode — MCRR
    mask/bit-put/indexed forms and MCR/MRC/MRRC reads for OUT/OE/IN
    route through the SIO GPIO paths (edge recording, IN mirror), so
    SDK `gpio_put`/Arduino fast paths execute as coprocessor insns.
  - **RCP (CP7, redundancy coprocessor)**: full model — salt seeding
    (either-core target, double-init faults), canary get/check,
    `bvalid/btrue/.../iequal`, `count_set/check`, datasheet PRNG
    `random_byte`, `rcp_panic`, with cross-core fault latching that
    stalls the faulting instruction and pends NMI on both cores;
    delayed (non-*2) forms sample the PRNG delay (0–127 cycles added).
    **Non-secure semantics** (§3.6.3.2): NS RCP shares the single
    instance but reads are masked to zero, data-dependent faults are
    suppressed to no-ops (NS cannot trigger RCP faults at will), no
    delay is sampled and the PRNG does not advance, and invalid
    encodings report UNDEFINSTR instead of RCP faults. Documented
    assumptions: parity rule taken as odd popcount (all 20 valid
    datasheet encodings), canary formula from datasheet snippet.
    Delay abandonment by interrupts is modelled per §3.6.3.6
    (per-core countdown on the shared cycle clock: an instruction
    issued whilst an abandoned countdown still runs — handler or
    re-presented insn — waits out the remainder with no new
    sample/PRNG advance; after expiry the next delayed form
    resamples; `*2` forms bypass. Residual: effects apply
    atomically at execution, so a handler cannot observe pre-delay
    architectural state mid-countdown). RV32 cores have no
    M33 coprocessor access on silicon and none is modelled.

## HSTX (RP2350)

- Functional serializer model (`devtools.c`): CSR/BIT0–7/EXPAND control
  registers with the silicon reset value, transmitted bytes observable
  via the TX ring (`hstx_pop_tx()`) for TMDS-style guests.

## Emulator tooling (not silicon)

- **Save-states**: `-save-state <path>` writes machine state at exit,
  `-load-state <path>` restores it after firmware load (~550 KiB).
  PSRAM contents persist in a `PSRM` chunk (with the WRITABLE_M1 gate
  and flash-size state): loading auto-configures PSRAM to the saved
  size, truncates if configured smaller, and zero-fills legacy saves
  that predate the chunk.
- **Bus-fault tracing**: opt-in `-busfaults` logs faulting accesses.
- **GDB remote** stub (`gdb.c`) for native debugging sessions;
  **semihosting** support for bare-metal guests.
- **GDB monitor harness** (m33mu-style, `qRcmd`): `monitor vtime`
  (guest cycles + Hz; monotonic across resets), `monitor run-for
  <us|off>` (next continue stops with S05 at the virtual-time
  deadline; checked in `gdb_should_stop` on both ARM and RV loops),
  `monitor power-cycle` (RAM — main SRAM, the RP2350 520 KiB window
  and the XIP-SRAM cache-as-RAM — cleared, flash kept, watchdog
  scratch cleared unlike a watchdog reboot, cores reset through
  the bootrom re-entry stage), and `monitor flash info|ops [reset]|
  cut <N>|cut erase <addr>|cut off|cut status|trace <file|off>`.
  Flash ops are counted once per guest operation at the two layers
  that mutate `cpu.flash` in this model: the ROM
  `flash_range_erase/program` intercepts and QSPI-direct
  erase/program; an armed cut aborts the target op untouched,
  records it for `cut status`, and latches the device powered off
  (powered-off dwell: run loops stay stopped, continue re-stops,
  further flash ops are suppressed) until an explicit
  `monitor power-cycle`. Live RSP cells verified: scratch RAM
  zeroed by power-cycle, PC/SP back at the vector entry, run-for
  stops at the exact deadline cycle, and a ROM-erase guest cut
  firing live with dwell/re-stop/power-cycle/resume.
- **Bootrom re-entry stage** (`bootrom_stage_reentry` in `main.c`):
  watchdog reboots, power-cycles and flash-cut restarts funnel
  through one staged sequence — QSPI flash-size detect (JEDEC
  capacity with the RP2350 4 MiB floor) → picobin scan / LOAD_MAP /
  partition-or-RAM-image entry — with `[BOOTROM] stage=` logging.
  The initial-boot path is unchanged.
- **`--expect-bkpt <imm>`** (alias `--expect-bkpt`, strict 0..255):
  the first guest `BKPT #imm` prints `[expect-bkpt] PASS`, stops the
  run loops through their normal exit path (sticky hit in
  `cpu_step`) and exits 0; ending without it is exit 2 (overriding
  timeout/-expect/semihost codes). BKPT is JIT-terminal via the
  interpreter dispatch, so the JIT stays enabled. Test API:
  `emulator_expect_bkpt[_set/_matched]` (`harness.c`).
- **`--capstone [stride]` / `--capstone-every <n>` /
  `--capstone-verbose`**: sample executed instructions on the
  interpreter path (JIT bypassed while enabled) and cross-check
  against libcapstone — decoded length for every sampled
  instruction, plus mnemonic on the Thumb families classified in
  `capstone_our_mnemonic()` (first 20 mismatches logged; exit
  prints `checked/len_mismatch/mnem_mismatch/skipped` counters).
  Auto-detected at configure time (headers + library, including a
  versioned runtime `.so.5` without a `-dev` symlink and headers
  bundled with the python capstone wheel; nothing vendored). Where
  neither is found the flag prints "not compiled in" and disables
  itself. Verified compiled-in on the build host (wheel headers +
  `/lib64/libcapstone.so.5`): live run over a branch-loop guest
  reports 20001 checks, 0 length/mnemonic mismatches.
- **TUI debugger** (`--tui`, `tui.c`, native ncurses, ARM and
  RV32 cooperative modes): register/PC-window/memory panes,
  breakpoint list shared with the GDB stub, Secure/Non-secure +
  PRIMASK status on ARM and privilege (M/U) + mtvec/mepc/mcause/
  mstatus on RV32; keys `c` continue (stops on breakpoint), `s`
  step, `b` toggle breakpoint at PC, `m` memory address, `t`
  switch core/hart, `r` reset core/hart, `q` quit. The RV32
  backend steps via `rv_run_block(1)` + `rv_rom_intercept` with
  the main RV loop's per-instruction peripheral tick subset
  (CLINT/UART/PIO/USB/TIMER bridge, hart1 launch check), reads
  guest memory through the RV bus, and resets a hart to the
  entry PC/SP captured at registration. With `-dwarf <elf>`
  (32-bit little-endian ELF — ARM and RV32 ELFs alike, e_machine
  is not inspected; DWARF v2-v5 `.debug_line` parser in
  `dwarf_src.c`) a source pane shows the file:line for the viewed
  PC plus ±2 lines of host source context (needs a ≥30-row
  terminal); verified against gcc DWARF4/DWARF5 fixtures,
  synthetic ARM and RV32 (EM_RISCV) in-suite ELFs, and a
  pty-driven live RV32 cell (hand-linked RV32 ELF: pane shows
  hart/privilege, stepping advances PC and source line, clean
  quit). Threaded (corepool) runs remain gated: the workers
  execute guest cores under `emu_lock` quanta with no
  pause/step handshake in the corepool API, so TUI
  sampling/stepping would race them. Also gated off in the WASM
  build.
- **Secure-element SDDs** (`-sdd`, `sdd_secelem.c`): TPM 2.0 over
  SPI (`tpm`: Startup/Shutdown/SelfTest/GetRandom/PCR_Read
  (multi-bank, selection echo, update counter)/PCR_Extend over
  real SHA-1+SHA-256 PCR banks 0..23 (extend chains verified
  against the SHA-256 oracle), GetCapability including
  TPM_CAP_PCRS, over the Part-1 SPI request/WAIT/size framing;
  ECC P-256 key objects (CreatePrimary/Create/Load/LoadExternal/
  ReadPublic/Sign/VerifySignature/ECDH_KeyGen/ECDH_ZGen/HMAC/
  EncryptDecrypt-XOR/CertifyCreation/Duplicate/Import/
  FlushContext) over silicon-format protection (TPM 2.0 Library
  Part 1): hierarchy seeds are KDFa(STORAGE/ENDORSEMENT) from the
  device proof, primary keypairs derive from a KDFa stream
  ("Primary Object Creation", the DRBG choice real TPMs make),
  private blobs are the real outer wrap (integrity HMAC || IV ||
  AES-CFB marshalled TPMT_SENSITIVE, KDFa STORAGE/INTEGRITY keys
  from the parent seedValue), and Duplicate/Import use the real
  inner integrity+encryption wrap with no-IV outer wrap under the
  CryptSecretEncrypt ECDH seed (KDFe "DUPLICATE") — duplicate to a
  second primary, import, then sign+verify under the original
  handle asserted in-suite,
  ATECC608A over I2C (`atecc608`: INFO, RANDOM, zone READ/WRITE
  with the datasheet param1 zone encoding, real SHA-256, and real
  P-256 GenKey (modes 0/1/2)/Sign/Verify/ECDH/PrivWrite plus
  AES-128 slot command (0x51) over 16 slots selected by wire
  KeyId; datasheet config-zone personalization is modelled with
  real offsets (serial/revision, SlotConfig bytes 20-51,
  KeyConfig 96-127, lock bytes 86/87, SlotLocked bits 88-89) and
  enforced: KeyConfig/SlotConfig writes take effect (slot type,
  GEN_KEY/EXT_SIG/ECDH/PRIV_WRITE rights, WRITE_CONFIG, secret
  and private-key read masking), LOCK blows the fuse bytes and
  clears lockable slots' SlotLocked bits, factory bytes [0,16)
  reject writes, OTP zone is AND-write fuse storage, data zone
  is 1208 bytes with per-slot regions — ECDSA roundtrips, slot
  isolation, ECDH-vs-generator, personalization and FIPS-197 AES
  vectors in-suite), STSAFE-A120 over I2C (`stsafe`: STSELib
  wire framing `[status][lenBE16][payload][CRC-16/X-25]` with
  ECHO/RESET/RANDOM, READ/UPDATE data zones, PUT_ATTRIBUTE +
  QUERY host-key provisioning (V1 tag 0x17 and extended V2
  plaintext), C-MAC/R-MAC host-session authentication (AES-CMAC
  truncated to 4B over the counter subject block, counters
  persist in the QUERY slot response) and per-command AES-CBC
  encryption via perso flags, plus GENERATE_KEY (0x11)/
  GENERATE_SIGNATURE (0x16)/VERIFY_SIGNATURE (0x17)/
  ESTABLISH_KEY (0x18) with real P-256 over five slots +
  ephemeral 0xFF and SPL05-style slot rights (slot0 sign-only,
  slots1-4 generate-once, ephemeral establish-only) — encrypted
  sign + R-MAC verify flow asserted in-suite), plus GENERATE_MAC/
  VERIFY_MAC (STSELib distinguishers 0x03/0x02, slot mode selects
  CMAC vs HMAC-SHA256; HMAC oracle-vector in-suite),
  WRAP/UNWRAP_LOCAL_ENVELOPE, INCREMENT/DECREMENT counters,
  VERIFY_PASSWORD/DELETE, ENCRYPT/DECRYPT dispatch by symmetric
  slot mode (ECB/CCM/GCM, oracle-vector verified), QUERY tables
  (private/symmetric key, data-partition config, product data,
  lifecycle, I2C params, provisioning control, generic public
  key), and the extended command set: START/PROCESS/FINISH_HASH
  streaming (SHA-1/256/384/512 + SHA-224 + SHA3-256/384/512 per the
  STSELib hash-algorithm table, "abc"/empty oracle vectors in-suite),
  DERIVE_KEYS (HKDF-SHA256 extract/expand, RFC 5869 TC1 OKM
  in-suite), streaming CCM/GCM START/PROCESS/FINISH sessions with
  byte-stream CTR carry across chunks, volatile-KEK sessions with
  wrapped host/symmetric-key provisioning, WRITE_PUBLIC_KEY +
  GENERATE_CHALLENGE/VERIFY_ENTITY_SIGNATURE,
  GENERATE_ECDHE/ESTABLISH_SYMMETRIC_KEYS+CONFIRM,
  ESTABLISH_HOST_KEY_V2 and DECOMPRESS_PUBLIC_KEY (P-256 sqrt
  mod p), plus DERIVE_LORA_KEY and UNWRAP_ISSUER_ENVELOPE. The P-256/AES/
  CMAC cores are implemented in-tree (AES verified against
  FIPS-197 and SP 800-38B vectors); all random scalars come from
  a ChaCha20 DRBG seeded from OS entropy (`/dev/urandom` native,
  `crypto.getRandomValues` in WASM, reseeding every 2^20
  outputs) — devices no longer share reproducible key/RANDOM
  streams (asserted in-suite). Remaining modelled subsets:
  Session KDFs now follow the STSELib host-side API derivations
  (fixed HKDF salt, info = device||host ephemeral pubs for the
  volatile base KEK and host||device for ESTABLISH_HOST_KEY_V2,
  `info={0x12,0x13}` OKM + CMAC-256 confirmation for
  ESTABLISH_SYMMETRIC_KEYS+CONFIRM, per-wrap working KEKs and
  RFC 3394 KEK wrapping for wrapped host/symmetric-key
  provisioning — exercised end-to-end in-suite); streaming CCM/GCM
  response framing follows the STSELib builders (counter bytes only
  on CCM START_ENCRYPT; START-declared totals validated at FINISH).
  ATECC encrypted writes follow the Nonce+GenDig TempKey flow
  (WRITE_CONFIG=7 slots, data zone locked; auth MAC =
  SHA256(TempKey||0x12||Param1||Param2LE||SN[8]||SN[0:1]||25z||
  plaintext) per cryptoauthlib `atcah_write_auth_mac`, with a
  known-TempKey (NONCE-passthrough) vector in-suite); TPM
  EncryptDecrypt-XOR uses the ms-tpm-20-ref CryptXORObfuscation /
  CryptKDFa mask (label "XOR", python-HMAC KATs in-suite). STSAFE
  perso handling is structured for lifecycle (validated enum),
  I2C parameters (2-byte fields + lock bit), password, host-key
  and command-AC/encryption-flag tags (QUERY 0x24 table in STSELib
  record format, flag bit1=cmd/bit0=rsp), plus (mapped tag-by-tag
  against the current STSELib `stsafea_put_query.h` et seq.)
  private-key slot mode 0x13 ([slot][2B operation-mode struct]
  validated: filler/reserved/EdDSA-variant/genkey-AC rules,
  ephemeral-slot restriction; QUERY reflects stored mode),
  host-key provisioning ctrl 0x4A (2B struct, filler validation)
  and product-data records 0x11 (subtag 0x01 mask id and, per
  STSELib `dev/1.2.0` `stsafea_query_mask_id_st_number`, subtag
  0x02 ST number [9B, `STSAFEA_ST_NUMBER_SIZE`] factory
  QUERY-only — PUT rejected, QUERY reflects the factory record;
  other [subtag][len][data] records structured). The
  remaining defined tags stay on a generic blob store (model,
  per-tag reasons at `stsafe_tag_generic` in `sdd_secelem.c`:
  0x01/0x02/0x04/0x07/0x0C/0x35-37/0x3C are enum-name-only in
  STSELib with no struct/builder in any tag; 0x3F-0x46 patch tags
  have only TODO stubs in `stsafea_patch.c` — re-verified on
  STSELib main @ed995ad, 2026-12-16: every `stsafea_patch.c`
  service still returns `STSE_SERVICE_INVALID_PARAMETER` /* TODO */;
  0x4F RNG mode is
  enum-only in `dev/1.2.0`). Expanded re-check 2026-12-15:
  STSELib all remote heads fetched (`dev/1.2.0`, `dev_kriss`,
  `feature/pkcs11`, `vla_removal`, …; tags still end v1.1.11),
  CATIE STSELib-fork all branches, stsafe-a-sdk (STSELib v1.1.10)
  + stse-linux examples, Zephyr CATIE/BenBaratte modules,
  wolfSSL `stsafe.c`, mbed example (its library repo is
  404/private), TF-M/PSA scope (UM2851), and profile notes
  AN5435/AN5762/AN6053 — no new struct for any generic/patch
  tag on any source; patch services remain TODO stubs
  everywhere, so no [offset][data] patch record was invented.
  Authenticated-establish signature tails (volatile KEK ext 0x03,
  establish-sym ext 0x04, establish-host-key ext 0x18) now verify
  the real STSELib TBS framing (api layer
  `stse_sign_for_generic_public_key_slot`: hash-id OID from the
  tail per `stsafea_hash.h`, TBS = curve_id || host ECDHE point ||
  device-ephemeral point, both in `[0x04][len][X][len][Y]` form;
  in-suite host signer via P-256 test hooks, end-to-end through
  wrapped-host-key / CONFIRM / C-MAC-echo flows).
  STSAFE WRAP/UNWRAP_LOCAL_ENVELOPE now use RFC 3394 AES-KW
  under the local-envelope slot key: the legacy STSAFE-A
  middleware bounds both directions to multiples of 8 bytes
  (wrap plaintext up to 480; unwrap wrapped up to 488); the
  RFC n>=2 rule then limits this model's plaintext to at
  least 16 bytes (wrapped at least 24), and the fixed +8 response
  overhead excludes RFC 5649's variable padding.  That is the
  only named standard algorithm consistent with DS13039
  SS3.2, DS14609 SS2 and DS12911 SS3.2's "AES key wrap
  algorithm" wording.  The former CTR+CMAC8 model is gone;
  in-suite KW vectors pin sizes 16 and 480, non-multiple and
  oversize rejection, and tamper rejection.  Two residuals are
  not guessed: ST publishes no KW test vector or explicit IV
  statement (an alternative-IV RFC 3394 form remains logically
  possible), and silicon's handling of the 8-byte n=1 edge is
  undefined in public sources, so this model rejects it with
  INCONSISTENT pending a hardware vector.  KW integrity-failure
  status is likewise unpublished; INCONSISTENT is the current
  documented mapping.
  **Acquisition attempt for the gated ST sources (2026-12-16,
  legitimate public means only; no account created, no gate
  bypassed):** all four gated zips remain behind ST's
  export-control "Request Software" form — STSW-SAFEA1-MW
  (`st.com/en/embedded-software/stsw-safea1-mw.html`),
  X-CUBE-SAFEA1 (`.../x-cube-safea1.html`, indexed page text:
  "Request for software successfully submitted. The approval
  process may take up to 48 hours... link via email" plus the
  EU Regulation 2021/821 / US EAR VPN-refusal notice),
  STSW-STSA110-SSL, and successor X-CUBE-STSE01 (UM3490: based
  on the public STSELib, so its zip would add no definitions
  beyond STSELib). Direct curl to st.com/st.com.cn product
  pages timed out from this host (http=000). The stmcu.jp
  mirror for X-CUBE-SAFEA1 v1.2.2 (dlid=74422, HTTP 200)
  embeds `phpDLFileInfo flag=2 msg=0087 url=""` — an
  SLA0087 license-acceptance modal behind member
  registration/login, no direct zip URL. ST's GitHub org has
  no `x-cube-safea1`/`x-cube-stse01`/`stsw-safea1-mw` repo
  (API 404; repo search total_count=0); the public STM32CubeU5
  repo omits `Middlewares/ST/STSAFE_A1xx` (contents API 404,
  README: click-thru licence + st.com login). Code search:
  GitHub API 401 "Requires authentication" and HTML search
  sign-in wall; grep.app HTTP 429 / Vercel checkpoint;
  searchcode global API 404 (per-repo only now); Sourcegraph
  stream returned matchCount=0 even for the control term
  `stsafea_wrap_payload` (present in STSELib) — unreliable
  unauthenticated, not cited as a negative. Third-party
  mirror read (provenance: unofficial GitHub mirror
  `xueliu/STSAFE-A_OpenSSL_Engine`, `lib/STSAFE_Axx0` =
  old A1xx middleware; read-only, not redistributed): only
  local wrap/unwrap builders ([slot][payload], cmds
  0x0E/0x0F, +8 overhead) and the `STSAFEA_SESSION_ENVELOPE`
  0x03 session-type constant — no LoRa/issuer/patch builders
  and no command-table entries for 0x08/0x0B. wolfSSL's
  stsafe examples are STSELib ports, no vendored legacy
  middleware. AN5435 (A110 SPL02) and AN6053 (A120 SPL05)
  public PDFs text-searched: no base-key/patch/LoRa record
  formats. STSELib re-cloned @ed995ad confirms the stubs
  above. **Smallest unblock:** a human submits the Request
  Software form at the STSW-SAFEA1-MW (or X-CUBE-SAFEA1)
  product page and accepts the export-control terms; the
  emailed zip's `Middlewares/ST/STSAFE_A1xx` tree is the
  only known source for the LoRa framing, service-session
  KDF, perso base-key records, and patch records. (Incidental fix
  found by oracle testing: `aes_shift_left128` shifted the wrong
  way, so in-tree CMAC differed from SP 800-38B; fixed and the
  two hard-coded CMAC vectors corrected to the standard values,
  complete-block K1 vector added.)
  Fidelity-style unit tests (timing/WFE SysTick accounting, NVIC
  W1C side effects, virtual time monotonicity) live in the native
  suite alongside the harness/element tests above (954 tests).
- **Devtools** (`de
  DERIVE_LORA_KEY likewise keeps its model framing ([slot][16B
  block] -> AES-ECB; the ECB primitive is the public LoRaWAN 1.0
  session-key core, python-oracle vectors for the 0x01/0x02
  blocks in-suite; pickaxe `DERIVE_LORA` hits only STSELib's
  initial import, and the old CubeExpansion v2.3.5 LoRa wrapper
  survives only as a binary-.chm/Doxyfile trace — no public
  chip framing/KDF in any searched source, incl. DS13039/
  UM2646/AN5233 (unrelated ST25DV note)).
  UNWRAP_ISSUER_ENVELOPE keeps its ECDH+SHA256+CTR/CMAC8
  model framing with the A100 datasheet (DS12911 §3.2.1) search
  trail recorded at the handler: silicon uses service-session
  keys (QUERY base-key record + START_SESSION counter; envelope
  = cryptogram+MAC, no ECDH point) with no published octet-level
  derivation in any searched source — symmetry check confirms
  the modelled host-pairing session (host MAC/cipher keys +
  counter subject block) is not a service-session KDF, and
  STSELib has no service-session builder on any head, so the
  ECDH model stays as the documented fallback —
  **not silicon-interoperable**. (Incidental fix
  found by oracle testing: `aes_shift_left128` shifted the wrong
  way, so in-tree CMAC differed from SP 800-38B; fixed and the
  two hard-coded CMAC vectors corrected to the standard values,
  complete-block K1 vector added.)
  Fidelity-style unit tests (timing/WFE SysTick accounting, NVIC
  W1C side effects, virtual time monotonicity) live in the native
  suite alongside the harness/element tests above (954 tests).
- **Devtools** (`devtools.c`): coverage bitmap/heatmap, VCD trace,
  execution tracing — used by the test/tooling flows, not guest-visible.
- **SWD debug responder** (`swd.c`, `-swd [clk[,dio]]` /
  `_picoemu_swd_attach`): pin-level SW-DP on configurable SIO pins
  (default GP30/31 — silicon SWCLK/SWDIO are dedicated pads, so the
  responder is off until attached): line reset, DPIDR by chip
  (RP2040 `0x01002927`, RP2350 `0x4C013477`), ABORT/CTRL-STAT/SELECT/
  RDBUFF, one MEM-AP (`0x04770031`) with CSW/TAR and DRW routed to
  guest memory, parity-error sticky handling, dormancy/JTAG-to-SWD
  switch with per-target WAIT/FAULT injection and posted-read
  pipeline, and
  **multidrop**: up to 8 responders share the pins with TARGETSEL
  selection (`PICOEMU_SWD_TARGETS`, per-target DPIDR routing).
  **CoreSight windows
  are modelled on both paths**: ROM table + class-1 CIDR/PIDR
  readbacks, timestamp generator (advances 1/µs while enabled),
  ATB funnel, TPIU storage/status, CTI channel propagation with
  INTACK semantics, trace FIFO at 0x50700000, and per-core ETM
  register windows (ID/status readbacks per datasheet tables).
  **ETMv4 trace packet generation is implemented** (M33 + RV32
  paths): retirement observation hooks (zero-cost single-branch gate
  when disabled; JIT/block-fast-paths bypassed while tracing) emit
  A-Sync, Trace Info, Address (IS1 Long/Short/Exact, branch-
  broadcast for taken targets under BB), Atom Formats 1-6 (E/N),
  Context (RV32 privilege + M33 Thread/Handler EL), Exception +
  Exception Return (RV32 traps mapped from mcause), Cycle Count Format 1 (when
  TRCCONFIGR.CCI set, incl. U=1 unknown-count after overflow),
  Timestamp packets (TRCCONFIGR.TS + TRCTSCTLR event + TSGEN),
  Discard/overflow-resync, periodic A-Sync (TRCSYNCPR), formatter
  FSYNC/HSYNC/TraceID words (TPIU FFCR-gated), dual-core funnel
  arbitration at packet boundaries, stall-on-FIFO-full
  (TRCSTALLCTLR), and ROM-intercept/WFI retirements — verified by
  independent test-side decoders over branches, SVC, guest
  STR-enable, overflow resync, RV ECALL, formatter/timestamp
  streams, stall/resume, and dual-core demux. Residual subset
  limits: Short/Exact compression and Atom F2–F6 batching (all six
  IHI0064 Table 6-21 atom formats; greedy F6>F5>F4>F3>F2 packing)
  apply in both TRCCONFIGR.BB profiles — BB gates Address-element
  generation (§2.7.5), while Short/Exact/Long (§6.4.12/Table 6-20)
  and Atom F1–F6 (Table 6-21) are packet encodings of the same
  elements with no BB restriction, and sync-resume/exception
  addresses stay Long; Context packets (0x81 P=1 form, C/V=0) on
  RV32 privilege changes (EL = privilege) and on M33
  Thread(EL0)<->Handler(EL3) exception entry/return (IHI0064
  Table 5-8 Armv8-M column), before the matching Exception/
  Exception Return — CONTEXTID/VMID sections never generated
  (modelled TRCIDR2 = 0x00000004 has CIDSIZE=VMIDSIZE=0 per the
  datasheet TRCIDR2 table; Armv8-M has no CONTEXTIDR and its NS
  field is always traced 0, IHI0064 Fig. 6-36); Event packets
  (0x70|EVENT mask, IHI0064 §6.4.9) generated
  from the resources RP2350 silicon implements: reduced-function
  counter0 (TRCCNTRLDVR0, TRCRSCTLR GROUP counter-at-zero),
  DWT PE comparator inputs (minimal DWT COMP0-3/MASK/FUNCTION
  model at 0xE0001000 feeding GROUP PE-comparator and the
  single-shot comparator via TRCSSPCICR/TRCSSCSR/TRCSSCCR.RST),
  through TRCRSCTLR2/3 pair logic gated by TRCEVENTCTL1R.INSTEN
  (ETM-M33 implements EVENT0/1; generic EVENT2/3 fields also
  decoded — documented deviation). No faithful trigger exists
  for ETM address/CID/VMID comparators, sequencer states or
  external-input selectors — datasheet TRCIDR4 has
  NUMACPAIRS=NUMCIDC=NUMVMIDC=NUMDVC=SUPPDAC=0 (NUMPC=4,
  NUMSSCC=NUMRSPAIR=1) and TRCIDR5 has NUMSEQSTATE=0,
  NUMEXTINSEL=0 (NUMEXTIN=4 signals exist but no selector can
  consume them), so those selector groups never fire (pinned
  in-suite against the modelled ID readbacks). Data-trace
  packets (P1/P2) are architecturally absent on RP2350
  (ETM-M33 is instruction-trace only: TRCIDR2 DVSIZE=DASIZE=0,
  TRCIDR0.TRCDATA=0, CONFIGR.DA/DV RES0, no ViewData registers
  — assessed and pinned, not implemented). Silicon data trace
  goes DWT->ITM instead: the ITM window at 0xE0000000 is
  modelled minimally (pico-sdk m33.h M33_ITM_* map) — stimulus
  writes emit Instrumentation packets sized by the access size
  into the trace FIFO (gated by ITMENA/TER0/TPR), ACTION=0b10 DWT
  comparators emit Data Trace Match packets, and the ACTION=0b11
  sampled forms are emitted from a PC/value sampling point at the
  ARM membus entry hooks: the accessing instruction's PC
  (cpu.r[15], held at the executing instruction by cpu_step; the
  JIT is bypassed while DWT->ITM tracing is armed, mirroring the
  ETM gate) and the transferred value (write value at entry; read
  value sampled by post-access wrappers in the read paths, gated
  on the armed flag so the untraced path pays one branch). Forms
  (Armv8-M ARM F1.2.2/F1.2.3/F1.2.4, single-comparator rows):
  data-address ACTION=0b11 -> Long PC Value packet;
  data-address-with-value (MATCH=0b11xx) ACTION=0b10 -> Data Value
  packet, ACTION=0b11 -> PC Value + Data Value; instruction-address
  ACTION=0b11 -> PC Value packet at the retire observe (documented
  deviation: the valid-combination table lists ACTION=0b11 PC Value
  only for Cycle/Limit/Data-Address types, so the single
  instruction-address form is modelled as the silicon-decodable
  sampled-PC packet). Still unmodelled, with reasons: linked
  limit-pair forms (MATCH=0b0011/0b0111/0b1111, linked data value
  0b1011 — the minimal DWT model has no pair-linking semantics, so
  no Data Address packets for limit comparators); cycle-counter
  ACTION=0b11 PC samples (no CYCCNT comparator source modelled);
  data-value comparators MATCH=0b10xx (value comparison against
  COMPn not in the minimal model). No RV32 sampling point exists
  or is needed: Hazard3 has no DWT/ITM and the RV membus does not
  route the DWT window. Test: test_etm6_dwt_action11_pc_value
  (scripted guest STR/LDRB, sampled PC/value bytes asserted).
  No full 16-byte formatter framing/CSPSR repacking: on
  silicon the trace FIFO captures the post-TPIU stream
  (datasheet §3.5.7), but this emulator keeps its established
  unframed + FSYNC/HSYNC/TraceID marker FIFO contract as a
  documented deviation (CSPSR/FSCR are storage/readback; exact
  framed-migration contract in devtools.c). The GDB stub above
  remains emulator-side.
- **Power (POWMAN/PSM modelling)**: RP2350 POWMAN register model with
  password gating (`0x5AFE0000`, BADPASSWD latch), STATE sequencer
  semantics (inverted domain bits, invalid-request BAD_SW_REQ,
  SWCORE-down WAITING park), WC status latches, VREG/BOD register
  storage with `CHIP_RESET.HAD_BOR`/VREG_LOW injection hooks, and the
  AON timer (advances while RUN). PSM DONE follows the
  `(FRCE_ON | ~FRCE_OFF)` truth table and drives core1 reset.
  The sequencer is timed (STATE.CHANGING bit13; per-step durations
  from POW_DELAY) and ignores all POWMAN writes while CHANGING.
  Wake sources: GPIO PWRUP0–3 (level + edge latch, sub-tick edges
  captured via the GPIO INTR latch), AON-alarm pwrup, and the
  coresight source (host setter, also driven by SW-DP
  CTRL/STAT.CSYSPWRUPREQ with CSYSPWRUPACK readback); SEQ_CFG
  HW_PWRUP_SRAM* is applied on hardware wake; INTR delivers to
  NVIC IRQ44 (POW) / IRQ45 (TIMER) on both M33 cores and, levelled
  through CLINT `ext_pending` (MEIE-gated), as MEIP on RV32 (no
  PLIC in-tree). Watchdog expiry latches
  CHIP_RESET.HAD_WATCHDOG_* per POWMAN.WDSEL when PSM_WDSEL selects
  CLOCKS or an earlier stage. SWCORE-down stays the documented
  WAITING park (no DONE-equivalent exists; REQ rewrite exits).
  QSPI-pin sources 48–53 sample live pad levels from the QSPI
  device model (level + edge incl. sub-tick); BAD_HW_REQ reads 0
  (evidence-pinned: no in-tree hardware requester writes POWMAN
  REQ). Brown-out is a real comparator over the host supply rail
  (default 3300 mV / `PICOEMU_VDD_MV` /
  `rp2350_powman_set_supply_mv` vs SDK BOD_VSEL thresholds)
  latching HAD_BOR, INTR.VREG_OUTPUT_LOW and IRQ44, with the
  injection hooks retained.

## Silicon specs + boards

- SRAM: **264 KB** (RP2040) / **520 KB** (RP2350). XOSC: 12 MHz.
  ADC: 12-bit SAR, 4 channels + temperature diode. DMA: 12 ch (RP2040)
  / 16 ch (RP2350). PIO FIFOs: 4 deep (8 when TX/RX joined). SIO FIFOs:
  8 deep (RP2040) / 4 deep (RP2350). USB: 1.1 full/low-speed,
  device + host roles.
- Boards: **Pico** (RP2040, no radio), **Pico W** (RP2040 + CYW43),
  **Pico 2** (RP2350, no radio), **Pico 2 W** (RP2350 + CYW43), plus the
  wired Ethernet boards in the Ethernet section above
  (Pico-Eth/-Eth2, W6300-EVB-Pico/-Pico2, Pico-Enc).

## Known limitations

- **SliderMC (FreeRTOS dual-core)**: banked MSP/PSP exception handling
  is modeled (the original callee-clobber crash is fixed). RP2350 NVIC
  priorities now use the correct 4-bit mask (0xF0; RP2040 keeps 0xC0),
  BASEPRI is per-core and enforced in dispatch, and a winning STREX
  invalidates the other core's reservation. The guest's SHPR2
  priority-bits probe at 0x100182A4 passes and the SVC
  scheduler-start path now completes: at the SVC->first-task
  exception return (LR=0xFFFFFFFD, PSP set to the task frame by
  vPortStartFirstTask at 0x100185D0) a pending TIMER IRQ tail-chained,
  and the emulator gave the tail-chained handler the SVC *entry* LR
  (F9/MSP) instead of the FD return value, so the handler return
  popped the abandoned scheduler-start SVC frame (PC=0x10018616 on
  MSP) as a task and later hit `prvTaskExitError` at 0x1001824C.
  Tail-chaining now preserves the triggering return LR; RP2350
  SliderMC runs real PendSV/SysTick task switches on both cores past
  5M steps with no BKPT panic. The `# MC V1` banner now prints on
  both archs (threaded `-cores 2`): a WFE-parked core's SysTick now
  free-runs through sleep by the peer-executed cycle delta, so the
  guest tick advances and `setup()`/`delay()` complete (cooperative
  mode reaches the banner too, just slower). Motion commands verified
  live on both archs (position moves and returns, STEP/DIR GPIO pulses,
  reversal stall fixed via extended FP exception frames — ASPEN-gated
  s0–s15/FPSCR stacking); homing mode 1 completes against a driven
  limit input. Homing modes 2–4 now exercised on RP2040 (v1.0.0
  release UF2, cooperative, `-clock 125`, `-script` GPIO limit
  injection + stdin-drip protocol: mode 2 right-limit GP3 seek →
  `IP:600`, `IH:0`; mode 3 stall-left GP12 → `IP:0`, `IH:0`;
  mode 4 stall-right GP12 → `IP:600`, `IH:0`; no `!E:` errors, no
  emulator divergence found). M33 homing completion is now
  observed on RP2350/M33 (v1.0.0 pico2 UF2, cooperative,
  `-clock 125`, fully guest-time-scheduled `-script` — UART
  commands and GPIO limit/stall pulses on one guest-ms timeline,
  no wall-clock drip): mode 2 (LIMIT_R GP3 pulse during seek →
  backoff → `IP:600`, `IH:0`), mode 3 (stall-left GP12 pulse →
  `IP:0`, `IH:0`) and mode 4 (stall-right GP12 pulse → `IP:600`)
  all complete with no `!E:` errors. Two recipe facts found
  en route: (1) `-script` UART injection now drips bytes at a
  fixed 115200-baud pace (and `\n` in script files is LF): an
  instant burst overflowed the 16-deep PL011 RX FIFO and corrupted
  every line over 16 bytes (the earlier stdin-drip workaround),
  and CR-instead-of-LF never satisfied the banner unlock. (2) At
  the default home_accel of 20mm/s² the M33 seek ramps to a stuck
  reported velocity (0.198mm/s, measured accel 814.87 constant —
  reproduced with plain `MT` at SS25/SA20 on M33, while SS50/SA200
  and RP2040 runs ramp correctly) and the backoff-out finish gate
  stalls (velocity never falls below its 0.01mm/s threshold);
  raising `home_accel_1` to 200 via CS (firmware config, seek at
  home_speed 25mm/s) makes the seek/backoff/finish sequence run
  to completion as on RP2040. Root-caused since: an emulator bug,
  not firmware or PIO cadence — PIO delivered every issued step,
  and the planner's stuck velocity was the VCVT rounding decode
  (fixed in `thumb32.c`: plain float→int VCVT is round-toward-
  zero regardless of FPSCR.RMode, VCVTR nearest-even, VCVTA/N/P/M
  carry their own RM; regression
  `test_vfp_vcvt_to_int_rounding_family`). Cooperative guest-time
  dilation (guest runs at emulator MIPS vs its 125/150 MHz clock,
  ~16 guest-ms per wall-second under load) makes all SliderMC
  runs slow: each M33 homing run above took ~4-6 minutes wall
  for ~20 guest-seconds.
  **Cooperative PIO dilation fixed (wt-pico-coop2):** the coop
  loop stepped PIO/USB/UART once per `dual_core_step_q(256)` call,
  so at quantum 256 the STEP PIO clock accrued ~1 system cycle
  per call while up to 512 guest cycles executed (~512× slow in
  guest time; seek crawled at ~0.05mm per 14 guest-seconds vs
  threaded completion). `dual_core_step_q` now returns the guest
  cycles actually executed (excluding WFI fast-forward spans)
  and the coop loop services PIO (`pio_step_cycles(n)`), UART
  (`uart_tick_cycles(n)`) and USB (n × `usb_step()`) by that
  count, mirroring the RV32 batched loop; TIMER/RTC/SysTick/
  TIMER1 already advance per-cycle inside `timing_tick` and host
  polls (stdin/net/CYW43/W5500) keep their wall cadence. The
  parked-core SysTick peer-delta free-run (port below) rides
  along. Regression `test_coop_pio_step_timing_quantum` (PIO
  executions == executed cycles over 1M cycles at quantum 256,
  identical to a direct `pio_step_cycles` reference). Live:
  cooperative M33 mode-2 homing at the DEFAULT `home_accel=20`
  now completes (banner, 25mm/s seek, LIMIT_R pulse, backoff
  through the <0.01mm/s gate to `#I 600`, no `!E:` errors;
  1B-instruction cap exit inside the 600s bound).
- **frank-c64 (OL/M2 HDMI, RP2350B/A)**: SD mount works via the
  PIO-SPI bridge + always-real CRC16 (ported from main, below).
  The recorded `video_init` hang at 0x1001469A on
  `*(0x400E0828)!=0` is a BOOTLOCK7 claim (0x400E0000 is the
  RP2350 BOOTRAM window; +0x828 = BOOTLOCK7) inside frank's
  rom_reboot park — downstream debris, not the cause. The
  launch itself was sound: the SIO FIFO echo handshake
  (`{0,0,1,vtor,sp,entry}`) completes and core1 runs
  (trampoline → `frank_video_run`). Root cause: RP2350 DMA
  global registers TIMER0..N_CHANNELS shift +0x20 vs RP2040
  (INTE2/3-class regs at 0x420–0x43F), so `MULTI_CHAN_TRIG` is
  at 0x450, not 0x430 — the emulator decoded the trigger at the
  RP2040 offset and dropped it, so the TMDS DMA channels never
  started, `DMA_IRQ_0` (RP2350 IRQ10, core1's row sync) never
  fired, the palette-applied flag (SRAM 0x200614FC) was never
  cleared, and core0 spun in `frank_video_set_palette`'s wait
  (0x1001700E) until the watchdog reboot loop. Fixed by
  translating the shifted window in `dma_read32`/`dma_write32`
  (regression `test_dma_rp2350_global_register_offsets`); core1
  now takes the DMA IRQ and runs its handler. Also fixed: the
  RP2350 ROM table stored 'RB' byte-swapped (0x5242 vs
  `ROM_TABLE_CODE('R','B')`=0x4252), so `rom_reboot()` lookup
  missed (regression `test_rom_rp2350_rb_lookup_code`). Residual:
  frank still watchdog-loops after the handler's first run —
  the murm row-pacing state machine expects DREQ-paced DMA
  completion timing, while this model completes transfers
  synchronously at trigger time; closing that gap (paced
  streaming DMA beats) is the remaining work to reach
  welcome/BASIC on OL/M2.
### Assessed — not emulator gaps

Fixed during investigation, or absent on silicon by design. Kept here so the evidence is not re-chased; nothing below is an open emulator bug.

- **NS RCP classifications (evidence-checked)**: Rt/Rt2=13 encodings
  report UNDEFINSTR in both worlds (datasheet §3.7.4.8.1). NS
  `rcp_panic` suppression and NS `random_byte` not advancing the
  PRNG have no explicit datasheet text; both follow the §3.6.3.2
  invariants (NS must not trigger RCP faults; NS must not mutate
  shared RCP state) — full evidence trails in `thumb32.c`.
  CP5-from-Non-secure NOCP is confirmed (DDI0553B B3.33 +
  §3.7.4.8.1).
- **M33 FPU rounding is exact**: all finite F32 add/sub/mul/div/sqrt/
  FMA use an integer soft-float path with a single rounding per FPSCR
  RMode (no double-rounding edge in directed modes); F64 directed
  rounding (RP/RM/RZ) uses exact software residuals on every platform,
  so native and WASM results are bit-identical, with directed-mode
  overflow yielding max-finite. FP16 conversions/DP, banked-register
  transfers and non-MVE NEON shapes are **absent on FPv5-SP-D16
  silicon** (NOP/undefined as on hardware), not missing features.
  Proven by oracle-vector unit tests (`test_vfp_f32_exact_rounding`,
  `test_vfp_f64_sw_directed`, `test_vfp_f64_rounding_modes`).
- **SD over SPI works end-to-end with the SdFat library**: CS is
  driven from the guest's GPIO (pin-scoped watch, `-sdcard-cs <pin>`
  override), R1 responses carry
  the spec fill byte, CMD12 stops multi-block streams mid-flight,
  always-real CRC16-CCITT data blocks (real cards append it whether
  or not CMD59 was issued), a PIO-SPI bridge for `spi_cpha0`-shaped
  SMs driving the card from PIO TX/RX FIFOs, and SPI-RX DMA is
  streaming (byte-paced) rather than snapshot-at-trigger. Diag guest
  `test-firmware/arduino/sdfatdiag` mounts + reads (MOUNT-OK,
  READ=23); raw-protocol cells remain green. Note the SdFat sketch
  clocks **SPI0** — with the native runner use `-sdcard-spi 0` to
  attach the card to the bus the firmware actually drives. **Writes
  persist** (CMD24/CMD25): the card skips 0xFF fill bytes while
  waiting for the data token, blocks land in the image and flush
  atomically (verified live: PicoNES creates `/SAVES` in a FAT32
  image that survives the run).
- **PicoPlus (pico_shared) SD mounts work**: tf_card drives CS as
  plain GPIO, so `-sdcard-cs <pin>` (or `PICOEMU_SD_CS`) must name
  the board's CS pin — Adafruit DVI-SD (HW_CONFIG=2: CS GP5, SPI0)
  for the 18 arcade ports + pico-neogeo, Pimoroni DV (HW_CONFIG=1:
  CS GP22) for pico-bootLoader. The former GP10-only watch made
  every PicoPlus firmware fail with `SD card mount error: 3`
  (FatFs FR_NOT_READY) even on the PL022 path. Boards whose SD pins
  fit no PL022 instance fall back to a PIO state machine running
  the SDK `spi_cpha0` program; pio.c bridges such SMs (shape-checked
  2-instruction OUT/IN wrap, 8-bit auto push/pull) to the card
  model — TXF pushes forward as MOSI bytes, RXF reads return queued
  responses, and FSTAT/FLEVEL report bridge state (w6300-style) so
  guest FIFO polls don't burn its init timeouts. Verified live
  2026-12-15: pico-bootLoader mounts FAT32 over PIO-SPI
  (`SD mounted=1`, emulator picker reached); pico-contra /
  pico-salamander / pico-neogeo mount FAT32 over PL022 SPI0 and
  reach ROM/BIOS-missing handling. frank-c64 OL mounts**: its
  frank-sdk driver verifies CRC16 on every read block but never
  issues CMD59, so the old CMD59-gated dummy CRC (0x0000) failed
  every CMD17/18 read and FatFs returned NOT_READY(1) — live trace:
  `sd: read 0+1 failed (crc N, token 0)` ×105, token stream clean,
  expected CRC16(sector0)=0x5B20 vs sent 0x0000. Data blocks now
  always carry the real CRC16 (hosts that ignore CRCs discard the
  two bytes anyway); regression `test_sdcard_cmd17_crc_without_cmd59`.
  Verified live 2026-12-15 (`-chip rp2350b -sdcard-spi 1 -sdcard-cs 9`):
  `SD (spi): mount ok (0)` on partitioned FAT32 (fresh sfdisk+mkfs.vfat
  image with `/c64`), FAT16 superfloppy and 64MB FAT32 superfloppy;
  subsequent ini reads (CMD17 @2048/2049/4066) also CRC-pass. A 32MB
  FAT32 superfloppy still returns FR_NO_FILESYSTEM(13) — guest-side
  FatFs geometry heuristic (64,496 clusters ≤ MAX_FAT16 → classified
  FAT16 → RootEntCnt=0 rejected), identical on hardware.
- **frank-c64 (OL/M2 HDMI, RP2350B/A)** boots past `video_init` to
  `C64 running` on the UART console (OL verified live
  `-chip rp2350b -sdcard <img> -sdcard-spi 1 -sdcard-cs 9`): SD mount
  via the PIO-SPI bridge + always-real CRC16 (ported from main:
  `src/sdcard.c`, `src/pio.c`, `include/sdcard.h`, the `-sdcard-cs`
  hunks of `src/main.c`), the RP2350 DMA global-window translation
  (`MULTI_CHAN_TRIG` at 0x450, `src/dma.c`/`include/dma.h` ported
  from main, regression `test_dma_rp2350_global_register_offsets`),
  the ROM `'RB'` code fix (`ROM_FUNC_REBOOT`, regression
  `test_rom_rp2350_rb_lookup_code`), and paced HSTX DMA beats (see
  DMA section). Live evidence: no watchdog reboot loop; core1's
  murm row handler cycles both TMDS channels (thousands of paced
  completions per boot segment) and core0 clears the
  palette-applied wait (SRAM 0x200614FC) and enters C64 emulation.
- **DHT-family timing** works on Pico and Pico 2: OE-release edges are
  recorded kind=1 in the edge ring on every release path (direct SIO,
  atomic-alias OE writes, and `gpio_set_direction`), on both chips,
  including GP32–47 via a companion hi edge ring (same kind encoding,
  exported `_picoemu_gpio_edge_hi_*`); the runner suppresses kind=1
  edges only for parallel-HD44780 endpoints, whose init OE toggles
  otherwise corrupt nibble decode (+ stamp-forwarding + fine slicing).
  RV32 GP32–47 OE writes route through the same SIO GPIO path
  (hi-ring edges recorded identically on both cores' buses).
- **SPI byte order is firmware-driver dependent**: browser-pack firmware
  arrives bit-reversed in the mirror (pack SPI driver reverses in
  software). The engine mirror is byte-verbatim by default and exposes
  an opt-in provenance switch (`_picoemu_spimirror_set_byte_reverse`,
  cleared on every firmware load) applied once at the mirror boundary;
  never apply a global reversal. The frontend runner has moved to
  this API (its local `rev8` compensation removed; provenance called
  after reset in `loadImage`).
- **LTDC display is N/A-BY-SILICON** on RP2040/RP2350 (no such peripheral;
  the model is an STM32F4-runner framebuffer sink with only VCC/GND pins).
- **TinyOS (both archs)**: boots to its shell prompt and stays up
  (USB enumeration fixed by gating the first SETUP on the guest's
  BUS_RESET acknowledgement; RV32 privilege/MPP tracking and the
  Thumb ADD-high PC-operand (+4) semantics fixed; interactive
  `help` verified on both archs). The previously reported "one
  guest soft-reboot after the first prompt on console EOF" does
  not reproduce as a reset (re-checked 2026-12-14 against the
  v0.1.0 release UF2s on RP2040 and RP2350-RV32, stdin at EOF,
  held open, and absent: no watchdog/SYSRESETREQ reboot fires —
  no `[Watchdog] Reboot triggered` — and a temporary PC-ring
  trace showed the reset vector is never re-entered). The
  apparent double boot is the guest mirroring its console to
  both UART0 and USB CDC (console_sink), which the native runner
  merges into one stdout stream, interleaving two copies of the
  banner/shell text. Assessed: not an emulator gap. Interactive
  `uptime` over `-stdin` verified in the same runs.
- **Zephyr (CircuitPython-on-Zephyr Pico 2)**: boots through kernel
  and flash init (FAT format at flash 0x100000) and idles in its stdio
  poll loop — the SysTick announce stall is fixed (CVR-write reloads
  silently per ARM spec; RP2350 ROM `FD` devinfo entry added). Banner
  and USB-CDC REPL now work (`circuitpy_repl_test.py` PASS: banner,
  `1+1 -> 2`, marker over CDC). Correction to the earlier DWC2
  hypothesis: traced firmware (Zephyr `udc_rpi_pico`) drives the
  RP2040-style USBCTRL/DPRAM at 0x50110000, not a DWC2 core — the
  missing piece was the VBUS path: `USB_PWR` VBUS override now
  presents `SIE_STATUS.VBUS_DETECTED` and `INTR.VBUS_DETECT` mirrors
  it (RP2350 mode only), letting Zephyr set the DP pullup and
  enumerate. No DWC2 register model was needed.
- **No public RP2350 MAXRAM firmware exists** (release asset
  inventories checked; pico2-debug ships gimmecache only): RP2350
  XIP-window execution is verified with a self-built bare-metal
  firmware (vector table + picobin at 0x13FFC000, UART0 heartbeat,
  hotspots in-window) plus synthetic tests. RP2040 pico-debug-maxram
  boots and enumerates its CMSIS-DAP HID interface fully; a host
  CMSIS-DAP session over USB isn't reachable (guest USB is never
  host-exposed here), but the `-gdb` RSP server advertises an XML
  target description and works with host gdb end-to-end.

## Performance baselines (measured 2026-12-12/13, host node, engine wasm only)

- **Matrix speed-row re-measure (2026-12-16, current WASM build, Node,
  40 paced worker ticks after 5 warm-up ticks; 1× = 2.5M requested
  cycles every 16 ms, 2× = same request every 8 ms):**
  LittleOS RP2040 1.439× at 1× / 2.806× at 2×; MicroPython RP2040
  1.234× / 2.430×; LittleOS RP2350 M33 0.436× / 0.514×; MicroPython
  RP2350 0.392× / 0.544×; LittleOS RP2350 RV32 0.428× / 0.475×.
  The RP2040 values include idle fast-forward guest-time advance and
  therefore are not raw instruction throughput; the RP2350 values are
  execution-bound on the measurement host. The matrix's heavy-guest
  cells use the more demanding MicroPython result where available.

- Browser module (Node, unpaced step throughput): RV32 littleos
  ~144 MIPS; paced realtime at 1x throttle: M0+ littleos ~1.2x,
  M33 littleos ~0.9x, RV32 littleos ~0.98x (simple RV32 loop guests
  ~0.99x), MicroPython ~1.0x (measured 2026-12-13 under multi-lane
  host load; RV32 block inline path covers SRAM-resident code,
  Zba/Zbb/Zbs/M-ext, CSR-immediate ops and FENCE). The 2x throttle
  delivers >=1x on heavy guests (RV32 littleos ~1.03x, M33 ~1.7x).
  Native bench (`picoemu_bench`):
  interpreter ~75 MIPS, block JIT ~125 MIPS, fused loops ~840
  MIPS on synthetic compute loops.
- RV32 paced re-measure + TIMER fast path (2026-12-16): paced Node
  baseline on the current main-tree WASM (2.5M cycles every 16 ms at
  1x / 8 ms at 2x, 5 warm-up + 40 measured ticks, guest time from
  `picoemu_cycle_count()`/150 MHz, host load ~7–10): littleOS RV32
  0.372x at 1x (55.8 delivered MIPS, 87 MIPS step-only) and 0.486x
  at 2x (72.9 MIPS). Native counter profile of the same guest
  (30M steps): blocks run budget-full (avg 256 native; 0 fused-loop
  fires, 0 trap breaks, slow `rv_cpu_step` fallback 0.18%, fetch
  100% icache) — but 46% of instructions are non-SRAM 32-bit reads
  and >99.9% of those hit TIMER0 raw-time registers
  (0x400B0024/28 scheduler poll), each paying the full
  `rv_mem_read32` chain (`rv_ac_blocked` external call +
  `accessctrl_endpoint_offset` scan, `qdev_psram_size()`,
  `rv_xip_offset()`, ~15 routing compares) before the TIMER0 hoist.
  Landed: TIMER0/TIMER1/UART0/UART1 32-bit read/write fast paths in
  `rv_read32`/`rv_write32` with the ACCESSCTRL endpoint gate inlined
  (blocked read = 0 / write dropped, as in `rv_membus.c`),
  TIMERAWH/L inlined as pure `timer_state.time_us` reads (TIMELR
  latch pair still via `timer_read32`), and the per-instruction
  ROM-stub test in `rv_run_block` inlined verbatim. Native
  interleaved A/B (littleos RV32 `-max-steps 30000000`, stock main
  loop): median wall 0.87 s -> 0.76 s (~13%), final session
  0.975 s -> 0.82 s (~16%); suite 920 -> 921/921 (new
  `test_rv_timer_fastpath_ac`). WASM after-numbers NOT yet measured
  (no heavy-slot helper on this host; coordinator rebuilds):
  native-scaled estimate only — step throughput ~100 MIPS, paced
  ~0.41x at 1x / ~0.55x at 2x under the same load.
- Native re-measure (2026-12-14, this host under heavy multi-agent
  load ~13–19, same method before/after): `picoemu_bench` raw
  dispatch best 53.3 → 51.0 MIPS, ICache best 61.4 → 63.2 MIPS
  (within load noise); littleos cooperative (`-max-steps 30000000`,
  wall): M0+ 2.47 s single baseline (≈12.1 MIPS aggregate) vs
  after-optimisation samples 2.07/2.31/2.38/2.46/2.50 s (best
  2.07 s), M33 3.15 s (≈9.5 MIPS) and RV32 2.87 s (≈10.5 MIPS)
  baselines. Landed semantics-preserving optimisations from a
  gprof profile of littleos (PIO/USB stepping + bind/unbind +
  per-instruction helper calls dominated): PIO idle-block fast
  path in `pio_step` (divider accrual only when no SM enabled /
  no latch / no IRQ armed), `usbhost_pump` endpoint-count hoist,
  `mem_set_ram_ptr` unchanged-window early-out,
  `get_active_core()` made a header inline over
  `cpu_active_core_id`. RV cooperative quantum, re-investigated:
  the old "larger block budgets starve the CYW43 join" measurement
  was a naive budget bump that kept the per-iteration servicing at
  1 tick per block. Measured mechanism (wifi_join_rv32 at naive
  budget 1024): guest time dilated ~1024x — CLINT mtime advanced
  43792us per 1.31e9 instructions (SDK join timeouts/delays keyed
  on CLINT/TIMER0 never matured), PIO system cycles (which
  `pio_step()` advances exactly 1 per call) and UART RX-timeout
  countdowns dilated by the same factor. The landed form batches
  blocks of 256 instructions/hart (`rv_run_block`) but services
  catch-up ticks by instructions executed at the block boundary:
  `rv_clint_tick` by insn count, TIMER0/TIMER1 by elapsed guest us
  (mtime delta), `uart_tick_cycles` / `pio_step_cycles` batched
  equivalents (idle PIO blocks accrue dividers arithmetically),
  `usb_step` looped per instruction; step_count still counts guest
  instructions (max-steps/poll cadences unchanged). Same method,
  this host under load ~19-24: littleos RV32 cooperative
  (-max-steps 30000000) 2.72s -> 0.92s wall; wifi_join_rv32 reaches
  `JOIN DONE` (IP 192.168.4.2) at budget 256 and timed out without
  it at budget 1 in the same wall bound; pio/dma/timer/usb/
  dualcore RV32 sweep guests still pass. The ARM cooperative loop
  is the analogous remaining 1-insn-per-core-per-iteration path in
  this tree (a batched bind quantum landed in the main tree needs
  the same catch-up servicing for PIO-paced guests — see
  `pio_step_cycles`); native cooperative remains far from 1.0x
  realtime against the 125/150 MHz guest clocks; the ~1x paced
  figures above are the WASM block/JIT paths.
- Engine process RSS (node, wasm module + one boot): ~90–160 MB.
  Full simulator page + Pico run in Chromium: ~0.8 GB renderer
  (watchdog-observed) — within the ≤512 MB engine / ≤2 GB page
  budgets. Fine-slice edge replay caps per-slice work at 512
  instructions; edge ring is fixed 8192 entries with drop-oldest.

## Campaign fw3 — pico-examples/SDK-test differential tranche (2026-12-16)

Worktree `wt-pico-fw3` @ e82e101 (baseline suite 920/920), native
builds `-j2`, all firmware runs sequential and `timeout`-bounded.
Verbatim ports taken from the main checkout's uncommitted tree
(verified byte-identical by diff after applying): ROM GP/LP/RB/
version-byte + V2 soft-float tables + reset_usb_boot park
(`src/rom.c`, `include/rom.h`, `src/rp2350_rv/picobin.[ch]`,
`src/rp2350_rv/rv_bootrom.c`, `include/rp2350_rv/rv_bootrom.h`),
XIP-stat/cache counters + PSRAM subword + SHA aliases
(`src/membus.c`), SHA-256 CSR datasheet bits (`src/devtools.c`,
`include/devtools.h`), Thumb-2 negative-offset literal loads +
VCVT rounding family (`src/thumb32.c`), PL022 CR1 loopback
(`src/spi.c`, `include/spi.h`), RP2350 DMA global offsets + paced
HSTX/DMA-timer beats (`src/dma.c`, `include/dma.h`), cooperative
PIO/UART/USB cycle pacing + WFE SysTick + `-sdcard-cs`
(`src/cpu.c`, `include/emulator.h`, `src/main.c`), SD always-real
CRC16 + CS-pin override + PIO-SPI SD bridge (`src/sdcard.c`,
`include/sdcard.h`, `src/pio.c` SD parts). Corresponding main-tree
tests ported (22 net new); excluded with their source ports:
STSAFE perso + wrap-model test update, USB guest-host keyboard,
RV Zcb/clocks-selected, truncated-UF2 warning. Suite after ports:
942/942.

Firmware (pico-examples @0d62f75 + pico-sdk 2.3.1, source builds in
`~/.tmpbuild/campaignB`; SDK tests via wrapper project): PASS —
`dma/hello_dma` (RP2040 + RP2350, prints DMA-copied text; also ELF
path), `dma/sniff_crc` (RP2040 + RP2350, `CRC32 check is good`;
also `-jit`), `flash/program` (`Programming successful!`),
`timer/hello_timer` (default clock and `-clock 125`),
`watchdog/hello_watchdog` (Clean boot → updates → watchdog reboot
loop), `clocks/hello_48MHz`, `clocks/hello_gpout`,
`clocks/hello_resus` (after fixes below), `multicore/multicore_fifo_irqs`
(threaded `-cores 2` and cooperative, 123/321 both),
`multicore/multicore_runner` (Factorial/Fibonacci via core1 FIFO),
`pio/hello_pio` (pin-25 toggling in VCD after SM_INSTR fix below),
`pio/squarewave` (GPIO0 VCD toggles), `pio/ws2812` (pattern loop +
1.39M pin-2 VCD transitions after SM_INSTR fix),
`gpio/hello_gpio_irq` (scripted GPIO2 edges via `-script`),
`uart/hello_uart` (`AB Hello, UART!`), `rtc/hello_rtc` (datetime
increments correctly at fast-forward clock), RP2350 `sha/sha256`
(digest matches hard-coded expected; DMA and non-DMA 1MB NIST),
SDK `pico_stdlib_test` PASSED (after reverse32 fix below),
`pico_time_test` PASSED at `-clock 125` (fails its ordering check
at default `-clock 1` — same fast-forward handler-cost artifact
class as pico-spec/C64), `pico_sync_test` PASSED at `-clock 125`
(after WFE fix below; waits 3/2/2 per core). RUNS-partial:
`usb/device/dev_multi_cdc`, `usb/device/dev_hid_composite`
(enumeration starts, loop runs, no host data observable headless),
`usb/host/host_cdc_msc_hid` (banner + enumeration; guest-as-host
device mount never completes — known gap, sibling USB-host work),
`multicore/multicore_doorbell` (RP2350): IRQ26 handler runs and
clears bells (env trace), but the guest deadlock is its own -O3
codegen — `tight_loop_contents` is empty and `exit_core0` is
non-volatile, so core1's wait compiles to load-once + self-branch
with no reload; identical on silicon, not an emulator bug.
BLOCKED-HARDWARE: `i2c/slave_mem_i2c` (needs SDA/SCL jumper wires
between the two on-board I2C buses; master correctly times out
with "Couldn't write to slave, please check your wiring!"),
`spi/spi_master_slave` (two wired RP2040s per README).
`dma/channel_irq` PASS after reload fix below (handler ×9101,
pin-25 PWM toggles). No `i2c/i2c_dma` or `pio/usb_hid` exists at
this pico-examples commit; RP2350 `bootloaders/encrypted` remains
BLOCKED (signed images / pick-A-B per Campaign A).

Emulator fixes landed by this tranche (each with a regression
test that fails pre-fix, verified by flipping the fix off):
1. **PIO SM_INSTR executes immediately** (`src/pio.c`): writes were
   latched to the next `pio_step`, so SDK `pio_sm_set_pins/pindirs`
   helpers (temporary PINCTRL → SM_INSTR exec → restore PINCTRL,
   all in one CPU quantum) ran under the restored PINCTRL
   (SET_COUNT=0) and silently dropped pin/direction writes —
   WS2812 pin 2 OE never set (VCD: 1 transition), hello_pio pin 25
   likewise. Datasheet: "Write to execute an instruction
   immediately". Stalling forced instructions still latch for
   stepper retry; OUT EXEC latches untouched. Test:
   `test_pio_instr_write_immediate_under_temp_pinctrl`.
2. **DMA TRANS_COUNT reload on trigger** (`src/dma.c`): the
   synchronous completion path zeroed the live counter and the
   trigger path never copied reload→live, so channels retriggered
   by a bare READ_ADDR write (SDK restart idiom) ran exactly once
   (dma/channel_irq: 1 DMA run in 10s). Now mirrors the paced
   path's reload model; RP2350 MODE bits survive completion.
   Test: `test_dma_retrigger_uses_reload_count`.
3. **ROM reverse32 returns 0 → real bit reversal** (`src/rom.c`):
   stub at 0x03A0 was `movs r0,#0`; SDK `__rev` dispatched there
   always returned 0 (pico_stdlib_test checksum 2611007 vs
   hardware 1475508680). Native intercept now bit-reverses r0
   (REV alone is only a byte swap). Test: `test_rom_reverse32`.
4. **CLK_SYS RESUS + PLL LOCK semantics** (`src/clocks.c`,
   `src/timer.c`, `include/clocks.h`): RESUS_CTRL/STATUS/INTE/INTS
   were dropped/read-0 and PLL_CS.LOCK was hardwired 1 (SDK
   pll_init early-returned after pll_deinit, leaving PLL dead).
   Minimal detector: ENABLE+TIMEOUT stored, PLL_SYS power-down
   under clk_sys-from-PLL schedules expiry (timeout clk_ref
   cycles, 1µs floor), on expiry RESUSSED sets, clk_sys forced to
   clk_ref, CLOCKS_IRQ signalled when INTE allows; CLEAR bit
   clears STATUS. PLL_CS.LOCK now reads 0 while PD/VCOPD set
   (three pre-existing tests asserting reset LOCK=1 updated to
   power the PLL first). Tests: `test_clocks_resus_pll_powerdown`
   (+ updated `test_pll_sys_lock`, `test_pll_usb_lock`,
   `test_rv_clocks_pll_sys`).
5. **No spurious WFE wakeups while a TIMER alarm is armed**
   (`src/cpu.c`): the cooperative FF path woke parked cores every
   ~5ms of fast-forwarded time (liveness hack). With an alarm
   armed the FF chunk already lands on the deadline and the IRQ
   wakes the core — silicon has no spurious wakes, and
   pico_sync_test counts them (7 observed, ≤5 expected). Gate
   added (`!timer_state.armed`); unarmed waits keep the safety
   wake. Test: `test_coop_wfe_no_spurious_wake_with_armed_alarm`.
6. Env-gated diagnostics (no behavior change when off):
   `PICOEMU_SIO_TRACE` doorbell events in `src/membus.c`,
   `PICOEMU_RESUS_TRACE` in `src/clocks.c`.

Suite: 920 baseline → 942 after ports → **947/947** final
(5 new tests: SM_INSTR immediacy, DMA reload, ROM reverse32,
RESUS/PLL-LOCK, WFE gating; 3 PLL-LOCK tests retargeted to
silicon reset state).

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
