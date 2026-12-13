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
| PIO (SM0–3 ×2 blocks) | ✅ | ✅ | ✅ |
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
| OTP (one-time programmable) | ❌ | ✅ | ✅ |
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
| CoreSight ETM trace generation | N/A | ✅ | ✅ |
<!-- chip-matrix:end -->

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
| RP2350 (RISC-V) | Hazard3 RV32IMA(Zicsr) ×2, 520 KB SRAM | Alternate personality of the same silicon; `arch=rv32` board attr. |

Every chip starts the way real silicon does: the bootrom image loads from
flash (UF2/ELF), the vector table from flash[0] is honoured, and app code
runs from SRAM/flash as linked. Firmware that relies on absolute-address
RP2350 “pad” blocks is handled by the UF2 loader (skipped, bounds-checked).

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
  layer for the RP2350 memory map.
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
  `TRIGGER` is set.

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
  instead of overwriting/NAK-ing them.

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
  FCS compute/verify when negotiated (§3.3.5, corrupt FCS dropped)
  and Extended Window Size ≤63 (option 0x07; >63 rejected — needs
  Extended Control Field). Enhanced Setup/Accept Synchronous
  Connection (0x043D/0x043E, BT5 coding formats) creates/modifies
  eSCO links with Air_Mode reporting, and SCO data relays between
  instances (op 0xC3 on 0x88B7). Residual limits: FCS is computed
  over this model's literal ACL framing (length-field convention),
  mode-1 idle monitor S-frames and the §5.4 mode-precedence
  reconfiguration dance are not generated, enhanced-sync ack is
  Command Complete (spec: Command Status), and sniff anchor phase
  is recorded against the virtual slot clock (no master CLK).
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
  return 0. Direct-mode PSRAM identification follows the SDK
  auto-detect stream (READ_ID 0x9F → KGD 0x5D at rx[5], EID at rx[6]
  by size: 2 MiB/4 MiB/8 MiB/16 MiB encodings), and SPI-mode
  read/write (0x03/0x02) stream against the backing store. Boards
  wiring PSRAM chips to a PL022 SPI bus with GPIO chip-selects
  (e.g. pico-linux: SPI1, CS GP21/GP22, 2×8 MiB, also bitbanged-GPIO
  variants) are served by a PL022-attached device sharing the same
  backing store (`PICOEMU_PSRAM_SPI/CS1/CS2/CK/TX/RX` env);
  verified end-to-end by that firmware (PSRAM init + kernel image
  load from SD). PSRAM contents persist in save-states (`PSRM`).

## Flash / UF2 loading

- UF2 loader bounds-checks every block (magic, payload ≤256 B page,
  256 B alignment, target inside flash with overflow-safe arithmetic);
  RP2350 Absolute pad blocks are skipped. ELF loader checks program-header
  table and segment file ranges against the file size and validates
  destination regions before copying.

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
  the spinlock block). RP2350 erratum E2 aliasing and the NS SIO
  bank are not emulated; the RV hart-launch mailbox register still
  shares SIO+0x1C0 with TMDS_CTRL (documented compatibility).

## DMA

- 12 channels used on RP2040, 16 on RP2350 (upper channels unused on
  RP2040): chained transfers, pacing/DREQ sources, byte/half/word
  widths, ring wrap.
- **Sniffer** CRC32 / CRC32C / CRC16 calculation over transferred data.
- Optional timing charges (DMA/XIP) behind the cycle model; streaming
  SPI-RX DMA is byte-paced (see SD limitation note below).

## Security blocks (RP2350) + SYSINFO/OTP

- **TRNG** (`devtools.c`): functional entropy block feeding the
  EHR registers (xorshift128+ stream in this model), routed on the ARM
  membus and on the RV32 peripheral layer.
- **SHA-256 accelerator** (`devtools.c`): register-level hash engine
  with digest readout, routed on both paths.
- **SYSINFO**: chip ID / platform / ROM gitref readback on all three
  personalities (RP2040 values in RP2040 mode, RP2350 in RP2350 mode).
- **OTP**: programmable OTP data window (unprogrammed = all-ones) on
  the RP2350 paths. The RP2040 ❌ is permanent, not a missing model:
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
  (hart modelled as Non-secure privileged; denied accesses read 0 /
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
    datasheet encodings), canary formula from datasheet snippet,
    delay abandonment by interrupts unmodelled. RV32 cores have no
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
  A-Sync, Trace Info, Long Address (IS1, branch-broadcast for taken
  targets), Atom Format 1 (E/N), Exception + Exception Return
  (RV32 traps mapped from mcause), Cycle Count Format 1 (when
  TRCCONFIGR.CCI set, incl. U=1 unknown-count after overflow),
  Timestamp packets (TRCCONFIGR.TS + TRCTSCTLR event + TSGEN),
  Discard/overflow-resync, periodic A-Sync (TRCSYNCPR), formatter
  FSYNC/HSYNC/TraceID words (TPIU FFCR-gated), dual-core funnel
  arbitration at packet boundaries, stall-on-FIFO-full
  (TRCSTALLCTLR), and ROM-intercept/WFI retirements — verified by
  independent test-side decoders over branches, SVC, guest
  STR-enable, overflow resync, RV ECALL, formatter/timestamp
  streams, stall/resume, and dual-core demux. Residual subset
  limits: Short/Exact compression and Atom F2 batching only in the
  TRCCONFIGR.BB=0 profile (BB=1 broadcasts Long/F1), Atom F3–F6
  and context/event/data packets not generated, no full 16-byte
  formatter framing/CSPSR repacking (32-bit-word FIFO capture;
  FSYNC/HSYNC/TraceID markers instead). The GDB stub above remains
  emulator-side.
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
  driven from the guest's GPIO (pin-scoped watch), R1 responses carry
  the spec fill byte, CMD12 stops multi-block streams mid-flight,
  CMD59-gated real CRC16-CCITT data blocks, and SPI-RX DMA is
  streaming (byte-paced) rather than snapshot-at-trigger. Diag guest
  `test-firmware/arduino/sdfatdiag` mounts + reads (MOUNT-OK,
  READ=23); raw-protocol cells remain green. Note the SdFat sketch
  clocks **SPI0** — with the native runner use `-sdcard-spi 0` to
  attach the card to the bus the firmware actually drives. **Writes
  persist** (CMD24/CMD25): the card skips 0xFF fill bytes while
  waiting for the data token, blocks land in the image and flush
  atomically (verified live: PicoNES creates `/SAVES` in a FAT32
  image that survives the run).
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
  Thumb ADD-high PC-operand (+4) semantics fixed). Minor: one guest
  soft-reboot after the first prompt on console EOF, and interactive
  shell input is unverified.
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
  5M steps with no BKPT panic (no banner yet — that is gated on the
  USB CDC path, unchanged). On RP2040 USB
  enumeration completes every transfer (enum=17, ctrl DONE incl.
  SET_CONFIGURATION and CDC line coding in 19/19 traced runs; the
  earlier ctrl=3 stall does not reproduce on current main), but the
  app then idles (both cores in FreeRTOS idle/WFE) with no CDC
  traffic, so the `# MC V1` banner is not yet reachable.
- **XIP-SRAM window UF2 blocks are rejected**: canonical SRAM-target
  UF2s load and boot (pico2-debug included); blocks targeting the
  XIP-SRAM windows (0x15000000 RP2040 / 0x13FFC000 RP2350, e.g.
  pico-debug-maxram) are still rejected by the loader.

## Performance baselines (measured 2026-12-12/13, host node, engine wasm only)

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
