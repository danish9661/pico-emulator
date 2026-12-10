# Pico-emu RP2040/RP2350 Emulator - Changelog

## [Unreleased]

### Performance - JIT fused counted loops, precomputed cycles, 256-instr blocks

- Fused counted-loop fast paths in the block-cache JIT: register
  countdown (`SUBS Rd,#imm; Bcc`) and memory-counter
  (`LDR/STR [SP]; ADDS; CMP; Bcc`) loops execute in one C loop
  with shadowed state, committing at exit.
- Per-block cycle costs precomputed at compile time (no
  per-instruction LUT branches in the hot loop).
- JIT_BLOCK_MAX_INSN 64 -> 256.
- DMA transfers charge start+beat latency; XIP reads charge
  access latency (`timing_advance_cycles`).
- WASM: `jit_init()` at boot, `_picoemu_jit_stats` export,
  ARM peripheral ticks batched per 64 instructions, and the
  step loop now binds core context once per 64-instruction chunk
  (was per-instruction via `cpu_step_core`, a ~2.5x wasm tax on
  both paths). Adaptive JIT gate stands the block cache down
  when average executed block length is too short to pay
  (threshold stricter under WASM). Measured in Node against the
  browser module: interpreter ~75 -> ~149 MIPS after the bind
  fix; JIT wins on loop-heavy code, stands down on branchy OS
  code (littleos) where blocks average ~3 insns. RV32 wasm path
  batches PIO/USB/UART (64), CLINT tick/check (16) and board
  polls (4096): littleos_riscv 0.24x -> 0.47x realtime,
  hello_rv32 0.26x -> 0.59x at 1x. RV32 block runner
  (`rv_run_block`: fused addi/branch countdowns, inline fast
  path for hot compressed/OP-IMM/OP/BRANCH/LOAD/STORE/JAL ops
  with direct SRAM fetch, SRAM fast paths in access wrappers,
  WFI fast-forward in the wasm loop) lifts native RV32
  ~38 -> ~100 MIPS and wasm hello_rv32 to 0.80x; littleos_riscv
  (CSR/timer-heavy, mostly fallback decode) sits ~0.5x at 1x/2x
  throttle pending a predecoded-dispatch refactor. Follow-up:
  predecoded icache dispatch landed (class+fields at insert,
  SYSTEM/CSR fast path via rv_csr helpers, C.JAL/C.J classes),
  TIMER0/TIMER1/UART windows hoisted in rv_mem_*, ROM
  memcpy/memset intercepts bulk-optimized — littleos_riscv now
  reaches its prompt natively; sustained wasm throughput for
  this guest remains ~0.3-0.5x pending trap-rate profiling.
  Board matrix (1x): M0+
  littleos 1.19x, M33 littleos 0.92x, MicroPython 1.01x,
  hello_usb 1.19x; SPI-polling eth guests stay interpreter-bound
  at 0.3-0.6x (same ratio natively).
Bench (tests/benchmark.c): ICache+JIT 125 -> ~840 MIPS
(fused loops), i.e. ~6.7x real-time headroom at 125 MHz on
compute-bound code; 2x (400M cycles/s) needs 400 MIPS and is
within reach on loop-dominated workloads.

### Added - generic USB host emulation (class pumps)

The emulator-as-host backend is now device-agnostic: the guest
config descriptor is parsed into an endpoint registry and
endpoints are serviced generically by interface class (CDC data
keeps the stdio bridge). New: HID boot keyboard reports from
scripted keystrokes (`-usb-keys "text"`, press/release reports,
GET/SET_PROTOCOL/IDLE class requests) and MSC Bulk-Only
Transport against a host file (`-usb-msc <file>`: INQUIRY,
READ CAPACITY, READ(10)/WRITE(10), CBW/CSW with tag echo).
Vendor/other classes get opaque loopback queues. Guest USB
host stacks (TinyUSB host) now enumerate and transfer against
any of these device personalities. Verified:
`test_usbhost_registry_and_hid`, `test_usbhost_msc_bot`.

### Added - TICKS counters, DMA sniffer CRC, OTP storage, stub windows

- TICKS (RP2350): eight 1MHz generators now actually count from
  emulated time (CTRL enable + COUNT_WIDTH mask, COUNT_L/H,
  CYCLES readback) instead of returning static configured values.
- DMA sniffer: SNIFF_CTRL.CALC engines (CRC32 / CRC32C /
  CRC16-CCITT / CRC16-XMODEM) now feed every transferred word;
  SNIFF_DATA holds the running result (Python-reference verified).
- OTP: programmable storage (erased 0xFF, write-once AND bits,
  unique-ID helper) instead of constant blank reads.
- ACCESSCTRL / GLITCH_DETECTOR / CORESIGHT windows: readback
  register models instead of membus discard stubs.

### Added - opt-in bus faults (-busfaults)

Unmapped accesses optionally raise BusFault (BFAR/CFSR recorded;
HardFault escalation on M0+). Off by default for guest
compatibility; enable with `-busfaults` for debugging.

### Added - save-states (-save-state / -load-state)

Full machine serialization in a chunked PES1 format (CPU cores,
RAM, flash only when dirty, timer/DMA/NVIC/UART/SPI/I2C/PWM/GPIO/
XIP SRAM): `savestate_save/load` API + file I/O, ~550KiB states.
Round-trip verified (`test_savestate_roundtrip`).

### Improved - timing fidelity

`timing_advance_cycles()` hook; DMA transfers charge start +
per-beat latency; XIP flash reads charge access latency. PIO
clock-divider phase verified against hardware-checked sequences
(existing tests guard it).


### Fixed - AuthReq bit mapping (bonding 0x01 / MITM 0x04 / SC 0x08)

SMP AuthReq was decoded with the SC bit as 0x20 (actually CTKD) and
bonding gated on 0x04 (MITM). Corrected to the wire values
(btstack `SM_AUTHREQ_*`: bonding 0x01, MITM 0x04, SC 0x08):
responder mirrors SC only when the peer sets it, bond store gates
on the bonding bit, initiator requests SC with 0x08. Legacy c1
vectors and SC DHKey Checks recomputed (LTKs unchanged). Without
this, real SC peers (AuthReq 0x09) never negotiated Secure
Connections with the internal responder.

### Added - SMP OOB association (legacy TK + SC Ra/Rb)

Out-of-band pairing is honoured when the peer sets the OOB flag
(Pairing Req/Resp byte 2) and OOB data is configured
(`bt_smp_test_set_oob_tk` / `bt_smp_test_set_oob_random` /
peer-random/confirm hooks; preserved across link alloc + pairing
resets like the passcode). Legacy: TK comes from the OOB channel,
OOB flag mirrored in Pairing Response. SC: no SMP Confirm/Random
rounds — confirms verified from OOB-delivered values, nonce slots
take Ra/Rb so f5/f6/g2 use them in place of Na/Nb, and f6 `R` is
the sender's OOB random (btstack `sm_ra`/`sm_rb` semantics).
Verified vs independent Python vectors:
`test_smp_oob_legacy`, `test_smp_sc_oob_pairing`.

### Added - file-backed SMP bond persistence

Optional persistent bond store (`-bond-file <path>` or
`PICOEMU_BONDS` env, native builds): bonds saved on
store/forget and loaded at init (`PEB1` format: addr+type+LTK+
EDIV+LRAND per peer), surviving process restarts. Unset =
previous in-session behaviour; WASM remains in-session.
`test_smp_bond_file_persistence` (532/532).

### Verified - physical hci0 + VHCI backends live E2E

Root-session verification (2026-12-09): physical Foxconn `hci0`
via `bumble-hci-bridge hci-socket:0` (adapter powered off/on
around the test) and kernel VHCI via Bumble's `vhci` transport +
controllers app (`hci-socket:1`, `btmgmt power off`, bluetoothd
stopped during test) both carry the RV32 BLE guest to
`ADV-OK`/`LISTEN` with real SUCCESS completions. Fedora bluez
ships no `btvirt`/`hciconfig`; Bumble transports used directly.
NETWORKING.md backend table updated. Zephyr `native_sim`
completed the same day as a controller backend via the
`bluetooth/hci_virt` sample (LL_SW split controller, HCI over
Unix socket) on BabbleSim (`bs_2G4_phy_v1` + handbrake):
RV32 guest reaches `ADV-OK`/`LISTEN` through it; recipe in
NETWORKING.md.
Dead-server DHCP retransmit stall root-caused to the Arduino
W6300lwIP library (timeouts processed only on INT/poll activity
on INT-wired boards) — identical on real hardware, emulator
alarm/async machinery verified by probes. Completed by fixing
the in-repo guest: `ethdhcp6300.ino` now pumps
`sys_check_timeouts()` from its loop, retransmitting with
correct backoff against a silent peer while DORA stays green;
rebuilt `web/ethdhcp6300_arduino.uf2` (+pico2). See
NETWORKING.md.


### Added - SMP Secure Connections pairing (P-256 ECDH)

The CYW43 BT responder now also terminates LE Secure Connections
pairing on CID 6: P-256 ECDH (µECC-style field arithmetic in
`src/cyw43.c`, NIST-vector verified), Public Key exchange (0x0C),
Confirm/Random via f4 (Just Works / Numeric Comparison, one round;
Passkey Entry, 20 rounds of f4 with per-round passcode bits in Z),
DHKey Check (0x0D) via f6, and MacKey/LTK derivation via f5 — all
with real multi-block AES-CMAC (`aes_cmac_chain`, RFC 4493 vectors
at the 32B/53B/65B input lengths). SC is negotiated only when the
AuthReq Secure-Connections bit (0x20) is set on both sides; legacy
pairing is unchanged otherwise. Byte orders follow btstack's
internal representation (big-endian key halves into f4/g2, BE
DHKey into f5, R = 0^128 in f6 non-OOB), cross-checked against
btstack's `sm.c` and independent Python reference vectors
(cryptography + CMAC): wire Confirms, DHKey Checks, LTK and the
Numeric Comparison value (g2) all match exactly. Invalid peer
public keys (off-curve, zero, echo of our own — CVE-2020-26558)
and bad Confirms/DHKey Checks are rejected with Pairing Failed.
The Numeric Comparison value is exposed to tests via
`bt_smp_test_get_nc_value`. Also fixes a real bug the multi-block
CMAC exposed: a complete final block was double-encrypted instead
of XOR-K1-then-encrypt (f5 salt is exactly 32B). Verified:
`test_smp_cmac_chain`, `test_smp_sc_pairing`,
`test_smp_sc_passkey`, `test_smp_sc_rejects` (529/529).


### Fixed - HCI Command Complete status byte + per-link PHY handling

`cyw43_bt_cmd_complete()` hardcoded status 0 and placed caller bytes
after it, so the vendor-FCD2 and PHY callers that passed a status byte
as a param silently reported success on the wire. New
`cyw43_bt_cmd_complete_st(op, status, params, plen)` routes those
callers correctly. PHY state is now per-connection (0x2032
ALL/per-link semantics, 0x2030 Read_PHY echoes the link's values,
invalid PHYs rejected with 0x12) and Read_Maximum_Data_Length honours
a suggested default from 0x2022. New `test_hci_phy_and_datalen`
(523/523). Test counts refreshed to 522 in README/AGENTS/docs/web
(523 with the PHY test).

### Added - SMP legacy pairing (CID 6 responder)

The internal CYW43 BT responder now terminates LE legacy pairing on
CID 6 (previously unrouted — SMP PDUs were dropped): Pairing
Request/Response, Confirm, Random, Encryption Info, Master/Identity
Info handling, with real AES-CMAC c1/s1, STK and LTK derivation
(rfc4493-verified CMAC, LTK cross-checked against an independent
Python implementation). Handles both roles (responder on peer
Request, initiator on peer Response), passkey (fixed 6-digit value,
`bt_smp_test_set_local_passcode`) and Just Works (zero TK), bad-confirm
rejection (Pairing Failed 0x04), and the HCI side:
`LE_Start_Encryption`, `LE_Long_Term_Key_Request_Reply/Negative_Reply`,
Encryption Change, Pairing Complete. Transport: internal loopback
(B2H), external H4 (JS uplink), and SMP PDUs tagged 0xF2 over the
0x88B6 room bus. Secure Connections is claimed separately below;
OOB association and file-backed bond persistence are claimed
separately below.
Address types are now honored in c1: peer type from the LE Connection
Complete (external H4), local type from the random-address state,
snapshotted per link at connect (`smp_ia`/`smp_ra`/`smp_iat`/`smp_rat`,
preserved across SMP resets). Bonding now persists per peer identity
address within a host session (LTK/EDIV/LRAND store, restored on
reconnect; `test_smp_bond_persistence`). Verified:
`test_smp_legacy_pairing`, `test_smp_wrong_confirm_rejected`,
`test_smp_random_addr_pairing` (524/524).

### Added - HTTPS/TLS guest proof (BearSSL through the unified gateway)

New Arduino-Pico sketch `test-firmware/arduino/tlshttps/` (FQBN
`rp2040:rp2040:rpipicow` — the plain-`rpipico` build silently lacks the
CYW43 driver and never joins; verified) plus a self-signed one-shot
server `test-firmware/tls_server.py`. Verified live:
`TLS-IP=192.168.4.2` → `TLS-CONNECTED` → `TLS-DATA:...HTTPS` →
`TLS-DONE`, server saw `GET / HTTP/1.0`. Certificate validation is
skipped (`setInsecure()`), so this proves end-to-end TLS transport
(guest BearSSL/lwIP through gateway DHCP/NAT), not PKI validation.

### Added - ENC28J60 Ethernet module (pico-enc board)

New register-level ENC28J60 model (`src/enc28j60.c`, `-board pico-enc`):
SPI control-register ops with ECON1.BSEL banks and MAC/MII dummy-byte
reads, 8K packet RAM with the RX ring ([next][RSV len+status][frame]
[CRC], even-total padding so guest read pointers land on `_next`),
EPKTCNT/PKTDEC accounting, ERXFCON filtering, TX control byte + TSV,
DMA copy, and the internal PHY over MII (link up, full duplex). It is a
raw MAC, so every frame rides the same vnet/gateway bus as CYW43/
W5500/W6300. Proven end-to-end with the real Arduino-Pico lwIP driver
(`test-firmware/arduino/encdhcp/`, `ENC28J60lwIP`): DHCP DISCOVER ->
OFFER -> REQUEST -> ACK, guest prints `conn=1 ip=192.168.4.2`. Sweep
adds `ethdhcp_enc{,_pico2}.uf2` (offline marker `ETH-BEGIN-OK`). New
unit test `test_enc28j60_spi_and_vnet` (519/519). LAN8720 stays
unmodeled: it is a PHY-only part needing an RMII MAC the RP2040/RP2350
silicon does not have (real Pico Ethernet boards use W5500/W6300/
ENC28J60 or USB adapters).

### Fixed - RP2350 eth guests: SIO alias offsets (8 sweep failures)

Every M33/RV32 eth sweep guest failed `ETH FAIL VERSION` while the M0+
builds passed. Root cause is in the GUESTS, not the W5500/W6300 models:
the RP2350 SIO inserts GPIO_HI_OUT/HI_OE at 0x14/0x34, so OUT_SET /
OUT_CLR / OE_SET are 0x18 / 0x20 / 0x38 (RP2040: 0x14 / 0x18 / 0x24),
but the eth guests used the RP2040 offsets on all three arches. On
RP2350 the CS write landed on HI_OUT (pins 32-47), CS never asserted,
the board saw no SPI frame and VERSIONR read 0xFF. Fixed in
`gen_eth_dhcp.py` and `gen_eth_dhcp6300.py` (ARM `#ifdef RP2350` block +
the RV32 alias lines), then regenerated the dhcp/http/6300 sources and
UF2s. Verified: all 12 eth guests reach `ETH MACRAW-OK`; M33 `eth_dhcp`
completes full DORA against `dhcp_peer_test.py` (`ALL DHCP CHECKS
PASSED`); **full firmware sweep 71/71** (was 63/71). Also made the
W5500 SPI byte trace runtime-switchable (`PICOEMU_W5500_TRACE=1`,
formerly `-DW5500_SPI_TRACE`) and added CS/RST edge logging.

### Added - BLE 128-bit UUIDs + extended advertising over rooms

- Guest GATT rows can carry 128-bit UUIDs (`bt_gatt_register_attr128`,
  WASM export `picoemu_gatt_register_attr128`). Find Information answers
  format 0x02, Read By Type / Read By Group Type / Find By Type Value
  match a 2- or 16-byte requested type, and service-group detection
  accepts the 128-bit base form. New `test_gatt_uuid128`.
- Advertising data beyond 31 bytes now rides the existing 0x88B5 room
  frame (dlen up to 251). A scanning peer that enabled extended scanning
  (HCI 0x2042) receives a real LE Extended Advertising Report (0x3E
  subevent 0x0D); legacy-only scanners keep the 31-byte LE Advertising
  Report, so no room protocol change and no regression for old guests.
  New `test_cyw43_ext_adv_room` (517/517).

### Added - WiFi join passphrase check + configurable fake AP list

The CYW43 model used to accept every join: the driver's
`WLC_SET_WSEC_PMK` passphrase was ignored and `WLC_SET_SSID` always
queued success events. Now each fake AP carries an expected password
(defaults: Pico-emuNet/PicoTestAP = `testpassword`, OpenNetwork = open),
the PMK ioctl is recorded, and a secured join with a wrong/missing
passphrase queues AUTH-failure + DEAUTH(reason 2) + SET_SSID-failure
events instead of AUTH/LINK/KEYED. The pico-sdk driver turns those into
`CYW43_LINK_BADAUTH`, so `cyw43_arch_wifi_connect_timeout_ms()` returns
an error instead of a phantom success. `-wifi-ap
SSID[:auth[:channel[:password]]]` adds APs from the CLI
(`cyw43_add_scan_result_ex` is the C API). Verified: RV32 join guest
with the passphrase patched to a wrong one prints
`RV32 JOIN err=-8 status=-1` + `RV32 JOIN FAIL`; unpatched still
`IP=192.168.4.2` + `JOIN DONE`; `wifi_scan.uf2` lists the CLI-added AP.
New test `test_cyw43_wifi_join_auth` (515/515).

### Changed - BLE responder: real capacity + AES LE_Encrypt

The internal CYW43 BT responder was sized for the demo DB
(4 links / 16 attributes / 32-byte values / ATT MTU 64). It now holds a
btstack-sized table: **8 LE links, 64 attributes, 128-byte values**
(register, notify/indicate, prepare/execute and read paths), and
**ATT MTU 247** (MTU exchange answer, response buffers, long reads and
writes). `LE_Encrypt` (HCI 0x2017) is no longer 16 zero bytes: it is a
real AES-128-ECB (FIPS-197) with a computed S-box, verified against the
FIPS-197 test vector (`test_hci_le_encrypt_aes`). New
`test_gatt_db_capacity` registers 40 attributes with 100-byte values,
re-links, and reads one back over ATT. 514/514 native; BLE guests
re-verified (M0+/M33 `ble_adv` LISTEN, RV32 `GATT-DONE`). Still stubbed:
PHY behavior (values acked only); see the SMP entry above.

### Changed - vendored gateway is now the unified gateway on :5030

`openhw-studio-gateway/` (5090) replaced by `openhw-unified-gateway/`
(upstream OpenHW-Studio/unified, commit `2d8edcc`): one Go binary for
ESP32 + STM32F4 + Pico/RP2350 — same `/api/network-gateway`,
`/api/ble-gateway`, `/api/thread-gateway` routes and `?sessionId=`
rooms, same Pico NAT64/DNS64 + NDP/RDNSS (`nat64.go`/`icmpv6.go`
carry over), plus ESP32 Soft-AP virtual stations (`vsta.go`),
handcrafted `fd00::1` IPv6 realm, ESP-NOW hub, CoAP UDP forwarding,
additive TLS/WSS listener, and a BLE-room broadcast mode
(`?sessionId=` on `/api/ble-gateway`; no `sessionId` still forwards
H4 to Bumble on `:9544` — that is the Pico path). Pico-relevant
fixes carried in: DHCP lease now advertises the gateway resolver
`192.168.4.1` primary (was 8.8.8.8 only), room-aware ARP yields
`192.168.4.1` to a guest soft-AP instead of stealing it, and the
IPv6 realm split leaves `::`-sourced RS to the Pico path
(`fd00:4::/64`) untouched. All Pico-side gateway defaults move
5090 → **5030** (`web/index.html`, `web/cli.js`,
`web/gateway_bridge.py`, `docs/GATEWAY.md`, `docs/NETWORKING.md`);
run the unified binary with `GATEWAY_PORT=5090` if an old URL must
keep working. Vendored-source fixes: Dockerfile `PORT` → the
`GATEWAY_PORT` env the binary actually reads; nested `.git` and the
prebuilt `openhw-gw` binary dropped (rebuild via
`openhw-unified-gateway/start-gateway.sh`). Companion native fix:
`-net -net-peer` no longer forces a default TAP + sudo relaunch
(`src/main.c` — a peer uplink suppresses the implicit TAP unless
`-tap` is explicit), so the documented rootless gateway-bridge
path works as written. Verified: `go vet` + `go test ./...` in the
gateway, live `eth_dhcp` DORA through `gateway_bridge.py` into the
unified gateway, native suite unchanged.

### Fixed - PIO 3rd-word strand (SET dest map + JMP-dec preserve + reset leak)

Pushing [R,G,B] through a WS2812-style PIO loop stopped after 2 pushes:
FLEVEL `0x21` (TX stranded full, firmware wedged in `pio_sm_put_blocking`),
SM spinning its bit loop with `stalled=0`, RXF0 draining exactly [R,G] —
positionally (any 3rd word), deterministically, on first boot. Two
stacked stepper bugs, proven against the pico-sdk `pio_src_dest` enum
and a live Arduino-cell repro: (1) SET destinations were decoded as
0=PINS/1=PINDIRS/5=X/6=Y, but the silicon map is 0=PINS/1=X/2=Y/4=PINDIRS
— every real `SET X/Y` (e.g. the cell's `SET Y,23`, word `0xF057`) was
silently dropped, so the 24-bit loop counter never initialized; (2) `JMP
X--/Y--` decremented even when the jump was not taken (wrapping 0 to
`0xFFFFFFFF`), but silicon decrements only on take (SDK: "if scratch X
non-zero (and post-decrement X)") — the wrapped counter re-armed the
loop forever instead of falling through to the next pixel. A third,
independent leak amplified the same symptom across boots: WASM
`picoemu_reset()` reset only CPU cores while native `reset_cpu()`/reboot
runs `pio_init()`. Fix: correct SET map, take-gated decrement (all
in-tree SET users — tests, `ws2812_test.S`, `gen_rv32.py` ws2812 progdata
— moved from dest 5/6 to 1/2), `pio_init()` in `picoemu_reset()`
(PIO-only: full peripheral reset would undo the RP2350 ROM patch and drop
pre-reset SDD taps). Live proof: the cell now streams R,G,B continuously
(348 RX words, correct PULL-stall on empty TX). Locks:
`tests/e2e/pico-pio.spec.js` (+fixture), native
`test_pio_counted_loop_strand_geometry` + `test_pio_reset_clears_state`
(509/509, all WASM harnesses green).

### Fixed - M33 DSP multiply family complete (SMUL/SMLA/SMLAD/SD/W, SMMUL/A/S, USAD8)

The `0x3E380000` HardFault was one instance of a class: the decoder
only knew MUL/MLA/SMLAD/SMLSD shapes, and every other DSP multiply
(SMULBB/BT/TB/TT, SMLABB/…, SMLAD/X + SMLSD/X + SMUAD/X + SMUSD/X,
SMULW + SMLAW, SMMUL/R + SMMLA/R, SMMLS/R, USAD8/USADA8) fell into
`ldst_single` and could alias `Rt=15` into a wild PC load. All shapes
now decode (encodings verified against capstone, semantics against
unicorn as a differential oracle, vectors in `test_m33_dsp_*`; Q on
accumulate overflow; `Rd==15` declined). Residual FA–FF without a
decode faults loudly instead of misdecoding. Live proof: Adafruit
SSD1306 `display()` + 4-minute burn-in, zero faults.

### Fixed - M33 MicroPython RP2350 boot hang (IO_QSPI routing + STATUS model)

The real `micropython-rp2350-arm` image spun forever in a QSPI-timing
wait polling IO_QSPI SD1 STATUS OUTTOPAD (bit 9). On RP2350 that block
lives at `0x40030000`, but the bus routed it to the RP2040 BUSCTRL
stub (hard zero) — and IO_QSPI STATUS itself was a hard-zero stub.
Fix (`src/membus.c`): arch-aware routing (RP2350 `0x40030000` → IO_QSPI
model, real RP2350 BUSCTRL `0x40068000` → busctrl model; RP2040 path
untouched) + STATUS computed from pad control (OUTTOPAD/OETOPAD/
INFROMPAD; flash bus idles high). Live proof: stock image boots to
`MicroPython v1.28.0 ... Pico2 with RP2350` + `>>>` over USB-CDC.
New test: `test_ioqspi_rp2350_status` (routing both modes + overrides).

### Fixed - RV32 boot ebreak park (Hazard3 MEICONTEXT reset)
RV32 images died in SDK startup on `csrr a5,0xBE5` → NOIRQ check →
`ebreak` → trap park (`j .`, `mcause=3`). CSR `0xBE5` is Hazard3
**MEICONTEXT**, whose silicon reset is `0x8000` (NOIRQ, bit 15); we
returned 0 — and the header even had the address wrong (`0xBE6`,
unused). Fix (`rv_cpu.h`, `rv_cpu.c`): correct address + reset
`0x8000` (writes store through). Live proof: RV32_TICK image prints
`RV32_BOOT` + repeating `RV32_TICK` over UART0. New tests:
`test_rv32_tick_serial` (hand-encoded RV32 guest prints `RV32_TICK`
in-process) + `web/rv32_tick.uf2` sweep guest (`gen_rv32.py`).
MEICONTEXT NOIRQ/IRQ now tracks live CLINT state (lowest
enabled-pending number, `test_rv_meicontext_reset`).

### Added - PIO FIFO taps (`tx_push`/`rx_pop`/`state`)

`picoemu_pio_tx_push` feeds words TO a PIO program (I2S-out samples,
WS2812 pixels), `picoemu_pio_rx_pop` observes words FROM it (I2S-in,
captures), `picoemu_pio_state` reads pc + FIFO levels + stalled (any
out-param nullable; `-1` on bad index/full/empty). All three in the
WASM export list; `test_pio_taps` covers fill/full/state/empty.
FC/FD coprocessor residuals now decline loudly like FA/FB/FE/FF
(`test_m33_dsp_coproc_gap_loud`). M33 RP2350-MP USB-CDC input proven
in-harness (`test-wasm-mp2350.mjs`: `print(6*7)` → `42`); genuine
RP2350-ARM image vendored (`web[/firmware]/micropython_rp2350.uf2`
were mislabeled RP2040 copies).

### Fixed - eth boards detached by SDD re-provisioning (sweep 12x eth FAIL)

`sdd_init()` clean-slate detach (stale-context fix) runs in `main.c`
*after* `w5500/w6300_board_attach()`; both boards attach directly to
SPI outside the registry, so the detach wiped their callbacks and
every eth guest failed `VERSIONR` reads. Fix (`main.c`,
`picoemu_wasm.c`): re-attach enabled boards after SDD provisioning,
only onto empty slots (explicit `-sdd spimirror` keeps a claimed bus;
SD/eMMC still win). Verified: sweep back to 71/71.

### Fixed - PWM enable alias (CSR_EN runs the slice; tap reports enabled=1)

`picoemu_pwm_read` ANDed two independent states (CSR_EN + global EN
bit), so Arduino `analogWrite()` (SDK `pwm_init(..., start=true)`
sets **only** CSR_EN; the global EN register is never touched on
this path) reported `enabled=0` and the simulator LED stayed dark —
even though freq/duty were correct. Per the datasheet the global EN
register **aliases** the CSR_EN bits (one physical bit per slice):
`src/pwm.c` now syncs both directions (CSR writes update the EN bit;
EN-register writes drive CSR_EN, both chip layouts), and the tap
reports the CSR bit. Signature/units unchanged (Hz + basis points).
Verified: guest `analogWrite(16,192)` → `enabled=1`, duty 7529
(75.29%). New tests: native `test_pwm_en_alias` (both directions +
SET-alias) and `test-wasm-pwm.mjs` (direct-register + guest-driven
acceptance).

### Fixed - analogWrite hang (RP2040 ROM float table: version byte + 32-bit V1 layout)

Stock Arduino `analogWrite()` hung the M0 core before any serial
output (zero bytes, not even the pre-call print). Root cause, traced
via PC sampling + ELF disassembly + RAM-slot inspection: the ROM
model reported version 0 (`rp2040_rom_version()` reads **0x13**, we
planted 1 at 0x12), so the SDK's float init skipped its table copy
and every ROM-routed float op jumped to address 0, executing ROM
zeros as a NOP-slide inside `analogWrite`'s clkdiv loop. Fix, all in
the ROM model (`src/rom.c`, `include/rom.h`): report B0
(`rom_image[0x13] = 1`), plant the V1 content sentinels the SDK
asserts, and store **32-bit** stub addresses in silicon V1 order
(the SDK copies them word-wise; the old 16-bit layout made it
concatenate entry pairs into garbage pointers like `0x050B0508`,
then HardFault). Double table likewise (`0x0460`, stride-4 stubs at
`0x0560`); intercept index is now `(pc-BASE)/4`. Verified live:
Arduino `analogWrite(16,192)` sketch prints S/T over USB CDC, slice 0
shows CSR/TOP/CC/FUNCSEL correctly programmed, full float loops
terminate with sane scale (1020). New regression test
`test_rom_float_table_v1` (magic/version/table/functional FMUL).
Note: the first CDC byte pre-enum is still dropped identically in the
control sketch (pre-existing TinyUSB/model quirk, unrelated), and
`picoemu_pwm_read`'s A/B labels look swapped vs silicon CC halves
(runner-visible tap detail, left for the owner).

### Fixed - scan-bridge lockdown, ARM sleep wakeup (TIMER1), SDD re-provisioning

**Scan path: verified, no engine change** (`src/i2c_bitbang.c` untouched):
a native SIO-stimulus repro driving the exact MicroPython soft-I2C
sequence (START → addr → ACK sample → STOP, plus a full 0x08–0x77 sweep,
both chip modes, DW block enabled) proves scan probes already reach the
SDD callbacks via the GPIO bit-bang bridge — `0x3C` ACKs with
`START|0x3C, STOP` in the jsmirror ring, all other addresses NACK and
stay ring-silent (matching the DW abort path; zero-length DW writes are
register-invisible by SDK design, so `DATA_CMD` handling is deliberately
untouched). New regression tests `test_bb_full_scan` (112-probe sweep
finds exactly `[0x3C]`, guards tracker/pend exhaustion) and the DW
no-abort sanity. If live `scan()` still reports `[]`, the bridge is
exonerated — check runner-side mirror-attach timing vs. the scan.

**ARM sleep wakeup** (`src/picoemu_wasm.c`, `src/rp2350_rv/rp2350_periph.c`):
the browser ARM fast-forward block advanced SysTick/TIMER0/RTC but never
`TIMER1` (every other FF path — native, corepool, both RV loops — already
did), so TIMER1-armed alarm-pool sleeps could never fire their HW alarm
in-browser. Added the missing `rp2350_timer1_tick` plus a
`rp2350_timer1_next_wakeup_us` deadline folded into the FF chunk
(TIMER0-only chunking overshot TIMER1 alarms). If an alarm IRQ then
vectors into the M33 fault, that half belongs to the M33-fault
workstream.

**SDD re-provisioning** (`src/sdd.c`, `src/i2c.c`, `src/spi.c`):
`sdd_init()` now frees prior contexts and detaches bus callbacks
(`i2c_detach_all_devices`, `spi_detach_all_devices`) before clearing the
registry — repeat `sdd_add` no longer leaves orphaned entries ACKing.
New test `test_sdd_readd_detaches`. Boot/single-add behavior unchanged
(bit-identical with no `sdd_add`).

Verified: 497/497 unit tests (2 new), M0 `i2c/spi/adc/pwm_test.uf2`
green, WASM rebuild green. SPI/ADC/PWM taps untouched (already exported:
`_picoemu_spimirror_{pending,drops,pop,inject}`,
`_picoemu_adc_set/get`, `_picoemu_pwm_read`, `_picoemu_cycle_count`).

### Regression watch - wasm I2C/jsmirror coverage (OLED-cell class)

`test-wasm-i2c.mjs` (direct DW writes over the exact runner
`sdd_add`→`mem_write32`→`pending/pop` sequence, incl. NACK-abort and
repeat-`sdd_add`) and `test-wasm-mp-i2c.mjs` (full live path: bundled
MicroPython REPL `machine.I2C.writeto` → ring, runner-faithful
attach-before-reset order) — both PASS against the 6.0.9 build, so a
future "zero bytes reach JS" regression fails loudly instead of
surfacing as a blank OLED.

## [1.0.4] - 2026-10-06

### Added - simulator hook contract (I2C scan-ACK, sleep/wakeup, SPI/ADC/PWM taps) + M33 SMULBB HardFault fix

**I2C observation + scan-ACK** (`src/i2c_bitbang.c`, `src/sdd_jsmirror.c`):
`jsmirror:i2c=0,addr=0x3c[,addr=…]` ACKs its addresses and mirrors every
transaction for DW-controller *and* GPIO bit-bang masters, so
MicroPython `machine.I2C.scan()` (soft-I2C fallback for zero-length
probes) and Arduino's GPIO `_probe` see live slaves — proven live with
stock `micropython_rp2040.uf2`: `scan()` → `[60]`. Companion silicon
fixes: open-drain release reads HIGH again (was a stale latch; also
kills 50ms clock-stretch stalls) and the DW path models `TX_ABRT`
(`ADDR_NOACK`/`TXDATA_NOACK` + auto-STOP + RX flush, clear-on-read)
instead of hard-returning 0, so SDK/Arduino get real NACK codes.

**RV32 sleep/wakeup** (`rv_clint.c`, both RV step loops): `TIMER0/1`
alarm edges bridge into the CLINT (`rv_clint_timer_fired` — RV
firmware has no CLINT-enable MMIO, the source is hardwired), and the
WFI wake no longer needs MIE. Proven live: stock MicroPython
`time.sleep(1)` returns and the REPL continues. 32-bit `WFI/WFE/SEV`
hints really sleep/wake now (were NOPs).

**Runner taps**: `spimirror:spi=0` SDD (MOSI observe + MISO inject +
CS framing ring; replaces sdcard/emmc on that bus), `picoemu_adc_set/
get` (raw 12-bit), `picoemu_pwm_read` (Hz + duty/10000 + enable),
`picoemu_cycle_count` (sim-time stamp for lockstep edge stamps) — all
in the WASM export list. `emsdk-version` pins the toolchain (6.0.9);
`build_wasm.sh` fails loudly on mismatch.

**M33 HardFault root-caused + fixed** (`thumb32.c`): the Pico 2
Adafruit-`display()` fault (`PC=0x3E380000`) was *not* a fetch/ICache
misfire — GCC emits `smulbb` for framebuffer math and the decoder had
no SMUL family, so `FB16 F603` misdecoded as `LDRB Rt=15` (PC = a data
byte `0x10`, ROM-magic detour, stale-LR landing, delayed `blx r6`
fault). Added SMULBB/BT/TB/TT + SMLABB/… (Q on SMLA overflow,
`Rd==15` declined); residual FA/FB now faults loudly instead of
misdecoding as a load. Diagnostics kept: HardFault logs handler word +
faulting halfwords + IT state, `CALLEE-CLOBBER` r4–r11 entry/return
check, 32-bit insns in `-trace`. Proven: real Adafruit repro runs
220+ clean frames (was instant fault).

**Reset contract**: `cpu_reset_core` clears `is_wfi`/`faultmask`/
handler state (a reset during sleep never woke); observer rings clear
without detaching devices.

Verified: 495/495 unit tests (21 new), firmware sweep 70/70, WASM
rebuild + `test-wasm.js` green. Full per-item spec in `pico-emu.md`.

## [1.0.2] - 2026-09-30

### Changed - npm package renamed `picoemu` → `pico-emu`, repo moved to `pico-emulator`

The npm package is now [`pico-emu`](https://www.npmjs.com/package/pico-emu)
(`npm i pico-emu`, `npx pico-emu …`); the old `picoemu` name stays published
but deprecated — install it once to see the deprecation pointer, then switch.
The repo moved to [`danish9661/pico-emulator`](https://github.com/danish9661/pico-emulator)
(demo: `https://danish9661.github.io/pico-emulator/`); all badges, links, CLI
usage lines and the publish workflow point at the new names. No emulation
changes in this release (474/474, sweep 70/70 carry over from 1.0.1).

## [1.0.1] - 2026-09-30

### Added - W6300 socket-less + PACKET INFO completion (RA capture, SLRCR TOUT, RX headers)

RX layout is now silicon PACKET INFO (W6300 DS Fig.19/22/23, confirmed
against the downloaded datasheet + io6Library recvfrom — the old 22B
UDP6 header was our extension and is gone): UDP4 8B (flags/len + DST
IPv4 + DST port), UDP6 20B (flags/len + DST IPv6 + DST port), IPRAW4 6B
(len + DST IPv4), IPRAW6 18B (flags/len + DST IPv6); live loopback tests
assert the exact flag/len/address bytes. Gateway side: the Go gateway
already speaks full IPv6 (RA/NA/echo + NAT64/DNS64 over the same
room/vnet the W6300 MACRAW socket joins — verified in main.go/
handleICMPv6.go/nat64.go), and MACRAW now enforces NETMR_IP4B/IP6B at
ingress so the chip's protocol-block bits actually gate v6/v4 frames;
IPRAW privilege handling is documented at OPEN (EPERM/EACCES → valid
status, per-datagram TIMEOUT like unanswered ARP). Socket-less: SLCR_RS
arms an RA capture that latches a live gateway RA into PLR/PFR/VLTR/
PLTR/PAR + SLIR_RS (DS 7.6.6/Fig.28; unsolicited RAs don't fake it),
and SLRCR==0 raises SLIR_TOUT per the DS 7.7.1 single-shot budget
(comment corrected: zero means one shot, not "no retries" vs sockets).
4 new unit tests (netmr_block_bits, rs_ra_capture, slcr_busy_and_rs_tout,
ipraw_send_needs_privilege; slcr + ipraw tests extended); 474/474 tests;
sweep 70/70; WASM + threads rebuilt, test-wasm PASS. RV32 stays
sweep-locked via in-tree IPv4 guests (untouched). Socket-less RS is now a
true wire-gated transaction: SLCR_RS arms (never completes from the write),
the live gateway RA completes it (PLR/PFR/VLTR/PLTR/PAR + SLIR_RS), the
SLRTR x (SLRCR+1) tick budget raises SLIR_TOUT with no RA, and a second
SLCR while armed is ignored (DS 7.6 one-at-a-time).

### Added - W6300 offload RX path (RECV commit, live RSR, common OOB)

Offload sockets (TCP/UDP/IPRAW) finally consume RX like silicon:
RECV commits the guest's RX_RD advance (pulled = RX_RD − rx_base,
clamped to RSR; RSR==0 is a no-op so Arduino's post-burst RECV never
fabricates bytes; drain clears RECV with level semantics); offload
RX_RSR recomputes live from RX_WR − RX_RD (poll appends vs guest
consumes); offload RX-buffer reads are linear-window (rx_buf[addr],
no length-prefix framing); RX-buffer writes are ignored (read-only
on silicon); PL022 cursor latch generalized to all sockets. Also
fixes a real heap OOB: common[] was 0x4205 bytes but SLRTR/SLRCR/
SLHOPR live at 0x4208–0x420F (now 0x4210); netinet/tcp.h include
guarded for Emscripten. 1 new unit test (offload_recv_commit);
470/470 tests; sweep 70/70; WASM + threads rebuilt,
test-wasm/ble/gateway PASS. RV32 stays sweep-locked via in-tree
IPv4 guests (untouched).

### Added - W6300 silicon-parity round 2 (SEND guards, KPALVTR, WOL, TTL/MSS)

SEND/SEND_KEEP from an invalid state raise TIMEOUT with no SENDOK
(SEND valid only from ESTABLISHED/UDP/IPRAW/MACRAW; SEND_KEEP only
from ESTABLISHED; wrong-family v6 SEND breaks without SENDOK);
Sn_KPALVTR auto-keepalive ticks in poll() (KPALVTR×5s idle on
ESTABLISHED TCP → probe + SENDOK, any TX/manual probe restarts the
clock, 0 disables, works offline); NETMR_WOL magic-packet detect on
MACRAW ingress (IPv4/UDP + IP-length checks + 6×FF + 16×SHAR →
common IR_WOL); TTL/TOS sockopts use int-width opts (IPV6_UNICAST_HOPS
/ IP_TTL are int, not u8); Sn_MSSR clamps TCP_MAXSEG at CONNECT;
retry_ticks/kpalv_ticks widened to u32; 3 new unit tests
(send_bad_state_timeout, kpalvtr_auto_probe, wol_magic_packet);
469/469 tests; sweep 70/70; WASM + threads rebuilt,
test-wasm/ble/gateway PASS. RV32 stays sweep-locked via in-tree
IPv4 guests (untouched).

### Added - W6300 live-path hardening (dual upgrade, accept, retry, TCNTR)

Closes the real remaining offload gaps found by auditing the live paths
(not just the register surface): dual-stack TCPD/UDPD sockets upgrade
AF_INET→AF_INET6 on CONNECT/CONNECT6/LISTEN/SEND when the destination
is v6 (Linux has no dual-family socket; close + recreate, guest flow
unchanged; wrong-family dial guarded → TIMEOUT); v6 LISTEN accept uses
sockaddr_storage (old sockaddr_in truncated v6 peers) and mirrors v6
peers into DIP6R/DPORTR; SYNSENT retry engine actually ticks in poll()
(RCR attempts × RTR×100us → TIMEOUT + CLOSED, RCR=0 = forever,
offline SYNSENT included); TCNTR advances once per poll(); IPRAW4/6
sockets receive in poll(); Sn_TTLR/Sn_TOSR apply at dial time
(IP_TTL/IP_TOS, IPV6_UNICAST_HOPS/IPV6_TCLASS); WASM LISTEN6 framing
([0x4C,sock,lo,hi,'6']) + net_proxy.py AF_INET6 listen; 5 new unit
tests incl. live ::1 TCPD-CONNECT (fd family + ESTABLISHED + ESR TCPM)
and live UDP6 loopback echo (20B PACKET INFO + DIP6R mirror); 466/466 tests;
sweep 70/70; WASM + threads rebuilt, test-wasm/ble/gateway PASS.
RV32 stays sweep-locked via in-tree guests (IPv4 DORA/HTTP paths
untouched); no guest in tree exercises v6 live paths (Arduino
W6300lwIP is IPv4-only), so v6 is loopback-verified, documented here.

### Added - W6300 SEND_MAC (0x21) shares SEND datapath

SEND_MAC (UDP-only "send without ARP" per ioLibrary) shares the SEND
datapath exactly — the model has no ARP table to skip (live UDP always
`sendto()`s the programmed DIPR). 1 new unit test (`test_w6300_send_mac_sendok`:
SENDOK + CR auto-clear); 461/461 tests. WASM rebuilt with current sources.

### Added - W6300 full feature completion (IPv6 regs, dual-stack, masks, retry)

Closes every documented W6300 gap (same-as-W5500 items now done too):
IPv6 common block LLAR/GUAR/SUB6R/GA6R + SLDIP6R/SLDIPR/SLDHAR/PINGIDR/
PINGSEQR/UIPR/UPORTR/UIP6R/UPORT6R/INTPTMR/PLR/PFR/VLTR/PLTR/PAR/ICMP6BLKR
+ NET4MR/NET6MR/NETMR2 + socket Sn_PSR/Sn_ESR/Sn_PNR/Sn_FRGR/Sn_DIP6R/
Sn_MR2/Sn_RTR/Sn_RCR/Sn_KPALVTR (all with ioLibrary addresses; NET-lock
covers LLAR/GUAR/SUB6R; RA/ICMP latches read-only); socket statuses
SYNRECV/FIN_WAIT/CLOSING/TIME_WAIT/CLOSE_WAIT/LAST_ACK + SOCK_IPRAW4/6;
CONNECT6/SEND6/SEND_KEEP (dual CONNECT/SEND follow DIP6R-vs-DIPR);
IPRAW4/6 OPEN with PNR protocol + TIMEOUT-on-fail SEND; OPEN seeds
Sn_RTR/Sn_RCR from RTR/RCR and clears ESR; ESR mirrors TCPM/TCPOP/IP6T
(LLA vs GUA via fe80::/10); masked INT chain Sn_IR&Sn_IMR→SIR&SIMR→INTn
(+common IR&IMR, SLIR&SLIMR, IEN gate; Sn_IMR=0xFF/SIMR=0xFF reset
defaults); full SLCR/SLIR bit set (ARP4/PING4/ARP6/PING6/NS/RS/UNA→NS)
+ TCNTR/TCNTRCLR; live AF_INET6 host sockets (TCP/UDP OPEN/LISTEN/
CONNECT/SEND/poll-RX with silicon PACKET INFO headers + DIPxR mirror) and WASM
pump CONNECT6/SEND6 framing + net_proxy.py v6 parse/dial/sendto;
10 new unit tests; 460/460 tests; sweep 70/70; M0+/M33 Arduino DORA
still green; RV32 in-tree guests untouched, sweep-locked.
IPRAW host sockets need privilege (TIMEOUT surfaced, documented).

### Added - W6300 Arduino PIO-QSPI bridge (full DORA on M0+ and M33)

The Arduino `W6300lwIP` driver moves every byte through a PIO state
machine + DMA pair (`wiznet_pio_qspi`: opcode/addr/data over IO0-IO3,
DMA-fed TXF/RXF, CS on pin 16) instead of the PL022 SPI the register
model sits behind — so no register traffic arrived (guest printed only
`ETHDHCP-START`, zero DISCOVER). The bridge snoops that path at the PIO
register layer (`src/w6300.c` + `src/pio.c`, zero cost when the board is
off): OUT-base-18 arm via PINCTRL, per-transaction `pio_sm_restart`
parser reset (armed flag persists), TXF word push-forward (LSB first =
DMA_SIZE_8 + bswap layout), on-demand RXF serve (one model byte per RXF
read, `addr++` — real QSPI reads clock MISO out with no further TX DATA
bytes), TXSTALL-always-set + FSTAT/FLEVEL virtual FIFO status so the
driver's DMA-completion spins terminate. Supporting fixes: sub-word
DMA/PIO/SPI paths in `src/membus.c` (byte/halfword DMA into PIO TXF;
without them the QSPI command stream never lands), SM-EXEC OUT X/Y
setup-word consume in `src/pio.c`, TX length from TX_WR−TX_RD instead of
the dirty tracker, bridge RX-cursor latch (OFFER corrupted → no REQUEST
without it), Sn_IR direct-write W1C (RECV stuck → guest never saw ACK;
unit test `test_w6300_sn_ir_w1c_via_irclr` extended). Verified live:
M0+ (`wiznet_6300_evb_pico`, 106736B) peer `ALL DHCP CHECKS PASSED` +
guest `ETH-BEGIN-OK` + `ETH-TICK conn=1 ip=192.168.4.2`; M33
(`wiznet_6300_evb_pico2`, 101708B, `-board pico-w6300-2 -arch m33`) the
same; 450/450 tests; sweep 68/68 (RV32 in-tree guests untouched,
sweep-locked).

## [Unreleased] - 2026-09-28

### Added - Full W6300 Ethernet support (QSPI-single model + pico-w6300 boards + guests)

W6300 support at parity with the W5500 path: `src/w6300.c`/`include/w6300.h`
register-level model (QSPI-single frame `opcode|addr16|dummy|data`, CIDR
`0x61/0x00/0x11`, CHIP/NET/PHY lock groups with `0xCE/0x3A/0x53` unlock magic,
PHYSR opposite-polarity link bits, `Sn_IRCLR` W1C, 4KB TX/RX per socket,
TCP4/UDP4/MACRAW + TCP6/UDP6/TCPD/UDPD modes, `CLOSE=0x10`); `-board
pico-w6300`/`pico-w6300-2` (W6300-EVB-Pico/Pico2 wiring CSn=16/RSTn=22/INTn=15,
shared SPI slot rules, `-board6300-live`, `-net-live6300`, `-no-eth-gw`
isolates both chips); MACRAW socket 0 on the shared vnet bus (same
gateway/room/DHCP as WiFi + W5500); live host sockets + WASM proxy pump
(chip-agnostic framing, `picoemu_board_eth6300`/`picoemu_net_enable6300`/
`picoemu_w6300_{push_rx,push_status,pop_tx,tx_len,gw_enable}` exports);
in-tree `eth_dhcp6300` (full DORA live on M0+/M33/RV32 — RV32 verified
2026-09-28 with guest-first/peer-second startup ordering) + `eth_http6300`
(DORA+ARP→SYN→GET→200→FIN→`ETH HTTP-DONE` live on all three, RV32 verified
2026-09-28 the same way) guests + `ethdhcp6300` Arduino sketch (compiles
M0+/M33 via in-core `lwIP_w6300` + `wiznet_6300_evb_pico[_2]` FQBNs; no DORA
yet at that point — driver uses a PIO+DMA QSPI program, unmodeled
transport, root-caused; bridged 2026-09-29, see entry above); 12 new unit tests; sweep 68/68; WASM green
(`test-wasm.js` + gateway E2E + `board_eth6300` MACRAW-OK probe).

## [Unreleased] - 2026-09-23

### Fixed - RV32 wifi_join root cause (RV clocks shadow routing, sweep 62/62)

`wifi_join_rv32` was NOT a flake: every run long enough to reach it
failed identically on base (guest spins at `PC=0x10001C06`, Hart 0
1.2B steps, zero UART — `pll_init` polling PLL CS LOCK + STATUS that
never complete). Root cause (`src/rp2350_rv/rv_membus.c`): the RV
shared-bus translation maps RP2350 PLL_SYS `0x40050000` to RP2040 PWM
`0x40050000`, where the PWM handler wins on the shared bus — PLL CS
read 0 (no LOCK), CS writes vanished. Fix: RV32 clock-domain bypass
(RESETS/CLOCKS/XOSC/PLL_SYS/PLL_USB/WATCHDOG/PSM/ROSC route straight
to the shared clocks logic, both directions, aliases included — same
shadow pattern as the existing PSM/IO_QSPI/I2C1/PWM/WATCHDOG
bypasses). Verify: `RV32 JOIN DONE` (`err=0 status=1`,
`IP=192.168.4.2`); **sweep 62/62** (flake gone); **431/431** (1 new:
`test_rv_clocks_pll_sys`); WASM rebuilt (`326K` + threads,
`test-wasm.js` + `test-wasm-ble.js` PASS); M33 Arduino DORA + in-tree
DORA x3 re-verified green after the fix.

## [Unreleased] - 2026-09-22

### Fixed - Arduino M33 E2E DORA green (RP2350 IO_BANK0 base + IRQ map, 430/430)

M33 `ethdhcp_m33` (`Serial1`/UART0, `rp2040:rp2040:wiznet_5500_evb_pico2`,
`-board pico-eth2 -arch m33`) printed START then stalled before
`eth.begin()` returned — DISCOVER went out but no REQUEST ever followed.
Root-caused two stacked RP2350-map-vs-RP2040-map mismatches (`6b698f7`,
all invisible to M0+):

1. **RP2350 IO_BANK0 base** (`src/gpio.c`, `src/membus.c`,
   `include/gpio.h`): the guest's `gpio_set_irq_enabled` writes
   `0x40028000` (RP2350); we matched only `0x40014000` (RP2040), so the
   write fell into the clocks stub (RP2040 `PLL_SYS` shares
   `0x40028000`) and GPIO21 never armed. Active base + window per chip
   (same pattern as `PADS_BANK0`).
2. **RP2350 IRQ map** (`include/nvic.h`, `src/nvic.c`, `src/gpio.c`,
   `src/timer.c`, `src/dma.c`, `src/uart.c`, `src/spi.c`, `src/pio.c`,
   `src/adc.c`, `src/i2c.c`, `src/usb.c`, `src/cpu.c`): RP2350 moves
   everything after TIMER (IO_IRQ_BANK0 13→21, UART0 20→33, ...).
   NVIC state widened to 64 IRQs (`enable`/`pending`/`iabr` two words,
   `priority[64]`, active hi word); ISER/ICER/ISPR/ICPR word N routes
   to group N; IPR bytes to `0xE000E400+N`; PPB STIR added (M33 only);
   peripheral signals translate via `nvic_rp2350_irq()` /
   `nvic_signal_rp2350_irq()` in RP2350 mode. `gpio_check_irq` had
   fired 13 while the guest enabled 21: the ISR pended forever at the
   wrong vector (29 has no handler → bkpt) and the OFFER was never
   polled.
3. Companion fixes verified along the way (same chain): TIMER0 RP2350
   +8 register-shift redirect, TIMER1 RP2350 layout + NVIC signal on
   INTE/INTF, unaligned `LDRH` in `mem_read16_dual`, SPI 16-bit DSS
   frames + 16-bit DR halfwords, TT S-bit answer, `get_sys_info`
   flag-masked groups, IPSR 9-bit xPSR, PUSH.W/POP.W full 16-bit list
   + EXC_RETURN pop path, boot2/SP detection order, RP2350_ABS UF2
   pad skip.

Verify: **Arduino M33 E2E green** — live peer `ALL DHCP CHECKS PASSED`
(DISCOVER `chaddr=020123520001` → REQUEST same xid) + guest `conn=1
ip=192.168.4.2`; in-tree DORA re-verified x3 (M0+/M33/RV32 `ETH DONE`);
**430/430** tests (3 new: ISER1-UART33, vec37 dispatch, STIR); sweep
61/62 (`wifi_join_rv32` pre-existing timeout flake, identical on base).

## [Unreleased] - 2026-09-20 (round 2)

### Fixed - RV32 eth_dhcp DORA green x3, wifi_join 3/3, M33 WiFi SCAN n=3, WASM gateway PASS

- **RV32 `eth_dhcp_rv32` OFFER-TIMEOUT** (was pre-existing, now FIXED):
  root cause was the RV32 guest poll bound, not the emulator SPI path.
  `rv_wait_offer` used `lui s2, 0x200` (= 2M loop iters); each iter costs
  ~10 full SPI word transactions through `rv_spi_xfer` (each = `sw`+`lw`
  + `jal`/`ret` pairs plus the shared PL022 FIFO + device callback), so
  the ~33M-instruction budget expired before the python peer answered —
  while the emulator sat in `rv_halt` at `PC=0x10000238` and the peer
  timed out on REQUEST. The DISCOVER/OFFER bytes were always correct
  (sniffed peer-side: `FRAME len=342 dst=ffffffffffff
  src=021122334462 eth=0800`). Fix (`test-firmware/gen_eth_dhcp.py` +
  rebuilt `eth_dhcp_rv32.S`/`web/eth_dhcp_rv32.uf2`): bound `0x200` →
  `0x800` (~134M iters); M0/M33 keep 33M (proven). Live-peer E2E now
  green **x3**: M0+ `ETH DONE`, M33 `ETH DONE`, RV32 `ETH DONE`
  (`ALL DHCP CHECKS PASSED` on all three peer runs).
- **RV32 SPI/SIO plumbing** (`src/rp2350_rv/rv_membus.c`, `src/spi.c`,
  `include/spi.h`, `include/gpio.h`): while triaging, closed three real
  RV32-path gaps even though the bound was the actual blocker — (1) RV32
  SPI0/SPI1 reads+writes route direct to the shared PL022 via
  RP2350-aware `spi_match` (no reliance on the generic shared-bus
  translation); (2) RV32 SIO OUT_SET/OUT_CLR/OE_SET writes report
  CSn/RSTn to the pico-eth board watch + PL022 device CS
  (`spi_device_cs`, new); (3) `gpio_effective_pins()` exported for the
  RV32 SIO path. Suite stays **426/426**.
- **wifi_join_rv32 flake re-verified**: 3/3 consecutive runs print
  `RV32 JOIN DONE` (`err=0 status=1`); sweep **62/62**.
- **M33 WiFi re-verified**: fresh `arduino-cli` build of
  `test-firmware/arduino/m33wifi/m33wifi.ino`
  (`rp2040:rp2040:rpipico2w`) under `-arch m33 -wifi` prints `SCAN n=3`,
  `STATUS=3`, `IP=192.168.4.2`, `M33-WIFI-DONE`.
- **M33 ioLibrary status** (honest): pico-eth2 re-run attempted with a
  fresh `wiznet_5500_evb_pico2` build, but the sketch uses
  `Serial`/USB-CDC for all prints and USB-CDC is unmodeled on M33 — the
  guest sits in `USB still waiting: enum=4 ctrl=2`, no UART. Needs a
  `Serial1` sketch variant (like `m33wifi.ino`), then re-run
  `-board pico-eth2`.
- **WASM gateway hang** (was pre-existing, now FIXED): `node
  test-wasm-gateway.js` passes in ~2 min (`WASM GATEWAY E2E PASS`,
  `RV32 JOIN IP=192.168.4.2` + `DONE` via in-process WS gateway). It was
  never hung — just slower than the 30–60s probes tried earlier (the
  test itself allows 590s; full WASM join takes ~100s wall).
- **MP BT status** (honest): stock Pico-W MP (`~/mpbuild-stock`) boots
  to REPL over `-stdin`/UART0; `import bluetooth` hangs the guest
  (no output past the import — the BT stack never reaches
  `BLE-ACTIVE`). The BT-RAM window accept-and-ignore stays, but
  `b.active(True)` needs deeper HCI bring-up work. REPL drive via
  `test-firmware/repl_drive.py` works mechanically (prompt sync +
  line injection confirmed).

## [Unreleased] - 2026-09-20

### Fixed - W5500 MACRAW second-frame RX (in-tree DORA green x2, HTTP green, sweep 62/62)

- **W5500 MACRAW RECV slide bug** (`src/w5500.c`): RECV slid the RX stream
  to the buffer head and reset `rx_base=0`, so a second frame appended at
  the old tail (`rx_base+rsr`) landed past the slid data and the guest's
  next addr-0 burst re-read frame #1. In-tree `eth_dhcp` printed
  `ETH OFFER` then `ETH FAIL ACK-TIMEOUT` (peer saw REQUEST never sent;
  `ALL DHCP CHECKS PASSED` on the peer side). Fix: pointer-advance RECV
  (no slide — `rx_base` follows the consumed entry, tail = head + RSR),
  plus a dual-rhythm commit: in-tree addr-0 bursts consume one
  length-prefixed entry by prefix parse; Arduino `RX_RD`-advance bursts
  commit the pulled bytes. Live-peer E2E now green: `eth_dhcp.uf2`
  `ETH DONE` (M0+), `eth_dhcp_pico2.uf2` `ETH DONE` (M33),
  `eth_http.uf2` `ETH HTTP-DONE` (full DORA+ARP→SYN→GET→200→FIN);
  RV32 `eth_dhcp_rv32` still `OFFER-TIMEOUT` (pre-existing, identical on
  clean HEAD — guest-side, needs RV32 SPI-path triage).
- **W5500 SHAR-after-OPEN MAC refresh** (`src/w5500.c` + `src/vnet.c`):
  the vnet port MAC is snapshotted at MACRAW attach (OPEN), but Arduino
  ioLibrary programs SHAR around OPEN — a stale port MAC misses inbound
  unicast and DHCP stalls after DISCOVER. New `vnet_update_port_mac()`
  refreshes the port on every SHAR write and on re-attach. Unit shim
  confirms the Arduino rhythm (SHAR-after-OPEN + RX_RD-advance bursts +
  commit-on-RECV) lands on real bytes.
- **Emulator-driven GPIO input protection** (`src/gpio.c`): new
  `gpio_driven_mask` (`gpio_mark_driven`/`gpio_unmark_driven`, W5500
  INTn GPIO21 + CYW43 HOST_WAKE GPIO24 marked): guest OE/OUT writes can
  no longer clobber an externally-driven line's level (effective-pins,
  OUT-mirror, OE-sync, and `gpio_get_pin` all respect it). INTn stays
  level-correct even if the guest configures GPIO21 as output.
- **Tests** (`tests/test_suite.c`): `test_w5500_macraw_gateway_dhcp_path`
  extended with the two-frame queue shape (OFFER-then-ACK: RSR queues
  44+62, RECV slides frame #2 to the head with RECV held, prefix reads
  60, drain clears) plus an Arduino-rhythm probe (RX_RD advance + RECV
  commits to RSR 0). Suite **426/426**, sweep **62/62**
  (former `wifi_join_rv32` flake still gone), `test-wasm.js` +
  `test-wasm-ble.js` PASS.
- **Arduino ioLibrary status** (honest): M0+ `ethdhcp` still stalls
  post-OFFER (DISCOVER→OFFER lands, no REQUEST; guest RX pump under
  test — GPIO IRQ + async timer paths traced, emulator RX bytes verified
  correct via shim). M33 `ethdhcp` can't print yet (sketch uses
  `Serial`/USB-CDC, unmodeled on M33 — needs a `Serial1` variant).
  `test-firmware/arduino/README.md` + `docs/NETWORKING.md` updated.
- **MP BT status** (honest): stock Pico-W MP boots to REPL; `main.py`
  (MP6U BLE+WiFi) does not auto-run in the emulator (no frozen-manifest
  drive yet) — no live `gap_advertise` proof yet. BT-RAM window
  accept-and-ignore stays (download completes, HCI bring-up proceeds).

## [Unreleased] - 2026-09-19

### Fixed - W5500 MACRAW read double-count, CYW43 HOST_WAKE level, RV32 WiFi + M33 WiFi green

- **W5500 MACRAW RX read double-count** (`src/w5500.c`): the per-CS cursor
  (`rx_cursor++` per DATA byte) double-counted VDM streaming reads because
  `dev->addr++` already advances every byte — `off = cursor + addr - base`
  advanced 2/byte, so the 2-byte length-prefix read returned `buf[0]` then
  `buf[2]` (test saw `llo=0x02`, want 42). Fix: `off = addr - cursor_base`
  with the start address latched on the first DATA byte, no per-byte
  counter. `test_w5500_macraw_gateway_dhcp_path` green; suite **426/426**.
- **CYW43 HOST_WAKE level (not edge-pulse)** (`src/cyw43.c`): the Pico SDK
  enables a `LEVEL_HIGH` GPIO interrupt whose handler disables the line
  until `CYW43_POST_POLL_HOOK` re-enables it after `cyw43_poll` drains the
  queue. The `c0e6e8f` edge-pulse (`1` then immediate `0`) left
  `gpio_get(24)==0` by poll time, so with `had_successful_packet==0` the
  driver returned `-1` without reading and the queued IOCTL response was
  never consumed — RV32 `wifi_join` STALLed forever on bus credit
  (`do_ioctl(2, 263, 1008): timeout`, `STALL(0;1-1)`, `CLM load failed`).
  Fix: hold GPIO24 HIGH while frames wait (level delivery, exactly what
  the handler expects). `wifi_join_rv32.uf2` now joins + DHCP `.2` 4/4
  runs; sweep **62/62** (former `wifi_join_rv32` flake gone).
- **M33 Arduino WiFi green**: `test-firmware/arduino/m33wifi/m33wifi.ino`
  (`rp2040:rp2040:rpipico2w`, `Serial1`/UART0) now prints `SCAN n=3`,
  `STATUS=3`, `IP=192.168.4.2` under `-arch m33 -wifi` — the `SCAN n=0`
  row was stale (same LEVEL_HIGH fix unblocked the escan IOCTL response
  path); `docs/NETWORKING.md` + `test-firmware/arduino/README.md` updated.
- **WASMs rebuilt** (`web/picoemu.wasm.wasm` 316K + threads variant):
  `node test-wasm.js` PASS, `node test-wasm-ble.js` PASS.

### Out of scope (documented, not attempted)

- Arduino-CLI `Wiznet5500lwIP` `ethdhcp` E2E still stalls after OFFER
  (M0+ sends DISCOVER, peer OFFER lands, no REQUEST; M33 same). Root cause
  is guest-side RX: `handlePackets()` never fires — either the INT21
  LEVEL_LOW GPIO IRQ never reaches the lwIP poll worker, or the async
  timer pump (`sys_check_timeouts` via `best_effort_wfe_or_timeout` →
  WFE fast-forward) starves the OFFER→REQUEST path. Verified identical on
  clean HEAD (pre-existing, not a regression from this round's fixes).
- Stock MicroPython Pico-W BT (`~/mpbuild-stock/firmware.uf2`):
  `b.active(True)` without prior WiFi hangs in BT firmware download
  (`cybt_fw_download` writes BT RAM via backplane `cyw43_backplane_write`
  windows that the model may not serve); with prior `w.active(True)` it
  fails fast (`Failed to start CYW43`, `EINVAL`, `ENODEV`). Either way no
  live `gap_advertise` proof yet — needs BT-RAM window tracing work.

## [Unreleased] - 2026-09-18

### Added - B-package peripherals, HSTX/TRNG/SHA-256, SAU/MPU, DSP+MVE, Zfinx, ARM BLE LISTEN

- **B-package ADC (RP2350B)**: full 9-input mux (GPIO 40–47 on inputs 0–7,
  temp sensor on 8), 9-bit `RROBIN`, 8-deep FIFO, RP2350 `THRESH` position;
  depth gate preserves RP2040 FULL-at-4 behavior (`src/adc.c`,
  `include/adc.h`; `test_adc_rp2350b_channels`,
  `test_adc_rp2350b_rrobin9_fifo8`).
- **B-package PWM (12 slices)**: slices 8–11, 12-bit EN/INTR masks,
  IRQ0/IRQ1 blocks at `0xF0`–`0x10C`, RP2350 base `0x400A8000` routed in
  `pwm_match`; RP2040 8-slice/`0xA0`-block layout kept by
  `membus_rp2350_mode` (the two layouts overlap at `0xA0`–`0xEF`)
  (`src/pwm.c`; `test_pwm_rp2350_slices_8_11`).
- **DMA channels 12–15**: already modeled (`DMA_NUM_CHANNELS 16`,
  `N_CHANNELS=16`); covered by `test_dma_channels_12_15` (ch15 register
  block + real ch12 word copy + CHAIN_TO self default).
- **HSTX functional model** (`src/devtools.c`): CSR/BIT0–7/EXPAND_SHIFT/
  EXPAND_TMDS registers (CSR reset `0x10050600`), 8-word FIFO with
  FULL/EMPTY/LEVEL + WOF (W1C), `0x50600000` FIFO block routed in
  `membus.c`; with EN set, words serialize through the shifter (+ TMDS
  encoder with running disparity when EXPAND_EN) into a TX log
  (`hstx_pop_tx`/`hstx_tx_level`; `test_hstx_ctrl_fifo`,
  `test_hstx_tmds_serialize`).
- **TRNG stream** (`src/devtools.c`): Arm TrustZone RNG block —
  xorshift128+ entropy, 192-bit EHR with VALID/EHR_VALID ISR + IRQ 39,
  BUSY, RND_SOURCE_ENABLE collection, ICR W1C, SW reset
  (`test_trng_ehr_stream`).
- **SHA-256 engine** (`src/devtools.c`): real FIPS 180-4 digest —
  START re-init, WDATA block assembly with BSWAP, SUM0–7, SUM_VLD/
  WDATA_RDY/ERR semantics; digest of `"abc"` matches `BA7816BF…F20015AD`
  (`test_sha256_digest`).
- **SAU + MPU + faults** (`src/nvic.c`, `include/nvic.h`): SAU 8 regions
  with ALLNS/NSC attribution (`sau_attr`), MPU 8 regions PMSAv8
  RBAR/RLAR + PRIVDEFENA/HFNMIENA background map (`mpu_check`), SHCSR/
  CFSR/HFSR/MMFAR/BFAR with W1C, TT answers attribution + I-bit
  (`tt_answer`; historical 0 preserved when unprogrammed), M0+ RAZ
  (`test_m33_sau_regions`, `test_m33_mpu_regions`).
- **DSP scalar subset** (`src/thumb32.c`, all encodings verified with
  `clang -mcpu=cortex-m33`): QADD16/8, QSUB16/8, QASX/QSAX, UQADD16,
  SHADD16/8, SHSUB16/8, SMLAD/SD, SMLALD/SLD, SEL, PKHBT/TB, SSAT16/
  USAT16, Q sticky flag (`test_m33_dsp_scalar`).
- **MVE-Helium integer vectors** (`src/thumb32.c`, encodings verified
  with `clang -mcpu=cortex-m55`): VADD/VSUB/VMUL/VAND/VORR/VEOR/VMOV,
  VQADD/VQSUB/VMAX/VMIN/VABD/VQDMULH (+QC), VSHL/VSHR/VQRSHL/VRSHL/
  VSRI/VSLI (verified imm rules), VLDRW/VSTRW/VLDRB/VSTRB, VDUP.8/16/32,
  VADDV/VMLAVA/VMAXAV/VMINAV, VIDUP/VDDUP patterns, VPST/VPT/VPR moves;
  Q regs overlay the VFP S file, VPR predication, shared group-1D/1F
  dispatch without breaking TBB/LDREX/VFP (`test_m33_mve_vector`).
  VFP/DCP state now rides dual-core bind/unbind (`cpu.c`,
  `cpu_bind_context_t`).
- **Zfinx single-float (RV32)** (`src/rp2350_rv/rv_cpu.c`): FLW/FSW,
  FADD/SUB/MUL/DIV/SQRT, SGNJ/MIN/MAX (–0 rules), FCVT.W[S]/S.W,
  FMV.W.X/X.W, FEQ/FLT/FLE, FCLASS, FMADD/SUB/FNMSUB/FNMADD (correct
  sign folds), fcsr/frm/fflags, misa F bit; exact single-rounding via
  host double with NX/UF/OF/DZ/NV (`test_rv_zfinx_arith`,
  `test_rv_zfinx_convert_move`, `test_rv_zfinx_mem_cmp_class`).
- **ARM `ble_adv` LISTEN (M0+/M33)** — root-caused and fixed, three
  stacked bugs: (1) `ba_bswap` never swapped the middle two bytes
  (byte1′/byte2′ identity — every window/frame command garbled);
  (2) the two dummy swap-read rounds were deleted as "burning the
  budget" when they are what *absorbs* the model's first-2-commands
  SWAP32 (without them the first real commands decode swap-garbled);
  (3) `.word reset_handler + 1` double-set the Thumb bit
  (`build_eth.py` ABS32 already adds `st_value`, which has bit0 set —
  reset vector was `…141+1`, execution started 2 bytes high and died on
  the first nested `bl`). Guests now print `BT-CTRL 01000100`,
  `RAM-BASE 001C0000`, `HOST-READY`, `RESET-OK`, `ADV-OK`, `LISTEN` on
  both cores; sweep-locked via new `run_ble` lines (62 lines, 61/62
  with the pre-existing `wifi_join_rv32` flake).
- **Docs + site**: `web/docs.html` per-core tables (all 9 rows done),
  `docs/NETWORKING.md` BLE row, `test-firmware/sweep_all.sh` `run_ble`
  helper, this CHANGELOG, `docs/ROADMAP.md`, `README.md`,
  `docs/PICOEMU.md`, `docs/WASM.md`, `web/README.md`, `web/about.html`,
  `agent.md`.

### Tests

- 425/426 tests passing (up from 411: +15 new — 2 ADC, 1 PWM, 1 DMA,
  2 M33 TrustZone, 1 DSP, 1 MVE, 3 Zfinx, 2 HSTX, 1 TRNG, 1 SHA-256;
  the single failure is the pre-existing `test_w5500_macraw_gateway_dhcp_path`
  length-prefix flake, failing identically on clean HEAD).

---

## [0.50.0] - 2026-09-06

## [0.50.0] - 2026-09-06

### Added - littleOS shells (M33 + RV32), Sage eval, float/double units

- **M33 littleOS boot to shell** (`src/cpu.c`, `src/thumb32.c`,
  `src/membus.c`): IT-mask parity (newlib `_sbrk` ITE HI), IT-block flag
  suppression for 16-bit insns (newlib `strlen`), SBCS borrow fold
  (`hstx_dvi_start` timeout), RP2350 ADC base `0x400A0000`
  (`supervisor_init`). Boots to `root@littleos:/#`.
- **RV32 littleOS boot to shell** (`src/rp2350_rv/rv_membus.c`): RP2350 PSM
  bypasses the shared-bus translation (RP2040 PSM `0x40010000` collides
  with RP2350 CLOCKS), so `multicore_reset_core1` FIFO works.
- **RV shadow-translation bypasses** (same file): IO_QSPI, PADS_QSPI, I2C1,
  PWM, WATCHDOG translate onto RP2350 natives the shared bus claims
  first in RP2350 mode; routed straight to RP2040-semantics handlers.
  `test_rv_shadow_bypass` covers all five round-trips.
- **`-stdin` output decoupling** (`src/uart.c`, `src/usb.c`): `-stdin`
  selects input only; UART+CDC always emit (previously muted shell).
- **VFP single-precision** (`src/thumb32.c`): VLDR/VSTR, VLDM/VSTM,
  VPUSH/VPOP, VMOV, VCVT int<->fp, VADD/VSUB/VMUL/VDIV/VMLA/VMLS/VFMA,
  VNEG/VABS/VSQRT, VCMP+VMRS/VMSR, VSEL. Supervisor memory reads `0.0%`.
- **DCP double coprocessor, deferred-compute model** (`src/thumb32.c`):
  MCRR/MRRC/CDP/MRC + MRC2/MRRC2 with `dcp_x/y/ef` accumulators, IEEE-754
  results via host double at terminal reads.
- **RRX barrel shifter** (`src/thumb32.c`): ROR-imm-0 is RRX (+LSR#32/
  ASR#32). pico_double `__aeabi_f2d` relies on stale-carry RRX; without
  it every `printf %.1f` was garbage. Health shows `26.9C`, `0.0%`.
- **STMIA.W L-bit is upper[4]** (`src/thumb32.c`): E8AC stores ran as
  loads, so multi-word struct copies (Sage 28-byte Tokens) never stored
  and the Sage lexer froze (`sage 42` OOM-looped, `print(6*7)` parse
  error). Sage eval now works: `print(6*7)` -> `42`.
- **USAT/SSAT** (`src/thumb32.c`, layout verified against `as`):
  pico_double `double2fix64_z` needs `usat`; guarded so F3AF hints are
  not swallowed. Sage prints integral floats.
- **Signed-multiply group** (`src/thumb32.c`): SMMULR/SMMLAR/SMMUL/
  SMMLA/SMMLSR + SMUAD/SMUSD. pico_double div iteration fell into
  LDR.W-T2 and loaded garbage, so all double division returned 0
  (`print(100/10)` -> `10`, `print(1/2)` -> `0.500000` now).
- **`-cores` preserved in `dual_core_init`** (`src/cpu.c`): the reset to
  1 silently discarded `-cores 2`; both CorePool threads start now.

### Tests

- 377/377 tests passing (344 -> 377 across the release), no regressions.
- Bench: 85.86 MIPS ICache-only, 147.62 MIPS ICache+JIT.
- WASM rebuilt + `test-wasm.js` PASS; MicroPython `print(6*7)=42` PASS.

### Known issues

- RV32 `health` shows `Temperature: -410.2C` (M33: `26.9C`); same ADC
  model, so RV softfloat/f2d compute path is suspect, not the sensor.
- M33 `-cores 2` stalls deterministically in early USB boot (threaded
  WFI wakeup gap); single-core unaffected.
- RV32 littleOS runs single-core by firmware design (Hart 1 never
  launched); interactive shell verified.

---

## [0.49.0] - 2026-09-03

### Fixed - TinyUSB CDC hello, user IRQs, WFI time fast-forward

- **NVIC user IRQs 26-31** (`include/nvic.h`, `src/nvic.c`): the Pico SDK
  claims software IRQs top-down from 31 for background tasks (USB
  `tud_task` pump). The model stopped at 26, so the worker IRQ could never
  pend or deliver and TinyUSB control transfers never progressed. Arrays
  extended to 32 with `1u` shifts; covered by
  `test_nvic_user_irq_pend_deliver`.
- **Level-triggered USB IRQ** (`src/usb.c`): re-assert USBCTRL_IRQ while
  sources are unmasked, so firmware enabling interrupts after the event
  still takes it (previously the first SETUP edge was lost).
- **WFI/WFE time fast-forward** (`src/timer.c`, `src/cpu.c`): new
  `timer_next_wakeup_us()` jumps to the next armed alarm (capped 10ms)
  with matching SysTick advance when all cores sleep. A 1s `sleep_ms`
  previously needed minutes of wall time.
- **TinyUSB CDC hello** (`web/hello_usb.uf2`, preset + `test-wasm.js`
  assert): Pico SDK `hello_usb` prints over USB CDC in Pico-emu, native and
  browser. Same code path SagePico uses; its firmware is not available, so
  SagePico itself stays unverified.
- **W5500 real internet**: `web/net_proxy.py` dials real TCP/UDP; verified
  CONNECT + HTTP 200 from example.com through the proxy framing.
- **Real GDB E2E**: full remote session verified (break main, backtrace,
  regs, memory, stepi, detach); non-blocking `.github/workflows/test.yml`
  `gdb-e2e` job added.

### Tests

- 326/326 tests passing (325 + NVIC user-IRQ), no regressions.

---

## [0.48.0] - 2026-09-03

### Fixed - MicroPython REPL brings up (USB multi-packet LEN corruption)

Root-caused with a locally built v1.22.1 ELF + GDB breakpoints: TinyUSB
panicked with `ep 0 in was already available` from
`_hw_endpoint_buffer_control_update32` (`rp2040_usb.c:115`).

- **Multi-packet IN completion corrupted buf_ctrl LEN** (`src/usb.c`):
  the transfer-complete path stamped the running total into the length
  field. TinyUSB's ISR counts each packet from LEN, so a 64+11 byte config
  descriptor was counted 64+75: `remaining_len` underflowed, the endpoint
  re-armed 64 bytes, and the next arming panicked. The completion no longer
  touches LEN (parsers read `in_accum` instead); covered by new test
  `test_usb_multipacket_in_keeps_per_packet_len` (fails on old code).
- **Host/device lockstep**: removed the control-stall auto-DONE advance —
  a real host never injects the next SETUP mid-transfer (stale AVAILABLE
  is exactly what TinyUSB panics on). Stalls now log throttled warnings.
- **stdin routing**: USB CDC gets raw bytes (MicroPython wants CR to submit
  a line); UART shells keep CR/CRLF→LF. Applies to native (`main.c`) and
  browser input (`picoemu_wasm.c` feed + Send appends CR).
- **WASM serial monitor**: USB CDC output always captured via `putchar`
  (native `-stdin` gate does not exist in the browser); UART path unchanged.

Verified: bundled v1.22.1 REPL banner + `print(6*7)` → `42`, native and
WASM (`test-wasm.js` asserts both). Remaining MicroPython-family work (e.g.
SagePico welcome message) is still open — see Known Issues.

### Tests

- 325/325 tests passing (324 + 1 USB multi-packet regression, proven to fail
  pre-fix), no regressions. Playwright Chromium: 0 console errors.

---

## [0.47.0] - 2026-09-03

### Added - WASM parity: polls, GDB proxy, live net, devtools-18, threads, tests

- **WASM step-loop parity** (`src/picoemu_wasm.c`): `picoemu_step` now drives `pio_step`, `usb_step`, `net_bridge_poll`, `wire_poll`, `cyw43_tap_poll`, `vnet_poll`, `w5500_poll`, `sdcard/emmc_flush`, `fault_check`, `script_poll`, watchdog reboot, and `gdb_should_stop` for both ARM and RV32 paths.
- **GDB RSP over WebSocket** (`src/gdb.c`, `src/picoemu_wasm.c`, `web/index.html`, `web/net_proxy.py`): non-blocking TX/RX queues, `gdb_recv_packet` queue mode with checksum NAK, `picoemu_gdb_poll` single-packet (resume/step/stay/detach), `picoemu_gdb_enable/is_hit/break/push_rx/pop_tx`, per-frame TX pump, proxy bridges WS `/gdb` to TCP `:3333` (`target remote :3333`).
- **W5500 dest-aware live dial**: `OPEN/CONNECT/LISTEN/CLOSE` forward `[0x43/0x4C/0x58/0x57, ...]` with DIPR/DPORT from registers; proxy dials real TCP/UDP, returns `STATUS [0x53,sock,1,code]` (`CON`/`DISCON`) and `DATA [sock,len,payload]`; `picoemu_w5500_push_rx/status` inject with `RECV` interrupt. UART/ETH demux skips control prefixes.
- **ETH mesh**: `wire_send_eth_frame` via `BroadcastChannel` binary + optional WS `ETH` header; `picoemu_eth_push_rx` into `vnet`; proxy broadcasts `/eth` across machines.
- **Devtools 18/18 in browser**: `profile`, `callgraph`, `gpio VCD`, `IRQ latency`, `stack check`, `symbols`, `watch`, `fault`, `script`, `expect`, `heatmap`, `bus log` exports plus Devtools panel with Dump+Download (`FS.readFile` Blobs).
- **Threads**: `web/picoemu_worker.js` off-main-thread stepping, `web/serve_coop.py` COOP/COEP server, `build_wasm_threads.sh` `-pthread` variant (`web/picoemu.wasm.threads.{js,wasm}`), SAB detect panel with cooperative fallback.
- **WASM tests**: `test-wasm.js` (Node mirrors ctest + boots hello/gpio/timer/littleos both chips + MicroPython note).
- **USB host parity**: string descriptors (lang/mfr/prod/serial) + `SET_INTERFACE` states, config parse moved before string phase (EP0 clobber safe), control-stall auto-DONE guard (SagePico retry bound), CDC OUT via `putchar` in WASM, RX routed to USB when `usb_cdc_stdio_active`.
- **24LC256 EEPROM SDD** (`src/sdd_eeprom.c`): 32KB I2C EEPROM at `0x50`, page-wrap writes, sequential wrap, optional `file=` persistence. `-sdd eeprom[:i2c=,addr=,file=]`.
- **Benchmarks**: native 74.5 MIPS (ICache) / 129 MIPS (JIT 1.74x), WASM Node 17.4 MIPS (littleos); browser frame budget `500k` instr/frame.
- **CI** (`.github/workflows/test.yml`): native ctest + bench + firmware smoke, WASM `test-wasm.js` smoke, Playwright browser matrix (hello UART, 0 console errors).
- **Audit fixes**: GPIO INTR-before-pin + 6 banks + proc1 + hi pins 32-47, interp `mask_msb==31` guard, GPIO subword RMW, IPR `0xC0`, dual RAM icache/jit invalidate, SysTick fast-skip wake, shift `1u`, ROM `ldexp` scales, UART/USB batched flush, USB DPRAM guard, GDB checksum + `MSG_NOSIGNAL`, RV GDB/watchdog/fault/script/flush, storage/ROM/ELF bounds, wire 2KB + buffered ETH, vnet single-buffer TX.

### Known Issues

- **ARM SagePico**: as in 0.46.0; string/`SET_INTERFACE` states added but welcome message still not reached.
- **W5500 live**: needs `web/net_proxy.py` running; direct `AF_INET` unavailable in the browser sandbox.

### Tests

- 324/324 tests passing (319 + 5 EEPROM), no regressions. Playwright Chromium: 0 console errors, hello_world UART in serial monitor.

---

## [0.46.0] - 2026-06-26

### Added

- **RISC-V Semihosting**: Full ARM semihosting protocol (SYS_WRITE0, SYS_WRITEC, SYS_WRITE, SYS_READC, SYS_EXIT, SYS_ERRNO, SYS_ELAPSED, SYS_TICKFREQ) via the `ebreak` instruction. Use `-semihosting` flag. Tested with SagePico RISC-V REPL.
- **RP2350 ROM Format Support (ARM/M33)**: The ARM ROM is patched to RP2350 format when booting M33 firmware: RP2350 magic (`'RP'`), 32-bit lookup function with 8-byte step entries, and RP2350-specific ROM functions (`get_sys_info`, `reboot`). Includes native C intercepts for `get_sys_info` (chip info) and `reboot`.
- **Cortex-M33 ROM Alias (0x08000000)**: The 0x08000000 ROM alias (M33 system address space) is now mapped in the ARM memory bus for both reads (`mem_read32/16/8`) and instruction execution (`cpu_step`).
- **Architecture-Aware Bootram Stub**: Uses `bx lr` (Thumb) for ARM/M33 mode instead of the RISC-V `jalr x0, 0(ra)`.

### Fixed

- **RP2350 Clock-Domain Peripheral Address Mapping**: RESETS, CLOCKS, XOSC, PLL_SYS, PLL_USB, WATCHDOG, PSM, and ROSC now use their correct RP2350 base addresses in `is_clocks_addr`, `clocks_read32`, and `clocks_write32`.
- **PADS_QSPI/RESETS Address Collision**: PADS_QSPI at 0x40020000 (RP2040) relocates to 0x40040000 in RP2350 mode via `pads_qspi_active_base()`.
- **Watchdog Tick Regression**: Fixed address collision between RP2350 PLL_USB (0x40058000) and RP2040 WATCHDOG (0x40058000). RP2350 base checks gated behind `membus_rp2350_mode`.
- **get_sys_info Buffer Overflow**: ARM `get_sys_info` intercept now respects caller's `out_words` buffer size.
- **T32 Unknown Op Handling**: Unknown data-processing and load-store Thumb-2 ops now log as warnings instead of triggering HardFault exceptions.

### Known Issues

- **ARM SagePico**: Boots through BSS, data copy, ROM init, `sleep_ms`, and into TinyUSB init (91M steps). USB CDC enumeration never completes because the USB peripheral model is incomplete, causing a retry loop in `cdcd_control_xfer_cb` that leaks stack. The firmware never reaches the `puts()` welcome message or REPL. Fix requires completing USB CDC enumeration handshake in the TinyUSB device model.

### Tests

- 319/319 tests passing, no regressions.

---

## [0.45.0] - 2026-05-08

### Added - Virtual Networking, Software-Defined Devices, W5500 Live Sockets

- **Virtual Network Bus (vnet)**: Central Ethernet frame routing layer (`src/vnet.c`, `include/vnet.h`). Device models (CYW43, W5500, SDDs) register as ports via `vnet_register_port()`. Frames routed between registered ports, TAP interface, and peer Pico-emu instances.
- **Single-Command Internet Bridge** (`-net`): Creates TAP interface `picoemu0`, assigns 192.168.7.1/24, enables IP forwarding and NAT masquerade in one step. Auto-sudo when needed.
- **Multi-Instance Mesh** (`-net-peer <path>`): Unix socket peer connections with length-prefixed Ethernet frame relay. Multiple Pico-emu instances share the same virtual LAN.
- **Wire Ethernet Relay** (`-wire-eth <path>`): `WIRE_MSG_ETH_FRAME` (0x04) message type extends the wire protocol with large-frame support (up to 1522 bytes). Uses extended framing: 4-byte header + 2-byte LE length + frame data.
- **W5500 Live Networking** (`-net-live`): Socket commands (OPEN, CONNECT, LISTEN, SEND, RECV, CLOSE) create real host `AF_INET` TCP/UDP sockets. `w5500_poll()` accepts incoming connections, reads data into RX buffers, and detects disconnections with interrupt flag updates (CON, RECV, DISCON, SEND_OK).
- **Software-Defined Device Framework** (`-sdd <type[:opts]>`): Pluggable virtual peripheral system (`src/sdd.c`, `include/sdd.h`). Devices define I2C/SPI/network callbacks and are auto-attached to configured buses upon registration.
- **TMP102 Thermometer Device Model** (`src/sdd_thermo.c`): Reference SDD implementation. TMP102-compatible I2C temperature sensor with register-level emulation: temperature (12-bit, 0.0625°C resolution), config (0x60A0 default), T_LOW, T_HIGH. Configurable initial temperature.
- **CLI argument parsing for SDDs**: `sdd_create_from_arg()` parses `type[:key=val,...]` syntax. Example: `-sdd thermometer:temp=37.5,i2c=1,addr=0x49`.
- **MAC address generation**: `vnet_generate_mac()` produces deterministic locally-administered MAC addresses (02:BB:00:xx:xx:xx) indexed per device.

### Changed

- `include/wire.h` / `src/wire.c`: Added `WIRE_ETH_MAX_FRAME` (1522), `WIRE_MSG_ETH_FRAME` (0x04), `wire_send_eth_frame()`, `wire_eth_active()`. Extended `wire_process_rx()` with large-frame decode path.
- `include/w5500.h` / `src/w5500.c`: Added `host_fd`, `host_listen_fd` per socket, `live` and `vnet_port` fields, `w5500_poll()`, `w5500_set_live()`. Socket commands create real host sockets when in live mode.
- `src/main.c`: Added `-net`, `-net-peer`, `-net-live`, `-wire-eth`, `-sdd` CLI flags. Integrated `vnet_poll()`, `w5500_poll()`, `sdd_init()`/`sdd_cleanup()` into all three main loop variants and cleanup phase. Privilege escalation extended for vnet.
- `CMakeLists.txt`: Added `vnet.c`, `sdd.c`, `sdd_thermo.c` to EMU_SOURCES. Version bumped 0.43.0 → 0.45.0.
- `docs/ROADMAP.md`: Updated to v0.45.0 with 319 tests, new networking sections (6.5-6.8).

### Tests

- 319 tests passing (19 new). New categories: Virtual Network Bus (6), Software-Defined Devices (6), W5500 Live Networking (5), Wire Protocol ETH (2).

---

## [0.44.0] - 2026-04-15

### Added - Hazard3 ISA Extensions, RP2350 Memory Fixes

- **Hazard3 ISA Extensions**: Implemented Zba, Zbb, Zbs, Zcb, and Zcmp extensions. MicroPython Pico 2 RISC-V now executes through boot and initializes peripherals.
- **Dynamic Dual-Core SRAM**: Fixed `mem_read32_dual` and `mem_write32_dual` to dynamically respect RP2350's 520KB SRAM size.
- **RP2350 ARM Boot Fixes**: Enabled ROM area access and TIMER1 ticking for Cortex-M33 firmware.
- **UF2 Loader Improvements**: Added support for RP2350 "Absolute" family ID (`0xE48BFF57`) and increased flash bounds to 16MB.

### Tests

- 300 tests passing, zero warnings.

---

## [0.43.0] - 2026-03-21

### Added - littleOS RP2350 Boot Fixes (M33 520KB SRAM, RP2350 Peripheral Routing)

- **M33 520KB SRAM**: Cortex-M33 mode now uses a 520KB SRAM buffer (0x20000000-0x20082000) instead of the RP2040's 264KB. Set via `mem_set_ram_ptr()` + `rp2350_sram_ptr` global so `cpu_bind_core_context()` preserves the expanded SRAM during execution.
- **RP2350 peripheral routing in ARM membus**: When `membus_rp2350_mode=1`, the shared ARM membus routes reads/writes to RP2350-specific peripherals (TICKS, POWMAN, QMI, OTP, BOOTRAM, TIMER1, GLITCH, CORESIGHT, ACCESSCTRL) via `rp2350_periph_match/read/write`. Previously only available in the RV membus path.
- **RP2350 SYSINFO CHIP_ID**: `sysinfo_read()` returns RP2350 chip ID when in RP2350 mode (M33 or RV32).
- **ROM write suppression**: Writes to address 0x00000000-0x00007FFF (ROM area) silently ignored instead of logged as unmapped. RP2350 firmware writes to VTOR at address 0 during boot.
- **littleOS pico2 ARM tested**: Built with Pico SDK 2.x for `pico2` target (rp2350-arm-s). Loads and executes **171 million instructions** in 5 seconds. M33 CPUID, BASEPRI, 520KB SRAM all active.
- **littleOS pico2 RISC-V tested**: Built for `pico2_riscv` target (rp2350-riscv). Picobin boot at PC=0x10000036. Executes **248 million instructions** in 5 seconds with ICache 99.97% hit rate.
- **Both firmwares execute through boot code**: Firmware initializes, copies code to SRAM, and enters main execution loop. No UART/USB output yet (requires USB CDC enumeration completion).

### Changed

- `src/membus.c`: Added `membus_rp2350_mode`, `membus_rp2350_periph`, `rp2350_sram_ptr` globals. RP2350 peripheral routing in read/write paths. ROM write suppression. RP2350 SYSINFO CHIP_ID.
- `src/cpu.c`: `cpu_bind_core_context()` uses `rp2350_sram_ptr` when in RP2350 mode.
- `src/main.c`: M33 mode allocates 520KB SRAM, sets `rp2350_sram_ptr`, initializes RP2350 peripherals. RV mode also sets `membus_rp2350_mode`.

### Tests

- 300 tests passing (RP2040 tests unaffected), zero warnings.

---

## [0.42.0] - 2026-03-20

### Added - Picobin Boot, Real Pico 2 Firmware Support

- **Picobin IMAGE_DEF parser** (`picobin.c`): Scans first 4KB of flash for RP2350 picobin blocks (magic `0xFFFFDED3`). Parses IMAGE_TYPE (ARM/RISC-V, RP2040/RP2350), ENTRY_POINT (PC + SP), and VECTOR_TABLE items. Firmware entry point and stack pointer extracted automatically from the picobin block.
- **Real Pico 2 RISC-V firmware tested**: MicroPython v1.27.0 for RPI_PICO2-RISCV successfully loads and begins execution. Picobin block at flash offset 0x0014 identified as RISC-V/RP2350, entry PC=0x10000036, SP=0x20082000. 416 instructions execute through boot code before entering WFI wait state.
- **UF2 loader expanded to 4MB**: Bounds check uses `FLASH_SIZE_MAX` (4MB) instead of `FLASH_SIZE` (2MB), allowing RP2350 firmware with blocks up to 4MB offset to load.

### Files Added

- `include/rp2350_rv/picobin.h` — Picobin block format definitions and parser API
- `src/rp2350_rv/picobin.c` — Picobin IMAGE_DEF scanner and item parser

### Tests

- 300 tests passing, zero warnings.

---

## [0.41.0] - 2026-03-20

### Added - Cortex-M33 Support (`-arch m33`), Complete RP2350 Dual-Architecture

- **Cortex-M33 CPU mode** (`-arch m33`): RP2350 ARM mode using the existing Thumb-2 engine (cpu.c + instructions.c + thumb32.c) with M33-specific overlay. Reuses all existing instruction handlers — M33 is a superset of M0+.
- **M33 CPUID**: SCB at 0xE000ED00 returns Cortex-M33 identifier (0x410FD210) instead of M0+ (0x410CC601). `nvic_cpuid_value` variable allows runtime switching.
- **BASEPRI register**: MSR/MRS support for SYSm=0x11 (BASEPRI) and SYSm=0x12 (BASEPRI_MAX). BASEPRI_MAX only increases the threshold (write-if-greater semantics).
- **M33 auto-detection**: UF2 family ID 0xE48BFF59 (RP2350-ARM) auto-selects `-arch m33` mode.
- **Architecture enum extended**: `ARCH_M33` added alongside `ARCH_M0PLUS` and `ARCH_RV32`.
- **4 Cortex-M33 unit tests**: CPUID switching, BASEPRI read/write/BASEPRI_MAX semantics, SDIV instruction, MOVW instruction.
- **Complete tri-architecture support**: `-arch m0+` (RP2040), `-arch m33` (RP2350 ARM), `-arch rv32` (RP2350 RISC-V). All three share the same peripheral infrastructure.

### Files Added

- `src/rp2350_arm/m33_cpu.c` — M33 overlay initialization (BASEPRI, CPUID)

### Changed

- `include/rp2350_arm/m33_cpu.h` — Full M33 header with BASEPRI API, CPUID constant
- `include/nvic.h` — Added `nvic_cpuid_value` extern
- `src/nvic.c` — CPUID register returns `nvic_cpuid_value` (runtime-configurable)
- `src/instructions.c` — MSR/MRS handlers support BASEPRI (SYSm 0x11) and BASEPRI_MAX (SYSm 0x12)
- `src/main.c` — ARCH_M33 enum, `-arch m33` flag, M33 auto-detection, M33 banner, m33_init_overlay() call

### Tests

- 300 tests passing (4 new M33 tests), zero warnings.

---

## [0.40.0] - 2026-03-20

### Added - SDK-Compatible Bootrom, RISC-V GDB, 4MB Flash, 20 RV Tests

- **SDK-compatible ROM function table**: RP2350 bootrom now contains a complete ROM function table with lookup mechanism at 0x0300 (RISC-V code). 9 ROM functions at well-known addresses (0x0400+): memcpy, memset, popcount32, clz32, ctz32, reverse32, flash_range_erase, flash_range_program, reboot. Functions intercepted by `rv_rom_intercept()` and executed natively in C.
- **ROM magic header**: 'RP\x02' at offset 0x10 with function table pointer (0x0100), data table pointer (0x0200), and lookup function pointer (0x0300). Compatible with Pico SDK `rom_func_lookup()`.
- **ROM table lookup function**: RISC-V code at 0x0300 that iterates function table entries [32-bit code, 32-bit address] and returns matching function pointer.
- **Boot code improvements**: Bootrom now sets mtvec to trap handler (0x0004) via CSRRW instruction, enabling proper trap handling before firmware sets its own mtvec.
- **RISC-V GDB stub**: Architecture-aware register access — detects `-arch rv32` and switches to 33-register layout (x0-x31 + PC) instead of ARM's 17 registers (R0-R15 + xPSR). Hart pointers (`gdb_rv_harts[]`) set from main.c execution loop.
- **4MB flash support**: Flash array increased to 4MB (`FLASH_SIZE_MAX`) for RP2350 compatibility (Pico 2 ships with 4MB). RP2040 mode still defaults to 2MB (`FLASH_SIZE`). Size constants: `FLASH_SIZE_2MB`, `FLASH_SIZE_4MB`, `FLASH_SIZE_16MB`.
- **20 RISC-V unit tests**: Comprehensive test coverage across 5 categories:
  - RISC-V CPU (12 tests): init, reset, ADDI, LUI, ADD/SUB, BEQ branching, SW/LW load/store, MUL/DIV, JAL/JALR, compressed C.LI/C.ADDI, CSR mhartid, trap enter/return
  - RISC-V CLINT (2 tests): mtime ticking, timer interrupt delivery
  - RISC-V Memory Bus (2 tests): SRAM read/write with aliases, bootrom initialization
  - RISC-V ICache (1 test): insert/lookup/hit tracking
  - RP2350 Peripherals (3 tests): BOOTRAM byte/word access, TIMER1 alarm firing, Hazard3 CSR MEIE/MLEI with CLINT integration

### Tests

- 296 tests passing (20 new RISC-V tests), zero warnings.

---

## [0.39.0] - 2026-03-20

### Added - Complete RP2350 Hazard3 Emulation (All 3 Tiers)

- **Hazard3 custom CSRs**: meie0/meie1 (external IRQ enable), meip0/meip1 (external IRQ pending, read-only), mlei (lowest enabled pending IRQ), meiea/meipa/meifa/meicontext (IRQ array access). CSR writes update CLINT ext_enable in real-time.
- **Hardware stack protection**: mstack_base/mstack_limit CSRs for SP bounds checking (Hazard3 extension).
- **RP2350 peripheral module** (`rp2350_periph.c`): Unified implementation of 9 new RP2350 peripherals:
  - TICKS (0x40108000): 9 tick generators (proc0/1, timer0/1, watchdog, RISC-V, ref, ADC) with CTRL + CYCLES registers.
  - POWMAN (0x40100000): Power manager with VREG/BOD control, AON timer, power domain state.
  - QMI (0x400D0000): QSPI Memory Interface with direct-mode CSR, M0/M1 timing/format/command, address translation.
  - OTP (0x40120000/0x40130000): 8192-row OTP memory with controller registers and data readout (16-bit per row).
  - BOOTRAM (0x400E0000): 256-byte boot scratch RAM with byte/word access.
  - TIMER1 (0x400B8000): Second hardware timer (same register layout as RP2040 timer, with alarm checking).
  - TIMER0 (0x400B0000): RP2350 timer address redirect to RP2040 timer at 0x40054000.
  - GLITCH (0x40158000): Glitch detector register storage.
  - CORESIGHT (0x40140000): CoreSight trace register storage.
  - ACCESSCTRL (0x40160000): Peripheral access control (default all-access).
- **PIO2**: Third PIO block at 0x50400000 — `PIO_NUM_BLOCKS` increased to 3, `pio_match()` updated.
- **48-pin GPIO**: `NUM_GPIO_PINS` expanded from 30 to 48, interrupt register arrays expanded to 6 (from 4).
- **RP2350 SIO**: CPUID returns RP2350 identifier, GPIO_HI registers for pins 32-47 (out/oe/in), hart 1 launch mailbox.
- **Hart 1 launch protocol**: SIO mailbox at 0xD00001C0 — hart 0 writes entry/SP/arg, then triggers launch. Main loop detects pending launch and resets hart 1 with specified registers.
- **RISC-V instruction cache**: 64K-entry direct-mapped cache for flash/ROM instruction fetches. Avoids repeated memory bus reads. Reports hit/miss stats on exit.
- **RISC-V semihosting**: EBREAK with a0=0x20026 triggers SYS_EXIT (emulator shutdown).

### Files Added

- `include/rp2350_rv/rp2350_periph.h` — RP2350 peripheral state structures and API
- `src/rp2350_rv/rp2350_periph.c` — TICKS, POWMAN, QMI, OTP, BOOTRAM, TIMER1, GLITCH, CORESIGHT, ACCESSCTRL
- `include/rp2350_rv/rv_icache.h` — RISC-V instruction cache (header-only, inline functions)

### Changed

- `rv_cpu.h`: Added Hazard3 CSR defines (meie0/1, meip0/1, mlei, mstack_base/limit), stack protection fields, icache pointer.
- `rv_cpu.c`: CSR read/write handles Hazard3-specific CSRs, instruction fetch uses icache for flash/ROM.
- `rv_membus.h/c`: Added rp2350_periph_state_t, hart launch mailbox, GPIO_HI registers, RP2350 SIO handler.
- `pio.h/c`: PIO_NUM_BLOCKS=3, PIO2_BASE=0x50400000, pio_match() updated.
- `gpio.h`: NUM_GPIO_PINS=48, interrupt register arrays expanded to 6.

### Tests

- 276 tests passing, zero warnings.

---

## [0.38.0] - 2026-03-20

### Added - RP2350 RISC-V Full Integration (CLINT, Memory Bus, Bootrom, Firmware Auto-Detect)

- **RISC-V CLINT interrupt controller** (`src/rp2350_rv/rv_clint.c`): Machine timer (mtime/mtimecmp, 64-bit), software interrupts (MSIP per hart), external interrupt aggregation. Memory-mapped at 0xD0000100 in SIO space. Supports vectored and direct mtvec modes.
- **RP2350 memory bus** (`src/rp2350_rv/rv_membus.c`): 520KB SRAM (0x20000000-0x20082000) with alias support, 32KB ROM, flash access, CLINT routing. Falls through to shared RP2040 peripheral bus for UART/SPI/I2C/GPIO/etc.
- **RP2350 RISC-V bootrom** (`src/rp2350_rv/rv_bootrom.c`): Generated RISC-V code in 32KB ROM — sets SP to top of SRAM (0x20082000), sets GP to SRAM base, jumps to flash entry (0x10000000). Trap handler at 0x0004 loops on unhandled traps.
- **Dual-hart execution**: Cooperative step loop for both harts. Hart 1 halted until firmware launches. WFI support with interrupt wake.
- **CLINT mtime ticking**: Converts CPU cycles to microseconds via configurable cycles_per_us, matching `-clock` setting.
- **CLINT interrupt delivery**: Checks mip/mie/mstatus.MIE each step. Priority: MEIP > MSIP > MTIP. WFI wake on any pending+enabled interrupt.
- **UF2 family ID detection**: Reads UF2 flags bit 13 (family present) and identifies RP2040 (0xE48BFF56), RP2350-ARM (0xE48BFF59), RP2350-RV (0xE48BFF5A).
- **ELF RISC-V support**: Accepts EM_RISCV (243) ELF32 binaries in addition to EM_ARM (40).
- **Firmware auto-detection**: When `-arch` not specified, auto-detects architecture from UF2 family ID or ELF machine type and switches execution mode automatically.
- **RV CPU memory routing**: All memory accesses in `rv_cpu_step()` now route through RP2350 memory bus (520KB SRAM, ROM, CLINT) instead of RP2040 global membus.
- **Banner after load**: Architecture banner displayed after firmware loading and auto-detection, so it always reflects the correct mode.

### Files Added

- `include/rp2350_rv/rv_clint.h` — CLINT state, interrupt constants, API
- `src/rp2350_rv/rv_clint.c` — CLINT timer, register access, interrupt delivery
- `include/rp2350_rv/rv_membus.h` — RP2350 memory bus state and API
- `src/rp2350_rv/rv_membus.c` — 520KB SRAM, ROM, CLINT, peripheral routing
- `include/rp2350_rv/rv_bootrom.h` — Bootrom generator API
- `src/rp2350_rv/rv_bootrom.c` — RISC-V bootrom code generation

### Tests

- 276 tests passing, zero warnings. RP2040 tests unaffected by RP2350 changes.

---

## [0.37.0] - 2026-03-20

### Added - RP2350 RISC-V Hazard3 Support (Phase 1+2), Complete Exception Model

- **RISC-V Hazard3 CPU engine** (`src/rp2350_rv/rv_cpu.c`): Full RV32I base integer instruction set (37 instructions) plus M extension (multiply/divide). Separate architecture directory with clean ISA abstraction.
- **RV32I instructions**: LUI, AUIPC, JAL, JALR, BEQ/BNE/BLT/BGE/BLTU/BGEU, LB/LH/LW/LBU/LHU, SB/SH/SW, ADDI/SLTI/SLTIU/XORI/ORI/ANDI/SLLI/SRLI/SRAI, ADD/SUB/SLL/SLT/SLTU/XOR/SRL/SRA/OR/AND, FENCE, ECALL, EBREAK.
- **RV32M extension**: MUL, MULH, MULHSU, MULHU, DIV, DIVU, REM, REMU with correct edge cases (div-by-zero returns 0xFFFFFFFF, INT_MIN/-1 wraps).
- **RV32C compressed extension**: Full 16-bit compressed instruction set — C.LW, C.SW, C.LWSP, C.SWSP, C.ADDI, C.LI, C.LUI, C.ADDI16SP, C.SRLI, C.SRAI, C.ANDI, C.SUB, C.XOR, C.OR, C.AND, C.J, C.JAL, C.JR, C.JALR, C.BEQZ, C.BNEZ, C.SLLI, C.MV, C.ADD, C.ADDI4SPN, C.EBREAK, C.NOP. All three quadrants (Q0/Q1/Q2) decoded.
- **RV32A atomic extension**: LR.W (load-reserved), SC.W (store-conditional), AMOSWAP.W, AMOADD.W, AMOAND.W, AMOOR.W, AMOXOR.W, AMOMIN.W, AMOMAX.W, AMOMINU.W, AMOMAXU.W. Reservation tracking with per-hart valid/address state.
- **`-arch` flag**: Runtime ISA selection — `-arch m0+` (default, RP2040 ARM) or `-arch rv32` (RP2350 Hazard3 RISC-V). Banner and execution loop adapt to selected architecture.
- **RP2350 memory map**: 520KB SRAM, up to 16MB flash, new peripheral addresses defined in `rp2350_memmap.h`.
- **RP2350 peripheral stubs**: TRNG (xorshift random), SHA-256, OTP (blank), HSTX, TICKS — wired into membus for read/write access.
- **RISC-V execution loop**: Single-hart cooperative loop in `main.c` with stdin polling, timeout, and semihosting support.
- **RISC-V CSR support**: CSRRW/CSRRS/CSRRC + immediate variants. Tracks mstatus, misa, mie, mip, mtvec, mepc, mcause, mtval, mscratch, mhartid, mcycle, minstret.
- **RISC-V trap handling**: Direct + vectored mtvec modes, MIE/MPIE/MPP save/restore, MRET instruction, alignment fault traps.
- **Exception tail-chaining**: On exception return, checks for pending higher-priority exceptions and skips unstack/restack (ARMv6-M optimization).
- **Late-arriving interrupts**: During exception stacking, detects higher-priority pending IRQ and switches handler without re-stacking.
- **FAULTMASK register**: MSR/MRS support for SYSm=0x13, blocks all exceptions except NMI, auto-clears on exception return. Context-switched across cores.
- **VREG_AND_CHIP_RESET full implementation**: Replaces stub with real register set (VREG EN/VSEL/ROK, BOD EN/VSEL, CHIP_RESET had_por/had_run/had_psm W1C flags).
- **Multi-architecture directory structure**: `src/rp2040/`, `src/rp2350_rv/`, `src/rp2350_arm/` (placeholder).

### Files Added

- `include/rp2350_rv/rv_cpu.h` — RISC-V CPU state, CSR definitions, instruction decode helpers
- `src/rp2350_rv/rv_cpu.c` — RV32I+M fetch/decode/execute engine, CSR access, trap handling
- `include/rp2350_arm/m33_cpu.h` — Cortex-M33 placeholder

### Tests

- 276 tests passing, zero warnings. RP2040 tests unaffected by new RV code.

---

## [0.36.0] - 2026-03-20

### Added - TAP Auto-Configuration, FAT Auto-Scan, and Warning-Free Build

- **TAP full host-side configuration**: `tapif_open()` now automatically assigns 192.168.4.1/24 to the TAP interface, brings it UP, enables IP forwarding, and sets up NAT masquerade via iptables/nft. On close, NAT rules are removed and forwarding is restored. No manual `ip addr add` needed.
- **FAT partition auto-scan**: `-mount` without `-mount-offset` now scans the entire `cpu.flash[]` (UF2 firmware + persisted data) for a valid FAT BPB (0x55AA signature + valid geometry). Automatically finds CircuitPython's FAT12 at 0x181000 or any other offset.
- **`-mount` works without `-flash`**: Volatile mount from UF2-loaded flash data (changes lost on exit). With `-flash`, changes persist across runs.

### Fixed

- **Flash initialized to 0xFF**: `cpu.flash[]` now starts erased (all 0xFF) matching real RP2040 hardware, fixing flash persistence sector detection.
- **FAT12 filesystem support**: FAT driver handles FAT12 (12-bit packed entries, EOC 0xFF8) in addition to FAT16.
- **FUSE flash mutex race**: ROM flash writes now lock `fuse_flash_mutex`.
- **TAP persistent read errors**: `cyw43_tap_poll()` closes TAP fd on error instead of spin-polling.
- **CYW43 PIO buffer overflow**: `pio_resp_buf` copy length clamped to buffer size.
- **All compiler warnings resolved**: Fixed unused variables (`addr` in thumb32, `raw_best_ms` in benchmark), unused parameters (`ifname` in setup_nat), uninitialized variables (`off` in devtools), `strncpy` truncation (replaced with `memcpy`+`memset`), suppressed GCC 15 false-positive `stringop-overflow` from system headers.

### Changed

- **`build.sh` rewritten**: Auto-detects FUSE, supports `--clean`/`--no-fuse`/`--release`/`--debug`/`--help`. No longer destructive (no `git pull` or `rm -rf`).
- **CMakeLists.txt updated**: Version 0.36.0, FUSE definitions applied to all targets, deduplicated source lists, build summary output.

### Tests

- 276 tests passing, zero compiler warnings.

---

## [0.35.0] - 2026-03-20

### Added - Advanced Developer Tools

- **ELF symbol loading** (`-symbols <elf>`): Parses .symtab/.strtab from ELF32 files for function name resolution in hotspots, profiles, callgraphs, crash reports, and memory watch logs.
- **Call graph** (`-callgraph <file>`): Tracks BL/BLX calls to build caller→callee graph with call counts. DOT format output for Graphviz visualization.
- **Stack watermark** (`-stack-check`): Per-core SP high-water mark tracking. Reports peak stack depth on exit with warnings if SP approaches RAM base.
- **IRQ latency profiling** (`-irq-latency`): Measures cycles from `nvic_signal_irq()` to exception handler entry. Reports min/avg/max per IRQ number.
- **Bus transaction logging** (`-log-uart`, `-log-spi`, `-log-i2c`): Logs every byte TX/RX with hex and printable representation to stderr.
- **GPIO VCD trace** (`-gpio-trace <file>`): Records all GPIO pin changes with cycle-accurate timestamps in Value Change Dump format for GTKWave/PulseView.
- **Scripted I/O** (`-script <file>`): Timestamped UART/GPIO input injection from text files (`100ms: uart0 "hello\n"`, `200ms: gpio25 1`).
- **Expected output matching** (`-expect <file>`): Captures stdout (UART + USB CDC) and compares against golden file on exit. Exit 0 on match, 1 on diff with byte-level diff location.
- **Memory watch log** (`-watch <addr[:len]>`): Logs every read/write to an address range to stderr with PC and symbol context. Up to 8 simultaneous regions.
- **Fault injection** (`-inject-fault <spec>`): Schedule hardware faults at cycle counts: `flash_bitflip:cycle:addr`, `ram_corrupt:cycle:addr`, `brownout:cycle`.
- **Cycle profiling** (`-profile <file>`): Per-PC cycle accounting with CSV output. Combined with `-symbols`, gives per-function timing breakdown.
- **Memory heatmap** (`-mem-heatmap <file>`): Tracks read/write frequency per 256-byte RAM block. CSV output for visualization.

### Files Modified

- `include/devtools.h` + `src/devtools.c` — All new tools and symbol table loader
- `src/thumb32.c` — Callgraph recording on BL instructions
- `src/nvic.c` — IRQ latency pend timestamp recording
- `src/uart.c` — UART TX bus logging and expect capture hooks
- `src/usb.c` — USB CDC expect capture hook
- `src/gpio.c` — GPIO VCD trace on SIO output writes
- `src/membus.c` — Memory watch and heatmap hooks on RAM read/write fast paths
- `src/cpu.c` — Profile, stack check, IRQ cycle counter in cpu_step hot path

### Tests

- 276 tests passing. No performance regression (all tools gated behind `__builtin_expect(flag, 0)`).

---

## [0.34.0] - 2026-03-20

### Added - Developer Tools, Missing Peripherals, and Performance Audit

- **SYSCFG peripheral** (0x40004000): NMI mask, proc config, debug force, memory power-down registers. Fully wired with atomic aliases.
- **TBMAN peripheral** (0x4006C000): Testbench Manager returns PLATFORM=ASIC (0x01) matching real RP2040 hardware.
- **ARM semihosting** (`-semihosting`): Intercepts BKPT #0xAB for SYS_WRITEC/WRITE0/WRITE/READC/EXIT/EXIT_EXTENDED. Enables test frameworks (Unity, CppUTest) and newlib rdimon specs.
- **Code coverage** (`-coverage <file>`): Bitmap tracking executed 16-bit-aligned PCs across flash and RAM. Dumps binary file with header on exit; reports summary statistics.
- **Hotspot profiling** (`-hotspots [N]`): 256K-entry hash map counting per-PC execution frequency. Reports top-N addresses by region (flash/rom/ram) on exit.
- **Instruction trace** (`-trace <file>`): Streams (PC, opcode, cycles) tuples as 8-byte binary records for offline analysis. Binary format with header.
- **Exit code hook** (`-exit-code <addr>`): Reads uint32 from a RAM address on halt and uses it as the process exit code. Enables CI test result reporting.
- **Timeout enforcement** (`-timeout <seconds>`): Wall-clock limit via SIGALRM. Returns exit code 124 (GNU timeout convention) when exceeded.

### Fixed

- **JIT timing undercount**: `timing_lut[]` returns 0 for dynamic-cost instructions (PUSH/POP/LDMIA/STMIA). Non-terminal JIT instructions were accumulating 0 cycles, starving SysTick and hanging littleOS benchmarks. Fix: fall back to `timing_instruction_cycles()` when LUT returns 0.
- **JIT invalidation O(16K) per RAM write**: `jit_invalidate_addr()` had an inverted early-return — it scanned all 16,384 blocks for every STR to RAM despite JIT only compiling flash/ROM code. This caused `memcpy` to hang. Fix: early-return for RAM addresses.
- **JIT CBZ/CBNZ not terminal**: CBZ (0xB1/0xB3) and CBNZ (0xB9/0xBB) were missing from the JIT terminal set, allowing blocks to execute past conditional branches.
- **JIT compile bounds check**: Used `&&` instead of `||` for ROM/flash range validation during block compilation.

### Performance

- JIT block max: 32→64 instructions; removed `__attribute__((packed))` from block struct.
- JIT terminal check: bitmap lookup replaces 9 sequential if-else branches.
- membus: RAM read/write promoted to first check (before flash/XIP). GDB watchpoint calls gated with `__builtin_expect(gdb.active, 0)`.
- Synthetic benchmark: 182→161 MIPS (JIT, regression from 64-insn blocks but real workloads benefit).
- littleOS JIT: was HUNG, now completes in 3447ms (matches no-JIT exactly).

### Files Added

- `include/devtools.h` + `src/devtools.c` — Developer tools (semihosting, coverage, hotspots, trace, SYSCFG, TBMAN)

### Tests

- 276 tests passing.

---

## [0.33.0] - 2026-03-20

### Added - Privilege Escalation, Watchdog Hardening, and Dual-Core Correctness

- Automatic privilege escalation: `-tap` and `-mount` flags now detect when root is needed, explain why, and re-exec via `sudo` with `PICOEMU_ESCALATED` env guard to prevent loops. Falls back with a manual command hint on failure.
- Help text annotates privileged flags with `(sudo)` so users know before running.
- Watchdog reboot now fully resets multicore state: `num_active_cores` reset to 1, Core 1 bootrom launch state machine cleared, spinlocks and shared RAM zeroed, `active_core` reset to CORE0. Firmware must re-launch Core 1 through the standard FIFO protocol after reboot.
- `nvic_init()` now calls `systick_reset()` so both cores' SysTick counters are properly cleared on watchdog reboot and peripheral re-initialization.
- `dual_core_init()` resets the Core 1 bootrom state machine (`waiting_for_launch`, `launch_count`) preventing stale launch state from surviving across reboots.

### Fixed

- Watchdog reboot left `num_active_cores = 2` from Core 1 auto-launch, causing the emulator to step a halted Core 1 after reboot instead of letting firmware re-launch it.
- Watchdog reboot did not clear spinlocks, shared RAM, or the Core 1 bootrom handshake state, potentially causing firmware to see stale inter-core state.
- SysTick state survived watchdog reboot because `systick_reset()` was never called from `nvic_init()` or the peripheral reset path.
- Test `test_num_active_cores_default` was invalidated by `setup()` setting `num_active_cores = MAX_CORES` before the test ran.

### Tests

- 276 tests passing (was 274), including watchdog multicore reset correctness and updated core pool assertions.

---

## [Unreleased - pre-0.33.0] - 2026-03-20

### Changed - Maintenance, Hardening, and Documentation Consolidation

- Hardened the UF2 loader against oversized payloads and overflowed flash writes.
- Hardened ELF `PT_LOAD` handling with overflow-safe bounds checks and `p_filesz <= p_memsz` validation.
- Watchdog and `SYSRESETREQ` reboot paths now reinitialize the full runtime peripheral set instead of a partial reset.
- Core pool registry updates now hold a single lock window for read/modify/write operations.
- Wire transport now handles partial `SOCK_STREAM` reads and writes safely without desynchronizing frames.
- `-stdin` now stages host input until a guest console is ready, preserving littleOS interactive shells while still delivering early piped or interactive input to USB CDC firmware such as MicroPython.
- Consolidated the old `UPDATES.md` history into this file and refreshed `README.md`, `Pico-emu_Guide.md`, and `docs/`.
- Added end-to-end regression coverage for memory-mapped alias paths including flash XIP aliases, NVIC subword MMIO, XIP SSI, IO_QSPI, PADS_QSPI, and BUSCTRL.
- Added exception-path regression coverage for SVCall entry/return, IRQ delivery through `cpu_step()`, nested exception unwind, invalid-PC HardFault entry, and double-HardFault lockup.
- Fixed the remaining `PADS_QSPI` decode overlap so QSPI pad accesses no longer fall through the generic `PADS_BANK0` path.
- Tightened the CPU hot path with direct ROM/flash/RAM halfword fetches and earlier JIT block dispatch, and added a tunable `-thread-quantum` for host-threaded execution.

### Tests

- 274 tests passing, including loader hardening, watchdog reset, core pool, wire transport, USB CDC RX readiness, stdin-routing regressions, memory-map alias coverage, and exception-path coverage

---

## [0.31.0] - 2026-03-13

### Added - Pico W Connectivity and JIT Acceleration

- CYW43 / Pico W emulation with PIO-backed gSPI transport, WLAN framing, and fake scan/connect flows
- TAP bridge support for moving emulated WLAN Ethernet frames onto a host TAP interface
- JIT basic-block compilation for hot flash/ROM paths (`-jit`) with execution statistics on exit
- Benchmark coverage for instruction-cache and JIT performance comparisons

### Files Added

- `include/cyw43.h` + `src/cyw43.c` - CYW43 WiFi emulation
- `include/tapif.h` + `src/tapif.c` - TAP bridge support
- `tests/benchmark.c` - Performance benchmark harness

### Files Modified

- `src/main.c` - `-wifi`, `-tap`, and `-jit` CLI handling
- `src/pio.c` - CYW43 gSPI FIFO interception and auto-detection
- `src/cpu.c` - JIT block cache and runtime reporting
- `CMakeLists.txt` - Added WiFi, TAP, and benchmark targets

---

## [0.30.0] - 2026-03-10

### Added - Advanced Debugging and CPU Execution Caching

- GDB write/read/access watchpoints (`Z2`/`Z3`/`Z4`) and conditional breakpoint monitor commands
- Dual-core GDB thread awareness for register access, stepping, and stop replies
- 64K decoded instruction cache for hot Thumb-1 dispatch paths
- ARMv6-M lockup handling for HardFault escalation during HardFault

### Files Modified

- `src/gdb.c` + `include/gdb.h` - Watchpoints, conditional breakpoints, dual-core thread support
- `src/membus.c` - Read/write watchpoint hooks on memory accesses
- `src/cpu.c` - Decoded instruction cache and double-fault lockup handling

---

## [0.29.0] - 2026-03-10

### Added - Per-Core Interrupt Behavior and littleOS Compatibility

- Per-core NVIC and SysTick behavior needed for shared interrupt lines on RP2040 dual-core firmware
- Per-core exception nesting and timer IRQ core-gating fixes
- littleOS boot and interactive shell support

### Files Modified

- `src/nvic.c` - Per-core interrupt enable and delivery behavior
- `src/timer.c` - Timer alarm delivery filtered by the active core's NVIC state
- `src/cpu.c` - Per-core exception bookkeeping
- `README.md` - Added littleOS coverage notes

---

## [0.28.0] - 2026-03-09

### Added - Host-Threaded Execution & Dynamic Core Allocation

**pthread-per-core Execution Model:**

- Each emulated RP2040 core runs in its own host pthread for true parallelism
- Big lock (mutex) synchronizes shared peripheral state between core threads
- WFI/WFE instructions put host threads to sleep (condition variable, zero CPU usage)
- Interrupt delivery (NVIC pend, SysTick, PendSV) wakes sleeping threads via condvar signal
- SEV instruction wakes all sleeping cores
- Cooperative round-robin still available as fallback (default when no `-cores` flag)

**Runtime Core Configuration:**

- `-cores N` flag: 1 for single-core, 2 for dual-core (default: 2)
- `-cores auto`: queries core pool for optimal allocation based on host CPUs and running instances
- Threaded mode automatically enabled when `-cores` is specified

**Multi-Instance Core Pool:**

- File-based registry (`/tmp/picoemu-corepool.reg`) tracks running picoemu instances
- Each instance registers its PID and allocated core count
- `corepool_query_cores()` recommends cores based on host CPU count minus active allocations
- Stale entries (dead PIDs) automatically cleaned on each access
- Process-safe via `flock()` file locking

### Files Added

- `include/corepool.h` + `src/corepool.c` - Core pool manager (threading + multi-instance)

### Files Modified

- `include/emulator.h` - `MAX_CORES`, `num_active_cores`, `is_wfi` flag in `cpu_state_dual_t`
- `src/cpu.c` - WFI-aware `dual_core_step()`, `corepool_wake_cores()` on core1 launch
- `src/instructions.c` - WFI/WFE set `is_wfi` flag, SEV clears all
- `src/nvic.c` - `corepool_wake_cores()` on interrupt pend (NVIC, SysTick, PendSV)
- `src/main.c` - `-cores` flag, threaded execution loop, core pool init/register/cleanup
- `CMakeLists.txt` - Added corepool.c, pthread linkage
- `tests/test_suite.c` - 6 new tests (host CPU detection, pool register/unregister, query, WFI flag)

### Tests

- 255 tests passing (249 + 6 new core pool/threading tests)

---

## [0.27.0] - 2026-03-09

### Added - Storage Devices & Flash Write-Through

**Flash Write-Through Persistence:**

- Every `flash_range_erase` and `flash_range_program` immediately syncs to disk file
- Enables external mounting of flash filesystem at runtime (no need to wait for emulator exit)
- New module: `storage.c` / `storage.h`

**SD Card SPI Emulation:**

- Full SPI-mode protocol state machine for SDHC cards
- CSD v2.0 and CID register emulation
- Commands: CMD0/8/9/10/12/13/16/17/18/24/25/55/58, ACMD41
- Single-block and multi-block read/write
- File-backed storage image
- CLI: `-sdcard <path>`, `-sdcard-spi <0|1>`, `-sdcard-size <MB>`
- Defaults to SPI1 via `spi_attach_device()` callback
- New module: `sdcard.c` / `sdcard.h`

**eMMC SPI Emulation:**

- CMD1 initialization, EXT_CSD via CMD8
- Sector addressing for large storage
- File-backed storage image
- CLI: `-emmc <path>`, `-emmc-spi <0|1>`, `-emmc-size <MB>`
- Defaults to SPI0 via `spi_attach_device()` callback
- New module: `emmc.c` / `emmc.h`

**General:**

- Periodic flush every ~1M steps + flush on exit for both SD and eMMC
- Both storage devices attach via `spi_attach_device()` callbacks

### Files Added

- `include/storage.h` + `src/storage.c` - Flash write-through persistence
- `include/sdcard.h` + `src/sdcard.c` - SD card SPI emulation
- `include/emmc.h` + `src/emmc.c` - eMMC SPI emulation

### Files Modified

- `src/rom.c` - Flash write-through integration
- `src/main.c` - CLI flags for `-sdcard`, `-emmc`, init/cleanup/flush
- `CMakeLists.txt` - Added storage.c, sdcard.c, emmc.c

---

## [0.26.0] - 2026-03-09

### Added - Networking, Device Callbacks, Multi-Instance Wiring

**UART-to-TCP Network Bridge:**

- `-net-uart0 <port>` / `-net-uart1 <port>`: Bridge UART to TCP server socket
- `-net-uart0-connect <host:port>`: Connect UART to remote TCP host
- Non-blocking I/O with TCP_NODELAY for low-latency serial communication
- Automatic client accept/disconnect handling in server mode
- New module: `netbridge.c` / `netbridge.h`

**SPI Functional Upgrade:**

- 8-deep TX/RX FIFOs (PL022 spec-compliant)
- Device callback interface: `spi_attach_device(spi_num, xfer_fn, cs_fn, ctx)`
- Full-duplex byte exchange through attached device on SSPDR write
- TX/RX interrupt generation at half-full thresholds
- Status register reflects actual FIFO state (TFE, TNF, RNE, RFF, BSY)

**I2C Functional Upgrade:**

- 16-deep RX FIFO (DW_apb_i2c spec-compliant)
- Device callback interface: `i2c_attach_device(i2c_num, addr, write_fn, read_fn, start_fn, stop_fn, ctx)`
- Multiple devices per bus (up to 8), addressed by 7-bit I2C address
- DATA_CMD read/write/stop/restart bits processed immediately
- RX_FULL/TX_EMPTY/STOP_DET interrupt generation
- Proper CLR_* registers for individual interrupt clearing

**Multi-Instance Wire Protocol:**

- `-wire-uart0 <path>` / `-wire-uart1 <path>`: Wire UART between two Pico-emu instances
- `-wire-gpio <path>`: Wire GPIO pins between instances
- Unix domain socket IPC with auto server/client negotiation
- First instance creates socket, second connects; both become peers
- UART TX on one instance arrives as UART RX on the other
- GPIO pin changes propagated between instances
- New module: `wire.c` / `wire.h`

### Files Added

- `include/netbridge.h` + `src/netbridge.c` - UART-to-TCP bridge
- `include/wire.h` + `src/wire.c` - Multi-instance wire protocol

### Files Modified

- `include/spi.h` + `src/spi.c` - Rewritten with FIFOs and device callbacks
- `include/i2c.h` + `src/i2c.c` - Rewritten with RX FIFO and device callbacks
- `src/uart.c` - TX routing through net bridge, wire, or stdout
- `src/main.c` - CLI flags, init/cleanup/poll for net bridge and wire
- `CMakeLists.txt` - Added netbridge.c and wire.c

---

## [0.25.0] - 2026-03-09

### Added - CircuitPython Support

**CircuitPython 10.1.3 boots and runs code.py via USB CDC stdio.**

Command: `./picoemu python/circuitpython.uf2 -stdin -clock 125`

**ROSC Peripheral (0x40060000)**:

- Ring Oscillator with CTRL, STATUS, RANDOMBIT, FREQA/B, DIV, PHASE, COUNT
- STATUS returns STABLE=1 (bit 31) + ENABLED when CTRL=0xFAB
- RANDOMBIT uses xorshift LFSR for pseudo-random bit generation
- Integrated into clocks module with atomic register aliases

**SIO QSPI GPIO Input**:

- SIO_GPIO_HI_IN (0xD0000008) returns QSPI pin state (CS high, data lines pulled up)
- GPIO offset routing in sio_read32() delegates to gpio module for GPIO-range offsets

**USB CDC Fixes**:

- CDC DTR signaling: SET_CONTROL_LINE_STATE (0x22) with DTR+RTS required for CircuitPython serial output
- CDC interface fix: Communication interface (class 0x02) preserved as cdc_iface, not overwritten by Data interface (class 0x0A)
- Skip SET_LINE_CODING OUT data phase (causes hangs with some firmware)
- CDC buf_ctrl requires both AVAILABLE and FULL bits for data reads

### Files Modified

- `include/clocks.h` - ROSC register defines and state fields
- `include/gpio.h` - SIO_GPIO_HI_IN define
- `src/clocks.c` - ROSC read/write handlers with LFSR RANDOMBIT
- `src/gpio.c` - SIO_GPIO_HI_IN case in gpio_read32
- `src/membus.c` - ROSC in is_clocks_addr(), GPIO offset routing in sio_read32()
- `src/usb.c` - CDC DTR, interface fix, skip SET_LINE_CODING, buf_ctrl fix

---

## [0.24.0] - 2026-03-09

### Added - MicroPython Support

**MicroPython v1.27.0 boots and runs REPL via USB CDC stdio.**

Command: `./picoemu python/micropython.uf2 -stdin -clock 125 -flash mpy.bin`

**USB Fixes**:

- Fixed buffer control bit definitions: BUFFER0 (lower halfword) instead of BUFFER1 (upper halfword)
- Added DPRAM byte/halfword access routing (read-modify-write for TinyUSB memcpy)
- Multi-packet IN accumulation for descriptors > 64 bytes (EP0 max packet size)
- CDC endpoint defaults (EP2 IN/OUT) when config descriptor parsing truncated
- Skip optional CDC class setup (SET_LINE_CODING/SET_CONTROL_LINE_STATE)

**Peripheral Stubs**:

- SYSINFO (0x40000000): CHIP_ID returns RP2040-B2, PLATFORM=ASIC
- IO_QSPI (0x40018000): 6 QSPI GPIO pins with STATUS/CTRL + interrupt registers
- PADS_QSPI (0x40020000): QSPI pad electrical control registers
- XIP SSI atomic aliases: SET/CLR/XOR at +0x2000/+0x3000/+0x1000 from 0x18000000

**Other Fixes**:

- ROM expanded to 16KB (matching real RP2040 bootrom)
- POP PC with EXC_RETURN: SP updated before exception return processing (critical for nested exceptions)

### Files Modified

- `include/rom.h` - ROM_SIZE 0x1000→0x4000
- `include/usb.h` - Buffer control bit definitions (BUFFER0), multi-packet IN fields
- `src/membus.c` - USB DPRAM byte/halfword routing, SYSINFO/IO_QSPI/PADS_QSPI stubs, XIP SSI aliases
- `src/usb.c` - Multi-packet IN, CDC endpoint defaults, skip CDC class setup
- `src/instructions.c` - POP EXC_RETURN SP fix

---

## [0.23.0] - 2026-03-09

### Changed - Clean Output Separation + Robustness

**Stdout/Stderr Separation**:

- All emulator boot, init, loader, and status messages redirected to stderr
- Firmware UART/USB CDC output is now the only thing on stdout
- Enables clean piping: `./picoemu firmware.uf2 -stdin > output.txt`
- Affected files: main.c, cpu.c, rom.c, uf2.c, elf.c, gdb.c

**Runtime Diagnostic Printf Gated Behind `-debug`**:

- Timer alarm/disarm/interrupt messages gated behind `cpu.debug_enabled`
- FIFO push/pop warnings gated behind `cpu.debug_enabled`
- IT instruction, UDF, BKPT, unimplemented instruction messages gated
- Eliminates all spurious stdout output during normal firmware execution

**BKPT and Unhandled 32-bit Instructions Now HardFault**:

- BKPT previously halted emulator (set PC=0xFFFFFFFF); now triggers HardFault exception
- Unhandled 32-bit Thumb instructions previously halted; now trigger HardFault
- Allows firmware HardFault handlers to catch these instead of crashing emulator

**Interactive Mode Instruction Limit**:

- 1B instruction safety limit now disabled when `-stdin` flag is active
- Enables long-running firmware (MicroPython REPL, interactive shells) to run indefinitely
- GDB mode already had this behavior; stdin mode now matches

### Files Modified

- `src/instructions.c` - BKPT→HardFault, gated printf for IT/UDF/BKPT/unimplemented
- `src/cpu.c` - Gated FIFO warnings, EXC_RETURN error, PC-out-of-bounds; boot messages→stderr
- `src/timer.c` - Gated all alarm/interrupt diagnostic printf
- `src/main.c` - All printf→fprintf(stderr), stdin disables instruction limit
- `src/rom.c`, `src/uf2.c`, `src/elf.c`, `src/gdb.c` - printf→fprintf(stderr)
- `tests/test_suite.c` - 237 tests (unchanged)

---

## [0.22.0] - 2026-03-09

### Added - SCB/NVIC Extensions + RTC Time Ticking

**CPUID Register**:
- `0xE000ED00` returns Cortex-M0+ identifier (0x410CC601)
- Implementer=ARM, Variant=0, Architecture=M0+, PartNo=0xC60, Revision=1

**NVIC IABR + Full IPR Range**:
- NVIC_IABR (0xE000E300) readable, tracks active interrupts
- IPR registers extended to IPR0-7 (covering all 26 RP2040 IRQs)

**RTC Time Ticking**:
- CTRL.LOAD strobe copies SETUP_0/1 into running time fields
- Clock ticks seconds via `rtc_tick()` in timing path (microsecond accumulator)
- Full calendar rollover: seconds→minutes→hours→days→months→years
- Leap year support
- RTC_1/RTC_0 return packed running time instead of raw setup values

**NVIC Debug Output Gating**:
- All NVIC printf output gated behind `cpu.debug_enabled`

### Files Modified

- `src/nvic.c` - CPUID, IABR, IPR0-7, debug printf gating
- `src/rtc.c` - Complete rewrite: LOAD strobe, ticking, calendar rollover
- `include/rtc.h` - Running time fields, tick_acc, rtc_tick() declaration
- `src/cpu.c` - rtc_tick() in timing_tick()
- `tests/test_suite.c` - 7 new tests (237 total)

---

## [0.21.0] - 2026-03-09

### Added - USB Device Enumeration + Flash Persistence

**USB Host Enumeration Simulation**:

- Full USB host state machine simulating device enumeration:
  - Bus reset → GET_DEVICE_DESCRIPTOR (8 bytes) → SET_ADDRESS
  - GET_DEVICE_DESCRIPTOR (full) → GET_CONFIGURATION_DESCRIPTOR (short + full)
  - SET_CONFIGURATION → CDC SET_LINE_CODING → SET_CONTROL_LINE_STATE (DTR+RTS)
- SIE_STATUS properly reflects VBUS_DETECTED, CONNECTED, BUS_RESET, SETUP_REC, TRANS_COMPLETE
- BUFF_STATUS tracking with W1C semantics, INTR/INTS dynamic computation
- Control transfer phase tracking (setup → data in/out → status in/out → done)
- Enumeration waits for PULLUP_EN (SIE_CTRL bit 16) before starting
- Paced by firmware EP0 buffer responses (polls buffer control for AVAILABLE/FULL)

**USB CDC Data Bridge**:

- Configuration descriptor parsing to find CDC bulk endpoints (class 0x0A, endpoint type 2)
- CDC bulk IN: firmware data printed to stdout
- CDC bulk OUT: `usb_cdc_rx_push()` injects stdin bytes into device
- `usb_step()` called from main loop advances enumeration and CDC transfer
- `stdio_usb_connected()` returns true after full enumeration

**Flash Persistence** (`-flash <path>`):

- On startup: loads flash file, restores non-firmware sectors (preserves UF2 firmware, restores filesystem)
- On exit: saves full 2MB flash image to file
- Smart sector detection: 4KB sectors compared against 0xFF to identify firmware vs filesystem
- Enables littlefs/FAT filesystem persistence across emulator runs

### Files Modified

- `include/usb.h` - Complete rewrite: enumeration enums, CDC fields, expanded state struct
- `src/usb.c` - Complete rewrite (~400 lines): enumeration engine, CDC bridge, control transfers
- `src/main.c` - `-flash` option, flash load/save, `usb_step()` in main loop, USB stdin bridging
- `docs/ROADMAP.md` - Sections 5.4 (USB) and 5.5 (Flash) marked COMPLETE

---

## [0.20.0] - 2026-03-09

### Added - GPIO Interrupts, PIO INTR, Dynamic Frequency

**GPIO Edge/Level Interrupt Detection**:

- Automatic INTR bit setting when pin values change via SIO writes or `gpio_set_input_pin()`
- Level interrupts: continuously recomputed from current pin state (not latched)
- Edge interrupts: latched on rising/falling transitions, cleared by W1C
- Triggers NVIC IRQ 13 (IO_IRQ_BANK0) through INTE/INTF/INTS chain
- `gpio_set_input_pin()` API for external input changes with event detection

**PIO INTR from FIFO Status**:

- INTR register dynamically computed from hardware state:
  - Bits [11:8]: SM IRQ flags
  - Bits [7:4]: TX FIFO not full (per SM)
  - Bits [3:0]: RX FIFO not empty (per SM)
- INTS = (INTR | INTF) & INTE for both IRQ0 and IRQ1
- IRQ check after each `pio_step()` cycle and after `pio_write32()`

**Dynamic Frequency Reporting**:

- FC0_RESULT computed from PLL_SYS registers: `(12MHz * FBDIV) / (REFDIV * POSTDIV1 * POSTDIV2)`
- `machine.freq()` returns actual configured frequency instead of hardcoded 125MHz
- Defaults to 125MHz when PLL not yet configured

### Files Modified

- `src/gpio.c` - Edge/level detection, `gpio_effective_pins()`, `gpio_detect_events()`, `gpio_set_input_pin()`
- `include/gpio.h` - `gpio_set_input_pin()` declaration
- `src/pio.c` - `pio_compute_intr()`, `pio_check_irq()`, dynamic INTR/INTS reads
- `src/clocks.c` - FC0_RESULT from PLL_SYS, FC0_REF_KHZ through FC0_SRC stubs
- `docs/ROADMAP.md` - Sections 5.1-5.3 marked COMPLETE

---

## [0.19.0] - 2026-03-08

### Added - ROM Soft-Float, HardFault, Exception Nesting, Peripheral IRQs

**ROM Soft-Float/Double**:

- BX LR stubs at 0x0500-0x0567 for 'SF'/'SD' ROM data tables
- Intercepted by PC check in `cpu_step()`, native C float/double operations
- Covers all standard operations: add, sub, mul, div, sqrt, trig, conversions

**ROM Flash Write**:

- `flash_range_erase()`: memset to 0xFF for specified sector range
- `flash_range_program()`: byte copy to flash for specified range
- Intercepted via ROM function table

**HardFault Exception**:

- Vector 3 triggered on bad PC, undefined instructions, unimplemented opcodes
- Replaces halt behavior with proper ARM exception entry

**Exception Nesting**:

- Stack of active exceptions (MAX_EXCEPTION_DEPTH=8) replaces single `current_irq`
- Nested exceptions restore previous exception on return
- EXC_RETURN 0xFFFFFFFD (thread mode PSP) accepted

**SIO Interpolators**:

- 2 per core at 0xD0000080-0xD00000FF
- ACCUM0/1, BASE0/1/2, CTRL_LANE0/1 with shift/mask/sign-extend
- PEEK/POP/FULL result computation, BASE_1AND0 combined write

**Peripheral IRQ Delivery**:

- All peripherals now signal NVIC: UART→IRQ20/21, GPIO→IRQ13, PIO→IRQ7-10, ADC→IRQ22,
  SPI→IRQ18/19, I2C→IRQ23/24, PWM→IRQ4, DMA→IRQ11/12, Timer→IRQ0-3, FIFO→IRQ15/16

**Watchdog Reboot**:

- CTRL bit 31 (TRIGGER) resets entire emulator (re-inits cores, NVIC, timer, ROM)
- AIRCR SYSRESETREQ (0x05FA0004) also triggers system reset

**RTC Stub** (0x4005C000):

- Register-level: CLKDIV_M1, SETUP_0/1, CTRL, IRQ registers
- CTRL.ACTIVE reflects CTRL.ENABLE, setup values returned as current time

**Debug Logging**:

- `-debug-mem` flag logs unmapped peripheral read/write access to stderr

### Files Added

- `src/rtc.c`, `include/rtc.h` - RTC peripheral stub

### Files Modified

- `src/rom.c` - Soft-float/double interception, flash write functions
- `src/cpu.c` - HardFault, exception nesting, EXC_RETURN PSP, ROM PC interception
- `src/membus.c` - SIO interpolators, AIRCR SYSRESETREQ
- `src/clocks.c` - Watchdog reboot trigger
- `src/gpio.c`, `src/uart.c`, `src/pio.c`, `src/adc.c`, `src/spi.c`, `src/i2c.c`, `src/pwm.c`, `src/dma.c` - NVIC IRQ signaling
- `src/main.c` - `-debug-mem` flag, RTC init
- `tests/test_suite.c` - 230 tests total

---

## [0.18.0] - 2026-03-08

### Added - ADC FIFO, USB Module, README Refactor

**ADC FIFO and Round-Robin**:

- 4-deep FIFO with circular buffer (push on conversion, pop on FIFO register read)
- FCS register: EN, SHIFT (12->8 bit), ERR, DREQ_EN, THRESH, LEVEL, EMPTY, FULL
- Overflow (sample dropped when full) and underflow (read from empty) sticky flags (W1C)
- Round-robin channel cycling via RROBIN mask in CS register
- START_ONCE triggers immediate conversion with FIFO push
- FIFO interrupt when level >= threshold

**USB Controller Module**:

- Extracted from inline membus stubs into proper `usb.c`/`usb.h` module
- 4KB DPRAM backed by real memory (endpoint descriptors writable/readable)
- Register-level handling: MAIN_CTRL, SIE_CTRL, USB_MUXING, USB_PWR, INTE, INTF
- SIE_STATUS returns 0 (disconnected); SDK falls back to UART
- Atomic register aliases (SET/CLR/XOR)

**README Refactor**:

- Replaced wall-of-text Current Status section with clean tables
- Coverage table (CPU, Memory Map, Peripherals, Boot, etc.)
- Peripheral table with addresses and emulation level
- Removed outdated Known Limitations (PIO clkdiv now done)

### Testing

- **10 new tests** (228 total, up from 218)
- ADC FIFO: push/pop, overflow, underflow, shift, W1C flags, round-robin, START_ONCE
- USB Controller: DPRAM readback, SIE_STATUS disconnected, MAIN_CTRL readback

### Files Modified

- `include/adc.h` - FCS bit defines, FIFO state in `adc_state_t`, `adc_do_conversion()` API
- `src/adc.c` - Complete rewrite: FIFO engine, round-robin, FCS status bits
- `include/usb.h` - New: USB register offsets, `usb_state_t`, API
- `src/usb.c` - New: USB module with DPRAM, register read/write, atomic aliases
- `src/membus.c` - Replaced inline USB stubs with `usb_match()`/`usb_read32()`/`usb_write32()`
- `src/main.c` - Added `usb_init()` call
- `include/emulator.h` - Removed USB base address defines (now in usb.h)
- `CMakeLists.txt` - Added usb.c to both SOURCES and LIB_SOURCES
- `tests/test_suite.c` - 10 new tests, usb.h include
- `README.md` - Refactored Current Status into tables

---

## [0.17.0] - 2026-03-08

### Added - Boot2, SIO Hardware Divider, PIO Clock Division

**Boot2 Support**:

- Auto-detection of second-stage bootloader in firmware (first 256 bytes of flash)
- When detected, Core 0 starts execution at 0x10000000 (boot2 entry) instead of 0x10000100
- `-no-boot2` CLI flag to skip boot2 execution
- `cpu_has_boot2()` / `cpu_set_boot2()` API

**SIO Hardware Divider**:

- Per-core signed and unsigned 32-bit divider
- Registers: DIV_UDIVIDEND, DIV_UDIVISOR, DIV_SDIVIDEND, DIV_SDIVISOR
- QUOTIENT, REMAINDER, CSR (READY always 1, DIRTY tracking)
- Division-by-zero returns 0xFFFFFFFF quotient, dividend as remainder
- INT32_MIN / -1 wraps to 0x80000000 (matches RP2040 hardware, avoids C UB)

**XIP SSI Flash Interface (0x18000000)**:

- CTRLR0, CTRLR1, SSIENR, SER, BAUDR, TXFTLR, RXFTLR, SR, DR0 registers
- TX/RX FIFOs (16-deep each)
- Flash read commands (0x03) with 24-bit address decoding

**PIO Clock Division**:

- Per-SM fractional clock divider (16.8 fixed-point)
- CLKDIV register: bits[31:16]=INT, bits[15:8]=FRAC
- INT=0 treated as 65536, INT=1/FRAC=0 runs every cycle (no division)
- CLKDIV_RESTART strobe (CTRL bits[11:8]) resets accumulator
- Force-exec bypasses clock divider
- Default CLKDIV set to 1.0 at init

### Fixed

- **UART PL011 hardware reset state**: UART now starts disabled (CR=0, RIS=0). TX RIS bit auto-asserted when UART is enabled via CR write.
- **Signed divider INT32_MIN / -1**: Explicit check prevents C undefined behavior
- **Interrupt test ISR**: Fixed LR clobber by adding push/pop around bl calls
- **Test firmware UART enable**: All 5 assembly test firmwares now enable UART before writing
- Removed dead `instr_mov_reg` function and all TRACE probe variables

### Testing

- **6 new tests** (218 total, up from 212)
- PIO Clock Division category: default 1:1, divide-by-2, fractional 1.5, CLKDIV_RESTART, SM_RESTART clears accumulator, force-exec bypasses divider
- 3 existing UART tests updated for hardware reset state

### Files Modified

- `src/pio.c` - Clock division in `pio_step()`, default CLKDIV=1.0, CLKDIV_RESTART handler
- `include/pio.h` - `clk_frac_acc` widened to uint32_t
- `src/cpu.c` - Boot2 detection, removed TRACE probes
- `src/membus.c` - XIP SSI, SIO divider, INT32_MIN/-1 fix
- `src/uart.c` - PL011 hardware reset state (starts disabled)
- `src/main.c` - `-no-boot2` CLI flag
- `src/instructions.c` - Removed TRACE probes and dead code
- `include/emulator.h` - Boot2 API declarations
- `tests/test_suite.c` - 6 new PIO clkdiv tests, 3 updated UART tests

---

## [0.16.0] - 2026-03-08

### Added - PIO Instruction Execution

**Full PIO State Machine Instruction Engine**:

- All 9 PIO instructions implemented: JMP, WAIT, IN, OUT, PUSH, PULL, MOV, IRQ, SET
- JMP conditions: always, !X, X--, !Y, Y--, X!=Y, PIN, !OSRE
- WAIT sources: GPIO, PIN, IRQ (with stall on condition not met)
- IN/OUT: shift direction from SHIFTCTRL, autopush/autopull with configurable thresholds
- PUSH/PULL: blocking and non-blocking variants, if_full/if_empty conditions
- MOV: all source/dest combinations, invert and bit-reverse operations
- IRQ: set/clear with relative index (modulo SM number)
- SET: pins, pindirs, X, Y scratch registers

**PIO Runtime State**:

- Per-SM scratch registers (X, Y), ISR/OSR with shift counters
- 4-deep TX and RX FIFOs with proper push/pop/empty/full semantics
- PC wrapping via EXECCTRL wrap_bottom/wrap_top
- Force-exec via SM_INSTR register write
- SM_RESTART resets all runtime state (FIFOs, shift registers, PC)
- FSTAT/FLEVEL now reflect actual FIFO state (not hardcoded)
- `pio_step()` called from main loop, steps all enabled SMs

**GPIO Integration**:

- PINCTRL-based GPIO pin mapping (set_base/count, out_base/count, in_base)
- SET/OUT write to GPIO output pins, IN reads GPIO input pins
- PINDIRS support for SET and OUT destinations

### Testing

- **18 new tests** (212 total, up from 194)
- PIO Execution category: SET X/Y, MOV X→Y, MOV invert, JMP always/!X/X--, TX FIFO push/pull, RX FIFO push/read, PULL blocking stall, FSTAT reflects FIFO, wrap, OUT X, IN X push, IRQ set/clear, SM enable/step, SM restart clears state, FLEVEL reflects FIFO

### Files Modified

- `include/pio.h` - PIO instruction opcodes, FIFO struct, full SM runtime state, `pio_step()`/`pio_sm_exec()` API
- `src/pio.c` - Complete PIO instruction execution engine (~500 lines)
- `src/main.c` - `pio_step()` in main execution loop
- `tests/test_suite.c` - 18 new PIO execution tests

---

## [0.15.0] - 2026-03-08

### Added - Cycle-Accurate Timing

**Configurable Clock Frequency** (`-clock <MHz>`):

- Replaces fixed 1:1 cycle-to-microsecond model with configurable ratio
- Default: 1 MHz (backward compatible, 1 cycle = 1 µs)
- Real RP2040: 125 MHz (125 cycles per 1 µs timer tick)
- Cycle accumulator converts CPU cycles to microseconds for timer
- SysTick counts in CPU cycles (correct per ARM spec)

**ARMv6-M Instruction Timing Table**:

- Per-instruction cycle costs based on ARM Cortex-M0+ TRM (DDI 0484C)
- Data processing (ALU, shifts, moves): 1 cycle
- Load/store (all widths and modes): 2 cycles
- BX/BLX register: 3 cycles
- Conditional branch: 1 (not taken) or 2 (taken) cycles
- Unconditional branch: 2 cycles
- PUSH/POP: 1 + N cycles (N = register count, +1 for PC pipeline refill)
- STMIA/LDMIA: 1 + N cycles
- BL (32-bit): 4 cycles
- MSR/MRS: 4 cycles
- DSB/DMB/ISB: 3 cycles

### Testing

- **11 new tests** (194 total, up from 183)
- Cycle Timing category: default config, set_clock_mhz, ALU=1, load/store=2, branch taken/not taken, BX/BLX=3, PUSH/POP=1+N, BL/MSR/DSB 32-bit costs, 125MHz accumulator, backward compatibility, STMIA/LDMIA=1+N

### Files Modified

- `include/emulator.h` - `timing_config_t`, timing API declarations
- `src/cpu.c` - Instruction timing table, cycle accumulator, `timing_tick()` helper
- `src/main.c` - `-clock <MHz>` flag
- `tests/test_suite.c` - 11 new cycle timing tests

---

## [0.14.0] - 2026-03-08

### Added - GDB Remote Debugging

**GDB Remote Serial Protocol Stub** (`-gdb [port]`):

- TCP server implementing GDB RSP for interactive firmware debugging
- Default port 3333, configurable via `-gdb <port>`
- Register read/write: R0-R15 + xPSR (17 registers, little-endian hex)
- Memory read/write: all widths via `m`/`M` commands
- Software and hardware breakpoints: up to 16 concurrent breakpoints
- Single-step execution via `s` command
- Continue execution via `c` command, vCont support
- Ctrl-C interrupt to break running execution
- Detach (`D`) and kill (`k`) commands
- Thread and feature queries (qSupported, qAttached, qC, qfThreadInfo)
- Initial stop on connect: GDB can inspect state before execution starts
- 10M instruction limit disabled during GDB sessions
- Usage: `./picoemu firmware.uf2 -gdb` then `arm-none-eabi-gdb -ex "target remote :3333"`

### Files Added

- `src/gdb.c`, `include/gdb.h` - GDB remote stub module

### Files Modified

- `src/main.c` - `-gdb` flag, GDB init/handle/cleanup in execution loop
- `CMakeLists.txt` - Added `src/gdb.c` to SOURCES

---

## [0.13.0] - 2026-03-08

### Added - SRAM Aliasing + XIP Cache Control

**SRAM Aliasing** (0x21000000):

- SRAM mirror at 0x21000000 maps to canonical SRAM at 0x20000000
- All access widths (32/16/8-bit), both single-core and dual-core paths

**XIP Cache Control** (0x14000000):

- CTRL register with RP2040 defaults, FLUSH (strobe), STAT (always ready)
- CTR_HIT/CTR_ACC performance counters, STREAM registers
- XIP SRAM at 0x15000000 (16KB cache as general SRAM)

**XIP Flash Aliases**:

- 0x11000000 (NOALLOC), 0x12000000 (NOCACHE), 0x13000000 (NOCACHE_NOALLOC)
- All read from the same backing flash storage; writes ignored

### Testing

- **9 new tests** (183 total, up from 174)
- SRAM Aliasing: write-read mirror, write-through, byte/halfword access
- XIP Cache Control: defaults, STAT, FLUSH strobe, counters, XIP SRAM, flash aliases

### Files Modified

- `include/emulator.h` - SRAM_ALIAS_BASE, XIP address defines
- `src/membus.c` - SRAM alias translation, XIP cache control, XIP SRAM, flash aliases
- `tests/test_suite.c` - 9 new tests

---

## [0.12.0] - 2026-03-08

### Added - PIO Peripheral + UART Stdin Polling

**PIO (Programmable I/O)** (0x50200000 / 0x50300000):

- Two independent PIO blocks (PIO0 + PIO1) with register-level emulation
- 4 state machines per block with CLKDIV, EXECCTRL, SHIFTCTRL, ADDR, INSTR, PINCTRL
- 32-word shared instruction memory per block (writable and readable, 16-bit masked)
- FSTAT reports all TX/RX FIFOs empty; TX writes accepted and discarded; RX reads return 0
- CTRL SM_ENABLE bits tracked (SM_RESTART and CLKDIV_RESTART are strobe/self-clearing)
- IRQ and IRQ_FORCE with write-1-to-clear semantics
- DBG_CFGINFO returns correct RP2040 values (4 SMs, 32 instr mem, 4-deep FIFOs)
- Interrupt registers: IRQ0/IRQ1 INTE, INTF, INTS
- Atomic register aliases (SET/CLR/XOR)

**UART Stdin Polling** (`-stdin` flag):

- Non-blocking stdin via `O_NONBLOCK` + `poll()` syscall
- Polls every 1024 steps and pushes bytes into UART0 RX FIFO via `uart_rx_push()`
- Cleanup restores blocking stdin mode on exit
- Usage: `./picoemu firmware.uf2 -stdin`

### Testing

- **9 new tests** (174 total, up from 165)
- PIO Peripheral category: FSTAT fifos empty, instruction memory readback (with 16-bit mask), SM register readback (SM0 + SM2), CTRL enable, DBG_CFGINFO, PIO1 independence, IRQ write-1-to-clear, TX/RX FIFO stubs, atomic SET/CLR aliases

### Files Added

- `src/pio.c`, `include/pio.h` - PIO peripheral module

### Files Modified

- `src/membus.c` - PIO address routing with atomic aliases
- `src/main.c` - PIO init, `-stdin` flag, UART stdin polling infrastructure
- `CMakeLists.txt` - Added `src/pio.c`
- `tests/test_suite.c` - 9 new PIO tests

---

## [0.11.0] - 2026-03-08

### Added - UART Receive Path

**UART Rx FIFO**:

- 16-deep PL011-standard receive FIFO for both UART0 and UART1
- `uart_rx_push()` API for external data injection (test harness, stdin)
- DR read pops from RX FIFO (FIFO order preserved)
- FR register reflects actual FIFO state: RXFE (empty), RXFF (full)
- RX interrupt (RIS bit 4) triggers at configurable FIFO level (IFLS bits [5:3])
- RX interrupt auto-clears when FIFO drops below trigger level on DR reads
- MIS = RIS & IMSC for masked interrupt status

### Testing

- **8 new tests** (165 total, up from 157)
- UART Rx category: push/pop, FIFO empty flag, FIFO full flag, FIFO order, RX interrupt at trigger, interrupt clear on read, UART1 independent Rx, masked interrupt

### Files Modified

- `include/uart.h` - RX FIFO fields in `uart_state_t`, `uart_rx_push()` API, `UART_INT_RT` define
- `src/uart.c` - RX FIFO implementation, DR read from FIFO, FR flags, trigger-level interrupts
- `tests/test_suite.c` - 8 new UART Rx tests

---

## [0.10.0] - 2026-03-08

### Added - DMA Controller

**DMA Controller** (0x50000000):

- 12 independent channels with READ_ADDR, WRITE_ADDR, TRANS_COUNT, CTRL_TRIG
- 4 alias register layouts per channel (AL1-AL3 reorder fields, last reg triggers)
- Immediate synchronous transfer engine: byte, halfword, and word sizes
- INCR_READ / INCR_WRITE address increment control
- CHAIN_TO: automatic channel chaining on completion
- IRQ_QUIET: suppress interrupt on completion
- Global registers: INTR (W1C), INTE0/1, INTF0/1, INTS0/1, MULTI_CHAN_TRIGGER
- Pacing timers (TIMER0-3), SNIFF_CTRL/DATA, CHAN_ABORT, N_CHANNELS
- Atomic register aliases (SET/CLR/XOR)

### Testing

- **12 new tests** (157 total, up from 145)
- DMA Controller category: N_CHANNELS, defaults, readback, word transfer, byte transfer, no-incr-write, interrupt on completion, IRQ_QUIET, interrupt status, chain transfer, multi-chan trigger, atomic SET/CLR

### Files Added

- `src/dma.c`, `include/dma.h` - DMA controller module

### Files Modified

- `src/membus.c` - DMA address routing with atomic aliases
- `src/main.c` - `dma_init()` call
- `CMakeLists.txt` - Added `src/dma.c`
- `tests/test_suite.c` - 12 new DMA tests
- `docs/ROADMAP.md` - Phase 3.5 marked complete

---

## [0.9.0] - 2026-03-08

### Added - ROM Function Table & Full Peripherals

**ROM Function Table (0x00000000)**:

- 4KB ROM with RP2040-compatible layout (magic at 0x10, func/data table pointers at 0x14-0x18)
- Executable Thumb code: `rom_table_lookup`, `memcpy`, `memset`, `popcount32`, `clz32`, `ctz32`, `reverse32`
- 14 function table entries including 6 flash function no-op stubs
- CPU execution from ROM addresses (0x00000000-0x00000FFF)

**USB Controller Stub**:

- DPRAM (0x50100000) and REGS (0x50110000) accept reads/writes
- Returns 0 (disconnected); SDK `stdio_usb_init()` times out and falls back to UART

**UART Module** (extracted from membus.c):

- Dual PL011 UARTs (UART0 + UART1) with independent state
- 12 registers with read-back: DR, RSR, IBRD, FBRD, LCR_H, CR, IFLS, IMSC, RIS, MIS, ICR, DMACR
- TX interrupt status, ICR write-1-to-clear, PL011 peripheral ID registers
- Atomic register aliases (SET/CLR/XOR)

**SPI Module** (replaced inline stub):

- Dual PL022 controllers (SPI0 + SPI1) with independent state
- Register state: CR0, CR1, CPSR, IMSC, RIS, DMACR
- Status register (TFE, TNF), PL022 peripheral ID, atomic aliases

**I2C Module** (replaced return-0 stub):

- Dual DW_apb_i2c controllers (I2C0 + I2C1) with independent state
- Full register set: CON, TAR, SAR, SCL timing, ENABLE, STATUS, interrupts, DMA
- Component ID registers (COMP_PARAM_1, COMP_VERSION, COMP_TYPE), atomic aliases

**PWM Module** (replaced return-0 stub):

- 8 independent slices with CSR, DIV, CTR, CC, TOP registers
- Global EN, INTR (W1C), INTE, INTF, INTS registers, atomic aliases

### Fixed

**CMP ALU register decoding** (`instructions.c`):

- ALU-block CMP (0x4280-0x42BF) uses 3-bit register fields
- High-register CMP (0x4500-0x45FF) uses 4-bit register fields
- Split into `instr_cmp_alu()` and `instr_cmp_reg_reg()` for correct decoding

### Testing

- **31 new tests** (145 total, up from 114)
- 7 new categories: ROM Function Table, USB Controller Stub, Flash ROM Functions, UART Peripheral, SPI Peripheral, I2C Peripheral, PWM Peripheral

### Files Added

- `src/rom.c`, `include/rom.h` - ROM function table
- `src/uart.c`, `include/uart.h` - UART peripheral module
- `src/spi.c`, `include/spi.h` - SPI peripheral module
- `src/i2c.c`, `include/i2c.h` - I2C peripheral module
- `src/pwm.c`, `include/pwm.h` - PWM peripheral module

### Files Modified

- `src/membus.c` - ROM reads, USB stub, peripheral routing to new modules
- `src/cpu.c` - ROM execution, CMP ALU dispatch fix
- `src/instructions.c` - `instr_cmp_alu()` added
- `src/main.c` - Init calls for all new peripherals
- `include/emulator.h` - Peripheral defines moved to individual headers
- `CMakeLists.txt` - Added 5 new source files
- `tests/test_suite.c` - 31 new tests, updated stale peripheral tests
- `docs/ROADMAP.md` - Phase 2.7 and Phase 3.1-3.4 marked complete

---

## [0.8.0] - 2026-03-08

### Fixed - Audit-Driven Bug Fixes

**Bcond signed shift UB** (`instructions.c`):

- Left-shifting negative `int8_t` is undefined behavior in C99
- Fixed: `((int32_t)offset) * 2` replaces `(int32_t)(offset << 24) >> 23`

**Timer auto-INTE** (`timer.c`):

- Writing ALARM registers incorrectly auto-enabled interrupt enable bits
- RP2040 only auto-arms alarms on write; INTE is set separately by firmware
- Removed `timer_state.inte |= ...` from all 4 alarm write handlers

**SYST_CALIB TENMS** (`nvic.c`):

- Changed from 0xC0000000 (TENMS=0) to 0xC0002710 (TENMS=10000)
- 10000 µs = 10 ms, matching emulator's 1 cycle = 1 µs timing model

**Timer 64-bit atomic read** (`timer.c`):

- Added latch mechanism: reading TIMELR latches TIMEHR for consistent 64-bit reads
- Matches RP2040 hardware behavior

### Testing

- **47 new tests** (114 total, up from 67)
- **Verbose framework**: per-category tracking with pass/fail counts per category
- 17 new test categories: Timer, Spinlocks, FIFO, Bitwise, Shifts, Byte/Halfword, Branches, STMIA/LDMIA, MUL, Exception Entry/Return, CMN, ADR, ADD/SUB SP, BL 32-bit, SBCS Edge Cases, SysTick CALIB

### Files Modified

- `src/instructions.c` - Bcond UB fix
- `src/timer.c` - Timer auto-INTE fix, 64-bit latch
- `src/nvic.c` - SYST_CALIB TENMS fix
- `tests/test_suite.c` - 47 new tests, verbose framework

---

## [0.7.0] - 2026-03-08

### Added - Phase 2: SDK Boot Path

**Resets Peripheral (0x4000C000)**:

- RESET register with full bitmask tracking (all 24 peripheral reset lines)
- RESET_DONE = ~RESET (peripherals not held in reset are ready)
- Atomic register aliases (SET/CLR/XOR) for SDK `hw_set_bits()`/`hw_clear_bits()`

**Clocks Peripheral (0x40008000)**:

- 10 clock generators (GPOUT0-3, REF, SYS, PERI, USB, ADC, RTC)
- Each with CTRL, DIV, SELECTED registers at stride 0x0C
- SELECTED always returns non-zero (clock source stable)
- FC0_STATUS returns DONE=1, FC0_RESULT returns 125MHz

**XOSC (0x40024000)**:

- STATUS returns STABLE (bit 31) + ENABLED (bit 12)
- CTRL and STARTUP registers writable

**PLLs (0x40028000 / 0x4002C000)**:

- PLL_SYS and PLL_USB: CS.LOCK=1 (bit 31) always set
- PWR, FBDIV, PRIM registers writable
- Shared implementation for both PLLs

**Watchdog (0x40058000)**:

- CTRL, LOAD, REASON (always 0 = clean boot), TICK registers
- 8 scratch registers (SCRATCH0-7) for persistent data across resets
- TICK returns RUNNING=1 when ENABLE bit set

**ADC (0x4004C000)**:

- 5 channels (4 GPIO + temperature sensor channel 4)
- CS (with READY always set), RESULT, FIFO, DIV, interrupt registers
- Temperature sensor defaults to ~27C (0x036C)
- `adc_set_channel_value()` for test injection
- START_ONCE auto-clears (conversion completes instantly)

**UART0 Register Expansion**:

- Full register set: DR, FR, IBRD, FBRD, LCR_H, CR, IMSC, RIS, MIS, ICR
- Replaces previous minimal DR/FR handling

**RP2040 Atomic Register Aliases**:

- All new peripherals support SET (+0x2000), CLR (+0x3000), XOR (+0x1000) aliases
- `apply_alias_write()` helper handles atomic bit manipulation
- SDK `hw_set_bits()` / `hw_clear_bits()` work correctly

### Testing

- 15 new tests (67 total): Resets, Clocks, XOSC, PLL, Watchdog, ADC, UART registers

### Files Added

- `src/clocks.c` - Consolidated clock-domain peripherals (Resets, Clocks, XOSC, PLLs, Watchdog)
- `include/clocks.h` - Clock peripheral definitions and state
- `src/adc.c` - ADC peripheral implementation
- `include/adc.h` - ADC definitions and state

### Files Modified

- `src/membus.c` - Peripheral routing for clocks, ADC, expanded UART
- `src/main.c` - Added `clocks_init()` and `adc_init()` calls
- `CMakeLists.txt` - Added clocks.c and adc.c to build
- `tests/test_suite.c` - 15 new tests

### Known Issues

- ROM function table not yet implemented (Phase 2.7 pending)
- No DMA, USB, or PIO emulation
- Timer uses simplified 1 cycle = 1 microsecond model

---

## [0.6.0] - 2026-03-08

### Added - Phase 1: Core Correctness

**SysTick Timer**:

- Full SysTick implementation with SYST_CSR/RVR/CVR/CALIB registers
- Counter decrements every CPU step, reloads from RVR on wrap
- COUNTFLAG and TICKINT generate SysTick exceptions through priority-based NVIC delivery

**32-bit Instruction Dispatch**:

- MSR (0xF380 8800): write APSR flags, MSP, PRIMASK, CONTROL
- MRS (0xF3EF 8xxx): read APSR, IPSR, EPSR, xPSR, MSP, PRIMASK, CONTROL
- DSB/DMB/ISB (0xF3BF 8Fxx): memory barrier NOPs (correct for emulator)

**NVIC Priority Preemption**:

- `nvic_get_exception_priority()` for any exception vector number
- Pending IRQs only delivered when priority < active exception's priority
- SCB_SHPR2/SHPR3 for SVCall, PendSV, SysTick priority configuration
- PendSV set/clear via SCB_ICSR writes

**CONTROL Register**:

- Added to both `cpu_state_t` and `cpu_state_dual_t`
- Read/write via MSR/MRS, preserved across dual-core context switches

**SCB Registers**:

- Read: AIRCR, SCR, CCR (STKALIGN=1), SHPR2, SHPR3, ICSR (with pending bits)
- Write: VTOR (128-byte aligned), ICSR (PENDSVSET/CLR, PENDSTSET/CLR), SHPR2, SHPR3

### Fixed

- **Shared RAM overlap**: Reordered dual-core memory checks so shared RAM (>= 0x20040000) resolves before per-core RAM

### Testing

- 16 new tests (52 total): SysTick, MSR/MRS, NVIC preemption, SCB registers

### Files Modified

- `src/nvic.c` - SysTick, priority system, SCB register expansion
- `src/cpu.c` - SysTick tick, priority preemption, 32-bit dispatch, CONTROL save/restore
- `src/instructions.c` - Full MSR/MRS implementation
- `src/membus.c` - Shared RAM overlap fix
- `include/nvic.h` - SysTick/SCB definitions, systick_state_t, extended nvic_state_t
- `include/emulator.h` - CONTROL register field
- `include/instructions.h` - MSR/MRS 32-bit prototypes
- `tests/test_suite.c` - 16 new tests

### Known Issues

- SDK boot path blocked by missing Resets/Clocks/XOSC/PLL peripheral stubs (Phase 2)
- No DMA, USB, or PIO emulation
- Timer uses simplified 1 cycle = 1 microsecond model

---

## [0.5.0] - 2026-03-08

### Added - Performance, Correctness & Features

**Performance**:

- **Zero-copy dual-core context switching**: Eliminated 132KB RAM memcpy per step; memory bus pointer redirection via `mem_set_ram_ptr()` swaps only 64 bytes of registers
- **Shared flash storage**: Removed duplicate 2MB flash from `cpu_state_dual_t`; both cores read from single `cpu.flash` array (~4MB saved)
- **O(1) instruction dispatch table**: 256-entry lookup table indexed by `instr >> 8` replaces ~60-branch if-else chain; secondary dispatchers for ALU/misc blocks

**Correctness**:

- **PRIMASK register**: `CPSID`/`CPSIE` now set/clear `cpu.primask`; interrupt delivery gated by PRIMASK check in `cpu_step()`
- **SVC exception**: `instr_svc()` triggers SVCall (vector 11) via `cpu_exception_entry()` with correct stacked return address
- **RAM execution**: `cpu_is_halted()` and `cpu_step()` now accept PC in RAM range (0x20000000-0x20042000)

**Features**:

- **Peripheral stubs**: SPI0/SPI1 (PL022 status), I2C0/I2C1, PWM return sensible idle values; writes accepted silently
- **ELF loader**: `load_elf()` loads ELF32 ARM LE binaries with PT_LOAD segment handling for flash and RAM; auto-detected by `.elf` extension
- **New instructions**: ADCS (add with carry), SBCS (subtract with carry), RSBS (negate)

**Testing**:

- **Unit test suite**: 36 tests across 10 categories (PRIMASK, SVC, RAM execution, dispatch table, peripheral stubs, ADCS/SBCS/RSBS, dual-core memory, ELF loader, memory bus, instruction integration)
- Built as `picoemu_tests` CMake target, integrated with CTest

### Files Added

- `src/elf.c` - ELF32 ARM binary loader
- `tests/test_suite.c` - Unit test suite (36 tests)

### Files Modified

- `src/cpu.c` - Dispatch table, zero-copy dual-core, PRIMASK-aware interrupt delivery, RAM execution
- `src/instructions.c` - PRIMASK, SVC exception, ADCS/SBCS/RSBS, `pc_updated` flag pattern
- `src/membus.c` - Pointer-based RAM routing, SPI/I2C/PWM stubs, shared flash reads
- `include/emulator.h` - PRIMASK fields, peripheral base addresses, `mem_set_ram_ptr()`, ELF loader declaration
- `CMakeLists.txt` - Added `elf.c` source, `picoemu_tests` target

### Known Issues

- Shared RAM (0x20040000) partially overlaps Core 1's per-core RAM range
- No DMA, USB, or PIO emulation
- Timer uses simplified 1 cycle = 1 microsecond model

---

## [0.4.0] - 2026-03-08

### Fixed - Audit-Driven Correctness and Performance Bugs

- Preserved the xPSR Thumb bit when updating flags.
- Fixed register-offset `LDR`/`STR`, `ADDS Rd,Rn,Rm` flag handling, `POP` exception return, `ASR #0`, `REV16`, and register `ROR`.
- Removed Core 1 re-entry resets, FIFO deadlocks, inverted spinlock acquisition, and dual-core peripheral-routing gaps.
- Fixed instruction counting for halted cores, `WFI` double-PC advance, `SCB_VTOR` readback, and unsafe UF2 alignment-dependent pointer casts.
- Reduced dual-core per-step copying overhead and removed unconditional timer hot-path printf noise.

### Files Modified

- `src/instructions.c` - ALU, shift, exception return, and decode fixes
- `src/cpu.c` - Core stepping, FIFO/spinlock behavior, and performance cleanup
- `src/membus.c` - Dual-core peripheral routing and timer printf cleanup
- `src/uf2.c` - Safe unaligned field reads
- `src/nvic.c`, `src/main.c`, `src/timer.c` - Correctness and diagnostics fixes

---

## [0.3.0] - 2025-12-30

### Added - Unified Main & Dual-Core Production

**Major Features**:
- **Unified main.c**: Single source file supporting both single-core and dual-core modes
  - Auto-detection via `#ifdef DUAL_CORE_ENABLED`
  - Conditional compilation for cleaner codebase
  - Unified argument parsing for all platforms
  
**Dual-Core Release**:
- Full dual-core CPU emulation support
- Independent Core 0 and Core 1 execution
- Shared flash (2 MB), separate RAM (128 KB each), shared RAM (64 KB)
- Dual FIFO channels for inter-core communication
- 32-entry spinlock array for synchronization
- SIO atomic operations support

**Files Modified**:
- `src/main.c` - Completely rewritten as unified main supporting both modes
- `include/emulator.h` - Configuration for single/dual-core selection
- `include/emulator_dual.h` - Dual-core specific definitions
- `src/cpu_dual.c` - Dual-core CPU implementation
- `src/multicore.c` - Inter-core communication and FIFO/spinlock support
- `README.md` - Updated with dual-core documentation and examples
- `CMakeLists.txt` - Unified build configuration

### Changed

- **Unified Architecture**: Replaced separate main.c and main_dual.c with single unified version
  - Single-core build: 8KB less binary size (no dual-core code)
  - Dual-core build: Full dual-core support with shared codebase
  - Cleaner maintenance: Features added once apply to both modes

- **Memory Layout Standardization**: Consistent vector table handling across modes
  - Single-core: Reads vector table from FLASH_BASE + 0x100
  - Dual-core: Uses dual_core_init() which handles internally
  - Both: Correct offset (0x100) for code after boot2

- **Debug Modes Unified**:
  - Single-core: `-debug`, `-asm`, combined modes
  - Dual-core: `-debug` (Core 0), `-debug1` (Core 1), `-status`, combinations
  - All modes share argument parsing logic

- **Build Configuration**:
  - Single CMakeLists.txt for both modes
  - No commented-out files
  - Clean dependency tracking

### Fixed

**Critical Issues Resolved**:
1. **Two main.c files conflict**: Unified into single main.c
2. **Vector table address confusion**: Standardized offset (FLASH_BASE + 0x100)
3. **Inconsistent initialization**: Both paths now use same boot logic
4. **CMakeLists ambiguity**: Single configuration file, mode selected via emulator.h

### Documentation

- **README.md**:
  - Added "Production Ready" status
  - Dual-core section with features and examples
  - Memory layout for dual-core configuration
  - Hardware mode selection instructions
  - Updated project structure with dual-core files
  
- **CHANGELOG.md**: This file
  - Clear migration path from previous versions
  - Build instructions for single and dual-core
  - Testing procedures

### Testing Confirmed

**Single-Core Mode**:
```bash
# Comment out: #define DUAL_CORE_ENABLED in emulator.h
./picoemu hello_world.uf2
# Output: Single-core banner and execution ✅
```

**Dual-Core Mode**:
```bash
# Uncomment: #define DUAL_CORE_ENABLED in emulator.h
./picoemu littleOS.uf2 -debug -status
# Output: Dual-core banner, both cores execute ✅
```

### Migration Guide (for users upgrading from 0.2.1)

1. **Replace main files**:
   ```bash
   cp main_unified.c src/main.c
   rm src/main_dual.c  # No longer needed
   ```

2. **Update CMakeLists.txt**: Ensure `src/main.c` is NOT commented out

3. **Select hardware mode** in `include/emulator.h`:
   ```c
   #define DUAL_CORE_ENABLED  // or comment out for single-core
   ```

4. **Rebuild**:
   ```bash
   make clean && make -j4
   ```

5. **Test**:
   ```bash
   ./picoemu firmware.uf2  # Single or dual depending on config
   ```

### Performance Impact

- **Single-Core**: No change in execution speed or memory usage
- **Dual-Core**: ~1.8-2.0x total instruction throughput (both cores step together)
- **Startup**: Minimal overhead (< 1ms for initialization)
- **Memory**: Shared codebase saves ~8KB in single-core binary

### Known Issues

- NVIC still missing 3 features (see [0.2.1] notes)
- Dual-core testing framework in progress
- Performance optimization pending for high-frequency scenarios

### Contributors

Special thanks to Night-Traders-Dev team for dual-core architecture guidance and testing.

---

## [0.2.1] - 2025-12-06

### Added - Debug Infrastructure & NVIC Audit

**New Features**:
- Independent debug flags for flexible output control
  - `-debug` flag: Verbose CPU step output (existing feature, now independent)
  - `-asm` flag: Instruction-level tracing (POP/BX/branches)
  - Both flags can be used separately or combined: `./picoemu -debug -asm firmware.uf2`

**Files Modified**:
- `include/emulator.h` - Added `debug_asm` flag to `cpu_state_t`
- `src/main.c` - Enhanced argument parsing for independent flags
- `src/instructions.c` - Updated `instr_pop()` and `instr_bx()` to use `cpu.debug_asm`

**NVIC Implementation Audit**:
- Comprehensive audit of NVIC interrupt controller implementation
- Identified 3 actionable issues with detailed solutions
- Generated [NVIC_audit_report.md](docs/NVIC_audit_report.md)
- Created GitHub issues #1-3 with implementation guidance

### NVIC Findings (Audit Complete)

**Current State: 70% Complete**
- ✅ Core NVIC structure and state management (excellent)
- ✅ CPU integration and exception entry (textbook-correct)
- ✅ Peripheral integration pathway (timer → NVIC working)
- ✅ Register access handling (correct logic)
- ✅ Cortex-M0+ compliance (4-level priority, 26 IRQs)

**3 Issues Identified** (Total fix time: ~3 hours):

1. **CRITICAL - NVIC Memory Bus Routing** (Issue #1)
   - Severity: CRITICAL
   - Firmware cannot access NVIC registers via MMIO (0xE000E000)
   - Status: NOT IMPLEMENTED
   - Fix time: 30-45 minutes
   - Impact: Blocks firmware MMIO-based interrupt control

2. **IMPORTANT - Interrupt Priority Scheduling** (Issue #2)
   - Severity: IMPORTANT  
   - Wrong interrupt executes when multiple pending
   - Current: Returns lowest IRQ number
   - Correct: Should return highest priority (lowest numeric value)
   - Status: NOT IMPLEMENTED
   - Fix time: 1 hour
   - Impact: Real-time task scheduling fails

3. **IMPORTANT - Exception Return Not Implemented** (Issue #3)
   - Severity: IMPORTANT
   - ISRs cannot return to interrupted code (jumps to invalid address)
   - Missing: Magic LR value handler (0xFFFFFFF9)
   - Status: NOT IMPLEMENTED
   - Fix time: 1.5 hours
   - Impact: No nested interrupt support, context not preserved

**Quality Metrics**:
```
Architecture Quality:        9/10 ✅
Code Organization:          8/10 ✅
Documentation:             8/10 ✅ (audit complete)
Core Functionality:         9/10 ✅
Integration Completeness:   6/10 ⚠️ (MMIO missing)
Standards Compliance:       6/10 ⚠️ (priorities/return missing)
Overall: 7.4/10
```

### Changed

- **src/main.c**: Improved help text and argument parsing
- **README.md**: 
  - Added logo image reference
  - Updated debug modes section with all combinations
  - Added NVIC audit findings to limitations
  - Updated project structure with new files
  - Added NVIC completion to high priority future work
- **Project Assets**: Added `assets/` directory for project logo

### Documentation

- New: `docs/NVIC_audit_report.md` - Complete audit findings with implementation guide
- New: Logo asset `assets/picoemu-logo.jpg` - Official project branding
- Updated: README.md with debug modes, NVIC status, and implementation roadmap

### Testing Notes

With new debug flags, you can now:

```bash
# Assembly-only tracing (instruction details)
./picoemu -asm alarm_test.uf2

# CPU-only tracing (register state changes)
./picoemu -debug timer_test.uf2

# Combined tracing (maximum verbosity)
./picoemu -debug -asm alarm_test.uf2

# No tracing (production)
./picoemu hello_world.uf2
```

Output from `-asm` flag example:
```
[POP] SP=0x20041FF0 reglist=0x0E P=1 current_irq=-1
[POP]   R1 @ 0x20041FF0 = 0x02000000
[POP]   R2 @ 0x20041FF4 = 0x00000000
[POP]   R3 @ 0x20041FF8 = 0x00000000
[POP]   PC @ 0x20041FFC = 0x1000009B (magic check: 0x10000090)
```

---

## [0.2.0] - 2025-12-03

### Added - GPIO Peripheral Support ✨

**Major Feature**: Complete GPIO peripheral emulation for all 30 RP2040 GPIO pins.

#### New Files
- `src/gpio.c` - GPIO peripheral implementation
- `include/gpio.h` - GPIO register definitions and API
- `test-firmware/gpio_test.S` - Assembly test firmware for GPIO
- `docs/GPIO.md` - Comprehensive GPIO documentation

#### Features Implemented

**SIO GPIO Registers (Fast Access)**:
- `SIO_GPIO_IN` (0xD0000004) - Read current pin states
- `SIO_GPIO_OUT` (0xD0000010) - GPIO output values
- `SIO_GPIO_OUT_SET/CLR/XOR` - Atomic bit manipulation
- `SIO_GPIO_OE` and atomic variants - Output enable control

**IO_BANK0 Registers**:
- Per-pin STATUS and CTRL registers for all 30 pins
- Function select support (SIO, UART, SPI, I2C, PWM, PIO, etc.)
- GPIO interrupt configuration registers (INTR, INTE, INTF, INTS)

**PADS_BANK0 Registers**:
- Pad control for all 30 GPIO pins
- Pull-up/pull-down configuration
- Drive strength and slew rate settings

**Helper Functions**:
```c
void gpio_init(void);                      // Initialize GPIO subsystem
void gpio_reset(void);                     // Reset to power-on defaults
void gpio_set_pin(uint8_t pin, uint8_t value);    // Set pin high/low
uint8_t gpio_get_pin(uint8_t pin);                // Read pin state
void gpio_set_direction(uint8_t pin, uint8_t output);
void gpio_set_function(uint8_t pin, uint8_t func);
```

#### Integration
- GPIO registers routed through memory bus (`membus.c`)
- GPIO initialized at boot in `main.c`
- 8/16/32-bit memory access support
- Atomic operations properly implemented

#### Testing
- New `gpio_test.uf2` firmware demonstrating:
  - Pin configuration (GPIO 25 as output)
  - Output enable control
  - Atomic set/clear operations
  - Pin state readback
  - Toggle operations with delays

#### Documentation
- Comprehensive GPIO.md with:
  - Register map and descriptions
  - Function select table
  - Usage examples (assembly)
  - Integration details
  - Limitations and future work
- Updated README.md with GPIO features
- Updated build scripts to support GPIO test firmware

### Changed

- **membus.c**: Added GPIO register routing
- **main.c**: Added `gpio_init()` call at boot
- **CMakeLists.txt**: Added `gpio.c` to build
- **test-firmware/build.sh**: Enhanced to support multiple firmware targets
- **README.md**: Updated status from "Working Beta" to "Enhanced Beta"

### Technical Details

**GPIO State Structure**:
```c
typedef struct {
    uint32_t gpio_in;        // Input values
    uint32_t gpio_out;       // Output values  
    uint32_t gpio_oe;        // Output enable
    
    struct {
        uint32_t status;     // Per-pin status
        uint32_t ctrl;       // Per-pin control
    } pins[30];
    
    uint32_t intr[4];        // Interrupt status
    uint32_t proc0_inte[4];  // Interrupt enable
    uint32_t proc0_intf[4];  // Interrupt force
    uint32_t proc0_ints[4];  // Interrupt status
    
    uint32_t pads[30];       // Pad configurations
} gpio_state_t;
```

**Memory Regions**:
- IO_BANK0: `0x40014000 - 0x400141FF` (512 bytes)
- PADS_BANK0: `0x4001C000 - 0x4001C0FF` (256 bytes)
- SIO GPIO: `0xD0000000 - 0xD00000FF` (256 bytes)

### Known Limitations

- GPIO interrupts register state but don't trigger CPU exceptions (requires NVIC)
- No electrical simulation (instant state changes)
- Processor 1 interrupt registers not implemented
- Input synchronization is instant (no delay)

---

## [0.1.0] - 2025-12-02

### Added - Initial Release

**Core Features**:
- ARM Cortex-M0+ emulator (60+ Thumb instructions)
- RP2040 memory mapping (Flash, SRAM, peripherals)
- UF2 firmware loader
- UART0 output support
- NVIC interrupt controller (core structure)
- Hardware timer with alarms
- Clean execution halt via BKPT

**Test Firmware**:
- hello_world.S - UART output test
- timer_test.S - Timer functionality test
- alarm_test.S - Alarm interrupt test

**Project Infrastructure**:
- CMake build system
- Comprehensive README and documentation
- Test framework and examples
- License and contributing guidelines

### Known Limitations

- NVIC incomplete (no MMIO routing, priorities, exception return)
- Single-core only
- Limited peripherals (UART Tx, GPIO, Timer)
- No cycle-accurate timing
