# External firmware coverage record

Record of real-world RP2040/RP2350 firmware actually run on Pico-emu, and
the GitHub firmware that has **not** been tried yet. Maintained alongside
`FEATURES.md` (which carries the per-firmware measured evidence); this file
is the inventory.

- Campaign baseline: suite 921/921 at time of writing (2026-12-15),
  main tree HEAD `e82e101` committed; the doc + FEATURES restructure +
  STSAFE agent work are uncommitted above that.
- "Tried" = the firmware was downloaded from its project's GitHub
  releases (or built from its repo) and executed on the native runner
  with a bounded run, stdin/GPIO/SD scripted as needed. Results quoted
  from FEATURES.md entries.
- Not tried ≠ not runnable — see the *Why not yet* column.

## A. Tried and passing (or faithful-halt as recorded)

### Languages / runtimes / OSes
| Firmware | Project | Result |
|---|---|---|
| CircuitPython 9.2.9, 10.0.3, 11.0.0 | adafruit/circuitpython releases | REPL PASS on many boards ±PSRAM, M0+/M33/RV32 |
| MicroPython 1.29.0 ARM + RV32 | micropython.org rp2 port | REPL/WLAN/threading PASS |
| MicroPython (RP2354 custom builds) | GI-Tommy/rp2350-micropython-firmware | not separately recorded — standard builds covered |
| littleOS (RP2040, Pico 2 M33, Pico 2 RV32) | built in-tree (`web/littleos*.uf2`) | boots to shell, interactive |
| TinyOS v0.1.0 (M0+ and RV32) | TinyOS releases | boots to shell; "double boot" = guest UART0+USB console mirroring (assessed, not a gap) |
| Zephyr (CircuitPython-on-Zephyr, Pico 2) | zephyrproject-rtos | kernel + flash init, banner + USB-CDC REPL PASS |
| pico-linux v1.0.0 (nested mini-rv32ima/Linux 6.1.14) | pico-linux releases | boots past `workingset:` after the cooperative-quantum fix; no login prompt inside a 300 s bound under load (progressing, not stalled) |
| Kaluma (JS runtime) | kaluma-project/kaluma | boots; DCP context-switch bug found and fixed in the emulator |
| mcujs | mcujs releases | PASS (per campaign record) |
| PicoMite (BASIC) | — | runs; needs drip-fed stdin (firmware-side quirk, documented) |
| SliderMC v1.0.0 (FreeRTOS dual-core stepper controller) | fablab-wue/SliderMC | banner, motion commands, homing modes 1–4 complete (RP2040 + M33; default-accel M33 crawl under investigation) |

### Console / computer emulators (PicoPlus-devel family mostly)
| Firmware | Result |
|---|---|
| Pico-GB / GB-Link (Game Boy) | PASS |
| PicoNES (NES + SD `/SAVES` persist) | PASS |
| pico-smsplus (Master System/GG) | PASS |
| pico-snesPlus (SNES) | PASS |
| pico-pcePlus (PC Engine/CD) | PASS |
| pico-mac (Macintosh) | PASS |
| pico-z26 (Atari 2600) | PASS |
| pico-pacPlus (Videopac G7000) | PASS |
| pico-994A (TI-99/4A) | PASS |
| pico-1943 (1943 arcade) | PASS |
| pico-lynx (Atari Lynx) | PASS (needs pre-created `\LYNX` dir on SD) |
| frank-cpc (Amstrad CPC) | PASS |
| BareMSX (MSX) | PASS |
| pico-zxspectrum (ZX Spectrum) | PASS |
| blueTag (Game Boy tag?) | PASS |
| pico-quake2 (Quake II) | PASS |
| pico-duke3D (Duke Nukem 3D) | PASS |
| pico-pacPlus, littleOS games | PASS |

### Tools / devices
| Firmware | Result |
|---|---|
| pico-ducky (USB HID payload) | PASS |
| GP2040-CE (gamepad firmware) | enumerations PASS (personalities are runtime button-holds) |
| debugprobe (CMSIS-DAP) | idle enumerates; host session over guest USB unreachable (no host tooling; `-gdb` RSP+XML works instead) |

### In-tree / self-built test firmware (`test-firmware/`, `web/*.uf2`)
hello_world, gpio/timer/interrupt/uart_echo/name_prompt, adc/spi/i2c/pwm/
dma/pio/usb/clocks/rtc/ws2812/fp tests in M0+/M33/RV32 variants, dualcore,
psm (POWMAN), ble_adv, ble_gatt_guest, wifi_rv32, eth_dhcp/http (W5500 +
W6300), sdfatdiag (Arduino SdFat diag guest: MOUNT-OK, READ=23).

# Firmware Coverage — Campaign B (real-firmware runs)

Native runner: `build/picoemu` built with
`TMPDIR=/home/danish1075/.tmpbuild cmake -S . -B build && cmake --build build -j2`
(worktree `wt-pico-fw2` @ e82e101 + uncommitted fixes below).
Suite: baseline 920/920 → **922/922** after campaign fixes (see bottom).
All runs sequential and `timeout`-bounded. Artifacts/logs:
`/tmp/opencode/campaignB/` (`uf2/`, `picoplus/uf2/`, `logs/`, `misc/`, `sd/`).

Pacing note (applies to several rows): the emulator's default
`-clock 1` (1 cycle = 1 µs "fast-forward", cpu.c) plus the corepool
WFI time-skip mean guest sleeps elapse in emulated time but not in
wall time; e.g. `hello_serial` prints ~17k lines/s (and ~21k/s with
`-clock 125`) instead of 1/s. Emulated timer values are correct;
host pacing is intentionally compressed. Not treated as a bug.

## 1. Upstream pico-examples (built from source)

Build: Arm GNU Toolchain 13.3.Rel1 (downloaded tarball, no system
install), pico-sdk 2.3.1 shallow clone + submodules, pico-examples
shallow clone — all under `~/.tmpbuild/campaignB/`. Configs:
`PICO_BOARD=pico` (RP2040), `pico_w` (CYW43/BT), `pico2` (RP2350).
No prebuilt UF2s exist upstream for pico-examples (no GitHub
release), hence source builds.

| Example | UF2 (build target) | Command | Bound | Evidence |
|---|---|---|---|---|
| hello_world/serial | `hello_serial.uf2` | `picoemu hello_serial.uf2 </dev/null` | 25 s | `Hello, world!` ×418786 (fast-forward pacing, see note) |
| hello_world/usb | `hello_usb.uf2` | `picoemu hello_usb.uf2 </dev/null` | 25 s | `[USB] Enumeration starting`; `Hello, world!` over USB CDC ×105106 |
| hello_world/multicore | `hello_multicore.uf2` | `picoemu hello_multicore.uf2 -cores 2 </dev/null` | 15 s | `Hello, multicore!` / `It's all gone well on core 0!` / `Its all gone well on core 1!` (both cores print; trailing HardFault is the SDK `_exit` bkpt after main returns) |
| adc/adc_console | `adc_console.uf2` | drip `c0`,`s`,`h` via stdin, `-stdin` | 20 s | Banner + help; `c0`→`Switched to channel 0`; `s`→`0x000 -> 0.000000 V`; `h`→help again |
| flash/nuke | `flash_nuke.uf2` (NO_FLASH/SRAM) | `picoemu flash_nuke.uf2 -flash <16MB file>` | 12 s | RAM-image boot path; persistent flash afterwards: `NUKE` eyecatcher in page 0, all other bytes `0xFF` (16 MB erased+programmed via SSI model). Post-success `reset_usb_boot` now parks at ROM 0x3C8 (fix below) |
| flash/cache_perfctr | `flash_cache_perfctr.uf2` | `picoemu flash_cache_perfctr.uf2` | 20 s | `At boot: 483 hits, 530 accesses` (91.1%), fib(25)=121393, `Hit/miss check passed`, clean exit. Previously hung (see fixes) |
| pwm/hello_pwm | `hello_pwm.uf2` | `picoemu hello_pwm.uf2` | 15 s | No prints by design (main returns after PWM setup); clean exit 0 |
| i2c/bus_scan | `i2c_bus_scan.uf2` | `picoemu i2c_bus_scan.uf2` | 15 s | Full 8-row bus-scan grid (all `.`), `Done.`, clean exit |
| spi/spi_dma | `spi_dma.uf2` | `picoemu spi_dma.uf2` | 15 s | Was `*** PANIC *** Mismatch at 0/1024: expected 2d, got 00`; after CR1.LBM fix: `Done. Checking...All good`, clean exit |
| pico_w wifi/blink | `picow_blink.uf2` (`PICO_BOARD=pico_w`) | `picoemu picow_blink.uf2 -wifi` | 25 s | `[CYW43] Auto-detected PIO1 SM0 for gSPI`; no `Wi-Fi init failed` print; loop runs to timeout (LED state lives inside CYW43 model, not directly logged) |
| pico_w wifi/wifi_scan | `picow_wifi_scan_poll.uf2` | `picoemu picow_wifi_scan_poll.uf2 -wifi` | 25 s | `Performing wifi scan` + 3 APs listed (Pico-emuNet −45 dBm ch6, PicoTestAP −60 ch1, OpenNetwork −70 ch11); clean exit |
| pico_w bluetooth/ble_temp_sensor | `ble_temp_server.uf2` (`PICO_BOARD=pico_w`, pico-examples `bluetooth/ble_temp_sensor`, built in `~/.tmpbuild/campaignB/pico-examples/build-picow`) | `picoemu /tmp/opencode/campaignB/uf2/ble_temp_server.uf2 -wifi -timeout 12` (outer `timeout 25`, `PICOEMU_CYW43_TRACE=1`) | 25 s | **PASS (advertising active).** `BTstack up and running on DE:AD:BE:EF:CA:FF.` → `Write temp 27.04 degc` → HCI `2006` (LE_Set_Advertising_Parameters, 15B) → `2008` (LE_Set_Advertising_Data, 32B) → `200A` (LE_Set_Advertising_Enable, 1B), each Command Complete status 0, `[CYW43] BT ADV enabled (31B)`; heartbeat `Write temp` repeats to bound, no panic. Previously: guest `*** PANIC ***` (empty message) right after the BTstack-up line, before any advertising HCI was sent. Root cause was **not** HCI: GDB backtrace `panic("") ← missing_float_func_shim ← poll_temp() (server.c:113, __aeabi_f2d)`. The emulator reported RP2040 bootrom version 1 (B0) with 21-entry soft-float tables, so SDK guests built without the ROM_V1 on-use shim filled V2-only slots (FLOAT2DOUBLE) with the panic shim. Fix: report ROM version 2 (B1), full 32-entry V2 SF/SD tables + native intercepts for the V2 slots (`src/rom.c`, `include/rom.h`). Regression: `test_rom_float_table_v2`, `test_hci_le_adv_setup_sequence`. |
| RP2350 bootloaders/uart | `uart_boot.uf2` (`PICO_BOARD=pico2`) | `picoemu uart_boot.uf2` | 20 s | Loops `Device not running - waiting` / `- attempting reset` — expected wait state for a UART bootloader with no target attached |

## 2. PicoPlus-devel arcade ports (release UF2s)

Repo names are `pico-<name>`. For every repo the generic Pico 2 /
Adafruit DVI-SD build (`*_AdafruitDVISD_pico2_arm.uf2`, latest
release tag) was downloaded from GitHub releases. Command for all:
`picoemu <uf2> -psram 8 -sdcard sd/blank-part.img` (blank 64 MB
FAT32 image, MBR-partitioned), bound 30 s. **Every core boots**:
banner + `PSRAM initialized.`, then
`Mounting SDcard using SPI... SD card mount error: 3`, then the
HSTX display engine runs (960–2370 resyncs/30 s logged) showing its
SD/ROM-missing screen. No core panics. Gameplay is
**BLOCKED-ASSETS** for all (no ROMs fetched, per rules) and is
additionally blocked in-emulator by the SD SPI mount failure
(error 3 on both SPI0 and SPI1 with superfloppy and partitioned
FAT32 images — emulator SD-SPI init gap vs the pico_shared driver,
not diagnosed further here).

| Repo | UF2 (release) | Banner evidence | Required assets (README) |
|---|---|---|---|
| pico-lutionX | RUNS | `pico-lutionX_adafruitdvisd.uf2` v0.3-alpha + official spawn.mpq (diasurgical/devilutionx-assets v5) at `roms/devilutionx/spawn.mpq` | `timeout 55 … -psram 8 -sdcard <img> -sdcard-spi 0 -sdcard-cs 5` | Mounts SD, finds spawn.mpq (24851 KB), HSTX 640x480 + audio/USB up, engine loop dual-core balanced past 1B steps. Was RUNS-FAIL spinlock deadlock: PSRAM XIP window dropped subword accesses, guest TLSF headers stayed 0xFF, dx_free recursed ~19k frames over the malloc spinlock ticket. Fix: subword PSRAM branches in membus.c (`test_psram_subword_access`). |
| pico-galagino | RUNS to ROM-missing menu | official `picoGalagino_AdafruitDVISD_pico2_arm.uf2` v0.3.1 (2,927,104 B) | `timeout 25 … -psram 8 -sdcard <img> -sdcard-spi 0 -sdcard-cs 5` | FAT32 mount, `/SAVES` + `/roms/arcade`, core1 launched, HDMI, dual-core 410M/420M steps at bound, no HardFault. The earlier HardFault was a truncated campaign UF2 (1 MiB prefix, 2047/5716 blocks): crt0 RAM-copy source past loaded blocks → 0xFF-filled RAM code → fetch 0xFFFFFFFF escalates to HardFault at exactly 378074 steps. Loader now warns on truncated UF2 headers (`test_uf2_truncated_image_erased_flash`). |
| pico-contra | `picoContra_AdafruitDVISD_pico2_arm.uf2` v0.1 | `picoContra v0.1` | `contra.zip` (or clones contra1/contrae/contraj/gryzor…) → `/roms/arcade/CONTRA` |
| pico-rastan | `picoRastan_…_pico2_arm.uf2` v0.1 | `picoRastan v0.1` | `rastan.zip` → `/roms/arcade/RASTAN` |
| pico-tmnt | `picoTMNT_…` v0.1 | `picoTMNT v0.1` | `tmnt.zip` → `/roms/arcade/TMNT`; `mia.zip` → `/roms/arcade/MIA` |
| pico-bublbobl | `picoBubbleBobble_…` v0.1 | `picoBubbleBobble v0.1` | `bublbobl.zip` → `/roms/arcade/BUBLBOBL`; `tokio.zip`/`tokiou.zip` → `/roms/arcade/TOKIO` |
| pico-cps1 | `picoCPS1_…` v0.1 | `picoCPS1 v0.1` | Per-game MAME zips (36 games, e.g. `ghouls.zip`, `ffight.zip`, `sf2ce.zip`) → `/roms/arcade/<SET>` |
| pico-namcos1 | `picoNamcoS1_…` v0.1 | `picoNamcoS1 v0.1` | `galaga88.zip`, `pacmania.zip`, `dspirit.zip`, `shadowld.zip`, `splatter.zip`, `dangseed.zip` → `/roms/arcade/<SET>` |
| pico-system16 | `picoSystem16_…` v0.1 | `picoSystem16 v0.1` | `goldnaxe.zip`, `altbeast.zip`, `wb3.zip`, `aurail.zip`, `ddux.zip`, `sdi.zip` (+clones) → `/roms/arcade/<SET>` |
| pico-robocop | `picoRoboCop_…` v0.1.1 | `picoRoboCop v0.1.1` | `robocop.zip` → `/roms/arcade/ROBOCOP` |
| pico-robocop2 | `picoRoboCop2_…` v0.1.1 | `picoRoboCop2 v0.1.1` | `robocop2.zip` → `/roms/arcade/ROBOCOP2` |
| pico-toaplan | `picoToaplan_…` v0.1 | `picoToaplan v0.1` | `truxton.zip`, `hellfire.zip`, `zerowing.zip`, `outzone.zip` → `/roms/arcade/<SET>` |
| pico-salamander | `picoSalamander_…` v0.4.1 | `picoSalamander v0.4.1` | `salamand.zip` → `/roms/arcade/SALAMAND`; `lifefrce.zip` → `/roms/arcade/LIFEFRCE` |
| pico-phoenix | `picoPhoenix_…` v0.3.1 | `picoPhoenix v0.3.1` | `phoenix.zip` → `/roms/arcade/PHOENIX` |
| pico-mooncresta | `picoMoonCresta_…` v0.3.1 | `picoMoonCresta v0.3.1` | `mooncrst.zip` → `/roms/arcade/MOONCRESTA` |
| pico-ddragon | `picoDDragon_…` v0.1 | `picoDDragon v0.1` | `ddragon.zip` → `/roms/arcade/DDRAGON`; `ddragon2.zip` → `/roms/arcade/DDRAGON2` |
| pico-dragonslair | `picoDragonsLair_…` v0.2 | `picoDragonsLair v0.2` | `dlair.zip` + `dlair.chd` laserdisc + `lair.pld` → `/roms/arcade/DLAIR` |
| pico-outrun | `picoOutRun_…` v0.7 | `picoOutRun v0.7` | `outrun.zip` (files extracted by updateAll) → `/roms/ORUN` |
| pico-genesisPlus | `picogenesisPlus_AdafruitDVISD_pico2_arm.uf2` v0.21 | banner/PSRAM init lines as above | Genesis ROM images (`.md/.bin/.gen`) → `/roms/MD` |

All 18 rows: **RUNS to asset-error screen** (firmware boots,
PSRAM/HSTX/USB init complete, display loop active);
gameplay **BLOCKED-ASSETS** (exact sets above) + emulator SD
mount gap.

## 3. μLA logic analyzer (dotcypress/ula)

| Item | Detail |
|---|---|
| UF2 | `ula_0.0.5_generic.uf2` (release 0.0.5; a release UF2 exists, so no Rust build needed) |
| Command | `picoemu ula_0.0.5_generic.uf2` (no flags), bound 25 s |
| Evidence | Boots via boot2 to main loop (`PC=0x10005400` at cap), `[USB] Enumeration starting`; runs to 1e9-instruction cap still active. No guest UART output (USB-device-only firmware); no descriptor dump observable at default verbosity |

Status: **RUNS** (enumeration starts; core stays in USB main loop).

## 4. PocketPico (TheKiwil/PocketPico)

TheKiwil fork has no releases; its README points to
slintak/PocketPico releases. Used `PocketPico.uf2` v2.0
(slintak/PocketPico), RP2040.

| Item | Detail |
|---|---|
| Command | `picoemu PocketPico.uf2` (generic RP2040), bound 30 s |
| Evidence | Boots, launches core 1 (`[CORE1] Launched by firmware`), both cores running at 1e9-instruction cap; no UART output |
| Divergences | Custom PCB target: ILI9225 LCD (SPI/PIO custom pins), I2S audio, physical buttons, SD-card `.gb` ROMs/menu — none observable or satisfiable headless |

Status: **RUNS (main loop, dual-core)** / **BLOCKED-HARDWARE**
for display, input and ROM-menu specifics.

## 5. DeviceScript (microsoft/devicescript, archived)

Latest (v2.16.4) and checked older (v2.15.19/v2.15.23) releases
ship only `devicescript.vsix` (VS Code extension) — no RP2040
UF2 asset in any checked release.

Status: **BLOCKED-UPSTREAM** (no prebuilt RP2040 UF2; would
require the full JS/TS build chain + PlatformIO/pico-sdk build).

## 6. CatSniffer (ElectronicCats/CatSniffer)

README confirms: TI CC1352 (Thread/Zigbee/BLE/802.15.4 radio MCU)
+ Semtech SX1262 LoRa; the RP2040 (V3) is only a USB-UART bridge
to the CC1352. Releases v1.0–v3.3 contain BOM CSVs only, except
v3.1 which also has `free_dap_catsniffer.uf2` (RP2040-side
CMSIS-DAP probe firmware).

| Item | Detail |
|---|---|
| Command | `picoemu free_dap_catsniffer.uf2` (RP2040), bound 20 s |
| Evidence | Boots (RP2040 family detected), runs to instruction cap with no output |

Status: **BLOCKED-HARDWARE** for the product firmware
(CC1352/SX1262 not modelled; no main UF2 published). The bare
RP2040-side DAP UF2 **RUNS** headless.

## Emulator fixes landed by this campaign (uncommitted)

1. **SPI CR1 loopback** (`src/spi.c`, `include/spi.h`): PL022
   `CR1.LBM` now feeds MOSI back as MISO (incl. DMA RX feed).
   Fixes pico-examples `spi_dma` PANIC. Test:
   `test_spi_loopback_cr1_lbm`.
2. **XIP_CTRL STAT bits + cache counters** (`src/membus.c`):
   STAT now returns datasheet bits (FLUSH_READY=bit0,
   FIFO_EMPTY=bit1; was bits 2+1 so SDK flush polls spun
   forever); CTR_HIT/CTR_ACC are write-to-clear (were
   write=readback) and now count XIP accesses/hits via a
   direct-mapped tag store; FLUSH strobe clears tags;
   cacheable-alias writes invalidate the line. Fixes
   `flash_cache_perfctr` hang. Tests: updated
   `test_xip_stat_ready`, `test_xip_counter_readback`.
3. **ROM `reset_usb_boot` ('UB') table entry** (`src/rom.c`,
   `include/rom.h`): was missing → lookup returned 0 →
   `blx 0` NOP-slide through ROM zeros (flash_nuke looped in
   `xosc_init` after a successful nuke). Now resolves to a
   park stub (`b .` at ROM 0x3C8), matching its noreturn
   silicon semantics. Test: `test_rom_reset_usb_boot_parks`.

Suite: **922/922 passed** (`./build/picoemu_tests`, exit 0),
up from baseline 920/920 (two net-new tests; two XIP tests
corrected to datasheet semantics).

---

# Campaign C — legal-assets runs (2026-12-15)

Asset policy: on-disk assets, official project releases, official
`diasurgical/devilutionx-assets` spawn.mpq (v5, 25448219 B, sha256
`64427cd7…e38`), bundled demos/homebrew, or self-generated synthetic
ROMs only. No ROM piracy sources; `updateAll.exe` never run.

- **pico-lutionX**: BLOCKED-early-deadlock (not assets). With official
  spawn.mpq at `roms/devilutionx/spawn.mpq` it spins in SDK
  `spin_lock_blocking` ticket loop at SP=0x2000EE48: a recursive
  PSRAM-tree walk descends SP, overwriting the stdio/malloc spinlock
  ticket byte at 0x2000EE40 (lock struct 0x200055FC). Deterministic
  across clock/SD/PSRAM/flash variants; never reaches title.
- **PicoPlus arcade set (16 ports)**: every core mounts FAT32 via
  `-sdcard-cs 5` (HW_CONFIG=2), creates `/SAVES` + `/roms/arcade/<SET>`,
  launches core1, inits HDMI, runs dual-core balanced to bound, then
  reports its exact ROM set missing (contra, rastan, tmnt+mia,
  bublbobl+tokio, cps1 per-title, namcos1 six titles, system16 six
  titles, robocop, robocop2, toaplan four titles, salamander+lifefrce,
  phoenix, mooncresta, ddragon+ddragon2, dragonslair `lair.pld`).
  Gameplay BLOCKED-ASSETS for all (no ROMs bundled upstream; wanted
  filenames recorded per-repo in the agent report). pico-galagino:
  RUNS-FAIL early HardFault at 378074 steps (PC 0x2001C2E0), SD-independent;
  an earlier same-campaign run reached the menu — cause unresolved.
- **pico-genesisPlus**: RUNS to menu (`Emulator: MD, crcOffset: 0`,
  `/roms/MD`); no bundled/homebrew .md in repo or release → BLOCKED-ASSETS
  for loading.
- **Synthetic-ROM loads** (own hand-assembled `synthetic-test.gb/.nes`):
  PicoPeanutGB and pico-infonesPlus both mount and recognize the ROMs
  (`Emulator: GB/NES`, crcOffset 16) but menu selection is
  BLOCKED-TOOLING: guest TinyUSB-host enumeration of the emulator's
  virtual boot keyboard never completes (attach IRQ + descriptors OK at
  handler level, no EP0 SETUP reaches the device in-guest). Dark partial
  fix landed (guest-as-host keyboard in usb.c/usbdev.c + test). xrip
  pico-gameboy: BLOCKED-TOOLING (PS/2 keyboard + NES pad, no PS/2 model;
  ms-resolution GPIO script cannot bit-drive a pad read).
- **frank-c64 OL/M2**: BLOCKED-ASSETS (C64 ROMs copyrighted; not fetched).

---

# Campaign fw3 — additional pico-examples tranche (2026-12-15)

Suite in worktree: 920 → 942 (declared main ports) → 947/947;
merged tree 952/952. Fixes: PIO SM_INSTR immediacy, DMA
TRANS_COUNT reload-on-trigger, ROM reverse32, CLOCKS RESUS +
PLL LOCK semantics, WFE spurious-wake gating (each with a
regression test flipped-fail verified).

| Target | Status | Evidence |
|---|---|---|
| dma/hello_dma (RP2040 UF2+ELF, RP2350) | PASS | `Hello, world! (from DMA)`, clean exit |
| dma/sniff_crc (RP2040/RP2350/-jit) | PASS | `Completed DMA sniff… CRC32 check is good` |
| dma/channel_irq | PASS (after reload fix) | handler ×9101, pin25 toggles 9096/9097 (was: DMA ran once) |
| flash/program | PASS | erase/program/successful, exit 0 |
| timer/hello_timer, clocks/hello_48MHz, hello_gpout | PASS | banners + clean exits both clocks |
| watchdog/hello_watchdog | PASS | clean boot → rebooted-by-watchdog loop faithful |
| clocks/hello_resus | PASS (after RESUS/PLL fixes) | `Hello resus` → resus EVENT → `Resus event fired` |
| multicore_fifo_irqs (threaded+coop) | PASS | `core 0 got 123, core 1 got 321!` |
| multicore_runner (-cores 2) | PASS | Factorial/Fibonacci via FIFO dispatch |
| multicore_doorbell (RP2350) | RUNS-partial — guest codegen | doorbell IRQ delivered, exit bit seen/cleared; core1 loop never reloads non-volatile flag at -O3 (identical on silicon) |
| pio/hello_pio, pio/ws2812 | PASS (after SM_INSTR fix) | pin toggles 3121/3122; 694764 transitions (were 1/1) |
| pio/squarewave | PASS | GPIO0 toggles 21/21 |
| gpio/hello_gpio_irq | PASS | FALL/RISE edges in script order |
| uart/hello_uart, rtc/hello_rtc | PASS | `AB Hello, UART!`; RTC date incrementing |
| sha/sha256 (RP2350) | PASS | digest matches hard-coded expected; both DMA/no-DMA paths |
| i2c/slave_mem_i2c, spi/spi_master_slave | BLOCKED-HARDWARE | physical jumper wires / two chips by design |
| usb/device/dev_multi_cdc, dev_hid_composite | RUNS-partial | enumeration starting, loops running, no host observable headless |
| usb/host/host_cdc_msc_hid | RUNS-partial | host example banner; guest-host MSC enumeration gap (see USB row) |
| pico_stdlib_test | PASS (after reverse32 fix) | `Count is 1475508680`, PASSED (was 2611007 FAILED) |
| pico_time_test | PASS at matched clock | `MAX JITTER: 3us`, PASSED at -clock 125; default-clock failure is FF handler-cost artifact |
| pico_sync_test | PASS (after WFE fix) | waits 3/2/2, all 8 sections Passed, `sync test: Success` |

## B. NOT tried yet (from the 2026-12-15 survey; statuses updated by Campaign B where run)

### PicoPlus-devel org (github.com/PicoPlus-devel) — 40 repos total;
tried: infonesPlus(NES), smsplus, snesPlus, pcePlus, 1943, 994A, pacPlus,
doom? (no — see untried), duke3D, quake2. Untried:
| Repo | What it is | Why not yet |
|---|---|---|
| pico-bootLoader | RP2350 SD-card boot menu hosting the emulators below | needs SD app images + boot-menu interaction scripting |
| pico-system16 | Sega System 16B arcade (Golden Axe, Altered Beast…) | ROM sets not included upstream; needs user ROMs |
| pico-neogeo | Neo-Geo AES (in development) | in-development upstream; needs ROMs |
| pico-robocop / pico-robocop2 | Data East arcade (MAME dec0/cninja ports) | needs ROM sets |
| pico-galagino | Galaga/Pac-Man/Dig Dug/Frogger/1942 (RP2350 DVI) | ROM sets not included |
| pico-contra | Contra/Gryzor arcade | needs ROM sets |
| pico-rastan | Rastan (Taito) | needs ROM sets |
| pico-tmnt | TMNT / M.I.A. (Konami) | needs ROM sets |
| pico-bublbobl | Bubble Bobble / Tokio | needs ROM sets |
| pico-cps1 | Capcom CPS1 arcade | needs ROM sets |
| pico-namcos1 | Namco System 1 (Galaga '88, Pac-Mania…) | needs ROM sets |
| pico-dragonslair | Dragon's Lair laserdisc (MAME dr…) | needs laserdisc video assets — largest payload of the set |
| pico-ddragon | Double Dragon I/II | needs ROM sets |
| pico-toaplan | Zero Wing / Hellfire / Truxton (Toaplan) | needs ROM sets |
| pico-salamander | Salamander/Lifeforce (Konami) | needs ROM sets |
| pico-phoenix | Phoenix (Amstar 1980) | needs ROM sets |
| pico-mooncresta | Moon Cresta | needs ROM sets |
| pico-doom | Doom for RP2350 (HSTX) | not recorded as run — kilograham's rp2040-doom was the one approached; needs WAD (shareware DOOM1.WAD is freely distributable) |
| pico-outrun | OutRun (Cannonball engine) | needs OutRun ROM/data |
| pico-c64 | C64/C128 (PicoPlus) | needs C64 ROMs/KERNAL/BASIC images |
| pico-genesisPlus | Genesis/Mega Drive (Gwenesis+PicoDrive SegaCD) | needs .md/.bin ROMs |
| pico-peanutGB | GB/GBC HDMI (successor to the tried Pico-GB line) | needs .gb/.gbc ROMs; partially redundant with tried Pico-GB |
| pico_shared, pico_lib, tusb_xinput, libchdr, retroJam, picoflash-wsl | libraries/support/example projects | not standalone firmware targets |

### Other well-known RP2040/RP2350 firmware not yet run
| Firmware | Project | Why not yet |
|---|---|---|
| rp2040-doom (Chocolate Doom port) | kilograham/rp2040-doom | shareware WAD build exists in releases; not run |
| pico-speccy / pico-spec (ESPectrum ZX Spectrum) | drewpo28/pico-speccy, DnCraptor/pico-spec | needs tape/snapshot assets for a meaningful run |
| frank-c64 (Frodo C64, RP2350) | rh1tech/frank-c64 | needs C64 ROMs + disk images |
| C64EmulatorPicoSeries (PureMetal C64) | ajtaji/C64EmulatorPicoSeries | ships in-repo UF2s + demo; runnable without external ROMs — good next candidate |
| pico-gameboy (MURMULATOR GB/GBC) | xrip/pico-gameboy | needs GB ROMs |
| PocketPico (GB for PicoCalc) | TheKiwil/PocketPico | custom PCB hardware assumptions |
| CoreMark RP2040/RP2350/RV32 | protik09/CoreMark-RP2040 | prebuilt UF2s for all three cores; benchmark — ideal emulator sanity/perf check, not yet run |
| ticktrace rp-asm (bare-metal asm SDK, 51 examples) | ticktrace-sdk/rp-asm | needs binutils-arm build; examples are UF2s |
| μLA logic analyzer | dotcypress/ula | Rust firmware; needs USB capture harness |
| arduino-pico core sketches | earlephilhower/arduino-pico | needs Arduino build chain for most sketches; SdFat diag was run |
| DeviceScript | microsoft/devicescript | archived upstream; needs TS build chain |
| CatSniffer | ElectronicCats/CatSniffer | multi-radio board firmware; radios not modelled |

### Official pico-sdk / pico-examples coverage
In-tree hand-written equivalents of hello_world, gpio, timer, uart, adc,
spi, i2c, pwm, dma, pio, usb, clocks, rtc tests exist and pass on all
three cores. The upstream `raspberrypi/pico-examples` binaries as such
(adc console, joystick_display, multicore hello, flash/nuke NO_FLASH,
cache_perfctr, bootloader partition examples, picow wifi/bt examples)
were not systematically run — the in-tree tests cover the same
peripherals but not the SDK's own binary paths (boot2 variants, NO_FLASH
SRAM execution via `nuke`, A/B partition bootloaders).

## C. Gaps in coverage worth closing next (suggested order)
1. **CoreMark** (3 UF2s, zero assets needed) — numeric cross-core sanity + perf baseline.
2. **C64EmulatorPicoSeries** in-repo demo UF2s — bare-metal (no SDK) stress test.
3. **rp2040-doom shareware build** — the heaviest widely-known RP2040
   workload (VGA timing, I2C multiplayer, flash save/load).
4. **arduino-pico** — one or two stock sketches (WiFi/BLE) via the
   Arduino build chain, to cover the earlephilhower core paths.
5. **PicoPlus arcade set** (contra/rastan/tmnt/cps1/system16…) — needs
   legally obtained ROM sets on SD; exercises 68000/Z80 cores, YM2151/YM2203
   audio stubs, HSTX video.
6. **pico-bootLoader** menu + SD app-switching flow.
7. **ticktrace rp-asm examples** — pure-asm firmware, different codegen shapes.

---

# Campaign A results (merged 2026-12-15)

## Campaign A — runnable-without-copyrighted-assets set (2026-12-15)

Build: `TMPDIR=/home/danish1075/.tmpbuild cmake -S . -B build`, then
`cmake --build build -j2`. Binary: `./build/picoemu <fw> [opts]`.
UF2s downloaded from official GitHub releases into `/tmp/opencode/fw1/uf2/`;
logs in `/tmp/opencode/fw1/logs/`.

| Firmware | Status | UF2 (release URL) | Command (bound) | Evidence |
|---|---|---|---|---|
| CoreMark RP2040 | RUNS-PASS | `Coremark-RP2040.uf2` https://github.com/protik09/CoreMark-RP2040/releases/download/v2.2.0/Coremark-RP2040.uf2 | `{ sleep 2; printf 'x'; sleep 250; } \| timeout 240 ./build/picoemu <fw> -stdin -cores 2 -clock 200 -jit -timeout 235` | All 3 runs `Correct operation validated`: Core0 393.861 Iter/Sec (1.969307/MHz, 6000 it), Core1 393.603 (1.968015/MHz), Dual 482.128 (2.410641/MHz, 12000 it). Real-HW ref (README): 395.131/1.976, 395.131, 724.366/3.622 → single-core within 0.3%; dual speedup emu 1.22× vs HW 1.83×. (Default `-clock 1` run also validated all 3 but at 30 iters, 1.969 Iter/Sec — guest-time model inflates ~200×; use `-clock 200` for comparable numbers.) |
| C64EmulatorPicoSeries (Pico W) | RUNS-PASS (demo) | `c64-pico-w.uf2` https://github.com/ajtaji/C64EmulatorPicoSeries/releases/download/v0.1.1/c64-pico-w.uf2 | `{ sleep 3; printf '`d\n'; sleep 40; } \| timeout 45 ./build/picoemu <fw> -stdin -timeout 38 -hotspots 6` | `C64 mode=demo (the built-in demo)`, `C64 PureMetal clk_khz=200000`, core1 launched by firmware, 399× `C64_STATUS frames=1 … lines_made=242 … pc=$C0FE … sid=80x` over USB-CDC. No ROMs present (by design: built-in demo). Also tried with `-wifi`: not needed. |
| C64EmulatorPicoSeries (Pico 2 W) | RUNS-PASS (demo, needs `-clock 150`) | `c64-pico2-w.uf2` https://github.com/ajtaji/C64EmulatorPicoSeries/releases/download/v0.1.1/c64-pico2-w.uf2 | `timeout 65 ./build/picoemu <fw> -stdin -chip rp2350a -clock 150 -timeout 55 -hotspots 6` | `C64 PureMetal clk_khz=150000`, `C64 core1 launch=1`, `C64 mode=demo (the built-in demo)`, `C64 standard=NTSC frame_us=16715`, then `C64_STATUS frames=60 … pc=$C0FE … sid=48130 …` streaming (11 lines in 55 s guest), 0× `[Watchdog] Reboot triggered`. Root cause was **not** the watchdog model (verified §12.9/TRIGGER-readback, `test_watchdog_trigger_readback_rp2350`): the flash-0x10000BD2 poll is PLL_USB `CS.LOCK` bit31 at 0x40058000 (RP2350 PLL_USB, not WATCHDOG_CTRL at 0x400D8000), stuck because Thumb-2 `LDR (literal)` negative-offset loads (U=0, e.g. the mask load at 0x10000BDE) were misdecoded as register-offset in `thumb32.c` — fixed with regression test `test_thumb2_ldr_literal_negative` (fails pre-fix: mask read 0xA5, not 0x80000000). At the default 1 cycle/µs fast-forward clock the firmware's hardcoded 150 MHz-calibrated init delays (bound 8000/global) inflate ~150× in guest time and its legitimate early ~8 s watchdog (TIMELOAD 0x7A1200) expires mid-init, hence `-clock 150` is required; the RP2040 sibling passes at the default clock (above, re-spot-checked post-fix: 676 `C64_STATUS` lines, 0 watchdog). |
| rp2040-doom (RP2040 shareware) | RUNS-PASS | `doom1-usb.uf2` https://github.com/kilograham/rp2040-doom/releases/download/v0.1/doom1-usb.uf2 | `timeout 40 ./build/picoemu <fw> -timeout 32 -hotspots 8 -gpio-trace …` | `Chocolate Doom 3.0.0`, `W_Init: Init WADfiles.`, `DOOM Shareware`, `I_Init: Setting up machine state.`, `Connecting PIO I2S audio`, `Copying stereo to stereo at 49716 Hz`; core0 main loop PC `0x1000A336`. Shareware DOOM1.WAD embedded in release UF2. |
| rp2040-doom (RP2350 defcon32) | RUNS-PASS | `doom1_v1.uf2` https://github.com/kilograham/rp2040-doom/releases/download/defcon32_v1/doom1_v1.uf2 | `timeout 50 ./build/picoemu <fw> -chip rp2350a -timeout 42 -hotspots 8` (42 s wall bound; also `-max-steps 60000000` run) | **Fixed (emulator bug, RP2350 bootrom header).** Was: no UART, SRAM spinlock loop `0x20000B74` ×333M. Root cause traced: loop at SRAM `0x20000B74` (flash LMA `0x1003AF9C`, SDK spinlock/mutex acquire: `ldr r2,[r0]; cmp #0; beq`) reads `*lock_struct` where lock struct at SRAM `0x20002478` was still zero — `spin_locks_init` (init_array entry `0x10005820`) never ran because the init_array loop (`0x10005E70`) exited after its first entry (`0x10005F2C` → `rom_func_lookup_inline('SR')` at `0x1000604C`): that SDK dispatch reads bootrom version byte @0x13, `==2 → lookup_val ptr @0x16`, else `lookup_entry ptr @0x18`; our RP2350 ROM patch left byte @0x13 = 0 and @0x18 = 0x0180 (RP2040-layout data table), so firmware BX'd into data-table bytes executed as code, corrupting callee-saved r4/r5/r3 (r4=0x10023A22, r5=0x08000000 at loop exit) and aborting the init_array walk. Fix: `rom_patch_rp2350_arm()` now sets ROM[0x13] = 2 (A2 silicon, datasheet Table 464: 2=A2/3=A3/4=A4; lookup_val @0x16, lookup_entry @0x18). Regression: `test_rom_rp2350_version_byte_dispatch`. Post-fix evidence (42 s bound, 225,387,774 steps, exit 124 timeout): `Chocolate Doom 3.0.0`, `Z_Init`, `W_Init: Init WADfiles.`, `DOOM Shareware`, `I_Init: Setting up machine state.`, `Connecting PIO pwm8 audio`, `Copying stereo to stereo at 49716 Hz`; PC in main-loop polling (`0x10009498`, hotspots `0x10008EB0` ×1.56M), 1964 unique PCs (was 630). Comparable to the RP2040 sibling PASS row. |
| frank-c64 OL (`frank-c64_ol_hdmi_252_2_03.uf2`, RP2350B) | Boots to `C64 running` on UART console; SD mounts (partitioned FAT32, `-sdcard-spi 1 -sdcard-cs 9`); murm handler cycles HSTX-paced ch0/ch1 ping-pong (thousands of completions), palette wait clears, no watchdog reboot | RP2350 DMA global-offset @0x450 + paced HSTX beats (reload-model TRANS_COUNT), PIO-SPI SD bridge + always-real CRC16, ROM 'RB' fix (main ports) | Live 2026-12-15, load ~34–39 |
| frank-c64 M2 (`frank-c64_m2_…03.uf2`, RP2350A) | Spot-check only: core1 launches, 20M instructions, no watchdog reboot, no UART banner captured with OL's CS9 config — inconclusive | same as OL | Live 2026-12-15, load ~31 |
| pico-speccy (m1p2) | RUNS (no observable output) | `m1p2-speccy-VGA-HDMI-4MB-1.1.5.uf2` https://github.com/drewpo28/pico-speccy/releases/download/v1.1.5/m1p2-speccy-VGA-HDMI-4MB-1.1.5.uf2 | `timeout 45 … -chip rp2350a -psram 8 -timeout 38 -hotspots 8` | `[PSRAM] 8 MiB attached`, `[USB] Enumeration starting`, then SRAM main loop `0x20027080` (core0 only; core1 never launched), no fault/watchdog in 38 s. Menu/OSD is video-only in this build (no UART console by default) → menu not directly observable; no tape/ROM needed to boot. Board pick per README table: `m1p2` = Murmulator 1.x + Pico 2 (RP2350A), 4 MB-flash image. |
| pico-spec (m1p2) | RUNS-PASS (with `-clock 378`) | `m1p2-spec-VGA-HDMI-378MHz-1.2.17.uf2` https://github.com/DnCraptor/pico-spec/releases/download/v.1.2.17/m1p2-spec-VGA-HDMI-378MHz-1.2.17.uf2 | `timeout 50 ./build/picoemu <fw> -chip rp2350a -psram 8 -clock 378 -timeout 42 -hotspots 8` (1B-instruction cap hit first, exit 0) | **Not an emulator bug — default-clock artifact (same class as the C64 `-clock 150` row).** At the default 1 cycle/µs fast-forward clock it prints through `init_sound: I2S mode` then appears stuck: hotspots in SDK `get_absolute_time` (`0x10045A98`, TIMER0 TIMERAWH/AWL @0x400B0024/28) called from `alarm_pool_irq_handler` (`0x10045388`), whose do-while re-fires while `earliest_target - now <= 0`. Pool entry @SRAM `0x2003AD10` (pool `0x2002FCB4`, TIMER0 ALARM3): callback = repeating-timer marker, user_data repeating_timer @`0x20032910`; sampled entry target advances exactly 0x20 µs (32 µs period) per handler iteration, and one handler iteration costs ≳32 µs of guest time at 1 cycle/µs, so the target is always already past and the handler never exits to the main thread. At the board's real clock the same iteration is ~0.3 µs guest time and the handler exits each period. Evidence at `-clock 378` (also passes at `-clock 150`, 200M-step bound): `setup: audio init done`, `setup: AY/SAA/Tape init done`, `setup: COMPLETE`, `main: after ESPectrum::setup()`, `[CORE1] Launched by firmware`, `BRD: yres=240 …`; dual-core to 1B cap (core0 479M / core1 521M steps). No emulator change for this firmware; use `-clock 378` (board runs 378 MHz) as in the command column. |
| xrip/pico-gameboy | RUNS-menu-only | `gameboy-color-HDMI.uf2` https://github.com/xrip/pico-gameboy/releases/download/v3.0.1/gameboy-color-HDMI.uf2 | `timeout 45 … -sdcard empty64.img -timeout 38 -hotspots 8` | UF2 family is RP2040 (`0xe48bff56`) — v3.0.1 has no Pico 2 build (README's RP2350/m1p2 boards are unreleased main-branch). Dual-core launched by firmware, balanced 500M/500M steps to 1B cap, SRAM video loop `0x20000324`. No UART output (DVI video only); no `.gb` needed for menu/filebrowser. |
| PicoPlus pico-doom (HSTX) | RUNS-PASS | `doom_tiny_adafruitdvisd.uf2` + `doom1-whx.uf2` https://github.com/PicoPlus-devel/pico-doom/releases/download/v0.7.1/doom_tiny_adafruitdvisd.uf2 (+ `/doom1-whx.uf2`) | merged UF2 (fw+WHX concatenated, WHX family rewritten `0xe48bff58→0x59`): `timeout 50 … -chip rp2350a -psram 8 -timeout 42 -hotspots 8` | `sd: mount failed: drive not ready (3)` (no SD; guest continues), `Chocolate Doom 3.0.0`, `DOOM Shareware`, settings defaulted; dual-core 507M/493M steps, SRAM main-loop hotspots. Shareware WAD data is the release's own `doom1-whx.uf2`. |
| PicoPlus pico-bootLoader | RUNS-menu-only (SD via PIO-SPI unsupported) | `pico-bootLoader_PimoroniDVI_pico2_arm.uf2` https://github.com/PicoPlus-devel/pico-bootLoader/releases/download/v0.13.1/pico-bootLoader_PimoroniDVI_pico2_arm.uf2 (+ `pico-bootLoader_sdcard.zip` same release) | SD 128 MB FAT32 (partitioned, subset: `emu/1` HW_CONFIG=1 apps + category txts + assets, from the release sdcard zip): `timeout 50 … -chip rp2350a -psram 8 -sdcard bootloader.img -timeout 42` | Prints `[bootLoader] Pico bootLoader booting … HW_CONFIG=1 sys_clk=252000000 Hz`, `No resume: showing emulator picker.`, PSRAM 8 MB OK, then `Mounting SDcard using SPI PIO... SD card mount error: 3` → on-screen `[bootLoader] FATAL: SD CARD NOT FOUND`. Guest bit-bangs SD over PIO; emulator SD backend is PL022 SPI → mount cannot succeed. Menu framework otherwise up (display/USB/audio init done). |
| PicoPlus pico-lutionX | BLOCKED-ASSETS | `pico-lutionX_adafruitdvisd.uf2` https://github.com/PicoPlus-devel/pico-lutionX/releases/download/v0.3-alpha/pico-lutionX_adafruitdvisd.uf2 (not run) | — | Release `pico-lutionX_sdcard.zip` verified: 108 entries, **no** `spawn.mpq` / `DIABDAT.MPQ`. README requires one of: shareware `spawn.mpq` (officially at github.com/diasurgical/devilutionx-assets) or full-game `DIABDAT.MPQ`, copied to `roms/devilutionx/` on SD. Per campaign rules (only run if release embeds shareware data) → BLOCKED-ASSETS with missing file `roms/devilutionx/{spawn.mpq\|DIABDAT.MPQ}`. |
| PicoPlus pico-neogeo | RUNS-menu-only | `picoNeoGeo_AdafruitDVISD_pico2_arm.uf2` https://github.com/PicoPlus-devel/pico-neogeo/releases/download/v0.1.1/picoNeoGeo_AdafruitDVISD_pico2_arm.uf2 | `timeout 45 … -chip rp2350a -psram 8 -sdcard empty64.img -timeout 38` (also `-sdcard-spi 0`) | Banner `picoNeoGeo v0.1.1 … HW_CONFIG=2 HSTX=1 CPU freq: 384000 kHz`, `PSRAM initialized. 8388608 bytes`, `Pico HDMI initialized.`, `Sound on core1 / Drawing on core1`, HSTX resync loop running; dual-core 333M/343M steps. `Mounting SDcard using SPI... SD card mount error: 3` on both SPIs → game carousel has no games (README: no ROM/BIOS data in release; needs `/bios/uni-bios.rom` + game sets in `/roms/neogeo/`). Latest release exists (not BLOCKED-UPSTREAM). |
| RP2350 flash/partition_info | `partition_info.uf2` (`PICO_BOARD=pico2`) | `picoemu partition_info.uf2` | 20 s | **PASS (PT fixed).** `un-partitioned_space: S(rw) NSBOOT(rw) NS(rw) uf2 { absolute }`; partitions: 0: 00000000->00080000 id=1 "Firmware" uf2 { rp2350-arm-s, rp2350-arm-ns, rp2350-riscv, 0x12345678 }, 1: 00080000->00100000 id=2 "Data" { data }, 2: 00100000->00180000 S(r)… id=3 "Read only Data" { data } (matches embedded pt.json). Was "the partition table is empty": ROM 'GP'/'LP' entries missing (NULL call → ROM zero-slide garbage) and the PT block sits past the 4 KiB loader window (IMAGE_DEF link → PT @0x6B70), now found by chain-following GP/LP intercepts (ARM+RV). Tests: `test_rom_rp2350_get_partition_table_info`, `test_rv_rom_get_partition_table_info`. A/B examples remain BLOCKED: `uart_boot` waits on its second-chip UART knock handshake before its GP call; encrypted bootloader needs unimplemented PA/GB pick-A/B + signed images. |
| CoreMark RP2350 (M33) | RUNS-PASS (all 3 validated, clock-correct) | `Coremark-RP2350.uf2` https://github.com/protik09/CoreMark-RP2040/releases/download/v2.2.0/Coremark-RP2350.uf2 | `timeout 600 … -clock 150 -jit -timeout 580` (stdin keypress at 2 s) | Run1 332.974470 Iter/Sec (2.219830/MHz, 4000 it, 12.012933 s), Run2 332.974442, Run3 dual 665.948829 (4.439659/MHz, 8000 it) — all `Correct operation validated` (completes the earlier 240 s partial). HW ref: 425.729/2.838, 425.748, 768.237/5.122 → single 78.2% of HW, dual 86.7%. Guest-time dual speedup emu 2.000× vs HW 1.805× (emu cores share no flash/bus contention; contrast RP2040 wall-clock 1.22× vs 1.83×). 3,766,821,869 instructions; run at host load 12.8→16.7. |
| ticktrace rp-asm blinky | RUNS-PASS | built locally: `build/blinky_flash.uf2` via `docker run --rm --userns=keep-id -v $PWD:/workspace:Z ghcr.io/ticktrace-sdk/sdk:slim` (releases v0.1.1/v0.0.1 carry **no** UF2 assets) | `timeout 30 ./build/picoemu build/blinky_flash.uf2 -chip rp2350a -timeout 22 -hotspots 5` | UART banner `ticktrace M2 - clk_sys = 150 MHz`; delay-loop hotspot `0x1000025C`×447M (LED blink loop). |
| ticktrace rp-asm uart_irq_demo | RUNS-PASS | `build/uart_irq_demo_flash.uf2` (same Docker build) | `{ sleep 2; printf 'hello-ticktrace\n'; } \| timeout 30 … -stdin -timeout 22` | Banner `ticktrace M4-E UART IRQ echo: type away >`, input echoed back (`hello-ticktrace` in log) → UART IRQ path works. |
| ticktrace rp-asm timer_delay_demo | RUNS-PASS | `build/timer_delay_demo_flash.uf2` | `timeout 30 … -timeout 22` | Banner `ticktrace M3-B - delay_us blink`; delay loop running (865M steps). |
| CoreMark-RP2350-RISCV (protik09 v2.2.0) | `-arch rv32` (Zcb ported): boots, banner, start keypress accepted, Run 1 of 3 starts. Single 900 s attempt at host load ~30 did not complete Run 1. | Partial — no validated Iter/Sec yet |
| PicoPeanutGB (synthetic ROM launch) | RUNS-PASS (menu launch via virtual HID keyboard) | `PicoPeanutGB_AdafruitDVISD_pico2_arm.uf2` https://github.com/PicoPlus-devel/pico-peanutGB/releases/download/v0.17.1/PicoPeanutGB_AdafruitDVISD_pico2_arm.uf2 | `timeout 100 … -psram 8 -sdcard <img /roms/GB/synthetic-test.gb> -sdcard-spi 0 -sdcard-cs 5 -usb-keys x×20 -cores 2 -clock 252 -timeout 95` (also `-cores 1` coop) | Enumerates+mounts virtual boot keyboard (VID 1209/PID 0001), lists SD, `x` (menu A) launches synthetic GB ROM: `Loading rom to PSRAM`, CRC ADA64CBF, `/recent_GB.txt` written; execution leaves menu state space. Requires PSRAM XIP WRITABLE_M1 alias + subword-window fixes (RomLister DIR validate). |
| pico-infonesPlus (synthetic ROM launch) | RUNS-PASS (menu launch via virtual HID keyboard) | `piconesPlus_AdafruitDVISD_pico2_arm.uf2` https://github.com/PicoPlus-devel/pico-infonesPlus/releases/download/v0.56.1/piconesPlus_AdafruitDVISD_pico2_arm.uf2 | `timeout 85 … -psram 8 -sdcard <img /roms/NES/synthetic-test.nes> -sdcard-spi 0 -sdcard-cs 5 -usb-keys x×20 -cores 2 -clock 252` | Same path as PicoPeanutGB: synthetic NES ROM loaded to PSRAM (CRC 2553B9F5), `/recent_NES.txt` written. |
| ticktrace rp-asm sha256_demo | RUNS-PASS | `build/sha256_demo_flash.uf2` (ticktrace Docker SDK build, `ghcr.io/ticktrace-sdk/sdk:slim`; artifact reused from `/tmp/opencode/fw1/ticktrace-ws/build/`) | `timeout 20 ./build/picoemu /tmp/opencode/fw1/ticktrace-ws/build/sha256_demo_flash.uf2 -arch m33 -timeout 8` | Prints `sha256: hashing "abc"` then `result: bf1678baeacf018fde4041412322ae5da36103b09c7a179661ff10b4ad1500f2`, then enters the LED loop (no spin at `0x100004E4`). The printed hex is the little-endian byte order of each SUM digest word (the demo driver stores SUM0..7 words to memory and prints bytes); word-wise it is SHA256("abc") = `ba7816bf 8f01cfea 414140de 5dae2223 b00361a3 96177a9c b410ff61 f20015ad` — the silicon SUM-register presentation the SDK `sha256_get_result(..., SHA256_BIG_ENDIAN)` bswap relies on. Previously spun forever in `sha256_start`'s START-self-clear poll at `0x100004E4`. Root cause: emulator CSR bit map was shifted vs the datasheet (WDATA_RDY[0]/SUM_VLD[1]/START[31] instead of START[0]/WDATA_RDY[1]/SUM_VLD[2]) and CSR writes dropped BSWAP/DMA_SIZE, so the guest's `tst CSR,#1` poll saw its own WDATA_RDY bit set forever. Fix: datasheet CSR bits + config retention across START, SET/CLR-alias RMW for CSR, byte/halfword WDATA assembly (`src/devtools.c`, `include/devtools.h`, `src/membus.c`). Regression: `test_sha256_csr_datasheet_bits` (pre-existing `test_sha256_digest` START write corrected to the RMW idiom — a plain write of bit 0 clears BSWAP on silicon too). |

### Emulator fixes made during Campaign A (uncommitted in this worktree)

1. **RV Zcb loads/stores (ratified encoding).** SDK ≥2.3 RISC-V
   `rom_func_lookup` emits `c.lhu` (funct3=100) to read the bootrom
   well-known lookup pointer; the emulator only decoded a
   funct3=0/nzuimm=0 legacy space and illegal-trapped it, hanging every
   SDK 2.3.1 RV32 firmware in `runtime_init_bootrom_reset` (trap loop).
   Fixed in all three decode paths (`rv_icache.h` predecode,
   `rv_cpu.c` classified exec + full decode + block fast path):
   funct3=100, bits[12:11]=load/store, bit10=halfword, bit6=byte
   uimm[0]/LH-sign, bit5=halfword uimm[1]. Legacy encoding kept.
   Test: `test_rv_zcb_load_store_ratified`.
2. **RV Zcb C.MUL / unary ops.** Quadrant-1 funct3=100/bit12=1:
   bits[6:5]=10 → C.MUL (rs2′ in bits[4:2]); =11 → unary
   (0=ZEXT.B, 1=SEXT.B, 2=ZEXT.H, 3=SEXT.H, 5=NOT). Emulator treated
   bits[4:2] as op for all (MUL only when rs2′=5, illegal for 6/7;
   NOT/SEXT.H/ZEXT swapped). SDK's `clock_configure_undivided`
   `mul a5,a5,a0` (C.MUL) was mis-decoded as C.SEXT.H, leaving
   a5=12 instead of 48 and diverting all CLOCKS accesses to GPOUT1
   registers. Fixed in full decode + block fast path.
   Test: `test_rv_zcb_mul_unary_ratified`.
3. **CLK_SYS SELECTED on RP2350 is 1-bit→2-bit SRC.**
   `clocks_domain_read` returned `1<<(ctrl&1)` for CLK_SYS; RP2350
   SRC[1:0] needs `1<<(ctrl&3)` in RP2350 mode (RP2040 keeps `&1`).
   Test: `test_rv_clocks_selected_sys_rp2350`.

Suite after fixes: **923/923** (920 baseline + 3 new tests).
Remaining known gaps found (not fixed here): RV USB EP0 multi-packet
continuation (CoreMark-RISCV), watchdog TRIGGER poll semantics
(c64-pico2-w), PIO-SPI SD cards (pico-bootLoader/frank-c64 board
pinouts), ticktrace sha256_demo SHA256 DONE poll — FIXED (CSR bit map corrected to datasheet, see sha256_demo row).
