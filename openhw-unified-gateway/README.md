# OpenHW Unified Gateway (`openhw-gw`)

`openhw-unified-gateway` is a single standalone Go binary that provides **virtual networking, BLE HCI bridging, Thread/802.15.4, IPv6/NAT64, ESP-NOW, and optional TAP host-bridging** for all OpenHW Studio emulator boards (**ESP32 / ESP32-C3 / ESP32-S3**, **Raspberry Pi Pico W / Pico 2 W**, and **STM32F4**) at the same time.

---

## 1. Quick Start

### Option A: Download Prebuilt Binary (Linux, macOS, Windows)

Download the latest release binary for your OS/architecture from the **GitHub Releases** page:

| Platform | Binary | Archive |
|---|---|---|
| Linux (x86_64) | `openhw-gw-linux-amd64` | `openhw-gw-linux-amd64.tar.gz` |
| Linux (ARM64) | `openhw-gw-linux-arm64` | `openhw-gw-linux-arm64.tar.gz` |
| macOS (Intel) | `openhw-gw-darwin-amd64` | `openhw-gw-darwin-amd64.tar.gz` |
| macOS (Apple Silicon) | `openhw-gw-darwin-arm64` | `openhw-gw-darwin-arm64.tar.gz` |
| Windows (x86_64) | `openhw-gw-windows-amd64.exe` | `openhw-gw-windows-amd64.zip` |
| Windows (ARM64) | `openhw-gw-windows-arm64.exe` | `openhw-gw-windows-arm64.zip` |

#### Linux / macOS
```bash
tar -xzf openhw-gw-linux-amd64.tar.gz
chmod +x openhw-gw-linux-amd64
./openhw-gw-linux-amd64
```
*(On macOS, if Gatekeeper blocks an unsigned binary, run `xattr -d com.apple.quarantine ./openhw-gw-darwin-*` once.)*

#### Windows (PowerShell)
```powershell
Expand-Archive openhw-gw-windows-amd64.zip -DestinationPath .
.\openhw-gw-windows-amd64.exe
```

### Option B: Build from Source

Requires **Go 1.23+**:

```bash
git clone https://github.com/OpenHW-Studio/openhw-studio-gateway.git
cd openhw-studio-gateway
go build -o openhw-gw .
./openhw-gw
```

By default, the gateway listens on **`127.0.0.1:5030`**.

---

## 2. Endpoints & Connecting Emulators

All boards connect to the same gateway instance:

| Protocol / Route | Default URL | Description |
|---|---|---|
| Wi-Fi / Ethernet L2 Hub | `ws://127.0.0.1:5030/api/network-gateway` | Shared L2 Ethernet/Wi-Fi rooms (`?sessionId=<room>`), DHCP, DNS, TCP/UDP port forwards, gVisor virtual network, ESP-NOW, IPv6/NAT64 |
| BLE HCI Bridge | `ws://127.0.0.1:5030/api/ble-gateway` | Relays H4 HCI packets to/from an external host Bumble controller (`127.0.0.1:9544`) |
| Thread (802.15.4) | `ws://127.0.0.1:5030/api/thread-gateway` | Shared virtual Thread radio room |

### Connecting from OpenHW Studio & CLIs
- **OpenHW Studio Web UI:** Set the gateway URL to `ws://127.0.0.1:5030/api/network-gateway` (or `GATEWAY_PORT=5099` if running on port `5099` alongside another service).
- **ESP32 emulator:** `ws://127.0.0.1:5030/api/network-gateway`
- **STM32F4 (`cli.mjs`):** `--gw-url ws://127.0.0.1:5030/api/network-gateway`
- **Pico / RP2350 (`cli.js`):** `--gateway ws://127.0.0.1:5030/api/network-gateway`

---

## 3. Configuration (Environment Variables & CLI Flags)

| Variable / Flag | Default | Description |
|---|---|---|
| `GATEWAY_PORT` | `5030` | HTTP/WebSocket listen port (e.g. `GATEWAY_PORT=5099 ./openhw-gw`) |
| `GATEWAY_MODE` | `local` | Set `GATEWAY_MODE=public` for public bind (`0.0.0.0`), per-room isolated virtual networks, and disabled host port forwards |
| `TLS_PORT` / `--tls-port` | *(off)* | Optional additive HTTPS/WSS port (e.g. `5031`) |
| `TLS_CERT` / `--tls-cert` | *(empty)* | Path to PEM TLS certificate for the WSS listener |
| `TLS_KEY` / `--tls-key` | *(empty)* | Path to PEM TLS private key for the WSS listener |

### Example: Running with Custom Port & TLS
```bash
GATEWAY_PORT=5099 ./openhw-gw --tls-port 5100 --tls-cert cert.pem --tls-key key.pem
```

### TAP Bridge Mode (Optional)
- **Linux:** Requires `CAP_NET_ADMIN` or `sudo` to create a TAP interface.
- **Windows:** Requires the OpenVPN TAP-Windows6 driver.

---

## 4. Supported Features

| Feature | ESP32 | STM32F4 | Pico / RP2350 |
|---|---|---|---|
| L2 hub rooms + gVisor virtual net + DHCP + TCP forward | Yes | Yes | Yes |
| UDP forward (CoAP-style `:5683`) | Yes | Yes | Yes |
| ARP fast-reply for `.4.1` | Yes | Yes | Yes |
| Virtual Soft-AP stations (`vsta.go`) | Yes | Yes | Yes |
| Handcrafted IPv6 (`fd00::1` SLAAC/echo) | Yes | Yes | Yes |
| ESP-NOW hub broadcast | Yes | Yes | Yes |
| NDP/ICMPv6 (`fe80::1`, `fd00:4::1` + RDNSS) | Yes | Yes | Yes |
| NAT64 / DNS64 (`64:ff9b::/96`) | Yes | Yes | Yes |
| Additive TLS/WSS listener (`--tls-port`) | Yes | Yes | Yes |
| BLE HCI `/api/ble-gateway` (probing `:9544`) | Yes | Yes | Yes |
| Thread `/api/thread-gateway` | Yes | Yes | Yes |
| TAP bridge mode (`bridge.go`) | Yes | Yes | Yes |

---

## 5. Architecture Overview

- `main.go`, `flags.go`: HTTP/WSS server, route registration, and CLI/env config.
- `room.go`, `hub.go`, `dhcp.go`: Per-session L2 Ethernet/Wi-Fi hub rooms, gVisor `virtualnetwork`, DHCP server, TCP/UDP port forwarding, and `RESET` control.
- `vsta.go`: Virtual Soft-AP station simulation.
- `ipv6.go`, `icmpv6.go`, `nat64.go`, `dnsdebug.go`: Dual-realm IPv6 (ESP32 `fd00::1` + Pico `fe80::1`/`fd00:4::1`), NDP/RDNSS, and NAT64/DNS64 (`64:ff9b::/96`).
- `ble_thread.go`: `/api/ble-gateway` (pre-dial probe on `127.0.0.1:9544` before spawning Bumble controller) and `/api/thread-gateway`.
- `bridge.go`: Host TAP interface bridging.

---

## 6. Testing & Releasing

### Local Tests
```bash
go vet ./...
go test ./...
```

### Creating a Release (Linux, macOS, Windows Binaries)
Push a semver tag (`v*`) to trigger [.github/workflows/release.yml](.github/workflows/release.yml), which runs `go vet` + `go test`, cross-compiles all 6 platform binaries, generates `checksums.txt`, and publishes a GitHub Release:

```bash
git tag v1.0.0
git push origin v1.0.0
```

You can also trigger a release manually from **Actions → Release Unified Gateway Binaries → Run workflow** on GitHub.
