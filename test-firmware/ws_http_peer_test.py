#!/usr/bin/env python3
"""WS-gateway frame-tap peer for eth_http: same app protocol as
http_peer_test.py (DHCP DORA -> ARP -> SYN/SYNACK -> ACK -> GET ->
HTTP 200 -> FIN), but the transport is a WebSocket client of the
vendored Go gateway (room relay) instead of the vnet unix peer socket.

This is the pico2-eth-lan topology in miniature: guest MACRAW frames
ride vnet_tx_frame -> WS uplink mirror -> gateway room broadcast ->
this peer, and replies take the reverse path. Every frame is logged
(tap) so a stall names itself: guest TX missing? gateway not relaying?
RX not delivered?

Usage:
  GATEWAY_PORT=5030 openhw-gw &   (vendored gateway; any free port works
                                  via GATEWAY_PORT + GATEWAY_URL below)
  node web/cli.js web/eth_http_pico2.uf2 --board pico-eth2 --arch m33 \
      --gateway ws://127.0.0.1:5030/api/network-gateway --room ethws1 \
      --timeout 100 --steps 2000000000 &
  python3 test-firmware/ws_http_peer_test.py [room]
Exit 0 + ALL HTTP CHECKS PASSED on success. GATEWAY_URL env overrides
the default ws://127.0.0.1:5030/api/network-gateway endpoint.

NOTE: --arch m33 is REQUIRED for RP2350 Arduino UF2s under cli.js: its
auto-detect reads only UF2 block 0 (the RP2350_ABS pad, family
0xE48BFF57, unmapped) and falls back to M0+, where the guest hangs
before its first frame — a harness artifact, not an engine stall.

NOTE: the gateway intercepts DHCP (never broadcast) and answers ARP
for .1 itself, so identity keys off the guest's ARP request instead
of DHCP chaddr (see guest_arp in main).
"""
import os
import socket
import struct
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import websocket  # websocket-client (sync)
from dhcp_peer_test import SRV_MAC, SRV_IP
from eth_http_common import (HTTP_ARCHES, SSEQ, HTTP_PAYLOAD,
                             parse_tcp_from_guest,
                             arp_reply, tcp_seg_from_srv, ip_pkt_from_srv)

ROOM = sys.argv[1] if len(sys.argv) > 1 else "ethws1"
GW = os.environ.get("GATEWAY_URL", "ws://127.0.0.1:5030/api/network-gateway")
URL = GW + ("&" if "?" in GW else "?") + f"sessionId={ROOM}"

ARCH_BY_MAC = {bytes(v["mac"]): (tag, v["sport"]) for tag, v in HTTP_ARCHES.items()}


def tap(frame, direction):
    if len(frame) < 14:
        print(f"TAP {direction} runt len={len(frame)}")
        return
    eth = struct.unpack(">H", frame[12:14])[0]
    mac = lambda b: ":".join(f"{x:02x}" for x in b)
    extra = ""
    if eth == 0x0800 and len(frame) >= 34:
        proto = frame[23]
        src = ".".join(str(x) for x in frame[26:30])
        dst = ".".join(str(x) for x in frame[30:34])
        extra = f"IP {src}>{dst} proto={proto}"
        if proto == 6 and len(frame) >= 54:
            t = frame[34:]
            sport, dport = struct.unpack(">HH", t[0:4])
            seq, ack = struct.unpack(">II", t[4:12])
            doff = (t[12] >> 4) * 4
            fl = t[13]
            flags = "".join(c for c, b in
                            [("F", 0x01), ("S", 0x02), ("R", 0x04),
                             ("P", 0x08), ("A", 0x10)] if fl & b)
            payload = len(frame) - 34 - doff
            extra += f" TCP {sport}>{dport} seq={seq:#x} ack={ack:#x} [{flags}] plen={payload}"
        elif proto == 17 and len(frame) >= 42:
            sport, dport = struct.unpack(">HH", frame[34:38])
            extra += f" UDP {sport}>{dport}"
    elif eth == 0x0806 and len(frame) >= 42:
        op = struct.unpack(">H", frame[20:22])[0]
        spa = ".".join(str(x) for x in frame[28:32])
        tpa = ".".join(str(x) for x in frame[38:42])
        extra = f"ARP op={op} {spa}>{tpa}"
    print(f"TAP {direction} eth=0x{eth:04x} {mac(frame[6:12])}>{mac(frame[0:6])} len={len(frame)} {extra}")


class WsPeer:
    def __init__(self, url):
        self.ws = websocket.create_connection(url, timeout=5)
        self.ws.settimeout(0.5)
        self.queue = []

    def send(self, frame):
        tap(frame, "TX>")
        self.ws.send_binary(frame)

    def _pump(self):
        try:
            data = self.ws.recv()
        except websocket.WebSocketTimeoutException:
            return
        except socket.timeout:
            return
        if data is None:
            return
        if isinstance(data, str):
            print(f"TAP RX< text: {data[:80]!r}")
            return
        tap(data, "RX<")
        if len(data) >= 14 and data[12:14] in (b"\x08\x00", b"\x08\x06"):
            self.queue.append(data)

    def wait_for(self, pred, timeout, desc):
        deadline = time.time() + timeout
        while time.time() < deadline:
            # drain queued first (back-to-back frames)
            for i, f in enumerate(self.queue):
                r = pred(f)
                if r is not None:
                    del self.queue[i]
                    return r
            self._pump()
        print(f"TIMEOUT waiting for {desc} (queued={len(self.queue)})")
        return None


def main():
    for attempt in range(50):
        try:
            p = WsPeer(URL)
            break
        except Exception as e:
            time.sleep(0.4)
            if attempt == 49:
                print("FAIL: cannot connect to", URL, e)
                return 1
    print("connected to", URL)

    # NOTE: the Go gateway INTERCEPTS DHCP (never broadcast) and answers
    # ARP for .1 itself, so this peer keys identity off the guest's ARP
    # request (eth src = guest MAC, sender IP = lease .2) instead of
    # chaddr. The guest still needs our ARP reply/SYNACK to proceed when
    # the gateway's own ARP answer hasn't been accepted (tap shows both).
    def guest_arp(f):
        """Return (guest_mac, lease_ip) from an ARP who-has .1 request."""
        if len(f) < 42 or f[12:14] != b"\x08\x06":
            return None
        if struct.unpack(">H", f[20:22])[0] != 1:
            return None
        if f[38:42] != bytes(SRV_IP):
            return None
        return bytes(f[6:12]), bytes(f[28:32])

    r = p.wait_for(guest_arp, 90, "ARP who-has .1 (guest identity)")
    if r is None:
        print("FAIL: no ARP"); return 1
    gmac, lease = r
    print(f"PASS: ARP who-has 192.168.4.1 from {gmac.hex()} lease={'.'.join(str(x) for x in lease)}")
    if gmac not in ARCH_BY_MAC:
        print(f"FAIL: unknown guest MAC {gmac.hex()}")
        return 1
    tag, sport = ARCH_BY_MAC[gmac]
    print(f"PASS: arch={tag} sport={sport:#06x}")
    p.send(arp_reply(gmac, lease)); print("sent ARP reply (.1 is-at gateway MAC)")

    def is_syn(f):
        t = parse_tcp_from_guest(f, sport)
        return t if (t and t["flags"] == 0x02 and t["ack"] == 0 and t["payload"] == b"") else None

    t = p.wait_for(is_syn, 90, "SYN :80")
    if t is None:
        print("FAIL: no SYN"); return 1
    cseq = t["seq"]
    print(f"PASS: SYN seq={cseq:#010x} sport={sport:#06x}")
    p.send(ip_pkt_from_srv(gmac, tcp_seg_from_srv(sport, SSEQ, (cseq + 1) & 0xFFFFFFFF, 0x12)))
    print(f"sent SYN-ACK seq={SSEQ:#010x} ack={(cseq + 1) & 0xFFFFFFFF:#010x}")

    def is_hack(f):
        t = parse_tcp_from_guest(f, sport)
        return t if (t and t["flags"] == 0x10 and t["seq"] == (cseq + 1) & 0xFFFFFFFF
                     and t["ack"] == (SSEQ + 1) & 0xFFFFFFFF and t["payload"] == b"") else None

    if p.wait_for(is_hack, 90, "handshake ACK") is None:
        print("FAIL: no handshake ACK"); return 1
    print("PASS: handshake ACK")

    def is_get(f):
        t = parse_tcp_from_guest(f, sport)
        return t if (t and (t["flags"] & 0x18) == 0x18 and t["seq"] == (cseq + 1) & 0xFFFFFFFF
                     and t["ack"] == (SSEQ + 1) & 0xFFFFFFFF
                     and t["payload"] == b"GET / HTTP/1.0\r\n\r\n") else None

    t = p.wait_for(is_get, 90, "GET /")
    if t is None:
        print("FAIL: no GET"); return 1
    print(f"PASS: GET / ({len(t['payload'])}B)")
    p.send(ip_pkt_from_srv(gmac, tcp_seg_from_srv(sport, (SSEQ + 1) & 0xFFFFFFFF,
                                                   (cseq + 19) & 0xFFFFFFFF, 0x18, HTTP_PAYLOAD)))
    print(f"sent HTTP 200 hello-eth ({len(HTTP_PAYLOAD)}B payload)")

    def is_ack2(f):
        t = parse_tcp_from_guest(f, sport)
        return t if (t and t["flags"] == 0x10 and t["seq"] == (cseq + 19) & 0xFFFFFFFF
                     and t["ack"] == (SSEQ + 67) & 0xFFFFFFFF and t["payload"] == b"") else None

    if p.wait_for(is_ack2, 90, "ACK of HTTP data") is None:
        print("FAIL: no ACK2"); return 1
    print("PASS: ACK of HTTP data")

    def is_fin(f):
        t = parse_tcp_from_guest(f, sport)
        return t if (t and (t["flags"] & 0x11) == 0x11 and t["seq"] == (cseq + 19) & 0xFFFFFFFF
                     and t["ack"] == (SSEQ + 67) & 0xFFFFFFFF) else None

    if p.wait_for(is_fin, 90, "FIN") is None:
        print("FAIL: no FIN"); return 1
    print("PASS: FIN")
    p.send(ip_pkt_from_srv(gmac, tcp_seg_from_srv(sport, (SSEQ + 67) & 0xFFFFFFFF,
                                                   (cseq + 19) & 0xFFFFFFFF, 0x11)))
    print("sent FIN-ACK")

    def is_fack(f):
        t = parse_tcp_from_guest(f, sport)
        return t if (t and t["flags"] == 0x10 and t["seq"] == (cseq + 20) & 0xFFFFFFFF
                     and t["ack"] == (SSEQ + 68) & 0xFFFFFFFF and t["payload"] == b"") else None

    if p.wait_for(is_fack, 90, "final ACK") is None:
        print("FAIL: no final ACK"); return 1
    print("PASS: final ACK")
    print("ALL HTTP CHECKS PASSED (guest should print ETH HTTP-DONE)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
