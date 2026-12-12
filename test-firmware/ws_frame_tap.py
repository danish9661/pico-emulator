#!/usr/bin/env python3
"""Passive gateway-room frame tap for eth-lan debugging.

Joins a unified-gateway room as a silent third client and logs every
Ethernet frame the hub broadcasts (both directions), with the same
one-line summary as the VNetTap engine trace (PICOEMU_VNET_TAP=1).
Use it to name a TCP stall point in the pico2-eth-lan topology:
missing SYN TX, ARP reply never emitted, SYNACK not delivered, ...

Usage:
  GWPORT=5030 python3 test-firmware/ws_frame_tap.py <room> [seconds]
GATEWAY_URL env overrides the ws://127.0.0.1:$GWPORT endpoint.
"""
import os
import struct
import sys
import time

import websocket

ROOM = sys.argv[1] if len(sys.argv) > 1 else "netm33ethlan"
DUR = float(sys.argv[2]) if len(sys.argv) > 2 else 120
GW = os.environ.get(
    "GATEWAY_URL",
    f"ws://127.0.0.1:{os.environ.get('GWPORT', '5030')}/api/network-gateway")
URL = GW + ("&" if "?" in GW else "?") + f"sessionId={ROOM}"


def summarize(f):
    if len(f) < 14:
        return f"runt len={len(f)}"
    eth = struct.unpack(">H", f[12:14])[0]
    mac = lambda b: ":".join(f"{x:02x}" for x in b)
    extra = ""
    if eth == 0x0800 and len(f) >= 34:
        proto = f[23]
        src = ".".join(str(x) for x in f[26:30])
        dst = ".".join(str(x) for x in f[30:34])
        extra = f"IP {src}>{dst} p={proto}"
        if proto == 6 and len(f) >= 54:
            t = f[34:]
            sp, dp = struct.unpack(">HH", t[0:4])
            seq, ack = struct.unpack(">II", t[4:12])
            doff = (t[12] >> 4) * 4
            fl = t[13]
            flags = "".join(c for c, b in
                            [("F", 1), ("S", 2), ("R", 4), ("P", 8), ("A", 16)]
                            if fl & b)
            extra += (f" TCP {sp}>{dp} seq={seq:#x} ack={ack:#x} "
                      f"[{flags}] plen={len(f) - 34 - doff}")
            if len(f) > 34 + doff:
                extra += f" data={f[34 + doff:34 + doff + 24]!r}"
        elif proto == 17 and len(f) >= 42:
            sp, dp = struct.unpack(">HH", f[34:38])
            extra += f" UDP {sp}>{dp}"
    elif eth == 0x0806 and len(f) >= 42:
        op = struct.unpack(">H", f[20:22])[0]
        spa = ".".join(str(x) for x in f[28:32])
        tpa = ".".join(str(x) for x in f[38:42])
        extra = f"ARP op={op} {spa}>{tpa}"
    return f"{mac(f[6:12])}>{mac(f[0:6])} len={len(f)} eth=0x{eth:04x} {extra}"


def main():
    ws = None
    for _ in range(50):
        try:
            ws = websocket.create_connection(URL, timeout=5)
            break
        except Exception:
            time.sleep(0.4)
    if ws is None:
        print("FAIL: cannot connect to", URL)
        return 1
    ws.settimeout(0.5)
    print(f"TAP connected {URL}", flush=True)
    t0 = time.time()
    n = 0
    while time.time() - t0 < DUR:
        try:
            data = ws.recv()
        except Exception:
            continue
        if data is None or isinstance(data, str):
            continue
        n += 1
        print(f"T[{time.time() - t0:7.1f}] {summarize(data)}", flush=True)
    print(f"TAP done frames={n}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
