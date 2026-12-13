#!/usr/bin/env python3
"""CircuitPython REPL regression test for Pico-emu (native binary).

Boots a real CircuitPython UF2 (Raspberry Pi Pico / Pico 2) under
./build/picoemu, walks its USB-CDC REPL through prompt sync, and checks
that expressions evaluate:

    >>> 1+1            ->  2
    >>> print(...)     ->  marker

Usage:
    python3 test-firmware/scripts/circuitpy_repl_test.py [UF2_PATH]

UF2 resolution: argv[1], else $CIRCUITPYTHON_UF2, else the well-known
download cache /tmp/opencode/circuitpy/adafruit-circuitpython-*
(raspberry_pi_pico preferred, then raspberry_pi_pico2). If no UF2 is
present locally the test prints SKIP and exits 0 (the multi-MB UF2 is
deliberately not committed to the repo). Download e.g.:

    curl -fLO https://adafruit-circuit-python.s3.amazonaws.com/bin/raspberry_pi_pico/en_US/adafruit-circuitpython-raspberry_pi_pico-en_US-9.2.9.uf2

Binary resolution: $PICOEMU_BIN, else ./build/picoemu, else ./picoemu
(relative to the repo root, i.e. two levels up from this script).
Overall wall-clock budget: $CIRCUITPY_TIMEOUT seconds (default 60).

Exit codes: 0 = PASS or SKIP, 1 = FAIL.
"""
import glob
import os
import select
import subprocess
import sys
import time

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))


def find_uf2():
    if len(sys.argv) > 1:
        return sys.argv[1]
    env = os.environ.get("CIRCUITPYTHON_UF2", "")
    if env:
        return env
    pats = [
        "/tmp/opencode/circuitpy/adafruit-circuitpython-raspberry_pi_pico-en_US-*.uf2",
        "/tmp/opencode/circuitpy/adafruit-circuitpython-raspberry_pi_pico2-en_US-*.uf2",
    ]
    for pat in pats:
        hits = sorted(glob.glob(pat))
        if hits:
            return hits[-1]
    return None


def find_binary():
    env = os.environ.get("PICOEMU_BIN", "")
    if env:
        return env
    for cand in (os.path.join(REPO, "build/picoemu"), os.path.join(REPO, "picoemu")):
        if os.path.isfile(cand) and os.access(cand, os.X_OK):
            return cand
    return None


def main():
    uf2 = find_uf2()
    if not uf2 or not os.path.isfile(uf2):
        print("SKIP circuitpy_repl_test: no CircuitPython UF2 found "
              "(set CIRCUITPYTHON_UF2 or place one in /tmp/opencode/circuitpy/)")
        return 0
    binary = find_binary()
    if not binary:
        print("SKIP circuitpy_repl_test: picoemu binary not found "
              "(build with: cmake --build build -j --target picoemu)")
        return 0

    budget = float(os.environ.get("CIRCUITPY_TIMEOUT", "60"))
    deadline = time.time() + budget
    marker = "circuitpy-harness-ok"
    cmd = [binary, uf2, "-stdin", "-timeout", "0", "-max-steps", "0"]
    print("RUN", " ".join(cmd), flush=True)
    import tempfile
    err_fh = tempfile.TemporaryFile()  # loader chatter must not fill a pipe
    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE,
                            stdout=subprocess.PIPE, stderr=err_fh)
    out = b""
    stage = 0  # 0=await autoreload, 1=await banner, 2=await 1+1 answer, 3=await marker
    stage_deadline = time.time() + budget
    ok = False
    try:
        while time.time() < deadline:
            r, _, _ = select.select([proc.stdout], [], [], 0.3)
            if r:
                chunk = os.read(proc.stdout.fileno(), 65536)
                if chunk:
                    out += chunk
                    sys.stdout.buffer.write(chunk)
                    sys.stdout.buffer.flush()
            if stage == 0 and b"Press any key to enter the REPL" in out:
                proc.stdin.write(b"\r")  # any key enters the REPL
                proc.stdin.flush()
                stage, stage_deadline = 1, time.time() + 20
                out = b""
            elif stage == 1 and b"Adafruit CircuitPython" in out:
                # CP flushes the prompt together with the first echo, so
                # send the expression as soon as the banner is complete.
                proc.stdin.write(b"1+1\r")
                proc.stdin.flush()
                stage, stage_deadline = 2, time.time() + 20
                out = b""
            elif stage == 2 and b"\r\n2\r\n" in out:
                # NOTE: CP does not flush the trailing ">>> " prompt until
                # the next line is sent (prompt+echo arrive combined), so
                # the answer line alone is the sync point here.
                proc.stdin.write(f"print('{marker}')\r".encode())
                proc.stdin.flush()
                stage, stage_deadline = 3, time.time() + 20
                out = b""
            elif stage == 3 and f"\r\n{marker}\r\n".encode() in out:
                ok = True
                break
            if stage > 0 and time.time() > stage_deadline:
                break
            if proc.poll() is not None:
                # Drain whatever is left, then judge by what we saw.
                try:
                    while True:
                        chunk = os.read(proc.stdout.fileno(), 65536)
                        if not chunk:
                            break
                        out += chunk
                except OSError:
                    pass
                break
    finally:
        try:
            proc.stdin.close()
        except Exception:
            pass
        try:
            proc.kill()
        except Exception:
            pass
    if ok:
        print(f"\nPASS circuitpy_repl_test ({os.path.basename(uf2)}): "
              "banner, 1+1 -> 2, print(marker) all over USB CDC REPL")
        return 0
    print(f"\nFAIL circuitpy_repl_test: stopped at stage {stage}, "
          f"tail={out[-200:]!r}")
    return 1


if __name__ == "__main__":
    sys.exit(main())
