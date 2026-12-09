#!/usr/bin/env python3
"""One-shot TLS test server for the tlshttps guest proof.

Serves a fixed HTTP response inside TLS on 127.0.0.1:PORT (any local
address works — bind 0.0.0.0 so the guest reaches it via the gateway
host IP). Generates a self-signed cert on the fly with openssl if
/tmp/tls-test-cert.pem is missing.

Usage: python3 tls_server.py [port]
Prints SERVER-GOT:<request line> and SERVER-SENT.
"""
import os
import socket
import ssl
import subprocess
import sys

PORT = int(sys.argv[1]) if len(sys.argv) > 1 else 8443
CERT = "/tmp/tls-test-cert.pem"
KEY = "/tmp/tls-test-key.pem"

if not (os.path.exists(CERT) and os.path.exists(KEY)):
    subprocess.run(
        ["openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes",
         "-keyout", KEY, "-out", CERT, "-days", "2",
         "-subj", "/CN=localhost"],
        check=True, capture_output=True)

ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
ctx.load_cert_chain(CERT, KEY)

srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
srv.bind(("0.0.0.0", PORT))
srv.listen(1)
srv.settimeout(120)
print(f"SERVER-LISTEN {PORT}", flush=True)

conn, addr = srv.accept()
try:
    tls = ctx.wrap_socket(conn, server_side=True)
    req = tls.recv(4096).decode("latin1")
    first = req.splitlines()[0] if req else ""
    print(f"SERVER-GOT:{first}", flush=True)
    tls.sendall(b"HTTP/1.0 200 OK\r\nContent-Length: 5\r\n"
                b"Content-Type: text/plain\r\n\r\nHTTPS")
    print("SERVER-SENT", flush=True)
    tls.close()
except Exception as e:  # noqa: BLE001 - test harness
    print(f"SERVER-ERROR: {e}", flush=True)
finally:
    srv.close()
