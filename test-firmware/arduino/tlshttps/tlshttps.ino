// HTTPS (TLS) client proof through the unified gateway: joins
// Pico-emuNet (WPA2), opens a BearSSL TLS connection to a host TLS
// server (default: the gateway host's LAN IP, port 8443), sends an
// HTTP request inside TLS and prints the response. Certificate
// validation is skipped (setInsecure) — this proves end-to-end TLS
// transport (guest lwIP + mbedTLS-equivalent BearSSL over gateway
// NAT), not PKI validation; setCACert() is the production form.
//
// Build (must be the Pico W board, not plain Pico — verified):
//   arduino-cli compile --fqbn rp2040:rp2040:rpipicow test-firmware/arduino/tlshttps
//
// Emulator run:
//   (cd openhw-unified-gateway && GATEWAY_PORT=5030 ./openhw-gw &)
//   python3 web/gateway_bridge.py --sock /tmp/tls.sock --room tlstest &
//   python3 test-firmware/tls_server.py 8443 &
//   ./build/picoemu tlshttps.ino.uf2 -wifi -nodhcp -net -net-peer /tmp/tls.sock
// Expect: TLS-IP=192.168.4.2, TLS-CONNECTED, TLS-DATA:HTTPS, TLS-DONE.
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <pico/cyw43_arch.h>

#ifndef TLS_HOST_IP
#define TLS_HOST_IP "10.67.194.228"
#endif
#ifndef TLS_HOST_PORT
#define TLS_HOST_PORT 8443
#endif

static void spin_ms(unsigned long ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) { /* spin: keeps lwIP timers at wall pace */ }
}

void setup() {
  Serial.begin(115200);
  spin_ms(1500);
  Serial.println("TLS-START");
  WiFi.begin("Pico-emuNet", "testpassword");
  for (int i = 0; i < 20 && WiFi.status() != WL_CONNECTED; i++) {
    delay(500);
    cyw43_arch_poll();
  }
  Serial.print("TLS-IP=");
  Serial.println(WiFi.localIP());
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("TLS-WIFI-FAIL");
    return;
  }

  BearSSL::WiFiClientSecure client;
  client.setInsecure();
  Serial.print("TLS-CONNECTING ");
  Serial.print(TLS_HOST_IP);
  Serial.print(":");
  Serial.println(TLS_HOST_PORT);
  if (!client.connect(TLS_HOST_IP, TLS_HOST_PORT)) {
    Serial.println("TLS-CONNECT-FAIL");
    return;
  }
  Serial.println("TLS-CONNECTED");
  client.println("GET / HTTP/1.0");
  client.println("Host: localhost");
  client.println("Connection: close");
  client.println("");

  String data;
  unsigned long t0 = millis();
  while ((millis() - t0) < 10000) {
    while (client.available()) {
      char c = (char)client.read();
      if (c >= 32 && c < 127) data += c;
    }
    if (data.indexOf("HTTPS") >= 0) break;
    delay(50);
  }
  Serial.print("TLS-DATA:");
  Serial.println(data);
  client.stop();
  Serial.println(data.indexOf("HTTPS") >= 0 ? "TLS-DONE" : "TLS-NODATA");
}

void loop() { delay(10000); }
