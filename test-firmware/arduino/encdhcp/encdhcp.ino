#include <ENC28J60lwIP.h>
// pico-enc DHCP prove-out (ENC28J60 module, SPI0 CS17/INT21 — same pins
// as pico-eth so the harness wiring matches).
// FQBN pico (M0+): rp2040:rp2040:wiznet_5500_evb_pico (variant SPI0 pins)
// Prints ETHENC-START, then ETH-BEGIN-OK, then ETH-IP=<addr> once DHCP
// binds (or (IP unset)).
// Emulator run (needs a live peer — Arduino DHCP has no dead-peer marker):
//   ./build/picoemu <encdhcp.uf2> -board pico-enc -net-peer /tmp/encdhcp.sock
//   python3 test-firmware/dhcp_peer_test.py /tmp/encdhcp.sock
// Expect: ALL DHCP CHECKS PASSED + ETH-IP=192.168.4.2 on UART.
ENC28J60lwIP eth(17, SPI, 21);

static unsigned long spin_until(unsigned long ms) {
  // Busy-pump instead of WFI sleep: keeps guest time at wall pace so the
  // async-context lwIP pump + DHCP timers track the wall-ms peer replies.
  unsigned long t0 = millis();
  while (millis() - t0 < ms) { /* spin */ }
  return millis();
}

void setup() {
  Serial.begin(115200);
  spin_until(2000);
  Serial.println("ETHENC-START");
  bool ok = eth.begin();  // DHCP (default)
  Serial.println(ok ? "ETH-BEGIN-OK" : "ETH-BEGIN-FAIL");
}

void loop() {
  static unsigned long last = 0;
  static int phase = 0;
  unsigned long now = millis();
  if (now - last > 2000) {
    last = now;
    phase++;
    Serial.print("ETH-TICK conn=");
    Serial.print(eth.connected() ? 1 : 0);
    Serial.print(" ip=");
    Serial.println(eth.localIP());
    spin_until(1500);
    if (phase >= 10) Serial.println("ETHENCDHCP-DONE");
  }
}
