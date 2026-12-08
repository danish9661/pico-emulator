#!/usr/bin/env bash
# sweep_all.sh — native firmware sweep: every demo UF2 must print its marker.
# Usage: ./test-firmware/sweep_all.sh [build-dir]  (defaults to ./build)
# Interactive demos (uart_echo/name_prompt) get piped stdin.
set -u
BUILD="${1:-build}"
BIN="$BUILD/picoemu"
WEB="$(dirname "$0")/../web"
pass=0; fail=0; failed=""
run() { # file marker steps [stdin-text]
  local f="$1" marker="$2" steps="$3" input="${4:-}"
  local out
  if [ -n "$input" ]; then
    out=$(printf '%b' "$input" | timeout 120 "$BIN" "$WEB/$f" -clock 125 -stdin -timeout 110 -max-steps "$steps" 2>&1 | tr -d '\0')
  else
    out=$(timeout 120 "$BIN" "$WEB/$f" -clock 125 -timeout 110 -max-steps "$steps" 2>&1 | tr -d '\0')
  fi
  if echo "$out" | grep -qF "$marker"; then pass=$((pass+1)); # echo "PASS $f"
  else fail=$((fail+1)); failed="$failed $f"; echo "FAIL $f (want: $marker)"; fi
}
run_wifi() { # file marker steps — CYW43 model enabled (M33/RV32 WiFi tests)
  local f="$1" marker="$2" steps="$3"
  local out
  out=$(timeout 120 "$BIN" "$WEB/$f" -clock 125 -wifi -timeout 110 -max-steps "$steps" 2>&1 | tr -d '\0')
  if echo "$out" | grep -qF "$marker"; then pass=$((pass+1)); # echo "PASS $f"
  else fail=$((fail+1)); failed="$failed $f"; echo "FAIL $f (want: $marker)"; fi
}
run_eth() { # file marker steps board arch — pico-eth DHCP guest (needs -net-peer; no gateway here, marker is pre-DORA)
  local f="$1" marker="$2" steps="$3" board="$4" arch="$5"
  local out sock
  sock=$(mktemp -u /tmp/eth_sweep_XXXXXX.sock)
  rm -f "$sock"
  if [ "$arch" = "none" ]; then
    out=$(timeout 120 "$BIN" "$WEB/$f" -board "$board" -net-peer "$sock" -clock 125 -timeout 110 -max-steps "$steps" 2>&1 | tr -d '\0')
  else
    out=$(timeout 120 "$BIN" "$WEB/$f" -board "$board" -arch "$arch" -net-peer "$sock" -clock 125 -timeout 110 -max-steps "$steps" 2>&1 | tr -d '\0')
  fi
  rm -f "$sock"
  if echo "$out" | grep -qF "$marker"; then pass=$((pass+1)); # echo "PASS $f"
  else fail=$((fail+1)); failed="$failed $f"; echo "FAIL $f (want: $marker)"; fi
}
run_ble() { # file marker steps — ARM BLE guest (needs -wifi for the CYW43 gSPI model; local bring-up, no peer)
  local f="$1" marker="$2" steps="$3"
  local out
  out=$(timeout 120 "$BIN" "$WEB/$f" -clock 125 -wifi -timeout 110 -max-steps "$steps" 2>&1 | tr -d '\0')
  if echo "$out" | grep -qF "$marker"; then pass=$((pass+1)); # echo "PASS $f"
  else fail=$((fail+1)); failed="$failed $f"; echo "FAIL $f (want: $marker)"; fi
}
# RP2040 (M0+)
run hello_world.uf2 "Hello" 2000000
run gpio_test.uf2 "LED ON" 2000000
run timer_test.uf2 "Timer Test Complete!" 5000000
run interrupt_test.uf2 "Interrupt Test Complete!" 5000000
run spi_test.uf2 "SPI Test Complete!" 2000000
run i2c_test.uf2 "I2C Test Comple" 2000000
run pwm_test.uf2 "PWM Test Complete" 2000000
run adc_test.uf2 "ADC Test Comple" 2000000
run dma_test.uf2 "DMA Test Compl" 2000000
run pio_test.uf2 "PIO Test Complete!" 2000000
run usb_test.uf2 "USB Test Complete!" 2000000
run clocks_test.uf2 "Clocks Test Complete!" 2000000
run psm_test.uf2 "PSM Test Complete!" 2000000
run fp_test.uf2 "FP Test Complete!" 5000000
run ws2812_test.uf2 "WS2812 Test Complete!" 5000000
run rtc_test.uf2 "RTC Test Complete!" 2000000
run uart_echo.uf2 "UART Echo Test Complete!" 5000000 'hello\n'
run name_prompt.uf2 "Hello, Ada!" 5000000 'Ada\n'
# RP2350 M33
run hello_world_pico2.uf2 "Hello" 2000000
run gpio_test_pico2.uf2 "LED ON" 2000000
run timer_test_pico2.uf2 "Timer Test Complete!" 5000000
run spi_test_pico2.uf2 "SPI Test Complete!" 5000000
run clocks_test_pico2.uf2 "Clocks Test Complete!" 5000000
run psm_test_pico2.uf2 "PSM Test Complete!" 5000000
run fp_test_pico2.uf2 "FP Test Complete!" 10000000
run ws2812_test_pico2.uf2 "WS2812 Test Complete!" 10000000
run rtc_test_pico2.uf2 "RTC Test Complete!" 5000000
run uart_echo_pico2.uf2 "UART Echo Test Complete!" 5000000 'hello\n'
run interrupt_test_pico2.uf2 "Timer Interrupt Test Complete!" 5000000
run name_prompt_pico2.uf2 "Hello, Ada!" 5000000 'Ada\n'
# RP2350 RV32
run hello_rv32.uf2 "Hello from Pico-emu RV32" 2000000
run rv32_tick.uf2 "RV32_TICK 2" 2000000
run gpio_rv32.uf2 "GPIO Test Complete!" 2000000
run timer_rv32.uf2 "Timer Test Complete!" 5000000
run interrupt_rv32.uf2 "Timer Interrupt Test Complete!" 60000000
run dualcore_rv32.uf2 "Dual-Core Test Complete!" 30000000
run spi_rv32.uf2 "SPI Test Complete!" 2000000
run i2c_rv32.uf2 "I2C Test Comple" 2000000
run pwm_rv32.uf2 "PWM Test Complete" 2000000
run adc_rv32.uf2 "ADC Test Comple" 2000000
run dma_rv32.uf2 "DMA Test Compl" 2000000
run pio_rv32.uf2 "PIO Test Complete!" 2000000
run usb_rv32.uf2 "USB Test Complete!" 2000000
run clocks_rv32.uf2 "Clocks Test Complete!" 2000000
run psm_rv32.uf2 "PSM Test Complete!" 2000000
run ws2812_rv32.uf2 "WS2812 Test Complete!" 10000000
run rtc_rv32.uf2 "RTC Test Complete!" 5000000
run uart_echo_rv32.uf2 "UART Echo Test Complete!" 10000000 'hello\n'
run name_prompt_rv32.uf2 "Hello, Ada!" 10000000 'Ada\n'
run_wifi wifi_rv32.uf2 "CYW43 TEST PATTERN OK" 5000000
run_wifi wifi_webserver_rv32.uf2 "RV32 WEBSERVER LISTEN" 8000000
run_wifi wifi_join_rv32.uf2 "RV32 JOIN DONE" 1200000000
run_wifi wifi_ping6_rv32.uf2 "RV32 PING6 LISTEN" 8000000
run_wifi wifi_ble_adv_rv32.uf2 "RV32 BLE LISTEN" 500000000
run_wifi wifi_ble_gatt_rv32.uf2 "RV32 BLE GATT-DONE" 2000000000
# pico-eth DHCP guests (M0+/M33/RV32): full DORA is covered by
# test-firmware/dhcp_peer_test.py (needs a live peer); the sweep asserts
# the pre-DORA markers (START + MACRAW-OK) with a dead-end -net-peer socket.
run_eth eth_dhcp.uf2 "ETH MACRAW-OK" 3000000 pico-eth none
run_eth eth_dhcp_pico2.uf2 "ETH MACRAW-OK" 3000000 pico-eth2 none
run_eth eth_dhcp_rv32.uf2 "ETH MACRAW-OK" 3000000 pico-eth rv32
# pico-w6300 DHCP guests (M0+/M33/RV32): same pre-DORA markers over the
# W6300 board (QSPI-single, CIDR2 + unlock + Sn_MR=0x07/MACRAW-OPEN).
run_eth eth_dhcp6300.uf2 "ETH MACRAW-OK" 3000000 pico-w6300 none
run_eth eth_dhcp6300_pico2.uf2 "ETH MACRAW-OK" 3000000 pico-w6300-2 none
run_eth eth_dhcp6300_rv32.uf2 "ETH MACRAW-OK" 3000000 pico-w6300 rv32
# Arduino W6300 DHCP guests (M0+/M33, real ioLibrary driver over the
# PIO-QSPI bridge): sweep asserts the offline bring-up markers
# (ETHDHCP-START + version 0x61 + MAC RAW mode + ETH-BEGIN-OK) with a
# dead-end -net-peer socket. Full DORA needs the live peer
# (test-firmware/dhcp_peer_test.py): peer ALL DHCP CHECKS PASSED +
# guest ETH-TICK conn=1 ip=192.168.4.2.
run_eth ethdhcp6300_arduino.uf2 "ETH-BEGIN-OK" 150000000 pico-w6300 none
run_eth ethdhcp6300_arduino_pico2.uf2 "ETH-BEGIN-OK" 150000000 pico-w6300-2 none
# pico-enc (ENC28J60 module) Arduino DHCP guest: ETH-BEGIN-OK is the
# offline marker; full DORA via dhcp_peer_test.py gives conn=1 ip=.2.
run_eth ethdhcp_enc.uf2 "ETH-BEGIN-OK" 150000000 pico-enc none
run_eth ethdhcp_enc_pico2.uf2 "ETH-BEGIN-OK" 150000000 pico-enc none
# pico-eth HTTP guests (M0+/M33/RV32): full DORA+HTTP is covered by
# test-firmware/http_peer_test.py (needs a live peer); the sweep asserts
# the pre-DORA markers the same way.
run_eth eth_http.uf2 "ETH MACRAW-OK" 3000000 pico-eth none
run_eth eth_http_pico2.uf2 "ETH MACRAW-OK" 3000000 pico-eth2 none
run_eth eth_http_rv32.uf2 "ETH MACRAW-OK" 3000000 pico-eth rv32
# pico-w6300 HTTP guests (M0+/M33/RV32): full DORA+HTTP covered by
# http_peer_test.py with eth_http6300_common arch table; sweep asserts
# the pre-DORA markers the same way.
run_eth eth_http6300.uf2 "ETH MACRAW-OK" 3000000 pico-w6300 none
run_eth eth_http6300_pico2.uf2 "ETH MACRAW-OK" 3000000 pico-w6300-2 none
run_eth eth_http6300_rv32.uf2 "ETH MACRAW-OK" 3000000 pico-w6300 rv32
# ARM BLE guests (M0+/M33): BT bring-up + ADV + scan over the CYW43 BT bus
# (needs -wifi for the gSPI model; LISTEN is local, SCAN-OK needs a peer).
run_ble ble_adv.uf2 "ARM BLE LISTEN" 500000000
run_ble ble_adv_pico2.uf2 "ARM BLE LISTEN" 500000000
echo "== sweep: $pass passed, $fail failed =="
[ -n "$failed" ] && echo "failed:$failed"
exit $fail
