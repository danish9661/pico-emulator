// SdFat DMA bulk-mount diagnostic (Pico-emu): mount volume + read file
// byte count via the SdFat library (DMA-paced SPI bulk path).
#include <SdFat.h>
#include <SPI.h>

SdFs sd;
FsFile file;

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("SDFATDIAG-START");
  // SdFat's Arduino driver clocks SPI0 here (CS=GP10 below); attach the
  // card image with picoemu -sdcard <img> -sdcard-spi 0.
  if (!sd.begin(SdSpiConfig(10, SHARED_SPI, SD_SCK_MHZ(4)))) {
    Serial.print("SDFATDIAG-MOUNT-FAIL err=");
    Serial.print(sd.sdErrorCode());
    Serial.print(" data=");
    Serial.println(sd.sdErrorData());
    return;
  }
  Serial.println("SDFATDIAG-MOUNT-OK");
  if (!file.open("HELLO.TXT", O_RDONLY)) {
    Serial.println("SDFATDIAG-OPEN-FAIL");
    return;
  }
  uint32_t total = 0;
  uint8_t buf[64];
  int n;
  while ((n = file.read(buf, sizeof(buf))) > 0) total += n;
  file.close();
  Serial.print("SDFATDIAG-READ=");
  Serial.println(total);
  Serial.println("SDFATDIAG-DONE");
}

void loop() { delay(1000); }
