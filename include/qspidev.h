/*
 * QSPI memory device model behind the RP2350 QMI (and RP2040 SSI
 * direct mode): NOR flash on CS0, PSRAM on CS1.
 *
 * Implements the direct-mode command protocol guests use for device
 * identification and setup (JEDEC ID 0x9F, status registers, SFDP
 * header, quad-enable, reset, read/program/erase for flash, SPI-mode
 * PSRAM read/write), plus the memory-mapped PSRAM XIP window at
 * 0x11000000 (XIP_BASE + 16 MiB flash aperture, per SDK
 * psram_check_address) whose writes are gated by XIP_CTRL.WRITABLE_M1.
 */
#ifndef QSVIDEV_H
#define QSVIDEV_H

#include <stdint.h>

#define QDEV_PSRAM_XIP_BASE 0x11000000u
/* RP2350 M1 windows: cached at 0x11000000, nocache-noalloc alias at
 * 0x15000000 (M1 offset inside the 0x14000000 alias span). frank-sdk
 * probes/tests PSRAM through 0x15000000. */
#define QDEV_PSRAM_XIP_BASE2 0x15000000u
#define QDEV_PSRAM_XIP_MAX  (16u * 1024 * 1024)

void qdev_reset(void);

/* Flash size tracking (JEDEC capacity byte derives from this). */
void qdev_set_flash_size(uint32_t bytes);
uint32_t qdev_flash_size(void);
/* Guest-visible XIP window size: detected flash size (loader sets
 * it from the image extent), minimum 2 MiB. Images larger than
 * 2 MiB (e.g. pico-mac Fruit Jam, 2.19 MiB payload) must execute
 * from the full window, not a fixed 2 MiB aperture. */
uint32_t qdev_flash_window_size(void);
void qdev_detect_flash_size(const uint8_t *flash, uint32_t bufsize);
/* As qdev_detect_flash_size, with the RP2350 floor selected by the
 * caller instead of membus_rp2350_mode. Native main.c sizes the flash
 * right after loading the firmware, before the M33 overlay sets
 * membus_rp2350_mode (and before auto-detect in the old order), so the
 * mode-global floor picked the RP2040 2 MiB floor for RP2350 firmware:
 * JEDEC capacity 21 made PicoMite persist FlashSize=2 MiB, below its
 * TOP_OF_SYSTEM_FLASH (0x241000), and its littlefs block_count wrapped
 * (format NOSPC). Callers that know the arch must pass it explicitly. */
void qdev_detect_flash_size_ex(const uint8_t *flash, uint32_t bufsize, int rp2350);

/* PSRAM backing store (0 = disabled). */
int qdev_psram_configure(uint32_t size_bytes);
uint32_t qdev_psram_size(void);
uint8_t *qdev_psram_data(void);
int qdev_psram_contains(uint32_t addr); /* addr in XIP window + enabled */

/* XIP_CTRL.WRITABLE_M1 gate for PSRAM XIP writes. */
void qdev_set_writable_m1(int on);
int qdev_writable_m1(void);

/* Direct-mode byte clocking (cs: 0=flash, 1=psram). */
void qdev_direct_reset(int cs);
void qdev_direct_write(int cs, uint8_t byte);
uint8_t qdev_direct_read(int cs);

/* QSPI pad levels for POWMAN PWRUP sources 48..53 (SDK powman.h
 * PWRUP0: 48 qspi_ss, 49 qspi_sd0, 50 qspi_sd1, 51 qspi_sd2,
 * 52 qspi_sd3, 53 qspi_sclk). Idle levels follow the SIO HI_IN
 * readback defaults (gpio.c/membus.c 0x3E: SS + SD0-3 high, SCLK
 * low). Levels are last-driven: SS (pin 48, the single qspi_ss
 * source) is low while either CS is asserted (direct-mode EN=1
 * frame or qdev_xip_access), SCLK toggles per byte clocked and
 * returns to idle low, SD0/SD1 carry the last TX/RX byte LSB in
 * 1-bit SPI mode (SD0-3 the low nibble when quad). Per-pad
 * transition-into-level flags (edge_latched) record pulses that
 * complete between POWMAN ticks; clear consumes a flag. */
#define QDEV_QSPI_PAD_SS   48u
#define QDEV_QSPI_PAD_SD0  49u
#define QDEV_QSPI_PAD_SD1  50u
#define QDEV_QSPI_PAD_SD2  51u
#define QDEV_QSPI_PAD_SD3  52u
#define QDEV_QSPI_PAD_SCLK 53u
uint8_t qdev_qspi_pad_level(uint32_t pin); /* pin 48..53, else 0 */
uint8_t qdev_qspi_pad_edge_latched(uint32_t pin, uint8_t rising);
void qdev_qspi_pad_edge_clear(uint32_t pin, uint8_t rising);
/* One memory-mapped XIP access pulse on cs (SS assert, SCLK
 * toggles, SS release) for membus XIP paths to note. */
void qdev_xip_access(int cs);

/* RP2350 XIP_CTRL window (0x400C8000) shared storage. */
uint32_t qdev_xip_ctrl_read32(uint32_t offset);
void qdev_xip_ctrl_write32(uint32_t offset, uint32_t val);

/* QMI register window model (shared by ARM membus and RV periph). */
uint32_t qdev_qmi_read32(uint32_t offset);
void qdev_qmi_write32(uint32_t offset, uint32_t val);

/* PL022-attached PSRAM (RP2040 boards wiring PSRAM chips to a PL022
 * SPI bus with GPIO chip-selects, e.g. pico-linux: SPI1, CS GP21/GP22,
 * 2x8MiB). Shares the qdev_psram backing store with the QMI/XIP path.
 * Env: PICOEMU_PSRAM_SPI (bus, default 1), PICOEMU_PSRAM_CS1/CS2
 * (pins, default 21/22, -1 disables chip 2), PICOEMU_PSRAM_CHIPSIZE_MB
 * (default 8). Attach/detach follow qdev_psram_configure(). */
void psram_spi_gpio_hook(uint32_t eff_pins);
void qdev_psram_spi_reattach(void); /* after spi_init() slot clears */
void qdev_psram_spi_reattach_if_empty(void); /* after sdd_init() detach */

#endif /* QSVIDEV_H */
