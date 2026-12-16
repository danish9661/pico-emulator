/*
 * SD Card SPI-Mode Emulation
 *
 * Implements the SD card SPI protocol state machine. Each SPI byte
 * exchange (MOSI/MISO) is processed through a command parser and
 * response generator.
 *
 * SPI protocol summary:
 *   - Commands are 6 bytes: 0x40|cmd, arg[3:0], CRC
 *   - R1 response: 1 byte status (bit 0 = idle)
 *   - Read: R1 + wait bytes (0xFF) + data token (0xFE) + data + CRC16
 *   - Write: host sends data token (0xFE) + data + CRC16, card responds
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "sdcard.h"

/* SD command numbers */
#define CMD0    0   /* GO_IDLE_STATE */
#define CMD8    8   /* SEND_IF_COND */
#define CMD9    9   /* SEND_CSD */
#define CMD10   10  /* SEND_CID */
#define CMD12   12  /* STOP_TRANSMISSION */
#define CMD13   13  /* SEND_STATUS */
#define CMD16   16  /* SET_BLOCKLEN */
#define CMD17   17  /* READ_SINGLE_BLOCK */
#define CMD18   18  /* READ_MULTIPLE_BLOCK */
#define CMD24   24  /* WRITE_BLOCK */
#define CMD25   25  /* WRITE_MULTIPLE_BLOCK */
#define CMD55   55  /* APP_CMD */
#define CMD58   58  /* READ_OCR */
#define ACMD41  41  /* SD_SEND_OP_COND */

/* R1 response bits */
#define R1_IDLE         0x01
#define R1_ERASE_RESET  0x02
#define R1_ILLEGAL_CMD  0x04
#define R1_CRC_ERR      0x08
#define R1_ERASE_ERR    0x10
#define R1_ADDR_ERR     0x20
#define R1_PARAM_ERR    0x40

/* Data tokens */
#define DATA_TOKEN_SINGLE   0xFE
#define DATA_TOKEN_MULTI    0xFC
#define DATA_TOKEN_STOP     0xFD

/* Data response tokens */
#define DATA_RESP_ACCEPTED  0x05
#define DATA_RESP_CRC_ERR   0x0B
#define DATA_RESP_WRITE_ERR 0x0D

/* ========================================================================
 * CSD/CID register builders
 * ======================================================================== */

/* Build CSD v2.0 (SDHC) register - 16 bytes */
static void build_csd_v2(uint8_t *csd, size_t card_size) {
    memset(csd, 0, 16);
    /* L23: clamp for tiny cards instead of underflowing */
    uint32_t c_size = (card_size < 512 * 1024) ? 0 : (uint32_t)(card_size / (512 * 1024)) - 1;

    csd[0]  = 0x40;            /* CSD_STRUCTURE = 1 (v2.0) */
    csd[1]  = 0x0E;            /* TAAC */
    csd[2]  = 0x00;            /* NSAC */
    csd[3]  = 0x5A;            /* TRAN_SPEED = 25 MHz */
    csd[4]  = 0x5B;            /* CCC high */
    csd[5]  = 0x59;            /* CCC low + READ_BL_LEN = 9 (512) */
    csd[6]  = 0x00;
    csd[7]  = (uint8_t)((c_size >> 16) & 0x3F);
    csd[8]  = (uint8_t)((c_size >> 8) & 0xFF);
    csd[9]  = (uint8_t)(c_size & 0xFF);
    csd[10] = 0x7F;            /* ERASE_BLK_EN=1, SECTOR_SIZE */
    csd[11] = 0x80;            /* SECTOR_SIZE + WP_GRP_SIZE */
    csd[12] = 0x0A;            /* R2W_FACTOR = 2 */
    csd[13] = 0x40;            /* WRITE_BL_LEN = 9 */
    csd[14] = 0x00;
    csd[15] = 0x01;            /* CRC placeholder */
}

/* Build CID register - 16 bytes */
static void build_cid(uint8_t *cid) {
    memset(cid, 0, 16);
    cid[0]  = 0x02;            /* MID: Pico-emu */
    cid[1]  = 'B';             /* OID */
    cid[2]  = 'R';
    cid[3]  = 'B';             /* PNM: "BRMSD" */
    cid[4]  = 'R';
    cid[5]  = 'M';
    cid[6]  = 'S';
    cid[7]  = 'D';
    cid[8]  = 0x10;            /* PRV: 1.0 */
    cid[9]  = 0x00;            /* PSN */
    cid[10] = 0x00;
    cid[11] = 0x00;
    cid[12] = 0x01;
    cid[13] = 0x01;            /* MDT: Jan 2025 */
    cid[14] = 0x99;
    cid[15] = 0x01;            /* CRC placeholder */
}

/* ========================================================================
 * Initialization / Cleanup
 * ======================================================================== */

int sdcard_init(sdcard_t *sd, const char *path, size_t size) {
    memset(sd, 0, sizeof(*sd));
    sd->state = SD_STATE_IDLE;
    sd->sdhc = 1;  /* Always SDHC mode for clean block addressing */

    strncpy(sd->path, path, sizeof(sd->path) - 1);
    sd->size = size;

    /* Allocate backing storage */
    sd->data = calloc(1, size);
    if (!sd->data) {
        fprintf(stderr, "[SDCard] Failed to allocate %zu bytes\n", size);
        return -1;
    }

    /* Try to load existing image */
    FILE *f = fopen(path, "rb");
    if (f) {
        size_t n = fread(sd->data, 1, size, f);
        fclose(f);
        fprintf(stderr, "[SDCard] Loaded %zu bytes from %s\n", n, path);
    } else {
        /* Initialize as blank (all 0x00) */
        fprintf(stderr, "[SDCard] Created new %zu MB card: %s\n",
                size / (1024 * 1024), path);
    }

    return 0;
}

void sdcard_cleanup(sdcard_t *sd) {
    sdcard_flush(sd);
    if (sd->data) {
        free(sd->data);
        sd->data = NULL;
    }
}

void sdcard_flush(sdcard_t *sd) {
    if (!sd->dirty || !sd->data) return;

    /* M20: write to temp + atomic rename so a crash can't truncate the image */
    char tmp[1024];
    snprintf(tmp, sizeof(tmp), "%s.tmp", sd->path);
    FILE *f = fopen(tmp, "wb");
    if (f) {
        fwrite(sd->data, 1, sd->size, f);
        fclose(f);
        rename(tmp, sd->path);
        sd->dirty = 0;
        fprintf(stderr, "[SDCard] Flushed to %s\n", sd->path);
    }
}

/* ========================================================================
 * Command response helpers
 * ======================================================================== */

static void queue_r1(sdcard_t *sd, uint8_t status) {
    /* One 0xFF fill byte before R1: real cards delay the response by
     * 1-8 bytes; hosts (SdFat cardCommand) discard exactly one fill
     * byte after the CRC, so queueing R1 immediately makes the host
     * discard the R1 itself and retry forever (raw-protocol readers
     * that read-until-non-FF were unaffected, masking this). */
    sd->resp[0] = 0xFF;
    sd->resp[1] = status;
    sd->resp_len = 2;
    sd->resp_pos = 0;
}

static void queue_r3_r7(sdcard_t *sd, uint8_t r1, uint32_t data) {
    /* Leading 0xFF fill byte (see queue_r1). */
    sd->resp[0] = 0xFF;
    sd->resp[1] = r1;
    sd->resp[2] = (uint8_t)(data >> 24);
    sd->resp[3] = (uint8_t)(data >> 16);
    sd->resp[4] = (uint8_t)(data >> 8);
    sd->resp[5] = (uint8_t)(data);
    sd->resp_len = 6;
    sd->resp_pos = 0;
}

static uint16_t sd_crc16(const uint8_t *data, int len) {
    uint16_t crc = 0;
    for (int i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; b++)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

static void queue_data_block(sdcard_t *sd, const uint8_t *data, int len) {
    int pos = sd->resp_len;
    /* Data token */
    sd->resp[pos++] = 0xFE;
    memcpy(&sd->resp[pos], data, len);
    pos += len;
    /* CRC16: always the real CCITT over the data. Real cards append
     * it whether or not the host sent CMD59; CMD59 only governs CRC
     * checking/generation expectations on the host side. Gating on
     * crc_on (set only by CMD59) sent 0x0000 to frank-sdk's driver,
     * which verifies CRC16 on every read block but never issues
     * CMD59 — every CMD17/18 read then failed its CRC check and
     * FatFs mount saw NOT_READY (frank-c64 OL "mount FAILED (1)").
     * Hosts that ignore CRCs clock these two bytes and discard them,
     * so always-real CRC is safe for them too. */
    uint16_t crc = sd_crc16(data, len);
    sd->resp[pos++] = (uint8_t)(crc >> 8);
    sd->resp[pos++] = (uint8_t)(crc & 0xFF);
    sd->resp_len = pos;
}

/* ========================================================================
 * Command processing
 * ======================================================================== */

static uint32_t cmd_arg(sdcard_t *sd) {    return ((uint32_t)sd->cmd_buf[1] << 24) |
           ((uint32_t)sd->cmd_buf[2] << 16) |
           ((uint32_t)sd->cmd_buf[3] << 8)  |
           ((uint32_t)sd->cmd_buf[4]);
}

/* M18: overflow-safe block address. On overflow saturates to sd->size so
 * the caller's `addr + SD_BLOCK_SIZE > sd->size` check rejects it. */
static uint32_t sd_block_addr(sdcard_t *sd, uint32_t arg) {
    if (sd->sdhc) {
        if (arg > 0xFFFFFFFFu / SD_BLOCK_SIZE) return (uint32_t)sd->size;
        return arg * SD_BLOCK_SIZE;
    }
    return arg;
}

static int sd_trace_on(void) { static int v=-1; if(v<0) v=getenv("PICOEMU_SD_TRACE")?1:0; return v; }
static void process_command(sdcard_t *sd) {
    uint8_t cmd = sd->cmd_buf[0] & 0x3F;
    uint32_t arg = cmd_arg(sd);
    if (sd_trace_on()) fprintf(stderr, "[SD-CMD] cmd=%u arg=0x%08x state=%d pre_wpos=%d\n", cmd, arg, sd->state, sd->wr_pos);
    uint8_t r1 = sd->initialized ? 0x00 : R1_IDLE;

    /* Handle ACMD (application-specific commands) */
    if (sd->app_cmd) {
        sd->app_cmd = 0;
        switch (cmd) {
        case ACMD41:
            /* SD_SEND_OP_COND: initialize card */
            if (!sd->initialized) {
                sd->initialized = 1;
                sd->state = SD_STATE_READY;
            }
            queue_r1(sd, 0x00);  /* Ready */
            return;
        default:
            queue_r1(sd, R1_ILLEGAL_CMD);
            return;
        }
    }

    switch (cmd) {
    case CMD0:
        /* GO_IDLE_STATE: reset card */
        sd->crc_on = 0;
        sd->initialized = 0;
        sd->state = SD_STATE_IDLE;
        sd->app_cmd = 0;
        queue_r1(sd, R1_IDLE);
        break;

    case CMD8:
        /* SEND_IF_COND: voltage check (SD v2) */
        /* Echo back check pattern in lower 12 bits */
        queue_r3_r7(sd, R1_IDLE, 0x000001AA);
        break;

    case CMD9: {
        /* SEND_CSD */
        queue_r1(sd, r1);
        uint8_t csd[16];
        build_csd_v2(csd, sd->size);
        queue_data_block(sd, csd, 16);
        break;
    }

    case CMD10: {
        /* SEND_CID */
        queue_r1(sd, r1);
        uint8_t cid[16];
        build_cid(cid);
        queue_data_block(sd, cid, 16);
        break;
    }

    case CMD12:
        /* STOP_TRANSMISSION */
        sd->state = SD_STATE_READY;
        queue_r1(sd, r1);
        break;

    case CMD13:
        /* SEND_STATUS: R2 response (2 bytes) */
        sd->resp[0] = r1;
        sd->resp[1] = 0x00;
        sd->resp_len = 2;
        sd->resp_pos = 0;
        break;

    case CMD16:
        /* SET_BLOCKLEN: only 512 supported */
        if (arg != SD_BLOCK_SIZE) {
            queue_r1(sd, R1_PARAM_ERR);
        } else {
            queue_r1(sd, r1);
        }
        break;

    case CMD17: {
        /* READ_SINGLE_BLOCK */
        uint32_t addr = sd_block_addr(sd, arg);
        if (addr + SD_BLOCK_SIZE > sd->size) {
            queue_r1(sd, R1_ADDR_ERR);
        } else {
            queue_r1(sd, r1);
            queue_data_block(sd, &sd->data[addr], SD_BLOCK_SIZE);
        }
        break;
    }

    case CMD18: {
        /* READ_MULTIPLE_BLOCK */
        uint32_t addr = sd_block_addr(sd, arg);
        if (addr + SD_BLOCK_SIZE > sd->size) {
            queue_r1(sd, R1_ADDR_ERR);
        } else {
            sd->state = SD_STATE_SEND_MULTI;
            sd->multi_addr = addr;
            queue_r1(sd, r1);
            /* Queue first block */
            queue_data_block(sd, &sd->data[addr], SD_BLOCK_SIZE);
        }
        break;
    }

    case CMD24: {
        /* WRITE_BLOCK */
        uint32_t addr = sd_block_addr(sd, arg);
        if (addr + SD_BLOCK_SIZE > sd->size) {
            queue_r1(sd, R1_ADDR_ERR);
        } else {
            sd->state = SD_STATE_RECEIVING;
            sd->wr_addr = addr;
            sd->wr_pos = 0;
            sd->wr_expected = 1 + SD_BLOCK_SIZE + 2; /* token + data + CRC */
            queue_r1(sd, r1);
        }
        break;
    }

    case CMD25: {
        /* WRITE_MULTIPLE_BLOCK */
        uint32_t addr = sd_block_addr(sd, arg);
        if (addr + SD_BLOCK_SIZE > sd->size) {
            queue_r1(sd, R1_ADDR_ERR);
        } else {
            sd->state = SD_STATE_RECV_MULTI;
            sd->wr_addr = addr;
            sd->multi_addr = addr;
            sd->wr_pos = 0;
            sd->wr_expected = 1 + SD_BLOCK_SIZE + 2;
            queue_r1(sd, r1);
        }
        break;
    }

    case CMD55:
        /* APP_CMD: next command is ACMD */
        sd->app_cmd = 1;
        queue_r1(sd, r1);
        break;

    case 59: /* CMD59 CRC_ON_OFF (arg&1): data CRC mode for following transfers */
        sd->crc_on = (arg & 1) != 0;
        queue_r1(sd, r1);
        break;
    case CMD58:
        /* READ_OCR */
        {
            uint32_t ocr = 0x40FF8000;  /* SDHC, 3.3V */
            if (sd->initialized) ocr |= 0x80000000;  /* Power up complete */
            queue_r3_r7(sd, r1, ocr);
        }
        break;

    default:
        queue_r1(sd, R1_ILLEGAL_CMD);
        break;
    }
}

/* ========================================================================
 * SPI transfer callback
 * ======================================================================== */

uint8_t sdcard_spi_xfer(void *ctx, uint8_t mosi) {
    sdcard_t *sd = (sdcard_t *)ctx;

    if (!sd->cs_active) return 0xFF;

    /* CMD12 during multi-block streaming: the host stops dummy clocks
     * and sends the stop command while data is still queued. Real
     * cards watch MOSI during the stream and abort on the command
     * start byte (0x4C). Without this, the queued block bytes eat the
     * CMD12 frame and SdFat's readStop times out (error CMD12). */
    if ((sd->state == SD_STATE_SEND_MULTI || sd->state == SD_STATE_SENDING) &&
        (mosi & 0xC0) == 0x40 && sd->cmd_pos == 0) {
        sd->resp_len = 0;
        sd->resp_pos = 0;
        sd->state = SD_STATE_READY;
        /* fall through to command assembly below */
    }

    /* If we have a queued response, send it */
    if (sd->resp_pos < sd->resp_len) {
        /* CMD25 inter-block window: the queued write response is
         * [0x05 accepted, 0x00 busy]. A host that reads the accepted
         * byte and immediately clocks the next block token (0xFC) or
         * stop token (0xFD) — without first polling busy-to-ready
         * with 0xFF dummies — would have that token byte discarded
         * while we clock out the busy 0x00, shifting the whole block
         * and failing the write. Stash the token as wr_buf[0] (the
         * caller ignores MISO while sending it). Polling hosts
         * (Murmulator wait_ready, SdFat) send 0xFF in this window and
         * are unaffected. */
        if (sd->state == SD_STATE_RECV_MULTI && sd->wr_pos == 0 &&
            sd->resp_pos == 1 && sd->resp_len == 2 &&
            sd->resp[0] == DATA_RESP_ACCEPTED &&
            (mosi == DATA_TOKEN_MULTI || mosi == DATA_TOKEN_STOP)) {
            sd->wr_buf[0] = mosi;
            sd->wr_pos = 1;
        }
        uint8_t out = sd->resp[sd->resp_pos++];

        /* Check if we finished sending the response */
        if (sd->resp_pos >= sd->resp_len) {
            /* Multi-block read: queue next block */
            if (sd->state == SD_STATE_SEND_MULTI) {
                sd->multi_addr += SD_BLOCK_SIZE;
                if (sd->multi_addr + SD_BLOCK_SIZE <= sd->size) {
                    sd->resp_len = 0;
                    sd->resp_pos = 0;
                    queue_data_block(sd, &sd->data[sd->multi_addr], SD_BLOCK_SIZE);
                } else {
                    sd->state = SD_STATE_READY;
                }
            } else if (sd->state == SD_STATE_SENDING) {
                sd->state = SD_STATE_READY;
            }
        }

        return out;
    }

    /* Receiving write data */
    if (sd->state == SD_STATE_RECEIVING || sd->state == SD_STATE_RECV_MULTI) {
        /* Real cards ignore 0xFF fill bytes while waiting for the data
         * token (hosts clock dummies after R1 / between blocks); the
         * token is the first non-FF byte. PicoNES/SdFat sends one FF
         * before 0xFE — requiring the token at wr_buf[0] rejected
         * every write (mkdir /SAVES failed, image unchanged). */
        if (sd->wr_pos == 0 && mosi == 0xFF) return 0xFF;
        if (sd_trace_on() && sd->wr_pos==0) fprintf(stderr, "[SD-WRSTART] state=%d byte=0x%02x addr=%u\n", sd->state, mosi, sd->wr_addr);
        sd->wr_buf[sd->wr_pos++] = mosi;

        if (sd->wr_pos >= sd->wr_expected) {
            /* Check for valid data token */
            uint8_t token = sd->wr_buf[0];
            int valid = 0;

            if (sd->state == SD_STATE_RECEIVING && token == DATA_TOKEN_SINGLE) {
                valid = 1;
            } else if (sd->state == SD_STATE_RECV_MULTI) {
                if (token == DATA_TOKEN_STOP) {
                    /* Stop multi-block write */
                    sd->state = SD_STATE_READY;
                    return 0xFF;
                }
                if (token == DATA_TOKEN_MULTI) {
                    valid = 1;
                }
            }

            { static int sdt = -1; if (sdt < 0) sdt = getenv("PICOEMU_SD_TRACE") ? 1 : 0;
              if (sdt) fprintf(stderr, "[SD-WR] state=%d token=0x%02x first=%02x %02x %02x %02x addr=%u\n", sd->state, token, sd->wr_buf[0], sd->wr_buf[1], sd->wr_buf[2], sd->wr_buf[3], sd->wr_addr); }
            if (valid && sd->wr_addr + SD_BLOCK_SIZE <= sd->size) {
                /* Write data to card (skip token byte, ignore CRC) */
                memcpy(&sd->data[sd->wr_addr], &sd->wr_buf[1], SD_BLOCK_SIZE);
                sd->dirty = 1;

                /* Queue data response */
                sd->resp[0] = DATA_RESP_ACCEPTED;
                sd->resp[1] = 0x00;  /* Busy done */
                sd->resp_len = 2;
                sd->resp_pos = 0;

                if (sd->state == SD_STATE_RECV_MULTI) {
                    /* Advance to next block */
                    sd->wr_addr += SD_BLOCK_SIZE;
                    sd->wr_pos = 0;
                } else {
                    sd->state = SD_STATE_READY;
                }
            } else {
                /* Write error */
                sd->resp[0] = DATA_RESP_WRITE_ERR;
                sd->resp_len = 1;
                sd->resp_pos = 0;
                sd->state = SD_STATE_READY;
            }
        }

        return 0xFF;  /* Card busy/ready during write */
    }

    /* Command assembly: commands start with bit 7=0, bit 6=1 */
    if (sd->cmd_pos == 0) {
        if ((mosi & 0xC0) == 0x40) {
            sd->cmd_buf[sd->cmd_pos++] = mosi;
        }
        return 0xFF;
    }

    sd->cmd_buf[sd->cmd_pos++] = mosi;

    if (sd->cmd_pos >= 6) {
        /* Complete command received */
        sd->cmd_pos = 0;
        process_command(sd);
    }

    return 0xFF;
}

/* SD chip-select GPIO watch: Arduino SdFat toggles the CS GPIO pin
 * directly (no PL022 SS involvement), so the card model gets CS from
 * the effective GPIO level on its configured pin. Default GP10
 * (Pico SPI0 CS0 / common SdFat wiring); override PICOEMU_SD_CS.
 * Only the single configured pin is watched (no eth-board-style
 * blanket watch that double-fires other devices). */
static int sd_cs_pin = -1;
static int sd_cs_level = 1;
static sdcard_t *sd_watch_card;
static int sd_cs_override = -1;
/* PIO-SPI bridge response rings (per PIO block/SM; bounds mirror
 * pio.h PIO_NUM_BLOCKS/PIO_NUM_SM). Written by sdcard_pio_bridge_tx
 * (one response byte per forwarded TX byte, in order) and drained by
 * sdcard_pio_bridge_rx from the RXF read path in pio.c; the SM's own
 * pin-clocked RX FIFO words are discarded there to keep it flowing. */
#define SD_PIO_RING_SIZE 64
#define SD_PIO_NUM_BLOCKS 3
#define SD_PIO_NUM_SM 4
typedef struct {
    uint8_t buf[SD_PIO_RING_SIZE];
    uint32_t head;  /* next write */
    uint32_t tail;  /* next read */
    uint32_t count;
} sd_pio_ring_t;
static sd_pio_ring_t sd_pio_rings[SD_PIO_NUM_BLOCKS][SD_PIO_NUM_SM];
void sdcard_pio_bridge_reset(void) {
    memset(sd_pio_rings, 0, sizeof(sd_pio_rings));
}
int sdcard_pio_bridge_attached(void) { return sd_watch_card != NULL; }
static int sd_pio_idx_ok(int pio_num, int sm_num) {
    return pio_num >= 0 && pio_num < SD_PIO_NUM_BLOCKS &&
           sm_num >= 0 && sm_num < SD_PIO_NUM_SM;
}
int sdcard_pio_bridge_tx(int pio_num, int sm_num, uint8_t byte) {
    if (!sd_watch_card || !sd_pio_idx_ok(pio_num, sm_num)) return 0;
    if (!sd_watch_card->cs_active) return 0;
    uint8_t resp = sdcard_spi_xfer(sd_watch_card, byte);
    if (sd_trace_on()) fprintf(stderr, "[SD-PIO] tx 0x%02x -> 0x%02x\n", byte, resp);
    sd_pio_ring_t *r = &sd_pio_rings[pio_num][sm_num];
    if (r->count >= SD_PIO_RING_SIZE) { /* drop oldest: stream already lost sync */
        r->tail = (r->tail + 1) % SD_PIO_RING_SIZE;
        r->count--;
    }
    r->buf[r->head] = resp;
    r->head = (r->head + 1) % SD_PIO_RING_SIZE;
    r->count++;
    return 1;
}
int sdcard_pio_bridge_rx(int pio_num, int sm_num, uint8_t *out) {
    if (!sd_watch_card || !out || !sd_pio_idx_ok(pio_num, sm_num)) return 0;
    sd_pio_ring_t *r = &sd_pio_rings[pio_num][sm_num];
    if (r->count == 0) return 0;
    *out = r->buf[r->tail];
    r->tail = (r->tail + 1) % SD_PIO_RING_SIZE;
    r->count--;
    return 1;
}
int sdcard_pio_bridge_cs_active(void) {
    return sd_watch_card && sd_watch_card->cs_active;
}
int sdcard_pio_bridge_rx_count(int pio_num, int sm_num) {
    if (!sd_watch_card || !sd_pio_idx_ok(pio_num, sm_num)) return 0;
    return (int)sd_pio_rings[pio_num][sm_num].count;
}
void sdcard_watch_set_pin(int pin) {
    sd_cs_override = pin;
    if (pin >= 0) sd_cs_pin = pin;
}
void sdcard_watch_attach(sdcard_t *sd) {
    const char *e = getenv("PICOEMU_SD_CS");
    sd_cs_pin = sd_cs_override >= 0 ? sd_cs_override : (e ? atoi(e) : 10);
    sd_cs_level = 1;
    sd_watch_card = sd;
    sdcard_pio_bridge_reset();
}
void sdcard_watch_detach(void) {
    sd_watch_card = NULL;
    sdcard_pio_bridge_reset();
}
void sdcard_gpio_hook(uint32_t eff_pins) {
    if (!sd_watch_card || sd_cs_pin < 0 || sd_cs_pin > 47) return;
    int lvl = (eff_pins >> sd_cs_pin) & 1u;
    if (lvl != sd_cs_level) {
        sd_cs_level = lvl;
        sdcard_spi_cs(sd_watch_card, lvl == 0);
    }
}
int sdcard_watch_pin(void) { return sd_cs_pin; }

void sdcard_spi_cs(void *ctx, int cs_active) {
    sdcard_t *sd = (sdcard_t *)ctx;
    if (sd_trace_on()) fprintf(stderr, "[SD-CS] %s state=%d wpos=%d resp=%d/%d cmdpos=%d wr_addr=%u\n", cs_active?"assert":"deassert", sd->state, sd->wr_pos, sd->resp_pos, sd->resp_len, sd->cmd_pos, sd->wr_addr);
    sd->cs_active = cs_active;

    /* PIO-SPI bridge: a CS edge starts/ends a transaction — drop any
     * queued bridge responses so the next select starts byte-aligned. */
    sdcard_pio_bridge_reset();

    if (!cs_active) {
        /* CS deasserted: reset command state (L24: also drop out of any
         * multi-block transfer so the next CS cycle starts clean).
         * RECEIVING (CMD24 data phase) must abort too: a partial
         * block followed by a CS toggle otherwise stays armed and
         * eats the next transaction's command bytes as write data.
         * Real cards abandon the incomplete write on deselect. */
        sd->cmd_pos = 0;
        sd->resp_len = 0;
        sd->resp_pos = 0;
        if (sd->state == SD_STATE_SEND_MULTI || sd->state == SD_STATE_RECV_MULTI ||
            sd->state == SD_STATE_RECEIVING) {
            sd->state = SD_STATE_READY;
            sd->wr_pos = 0;
        }
    }
}
