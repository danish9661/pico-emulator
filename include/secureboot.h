/*
 * RP2350 secure-boot verification (picobin HASH_DEF / SIGNATURE items).
 *
 * Mirrors the bootrom check as implemented by picotool's verify_block:
 * for each metadata block carrying a HASH_DEF item, the SHA-256 digest
 * covers (1) the load-map storage regions of that block (CLEAR entries
 * contribute only their 4-byte size word), then (2) the first
 * block_words_to_hash words of the block itself (with the TBYB flag
 * cleared in word 1 when set). The digest is compared against the
 * HASH_VALUE item when present and verified as an ECDSA secp256k1
 * signature (SIGNATURE item: 64-byte X||Y public key, 64-byte r||s,
 * both big-endian) when present. If an OTP public-key hash is
 * configured, SHA-256(public_key) must match it.
 *
 * Verification is opt-in: nothing is checked unless secure boot is
 * enabled (native -secure-boot, or the WASM setter), so unsigned
 * images boot exactly as before.
 */
#ifndef SECUREBOOT_H
#define SECUREBOOT_H

#include <stddef.h>
#include <stdint.h>

#define SB_OK    0   /* at least one HASH_DEF block verified */
#define SB_NONE  1   /* no HASH_DEF metadata found (nothing signed) */
#define SB_FAIL (-1) /* verification failed (errbuf filled) */

/* Verify every HASH_DEF block in the flash image. otp_pubkey_hash is
 * the expected SHA-256(public_key) (32 bytes) or NULL to skip the OTP
 * binding check. Returns SB_OK / SB_NONE / SB_FAIL. */
int secureboot_verify_flash(const uint8_t *flash, uint32_t flash_size,
                            const uint8_t *otp_pubkey_hash,
                            char *errbuf, size_t errcap);

/* On/off switch + OTP hash configuration (used by the load paths). */
void secureboot_set_enabled(int on);
int secureboot_enabled(void);
int secureboot_set_otp_pubkey_hash_hex(const char *hex64);
void secureboot_clear_otp_pubkey_hash(void);
int secureboot_last_status(void); /* last verify result code */

/* If enabled, verify flash and return 1 when boot must be refused
 * (SB_FAIL, or SB_NONE while an OTP pubkey hash is configured).
 * errbuf receives a human-readable reason. */
int secureboot_gate(const uint8_t *flash, uint32_t flash_size,
                    char *errbuf, size_t errcap);

/* Primitives exposed for unit tests. */
void secureboot_sha256(const uint8_t *data, size_t len, uint8_t out[32]);
int secureboot_ecdsa_verify(const uint8_t pubkey_be[64],
                            const uint8_t digest[32],
                            const uint8_t sig_be[64]); /* 1 = valid */

#endif /* SECUREBOOT_H */
