/*
 * Secure-element SDD devices:
 *   - TPM 2.0 over SPI        (sdd_create_tpm)
 *   - ATECC608A over I2C      (sdd_create_atecc608)
 *   - STSAFE-A120 over I2C    (sdd_create_stsafe)
 *
 * These are bring-up models for firmware that talks to a discrete
 * secure element: real bus framing and command/response plumbing for
 * a documented subset of each protocol. Cryptography is real where
 * implemented (P-256 ECDSA/ECDH via the se256 core below — adapted
 * from the NIST-verified implementation in cyw43.c — SHA-256 via
 * secureboot_sha256, SHA-1 for TPM PCR banks), and random scalars
 * come from a ChaCha20 DRBG seeded from OS entropy
 * (/dev/urandom native, crypto.getRandomValues in WASM; reseeds
 * every 2^20 outputs). Key/signature *policies* are modelled after
 * the parts' public profiles (ATECC zones/slot locks, STSAFE
 * SPL05-style slot rights, TPM PCR banks 0..23), but personalization,
 * fuses and host-session crypto are not silicon-accurate:
 *   - ATECC608: INFO/RANDOM/zone READ+WRITE (zone = param1[1:0],
 *     0=config 2=data; locked zones reject writes)/SHA/LOCK plus
 *     real GenKey (modes 0/1/2)/Sign/Verify/ECDH/PrivWrite/AES over
 *     slots selected by the wire KeyId low byte, with datasheet
 *     config-zone personalization (serial/revision bytes, SlotConfig
 *     at 20, KeyConfig at 96, lock bytes 86/87, SlotLocked bits
 *     88-89) enforced per slot, 1208-byte data zone with per-slot
 *     regions and an AND-write OTP fuse zone. (Verify takes
 *     digest||signature against the slot's stored public key.)
 *   - TPM PCR banks are real (extend/read, multi-bank PCR_Read
 *     with selection echo, TPM_CAP_PCRS); key objects not modelled.
 *   - STSAFE: STSELib wire framing ([status][lenBE16][payload]
 *     [CRC-16/X-25]) with ECHO/RESET/RANDOM/READ/UPDATE zones,
 *     PUT_ATTRIBUTE + QUERY host-key provisioning, C-MAC/R-MAC
 *     host-session authentication and per-command AES-CBC
 *     encryption (perso flags), GENERATE_KEY (0x11)/
 *     GENERATE_SIGNATURE (0x16)/VERIFY_SIGNATURE (0x17)/
 *     ESTABLISH_KEY (0x18) over 5 slots + ephemeral 0xFF with
 *     SPL05-style slot rights.
 *
 * Usage:
 *   -sdd tpm[:spi=0]
 *   -sdd atecc608[:i2c=0,addr=0x60]
 *   -sdd stsafe[:i2c=0,addr=0x34]
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifndef __EMSCRIPTEN__
#include <time.h>
#include <unistd.h>
#endif
#include "sdd.h"
#include "secureboot.h"

/* ------------------------------------------------------------------ */
/* CRC helpers                                                         */
/* ------------------------------------------------------------------ */

/* CryptoAuth (ATECC608A) packet CRC: CRC-16, poly 0x8005 (X^16+X^15+64
 * +2+1), init 0, MSB-first, transmitted low byte first. */
static uint16_t crc16_8005(const uint8_t *d, int len) {
    uint16_t crc = 0;
    for (int i = 0; i < len; i++) {
        crc ^= (uint16_t)d[i] << 8;
        for (int b = 0; b < 8; b++)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x8005)
                                 : (uint16_t)(crc << 1);
    }
    return crc;
}

/* ---- ChaCha20 DRBG seeded from OS entropy ----
 * Replaces the former fixed-seed xorshift: each device seeds from
 * /dev/urandom (native) or crypto.getRandomValues (WASM), and
 * reseeds after 2^20 outputs. The splitmix fallback below only runs
 * when no OS entropy source answered. Output is therefore not
 * reproducible across runs/devices (matching a real TRNG-backed
 * secure element); tests assert properties, not exact streams. */
typedef struct {
    uint32_t st[16];        /* ChaCha state (counter at st[12..13]) */
    uint32_t out[16];       /* current keystream block */
    int used;               /* words consumed from out[] */
    uint32_t calls;         /* outputs since seed (reseed budget) */
} se_rng_t;

#define SE_RNG_RESEED_CALLS (1u << 20)

#ifdef __EMSCRIPTEN__
#include <emscripten.h>
EM_JS(int, se_wasm_fill_random, (uint8_t *ptr, int len), {
    try {
        var a = new Uint8Array(Module.HEAPU8.buffer, ptr, len);
        globalThis.crypto.getRandomValues(a);
        return 1;
    } catch (e) { return 0; }
});
#endif

static int se_fill_entropy(uint8_t *buf, int len) {
#ifdef __EMSCRIPTEN__
    return se_wasm_fill_random(buf, len) == 1;
#else
    FILE *f = fopen("/dev/urandom", "rb");
    if (f) {
        size_t got = fread(buf, 1, (size_t)len, f);
        fclose(f);
        if (got == (size_t)len) return 1;
    }
    /* Last-resort mix: monotonic time + pid + ASLR-ish addresses,
     * expanded with splitmix64. Only reached if /dev/urandom is
     * unavailable; still far better than a fixed seed. */
    {
        static uint64_t ctr = 0x9E3779B97F4A7C15ull;
        uint64_t z = ctr++ * 0x9E3779B97F4A7C15ull;
        struct timespec ts;
        clock_gettime(CLOCK_MONOTONIC, &ts);
        z ^= (uint64_t)ts.tv_sec * 1000000007ull ^ (uint64_t)ts.tv_nsec;
        z ^= (uint64_t)(uintptr_t)&ctr << 17;
        z ^= (uint64_t)getpid() << 32;
        for (int i = 0; i < len; i++) {
            z += 0x9E3779B97F4A7C15ull;
            uint64_t x = z;
            x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ull;
            x = (x ^ (x >> 27)) * 0x94D049BB133111EBull;
            buf[i] = (uint8_t)(x >> 56);
        }
    }
    return 0;
#endif
}

static void se_rng_seed(se_rng_t *r) {
    uint8_t ent[40];
    (void)se_fill_entropy(ent, sizeof(ent));
    r->st[0] = 0x61707865u; r->st[1] = 0x3320646Eu;
    r->st[2] = 0x79622D32u; r->st[3] = 0x6B206574u;
    for (int i = 0; i < 8; i++)
        r->st[4 + i] = (uint32_t)ent[4*i] | ((uint32_t)ent[4*i+1] << 8) |
                       ((uint32_t)ent[4*i+2] << 16) | ((uint32_t)ent[4*i+3] << 24);
    r->st[12] = 0; r->st[13] = 0;              /* 64-bit block counter */
    r->st[14] = (uint32_t)ent[32] | ((uint32_t)ent[33] << 8) |
                ((uint32_t)ent[34] << 16) | ((uint32_t)ent[35] << 24);
    r->st[15] = (uint32_t)ent[36] | ((uint32_t)ent[37] << 8) |
                ((uint32_t)ent[38] << 16) | ((uint32_t)ent[39] << 24);
    r->used = 16;
    r->calls = 0;
}

static void se_chacha_qr(uint32_t x[16], int a, int b, int c, int d) {
    x[a] += x[b]; x[d] ^= x[a]; x[d] = (x[d] << 16) | (x[d] >> 16);
    x[c] += x[d]; x[b] ^= x[c]; x[b] = (x[b] << 12) | (x[b] >> 20);
    x[a] += x[b]; x[d] ^= x[a]; x[d] = (x[d] << 8) | (x[d] >> 24);
    x[c] += x[d]; x[b] ^= x[c]; x[b] = (x[b] << 7) | (x[b] >> 25);
}

static void se_rng_block(se_rng_t *r) {
    uint32_t w[16];
    memcpy(w, r->st, sizeof(w));
    for (int i = 0; i < 10; i++) {
        se_chacha_qr(w, 0, 4, 8, 12);  se_chacha_qr(w, 1, 5, 9, 13);
        se_chacha_qr(w, 2, 6, 10, 14); se_chacha_qr(w, 3, 7, 11, 15);
        se_chacha_qr(w, 0, 5, 10, 15); se_chacha_qr(w, 1, 6, 11, 12);
        se_chacha_qr(w, 2, 7, 8, 13);  se_chacha_qr(w, 3, 4, 9, 14);
    }
    for (int i = 0; i < 16; i++) r->out[i] = w[i] + r->st[i];
    if (++r->st[12] == 0) r->st[13]++;
    r->used = 0;
}

static uint32_t rng_next(se_rng_t *r) {
    if (++r->calls >= SE_RNG_RESEED_CALLS) se_rng_seed(r);
    if (r->used >= 16) se_rng_block(r);
    return r->out[r->used++];
}

/* ================================================================== */
/* P-256 field/point core (adapted from the NIST-verified
 * implementation in cyw43.c, same codebase, renamed se256_*).
 * Group-order (mod n) ECDSA arithmetic added below it.          */
/* ================================================================== */

typedef uint32_t se256w_t;
typedef struct { se256w_t v[8]; } se256_t;

static const se256_t SE256_P = {{0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0x00000000u,
                               0x00000000u, 0x00000000u, 0x00000001u, 0xFFFFFFFFu}};
static const se256_t SE256_A = {{0xFFFFFFFCu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0x00000000u,
                               0x00000000u, 0x00000000u, 0x00000001u, 0xFFFFFFFFu}};
static const se256_t SE256_B = {{0x27D2604Bu, 0x3BCE3C3Eu, 0xCC53B0F6u, 0x651D06B0u,
                               0x769886BCu, 0xB3EBBD55u, 0xAA3A93E7u, 0x5AC635D8u}};
static const se256_t SE256_GX = {{0xD898C296u, 0xF4A13945u, 0x2DEB33A0u, 0x77037D81u,
                                0x63A440F2u, 0xF8BCE6E5u, 0xE12C4247u, 0x6B17D1F2u}};
static const se256_t SE256_GY = {{0x37BF51F5u, 0xCBB64068u, 0x6B315ECEu, 0x2BCE3357u,
                                0x7C0F9E16u, 0x8EE7EB4Au, 0xFE1A7F9Bu, 0x4FE342E2u}};

static int se256_is_zero(const se256_t *a) {
    uint32_t z = 0;
    for (int i = 0; i < 8; i++) z |= a->v[i];
    return z == 0;
}
static int se256_equal(const se256_t *a, const se256_t *b) {
    uint32_t d = 0;
    for (int i = 0; i < 8; i++) d |= a->v[i] ^ b->v[i];
    return d == 0;
}
static void se256_from_le(se256_t *out, const uint8_t in[32]) {
    for (int i = 0; i < 8; i++)
        out->v[i] = (uint32_t)in[4*i] | ((uint32_t)in[4*i+1] << 8) |
                    ((uint32_t)in[4*i+2] << 16) | ((uint32_t)in[4*i+3] << 24);
}
static void se256_to_le(const se256_t *a, uint8_t out[32]) {
    for (int i = 0; i < 8; i++) {
        out[4*i]   = (uint8_t)(a->v[i] & 0xFF);
        out[4*i+1] = (uint8_t)((a->v[i] >> 8) & 0xFF);
        out[4*i+2] = (uint8_t)((a->v[i] >> 16) & 0xFF);
        out[4*i+3] = (uint8_t)((a->v[i] >> 24) & 0xFF);
    }
}
static int se256_cmp(const se256_t *a, const se256_t *b) {
    for (int i = 7; i >= 0; i--) {
        if (a->v[i] < b->v[i]) return -1;
        if (a->v[i] > b->v[i]) return 1;
    }
    return 0;
}
/* vli_add/vli_sub returning carry/borrow (µECC semantics). */
static uint32_t se256_vadd(se256_t *r, const se256_t *a, const se256_t *b) {
    uint64_t c = 0;
    for (int i = 0; i < 8; i++) {
        uint64_t t = (uint64_t)a->v[i] + b->v[i] + c;
        r->v[i] = (uint32_t)t;
        c = t >> 32;
    }
    return (uint32_t)c;
}
static uint32_t se256_vsub(se256_t *r, const se256_t *a, const se256_t *b) {
    uint64_t borrow = 0;
    for (int i = 0; i < 8; i++) {
        uint64_t t = (uint64_t)a->v[i] - b->v[i] - borrow;
        r->v[i] = (uint32_t)t;
        borrow = (t >> 63) & 1;
    }
    return (uint32_t)borrow;
}
static void se256_addmod(const se256_t *a, const se256_t *b, se256_t *out) {
    se256_t r;
    uint32_t c = se256_vadd(&r, a, b);
    if (c || se256_cmp(&r, &SE256_P) >= 0) se256_vsub(&r, &r, &SE256_P);
    *out = r;
}
static void se256_submod(const se256_t *a, const se256_t *b, se256_t *out) {
    se256_t r;
    uint32_t borrow = se256_vsub(&r, a, b);
    if (borrow) se256_vadd(&r, &r, &SE256_P);
    *out = r;
}
/* vli_mmod_fast (word-size-4 form), transcribed from µECC. */
static void se256_reduce512(const uint32_t product[16], se256_t *out) {
    se256_t result, tmp;
    int carry;
    for (int i = 0; i < 8; i++) result.v[i] = product[i];
    /* s1 */
    tmp.v[0] = tmp.v[1] = tmp.v[2] = 0;
    tmp.v[3] = product[11]; tmp.v[4] = product[12];
    tmp.v[5] = product[13]; tmp.v[6] = product[14];
    tmp.v[7] = product[15];
    carry = (int)se256_vadd(&tmp, &tmp, &tmp);
    carry += (int)se256_vadd(&result, &result, &tmp);
    /* s2 */
    tmp.v[3] = product[12]; tmp.v[4] = product[13];
    tmp.v[5] = product[14]; tmp.v[6] = product[15];
    tmp.v[7] = 0;
    carry += (int)se256_vadd(&tmp, &tmp, &tmp);
    carry += (int)se256_vadd(&result, &result, &tmp);
    /* s3 */
    tmp.v[0] = product[8]; tmp.v[1] = product[9]; tmp.v[2] = product[10];
    tmp.v[3] = tmp.v[4] = tmp.v[5] = 0;
    tmp.v[6] = product[14]; tmp.v[7] = product[15];
    carry += (int)se256_vadd(&result, &result, &tmp);
    /* s4 */
    tmp.v[0] = product[9]; tmp.v[1] = product[10]; tmp.v[2] = product[11];
    tmp.v[3] = product[13]; tmp.v[4] = product[14]; tmp.v[5] = product[15];
    tmp.v[6] = product[13]; tmp.v[7] = product[8];
    carry += (int)se256_vadd(&result, &result, &tmp);
    /* d1 */
    tmp.v[0] = product[11]; tmp.v[1] = product[12]; tmp.v[2] = product[13];
    tmp.v[3] = tmp.v[4] = tmp.v[5] = 0;
    tmp.v[6] = product[8]; tmp.v[7] = product[10];
    carry -= (int)se256_vsub(&result, &result, &tmp);
    /* d2 */
    tmp.v[0] = product[12]; tmp.v[1] = product[13];
    tmp.v[2] = product[14]; tmp.v[3] = product[15];
    tmp.v[4] = tmp.v[5] = 0;
    tmp.v[6] = product[9]; tmp.v[7] = product[11];
    carry -= (int)se256_vsub(&result, &result, &tmp);
    /* d3 */
    tmp.v[0] = product[13]; tmp.v[1] = product[14]; tmp.v[2] = product[15];
    tmp.v[3] = product[8]; tmp.v[4] = product[9]; tmp.v[5] = product[10];
    tmp.v[6] = 0; tmp.v[7] = product[12];
    carry -= (int)se256_vsub(&result, &result, &tmp);
    /* d4 */
    tmp.v[0] = product[14]; tmp.v[1] = product[15]; tmp.v[2] = 0;
    tmp.v[3] = product[9]; tmp.v[4] = product[10]; tmp.v[5] = product[11];
    tmp.v[6] = 0; tmp.v[7] = product[13];
    carry -= (int)se256_vsub(&result, &result, &tmp);

    if (carry < 0) {
        do { carry += (int)se256_vadd(&result, &result, &SE256_P); } while (carry < 0);
    } else {
        while (carry || se256_cmp(&SE256_P, &result) != 1) {
            carry -= (int)se256_vsub(&result, &result, &SE256_P);
        }
    }
    *out = result;
}
static void se256_mul(const se256_t *a, const se256_t *b, se256_t *out) {
    uint32_t prod[16] = {0};
    for (int i = 0; i < 8; i++) {
        uint64_t carry = 0;
        for (int j = 0; j < 8; j++) {
            uint64_t t = (uint64_t)a->v[i] * b->v[j] + prod[i + j] + carry;
            prod[i + j] = (uint32_t)t;
            carry = t >> 32;
        }
        {
            uint64_t t = (uint64_t)prod[i + 8] + carry;
            prod[i + 8] = (uint32_t)t;
            /* carry out of the top limb folds into prod[i+9] the same
             * way the next row's inner loop will pick it up only if
             * i+9 < 16; for i=7 the overflow beyond 512 bits is dropped
             * here and handled correctly because the true carry out of
             * limb 15 is zero for inputs < p (product < p^2 < 2^512). */
            (void)t;
        }
    }
    se256_reduce512(prod, out);
}
static void se256_sqr(const se256_t *a, se256_t *out) { se256_mul(a, a, out); }
static void se256_mod_inv(const se256_t *a, se256_t *out) {
    static const uint32_t exp_l[8] = {0xFFFFFFFDu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0x00000000u,
                                      0x00000000u, 0x00000000u, 0x00000001u, 0xFFFFFFFFu};
    se256_t result = {{1,0,0,0,0,0,0,0}};
    se256_t base = *a;
    for (int i = 0; i < 256; i++) {
        int limb = i / 32, bit = i % 32;
        if ((exp_l[limb] >> bit) & 1u) {
            se256_t t; se256_mul(&result, &base, &t); result = t;
        }
        if (i != 255) { se256_t t; se256_mul(&base, &base, &t); base = t; }
    }
    *out = result;
}
typedef struct { se256_t x, y; int inf; } se256_point_t;
static void se256_point_add(const se256_point_t *P, const se256_point_t *Q,
                           se256_point_t *R) {
    se256_t num, den, m, t1, t2;
    if (P->inf) { *R = *Q; return; }
    if (Q->inf) { *R = *P; return; }
    if (se256_equal(&P->x, &Q->x)) {
        se256_addmod(&P->y, &Q->y, &t2);
        if (se256_is_zero(&t2)) { R->inf = 1; return; }
        se256_sqr(&P->x, &t1);                    /* x^2 */
        se256_addmod(&t1, &t1, &num);             /* 2x^2 */
        se256_addmod(&num, &t1, &num);            /* 3x^2 */
        se256_addmod(&num, &SE256_A, &num);        /* 3x^2 + a */
        se256_addmod(&P->y, &P->y, &den);         /* 2y */
    } else {
        se256_submod(&Q->y, &P->y, &num);
        se256_submod(&Q->x, &P->x, &den);
    }
    se256_mod_inv(&den, &t2);
    se256_mul(&num, &t2, &m);
    se256_sqr(&m, &t1);
    se256_submod(&t1, &P->x, &t1);
    se256_submod(&t1, &Q->x, &R->x);
    se256_submod(&P->x, &R->x, &t2);
    se256_mul(&m, &t2, &t1);
    se256_submod(&t1, &P->y, &R->y);
    R->inf = 0;
}
static void se256_point_mul(const uint8_t k_le[32], const se256_point_t *P,
                           se256_point_t *R) {
    se256_point_t acc = { .inf = 1 };
    se256_point_t cur = *P;
    for (int i = 0; i < 256; i++) {
        int bit = (k_le[i / 8] >> (i % 8)) & 1;
        if (bit) {
            se256_point_t t; se256_point_add(&acc, &cur, &t); acc = t;
        }
        if (i != 255) {
            se256_point_t t; se256_point_add(&cur, &cur, &t); cur = t;
        }
    }
    *R = acc;
}
static int se256_validate_pubkey(const uint8_t pub_le[64]) {
    se256_t x, y, x2, x3, ax, rhs;
    se256_from_le(&x, pub_le);
    se256_from_le(&y, pub_le + 32);
    if (se256_cmp(&x, &SE256_P) >= 0 || se256_cmp(&y, &SE256_P) >= 0) return 0;
    if (se256_is_zero(&x) && se256_is_zero(&y)) return 0;
    se256_sqr(&x, &x2);
    se256_mul(&x2, &x, &x3);
    se256_mul(&SE256_A, &x, &ax);
    se256_addmod(&x3, &ax, &rhs);
    se256_addmod(&rhs, &SE256_B, &rhs);
    se256_sqr(&y, &x2);
    return se256_equal(&x2, &rhs);
}
static void se256_make_keypair(const uint8_t priv_le[32], uint8_t pub_le[64]) {
    se256_point_t G = { SE256_GX, SE256_GY, 0 };
    se256_point_t Q;
    se256_point_mul(priv_le, &G, &Q);
    se256_to_le(&Q.x, pub_le);
    se256_to_le(&Q.y, pub_le + 32);
}
static int se256_dhkey(const uint8_t priv_le[32], const uint8_t peer_pub_le[64],
                      uint8_t out_x_le[32]) {
    se256_point_t P, R;
    if (!se256_validate_pubkey(peer_pub_le)) return 0;
    se256_from_le(&P.x, peer_pub_le);
    se256_from_le(&P.y, peer_pub_le + 32);
    P.inf = 0;
    se256_point_mul(priv_le, &P, &R);
    if (R.inf) return 0;
    se256_to_le(&R.x, out_x_le);
    return 1;
}


/* ---- P-256 group order n arithmetic + ECDSA (BE on the wire) ---- */
static const se256_t SE256_N = {{0xFC632551u, 0xF3B9CAC2u, 0xA7179E84u, 0xBCE6FAADu,
                                 0xFFFFFFFFu, 0xFFFFFFFFu, 0x00000000u, 0xFFFFFFFFu}};

static void se256_from_be(se256_t *out, const uint8_t in[32]) {
    uint8_t le[32];
    for (int i = 0; i < 32; i++) le[i] = in[31 - i];
    se256_from_le(out, le);
}
static void se256_to_be(const se256_t *a, uint8_t out[32]) {
    uint8_t le[32];
    se256_to_le(a, le);
    for (int i = 0; i < 32; i++) out[i] = le[31 - i];
}
static void se256_mul512(const se256_t *a, const se256_t *b, uint32_t prod[16]) {
    for (int i = 0; i < 16; i++) prod[i] = 0;
    for (int i = 0; i < 8; i++) {
        uint64_t carry = 0;
        for (int j = 0; j < 8; j++) {
            uint64_t t = (uint64_t)a->v[i] * b->v[j] + prod[i + j] + carry;
            prod[i + j] = (uint32_t)t;
            carry = t >> 32;
        }
        prod[i + 8] += (uint32_t)carry;
    }
}
/* Bitwise 512->256 reduction mod n (inputs here are < 2^512, iteration
 * cost is irrelevant for a bring-up device model). */
static void se256_modn_reduce512(const uint32_t in[16], se256_t *out) {
    uint32_t rem[9] = {0,0,0,0,0,0,0,0,0};
    for (int i = 511; i >= 0; i--) {
        uint32_t carry = (in[i / 32] >> (i % 32)) & 1u;
        for (int j = 0; j < 9; j++) {
            uint32_t nc = rem[j] >> 31;
            rem[j] = (rem[j] << 1) | carry;
            carry = nc;
        }
        int ge = rem[8] != 0;
        if (!ge) {
            int cmp = 0;
            for (int j = 7; j >= 0; j--) {
                if (rem[j] > SE256_N.v[j]) { cmp = 1; break; }
                if (rem[j] < SE256_N.v[j]) { cmp = -1; break; }
            }
            ge = cmp >= 0;
        }
        if (ge) {
            uint64_t borrow = 0;
            for (int j = 0; j < 9; j++) {
                uint64_t sub = j < 8 ? SE256_N.v[j] : 0;
                uint64_t t = (uint64_t)rem[j] - sub - borrow;
                rem[j] = (uint32_t)t;
                borrow = (t >> 63) & 1u;
            }
        }
    }
    for (int j = 0; j < 8; j++) out->v[j] = rem[j];
}
static int se256_modn_is_range(const se256_t *a) {  /* 1 <= a < n */
    return !se256_is_zero(a) && se256_cmp(a, &SE256_N) < 0;
}
static void se256_modn_mul(const se256_t *a, const se256_t *b, se256_t *out) {
    uint32_t prod[16];
    se256_mul512(a, b, prod);
    se256_modn_reduce512(prod, out);
}
static void se256_modn_add(const se256_t *a, const se256_t *b, se256_t *out) {
    uint32_t s[9];
    uint64_t c = 0;
    for (int j = 0; j < 8; j++) {
        uint64_t t = (uint64_t)a->v[j] + b->v[j] + c;
        s[j] = (uint32_t)t; c = t >> 32;
    }
    s[8] = (uint32_t)c;
    if (s[8] || se256_cmp((const se256_t *)s, &SE256_N) >= 0) {
        uint64_t borrow = 0;
        for (int j = 0; j < 9; j++) {
            uint64_t sub = j < 8 ? SE256_N.v[j] : 0;
            uint64_t t = (uint64_t)s[j] - sub - borrow;
            s[j] = (uint32_t)t; borrow = (t >> 63) & 1u;
        }
    }
    for (int j = 0; j < 8; j++) out->v[j] = s[j];
}
static void se256_modn_sub(const se256_t *a, const se256_t *b, se256_t *out) {
    se256_t r;
    uint32_t borrow = se256_vsub(&r, a, b);
    if (borrow) se256_vadd(&r, &r, &SE256_N);
    *out = r;
}
static void se256_modn_inv(const se256_t *a, se256_t *out) {
    se256_t exp = SE256_N;
    exp.v[0] -= 2;                       /* n - 2 (Fermat, n prime) */
    se256_t result = {{1,0,0,0,0,0,0,0}}, base = *a;
    for (int i = 0; i < 256; i++) {   /* LSB-first square-and-multiply */
        if ((exp.v[i / 32] >> (i % 32)) & 1u) {
            se256_t t; se256_modn_mul(&result, &base, &t); result = t;
        }
        if (i != 255) { se256_t t; se256_modn_mul(&base, &base, &t); base = t; }
    }
    *out = result;
}
static void se256_modn_from_be32(const uint8_t in[32], se256_t *out) {
    uint32_t wide[16] = {0};
    se256_t v;
    se256_from_be(&v, in);
    for (int j = 0; j < 8; j++) wide[j] = v.v[j];
    se256_modn_reduce512(wide, out);
}
/* Random scalar in [1, n) from the device rng (mod-n mapped). */
static void se256_rand_scalar(se_rng_t *rng, se256_t *out) {
    uint8_t buf[32];
    for (int i = 0; i < 32; i += 4) {
        uint32_t v = rng_next(rng);
        memcpy(buf + i, &v, 4);
    }
    se256_modn_from_be32(buf, out);
    if (se256_is_zero(out)) out->v[0] = 1;
}
static void se256_make_pubkey(const se256_t *priv, uint8_t pub_be[64]) {
    se256_point_t G = {SE256_GX, SE256_GY, 0}, Q;
    uint8_t kle[32];
    se256_to_le(priv, kle);
    se256_point_mul(kle, &G, &Q);
    se256_to_be(&Q.x, pub_be);
    se256_to_be(&Q.y, pub_be + 32);
}
static int se256_ecdsa_sign(const se256_t *priv, const uint8_t digest[32],
                            se_rng_t *rng, uint8_t sig_be[64]) {
    se256_t z, r, s, k, kinv;
    se256_modn_from_be32(digest, &z);
    for (int attempt = 0; attempt < 16; attempt++) {
        se256_point_t G = {SE256_GX, SE256_GY, 0}, R;
        uint8_t kle[32];
        se256_rand_scalar(rng, &k);
        se256_to_le(&k, kle);
        se256_point_mul(kle, &G, &R);
        if (R.inf) continue;
        se256_to_be(&R.x, sig_be);       /* temporary */
        se256_modn_from_be32(sig_be, &r);
        if (se256_is_zero(&r)) continue;
        se256_modn_inv(&k, &kinv);
        se256_modn_mul(&r, priv, &s);
        se256_modn_add(&s, &z, &s);
        se256_modn_mul(&kinv, &s, &s);
        if (se256_is_zero(&s)) continue;
        se256_to_be(&r, sig_be);
        se256_to_be(&s, sig_be + 32);
        return 1;
    }
    return 0;
}
static int se256_ecdsa_verify(const uint8_t pub_be[64], const uint8_t digest[32],
                              const uint8_t sig_be[64]) {
    uint8_t pub_le[64];
    for (int i = 0; i < 32; i++) pub_le[i] = pub_be[31 - i];
    for (int i = 0; i < 32; i++) pub_le[32 + i] = pub_be[63 - i];
    if (!se256_validate_pubkey(pub_le)) return 0;
    se256_t r, s, z, w, u1, u2;
    se256_from_be(&r, sig_be);
    se256_from_be(&s, sig_be + 32);
    if (!se256_modn_is_range(&r) || !se256_modn_is_range(&s)) return 0;
    se256_modn_from_be32(digest, &z);
    se256_modn_inv(&s, &w);
    se256_modn_mul(&z, &w, &u1);
    se256_modn_mul(&r, &w, &u2);
    se256_point_t G = {SE256_GX, SE256_GY, 0}, Q, P1, P2, P;
    uint8_t u1le[32], u2le[32];
    se256_from_le(&Q.x, pub_le);
    se256_from_le(&Q.y, pub_le + 32);
    Q.inf = 0;
    se256_to_le(&u1, u1le);
    se256_to_le(&u2, u2le);
    se256_point_mul(u1le, &G, &P1);
    se256_point_mul(u2le, &Q, &P2);
    se256_point_add(&P1, &P2, &P);
    if (P.inf) return 0;
    uint8_t xbe[32];
    se256_to_be(&P.x, xbe);
    se256_t xmod;
    se256_modn_from_be32(xbe, &xmod);
    return se256_equal(&xmod, &r);
}
static int se256_ecdh(const se256_t *priv, const uint8_t peer_pub_be[64],
                      uint8_t secret_be[32]) {
    uint8_t priv_le[32], peer_le[64], sec_le[32];
    se256_to_le(priv, priv_le);
    for (int i = 0; i < 32; i++) peer_le[i] = peer_pub_be[31 - i];
    for (int i = 0; i < 32; i++) peer_le[32 + i] = peer_pub_be[63 - i];
    if (!se256_dhkey(priv_le, peer_le, sec_le)) return 0;
    for (int i = 0; i < 32; i++) secret_be[i] = sec_le[31 - i];
    return 1;
}

/* ---- AES-128/256 block cipher (ECB encrypt/decrypt) + CMAC ----
 * S-boxes are generated algebraically at first use (GF(2^8) inverse
 * + affine transform), avoiding a transcribed 256-entry table. */
static uint8_t aes_sbox[256], aes_inv_sbox[256];
static int aes_tables_done = 0;

static uint8_t gf_mul(uint8_t a, uint8_t b) {
    uint8_t r = 0;
    while (b) {
        if (b & 1) r ^= a;
        uint8_t hi = a & 0x80;
        a <<= 1;
        if (hi) a ^= 0x1B;
        b >>= 1;
    }
    return r;
}
static uint8_t gf_inv(uint8_t a) {
    if (!a) return 0;
    uint8_t r = 1, base = a;
    int e = 254;
    while (e) {
        if (e & 1) r = gf_mul(r, base);
        base = gf_mul(base, base);
        e >>= 1;
    }
    return r;
}
static void aes_init_tables(void) {
    if (aes_tables_done) return;
    for (int i = 0; i < 256; i++) {
        uint8_t inv = gf_inv((uint8_t)i);
        uint8_t s = inv ^ (uint8_t)((inv << 1) | (inv >> 7)) ^
                    (uint8_t)((inv << 2) | (inv >> 6)) ^
                    (uint8_t)((inv << 3) | (inv >> 5)) ^
                    (uint8_t)((inv << 4) | (inv >> 4)) ^ 0x63;
        aes_sbox[i] = s;
        aes_inv_sbox[s] = (uint8_t)i;
    }
    aes_tables_done = 1;
}

typedef struct {
    uint32_t rk[60];            /* round key words (big-endian) */
    int rounds;
} aes_ctx_t;

static uint32_t aes_sub_word(uint32_t w) {
    return ((uint32_t)aes_sbox[(w >> 24) & 0xFF] << 24) |
           ((uint32_t)aes_sbox[(w >> 16) & 0xFF] << 16) |
           ((uint32_t)aes_sbox[(w >> 8) & 0xFF] << 8) |
           (uint32_t)aes_sbox[w & 0xFF];
}
static int aes_key_setup(aes_ctx_t *c, const uint8_t *key, int klen) {
    aes_init_tables();
    int nk;
    if (klen == 16) { nk = 4; c->rounds = 10; }
    else if (klen == 32) { nk = 8; c->rounds = 14; }
    else return -1;
    int total = 4 * (c->rounds + 1);
    for (int i = 0; i < nk; i++)
        c->rk[i] = ((uint32_t)key[4*i] << 24) | ((uint32_t)key[4*i+1] << 16) |
                   ((uint32_t)key[4*i+2] << 8) | key[4*i+3];
    static const uint32_t rcon[10] = {
        0x01000000u, 0x02000000u, 0x04000000u, 0x08000000u, 0x10000000u,
        0x20000000u, 0x40000000u, 0x80000000u, 0x1B000000u, 0x36000000u
    };
    for (int i = nk; i < total; i++) {
        uint32_t t = c->rk[i - 1];
        if (i % nk == 0) t = aes_sub_word((t << 8) | (t >> 24)) ^ rcon[i / nk - 1];
        else if (nk > 6 && i % nk == 4) t = aes_sub_word(t);
        c->rk[i] = c->rk[i - nk] ^ t;
    }
    return 0;
}
static void aes_add_rk(uint8_t s[4][4], const uint32_t *rk) {
    for (int cix = 0; cix < 4; cix++)
        for (int r = 0; r < 4; r++)
            s[r][cix] ^= (uint8_t)(rk[cix] >> (24 - 8 * r));
}
static void aes_ecb_encrypt(const aes_ctx_t *c, const uint8_t in[16], uint8_t out[16]) {
    uint8_t s[4][4];
    for (int i = 0; i < 16; i++) s[i % 4][i / 4] = in[i];
    aes_add_rk(s, c->rk);
    for (int round = 1; round < c->rounds; round++) {
        for (int i = 0; i < 16; i++) s[i % 4][i / 4] = aes_sbox[s[i % 4][i / 4]];
        for (int r = 1; r < 4; r++) {
            uint8_t t[4];
            for (int col = 0; col < 4; col++) t[col] = s[r][(col + r) % 4];
            for (int col = 0; col < 4; col++) s[r][col] = t[col];
        }
        for (int col = 0; col < 4; col++) {
            uint8_t *x = s[0] + 0; (void)x;
            uint8_t a0 = s[0][col], a1 = s[1][col], a2 = s[2][col], a3 = s[3][col];
            s[0][col] = (uint8_t)(gf_mul(a0,2) ^ gf_mul(a1,3) ^ a2 ^ a3);
            s[1][col] = (uint8_t)(a0 ^ gf_mul(a1,2) ^ gf_mul(a2,3) ^ a3);
            s[2][col] = (uint8_t)(a0 ^ a1 ^ gf_mul(a2,2) ^ gf_mul(a3,3));
            s[3][col] = (uint8_t)(gf_mul(a0,3) ^ a1 ^ a2 ^ gf_mul(a3,2));
        }
        aes_add_rk(s, c->rk + 4 * round);
    }
    for (int i = 0; i < 16; i++) s[i % 4][i / 4] = aes_sbox[s[i % 4][i / 4]];
    for (int r = 1; r < 4; r++) {
        uint8_t t[4];
        for (int col = 0; col < 4; col++) t[col] = s[r][(col + r) % 4];
        for (int col = 0; col < 4; col++) s[r][col] = t[col];
    }
    aes_add_rk(s, c->rk + 4 * c->rounds);
    for (int i = 0; i < 16; i++) out[i] = s[i % 4][i / 4];
}
static void aes_ecb_decrypt(const aes_ctx_t *c, const uint8_t in[16], uint8_t out[16]) {
    uint8_t s[4][4];
    for (int i = 0; i < 16; i++) s[i % 4][i / 4] = in[i];
    aes_add_rk(s, c->rk + 4 * c->rounds);
    for (int round = c->rounds - 1; round >= 1; round--) {
        for (int r = 1; r < 4; r++) {
            uint8_t t[4];
            for (int col = 0; col < 4; col++) t[col] = s[r][(col + 4 - r) % 4];
            for (int col = 0; col < 4; col++) s[r][col] = t[col];
        }
        for (int i = 0; i < 16; i++) s[i % 4][i / 4] = aes_inv_sbox[s[i % 4][i / 4]];
        aes_add_rk(s, c->rk + 4 * round);
        for (int col = 0; col < 4; col++) {
            uint8_t a0 = s[0][col], a1 = s[1][col], a2 = s[2][col], a3 = s[3][col];
            s[0][col] = (uint8_t)(gf_mul(a0,14) ^ gf_mul(a1,11) ^ gf_mul(a2,13) ^ gf_mul(a3,9));
            s[1][col] = (uint8_t)(gf_mul(a0,9) ^ gf_mul(a1,14) ^ gf_mul(a2,11) ^ gf_mul(a3,13));
            s[2][col] = (uint8_t)(gf_mul(a0,13) ^ gf_mul(a1,9) ^ gf_mul(a2,14) ^ gf_mul(a3,11));
            s[3][col] = (uint8_t)(gf_mul(a0,11) ^ gf_mul(a1,13) ^ gf_mul(a2,9) ^ gf_mul(a3,14));
        }
    }
    for (int r = 1; r < 4; r++) {
        uint8_t t[4];
        for (int col = 0; col < 4; col++) t[col] = s[r][(col + 4 - r) % 4];
        for (int col = 0; col < 4; col++) s[r][col] = t[col];
    }
    for (int i = 0; i < 16; i++) s[i % 4][i / 4] = aes_inv_sbox[s[i % 4][i / 4]];
    aes_add_rk(s, c->rk);
    for (int i = 0; i < 16; i++) out[i] = s[i % 4][i / 4];
}
static void aes_cbc_encrypt(const uint8_t *key, int klen, const uint8_t iv[16],
                            const uint8_t *in, int len, uint8_t *out) {
    aes_ctx_t c;
    if (aes_key_setup(&c, key, klen) < 0) return;
    uint8_t prev[16];
    memcpy(prev, iv, 16);
    for (int off = 0; off + 16 <= len; off += 16) {
        uint8_t blk[16];
        for (int i = 0; i < 16; i++) blk[i] = in[off + i] ^ prev[i];
        aes_ecb_encrypt(&c, blk, out + off);
        memcpy(prev, out + off, 16);
    }
}
static void aes_cbc_decrypt(const uint8_t *key, int klen, const uint8_t iv[16],
                            const uint8_t *in, int len, uint8_t *out) {
    aes_ctx_t c;
    if (aes_key_setup(&c, key, klen) < 0) return;
    uint8_t prev[16];
    memcpy(prev, iv, 16);
    for (int off = 0; off + 16 <= len; off += 16) {
        uint8_t blk[16];
        aes_ecb_decrypt(&c, in + off, blk);
        for (int i = 0; i < 16; i++) out[off + i] = blk[i] ^ prev[i];
        memcpy(prev, in + off, 16);
    }
}
static void aes_shift_left128(uint8_t x[16], uint8_t msb_out) {
    /* Left-shift the big-endian 128-bit value: each byte receives
     * the carry from the next-less-significant byte, so iterate
     * from the LSB (x[15]) up to the MSB (x[0]). (The previous
     * forward iteration shifted the wrong way, making every CMAC
     * in this file differ from SP 800-38B; the two hard-coded
     * vectors in test_sdd_secelem_aes_cmac_vectors were regenerated
     * from the standard when this was fixed.) */
    uint32_t carry = 0;
    for (int i = 15; i >= 0; i--) {
        uint32_t nc = x[i] >> 7;
        x[i] = (uint8_t)((x[i] << 1) | carry);
        carry = nc;
    }
    msb_out = (uint8_t)carry;
    (void)msb_out;
}
/* NIST SP 800-38B CMAC over the streamed message (subject block +
 * frame bytes are appended by callers as one logical message). */
static void aes_cmac(const uint8_t *key, int klen, const uint8_t *msg, int len,
                     uint8_t out16[16]) {
    aes_ctx_t c;
    if (aes_key_setup(&c, key, klen) < 0) { memset(out16, 0, 16); return; }
    uint8_t zero[16] = {0}, L[16], K1[16], K2[16], X[16] = {0};
    aes_ecb_encrypt(&c, zero, L);
    memcpy(K1, L, 16);
    {
        uint8_t msb = K1[0] >> 7;   /* capture BEFORE shifting */
        aes_shift_left128(K1, msb);
        if (msb) K1[15] ^= 0x87;
        memcpy(K2, K1, 16);
        msb = K2[0] >> 7;           /* K1's MSB after its shift */
        aes_shift_left128(K2, msb);
        if (msb) K2[15] ^= 0x87;
    }
    int full = len > 0 && (len % 16) == 0;
    int nblocks = full ? len / 16 : len / 16 + 1;
    for (int b = 0; b < nblocks; b++) {
        uint8_t block[16];
        const uint8_t *src = msg + b * 16;
        int rem = len - b * 16;
        uint8_t m[16];
        if (b == nblocks - 1 && !full) {
            memset(m, 0, 16);
            memcpy(m, src, rem);
            m[rem] = 0x80;
            for (int i = 0; i < 16; i++) block[i] = m[i] ^ K2[i];
        } else {
            memcpy(m, src, 16);
            for (int i = 0; i < 16; i++) block[i] = m[i] ^ (b == nblocks - 1 ? K1[i] : 0);
        }
        for (int i = 0; i < 16; i++) X[i] ^= block[i];
        aes_ecb_encrypt(&c, X, X);
    }
    memcpy(out16, X, 16);
}

static void se_hmac_sha256(const uint8_t *key, int klen,
                           const uint8_t *msg, int mlen, uint8_t out[32]);
static int se_aes_kw_wrap(const uint8_t *kek, int klen, const uint8_t *in,
                          int len, uint8_t *out);
/* Test hooks (host-side crypto for suite session clients). */
int sdd_secelem_test_aes_ecb(const uint8_t *key, int klen, const uint8_t in[16],
                             uint8_t out[16], int decrypt) {
    aes_ctx_t c;
    if (!key || !in || !out || aes_key_setup(&c, key, klen) < 0) return 0;
    if (decrypt) aes_ecb_decrypt(&c, in, out);
    else aes_ecb_encrypt(&c, in, out);
    return 1;
}
int sdd_secelem_test_aes_cmac(const uint8_t *key, int klen, const uint8_t *msg,
                              int len, uint8_t out[16]) {
    if (!key || !out || len < 0 || aes_key_setup(&(aes_ctx_t){0}, key, klen) < 0)
        return 0;
    aes_cmac(key, klen, msg, len, out);
    return 1;
}
int sdd_secelem_test_hmac_sha256(const uint8_t *key, int klen, const uint8_t *msg,
                                 int len, uint8_t out[32]) {
    if (!key || !out || len < 0) return 0;
    se_hmac_sha256(key, klen, msg, len, out);
    return 1;
}
int sdd_secelem_test_aes_kw_wrap(const uint8_t *key, int klen, const uint8_t *in,
                                 int len, uint8_t *out) {
    if (!key || !in || !out || len < 0) return 0;
    return se_aes_kw_wrap(key, klen, in, len, out);
}
/* Host-side P-256 helpers for suite signer/ECDH clients (in-tree se256
 * core; sign() draws its ECDSA nonce from a fresh OS-seeded DRBG, so
 * signatures differ per call like a real host signer). */
int sdd_secelem_test_p256_pubkey(const uint8_t priv[32], uint8_t pub[64]) {
    se256_t p;
    if (!priv || !pub) return 0;
    se256_from_be(&p, priv);
    se256_make_pubkey(&p, pub);
    return 1;
}
int sdd_secelem_test_p256_sign(const uint8_t priv[32], const uint8_t digest[32],
                               uint8_t sig[64]) {
    se256_t p;
    se_rng_t rng;
    if (!priv || !digest || !sig) return 0;
    se256_from_be(&p, priv);
    se_rng_seed(&rng);
    return se256_ecdsa_sign(&p, digest, &rng, sig);
}
int sdd_secelem_test_p256_ecdh(const uint8_t priv[32], const uint8_t peer_pub[64],
                               uint8_t secret[32]) {
    se256_t p;
    if (!priv || !peer_pub || !secret) return 0;
    se256_from_be(&p, priv);
    return se256_ecdh(&p, peer_pub, secret);
}

/* ================================================================== */
/* ATECC608A (I2C)                                                     */
/* ================================================================== */

#define ATECC_PKT_MAX 512
#define ATECC_ZONE_CFG_SIZE 128
#define ATECC_ZONE_DATA_SIZE 1208
#define ATECC_OTP_SIZE 64

typedef struct {
    uint8_t priv[32];   /* ECC private scalar, big-endian */
    uint8_t pub[64];    /* ECC public key X||Y, big-endian */
    int valid;
} atecc_slot_t;

typedef struct {
    uint8_t tx[ATECC_PKT_MAX];
    int tx_len;
    uint8_t rx[ATECC_PKT_MAX];
    int rx_len;
    int rx_pos;
    uint8_t config[ATECC_ZONE_CFG_SIZE];
    uint8_t data[ATECC_ZONE_DATA_SIZE];   /* 1208B with per-slot regions */
    uint8_t otp[ATECC_OTP_SIZE];
    atecc_slot_t slots[16];     /* ECC slots (modelled subset) */
    uint8_t tempkey[32];        /* Nonce/GenDig TempKey */
    int tempkey_valid;
    se_rng_t rng;
} atecc_state_t;

/* Wire KeyId (Param2) carries the slot number in its low byte
 * (cf. AES Param2=0x0008 for slot 8); values >15 are invalid. */
static atecc_slot_t *atecc_get_slot(atecc_state_t *s, uint16_t keyid) {
    if (keyid > 15) return NULL;
    return &s->slots[keyid];
}

static void atecc_gen_slot(atecc_state_t *s, atecc_slot_t *sl) {
    se256_t priv;
    se256_rand_scalar(&s->rng, &priv);
    se256_to_be(&priv, sl->priv);
    se256_make_pubkey(&priv, sl->pub);
    sl->valid = 1;
}

/* Config-zone policy words (datasheet offsets): SlotConfig at
 * bytes 20..51, KeyConfig at 96..127, lock bytes 86 (LockValue) /
 * 87 (LockConfig), SlotLocked bits at 88..89 (1 = unlocked). */
static uint16_t atecc_cfg16(atecc_state_t *s, int off) {
    return (uint16_t)s->config[off] | ((uint16_t)s->config[off + 1] << 8);
}
static uint16_t atecc_keyconfig(atecc_state_t *s, int slot) {
    return atecc_cfg16(s, 96 + slot * 2);
}
static uint16_t atecc_slotconfig(atecc_state_t *s, int slot) {
    return atecc_cfg16(s, 20 + slot * 2);
}
static int atecc_slot_locked(atecc_state_t *s, int slot) {
    return !(atecc_cfg16(s, 88) & (1u << slot));
}
static int atecc_cfg_locked(atecc_state_t *s) { return s->config[87] != 0x55; }
static int atecc_data_locked(atecc_state_t *s) { return s->config[86] != 0x55; }
#define ATECC_KC_PRIVATE   0x0001u
#define ATECC_KC_PUB_INFO  0x0002u
#define ATECC_KC_TYPE(kc)  (((kc) >> 2) & 0x7u)   /* 4=P256, 6=AES, 7=non-ECC */
#define ATECC_KC_LOCKABLE  0x0020u
#define ATECC_SC_EXT_SIG   0x0001u
#define ATECC_SC_INT_SIG   0x0002u
#define ATECC_SC_ECDH      0x0004u
#define ATECC_SC_GEN_KEY   0x0100u
#define ATECC_SC_PRIV_WR   0x0200u
#define ATECC_SC_IS_SECRET 0x0080u
#define ATECC_SC_WRITE_CFG(sc) (((sc) >> 12) & 0xFu)
static void atecc_slot_region(int slot, int *off, int *sz) {
    if (slot < 8) { *off = slot * 36; *sz = 36; }
    else if (slot == 8) { *off = 288; *sz = 416; }
    else { *off = 704 + (slot - 9) * 72; *sz = 72; }
}
static int atecc_slot_at_offset(int off) {
    for (int slot = 0; slot < 16; slot++) {
        int soff, ssz;
        atecc_slot_region(slot, &soff, &ssz);
        if (off >= soff && off < soff + ssz) return slot;
    }
    return -1;
}
/* Continuous serial number byte (config[0:3] || config[8:12] || ...). */
static uint8_t atecc_snc(atecc_state_t *s, int idx) {
    return idx < 4 ? s->config[idx] : s->config[idx + 4];
}
/* TempKey derivation input tail shared by GenDig/Write-MAC:
 * SNcont[8] || SNcont[0:1] || 25 zero bytes. */
static int atecc_mac_tail(atecc_state_t *s, uint8_t *out) {
    int n = 0;
    out[n++] = atecc_snc(s, 8);
    out[n++] = atecc_snc(s, 0);
    out[n++] = atecc_snc(s, 1);
    memset(out + n, 0, 25);
    return n + 25;
}

static void atecc_respond_status(atecc_state_t *s, const uint8_t *data, int dlen) {
    /* Success response: [count][0x00][data...][crc lo][crc hi] */
    s->rx[0] = (uint8_t)(1 + 1 + dlen + 2);
    s->rx[1] = 0x00;
    if (dlen > 0) memcpy(&s->rx[2], data, (size_t)dlen);
    uint16_t crc = crc16_8005(s->rx + 1, 1 + dlen);
    s->rx[2 + dlen] = (uint8_t)(crc & 0xFF);
    s->rx[3 + dlen] = (uint8_t)(crc >> 8);
    s->rx_len = 4 + dlen;
    s->rx_pos = 0;
}

static void atecc_respond_error(atecc_state_t *s, uint8_t code) {
    /* Error responses are a single status byte (no count/CRC). */
    s->rx[0] = code;
    s->rx_len = 1;
    s->rx_pos = 0;
}

static void atecc_process(atecc_state_t *s) {
    uint8_t *p = s->tx;
    int len = s->tx_len;
    s->rx_len = 0;
    if (len < 7 || p[0] != len) { atecc_respond_error(s, 0x03); return; }
    uint16_t want = crc16_8005(p, len - 2);
    uint16_t got = (uint16_t)p[len - 2] | ((uint16_t)p[len - 1] << 8);
    if (want != got) { atecc_respond_error(s, 0x03); return; }

    uint8_t op = p[1];
    uint8_t p1 = p[2];
    uint16_t p2 = (uint16_t)p[3] | ((uint16_t)p[4] << 8);
    const uint8_t *data = p + 5;
    int dlen = len - 7;

    switch (op) {
    case 0x30: { /* INFO: device revision from config bytes 4..7 */
        atecc_respond_status(s, s->config + 4, 4);
        break;
    }
    case 0x1B: { /* RANDOM: 32 DRBG bytes */
        uint8_t out[32];
        for (int i = 0; i < 32; i += 4) {
            uint32_t v = rng_next(&s->rng);
            memcpy(out + i, &v, 4);
        }
        atecc_respond_status(s, out, 32);
        break;
    }
    case 0x02: { /* READ zone (32-byte model). Param1 zone field
                  * (bits1:0): 0=config, 1=OTP, 2=data; bit7 set by
                  * hosts for 32-byte reads (ignored by this model).
                  * Private-key regions read back zeroed (key material
                  * is never exposed); secret generic slots likewise. */
        uint8_t zone = p1 & 0x03;
        uint32_t off = (uint32_t)p2 * 4u;
        uint8_t out[32];
        memset(out, 0xFF, sizeof(out));
        if (zone == 0 && off < ATECC_ZONE_CFG_SIZE) {
            memcpy(out, s->config + off, 32);
        } else if (zone == 1 && off < ATECC_OTP_SIZE) {
            memcpy(out, s->otp + off, 32);
        } else if (zone == 2 && off < ATECC_ZONE_DATA_SIZE) {
            memcpy(out, s->data + off, 32);
            for (int slot = 0; slot < 16; slot++) {
                int soff, ssz;
                atecc_slot_region(slot, &soff, &ssz);
                int lo = (int)off, hi = (int)off + 32;
                if (hi <= soff || lo >= soff + ssz) continue;
                uint16_t kc = atecc_keyconfig(s, slot);
                uint16_t sc = atecc_slotconfig(s, slot);
                int mlo = lo < soff ? soff : lo;
                int mhi = hi < soff + ssz ? hi : soff + ssz;
                if (kc & ATECC_KC_PRIVATE) {
                    /* first 32 bytes of an ECC slot hold the key */
                    int kend = soff + 32;
                    if (mhi > kend) mhi = kend;
                } else if (!(sc & ATECC_SC_IS_SECRET)) {
                    continue;
                }
                for (int a = mlo; a < mhi; a++) out[a - (int)off] = 0x00;
            }
        }
        atecc_respond_status(s, out, 32);
        break;
    }
    case 0x12: { /* WRITE zone (same encoding as READ). Bit6 of
                  * Param1 = encrypted write (TempKey XOR + SHA256
                  * auth MAC appended, 32B blocks, data zone locked).
                  * MAC construction verified against Microchip
                  * cryptoauthlib atcah_write_auth_mac (lib/host/
                  * atca_host.c): SHA256(TempKey || opcode 0x12 ||
                  * Param1 || Param2 LE || SN[8] || SN[0:1] || 25 zero
                  * bytes || plaintext), ciphertext = plaintext^TempKey.
                  * Clear-write policy: locked zones reject; config
                  * factory bytes [0,16) reject the whole write;
                  * SlotLocked bytes are read-only; data writes
                  * touching a private-key slot, a WRITE_CONFIG=7
                  * (encrypted-only) slot, or a Never slot are
                  * rejected; OTP writes AND into storage. */
        uint8_t zone = p1 & 0x03;
        uint32_t off = (uint32_t)p2 * 4u;
        if (p1 & 0x40) {  /* encrypted write (data zone only) */
            uint8_t plain[32];
            int slot = atecc_slot_at_offset((int)off);
            if (zone != 2 || dlen < 64) { atecc_respond_error(s, 0x03); break; }
            if (!s->tempkey_valid || !atecc_data_locked(s) || slot < 0 ||
                off + 32 > ATECC_ZONE_DATA_SIZE ||
                ATECC_SC_WRITE_CFG(atecc_slotconfig(s, slot)) != 7) {
                atecc_respond_error(s, 0x0F);
                break;
            }
            for (int i = 0; i < 32; i++) plain[i] = data[i] ^ s->tempkey[i];
            {
                uint8_t macin[96];
                int n = 0;
                memcpy(macin + n, s->tempkey, 32); n += 32;
                macin[n++] = 0x12;
                macin[n++] = p1;
                macin[n++] = (uint8_t)p2;
                macin[n++] = (uint8_t)(p2 >> 8);
                n += atecc_mac_tail(s, macin + n);
                memcpy(macin + n, plain, 32); n += 32;
                uint8_t expect[32];
                secureboot_sha256(macin, (size_t)n, expect);
                if (memcmp(expect, data + 32, 32) != 0) {
                    atecc_respond_error(s, 0x01);   /* MAC miscompare */
                    break;
                }
            }
            memcpy(s->data + off, plain, 32);
            atecc_respond_status(s, NULL, 0);
            break;
        }
        if ((zone == 0 && atecc_cfg_locked(s)) ||
            ((zone == 1 || zone == 2) && atecc_data_locked(s))) {
            atecc_respond_error(s, 0x0F);
            break;
        }
        if (zone == 0) {
            if (off < 16 && dlen > 0) { atecc_respond_error(s, 0x0F); break; }
            for (int i = 0; i < dlen; i++) {
                uint32_t pos = off + (uint32_t)i;
                if (pos >= ATECC_ZONE_CFG_SIZE) break;
                if (pos >= 88 && pos < 90) continue;  /* SlotLocked R/O */
                s->config[pos] = data[i];
            }
            atecc_respond_status(s, NULL, 0);
            break;
        }
        if (zone == 1) {
            for (int i = 0; i < dlen; i++) {
                uint32_t pos = off + (uint32_t)i;
                if (pos >= ATECC_OTP_SIZE) break;
                s->otp[pos] &= data[i];
            }
            atecc_respond_status(s, NULL, 0);
            break;
        }
        {   /* data zone */
            int reject = 0;
            for (int slot = 0; slot < 16 && !reject; slot++) {
                int soff, ssz;
                atecc_slot_region(slot, &soff, &ssz);
                if ((int)off + dlen <= soff || (int)off >= soff + ssz) continue;
                uint16_t kc = atecc_keyconfig(s, slot);
                uint16_t sc = atecc_slotconfig(s, slot);
                /* Clear writes only where WRITE_CONFIG == 0 (Always);
                 * 7 = encrypted-only, 4 = Never, others unsupported. */
                if ((kc & ATECC_KC_PRIVATE) || ATECC_SC_WRITE_CFG(sc) != 0)
                    reject = 1;
            }
            if (reject || off >= ATECC_ZONE_DATA_SIZE) {
                atecc_respond_error(s, 0x0F);
                break;
            }
            int room = ATECC_ZONE_DATA_SIZE - (int)off;
            memcpy(s->data + off, data, (size_t)(dlen < room ? dlen : room));
            atecc_respond_status(s, NULL, 0);
            break;
        }
    }
    case 0x47: { /* SHA: real SHA-256 over the packet data (single-shot) */
        uint8_t out[32];
        secureboot_sha256(data, (size_t)dlen, out);
        atecc_respond_status(s, out, 32);
        break;
    }
    case 0x40: { /* GenKey into slot Param2. Param1 mode[1:0]:
                  * 0=generate priv+pub (return pub), 1=generate priv
                  * only, 2=pubkey only from existing priv. Policy from
                  * KeyConfig/SlotConfig words + SlotLocked bits. */
        atecc_slot_t *sl = atecc_get_slot(s, p2);
        uint8_t mode = p1 & 0x03;
        if (!sl || mode > 2) { atecc_respond_error(s, 0x0F); break; }
        {
            uint16_t kc = atecc_keyconfig(s, (int)(p2 & 0xFF));
            uint16_t sc = atecc_slotconfig(s, (int)(p2 & 0xFF));
            int is_ecc = (kc & ATECC_KC_PRIVATE) && ATECC_KC_TYPE(kc) == 4;
            if (mode == 2) {
                se256_t priv;
                if (!is_ecc || !sl->valid ||
                    !(kc & ATECC_KC_PUB_INFO) && !(sc & ATECC_SC_GEN_KEY)) {
                    atecc_respond_error(s, 0x0F);
                    break;
                }
                se256_from_be(&priv, sl->priv);
                se256_make_pubkey(&priv, sl->pub);
                atecc_respond_status(s, sl->pub, 64);
                break;
            }
            if (!is_ecc || !(sc & ATECC_SC_GEN_KEY) ||
                atecc_slot_locked(s, (int)(p2 & 0xFF))) {
                atecc_respond_error(s, 0x0F);
                break;
            }
        }
        atecc_gen_slot(s, sl);
        if (mode == 1) atecc_respond_status(s, NULL, 0);
        else atecc_respond_status(s, sl->pub, 64);
        break;
    }
    case 0x41: { /* Sign: slot Param2, external 32-byte digest in data
                  * (zero-padded if short), real ECDSA P-256.
                  * Requires KeyConfig PRIVATE+P256 and SlotConfig
                  * EXT_SIG. */
        atecc_slot_t *sl = atecc_get_slot(s, p2);
        se256_t priv;
        uint8_t digest[32] = {0};
        uint8_t sig[64];
        uint16_t kc = sl ? atecc_keyconfig(s, (int)(p2 & 0xFF)) : 0;
        uint16_t sc = sl ? atecc_slotconfig(s, (int)(p2 & 0xFF)) : 0;
        if (!sl || !sl->valid || !(kc & ATECC_KC_PRIVATE) ||
            ATECC_KC_TYPE(kc) != 4 || !(sc & ATECC_SC_EXT_SIG)) {
            atecc_respond_error(s, 0x0F);
            break;
        }
        memcpy(digest, data, dlen < 32 ? (size_t)dlen : 32u);
        se256_from_be(&priv, sl->priv);
        if (!se256_ecdsa_sign(&priv, digest, &s->rng, sig))
            atecc_respond_error(s, 0x0F);
        else
            atecc_respond_status(s, sig, 64);
        break;
    }
    case 0x43: { /* ECDH: slot Param2, data = peer public key (64B BE).
                  * Requires SlotConfig ECDH bit. */
        atecc_slot_t *sl = atecc_get_slot(s, p2);
        se256_t priv;
        uint8_t secret[32];
        uint16_t kc = sl ? atecc_keyconfig(s, (int)(p2 & 0xFF)) : 0;
        uint16_t sc = sl ? atecc_slotconfig(s, (int)(p2 & 0xFF)) : 0;
        if (!sl || !sl->valid || dlen < 64 || !(kc & ATECC_KC_PRIVATE) ||
            ATECC_KC_TYPE(kc) != 4 || !(sc & ATECC_SC_ECDH)) {
            atecc_respond_error(s, 0x0F);
            break;
        }
        se256_from_be(&priv, sl->priv);
        if (!se256_ecdh(&priv, data, secret))
            atecc_respond_error(s, 0x0F);
        else
            atecc_respond_status(s, secret, 32);
        break;
    }
    case 0x45: { /* Verify (external digest+signature model): slot
                  * Param2 selects the stored public key; data =
                  * digest(32) || signature(64). Single-byte response:
                  * 0x00 valid, 0x01 miscompare (datasheet codes). */
        atecc_slot_t *sl = atecc_get_slot(s, p2);
        if (!sl || !sl->valid || dlen < 96) { atecc_respond_error(s, 0x0F); break; }
        {
            int ok = se256_ecdsa_verify(sl->pub, data, data + 32);
            atecc_respond_error(s, ok ? 0x00 : 0x01);
        }
        break;
    }
    case 0x46: { /* PrivWrite: slot Param2, data = 32B private scalar
                  * (clear-write model). Requires SlotConfig
                  * PRIV_WRITE and an unlocked ECC private slot. */
        atecc_slot_t *sl = atecc_get_slot(s, p2);
        uint16_t kc = sl ? atecc_keyconfig(s, (int)(p2 & 0xFF)) : 0;
        uint16_t sc = sl ? atecc_slotconfig(s, (int)(p2 & 0xFF)) : 0;
        se256_t priv;
        if (!sl || dlen < 32 || !(kc & ATECC_KC_PRIVATE) ||
            ATECC_KC_TYPE(kc) != 4 || !(sc & ATECC_SC_PRIV_WR) ||
            atecc_slot_locked(s, (int)(p2 & 0xFF))) {
            atecc_respond_error(s, dlen < 32 ? 0x03 : 0x0F);
            break;
        }
        memcpy(sl->priv, data, 32);
        se256_from_be(&priv, sl->priv);
        se256_make_pubkey(&priv, sl->pub);
        sl->valid = 1;
        atecc_respond_status(s, NULL, 0);
        break;
    }
    case 0x51: { /* AES: slot Param2 must be KeyType 6 (AES-128).
                  * Param1 bit0: 0=encrypt, 1=decrypt single block.
                  * Key = first 16 bytes of the slot's data region. */
        atecc_slot_t *sl = atecc_get_slot(s, p2);
        uint16_t kc = sl ? atecc_keyconfig(s, (int)(p2 & 0xFF)) : 0;
        if (!sl || ATECC_KC_TYPE(kc) != 6 || dlen < 16) {
            atecc_respond_error(s, dlen < 16 ? 0x03 : 0x0F);
            break;
        }
        {
            int soff, ssz;
            atecc_slot_region((int)(p2 & 0xFF), &soff, &ssz);
            aes_ctx_t ac;
            uint8_t out[16];
            if (aes_key_setup(&ac, s->data + soff, 16) < 0) {
                atecc_respond_error(s, 0x0F);
                break;
            }
            if (p1 & 0x01) aes_ecb_decrypt(&ac, data, out);
            else aes_ecb_encrypt(&ac, data, out);
            atecc_respond_status(s, out, 16);
            break;
        }
    }
    case 0x16: { /* NONCE: Param1 mode[1:0] (0=seed update,
                  * 1=no-seed update, 3=passthrough to TempKey);
                  * target bits[7:6] must be 0 (TempKey) in this model.
                  * Seed modes: TempKey = SHA256(rand_out || num_in(20)
                  * || 0x16 || mode || 0x00), rand_out returned. */
        uint8_t mode = p1 & 0x03;
        if (p1 & 0xC0) { atecc_respond_error(s, 0x0F); break; }
        if (mode == 0 || mode == 1) {
            uint8_t rnd[32];
            uint8_t buf[55];
            if (dlen < 20) { atecc_respond_error(s, 0x03); break; }
            for (int i = 0; i < 32; i += 4) {
                uint32_t v = rng_next(&s->rng);
                memcpy(rnd + i, &v, 4);
            }
            memcpy(buf, rnd, 32);
            memcpy(buf + 32, data, 20);
            buf[52] = 0x16; buf[53] = p1; buf[54] = 0x00;
            secureboot_sha256(buf, sizeof(buf), s->tempkey);
            s->tempkey_valid = 1;
            atecc_respond_status(s, rnd, 32);
        } else if (mode == 3) {
            if (dlen < 32) { atecc_respond_error(s, 0x03); break; }
            memcpy(s->tempkey, data, 32);
            s->tempkey_valid = 1;
            atecc_respond_status(s, NULL, 0);
        } else {
            atecc_respond_error(s, 0x0F);   /* mode 2: session key (ECC204) */
        }
        break;
    }
    case 0x15: { /* GENDIG: Param1 zone mode (0=config block, 2=data
                  * slot, 3=shared nonce), Param2 keyid. Derives the
                  * new TempKey per the host-mirror SHA256 format:
                  * inputKey || opcode||zone||keyid(LE, or lo+0 for
                  * shared) || SNcont[8,0:1] || 25 zeros || TempKey. */
        uint8_t zmode = p1;
        uint8_t buf[96];
        int n = 0;
        if (zmode == 2 || zmode == 0) {
            int slot = (int)(p2 & 0xFF);
            const uint8_t *stored;
            uint8_t stored_buf[32];
            atecc_slot_t *sl;
            if (zmode == 2) {
                if (p2 > 15) { atecc_respond_error(s, 0x0F); break; }
                sl = &s->slots[slot];
                int soff, ssz;
                atecc_slot_region(slot, &soff, &ssz);
                if (sl->valid && (atecc_keyconfig(s, slot) & ATECC_KC_PRIVATE))
                    memcpy(stored_buf, sl->priv, 32);
                else
                    memcpy(stored_buf, s->data + soff, 32);
                stored = stored_buf;
            } else {
                stored = s->config + (p2 & 3) * 32;   /* config block */
            }
            memcpy(buf + n, stored, 32); n += 32;
            if (zmode == 2 && (atecc_slotconfig(s, slot == 15 ? 15 : slot) & 0x0010u)) {
                /* NoMac slot: opcode/params come from OtherData */
                if (dlen < 4) { atecc_respond_error(s, 0x03); break; }
                memcpy(buf + n, data, 4); n += 4;
            } else {
                buf[n++] = 0x15;
                buf[n++] = zmode;
                buf[n++] = (uint8_t)p2;
                buf[n++] = (uint8_t)(p2 >> 8);
            }
            n += atecc_mac_tail(s, buf + n);
            memcpy(buf + n, s->tempkey, 32); n += 32;
        } else if (zmode == 3) {  /* shared nonce */
            const uint8_t *input_key;
            const uint8_t *tail_src;
            if (p2 & 0x8000) {
                input_key = s->tempkey;
                if (dlen < 32) { atecc_respond_error(s, 0x03); break; }
                tail_src = data;
            } else {
                if (dlen < 32) { atecc_respond_error(s, 0x03); break; }
                input_key = data;
                tail_src = s->tempkey;
            }
            memcpy(buf + n, input_key, 32); n += 32;
            buf[n++] = 0x15;
            buf[n++] = zmode;
            buf[n++] = (uint8_t)p2;
            buf[n++] = 0x00;
            n += atecc_mac_tail(s, buf + n);
            memcpy(buf + n, tail_src, 32); n += 32;
        } else {
            atecc_respond_error(s, 0x0F);
            break;
        }
        secureboot_sha256(buf, (size_t)n, s->tempkey);
        s->tempkey_valid = 1;
        atecc_respond_status(s, NULL, 0);
        break;
    }
    case 0x17: { /* LOCK: Param1 bit7 = CRC-skip (ignored here);
                  * bits[1:0]: 0=config, 1=data/OTP, 2=slots, 3=both
                  * zones. Fuses: lock bytes 86/87 leave 0x55 and
                  * lockable slots lose their SlotLocked bits. */
        uint8_t zone = p1 & 0x03;
        if (zone == 0 || zone == 3) s->config[87] = 0x00;
        if (zone == 1 || zone == 3) s->config[86] = 0x00;
        if (zone == 2) {
            uint16_t w = atecc_cfg16(s, 88);
            for (int slot = 0; slot < 16; slot++)
                if (atecc_keyconfig(s, slot) & ATECC_KC_LOCKABLE)
                    w &= (uint16_t)~(1u << slot);
            s->config[88] = (uint8_t)w;
            s->config[89] = (uint8_t)(w >> 8);
        }
        atecc_respond_status(s, NULL, 0);
        break;
    }
    default:
        atecc_respond_error(s, 0xFF);
        break;
    }
}

static int atecc_i2c_write(void *ctx, uint8_t data) {
    atecc_state_t *s = (atecc_state_t *)ctx;
    if (s->tx_len < ATECC_PKT_MAX) s->tx[s->tx_len++] = data;
    return 1;
}

static uint8_t atecc_i2c_read(void *ctx) {
    atecc_state_t *s = (atecc_state_t *)ctx;
    if (s->rx_pos < s->rx_len) return s->rx[s->rx_pos++];
    return 0xFF;
}

static void atecc_i2c_stop(void *ctx) {
    atecc_state_t *s = (atecc_state_t *)ctx;
    if (s->tx_len > 0) {
        atecc_process(s);
        s->tx_len = 0;
    }
}

static void atecc_cleanup(void *ctx) { free(ctx); }

int sdd_create_atecc608(int i2c_bus, int i2c_addr) {
    atecc_state_t *s = (atecc_state_t *)calloc(1, sizeof(*s));
    if (!s) return -1;
    se_rng_seed(&s->rng);
    /* Config zone factory state (datasheet offsets): serial in
     * [0:3]+[8:12] (bytes0-1 = 0x01,0x23), revision [4:7], I2C
     * address byte 16, SlotConfig[16] at 20, lock bytes 86/87 =
     * 0x55 (unlocked), SlotLocked bits 88-89 all set (unlocked),
     * KeyConfig[16] at 96: slots 0-7 ECC private (0x0037), slots
     * 8-15 generic (0x003C). OTP zone erased (0xFF). */
    s->config[0] = 0x01; s->config[1] = 0x23;
    s->config[2] = (uint8_t)rng_next(&s->rng);
    s->config[3] = (uint8_t)rng_next(&s->rng);
    s->config[4] = 0x01; s->config[5] = 0x50; s->config[6] = 0x0A; s->config[7] = 0x00;
    for (int i = 8; i <= 12; i++) s->config[i] = (uint8_t)rng_next(&s->rng);
    s->config[16] = 0xC0;
    for (int i = 0; i < 16; i++) {
        uint16_t sc = i < 8 ? 0x0107u : 0x0000u;  /* EXT/INT_SIG|ECDH|GEN_KEY */
        uint16_t kc = i < 8 ? 0x0033u : 0x003Cu;  /* PRIV|PUB|TYPE(4)<<2|LOCKABLE */
        s->config[20 + i * 2] = (uint8_t)sc;
        s->config[21 + i * 2] = (uint8_t)(sc >> 8);
        s->config[96 + i * 2] = (uint8_t)kc;
        s->config[97 + i * 2] = (uint8_t)(kc >> 8);
    }
    s->config[86] = 0x55; s->config[87] = 0x55;
    s->config[88] = 0xFF; s->config[89] = 0xFF;
    memset(s->otp, 0xFF, sizeof(s->otp));
    atecc_gen_slot(s, &s->slots[0]);   /* provisioned slot-0 keypair */
    sdd_device_t dev;
    memset(&dev, 0, sizeof(dev));
    strncpy(dev.name, "atecc608", sizeof(dev.name) - 1);
    dev.i2c_bus = i2c_bus;
    dev.i2c_addr = i2c_addr;
    dev.i2c_write = atecc_i2c_write;
    dev.i2c_read = atecc_i2c_read;
    dev.i2c_stop = atecc_i2c_stop;
    dev.spi_bus = -1;
    dev.cleanup = atecc_cleanup;
    dev.ctx = s;
    return sdd_register(&dev);
}

/* SHA-512 K constants and SHA-384/512 IVs: fractional parts of
 * cube/square roots of the first primes, computed exactly with
 * integer arithmetic (floor(p * 2^192)^(1/3) mod 2^64 etc.).
 * Generated at runtime via long double they are off by a few ulp
 * in most entries, so the exact values are tabulated here. */
static const uint64_t sha512_k[80] = {
    0x428a2f98d728ae22ULL,0x7137449123ef65cdULL,0xb5c0fbcfec4d3b2fULL,0xe9b5dba58189dbbcULL,
    0x3956c25bf348b538ULL,0x59f111f1b605d019ULL,0x923f82a4af194f9bULL,0xab1c5ed5da6d8118ULL,
    0xd807aa98a3030242ULL,0x12835b0145706fbeULL,0x243185be4ee4b28cULL,0x550c7dc3d5ffb4e2ULL,
    0x72be5d74f27b896fULL,0x80deb1fe3b1696b1ULL,0x9bdc06a725c71235ULL,0xc19bf174cf692694ULL,
    0xe49b69c19ef14ad2ULL,0xefbe4786384f25e3ULL,0x0fc19dc68b8cd5b5ULL,0x240ca1cc77ac9c65ULL,
    0x2de92c6f592b0275ULL,0x4a7484aa6ea6e483ULL,0x5cb0a9dcbd41fbd4ULL,0x76f988da831153b5ULL,
    0x983e5152ee66dfabULL,0xa831c66d2db43210ULL,0xb00327c898fb213fULL,0xbf597fc7beef0ee4ULL,
    0xc6e00bf33da88fc2ULL,0xd5a79147930aa725ULL,0x06ca6351e003826fULL,0x142929670a0e6e70ULL,
    0x27b70a8546d22ffcULL,0x2e1b21385c26c926ULL,0x4d2c6dfc5ac42aedULL,0x53380d139d95b3dfULL,
    0x650a73548baf63deULL,0x766a0abb3c77b2a8ULL,0x81c2c92e47edaee6ULL,0x92722c851482353bULL,
    0xa2bfe8a14cf10364ULL,0xa81a664bbc423001ULL,0xc24b8b70d0f89791ULL,0xc76c51a30654be30ULL,
    0xd192e819d6ef5218ULL,0xd69906245565a910ULL,0xf40e35855771202aULL,0x106aa07032bbd1b8ULL,
    0x19a4c116b8d2d0c8ULL,0x1e376c085141ab53ULL,0x2748774cdf8eeb99ULL,0x34b0bcb5e19b48a8ULL,
    0x391c0cb3c5c95a63ULL,0x4ed8aa4ae3418acbULL,0x5b9cca4f7763e373ULL,0x682e6ff3d6b2b8a3ULL,
    0x748f82ee5defb2fcULL,0x78a5636f43172f60ULL,0x84c87814a1f0ab72ULL,0x8cc702081a6439ecULL,
    0x90befffa23631e28ULL,0xa4506cebde82bde9ULL,0xbef9a3f7b2c67915ULL,0xc67178f2e372532bULL,
    0xca273eceea26619cULL,0xd186b8c721c0c207ULL,0xeada7dd6cde0eb1eULL,0xf57d4f7fee6ed178ULL,
    0x06f067aa72176fbaULL,0x0a637dc5a2c898a6ULL,0x113f9804bef90daeULL,0x1b710b35131c471bULL,
    0x28db77f523047d84ULL,0x32caab7b40c72493ULL,0x3c9ebe0a15c9bebcULL,0x431d67c49c100d4cULL,
    0x4cc5d4becb3e42b6ULL,0x597f299cfc657e2aULL,0x5fcb6fab3ad6faecULL,0x6c44198c4a475817ULL};
static const uint64_t sha512_h0_512[8] = {
    0x6a09e667f3bcc908ULL,0xbb67ae8584caa73bULL,0x3c6ef372fe94f82bULL,0xa54ff53a5f1d36f1ULL,
    0x510e527fade682d1ULL,0x9b05688c2b3e6c1fULL,0x1f83d9abfb41bd6bULL,0x5be0cd19137e2179ULL};
static const uint64_t sha512_h0_384[8] = {
    0xcbbb9d5dc1059ed8ULL,0x629a292a367cd507ULL,0x9159015a3070dd17ULL,0x152fecd8f70e5939ULL,
    0x67332667ffc00b31ULL,0x8eb44a8768581511ULL,0xdb0c2e0d64f98fa7ULL,0x47b5481dbefa4fa4ULL};
#define ROTR64(x, n) (((x) >> (n)) | ((x) << (64 - (n))))
static void sha512_block(const uint64_t h[8], uint64_t state[8], const uint8_t *p) {
    (void)h;
    uint64_t w[80];
    for (int i = 0; i < 16; i++) {
        uint64_t v = 0;
        for (int j = 0; j < 8; j++) v = (v << 8) | p[i * 8 + j];
        w[i] = v;
    }
    for (int i = 16; i < 80; i++) {
        uint64_t s0 = ROTR64(w[i-15], 1) ^ ROTR64(w[i-15], 8) ^ (w[i-15] >> 7);
        uint64_t s1 = ROTR64(w[i-2], 19) ^ ROTR64(w[i-2], 61) ^ (w[i-2] >> 6);
        w[i] = w[i-16] + s0 + w[i-7] + s1;
    }
    uint64_t a=state[0],b=state[1],c=state[2],d=state[3],e=state[4],f=state[5],g=state[6],hh=state[7];
    for (int i = 0; i < 80; i++) {
        uint64_t S1 = ROTR64(e,14) ^ ROTR64(e,18) ^ ROTR64(e,41);
        uint64_t ch = (e & f) ^ (~e & g);
        uint64_t t1 = hh + S1 + ch + sha512_k[i] + w[i];
        uint64_t S0 = ROTR64(a,28) ^ ROTR64(a,34) ^ ROTR64(a,39);
        uint64_t mj = (a & b) ^ (a & c) ^ (b & c);
        uint64_t t2 = S0 + mj;
        hh=g; g=f; f=e; e=d+t1; d=c; c=b; b=a; a=t1+t2;
    }
    state[0]+=a; state[1]+=b; state[2]+=c; state[3]+=d;
    state[4]+=e; state[5]+=f; state[6]+=g; state[7]+=hh;
}
static void sha512_oneshot(const uint8_t *data, size_t len, int is384, uint8_t *out) {
    uint64_t state[8];
    const uint64_t *h0 = is384 ? sha512_h0_384 : sha512_h0_512;
    memcpy(state, h0, sizeof(state));
    size_t total = len;
    while (len >= 128) { sha512_block(h0, state, data); data += 128; len -= 128; }
    uint8_t tail[256];
    memcpy(tail, data, len);
    size_t t = len;
    tail[t++] = 0x80;
    while (t % 128 != 112) tail[t++] = 0;
    uint64_t bits = (uint64_t)total * 8u;
    for (int i = 0; i < 8; i++) tail[t++] = 0;   /* high 64 bits of the
                                                    128-bit length */
    for (int i = 7; i >= 0; i--) tail[t++] = (uint8_t)(bits >> (8 * i));
    for (size_t off = 0; off < t; off += 128) sha512_block(h0, state, tail + off);
    int words = is384 ? 6 : 8;
    for (int i = 0; i < words; i++)
        for (int j = 0; j < 8; j++)
            out[i * 8 + j] = (uint8_t)(state[i] >> (56 - 8 * j));
}

/* ---- SHA-224 (FIPS 180-4: SHA-256 core, SHA-224 IV, 28-byte output)
 * and SHA3 (FIPS 202 Keccak-f[1600] sponge) for STSAFE hash streaming.
 * Algorithm availability/OIDs per STSELib stsafea_hash.h
 * (STSAFEA_HASH_ALGO_ID_SHA_224 = 60 86 48 01 65 03 04 02 04,
 *  SHA3-256 = ...02 08, SHA3-384 = ...02 09, SHA3-512 = ...02 0A). ---- */
static const uint32_t sha256_k[64] = {
    0x428a2f98u,0x71374491u,0xb5c0fbcfu,0xe9b5dba5u,0x3956c25bu,0x59f111f1u,0x923f82a4u,0xab1c5ed5u,
    0xd807aa98u,0x12835b01u,0x243185beu,0x550c7dc3u,0x72be5d74u,0x80deb1feu,0x9bdc06a7u,0xc19bf174u,
    0xe49b69c1u,0xefbe4786u,0x0fc19dc6u,0x240ca1ccu,0x2de92c6fu,0x4a7484aau,0x5cb0a9dcu,0x76f988dau,
    0x983e5152u,0xa831c66du,0xb00327c8u,0xbf597fc7u,0xc6e00bf3u,0xd5a79147u,0x06ca6351u,0x14292967u,
    0x27b70a85u,0x2e1b2138u,0x4d2c6dfcu,0x53380d13u,0x650a7354u,0x766a0abbu,0x81c2c92eu,0x92722c85u,
    0xa2bfe8a1u,0xa81a664bu,0xc24b8b70u,0xc76c51a3u,0xd192e819u,0xd6990624u,0xf40e3585u,0x106aa070u,
    0x19a4c116u,0x1e376c08u,0x2748774cu,0x34b0bcb5u,0x391c0cb3u,0x4ed8aa4au,0x5b9cca4fu,0x682e6ff3u,
    0x748f82eeu,0x78a5636fu,0x84c87814u,0x8cc70208u,0x90befffau,0xa4506cebu,0xbef9a3f7u,0xc67178f2u};
#define ROTR32(x, n) (((x) >> (n)) | ((x) << (32 - (n))))
static void sha256fam_block(uint32_t state[8], const uint8_t *p) {
    uint32_t w[64];
    for (int i = 0; i < 16; i++)
        w[i] = ((uint32_t)p[4*i] << 24) | ((uint32_t)p[4*i+1] << 16) |
               ((uint32_t)p[4*i+2] << 8) | p[4*i+3];
    for (int i = 16; i < 64; i++) {
        uint32_t s0 = ROTR32(w[i-15],7) ^ ROTR32(w[i-15],18) ^ (w[i-15] >> 3);
        uint32_t s1 = ROTR32(w[i-2],17) ^ ROTR32(w[i-2],19) ^ (w[i-2] >> 10);
        w[i] = w[i-16] + s0 + w[i-7] + s1;
    }
    uint32_t a=state[0],b=state[1],c=state[2],d=state[3],e=state[4],f=state[5],g=state[6],h=state[7];
    for (int i = 0; i < 64; i++) {
        uint32_t S1 = ROTR32(e,6) ^ ROTR32(e,11) ^ ROTR32(e,25);
        uint32_t ch = (e & f) ^ (~e & g);
        uint32_t t1 = h + S1 + ch + sha256_k[i] + w[i];
        uint32_t S0 = ROTR32(a,2) ^ ROTR32(a,13) ^ ROTR32(a,22);
        uint32_t mj = (a & b) ^ (a & c) ^ (b & c);
        uint32_t t2 = S0 + mj;
        h=g; g=f; f=e; e=d+t1; d=c; c=b; b=a; a=t1+t2;
    }
    state[0]+=a; state[1]+=b; state[2]+=c; state[3]+=d;
    state[4]+=e; state[5]+=f; state[6]+=g; state[7]+=h;
}
/* One-shot SHA-256 family with caller IV (is224 selects the FIPS 180-4
 * SHA-224 IV c1059ed8..befa4fa4 and 28-byte truncation). */
static void sha256fam_oneshot(const uint8_t *data, size_t len, int is224, uint8_t *out) {
    static const uint32_t iv256[8] = {0x6a09e667u,0xbb67ae85u,0x3c6ef372u,0xa54ff53au,
                                      0x510e527fu,0x9b05688cu,0x1f83d9abu,0x5be0cd19u};
    static const uint32_t iv224[8] = {0xc1059ed8u,0x367cd507u,0x3070dd17u,0xf70e5939u,
                                      0xffc00b31u,0x68581511u,0x64f98fa7u,0xbefa4fa4u};
    uint32_t state[8];
    memcpy(state, is224 ? iv224 : iv256, sizeof(state));
    size_t total = len;
    while (len >= 64) { sha256fam_block(state, data); data += 64; len -= 64; }
    uint8_t tail[128];
    memcpy(tail, data, len);
    size_t t = len;
    tail[t++] = 0x80;
    while (t % 64 != 56) tail[t++] = 0;
    uint64_t bits = (uint64_t)total * 8u;
    for (int i = 7; i >= 0; i--) tail[t++] = (uint8_t)(bits >> (8 * i));
    for (size_t off = 0; off < t; off += 64) sha256fam_block(state, tail + off);
    int words = is224 ? 7 : 8;
    for (int i = 0; i < words; i++)
        for (int j = 0; j < 4; j++)
            out[i * 4 + j] = (uint8_t)(state[i] >> (24 - 8 * j));
}
/* Keccak-f[1600] (FIPS 202): 24 rounds over 25x64-bit lanes, lane
 * index = x + 5*y, little-endian byte order within lanes. */
static const uint64_t keccak_rc[24] = {
    0x0000000000000001ULL,0x0000000000008082ULL,0x800000000000808aULL,0x8000000080008000ULL,
    0x000000000000808bULL,0x0000000080000001ULL,0x8000000080008081ULL,0x8000000000008009ULL,
    0x000000000000008aULL,0x0000000000000088ULL,0x0000000080008009ULL,0x000000008000000aULL,
    0x000000008000808bULL,0x800000000000008bULL,0x8000000000008089ULL,0x8000000000008003ULL,
    0x8000000000008002ULL,0x8000000000000080ULL,0x000000000000800aULL,0x800000008000000aULL,
    0x8000000080008081ULL,0x8000000000008080ULL,0x0000000080000001ULL,0x8000000080008008ULL};
static const int keccak_rho[25] = {
    0,1,62,28,27, 36,44,6,55,20, 3,10,43,25,39, 41,45,15,21,8, 18,2,61,56,14};
#define ROTL64(x, n) (((x) << (n)) | ((x) >> (64 - (n))))
static void keccak_f1600(uint64_t a[25]) {
    for (int round = 0; round < 24; round++) {
        uint64_t c[5], d[5];
        for (int x = 0; x < 5; x++) c[x] = a[x] ^ a[x+5] ^ a[x+10] ^ a[x+15] ^ a[x+20];
        for (int x = 0; x < 5; x++) d[x] = c[(x+4)%5] ^ ROTL64(c[(x+1)%5], 1);
        for (int x = 0; x < 5; x++)
            for (int y = 0; y < 5; y++) a[x + 5*y] ^= d[x];
        uint64_t b[25];
        for (int x = 0; x < 5; x++)
            for (int y = 0; y < 5; y++)
                b[y + 5*((2*x + 3*y) % 5)] = ROTL64(a[x + 5*y], keccak_rho[x + 5*y]);
        for (int x = 0; x < 5; x++)
            for (int y = 0; y < 5; y++)
                a[x + 5*y] = b[x + 5*y] ^ ((~b[(x+1)%5 + 5*y]) & b[(x+2)%5 + 5*y]);
        a[0] ^= keccak_rc[round];
    }
}
/* SHA3 sponge: rate = 200 - 2*outlen bytes (136/104/72 for 256/384/512),
 * delimited suffix 01 (0x06) + pad10*1 (FIPS 202). */
static void sha3_oneshot(const uint8_t *data, size_t len, int outlen, uint8_t *out) {
    int rate = 200 - 2 * outlen;
    uint64_t a[25];
    memset(a, 0, sizeof(a));
    while (len >= (size_t)rate) {
        for (int i = 0; i < rate; i++)
            a[i / 8] ^= (uint64_t)data[i] << (8 * (i % 8));
        keccak_f1600(a);
        data += rate; len -= (size_t)rate;
    }
    uint8_t blk[200];
    memset(blk, 0, sizeof(blk));
    if (len) memcpy(blk, data, len);
    blk[len] ^= 0x06;
    blk[rate - 1] ^= 0x80;
    for (int i = 0; i < rate; i++)
        a[i / 8] ^= (uint64_t)blk[i] << (8 * (i % 8));
    keccak_f1600(a);
    for (int i = 0; i < outlen; i++)
        out[i] = (uint8_t)(a[i / 8] >> (8 * (i % 8)));
}

/* ---- HMAC-SHA256 / AES-CCM / AES-GCM helpers (STSAFE sym ops) ---- */
static void se_hmac_sha256(const uint8_t *key, int klen,
                           const uint8_t *msg, int mlen, uint8_t out[32]) {
    uint8_t k[64];
    memset(k, 0, 64);
    if (klen > 64) secureboot_sha256(key, (size_t)klen, k);
    else memcpy(k, key, (size_t)klen);
    uint8_t inner[64 + 512];
    uint8_t digest[32];
    for (int i = 0; i < 64; i++) inner[i] = k[i] ^ 0x36;
    if (mlen > 0) memcpy(inner + 64, msg, (size_t)mlen);
    secureboot_sha256(inner, 64 + (size_t)mlen, digest);
    for (int i = 0; i < 64; i++) inner[i] = k[i] ^ 0x5C;
    memcpy(inner + 64, digest, 32);
    secureboot_sha256(inner, 96, out);
}

static void se_aes_ctr_crypt(const aes_ctx_t *c, const uint8_t ctr0[16],
                             const uint8_t *in, int len, uint8_t *out) {
    uint8_t ctr[16], stream[16];
    memcpy(ctr, ctr0, 16);
    for (int off = 0; off < len; off += 16) {
        aes_ecb_encrypt(c, ctr, stream);
        int n = len - off < 16 ? len - off : 16;
        for (int i = 0; i < n; i++) out[off + i] = in[off + i] ^ stream[i];
        for (int i = 15; i >= 0; i--) if (++ctr[i]) break;
    }
}

/* CCM (RFC 3610) with L = 15 - nonce_len. Encrypts or decrypts
 * (same CTR); tag computed over the plaintext. Returns 1 ok. */
static int se_ccm_crypt(const uint8_t *key, int klen, const uint8_t *nonce,
                        int nlen, const uint8_t *aad, int alen,
                        const uint8_t *in, int len, int taglen,
                        uint8_t *out, uint8_t *tag_out) {
    aes_ctx_t c;
    if (aes_key_setup(&c, key, klen) < 0 || taglen < 4 || (taglen % 2)) return 0;
    int L = 15 - nlen;
    if (L < 2 || L > 7) return 0;
    /* Build CBC-MAC input: B0 || AAD-encoded || plaintext (padded). */
    uint8_t macin[1200];
    int n = 0;
    macin[n++] = (uint8_t)(((alen > 0) ? 0x40 : 0) | (((taglen - 2) / 2) << 3) | (L - 1));
    memcpy(macin + n, nonce, (size_t)nlen); n += nlen;
    for (int i = L - 1; i >= 0; i--) macin[n++] = (uint8_t)(((uint64_t)len >> (8 * i)) & 0xFF);
    if (alen > 0) {
        if (alen < 65280) {
            macin[n++] = (uint8_t)(alen >> 8); macin[n++] = (uint8_t)alen;
        } else if ((uint64_t)alen < 0x100000000ull) {
            macin[n++] = 0xFF; macin[n++] = 0xFE;
            for (int i = 3; i >= 0; i--) macin[n++] = (uint8_t)(((uint64_t)alen >> (8 * i)) & 0xFF);
        } else {
            macin[n++] = 0xFF; macin[n++] = 0xFF;
            for (int i = 7; i >= 0; i--) macin[n++] = (uint8_t)(((uint64_t)alen >> (8 * i)) & 0xFF);
        }
        memcpy(macin + n, aad, (size_t)alen); n += alen;
        while (n % 16) macin[n++] = 0;
    }
    int plain_off = n;
    const uint8_t *plain = NULL;
    uint8_t plainbuf[1024];
    if (tag_out) {          /* we were given plaintext: encrypt path */
        plain = in;
    } else {                /* decrypt path was handled by caller via CTR first */
        plain = in;
    }
    (void)plainbuf;
    if (n + len > (int)sizeof(macin)) return 0;
    memcpy(macin + n, plain, (size_t)len); n += len;
    while (n % 16) macin[n++] = 0;
    /* CBC-MAC */
    uint8_t X[16] = {0}, S0[16];
    for (int off = 0; off < n; off += 16) {
        for (int i = 0; i < 16; i++) X[i] ^= macin[off + i];
        aes_ecb_encrypt(&c, X, X);
    }
    if (tag_out) {
        uint8_t ctr0[16];
        memset(ctr0, 0, 16);
        ctr0[0] = (uint8_t)(L - 1);
        memcpy(ctr0 + 1, nonce, (size_t)nlen);
        aes_ecb_encrypt(&c, ctr0, S0);
        for (int i = 0; i < taglen; i++) tag_out[i] = X[i] ^ S0[i];
    }
    (void)plain_off;
    return 1;
}
static void se_ccm_ctr(const uint8_t *key, int klen, const uint8_t *nonce,
                       int nlen, const uint8_t *in, int len, uint8_t *out) {
    aes_ctx_t c;
    if (aes_key_setup(&c, key, klen) < 0) return;
    int L = 15 - nlen;
    uint8_t ctr[16];
    memset(ctr, 0, 16);
    ctr[0] = (uint8_t)(L - 1);
    memcpy(ctr + 1, nonce, (size_t)nlen);
    /* counter starts at 1 (last L bytes big-endian) */
    ctr[15] = 1;
    /* CTR over the message only (separate from MAC computation) */
    uint8_t stream[16];
    for (int off = 0; off < len; off += 16) {
        aes_ecb_encrypt(&c, ctr, stream);
        int m = len - off < 16 ? len - off : 16;
        for (int i = 0; i < m; i++) out[off + i] = in[off + i] ^ stream[i];
        for (int i = 15; i >= 16 - L; i--) if (++ctr[i]) break;
    }
}

/* GHASH multiply in GF(2^128) with the GCM polynomial. */
static void se_ghash_mul(const uint8_t H[16], const uint8_t X[16], uint8_t out[16]) {
    uint8_t z[16] = {0}, v[16];
    memcpy(v, H, 16);
    for (int i = 0; i < 128; i++) {
        if ((X[i / 8] >> (7 - (i % 8))) & 1)
            for (int j = 0; j < 16; j++) z[j] ^= v[j];
        uint8_t lsb = v[15] & 1;
        for (int j = 15; j > 0; j--)
            v[j] = (uint8_t)((v[j] >> 1) | ((v[j - 1] & 1) << 7));
        v[0] >>= 1;
        if (lsb) v[0] ^= 0xE1;
    }
    memcpy(out, z, 16);
}
static void se_ghash(const uint8_t H[16], const uint8_t *aad, int alen,
                     const uint8_t *ct, int clen, uint8_t out[16]) {
    uint8_t Y[16] = {0}, blk[16];
    int total = alen + clen;
    int blocks = (total + 15) / 16 + 1;   /* + length block */
    for (int b = 0; b < blocks; b++) {
        memset(blk, 0, 16);
        if (b * 16 < alen) {
            int m = alen - b * 16 < 16 ? alen - b * 16 : 16;
            memcpy(blk, aad + b * 16, (size_t)m);
        } else if (b * 16 < alen + clen) {
            int co = b * 16 - alen;
            int m = clen - co < 16 ? clen - co : 16;
            memcpy(blk, ct + co, (size_t)m);
        } else {
            uint64_t abits = (uint64_t)alen * 8, cbits = (uint64_t)clen * 8;
            for (int i = 0; i < 8; i++) blk[i] = (uint8_t)(abits >> (56 - 8 * i));
            for (int i = 0; i < 8; i++) blk[8 + i] = (uint8_t)(cbits >> (56 - 8 * i));
        }
        for (int i = 0; i < 16; i++) Y[i] ^= blk[i];
        se_ghash_mul(H, Y, Y);
    }
    memcpy(out, Y, 16);
}
static int se_gcm_crypt(const uint8_t *key, int klen, const uint8_t *iv, int ivlen,
                        const uint8_t *aad, int alen, const uint8_t *in, int len,
                        int taglen, uint8_t *out, uint8_t *tag_out, int encrypting) {
    aes_ctx_t c;
    if (aes_key_setup(&c, key, klen) < 0) return 0;
    uint8_t H[16], J0[16];
    memset(H, 0, 16);
    aes_ecb_encrypt(&c, H, H);
    if (ivlen == 12) {
        memcpy(J0, iv, 12);
        J0[12] = 0; J0[13] = 0; J0[14] = 0; J0[15] = 1;
    } else {
        /* GHASH-derived J0 for non-96-bit IVs. */
        uint8_t Y[16] = {0}, blk[16];
        int blocks = (ivlen + 15) / 16;
        for (int b = 0; b < blocks; b++) {
            memset(blk, 0, 16);
            int m = ivlen - b * 16 < 16 ? ivlen - b * 16 : 16;
            memcpy(blk, iv + b * 16, (size_t)m);
            for (int i = 0; i < 16; i++) Y[i] ^= blk[i];
            se_ghash_mul(H, Y, Y);
        }
        memset(blk, 0, 16);
        uint64_t bits = (uint64_t)ivlen * 8;
        for (int i = 0; i < 8; i++) blk[8 + i] = (uint8_t)(bits >> (56 - 8 * i));
        for (int i = 0; i < 16; i++) Y[i] ^= blk[i];
        se_ghash_mul(H, Y, Y);
        memcpy(J0, Y, 16);
    }
    /* CTR starting at inc32(J0). */
    uint8_t ctr[16], stream[16];
    memcpy(ctr, J0, 16);
    for (int off = 0; off < len; off += 16) {
        for (int i = 15; i >= 12; i--) if (++ctr[i]) break;
        aes_ecb_encrypt(&c, ctr, stream);
        int m = len - off < 16 ? len - off : 16;
        for (int i = 0; i < m; i++) out[off + i] = in[off + i] ^ stream[i];
    }
    if (tag_out) {
        uint8_t S[16], EJ0[16];
        const uint8_t *ct_for_hash = encrypting ? out : in;
        se_ghash(H, aad, alen, ct_for_hash, len, S);
        aes_ecb_encrypt(&c, J0, EJ0);
        for (int i = 0; i < taglen && i < 16; i++) tag_out[i] = S[i] ^ EJ0[i];
    }
    return 1;
}

static void se_hkdf_expand(const uint8_t *prk, int prk_len,
                           const uint8_t *info, int info_len,
                           uint8_t *out, int out_len);
/* HKDF-SHA256 (RFC 5869 extract+expand), matching STSELib
 * stse_platform_hmac_sha256_compute (core/stse_platform.c). */
static void se_hkdf_sha256(const uint8_t *salt, int saltlen,
                           const uint8_t *ikm, int ikmlen,
                           const uint8_t *info, int infolen,
                           uint8_t *out, int outlen) {
    uint8_t prk[32], zerosalt[32];
    if (saltlen <= 0) { memset(zerosalt, 0, 32); salt = zerosalt; saltlen = 32; }
    se_hmac_sha256(salt, saltlen, ikm, ikmlen, prk);
    se_hkdf_expand(prk, 32, info, infolen, out, outlen);
}

/* RFC 3394 AES Key Wrap with padding-free semantics (payload multiple
 * of 8): A6A6.. integrity register, 6 rounds. Host-side wrap used by
 * STSELib stse_KEK_wrap via stse_platform_nist_kw_encrypt
 * (api/stse_symmetric_keys_management.c); unwrap is its inverse. */
static int se_aes_kw_wrap(const uint8_t *kek, int klen, const uint8_t *in,
                          int len, uint8_t *out) {
    if (len < 8 || (len % 8)) return 0;
    aes_ctx_t c;
    if (aes_key_setup(&c, kek, klen) < 0) return 0;
    int n = len / 8;
    uint8_t A[8];
    memset(A, 0xA6, 8);
    memcpy(out + 8, in, (size_t)len);
    for (int j = 0; j <= 5; j++)
        for (int i = 1; i <= n; i++) {
            uint8_t blk[16], enc[16];
            uint64_t t = (uint64_t)n * j + i;
            memcpy(blk, A, 8);
            memcpy(blk + 8, out + 8 * i, 8);
            aes_ecb_encrypt(&c, blk, enc);
            memcpy(A, enc, 8);
            for (int b = 0; b < 8; b++) A[b] ^= (uint8_t)(t >> (56 - 8 * b));
            memcpy(out + 8 * i, enc + 8, 8);
        }
    memcpy(out, A, 8);
    return 1;
}
static int se_aes_kw_unwrap(const uint8_t *kek, int klen, const uint8_t *in,
                            int len, uint8_t *out) {
    if (len < 16 || (len % 8)) return 0;
    aes_ctx_t c;
    if (aes_key_setup(&c, kek, klen) < 0) return 0;
    int n = (len - 8) / 8;
    uint8_t A[8];
    memcpy(A, in, 8);
    memcpy(out, in + 8, (size_t)(len - 8));
    for (int j = 5; j >= 0; j--)
        for (int i = n; i >= 1; i--) {
            uint8_t blk[16], dec[16];
            uint64_t t = (uint64_t)n * j + i;
            memcpy(blk, A, 8);
            for (int b = 0; b < 8; b++) blk[b] ^= (uint8_t)(t >> (56 - 8 * b));
            memcpy(blk + 8, out + 8 * (i - 1), 8);
            aes_ecb_decrypt(&c, blk, dec);
            memcpy(A, dec, 8);
            memcpy(out + 8 * (i - 1), dec + 8, 8);
        }
    for (int i = 0; i < 8; i++)
        if (A[i] != 0xA6) return 0;
    return 1;
}

/* ================================================================== */
/* STSAFE-A120 (I2C) — STSELib wire framing + host session           */
/* ================================================================== */
/* Wire format (per STSELib stsafea_frame_transfer):
 *  request : [hdr][payload][C-MAC 4B if hdr&0x80][CRC16 BE]
 *  response: [status|0x40 if R-MAC][len BE16 = payload+2][payload]
 *            [R-MAC 4B if requested][CRC16 BE]
 * CRC = CRC-16/X-25 (reflected 0x1021, init/xorout FFFF) over
 * [status][payload(+R-MAC)] / [hdr][payload(+C-MAC)]; the length
 * element is excluded (reverse-verified against the published
 * STSAFE-A110 bus capture). Status byte: bits[4:0] return code,
 * bit6 = R-MAC present. Request header flags: 0x80 C-MAC present,
 * 0x40 R-MAC requested, 0x20 host-session mark. Extended commands:
 * low 5 bits 0x1F prefix followed by the extended command byte.
 * Host session (A120): keys provisioned via PUT_ATTRIBUTE V1
 * (tag 0x17) or extended WRITE_HOST_KEY_V2_PLAINTEXT (0x1F,0x07);
 * QUERY tags 0x47 (v2) / 0x17 (v1) report presence/key_type/
 * counter. C-MAC/R-MAC = AES-CMAC truncated to 4 bytes over
 * subject-block(counter BE32 || marker || 0x80||0*) + frame
 * [type][hdr][lenBE16][payload] (+ response parts for R-MAC);
 * the counter used for a transfer increments after a validly
 * MAC'd command. Encryption (per-command perso flags, set via
 * PUT_ATTRIBUTE tag 0x2A [cmd][flags] pairs — model format):
 * AES-CBC over payload padded 0x80||0*, IV = ECB-encrypt(subject
 * block with 0x80 encrypt / 0xC0 decrypt marker) under the
 * cipher key. Commands: ECHO 0x00, RESET 0x01, GENERATE_RANDOM
 * 0x02, READ/UPDATE zones 0x05/0x06 (4 zones x 256B), PUT_ATTRIBUTE
 * 0x10, GENERATE_KEY 0x11, QUERY 0x14, GENERATE_SIGNATURE 0x16,
 * VERIFY_SIGNATURE 0x17, ESTABLISH_KEY 0x18, extended
 * WRITE_HOST_KEY_V2_PLAINTEXT (0x1F,0x07); others 0x04.
 * Slot policies (SPL05-style): slot0 sign-only, slots1-4
 * generate-once + sign + establish, 0xFF ephemeral generate +
 * establish, no sign.
 */

typedef struct {
    uint8_t priv[32];   /* BE scalar */
    uint8_t pub[64];    /* BE X||Y */
    int valid;
} stsafe_slot_t;

/* Symmetric key slot (GENERATE_MAC / ENCRYPT / WRAP key material). */
typedef struct {
    uint8_t key[32];
    int klen;           /* 16 or 32 */
    int mode;           /* 0=CCM 1=CMAC 2=ECB 3=GCM 4=HKDF 5=HMAC */
    int tag_len;        /* CCM/GCM tag length (0 = default 16) */
    int counter_present;
    uint32_t counter;
    uint8_t lock_ind;
    uint8_t usage[2];
    int valid;
} stsafe_sym_t;

#define STSAFE_ZONE_COUNT 4
#define STSAFE_ZONE_SIZE 256

typedef struct {
    uint8_t tx[512];
    int tx_len;
    uint8_t rx[512];
    int rx_len;
    int rx_pos;
    stsafe_slot_t slots[6];     /* 0..4 static slots, 5 = ephemeral 0xFF */
    uint8_t last_sig[6][64];    /* last GENERATE_SIGNATURE per ECC slot */
    int last_sig_valid[6];
    stsafe_sym_t sym[8];        /* symmetric key slots */
    uint8_t sym_ctrl[8][3];     /* provisioning ctrl fields per sym slot */
    struct { uint8_t pub[64]; int valid; } pub_slots[8];
    uint8_t volatile_kek[32];   /* base KEK (STSELib session context) */
    int kek_active;
    uint8_t kek_counter;        /* working KEK counter (host mirror) */
    uint8_t est_shared[32];     /* ESTABLISH_SYMMETRIC_KEYS shared x */
    int est_valid;
    uint8_t est_alg;            /* last establish algorithm id */
    uint8_t lifecycle_state;    /* subject tag 0x08 (default BORN=1) */
    uint8_t i2c_params[2];      /* subject tag 0x0A bitfield bytes */
    uint8_t challenge[32];
    int challenge_valid;
    /* HASH streaming buffer (START/PROCESS/FINISH) */
    uint8_t hash_buf[2048];
    int hash_len;
    int hash_algo;              /* 0=SHA1 1=SHA256 2=SHA384 3=SHA512
                                 * 4=SHA224 5=SHA3-256 6=SHA3-384 7=SHA3-512 */
    /* CCM/GCM streaming session (buffered model) */
    struct {
        int active;
        int is_gcm;
        int encrypt;
        int slot;
        uint8_t nonce[16];
        int nonce_len;
        uint8_t aad[512];
        int aad_len;
        uint32_t total_aad;     /* START-declared total AAD length */
        uint8_t plain[1024];
        int plain_len;
        uint8_t cipher[1024];
        int cipher_len;
        uint8_t ctr[16];        /* current CTR counter block */
        uint8_t ks[16];         /* current keystream block */
        int ks_off;             /* bytes of ks already consumed */
        int ks_valid;           /* ks holds a live block */
        uint32_t ctr32;         /* GCM inc32 state lives in ctr[12..15] */
        int tag_len;
        uint32_t total_msg;
    } stream;
    uint8_t zones[STSAFE_ZONE_COUNT][STSAFE_ZONE_SIZE];
    uint8_t password[16];
    int pw_set;
    int pw_tries;
    /* Generic perso blob store for PUT_ATTRIBUTE tags (model). */
    uint8_t blob_tag[16];
    uint8_t blob_data[16][256];
    uint16_t blob_len[16];
    int blob_count;
    /* Structured perso state (Item 4): host-key provisioning ctrl
     * (tag 0x4A, 2B struct) and per-slot private-key operation mode
     * (tag 0x13, [slot][mode0][mode1]; index 5 = slot 0xFF). */
    uint8_t host_ctrl[2];
    uint8_t priv_mode[6][2];
    int priv_mode_valid[6];
    se_rng_t rng;
    /* Host session provisioning */
    int host_present;
    int host_key_len;           /* 16 (AES-128) or 32 (AES-256) */
    uint8_t host_mac_key[32];
    uint8_t host_cipher_key[32];
    uint32_t cmac_counter;
    uint8_t cmd_ac[29];         /* per-command AC (0=free, !=0 needs C-MAC) */
    uint8_t cmd_enc[29];        /* per-command cmd encryption flags */
    uint8_t rsp_enc[29];        /* per-command rsp encryption flags */
} stsafe_state_t;

enum {
    STS_OK = 0x00, STS_COMM_ERR = 0x01, STS_INCONSISTENT = 0x02,
    STS_NOT_SUPPORTED = 0x04, STS_SESSION_ERR = 0x07,
    STS_KEY_NOT_FOUND = 0x0A, STS_AC_NOT_SATISFIED = 0x11,
    STS_ENTRY_NOT_FOUND = 0x10, STS_INVALID_PRIV = 0x15,
    STS_INVALID_CMAC = 0x16, STS_DECRYPT_ERR = 0x18,
    STS_INVALID_PUB = 0x19, STS_WRONG_USAGE = 0x1B,
    STS_VALUE_RANGE = 0x03, STS_WRONG_KEY_TYPE = 0x0C,
    STS_COUNTER_LIMIT = 0x13, STS_KEY_BLOCKED = 0x0B
};

static uint16_t stsafe_crc_x25(const uint8_t *d, int len) {
    uint16_t crc = 0xFFFF;
    for (int i = 0; i < len; i++) {
        crc ^= d[i];
        for (int b = 0; b < 8; b++)
            crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0x8408) : (uint16_t)(crc >> 1);
    }
    return (uint16_t)(crc ^ 0xFFFF);
}

static stsafe_slot_t *stsafe_slot(stsafe_state_t *s, uint8_t slot) {
    if (slot == 0xFF) return &s->slots[5];
    if (slot <= 4) return &s->slots[slot];
    return NULL;
}

static void stsafe_respond(stsafe_state_t *s, uint8_t status,
                           const uint8_t *data, int dlen) {
    /* [status][len BE16 = payload+2][payload][CRC16 BE over status+payload] */
    s->rx[0] = status;
    s->rx[1] = (uint8_t)(((uint32_t)dlen + 2) >> 8);
    s->rx[2] = (uint8_t)((uint32_t)dlen + 2);
    if (dlen > 0) memcpy(s->rx + 3, data, (size_t)dlen);
    uint8_t crcbuf[520];
    crcbuf[0] = status;
    if (dlen > 0) memcpy(crcbuf + 1, data, (size_t)dlen);
    uint16_t crc = stsafe_crc_x25(crcbuf, 1 + dlen);
    s->rx[3 + dlen] = (uint8_t)(crc >> 8);
    s->rx[4 + dlen] = (uint8_t)(crc & 0xFF);
    s->rx_len = 5 + dlen;
    s->rx_pos = 0;
}

/* CMAC over subject-block(counter, marker) || framed bytes. */
static void stsafe_session_cmac(stsafe_state_t *s, uint32_t counter,
                                uint8_t marker, const uint8_t *frame,
                                int flen, uint8_t mac4[4]) {
    uint8_t sub[16];
    memset(sub, 0, 16);
    sub[0] = (uint8_t)(counter >> 24); sub[1] = (uint8_t)(counter >> 16);
    sub[2] = (uint8_t)(counter >> 8);  sub[3] = (uint8_t)counter;
    sub[4] = marker;
    sub[5] = 0x80;
    uint8_t full[1120];
    uint8_t digest[16];
    memcpy(full, sub, 16);
    if (flen > 0) memcpy(full + 16, frame, (size_t)flen);
    aes_cmac(s->host_mac_key, s->host_key_len, full, 16 + flen, digest);
    memcpy(mac4, digest, 4);
}

/* IV for CBC: AES-ECB-encrypt(subject block) under the cipher key. */
static void stsafe_cbc_iv(stsafe_state_t *s, uint32_t counter, uint8_t marker,
                          uint8_t iv[16]) {
    uint8_t sub[16];
    memset(sub, 0, 16);
    sub[0] = (uint8_t)(counter >> 24); sub[1] = (uint8_t)(counter >> 16);
    sub[2] = (uint8_t)(counter >> 8);  sub[3] = (uint8_t)counter;
    sub[4] = marker;
    sub[5] = 0x80;
    aes_ctx_t c;
    if (aes_key_setup(&c, s->host_cipher_key, s->host_key_len) == 0)
        aes_ecb_encrypt(&c, sub, iv);
}

/* Strip 0x80||0* padding from the end; returns plaintext length or -1. */
static int stsafe_unpad(const uint8_t *buf, int len) {
    int i = len - 1;
    while (i >= 0 && buf[i] == 0x00) i--;
    if (i < 0 || buf[i] != 0x80) return -1;
    return i;
}

static uint16_t rd_be16(const uint8_t *p) {
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

/* HKDF-Expand (RFC 5869) over a PRK from se_hmac_sha256. */
static void se_hkdf_expand(const uint8_t *prk, int prk_len,
                           const uint8_t *info, int info_len,
                           uint8_t *out, int out_len) {
    uint8_t T[32];
    int done = 0;
    uint8_t ctr = 1;
    while (done < out_len) {
        uint8_t buf[600];
        int n = 0;
        if (done > 0) { memcpy(buf, T, 32); n += 32; }
        if (info_len > 0) { memcpy(buf + n, info, (size_t)info_len); n += info_len; }
        buf[n++] = ctr++;
        se_hmac_sha256(prk, prk_len, buf, n, T);
        int take = out_len - done < 32 ? out_len - done : 32;
        memcpy(out + done, T, (size_t)take);
        done += take;
    }
}

/* Point decompression for P-256: y = sqrt(x^3 + ax + b) with the
 * parity selected by the SEC1 compressed prefix (0x02 even, 0x03 odd).
 * p % 4 == 3, so sqrt(a) = a^((p+1)/4). Returns 0 ok. */
static int se256_point_decompress(const uint8_t x_be[32], int odd,
                                  uint8_t y_be[32]) {
    se256_t x, x2, x3, ax, rhs, y, y2, expv, result, base;
    se256_from_be(&x, x_be);
    if (se256_cmp(&x, &SE256_P) >= 0) return -1;
    se256_sqr(&x, &x2);
    se256_mul(&x2, &x, &x3);
    se256_mul(&SE256_A, &x, &ax);
    se256_addmod(&x3, &ax, &rhs);
    se256_addmod(&rhs, &SE256_B, &rhs);
    /* exp = (p+1)/4 */
    {
        uint64_t carry = 1;
        for (int i = 0; i < 8; i++) {
            uint64_t t = (uint64_t)SE256_P.v[i] + carry;
            expv.v[i] = (uint32_t)t;
            carry = t >> 32;
        }
        uint32_t carry2 = 0;
        for (int i = 7; i >= 0; i--) {
            uint32_t nc = expv.v[i] & 3u;
            expv.v[i] = (expv.v[i] >> 2) | (carry2 << 30);
            carry2 = nc;
        }
    }
    result = (se256_t){{1,0,0,0,0,0,0,0}};
    base = rhs;
    for (int i = 0; i < 256; i++) {
        if ((expv.v[i / 32] >> (i % 32)) & 1u) {
            se256_t t; se256_mul(&result, &base, &t); result = t;
        }
        if (i != 255) { se256_t t; se256_mul(&base, &base, &t); base = t; }
    }
    y = result;
    se256_sqr(&y, &y2);
    if (!se256_equal(&y2, &rhs)) return -1;
    if (((y.v[0] & 1u) != 0) != (odd != 0)) {
        se256_t neg;
        se256_submod(&SE256_P, &y, &neg);
        if (!odd && se256_is_zero(&neg)) return -1;
        y = neg;
    }
    se256_to_be(&y, y_be);
    return 0;
}

static int stsafe_blob_put(stsafe_state_t *s, uint8_t tag,
                           const uint8_t *data, int len) {
    if (len > 256) return -1;   /* reject, never silently truncate */
    for (int i = 0; i < s->blob_count; i++) {
        if (s->blob_tag[i] == tag) {
            memcpy(s->blob_data[i], data, (size_t)len);
            s->blob_len[i] = (uint16_t)len;
            return 0;
        }
    }
    if (s->blob_count >= 16) return -1;
    int i = s->blob_count++;
    s->blob_tag[i] = tag;
    memcpy(s->blob_data[i], data, (size_t)len);
    s->blob_len[i] = (uint16_t)len;
    return 0;
}
/* PUT_ATTRIBUTE subject-tag map (STSELib
 * services/stsafea/stsafea_put_query.h STSAFEA_SUBJECT_TAG_*,
 * mapped against the current STSELib tree 2026-12):
 * Structured handlers in PUT_ATTRIBUTE/QUERY below:
 *   0x08 lifecycle (1B enum), 0x09 password slot, 0x0A I2C params (2B),
 *   0x11 product data ([subtag][len][data] records; subtag 0x01 mask
 *       id is factory QUERY-only), 0x13 private key slot
 *       ([slot][2B operation mode], stsafea_set_private_key_slot),
 *   0x17/0x47 host key slots, 0x24/0x29/0x2A command AC/enc flags,
 *   0x4A host-key provisioning ctrl (2B struct,
 *       stsafea_put_host_key_provisioning_ctrl_fields),
 *   0x4B symmetric provisioning ctrl. QUERY-only structured tables:
 *   0x12/0x14/0x23/0x48/0x4C/0x4D.
 * Generic blob store (defined enum, semantics NOT defined anywhere
 * public in STSELib — kept opaque per tag, roundtrip only):
 *   0x01 admin base key slot, 0x02 P1 base key slot retro,
 *   0x04 master key table, 0x07 local envelope key table (its only
 *       STSELib use is as a GENERATE_KEY selector in
 *       stsafea_generate_wrap_unwrap_key, not a PUT format),
 *   0x0C remaining cache derivation, 0x35 P2 base key slot,
 *   0x36 PHI P slot, 0x37 PHI C slot, 0x3C P1 base key slot
 *       (all: enum-name only in stsafea_put_query.h, no struct or
 *       builder in any STSELib tag),
 *   0x3F patch parent key, 0x40 patch start, 0x41 patch update,
 *   0x42 patch finalize, 0x43 patch signature verification key,
 *   0x44 patch signature configuration flags,
 *   0x45 patch update command counter, 0x46 patch parent key
 *       usage limit (stsafea_patch.c is a TODO stub returning
 *       STSE_SERVICE_INVALID_PARAMETER for every patch service;
 *       no framing is defined),
 *   0x4F RNG mode (enum-only in STSELib dev/1.2.0
 *       STSAFEA_SUBJECT_TAG_RNG_MODE; no builder/struct on any
 *       branch checked 2026-12-15).
 * Expanded re-check 2026-12-15 (beyond the first pass): STSELib
 * ALL remote heads fetched (dev/1.2.0 bc50e4c, dev_kriss/1.2.0,
 * feature/1.2.0/vla_removal, feature/pkcs11, feature/
 * add_thread_safe_guard, feature/parser_fix_and_doc_update,
 * fix/*; tags still end at v1.1.11, no v1.2.0 tag) — generic
 * tags gain no struct/builder on any branch; stsafea_patch.c
 * stays TODO on every dev branch. Deleted-files log over all
 * history: docs/examples/.DS_Store/.clang-format only, no
 * deleted code carrying these formats. CATIE STSELib-fork
 * (zephyr_st-stsafe-a1xx west dep; branches dev/1.2.0,
 * dev/v1.2.0-auth-refactor, refactor-key-management,
 * hotfix-0cd2992, doc-ecc-generate-key): patch TODO and
 * sender-only wrap on all. stsafe-a-sdk (STSELib v1.1.10
 * submodule) + stse-linux examples: sender-only. AN5435/
 * AN5762/AN6053 profile notes: no tag structs. Patch records
 * therefore stay generic blobs (no [offset][data] definition
 * exists in any searched source — inventing one would be a
 * second model on top of the generic store).
 * Acquisition record 2026-12-16 (full text in FEATURES.md):
 * STSW-SAFEA1-MW / X-CUBE-SAFEA1 / STSW-STSA110-SSL /
 * X-CUBE-STSE01 zips all sit behind ST's export-control
 * Request-Software form (~48h email approval); stmcu.jp
 * dlid=74422 is an SLA0087 license modal behind member login
 * (url=""); no ST GitHub repo carries them (STM32CubeU5
 * omits STSAFE_A1xx), and STSELib @ed995ad still defines
 * these tags enum-only / patch stub-only. Smallest unblock:
 * human submits the request form at st.com/en/embedded-
 * software/stsw-safea1-mw.html. */
static int stsafe_tag_generic(uint8_t tag) {
    switch (tag) {
    case 0x01: case 0x02: case 0x04: case 0x07: case 0x0C:
    case 0x35: case 0x36: case 0x37: case 0x3C: case 0x3F:
    case 0x40: case 0x41: case 0x42: case 0x43: case 0x44: case 0x45:
    case 0x46: case 0x4F:
        return 1;
    default:
        return 0;
    }
}
static const uint8_t *stsafe_blob_get(stsafe_state_t *s, uint8_t tag, int *len) {
    for (int i = 0; i < s->blob_count; i++) {
        if (s->blob_tag[i] == tag) {
            *len = s->blob_len[i];
            return s->blob_data[i];
        }
    }
    *len = 0;
    return NULL;
}

/* Fixed HKDF salt for STSAFE session derivations, per STSELib
 * STSAFEA_KEK_HKDF_SALT (services/stsafea/stsafea_host_key_slot.h). */
static const uint8_t stsafe_kek_salt[32] = {
    0xE4,0x5D,0x4C,0xFD,0x20,0x15,0xDE,0x9E,0x0A,0xA9,0xA9,0xF6,0xA4,0x9F,0x45,0x10,
    0x0F,0x99,0xD9,0x63,0x3F,0xB1,0xB2,0xDD,0xDB,0xEE,0xE6,0x75,0xD5,0x4D,0xE2,0x5B};
/* Working KEK per STSELib stse_derive_working_KEK
 * (api/stse_symmetric_keys_management.c): counter increments first
 * (starting at 1); info = [0x10 base][0x11 working][counter]. */
static void stsafe_derive_working_kek(stsafe_state_t *s, uint8_t out[32]) {
    uint8_t info[3];
    s->kek_counter++;
    info[0] = 0x10; info[1] = 0x11; info[2] = s->kek_counter;
    se_hkdf_sha256(stsafe_kek_salt, 32, s->volatile_kek, 32, info, 3, out, 32);
}
/* Ensure the ephemeral ECDHE slot (index 5) exists; returns its pub. */
static void stsafe_ensure_ephemeral(stsafe_state_t *s) {
    if (!s->slots[5].valid) {
        se256_t priv;
        se256_rand_scalar(&s->rng, &priv);
        se256_to_be(&priv, s->slots[5].priv);
        se256_make_pubkey(&priv, s->slots[5].pub);
        s->slots[5].valid = 1;
    }
}

/* Parse + store plaintext symmetric-key provisioning payload:
 * [lock][slot][type][mode][usage0][usage1][union...][key]. */
static uint8_t stsafe_provision_sym(stsafe_state_t *s, const uint8_t *pl,
                                    int plen) {
    if (plen < 6) return STS_INCONSISTENT;
    uint8_t slot = pl[1];
    uint8_t type = pl[2], mode = pl[3];
    if (slot > 7 || type > 2 || mode > 5) return STS_INCONSISTENT;
    int info_len = 6, tag_len = 16, ctr_present = 0;
    uint32_t ctr = 0;
    if (mode == 0) {          /* CCM union */
        if (plen < 8) return STS_INCONSISTENT;
        tag_len = pl[6] ? pl[6] : 16;
        ctr_present = (pl[7] >> 7) & 1;
        info_len = 8;
        if (ctr_present) {
            if (plen < 12) return STS_INCONSISTENT;
            ctr = ((uint32_t)pl[8] << 24) | ((uint32_t)pl[9] << 16) |
                  ((uint32_t)pl[10] << 8) | pl[11];
            info_len = 12;
        }
    } else if (mode == 1 || mode == 3) {  /* CMAC min/GCM tag len */
        if (plen < 7) return STS_INCONSISTENT;
        tag_len = pl[6];
        info_len = 7;
    }
    int klen = type == 0 ? 16 : type == 1 ? 32 : plen - info_len;
    if (klen < 1 || klen > 32 || plen < info_len + klen)
        return STS_INCONSISTENT;
    {
        stsafe_sym_t *sy = &s->sym[slot];
        memset(sy, 0, sizeof(*sy));
        memcpy(sy->key, pl + info_len, (size_t)klen);
        sy->klen = klen;
        sy->mode = mode;
        sy->tag_len = tag_len;
        sy->counter_present = ctr_present;
        sy->counter = ctr;
        sy->lock_ind = pl[0];
        sy->usage[0] = pl[4];
        sy->usage[1] = pl[5];
        sy->valid = 1;
    }
    return STS_OK;
}

/* Streaming CCM/GCM context step (buffered model): START carries
 * [slot][noncelen][nonce][total_aadlen][total_msglen BE32]
 * [aadlen][aad][msglen][chunk]; PROCESS/FINISH carry
 * [aadlen][aad][msglen][chunk] (+[tag] on FINISH_DECRYPT). */
static uint8_t stsafe_stream_step(stsafe_state_t *s, uint8_t cmd,
                                  const uint8_t *pl, int plen,
                                  uint8_t *resp, int *resp_len) {
    int is_start = cmd == 0x11 || cmd == 0x14;
    int is_finish = cmd == 0x13 || cmd == 0x16;
    int encrypt = cmd == 0x11 || cmd == 0x12 || cmd == 0x13;
    int o = 0;
    uint8_t slot;
    stsafe_sym_t *sy;
    const uint8_t *chunk;
    int chunk_len;
    if (is_start) {
        uint32_t nlen, total_aad, total_msg;
        int aadlen, msglen;
        if (plen < 1 + 2 + 2 + 4 + 2) return STS_INCONSISTENT;
        slot = pl[o++];
        if (slot > 7 || !s->sym[slot].valid) return STS_KEY_NOT_FOUND;
        sy = &s->sym[slot];
        if (sy->mode != 0 && sy->mode != 3) return STS_WRONG_KEY_TYPE;
        nlen = rd_be16(pl + o); o += 2;
        if (nlen < 1 || nlen > 16 || plen - o < (int)nlen + 2 + 4 + 2)
            return STS_INCONSISTENT;
        memset(&s->stream, 0, sizeof(s->stream));
        s->stream.active = 1;
        s->stream.is_gcm = sy->mode == 3;
        s->stream.encrypt = encrypt;
        s->stream.slot = slot;
        s->stream.nonce_len = (int)nlen;
        memcpy(s->stream.nonce, pl + o, nlen); o += (int)nlen;
        s->stream.tag_len = sy->tag_len ? sy->tag_len : 16;
        total_aad = rd_be16(pl + o); o += 2;
        s->stream.total_aad = total_aad;
        total_msg = ((uint32_t)pl[o] << 24) | ((uint32_t)pl[o + 1] << 16) |
                    ((uint32_t)pl[o + 2] << 8) | pl[o + 3]; o += 4;
        s->stream.total_msg = total_msg;
        /* init CTR state */
        if (s->stream.is_gcm) {
            aes_ctx_t ac;
            uint8_t H[16];
            if (aes_key_setup(&ac, sy->key, sy->klen) < 0) return STS_WRONG_KEY_TYPE;
            memset(H, 0, 16);
            aes_ecb_encrypt(&ac, H, H);
            if (nlen == 12) {
                memcpy(s->stream.ctr, s->stream.nonce, 12);
                s->stream.ctr[12] = 0; s->stream.ctr[13] = 0;
                s->stream.ctr[14] = 0; s->stream.ctr[15] = 1;
            } else {
                uint8_t Y[16] = {0}, blk[16];
                for (uint32_t off = 0; off < nlen; off += 16) {
                    int m = (int)nlen - (int)off < 16 ? (int)nlen - (int)off : 16;
                    memset(blk, 0, 16);
                    memcpy(blk, s->stream.nonce + off, (size_t)m);
                    for (int i = 0; i < 16; i++) Y[i] ^= blk[i];
                    se_ghash_mul(H, Y, Y);
                }
                memset(blk, 0, 16);
                uint64_t bits = (uint64_t)nlen * 8;
                for (int i = 0; i < 8; i++) blk[8 + i] = (uint8_t)(bits >> (56 - 8 * i));
                for (int i = 0; i < 16; i++) Y[i] ^= blk[i];
                se_ghash_mul(H, Y, Y);
                memcpy(s->stream.ctr, Y, 16);
            }
        } else {
            int L = 15 - (int)nlen;
            memset(s->stream.ctr, 0, 16);
            s->stream.ctr[0] = (uint8_t)(L - 1);
            memcpy(s->stream.ctr + 1, s->stream.nonce, nlen);
            s->stream.ctr[15] = 1;
        }
        if (sy->counter_present) sy->counter++;
    } else {
        if (!s->stream.active) return STS_SESSION_ERR;
        slot = (uint8_t)s->stream.slot;
        sy = &s->sym[slot];
    }
    if (plen - o < 2) return STS_INCONSISTENT;
    {
        int aadlen = rd_be16(pl + o); o += 2;
        if (plen - o < aadlen + 2) return STS_INCONSISTENT;
        if (s->stream.aad_len + aadlen > (int)sizeof(s->stream.aad))
            return STS_INCONSISTENT;
        memcpy(s->stream.aad + s->stream.aad_len, pl + o, (size_t)aadlen);
        s->stream.aad_len += aadlen;
        o += aadlen;
        int msglen = rd_be16(pl + o); o += 2;
        if (plen - o < msglen) return STS_INCONSISTENT;
        chunk = pl + o;
        chunk_len = msglen;
        o += msglen;
    }
    /* CTR-process this chunk. */
    {
        aes_ctx_t ac;
        uint8_t stream_blk[16];
        int out_off = 0;
        if (aes_key_setup(&ac, sy->key, sy->klen) < 0) return STS_WRONG_KEY_TYPE;
        /* Byte-stream CTR: a chunk may end mid-block; the unused
         * keystream tail carries into the next PROCESS call. */
        if (s->stream.is_gcm) {
            while (out_off < chunk_len) {
                if (!s->stream.ks_valid || s->stream.ks_off >= 16) {
                    for (int i = 15; i >= 12; i--)
                        if (++s->stream.ctr[i]) break;
                    aes_ecb_encrypt(&ac, s->stream.ctr, s->stream.ks);
                    s->stream.ks_off = 0;
                    s->stream.ks_valid = 1;
                }
                {
                    int m = 16 - s->stream.ks_off;
                    if (m > chunk_len - out_off) m = chunk_len - out_off;
                    for (int i = 0; i < m; i++)
                        resp[out_off + i] =
                            chunk[out_off + i] ^ s->stream.ks[s->stream.ks_off + i];
                    out_off += m;
                    s->stream.ks_off += m;
                }
            }
        } else {
            int L = 15 - s->stream.nonce_len;
            while (out_off < chunk_len) {
                if (!s->stream.ks_valid || s->stream.ks_off >= 16) {
                    if (s->stream.ks_valid) {
                        for (int i = 15; i >= 16 - L; i--)
                            if (++s->stream.ctr[i]) break;
                    }
                    aes_ecb_encrypt(&ac, s->stream.ctr, s->stream.ks);
                    s->stream.ks_off = 0;
                    s->stream.ks_valid = 1;
                }
                {
                    int m = 16 - s->stream.ks_off;
                    if (m > chunk_len - out_off) m = chunk_len - out_off;
                    for (int i = 0; i < m; i++)
                        resp[out_off + i] =
                            chunk[out_off + i] ^ s->stream.ks[s->stream.ks_off + i];
                    out_off += m;
                    s->stream.ks_off += m;
                }
            }
        }
        (void)stream_blk;
        /* accumulate plain/cipher for the finish tag */
        if (encrypt) {
            if (s->stream.plain_len + chunk_len > (int)sizeof(s->stream.plain) ||
                s->stream.cipher_len + chunk_len > (int)sizeof(s->stream.cipher))
                return STS_INCONSISTENT;
            memcpy(s->stream.plain + s->stream.plain_len, chunk, (size_t)chunk_len);
            s->stream.plain_len += chunk_len;
            memcpy(s->stream.cipher + s->stream.cipher_len, resp, (size_t)chunk_len);
            s->stream.cipher_len += chunk_len;
        } else {
            if (s->stream.plain_len + chunk_len > (int)sizeof(s->stream.plain) ||
                s->stream.cipher_len + chunk_len > (int)sizeof(s->stream.cipher))
                return STS_INCONSISTENT;
            memcpy(s->stream.cipher + s->stream.cipher_len, chunk, (size_t)chunk_len);
            s->stream.cipher_len += chunk_len;
            memcpy(s->stream.plain + s->stream.plain_len, resp, (size_t)chunk_len);
            s->stream.plain_len += chunk_len;
        }
        if (!is_finish) {
            *resp_len = chunk_len;
            /* Counter presence+value are returned only on CCM
             * START_ENCRYPT (STSELib stsafea_aes_ccm_encrypt_start
             * response frame); GCM START and all PROCESS/START_DECRYPT
             * responses carry the chunk alone (stsafea_aes_gcm_*_start/
             * process, stsafea_aes_ccm_decrypt_start builders). */
            if (is_start && encrypt && !s->stream.is_gcm) {
                resp[(*resp_len)++] = sy->counter_present ? 1 : 0;
                uint32_t cv = sy->counter_present ? sy->counter - 1 : 0;
                resp[(*resp_len)++] = (uint8_t)(cv >> 24);
                resp[(*resp_len)++] = (uint8_t)(cv >> 16);
                resp[(*resp_len)++] = (uint8_t)(cv >> 8);
                resp[(*resp_len)++] = (uint8_t)cv;
            }
            return STS_OK;
        }
        /* START declared stream totals (used by the device to validate
         * complete stream boundaries, stsafea_aes_ccm_encrypt_start). */
        if ((uint32_t)s->stream.aad_len != s->stream.total_aad ||
            (uint32_t)(encrypt ? s->stream.plain_len : s->stream.cipher_len)
                != s->stream.total_msg)
            return STS_INCONSISTENT;
        /* finish: tag handling */
        {
            uint8_t tag[16];
            int taglen = s->stream.tag_len;
            if (s->stream.is_gcm) {
                /* tag = GHASH(H, aad, cipher) ^ E(K, J0) */
                aes_ctx_t ac2;
                uint8_t H[16], J0[16], S[16], EJ0[16];
                if (aes_key_setup(&ac2, sy->key, sy->klen) < 0)
                    return STS_WRONG_KEY_TYPE;
                memset(H, 0, 16);
                aes_ecb_encrypt(&ac2, H, H);
                if (s->stream.nonce_len == 12) {
                    memcpy(J0, s->stream.nonce, 12);
                    J0[12] = 0; J0[13] = 0; J0[14] = 0; J0[15] = 1;
                } else {
                    uint8_t Y[16] = {0}, blk[16];
                    for (int off = 0; off < s->stream.nonce_len; off += 16) {
                        int m = s->stream.nonce_len - off < 16
                                    ? s->stream.nonce_len - off : 16;
                        memset(blk, 0, 16);
                        memcpy(blk, s->stream.nonce + off, (size_t)m);
                        for (int i = 0; i < 16; i++) Y[i] ^= blk[i];
                        se_ghash_mul(H, Y, Y);
                    }
                    memset(blk, 0, 16);
                    uint64_t bits = (uint64_t)s->stream.nonce_len * 8;
                    for (int i = 0; i < 8; i++) blk[8 + i] = (uint8_t)(bits >> (56 - 8 * i));
                    for (int i = 0; i < 16; i++) Y[i] ^= blk[i];
                    se_ghash_mul(H, Y, Y);
                    memcpy(J0, Y, 16);
                }
                se_ghash(H, s->stream.aad, s->stream.aad_len,
                         s->stream.cipher, s->stream.cipher_len, S);
                aes_ecb_encrypt(&ac2, J0, EJ0);
                for (int i = 0; i < taglen; i++) tag[i] = S[i] ^ EJ0[i];
            } else {
                if (!se_ccm_crypt(sy->key, sy->klen, s->stream.nonce,
                                  s->stream.nonce_len, s->stream.aad,
                                  s->stream.aad_len, s->stream.plain,
                                  s->stream.plain_len, taglen, resp, tag))
                    return STS_WRONG_KEY_TYPE;
            }
            if (encrypt) {
                memcpy(resp + chunk_len, tag, (size_t)taglen);
                *resp_len = chunk_len + taglen;
            } else {
                if (plen - o < taglen) return STS_INCONSISTENT;
                int valid = memcmp(tag, pl + o, (size_t)taglen) == 0;
                memmove(resp + 1, resp, (size_t)chunk_len);
                resp[0] = valid ? 1 : 0;
                *resp_len = 1 + chunk_len;
            }
            s->stream.active = 0;
            return STS_OK;
        }
    }
}


static void sha1_oneshot(const uint8_t *data, size_t len, uint8_t out[20]);

/* Parse [curve_id][repr][Xlen][X][Ylen][Y] at *off_io; pub gets X||Y. */
static int stsafe_parse_point(const uint8_t *pl, int plen, int *off_io,
                              uint8_t pub[64]) {
    int o = *off_io;
    if (plen - o < 2) return -1;
    uint32_t clen = rd_be16(pl + o); o += 2;
    if (plen - o < (int)clen + 1) return -1;
    o += (int)clen;
    o += 1;                                     /* representation id */
    if (plen - o < 2) return -1;
    uint32_t xl = rd_be16(pl + o); o += 2;
    if (xl != 32 || plen - o < 32) return -1;
    memcpy(pub, pl + o, 32); o += 32;
    if (plen - o < 2) return -1;
    uint32_t yl = rd_be16(pl + o); o += 2;
    if (yl != 32 || plen - o < 32) return -1;
    memcpy(pub + 32, pl + o, 32); o += 32;
    *off_io = o;
    return 0;
}

/* Authenticated-establish signature tail (real STSELib framing):
 * [filler=0][sig_pub_slot][hash_id][Rlen][R][Slen][S], where hash_id
 * is [len BE16][OID] per services/stsafea/stsafea_hash.h
 * (STSAFEA_HASH_ALGO_ID_*; 11B for the 9-byte OIDs, 7B for SHA-1).
 * The signed TBS is built exactly as in STSELib api layer
 * (api/stse_symmetric_keys_management.c stse_start_volatile_KEK_session_
 * authenticated / stse_establish_symmetric_key_authenticated, and
 * api/stse_symmetric_keys_management.c establish-host-key twin):
 *   TBS = curve_id (frame bytes, [len][OID])
 *       || [repr=0x04][Xlen][host X][Ylen][host Y]   (host ECDHE pub)
 *       || [0x04][0020][device ephemeral X][0020][device ephemeral Y]
 * signed via stse_sign_for_generic_public_key_slot (api/
 * stse_asymmetric_keys_management.c): digest = Hash_algo(TBS) per the
 * hash_oid in the tail, ECDSA-sign that digest. The device ephemeral
 * is slot 0xFF as set by GENERATE_ECDHE (ext 0x0B), ensured here.
 * This model is P-256-only: a non-P-256 curve_id, a zero-length
 * hash_id (the Ed25519 empty-id form in STSELib), or a signature
 * length other than 32+32 is rejected (STS_WRONG_KEY_TYPE /
 * STS_INCONSISTENT). Digest->ECDSA z conversion: leftmost 32 bytes
 * for hashes longer than 256 bits, right-aligned zero-pad for
 * shorter (FIPS 186-4 leftmost-bits rule for P-256). */
static uint8_t stsafe_verify_auth_tail(stsafe_state_t *s, const uint8_t *pl,
                                       int plen, int tail_off,
                                       int curve_total, int point_end) {
    static const uint8_t oid_sha1[5] = {0x2B,0x0E,0x03,0x02,0x1A};
    static const uint8_t oid_sha256[9] = {0x60,0x86,0x48,0x01,0x65,0x03,0x04,0x02,0x01};
    static const uint8_t oid_sha384[9] = {0x60,0x86,0x48,0x01,0x65,0x03,0x04,0x02,0x02};
    static const uint8_t oid_sha512[9] = {0x60,0x86,0x48,0x01,0x65,0x03,0x04,0x02,0x03};
    static const uint8_t oid_sha224[9] = {0x60,0x86,0x48,0x01,0x65,0x03,0x04,0x02,0x04};
    static const uint8_t oid_sha3_256[9] = {0x60,0x86,0x48,0x01,0x65,0x03,0x04,0x02,0x08};
    static const uint8_t oid_sha3_384[9] = {0x60,0x86,0x48,0x01,0x65,0x03,0x04,0x02,0x09};
    static const uint8_t oid_sha3_512[9] = {0x60,0x86,0x48,0x01,0x65,0x03,0x04,0x02,0x0A};
    static const uint8_t p256_curve_id[10] = {0x00,0x08,0x2A,0x86,0x48,0xCE,0x3D,0x03,0x01,0x07};
    int o = tail_off;
    if (plen - o < 1 + 1 + 2) return STS_INCONSISTENT;
    o += 1;                                     /* filler (0 in STSELib) */
    uint8_t slot = pl[o++];
    if (slot > 7 || !s->pub_slots[slot].valid) return STS_KEY_NOT_FOUND;
    uint32_t hlen = rd_be16(pl + o); o += 2;
    if (hlen == 0) return STS_WRONG_KEY_TYPE;   /* Ed25519 empty id: not modelled */
    if (!((hlen == 5) || (hlen == 9)) || plen - o < (int)hlen)
        return STS_INCONSISTENT;
    int halgo;                                  /* 0=SHA1 1=256 2=384 3=512 4=224 5=SHA3-256 6=384 7=512 */
    if (hlen == 5 && memcmp(pl + o, oid_sha1, 5) == 0) halgo = 0;
    else if (hlen == 9 && memcmp(pl + o, oid_sha256, 9) == 0) halgo = 1;
    else if (hlen == 9 && memcmp(pl + o, oid_sha384, 9) == 0) halgo = 2;
    else if (hlen == 9 && memcmp(pl + o, oid_sha512, 9) == 0) halgo = 3;
    else if (hlen == 9 && memcmp(pl + o, oid_sha224, 9) == 0) halgo = 4;
    else if (hlen == 9 && memcmp(pl + o, oid_sha3_256, 9) == 0) halgo = 5;
    else if (hlen == 9 && memcmp(pl + o, oid_sha3_384, 9) == 0) halgo = 6;
    else if (hlen == 9 && memcmp(pl + o, oid_sha3_512, 9) == 0) halgo = 7;
    else return STS_INCONSISTENT;
    o += (int)hlen;
    if (plen - o < 2 + 32 + 2 + 32) return STS_INCONSISTENT;
    uint8_t sig[64];
    if (rd_be16(pl + o) != 32) return STS_INCONSISTENT;
    o += 2;
    memcpy(sig, pl + o, 32); o += 32;
    if (rd_be16(pl + o) != 32) return STS_INCONSISTENT;
    o += 2;
    memcpy(sig + 32, pl + o, 32); o += 32;
    if (o != plen) return STS_INCONSISTENT;
    /* P-256 ECDHE framing only (STSE_NIST_P_256_ID_VALUE,
     * core/stse_generic_typedef.h; repr 0x04 =
     * STSE_NIST_BRAINPOOL_POINT_REPRESENTATION_ID). */
    stsafe_ensure_ephemeral(s);
    if (curve_total != 10 || memcmp(pl, p256_curve_id, 10) != 0 ||
        point_end - curve_total < 1 || pl[curve_total] != 0x04)
        return STS_WRONG_KEY_TYPE;
    {
        uint8_t tbs[10 + 69 + 69];
        int tl = 0;
        memcpy(tbs + tl, pl, (size_t)curve_total); tl += curve_total;
        memcpy(tbs + tl, pl + curve_total, (size_t)(point_end - curve_total));
        tl += point_end - curve_total;
        tbs[tl++] = 0x04;
        tbs[tl++] = 0; tbs[tl++] = 32;
        memcpy(tbs + tl, s->slots[5].pub, 32); tl += 32;
        tbs[tl++] = 0; tbs[tl++] = 32;
        memcpy(tbs + tl, s->slots[5].pub + 32, 32); tl += 32;
        uint8_t digest[64];
        int dlen;
        if (halgo == 0) { sha1_oneshot(tbs, (size_t)tl, digest); dlen = 20; }
        else if (halgo == 1) { secureboot_sha256(tbs, (size_t)tl, digest); dlen = 32; }
        else if (halgo == 2) { sha512_oneshot(tbs, (size_t)tl, 1, digest); dlen = 48; }
        else if (halgo == 3) { sha512_oneshot(tbs, (size_t)tl, 0, digest); dlen = 64; }
        else if (halgo == 4) { sha256fam_oneshot(tbs, (size_t)tl, 1, digest); dlen = 28; }
        else if (halgo == 5) { sha3_oneshot(tbs, (size_t)tl, 32, digest); dlen = 32; }
        else if (halgo == 6) { sha3_oneshot(tbs, (size_t)tl, 48, digest); dlen = 48; }
        else { sha3_oneshot(tbs, (size_t)tl, 64, digest); dlen = 64; }
        uint8_t z[32];
        if (dlen >= 32) memcpy(z, digest, 32);
        else { memset(z, 0, 32); memcpy(z + 32 - dlen, digest, (size_t)dlen); }
        if (!se256_ecdsa_verify(s->pub_slots[slot].pub, z, sig))
            return STS_INCONSISTENT;
    }
    return STS_OK;
}

static uint8_t stsafe_execute_ext(stsafe_state_t *s, uint8_t cmd,
                                  const uint8_t *pl, int plen,
                                  uint8_t *resp, int *resp_len) {
    *resp_len = 0;
    switch (cmd) {
    case 0x00:  /* START_HASH: [algo_id 11B][msg] */
    case 0x01:  /* PROCESS_HASH: [msg] */
    case 0x02: { /* FINISH_HASH: [msg] -> [digest_size BE16][digest] */
        if (cmd == 0) {
            static const uint8_t oid_sha1[5] = {0x2B,0x0E,0x03,0x02,0x1A};
            static const uint8_t oid_sha256[9] = {0x60,0x86,0x48,0x01,0x65,0x03,0x04,0x02,0x01};
            static const uint8_t oid_sha384[9] = {0x60,0x86,0x48,0x01,0x65,0x03,0x04,0x02,0x02};
            static const uint8_t oid_sha512[9] = {0x60,0x86,0x48,0x01,0x65,0x03,0x04,0x02,0x03};
            static const uint8_t oid_sha224[9] = {0x60,0x86,0x48,0x01,0x65,0x03,0x04,0x02,0x04};
            static const uint8_t oid_sha3_256[9] = {0x60,0x86,0x48,0x01,0x65,0x03,0x04,0x02,0x08};
            static const uint8_t oid_sha3_384[9] = {0x60,0x86,0x48,0x01,0x65,0x03,0x04,0x02,0x09};
            static const uint8_t oid_sha3_512[9] = {0x60,0x86,0x48,0x01,0x65,0x03,0x04,0x02,0x0A};
            if (plen < 11) return STS_INCONSISTENT;
            uint32_t alen = rd_be16(pl);
            int algo;
            if (alen == 5 && memcmp(pl + 2, oid_sha1, 5) == 0) algo = 0;
            else if (alen == 9 && memcmp(pl + 2, oid_sha256, 9) == 0) algo = 1;
            else if (alen == 9 && memcmp(pl + 2, oid_sha384, 9) == 0) algo = 2;
            else if (alen == 9 && memcmp(pl + 2, oid_sha512, 9) == 0) algo = 3;
            else if (alen == 9 && memcmp(pl + 2, oid_sha224, 9) == 0) algo = 4;
            else if (alen == 9 && memcmp(pl + 2, oid_sha3_256, 9) == 0) algo = 5;
            else if (alen == 9 && memcmp(pl + 2, oid_sha3_384, 9) == 0) algo = 6;
            else if (alen == 9 && memcmp(pl + 2, oid_sha3_512, 9) == 0) algo = 7;
            else return STS_INCONSISTENT;
            if (2 + (int)alen > plen) return STS_INCONSISTENT;
            s->hash_algo = algo;
            s->hash_len = 0;
            pl += 2 + alen;
            plen -= 2 + (int)alen;
        }
        if (s->hash_len + plen > (int)sizeof(s->hash_buf)) return STS_INCONSISTENT;
        memcpy(s->hash_buf + s->hash_len, pl, (size_t)plen);
        s->hash_len += plen;
        if (cmd != 2) return STS_OK;
        {
            uint8_t digest[64];
            int dlen;
            if (s->hash_algo == 0) {
                sha1_oneshot(s->hash_buf, (size_t)s->hash_len, digest);
                dlen = 20;
            } else if (s->hash_algo == 1) {
                secureboot_sha256(s->hash_buf, (size_t)s->hash_len, digest);
                dlen = 32;
            } else if (s->hash_algo == 2) {
                sha512_oneshot(s->hash_buf, (size_t)s->hash_len, 1, digest);
                dlen = 48;
            } else if (s->hash_algo == 3) {
                sha512_oneshot(s->hash_buf, (size_t)s->hash_len, 0, digest);
                dlen = 64;
            } else if (s->hash_algo == 4) {   /* SHA-224 (FIPS 180-4) */
                sha256fam_oneshot(s->hash_buf, (size_t)s->hash_len, 1, digest);
                dlen = 28;
            } else if (s->hash_algo == 5) {   /* SHA3-256 (FIPS 202) */
                sha3_oneshot(s->hash_buf, (size_t)s->hash_len, 32, digest);
                dlen = 32;
            } else if (s->hash_algo == 6) {   /* SHA3-384 */
                sha3_oneshot(s->hash_buf, (size_t)s->hash_len, 48, digest);
                dlen = 48;
            } else {                          /* SHA3-512 */
                sha3_oneshot(s->hash_buf, (size_t)s->hash_len, 64, digest);
                dlen = 64;
            }
            resp[0] = (uint8_t)(dlen >> 8);
            resp[1] = (uint8_t)dlen;
            memcpy(resp + 2, digest, (size_t)dlen);
            *resp_len = 2 + dlen;
            return STS_OK;
        }
    }
    case 0x03:  /* START_VOLATILE_KEK_SESSION */
    case 0x04: { /* ESTABLISH_SYMMETRIC_KEYS */
        uint8_t pub[64];
        int o = 0;
        if (stsafe_parse_point(pl, plen, &o, pub) < 0) return STS_INCONSISTENT;
        if (o >= plen) return STS_INCONSISTENT;
        {
            /* Frame layout (STSELib services/stsafea/stsafea_ecc.c
             * stsafea_start_volatile_KEK_session[_authenticated] and
             * stsafea_symmetric_key_slots.c
             * stsafea_establish_symmetric_key[_authenticated]):
             * unauthenticated ends at the alg/kdf byte (0x01 volatile,
             * 0x02 establish); authenticated appends
             * [filler][sigslot][hash_id][Rlen][R][Slen][S] there.
             * The alg byte value is not enforced (legacy callers in
             * this suite send 0x00); the TBS signature is. */
            int curve_total = 2 + (int)rd_be16(pl);
            int point_end = o;
            uint8_t alg_id = pl[o++];
            if (o < plen) {
                uint8_t vst = stsafe_verify_auth_tail(s, pl, plen, o,
                                                      curve_total, point_end);
                if (vst != STS_OK) return vst;
            }
            /* stash for the derivation block below via est_alg */
            s->est_alg = alg_id;
        }
        {
            /* Real derivations per STSELib host-side API
             * (api/stse_symmetric_keys_management.c):
             *  - volatile KEK base key (stse_start_volatile_KEK_session):
             *    HKDF-SHA256(salt=STSAFEA_KEK_HKDF_SALT, IKM=shared_x,
             *    info=device_ephemeral_pub || host_pub, L=32), where the
             *    device ephemeral is slot 0xFF as set by GENERATE_ECDHE.
             *  - establish symmetric keys (stse_establish_symmetric_key):
             *    HKDF-SHA256(same salt, IKM=shared_x, info={0x12,0x13});
             *    OKM (confirmation key || slot keys) is derived at
             *    CONFIRM time once the key-info list is known. */
            se256_t priv;
            uint8_t shared[32];
            stsafe_ensure_ephemeral(s);
            se256_from_be(&priv, s->slots[5].priv);
            if (!se256_ecdh(&priv, pub, shared)) return STS_INVALID_PUB;
            if (cmd == 3) {
                uint8_t info[128];
                memcpy(info, s->slots[5].pub, 64);
                memcpy(info + 64, pub, 64);
                se_hkdf_sha256(stsafe_kek_salt, 32, shared, 32,
                               info, 128, s->volatile_kek, 32);
                s->kek_active = 1;
                s->kek_counter = 0;
            } else {
                memcpy(s->est_shared, shared, 32);
                s->est_valid = 1;
                /* est_alg set from the frame alg byte above */
            }
        }
        return STS_OK;
    }
    case 0x05: { /* CONFIRM_SYMMETRIC_KEYS: [mac 8B][key-info records]
                  * Per STSELib stsafea_confirm_symmetric_key
                  * (services/stsafea/stsafea_symmetric_key_slots.c) and
                  * stse_establish_symmetric_key (api): OKM =
                  * HKDF(salt, shared_x, info={0x12,0x13},
                  * L = 32 + sum(key lens)); mac = AES-CMAC-256(OKM[0:32],
                  * concatenated record bytes) truncated to 8. On match
                  * the OKM key segments are installed into the slots
                  * named by the records.
                  * Record: [info_len BE16][lock][slot][type][mode]
                  * [usage0][usage1][mode union], info_len counting the
                  * bytes after the length field (lib element length =
                  * info_length + 2). */
        if (!s->est_valid || plen < 8 + 2) return STS_KEY_NOT_FOUND;
        {
            uint8_t okm[32 + 8 * 32];
            int okm_len = 32, o = 8, bad = 0;
            /* first pass: validate records, size OKM */
            while (o < plen && !bad) {
                uint32_t il = rd_be16(pl + o);
                uint32_t tl = il + 2;
                if (il < 6 || o + (int)tl > plen) { bad = 1; break; }
                if (pl[o + 3] > 7 || pl[o + 4] > 2 || pl[o + 5] > 5) { bad = 1; break; }
                okm_len += pl[o + 4] == 1 ? 32 : 16;
                o += (int)tl;
            }
            if (bad || o != plen || okm_len > (int)sizeof(okm))
                return STS_INVALID_CMAC;
            {
                static const uint8_t kt_info[2] = {0x12, 0x13};
                uint8_t full[16];
                se_hkdf_sha256(stsafe_kek_salt, 32, s->est_shared, 32,
                               kt_info, 2, okm, okm_len);
                aes_cmac(okm, 32, pl + 8, plen - 8, full);
                if (memcmp(full, pl, 8) != 0) return STS_INVALID_CMAC;
            }
            /* install keys from OKM segments in record order */
            {
                int koff = 32;
                o = 8;
                while (o < plen) {
                    uint32_t tl = rd_be16(pl + o) + 2;
                    const uint8_t *inf = pl + o + 2; /* lock.. */
                    uint8_t slot = inf[1], type = inf[2], mode = inf[3];
                    int klen = type == 1 ? 32 : 16;
                    int tag_len = 16, ctr_present = 0;
                    uint32_t ctr = 0;
                    stsafe_sym_t *sy = &s->sym[slot];
                    if (mode == 0) {          /* CCM union */
                        if (tl >= 10) {
                            tag_len = inf[6] ? inf[6] : 16;
                            ctr_present = (inf[7] >> 7) & 1;
                            if (ctr_present && tl >= 14)
                                ctr = ((uint32_t)inf[8] << 24) | ((uint32_t)inf[9] << 16) |
                                      ((uint32_t)inf[10] << 8) | inf[11];
                        }
                    } else if (mode == 1 || mode == 3) {
                        if (tl >= 9) tag_len = inf[6];
                    }
                    memset(sy, 0, sizeof(*sy));
                    memcpy(sy->key, okm + koff, (size_t)klen);
                    koff += klen;
                    sy->klen = klen;
                    sy->mode = mode;
                    sy->tag_len = tag_len;
                    sy->counter_present = ctr_present;
                    sy->counter = ctr;
                    sy->lock_ind = inf[0];
                    sy->usage[0] = inf[4];
                    sy->usage[1] = inf[5];
                    sy->valid = 1;
                    o += (int)tl;
                }
            }
            memset(s->est_shared, 0, 32);
            s->est_valid = 0;
            return STS_OK;
        }
    }
    case 0x06: { /* STOP_VOLATILE_KEK_SESSION */
        memset(s->volatile_kek, 0, 32);
        s->kek_active = 0;
        s->kek_counter = 0;
        return STS_OK;
    }
    case 0x07: { /* WRITE_HOST_KEY_V2_PLAINTEXT:
                  * [pad3][key_type][mac||cipher keys] */
        if (plen < 4) return STS_INCONSISTENT;
        if (pl[3] == 0 && plen >= 4 + 32) {
            s->host_key_len = 16;
            memcpy(s->host_mac_key, pl + 4, 16);
            memcpy(s->host_cipher_key, pl + 20, 16);
        } else if (pl[3] == 1 && plen >= 4 + 64) {
            s->host_key_len = 32;
            memcpy(s->host_mac_key, pl + 4, 32);
            memcpy(s->host_cipher_key, pl + 36, 32);
        } else return STS_INCONSISTENT;
        s->host_present = 1;
        s->cmac_counter = 0;
        return STS_OK;
    }
    case 0x08: { /* WRITE_HOST_KEY_V2_WRAPPED: [envelope] only.
                  * Per STSELib: host-key envelope plaintext is
                  * [0,0,0][key_type][mac||cipher keys][0x80][0 pad]
                  * (40B for AES-128, 72B for AES-256), wrapped with the
                  * session working KEK via RFC 3394 (stse_KEK_wrap ->
                  * stse_platform_nist_kw_encrypt), giving 48B/80B
                  * envelopes (services/stsafea/stsafea_host_key_slot.c
                  * stsafea_host_key_provisioning_wrapped sends the
                  * envelope alone, no prefix). */
        uint8_t plain[512];
        uint8_t wkek[32];
        if (!s->kek_active) return STS_SESSION_ERR;
        stsafe_derive_working_kek(s, wkek);
        if (!se_aes_kw_unwrap(wkek, 32, pl, plen, plain))
            return STS_INCONSISTENT;
        {
            int wl = plen - 8;
            int kl;
            if (wl < 4 || plain[0] || plain[1] || plain[2]) return STS_INCONSISTENT;
            if (plain[3] == 0) kl = 32;
            else if (plain[3] == 1) kl = 64;
            else return STS_INCONSISTENT;
            if (wl != 4 + kl + 4 || plain[4 + kl] != 0x80)
                return STS_INCONSISTENT;
            s->host_key_len = kl / 2;
            memcpy(s->host_mac_key, plain + 4, (size_t)(kl / 2));
            memcpy(s->host_cipher_key, plain + 4 + kl / 2, (size_t)(kl / 2));
        }
        s->host_present = 1;
        s->cmac_counter = 0;
        return STS_OK;
    }
    case 0x09: { /* WRITE_SYMMETRIC_KEY_WRAPPED: [envelope] only.
                  * Plaintext is [key_info][key][0x80][0 pad to 8B]
                  * wrapped with the working KEK via RFC 3394
                  * (STSELib stse_write_symmetric_key_wrapped). */
        uint8_t plain[512];
        uint8_t wkek[32];
        int wl;
        if (!s->kek_active) return STS_SESSION_ERR;
        stsafe_derive_working_kek(s, wkek);
        if (!se_aes_kw_unwrap(wkek, 32, pl, plen, plain))
            return STS_INCONSISTENT;
        wl = stsafe_unpad(plain, plen - 8);
        if (wl < 0) return STS_INCONSISTENT;
        return stsafe_provision_sym(s, plain, wl);
    }
    case 0x0A: { /* WRITE_PUBLIC_KEY: [slot][curve_id][repr][Xlen][X][Ylen][Y] */
        if (plen < 1) return STS_INCONSISTENT;
        uint8_t slot = pl[0];
        if (slot > 7) return STS_INCONSISTENT;
        {
            int o = 1;
            uint8_t pub[64];
            if (stsafe_parse_point(pl, plen, &o, pub) < 0) return STS_INCONSISTENT;
            memcpy(s->pub_slots[slot].pub, pub, 64);
            s->pub_slots[slot].valid = 1;
            return STS_OK;
        }
    }
    case 0x0B: { /* GENERATE_ECDHE: [curve_id] -> ephemeral pub in slot 5 */
        se256_t priv;
        se256_rand_scalar(&s->rng, &priv);
        se256_to_be(&priv, s->slots[5].priv);
        se256_make_pubkey(&priv, s->slots[5].pub);
        s->slots[5].valid = 1;
        resp[0] = 0x04;
        resp[1] = 0; resp[2] = 32;
        memcpy(resp + 3, s->slots[5].pub, 32);
        resp[35] = 0; resp[36] = 32;
        memcpy(resp + 37, s->slots[5].pub + 32, 32);
        *resp_len = 69;
        return STS_OK;
    }
    case 0x0E: { /* GENERATE_CHALLENGE */
        for (int i = 0; i < 32; i += 4) {
            uint32_t v = rng_next(&s->rng);
            memcpy(s->challenge + i, &v, 4);
        }
        s->challenge_valid = 1;
        memcpy(resp, s->challenge, 32);
        *resp_len = 32;
        return STS_OK;
    }
    case 0x0F: { /* VERIFY_ENTITY_SIGNATURE:
                  * [pub_slot][Rlen][R][Slen][S] over SHA256(challenge) */
        if (plen < 1 + 2 + 32 + 2 + 32) return STS_INCONSISTENT;
        {
            uint8_t slot = pl[0];
            int o = 1;
            uint8_t sig[64], digest[32];
            if (slot > 7 || !s->pub_slots[slot].valid) return STS_KEY_NOT_FOUND;
            if (rd_be16(pl + o) != 32) return STS_INCONSISTENT;
            o += 2;
            memcpy(sig, pl + o, 32); o += 32;
            if (plen - o < 2 || rd_be16(pl + o) != 32) return STS_INCONSISTENT;
            o += 2;
            memcpy(sig + 32, pl + o, 32);
            if (!s->challenge_valid) { resp[0] = 0; *resp_len = 1; return STS_OK; }
            secureboot_sha256(s->challenge, 32, digest);
            resp[0] = se256_ecdsa_verify(s->pub_slots[slot].pub, digest, sig) ? 1 : 0;
            *resp_len = 1;
            return STS_OK;
        }
    }
    case 0x10: { /* DERIVE_KEYS (HKDF-SHA256):
                  * [isrc][ikmmode+len+ikm | slot]
                  * [flags][hash_algo_id 11B]
                  * [salt_src][len+val | slot]        (if extract)
                  * [info_len BE16][info]              (if expand)
                  * per OKM: [desc_len BE16][dest][keylen BE16 |
                  *           lock+slot+type+mode+usage+union] */
        {
            int o = 0;
            uint8_t ikm[64];
            int ikm_len = 0;
            uint8_t flags, prk[32];
            int extract, expand;
            static const uint8_t oid_sha256[9] =
                {0x60,0x86,0x48,0x01,0x65,0x03,0x04,0x02,0x01};
            if (plen < 1) return STS_INCONSISTENT;
            uint8_t isrc = pl[o++];
            if (isrc == 0x00) {
                int ilen;
                if (plen - o < 3) return STS_INCONSISTENT;
                o += 1;                         /* mode byte */
                ilen = rd_be16(pl + o); o += 2;
                if (ilen > 64 || plen - o < ilen) return STS_INCONSISTENT;
                memcpy(ikm, pl + o, (size_t)ilen);
                ikm_len = ilen; o += ilen;
            } else if (isrc == 0x02) {
                if (plen - o < 1) return STS_INCONSISTENT;
                uint8_t slot = pl[o++];
                if (slot > 7 || !s->sym[slot].valid) return STS_KEY_NOT_FOUND;
                memcpy(ikm, s->sym[slot].key, (size_t)s->sym[slot].klen);
                ikm_len = s->sym[slot].klen;
            } else return STS_INCONSISTENT;
            if (plen - o < 12) return STS_INCONSISTENT;
            flags = pl[o++];
            extract = (flags >> 1) & 1;
            expand = flags & 1;
            if (rd_be16(pl + o) != 9 || memcmp(pl + o + 2, oid_sha256, 9) != 0)
                return STS_INCONSISTENT;
            o += 11;
            if (extract) {
                uint8_t ssrc = pl[o++];
                uint8_t salt[64];
                int slen = 0;
                if (ssrc == 0x00) {
                    if (plen - o < 2) return STS_INCONSISTENT;
                    slen = rd_be16(pl + o); o += 2;
                    if (slen > 64 || plen - o < slen) return STS_INCONSISTENT;
                    memcpy(salt, pl + o, (size_t)slen); o += slen;
                } else if (ssrc == 0x02) {
                    if (plen - o < 1) return STS_INCONSISTENT;
                    uint8_t slot = pl[o++];
                    if (slot > 7 || !s->sym[slot].valid) return STS_KEY_NOT_FOUND;
                    memcpy(salt, s->sym[slot].key, (size_t)s->sym[slot].klen);
                    slen = s->sym[slot].klen;
                } else return STS_INCONSISTENT;
                if (slen == 0) {
                    memset(salt, 0, 32);
                    slen = 32;
                }
                se_hmac_sha256(salt, slen, ikm, ikm_len, prk);
                if (!expand) {
                    int slot = -1;
                    for (int i = 0; i < 8; i++)
                        if (!s->sym[i].valid) { slot = i; break; }
                    if (slot < 0) return STS_KEY_BLOCKED;
                    memset(&s->sym[slot], 0, sizeof(s->sym[slot]));
                    memcpy(s->sym[slot].key, prk, 32);
                    s->sym[slot].klen = 32;
                    s->sym[slot].mode = 4;      /* HKDF */
                    s->sym[slot].valid = 1;
                    resp[0] = (uint8_t)slot;
                    *resp_len = 1;
                    return STS_OK;
                }
            } else {
                memcpy(prk, ikm, (size_t)ikm_len > 32 ? 32 : (size_t)ikm_len);
                if (ikm_len < 32) memset(prk + ikm_len, 0, (size_t)(32 - ikm_len));
            }
            if (!expand) return STS_INCONSISTENT;
            {
                const uint8_t *info = NULL;
                int info_len = 0;
                uint8_t stream[512];
                int total_need = 0, ro = 0;
                if (plen - o < 2) return STS_INCONSISTENT;
                info_len = rd_be16(pl + o); o += 2;
                if (info_len > 0) {
                    if (plen - o < info_len) return STS_INCONSISTENT;
                    info = pl + o; o += info_len;
                }
                /* first pass: total output length */
                {
                    int oo = o;
                    while (oo < plen) {
                        int dlen, dest, klen = 0;
                        if (plen - oo < 2) return STS_INCONSISTENT;
                        dlen = rd_be16(pl + oo);
                        if (plen - oo < 2 + dlen) return STS_INCONSISTENT;
                        dest = pl[oo + 2];
                        if (dest == 0x01) {
                            if (dlen < 3) return STS_INCONSISTENT;
                            klen = rd_be16(pl + oo + 3);
                        } else if (dest == 0x02) {
                            if (dlen < 2) return STS_INCONSISTENT;
                            uint8_t type = pl[oo + 2 + 3];
                            klen = type == 0 ? 16 : type == 1 ? 32 : 32;
                        } else return STS_INCONSISTENT;
                        total_need += klen;
                        oo += 2 + dlen;
                    }
                }
                if (total_need > (int)sizeof(stream)) return STS_INCONSISTENT;
                se_hkdf_expand(prk, 32, info, info_len, stream, total_need);
                {
                    int soff = 0;
                    while (o < plen) {
                        int dlen = rd_be16(pl + o);
                        int dest = pl[o + 2];
                        if (dest == 0x01) {
                            int klen = rd_be16(pl + o + 3);
                            memcpy(resp + ro, stream + soff, (size_t)klen);
                            ro += klen; soff += klen;
                        } else {
                            uint8_t lock = pl[o + 3];
                            const uint8_t *inf = pl + o + 4;
                            int ilen = dlen - 2;
                            uint8_t slot = inf[0];
                            uint8_t type = ilen > 1 ? inf[1] : 0;
                            uint8_t mode = ilen > 2 ? inf[2] : 0;
                            int klen = type == 0 ? 16 : type == 1 ? 32 : 32;
                            if (slot > 7) return STS_INCONSISTENT;
                            memset(&s->sym[slot], 0, sizeof(s->sym[slot]));
                            memcpy(s->sym[slot].key, stream + soff, (size_t)klen);
                            s->sym[slot].klen = klen;
                            s->sym[slot].mode = mode;
                            s->sym[slot].tag_len = ilen > 5 ? inf[5] : 16;
                            s->sym[slot].lock_ind = lock;
                            if (ilen > 3) s->sym[slot].usage[0] = inf[3];
                            if (ilen > 4) s->sym[slot].usage[1] = inf[4];
                            s->sym[slot].valid = 1;
                            resp[ro++] = slot;
                            soff += klen;
                        }
                        o += 2 + dlen;
                    }
                }
                *resp_len = ro;
                return STS_OK;
            }
        }
    }
    case 0x11:  /* START_ENCRYPT */
    case 0x12:  /* PROCESS_ENCRYPT */
    case 0x13:  /* FINISH_ENCRYPT */
    case 0x14:  /* START_DECRYPT */
    case 0x15:  /* PROCESS_DECRYPT */
    case 0x16:  /* FINISH_DECRYPT */
        return stsafe_stream_step(s, cmd, pl, plen, resp, resp_len);
    case 0x1A: { /* DECOMPRESS_PUBLIC_KEY: [curve_id][repr][X] -> [Y] */
        int o = 0;
        if (plen < 2) return STS_INCONSISTENT;
        uint32_t clen = rd_be16(pl + o); o += 2;
        if (plen - o < (int)clen + 1 + 32) return STS_INCONSISTENT;
        o += (int)clen;
        uint8_t repr = pl[o++];
        if (se256_point_decompress(pl + o, repr & 1, resp) < 0)
            return STS_INVALID_PUB;
        *resp_len = 32;
        return STS_OK;
    }
    case 0x18: { /* ESTABLISH_HOST_KEY_V2:
                  * [curve][repr][X][Y][alg_id=0x03][host_key_type]
                  * (+ authenticated tail [filler][sigslot][hash_id]
                  * [Rlen][R][Slen][S] verified as in
                  * stsafea_establish_host_key_authenticated,
                  * services/stsafea/stsafea_host_key_slot.c, with the
                  * same TBS construction as ext 0x03/0x04).
                  * Derivation per STSELib stse_establish_host_key
                  * (api/stse_symmetric_keys_management.c): OKM =
                  * HKDF-SHA256(STSAFEA_KEK_HKDF_SALT, shared_x,
                  * info=host_pub || device_ephemeral_pub,
                  * L = maclen+cipherlen); mac key first, cipher second.
                  * A missing key-type byte (legacy callers) means
                  * AES-128. */
        uint8_t pub[64];
        int o = 0;
        if (stsafe_parse_point(pl, plen, &o, pub) < 0 || o >= plen)
            return STS_INCONSISTENT;
        {
            int curve_total = 2 + (int)rd_be16(pl);
            int point_end = o;
            int kt = 0;
            se256_t priv;
            uint8_t shared[32], info[128], okm[64];
            int klen;
            o += 1;                   /* alg_id (0x03 in STSELib builder) */
            if (o < plen) {
                kt = pl[o++];
                if (kt > 1) return STS_INCONSISTENT;
            }
            if (o < plen) {
                uint8_t vst = stsafe_verify_auth_tail(s, pl, plen, o,
                                                      curve_total, point_end);
                if (vst != STS_OK) return vst;
            }
            stsafe_ensure_ephemeral(s);
            se256_from_be(&priv, s->slots[5].priv);
            if (!se256_ecdh(&priv, pub, shared)) return STS_INVALID_PUB;
            memcpy(info, pub, 64);
            memcpy(info + 64, s->slots[5].pub, 64);
            klen = kt ? 32 : 16;
            se_hkdf_sha256(stsafe_kek_salt, 32, shared, 32,
                           info, 128, okm, 2 * klen);
            memcpy(s->host_mac_key, okm, (size_t)klen);
            memcpy(s->host_cipher_key, okm + klen, (size_t)klen);
            s->host_key_len = klen;
            s->host_present = 1;
            s->cmac_counter = 0;
            return STS_OK;
        }
    }
    }
    return STS_NOT_SUPPORTED;
}


/* Execute one command payload (already decrypted/un-MAC'd).
 * Writes response payload into resp[]; returns status code. */
static uint8_t stsafe_execute(stsafe_state_t *s, int ext, uint8_t cmd,
                              const uint8_t *pl, int plen,
                              uint8_t *resp, int *resp_len) {
    *resp_len = 0;
    if (ext) {
        if (cmd == 0x07) {  /* WRITE_HOST_KEY_V2_PLAINTEXT */
            if (plen < 4) return STS_INCONSISTENT;
            uint8_t kt = pl[3];
            if (kt == 0 && plen >= 4 + 32) {
                s->host_key_len = 16;
                memcpy(s->host_mac_key, pl + 4, 16);
                memcpy(s->host_cipher_key, pl + 20, 16);
            } else if (kt == 1 && plen >= 4 + 64) {
                s->host_key_len = 32;
                memcpy(s->host_mac_key, pl + 4, 32);
                memcpy(s->host_cipher_key, pl + 36, 32);
            } else return STS_INCONSISTENT;
            s->host_present = 1;
            s->cmac_counter = 0;
            return STS_OK;
        }
        if (cmd == 23) {  /* WRITE_SYMMETRIC_KEY_PLAINTEXT:
                           * [lock][slot][type][mode][usage2][union][key] */
            if (plen < 6) return STS_INCONSISTENT;
            uint8_t slot = pl[1];
            uint8_t type = pl[2], mode = pl[3];
            if (slot > 7 || type > 2 || mode > 5) return STS_INCONSISTENT;
            int info_len = 6, tag_len = 16, ctr_present = 0;
            uint32_t ctr = 0;
            if (mode == 0) {          /* CCM union */
                if (plen < 8) return STS_INCONSISTENT;
                tag_len = pl[6] ? pl[6] : 16;
                ctr_present = (pl[7] >> 7) & 1;
                info_len = 8;
                if (ctr_present) {
                    if (plen < 12) return STS_INCONSISTENT;
                    ctr = ((uint32_t)pl[8] << 24) | ((uint32_t)pl[9] << 16) |
                          ((uint32_t)pl[10] << 8) | pl[11];
                    info_len = 12;
                }
            } else if (mode == 1 || mode == 3) {  /* CMAC min/GCM tag len */
                if (plen < 7) return STS_INCONSISTENT;
                tag_len = pl[6];
                info_len = 7;
            }
            int klen = type == 0 ? 16 : type == 1 ? 32 : plen - info_len;
            if (klen < 1 || klen > 32 || plen < info_len + klen)
                return STS_INCONSISTENT;
            {
                stsafe_sym_t *sy = &s->sym[slot];
                memset(sy, 0, sizeof(*sy));
                memcpy(sy->key, pl + info_len, (size_t)klen);
                sy->klen = klen;
                sy->mode = mode;
                sy->tag_len = tag_len;
                sy->counter_present = ctr_present;
                sy->counter = ctr;
                sy->lock_ind = pl[0];
                sy->usage[0] = pl[4];
                sy->usage[1] = pl[5];
                sy->valid = 1;
            }
            return STS_OK;
        }
        if (cmd == 25) {  /* ERASE_SYMMETRIC_KEY_SLOT: [slot] */
            if (plen < 1 || pl[0] > 7) return STS_INCONSISTENT;
            memset(&s->sym[pl[0]], 0, sizeof(stsafe_sym_t));
            return STS_OK;
        }
        return stsafe_execute_ext(s, cmd, pl, plen, resp, resp_len);
    }
    switch (cmd) {
    case 0x00:  /* ECHO */
        if (plen > 500) return STS_INCONSISTENT;
        memcpy(resp, pl, (size_t)plen);
        *resp_len = plen;
        return STS_OK;
    case 0x01:  /* RESET */
        return STS_OK;
    case 0x02: { /* GENERATE_RANDOM: BE16 count */
        if (plen < 2) return STS_INCONSISTENT;
        int want = rd_be16(pl);
        if (want < 1 || want > 400) return STS_INCONSISTENT;
        for (int i = 0; i < want; i++)
            resp[i] = (uint8_t)(rng_next(&s->rng) & 0xFF);
        *resp_len = want;
        return STS_OK;
    }
    case 0x05: { /* READ data zone: [option][zone][off BE16][len BE16] */
        if (plen < 6) return STS_INCONSISTENT;
        uint8_t zone = pl[1];
        uint32_t off = rd_be16(pl + 2), ln = rd_be16(pl + 4);
        if (zone >= STSAFE_ZONE_COUNT || off + ln > STSAFE_ZONE_SIZE)
            return STS_INCONSISTENT;
        memcpy(resp, s->zones[zone] + off, ln);
        *resp_len = (int)ln;
        return STS_OK;
    }
    case 0x06: { /* UPDATE data zone: [option][zone][off][len][data] */
        if (plen < 6) return STS_INCONSISTENT;
        uint8_t zone = pl[1];
        uint32_t off = rd_be16(pl + 2), ln = rd_be16(pl + 4);
        if (zone >= STSAFE_ZONE_COUNT || off + ln > STSAFE_ZONE_SIZE ||
            plen < 6 + (int)ln) return STS_INCONSISTENT;
        memcpy(s->zones[zone] + off, pl + 6, ln);
        return STS_OK;
    }
    case 0x10: { /* PUT_ATTRIBUTE: [tag][value] */
        if (plen < 1) return STS_INCONSISTENT;
        uint8_t tag = pl[0];
        if (tag == 0x17) {        /* V1 host keys: mac16||cipher16 */
            if (plen < 33) return STS_INCONSISTENT;
            s->host_key_len = 16;
            memcpy(s->host_mac_key, pl + 1, 16);
            memcpy(s->host_cipher_key, pl + 17, 16);
            s->host_present = 1;
            s->cmac_counter = 0;
            return STS_OK;
        }
        if (tag == 0x2A) {        /* perso encryption flags: [cmd][flags]...
                                   * Flag bits per STSELib command AC table
                                   * record format (stse_cmd_authorization_
                                   * record_t host_encryption_flags):
                                   * bit1 = cmd encryption, bit0 = rsp. */
            for (int i = 1; i + 1 < plen; i += 2) {
                uint8_t c = pl[i] & 0x1F;
                if (c < 29) {
                    s->cmd_enc[c] = (pl[i + 1] >> 1) & 1;
                    s->rsp_enc[c] = pl[i + 1] & 1;
                }
            }
            return STS_OK;
        }
        if (tag == 0x24) {        /* command AC config: [cmd][ac]... */
            for (int i = 1; i + 1 < plen; i += 2) {
                uint8_t c = pl[i] & 0x1F;
                if (c < 29) s->cmd_ac[c] = pl[i + 1];
            }
            return STS_OK;
        }
        if (tag == 0x09) {        /* password slot: 16-byte password */
            if (plen < 17) return STS_INCONSISTENT;
            memcpy(s->password, pl + 1, 16);
            s->pw_set = 1;
            s->pw_tries = 3;
            return STS_OK;
        }
        if (tag == 0x4B) {        /* sym provisioning ctrl: [slot][3B] */
            if (plen < 5 || pl[1] > 7) return STS_INCONSISTENT;
            memcpy(s->sym_ctrl[pl[1]], pl + 2, 3);
            return STS_OK;
        }
        if (tag == 0x08) {        /* life cycle state (STSELib
                                   * stsafea_put_life_cyle_state: 1-byte
                                   * enum stsafea_life_cycle_state_t) */
            uint8_t v;
            if (plen != 2) return STS_INCONSISTENT;
            v = pl[1];
            if (v != 0x01 && v != 0x02 && v != 0x03 && v != 0x04 &&
                v != 0x81 && v != 0x83)
                return STS_INCONSISTENT;
            s->lifecycle_state = v;
            return STS_OK;
        }
        if (tag == 0x0A) {        /* I2C parameters (STSELib
                                   * stsafea_put_i2c_parameters: packed
                                   * stsafea_i2c_parameters_t, 2 bytes:
                                   * [filler|addr<<1][lock|mode|idle]).
                                   * Once the lock bit (byte1 bit7) is
                                   * set, further PUTs are rejected. */
            if (plen != 3) return STS_INCONSISTENT;
            if (s->i2c_params[1] & 0x80) return STS_AC_NOT_SATISFIED;
            memcpy(s->i2c_params, pl + 1, 2);
            return STS_OK;
        }
        if (tag == 0x4A) {        /* host-key provisioning ctrl fields
                                   * (STSELib
                                   * stsafea_host_key_provisioning_ctrl_
                                   * fields_t, services/stsafea/
                                   * stsafea_host_key_slot.h): 2 bytes,
                                   * byte0 = wrapped_anonymous:1,
                                   * plaintext:1, reprovision:1,
                                   * change_right:1, filler:4 (must be
                                   * 0); byte1 = wrapped_or_DH_derived_
                                   * authentication_key. PUT sends the
                                   * struct as-is (sizeof = 2). */
            if (plen != 3) return STS_INCONSISTENT;
            if (pl[1] & 0xF0u) return STS_INCONSISTENT;   /* filler */
            memcpy(s->host_ctrl, pl + 1, 2);
            return STS_OK;
        }
        if (tag == 0x13) {        /* private key slot operation mode
                                   * (STSELib stsafea_set_private_key_slot,
                                   * services/stsafea/
                                   * stsafea_asymmetric_key_slots.h
                                   * stsafea_private_key_operation_mode_t):
                                   * [tag][slot][mode0][mode1].
                                   * mode0: ephemeral:1, filler:6 (must
                                   * be 0), change_right:1 (must be 0 on
                                   * PUT; QUERY returns current state).
                                   * mode1: key_establishment:1,
                                   * reserved:1 (must be 0),
                                   * sig_gen_external:1, sig_gen_int_ext:1,
                                   * generate_key_AC:2 (0 free, 1 Host-CMAC,
                                   * 2 reserved, 3 forbidden),
                                   * EdDSA_variant:2 (must be 0 for the
                                   * P-256-only model). Bitfield order
                                   * is MSB-first as documented there.
                                   * Ephemeral slot 0xFF: only its
                                   * Generate Key AC may change. */
            uint8_t slot, m0, m1;
            int idx;
            if (plen != 4) return STS_INCONSISTENT;
            slot = pl[1]; m0 = pl[2]; m1 = pl[3];
            if (slot == 0xFF) idx = 5;
            else if (slot <= 4) idx = slot;
            else return STS_INCONSISTENT;
            if (m0 & 0x7E) return STS_INCONSISTENT;  /* filler bits6:1 */
            if (m0 & 0x01) return STS_INCONSISTENT;  /* change_right on PUT */
            if ((m0 & 0x80u) != (slot == 0xFF ? 0x80u : 0u))
                return STS_INCONSISTENT;             /* ephemeral bit */
            if (m1 & 0x40) return STS_INCONSISTENT;  /* reserved bit6 */
            if (m1 & 0x03) return STS_INCONSISTENT;  /* EdDSA variant must be 0 */
            if (((m1 >> 2) & 3u) == 2) return STS_INCONSISTENT; /* genkey AC reserved */
            if (slot == 0xFF && (m1 & 0xB0))
                return STS_INCONSISTENT;  /* ephemeral: only genkey AC may change */
            s->priv_mode[idx][0] = m0;
            s->priv_mode[idx][1] = m1;
            s->priv_mode_valid[idx] = 1;
            return STS_OK;
        }
        if (tag == 0x11) {        /* product data records
                                   * [subtag][len][data]: subtag 0x01
                                   * (STSAFEA_SUB_TAG_MASK_ID, mask id)
                                   * is factory data — STSELib models it
                                   * QUERY-only (stsafea_query_mask_id),
                                   * so PUT of subtag 0x01 is rejected;
                                   * other records are stored structured
                                   * by subtag (QUERY 0x11 below).
                                   * Record framing follows this model's
                                   * established QUERY 0x11 wire form. */
            if (plen < 3) return STS_INCONSISTENT;
            /* Subtag 0x02 (ST number, 9B per STSELib dev/1.2.0
             * STSAFEA_ST_NUMBER_SIZE) is factory data in the same
             * combined query (stsafea_query_mask_id_st_number),
             * rejected on PUT like mask id (2026-12-15). */
            if (pl[1] == 0x01 || pl[1] == 0x02) return STS_AC_NOT_SATISFIED;
            if (plen != 3 + pl[2]) return STS_INCONSISTENT;
            return stsafe_blob_put(s, tag, pl + 1, plen - 1) == 0
                       ? STS_OK : STS_INCONSISTENT;
        }
        if (stsafe_tag_generic(tag)) {
            /* Defined subject tag without structured semantics in
             * STSELib (per-tag table at stsafe_tag_generic): generic
             * blob store (model). */
            return stsafe_blob_put(s, tag, pl + 1, plen - 1) == 0
                       ? STS_OK : STS_INCONSISTENT;
        }
        return STS_ENTRY_NOT_FOUND;
    }
    case 0x14: { /* QUERY: [tag] */
        if (plen < 1) return STS_INCONSISTENT;
        if (pl[0] == 0x47) {      /* host key slot V2 */
            resp[0] = s->host_present ? 1 : 0;
            resp[1] = s->host_key_len == 32 ? 1 : 0;
            resp[2] = (uint8_t)(s->cmac_counter >> 24);
            resp[3] = (uint8_t)(s->cmac_counter >> 16);
            resp[4] = (uint8_t)(s->cmac_counter >> 8);
            resp[5] = (uint8_t)s->cmac_counter;
            *resp_len = 6;
            return STS_OK;
        }
        if (pl[0] == 0x17) {      /* host key slot V1 */
            resp[0] = s->host_present ? 1 : 0;
            resp[1] = (uint8_t)(s->cmac_counter >> 16);
            resp[2] = (uint8_t)(s->cmac_counter >> 8);
            resp[3] = (uint8_t)s->cmac_counter;
            *resp_len = 4;
            return STS_OK;
        }
        if (pl[0] == 0x08) {      /* life cycle state (default BORN=1) */
            resp[0] = s->lifecycle_state;
            *resp_len = 1;
            return STS_OK;
        }
        if (pl[0] == 0x0A) {      /* I2C parameters: 2-byte bitfields */
            memcpy(resp, s->i2c_params, 2);
            *resp_len = 2;
            return STS_OK;
        }
        if (pl[0] == 0x24) {      /* command authorization config table
                                   * (STSELib stsafea_get_command_AC_table
                                   * response: [CR][count][records], each
                                   * record [header][AC][enc flags with
                                   * bit1=cmd, bit0=rsp]; extended-command
                                   * records are not modelled). */
            int o = 0;
            resp[o++] = 0x03;     /* change rights: enc-flag + AC both CR */
            resp[o++] = 29;
            for (int i = 0; i < 29; i++) {
                resp[o++] = (uint8_t)i;
                resp[o++] = s->cmd_ac[i];
                resp[o++] = (uint8_t)((s->cmd_enc[i] << 1) | s->rsp_enc[i]);
            }
            *resp_len = o;
            return STS_OK;
        }
        if (pl[0] == 0x09) {      /* password slot: [present][tries] */
            resp[0] = s->pw_set ? 1 : 0;
            resp[1] = (uint8_t)s->pw_tries;
            *resp_len = 2;
            return STS_OK;
        }
        if (pl[0] == 0x4A) {      /* host-key provisioning ctrl: the
                                   * 2-byte struct stored by PUT 0x4A
                                   * (stsafea_query_host_key_provisioning_
                                   * ctrl_fields; zeros at reset) */
            memcpy(resp, s->host_ctrl, 2);
            *resp_len = 2;
            return STS_OK;
        }
        if (pl[0] == 0x13) {      /* private key slot mode:
                                   * [tag][slot] -> [mode0][mode1] as
                                   * stored by PUT 0x13; no PUT yet for
                                   * the slot -> ENTRY_NOT_FOUND */
            int idx, bl = 0;
            (void)bl;
            if (plen < 2) return STS_INCONSISTENT;
            if (pl[1] == 0xFF) idx = 5;
            else if (pl[1] <= 4) idx = pl[1];
            else return STS_INCONSISTENT;
            if (!s->priv_mode_valid[idx]) return STS_ENTRY_NOT_FOUND;
            resp[0] = s->priv_mode[idx][0];
            resp[1] = s->priv_mode[idx][1];
            *resp_len = 2;
            return STS_OK;
        }
        if (pl[0] == 0x11) {      /* product data: [subtag][size][data] */
            if (plen < 2) return STS_INCONSISTENT;
            static const uint8_t mask_id[8] = {'S','T','A','1','2','0',0,0};
            /* ST number subtag 0x02 (STSELib dev/1.2.0
             * stsafea_query_mask_id_st_number): [0x02][9][data];
             * size 9 from STSAFEA_ST_NUMBER_SIZE (the header's
             * param doc says 7B — the define sizes the frame
             * element). Factory value is a model constant, like
             * mask_id above. */
            static const uint8_t st_number[9] =
                {'S','T','S','A','F','E','A','1','2'};
            if (pl[1] == 0x02) {
                resp[0] = 0x02; resp[1] = 9;
                memcpy(resp + 2, st_number, 9);
                *resp_len = 11;
                return STS_OK;
            }
            if (pl[1] != 0x01) {
                /* structured record stored by PUT 0x11 */
                int bl = 0;
                const uint8_t *b = stsafe_blob_get(s, 0x11, &bl);
                if (!b || bl < 2 || b[0] != pl[1]) return STS_ENTRY_NOT_FOUND;
                memcpy(resp, b, (size_t)bl);
                *resp_len = bl;
                return STS_OK;
            }
            resp[0] = 0x01; resp[1] = 8;
            memcpy(resp + 2, mask_id, 8);
            *resp_len = 10;
            return STS_OK;
        }
        if (pl[0] == 0x12) {      /* data partition config: 4 zone records */
            for (int i = 0; i < STSAFE_ZONE_COUNT; i++) {
                resp[i * 3] = 0x00;         /* type: data zone */
                resp[i * 3 + 1] = 0x00;     /* read AC: FREE */
                resp[i * 3 + 2] = 0x00;     /* update AC: FREE */
            }
            *resp_len = STSAFE_ZONE_COUNT * 3;
            return STS_OK;
        }
        if (pl[0] == 0x14) {      /* private key table */
            static const uint8_t p256_oid[10] = {0x06,0x08,0x2A,0x86,0x48,
                                                 0xCE,0x3D,0x03,0x01,0x07};
            int o = 0;
            resp[o++] = 6;                  /* slot count */
            for (int i = 0; i < 6; i++) {
                uint8_t slotnum = i == 5 ? 0xFF : (uint8_t)i;
                resp[o++] = slotnum;
                resp[o++] = s->slots[i].valid ? 1 : 0;
                /* mode byte1: ephemeral bit0 | change_right bit7 */
                resp[o++] = (uint8_t)((i == 5 ? 1 : 0) | (i != 0 ? 0x80 : 0));
                /* mode byte2: establish bit7 | ext-sig bit5 |
                 * int-ext-sig bit3 | genkey AC bits2:1 (model) */
                resp[o++] = (uint8_t)((i != 0 ? 0x80 : 0) | 0x20 |
                                      ((i >= 1 && i <= 4) ? 0x08 : 0) |
                                      (i == 0 ? 0 : (i == 5 ? 0x04 : 0x02)));
                if (s->slots[i].valid) {
                    resp[o++] = 0; resp[o++] = 10;
                    memcpy(resp + o, p256_oid, 10); o += 10;
                }
            }
            *resp_len = o;
            return STS_OK;
        }
        if (pl[0] == 0x23) {      /* symmetric key table */
            int o = 0;
            resp[o++] = 8;
            for (int i = 0; i < 8; i++) {
                stsafe_sym_t *sy = &s->sym[i];
                resp[o++] = (uint8_t)((sy->valid ? 1 : 0) |
                                      ((sy->lock_ind & 3) << 1));
                resp[o++] = (uint8_t)(sy->klen == 32 ? 1 : 0);
                resp[o++] = (uint8_t)sy->mode;
                resp[o++] = sy->usage[0];
                resp[o++] = sy->usage[1];
                if (sy->valid && sy->mode == 0) {        /* CCM params */
                    resp[o++] = (uint8_t)sy->tag_len;
                    resp[o++] = (uint8_t)(sy->counter_present ? 0x80 : 0);
                    if (sy->counter_present) {
                        resp[o++] = (uint8_t)(sy->counter >> 24);
                        resp[o++] = (uint8_t)(sy->counter >> 16);
                        resp[o++] = (uint8_t)(sy->counter >> 8);
                        resp[o++] = (uint8_t)sy->counter;
                    }
                } else if (sy->valid && sy->mode == 1) { /* CMAC params */
                    resp[o++] = (uint8_t)sy->tag_len;
                }
            }
            *resp_len = o;
            return STS_OK;
        }
        if (pl[0] == 0x4B) {      /* sym provisioning ctrl: [tag][slot] */
            if (plen < 2 || pl[1] > 7) return STS_INCONSISTENT;
            memcpy(resp, s->sym_ctrl[pl[1]], 3);
            *resp_len = 3;
            return STS_OK;
        }
        if (pl[0] == 0x48) {      /* generic public key table: [count] */
            resp[0] = 8;
            *resp_len = 1;
            return STS_OK;
        }
        if (pl[0] == 0x4C) {      /* generic public key slot:
                                   * [tag][slot] -> [presence][flags BE16]
                                   * [curve_id len+OID if present] */
            static const uint8_t p256_oid[10] =
                {0x06,0x08,0x2A,0x86,0x48,0xCE,0x3D,0x03,0x01,0x07};
            if (plen < 2 || pl[1] > 7) return STS_INCONSISTENT;
            resp[0] = s->pub_slots[pl[1]].valid ? 1 : 0;
            resp[1] = 0; resp[2] = 0;
            if (s->pub_slots[pl[1]].valid) {
                resp[3] = 0; resp[4] = 10;
                memcpy(resp + 5, p256_oid, 10);
                *resp_len = 15;
            } else {
                resp[3] = 0; resp[4] = 0;
                *resp_len = 5;
            }
            return STS_OK;
        }
        if (pl[0] == 0x4D) {      /* generic public key config flags */
            resp[0] = 0; resp[1] = 0;
            *resp_len = 2;
            return STS_OK;
        }
        if (stsafe_tag_generic(pl[0])) {
            /* defined subject tag, generic blob store (model) */
            int bl = 0;
            const uint8_t *b = stsafe_blob_get(s, pl[0], &bl);
            if (!b) return STS_ENTRY_NOT_FOUND;
            memcpy(resp, b, (size_t)bl);
            *resp_len = bl;
            return STS_OK;
        }
        return STS_ENTRY_NOT_FOUND;
    }
    case 0x11: { /* GENERATE_KEY: [tag][slot][usage BE16][filler2][curve]
                  * or local-envelope key generation [0x07][slot][len sel] */
        if (plen >= 3 && pl[0] == 0x07) {
            uint8_t slot = pl[1];
            if (slot > 7) return STS_INCONSISTENT;
            stsafe_sym_t *sy = &s->sym[slot];
            sy->klen = pl[2] ? 32 : 16;
            for (int i = 0; i < sy->klen; i += 4) {
                uint32_t v = rng_next(&s->rng);
                memcpy(sy->key + i, &v, 4);
            }
            sy->mode = 2;       /* ECB-class symmetric slot */
            sy->tag_len = 16;
            sy->counter_present = 0;
            sy->counter = 0;
            sy->valid = 1;
            return STS_OK;
        }
        if (plen < 6) return STS_INCONSISTENT;
        uint8_t slot = pl[1];
        stsafe_slot_t *sl = stsafe_slot(s, slot);
        if (!sl) return STS_INCONSISTENT;
        if (slot == 0x00 || (sl->valid && slot != 0xFF))
            return STS_AC_NOT_SATISFIED;   /* SPL05 slot rights */
        {
            se256_t priv;
            se256_rand_scalar(&s->rng, &priv);
            se256_to_be(&priv, sl->priv);
            se256_make_pubkey(&priv, sl->pub);
            sl->valid = 1;
        }
        resp[0] = 0x04;
        resp[1] = 0; resp[2] = 32;
        memcpy(resp + 3, sl->pub, 32);
        resp[35] = 0; resp[36] = 32;
        memcpy(resp + 37, sl->pub + 32, 32);
        *resp_len = 69;
        return STS_OK;
    }
    case 0x16: { /* GENERATE_SIGNATURE: [slot][msglen BE16][msg] */
        if (plen < 3) return STS_INCONSISTENT;
        uint8_t slot = pl[0];
        stsafe_slot_t *sl = stsafe_slot(s, slot);
        uint32_t mlen = rd_be16(pl + 1);
        if (!sl || !sl->valid || slot == 0xFF)
            return sl && slot == 0xFF ? STS_AC_NOT_SATISFIED : STS_KEY_NOT_FOUND;
        if (plen < 3 + (int)mlen) return STS_INCONSISTENT;
        {
            uint8_t digest[32];
            if (mlen == 32) memcpy(digest, pl + 3, 32);
            else secureboot_sha256(pl + 3, mlen, digest);
            se256_t priv;
            uint8_t sig[64];
            se256_from_be(&priv, sl->priv);
            if (!se256_ecdsa_sign(&priv, digest, &s->rng, sig))
                return STS_INVALID_PRIV;
            resp[0] = 0; resp[1] = 32;
            memcpy(resp + 2, sig, 32);
            resp[34] = 0; resp[35] = 32;
            memcpy(resp + 36, sig + 32, 32);
            *resp_len = 68;
            {
                int sidx = slot == 0xFF ? 5 : slot;
                memcpy(s->last_sig[sidx], sig, 64);
                s->last_sig_valid[sidx] = 1;
            }
            return STS_OK;
        }
    }
    case 0x17: { /* VERIFY_SIGNATURE:
                  * [subject][curve_len][curve][repr][Xlen][X][Ylen][Y]
                  * [Rlen][R][Slen][S][msglen][msg] -> [validity] */
        int off = 0;
        if (plen < 2) return STS_INCONSISTENT;
        off = 1;                              /* subject */
        if (plen - off < 2) return STS_INCONSISTENT;
        off += 2 + rd_be16(pl + off);         /* curve id */
        if (plen - off < 1 + 2) return STS_INCONSISTENT;
        off += 1;                             /* representation id */
        uint8_t pub[64], sig[64];
        for (int half = 0; half < 2; half++) {
            if (plen - off < 2) return STS_INCONSISTENT;
            uint32_t ln = rd_be16(pl + off); off += 2;
            if (ln != 32 || plen - off < 32) return STS_INCONSISTENT;
            memcpy(pub + half * 32, pl + off, 32); off += 32;
        }
        for (int half = 0; half < 2; half++) {
            if (plen - off < 2) return STS_INCONSISTENT;
            uint32_t ln = rd_be16(pl + off); off += 2;
            if (ln != 32 || plen - off < 32) return STS_INCONSISTENT;
            memcpy(sig + half * 32, pl + off, 32); off += 32;
        }
        if (plen - off < 2) return STS_INCONSISTENT;
        {
            uint32_t mlen = rd_be16(pl + off); off += 2;
            if (plen - off < (int)mlen) return STS_INCONSISTENT;
            uint8_t digest[32];
            if (mlen == 32) memcpy(digest, pl + off, 32);
            else secureboot_sha256(pl + off, mlen, digest);
            int ok = se256_ecdsa_verify(pub, digest, sig);
            resp[0] = ok ? 1 : 0;
            *resp_len = 1;
            return STS_OK;
        }
    }
    case 0x18: { /* ESTABLISH_KEY: [slot][repr][Xlen][X][Ylen][Y] */
        if (plen < 4) return STS_INCONSISTENT;
        uint8_t slot = pl[0];
        stsafe_slot_t *sl = stsafe_slot(s, slot);
        if (!sl || !sl->valid)
            return STS_KEY_NOT_FOUND;
        if (slot == 0x00) return STS_AC_NOT_SATISFIED;
        {
            int off = 1 + 1;                  /* slot + repr id */
            uint8_t peer[64];
            for (int half = 0; half < 2; half++) {
                if (plen - off < 2) return STS_INCONSISTENT;
                uint32_t ln = rd_be16(pl + off); off += 2;
                if (ln != 32 || plen - off < 32) return STS_INCONSISTENT;
                memcpy(peer + half * 32, pl + off, 32); off += 32;
            }
            se256_t priv;
            uint8_t secret[32];
            se256_from_be(&priv, sl->priv);
            if (!se256_ecdh(&priv, peer, secret)) return STS_INVALID_PUB;
            resp[0] = 0; resp[1] = 32;
            memcpy(resp + 2, secret, 32);
            *resp_len = 34;
            return STS_OK;
        }
    }
    case 0x03:  /* START_SESSION: implicit in this model */
    case 0x0D:  /* HIBERNATE */
    case 0x19:  /* STANDBY */
        return STS_OK;
    case 0x04:  /* DECREMENT counter zone */
    case 0x07: { /* INCREMENT counter zone:
                  * [option][zone][off BE16][amt BE32][data...]
                  * -> [new counter BE32] */
        if (plen < 8) return STS_INCONSISTENT;
        uint8_t zone = pl[1];
        uint32_t off = rd_be16(pl + 2);
        uint32_t amt = ((uint32_t)pl[4] << 24) | ((uint32_t)pl[5] << 16) |
                       ((uint32_t)pl[6] << 8) | pl[7];
        if (zone >= STSAFE_ZONE_COUNT || off + 4 > STSAFE_ZONE_SIZE)
            return STS_INCONSISTENT;
        uint8_t *cp = s->zones[zone] + off;
        uint32_t val = ((uint32_t)cp[0] << 24) | ((uint32_t)cp[1] << 16) |
                       ((uint32_t)cp[2] << 8) | cp[3];
        if (cmd == 0x04) {
            if (val < amt) return STS_COUNTER_LIMIT;
            val -= amt;
        } else {
            if (val + amt < val) return STS_COUNTER_LIMIT;
            val += amt;
        }
        cp[0] = (uint8_t)(val >> 24); cp[1] = (uint8_t)(val >> 16);
        cp[2] = (uint8_t)(val >> 8);  cp[3] = (uint8_t)val;
        if (plen > 8) {
            uint32_t room = STSAFE_ZONE_SIZE - (off + 4);
            uint32_t dn = (uint32_t)(plen - 8);
            if (dn > room) dn = room;
            memcpy(s->zones[zone] + off + 4, pl + 8, dn);
        }
        resp[0] = (uint8_t)(val >> 24); resp[1] = (uint8_t)(val >> 16);
        resp[2] = (uint8_t)(val >> 8);  resp[3] = (uint8_t)val;
        *resp_len = 4;
        return STS_OK;
    }
    case 0x09: { /* GENERATE_MAC: [dist][slot][maclen][msg]
                  * Distinguisher 0x03 (STSELib stsafea_mac.c
                  * stsafea_cmac_hmac_compute); the slot mode selects
                  * CMAC (mode 1) vs HMAC-SHA256 (mode 5). */
        if (plen < 3) return STS_INCONSISTENT;
        uint8_t dist = pl[0], slot = pl[1], maclen = pl[2];
        stsafe_sym_t *sy = slot <= 7 ? &s->sym[slot] : NULL;
        if (!sy || !sy->valid) return STS_KEY_NOT_FOUND;
        if (dist != 0x03) return STS_INCONSISTENT;
        if (sy->mode == 1) {          /* CMAC */
            uint8_t full[16];
            if (maclen < 1 || maclen > 16) return STS_WRONG_KEY_TYPE;
            aes_cmac(sy->key, sy->klen, pl + 3, plen - 3, full);
            memcpy(resp, full, maclen);
            *resp_len = maclen;
            return STS_OK;
        }
        if (sy->mode == 5) {          /* HMAC-SHA256 */
            uint8_t full[32];
            if (maclen < 1 || maclen > 32) return STS_WRONG_KEY_TYPE;
            se_hmac_sha256(sy->key, sy->klen, pl + 3, plen - 3, full);
            memcpy(resp, full, maclen);
            *resp_len = maclen;
            return STS_OK;
        }
        return STS_WRONG_KEY_TYPE;
    }
    case 0x0A: { /* VERIFY_MAC: [dist][slot][maclen][mac][msg]
                  * Distinguisher 0x02 (STSELib stsafea_mac.c
                  * stsafea_cmac_hmac_verify); slot mode selects
                  * CMAC (mode 1) vs HMAC-SHA256 (mode 5). */
        if (plen < 3) return STS_INCONSISTENT;
        uint8_t dist = pl[0], slot = pl[1], maclen = pl[2];
        stsafe_sym_t *sy = slot <= 7 ? &s->sym[slot] : NULL;
        if (!sy || !sy->valid) return STS_KEY_NOT_FOUND;
        if (plen < 3 + maclen) return STS_INCONSISTENT;
        if (dist != 0x02) return STS_INCONSISTENT;
        if (sy->mode == 1) {          /* CMAC verify */
            uint8_t full[16];
            if (maclen < 1 || maclen > 16) return STS_WRONG_KEY_TYPE;
            aes_cmac(sy->key, sy->klen, pl + 3 + maclen, plen - 3 - maclen, full);
            resp[0] = memcmp(full, pl + 3, maclen) == 0 ? 1 : 0;
            *resp_len = 1;
            return STS_OK;
        }
        if (sy->mode == 5) {          /* HMAC verify */
            uint8_t full[32];
            if (maclen < 1 || maclen > 32) return STS_WRONG_KEY_TYPE;
            se_hmac_sha256(sy->key, sy->klen, pl + 3 + maclen, plen - 3 - maclen, full);
            resp[0] = memcmp(full, pl + 3, maclen) == 0 ? 1 : 0;
            *resp_len = 1;
            return STS_OK;
        }
        return STS_WRONG_KEY_TYPE;
    }
    case 0x0C: { /* DELETE: [tag] */
        if (plen < 1) return STS_INCONSISTENT;
        if (pl[0] == 0x09) {          /* password */
            memset(s->password, 0, 16);
            s->pw_set = 0;
            s->pw_tries = 3;
            return STS_OK;
        }
        return STS_ENTRY_NOT_FOUND;
    }
    case 0x0E: { /* WRAP_LOCAL_ENVELOPE: [slot][payload]
                  * -> RFC 3394 AES Key Wrap under the slot key
                  * (default IV A6A6A6A6A6A6A6A6).  The legacy
                  * STSAFE-A middleware documents local-envelope
                  * payloads as a non-zero multiple of 8 bytes and
                  * at most 480 bytes; the wrapped size is always
                  * plaintext+8 (STSAFEA_WRAP_OVERHEAD_SIZE), which
                  * excludes RFC 5649's variable padding overhead.
                  * The datasheets' separate-looking MAC wording
                  * cannot fit beyond KW's 64-bit integrity value
                  * at this fixed overhead.  No ST-published KW
                  * test vector or explicit IV statement was found;
                  * an alternative-IV form under RFC 3394 section
                  * 2.2.3.2 therefore remains the one residual
                  * interoperability uncertainty.  The 8-byte
                  * legacy lower bound is outside RFC 3394's
                  * n>=2 input rule, so it stays rejected until a
                  * hardware vector establishes silicon's n=1 rule.
                  * The modern STSELib sender accepts some sizes
                  * outside these legacy silicon bounds; sender
                  * laxness does not redefine the chip command. */
        if (plen < 2 || plen - 1 > 480 || ((plen - 1) % 8) != 0)
            return STS_INCONSISTENT;
        stsafe_sym_t *sy = pl[0] <= 7 ? &s->sym[pl[0]] : NULL;
        if (!sy || !sy->valid) return STS_KEY_NOT_FOUND;
        {
            int dlen = plen - 1;
            if (dlen < 16) return STS_INCONSISTENT;
            if (!se_aes_kw_wrap(sy->key, sy->klen, pl + 1, dlen, resp))
                return STS_WRONG_KEY_TYPE;
            *resp_len = dlen + 8;
            return STS_OK;
        }
    }
    case 0x0F: { /* UNWRAP_LOCAL_ENVELOPE: [slot][wrapped]
                  * Inverse RFC 3394 AES-KW above.  Legacy silicon
                  * bounds are multiples of 8 from 16 to 488 bytes;
                  * failure of KW integrity classification uses
                  * STS_INCONSISTENT because ST publishes no
                  * command-specific integrity-failure status. */
        if (plen < 2) return STS_INCONSISTENT;
        stsafe_sym_t *sy = pl[0] <= 7 ? &s->sym[pl[0]] : NULL;
        if (!sy || !sy->valid) return STS_KEY_NOT_FOUND;
        if (plen - 1 < 24 || plen - 1 > 488 || ((plen - 1) % 8) != 0)
            return STS_INCONSISTENT;
        {
            if (!se_aes_kw_unwrap(sy->key, sy->klen, pl + 1, plen - 1, resp))
                return STS_INCONSISTENT;
            *resp_len = (plen - 1) - 8;
            return STS_OK;
        }
    }
    case 0x08: { /* DERIVE_LORA_KEY (MODEL): [slot][16B derivation block]
                  * -> AES-128-ECB encrypt block under the slot key.
                  * The ECB-of-block primitive is exactly the LoRaWAN
                  * 1.0 session-key derivation core (public LoRaWAN
                  * spec: NwkSKey = AES(AppKey, 01||AppNonce||NetID||
                  * DevNonce||0^56...), AppSKey with 0x02), so a host
                  * following the LoRaWAN spec constructs the block
                  * itself. BUT the chip command framing modelled
                  * here ([slot][block]) is NOT documented anywhere
                  * public: searched STSELib full history (command
                  * enum + timings-table name only, in every tag
                  * v1.0.0..v1.1.11, no builder), DS13039 (A110:
                  * "LPWAN security ready: preloading Sigfox/LoRaWAN
                  * credentials" — no DERIVE_LORA framing), UM2646
                  * (no LoRa content), and AN5233 is unrelated
                  * (ST25DV-I2C energy harvesting). Whether silicon
                  * takes the raw block, the nonces, or derives
                  * 1.0/1.1 keys internally is unpublished; this
                  * model must not be assumed interoperable.
                   * Expanded re-check 2026-12-15: pickaxe
                   * 'DERIVE_LORA' hits only STSELib's initial
                   * import across all heads/tags; old
                   * STM32CubeExpansion_STSAFE-A1xx v2.3.5 grep
                   * (2019 community post) found stsafe_a_lora
                   * only in the binary .chm + Doxyfile EXCLUDE;
                   * stsafe-a-sdk/stse-linux/Zephyr/wolfSSL/
                   * mbed examples contain no LoRa builder.
                   * Re-verified 2026-12-16 on STSELib @ed995ad
                   * (enum + timings name only, no builder) and
                   * against the gated-middleware acquisition
                   * record in FEATURES.md: the 2019 Wrapper
                   * tree's stsafe_a_lora.c remains the only
                   * known host builder and is license-gated. */
        if (plen != 17) return STS_INCONSISTENT;
        stsafe_sym_t *sy = pl[0] <= 7 ? &s->sym[pl[0]] : NULL;
        if (!sy || !sy->valid) return STS_KEY_NOT_FOUND;
        if (sy->klen != 16) return STS_WRONG_KEY_TYPE;
        {
            aes_ctx_t ac;
            if (aes_key_setup(&ac, sy->key, 16) < 0) return STS_WRONG_KEY_TYPE;
            aes_ecb_encrypt(&ac, pl + 1, resp);
            *resp_len = 16;
            return STS_OK;
        }
    }
    case 0x0B: { /* UNWRAP_ISSUER_ENVELOPE (MODEL): [repr][Xlen][X]
                  * [Ylen][Y][wrapped] -> ECDH with the ephemeral ECC
                  * slot, SHA256(shared.x) as wrap key, CTR+CMAC8 unwrap
                  * (same envelope shape as WRAP_LOCAL_ENVELOPE).
                  * MODEL FORMAT — NOT SILICON-COMPATIBLE. Search
                  * trail: STSELib full history has only the command
                  * enum (stsafea_commands.h) + timings name, no
                  * builder in any tag. The one public silicon
                  * description, STSAFE-A100 datasheet DS12911 Rev9
                  * SS3.2.1, contradicts this model's shape: the real
                  * envelope is just cryptogram+MAC, MAC/decryption
                  * use *service session keys* derived from the
                  * service base key after QUERY(base-key record) +
                  * START_SESSION (session counter shared with the
                  * sender/HSM) — no ECDH public key in the command,
                  * and no octet-level KDF/MAC/cipher/IV is published
                  * (STSELib has no service-session builder either;
                  * its sessions are host-session only). AN4999/
                  * AN4837 provisioning-appnote searches found no
                  * public envelope format. The ECDH framing here is
                  * retained only as a pinned roundtrip model.
                   * Symmetry check 2026-12-15: the host-session
                   * KDF modelled here (host MAC/cipher keys
                   * direct, counter subject block) is the legacy
                   * pairing session, not a service-session KDF;
                   * grep for service-session/base-key derivation
                   * across STSELib main+dev/1.2.0 finds only
                   * host/volatile-KEK sessions and DERIVE_KEYS.
                   * No searched source (STSELib all heads,
                   * CATIE fork, stsafe-a-sdk, stse-linux,
                   * Zephyr, wolfSSL, TF-M/PSA UM2851 scope)
                   * publishes the service-session KDF/MAC/
                   * cipher/IV, so the silicon path cannot be
                   * implemented without inventing it; ECDH
                   * model kept as the documented fallback.
                   * Re-verified 2026-12-16: STSELib @ed995ad
                   * still has no envelope-session builder; the
                   * old A1xx middleware (third-party mirror,
                   * read-only) exposes only the
                   * STSAFEA_SESSION_ENVELOPE 0x03 session-type
                   * constant, no StartEnvelopeSession/KDF.
                   * Gates/acquisition record: see FEATURES.md
                   * "Acquisition attempt" (2026-12-16). */
        if (plen < 1 + 2 + 32 + 2 + 32 + 16) return STS_INCONSISTENT;
        {
            int o = 1;      /* repr */
            uint8_t peer[64];
            uint32_t xl = rd_be16(pl + o); o += 2;
            if (xl != 32 || plen - o < 32) return STS_INCONSISTENT;
            memcpy(peer, pl + o, 32); o += 32;
            uint32_t yl = rd_be16(pl + o); o += 2;
            if (yl != 32 || plen - o < 32) return STS_INCONSISTENT;
            memcpy(peer + 32, pl + o, 32); o += 32;
            if (!s->slots[5].valid) {
                se256_t priv;
                se256_rand_scalar(&s->rng, &priv);
                se256_to_be(&priv, s->slots[5].priv);
                se256_make_pubkey(&priv, s->slots[5].pub);
                s->slots[5].valid = 1;
            }
            {
                se256_t priv;
                uint8_t shared[32], dkey[32];
                int wl;
                se256_from_be(&priv, s->slots[5].priv);
                if (!se256_ecdh(&priv, peer, shared)) return STS_INVALID_PUB;
                secureboot_sha256(shared, 32, dkey);
                {
                    aes_ctx_t ac;
                    uint8_t ctr0[16] = {0};
                    uint8_t full[16];
                    int clen = (plen - o) - 8;
                    if (clen < 0 || aes_key_setup(&ac, dkey, 16) < 0)
                        return STS_INCONSISTENT;
                    aes_cmac(dkey, 16, pl + o, clen, full);
                    if (memcmp(full, pl + o + clen, 8) != 0)
                        return STS_INCONSISTENT;
                    se_aes_ctr_crypt(&ac, ctr0, pl + o, clen, resp);
                    wl = clen;
                }
                if (wl < 0) return STS_INCONSISTENT;
                *resp_len = wl;
                return STS_OK;
            }
        }
    }
    case 0x15: { /* GET_SIGNATURE: [slot] -> last generated signature */
        if (plen < 1) return STS_INCONSISTENT;
        int sidx = pl[0] == 0xFF ? 5 : pl[0];
        if (sidx > 5 || !s->last_sig_valid[sidx]) return STS_KEY_NOT_FOUND;
        resp[0] = 0; resp[1] = 32;
        memcpy(resp + 2, s->last_sig[sidx], 32);
        resp[34] = 0; resp[35] = 32;
        memcpy(resp + 36, s->last_sig[sidx] + 32, 32);
        *resp_len = 68;
        return STS_OK;
    }
    case 0x1A: { /* VERIFY_PASSWORD: [16B password] -> [status][tries] */
        if (plen != 16) return STS_INCONSISTENT;
        if (s->pw_set && memcmp(pl, s->password, 16) == 0) {
            s->pw_tries = 3;
            resp[0] = 1; resp[1] = 3;
        } else {
            if (s->pw_tries > 0) s->pw_tries--;
            resp[0] = 0; resp[1] = (uint8_t)s->pw_tries;
        }
        *resp_len = 2;
        return STS_OK;
    }
    case 0x1B:  /* ENCRYPT */
    case 0x1C: { /* DECRYPT: [dist=0x02][slot][mode-specific body] */
        int enc = cmd == 0x1B;
        if (plen < 2 || pl[0] != 0x02) return STS_INCONSISTENT;
        stsafe_sym_t *sy = pl[1] <= 7 ? &s->sym[pl[1]] : NULL;
        if (!sy || !sy->valid) return STS_KEY_NOT_FOUND;
        const uint8_t *m = pl + 2;
        int mlen = plen - 2;
        if (sy->mode == 2) {          /* ECB */
            aes_ctx_t ac;
            if (mlen % 16) return STS_INCONSISTENT;
            if (aes_key_setup(&ac, sy->key, sy->klen) < 0) return STS_WRONG_KEY_TYPE;
            for (int o = 0; o + 16 <= mlen; o += 16) {
                if (enc) aes_ecb_encrypt(&ac, m + o, resp + o);
                else aes_ecb_decrypt(&ac, m + o, resp + o);
            }
            *resp_len = mlen;
            return STS_OK;
        }
        if (sy->mode == 0) {          /* CCM one-shot */
            int taglen = sy->tag_len ? sy->tag_len : 16;
            if (mlen < 13 + 2) return STS_INCONSISTENT;
            const uint8_t *nonce = m;
            uint32_t aadlen = rd_be16(m + 13);
            if (mlen < 13 + 2 + (int)aadlen + 2) return STS_INCONSISTENT;
            const uint8_t *aad = m + 15;
            uint32_t msglen = rd_be16(m + 15 + aadlen);
            const uint8_t *data = m + 17 + aadlen;
            if (enc) {
                if (mlen < 17 + (int)aadlen + (int)msglen) return STS_INCONSISTENT;
                se_ccm_ctr(sy->key, sy->klen, nonce, 13, data, (int)msglen, resp);
                uint8_t tag[16];
                if (!se_ccm_crypt(sy->key, sy->klen, nonce, 13, aad, (int)aadlen,
                                  data, (int)msglen, taglen, resp, tag)) return STS_WRONG_KEY_TYPE;
                memcpy(resp + msglen, tag, (size_t)taglen);
                int o = (int)msglen + taglen;
                resp[o++] = sy->counter_present ? 1 : 0;
                if (sy->counter_present) {
                    resp[o++] = (uint8_t)(sy->counter >> 24);
                    resp[o++] = (uint8_t)(sy->counter >> 16);
                    resp[o++] = (uint8_t)(sy->counter >> 8);
                    resp[o++] = (uint8_t)sy->counter;
                    sy->counter++;
                }
                *resp_len = o;
                return STS_OK;
            }
            /* decrypt: msglen field = cipher+tag aggregate */
            if (msglen < (uint32_t)taglen) return STS_INCONSISTENT;
            uint32_t clen = msglen - taglen;
            if (mlen < 17 + (int)aadlen + (int)clen + taglen) return STS_INCONSISTENT;
            se_ccm_ctr(sy->key, sy->klen, nonce, 13, data, (int)clen, resp);
            uint8_t tag[16];
            if (!se_ccm_crypt(sy->key, sy->klen, nonce, 13, aad, (int)aadlen,
                              resp, (int)clen, taglen, resp, tag)) return STS_WRONG_KEY_TYPE;
            memmove(resp + 1, resp, clen);
            resp[0] = memcmp(tag, data + clen, (size_t)taglen) == 0 ? 1 : 0;
            *resp_len = 1 + (int)clen;
            return STS_OK;
        }
        if (sy->mode == 3) {          /* GCM one-shot */
            int taglen = sy->tag_len ? sy->tag_len : 16;
            if (mlen < 2) return STS_INCONSISTENT;
            uint32_t ivlen = rd_be16(m);
            if (mlen < 2 + (int)ivlen + 2) return STS_INCONSISTENT;
            const uint8_t *iv = m + 2;
            uint32_t aadlen = rd_be16(m + 2 + ivlen);
            if (mlen < 2 + (int)ivlen + 2 + (int)aadlen + 2) return STS_INCONSISTENT;
            const uint8_t *aad = m + 4 + ivlen;
            uint32_t msglen = rd_be16(m + 4 + ivlen + aadlen);
            const uint8_t *data = m + 6 + ivlen + aadlen;
            if (enc) {
                if (mlen < 6 + (int)ivlen + (int)aadlen + (int)msglen)
                    return STS_INCONSISTENT;
                uint8_t tag[16];
                if (!se_gcm_crypt(sy->key, sy->klen, iv, (int)ivlen, aad, (int)aadlen,
                                  data, (int)msglen, taglen, resp, tag, 1))
                    return STS_WRONG_KEY_TYPE;
                memcpy(resp + msglen, tag, (size_t)taglen);
                *resp_len = (int)msglen + taglen;
                return STS_OK;
            }
            if (msglen < (uint32_t)taglen) return STS_INCONSISTENT;
            uint32_t clen = msglen - taglen;
            if (mlen < 6 + (int)ivlen + (int)aadlen + (int)clen + taglen)
                return STS_INCONSISTENT;
            uint8_t plain[512];
            uint8_t tag[16];
            if (!se_gcm_crypt(sy->key, sy->klen, iv, (int)ivlen, aad, (int)aadlen,
                              data, (int)clen, taglen, plain, tag, 0))
                return STS_WRONG_KEY_TYPE;
            resp[0] = memcmp(tag, data + clen, (size_t)taglen) == 0 ? 1 : 0;
            memcpy(resp + 1, plain, clen);
            *resp_len = 1 + (int)clen;
            return STS_OK;
        }
        return STS_WRONG_KEY_TYPE;    /* CMAC/HMAC/HKDF slots don't encrypt */
    }
    default:
        return STS_NOT_SUPPORTED;
    }
}

static void stsafe_process(stsafe_state_t *s) {
    uint8_t *tx = s->tx;
    int len = s->tx_len;
    if (len < 3) { stsafe_respond(s, STS_INCONSISTENT, NULL, 0); return; }
    int frame_len = len - 2;
    uint16_t crc_recv = (uint16_t)(((uint16_t)tx[len - 2] << 8) | tx[len - 1]);
    if (stsafe_crc_x25(tx, frame_len) != crc_recv) {
        stsafe_respond(s, STS_COMM_ERR, NULL, 0);
        return;
    }
    uint8_t hdr = tx[0];
    int ext = (hdr & 0x1F) == 0x1F;
    int hlen = ext ? 2 : 1;
    if (frame_len < hlen) { stsafe_respond(s, STS_INCONSISTENT, NULL, 0); return; }
    uint8_t cmd = ext ? tx[1] : (uint8_t)(hdr & 0x1F);
    const uint8_t *payload = tx + hlen;
    int plen = frame_len - hlen;
    int mac_present = (hdr & 0x80) != 0;
    int rmac_req = (hdr & 0x40) != 0;
    uint32_t counter_used = s->cmac_counter;

    /* --- C-MAC verification (counter as-is; bumps on success) --- */
    if (mac_present) {
        if (!s->host_present) { stsafe_respond(s, STS_SESSION_ERR, NULL, 0); return; }
        if (plen < 4) { stsafe_respond(s, STS_INVALID_CMAC, NULL, 0); return; }
        int mlen = plen - 4;
        uint8_t frame[1060];
        int fl = 0;
        frame[fl++] = 0x00;                       /* MAC type: C-MAC */
        memcpy(frame + fl, tx, (size_t)hlen); fl += hlen;
        frame[fl++] = (uint8_t)(mlen >> 8); frame[fl++] = (uint8_t)mlen;
        memcpy(frame + fl, payload, (size_t)mlen); fl += mlen;
        uint8_t expect[4];
        stsafe_session_cmac(s, counter_used, 0x00, frame, fl, expect);
        if (memcmp(expect, payload + mlen, 4) != 0) {
            stsafe_respond(s, STS_INVALID_CMAC, NULL, 0);
            return;
        }
        plen = mlen;
    }

    /* --- access-condition enforcement (perso cmd_ac) --- */
    if (!ext && cmd < 29 && s->cmd_ac[cmd] != 0 && !mac_present) {
        stsafe_respond(s, STS_AC_NOT_SATISFIED, NULL, 0);
        return;
    }

    /* --- command decryption (perso cmd_enc flags) --- */
    uint8_t plain[512];
    const uint8_t *eff_payload = payload;
    int eff_len = plen;
    if (!ext && cmd < 29 && s->cmd_enc[cmd]) {
        if (!s->host_present || plen < 16 || (plen % 16) != 0) {
            stsafe_respond(s, STS_DECRYPT_ERR, NULL, 0);
            return;
        }
        uint8_t iv[16];
        /* Direction markers: host->device IVs use 0x80, device->host
         * use 0xC0 (encryptor and decryptor derive the same IV). */
        stsafe_cbc_iv(s, counter_used, 0x80, iv);
        aes_cbc_decrypt(s->host_cipher_key, s->host_key_len, iv, payload, plen, plain);
        int ul = stsafe_unpad(plain, plen);
        if (ul < 0) { stsafe_respond(s, STS_DECRYPT_ERR, NULL, 0); return; }
        eff_payload = plain;
        eff_len = ul;
    }

    /* --- execute --- */
    uint8_t resp[512];
    int resp_len = 0;
    uint8_t status = stsafe_execute(s, ext, cmd, eff_payload, eff_len,
                                    resp, &resp_len);
    if (mac_present) s->cmac_counter++;

    /* --- response encryption (perso rsp_enc) --- */
    uint8_t wire_resp[512];
    int wire_len = resp_len;
    memcpy(wire_resp, resp, (size_t)resp_len);
    if (!ext && cmd < 29 && s->rsp_enc[cmd] && s->host_present) {
        int pad = 16 - (resp_len % 16);
        uint8_t padded[512];
        memcpy(padded, resp, (size_t)resp_len);
        padded[resp_len] = 0x80;
        memset(padded + resp_len + 1, 0, (size_t)pad - 1);
        uint8_t iv[16];
        stsafe_cbc_iv(s, counter_used, 0xC0, iv);
        aes_cbc_encrypt(s->host_cipher_key, s->host_key_len, iv,
                        padded, resp_len + pad, wire_resp);
        wire_len = resp_len + pad;
    }

    /* --- R-MAC --- */
    uint8_t status_byte = status;
    if (rmac_req) {
        if (!s->host_present) {
            stsafe_respond(s, STS_SESSION_ERR, NULL, 0);
            return;
        }
        status_byte |= 0x40;
        uint8_t frame[1120];
        int fl = 0;
        frame[fl++] = 0x80;                       /* MAC type: R-MAC */
        memcpy(frame + fl, tx, (size_t)hlen); fl += hlen;
        frame[fl++] = (uint8_t)(plen >> 8); frame[fl++] = (uint8_t)plen;
        memcpy(frame + fl, payload, (size_t)plen); fl += plen;
        frame[fl++] = status_byte;
        frame[fl++] = (uint8_t)(wire_len >> 8); frame[fl++] = (uint8_t)wire_len;
        memcpy(frame + fl, wire_resp, (size_t)wire_len); fl += wire_len;
        uint8_t rmac[4];
        stsafe_session_cmac(s, counter_used, 0x40, frame, fl, rmac);
        memcpy(wire_resp + wire_len, rmac, 4);
        wire_len += 4;
    }
    stsafe_respond(s, status_byte, wire_resp, wire_len);
}

static int stsafe_i2c_write(void *ctx, uint8_t data) {
    stsafe_state_t *s = (stsafe_state_t *)ctx;
    if (s->tx_len < (int)sizeof(s->tx)) s->tx[s->tx_len++] = data;
    return 1;
}

static uint8_t stsafe_i2c_read(void *ctx) {
    stsafe_state_t *s = (stsafe_state_t *)ctx;
    if (s->rx_pos < s->rx_len) return s->rx[s->rx_pos++];
    return 0xFF;
}

static void stsafe_i2c_stop(void *ctx) {
    stsafe_state_t *s = (stsafe_state_t *)ctx;
    if (s->tx_len > 0) {
        stsafe_process(s);
        s->tx_len = 0;
    }
}

int sdd_create_stsafe(int i2c_bus, int i2c_addr) {
    stsafe_state_t *s = (stsafe_state_t *)calloc(1, sizeof(*s));
    if (!s) return -1;
    se_rng_seed(&s->rng);
    s->pw_tries = 3;
    s->lifecycle_state = 0x01;  /* BORN */
    s->i2c_params[0] = (uint8_t)((i2c_addr << 1) & 0xFE);
    s->i2c_params[1] = 0x01;
    /* Slot 0 provisioned with a leaf-like P-256 keypair at create. */
    {
        se256_t priv;
        se256_rand_scalar(&s->rng, &priv);
        se256_to_be(&priv, s->slots[0].priv);
        se256_make_pubkey(&priv, s->slots[0].pub);
        s->slots[0].valid = 1;
    }
    sdd_device_t dev;
    memset(&dev, 0, sizeof(dev));
    strncpy(dev.name, "stsafe", sizeof(dev.name) - 1);
    dev.i2c_bus = i2c_bus;
    dev.i2c_addr = i2c_addr;
    dev.i2c_write = stsafe_i2c_write;
    dev.i2c_read = stsafe_i2c_read;
    dev.i2c_stop = stsafe_i2c_stop;
    dev.spi_bus = -1;
    dev.cleanup = atecc_cleanup;
    dev.ctx = s;
    return sdd_register(&dev);
}


/* Minimal SHA-1 (FIPS 180-1) for the TPM SHA-1 PCR bank; SHA-256
 * bank hashing reuses secureboot_sha256. */
static void sha1_block(uint32_t h[5], const uint8_t *p) {
    uint32_t w[80];
    for (int i = 0; i < 16; i++)
        w[i] = ((uint32_t)p[4*i] << 24) | ((uint32_t)p[4*i+1] << 16) |
               ((uint32_t)p[4*i+2] << 8) | p[4*i+3];
    for (int i = 16; i < 80; i++) {
        uint32_t x = w[i-3] ^ w[i-8] ^ w[i-14] ^ w[i-16];
        w[i] = (x << 1) | (x >> 31);
    }
    uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4];
    for (int i = 0; i < 80; i++) {
        uint32_t f, k;
        if (i < 20)      { f = (b & c) | (~b & d);          k = 0x5A827999u; }
        else if (i < 40) { f = b ^ c ^ d;                   k = 0x6ED9EBA1u; }
        else if (i < 60) { f = (b & c) | (b & d) | (c & d); k = 0x8F1BBCDCu; }
        else             { f = b ^ c ^ d;                   k = 0xCA62C1D6u; }
        uint32_t tmp = ((a << 5) | (a >> 27)) + f + e + k + w[i];
        e = d; d = c; c = (b << 30) | (b >> 2); b = a; a = tmp;
    }
    h[0] += a; h[1] += b; h[2] += c; h[3] += d; h[4] += e;
}
static void sha1_oneshot(const uint8_t *data, size_t len, uint8_t out[20]) {
    uint32_t h[5] = {0x67452301u, 0xEFCDAB89u, 0x98BADCFEu, 0x10325476u, 0xC3D2E1F0u};
    size_t total = len;
    while (len >= 64) { sha1_block(h, data); data += 64; len -= 64; }
    uint8_t tail[128];
    memcpy(tail, data, len);
    size_t t = len;
    tail[t++] = 0x80;
    while (t % 64 != 56) tail[t++] = 0;
    uint64_t bits = (uint64_t)total * 8u;
    for (int i = 7; i >= 0; i--) tail[t++] = (uint8_t)(bits >> (8 * i));
    for (size_t off = 0; off < t; off += 64) sha1_block(h, tail + off);
    for (int i = 0; i < 5; i++) {
        out[4*i]   = (uint8_t)(h[i] >> 24);
        out[4*i+1] = (uint8_t)(h[i] >> 16);
        out[4*i+2] = (uint8_t)(h[i] >> 8);
        out[4*i+3] = (uint8_t)h[i];
    }
}
/* Test hook (suite SHA-1 vector check; same pattern as bt_*_test_*). */
int sdd_secelem_test_sha1(const uint8_t *data, int len, uint8_t out[20]) {
    if (!data || len < 0 || !out) return 0;
    sha1_oneshot(data, (size_t)len, out);
    return 1;
}

/* ================================================================== */
/* TPM 2.0 (SPI)                                                       */
/* ================================================================== */

/* SPI transport (TPM2 Library Part 1, SPI clause):
 *   byte0: bit7=request, bits6:4 locality, bit3 read(1)/write(0),
 *          bits2:0 size code. Device replies 0x01 (WAIT), then 0x00.
 *   size code 0..6 -> transfer length code+1;
 *   size code 7    -> one extra size byte b follows (after the ready
 *                     byte); transfer length = b + 9.
 *   then exactly <len> bytes are clocked in the chosen direction.
 * A write transfer carries one complete TPM2 command; the response
 * is fetched with a following read transfer. CS deassert aborts. */
#define TPM_BUF_SIZE 1200

typedef struct {
    int state;          /* 0 req, 1 ready, 2 size-extra, 3 data */
    int is_read;
    int size_code;
    uint32_t remain;
    uint8_t cmd[TPM_BUF_SIZE];
    int cmd_len;
    uint8_t resp[4096];
    int resp_len;
    int resp_pos;
    int started;
    se_rng_t rng;
    uint8_t pcr_sha256[24][32]; /* SHA-256 PCR bank (PCRs 0..23) */
    uint8_t pcr_sha1[24][20];   /* SHA-1 PCR bank */
    uint32_t pcr_counter;       /* pcrUpdateCounter (bumps on extend) */
    /* Loaded objects (ECC P-256 keys + keyedhash material). */
    struct {
        int valid;
        int has_priv;
        int is_primary;
        uint16_t type;          /* TPM_ALG_ECC 0x0023 / KEYEDHASH 0x0008 */
        uint8_t priv[32];       /* BE scalar (ECC) */
        uint8_t pub[64];        /* BE X||Y (ECC) */
        uint8_t seed_value[32]; /* sensitive.seedValue (protection seed) */
        uint16_t sym_alg;       /* symmetric detail from template */
        int sym_keybits;
        uint8_t keymat[32];     /* keyedhash unique bytes */
        int keymat_len;
        uint8_t pub_area[512];  /* marshalled TPMT_PUBLIC */
        int pub_area_len;
        uint8_t name[34];       /* alg||H(publicArea) */
    } objs[8];
    uint8_t proof[32];          /* hierarchy proof secret */
    uint8_t sp_seed[32];        /* storage primary seed (KDFa of proof) */
    uint8_t ep_seed[32];        /* endorsement primary seed */
} tpm_state_t;

static void tpm_put16(uint8_t *b, int *pos, uint16_t v) {
    b[(*pos)++] = (uint8_t)(v >> 8);
    b[(*pos)++] = (uint8_t)(v & 0xFF);
}
static void tpm_put32(uint8_t *b, int *pos, uint32_t v) {
    b[(*pos)++] = (uint8_t)(v >> 24);
    b[(*pos)++] = (uint8_t)((v >> 16) & 0xFF);
    b[(*pos)++] = (uint8_t)((v >> 8) & 0xFF);
    b[(*pos)++] = (uint8_t)(v & 0xFF);
}
static uint32_t tpm_get32(const uint8_t *b) {
    return ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) |
           ((uint32_t)b[2] << 8) | b[3];
}
static uint16_t tpm_get16(const uint8_t *b) {
    return (uint16_t)(((uint16_t)b[0] << 8) | b[1]);
}

#define TPM_RC_MODEL_FAILURE 0x00000191u

/* ---- TPM object model (ECC P-256 + keyedhash) ----
 * Seed hierarchy and object protection follow the TPM 2.0 Library
 * Part 1 formats (verified against the Microsoft reference
 * implementation): hierarchy seeds are KDFa-derived from the device
 * proof; primary keypairs are derived from a KDFa stream seeded by
 * the hierarchy seed (vendor DRBG choice, as in real TPMs; verified
 * against ms-tpm-20-ref command/Hierarchy/CreatePrimary.c, which
 * instantiates a seeded DRBG with PRIMARY_OBJECT_CREATION =
 * "Primary Object Creation" (support/Global.c), the object name and
 * sensitive data — the same contexts used by the KDFa call in
 * TPM2_CreatePrimary below);
 * private blobs use the real outer wrap: TPM2B integrity HMAC ||
 * TPM2B IV || AES-CFB128-encrypted marshalled TPMT_SENSITIVE, with
 * KDFa "STORAGE"/"INTEGRITY" keys from the parent seedValue.
 * Duplicate blobs add the inner integrity+encryption wrap. */
typedef struct {
    uint16_t type, name_alg;
    uint32_t attrs;
    uint16_t sym_alg;       /* ECC symmetric detail algorithm */
    int sym_keybits;
    uint16_t curve;
    int has_pub;
    uint8_t pub[64];
    uint8_t keymat[32];
    int keymat_len;
    int x_off;          /* offset of unique.x size field in area, -1 n/a */
} tpm_pubinfo_t;

static int tpm_parse_public(const uint8_t *area, int len, tpm_pubinfo_t *out) {
    int o = 0;
    memset(out, 0, sizeof(*out));
    out->x_off = -1;
    if (len < 2 + 2 + 4 + 2) return -1;
    out->type = (uint16_t)(((uint16_t)area[o] << 8) | area[o + 1]); o += 2;
    out->name_alg = (uint16_t)(((uint16_t)area[o] << 8) | area[o + 1]); o += 2;
    out->attrs = ((uint32_t)area[o] << 24) | ((uint32_t)area[o + 1] << 16) |
                 ((uint32_t)area[o + 2] << 8) | area[o + 3]; o += 4;
    if (len - o < 2) return -1;
    int apsz = ((int)area[o] << 8) | area[o + 1]; o += 2 + apsz;
    if (o > len) return -1;
    if (out->type == 0x0023) {                    /* ECC */
        uint16_t sym;
        if (len - o < 2) return -1;
        sym = (uint16_t)(((uint16_t)area[o] << 8) | area[o + 1]); o += 2;
        out->sym_alg = sym;
        if (sym != 0x0010) {                      /* not NULL: keyBits+mode */
            if (len - o < 4) return -1;
            out->sym_keybits = ((int)area[o] << 8) | area[o + 1];
            o += 4;
        }
        if (len - o < 2) return -1;
        {
            uint16_t scheme = (uint16_t)(((uint16_t)area[o] << 8) | area[o + 1]); o += 2;
            if (scheme == 0x0014 || scheme == 0x0016 || scheme == 0x0018 ||
                scheme == 0x001A || scheme == 0x001C) {
                if (len - o < 2) return -1;
                o += 2;                           /* hashAlg */
            }
        }
        if (len - o < 4) return -1;
        out->curve = (uint16_t)(((uint16_t)area[o] << 8) | area[o + 1]); o += 2;
        o += 2;                                   /* kdf */
        if (out->curve != 0x0003) return -1;      /* NIST_P256 only */
        out->x_off = o;
        if (len - o < 2) return -1;
        int xs = ((int)area[o] << 8) | area[o + 1]; o += 2;
        if (xs == 32 && len - o >= 34) {
            memcpy(out->pub, area + o, 32); o += 32;
            int ys = ((int)area[o] << 8) | area[o + 1]; o += 2;
            if (ys == 32 && len - o >= 32) {
                memcpy(out->pub + 32, area + o, 32);
                out->has_pub = 1;
            }
        }
        return 0;
    }
    if (out->type == 0x0008) {                    /* KEYEDHASH */
        uint16_t scheme;
        if (len - o < 4) return -1;
        scheme = (uint16_t)(((uint16_t)area[o] << 8) | area[o + 1]); o += 2;
        if (scheme != 0x0010) o += 2;             /* hashAlg */
        if (len - o < 2) return -1;
        int ks = ((int)area[o] << 8) | area[o + 1]; o += 2;
        if (ks > 32 || len - o < ks) return -1;
        memcpy(out->keymat, area + o, (size_t)ks);
        out->keymat_len = ks;
        out->has_pub = ks > 0;
        return 0;
    }
    return -1;
}

/* Rebuild a TPMT_PUBLIC with the ECC unique point replaced by pub[64]. */
static int tpm_build_area(const uint8_t *area, int area_len,
                          const tpm_pubinfo_t *pi, const uint8_t pub[64],
                          uint8_t *out, int *out_len) {
    if (pi->x_off < 0) return -1;
    int o = pi->x_off;
    memcpy(out, area, (size_t)o);
    out[o++] = 0; out[o++] = 32;
    memcpy(out + o, pub, 32); o += 32;
    out[o++] = 0; out[o++] = 32;
    memcpy(out + o, pub + 32, 32); o += 32;
    *out_len = o;
    return 0;
}

static int tpm_obj_slot(uint32_t handle) {
    if (handle < 0x80000000u || handle >= 0x80000000u + 8) return -1;
    return (int)(handle - 0x80000000u);
}
static int tpm_obj_alloc(tpm_state_t *t) {
    for (int i = 0; i < 8; i++)
        if (!t->objs[i].valid) return i;
    return -1;
}
static void tpm_obj_set_name(tpm_state_t *t, int slot) {
    uint8_t digest[32];
    secureboot_sha256(t->objs[slot].pub_area, (size_t)t->objs[slot].pub_area_len, digest);
    t->objs[slot].name[0] = 0x00;
    t->objs[slot].name[1] = 0x0B;                 /* TPM_ALG_SHA256 */
    memcpy(t->objs[slot].name + 2, digest, 32);
}
static void tpm_put_tpm2b(uint8_t *b, int *pos, const uint8_t *data, int len) {
    tpm_put16(b, pos, (uint16_t)len);
    if (len > 0) memcpy(b + *pos, data, (size_t)len);
    *pos += len;
}
/* Scalar from a SHA-256 digest mapped into [1, n). */
static void tpm_scalar_from_digest(const uint8_t digest[32], se256_t *out) {
    se256_modn_from_be32(digest, out);
    if (se256_is_zero(out)) out->v[0] = 1;
}

/* KDFa (SP 800-108 counter mode, HMAC-SHA256) per CryptKDFa:
 * block_i = HMAC(key, BE32(i) || label || 0x00 || ctxU || ctxV ||
 * BE32(bits)). Label is a C string (no trailing NUL in input). */
static void se_kdfa(const uint8_t *key, int klen, const char *label,
                    const uint8_t *ctxU, int ulen,
                    const uint8_t *ctxV, int vlen,
                    int bits, uint8_t *out) {
    int need = (bits + 7) / 8;
    int lab_len = (int)strlen(label);
    uint32_t counter = 0;
    while (need > 0) {
        uint8_t msg[1200];
        int n = 0;
        counter++;
        msg[n++] = (uint8_t)(counter >> 24); msg[n++] = (uint8_t)(counter >> 16);
        msg[n++] = (uint8_t)(counter >> 8);  msg[n++] = (uint8_t)counter;
        memcpy(msg + n, label, (size_t)lab_len); n += lab_len;
        msg[n++] = 0x00;
        if (ctxU && ulen > 0) { memcpy(msg + n, ctxU, (size_t)ulen); n += ulen; }
        if (ctxV && vlen > 0) { memcpy(msg + n, ctxV, (size_t)vlen); n += vlen; }
        msg[n++] = (uint8_t)(bits >> 24); msg[n++] = (uint8_t)(bits >> 16);
        msg[n++] = (uint8_t)(bits >> 8);  msg[n++] = (uint8_t)bits;
        uint8_t block[32];
        se_hmac_sha256(key, klen, msg, n, block);
        int take = need < 32 ? need : 32;
        memcpy(out, block, (size_t)take);
        out += take;
        need -= take;
    }
}

/* KDFe (SP 800-56C via CryptKDFe): Hash(BE32(i) || Z || label ||
 * partyU || partyV), label includes its terminating NUL byte. */
static void se_kdfe(const uint8_t *Z, int zlen, const char *label,
                    const uint8_t *u, int ulen, const uint8_t *v, int vlen,
                    int bits, uint8_t *out) {
    int need = (bits + 7) / 8;
    int lab_len = (int)strlen(label) + 1;    /* include NUL */
    uint32_t counter = 0;
    while (need > 0) {
        uint8_t msg[1200];
        int n = 0;
        counter++;
        msg[n++] = (uint8_t)(counter >> 24); msg[n++] = (uint8_t)(counter >> 16);
        msg[n++] = (uint8_t)(counter >> 8);  msg[n++] = (uint8_t)counter;
        memcpy(msg + n, Z, (size_t)zlen); n += zlen;
        memcpy(msg + n, label, (size_t)lab_len); n += lab_len;
        if (u && ulen > 0) { memcpy(msg + n, u, (size_t)ulen); n += ulen; }
        if (v && vlen > 0) { memcpy(msg + n, v, (size_t)vlen); n += vlen; }
        uint8_t block[32];
        secureboot_sha256(msg, (size_t)n, block);
        int take = need < 32 ? need : 32;
        memcpy(out, block, (size_t)take);
        out += take;
        need -= take;
    }
}

/* AES-CFB128 (segment size 128): encrypt/decrypt share the path. */
static void se_cfb128(const uint8_t *key, int klen, const uint8_t iv[16],
                      const uint8_t *in, int len, uint8_t *out, int decrypt) {
    aes_ctx_t c;
    if (aes_key_setup(&c, key, klen) < 0) return;
    uint8_t prev[16], stream[16];
    memcpy(prev, iv, 16);
    for (int off = 0; off < len; off += 16) {
        int m = len - off < 16 ? len - off : 16;
        uint8_t in_blk[16];
        memcpy(in_blk, in + off, (size_t)m);
        aes_ecb_encrypt(&c, prev, stream);
        for (int i = 0; i < m; i++) out[off + i] = in_blk[i] ^ stream[i];
        /* next block's IV is the ciphertext block: the saved input
         * block when decrypting (survives in-place buffers), the
         * produced output block when encrypting */
        if (decrypt) memcpy(prev, in_blk, (size_t)m);
        else memcpy(prev, out + off, (size_t)m);
        if (m < 16) memset(prev + m, 0, (size_t)(16 - m));
    }
}

/* Marshal TPMT_SENSITIVE as TPM2B_SENSITIVE (size-prefixed):
 * [size][type][auth TPM2B padded to 32][seed TPM2B][priv TPM2B]. */
static int tpm_marshal_sensitive(const uint8_t *auth, int auth_len,
                                 const uint8_t seed_value[32],
                                 const uint8_t priv[32], uint8_t *out) {
    int o = 2;   /* size field filled at the end */
    out[o++] = 0x00; out[o++] = 0x23;                    /* ECC type */
    out[o++] = 0x00; out[o++] = 32;                      /* auth size (padded) */
    memset(out + o, 0, 32);
    if (auth_len > 32) auth_len = 32;
    if (auth_len > 0) memcpy(out + o, auth, (size_t)auth_len);
    o += 32;
    out[o++] = 0x00; out[o++] = 32;                      /* seedValue */
    memcpy(out + o, seed_value, 32); o += 32;
    out[o++] = 0x00; out[o++] = 32;                      /* sensitive priv */
    memcpy(out + o, priv, 32); o += 32;
    out[0] = (uint8_t)((o - 2) >> 8);
    out[1] = (uint8_t)(o - 2);
    return o;
}

/* Outer wrap (ProduceOuterWrap): blob = integrity TPM2B || IV TPM2B ||
 * CFB(marshalled sensitive). seed = parent seedValue (or duplication
 * seed); symAlg/keyBits from the protector template (NULL = plain). */
static int tpm_outer_wrap(const uint8_t *seed, int seed_len,
                          uint16_t sym_alg, int sym_keybits,
                          const uint8_t name[34],
                          const uint8_t *sensitive, int slen,
                          uint8_t *blob, int *blob_len, se_rng_t *rng,
                          const uint8_t *iv_in, int use_iv) {
    uint8_t iv[16];
    uint8_t enc_key[32];
    int use_enc = sym_alg == 0x0006 && sym_keybits > 0;
    int iv_off = use_iv ? 2 + 16 : 0;
    memset(iv, 0, 16);
    if (iv_in) memcpy(iv, iv_in, 16);
    else if (use_iv) {
        for (int i = 0; i < 16; i += 4) {
            uint32_t v = rng_next(rng);
            memcpy(iv + i, &v, 4);
        }
    }
    if (use_enc) {
        int kb = sym_keybits / 8;
        se_kdfa(seed, seed_len, "STORAGE", name, 34, NULL, 0, sym_keybits, enc_key);
        se_cfb128(enc_key, kb, iv, sensitive, slen, blob + 2 + 32 + iv_off, 0);
    } else {
        memcpy(blob + 2 + 32 + iv_off, sensitive, (size_t)slen);
    }
    if (use_iv) {
        blob[2 + 32] = 0; blob[2 + 32 + 1] = 16;
        memcpy(blob + 2 + 32 + 2, iv, 16);
    }
    {
        uint8_t hkey[32], mac[32];
        uint8_t *msg = blob + 2 + 32;      /* [IV TPM2B] || cipher */
        int mlen = iv_off + slen;
        se_kdfa(seed, seed_len, "INTEGRITY", NULL, 0, NULL, 0, 256, hkey);
        uint8_t macbuf[1200];
        memcpy(macbuf, msg, (size_t)mlen);
        memcpy(macbuf + mlen, name, 34);
        se_hmac_sha256(hkey, 32, macbuf, mlen + 34, mac);
        blob[0] = 0; blob[1] = 32;
        memcpy(blob + 2, mac, 32);
    }
    *blob_len = 2 + 32 + iv_off + slen;
    return 0;
}

/* Inverse of tpm_outer_wrap. sensitive_out gets the marshalled
 * TPM2B_SENSITIVE bytes. Returns 0 on success. */
static int tpm_outer_unwrap(const uint8_t *seed, int seed_len,
                            uint16_t sym_alg, int sym_keybits,
                            const uint8_t name[34],
                            const uint8_t *blob, int blob_len,
                            uint8_t *sensitive_out, int *sensitive_len,
                            int use_iv) {
    uint8_t iv[16], hkey[32], mac[32];
    int o = 0;
    memset(iv, 0, 16);
    if (blob_len < 2 + 32 + (use_iv ? 2 + 16 : 0)) return -1;
    int isz = ((int)blob[o] << 8) | blob[o + 1]; o += 2;
    if (isz != 32) return -1;
    memcpy(mac, blob + o, 32); o += 32;
    if (use_iv) {
        int ivsz = ((int)blob[o] << 8) | blob[o + 1]; o += 2;
        if (ivsz != 16 || o + 16 > blob_len) return -1;
        memcpy(iv, blob + o, 16);
        o += 16;
    }
    int clen = blob_len - o;
    {
        uint8_t macbuf[1200];
        int mlen = (use_iv ? 2 + 16 : 0) + clen;
        se_kdfa(seed, seed_len, "INTEGRITY", NULL, 0, NULL, 0, 256, hkey);
        memcpy(macbuf, blob + 34, (size_t)mlen);
        memcpy(macbuf + mlen, name, 34);
        uint8_t expect[32];
        se_hmac_sha256(hkey, 32, macbuf, mlen + 34, expect);
        if (memcmp(expect, mac, 32) != 0) return -1;
    }
    if (sym_alg == 0x0006 && sym_keybits > 0) {
        uint8_t enc_key[32];
        se_kdfa(seed, seed_len, "STORAGE", name, 34, NULL, 0, sym_keybits, enc_key);
        se_cfb128(enc_key, sym_keybits / 8, iv, blob + o, clen,
                  sensitive_out, 1);
    } else {
        memcpy(sensitive_out, blob + o, (size_t)clen);
    }
    *sensitive_len = clen;
    return 0;
}

/* Parse TPM2B_SENSITIVE (size-prefixed TPMT_SENSITIVE, ECC). */
static int tpm_unmarshal_sensitive(const uint8_t *sens, int len,
                                   uint8_t *auth, int *auth_len,
                                   uint8_t seed_value[32],
                                   uint8_t priv[32]) {
    int o = 0;
    if (len < 2) return -1;
    int total = ((int)sens[o] << 8) | sens[o + 1]; o += 2;
    if (total + 2 != len) return -1;
    if (len - o < 2) return -1;
    uint16_t type = (uint16_t)(((uint16_t)sens[o] << 8) | sens[o + 1]); o += 2;
    if (type != 0x0023 || len - o < 2) return -1;
    int alen = ((int)sens[o] << 8) | sens[o + 1]; o += 2;
    if (len - o < alen) return -1;
    if (auth) memcpy(auth, sens + o, (size_t)alen);
    *auth_len = alen;
    o += alen;
    if (len - o < 2) return -1;
    int slen = ((int)sens[o] << 8) | sens[o + 1]; o += 2;
    if (slen != 32 || len - o < slen) return -1;
    memcpy(seed_value, sens + o, 32); o += slen;
    if (len - o < 2) return -1;
    int plen = ((int)sens[o] << 8) | sens[o + 1]; o += 2;
    if (plen != 32 || len - o < plen) return -1;
    memcpy(priv, sens + o, 32);
    return 0;
}

static void tpm_process(tpm_state_t *t) {
    int pos = 0;
    tpm_put16(t->resp, &pos, 0x8001);       /* TPM_ST_NO_SESSIONS */
    tpm_put32(t->resp, &pos, 10);           /* patched below */
    tpm_put32(t->resp, &pos, 0);            /* rc, patched below */
    uint32_t rc = TPM_RC_MODEL_FAILURE;
    int body = pos;

    if (t->cmd_len >= 10) {
        uint32_t cc = tpm_get32(t->cmd + 6);
        const uint8_t *par = t->cmd + 10;
        int parlen = t->cmd_len - 10;
        switch (cc) {
        case 0x00000144u: /* TPM2_Startup */
            t->started = 1;
            rc = 0;
            break;
        case 0x00000145u: /* TPM2_Shutdown */
            t->started = 0;
            rc = 0;
            break;
        case 0x00000143u: /* TPM2_SelfTest */
            rc = 0;
            break;
        case 0x0000017Bu: { /* TPM2_GetRandom */
            uint16_t want = parlen >= 2 ? tpm_get16(par) : 0;
            if (want > 512) want = 512;
            tpm_put16(t->resp, &pos, want);
            for (int i = 0; i < want; i++)
                t->resp[pos++] = (uint8_t)(rng_next(&t->rng) & 0xFF);
            rc = 0;
            break;
        }
        case 0x0000017Eu: { /* TPM2_PCR_Read: TPML_PCR_SELECTION in
                             * (up to 4 banks), response echoes the
                             * selections actually read followed by
                             * TPML_DIGEST values, per Part 3. */
            typedef struct { uint16_t alg; uint8_t sz; uint8_t bm[3]; } sel_t;
            sel_t sels[4];
            int nsels = 0, total_dig = 0;
            int off = 0;
            uint32_t count = parlen >= 4 ? tpm_get32(par) : 0;
            off = 4;
            int bad = count > 4;
            for (uint32_t i = 0; i < count && !bad; i++) {
                if (parlen - off < 3) { bad = 1; break; }
                sels[nsels].alg = tpm_get16(par + off);
                sels[nsels].sz = par[off + 2];
                if (sels[nsels].sz < 1 || sels[nsels].sz > 3 ||
                    parlen - off < 3 + sels[nsels].sz) { bad = 1; break; }
                memset(sels[nsels].bm, 0, 3);
                memcpy(sels[nsels].bm, par + off + 3, sels[nsels].sz);
                for (int b = 0; b < 3; b++)
                    for (int bit = 0; bit < 8; bit++)
                        if (sels[nsels].bm[b] & (1u << bit)) total_dig++;
                nsels++;
                off += 3 + sels[nsels - 1].sz;
            }
            if (bad || nsels == 0) { rc = TPM_RC_MODEL_FAILURE; break; }
            {
                int need = 10 + 4 + 4 + 4;
                for (int i = 0; i < nsels; i++) {
                    uint16_t dsz = sels[i].alg == 0x0004 ? 20 : 32;
                    need += 3 + sels[i].sz;
                    for (int b = 0; b < 3; b++)
                        for (int bit = 0; bit < 8; bit++)
                            if (sels[i].bm[b] & (1u << bit)) need += 2 + dsz;
                }
                if (need > (int)sizeof(t->resp)) {
                    rc = TPM_RC_MODEL_FAILURE;
                    break;
                }
            }
            tpm_put32(t->resp, &pos, t->pcr_counter);
            tpm_put32(t->resp, &pos, (uint32_t)nsels);
            for (int i = 0; i < nsels; i++) {
                tpm_put16(t->resp, &pos, sels[i].alg);
                t->resp[pos++] = sels[i].sz;
                memcpy(t->resp + pos, sels[i].bm, sels[i].sz);
                pos += sels[i].sz;
            }
            tpm_put32(t->resp, &pos, (uint32_t)total_dig);
            for (int i = 0; i < nsels; i++) {
                uint16_t dsz = sels[i].alg == 0x0004 ? 20 : 32;
                for (int b = 0; b < 3; b++)
                    for (int bit = 0; bit < 8; bit++) {
                        if (!(sels[i].bm[b] & (1u << bit))) continue;
                        int pcr = b * 8 + bit;
                        tpm_put16(t->resp, &pos, dsz);
                        if (sels[i].alg == 0x0004)
                            memcpy(t->resp + pos, t->pcr_sha1[pcr], dsz);
                        else
                            memcpy(t->resp + pos, t->pcr_sha256[pcr], dsz);
                        pos += dsz;
                    }
            }
            rc = 0;
            break;
        }
        case 0x00000182u: { /* TPM2_PCR_Extend (no-session model form:
                             * par = pcrHandle(BE32) || TPML_DIGEST) */
            if (parlen < 4) { rc = TPM_RC_MODEL_FAILURE; break; }
            {
                uint32_t handle = tpm_get32(par);
                int pcr = (int)(handle & 0xFFu);
                const uint8_t *d = par + 4;
                int dlen = parlen - 4;
                uint32_t ndig = dlen >= 4 ? tpm_get32(d) : 0;
                int off = 4, ok = pcr < 24 && ndig >= 1 && ndig <= 4;
                rc = TPM_RC_MODEL_FAILURE;
                for (uint32_t i = 0; ok && i < ndig; i++) {
                    uint16_t sz;
                    if (dlen - off < 2) { ok = 0; break; }
                    sz = tpm_get16(d + off); off += 2;
                    if (dlen - off < sz) { ok = 0; break; }
                    if (sz == 32) {
                        uint8_t buf[64];
                        memcpy(buf, t->pcr_sha256[pcr], 32);
                        memcpy(buf + 32, d + off, 32);
                        secureboot_sha256(buf, 64, t->pcr_sha256[pcr]);
                    } else if (sz == 20) {
                        uint8_t buf[40];
                        memcpy(buf, t->pcr_sha1[pcr], 20);
                        memcpy(buf + 20, d + off, 20);
                        sha1_oneshot(buf, 40, t->pcr_sha1[pcr]);
                    } else if (sz == 0) {
                        /* empty digest: real TPM treats as no-op
                         * extend with the zero digest; modelled same */
                        uint8_t buf[64];
                        memset(buf, 0, 32);
                        memcpy(buf + 32, t->pcr_sha256[pcr], 32);
                        secureboot_sha256(buf, 64, buf);
                        memcpy(t->pcr_sha256[pcr], buf, 32);
                    } else {
                        ok = 0; break;
                    }
                    off += sz;
                }
                if (ok) { rc = 0; t->pcr_counter++; }
            }
            break;
        }
        case 0x0000017Au: { /* TPM2_GetCapability (subset) */
            uint32_t cap = parlen >= 4 ? tpm_get32(par) : 0;
            uint32_t prop = parlen >= 8 ? tpm_get32(par + 4) : 0;
            t->resp[pos++] = 0;                   /* moreData = NO */
            if (cap == 0x00000001u) {             /* ALGORITHMS */
                static const uint16_t algs[5] = {
                    0x0001, /* RSA  */ 0x0006, /* AES  */
                    0x000B, /* SHA256 */ 0x0010, /* NULL */
                    0x0023  /* ECC  */
                };
                tpm_put32(t->resp, &pos, 5);
                for (int i = 0; i < 5; i++) {
                    tpm_put16(t->resp, &pos, algs[i]);
                    tpm_put16(t->resp, &pos, algs[i]); /* details subset */
                }
            } else if (cap == 0x00000006u) {      /* TPM_CAP_PCRS */
                tpm_put32(t->resp, &pos, 2);      /* TPML_PCR_SELECTION */
                tpm_put16(t->resp, &pos, 0x0004); /* SHA-1 bank */
                t->resp[pos++] = 3;
                t->resp[pos++] = 0xFF; t->resp[pos++] = 0xFF; t->resp[pos++] = 0xFF;
                tpm_put16(t->resp, &pos, 0x000B); /* SHA-256 bank */
                t->resp[pos++] = 3;
                t->resp[pos++] = 0xFF; t->resp[pos++] = 0xFF; t->resp[pos++] = 0xFF;
            } else if (prop == 0x00000105u) {     /* TPM_PT_MANUFACTURER */
                tpm_put32(t->resp, &pos, 1);      /* TPMS_CAPABILITY */
                tpm_put32(t->resp, &pos, 1);      /* TPML_TAGGED_TPM_PROPERTY count */
                tpm_put32(t->resp, &pos, prop);
                tpm_put32(t->resp, &pos, 0x5049434Fu); /* "PICO" */
            } else {
                tpm_put32(t->resp, &pos, 0);      /* empty TPML */
            }
            rc = 0;
            break;
        }
        case 0x00000131u: { /* TPM2_CreatePrimary */
            if (parlen < 4 + 2 + 2) { rc = TPM_RC_MODEL_FAILURE; break; }
            {
                const uint8_t *hseed = NULL;
                static const uint8_t null_seed[32] = {0};
                uint32_t in_handle = tpm_get32(par);
                int o = 4;
                int sens_len, auth_len = 0, data_len = 0;
                const uint8_t *auth = NULL, *sdata = NULL;
                int pub_len;
                tpm_pubinfo_t pi;
                int slot = tpm_obj_alloc(t);
                uint8_t name_tmpl[34], digest[32];
                switch (in_handle) {
                case 0x40000001u: hseed = t->sp_seed; break;   /* OWNER */
                case 0x4000000Bu: hseed = t->ep_seed; break;   /* ENDORSEMENT */
                case 0x4000000Cu: hseed = t->sp_seed; break;   /* PLATFORM (model: SP) */
                case 0x40000007u: hseed = null_seed; break;    /* NULL */
                default: rc = TPM_RC_MODEL_FAILURE; goto cp_done;
                }
                sens_len = tpm_get16(par + o); o += 2;
                if (o + sens_len > parlen || sens_len < 4) { rc = TPM_RC_MODEL_FAILURE; goto cp_done; }
                auth_len = tpm_get16(par + o); o += 2;
                if (o + auth_len + 2 > parlen) { rc = TPM_RC_MODEL_FAILURE; goto cp_done; }
                auth = par + o; o += auth_len;
                data_len = tpm_get16(par + o); o += 2;
                if (o + data_len > parlen) { rc = TPM_RC_MODEL_FAILURE; goto cp_done; }
                sdata = par + o; o += data_len;
                if (o + 2 > parlen) { rc = TPM_RC_MODEL_FAILURE; goto cp_done; }
                pub_len = tpm_get16(par + o); o += 2;
                if (slot < 0 || o + pub_len > parlen ||
                    tpm_parse_public(par + o, pub_len, &pi) < 0 || pi.type != 0x0023) {
                    rc = TPM_RC_MODEL_FAILURE;
                    goto cp_done;
                }
                /* Template name (over supplied area) feeds the model DRBG. */
                name_tmpl[0] = (uint8_t)(pi.name_alg >> 8);
                name_tmpl[1] = (uint8_t)pi.name_alg;
                secureboot_sha256(par + o, (size_t)pub_len, digest);
                memcpy(name_tmpl + 2, digest, 32);
                {
                    uint8_t stream[64];
                    se256_t priv;
                    uint8_t pub[64];
                    int alen = 0;
                    se_kdfa(hseed, 32, "Primary Object Creation",
                            name_tmpl, 34, sdata, data_len, 512, stream);
                    tpm_scalar_from_digest(stream, &priv);
                    se256_to_be(&priv, t->objs[slot].priv);
                    memcpy(t->objs[slot].seed_value, stream + 32, 32);
                    se256_make_pubkey(&priv, pub);
                    memcpy(t->objs[slot].pub, pub, 64);
                    if (tpm_build_area(par + o, pub_len, &pi, pub,
                                       t->objs[slot].pub_area, &alen) < 0) {
                        rc = TPM_RC_MODEL_FAILURE;
                        goto cp_done;
                    }
                    t->objs[slot].pub_area_len = alen;
                    t->objs[slot].valid = 1;
                    t->objs[slot].has_priv = 1;
                    t->objs[slot].is_primary = 1;
                    t->objs[slot].type = pi.type;
                    t->objs[slot].sym_alg = pi.sym_alg;
                    t->objs[slot].sym_keybits = pi.sym_keybits;
                    tpm_obj_set_name(t, slot);
                    tpm_put32(t->resp, &pos, 0x80000000u + (uint32_t)slot);
                    tpm_put_tpm2b(t->resp, &pos, t->objs[slot].pub_area, alen);
                    tpm_put16(t->resp, &pos, 0);
                    tpm_put16(t->resp, &pos, 0x8021);
                    tpm_put16(t->resp, &pos, (uint16_t)in_handle);
                    {
                        uint8_t nd[32];
                        secureboot_sha256(t->objs[slot].pub_area, (size_t)alen, nd);
                        tpm_put_tpm2b(t->resp, &pos, nd, 32);
                    }
                    tpm_put_tpm2b(t->resp, &pos, t->objs[slot].name, 34);
                    rc = 0;
                }
            cp_done:;
            }
            break;
        }
        case 0x00000153u: { /* TPM2_Create: random child sensitive,
                               real outer wrap under the parent */
            if (parlen < 4) { rc = TPM_RC_MODEL_FAILURE; break; }
            {
                int o = 4;
                int parent = tpm_obj_slot(tpm_get32(par));
                int sens_len, auth_len = 0, pub_len;
                const uint8_t *auth = NULL;
                tpm_pubinfo_t pi;
                if (parent < 0 || !t->objs[parent].valid || !t->objs[parent].has_priv) {
                    rc = TPM_RC_MODEL_FAILURE;
                    break;
                }
                sens_len = tpm_get16(par + o); o += 2;
                if (o + sens_len > parlen || sens_len < 2) { rc = TPM_RC_MODEL_FAILURE; break; }
                auth_len = tpm_get16(par + o); o += 2;
                if (o + auth_len > parlen) { rc = TPM_RC_MODEL_FAILURE; break; }
                auth = par + o; o += sens_len - 2;
                if (o + 2 > parlen) { rc = TPM_RC_MODEL_FAILURE; break; }
                pub_len = tpm_get16(par + o); o += 2;
                if (o + pub_len > parlen ||
                    tpm_parse_public(par + o, pub_len, &pi) < 0 || pi.type != 0x0023) {
                    rc = TPM_RC_MODEL_FAILURE;
                    break;
                }
                {
                    se256_t priv;
                    uint8_t privbe[32], seed_value[32], pub[64];
                    uint8_t area[512];
                    int alen = 0;
                    se256_rand_scalar(&t->rng, &priv);
                    se256_to_be(&priv, privbe);
                    for (int i = 0; i < 32; i += 4) {
                        uint32_t v = rng_next(&t->rng);
                        memcpy(seed_value + i, &v, 4);
                    }
                    se256_make_pubkey(&priv, pub);
                    if (tpm_build_area(par + o, pub_len, &pi, pub, area, &alen) < 0) {
                        rc = TPM_RC_MODEL_FAILURE;
                        break;
                    }
                    {
                        uint8_t name[34], nd[32];
                        uint8_t marshalled[128];
                        uint8_t blob[256];
                        int mlen, blen = 0;
                        name[0] = (uint8_t)(pi.name_alg >> 8);
                        name[1] = (uint8_t)pi.name_alg;
                        secureboot_sha256(area, (size_t)alen, nd);
                        memcpy(name + 2, nd, 32);
                        mlen = tpm_marshal_sensitive(auth, auth_len, seed_value,
                                                     privbe, marshalled);
                        tpm_outer_wrap(t->objs[parent].seed_value, 32,
                                       t->objs[parent].sym_alg,
                                       t->objs[parent].sym_keybits,
                                       name, marshalled, mlen, blob, &blen,
                                       &t->rng, NULL, 1);
                        tpm_put_tpm2b(t->resp, &pos, blob, blen);
                        tpm_put_tpm2b(t->resp, &pos, area, alen);
                        tpm_put16(t->resp, &pos, 0);
                        tpm_put16(t->resp, &pos, 0x8021);
                        tpm_put16(t->resp, &pos, 0x4000);
                        tpm_put_tpm2b(t->resp, &pos, nd, 32);
                        tpm_put_tpm2b(t->resp, &pos, name, 34);
                        rc = 0;
                    }
                }
            }
            break;
        }
        case 0x00000157u: { /* TPM2_Load: real outer unwrap */
            if (parlen < 4) { rc = TPM_RC_MODEL_FAILURE; break; }
            {
                int parent = tpm_obj_slot(tpm_get32(par));
                int o = 4;
                if (parent < 0 || !t->objs[parent].valid || !t->objs[parent].has_priv) {
                    rc = TPM_RC_MODEL_FAILURE;
                    break;
                }
                int priv_len = tpm_get16(par + o); o += 2;
                if (o + priv_len > parlen) { rc = TPM_RC_MODEL_FAILURE; break; }
                const uint8_t *blob = par + o; o += priv_len;
                if (o + 2 > parlen) { rc = TPM_RC_MODEL_FAILURE; break; }
                int pub_len = tpm_get16(par + o); o += 2;
                tpm_pubinfo_t pi;
                if (o + pub_len > parlen ||
                    tpm_parse_public(par + o, pub_len, &pi) < 0 || pi.type != 0x0023) {
                    rc = TPM_RC_MODEL_FAILURE;
                    break;
                }
                {
                    uint8_t name[34], nd[32];
                    uint8_t marshalled[160];
                    int mlen = 0;
                    int slot = tpm_obj_alloc(t);
                    if (slot < 0) { rc = TPM_RC_MODEL_FAILURE; break; }
                    name[0] = (uint8_t)(pi.name_alg >> 8);
                    name[1] = (uint8_t)pi.name_alg;
                    secureboot_sha256(par + o, (size_t)pub_len, nd);
                    memcpy(name + 2, nd, 32);
                    if (tpm_outer_unwrap(t->objs[parent].seed_value, 32,
                                         t->objs[parent].sym_alg,
                                         t->objs[parent].sym_keybits,
                                         name, blob, priv_len,
                                         marshalled, &mlen, 1) < 0) {
                        rc = TPM_RC_MODEL_FAILURE;
                        break;
                    }
                    {
                        uint8_t auth[64];
                        int auth_len = 0;
                        uint8_t seed_value[32], privbe[32];
                        se256_t priv;
                        uint8_t pub[64];
                        if (tpm_unmarshal_sensitive(marshalled, mlen, auth, &auth_len,
                                                    seed_value, privbe) < 0) {
                            rc = TPM_RC_MODEL_FAILURE;
                            break;
                        }
                        se256_from_be(&priv, privbe);
                        if (!se256_modn_is_range(&priv)) { rc = TPM_RC_MODEL_FAILURE; break; }
                        se256_make_pubkey(&priv, pub);
                        if (pi.has_pub && memcmp(pi.pub, pub, 64) != 0) {
                            rc = TPM_RC_MODEL_FAILURE;
                            break;
                        }
                        memcpy(t->objs[slot].priv, privbe, 32);
                        memcpy(t->objs[slot].seed_value, seed_value, 32);
                        memcpy(t->objs[slot].pub, pub, 64);
                        memcpy(t->objs[slot].pub_area, par + o, (size_t)pub_len);
                        t->objs[slot].pub_area_len = pub_len;
                        t->objs[slot].valid = 1;
                        t->objs[slot].has_priv = 1;
                        t->objs[slot].type = pi.type;
                        t->objs[slot].sym_alg = pi.sym_alg;
                        t->objs[slot].sym_keybits = pi.sym_keybits;
                        tpm_obj_set_name(t, slot);
                        tpm_put32(t->resp, &pos, 0x80000000u + (uint32_t)slot);
                        tpm_put_tpm2b(t->resp, &pos, t->objs[slot].name, 34);
                        rc = 0;
                    }
                }
            }
            break;
        }
        case 0x00000167u: { /* TPM2_LoadExternal */
            if (parlen < 2) { rc = TPM_RC_MODEL_FAILURE; break; }
            {
                int pub_len = tpm_get16(par);
                tpm_pubinfo_t pi;
                int slot = tpm_obj_alloc(t);
                if (slot < 0 || 2 + pub_len > parlen ||
                    tpm_parse_public(par + 2, pub_len, &pi) < 0) {
                    rc = TPM_RC_MODEL_FAILURE;
                    break;
                }
                memset(&t->objs[slot], 0, sizeof(t->objs[slot]));
                t->objs[slot].valid = 1;
                t->objs[slot].has_priv = 0;
                t->objs[slot].type = pi.type;
                t->objs[slot].sym_alg = pi.sym_alg;
                t->objs[slot].sym_keybits = pi.sym_keybits;
                memcpy(t->objs[slot].pub, pi.pub, 64);
                memcpy(t->objs[slot].keymat, pi.keymat, (size_t)pi.keymat_len);
                t->objs[slot].keymat_len = pi.keymat_len;
                memcpy(t->objs[slot].pub_area, par + 2, (size_t)pub_len);
                t->objs[slot].pub_area_len = pub_len;
                tpm_obj_set_name(t, slot);
                tpm_put32(t->resp, &pos, 0x80000000u + (uint32_t)slot);
                tpm_put_tpm2b(t->resp, &pos, t->objs[slot].name, 34);
                rc = 0;
            }
            break;
        }
        case 0x00000173u: { /* TPM2_ReadPublic */
            int slot = parlen >= 4 ? tpm_obj_slot(tpm_get32(par)) : -1;
            if (slot < 0 || !t->objs[slot].valid) { rc = TPM_RC_MODEL_FAILURE; break; }
            tpm_put_tpm2b(t->resp, &pos, t->objs[slot].pub_area, t->objs[slot].pub_area_len);
            tpm_put_tpm2b(t->resp, &pos, t->objs[slot].name, 34);
            tpm_put_tpm2b(t->resp, &pos, t->objs[slot].name, 34);
            rc = 0;
            break;
        }
        case 0x00000165u: { /* TPM2_FlushContext */
            int slot = parlen >= 4 ? tpm_obj_slot(tpm_get32(par)) : -1;
            if (slot >= 0) memset(&t->objs[slot], 0, sizeof(t->objs[slot]));
            rc = 0;
            break;
        }
        case 0x0000015Du: { /* TPM2_Sign */
            int slot = parlen >= 4 ? tpm_obj_slot(tpm_get32(par)) : -1;
            if (slot < 0 || !t->objs[slot].valid || !t->objs[slot].has_priv ||
                t->objs[slot].type != 0x0023) { rc = TPM_RC_MODEL_FAILURE; break; }
            {
                int o = 4;
                int dlen = tpm_get16(par + o); o += 2;
                if (o + dlen > parlen) { rc = TPM_RC_MODEL_FAILURE; break; }
                uint8_t digest[32] = {0};
                if (dlen == 32) memcpy(digest, par + o, 32);
                else secureboot_sha256(par + o, (size_t)dlen, digest);
                o += dlen;
                if (o + 2 > parlen) { rc = TPM_RC_MODEL_FAILURE; break; }
                uint16_t scheme = tpm_get16(par + o); o += 2;
                uint16_t hash_alg = 0x000B;
                if (scheme != 0x0010) {
                    if (o + 2 > parlen) { rc = TPM_RC_MODEL_FAILURE; break; }
                    hash_alg = tpm_get16(par + o); o += 2;
                }
                (void)o;    /* ticket ignored in this model */
                {
                    se256_t priv;
                    uint8_t sig[64];
                    se256_from_be(&priv, t->objs[slot].priv);
                    if (!se256_ecdsa_sign(&priv, digest, &t->rng, sig)) {
                        rc = TPM_RC_MODEL_FAILURE;
                        break;
                    }
                    tpm_put16(t->resp, &pos, scheme == 0x0010 ? 0x0018 : scheme);
                    tpm_put16(t->resp, &pos, hash_alg);
                    tpm_put_tpm2b(t->resp, &pos, sig, 32);
                    tpm_put_tpm2b(t->resp, &pos, sig + 32, 32);
                    rc = 0;
                }
            }
            break;
        }
        case 0x00000177u: { /* TPM2_VerifySignature */
            int slot = parlen >= 4 ? tpm_obj_slot(tpm_get32(par)) : -1;
            if (slot < 0 || !t->objs[slot].valid || t->objs[slot].type != 0x0023) {
                rc = TPM_RC_MODEL_FAILURE;
                break;
            }
            {
                int o = 4;
                int dlen = tpm_get16(par + o); o += 2;
                if (o + dlen > parlen || o + dlen + 4 > parlen) { rc = TPM_RC_MODEL_FAILURE; break; }
                uint8_t digest[32] = {0};
                if (dlen == 32) memcpy(digest, par + o, 32);
                else secureboot_sha256(par + o, (size_t)dlen, digest);
                o += dlen;
                o += 4;                 /* sigAlg + hashAlg */
                if (o + 2 > parlen) { rc = TPM_RC_MODEL_FAILURE; break; }
                int rlen = tpm_get16(par + o); o += 2;
                if (rlen != 32 || o + rlen + 2 > parlen) { rc = TPM_RC_MODEL_FAILURE; break; }
                uint8_t sig[64];
                memcpy(sig, par + o, 32); o += 32;
                int slen = tpm_get16(par + o); o += 2;
                if (slen != 32 || o + slen > parlen) { rc = TPM_RC_MODEL_FAILURE; break; }
                memcpy(sig + 32, par + o, 32);
                if (!se256_ecdsa_verify(t->objs[slot].pub, digest, sig)) {
                    rc = TPM_RC_MODEL_FAILURE;
                    break;
                }
                tpm_put16(t->resp, &pos, 0x8022);       /* TK_HASHCHECK */
                tpm_put16(t->resp, &pos, 0x4000);
                {
                    uint8_t td[32];
                    secureboot_sha256(digest, 32, td);
                    tpm_put_tpm2b(t->resp, &pos, td, 32);
                }
                rc = 0;
            }
            break;
        }
        case 0x00000163u: { /* TPM2_ECDH_KeyGen */
            int slot = parlen >= 4 ? tpm_obj_slot(tpm_get32(par)) : -1;
            if (slot < 0 || !t->objs[slot].valid || t->objs[slot].type != 0x0023) {
                rc = TPM_RC_MODEL_FAILURE;
                break;
            }
            {
                se256_t eph;
                uint8_t pub[64], zpub[64];
                int nslot = tpm_obj_alloc(t);
                if (nslot < 0) { rc = TPM_RC_MODEL_FAILURE; break; }
                se256_rand_scalar(&t->rng, &eph);
                se256_make_pubkey(&eph, pub);
                {
                    /* full Z point = eph * peer */
                    se256_point_t P, R;
                    uint8_t ple[64], kle[32];
                    for (int i = 0; i < 32; i++) ple[i] = t->objs[slot].pub[31 - i];
                    for (int i = 0; i < 32; i++) ple[32 + i] = t->objs[slot].pub[63 - i];
                    se256_from_le(&P.x, ple);
                    se256_from_le(&P.y, ple + 32);
                    P.inf = 0;
                    se256_to_le(&eph, kle);
                    se256_point_mul(kle, &P, &R);
                    if (R.inf) { rc = TPM_RC_MODEL_FAILURE; break; }
                    se256_to_be(&R.x, zpub);
                    se256_to_be(&R.y, zpub + 32);
                }
                {
                    tpm_pubinfo_t pi;
                    int alen = 0;
                    if (tpm_parse_public(t->objs[slot].pub_area,
                                         t->objs[slot].pub_area_len, &pi) < 0 ||
                        tpm_build_area(t->objs[slot].pub_area,
                                       t->objs[slot].pub_area_len, &pi, pub,
                                       t->objs[nslot].pub_area, &alen) < 0) {
                        rc = TPM_RC_MODEL_FAILURE;
                        break;
                    }
                    t->objs[nslot].pub_area_len = alen;
                }
                se256_to_be(&eph, t->objs[nslot].priv);
                memcpy(t->objs[nslot].pub, pub, 64);
                t->objs[nslot].valid = 1;
                t->objs[nslot].has_priv = 1;
                t->objs[nslot].type = 0x0023;
                tpm_obj_set_name(t, nslot);
                tpm_put32(t->resp, &pos, 0x80000000u + (uint32_t)nslot);
                tpm_put_tpm2b(t->resp, &pos, t->objs[nslot].pub_area,
                              t->objs[nslot].pub_area_len);
                tpm_put_tpm2b(t->resp, &pos, t->objs[nslot].priv, 32); /* model private */
                tpm_put_tpm2b(t->resp, &pos, zpub, 32);
                tpm_put_tpm2b(t->resp, &pos, zpub + 32, 32);
                rc = 0;
            }
            break;
        }
        case 0x00000154u: { /* TPM2_ECDH_ZGen */
            int slot = parlen >= 4 ? tpm_obj_slot(tpm_get32(par)) : -1;
            if (slot < 0 || !t->objs[slot].valid || !t->objs[slot].has_priv) {
                rc = TPM_RC_MODEL_FAILURE;
                break;
            }
            {
                int o = 4;
                int xl = tpm_get16(par + o); o += 2;
                if (xl != 32 || o + xl + 2 > parlen) { rc = TPM_RC_MODEL_FAILURE; break; }
                uint8_t peer[64];
                memcpy(peer, par + o, 32); o += 32;
                int yl = tpm_get16(par + o); o += 2;
                if (yl != 32 || o + yl > parlen) { rc = TPM_RC_MODEL_FAILURE; break; }
                memcpy(peer + 32, par + o, 32);
                se256_t priv;
                uint8_t secret[32];
                se256_from_be(&priv, t->objs[slot].priv);
                if (!se256_ecdh(&priv, peer, secret)) { rc = TPM_RC_MODEL_FAILURE; break; }
                /* full point for zPoint */
                {
                    se256_point_t P, R;
                    uint8_t ple[64];
                    for (int i = 0; i < 32; i++) ple[i] = peer[31 - i];
                    for (int i = 0; i < 32; i++) ple[32 + i] = peer[63 - i];
                    se256_from_le(&P.x, ple);
                    se256_from_le(&P.y, ple + 32);
                    P.inf = 0;
                    uint8_t kle[32];
                    se256_to_le(&priv, kle);
                    se256_point_mul(kle, &P, &R);
                    uint8_t zx[32], zy[32];
                    se256_to_be(&R.x, zx);
                    se256_to_be(&R.y, zy);
                    tpm_put_tpm2b(t->resp, &pos, zx, 32);
                    tpm_put_tpm2b(t->resp, &pos, zy, 32);
                }
                rc = 0;
            }
            break;
        }
        case 0x00000155u: { /* TPM2_HMAC (keyedhash objects) */
            int slot = parlen >= 4 ? tpm_obj_slot(tpm_get32(par)) : -1;
            if (slot < 0 || !t->objs[slot].valid || t->objs[slot].type != 0x0008) {
                rc = TPM_RC_MODEL_FAILURE;
                break;
            }
            {
                int o = 4;
                int dlen = tpm_get16(par + o); o += 2;
                if (o + dlen > parlen) { rc = TPM_RC_MODEL_FAILURE; break; }
                uint8_t out[32];
                se_hmac_sha256(t->objs[slot].keymat, t->objs[slot].keymat_len,
                               par + o, dlen, out);
                tpm_put_tpm2b(t->resp, &pos, out, 32);
                rc = 0;
            }
            break;
        }
        case 0x00000164u: { /* TPM2_EncryptDecrypt (XOR scheme, keyedhash)
                             * Mask construction per ms-tpm-20-ref:
                             * CryptXORObfuscation (crypt/CryptUtil.c)
                             * XORs data with successive KDFa blocks
                             * (CryptKDFa, crypt/CryptHash.c) under label
                             * XOR_KEY = "XOR" (support/Global.c), key =
                             * object secret, contexts = the command's
                             * nonce pair (empty here: this modelled
                             * command form carries no nonces), sizeInBits
                             * = data bits. Note the reference
                             * TPM2_EncryptDecrypt itself is SYMCIPHER-
                             * only (command/Symmetric/EncryptDecrypt.c);
                             * keyedhash XOR objects use this same
                             * obfuscation in the reference for seed
                             * recovery (CryptUtil.c CryptSecretDecrypt
                             * keyedhash case). Only SHA-256 is modelled. */
            int slot = parlen >= 4 ? tpm_obj_slot(tpm_get32(par)) : -1;
            if (slot < 0 || !t->objs[slot].valid || t->objs[slot].type != 0x0008) {
                rc = TPM_RC_MODEL_FAILURE;
                break;
            }
            {
                int o = 4;
                uint16_t scheme = tpm_get16(par + o); o += 2;
                if (scheme != 0x000A) { rc = TPM_RC_MODEL_FAILURE; break; } /* XOR only */
                if (tpm_get16(par + o) != 0x000B) { rc = TPM_RC_MODEL_FAILURE; break; } /* SHA256 */
                o += 2;                 /* hashAlg */
                o += 2;                 /* inSize */
                if (o + 2 > parlen) { rc = TPM_RC_MODEL_FAILURE; break; }
                int dlen = tpm_get16(par + o); o += 2;
                if (o + dlen > parlen) { rc = TPM_RC_MODEL_FAILURE; break; }
                uint8_t outbuf[512];
                if (dlen > 512) { rc = TPM_RC_MODEL_FAILURE; break; }
                if (dlen > 0) {
                    uint8_t mask[512];
                    se_kdfa(t->objs[slot].keymat, t->objs[slot].keymat_len,
                            "XOR", NULL, 0, NULL, 0, dlen * 8, mask);
                    for (int i = 0; i < dlen; i++)
                        outbuf[i] = par[o + i] ^ mask[i];
                }
                tpm_put_tpm2b(t->resp, &pos, outbuf, dlen);
                rc = 0;
            }
            break;
        }
        case 0x0000014Bu: { /* TPM2_Duplicate */
            if (parlen < 8) { rc = TPM_RC_MODEL_FAILURE; break; }
            {
                int oslot = tpm_obj_slot(tpm_get32(par));
                uint32_t new_parent_h = tpm_get32(par + 4);
                int o = 8;
                int ekl_len, symkey_bits = 0;
                uint16_t sym_alg = 0;
                const uint8_t *enc_key_in = NULL;
                int enc_key_len = 0;
                if (oslot < 0 || !t->objs[oslot].valid || !t->objs[oslot].has_priv ||
                    t->objs[oslot].type != 0x0023) { rc = TPM_RC_MODEL_FAILURE; break; }
                ekl_len = tpm_get16(par + o); o += 2;
                if (o + ekl_len > parlen) { rc = TPM_RC_MODEL_FAILURE; break; }
                enc_key_in = par + o; enc_key_len = ekl_len; o += ekl_len;
                if (o + 2 > parlen) { rc = TPM_RC_MODEL_FAILURE; break; }
                sym_alg = tpm_get16(par + o); o += 2;
                if (sym_alg == 0x0006) {
                    if (o + 4 > parlen) { rc = TPM_RC_MODEL_FAILURE; break; }
                    symkey_bits = tpm_get16(par + o); o += 4;
                }
                {
                    int has_new_parent = new_parent_h != 0x40000007u;
                    int npslot = has_new_parent ? tpm_obj_slot(new_parent_h) : -1;
                    uint8_t sym_seed[32];
                    int sym_seed_len = 0;
                    uint8_t inner_key[32];
                    int inner_len = 0, inner_provided = 0;
                    uint8_t marshalled[128];
                    int mlen;
                    uint8_t inner_buf[512];
                    int ilen;
                    if (has_new_parent &&
                        (npslot < 0 || !t->objs[npslot].valid ||
                         t->objs[npslot].type != 0x0023)) {
                        rc = TPM_RC_MODEL_FAILURE;
                        break;
                    }
                    if (sym_alg != 0x0010) {
                        if (sym_alg != 0x0006 || symkey_bits == 0) {
                            rc = TPM_RC_MODEL_FAILURE;
                            break;
                        }
                        inner_len = symkey_bits / 8;
                        if (enc_key_len > 0) {
                            if (enc_key_len != inner_len) {
                                rc = TPM_RC_MODEL_FAILURE;
                                break;
                            }
                            memcpy(inner_key, enc_key_in, (size_t)inner_len);
                            inner_provided = 1;
                        } else {
                            for (int i = 0; i < inner_len; i += 4) {
                                uint32_t v = rng_next(&t->rng);
                                memcpy(inner_key + i, &v, 4);
                            }
                        }
                    }
                    uint8_t eph_pub[64];
                    int have_eph = 0;
                    if (has_new_parent) {
                        /* CryptSecretEncrypt(ECC): ephemeral ECDH + KDFe;
                         * the same ephemeral pub is emitted as outSymSeed
                         * below, so generate it exactly once here. */
                        se256_t eph;
                        uint8_t shared[32];
                        se256_rand_scalar(&t->rng, &eph);
                        se256_make_pubkey(&eph, eph_pub);
                        have_eph = 1;
                        if (!se256_ecdh(&eph, t->objs[npslot].pub, shared)) {
                            rc = TPM_RC_MODEL_FAILURE;
                            break;
                        }
                        se_kdfe(shared, 32, "DUPLICATE", eph_pub, 32,
                                t->objs[npslot].pub, 32, 256, sym_seed);
                        sym_seed_len = 32;
                    }
                    /* marshal sensitive (auth padded zeros: auth not stored) */
                    mlen = tpm_marshal_sensitive(NULL, 0,
                                                 t->objs[oslot].seed_value,
                                                 t->objs[oslot].priv, marshalled);
                    if (sym_alg != 0x0010) {
                        /* inner wrap: [integrity TPM2B][CFB0(inner)] */
                        uint8_t ihash[32];
                        uint8_t ihashbuf[160];
                        memcpy(ihashbuf, marshalled, (size_t)mlen);
                        memcpy(ihashbuf + mlen, t->objs[oslot].name, 34);
                        secureboot_sha256(ihashbuf, (size_t)(mlen + 34), ihash);
                        inner_buf[0] = 0; inner_buf[1] = 32;
                        memcpy(inner_buf + 2, ihash, 32);
                        memcpy(inner_buf + 34, marshalled, (size_t)mlen);
                        ilen = 34 + mlen;
                        {
                            uint8_t zero_iv[16] = {0};
                            se_cfb128(inner_key, inner_len, zero_iv,
                                      inner_buf, ilen, inner_buf, 0);
                        }
                    } else {
                        memcpy(inner_buf, marshalled, (size_t)mlen);
                        ilen = mlen;
                    }
                    /* encryptionKeyOut first */
                    if (sym_alg != 0x0010 && !inner_provided)
                        tpm_put_tpm2b(t->resp, &pos, inner_key, inner_len);
                    else
                        tpm_put16(t->resp, &pos, 0);
                    if (has_new_parent) {
                        uint8_t pt[68];
                        int po = 0;
                        if (!have_eph) { rc = TPM_RC_MODEL_FAILURE; break; }
                        pt[po++] = 0; pt[po++] = 32;
                        memcpy(pt + po, eph_pub, 32); po += 32;
                        pt[po++] = 0; pt[po++] = 32;
                        memcpy(pt + po, eph_pub + 32, 32); po += 32;
                        tpm_put_tpm2b(t->resp, &pos, pt, po);
                    } else {
                        tpm_put16(t->resp, &pos, 0);
                    }
                    /* duplicate blob */
                    if (has_new_parent) {
                        uint8_t blob[640];
                        int blen = 0;
                        tpm_outer_wrap(sym_seed, sym_seed_len,
                                       t->objs[npslot].sym_alg,
                                       t->objs[npslot].sym_keybits,
                                       t->objs[oslot].name,
                                       inner_buf, ilen, blob, &blen,
                                       &t->rng, NULL, 0);
                        tpm_put_tpm2b(t->resp, &pos, blob, blen);
                    } else {
                        tpm_put_tpm2b(t->resp, &pos, inner_buf, ilen);
                    }
                    rc = 0;
                }
            }
            break;
        }
        case 0x00000156u: { /* TPM2_Import */
            if (parlen < 4) { rc = TPM_RC_MODEL_FAILURE; break; }
            {
                int parent = tpm_obj_slot(tpm_get32(par));
                int o = 4;
                int ekl_len, pub_len, dup_len, seed_len;
                uint16_t sym_alg = 0;
                int symkey_bits = 0;
                const uint8_t *enc_key, *pub_area, *dup_blob, *sym_seed_buf;
                tpm_pubinfo_t pi;
                uint8_t sym_seed[32];
                int sym_seed_len = 0;
                if (parent < 0 || !t->objs[parent].valid || !t->objs[parent].has_priv ||
                    t->objs[parent].type != 0x0023) { rc = TPM_RC_MODEL_FAILURE; break; }
                ekl_len = tpm_get16(par + o); o += 2;
                if (o + ekl_len > parlen) { rc = TPM_RC_MODEL_FAILURE; break; }
                enc_key = par + o; o += ekl_len;
                pub_len = tpm_get16(par + o); o += 2;
                if (o + pub_len > parlen) { rc = TPM_RC_MODEL_FAILURE; break; }
                pub_area = par + o; o += pub_len;
                dup_len = tpm_get16(par + o); o += 2;
                if (o + dup_len > parlen) { rc = TPM_RC_MODEL_FAILURE; break; }
                dup_blob = par + o; o += dup_len;
                seed_len = tpm_get16(par + o); o += 2;
                if (o + seed_len > parlen) { rc = TPM_RC_MODEL_FAILURE; break; }
                sym_seed_buf = par + o; o += seed_len;
                if (o + 2 > parlen) { rc = TPM_RC_MODEL_FAILURE; break; }
                sym_alg = tpm_get16(par + o); o += 2;
                if (sym_alg == 0x0006) {
                    if (o + 4 > parlen) { rc = TPM_RC_MODEL_FAILURE; break; }
                    symkey_bits = tpm_get16(par + o); o += 4;
                }
                if (tpm_parse_public(pub_area, pub_len, &pi) < 0 || pi.type != 0x0023) {
                    rc = TPM_RC_MODEL_FAILURE;
                    break;
                }
                if (seed_len > 0) {
                    /* inSymSeed = ephemeral point TPM2B_ECC_POINT */
                    uint8_t eph_pub[64], shared[32];
                    se256_t priv;
                    int eo = 0;
                    if (seed_len < 2 + 32 + 2 + 32) { rc = TPM_RC_MODEL_FAILURE; break; }
                    if (tpm_get16(sym_seed_buf + eo) != 32) { rc = TPM_RC_MODEL_FAILURE; break; }
                    eo += 2;
                    memcpy(eph_pub, sym_seed_buf + eo, 32); eo += 32;
                    if (tpm_get16(sym_seed_buf + eo) != 32) { rc = TPM_RC_MODEL_FAILURE; break; }
                    eo += 2;
                    memcpy(eph_pub + 32, sym_seed_buf + eo, 32);
                    se256_from_be(&priv, t->objs[parent].priv);
                    if (!se256_ecdh(&priv, eph_pub, shared)) {
                        rc = TPM_RC_MODEL_FAILURE;
                        break;
                    }
                    se_kdfe(shared, 32, "DUPLICATE", eph_pub, 32,
                            t->objs[parent].pub, 32, 256, sym_seed);
                    sym_seed_len = 32;
                }
                {
                    uint8_t name[34], nd[32];
                    uint8_t inner_buf[640];
                    int ilen = 0;
                    const uint8_t *sens_ptr;
                    int sens_len;
                    name[0] = (uint8_t)(pi.name_alg >> 8);
                    name[1] = (uint8_t)pi.name_alg;
                    secureboot_sha256(pub_area, (size_t)pub_len, nd);
                    memcpy(name + 2, nd, 32);
                    if (sym_seed_len > 0) {
                        if (tpm_outer_unwrap(sym_seed, sym_seed_len,
                                             t->objs[parent].sym_alg,
                                             t->objs[parent].sym_keybits,
                                             name, dup_blob, dup_len,
                                             inner_buf, &ilen, 0) < 0) {
                            rc = TPM_RC_MODEL_FAILURE;
                            break;
                        }
                    } else {
                        memcpy(inner_buf, dup_blob, (size_t)dup_len);
                        ilen = dup_len;
                    }
                    sens_ptr = inner_buf;
                    sens_len = ilen;
                    if (sym_alg != 0x0010) {
                        uint8_t ihash[32];
                        uint8_t zero_iv[16] = {0};
                        if (sym_alg != 0x0006 || symkey_bits == 0 ||
                            ekl_len != symkey_bits / 8) {
                            rc = TPM_RC_MODEL_FAILURE;
                            break;
                        }
                        se_cfb128(enc_key, ekl_len, zero_iv, inner_buf, ilen,
                                  inner_buf, 1);
                        if (ilen < 34) { rc = TPM_RC_MODEL_FAILURE; break; }
                        {
                            uint8_t hb[640];
                            memcpy(hb, inner_buf + 34, (size_t)(ilen - 34));
                            memcpy(hb + (ilen - 34), name, 34);
                            secureboot_sha256(hb, (size_t)(ilen - 34 + 34), ihash);
                        }
                        if (memcmp(ihash, inner_buf + 2, 32) != 0 ||
                            inner_buf[0] != 0 || inner_buf[1] != 32) {
                            rc = TPM_RC_MODEL_FAILURE;
                            break;
                        }
                        sens_ptr = inner_buf + 34;
                        sens_len = ilen - 34;
                    }
                    {
                        uint8_t auth[64];
                        int auth_len = 0;
                        uint8_t seed_value[32], privbe[32];
                        se256_t priv;
                        uint8_t pub[64];
                        int slot = tpm_obj_alloc(t);
                        if (slot < 0) { rc = TPM_RC_MODEL_FAILURE; break; }
                        if (tpm_unmarshal_sensitive(sens_ptr, sens_len, auth,
                                                    &auth_len, seed_value,
                                                    privbe) < 0) {
                            rc = TPM_RC_MODEL_FAILURE;
                            break;
                        }
                        (void)auth; (void)auth_len;
                        se256_from_be(&priv, privbe);
                        if (!se256_modn_is_range(&priv)) { rc = TPM_RC_MODEL_FAILURE; break; }
                        se256_make_pubkey(&priv, pub);
                        if (pi.has_pub && memcmp(pi.pub, pub, 64) != 0) {
                            rc = TPM_RC_MODEL_FAILURE;
                            break;
                        }
                        memset(&t->objs[slot], 0, sizeof(t->objs[slot]));
                        memcpy(t->objs[slot].priv, privbe, 32);
                        memcpy(t->objs[slot].seed_value, seed_value, 32);
                        memcpy(t->objs[slot].pub, pub, 64);
                        memcpy(t->objs[slot].pub_area, pub_area, (size_t)pub_len);
                        t->objs[slot].pub_area_len = pub_len;
                        t->objs[slot].valid = 1;
                        t->objs[slot].has_priv = 1;
                        t->objs[slot].type = pi.type;
                        t->objs[slot].sym_alg = pi.sym_alg;
                        t->objs[slot].sym_keybits = pi.sym_keybits;
                        tpm_obj_set_name(t, slot);
                        tpm_put32(t->resp, &pos, 0x80000000u + (uint32_t)slot);
                        tpm_put_tpm2b(t->resp, &pos, t->objs[slot].name, 34);
                        rc = 0;
                    }
                }
            }
            break;
        }
        case 0x0000014Au: { /* TPM2_CertifyCreation */
            int sslot = parlen >= 4 ? tpm_obj_slot(tpm_get32(par)) : -1;
            int oslot = parlen >= 8 ? tpm_obj_slot(tpm_get32(par + 4)) : -1;
            if (sslot < 0 || oslot < 0 || !t->objs[sslot].valid || !t->objs[sslot].has_priv ||
                !t->objs[oslot].valid) { rc = TPM_RC_MODEL_FAILURE; break; }
            {
                uint8_t att[256];
                int o = 0;
                att[o++] = 0xFF; att[o++] = 0x54; att[o++] = 0x43; att[o++] = 0x47; /* TCG magic */
                att[o++] = 0x80; att[o++] = 0x18;                                  /* certify creation */
                tpm_put_tpm2b(att, &o, t->objs[sslot].name, 34);
                tpm_put16(att, &o, 0);                                             /* extraData */
                for (int i = 0; i < 8; i++) att[o++] = 0;                          /* clock */
                for (int i = 0; i < 4; i++) att[o++] = 0;                          /* resetCount */
                for (int i = 0; i < 4; i++) att[o++] = 0;                          /* restartCount */
                att[o++] = 1;                                                      /* safe */
                for (int i = 0; i < 8; i++) att[o++] = 0;                          /* fwVersion */
                tpm_put_tpm2b(att, &o, t->objs[oslot].name, 34);
                tpm_put_tpm2b(att, &o, t->objs[oslot].name, 34);
                {
                    uint8_t digest[32], sig[64];
                    se256_t priv;
                    secureboot_sha256(att, (size_t)o, digest);
                    se256_from_be(&priv, t->objs[sslot].priv);
                    if (!se256_ecdsa_sign(&priv, digest, &t->rng, sig)) {
                        rc = TPM_RC_MODEL_FAILURE;
                        break;
                    }
                    tpm_put_tpm2b(t->resp, &pos, att, o);
                    tpm_put16(t->resp, &pos, 0x0018);
                    tpm_put16(t->resp, &pos, 0x000B);
                    tpm_put_tpm2b(t->resp, &pos, sig, 32);
                    tpm_put_tpm2b(t->resp, &pos, sig + 32, 32);
                    rc = 0;
                }
            }
            break;
        }
        default:
            rc = TPM_RC_MODEL_FAILURE;
            break;
        }
    }
    (void)body;
    /* size = whole response; rc at offset 6 */
    {
        uint32_t total = (uint32_t)pos;
        t->resp[2] = (uint8_t)(total >> 24);
        t->resp[3] = (uint8_t)((total >> 16) & 0xFF);
        t->resp[4] = (uint8_t)((total >> 8) & 0xFF);
        t->resp[5] = (uint8_t)(total & 0xFF);
        t->resp[6] = (uint8_t)(rc >> 24);
        t->resp[7] = (uint8_t)((rc >> 16) & 0xFF);
        t->resp[8] = (uint8_t)((rc >> 8) & 0xFF);
        t->resp[9] = (uint8_t)(rc & 0xFF);
    }
    t->resp_len = pos;
    t->resp_pos = 0;
}

static uint8_t tpm_spi_xfer(void *ctx, uint8_t mosi) {
    tpm_state_t *t = (tpm_state_t *)ctx;
    switch (t->state) {
    case 0: /* request byte */
        if (!(mosi & 0x80)) return 0x00;
        t->is_read = (mosi >> 3) & 1;
        t->size_code = mosi & 0x07;
        t->remain = (uint32_t)t->size_code + 1; /* refined for code 7 */
        t->state = 1;
        return 0x01;                      /* WAIT */
    case 1: /* ready byte */
        if (t->size_code == 7) {
            t->state = 2;                 /* extra size byte follows */
        } else {
            t->state = 3;
            if (!t->is_read) t->cmd_len = 0;
        }
        return 0x00;
    case 2: /* size-extra byte */
        t->remain = (uint32_t)mosi + 9;
        t->state = 3;
        if (!t->is_read) t->cmd_len = 0;
        return 0x00;
    case 3: /* data phase */
        if (!t->is_read) {
            if (t->cmd_len < TPM_BUF_SIZE) t->cmd[t->cmd_len++] = mosi;
            /* The command header size field (bytes 2..5) is
             * authoritative once collected: the single size-extra
             * byte only encodes transfers up to 264 bytes, so a
             * longer command (e.g. TPM2_Import) would otherwise be
             * truncated mid-frame here. */
            if (t->cmd_len >= 6) {
                uint32_t hdr = ((uint32_t)t->cmd[2] << 24) |
                               ((uint32_t)t->cmd[3] << 16) |
                               ((uint32_t)t->cmd[4] << 8) | t->cmd[5];
                if (hdr >= 10 && hdr <= TPM_BUF_SIZE)
                    t->remain = hdr > (uint32_t)t->cmd_len
                                    ? hdr - (uint32_t)t->cmd_len : 0;
                else if (--t->remain != 0)
                    return 0x00;
            } else if (--t->remain != 0) {
                return 0x00;
            }
            if (t->remain == 0) {
                tpm_process(t);
                t->state = 0;
            }
            return 0x00;
        } else {
            uint8_t out = (t->resp_pos < t->resp_len)
                              ? t->resp[t->resp_pos++] : 0x00;
            if (--t->remain == 0) t->state = 0;
            return out;
        }
    }
    return 0x00;
}

static void tpm_spi_cs(void *ctx, int active) {
    tpm_state_t *t = (tpm_state_t *)ctx;
    if (active) {
        t->state = 0;
        t->cmd_len = 0;
    }
}

int sdd_create_tpm(int spi_bus) {
    tpm_state_t *t = (tpm_state_t *)calloc(1, sizeof(*t));
    if (!t) return -1;
    se_rng_seed(&t->rng);
    for (int i = 0; i < 32; i += 4) {
        uint32_t v = rng_next(&t->rng);
        memcpy(t->proof + i, &v, 4);
    }
    se_kdfa(t->proof, 32, "STORAGE", NULL, 0, NULL, 0, 256, t->sp_seed);
    se_kdfa(t->proof, 32, "ENDORSEMENT", NULL, 0, NULL, 0, 256, t->ep_seed);
    sdd_device_t dev;
    memset(&dev, 0, sizeof(dev));
    strncpy(dev.name, "tpm", sizeof(dev.name) - 1);
    dev.i2c_bus = -1;
    dev.i2c_addr = -1;
    dev.spi_bus = spi_bus;
    dev.spi_xfer = tpm_spi_xfer;
    dev.spi_cs = tpm_spi_cs;
    dev.cleanup = atecc_cleanup;
    dev.ctx = t;
    return sdd_register(&dev);
}

/* ==================================================================== */
/* -sdd factory names                                                    */
/* ==================================================================== */
/* Registered in sdd_create_from_arg() (src/sdd.c):
 *   tpm[:spi=N]  atecc608[:i2c=N,addr=0x60]  stsafe[:i2c=N,addr=0x34] */
