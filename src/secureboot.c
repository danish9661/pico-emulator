/*
 * RP2350 secure-boot verification. See include/secureboot.h.
 *
 * Digest construction follows picotool's verify_block (which mirrors
 * the RP2350 bootrom): SHA-256 over load-map storage data (CLEAR
 * entries contribute their size word only), followed by the first
 * block_words_to_hash words of the signed block (TBYB bit cleared).
 * Signatures are ECDSA over secp256k1 (PICOBIN_SIGNATURE_SECP256K1),
 * public key X||Y and signature r||s, both big-endian.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "secureboot.h"
#include "rp2350_rv/picobin.h"

#define SB_FLASH_BASE 0x10000000u

/* ============================== SHA-256 ============================== */

typedef struct {
    uint32_t h[8];
    uint64_t total;
    uint8_t buf[64];
    size_t buflen;
} sha256_ctx_t;

static const uint32_t SHA256_K[64] = {
    0x428a2f98u,0x71374491u,0xb5c0fbcfu,0xe9b5dba5u,0x3956c25bu,0x59f111f1u,0x923f82a4u,0xab1c5ed5u,
    0xd807aa98u,0x12835b01u,0x243185beu,0x550c7dc3u,0x72be5d74u,0x80deb1feu,0x9bdc06a7u,0xc19bf174u,
    0xe49b69c1u,0xefbe4786u,0x0fc19dc6u,0x240ca1ccu,0x2de92c6fu,0x4a7484aau,0x5cb0a9dcu,0x76f988dau,
    0x983e5152u,0xa831c66du,0xb00327c8u,0xbf597fc7u,0xc6e00bf3u,0xd5a79147u,0x06ca6351u,0x14292967u,
    0x27b70a85u,0x2e1b2138u,0x4d2c6dfcu,0x53380d13u,0x650a7354u,0x766a0abbu,0x81c2c92eu,0x92722c85u,
    0xa2bfe8a1u,0xa81a664bu,0xc24b8b70u,0xc76c51a3u,0xd192e819u,0xd6990624u,0xf40e3585u,0x106aa070u,
    0x19a4c116u,0x1e376c08u,0x2748774cu,0x34b0bcb5u,0x391c0cb3u,0x4ed8aa4au,0x5b9cca4fu,0x682e6ff3u,
    0x748f82eeu,0x78a5636fu,0x84c87814u,0x8cc70208u,0x90befffau,0xa4506cebu,0xbef9a3f7u,0xc67178f2u
};

#define RR(x,n) (((x) >> (n)) | ((x) << (32 - (n))))

static void sha256_block(sha256_ctx_t *c, const uint8_t *p) {
    uint32_t w[64];
    for (int i = 0; i < 16; i++)
        w[i] = ((uint32_t)p[4*i] << 24) | ((uint32_t)p[4*i+1] << 16) |
               ((uint32_t)p[4*i+2] << 8) | p[4*i+3];
    for (int i = 16; i < 64; i++) {
        uint32_t s0 = RR(w[i-15],7) ^ RR(w[i-15],18) ^ (w[i-15] >> 3);
        uint32_t s1 = RR(w[i-2],17) ^ RR(w[i-2],19) ^ (w[i-2] >> 10);
        w[i] = w[i-16] + s0 + w[i-7] + s1;
    }
    uint32_t a=c->h[0],b=c->h[1],cc=c->h[2],d=c->h[3],e=c->h[4],f=c->h[5],g=c->h[6],h=c->h[7];
    for (int i = 0; i < 64; i++) {
        uint32_t S1 = RR(e,6) ^ RR(e,11) ^ RR(e,25);
        uint32_t ch = (e & f) ^ (~e & g);
        uint32_t t1 = h + S1 + ch + SHA256_K[i] + w[i];
        uint32_t S0 = RR(a,2) ^ RR(a,13) ^ RR(a,22);
        uint32_t mj = (a & b) ^ (a & cc) ^ (b & cc);
        uint32_t t2 = S0 + mj;
        h=g; g=f; f=e; e=d+t1; d=cc; cc=b; b=a; a=t1+t2;
    }
    c->h[0]+=a; c->h[1]+=b; c->h[2]+=cc; c->h[3]+=d;
    c->h[4]+=e; c->h[5]+=f; c->h[6]+=g; c->h[7]+=h;
}

static void sha256_init(sha256_ctx_t *c) {
    static const uint32_t H0[8] = {0x6a09e667u,0xbb67ae85u,0x3c6ef372u,0xa54ff53au,
                                   0x510e527fu,0x9b05688cu,0x1f83d9abu,0x5be0cd19u};
    memcpy(c->h, H0, sizeof(H0));
    c->total = 0; c->buflen = 0;
}

static void sha256_update(sha256_ctx_t *c, const uint8_t *data, size_t len) {
    c->total += len;
    while (len) {
        size_t take = 64 - c->buflen;
        if (take > len) take = len;
        memcpy(c->buf + c->buflen, data, take);
        c->buflen += take; data += take; len -= take;
        if (c->buflen == 64) { sha256_block(c, c->buf); c->buflen = 0; }
    }
}

static void sha256_final(sha256_ctx_t *c, uint8_t out[32]) {
    uint64_t bits = c->total * 8;
    uint8_t pad = 0x80;
    sha256_update(c, &pad, 1);
    uint8_t zero = 0;
    while (c->buflen != 56) sha256_update(c, &zero, 1);
    uint8_t lenb[8];
    for (int i = 0; i < 8; i++) lenb[i] = (uint8_t)(bits >> (56 - 8*i));
    /* feed length without touching total (block flush handles it) */
    for (int i = 0; i < 8; i++) c->buf[c->buflen++] = lenb[i];
    sha256_block(c, c->buf);
    for (int i = 0; i < 8; i++) {
        out[4*i]   = (uint8_t)(c->h[i] >> 24);
        out[4*i+1] = (uint8_t)(c->h[i] >> 16);
        out[4*i+2] = (uint8_t)(c->h[i] >> 8);
        out[4*i+3] = (uint8_t)c->h[i];
    }
}

void secureboot_sha256(const uint8_t *data, size_t len, uint8_t out[32]) {
    sha256_ctx_t c;
    sha256_init(&c);
    sha256_update(&c, data, len);
    sha256_final(&c, out);
}

/* ============================ secp256k1 ============================ */
/* 256-bit integers as 8 little-endian 32-bit limbs. All arithmetic is
 * modular; multiplication reduction is bit-by-bit long division
 * (slow but simple and clearly correct; verification is a one-off
 * boot-time operation). Points use Jacobian coordinates. */

typedef struct { uint32_t v[8]; } bn_t;
typedef struct { bn_t x, y, z; int inf; } jac_t;

static const bn_t K1_P  = {{0xFFFFFC2Fu,0xFFFFFFFEu,0xFFFFFFFFu,0xFFFFFFFFu,
                            0xFFFFFFFFu,0xFFFFFFFFu,0xFFFFFFFFu,0xFFFFFFFFu}};
static const bn_t K1_N  = {{0xD0364141u,0xBFD25E8Cu,0xAF48A03Bu,0xBAAEDCE6u,
                            0xFFFFFFFEu,0xFFFFFFFFu,0xFFFFFFFFu,0xFFFFFFFFu}};
static const bn_t K1_GX = {{0x16F81798u,0x59F2815Bu,0x2DCE28D9u,0x029BFCDBU,
                            0xCE870B07u,0x55A06295u,0xF9DCBBACu,0x79BE667Eu}};
static const bn_t K1_GY = {{0xFB10D4B8u,0x9C47D08Fu,0xA6855419u,0xFD17B448u,
                            0x0E1108A8u,0x5DA4FBFCu,0x26A3C465u,0x483ADA77u}};

static int bn_is_zero(const bn_t *a) {
    uint32_t x = 0;
    for (int i = 0; i < 8; i++) x |= a->v[i];
    return x == 0;
}

static int bn_cmp(const bn_t *a, const bn_t *b) {
    for (int i = 7; i >= 0; i--) {
        if (a->v[i] != b->v[i]) return a->v[i] > b->v[i] ? 1 : -1;
    }
    return 0;
}

static void bn_from_be(bn_t *out, const uint8_t in[32]) {
    for (int i = 0; i < 8; i++) {
        int s = 28 - 4*i;
        /* limb i (from most significant side) -> LE limb 7-i */
        out->v[7-i] = ((uint32_t)in[4*i] << 24) | ((uint32_t)in[4*i+1] << 16) |
                      ((uint32_t)in[4*i+2] << 8) | in[4*i+3];
        (void)s;
    }
}

static void bn_to_be(const bn_t *a, uint8_t out[32]) {
    for (int i = 0; i < 8; i++) {
        uint32_t w = a->v[7-i];
        out[4*i] = (uint8_t)(w >> 24); out[4*i+1] = (uint8_t)(w >> 16);
        out[4*i+2] = (uint8_t)(w >> 8); out[4*i+3] = (uint8_t)w;
    }
}

/* out = a + b (9 limbs, no modulus) */
static void bn_add9(const bn_t *a, const bn_t *b, uint32_t out[9]) {
    uint64_t carry = 0;
    for (int i = 0; i < 8; i++) {
        uint64_t s = (uint64_t)a->v[i] + b->v[i] + carry;
        out[i] = (uint32_t)s; carry = s >> 32;
    }
    out[8] = (uint32_t)carry;
}

static void bn_addmod(const bn_t *a, const bn_t *b, const bn_t *m, bn_t *out) {
    uint32_t s[9];
    bn_add9(a, b, s);
    int ge;
    if (s[8]) ge = 1;
    else {
        bn_t t; memcpy(t.v, s, 32);
        ge = bn_cmp(&t, m) >= 0;
    }
    if (ge) {
        uint64_t borrow = 0;
        for (int i = 0; i < 9; i++) {
            uint64_t sub = (uint64_t)s[i] - (i < 8 ? m->v[i] : 0) - borrow;
            s[i] = (uint32_t)sub; borrow = (sub >> 63) & 1;
        }
    }
    memcpy(out->v, s, 32);
}

static void bn_submod(const bn_t *a, const bn_t *b, const bn_t *m, bn_t *out) {
    if (bn_cmp(a, b) >= 0) {
        uint64_t borrow = 0;
        for (int i = 0; i < 8; i++) {
            uint64_t d = (uint64_t)a->v[i] - b->v[i] - borrow;
            out->v[i] = (uint32_t)d; borrow = (d >> 63) & 1;
        }
    } else {
        uint32_t s[9]; bn_add9(a, m, s);
        uint64_t borrow = 0;
        for (int i = 0; i < 8; i++) {
            uint64_t d = (uint64_t)s[i] - b->v[i] - borrow;
            out->v[i] = (uint32_t)d; borrow = (d >> 63) & 1;
        }
    }
}

static void bn_mulmod(const bn_t *a, const bn_t *b, const bn_t *m, bn_t *out) {
    uint32_t prod[16] = {0};
    for (int i = 0; i < 8; i++) {
        uint64_t carry = 0;
        for (int j = 0; j < 8; j++) {
            uint64_t cur = (uint64_t)a->v[i] * b->v[j] + prod[i+j] + carry;
            prod[i+j] = (uint32_t)cur; carry = cur >> 32;
        }
        prod[i+8] = (uint32_t)carry;
    }
    /* rem = prod mod m by bit-wise long division. rem needs a 9th
     * limb because rem < 2m during the loop. */
    uint32_t rem[9] = {0};
    for (int bit = 511; bit >= 0; bit--) {
        uint32_t carry = 0;
        for (int i = 0; i < 9; i++) {
            uint32_t nc = rem[i] >> 31;
            rem[i] = (rem[i] << 1) | carry; carry = nc;
        }
        rem[0] |= (prod[bit >> 5] >> (bit & 31)) & 1u;
        int ge;
        if (rem[8]) ge = 1;
        else {
            ge = 1;
            for (int i = 7; i >= 0; i--) {
                if (rem[i] != m->v[i]) { ge = rem[i] > m->v[i]; break; }
                if (i == 0) ge = 1;
            }
        }
        if (ge) {
            uint64_t borrow = 0;
            for (int i = 0; i < 9; i++) {
                uint64_t d = (uint64_t)rem[i] - (i < 8 ? m->v[i] : 0) - borrow;
                rem[i] = (uint32_t)d; borrow = (d >> 63) & 1;
            }
        }
    }
    memcpy(out->v, rem, 32);
}

static void bn_powmod(const bn_t *base, const bn_t *exp, const bn_t *m, bn_t *out) {
    bn_t result; memset(&result, 0, sizeof(result)); result.v[0] = 1;
    bn_t cur = *base;
    for (int i = 0; i < 256; i++) {
        if ((exp->v[i >> 5] >> (i & 31)) & 1u) {
            bn_t t; bn_mulmod(&result, &cur, m, &t); result = t;
        }
        if (i != 255) { bn_t t; bn_mulmod(&cur, &cur, m, &t); cur = t; }
    }
    *out = result;
}

static void bn_invmod(const bn_t *a, const bn_t *m, bn_t *out) {
    bn_t exp = *m; /* m - 2 (m odd for both p and n: no borrow) */
    exp.v[0] -= 2;
    bn_powmod(a, &exp, m, out);
}

/* Field helpers (mod p) */
#define FMUL(a,b,o) bn_mulmod(a,b,&K1_P,o)
#define FADD(a,b,o) bn_addmod(a,b,&K1_P,o)
#define FSUB(a,b,o) bn_submod(a,b,&K1_P,o)
static void fdouble(const bn_t *a, bn_t *o) { FADD(a, a, o); }

static void jac_double(const jac_t *P, jac_t *R) {
    if (P->inf || bn_is_zero(&P->y)) { R->inf = 1; return; }
    /* Snapshot inputs: callers may alias R == P. */
    bn_t PX = P->x, PY = P->y, PZ = P->z;
    bn_t A, B, C, D, E, F, t;
    FMUL(&PX, &PX, &A);                /* A=X^2 */
    FMUL(&PY, &PY, &B);                /* B=Y^2 */
    FMUL(&B, &B, &C);                  /* C=B^2 */
    FADD(&PX, &B, &t); FMUL(&t, &t, &D);
    FSUB(&D, &A, &D); FSUB(&D, &C, &D); fdouble(&D, &D); /* D=2*((X+B)^2-A-C)=4XY^2 */
    fdouble(&A, &E); FADD(&E, &A, &E); /* E=3A */
    FMUL(&E, &E, &F);                  /* F=E^2 */
    FSUB(&F, &D, &R->x); FSUB(&R->x, &D, &R->x); /* X=F-2D */
    FSUB(&D, &R->x, &t); FMUL(&E, &t, &t);      /* E*(D-X) */
    fdouble(&C, &F); fdouble(&F, &F); fdouble(&F, &F); /* 8C */
    FSUB(&t, &F, &R->y);               /* Y=E*(D-X)-8C */
    fdouble(&PY, &t); FMUL(&t, &PZ, &R->z); /* Z=2YZ */
    R->inf = 0;
}

static void jac_add(const jac_t *P, const jac_t *Q, jac_t *R) {
    if (P->inf) { *R = *Q; return; }
    if (Q->inf) { *R = *P; return; }
    bn_t Z1Z1, Z2Z2, U1, U2, S1, S2, H, I, J, r, V, t;
    FMUL(&P->z, &P->z, &Z1Z1);
    FMUL(&Q->z, &Q->z, &Z2Z2);
    FMUL(&P->x, &Z2Z2, &U1);
    FMUL(&Q->x, &Z1Z1, &U2);
    FMUL(&Q->z, &Z2Z2, &t); FMUL(&P->y, &t, &S1);
    FMUL(&P->z, &Z1Z1, &t); FMUL(&Q->y, &t, &S2);
    if (bn_cmp(&U1, &U2) == 0) {
        if (bn_cmp(&S1, &S2) != 0) { R->inf = 1; return; }
        jac_double(P, R); return;
    }
    FSUB(&U2, &U1, &H);                       /* H=U2-U1 */
    fdouble(&H, &I); FMUL(&I, &I, &I);        /* I=(2H)^2 */
    FMUL(&H, &I, &J);                         /* J=H*I */
    FSUB(&S2, &S1, &r); fdouble(&r, &r);      /* r=2(S2-S1) */
    FMUL(&U1, &I, &V);                        /* V=U1*I */
    FMUL(&r, &r, &t); FSUB(&t, &J, &t); FSUB(&t, &V, &t); FSUB(&t, &V, &R->x);
    FSUB(&V, &R->x, &t); FMUL(&r, &t, &t);    /* r*(V-X) */
    fdouble(&S1, &U1); FMUL(&U1, &J, &U1);    /* 2*S1*J */
    FSUB(&t, &U1, &R->y);
    FADD(&P->z, &Q->z, &t); FMUL(&t, &t, &t);
    FSUB(&t, &Z1Z1, &t); FSUB(&t, &Z2Z2, &t); FMUL(&t, &H, &R->z);
    R->inf = 0;
}

static void jac_to_affine(const jac_t *P, bn_t *x, bn_t *y) {
    if (P->inf) { memset(x,0,sizeof(*x)); memset(y,0,sizeof(*y)); return; }
    bn_t iz, iz2, iz3;
    bn_invmod(&P->z, &K1_P, &iz);
    FMUL(&iz, &iz, &iz2);
    FMUL(&iz2, &iz, &iz3);
    FMUL(&P->x, &iz2, x);
    FMUL(&P->y, &iz3, y);
}

static void scalar_mult_jac(const bn_t *k, const bn_t *px, const bn_t *py, jac_t *out) {
    jac_t base; base.x = *px; base.y = *py; memset(&base.z,0,sizeof(base.z)); base.z.v[0] = 1; base.inf = 0;
    jac_t res; memset(&res,0,sizeof(res)); res.inf = 1;
    for (int i = 255; i >= 0; i--) {
        if (!res.inf) jac_double(&res, &res);
        if ((k->v[i >> 5] >> (i & 31)) & 1u) jac_add(&res, &base, &res);
    }
    *out = res;
}

static int point_on_curve(const bn_t *x, const bn_t *y) {
    if (bn_cmp(x, &K1_P) >= 0 || bn_cmp(y, &K1_P) >= 0) return 0;
    bn_t lhs, rhs, t;
    FMUL(y, y, &lhs);
    FMUL(x, x, &t); FMUL(&t, x, &rhs);
    {   /* rhs = x^3 + 7 (mod p is unnecessary: x^3 < p so +7 < p+7;
           subtract p if it wrapped past) */
        uint64_t c = 7;
        for (int i = 0; i < 8 && c; i++) {
            uint64_t s = (uint64_t)rhs.v[i] + c;
            rhs.v[i] = (uint32_t)s; c = s >> 32;
        }
        if (bn_cmp(&rhs, &K1_P) >= 0) bn_submod(&rhs, &K1_P, &K1_P, &rhs);
    }
    FSUB(&lhs, &rhs, &t);
    return bn_is_zero(&t);
}

int secureboot_ecdsa_verify(const uint8_t pubkey_be[64],
                            const uint8_t digest[32],
                            const uint8_t sig_be[64]) {
    bn_t Qx, Qy, r, s;
    bn_from_be(&Qx, pubkey_be);
    bn_from_be(&Qy, pubkey_be + 32);
    bn_from_be(&r, sig_be);
    bn_from_be(&s, sig_be + 32);
    if (bn_is_zero(&r) || bn_cmp(&r, &K1_N) >= 0) return 0;
    if (bn_is_zero(&s) || bn_cmp(&s, &K1_N) >= 0) return 0;
    if (!point_on_curve(&Qx, &Qy)) return 0;

    bn_t e, w, u1, u2;
    bn_from_be(&e, digest);
    if (bn_cmp(&e, &K1_N) >= 0) bn_submod(&e, &K1_N, &K1_N, &e);
    bn_invmod(&s, &K1_N, &w);
    bn_mulmod(&e, &w, &K1_N, &u1);
    bn_mulmod(&r, &w, &K1_N, &u2);

    jac_t P1, P2, sum;
    scalar_mult_jac(&u1, &K1_GX, &K1_GY, &P1);
    scalar_mult_jac(&u2, &Qx, &Qy, &P2);
    jac_add(&P1, &P2, &sum);
    if (sum.inf) return 0;
    bn_t ax, ay;
    jac_to_affine(&sum, &ax, &ay);
    if (bn_cmp(&ax, &K1_N) >= 0) bn_submod(&ax, &K1_N, &K1_N, &ax);
    return bn_cmp(&ax, &r) == 0;
}

/* ========================= flash verification ========================= */

static int sb_enabled_flag;
static uint8_t sb_otp_hash[32];
static int sb_otp_set;
static int sb_last;

void secureboot_set_enabled(int on) { sb_enabled_flag = on ? 1 : 0; }
int secureboot_enabled(void) { return sb_enabled_flag; }
int secureboot_last_status(void) { return sb_last; }
void secureboot_clear_otp_pubkey_hash(void) { sb_otp_set = 0; }

int secureboot_set_otp_pubkey_hash_hex(const char *hex64) {
    if (!hex64 || strlen(hex64) != 64) return 0;
    uint8_t tmp[32];
    for (int i = 0; i < 32; i++) {
        char c1 = hex64[2*i], c2 = hex64[2*i+1];
        int v1 = (c1>='0'&&c1<='9') ? c1-'0' : (c1>='a'&&c1<='f') ? c1-'a'+10 :
                 (c1>='A'&&c1<='F') ? c1-'A'+10 : -1;
        int v2 = (c2>='0'&&c2<='9') ? c2-'0' : (c2>='a'&&c2<='f') ? c2-'a'+10 :
                 (c2>='A'&&c2<='F') ? c2-'A'+10 : -1;
        if (v1 < 0 || v2 < 0) return 0;
        tmp[i] = (uint8_t)((v1 << 4) | v2);
    }
    memcpy(sb_otp_hash, tmp, 32);
    sb_otp_set = 1;
    return 1;
}

static void sb_err(char *errbuf, size_t errcap, const char *msg) {
    if (errbuf && errcap) snprintf(errbuf, errcap, "%s", msg);
}

int secureboot_verify_flash(const uint8_t *flash, uint32_t flash_size,
                            const uint8_t *otp_pubkey_hash,
                            char *errbuf, size_t errcap) {
    picobin_info_t blocks[8];
    int nb = picobin_scan_all(flash, flash_size, blocks, 8);
    int verified = 0;
    for (int bi = 0; bi < nb; bi++) {
        picobin_info_t *blk = &blocks[bi];
        if (!blk->has_hash_def) continue;
        if (blk->hash_type != PICOBIN_HASH_SHA256) {
            sb_err(errbuf, errcap, "unsupported HASH_DEF type");
            sb_last = SB_FAIL; return SB_FAIL;
        }
        sha256_ctx_t ctx;
        sha256_init(&ctx);
        if (blk->load_map_count == 0) {
            sb_err(errbuf, errcap, "HASH_DEF block without LOAD_MAP");
            sb_last = SB_FAIL; return SB_FAIL;
        }
        for (int i = 0; i < blk->load_map_count; i++) {
            const picobin_load_entry_t *e = &blk->load_map[i];
            if (e->storage_addr == 0) {
                uint8_t szb[4];
                uint32_t sz = e->size;
                szb[0] = (uint8_t)sz; szb[1] = (uint8_t)(sz >> 8);
                szb[2] = (uint8_t)(sz >> 16); szb[3] = (uint8_t)(sz >> 24);
                sha256_update(&ctx, szb, 4);
            } else {
                if (e->storage_addr < SB_FLASH_BASE) {
                    sb_err(errbuf, errcap, "LOAD_MAP storage outside flash");
                    sb_last = SB_FAIL; return SB_FAIL;
                }
                uint32_t off = e->storage_addr - SB_FLASH_BASE;
                if (off > flash_size || e->size > flash_size - off) {
                    sb_err(errbuf, errcap, "LOAD_MAP region out of flash bounds");
                    sb_last = SB_FAIL; return SB_FAIL;
                }
                sha256_update(&ctx, flash + off, e->size);
            }
        }
        uint32_t words = blk->block_words_to_hash ? blk->block_words_to_hash
                                                  : blk->hash_def_end_words;
        if (words == 0 || words > 8192 ||
            blk->block_offset + words * 4 > flash_size) {
            sb_err(errbuf, errcap, "HASH_DEF block range invalid");
            sb_last = SB_FAIL; return SB_FAIL;
        }
        uint32_t nbytes = words * 4;
        uint8_t *copy = (uint8_t *)malloc(nbytes);
        if (!copy) { sb_err(errbuf, errcap, "out of memory"); sb_last = SB_FAIL; return SB_FAIL; }
        memcpy(copy, flash + blk->block_offset, nbytes);
        if ((blk->image_type_flags & 0x8000u) && nbytes >= 8)
            copy[7] &= 0x7F; /* clear TBYB (word1 bit31) */
        sha256_update(&ctx, copy, nbytes);
        free(copy);

        uint8_t digest[32];
        sha256_final(&ctx, digest);

        if (blk->has_hash_value && memcmp(digest, blk->hash_value, 32) != 0) {
            sb_err(errbuf, errcap, "HASH_VALUE mismatch");
            sb_last = SB_FAIL; return SB_FAIL;
        }
        /* OTP-bound boots require a signature: a HASH_DEF-only image
         * verifies its hash but must still refuse when an OTP pubkey
         * hash is configured (bootrom behaviour). */
        if (!blk->has_signature && otp_pubkey_hash) {
            sb_err(errbuf, errcap, "OTP-bound image requires SIGNATURE block");
            sb_last = SB_FAIL; return SB_FAIL;
        }
        if (blk->has_signature) {
            if (blk->sig_type != PICOBIN_SIGNATURE_SECP256K1) {
                sb_err(errbuf, errcap, "unsupported SIGNATURE type");
                sb_last = SB_FAIL; return SB_FAIL;
            }
            if (otp_pubkey_hash) {
                uint8_t kh[32];
                secureboot_sha256(blk->pubkey, 64, kh);
                if (memcmp(kh, otp_pubkey_hash, 32) != 0) {
                    sb_err(errbuf, errcap, "public key hash does not match OTP");
                    sb_last = SB_FAIL; return SB_FAIL;
                }
            }
            if (!secureboot_ecdsa_verify(blk->pubkey, digest, blk->signature)) {
                sb_err(errbuf, errcap, "ECDSA signature verification failed");
                sb_last = SB_FAIL; return SB_FAIL;
            }
        }
        verified++;
    }
    sb_last = verified ? SB_OK : SB_NONE;
    if (!verified && errbuf && errcap)
        snprintf(errbuf, errcap, "no HASH_DEF metadata found");
    return sb_last;
}

int secureboot_gate(const uint8_t *flash, uint32_t flash_size,
                    char *errbuf, size_t errcap) {
    if (!sb_enabled_flag) return 0;
    int rc = secureboot_verify_flash(flash, flash_size,
                                     sb_otp_set ? sb_otp_hash : NULL,
                                     errbuf, errcap);
    if (rc == SB_FAIL) return 1;
    if (rc == SB_NONE && sb_otp_set) {
        sb_err(errbuf, errcap, "OTP expects a signed image but none was found");
        return 1;
    }
    return 0;
}
