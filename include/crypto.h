#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>

// ============================================================================
//  ChaCha20 + Poly1305 (RFC 8439 primitives) — encrypts and authenticates the
//  audio packets.
//
//  Every packet carries a clear 32-bit counter and a 16-bit unit ID. Together
//  with the channel index they form the 96-bit ChaCha20 nonce:
//
//      nonce[0..3]  packet counter (little endian)
//      nonce[4..5]  unit ID (derived from the chip's eFuse MAC)
//      nonce[6]     channel index
//      nonce[7..11] zero
//
//  The unit ID is what keeps two radios that share the pre-shared key from ever
//  generating the same keystream, even though their counters start from the
//  same value. Block 0 of the keystream yields the one-time Poly1305 key, block
//  1 encrypts the payload (encrypt-then-MAC, as in the RFC 8439 AEAD). The tag
//  covers the clear header and the ciphertext and is truncated to
//  CRYPTO_TAG_LEN bytes, so a forged packet is accepted with probability 2^-32.
//
//  Limits: there is no replay protection (a recorded packet can be played back
//  later) and the 16-bit unit ID is a collision-avoidance tag, not an identity.
// ============================================================================

#define CRYPTO_TAG_LEN 4

static inline uint32_t cc_rotl(uint32_t x, int n) { return (x << n) | (x >> (32 - n)); }

static inline uint32_t cc_ld32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline void cc_st32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}

#define CC_QR(a,b,c,d) \
    a += b; d ^= a; d = cc_rotl(d,16); \
    c += d; b ^= c; b = cc_rotl(b,12); \
    a += b; d ^= a; d = cc_rotl(d, 8); \
    c += d; b ^= c; b = cc_rotl(b, 7);

// Produce one 64-byte keystream block.
static inline void chacha20_block(const uint8_t key[32], uint32_t counter,
                                  const uint8_t nonce[12], uint8_t out[64]) {
    static const uint32_t c[4] = {0x61707865, 0x3320646e, 0x79622d32, 0x6b206574};
    uint32_t s[16];
    s[0]=c[0]; s[1]=c[1]; s[2]=c[2]; s[3]=c[3];
    for (int i = 0; i < 8; i++) s[4+i] = cc_ld32(key + i*4);
    s[12] = counter;
    for (int i = 0; i < 3; i++) s[13+i] = cc_ld32(nonce + i*4);

    uint32_t w[16];
    memcpy(w, s, sizeof(w));
    for (int i = 0; i < 10; i++) {       // 20 rounds = 10 double-rounds
        CC_QR(w[0], w[4], w[ 8], w[12]);
        CC_QR(w[1], w[5], w[ 9], w[13]);
        CC_QR(w[2], w[6], w[10], w[14]);
        CC_QR(w[3], w[7], w[11], w[15]);
        CC_QR(w[0], w[5], w[10], w[15]);
        CC_QR(w[1], w[6], w[11], w[12]);
        CC_QR(w[2], w[7], w[ 8], w[13]);
        CC_QR(w[3], w[4], w[ 9], w[14]);
    }
    for (int i = 0; i < 16; i++) cc_st32(out + i*4, w[i] + s[i]);
}

// Poly1305 one-time authenticator (26-bit limbs, 32-bit friendly).
static inline void poly1305_mac(const uint8_t key[32], const uint8_t *m, size_t len, uint8_t mac[16]) {
    const uint32_t M26 = 0x3ffffff;
    uint32_t r0 = (cc_ld32(key +  0)     ) & 0x3ffffff;
    uint32_t r1 = (cc_ld32(key +  3) >> 2) & 0x3ffff03;
    uint32_t r2 = (cc_ld32(key +  6) >> 4) & 0x3ffc0ff;
    uint32_t r3 = (cc_ld32(key +  9) >> 6) & 0x3f03fff;
    uint32_t r4 = (cc_ld32(key + 12) >> 8) & 0x00fffff;
    uint32_t s1 = r1 * 5, s2 = r2 * 5, s3 = r3 * 5, s4 = r4 * 5;
    uint32_t h0 = 0, h1 = 0, h2 = 0, h3 = 0, h4 = 0;

    while (len > 0) {
        uint8_t  blk[16] = {0};
        size_t   n       = (len < 16) ? len : 16;
        uint32_t hibit   = 1u << 24;
        memcpy(blk, m, n);
        if (n < 16) { blk[n] = 1; hibit = 0; }

        h0 += (cc_ld32(blk +  0)     ) & M26;
        h1 += (cc_ld32(blk +  3) >> 2) & M26;
        h2 += (cc_ld32(blk +  6) >> 4) & M26;
        h3 += (cc_ld32(blk +  9) >> 6) & M26;
        h4 += (cc_ld32(blk + 12) >> 8) | hibit;

        uint64_t d0 = (uint64_t)h0*r0 + (uint64_t)h1*s4 + (uint64_t)h2*s3 + (uint64_t)h3*s2 + (uint64_t)h4*s1;
        uint64_t d1 = (uint64_t)h0*r1 + (uint64_t)h1*r0 + (uint64_t)h2*s4 + (uint64_t)h3*s3 + (uint64_t)h4*s2;
        uint64_t d2 = (uint64_t)h0*r2 + (uint64_t)h1*r1 + (uint64_t)h2*r0 + (uint64_t)h3*s4 + (uint64_t)h4*s3;
        uint64_t d3 = (uint64_t)h0*r3 + (uint64_t)h1*r2 + (uint64_t)h2*r1 + (uint64_t)h3*r0 + (uint64_t)h4*s4;
        uint64_t d4 = (uint64_t)h0*r4 + (uint64_t)h1*r3 + (uint64_t)h2*r2 + (uint64_t)h3*r1 + (uint64_t)h4*r0;

        uint32_t c;
        c = (uint32_t)(d0 >> 26); h0 = (uint32_t)d0 & M26; d1 += c;
        c = (uint32_t)(d1 >> 26); h1 = (uint32_t)d1 & M26; d2 += c;
        c = (uint32_t)(d2 >> 26); h2 = (uint32_t)d2 & M26; d3 += c;
        c = (uint32_t)(d3 >> 26); h3 = (uint32_t)d3 & M26; d4 += c;
        c = (uint32_t)(d4 >> 26); h4 = (uint32_t)d4 & M26;
        h0 += c * 5; c = h0 >> 26; h0 &= M26; h1 += c;

        m += n; len -= n;
    }

    uint32_t c;
    c = h1 >> 26; h1 &= M26; h2 += c;
    c = h2 >> 26; h2 &= M26; h3 += c;
    c = h3 >> 26; h3 &= M26; h4 += c;
    c = h4 >> 26; h4 &= M26; h0 += c * 5;
    c = h0 >> 26; h0 &= M26; h1 += c;

    // g = h + 5 - 2^130; select g when h >= p
    uint32_t g0 = h0 + 5;  c = g0 >> 26; g0 &= M26;
    uint32_t g1 = h1 + c;  c = g1 >> 26; g1 &= M26;
    uint32_t g2 = h2 + c;  c = g2 >> 26; g2 &= M26;
    uint32_t g3 = h3 + c;  c = g3 >> 26; g3 &= M26;
    uint32_t g4 = h4 + c - (1u << 26);
    uint32_t mask = (g4 >> 31) - 1;            // all ones when g4 is non-negative
    g0 &= mask; g1 &= mask; g2 &= mask; g3 &= mask; g4 &= mask;
    mask = ~mask;
    h0 = (h0 & mask) | g0; h1 = (h1 & mask) | g1; h2 = (h2 & mask) | g2;
    h3 = (h3 & mask) | g3; h4 = (h4 & mask) | g4;

    // h mod 2^128, then add the pad (second half of the key)
    uint32_t t0 = (h0      ) | (h1 << 26);
    uint32_t t1 = (h1 >>  6) | (h2 << 20);
    uint32_t t2 = (h2 >> 12) | (h3 << 14);
    uint32_t t3 = (h3 >> 18) | (h4 <<  8);
    uint64_t f;
    f = (uint64_t)t0 + cc_ld32(key + 16);              cc_st32(mac +  0, (uint32_t)f);
    f = (uint64_t)t1 + cc_ld32(key + 20) + (f >> 32);  cc_st32(mac +  4, (uint32_t)f);
    f = (uint64_t)t2 + cc_ld32(key + 24) + (f >> 32);  cc_st32(mac +  8, (uint32_t)f);
    f = (uint64_t)t3 + cc_ld32(key + 28) + (f >> 32);  cc_st32(mac + 12, (uint32_t)f);
}

// Build the 12-byte nonce for a packet.
static inline void crypto_make_nonce(uint8_t nonce[12], uint32_t counter, uint16_t unit, uint8_t channel) {
    memset(nonce, 0, 12);
    cc_st32(nonce, counter);
    nonce[4] = (uint8_t)unit;
    nonce[5] = (uint8_t)(unit >> 8);
    nonce[6] = channel;
}

// XOR a small (<=64 byte) buffer in place with keystream block 1.
static inline void crypto_xor(const uint8_t key[32], const uint8_t nonce[12], uint8_t *data, uint8_t len) {
    if (len == 0 || len > 64) return;
    uint8_t ks[64];
    chacha20_block(key, 1, nonce, ks);
    for (uint8_t i = 0; i < len; i++) data[i] ^= ks[i];
}

// Truncated Poly1305 tag over (aad || ciphertext || aadLen || ctLen), keyed by
// block 0 of the keystream. aadLen + ctLen must be <= 60.
static inline void crypto_tag(const uint8_t key[32], const uint8_t nonce[12],
                              const uint8_t *aad, uint8_t aadLen,
                              const uint8_t *ct, uint8_t ctLen,
                              uint8_t tag[CRYPTO_TAG_LEN]) {
    uint8_t polyKey[64];
    chacha20_block(key, 0, nonce, polyKey);
    uint8_t msg[64];
    size_t  n = 0;
    if ((size_t)aadLen + ctLen > 60) { memset(tag, 0, CRYPTO_TAG_LEN); return; }
    memcpy(msg + n, aad, aadLen); n += aadLen;
    memcpy(msg + n, ct,  ctLen);  n += ctLen;
    msg[n++] = aadLen;
    msg[n++] = ctLen;
    uint8_t mac[16];
    poly1305_mac(polyKey, msg, n, mac);
    memcpy(tag, mac, CRYPTO_TAG_LEN);
}

static inline bool crypto_tag_equal(const uint8_t *a, const uint8_t *b) {
    uint8_t d = 0;
    for (uint8_t i = 0; i < CRYPTO_TAG_LEN; i++) d |= a[i] ^ b[i];
    return d == 0;
}

#undef CC_QR
