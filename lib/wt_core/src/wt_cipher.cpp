#include "wt_cipher.h"
#include <string.h>

namespace wt {
namespace {

inline uint32_t rotl32(uint32_t x, int n) { return (x << n) | (x >> (32 - n)); }
inline uint64_t rotl64(uint64_t x, int n) { return (x << n) | (x >> (64 - n)); }

inline uint32_t load32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
inline uint64_t load64(const uint8_t *p) {
    return (uint64_t)load32(p) | ((uint64_t)load32(p + 4) << 32);
}

inline void quarter(uint32_t &a, uint32_t &b, uint32_t &c, uint32_t &d) {
    a += b; d ^= a; d = rotl32(d, 16);
    c += d; b ^= c; b = rotl32(b, 12);
    a += b; d ^= a; d = rotl32(d, 8);
    c += d; b ^= c; b = rotl32(b, 7);
}

inline void sipRound(uint64_t v[4]) {
    v[0] += v[1]; v[1] = rotl64(v[1], 13); v[1] ^= v[0]; v[0] = rotl64(v[0], 32);
    v[2] += v[3]; v[3] = rotl64(v[3], 16); v[3] ^= v[2];
    v[0] += v[3]; v[3] = rotl64(v[3], 21); v[3] ^= v[0];
    v[2] += v[1]; v[1] = rotl64(v[1], 17); v[1] ^= v[2]; v[2] = rotl64(v[2], 32);
}

}  // namespace

void chacha20Block(const uint8_t key[32], uint32_t counter,
                   const uint8_t nonce[12], uint8_t out[64]) {
    uint32_t s[16] = {0x61707865, 0x3320646e, 0x79622d32, 0x6b206574};
    for (int i = 0; i < 8; i++) s[4 + i] = load32(key + 4 * i);
    s[12] = counter;
    for (int i = 0; i < 3; i++) s[13 + i] = load32(nonce + 4 * i);

    uint32_t w[16];
    memcpy(w, s, sizeof(w));
    for (int i = 0; i < 10; i++) {
        quarter(w[0], w[4], w[8],  w[12]);
        quarter(w[1], w[5], w[9],  w[13]);
        quarter(w[2], w[6], w[10], w[14]);
        quarter(w[3], w[7], w[11], w[15]);
        quarter(w[0], w[5], w[10], w[15]);
        quarter(w[1], w[6], w[11], w[12]);
        quarter(w[2], w[7], w[8],  w[13]);
        quarter(w[3], w[4], w[9],  w[14]);
    }
    for (int i = 0; i < 16; i++) {
        const uint32_t v = w[i] + s[i];
        out[4 * i]     = (uint8_t)v;
        out[4 * i + 1] = (uint8_t)(v >> 8);
        out[4 * i + 2] = (uint8_t)(v >> 16);
        out[4 * i + 3] = (uint8_t)(v >> 24);
    }
}

uint64_t siphash24(const uint8_t key[16], const uint8_t *data, size_t len) {
    const uint64_t k0 = load64(key), k1 = load64(key + 8);
    uint64_t v[4] = {k0 ^ 0x736f6d6570736575ULL, k1 ^ 0x646f72616e646f6dULL,
                     k0 ^ 0x6c7967656e657261ULL, k1 ^ 0x7465646279746573ULL};
    const size_t whole = len & ~(size_t)7;
    for (size_t i = 0; i < whole; i += 8) {
        const uint64_t m = load64(data + i);
        v[3] ^= m; sipRound(v); sipRound(v); v[0] ^= m;
    }
    uint64_t last = (uint64_t)(len & 0xFF) << 56;
    for (size_t i = whole; i < len; i++) last |= (uint64_t)data[i] << (8 * (i - whole));
    v[3] ^= last; sipRound(v); sipRound(v); v[0] ^= last;
    v[2] ^= 0xFF;
    for (int i = 0; i < 4; i++) sipRound(v);
    return v[0] ^ v[1] ^ v[2] ^ v[3];
}

}  // namespace wt
