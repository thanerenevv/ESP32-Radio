#pragma once
#include <stdint.h>
#include <string.h>
#include "crypto.h"

// Over-the-air packet. Hardware independent so it can be unit-tested on the host.
//
//   typeLen   type in bits 7..5, data length in bits 4..0
//   nonce     per-packet counter (clear); also the ChaCha20 nonce and loss counter
//   unit      16-bit sender ID (clear); keeps the keystreams of different units apart
//   adpcmPred/adpcmIdx  encoder state *before* this packet, so every packet decodes
//             on its own — loss, squelch and late joins never desync the decoder
//   tag       truncated Poly1305 over the 10 header bytes + the ciphertext
//   data      ADPCM payload, encrypted in place when encryption is on
static constexpr uint8_t PKT_AUDIO = 1;
static constexpr uint8_t PKT_END   = 2;

static constexpr uint8_t PACKET_SIZE     = 32;
static constexpr uint8_t PACKET_HDR_LEN  = 10;                 // bytes covered as AAD
static constexpr uint8_t PACKET_DATA_MAX = PACKET_SIZE - PACKET_HDR_LEN - CRYPTO_TAG_LEN;   // 18

struct __attribute__((packed)) Packet {
    uint8_t  typeLen;
    uint32_t nonce;
    uint16_t unit;
    int16_t  adpcmPred;
    int8_t   adpcmIdx;
    uint8_t  tag[CRYPTO_TAG_LEN];
    uint8_t  data[PACKET_DATA_MAX];
};
static_assert(sizeof(Packet) == PACKET_SIZE, "Packet size mismatch");
static_assert(__builtin_offsetof(Packet, tag) == PACKET_HDR_LEN, "tag must follow the header");

static inline uint8_t pkt_type(const Packet &p) { return p.typeLen >> 5; }
static inline uint8_t pkt_len (const Packet &p) { return p.typeLen & 0x1F; }
static inline uint8_t pkt_make_typelen(uint8_t type, uint8_t len) { return (uint8_t)((type << 5) | (len & 0x1F)); }

// Encrypt p.data (when `encrypt`) and write the tag. Header and length must be filled in.
static inline void packet_seal(Packet &p, const uint8_t key[32], bool encrypt, uint8_t channel) {
    uint8_t n[12];
    crypto_make_nonce(n, p.nonce, p.unit, channel);
    uint8_t len = pkt_len(p);
    if (len > PACKET_DATA_MAX) len = PACKET_DATA_MAX;
    if (encrypt) crypto_xor(key, n, p.data, len);
    crypto_tag(key, n, (const uint8_t *)&p, PACKET_HDR_LEN, p.data, len, p.tag);
}

// Verify the tag, then decrypt p.data in place. Returns false for any packet that
// is malformed, corrupted, from a different key/channel, or tampered with.
static inline bool packet_open(Packet &p, const uint8_t key[32], bool encrypt, uint8_t channel) {
    uint8_t type = pkt_type(p), len = pkt_len(p);
    if ((type != PKT_AUDIO && type != PKT_END) || len > PACKET_DATA_MAX) return false;
    if (type == PKT_AUDIO && len == 0) return false;
    uint8_t n[12];
    crypto_make_nonce(n, p.nonce, p.unit, channel);
    uint8_t want[CRYPTO_TAG_LEN];
    crypto_tag(key, n, (const uint8_t *)&p, PACKET_HDR_LEN, p.data, len, want);
    if (!crypto_tag_equal(want, p.tag)) return false;
    if (encrypt) crypto_xor(key, n, p.data, len);
    return true;
}
