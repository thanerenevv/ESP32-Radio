#pragma once
#include <stddef.h>
#include <stdint.h>

namespace wt {

// One 64-byte ChaCha20 keystream block (RFC 8439, section 2.3).
void chacha20Block(const uint8_t key[32], uint32_t counter,
                   const uint8_t nonce[12], uint8_t out[64]);

// SipHash-2-4: a keyed 64-bit hash whose output can safely be truncated.
uint64_t siphash24(const uint8_t key[16], const uint8_t *data, size_t len);

}  // namespace wt
