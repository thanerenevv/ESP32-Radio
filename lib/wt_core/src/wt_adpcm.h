#pragma once
#include <stdint.h>

// IMA ADPCM, 4 bits per sample. One radio packet carries one 5 ms frame.
namespace wt {

constexpr int kSampleRate   = 8000;
constexpr int kFrameSamples = 40;
constexpr int kFrameBytes   = kFrameSamples / 2;
constexpr int kFrameMs      = 1000 * kFrameSamples / kSampleRate;

struct AdpcmState {
    int16_t pred = 0;
    uint8_t idx  = 0;   // 0..88
};
constexpr uint8_t kAdpcmMaxIdx = 88;

// `samples` must be even. The state carries over from one block to the next.
void adpcmEncode(const int16_t *in, uint8_t *out, int samples, AdpcmState &s);
void adpcmDecode(const uint8_t *in, int16_t *out, int samples, AdpcmState &s);

}  // namespace wt
