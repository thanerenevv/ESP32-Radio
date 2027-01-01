#include "wt_adpcm.h"

namespace wt {
namespace {

const int16_t kStep[kAdpcmMaxIdx + 1] = {
    7,8,9,10,11,12,13,14,16,17,19,21,23,25,28,31,34,37,41,45,50,55,60,
    66,73,80,88,97,107,118,130,143,157,173,190,209,230,253,279,307,337,
    371,408,449,494,544,598,658,724,796,876,963,1060,1166,1282,1411,1552,
    1707,1878,2066,2272,2499,2749,3024,3327,3660,4026,4428,4871,5358,
    5894,6484,7132,7845,8630,9493,10442,11487,12635,13899,15289,16818,
    18500,20350,22385,24623,27086,29794,32767
};
const int8_t kIndex[8] = {-1, -1, -1, -1, 2, 4, 6, 8};

// Shared by both directions, so encoder and decoder can never drift apart.
int16_t advance(uint8_t code, AdpcmState &s) {
    const int32_t step = kStep[s.idx];
    int32_t diff = step >> 3;
    if (code & 4) diff += step;
    if (code & 2) diff += step >> 1;
    if (code & 1) diff += step >> 2;

    int32_t p = s.pred + ((code & 8) ? -diff : diff);
    if (p > 32767)  p = 32767;
    if (p < -32768) p = -32768;
    s.pred = (int16_t)p;

    int i = s.idx + kIndex[code & 7];
    if (i < 0) i = 0;
    if (i > kAdpcmMaxIdx) i = kAdpcmMaxIdx;
    s.idx = (uint8_t)i;
    return s.pred;
}

uint8_t encodeSample(int16_t sample, AdpcmState &s) {
    int32_t step = kStep[s.idx];
    int32_t diff = (int32_t)sample - s.pred;
    uint8_t code = 0;
    if (diff < 0)     { code = 8; diff = -diff; }
    if (diff >= step) { code |= 4; diff -= step; }
    step >>= 1;
    if (diff >= step) { code |= 2; diff -= step; }
    step >>= 1;
    if (diff >= step) { code |= 1; }
    advance(code, s);
    return code;
}

}  // namespace

void adpcmEncode(const int16_t *in, uint8_t *out, int samples, AdpcmState &s) {
    for (int i = 0; i < samples; i += 2) {
        const uint8_t lo = encodeSample(in[i], s);
        const uint8_t hi = encodeSample(in[i + 1], s);
        out[i / 2] = (uint8_t)(lo | (hi << 4));
    }
}

void adpcmDecode(const uint8_t *in, int16_t *out, int samples, AdpcmState &s) {
    if (s.idx > kAdpcmMaxIdx) s.idx = kAdpcmMaxIdx;   // never index past the table
    for (int i = 0; i < samples; i += 2) {
        out[i]     = advance(in[i / 2] & 0x0F, s);
        out[i + 1] = advance(in[i / 2] >> 4, s);
    }
}

}  // namespace wt
