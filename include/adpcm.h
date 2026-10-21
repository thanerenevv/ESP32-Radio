#pragma once
#include <stdint.h>

// IMA ADPCM codec, 4 bits per 16-bit sample. No hardware dependencies so it can
// be unit-tested on the host (see test/test_native).

static const int16_t ADPCM_STEP_TABLE[89] = {
    7,8,9,10,11,12,13,14,16,17,19,21,23,25,28,31,34,37,41,45,50,55,60,
    66,73,80,88,97,107,118,130,143,157,173,190,209,230,253,279,307,337,
    371,408,449,494,544,598,658,724,796,876,963,1060,1166,1282,1411,1552,
    1707,1878,2066,2272,2499,2749,3024,3327,3660,4026,4428,4871,5358,
    5894,6484,7132,7845,8630,9493,10442,11487,12635,13899,15289,16818,
    18500,20350,22385,24623,27086,29794,32767
};

static const int8_t ADPCM_INDEX_TABLE[16] = {
    -1,-1,-1,-1,2,4,6,8,-1,-1,-1,-1,2,4,6,8
};

struct AdpcmState { int16_t pred; int8_t idx; };

// The state comes off the air in the packet header; never index the step table
// with it unchecked.
static inline AdpcmState adpcm_sanitize(int16_t pred, int8_t idx) {
    AdpcmState s;
    s.pred = pred;
    s.idx  = (idx < 0) ? 0 : (idx > 88) ? 88 : idx;
    return s;
}

static inline uint8_t adpcm_encode_sample(int16_t sample, AdpcmState &s) {
    int16_t step  = ADPCM_STEP_TABLE[s.idx];
    int32_t diff  = (int32_t)sample - s.pred;
    uint8_t code  = 0;
    if (diff < 0) { code = 8; diff = -diff; }
    if (diff >= step)        { code |= 4; diff -= step; }
    if (diff >= (step >> 1)) { code |= 2; diff -= (step >> 1); }
    if (diff >= (step >> 2)) { code |= 1; }
    int32_t diffq = step >> 3;
    if (code & 4) diffq += step;
    if (code & 2) diffq += step >> 1;
    if (code & 1) diffq += step >> 2;
    int32_t np = s.pred + ((code & 8) ? -diffq : diffq);
    s.pred = (int16_t)((np > 32767) ? 32767 : (np < -32768) ? -32768 : np);
    int8_t ni = s.idx + ADPCM_INDEX_TABLE[code & 0x7];
    s.idx = (ni < 0) ? 0 : (ni > 88) ? 88 : ni;
    return code & 0xF;
}

static inline int16_t adpcm_decode_sample(uint8_t code, AdpcmState &s) {
    int16_t step  = ADPCM_STEP_TABLE[s.idx];
    int32_t diffq = step >> 3;
    if (code & 4) diffq += step;
    if (code & 2) diffq += step >> 1;
    if (code & 1) diffq += step >> 2;
    int32_t np = s.pred + ((code & 8) ? -diffq : diffq);
    s.pred = (int16_t)((np > 32767) ? 32767 : (np < -32768) ? -32768 : np);
    int8_t ni = s.idx + ADPCM_INDEX_TABLE[code & 0x7];
    s.idx = (ni < 0) ? 0 : (ni > 88) ? 88 : ni;
    return s.pred;
}

// `samples` must be even: two samples per byte, low nibble first.
static inline void adpcm_encode_block(const int16_t *in, uint8_t *out, uint16_t samples, AdpcmState &s) {
    uint16_t pairs = samples >> 1;
    for (uint16_t i = 0; i < pairs; i++) {
        uint8_t lo = adpcm_encode_sample(in[i*2],   s);
        uint8_t hi = adpcm_encode_sample(in[i*2+1], s);
        out[i] = lo | (hi << 4);
    }
}

static inline void adpcm_decode_block(const uint8_t *in, int16_t *out, uint16_t bytes, AdpcmState &s) {
    for (uint16_t i = 0; i < bytes; i++) {
        out[i*2]   = adpcm_decode_sample(in[i] & 0xF, s);
        out[i*2+1] = adpcm_decode_sample(in[i] >> 4,  s);
    }
}

// Fade the last decoded level toward zero (packet-loss concealment).
static inline void adpcm_conceal_block(int16_t *out, uint16_t count, AdpcmState &s, uint8_t decayShift) {
    for (uint16_t i = 0; i < count; i++) {
        s.pred = (int16_t)(((int32_t)s.pred * (32 - decayShift)) >> 5);
        out[i] = s.pred;
    }
}
