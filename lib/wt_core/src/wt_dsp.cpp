#include "wt_dsp.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

namespace wt {
namespace {

constexpr float kPi = 3.14159265f;

constexpr float kGateMinLevel   = 10.0f;   // never treat less than this as speech
constexpr float kGateOpenRatio  = 3.0f;    // speech must stand this far above the noise
constexpr float kGateCloseRatio = 2.0f;
constexpr int   kGateHoldFrames = 40;      // 200 ms, longer than the gaps between words
constexpr float kGateClosedGain = 0.06f;   // -24 dB: quiet, but not dead silence

constexpr float kAgcTarget = 5000.0f;      // rms, about -16 dBFS
constexpr float kAgcMax    = 8.0f;
constexpr float kAgcMin    = 0.1f;
constexpr float kLimit     = 28000.0f;

constexpr int kStartMute = 160;            // 20 ms, hides the PTT click
constexpr int kStartFade = 80;

float clampf(float x, float lo, float hi) { return x < lo ? lo : x > hi ? hi : x; }

}  // namespace

// RBJ audio EQ cookbook.
Biquad Biquad::highpass(float hz, float q) {
    const float w = 2 * kPi * hz / kSampleRate, c = cosf(w), a = sinf(w) / (2 * q);
    Biquad f;
    f.b0_ = (1 + c) / 2 / (1 + a);
    f.b1_ = -(1 + c) / (1 + a);
    f.b2_ = f.b0_;
    f.a1_ = -2 * c / (1 + a);
    f.a2_ = (1 - a) / (1 + a);
    return f;
}

Biquad Biquad::peaking(float hz, float q, float gainDb) {
    const float w = 2 * kPi * hz / kSampleRate, c = cosf(w), al = sinf(w) / (2 * q);
    const float A = powf(10.0f, gainDb / 40.0f), a0 = 1 + al / A;
    Biquad f;
    f.b0_ = (1 + al * A) / a0;
    f.b1_ = -2 * c / a0;
    f.b2_ = (1 - al * A) / a0;
    f.a1_ = f.b1_;
    f.a2_ = (1 - al / A) / a0;
    return f;
}

float rms(const int16_t *pcm, int n) {
    float e = 0;
    for (int i = 0; i < n; i++) e += (float)pcm[i] * pcm[i];
    return sqrtf(e / n);
}

int16_t peak(const int16_t *pcm, int n) {
    int p = 0;
    for (int i = 0; i < n; i++) {
        const int a = abs((int)pcm[i]);
        if (a > p) p = a;
    }
    return (int16_t)(p > 32767 ? 32767 : p);
}

int16_t softClip(float x) {
    constexpr float knee = 24000.0f, room = 32767.0f - knee;
    const float a = fabsf(x);
    if (a <= knee) return (int16_t)x;
    const float over = (a - knee) / room;
    const float y = knee + room * over / (1 + over);
    return (int16_t)(x < 0 ? -y : y);
}

void NoiseFloor::update(float level, bool speech) {
    if (level < floor_) floor_ += (level - floor_) * 0.05f;
    else                floor_ *= speech ? 1.0005f : 1.01f;   // per 5 ms frame
    floor_ = clampf(floor_, 1.0f, 3000.0f);
}

MicProcessor::MicProcessor(float gainDb)
    // Two sections with these Q values make one 4th-order Butterworth filter.
    : hp1_(Biquad::highpass(150, 0.541f)), hp2_(Biquad::highpass(150, 1.307f)),
      presence_(Biquad::peaking(2400, 0.8f, 5.0f)),
      micGain_(powf(10.0f, gainDb / 20.0f)) {}

float MicProcessor::listen(const int32_t *raw) {
    float e = 0;
    for (int i = 0; i < kFrameSamples; i++) {
        const float x = hp2_.run(hp1_.run((float)raw[i] * (1.0f / 65536.0f)));
        buf_[i] = x;
        e += x * x;
    }
    level_ = sqrtf(e / kFrameSamples);

    const float noise = floor_.value();
    const float ratio = gateOpen_ ? kGateCloseRatio : kGateOpenRatio;
    if (level_ > fmaxf(kGateMinLevel, noise * ratio)) {
        gateOpen_ = true;
        gateHold_ = kGateHoldFrames;
    } else if (gateHold_ > 0) {
        gateHold_--;
    } else {
        gateOpen_ = false;
    }
    floor_.update(level_, gateOpen_);
    return level_;
}

void MicProcessor::startTx() {
    startupSamples_ = kStartMute + kStartFade;
    agcGain_ = 1;
    limEnv_ = 0;
    gateGain_ = gateOpen_ ? 1.0f : kGateClosedGain;
}

void MicProcessor::produce(int16_t *out) {
    // The gate sits before the AGC, and the AGC only adapts on speech. The other way round
    // the AGC turns the background up until the gate never closes.
    const float gateTarget = gateOpen_ ? 1.0f : kGateClosedGain;
    const float gateStep   = gateOpen_ ? 1.0f / 32 : -1.0f / 400;

    float agcTarget = agcGain_;
    if (gateOpen_ && gateHold_ == kGateHoldFrames) {
        const float want = clampf(kAgcTarget / fmaxf(level_ * micGain_, 1.0f), kAgcMin, kAgcMax);
        agcTarget += (want - agcGain_) * (want < agcGain_ ? 0.25f : 0.02f);
    }
    const float agcStep = (agcTarget - agcGain_) / kFrameSamples;   // no zipper noise

    for (int i = 0; i < kFrameSamples; i++) {
        gateGain_ += gateStep;
        if (gateStep > 0 ? gateGain_ > gateTarget : gateGain_ < gateTarget) gateGain_ = gateTarget;
        agcGain_ += agcStep;

        float x = presence_.run(buf_[i] * micGain_) * gateGain_ * agcGain_;

        const float a = fabsf(x);
        limEnv_ = a > limEnv_ ? a : limEnv_ * 0.998f;
        if (limEnv_ > kLimit) x *= kLimit / limEnv_;

        if (startupSamples_ > 0) {
            x *= startupSamples_ > kStartFade ? 0.0f : 1.0f - (float)startupSamples_ / kStartFade;
            startupSamples_--;
        }
        out[i] = (int16_t)x;
    }
}

bool Vox::update(float level, float noiseFloor, uint8_t sensitivity, bool blocked, uint32_t nowMs) {
    if (sensitivity == 0 || blocked) { open_ = false; loud_ = 0; return false; }
    static const float kMin[3]   = {400, 150, 60};
    static const float kRatio[3] = {6, 5, 4};
    const int s = sensitivity > 3 ? 2 : sensitivity - 1;
    const float openAt = fmaxf(kMin[s], noiseFloor * kRatio[s]);

    if (level > (open_ ? openAt * 0.5f : openAt)) {
        if (loud_ < kAttackFrames) loud_++;
        if (loud_ == kAttackFrames) open_ = true;
        lastLoudMs_ = nowMs;
    } else {
        loud_ = 0;
        if (open_ && nowMs - lastLoudMs_ >= kHangMs) open_ = false;
    }
    return open_;
}

// ---- Loss concealment --------------------------------------------------------------

void Concealer::reset() {
    memset(hist_, 0, sizeof(hist_));
    run_ = 0;
}

// The lag (67..400 Hz) at which the recent signal best repeats itself.
int Concealer::findPitch() const {
    constexpr int kWin = 80, kMin = 20;
    const int16_t *x = hist_ + kHistory - kWin;
    int   best = kMin;
    float bestScore = -1;
    for (int lag = kMin; lag <= kMaxLag; lag++) {
        float num = 0, den = 1;
        for (int i = 0; i < kWin; i++) {
            num += (float)x[i] * x[i - lag];
            den += (float)x[i - lag] * x[i - lag];
        }
        if (num <= 0) continue;
        const float score = num * num / den;
        if (score > bestScore * 1.02f) { bestScore = score; best = lag; }   // prefer short lags
    }
    return best;
}

int16_t Concealer::next() {
    const int16_t s = cycle_[pos_];
    if (++pos_ >= lag_) pos_ = 0;
    return s;
}

void Concealer::remember(const int16_t *frame) {
    memmove(hist_, hist_ + kFrameSamples, (kHistory - kFrameSamples) * sizeof(int16_t));
    memcpy(hist_ + kHistory - kFrameSamples, frame, kFrameSamples * sizeof(int16_t));
}

void Concealer::lost(int16_t *out) {
    if (run_ == 0) {
        lag_ = findPitch();
        pos_ = 0;
        memcpy(cycle_, hist_ + kHistory - lag_, lag_ * sizeof(int16_t));
    }
    for (int i = 0; i < kFrameSamples; i++) out[i] = next();
    // The made-up frame goes into the history too. Leaving it out would put a jump in there
    // and spoil the next repair if another frame is lost soon after.
    remember(out);
    for (int i = 0; i < kFrameSamples; i++) {
        const float t = run_ + (float)i / kFrameSamples;      // in frames
        out[i] = t >= kMaxFrames ? 0 : (int16_t)(out[i] * (1.0f - t / kMaxFrames));
    }
    run_++;
}

void Concealer::good(int16_t *frame) {
    if (run_ > 0) {
        constexpr int kBlend = 24;
        const float g = run_ >= kMaxFrames ? 0.0f : 1.0f - (float)run_ / kMaxFrames;
        for (int i = 0; i < kBlend; i++) {
            const float w = (float)(i + 1) / (kBlend + 1);
            frame[i] = (int16_t)(frame[i] * w + next() * g * (1 - w));
        }
        run_ = 0;
    }
    remember(frame);
}

// ---- Playback ----------------------------------------------------------------------

float Squelch::threshold(uint8_t setting) {
    return setting == 0 ? 0.0f : 40.0f * powf(1.6f, setting > 9 ? 9 : setting);
}

void Squelch::process(int16_t *pcm, uint8_t setting) {
    constexpr int kHoldFrames = 60;   // 300 ms, so words are not chopped up
    if (setting == 0 || rms(pcm, kFrameSamples) >= threshold(setting)) hold_ = kHoldFrames;
    else if (hold_ > 0) hold_--;
    const float target = hold_ > 0 ? 1.0f : 0.0f;
    const float step   = target > gain_ ? 1.0f / 16 : -1.0f / 80;
    for (int i = 0; i < kFrameSamples; i++) {
        if (gain_ != target) {
            gain_ += step;
            if (step > 0 ? gain_ > target : gain_ < target) gain_ = target;
        }
        pcm[i] = (int16_t)(pcm[i] * gain_);
    }
}

float volumeGain(uint8_t volume) {
    return volume == 0 ? 0.0f : powf(10.0f, ((int)volume - 26) * 1.5f / 20.0f);
}

void Tone::start(float hz, uint32_t samples) {
    step_    = 2 * kPi * hz / kSampleRate;
    left_    = samples;
    endless_ = samples == 0;
    on_      = true;
}

void Tone::stop() { on_ = false; }

float Tone::next() {
    constexpr float kRamp = 1.0f / 40;   // 5 ms
    if (on_ && !endless_) {
        if (left_ == 0) on_ = false; else left_--;
    }
    env_ = clampf(env_ + (on_ ? kRamp : -kRamp), 0, 1);
    if (env_ == 0) { phase_ = 0; return 0; }
    phase_ += step_;
    if (phase_ > 2 * kPi) phase_ -= 2 * kPi;
    return sinf(phase_) * env_;
}

uint8_t meterBars(uint16_t peak, uint8_t bars) {
    if (peak == 0) return 0;
    const float b = bars + 20.0f * log10f(peak / 32768.0f) / 3.5f;
    return b <= 0 ? 0 : b >= bars ? bars : (uint8_t)(b + 0.5f);
}

}  // namespace wt
