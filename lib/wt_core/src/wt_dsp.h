#pragma once
#include <stdint.h>
#include "wt_adpcm.h"

// Audio processing on 5 ms frames. Levels are in 16-bit units (full scale = 32768).
namespace wt {

class Biquad {
public:
    static Biquad highpass(float hz, float q);
    static Biquad peaking(float hz, float q, float gainDb);
    float run(float x) {
        const float y = b0_ * x + z1_;
        z1_ = b1_ * x - a1_ * y + z2_;
        z2_ = b2_ * x - a2_ * y;
        return y;
    }

private:
    float b0_ = 1, b1_ = 0, b2_ = 0, a1_ = 0, a2_ = 0, z1_ = 0, z2_ = 0;
};

float   rms(const int16_t *pcm, int n);
int16_t peak(const int16_t *pcm, int n);
int16_t softClip(float x);          // linear up to 24000, then bends towards full scale

// Follows the background noise: falls quickly, rises slowly, so speech does not drag it up.
class NoiseFloor {
public:
    void  update(float level, bool speech);
    float value() const { return floor_; }

private:
    float floor_ = 20.0f;
};

// Microphone chain: rumble filter -> noise gate -> gain -> presence EQ -> AGC -> limiter.
class MicProcessor {
public:
    explicit MicProcessor(float gainDb);

    // Call for every frame, also when not transmitting, so the filters and the noise
    // floor are settled by the time PTT is pressed. `raw` is left-justified 24-bit I2S.
    // Returns the speech level before any gain.
    float listen(const int32_t *raw);
    // Call after listen() when transmitting.
    void  produce(int16_t *out);
    // A transmission starts: fade in and mute the click of the PTT button.
    void  startTx();

    float noiseFloor() const { return floor_.value(); }

private:
    Biquad     hp1_, hp2_, presence_;
    NoiseFloor floor_;
    float buf_[kFrameSamples] = {};
    float micGain_;
    float level_ = 0;
    bool  gateOpen_ = false;
    int   gateHold_ = 0;
    float gateGain_ = 0, agcGain_ = 1, limEnv_ = 0;
    int   startupSamples_ = 0;
};

// Voice-operated transmit. Sensitivity 0 = off, 1 = low, 2 = medium, 3 = high.
class Vox {
public:
    static constexpr int      kAttackFrames = 4;     // 20 ms of sound before keying
    static constexpr uint32_t kHangMs       = 800;
    // `blocked` while our own speaker is making sound, or it would key itself.
    bool update(float level, float noiseFloor, uint8_t sensitivity, bool blocked, uint32_t nowMs);

private:
    bool     open_ = false;
    int      loud_ = 0;
    uint32_t lastLoudMs_ = 0;
};

// Hides lost frames by repeating the last pitch period with a fade.
class Concealer {
public:
    static constexpr int kMaxFrames = 8;    // silence after 40 ms
    void good(int16_t *frame);              // real frame; blends in after a loss
    void lost(int16_t *out);                // make up a frame
    void reset();

private:
    static constexpr int kHistory = 240, kMaxLag = 120;
    int     findPitch() const;
    int16_t next();
    void    remember(const int16_t *frame);
    int16_t hist_[kHistory] = {};
    int16_t cycle_[kMaxLag] = {};   // the pitch period being repeated
    int     lag_ = 0, pos_ = 0, run_ = 0;
};

// Mutes received audio below a level. 0 = always open, 9 = tightest.
class Squelch {
public:
    void process(int16_t *pcm, uint8_t setting);
    void reset() { hold_ = 0; gain_ = 0; }
    static float threshold(uint8_t setting);

private:
    int   hold_ = 0;
    float gain_ = 0;
};

// Volume 0 (mute) .. 30 in equal loudness steps of 1.5 dB; 26 is unity.
float volumeGain(uint8_t volume);

// A click-free sine, for the speaker test and the end-of-message beep.
class Tone {
public:
    void  start(float hz, uint32_t samples);   // samples == 0: until stop()
    void  stop();
    bool  playing() const { return on_ || env_ > 0; }
    float next();                              // -1..1

private:
    float    phase_ = 0, step_ = 0, env_ = 0;
    uint32_t left_ = 0;
    bool     on_ = false, endless_ = false;
};

// Bars for a level meter, 3.5 dB each, so speech moves the whole meter.
uint8_t meterBars(uint16_t peak, uint8_t bars);

}  // namespace wt
