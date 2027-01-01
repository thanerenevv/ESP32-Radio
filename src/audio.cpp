#include <driver/i2s.h>
#include <esp_timer.h>
#include <math.h>
#include "app.h"
#include "wt_dsp.h"
#include "wt_playout.h"

using namespace wt;

namespace {

constexpr i2s_port_t kSpeaker = I2S_NUM_0;
constexpr i2s_port_t kMic     = I2S_NUM_1;

void raisePeak(std::atomic<uint16_t> &slot, const int16_t *pcm) {
    const uint16_t p = (uint16_t)peak(pcm, kFrameSamples);
    if (p > slot) slot = p;       // the ui task reads it and resets it to 0
}

void installI2s(i2s_port_t port, i2s_mode_t dir, i2s_bits_per_sample_t bits,
                i2s_channel_fmt_t fmt, int bclk, int ws, int out, int in) {
    i2s_config_t cfg = {};
    cfg.mode                 = (i2s_mode_t)(I2S_MODE_MASTER | dir);
    cfg.sample_rate          = kSampleRate;
    cfg.bits_per_sample      = bits;
    cfg.channel_format       = fmt;
    cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
    cfg.intr_alloc_flags     = ESP_INTR_FLAG_LEVEL1;
    cfg.dma_buf_count        = 4;
    cfg.dma_buf_len          = kFrameSamples;
    cfg.tx_desc_auto_clear   = true;      // silence, not a stutter, when we have nothing to play
    ESP_ERROR_CHECK(i2s_driver_install(port, &cfg, 0, nullptr));

    i2s_pin_config_t pins = {};
    // Must be set: 0 does not mean "unused", it puts the master clock on GPIO0, the BOOT pin.
    pins.mck_io_num   = I2S_PIN_NO_CHANGE;
    pins.bck_io_num   = bclk;
    pins.ws_io_num    = ws;
    pins.data_out_num = out;
    pins.data_in_num  = in;
    ESP_ERROR_CHECK(i2s_set_pin(port, &pins));
}

}  // namespace

void audioBegin() {
    // Stereo with the same signal on both sides. In 16-bit mono the ESP32 swaps every pair of
    // samples, and this also works however the amplifier's channel select is wired.
    installI2s(kSpeaker, I2S_MODE_TX, I2S_BITS_PER_SAMPLE_16BIT, I2S_CHANNEL_FMT_RIGHT_LEFT,
               SPK_BCLK_PIN, SPK_WS_PIN, SPK_DATA_PIN, I2S_PIN_NO_CHANGE);
    // The INMP441 needs 32 clocks per sample and a clock of at least 500 kHz. 16-bit mode
    // gives it half of both.
    installI2s(kMic, I2S_MODE_RX, I2S_BITS_PER_SAMPLE_32BIT, I2S_CHANNEL_FMT_ONLY_LEFT,
               MIC_SCK_PIN, MIC_WS_PIN, I2S_PIN_NO_CHANGE, MIC_SD_PIN);
}

// ---- Microphone --------------------------------------------------------------------

void micTask(void *) {
    static MicProcessor mic(MIC_GAIN_DB);
    static int32_t      raw[kFrameSamples];
    Vox            vox;
    AdpcmState     codec;
    bool           wasTx   = false;
    const uint32_t startMs = millis();

    for (;;) {
        // Read all the time, not just while transmitting: VOX needs it, and otherwise the
        // first thing sent would be left over from the previous transmission.
        size_t got = 0;
        if (i2s_read(kMic, raw, sizeof(raw), &got, portMAX_DELAY) != ESP_OK || got != sizeof(raw)) {
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }
        const float    level = mic.listen(raw);
        const uint32_t now   = millis();
        const bool     tx    = g.txRequest;

        const bool warmingUp    = now - startMs < 1500;      // the microphone starts up silent
        const bool speakerNoise = !tx && now - g.speakerMs < 250;
        g.voxOpen = vox.update(level, mic.noiseFloor(), g.vox, warmingUp || speakerNoise, now);

        if (!tx) { wasTx = false; continue; }
        if (!wasTx) {
            wasTx = true;
            codec = AdpcmState();
            mic.startTx();
        }

        int16_t pcm[kFrameSamples];
        mic.produce(pcm);
        raisePeak(g.micPeak, pcm);

        VoiceFrame f;
        f.pred = codec.pred;
        f.idx  = codec.idx;
        adpcmEncode(pcm, f.data, kFrameSamples, codec);
        xQueueSend(txQueue, &f, 0);
        if (g.sidetone) {
            f.kind = FrameKind::Sidetone;
            xQueueSend(speakerQueue, &f, 0);
        }
    }
}

// ---- Speaker -----------------------------------------------------------------------

namespace {

class Speaker {
public:
    [[noreturn]] void run();

private:
    void write(const int16_t *mono);
    void updateTone(bool talking, bool testing);
    void writeTone();
    void writeSidetone(const VoiceFrame &f);
    void playNext();
    TickType_t patience() const;

    int64_t spareUs() const { return dryUs_ - esp_timer_get_time(); }

    Playout   playout_;
    Concealer conceal_;
    Squelch   squelch_;
    Tone      tone_;
    enum class ToneUse : uint8_t { None, Test, Beep1, Beep2 } toneUse_ = ToneUse::None;
    bool      sidetoneOn_ = false, wasBuffering_ = false;
    int64_t   dryUs_ = 0;            // when the DMA buffers run out of audio
    int64_t   bufferingSinceUs_ = 0;
};

// Blocks while the DMA buffers are full, which is what paces this task.
void Speaker::write(const int16_t *mono) {
    int16_t stereo[2 * kFrameSamples];
    for (int i = 0; i < kFrameSamples; i++) stereo[2 * i] = stereo[2 * i + 1] = mono[i];
    size_t done = 0;
    i2s_write(kSpeaker, stereo, sizeof(stereo), &done, portMAX_DELAY);
    const int64_t now = esp_timer_get_time();
    dryUs_ = (dryUs_ > now ? dryUs_ : now) + kFrameMs * 1000;
    g.speakerMs = millis();
}

void Speaker::updateTone(bool talking, bool testing) {
    constexpr uint32_t kNote = kSampleRate * 70 / 1000;
    const bool beeping = toneUse_ == ToneUse::Beep1 || toneUse_ == ToneUse::Beep2;

    if (testing && toneUse_ != ToneUse::Test) {
        tone_.start(1000, 0);
        toneUse_ = ToneUse::Test;
    } else if ((!testing && toneUse_ == ToneUse::Test) ||
               (beeping && (talking || playout_.buffering()))) {   // speech goes first
        tone_.stop();
        toneUse_ = ToneUse::None;
    } else if (toneUse_ == ToneUse::Beep1 && !tone_.playing()) {
        tone_.start(880, kNote);
        toneUse_ = ToneUse::Beep2;
    } else if (toneUse_ == ToneUse::Beep2 && !tone_.playing()) {
        toneUse_ = ToneUse::None;
    }
}

void Speaker::writeTone() {
    const float gain = 7000.0f * volumeGain(g.volume);
    int16_t pcm[kFrameSamples];
    for (int16_t &s : pcm) s = softClip(tone_.next() * gain);
    write(pcm);
}

void Speaker::writeSidetone(const VoiceFrame &f) {
    static const float level = powf(10.0f, SIDETONE_DB / 20.0f);
    int16_t pcm[kFrameSamples] = {};
    if (!sidetoneOn_) { sidetoneOn_ = true; write(pcm); }   // a little slack against gaps
    AdpcmState st{f.pred, f.idx};
    adpcmDecode(f.data, pcm, kFrameSamples, st);
    const float gain = level * volumeGain(g.volume);
    for (int16_t &s : pcm) s = softClip(s * gain);
    write(pcm);
}

// How long to wait for the next packet before something has to be played.
TickType_t Speaker::patience() const {
    if (tone_.playing() || g.speakerTest || playout_.ready()) return 0;
    if (playout_.idle()) return pdMS_TO_TICKS(20);
    const int64_t us = playout_.buffering()
        ? bufferingSinceUs_ + (Playout::kPrebuffer + 1) * kFrameMs * 1000 - esp_timer_get_time()
        : spareUs() - 6000;
    return us <= 0 ? 0 : pdMS_TO_TICKS(us / 1000) + 1;
}

void Speaker::playNext() {
    const bool buffering = playout_.buffering();
    if (buffering && !wasBuffering_) bufferingSinceUs_ = esp_timer_get_time();
    wasBuffering_ = buffering;

    const bool mustDecide = buffering
        ? esp_timer_get_time() - bufferingSinceUs_ >= (Playout::kPrebuffer + 1) * kFrameMs * 1000
        : spareUs() <= 6000;

    VoiceFrame f;
    int16_t    pcm[kFrameSamples];
    switch (playout_.next(mustDecide, f)) {
        case Playout::Action::Wait:
            return;
        case Playout::Action::Play: {
            AdpcmState st{f.pred, f.idx};
            adpcmDecode(f.data, pcm, kFrameSamples, st);
            conceal_.good(pcm);
            break;
        }
        case Playout::Action::Conceal:
            conceal_.lost(pcm);
            break;
        case Playout::Action::Ended:
            if (g.beep) {
                tone_.start(1175, kSampleRate * 70 / 1000);
                toneUse_ = ToneUse::Beep1;
            }
            conceal_.reset();
            squelch_.reset();
            return;
        case Playout::Action::Lost:
            conceal_.reset();
            squelch_.reset();
            return;
    }
    squelch_.process(pcm, g.squelch);
    raisePeak(g.speakerPeak, pcm);
    const float gain = volumeGain(g.volume);
    for (int16_t &s : pcm) s = softClip(s * gain);
    write(pcm);
}

void Speaker::run() {
    for (;;) {
        const bool talking = g.txRequest, testing = g.speakerTest;
        VoiceFrame f;
        TickType_t wait = patience();
        while (xQueueReceive(speakerQueue, &f, wait) == pdTRUE) {
            wait = 0;
            if (f.kind == FrameKind::Sidetone) { if (talking) writeSidetone(f); }
            else if (!talking && !testing)     playout_.push(f);
        }

        if (talking || testing) {
            playout_.reset();
            conceal_.reset();
            squelch_.reset();
        }
        if (!talking) sidetoneOn_ = false;

        updateTone(talking, testing);
        if (tone_.playing()) writeTone();
        else if (toneUse_ == ToneUse::None) playNext();
    }
}

}  // namespace

void speakerTask(void *) {
    static Speaker speaker;
    speaker.run();
}
