#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <RF24.h>
#include <Adafruit_GFX.h>
#include <Preferences.h>
#include <driver/i2s.h>
#include <esp_adc_cal.h>
#include <esp_sleep.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <atomic>
#include <cstring>
#include "config.h"
#include "adpcm.h"
#include "crypto.h"
#include "packet.h"

#if OLED_DRIVER_SH1106
  #include <Adafruit_SH110X.h>
  typedef Adafruit_SH1106G OledDisplay;
  #define OLED_WHITE SH110X_WHITE
  #define OLED_BLACK SH110X_BLACK
#else
  #include <Adafruit_SSD1306.h>
  typedef Adafruit_SSD1306 OledDisplay;
  #define OLED_WHITE SSD1306_WHITE
  #define OLED_BLACK SSD1306_BLACK
#endif

// ---- Compile-time consistency between config.h and the wire format ----
static_assert(NRF_PAYLOAD_SIZE == PACKET_SIZE, "NRF_PAYLOAD_SIZE must match the packet layout");
static_assert(ADPCM_BYTES_PER_PKT == PACKET_DATA_MAX, "ADPCM_BYTES_PER_PKT must match payload");
static_assert(ADPCM_SAMPLES_PER_PKT == ADPCM_BYTES_PER_PKT * 2, "samples must be 2x bytes");
static_assert(MIC_CAPTURE_SAMPLES % ADPCM_SAMPLES_PER_PKT == 0, "capture must be whole packets");

// Packets are authenticated in both modes; with RADIO_ENCRYPTION 0 the payload is
// sent in clear and the tag uses a fixed public key (corruption check only).
static const uint8_t OPEN_KEY[32] = {0};
#define LINK_KEY (RADIO_ENCRYPTION ? RADIO_KEY : OPEN_KEY)

static constexpr uint8_t  MIN_PLAYBACK_FRAMES = 4;
static constexpr uint8_t  MAX_PLAYBACK_FRAMES = 12;
static constexpr uint32_t JB_SHRINK_THRESH_MS = 400;
static constexpr uint8_t  SIDETONE_SHIFT       = 3;
static constexpr uint32_t MAX_CONCEAL_FRAMES   = 8;    // lost packets concealed per gap
static constexpr int32_t  MAX_SEQ_JUMP         = 64;   // larger counter jumps = a new talker/stream

// Pre-/de-emphasis pair: y[n] = x[n] - k*x[n-1]  and its exact inverse
// y[n] = x[n] + k*y[n-1], with k = EMPH_NUM/16.
static constexpr int32_t  EMPH_NUM = 8;

static constexpr uint32_t BAT_LOW_MV       = 3400;
static constexpr uint32_t BAT_CRITICAL_MV  = 3200;
static constexpr uint32_t DISPLAY_DIM_MS   = 15000;
static constexpr uint32_t DISPLAY_OFF_MS   = 30000;
static constexpr uint32_t LONGPRESS_MS     = 600;
static constexpr uint32_t REPEAT_MS        = 120;

// Persist the TX nonce counter to NVS every this many packets so a reboot never
// reuses keystream (stream-cipher nonce reuse leaks plaintext). On boot we jump
// the counter forward by one stride to skip any window that wasn't persisted.
// Different units can't collide because the unit ID is part of the nonce.
static constexpr uint32_t NONCE_PERSIST_STRIDE = 32768;
static constexpr uint32_t SETTINGS_SAVE_DELAY_MS = 3000;

// 1 kHz sine wave sampled at 8000 Hz (8 samples/period, amplitude ~16000)
static const int16_t TONE_1KHZ_TABLE[8] = {
    0, 11314, 16000, 11314, 0, -11314, -16000, -11314
};

struct TxPacket { uint8_t raw[NRF_PAYLOAD_SIZE]; };

// pcm sized to the largest user: sidetone copies a whole mic capture buffer
// (MIC_CAPTURE_SAMPLES), which is larger than a decoded audio frame.
struct RxFrame {
    int16_t  pcm[MIC_CAPTURE_SAMPLES];
    uint16_t count;
    bool     gap;
    bool     concealed;
};

static QueueHandle_t     txQueue;
static QueueHandle_t     rxQueue;
static QueueHandle_t     sidetoneQueue;
static SemaphoreHandle_t radioMutex;

static RF24             radio(NRF_CE_PIN, NRF_CSN_PIN);
static OledDisplay      display(128, 64, &Wire, -1);
static esp_adc_cal_characteristics_t adcChars;
static Preferences      prefs;

static std::atomic<bool>     gTransmitting{false};
static std::atomic<bool>     gPttHeld{false};
static std::atomic<bool>     gVoxActive{false};
static std::atomic<bool>     gVoxEnable{VOX_ENABLE_DEFAULT};
static std::atomic<bool>     gTotLatched{false};
static std::atomic<uint32_t> gTxStartMs{0};
static std::atomic<uint8_t>  gChannelIdx{DEFAULT_CHANNEL_IDX};
static std::atomic<uint8_t>  gVolume{VOLUME_DEFAULT};
static std::atomic<uint16_t> gSquelch{SQUELCH_DEFAULT};
static std::atomic<bool>     gDisplayDirty{true};

static std::atomic<uint32_t> gPktsReceived{0};
static std::atomic<uint32_t> gPktsLost{0};
static std::atomic<uint32_t> gPktsRejected{0};   // failed authentication (wrong key/channel, noise, tampering)
static std::atomic<uint32_t> gPktsInWindow{0};
static std::atomic<uint32_t> gLostInWindow{0};
static std::atomic<uint32_t> gStrongInWindow{0}; // packets received with the nRF24 RPD flag (> -64 dBm)
static std::atomic<uint32_t> gTxNonce{0};
static uint16_t              gUnitId = 0;        // set once in setup() before the tasks start

static float    gBatVoltage  = 0.0f;
static uint32_t gBatMv       = 0;
static uint8_t  gBatPct      = 0;
static bool     gBatWarning  = false;
static bool     gBatCritical = false;
static uint8_t  gSignalBars  = 0;
static uint32_t gSignalWindowStart = 0;

// audio level meter (bottom-left, 4 bars). Audio tasks publish a peak amplitude;
// task_ui applies a fast-attack/slow-decay envelope and maps it to 0..4 bars.
static std::atomic<uint16_t> gAudioPeak{0};
static uint16_t gAudioMeterEnv = 0;
static uint8_t  gAudioBars     = 0;

// ---- Audio pipeline state: every variable has exactly ONE owning task --------
// TX chain — owned by task_capture. radio_set_tx() only raises gTxFirstFrame; the
// capture task resets its own state when it sees it.
static std::atomic<bool> gTxFirstFrame{true};
static int32_t    gHpZ1 = 0, gHpZ2 = 0;
static int32_t    gLpZ  = 0;
static int32_t    gPreempZ = 0;
static int32_t    gEqZ1 = 0, gEqZ2 = 0;
static int32_t    gLimEnv = 0;
static int32_t    gAgcGain       = 256;
static int32_t    gAgcEnvelope   = 0;
static uint32_t   gNgHoldCounter = 0;
static bool       gNgOpen        = false;
static int32_t    gNgGain        = 0;
static int32_t    gNgGainTarget  = 0;
static uint32_t   gVoxLastVoiceMs = 0;
static uint32_t   gVoxNoiseFloor  = 300;   // tracked ambient mic energy (EMA while idle)
static uint8_t    gVoxAttack      = 0;     // consecutive loud frames before keying

// RX chain — owned by task_receive. Other tasks request a reset via gRxReset.
static std::atomic<bool> gRxReset{true};
static bool       gRxHaveSeq   = false;
static uint16_t   gRxUnit      = 0;
static uint32_t   gRxLastNonce = 0;
static int32_t    gDeempZ      = 0;
static AdpcmState gLastDecoded = {0, 0};   // for loss concealment
static bool       gSqActive    = false;
static uint32_t   gSqLastLoudMs = 0;

// Jitter buffer / playback hand-off between task_receive, task_playback, task_ui
static std::atomic<bool>    gPlaybackReady{false};
static std::atomic<bool>    gRxDrain{false};          // END received: play out what is queued
static std::atomic<bool>    gSquelchOpen{false};
static std::atomic<bool>    gUnderflowEvent{false};   // playback ran dry while audio was expected
static std::atomic<uint8_t> gJbTarget{MIN_PLAYBACK_FRAMES};
static uint32_t             gJbLastAdjust  = 0;

static std::atomic<bool>    gSoundTestActive{false};

static uint32_t gLastActivity  = 0;
static bool     gDisplayDimmed = false;
static bool     gDisplayOff    = false;

// settings persistence
static bool     gSettingsDirty   = false;
static uint32_t gSettingsDirtyMs = 0;
static uint32_t gNonceSaved      = 0;

// channel scan (task_ui only)
static uint8_t  gScanCh         = 0;
static uint8_t  gScanOrigCh     = 0;
static uint32_t gScanDwellStart = 0;
static uint32_t gScanBaseRx     = 0;

// perceptual volume curve; value 128 = unity for >> 7 scaling, up to ~2x at max.
// Entry 0 (volume 1) is quiet but audible, not mute.
static const uint8_t LOG_VOL_TABLE[VOLUME_MAX - VOLUME_MIN + 1] = {
    1,2,3,4,5,6,7,8,9,11,13,16,19,22,26,31,37,43,51,60,70,82,96,112,131,152,177,206,239,255
};

enum MenuState : uint8_t { MENU_NONE, MENU_MAIN, MENU_VOLUME, MENU_SQUELCH, MENU_CHANNEL, MENU_SCAN, MENU_SOUNDTEST };
static MenuState gMenu    = MENU_NONE;
static uint8_t   gMenuSel = 0;

static const char * const MENU_ITEMS[] = {"Channel", "Volume", "Squelch", "VOX", "Scan", "Snd Test"};
static constexpr uint8_t MENU_ITEM_COUNT    = 6;
static constexpr uint8_t MENU_IDX_CHANNEL   = 0;
static constexpr uint8_t MENU_IDX_VOLUME    = 1;
static constexpr uint8_t MENU_IDX_SQUELCH   = 2;
static constexpr uint8_t MENU_IDX_VOX       = 3;
static constexpr uint8_t MENU_IDX_SCAN      = 4;
static constexpr uint8_t MENU_IDX_SOUNDTEST = 5;
static_assert(sizeof(MENU_ITEMS) / sizeof(MENU_ITEMS[0]) == MENU_ITEM_COUNT, "MENU_ITEMS length");

// push to queue, drop oldest frame if full so audio tasks never block
template<typename T>
static inline void queue_push(QueueHandle_t q, const T &item) {
    if (xQueueSend(q, &item, 0) != pdTRUE) {
        T dummy;
        xQueueReceive(q, &dummy, 0);
        xQueueSend(q, &item, 0);
    }
}

// ---- OLED helpers ---------------------------------------------------------

static void oled_cmd(uint8_t c) {
#if OLED_DRIVER_SH1106
    display.oled_command(c);
#else
    display.ssd1306_command(c);
#endif
}

static bool oled_begin() {
#if OLED_DRIVER_SH1106
    return display.begin(OLED_ADDR, true);
#else
    return display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);
#endif
}

// Wake or un-dim the display. task_ui only (it owns the I2C bus after setup()).
static void display_wake() {
    gLastActivity = millis();
    if (gDisplayOff) {
        gDisplayOff    = false;
        gDisplayDimmed = false;
        oled_cmd(0xAF);        // display on
        oled_cmd(0x81);        // restore full contrast
        oled_cmd(0xFF);
        gDisplayDirty = true;
    } else if (gDisplayDimmed) {
        gDisplayDimmed = false;
        oled_cmd(0x81);
        oled_cmd(0xFF);
    }
}

// ---- Settings (NVS) -------------------------------------------------------

static void settings_mark_dirty() {
    gSettingsDirty   = true;
    gSettingsDirtyMs = millis();
}

static uint16_t unit_id_from_mac() {
    uint64_t mac = ESP.getEfuseMac();
    uint32_t h   = (uint32_t)mac ^ (uint32_t)(mac >> 32);
    h ^= h >> 16;
    return (uint16_t)h;
}

static bool nonce_persist(uint32_t n) {
    return prefs.putUInt("nonce", n) == sizeof(uint32_t);
}

static void settings_load() {
    if (!prefs.begin("wt", false)) Serial.println("[NVS] open failed - settings and nonce will not persist");
    uint8_t  vol = prefs.getUChar("vol", VOLUME_DEFAULT);
    uint16_t sq  = prefs.getUShort("sq", SQUELCH_DEFAULT);
    uint8_t  ch  = prefs.getUChar("ch", DEFAULT_CHANNEL_IDX);
    bool     vox = prefs.getBool("vox", VOX_ENABLE_DEFAULT);

    if (vol < VOLUME_MIN)  vol = VOLUME_MIN;
    if (vol > VOLUME_MAX)  vol = VOLUME_MAX;
    if (sq  > SQUELCH_MAX) sq  = SQUELCH_MAX;
    if (ch  >= CHANNEL_COUNT) ch = DEFAULT_CHANNEL_IDX;

    gVolume.store(vol);
    gSquelch.store(sq);
    gChannelIdx.store(ch);
    gVoxEnable.store(vox);

    // advance nonce past any unpersisted window to guarantee no keystream reuse
    uint32_t n = prefs.getUInt("nonce", 0) + NONCE_PERSIST_STRIDE;
    gTxNonce.store(n);
    if (nonce_persist(n)) {
        gNonceSaved = n;
    } else {
        Serial.println("[NVS] nonce write failed - will retry");
        gNonceSaved = n - NONCE_PERSIST_STRIDE;   // forces a retry from settings_flush()
    }
}

// All NVS writes happen from task_ui to keep the Preferences handle single-owner.
static void settings_flush(uint32_t now) {
    static uint32_t lastNonceTry = 0;
    if (gSettingsDirty && (now - gSettingsDirtyMs) >= SETTINGS_SAVE_DELAY_MS) {
        prefs.putUChar("vol", (uint8_t)gVolume.load());
        prefs.putUShort("sq", (uint16_t)gSquelch.load());
        prefs.putUChar("ch", (uint8_t)gChannelIdx.load());
        prefs.putBool("vox", gVoxEnable.load());
        gSettingsDirty = false;
    }
    uint32_t n = gTxNonce.load();
    if ((n - gNonceSaved) >= NONCE_PERSIST_STRIDE && (now - lastNonceTry) >= 1000) {
        lastNonceTry = now;
        if (nonce_persist(n)) gNonceSaved = n;
        else Serial.println("[NVS] nonce write failed - will retry");
    }
}

// ---- I2S ------------------------------------------------------------------

// APLL is left off: at 8 kHz it is outside the range the APLL can generate on
// some IDF versions, and the plain PLL is accurate enough for voice.
static void i2s_speaker_init() {
    i2s_config_t cfg = {};
    cfg.mode                 = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX);
    cfg.sample_rate          = SAMPLE_RATE;
    cfg.bits_per_sample      = I2S_BITS_PER_SAMPLE_16BIT;
    cfg.channel_format       = I2S_CHANNEL_FMT_ONLY_LEFT;
    cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
    cfg.intr_alloc_flags     = ESP_INTR_FLAG_LEVEL1;
    cfg.dma_buf_count        = 4;     // ~64 ms max buffering — lower latency than 6x256
    cfg.dma_buf_len          = 128;
    cfg.use_apll             = false;
    cfg.tx_desc_auto_clear   = true;

    i2s_pin_config_t pins = {};
    pins.bck_io_num   = I2S_BCLK_PIN;
    pins.ws_io_num    = I2S_WCLK_PIN;
    pins.data_out_num = I2S_DATA_PIN;
    pins.data_in_num  = I2S_PIN_NO_CHANGE;

    ESP_ERROR_CHECK(i2s_driver_install(I2S_NUM_0, &cfg, 0, nullptr));
    ESP_ERROR_CHECK(i2s_set_pin(I2S_NUM_0, &pins));
}

static void i2s_mic_init() {
    i2s_config_t cfg = {};
    cfg.mode                 = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX);
    cfg.sample_rate          = SAMPLE_RATE;
    cfg.bits_per_sample      = I2S_BITS_PER_SAMPLE_16BIT;
    cfg.channel_format       = I2S_CHANNEL_FMT_ONLY_LEFT;
    cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
    cfg.intr_alloc_flags     = ESP_INTR_FLAG_LEVEL1;
    cfg.dma_buf_count        = 4;
    cfg.dma_buf_len          = 128;
    cfg.use_apll             = false;

    i2s_pin_config_t pins = {};
    pins.bck_io_num   = I2S_MIC_SCK_PIN;
    pins.ws_io_num    = I2S_MIC_WS_PIN;
    pins.data_out_num = I2S_PIN_NO_CHANGE;
    pins.data_in_num  = I2S_MIC_SD_PIN;

    ESP_ERROR_CHECK(i2s_driver_install(I2S_NUM_1, &cfg, 0, nullptr));
    ESP_ERROR_CHECK(i2s_set_pin(I2S_NUM_1, &pins));
}

// ---- Battery --------------------------------------------------------------

static float read_battery_voltage() {
    uint32_t raw = 0;
    for (int i = 0; i < 16; i++) raw += analogRead(BAT_ADC_PIN);
    raw >>= 4;
    uint32_t mv = esp_adc_cal_raw_to_voltage(raw, &adcChars);
    return (mv / 1000.0f) * ((BAT_R1 + BAT_R2) / BAT_R2);
}

static uint8_t lipo_pct(float v) {
    if (v >= LIPO_CURVE[0].v) return 100;
    if (v <= LIPO_CURVE[LIPO_CURVE_LEN - 1].v) return 0;
    for (int i = 0; i < LIPO_CURVE_LEN - 1; i++) {
        if (v >= LIPO_CURVE[i + 1].v) {
            float span = LIPO_CURVE[i].v - LIPO_CURVE[i + 1].v;
            float frac = (v - LIPO_CURVE[i + 1].v) / span;
            return (uint8_t)(LIPO_CURVE[i + 1].pct + frac * (LIPO_CURVE[i].pct - LIPO_CURVE[i + 1].pct));
        }
    }
    return 0;
}

// ---- Audio processing -----------------------------------------------------

// use nibble magnitude as a cheap energy proxy for squelch (range 0..49 per sample)
static uint32_t compute_energy(const uint8_t *adpcmData, uint8_t len) {
    uint32_t energy = 0;
    for (uint8_t i = 0; i < len; i++) {
        uint8_t lo = adpcmData[i] & 0xF;
        uint8_t hi = adpcmData[i] >> 4;
        energy += (uint32_t)(lo & 7) * (lo & 7) + (uint32_t)(hi & 7) * (hi & 7);
    }
    return energy;
}

// mean-square/256 of PCM — used by VOX and matches the noise-gate metric
static uint32_t pcm_energy(const int16_t *buf, uint16_t len) {
    if (len == 0) return 0;
    int32_t acc = 0;
    for (uint16_t i = 0; i < len; i++) {
        int32_t s = buf[i];
        acc += (s * s) >> 8;
    }
    return (uint32_t)(acc / len);
}

// Publish the peak |sample| of a buffer for the on-screen audio meter. Cheap max
// against the current pending peak; task_ui consumes and clears it. TX and RX are
// half-duplex so only one producer is active at a time.
static void publish_audio_peak(const int16_t *buf, uint16_t len) {
    int32_t peak = 0;
    for (uint16_t i = 0; i < len; i++) {
        int32_t a = buf[i] < 0 ? -buf[i] : buf[i];
        if (a > peak) peak = a;
    }
    uint16_t p = (uint16_t)peak;
    if (p > gAudioPeak.load(std::memory_order_relaxed))
        gAudioPeak.store(p, std::memory_order_relaxed);
}

// DC blocker, ~40 Hz corner. Replaces the old per-block mean subtraction, which
// stepped the signal at every block edge.
static void apply_highpass(int16_t *buf, uint16_t len) {
    for (uint16_t i = 0; i < len; i++) {
        int32_t x = (int32_t)buf[i];
        int32_t y = x - gHpZ1 + ((gHpZ2 * 31) >> 5);
        gHpZ1 = x;
        gHpZ2 = y;
        buf[i] = (int16_t)((y > 32767) ? 32767 : (y < -32768) ? -32768 : y);
    }
}

// One-pole low-pass, alpha = 7/8 (~2.6 kHz at 8 kHz): trims the top of the band
// without muffling speech.
static void apply_lowpass(int16_t *buf, uint16_t len) {
    for (uint16_t i = 0; i < len; i++) {
        int32_t x = (int32_t)buf[i];
        gLpZ += ((x - gLpZ) * 7) >> 3;
        buf[i] = (int16_t)((gLpZ > 32767) ? 32767 : (gLpZ < -32768) ? -32768 : gLpZ);
    }
}

static void apply_preemphasis(int16_t *buf, uint16_t len) {
    for (uint16_t i = 0; i < len; i++) {
        int32_t x   = (int32_t)buf[i];
        int32_t out = x - ((gPreempZ * EMPH_NUM) >> 4);
        gPreempZ    = x;
        buf[i] = (int16_t)((out > 32767) ? 32767 : (out < -32768) ? -32768 : out);
    }
}

// Exact inverse of apply_preemphasis, so the pair is flat end to end.
static void apply_deemphasis(int16_t *buf, uint16_t len) {
    for (uint16_t i = 0; i < len; i++) {
        int32_t y = (int32_t)buf[i] + ((gDeempZ * EMPH_NUM) >> 4);
        y = (y > 32767) ? 32767 : (y < -32768) ? -32768 : y;
        gDeempZ = y;
        buf[i]  = (int16_t)y;
    }
}

// gentle bandpass boost (roughly 150-900 Hz: low-pass at 1/8 minus low-pass at 1/2)
static void apply_speech_eq(int16_t *buf, uint16_t len) {
    for (uint16_t i = 0; i < len; i++) {
        int32_t x        = (int32_t)buf[i];
        int32_t hp       = x - gEqZ1;
        gEqZ1           += (x - gEqZ1) >> 3;
        int32_t lp2      = gEqZ2 + ((x - gEqZ2) >> 1);
        gEqZ2            = lp2;
        int32_t bandpass = hp - (x - lp2);
        int32_t out      = x + (bandpass >> 2);
        buf[i] = (int16_t)((out > 32767) ? 32767 : (out < -32768) ? -32768 : out);
    }
}

static void apply_limiter(int16_t *buf, uint16_t len) {
    for (uint16_t i = 0; i < len; i++) {
        int32_t s   = buf[i];
        int32_t mag = s < 0 ? -s : s;
        if (mag > gLimEnv) gLimEnv = mag;
        else gLimEnv -= (gLimEnv - mag) >> 6;
        if (gLimEnv > 28000) s = (s * 28000) / gLimEnv;
        buf[i] = (int16_t)((s > 29000) ? 29000 : (s < -29000) ? -29000 : s);
    }
}

// Saturating gain: boosts quiet mic signals before the AGC/DSP chain. Clamps to
// [-32768, 32767] so loud inputs don't wrap — the limiter downstream then smooths
// any peaks that still hit the ceiling.
static void apply_pregain(int16_t *buf, uint16_t len, uint8_t shift) {
    for (uint16_t i = 0; i < len; i++) {
        int32_t s = (int32_t)buf[i] * (1 << shift);
        buf[i] = (int16_t)((s > 32767) ? 32767 : (s < -32768) ? -32768 : s);
    }
}

static void apply_fade_in(int16_t *buf, uint16_t len, uint16_t fadeLen) {
    uint16_t n = (len < fadeLen) ? len : fadeLen;
    if (n == 0) return;
    for (uint16_t i = 0; i < n; i++)
        buf[i] = (int16_t)(((int32_t)buf[i] * i) / n);
}

static void apply_fade_out(int16_t *buf, uint16_t len, uint16_t fadeLen) {
    if (len < fadeLen) fadeLen = len;
    if (fadeLen == 0) return;
    uint16_t start = len - fadeLen;
    for (uint16_t i = 0; i < fadeLen; i++)
        buf[start + i] = (int16_t)(((int32_t)buf[start + i] * (fadeLen - i)) / fadeLen);
}

// The gain update runs once per capture block: it rises slowly (>>6) and falls
// quickly (>>4) when the input gets loud.
static void apply_agc(int16_t *buf, uint16_t len) {
    for (uint16_t i = 0; i < len; i++) {
        int32_t mag = buf[i] < 0 ? -buf[i] : buf[i];
        if (mag > gAgcEnvelope) gAgcEnvelope += (mag - gAgcEnvelope) >> 2;
        else                    gAgcEnvelope += (mag - gAgcEnvelope) >> 8;
    }
    int32_t targetGain = (gAgcEnvelope > 0) ? (24000L * 256) / gAgcEnvelope : 256;
    if (targetGain > 4096) targetGain = 4096;   // 16x ceiling for INMP441
    if (targetGain < 64)   targetGain = 64;
    if (targetGain > gAgcGain) gAgcGain += (targetGain - gAgcGain) >> 6;   // gain rises slowly
    else                       gAgcGain += (targetGain - gAgcGain) >> 4;   // and drops fast

    for (uint16_t i = 0; i < len; i++) {
        int32_t s = ((int32_t)buf[i] * gAgcGain) >> 8;
        buf[i] = (int16_t)((s > 29000) ? 29000 : (s < -29000) ? -29000 : s);
    }
}

static void apply_noise_gate(int16_t *buf, uint16_t len, uint16_t openThresh, uint16_t closeThresh) {
    if (len == 0) return;
    int32_t rms = 0;
    for (uint16_t i = 0; i < len; i++) {
        int32_t s = buf[i];
        rms += (s * s) >> 8;
    }
    rms /= len;

    const int32_t attackStep  = 256 / 8;
    const int32_t releaseStep  = 256 / 64;

    if (!gNgOpen && rms >= (int32_t)openThresh) {
        gNgOpen        = true;
        gNgHoldCounter = SAMPLE_RATE / 20;
        gNgGainTarget  = 256;
    } else if (gNgOpen) {
        gNgGainTarget = 256;
        if (rms >= (int32_t)closeThresh) {
            gNgHoldCounter = SAMPLE_RATE / 20;
        } else if (gNgHoldCounter > 0) {
            gNgHoldCounter -= (len < gNgHoldCounter) ? len : gNgHoldCounter;
        } else {
            gNgOpen       = false;
            gNgGainTarget = 16;
        }
    } else {
        gNgGainTarget = 16;
    }

    for (uint16_t i = 0; i < len; i++) {
        if (gNgGain < gNgGainTarget) gNgGain = (gNgGain + attackStep  < gNgGainTarget) ? gNgGain + attackStep  : gNgGainTarget;
        else                         gNgGain = (gNgGain - releaseStep > gNgGainTarget) ? gNgGain - releaseStep : gNgGainTarget;
        buf[i] = (int16_t)(((int32_t)buf[i] * gNgGain) >> 8);
    }
}

// Reset the TX-only DSP state (task_capture, at the start of a transmission).
// The DC blocker is left alone: it keeps running while VOX monitors the mic.
static void tx_dsp_reset() {
    gLpZ = 0;
    gPreempZ = 0;
    gEqZ1 = gEqZ2 = 0;
    gLimEnv = 0;
    gAgcGain       = 256;
    gAgcEnvelope   = 0;
    gNgOpen        = false;
    gNgHoldCounter = 0;
    gNgGain        = 0;
    gNgGainTarget  = 0;
}

// Reset the RX-only state (task_receive).
static void rx_state_reset() {
    gRxHaveSeq    = false;
    gDeempZ       = 0;
    gLastDecoded  = {0, 0};
    gSqActive     = false;
    gSquelchOpen.store(false);
}

// ---- Signal quality -------------------------------------------------------

// Called every task_ui tick (~10 ms). Instant attack to the latest peak, gradual
// decay so the meter falls smoothly back to empty when audio stops.
static void update_audio_meter() {
    uint16_t peak = gAudioPeak.exchange(0, std::memory_order_relaxed);
    if (peak > gAudioMeterEnv) {
        gAudioMeterEnv = peak;
    } else if (gAudioMeterEnv > 0) {
        uint16_t d = (uint16_t)((gAudioMeterEnv >> 3) + 16);   // ~12.5%/tick + floor
        gAudioMeterEnv = (d >= gAudioMeterEnv) ? 0 : (uint16_t)(gAudioMeterEnv - d);
    }

    uint8_t bars;
    if      (gAudioMeterEnv > 18000) bars = 4;
    else if (gAudioMeterEnv >  9000) bars = 3;
    else if (gAudioMeterEnv >  3500) bars = 2;
    else if (gAudioMeterEnv >  1200) bars = 1;
    else                             bars = 0;

    if (bars != gAudioBars) {
        gAudioBars = bars;
        if (gMenu == MENU_NONE) gDisplayDirty = true;   // only the main screen shows it
    }
}

// The nRF24 has no real RSSI, only the RPD flag ("carrier above -64 dBm"). So the
// strength bars come from the *fraction* of packets in the window that had RPD set.
static void update_signal_bars() {
    uint32_t now     = millis();
    uint32_t elapsed = now - gSignalWindowStart;
    if (elapsed < SIGNAL_WINDOW_MS) return;

    uint32_t rx     = gPktsInWindow.exchange(0);
    uint32_t lost   = gLostInWindow.exchange(0);
    uint32_t strong = gStrongInWindow.exchange(0);
    uint32_t total  = rx + lost;

    uint8_t qualityPct = (total > 0) ? (uint8_t)((rx * 100u) / total) : 0;
    uint8_t strongPct  = (rx > 0) ? (uint8_t)((strong * 100u) / rx) : 0;

    uint8_t rssiBars = 1;
    if      (strongPct >= 90) rssiBars = 4;
    else if (strongPct >= 50) rssiBars = 3;
    else if (strongPct >= 10) rssiBars = 2;

    uint8_t deliveryBars = 0;
    if      (qualityPct > 90) deliveryBars = 4;
    else if (qualityPct > 70) deliveryBars = 3;
    else if (qualityPct > 40) deliveryBars = 2;
    else if (qualityPct > 10) deliveryBars = 1;

    // worst of signal strength and packet delivery rate; show 0 when idle (no traffic)
    gSignalBars        = (total == 0) ? 0 : ((rssiBars < deliveryBars) ? rssiBars : deliveryBars);
    gSignalWindowStart = now;
}

// Grow by one frame per underflow event; shrink slowly when the queue stays deep.
static void update_jitter_buffer() {
    uint32_t now    = millis();
    uint32_t qDepth = (uint32_t)uxQueueMessagesWaiting(rxQueue);
    uint8_t  target = (uint8_t)gJbTarget;

    if (gUnderflowEvent.exchange(false)) {
        if (target < MAX_PLAYBACK_FRAMES) {
            target++;
            gJbTarget.store(target);
        }
        gJbLastAdjust = now;
    } else if ((now - gJbLastAdjust) > JB_SHRINK_THRESH_MS && qDepth > (uint32_t)(target + 2) && target > MIN_PLAYBACK_FRAMES) {
        target--;
        gJbTarget.store(target);
        gJbLastAdjust = now;
    }
}

// ---- Display --------------------------------------------------------------

static void draw_battery_icon(uint8_t x, uint8_t y, uint8_t pct) {
    display.drawRect(x, y, 18, 8, OLED_WHITE);
    display.fillRect(x + 18, y + 2, 2, 4, OLED_WHITE);
    uint8_t fill = (uint8_t)(pct * 16u / 100u);
    if (fill > 0) display.fillRect(x + 1, y + 1, fill, 6, OLED_WHITE);
    if (gBatCritical && ((millis() / 500) & 1)) {
        display.fillRect(x, y, 20, 8, OLED_BLACK);
        display.drawRect(x, y, 18, 8, OLED_WHITE);
        display.fillRect(x + 18, y + 2, 2, 4, OLED_WHITE);
    }
}

static void draw_signal_bars(uint8_t x, uint8_t y, uint8_t bars) {
    for (uint8_t i = 0; i < 4; i++) {
        uint8_t h  = (i + 1) * 3;
        uint8_t bx = x + i * 5;
        uint8_t by = y + (12 - h);
        if (i < bars) display.fillRect(bx, by, 4, h, OLED_WHITE);
        else          display.drawRect(bx, by, 4, h, OLED_WHITE);
    }
}

// Small audio level meter: 4 ascending bars filled up to `bars`. baseY is the
// bottom (exclusive) row, so bars grow upward from there.
static void draw_meter_bars(uint8_t x, uint8_t baseY, uint8_t bars) {
    for (uint8_t i = 0; i < 4; i++) {
        uint8_t h  = (uint8_t)((i + 1) * 3);
        uint8_t bx = x + i * 5;
        uint8_t by = baseY - h;
        if (i < bars) display.fillRect(bx, by, 4, h, OLED_WHITE);
        else          display.drawRect(bx, by, 4, h, OLED_WHITE);
    }
}

static void draw_splash_screen() {
    display.clearDisplay();
    display.setTextColor(OLED_WHITE);
    display.setTextSize(2);
    display.setCursor(4, 10);
    display.print(FW_NAME);
    display.setTextSize(1);
    display.setCursor(4, 34);
    display.print("Firmware v");
    display.print(FW_VERSION);
    display.setCursor(4, 46);
    display.print(RADIO_ENCRYPTION ? "Encrypted link" : "Open link");
    if (RADIO_ENCRYPTION && RADIO_KEY_IS_DEFAULT) {
        display.setCursor(4, 56);
        display.print("DEFAULT KEY!");
    }
    display.display();
}

static void draw_main_screen() {
    uint8_t ch = (uint8_t)gChannelIdx;
    display.clearDisplay();
    display.setTextColor(OLED_WHITE);
    display.setTextSize(1);

    // Top left: battery icon + percentage
    draw_battery_icon(0, 0, gBatPct);
    display.setCursor(22, 0);
    if (gBatWarning) display.print("!");
    display.print(gBatPct);
    display.print("%");

    // VOX enable indicator
    if (gVoxEnable.load()) {
        display.setCursor(70, 0);
        display.print("V");
    }

    // Top right: signal bars
    draw_signal_bars(108, 0, gSignalBars);

    // Center: channel number (large)
    char chBuf[8];
    snprintf(chBuf, sizeof(chBuf), "CH %d", ch + 1);
    uint8_t chLen = (uint8_t)strlen(chBuf);
    display.setTextSize(3);
    display.setCursor((128 - chLen * 18) / 2, 16);
    display.print(chBuf);

    // Below center: frequency
    char freqBuf[12];
    snprintf(freqBuf, sizeof(freqBuf), "%u MHz", (unsigned)channel_mhz(ch));
    uint8_t freqLen = (uint8_t)strlen(freqBuf);
    display.setTextSize(1);
    display.setCursor((128 - freqLen * 6) / 2, 44);
    display.print(freqBuf);

    // Bottom left: audio level meter
    draw_meter_bars(2, 64, gAudioBars);

    // Bottom right: status
    const char *status;
    if (gTotLatched.load())        status = "TIMEOUT";
    else if (gTransmitting.load()) status = "TX >>>";
    else                           status = "RX ...";
    display.setCursor(128 - (uint8_t)strlen(status) * 6, 56);
    display.print(status);

    display.display();
}

// Returns the current value string for a menu item (empty string = no value).
static void menu_item_value(uint8_t idx, char *buf, uint8_t bufLen) {
    switch (idx) {
        case MENU_IDX_CHANNEL:
            snprintf(buf, bufLen, "CH%d", (uint8_t)gChannelIdx + 1);
            break;
        case MENU_IDX_VOLUME:
            snprintf(buf, bufLen, "%d", (uint8_t)gVolume);
            break;
        case MENU_IDX_SQUELCH:
            snprintf(buf, bufLen, "%d", (uint16_t)gSquelch);
            break;
        case MENU_IDX_VOX:
            snprintf(buf, bufLen, "%s", gVoxEnable.load() ? "ON" : "OFF");
            break;
        default:
            buf[0] = '\0';
            break;
    }
}

static void draw_menu_screen() {
    display.clearDisplay();
    display.setTextSize(1);

    // Header
    display.setTextColor(OLED_WHITE);
    display.setCursor(4, 1);
    display.print("SETTINGS");
    display.drawFastHLine(0, 10, 128, OLED_WHITE);

    const uint8_t VIS = 5;
    const uint8_t ROW = 10;    // px per row
    const uint8_t TOP = 11;    // y of first row
    uint8_t first = (gMenuSel >= VIS) ? (gMenuSel - VIS + 1) : 0;

    for (uint8_t r = 0; r < VIS && (first + r) < MENU_ITEM_COUNT; r++) {
        uint8_t i   = first + r;
        uint8_t y   = TOP + r * ROW;
        bool    sel = (i == gMenuSel);

        if (sel) {
            display.fillRect(0, y, 128, ROW, OLED_WHITE);
            display.setTextColor(OLED_BLACK);
        } else {
            display.setTextColor(OLED_WHITE);
        }

        // Label
        display.setCursor(6, y + 1);
        display.print(MENU_ITEMS[i]);

        // Current value, right-aligned
        char val[8];
        menu_item_value(i, val, sizeof(val));
        if (val[0]) {
            display.setCursor(128 - (uint8_t)(strlen(val) * 6) - 4, y + 1);
            display.print(val);
        }
    }
    display.display();
}

static void draw_value_screen(const char *label, int32_t val, int32_t minv, int32_t maxv) {
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(OLED_WHITE);
    display.setCursor(0, 0);
    display.print(label);
    display.setTextSize(3);
    display.setCursor(20, 20);
    display.print(val);
    int32_t range = maxv - minv;
    uint8_t barW  = (range > 0) ? (uint8_t)(((val - minv) * 120) / range) : 0;
    display.drawRect(4, 54, 120, 8, OLED_WHITE);
    if (barW > 0) display.fillRect(4, 54, barW, 8, OLED_WHITE);
    display.display();
}

static void draw_channel_screen() {
    uint8_t ch = (uint8_t)gChannelIdx;
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(OLED_WHITE);
    display.setCursor(0, 0);
    display.print("Channel Select");
    display.drawFastHLine(0, 9, 128, OLED_WHITE);
    display.setTextSize(2);
    display.setCursor(10, 18);
    display.print("CH ");
    display.print(ch + 1);
    display.setTextSize(1);
    display.setCursor(10, 38);
    display.print(CHANNEL_NAMES[ch]);
    display.setCursor(10, 50);
    display.print(channel_mhz(ch));
    display.print(" MHz");
    display.display();
}

static void draw_scan_screen() {
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(OLED_WHITE);
    display.setCursor(0, 0);
    display.print("Scanning...");
    display.drawFastHLine(0, 9, 128, OLED_WHITE);
    display.setTextSize(2);
    display.setCursor(10, 20);
    display.print("CH ");
    display.print(gScanCh + 1);
    display.setTextSize(1);
    display.setCursor(10, 44);
    display.print(channel_mhz(gScanCh));
    display.print(" MHz");
    display.setCursor(0, 56);
    display.print("BACK = stop");
    display.display();
}

static void draw_soundtest_screen() {
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(OLED_WHITE);
    display.setCursor(16, 0);
    display.print("[ SOUND TEST ]");
    display.drawFastHLine(0, 9, 128, OLED_WHITE);
    display.setTextSize(2);
    display.setCursor(10, 16);
    display.print("1kHz Tone");
    display.setTextSize(1);
    display.setCursor(0, 44);
    display.print("VOL: ");
    display.print((uint8_t)gVolume);
    display.setCursor(60, 44);
    display.print("UP/DN=vol");
    display.setCursor(28, 56);
    display.print("BACK = stop");
    display.display();
}

static void update_display() {
    switch (gMenu) {
        case MENU_NONE:      draw_main_screen();      break;
        case MENU_MAIN:      draw_menu_screen();      break;
        case MENU_VOLUME:    draw_value_screen("Volume",  gVolume,  VOLUME_MIN,  VOLUME_MAX);  break;
        case MENU_SQUELCH:   draw_value_screen("Squelch", gSquelch, SQUELCH_MIN, SQUELCH_MAX); break;
        case MENU_CHANNEL:   draw_channel_screen();   break;
        case MENU_SCAN:      draw_scan_screen();      break;
        case MENU_SOUNDTEST: draw_soundtest_screen(); break;
    }
}

// Low battery: tell the user, then deep-sleep to keep the LiPo from over-discharging.
static void battery_shutdown() {
    display.clearDisplay();
    display.setTextColor(OLED_WHITE);
    display.setTextSize(2);
    display.setCursor(4, 8);
    display.print("Battery");
    display.setCursor(4, 28);
    display.print("empty");
    display.setTextSize(1);
    display.setCursor(4, 52);
    display.print("Shutting down");
    display.display();
    if (gDisplayOff) oled_cmd(0xAF);
    vTaskDelay(pdMS_TO_TICKS(3000));
    oled_cmd(0xAE);
    xSemaphoreTake(radioMutex, portMAX_DELAY);
    radio.powerDown();
    esp_deep_sleep_start();     // no wake source: power-cycle / reset to wake
}

// ---- Radio ----------------------------------------------------------------

// Caller holds radioMutex and gTransmitting is false.
static void radio_apply_channel(uint8_t idx) {
    gChannelIdx.store(idx);          // changes together with the radio, under the mutex
    xQueueReset(rxQueue);
    gPlaybackReady.store(false);
    gRxDrain.store(false);
    gRxReset.store(true);            // task_receive clears its own state
    radio.stopListening();
    radio.setChannel(CHANNEL_LIST[idx]);
    radio.startListening();
}

// Switch channel unless we are transmitting (the TX channel must not change under
// a running transmission). Returns true if the channel was applied.
static bool channel_set(uint8_t idx) {
    xSemaphoreTake(radioMutex, portMAX_DELAY);
    bool ok = !gTransmitting.load();
    if (ok) radio_apply_channel(idx);
    xSemaphoreGive(radioMutex);
    return ok;
}

static void radio_init() {
    SPI.begin(NRF_SCK_PIN, NRF_MISO_PIN, NRF_MOSI_PIN, NRF_CSN_PIN);
    if (!radio.begin()) {
        display.clearDisplay();
        display.setTextSize(1);
        display.setTextColor(OLED_WHITE);
        display.setCursor(0, 0);
        display.print("Radio FAIL");
        display.setCursor(0, 12);
        display.print("Check NRF24 wiring");
        display.setCursor(0, 24);
        display.print("& 3V3 power");
        display.display();
        while (true) vTaskDelay(portMAX_DELAY);
    }
    radio.setPALevel(NRF_PA_LEVEL);
    radio.setDataRate(NRF_DATA_RATE);
    radio.setPayloadSize(NRF_PAYLOAD_SIZE);
    radio.setChannel(CHANNEL_LIST[(uint8_t)gChannelIdx]);
    radio.setCRCLength(RF24_CRC_16);
    radio.setAutoAck(false);
    radio.openWritingPipe(NRF_PIPE_ADDR);
    radio.openReadingPipe(1, NRF_PIPE_ADDR);
    radio.startListening();
}

// caller must hold radioMutex. Performs the full TX<->RX transition. Audio DSP
// state is NOT touched here: each task resets its own (gTxFirstFrame / gRxReset).
static void radio_set_tx(bool tx) {
    if (tx) {
        gTxFirstFrame.store(true);
        gRxReset.store(true);
        gRxDrain.store(false);
        gPlaybackReady.store(false);
        xQueueReset(txQueue);
        xQueueReset(rxQueue);
        xQueueReset(sidetoneQueue);
        radio.stopListening();
        gTxStartMs.store(millis());
    } else {
        // send what is still queued so the end of the last word isn't cut off ...
        TxPacket tp;
        while (xQueueReceive(txQueue, &tp, 0) == pdTRUE) radio.write(tp.raw, NRF_PAYLOAD_SIZE);

        // ... then tell the receiver we stopped; send a few times since END may be lost
        Packet endPkt = {};
        endPkt.typeLen = pkt_make_typelen(PKT_END, 0);
        endPkt.nonce   = gTxNonce.fetch_add(1);
        endPkt.unit    = gUnitId;
        packet_seal(endPkt, LINK_KEY, RADIO_ENCRYPTION, (uint8_t)gChannelIdx);
        for (int i = 0; i < 3; i++) radio.write(&endPkt, NRF_PAYLOAD_SIZE);
        radio.txStandBy();

        xQueueReset(txQueue);
        xQueueReset(rxQueue);
        xQueueReset(sidetoneQueue);
        gRxReset.store(true);
        gRxDrain.store(false);
        gPlaybackReady.store(false);
        radio.startListening();
    }
}

// Re-evaluate desired TX state from PTT/VOX/timeout and apply if it changed.
static void request_tx_state() {
    bool desired = (gPttHeld.load() || gVoxActive.load()) && !gTotLatched.load();
    if (desired == gTransmitting.load()) return;
    Serial.printf("[TX] %s  (ptt=%d vox=%d tot=%d)\n",
                  desired ? "ON" : "OFF",
                  gPttHeld.load(), gVoxActive.load(), gTotLatched.load());
    xSemaphoreTake(radioMutex, portMAX_DELAY);
    if (desired != gTransmitting.load()) {
        gTransmitting.store(desired);
        radio_set_tx(desired);
    }
    xSemaphoreGive(radioMutex);
    gDisplayDirty = true;
}

// ---- Buttons --------------------------------------------------------------

struct BtnState {
    bool     lastRaw;
    uint32_t lastMs;
    uint32_t pressMs;
    bool     held;
    uint32_t lastRepeatMs;
};
static BtnState btnStates[5];
static const uint8_t BTN_PINS[5] = {
    BTN_UP_PIN, BTN_DOWN_PIN, BTN_BACK_PIN, BTN_SELECT_PIN, BTN_PTT_PIN
};

static bool btn_fell(uint8_t idx) {
    bool     raw = (digitalRead(BTN_PINS[idx]) == LOW);
    uint32_t now = millis();
    BtnState &b  = btnStates[idx];
    if (raw != b.lastRaw && (now - b.lastMs) > DEBOUNCE_MS) {
        b.lastRaw = raw;
        b.lastMs  = now;
        if (raw) b.pressMs = now;
        else     b.held    = false;   // clear hold on release so next press doesn't auto-repeat
        return raw;
    }
    return false;
}

// Auto-repeat: first after LONGPRESS_MS, then every REPEAT_MS while held.
static bool btn_repeat(uint8_t idx) {
    BtnState &b  = btnStates[idx];
    uint32_t now = millis();
    if (!b.lastRaw) return false;
    if (!b.held && (now - b.pressMs) >= LONGPRESS_MS) {
        b.held         = true;
        b.lastRepeatMs = now;
        return true;
    }
    if (b.held && (now - b.lastRepeatMs) >= REPEAT_MS) {
        b.lastRepeatMs = now;
        return true;
    }
    return false;
}

static void change_channel(int8_t delta) {
    int16_t ch = (int16_t)(uint8_t)gChannelIdx + delta;
    if (ch < 0 || ch >= CHANNEL_COUNT) return;
    if (!channel_set((uint8_t)ch)) return;     // ignored while transmitting
    settings_mark_dirty();
    gDisplayDirty = true;
}

static void start_scan() {
    if (gTransmitting.load()) return;
    gMenu           = MENU_SCAN;
    gScanOrigCh     = (uint8_t)gChannelIdx;
    gScanCh         = gScanOrigCh;
    gScanDwellStart = millis();
    gScanBaseRx     = gPktsReceived.load();
    gDisplayDirty   = true;
}

static void handle_menu_buttons() {
    bool upFell   = btn_fell(0);
    bool downFell = btn_fell(1);
    bool backFell = btn_fell(2);
    bool selFell  = btn_fell(3);

    bool upRep   = btn_repeat(0);
    bool downRep = btn_repeat(1);

    bool upAct   = upFell   || upRep;
    bool downAct = downFell || downRep;

    bool anyFell = upFell || downFell || backFell || selFell;
    if (anyFell || upRep || downRep) {
        bool wasOff = gDisplayOff;
        display_wake();
        if (wasOff && anyFell) return;     // the press that wakes the screen is swallowed
    }

    // Scan mode: only BACK is interactive (cancel). Stepping is in task_ui.
    if (gMenu == MENU_SCAN) {
        if (backFell) {
            channel_set(gScanOrigCh);      // cancelling puts you back where you started
            gMenu = MENU_MAIN;
            gDisplayDirty = true;
        }
        return;
    }

    if (upAct) {
        switch (gMenu) {
            case MENU_NONE:
                change_channel(+1);
                break;
            case MENU_MAIN:
                if (gMenuSel > 0) { gMenuSel--; gDisplayDirty = true; }
                break;
            case MENU_VOLUME:
            case MENU_SOUNDTEST:
                if ((uint8_t)gVolume < VOLUME_MAX) { gVolume++; settings_mark_dirty(); gDisplayDirty = true; }
                break;
            case MENU_SQUELCH:
                if ((uint16_t)gSquelch < SQUELCH_MAX) {
                    uint16_t v = (uint16_t)gSquelch + SQUELCH_STEP;
                    gSquelch.store(v > SQUELCH_MAX ? SQUELCH_MAX : v);
                    settings_mark_dirty(); gDisplayDirty = true;
                }
                break;
            case MENU_CHANNEL:
                change_channel(+1);
                break;
            default: break;
        }
    }

    if (downAct) {
        switch (gMenu) {
            case MENU_NONE:
                change_channel(-1);
                break;
            case MENU_MAIN:
                if (gMenuSel < MENU_ITEM_COUNT - 1) { gMenuSel++; gDisplayDirty = true; }
                break;
            case MENU_VOLUME:
            case MENU_SOUNDTEST:
                if ((uint8_t)gVolume > VOLUME_MIN) { gVolume--; settings_mark_dirty(); gDisplayDirty = true; }
                break;
            case MENU_SQUELCH:
                if ((uint16_t)gSquelch >= (uint16_t)(SQUELCH_MIN + SQUELCH_STEP)) {
                    gSquelch.store((uint16_t)gSquelch - SQUELCH_STEP);
                    settings_mark_dirty(); gDisplayDirty = true;
                }
                break;
            case MENU_CHANNEL:
                change_channel(-1);
                break;
            default: break;
        }
    }

    if (backFell) {
        if (gMenu == MENU_NONE) {
            gMenu    = MENU_MAIN;   // BACK on home screen = open settings
            gMenuSel = 0;
        } else {
            if (gMenu == MENU_SOUNDTEST) gSoundTestActive.store(false);
            if (gMenu == MENU_MAIN) {
                gMenu    = MENU_NONE;
                gMenuSel = 0;       // reset cursor only when closing the whole menu
            } else {
                gMenu = MENU_MAIN;  // back to list, cursor stays on the item they came from
            }
        }
        gDisplayDirty = true;
    }

    if (selFell) {
        if (gMenu == MENU_NONE) {
            gMenu    = MENU_MAIN;
            gMenuSel = 0;
        } else if (gMenu == MENU_MAIN) {
            switch (gMenuSel) {
                case MENU_IDX_CHANNEL:  gMenu = MENU_CHANNEL;  break;
                case MENU_IDX_VOLUME:   gMenu = MENU_VOLUME;   break;
                case MENU_IDX_SQUELCH:  gMenu = MENU_SQUELCH;  break;
                case MENU_IDX_VOX: {
                    bool en = !gVoxEnable.load();
                    gVoxEnable.store(en);
                    if (!en && gVoxActive.load()) { gVoxActive.store(false); request_tx_state(); }
                    settings_mark_dirty();
                    break;
                }
                case MENU_IDX_SCAN:    start_scan(); break;
                case MENU_IDX_SOUNDTEST:
                    if (!gTransmitting.load()) {
                        gMenu = MENU_SOUNDTEST;
                        gSoundTestActive.store(true);
                    }
                    break;
            }
        }
        gDisplayDirty = true;
    }
}

static void scan_step() {
    uint32_t now = millis();
    if (gTransmitting.load()) {                     // VOX keyed while scanning: stay on this channel
        settings_mark_dirty();
        gMenu = MENU_NONE;
        gDisplayDirty = true;
        return;
    }
    if (gPktsReceived.load() != gScanBaseRx) {     // valid traffic on this channel -> stop
        settings_mark_dirty();                      // radio already on gChannelIdx; just persist it
        gMenu = MENU_NONE;
        gDisplayDirty = true;
        return;
    }
    if (now - gScanDwellStart >= SCAN_DWELL_MS) {
        uint8_t next = (uint8_t)((gScanCh + 1) % CHANNEL_COUNT);
        if (channel_set(next)) {
            gScanCh         = next;
            gScanDwellStart = now;
            gScanBaseRx     = gPktsReceived.load();
            gDisplayDirty   = true;
        }
    }
}

// ---- Tasks ----------------------------------------------------------------

static void task_capture(void *) {
    static int16_t    pcmBuf[MIC_CAPTURE_SAMPLES];
    static uint8_t    adpcmOut[ADPCM_BYTES_PER_PKT];
    static AdpcmState encState = {0, 0};
    const uint16_t    samples  = MIC_CAPTURE_SAMPLES;

    while (true) {
        bool tx      = gTransmitting.load();
        // Keep monitoring the mic during a TX-timeout latch so VOX can release
        // (clear gVoxActive) once the operator actually stops talking. VOX is off
        // during the speaker sound test so the test tone can't key the radio.
        bool monitor = gVoxEnable.load() && !gPttHeld.load() && !gSoundTestActive.load();

        if (!tx && !monitor) {
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }

        // Always work on whole frames: a partial read is dropped, never encoded.
        uint8_t *dst   = (uint8_t *)pcmBuf;
        size_t   total = 0;
        bool     ok    = true;
        while (total < sizeof(pcmBuf)) {
            size_t got = 0;
            if (i2s_read(I2S_NUM_1, dst + total, sizeof(pcmBuf) - total, &got, pdMS_TO_TICKS(20)) != ESP_OK || got == 0) {
                ok = false;
                break;
            }
            total += got;
        }
        if (!ok) continue;

        apply_highpass(pcmBuf, samples);

        // VOX: decide TX state from clean (pre-AGC) mic energy.
        // Open threshold adapts to the background level so a noisy supply (e.g. USB)
        // raises the bar instead of false-keying; voice must clear both an absolute
        // floor and a multiple of the recently-measured noise floor, for a few frames.
        if (monitor) {
            uint32_t e          = pcm_energy(pcmBuf, samples);
            uint32_t openThresh = gVoxNoiseFloor * VOX_NOISE_RATIO;
            if (openThresh < VOX_OPEN_ENERGY) openThresh = VOX_OPEN_ENERGY;

            if (e >= openThresh) {
                gVoxLastVoiceMs = millis();
                if (gVoxAttack < VOX_ATTACK_FRAMES) gVoxAttack++;
                if (gVoxAttack >= VOX_ATTACK_FRAMES && !gVoxActive.load()) {
                    gVoxActive.store(true);
                    request_tx_state();
                }
            } else {
                gVoxAttack = 0;
                if (gVoxActive.load()) {
                    if ((millis() - gVoxLastVoiceMs) >= VOX_HANG_MS) {
                        gVoxActive.store(false);
                        request_tx_state();
                    }
                } else {
                    // Idle and quiet: slowly track the ambient noise floor (EMA, 1/8 weight).
                    if (e > gVoxNoiseFloor) gVoxNoiseFloor += (e - gVoxNoiseFloor) >> 3;
                    else                    gVoxNoiseFloor -= (gVoxNoiseFloor - e) >> 3;
                }
            }
        }

        if (!gTransmitting.load()) continue;   // monitoring only, not actually transmitting

        bool firstFrame = gTxFirstFrame.exchange(false);
        if (firstFrame) {
            tx_dsp_reset();
            encState = {0, 0};
        }

        apply_pregain(pcmBuf, samples, MIC_PREGAIN_SHIFT);
        apply_preemphasis(pcmBuf, samples);
        apply_speech_eq(pcmBuf, samples);
        apply_lowpass(pcmBuf, samples);
        apply_agc(pcmBuf, samples);
        apply_noise_gate(pcmBuf, samples, 80, 40);
        apply_limiter(pcmBuf, samples);

        if (firstFrame) apply_fade_in(pcmBuf, samples, 64);   // hides the DC-blocker/AGC onset

        publish_audio_peak(pcmBuf, samples);   // TX: mic level for the on-screen meter

        // sidetone: attenuated copy of mic so the operator hears themselves
        RxFrame sf = {};
        sf.count = samples;
        for (uint16_t i = 0; i < samples; i++)
            sf.pcm[i] = (int16_t)(pcmBuf[i] >> SIDETONE_SHIFT);
        queue_push(sidetoneQueue, sf);

        uint8_t channel = (uint8_t)gChannelIdx;   // can't change while transmitting
        for (uint16_t offset = 0; offset < samples; offset += ADPCM_SAMPLES_PER_PKT) {
            // every packet carries the encoder state it starts from, so the receiver
            // can decode each packet on its own (no periodic predictor resets needed)
            AdpcmState snapState = encState;
            adpcm_encode_block(&pcmBuf[offset], adpcmOut, ADPCM_SAMPLES_PER_PKT, encState);

            Packet pkt = {};
            pkt.typeLen   = pkt_make_typelen(PKT_AUDIO, ADPCM_BYTES_PER_PKT);
            pkt.nonce     = gTxNonce.fetch_add(1);
            pkt.unit      = gUnitId;
            pkt.adpcmPred = snapState.pred;
            pkt.adpcmIdx  = snapState.idx;
            memcpy(pkt.data, adpcmOut, ADPCM_BYTES_PER_PKT);
            packet_seal(pkt, LINK_KEY, RADIO_ENCRYPTION, channel);   // encrypt + tag

            TxPacket tp;
            memcpy(tp.raw, &pkt, NRF_PAYLOAD_SIZE);
            queue_push(txQueue, tp);
        }
    }
}

static void task_transmit(void *) {
    TxPacket tp;
    while (true) {
        if (!gTransmitting.load()) {
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }
        // Dequeue under the radio mutex so a packet can never be in flight (and then
        // written to a radio that already switched back to RX) when PTT is released:
        // radio_set_tx(false) flushes whatever is left in txQueue itself.
        bool sent = false;
        xSemaphoreTake(radioMutex, portMAX_DELAY);
        if (gTransmitting.load() && xQueueReceive(txQueue, &tp, 0) == pdTRUE) {
            radio.write(tp.raw, NRF_PAYLOAD_SIZE);
            sent = true;
        }
        xSemaphoreGive(radioMutex);
        if (!sent) vTaskDelay(pdMS_TO_TICKS(1));
    }
}

static void task_receive(void *) {
    while (true) {
        if (gTransmitting.load()) {
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }
        if (gRxReset.exchange(false)) rx_state_reset();

        xSemaphoreTake(radioMutex, portMAX_DELAY);
        bool avail = radio.available();
        if (!avail) {
            xSemaphoreGive(radioMutex);
            vTaskDelay(pdMS_TO_TICKS(2));
            continue;
        }
        Packet  pkt;
        radio.read(&pkt, NRF_PAYLOAD_SIZE);
        bool    strong = radio.testRPD();       // nRF24 only gives a "> -64 dBm" flag, not true RSSI
        uint8_t ch     = (uint8_t)gChannelIdx;  // channel the packet was received on (changes under this mutex)
        xSemaphoreGive(radioMutex);

        // authenticate (and decrypt) before trusting any field of the packet
        if (!packet_open(pkt, LINK_KEY, RADIO_ENCRYPTION, ch)) {
            gPktsRejected++;
            continue;
        }
        if (ch != (uint8_t)gChannelIdx) continue;   // channel changed meanwhile: stale packet

        if (pkt_type(pkt) == PKT_END) {
            gRxHaveSeq = false;
            gDeempZ    = 0;
            gSqActive  = false;
            gSquelchOpen.store(false);
            // let the jitter buffer play out what is queued instead of cutting the last words
            if (uxQueueMessagesWaiting(rxQueue) > 0) {
                gRxDrain.store(true);
                gPlaybackReady.store(true);
            } else {
                gPlaybackReady.store(false);
            }
            continue;
        }

        // ---- sequence tracking (32-bit nonce counter per talker) ----
        bool     newStream = !gRxHaveSeq || pkt.unit != gRxUnit;
        uint32_t lost      = 0;
        if (!newStream) {
            int32_t diff = (int32_t)(pkt.nonce - (gRxLastNonce + 1));
            if (diff < 0 && diff > -MAX_SEQ_JUMP) continue;     // duplicate / reordered
            if (diff >= 0 && diff <= MAX_SEQ_JUMP) lost = (uint32_t)diff;
            else newStream = true;                              // talker rebooted / jumped
        }
        if (newStream) {
            gDeempZ      = 0;
            gLastDecoded = {0, 0};
            gSqActive    = false;
        }
        gRxHaveSeq   = true;
        gRxUnit      = pkt.unit;
        gRxLastNonce = pkt.nonce;

        gPktsInWindow++;
        gPktsReceived++;
        if (strong) gStrongInWindow++;
        if (lost > 0) {
            gPktsLost     += lost;
            gLostInWindow += lost;
        }

        // ---- squelch with hang time ----
        uint8_t  len  = pkt_len(pkt);
        uint32_t nowMs = millis();
        if (compute_energy(pkt.data, len) >= (uint32_t)gSquelch) {
            gSqActive     = true;
            gSqLastLoudMs = nowMs;
        } else if (gSqActive && (nowMs - gSqLastLoudMs) >= SQUELCH_HANG_MS) {
            gSqActive = false;
        }
        gSquelchOpen.store(gSqActive);
        if (!gSqActive) continue;      // nothing is lost by skipping: each packet carries its own ADPCM state

        gRxDrain.store(false);

        // conceal short gaps so the loss is a fade instead of a click
        if (lost > 0) {
            uint32_t n = (lost < MAX_CONCEAL_FRAMES) ? lost : MAX_CONCEAL_FRAMES;
            for (uint32_t l = 0; l < n; l++) {
                RxFrame conceal = {};
                conceal.count     = ADPCM_SAMPLES_PER_PKT;
                conceal.concealed = true;
                adpcm_conceal_block(conceal.pcm, conceal.count, gLastDecoded, 3);
                apply_deemphasis(conceal.pcm, conceal.count);
                queue_push(rxQueue, conceal);
            }
        }

        // The header state is authenticated, but clamp the index anyway.
        AdpcmState ds = adpcm_sanitize(pkt.adpcmPred, pkt.adpcmIdx);

        RxFrame frame = {};
        frame.count     = (uint16_t)(len * 2);
        frame.gap       = lost > 0;
        frame.concealed = false;
        adpcm_decode_block(pkt.data, frame.pcm, len, ds);
        apply_deemphasis(frame.pcm, frame.count);
        gLastDecoded = ds;

        queue_push(rxQueue, frame);

        if (!gPlaybackReady.load() && uxQueueMessagesWaiting(rxQueue) >= (UBaseType_t)gJbTarget)
            gPlaybackReady.store(true);
    }
}

static void task_playback(void *) {
    static RxFrame  frame;
    static int16_t  toneBuf[128];
    static uint8_t  tonePhase = 0;

    while (true) {
        if (gTransmitting.load()) {
            RxFrame sf;
            if (xQueueReceive(sidetoneQueue, &sf, pdMS_TO_TICKS(5)) == pdTRUE) {
                uint8_t logVol = LOG_VOL_TABLE[(uint8_t)gVolume - VOLUME_MIN];
                for (uint16_t i = 0; i < sf.count; i++) {
                    // sidetone already attenuated by SIDETONE_SHIFT; >> 8 keeps it quiet
                    int32_t s = ((int32_t)sf.pcm[i] * logVol) >> 8;
                    sf.pcm[i] = (int16_t)((s > 32767) ? 32767 : (s < -32768) ? -32768 : s);
                }
                size_t written = 0;
                i2s_write(I2S_NUM_0, sf.pcm, sf.count * sizeof(int16_t), &written, pdMS_TO_TICKS(10));
            }
            gPlaybackReady.store(false);
            continue;
        }

        if (gSoundTestActive.load()) {
            uint8_t logVol = LOG_VOL_TABLE[(uint8_t)gVolume - VOLUME_MIN];
            for (uint16_t i = 0; i < 128; i++) {
                int32_t s = ((int32_t)TONE_1KHZ_TABLE[tonePhase] * logVol) >> 7;
                toneBuf[i] = (int16_t)((s > 32767) ? 32767 : (s < -32768) ? -32768 : s);
                tonePhase  = (uint8_t)((tonePhase + 1) & 7);
            }
            size_t written = 0;
            i2s_write(I2S_NUM_0, toneBuf, sizeof(toneBuf), &written, pdMS_TO_TICKS(30));
            continue;
        }

        if (!gPlaybackReady.load()) {
            vTaskDelay(pdMS_TO_TICKS(2));
            continue;
        }

        if (xQueueReceive(rxQueue, &frame, pdMS_TO_TICKS(20)) != pdTRUE) {
            // Queue ran dry. That is only an underflow if audio was still expected:
            // not after an END (drain finished) and not while the squelch is closed.
            if (!gRxDrain.exchange(false) && gSquelchOpen.load()) gUnderflowEvent.store(true);
            gPlaybackReady.store(false);
            continue;
        }

        if (frame.gap && !frame.concealed) apply_fade_in(frame.pcm, frame.count, 16);
        if (frame.concealed)               apply_fade_out(frame.pcm, frame.count, 8);

        publish_audio_peak(frame.pcm, frame.count);   // RX: received audio level for the meter

        uint8_t logVol = LOG_VOL_TABLE[(uint8_t)gVolume - VOLUME_MIN];
        if (logVol != 128) {   // 128 = unity for >> 7 scaling
            for (uint16_t i = 0; i < frame.count; i++) {
                int32_t s = ((int32_t)frame.pcm[i] * logVol) >> 7;
                frame.pcm[i] = (int16_t)((s > 32767) ? 32767 : (s < -32768) ? -32768 : s);
            }
        }

        size_t written = 0;
        i2s_write(I2S_NUM_0, frame.pcm, frame.count * sizeof(int16_t), &written, pdMS_TO_TICKS(30));
    }
}

static void task_ui(void *) {
    uint32_t lastBat     = 0;
    uint32_t lastDisplay = 0;
    uint32_t lastRejLog  = 0;
    uint32_t lastRxSeen  = 0;
    bool     lastTx      = false;
    uint8_t  batLowReads = 0;
    bool     pttArmed    = false;   // ignore PTT until the pin reads released once

    while (true) {
        uint32_t now = millis();

        // ---- PTT (physical) ----
        // Defensive: don't honor PTT until the pin reads released (HIGH) at least once,
        // so a button held during boot (or a pin held low externally) can't key TX.
        bool ptt = (digitalRead(BTN_PTT_PIN) == LOW);
        if (!pttArmed) {
            if (!ptt) pttArmed = true;
            ptt = false;
        }
        if (ptt != gPttHeld.load()) {
            gPttHeld.store(ptt);
            display_wake();
            if (ptt && gMenu == MENU_SCAN) { gMenu = MENU_NONE; settings_mark_dirty(); }   // PTT cancels scan, staying on this channel
            if (!ptt) gTotLatched.store(false);                 // releasing PTT clears timeout
            request_tx_state();
        }

        // ---- TX timeout (anti-stuck-PTT / channel hog) ----
        // Re-read millis() here instead of reusing `now` from the top of the loop:
        // gTxStartMs is stored later in this same iteration (inside request_tx_state())
        // so `now - gTxStartMs` can underflow (gTxStartMs > now) and wrap to a huge
        // value, latching TOT instantly on the first PTT press.
        if (TOT_MS > 0 && gTransmitting.load() && !gTotLatched.load()) {
            uint32_t txElapsed = millis() - gTxStartMs.load();
            if (txElapsed >= TOT_MS) {
                gTotLatched.store(true);
                Serial.printf("[TOT] timeout after %lu ms TX (ptt=%d vox=%d)\n",
                              (unsigned long)txElapsed,
                              gPttHeld.load(), gVoxActive.load());
                request_tx_state();           // forces RX
                gDisplayDirty = true;
            }
        }
        if (gTotLatched.load() && !gPttHeld.load() && !gVoxActive.load())
            gTotLatched.store(false);

        // wake the screen when TX starts/stops (VOX) or authenticated traffic arrives
        bool txNow = gTransmitting.load();
        if (txNow != lastTx) { lastTx = txNow; display_wake(); gDisplayDirty = true; }
        uint32_t rxNow = gPktsReceived.load();
        if (rxNow != lastRxSeen) { lastRxSeen = rxNow; display_wake(); }

        handle_menu_buttons();
        if (gMenu == MENU_SCAN) scan_step();

        update_signal_bars();
        update_jitter_buffer();
        update_audio_meter();

        // Battery is sampled only while receiving/idle: the sag under TX load would
        // read as a lower charge level.
        if (!txNow && now - lastBat >= BAT_READ_MS) {
            lastBat     = now;
            float newV  = read_battery_voltage();
            gBatVoltage = (gBatVoltage == 0.0f) ? newV : (0.9f * gBatVoltage + 0.1f * newV);
            gBatPct      = lipo_pct(gBatVoltage);
            gBatMv       = (uint32_t)(gBatVoltage * 1000.0f);
            gBatWarning  = (gBatMv < BAT_LOW_MV);
            gBatCritical = (gBatMv < BAT_CRITICAL_MV);
            gDisplayDirty = true;

            // protect the cell: shut down when it is really empty (not when no battery is fitted)
            if (gBatMv > BAT_PRESENT_MV && gBatMv < BAT_SHUTDOWN_MV) {
                if (++batLowReads >= BAT_SHUTDOWN_READS) battery_shutdown();
            } else {
                batLowReads = 0;
            }
        }

        uint32_t idleMs = now - gLastActivity;
        if (!gDisplayOff && !gDisplayDimmed && idleMs >= DISPLAY_DIM_MS) {
            gDisplayDimmed = true;
            oled_cmd(0x81);
            oled_cmd(0x10);
        }
        if (!gDisplayOff && gDisplayDimmed && idleMs >= DISPLAY_OFF_MS) {
            gDisplayOff    = true;
            gDisplayDimmed = false;
            oled_cmd(0xAE);
        }

        if (gBatCritical) gDisplayDirty = true;   // keep the icon blinking

        if (gDisplayDirty.load() && !gDisplayOff && (now - lastDisplay >= DISPLAY_UPDATE_MS)) {
            lastDisplay   = now;
            gDisplayDirty = false;
            update_display();
        }

        if (now - lastRejLog >= 5000) {
            lastRejLog = now;
            uint32_t rej = gPktsRejected.exchange(0);
            if (rej) Serial.printf("[RX] %lu packets failed authentication (key/encryption/channel mismatch or interference)\n",
                                   (unsigned long)rej);
        }

        settings_flush(now);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// ---- Setup / main loop ----------------------------------------------------

void setup() {
    Serial.begin(115200);
    gUnitId = unit_id_from_mac();
    Serial.printf("\n%s firmware v%s  (encryption=%d unit=%04x)\n", FW_NAME, FW_VERSION, RADIO_ENCRYPTION, gUnitId);
    if (RADIO_ENCRYPTION && RADIO_KEY_IS_DEFAULT)
        Serial.println("WARNING: using the public default RADIO_KEY - create include/secrets.h");

    esp_adc_cal_characterize(ADC_UNIT_1, ADC_ATTEN_DB_11, ADC_WIDTH_BIT_12, 1100, &adcChars);
    analogReadResolution(12);
    analogSetAttenuation(ADC_11db);

    for (uint8_t i = 0; i < 5; i++) {
        pinMode(BTN_PINS[i], INPUT_PULLUP);
        btnStates[i] = {};
    }

    Wire.begin(OLED_SDA_PIN, OLED_SCL_PIN);
    Wire.setClock(400000);
    if (!oled_begin()) Serial.println("OLED init failed - check wiring/address (continuing without display)");

    draw_splash_screen();

    settings_load();
    radio_init();
    i2s_speaker_init();
    i2s_mic_init();

    gBatVoltage = read_battery_voltage();
    gBatPct     = lipo_pct(gBatVoltage);
    gBatMv      = (uint32_t)(gBatVoltage * 1000.0f);
    gBatWarning  = (gBatMv < BAT_LOW_MV);
    gBatCritical = (gBatMv < BAT_CRITICAL_MV);

    gSignalWindowStart = millis();
    gLastActivity      = millis();
    gJbLastAdjust      = millis();

    txQueue       = xQueueCreate(TX_RING_PKTS, sizeof(TxPacket));
    rxQueue       = xQueueCreate(RX_RING_PKTS, sizeof(RxFrame));
    sidetoneQueue = xQueueCreate(4,            sizeof(RxFrame));
    radioMutex    = xSemaphoreCreateMutex();

    configASSERT(txQueue);
    configASSERT(rxQueue);
    configASSERT(sidetoneQueue);
    configASSERT(radioMutex);

    // keep the splash readable (longer when the insecure default key is in use)
    delay((RADIO_ENCRYPTION && RADIO_KEY_IS_DEFAULT) ? 2500 : 1200);
    draw_main_screen();   // show channel/TX/RX screen before the tasks take over the display

    // cap/tx/rx on core 1 (radio-bound), play/ui on core 0 (audio DMA-bound)
    xTaskCreatePinnedToCore(task_capture,  "cap",  6144, nullptr, 4, nullptr, 1);
    xTaskCreatePinnedToCore(task_transmit, "tx",   3072, nullptr, 5, nullptr, 1);
    xTaskCreatePinnedToCore(task_receive,  "rx",   5120, nullptr, 5, nullptr, 1);
    xTaskCreatePinnedToCore(task_playback, "play", 3072, nullptr, 4, nullptr, 0);
    xTaskCreatePinnedToCore(task_ui,       "ui",   4096, nullptr, 2, nullptr, 0);

    gDisplayDirty = true;
}

void loop() {
    vTaskDelay(portMAX_DELAY);
}
