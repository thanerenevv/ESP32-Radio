#pragma once
#include <Arduino.h>
#include <RF24.h>   // for RF24_PA_* / RF24_*MBPS enums used below

// ============================================================================
//  ESP32 Walkie-Talkie — build configuration
//  Target: ESP32 (classic, dual-core) on the esp32dev board, Arduino framework.
//  All over-the-air format constants must match on BOTH units. Reflash together.
// ============================================================================

#define FW_VERSION          "2.1.0"
#define FW_NAME             "ESP32 WT"

// ---- Display ---------------------------------------------------------------
// 0 = SSD1306 controller, 1 = SH1106 controller (many "1.3 inch" 128x64 modules).
// With the wrong setting an SH1106 shows a 2-pixel shifted / garbled picture.
#define OLED_DRIVER_SH1106  0

// ---- Pin map ---------------------------------------------------------------
// NOTE (hardware): several buttons sit on ESP32 boot strapping pins:
//   GPIO2  (BACK)   - must be low/floating to enter download mode
//   GPIO12 (DOWN)   - selects flash voltage; it must NOT be pulled HIGH at boot
//                     (use the internal pull-up only, no external pull-up)
//   GPIO15 (SELECT) - low at boot silences the boot log
// PTT was moved off GPIO0 (BOOT button / USB auto-reset line) to GPIO16 so a
// tethered USB port can no longer hold it low and false-key TX.
// See README "Hardware notes".

#define NRF_CE_PIN          4
#define NRF_CSN_PIN         5
#define NRF_SCK_PIN         18
#define NRF_MOSI_PIN        23
#define NRF_MISO_PIN        19

#define OLED_SDA_PIN        21
#define OLED_SCL_PIN        22
#define OLED_ADDR           0x3C

#define I2S_BCLK_PIN        26
#define I2S_WCLK_PIN        25
#define I2S_DATA_PIN        27

#define I2S_MIC_SD_PIN      32
#define I2S_MIC_WS_PIN      33
#define I2S_MIC_SCK_PIN     14

#define BTN_UP_PIN          13
#define BTN_DOWN_PIN        12
#define BTN_BACK_PIN        2
#define BTN_SELECT_PIN      15
#define BTN_PTT_PIN         16

// Battery divider: 100k/100k halves the cell voltage. Put a ~100 nF capacitor
// from the ADC pin to GND, otherwise the ESP32 ADC reads low and noisy through
// this high-impedance divider.
#define BAT_ADC_PIN         34
#define BAT_R1              100000.0f
#define BAT_R2              100000.0f

// ---- Channels --------------------------------------------------------------
// CHANNEL_LIST holds the nRF24 RF channel register values (RF = 2400 + n MHz).
// All channels stay inside the 2400-2483.5 MHz ISM band with room for the 2 MHz
// wide 2 Mbps signal, and are spaced 7 MHz apart.
// CHANNEL_NAMES is optional free text shown in the UI (keep <= 10 chars).
static const uint8_t  CHANNEL_LIST[] = {5,12,19,26,33,40,47,54,61,68,75};
static const char * const CHANNEL_NAMES[] = {
    "Calling","Ch 2","Ch 3","Ch 4","Ch 5","Ch 6","Ch 7","Ch 8","Ch 9","Ch 10","Ch 11"
};
#define CHANNEL_COUNT       11
#define DEFAULT_CHANNEL_IDX 0
static_assert(sizeof(CHANNEL_LIST) / sizeof(CHANNEL_LIST[0]) == CHANNEL_COUNT, "CHANNEL_LIST length");
static_assert(sizeof(CHANNEL_NAMES) / sizeof(CHANNEL_NAMES[0]) == CHANNEL_COUNT, "CHANNEL_NAMES length");
static inline uint16_t channel_mhz(uint8_t idx) { return (uint16_t)(2400 + CHANNEL_LIST[idx]); }

// ---- Radio link ------------------------------------------------------------
#define NRF_PAYLOAD_SIZE    32
#define NRF_PA_LEVEL        RF24_PA_MAX     // lower (e.g. RF24_PA_HIGH) if your 3V3 rail is weak
#define NRF_DATA_RATE       RF24_2MBPS
// Not the address used by the RF24 examples, so stray example sketches nearby
// don't share your pipe. Must match on every unit.
#define NRF_PIPE_ADDR       0xD2C3B4A596LL

// ---- Microphone gain -------------------------------------------------------
// This left-shift is applied before the DSP chain and AGC so the AGC operates
// on a well-conditioned signal. Each step doubles the level:
//   0 = no boost  1 = 2x  2 = 4x  3 = 8x  4 = 16x
// Start at 3 (8x). If the mic still clips your loud voice, reduce to 2.
#define MIC_PREGAIN_SHIFT   3

// ---- Audio / codec ---------------------------------------------------------
// Packet wire layout (see packet.h), 10-byte header + 4-byte tag:
//   typeLen(1) nonce(4) unit(2) adpcmPred(2) adpcmIdx(1) | tag(4) | data
// leaving 32-14 = 18 data bytes => 36 ADPCM samples per packet.
// MIC_CAPTURE_SAMPLES is a clean multiple of ADPCM_SAMPLES_PER_PKT so every
// transmitted packet is full (no tiny tail packets).
#define SAMPLE_RATE             8000
#define ADPCM_BYTES_PER_PKT     18
#define ADPCM_SAMPLES_PER_PKT   36
#define MIC_CAPTURE_SAMPLES     108     // 3 * ADPCM_SAMPLES_PER_PKT (13.5 ms)

// ---- Over-the-air encryption ----------------------------------------------
// 1 = encrypt the audio payload with ChaCha20 (privacy from casual listeners on
// the same channel/address). Packets are authenticated with Poly1305 either way.
// 0 = clear audio (interoperates only with other builds that also use 0).
// BOTH units must use the SAME key and the SAME setting.
//
// Put your own 256-bit key in include/secrets.h (see secrets.h.example; the file
// is git-ignored). Without it the build falls back to the PUBLIC default key
// below, which gives no security, and warns at compile time and on the splash.
#define RADIO_ENCRYPTION    1
#if __has_include("secrets.h")
  #include "secrets.h"
  #define RADIO_KEY_IS_DEFAULT 0
#else
  #define RADIO_KEY_IS_DEFAULT 1
  static const uint8_t RADIO_KEY[32] = {
      0x9e,0x37,0x79,0xb9,0x7f,0x4a,0x7c,0x15,
      0xf3,0x9c,0xc0,0x60,0x5c,0xed,0xc8,0x34,
      0x10,0x82,0x27,0x6b,0xf3,0xa2,0x72,0xd9,
      0xe3,0xb2,0x67,0x12,0x95,0x0f,0x9c,0x4a
  };
  #if RADIO_ENCRYPTION
    #warning "Using the public default RADIO_KEY: create include/secrets.h (see secrets.h.example)"
  #endif
#endif

// ---- Timing ----------------------------------------------------------------
#define DEBOUNCE_MS         50
#define BAT_READ_MS         8000
#define DISPLAY_UPDATE_MS   150
#define SIGNAL_WINDOW_MS    2000

// ---- Queues ----------------------------------------------------------------
#define RX_RING_PKTS        16
#define TX_RING_PKTS        16

// ---- Squelch ---------------------------------------------------------------
// Compared directly against compute_energy() (sum of squared ADPCM nibble
// magnitudes over the packet, range 0..49 per nibble => 0..1764 for 36 samples).
// Linear; higher = harder to open. Once open, the squelch stays open for
// SQUELCH_HANG_MS so quiet syllables inside a transmission are not chopped out.
#define SQUELCH_DEFAULT     130
#define SQUELCH_MIN         0
#define SQUELCH_MAX         1700
#define SQUELCH_STEP        50
#define SQUELCH_HANG_MS     300

// ---- Volume ----------------------------------------------------------------
// 1..30 maps through LOG_VOL_TABLE (perceptual curve) in main.cpp.
#define VOLUME_DEFAULT      18
#define VOLUME_MIN          1
#define VOLUME_MAX          30

// ---- VOX (voice-activated transmit) ---------------------------------------
// Off by default. WARNING: with an open speaker this is feedback-prone; VOX is
// best with a headset. Energy is mean-square/256 of mic PCM (matches noise gate).
#define VOX_ENABLE_DEFAULT  false
#define VOX_OPEN_ENERGY     2500    // absolute mic-energy floor to start TX (mean-square/256)
#define VOX_NOISE_RATIO     4       // ...and must also exceed the tracked noise floor by this factor
#define VOX_ATTACK_FRAMES   3       // require this many consecutive loud frames (~40 ms) before keying
#define VOX_HANG_MS         800     // keep transmitting this long after voice stops

// ---- TX timeout (anti-stuck-PTT / channel hog) -----------------------------
#define TOT_MS              120000  // force RX after 120 s of continuous TX (0 = disabled)

// ---- Channel scan ----------------------------------------------------------
#define SCAN_DWELL_MS       150     // listen time per channel while scanning

// ---- Battery protection ----------------------------------------------------
// Below BAT_SHUTDOWN_MV (filtered, measured while not transmitting) for
// BAT_SHUTDOWN_READS consecutive readings the radio goes to deep sleep to protect
// the LiPo. Readings below BAT_PRESENT_MV are treated as "no battery connected"
// (e.g. USB-powered bench use) and ignored.
#define BAT_SHUTDOWN_MV     3000
#define BAT_PRESENT_MV      2000
#define BAT_SHUTDOWN_READS  3

// ---- LiPo discharge curve --------------------------------------------------
static const struct { float v; uint8_t pct; } LIPO_CURVE[] = {
    {4.20f,100},{4.15f,95},{4.11f,90},{4.05f,85},{4.00f,80},
    {3.95f,75}, {3.90f,70},{3.85f,65},{3.80f,60},{3.75f,55},
    {3.70f,50}, {3.65f,45},{3.60f,40},{3.55f,35},{3.50f,30},
    {3.45f,25}, {3.40f,20},{3.30f,15},{3.20f,10},{3.10f,5},{3.00f,0}
};
#define LIPO_CURVE_LEN ((int)(sizeof(LIPO_CURVE) / sizeof(LIPO_CURVE[0])))
