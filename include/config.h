#pragma once
#include <stdint.h>

// ============================================================================
//  Everything you may want to change lives here.
//  Items marked [LINK] must be the same on every unit: reflash them together.
// ============================================================================

#define FW_VERSION "3.0.0"

// ---- Display ---------------------------------------------------------------
// 0.96" modules are usually SSD1306, 1.3" ones usually SH1106, whatever the shop says.
// Wrong choice = shifted picture with a strip of random dots at the edge.
#define OLED_SSD1306  1
#define OLED_SH1106   2
#ifndef OLED_DRIVER
#define OLED_DRIVER   OLED_SSD1306
#endif
#define OLED_ADDR     0x3C
#define OLED_DIM_MS   15000     // dim after this long without a button press or a call
#define OLED_OFF_MS   30000     // ...and switch off; 0 = never

// ---- Pins ------------------------------------------------------------------
// See "Hardware notes" in the README before moving any of these.
#define NRF_CE_PIN      4
#define NRF_CSN_PIN     5
#define NRF_SCK_PIN     18
#define NRF_MOSI_PIN    23
#define NRF_MISO_PIN    19

#define OLED_SDA_PIN    21
#define OLED_SCL_PIN    22

#define SPK_BCLK_PIN    26
#define SPK_WS_PIN      25
#define SPK_DATA_PIN    27

#define MIC_SD_PIN      32
#define MIC_WS_PIN      33
#define MIC_SCK_PIN     14

#define BTN_UP_PIN      13
#define BTN_DOWN_PIN    12
#define BTN_BACK_PIN    2
#define BTN_SELECT_PIN  15
#define BTN_PTT_PIN     16

#define BAT_ADC_PIN     34
#define BAT_R1          100000   // battery + to ADC pin
#define BAT_R2          100000   // ADC pin to GND

// ---- Channels [LINK] -------------------------------------------------------
// rf = MHz above 2400. Only 2402..2482 keeps the whole signal inside the 2400-2483.5 MHz
// licence-free band. Names are shown on screen, at most 10 characters.
struct ChannelDef { uint8_t rf; const char *name; };
static constexpr ChannelDef CHANNELS[] = {
    { 2, "Calling"}, {10, "Ch 2"}, {18, "Ch 3"}, {26, "Ch 4"}, {34, "Ch 5"}, {42, "Ch 6"},
    {50, "Ch 7"},    {58, "Ch 8"}, {66, "Ch 9"}, {74, "Ch 10"}, {80, "Emergency"},
};
static constexpr int CHANNEL_COUNT = sizeof(CHANNELS) / sizeof(CHANNELS[0]);

constexpr bool channelsInBand() {
    for (const ChannelDef &c : CHANNELS) if (c.rf < 2 || c.rf > 82) return false;
    return true;
}
static_assert(channelsInBand(), "a channel is outside the 2402-2482 MHz range");

// ---- Radio [LINK] ----------------------------------------------------------
// Slower reaches further: RF24_250KBPS hears signals about 9 dB weaker than RF24_1MBPS,
// but needs genuine nRF24L01+ chips and is more exposed to Wi-Fi interference.
#define NRF_DATA_RATE   RF24_1MBPS
#define NRF_ADDRESS     {0xE1, 0xF0, 0xF0, 0xE8, 0xE8}
// Not [LINK]. Try RF24_PA_HIGH or RF24_PA_LOW if the 3.3 V supply is weak.
#define NRF_PA_LEVEL    RF24_PA_MAX

// ---- Encryption [LINK] -----------------------------------------------------
// 1 = encrypted, 0 = clear audio. Put your own key in include/secrets.h (copy
// secrets.example.h); that file is not committed. The key below is public.
#ifndef RADIO_ENCRYPTION
#define RADIO_ENCRYPTION 1
#endif
#if __has_include("secrets.h")
#include "secrets.h"
constexpr bool keyIsSet() {
    for (uint8_t b : RADIO_KEY) if (b) return true;
    return false;
}
static_assert(keyIsSet(), "include/secrets.h still holds the all-zero example key");
#else
#define RADIO_KEY_IS_PUBLIC 1
static constexpr uint8_t RADIO_KEY[32] = {
    0x9e,0x37,0x79,0xb9,0x7f,0x4a,0x7c,0x15,0xf3,0x9c,0xc0,0x60,0x5c,0xed,0xc8,0x34,
    0x10,0x82,0x27,0x6b,0xf3,0xa2,0x72,0xd9,0xe3,0xb2,0x67,0x12,0x95,0x0f,0x9c,0x4a
};
#endif

// ---- Audio -----------------------------------------------------------------
#define MIC_GAIN_DB     24.0f   // before the automatic gain; lower it if loud voices distort
#define SIDETONE_DB     -15.0f  // your own voice in the speaker, relative to the volume

// ---- Behaviour -------------------------------------------------------------
#define TX_TIMEOUT_MS   120000  // stop transmitting after this long; 0 = no limit
