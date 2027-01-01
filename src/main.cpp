#include "app.h"
#include "wt_playout.h"

// ESP32 walkie-talkie.
//
//   mic task --txQueue--> radio task --speakerQueue--> speaker task
//                             ^                             ^
//                             +---- Shared (app.h) ---- ui task
//
// Each peripheral is used by exactly one task: the nRF24 by the radio task, one I2S port each
// by the mic and speaker tasks, and the display, buttons, battery and flash by the ui task.

Shared             g;
wt::CounterReserve txCounter;
uint16_t           unitId;
QueueHandle_t      txQueue;
QueueHandle_t      speakerQueue;

void setup() {
    Serial.begin(115200);
    unitId = wt::unitIdFromMac(ESP.getEfuseMac());
    Serial.printf("\nESP32 walkie-talkie %s, unit %04X\n", FW_VERSION, unitId);
#if RADIO_ENCRYPTION && defined(RADIO_KEY_IS_PUBLIC)
    Serial.println("WARNING: using the public example key. See include/secrets.example.h");
#endif

    txQueue      = xQueueCreate(8, sizeof(wt::VoiceFrame));
    speakerQueue = xQueueCreate(wt::Playout::kCapacity, sizeof(wt::VoiceFrame));
    configASSERT(txQueue && speakerQueue);
    audioBegin();

    // The ui task starts first: it loads the settings the others depend on.
    xTaskCreatePinnedToCore(uiTask, "ui", 6144, nullptr, 2, nullptr, 0);
}

void loop() { vTaskDelete(nullptr); }
