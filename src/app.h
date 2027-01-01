#pragma once
#include <Arduino.h>
#include <atomic>
#include "config.h"
#include "wt_packet.h"
#include "wt_ui.h"

// The only state shared between tasks. Every value has a single writer, named below, so no
// locks are needed. Everything else is private to its task.
struct Shared {
    // ui task: what the user wants
    std::atomic<bool>     txRequest{false};
    std::atomic<uint8_t>  channel{0};        // channel the radio should be on
    std::atomic<uint8_t>  volume{0}, squelch{0}, vox{0};
    std::atomic<bool>     beep{false}, sidetone{false}, speakerTest{false};

    // radio task
    std::atomic<bool>     radioOk{false};
    std::atomic<uint16_t> talker{0};         // unit ID being received, 0 = nobody
    std::atomic<int8_t>   heardOn{-1};       // channel it is received on, -1 = none
    std::atomic<uint8_t>  bars{0};
    std::atomic<uint32_t> received{0}, lost{0};

    // mic task
    std::atomic<bool>     voxOpen{false};
    std::atomic<uint16_t> micPeak{0};

    // speaker task
    std::atomic<uint32_t> speakerMs{0};      // last time it made a sound
    std::atomic<uint16_t> speakerPeak{0};
};

extern Shared             g;
extern wt::CounterReserve txCounter;
extern uint16_t           unitId;
extern QueueHandle_t      txQueue;        // mic -> radio
extern QueueHandle_t      speakerQueue;   // radio, mic -> speaker

void radioTask(void *);
void micTask(void *);
void speakerTask(void *);
void uiTask(void *);
void audioBegin();

namespace settings {
wt::Settings load();
// Saves changes once things are quiet; a flash write stalls both cores for a moment.
void service(const wt::Settings &now, bool idle);
}
