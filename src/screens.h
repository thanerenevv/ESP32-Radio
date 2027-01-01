#pragma once
#include <stdint.h>
#include <clib/u8g2.h>
#include "wt_ui.h"

// Everything the display shows. Drawing is a pure function of this struct: no globals, no
// hardware, so tools/ui_preview can render the very same code on a PC.
struct View {
    uint32_t     nowMs = 0;
    wt::Page     page = wt::Page::Home;
    wt::Settings settings;
    uint8_t      menuIndex = 0, scanChannel = 0;
    bool         found = false;             // a scan just stopped here

    bool         radioOk = true;
    bool         transmitting = false, timedOut = false;
    uint32_t     txMs = 0;
    uint16_t     talker = 0;                // 0 = nobody is talking
    uint8_t      bars = 0;                  // link quality 0..4
    uint16_t     meter = 0;                 // audio peak 0..32767

    bool         batteryPresent = true, batteryLow = false, batteryCritical = false;
    uint8_t      batteryPct = 100;
    uint16_t     batteryMv = 4200;

    uint16_t     unitId = 0;
    uint32_t     received = 0, lost = 0;
};

void drawScreen(u8g2_t *u, const View &v);
