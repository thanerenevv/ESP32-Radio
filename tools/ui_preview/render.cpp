// Draws the real screens (src/screens.cpp) on a PC and writes them as raw 1-bit frames.
// Run preview.py, which compiles this and makes a PNG.
#include <stdio.h>
#include <string.h>
#include "screens.h"

using namespace wt;

static uint8_t nop(u8x8_t *, uint8_t, uint8_t, void *) { return 1; }

static void shot(u8g2_t *u, const char *name, const View &v) {
    drawScreen(u, v);
    printf("%s\n", name);
    for (int y = 0; y < 64; y++) {
        for (int x = 0; x < 128; x++) {
            const uint8_t b = u8g2_GetBufferPtr(u)[(y / 8) * 128 + x];
            putchar('0' + ((b >> (y % 8)) & 1));
        }
        putchar('\n');
    }
}

int main() {
    u8g2_t u;
    u8g2_Setup_ssd1306_i2c_128x64_noname_f(&u, U8G2_R0, nop, nop);

    View base;
    base.batteryPct = 76;
    base.batteryMv = 3985;
    base.unitId = 0xA3F2;
    base.received = 18234;
    base.lost = 97;
    base.settings.channel = 3;

    View v = base;
    shot(&u, "Home", v);
    v = base; v.talker = 0x1B07; v.bars = 4; v.meter = 9000;
    shot(&u, "Receiving", v);
    v = base; v.transmitting = true; v.txMs = 12400; v.meter = 14000; v.settings.vox = 2;
    shot(&u, "Transmitting", v);
    v = base; v.timedOut = true; v.batteryPct = 4; v.batteryLow = true;
    shot(&u, "Time-out, battery low", v);

    v = base; v.page = Page::Menu;
    shot(&u, "Menu", v);
    v.menuIndex = 6;
    shot(&u, "Menu, scrolled", v);
    v = base; v.page = Page::Channel;
    shot(&u, "Channel", v);
    v = base; v.page = Page::Scan; v.scanChannel = 7;
    shot(&u, "Scan", v);

    v = base; v.page = Page::Volume;
    shot(&u, "Volume", v);
    v = base; v.page = Page::Squelch; v.settings.squelch = 3;
    shot(&u, "Squelch", v);
    v = base; v.page = Page::About;
    shot(&u, "About", v);
    v = base; v.radioOk = false;
    shot(&u, "Radio missing", v);
}
