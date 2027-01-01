#include "screens.h"
#include <stdio.h>
#include <string.h>
#include "config.h"
#include "wt_dsp.h"

using namespace wt;

// 128x64, one colour. Rules of the house: a number or an icon before a word; white areas mean
// "active", so a filled bar at the bottom always means you are on air; nothing blinks unless
// it needs attention.
namespace {

constexpr int W = 128, H = 64;

const uint8_t *const kBold  = u8g2_font_helvB08_tr;        // titles and selections
const uint8_t *const kText  = u8g2_font_haxrcorp4089_tr;   // everything else
const uint8_t *const kDigit = u8g2_font_logisoso28_tn;     // the one big number per page

// ---- Icons, drawn as text so they can be edited by eye ------------------------------

template <int N> struct Icon {
    uint8_t w = 0, h = 0;
    uint8_t bits[2 * N] = {};
    constexpr Icon(const char *const (&rows)[N]) : h(N) {
        for (int y = 0; y < N; y++)
            for (int x = 0; rows[y][x]; x++) {
                if (x + 1 > w) w = (uint8_t)(x + 1);
                if (rows[y][x] == '#') bits[2 * y + x / 8] |= (uint8_t)(1 << (x % 8));
            }
    }
};

template <int N> void icon(u8g2_t *u, int x, int y, const Icon<N> &i) {
    // Rows are stored 16 pixels wide; mask off the unused part by clipping.
    u8g2_SetClipWindow(u, x, y, x + i.w, y + i.h);
    u8g2_DrawXBM(u, x, y, 16, i.h, i.bits);
    u8g2_SetMaxClipWindow(u);
}

constexpr const char *const kSpeakerArt[] = {
    "....#......",
    "...##...#..",
    "..###.#..#.",
    "#####..#..#",
    "#####..#..#",
    "#####..#..#",
    "..###.#..#.",
    "...##...#..",
    "....#......"};
constexpr const char *const kMuteArt[] = {
    "....#......",
    "...##......",
    "..###.#...#",
    "#####..#.#.",
    "#####...#..",
    "#####..#.#.",
    "..###.#...#",
    "...##......",
    "....#......"};
constexpr const char *const kMicArt[] = {
    "...###...",
    "...###...",
    "...###...",
    "#..###..#",
    "#..###..#",
    ".#.....#.",
    "..#####..",
    "....#....",
    "..#####.."};
constexpr const char *const kChannelArt[] = {
    "#..###..#",
    "#.#...#.#",
    "#.#.#.#.#",
    "#.#...#.#",
    "#..###..#",
    "....#....",
    "....#....",
    "...###...",
    "..#####.."};
constexpr const char *const kSquelchArt[] = {
    "#########",
    ".#.....#.",
    "..#...#..",
    "...#.#...",
    "....#....",
    "....#....",
    "....#....",
    "....#....",
    "....#...."};
constexpr const char *const kVoxArt[] = {
    "....#....",
    "....#....",
    "..#.#.#..",
    "..#.#.#..",
    "#.#.#.#.#",
    "..#.#.#..",
    "..#.#.#..",
    "....#....",
    "....#...."};
constexpr const char *const kScanArt[] = {
    "..####...",
    ".#....#..",
    "#......#.",
    "#......#.",
    "#......#.",
    "#......#.",
    ".#....##.",
    "..####.##",
    "........#"};
constexpr const char *const kBeepArt[] = {
    "...###...",
    "..#...#..",
    ".#.....#.",
    ".#.....#.",
    ".#.....#.",
    ".#.....#.",
    "#########",
    ".........",
    "...###..."};
constexpr const char *const kEarArt[] = {
    "..####...",
    ".#....#..",
    "#..##..#.",
    "#.#..#.#.",
    "...#.#.#.",
    "...#..#..",
    "....#.#..",
    "#...#.#..",
    ".###.#..."};
constexpr const char *const kToneArt[] = {
    ".........",
    "..#......",
    ".#.#.....",
    ".#.#.....",
    "#...#...#",
    ".....#.#.",
    ".....#.#.",
    "......#..",
    "........."};
constexpr const char *const kInfoArt[] = {
    "..#####..",
    ".#.....#.",
    "#...#...#",
    "#.......#",
    "#..##...#",
    "#...#...#",
    "#..###..#",
    ".#.....#.",
    "..#####.."};
constexpr const char *const kLockArt[] = {
    "..###..",
    ".#...#.",
    ".#...#.",
    "#######",
    "###.###",
    "###.###",
    "#######"};
constexpr const char *const kPlugArt[] = {
    "..#.#..",
    "..#.#..",
    "#######",
    "#######",
    ".#####.",
    "..###..",
    "...#..."};
constexpr const char *const kWarnArt[] = {
    ".......#.......",
    "......###......",
    "......###......",
    ".....##.##.....",
    ".....##.##.....",
    "....###.###....",
    "....###.###....",
    "...####.####...",
    "...####.####...",
    "..###########..",
    "..#####.#####..",
    ".######.######.",
    ".#############."};

constexpr Icon kSpeaker(kSpeakerArt);
constexpr Icon kMute(kMuteArt);
constexpr Icon kMic(kMicArt);
constexpr Icon kChannel(kChannelArt);
constexpr Icon kSquelch(kSquelchArt);
constexpr Icon kVox(kVoxArt);
constexpr Icon kScan(kScanArt);
constexpr Icon kBeep(kBeepArt);
constexpr Icon kEar(kEarArt);
constexpr Icon kTone(kToneArt);
constexpr Icon kInfo(kInfoArt);
constexpr Icon kLock(kLockArt);
constexpr Icon kPlug(kPlugArt);
constexpr Icon kWarn(kWarnArt);

// ---- Building blocks ---------------------------------------------------------------

int width(u8g2_t *u, const char *s) { return u8g2_GetStrWidth(u, s); }
void left(u8g2_t *u, int x, int y, const char *s) { u8g2_DrawStr(u, x, y, s); }
void right(u8g2_t *u, int x, int y, const char *s) { u8g2_DrawStr(u, x - width(u, s), y, s); }
void centre(u8g2_t *u, int x, int y, const char *s) { u8g2_DrawStr(u, x - width(u, s) / 2, y, s); }

struct Str {
    char s[24];
    explicit Str(const char *text) { snprintf(s, sizeof(s), "%s", text); }
    template <typename... A> Str(const char *fmt, A... a) { snprintf(s, sizeof(s), fmt, a...); }
    operator const char *() const { return s; }
};

const char *voxName(uint8_t v) {
    static const char *const n[] = {"Off", "Low", "Med", "High"};
    return n[v > 3 ? 0 : v];
}

bool blink(const View &v, uint32_t periodMs) { return (v.nowMs / (periodMs / 2)) & 1; }

void signalBars(u8g2_t *u, int x, int y, uint8_t bars) {
    for (int i = 0; i < 4; i++) {
        const int h = 2 * (i + 1);
        if (i < bars) u8g2_DrawBox(u, x + 4 * i, y + 8 - h, 3, h);
        else          u8g2_DrawBox(u, x + 4 * i, y + 7, 3, 1);
    }
}

void battery(u8g2_t *u, const View &v) {
    if (!v.batteryPresent) { icon(u, W - 7, 0, kPlug); return; }
    if (v.batteryCritical && blink(v, 800)) return;
    u8g2_DrawFrame(u, W - 17, 0, 15, 8);
    u8g2_DrawBox(u, W - 2, 2, 2, 4);
    const int fill = (v.batteryPct * 11 + 50) / 100;
    if (fill) u8g2_DrawBox(u, W - 15, 2, fill, 4);
    if (v.batteryLow) {
        u8g2_SetFont(u, kText);
        right(u, W - 20, 8, "LOW");
    }
}

void statusBar(u8g2_t *u, const View &v) {
    signalBars(u, 0, 0, v.bars);
    int x = 21;
    if (RADIO_ENCRYPTION) { icon(u, x, 0, kLock); x += 12; }
    if (v.settings.vox) {
        u8g2_SetFont(u, kText);
        left(u, x, 8, "VOX");
    }
    battery(u, v);
}

void meter(u8g2_t *u, int x, int y, uint16_t level, int bars) {
    const int lit = meterBars(level, (uint8_t)bars);
    for (int i = 0; i < bars; i++) {
        if (i < lit) u8g2_DrawBox(u, x + 4 * i, y, 3, 7);
        else         u8g2_DrawBox(u, x + 4 * i, y + 3, 3, 1);
    }
}

// The whole band with a tick per channel, so you see where you are at a glance.
void bandStrip(u8g2_t *u, int y, uint8_t current) {
    const int lo = CHANNELS[0].rf, hi = CHANNELS[CHANNEL_COUNT - 1].rf;
    for (int i = 0; i < CHANNEL_COUNT; i++) {
        const int x = 4 + (CHANNELS[i].rf - lo) * (W - 9) / (hi > lo ? hi - lo : 1);
        if (i == current) {
            u8g2_DrawBox(u, x - 1, y, 3, 8);
        } else {
            u8g2_DrawVLine(u, x, y + 5, 3);
        }
    }
    u8g2_DrawHLine(u, 0, y + 9, W);
}

void frequency(u8g2_t *u, int x, int y, uint8_t ch) {
    left(u, x, y, Str("2.%03u GHz", 400u + CHANNELS[ch].rf));
}

// ---- Home --------------------------------------------------------------------------

constexpr int kFoot = 47;   // top of the bottom bar

void footTransmit(u8g2_t *u, const View &v) {
    u8g2_DrawRBox(u, 0, kFoot, W, H - kFoot, 3);
    u8g2_SetDrawColor(u, 0);
    icon(u, 6, kFoot + 4, kMic);
    const uint32_t left_s = TX_TIMEOUT_MS / 1000 - v.txMs / 1000;
    const bool ending = TX_TIMEOUT_MS && left_s <= 10;
    u8g2_SetFont(u, kBold);
    if (ending) {
        if (!blink(v, 500)) right(u, W - 6, kFoot + 13, Str("-%us", (unsigned)left_s));
    } else {
        right(u, W - 6, kFoot + 13, Str("%u:%02u", (unsigned)(v.txMs / 60000), (unsigned)(v.txMs / 1000 % 60)));
    }
    meter(u, 21, kFoot + 5, v.meter, 18);
    u8g2_SetDrawColor(u, 1);
}

void footReceive(u8g2_t *u, const View &v) {
    u8g2_DrawRFrame(u, 0, kFoot, W, H - kFoot, 3);
    icon(u, 6, kFoot + 4, v.settings.volume ? kSpeaker : kMute);
    meter(u, 22, kFoot + 5, v.meter, 18);
    u8g2_SetFont(u, kBold);
    right(u, W - 6, kFoot + 13, Str("%04X", v.talker));
}

void footTimeout(u8g2_t *u, const View &v) {
    u8g2_DrawRFrame(u, 0, kFoot, W, H - kFoot, 3);
    u8g2_SetFont(u, kBold);
    if (!blink(v, 700)) centre(u, W / 2, kFoot + 13, v.settings.vox ? "Time-out" : "Time-out: let go");
}

void footIdle(u8g2_t *u, const View &v) {
    u8g2_SetFont(u, kText);
    u8g2_DrawHLine(u, 0, kFoot, W);
    if (v.found) { centre(u, W / 2, H - 4, "Call found"); return; }
    const Settings &s = v.settings;
    icon(u, 2, kFoot + 5, s.volume ? kSpeaker : kMute);
    left(u, 17, H - 4, s.volume ? (const char *)Str("%u", s.volume) : "Mute");
    icon(u, 48, kFoot + 5, kSquelch);
    left(u, 61, H - 4, s.squelch ? (const char *)Str("%u", s.squelch) : "Off");
    right(u, W - 2, H - 4, Str("%04X", v.unitId));
}

void home(u8g2_t *u, const View &v) {
    statusBar(u, v);

    const uint8_t ch = v.settings.channel;
    u8g2_SetFont(u, kDigit);
    left(u, 0, 42, Str("%02u", ch + 1));
    u8g2_SetFont(u, kBold);
    left(u, 46, 27, CHANNELS[ch].name);
    u8g2_SetFont(u, kText);
    frequency(u, 46, 39, ch);

    if (v.timedOut)          footTimeout(u, v);
    else if (v.transmitting) footTransmit(u, v);
    else if (v.talker)       footReceive(u, v);
    else                     footIdle(u, v);
}

// ---- Menu --------------------------------------------------------------------------

void menuIcon(u8g2_t *u, int x, int y, Item i) {
    switch (i) {
        case Item::Channel:     icon(u, x, y, kChannel); break;
        case Item::Volume:      icon(u, x, y, kSpeaker); break;
        case Item::Squelch:     icon(u, x, y, kSquelch); break;
        case Item::Vox:         icon(u, x, y, kVox);     break;
        case Item::Scan:        icon(u, x, y, kScan);    break;
        case Item::Beep:        icon(u, x, y, kBeep);    break;
        case Item::Sidetone:    icon(u, x, y, kEar);     break;
        case Item::SpeakerTest: icon(u, x, y, kTone);    break;
        case Item::About:       icon(u, x, y, kInfo);    break;
    }
}

const char *menuLabel(Item i) {
    static const char *const n[kItemCount] = {"Channel", "Volume", "Squelch", "VOX", "Scan",
                                              "End beep", "Hear myself", "Speaker test", "About"};
    return n[(int)i];
}

Str menuValue(const Settings &s, Item i) {
    switch (i) {
        case Item::Channel:  return Str("%u", s.channel + 1);
        case Item::Volume:   return s.volume ? Str("%u", s.volume) : Str("Mute");
        case Item::Squelch:  return s.squelch ? Str("%u", s.squelch) : Str("Off");
        case Item::Vox:      return Str(voxName(s.vox));
        case Item::Beep:     return Str(s.beep ? "On" : "Off");
        case Item::Sidetone: return Str(s.sidetone ? "On" : "Off");
        default:             return Str("");
    }
}

void menu(u8g2_t *u, const View &v) {
    constexpr int kRows = 4, kRowH = 16;
    int first = v.menuIndex - 1;                  // keep one row of context above
    if (first > kItemCount - kRows) first = kItemCount - kRows;
    if (first < 0) first = 0;

    for (int r = 0; r < kRows; r++) {
        const int  i = first + r, y = r * kRowH;
        const bool sel = i == v.menuIndex;
        if (sel) {
            u8g2_DrawRBox(u, 0, y, W - 6, kRowH, 3);
            u8g2_SetDrawColor(u, 0);
        }
        menuIcon(u, 5, y + 3, (Item)i);
        u8g2_SetFont(u, sel ? kBold : kText);
        left(u, 21, y + 12, menuLabel((Item)i));
        right(u, W - 11, y + 12, menuValue(v.settings, (Item)i));
        u8g2_SetDrawColor(u, 1);
    }

    for (int y = 1; y < H; y += 4) u8g2_DrawPixel(u, W - 2, y);
    const int thumb = H * kRows / kItemCount;
    u8g2_DrawBox(u, W - 3, first * (H - thumb) / (kItemCount - kRows), 3, thumb);
}

// ---- Settings pages ----------------------------------------------------------------

template <int N> void title(u8g2_t *u, const Icon<N> &i, const char *text) {
    icon(u, 0, 0, i);
    u8g2_SetFont(u, kBold);
    left(u, 15, 9, text);
}

// One big value with a bar of steps below it.
template <int N>
void gauge(u8g2_t *u, const Icon<N> &i, const char *name, uint8_t value, uint8_t max, const char *zero) {
    title(u, i, name);
    if (value) {
        u8g2_SetFont(u, kDigit);
        centre(u, W / 2, 44, Str("%u", value));
    } else {
        u8g2_SetFont(u, u8g2_font_helvB14_tr);
        centre(u, W / 2, 38, zero);
    }
    const int cell = W / max, x0 = (W - cell * max + 1) / 2;
    for (int k = 0; k < max; k++) {
        if (k < value) u8g2_DrawBox(u, x0 + k * cell, 52, cell - 1, 12);
        else           u8g2_DrawBox(u, x0 + k * cell, 62, cell - 1, 2);
    }
}

void upDownArrows(u8g2_t *u, int x, int cy) {
    for (int i = 0; i < 5; i++) {
        u8g2_DrawHLine(u, x + 4 - i, cy - 9 + i, 2 * i + 1);
        u8g2_DrawHLine(u, x + 4 - i, cy + 9 - i, 2 * i + 1);
    }
}

void channelPage(u8g2_t *u, const View &v) {
    const uint8_t ch = v.settings.channel;
    u8g2_SetFont(u, kDigit);
    left(u, 18, 34, Str("%02u", ch + 1));
    u8g2_SetFont(u, kBold);
    left(u, 60, 18, CHANNELS[ch].name);
    u8g2_SetFont(u, kText);
    frequency(u, 60, 31, ch);
    upDownArrows(u, 1, 20);
    bandStrip(u, 50, ch);
}

void scanPage(u8g2_t *u, const View &v) {
    title(u, kScan, "Scanning");
    u8g2_SetFont(u, kText);
    right(u, W, 9, "BACK stops");
    u8g2_SetFont(u, kDigit);
    left(u, 18, 43, Str("%02u", v.scanChannel + 1));
    u8g2_SetFont(u, kText);
    frequency(u, 60, 33, v.scanChannel);
    bandStrip(u, 53, v.scanChannel);
}

void row(u8g2_t *u, int y, const char *label, const char *value) {
    left(u, 0, y, label);
    right(u, W, y, value);
}

void aboutPage(u8g2_t *u, const View &v) {
    title(u, kInfo, Str("Unit %04X", v.unitId));
    u8g2_SetFont(u, kText);
    right(u, W, 9, "v" FW_VERSION);
    u8g2_DrawHLine(u, 0, 13, W);

    if (v.batteryPresent) row(u, 25, "Battery", Str("%u.%02u V  %u%%", v.batteryMv / 1000, v.batteryMv % 1000 / 10, v.batteryPct));
    else                  row(u, 25, "Power", "USB");
    const uint32_t total = v.received + v.lost;
    row(u, 37, "Packets", Str("%lu", (unsigned long)v.received));
    row(u, 49, "Lost", total ? (const char *)Str("%lu.%lu %%", (unsigned long)(1000ULL * v.lost / total / 10),
                                                 (unsigned long)(1000ULL * v.lost / total % 10)) : "-");
#if !RADIO_ENCRYPTION
    row(u, 61, "Encryption", "Off");
#elif defined(RADIO_KEY_IS_PUBLIC)
    row(u, 61, "Encryption", "Example key!");
#else
    row(u, 61, "Encryption", "On");
#endif
}

void radioFailure(u8g2_t *u, const View &v) {
    icon(u, (W - 15) / 2, 4, kWarn);
    u8g2_SetFont(u, kBold);
    centre(u, W / 2, 33, "No radio module");
    u8g2_SetFont(u, kText);
    centre(u, W / 2, 46, "Check nRF24 wiring and 3.3 V");
    for (int i = 0; i < 3; i++) {
        const int x = W / 2 - 8 + 8 * i;
        if (i == (int)(v.nowMs / 400 % 3)) u8g2_DrawBox(u, x - 1, 56, 4, 4);
        else                               u8g2_DrawBox(u, x, 57, 2, 2);
    }
}

}  // namespace

void drawScreen(u8g2_t *u, const View &v) {
    u8g2_ClearBuffer(u);
    u8g2_SetFontMode(u, 1);
    u8g2_SetBitmapMode(u, 1);
    u8g2_SetDrawColor(u, 1);

    // Being on air is always visible, whatever page is open.
    const bool busy = v.transmitting || v.timedOut;
    if (!v.radioOk && v.page == Page::Home) { radioFailure(u, v); return; }
    switch (busy ? Page::Home : v.page) {
        case Page::Home:        home(u, v); break;
        case Page::Menu:        menu(u, v); break;
        case Page::Channel:     channelPage(u, v); break;
        case Page::Volume:      gauge(u, kSpeaker, "Volume", v.settings.volume, kVolumeMax, "Mute"); break;
        case Page::Squelch:     gauge(u, kSquelch, "Squelch", v.settings.squelch, kSquelchMax, "Off"); break;
        case Page::SpeakerTest: gauge(u, kTone, "Speaker test", v.settings.volume, kVolumeMax, "Mute"); break;
        case Page::Scan:        scanPage(u, v); break;
        case Page::About:       aboutPage(u, v); break;
    }
}
