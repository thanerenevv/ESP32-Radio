#include "wt_ui.h"

namespace wt {

void Settings::clamp(uint8_t channelCount) {
    const Settings def;
    if (channel >= channelCount)  channel = def.channel;
    if (volume  > kVolumeMax)     volume  = def.volume;
    if (squelch > kSquelchMax)    squelch = def.squelch;
    if (vox     > kVoxMax)        vox     = def.vox;
}

// Single presses wrap round at the ends; holding the button stops there.
void Ui::step(uint8_t &v, int dir, uint8_t count, bool wrap) {
    const int n = v + dir;
    if (n >= 0 && n < count) v = (uint8_t)n;
    else if (wrap) v = n < 0 ? count - 1 : 0;
}

void Ui::key(Key k, bool repeat, uint32_t nowMs, Settings &s) {
    const int dir = k == Key::Up ? 1 : k == Key::Down ? -1 : 0;
    pageMs_ = nowMs;

    if (dir) {
        switch (page_) {
            case Page::Home:
            case Page::Channel:     step(s.channel, dir, channels_, !repeat); break;
            case Page::Menu:        step(menu_, -dir, kItemCount, !repeat); break;
            case Page::Volume:
            case Page::SpeakerTest: step(s.volume, dir, kVolumeMax + 1, false); break;
            case Page::Squelch:     step(s.squelch, dir, kSquelchMax + 1, false); break;
            case Page::Scan:
            case Page::About:       break;
        }
        return;
    }
    if (repeat) return;   // holding BACK or SELECT does nothing extra

    if (page_ == Page::Home) {
        if (k == Key::Back) { page_ = Page::Volume; quickVolume_ = true; }
        else                { page_ = Page::Menu; menu_ = 0; }
    } else if (page_ == Page::Menu) {
        if (k == Key::Back) page_ = Page::Home;
        else                select(nowMs, s);
    } else if (page_ == Page::Volume && quickVolume_) {
        page_ = Page::Home;
    } else {
        page_ = Page::Menu;   // either button closes a settings page
    }
}

void Ui::select(uint32_t nowMs, Settings &s) {
    switch ((Item)menu_) {
        case Item::Channel:     page_ = Page::Channel; break;
        case Item::Volume:      page_ = Page::Volume; quickVolume_ = false; break;
        case Item::Squelch:     page_ = Page::Squelch; break;
        case Item::Vox:         s.vox = s.vox >= kVoxMax ? 0 : s.vox + 1; break;
        case Item::Scan:        page_ = Page::Scan; scan_ = (uint8_t)((s.channel + 1) % channels_);
                                dwellMs_ = nowMs; break;
        case Item::Beep:        s.beep = !s.beep; break;
        case Item::Sidetone:    s.sidetone = !s.sidetone; break;
        case Item::SpeakerTest: page_ = Page::SpeakerTest; break;
        case Item::About:       page_ = Page::About; break;
    }
}

void Ui::tick(uint32_t nowMs, int heardOn, Settings &s) {
    if (page_ == Page::Volume && quickVolume_ && nowMs - pageMs_ >= kQuickVolumeMs) page_ = Page::Home;
    if (page_ != Page::Scan) return;

    if (heardOn == scan_) {
        s.channel = scan_;
        page_ = Page::Home;
        found_ = true;
        foundMs_ = nowMs;
    } else if (nowMs - dwellMs_ >= kScanDwellMs) {
        scan_ = (uint8_t)((scan_ + 1) % channels_);
        dwellMs_ = nowMs;
    }
}

void Ui::txStarted() {
    if (page_ == Page::Scan || page_ == Page::SpeakerTest) page_ = Page::Home;
}

}  // namespace wt
