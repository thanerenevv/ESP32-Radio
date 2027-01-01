#pragma once
#include <stdint.h>

// What the buttons do. Pure state, no drawing and no hardware.
namespace wt {

constexpr uint8_t kVolumeMax = 30, kSquelchMax = 9, kVoxMax = 3;

struct Settings {
    uint8_t channel  = 0;
    uint8_t volume   = 20;
    uint8_t squelch  = 2;
    uint8_t vox      = 0;       // 0 = off, 1..3 = low..high sensitivity
    bool    beep     = true;    // beep when the other side releases PTT
    bool    sidetone = false;   // hear yourself while transmitting

    bool operator==(const Settings &o) const {
        return channel == o.channel && volume == o.volume && squelch == o.squelch &&
               vox == o.vox && beep == o.beep && sidetone == o.sidetone;
    }
    bool operator!=(const Settings &o) const { return !(*this == o); }
    void clamp(uint8_t channelCount);
};

enum class Key : uint8_t { Up, Down, Back, Select };
enum class Page : uint8_t { Home, Menu, Channel, Volume, Squelch, Scan, SpeakerTest, About };
enum class Item : uint8_t { Channel, Volume, Squelch, Vox, Scan, Beep, Sidetone, SpeakerTest, About };
constexpr uint8_t kItemCount = 9;

class Ui {
public:
    static constexpr uint32_t kScanDwellMs = 100, kQuickVolumeMs = 2500, kFoundMs = 1500;

    explicit Ui(uint8_t channelCount) : channels_(channelCount) {}

    void key(Key k, bool repeat, uint32_t nowMs, Settings &s);
    // `heardOn` is the channel voice is being received on right now, or -1.
    void tick(uint32_t nowMs, int heardOn, Settings &s);
    // PTT always means "talk on my channel", so it leaves scanning and the speaker test.
    void txStarted();

    Page    page() const { return page_; }
    uint8_t menuIndex() const { return menu_; }
    uint8_t scanChannel() const { return scan_; }
    bool    speakerTest() const { return page_ == Page::SpeakerTest; }
    // The channel the radio should be on. Scanning never touches the saved channel.
    uint8_t tunedChannel(const Settings &s) const { return page_ == Page::Scan ? scan_ : s.channel; }
    bool    justFound(uint32_t nowMs) const { return found_ && nowMs - foundMs_ < kFoundMs; }

private:
    void select(uint32_t nowMs, Settings &s);
    void step(uint8_t &v, int dir, uint8_t count, bool wrap);

    uint8_t  channels_;
    Page     page_ = Page::Home;
    uint8_t  menu_ = 0, scan_ = 0;
    bool     quickVolume_ = false, found_ = false;
    uint32_t pageMs_ = 0, dwellMs_ = 0, foundMs_ = 0;
};

}  // namespace wt
