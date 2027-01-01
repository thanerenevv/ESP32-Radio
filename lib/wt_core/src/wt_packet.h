#pragma once
#include <atomic>
#include <stddef.h>
#include <stdint.h>
#include "wt_adpcm.h"

// Over-the-air format and everything that decides whether a packet is accepted.
namespace wt {

constexpr uint8_t kProtocolVersion = 3;

enum class FrameKind : uint8_t {
    Voice    = 1,
    End      = 2,   // the talker released PTT
    Sidetone = 3,   // never on air: our own voice, looped back to our speaker
};

// One 5 ms voice frame as it moves between tasks. pred/idx are the decoder state
// *before* this frame, so each frame decodes on its own whatever was lost before it.
struct VoiceFrame {
    uint32_t  ctr  = 0;
    FrameKind kind = FrameKind::Voice;
    uint8_t   idx  = 0;
    int16_t   pred = 0;
    uint8_t   data[kFrameBytes] = {};
};

// Exactly one nRF24 payload. Everything after `ctr` is encrypted; `tag` covers all of it.
struct __attribute__((packed)) Packet {
    uint8_t  type;    // protocol version << 4 | FrameKind
    uint16_t src;     // unit ID of the sender
    uint32_t ctr;     // per-unit counter: sequence number and cipher nonce in one
    uint8_t  idx;
    int16_t  pred;
    uint8_t  data[kFrameBytes];
    uint16_t tag;
};
static_assert(sizeof(Packet) == 32, "a packet must fill exactly one nRF24 payload");

// `encrypt == false` sends clear audio; the tag then only detects corruption.
void seal(Packet &out, const VoiceFrame &in, uint16_t src, uint8_t rfChannel,
          const uint8_t key[32], bool encrypt);
// False if the packet is corrupt, forged, from another key/channel/version or malformed.
bool open(const Packet &in, VoiceFrame &out, uint8_t rfChannel,
          const uint8_t key[32], bool encrypt);

// Short, never zero, derived from the chip's factory MAC address.
uint16_t unitIdFromMac(uint64_t mac);

// Hands out packet counters that are never repeated, even across a power cut. A block is
// written to flash as used *before* any counter in it is used. take() and extend() may be
// called from different tasks.
class CounterReserve {
public:
    static constexpr uint32_t kBlock = 65536;   // about 5 minutes of talking

    // Returns the value to store before sending anything.
    uint32_t begin(uint32_t stored) {
        next_  = stored;
        limit_ = stored + kBlock;
        return limit_;
    }

    bool take(uint32_t &ctr) {
        ctr = next_;
        if (ctr == limit_) return false;        // refuse rather than reuse keystream
        next_ = ctr + 1;
        return true;
    }
    uint32_t left() const { return limit_ - next_; }
    // Worth topping up now? Flash writes stall audio, so leave it until idle if possible.
    bool wantsMore(bool idle) const { return left() < (idle ? kBlock / 2 : kBlock / 8); }
    uint32_t nextLimit() const { return limit_ + kBlock; }   // store this, then call extend()
    void extend() { limit_ += kBlock; }

private:
    std::atomic<uint32_t> next_{0}, limit_{0};
};

// Follows one talker at a time so two people transmitting together do not get mixed, and
// drops duplicates.
class TalkerLock {
public:
    static constexpr uint32_t kHoldMs = 300;
    enum class Verdict : uint8_t { Accept, NewTalker, Duplicate, Busy };

    // `lost` is how many packets went missing just before this one.
    Verdict check(uint16_t src, const VoiceFrame &f, uint32_t nowMs, uint32_t &lost);
    void reset() { src_ = 0; ended_ = true; }
    bool active(uint32_t nowMs) const { return src_ && !ended_ && nowMs - lastMs_ < kHoldMs; }
    uint16_t talker() const { return src_; }

private:
    uint16_t src_    = 0;
    uint32_t ctr_    = 0;
    uint32_t lastMs_ = 0;
    bool     ended_  = true;
};

// Turns delivery rate and carrier strength into 0..4 bars, updated twice a second.
class LinkMeter {
public:
    void packet(bool strong) { got_++; if (strong) strong_++; }
    void lost(uint32_t n) { lost_ += n; }
    void update(uint32_t nowMs);
    void reset() { got_ = lost_ = strong_ = 0; bars_ = 0; }
    uint8_t bars() const { return bars_; }

private:
    uint32_t got_ = 0, lost_ = 0, strong_ = 0, windowMs_ = 0;
    uint8_t  bars_ = 0;
};

}  // namespace wt
