#pragma once
#include <stdint.h>
#include "wt_packet.h"

namespace wt {

// Jitter buffer. The speaker task pushes accepted packets in and asks what to play next.
// It knows nothing about time: the caller says when it cannot wait any longer.
class Playout {
public:
    enum class Action : uint8_t {
        Wait,      // nothing to do yet
        Play,      // decode and play `out`
        Conceal,   // play a made-up frame
        Ended,     // the talker released PTT and everything has been played
        Lost,      // the signal disappeared
    };
    static constexpr int kCapacity    = 32;
    static constexpr int kPrebuffer   = 4;    // 20 ms
    static constexpr int kMaxConceal  = 8;
    static constexpr int kMaxGap      = 8;    // a longer hole is skipped, not filled
    static constexpr int kTrimAbove   = 12;   // too far behind the talker

    void   push(const VoiceFrame &f);
    Action next(bool mustDecide, VoiceFrame &out);
    void   reset() { count_ = head_ = 0; playing_ = false; owed_ = 0; }

    bool idle() const { return !playing_ && count_ == 0; }
    bool buffering() const { return !playing_ && count_ > 0; }
    bool ready() const { return playing_ && count_ > 0; }

private:
    const VoiceFrame &front() const { return q_[head_]; }
    void pop() { head_ = (head_ + 1) % kCapacity; count_--; }

    VoiceFrame q_[kCapacity];
    int      head_ = 0, count_ = 0;
    bool     playing_ = false;
    uint32_t expected_ = 0;
    int      owed_ = 0;   // made-up frames played since the last real one
};

}  // namespace wt
