#include "wt_playout.h"

namespace wt {

void Playout::push(const VoiceFrame &f) {
    if (count_ == kCapacity) pop();
    q_[(head_ + count_) % kCapacity] = f;
    count_++;
}

Playout::Action Playout::next(bool mustDecide, VoiceFrame &out) {
    if (!playing_) {
        if (count_ == 0) return Action::Wait;
        const bool complete = q_[(head_ + count_ - 1) % kCapacity].kind == FrameKind::End;
        if (count_ < kPrebuffer && !complete && !mustDecide) return Action::Wait;
        playing_  = true;
        expected_ = front().ctr;
        owed_     = 0;
    }

    if (count_ == 0) {
        if (!mustDecide) return Action::Wait;
        if (++owed_ > kMaxConceal) { playing_ = false; owed_ = 0; return Action::Lost; }
        return Action::Conceal;
    }

    while (count_ > kTrimAbove && front().kind == FrameKind::Voice) {
        expected_ = front().ctr + 1;
        pop();
    }

    const int32_t gap = (int32_t)(front().ctr - expected_);
    // Frames already made up while waiting count towards the hole. If the packet was only
    // late (gap == 0) it is still played, which adds exactly the delay that was missing.
    if (gap > owed_ && gap <= kMaxGap) {
        owed_++;
        return Action::Conceal;
    }

    out = front();
    pop();
    expected_ = out.ctr + 1;
    owed_ = 0;
    if (out.kind == FrameKind::End) { playing_ = false; return Action::Ended; }
    return Action::Play;
}

}  // namespace wt
