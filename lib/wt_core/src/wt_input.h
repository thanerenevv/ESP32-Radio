#pragma once
#include <stdint.h>

namespace wt {

// Debounced push button with auto-repeat. A press is reported on its first edge, so PTT has
// no lag; after any change, further edges are ignored until the contact has settled.
class Button {
public:
    static constexpr uint32_t kSettleMs = 25, kRepeatDelayMs = 450, kRepeatMs = 110;
    enum class Event : uint8_t { None, Press, Repeat, Release };

    Event update(bool down, uint32_t nowMs) {
        if (down != down_ && (!settling_ || nowMs - changedMs_ >= kSettleMs)) {
            down_      = down;
            changedMs_ = nowMs;
            settling_  = true;
            repeatMs_  = nowMs + kRepeatDelayMs;
            return down ? Event::Press : Event::Release;
        }
        if (settling_ && nowMs - changedMs_ >= kSettleMs) settling_ = false;
        if (down_ && (int32_t)(nowMs - repeatMs_) >= 0) {
            repeatMs_ = nowMs + kRepeatMs;
            return Event::Repeat;
        }
        return Event::None;
    }
    bool down() const { return down_; }

private:
    bool     down_ = false, settling_ = false;
    uint32_t changedMs_ = 0, repeatMs_ = 0;
};

// Decides whether to transmit, from PTT, VOX and the time-out timer.
class TxControl {
public:
    explicit TxControl(uint32_t timeoutMs) : timeoutMs_(timeoutMs) {}

    bool update(bool ptt, bool vox, bool radioOk, uint32_t nowMs) {
        // A button that is already down at power-up (or a broken wire) must not transmit.
        if (!ptt) armed_ = true;
        // VOX also hears you while you hold PTT. Letting go has to end the transmission at
        // once, so VOX is ignored until it has closed.
        if (!vox)     voxMuted_ = false;
        else if (ptt) voxMuted_ = true;
        vox = vox && !voxMuted_;
        const bool asked = (ptt && armed_) || vox;
        if (!asked) timedOut_ = false;
        const bool was = on_;
        on_ = asked && radioOk && !timedOut_;
        if (on_ && !was) startMs_ = nowMs;
        if (on_ && timeoutMs_ && nowMs - startMs_ >= timeoutMs_) { timedOut_ = true; on_ = false; }
        return on_;
    }
    bool     timedOut() const { return timedOut_; }
    uint32_t elapsedMs(uint32_t nowMs) const { return on_ ? nowMs - startMs_ : 0; }

private:
    uint32_t timeoutMs_, startMs_ = 0;
    bool     on_ = false, armed_ = false, timedOut_ = false, voxMuted_ = false;
};

}  // namespace wt
