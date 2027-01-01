#pragma once
#include <stdint.h>

namespace wt {

// Charge of a single LiPo cell from its voltage. Approximate by nature: it shifts with load,
// temperature and age.
uint8_t lipoPercent(uint16_t mv);

class Battery {
public:
    static constexpr uint16_t kAbsentMv = 2500, kLowMv = 3600, kCriticalMv = 3400;

    void add(uint16_t mv) {
        // Follow slowly, but jump when a battery or charger is connected or removed.
        const float diff = mv > mv_ ? mv - mv_ : mv_ - mv;
        mv_ = (mv_ == 0 || diff > 300) ? mv : mv_ + 0.1f * (mv - mv_);
    }
    uint16_t mv() const { return (uint16_t)(mv_ + 0.5f); }
    bool     present() const { return mv() >= kAbsentMv; }   // otherwise running from USB
    bool     low() const { return present() && mv() < kLowMv; }
    bool     critical() const { return present() && mv() < kCriticalMv; }
    uint8_t  percent() const { return present() ? lipoPercent(mv()) : 0; }

private:
    float mv_ = 0;
};

}  // namespace wt
