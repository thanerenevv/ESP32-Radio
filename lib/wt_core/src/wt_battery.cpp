#include "wt_battery.h"

namespace wt {

uint8_t lipoPercent(uint16_t mv) {
    static const struct { uint16_t mv; uint8_t pct; } curve[] = {
        {4200,100},{4150,95},{4110,90},{4080,85},{4020,80},{3980,75},{3950,70},
        {3910,65}, {3870,60},{3850,55},{3840,50},{3820,45},{3800,40},{3790,35},
        {3770,30}, {3750,25},{3730,20},{3710,15},{3690,10},{3610,5}, {3270,0}
    };
    constexpr int n = sizeof(curve) / sizeof(curve[0]);
    if (mv >= curve[0].mv) return 100;
    for (int i = 1; i < n; i++) {
        if (mv >= curve[i].mv) {
            const int span = curve[i - 1].mv - curve[i].mv;
            const int rise = curve[i - 1].pct - curve[i].pct;
            return (uint8_t)(curve[i].pct + (mv - curve[i].mv) * rise / span);
        }
    }
    return 0;
}

}  // namespace wt
