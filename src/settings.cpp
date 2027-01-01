#include <Preferences.h>
#include "app.h"

namespace settings {
namespace {

Preferences  prefs;
wt::Settings saved, pending;
uint32_t     changedMs = 0;

}  // namespace

wt::Settings load() {
    // A new namespace, because older firmware stored values with other meanings.
    if (!prefs.begin("wt3", false)) Serial.println("Settings storage failed, using defaults");
    wt::Settings s;
    s.channel  = prefs.getUChar("channel", s.channel);
    s.volume   = prefs.getUChar("volume", s.volume);
    s.squelch  = prefs.getUChar("squelch", s.squelch);
    s.vox      = prefs.getUChar("vox", s.vox);
    s.beep     = prefs.getBool("beep", s.beep);
    s.sidetone = prefs.getBool("sidetone", s.sidetone);
    s.clamp(CHANNEL_COUNT);
    saved = pending = s;

    // Without a stored value, start somewhere random rather than at zero, so erasing the
    // flash does not make the unit run through the same counters again.
    prefs.putUInt("counter", txCounter.begin(prefs.getUInt("counter", esp_random() >> 2)));
    return s;
}

void service(const wt::Settings &now, bool idle) {
    if (txCounter.wantsMore(idle)) {
        prefs.putUInt("counter", txCounter.nextLimit());   // flash first, then use it
        txCounter.extend();
    }

    if (now != pending) { pending = now; changedMs = millis(); }
    if (pending == saved || !idle || millis() - changedMs < 1500) return;
    if (now.channel  != saved.channel)  prefs.putUChar("channel", now.channel);
    if (now.volume   != saved.volume)   prefs.putUChar("volume", now.volume);
    if (now.squelch  != saved.squelch)  prefs.putUChar("squelch", now.squelch);
    if (now.vox      != saved.vox)      prefs.putUChar("vox", now.vox);
    if (now.beep     != saved.beep)     prefs.putBool("beep", now.beep);
    if (now.sidetone != saved.sidetone) prefs.putBool("sidetone", now.sidetone);
    saved = now;
}

}  // namespace settings
