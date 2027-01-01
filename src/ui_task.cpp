#include <U8g2lib.h>
#include <string.h>
#include "app.h"
#include "screens.h"
#include "wt_battery.h"
#include "wt_input.h"

using namespace wt;

namespace {

#if OLED_DRIVER == OLED_SH1106
U8G2_SH1106_128X64_NONAME_F_HW_I2C  oled(U8G2_R0, U8X8_PIN_NONE, OLED_SCL_PIN, OLED_SDA_PIN);
#elif OLED_DRIVER == OLED_SSD1306
U8G2_SSD1306_128X64_NONAME_F_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE, OLED_SCL_PIN, OLED_SDA_PIN);
#else
#error "OLED_DRIVER must be OLED_SSD1306 or OLED_SH1106"
#endif

// Draws the whole picture but sends only the lines of text (8 pixel rows) that changed, which
// keeps the I2C bus idle most of the time.
class Screen {
public:
    void begin() {
        oled.setI2CAddress(OLED_ADDR << 1);
        oled.setBusClock(400000);
        oled.begin();                       // clears the display
        memset(shown_, 0, sizeof(shown_));
    }
    void draw(const View &v) {
        drawScreen(oled.getU8g2(), v);
        const uint8_t *buf = oled.getBufferPtr();
        for (uint8_t page = 0; page < 8; page++) {
            if (memcmp(&shown_[page * 128], &buf[page * 128], 128) == 0) continue;
            memcpy(&shown_[page * 128], &buf[page * 128], 128);
            oled.updateDisplayArea(0, page, 16, 1);
        }
    }
    void wake(uint32_t nowMs) {
        activeMs_ = nowMs;
        set(Power::On);
    }
    void sleepIfIdle(uint32_t nowMs) {
        if (OLED_OFF_MS && nowMs - activeMs_ >= OLED_OFF_MS)      set(Power::Off);
        else if (OLED_DIM_MS && nowMs - activeMs_ >= OLED_DIM_MS) set(Power::Dim);
    }
    bool off() const { return power_ == Power::Off; }

private:
    enum class Power : uint8_t { On, Dim, Off };
    void set(Power p) {
        if (p == power_) return;
        if (p == Power::Off) {
            oled.setPowerSave(1);
        } else {
            oled.setContrast(p == Power::On ? 255 : 16);
            if (power_ == Power::Off) oled.setPowerSave(0);
        }
        power_ = p;
    }
    Power    power_ = Power::On;
    uint32_t activeMs_ = 0;
    uint8_t  shown_[1024];
};

uint16_t readBatteryMv() {
    uint32_t sum = 0;
    for (int i = 0; i < 16; i++) sum += analogReadMilliVolts(BAT_ADC_PIN);
    return (uint16_t)((uint64_t)sum * (BAT_R1 + BAT_R2) / BAT_R2 / 16);
}

void publish(const Settings &s, uint8_t channel, bool speakerTest) {
    g.channel     = channel;
    g.volume      = s.volume;
    g.squelch     = s.squelch;
    g.vox         = s.vox;
    g.beep        = s.beep;
    g.sidetone    = s.sidetone;
    g.speakerTest = speakerTest;
}

Screen    screen;
Button    keys[4], ptt;
Ui        ui(CHANNEL_COUNT);
TxControl tx(TX_TIMEOUT_MS);
Battery   battery;

}  // namespace

void uiTask(void *) {
    static const uint8_t keyPins[4] = {BTN_UP_PIN, BTN_DOWN_PIN, BTN_BACK_PIN, BTN_SELECT_PIN};
    for (uint8_t pin : keyPins) pinMode(pin, INPUT_PULLUP);
    pinMode(BTN_PTT_PIN, INPUT_PULLUP);

    Settings settings = settings::load();
    publish(settings, settings.channel, false);
    battery.add(readBatteryMv());
    screen.begin();

    xTaskCreatePinnedToCore(radioTask,   "radio",   4096, nullptr, 6, nullptr, 1);
    xTaskCreatePinnedToCore(micTask,     "mic",     4096, nullptr, 5, nullptr, 1);
    xTaskCreatePinnedToCore(speakerTask, "speaker", 4096, nullptr, 5, nullptr, 0);

    uint32_t drawnMs = 0, batteryMs = 0, bootMs = millis();
    uint16_t meter = 0;
    bool     wasTx = false, wasTimedOut = false;
    screen.wake(bootMs);

    for (;; vTaskDelay(pdMS_TO_TICKS(10))) {
        const uint32_t now = millis();

        // ---- Buttons. The first press on a dark screen only switches it on. ----
        for (int i = 0; i < 4; i++) {
            const auto e = keys[i].update(digitalRead(keyPins[i]) == LOW, now);
            if (e != Button::Event::Press && e != Button::Event::Repeat) continue;
            const bool wasOff = screen.off();
            screen.wake(now);
            // No channel hopping in the middle of a transmission.
            if (!wasOff && !wasTx) ui.key((Key)i, e == Button::Event::Repeat, now, settings);
        }
        ptt.update(digitalRead(BTN_PTT_PIN) == LOW, now);

        // ---- Transmit or listen ----
        const bool on = tx.update(ptt.down(), g.voxOpen, g.radioOk, now);
        if (on && !wasTx) ui.txStarted();
        ui.tick(now, g.heardOn, settings);
        publish(settings, ui.tunedChannel(settings), ui.speakerTest());
        g.txRequest = on;      // after publish(), so the channel is right from the first packet
        if (on != wasTx) Serial.printf("TX %s\n", on ? "on" : "off");
        if (tx.timedOut() && !wasTimedOut) Serial.println("TX time-out");
        wasTx = on;
        wasTimedOut = tx.timedOut();

        const uint16_t talker = g.talker;
        if (on || tx.timedOut() || ptt.down() || talker) screen.wake(now);
        screen.sleepIfIdle(now);

        // ---- Housekeeping ----
        if (!on && now - batteryMs >= 2000) {       // transmitting makes the voltage sag
            batteryMs = now;
            battery.add(readBatteryMv());
        }
        settings::service(settings, !on && !talker && now - g.speakerMs > 500);

        // ---- Picture ----
        const bool lively = on || talker || ui.page() != Page::Home;
        if (screen.off() || now - drawnMs < (lively ? 50u : 150u)) continue;
        drawnMs = now;

        // Peak meter: jumps up, falls back smoothly.
        const uint16_t heard = on ? g.micPeak.exchange(0) : g.speakerPeak.exchange(0);
        meter = heard > meter ? heard : (uint16_t)(meter * 3 / 4);

        View v;
        v.nowMs        = now;
        v.page         = ui.page();
        v.settings     = settings;
        v.menuIndex    = ui.menuIndex();
        v.scanChannel  = ui.scanChannel();
        v.found        = ui.justFound(now);
        v.radioOk      = g.radioOk || now - bootMs < 1000;   // give it a moment to start
        v.transmitting = on;
        v.timedOut     = tx.timedOut();
        v.txMs         = tx.elapsedMs(now);
        v.talker       = talker;
        v.bars         = g.bars;
        v.meter        = meter;
        v.batteryPresent  = battery.present();
        v.batteryLow      = battery.low();
        v.batteryCritical = battery.critical();
        v.batteryPct      = battery.percent();
        v.batteryMv       = battery.mv();
        v.unitId       = unitId;
        v.received     = g.received;
        v.lost         = g.lost;
        screen.draw(v);
    }
}
