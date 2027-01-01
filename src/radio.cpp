#include <RF24.h>
#include <SPI.h>
#include "app.h"

using wt::FrameKind;
using wt::Packet;
using wt::VoiceFrame;

// This task is the only code that touches the nRF24. That is what makes it impossible to
// transmit while the chip is listening, which would leave it deaf.
namespace {

constexpr bool kEncrypt = RADIO_ENCRYPTION;

RF24           radio(NRF_CE_PIN, NRF_CSN_PIN);
wt::TalkerLock talker;
wt::LinkMeter  meter;
uint8_t        channel = 0;

bool startRadio() {
    static const uint8_t address[5] = NRF_ADDRESS;
    if (!radio.begin() || !radio.isChipConnected()) return false;
    if (!radio.setDataRate(NRF_DATA_RATE)) return false;
    radio.setPALevel(NRF_PA_LEVEL);
    radio.setAddressWidth(5);
    radio.setPayloadSize(sizeof(Packet));
    radio.setCRCLength(RF24_CRC_16);
    radio.setAutoAck(false);               // one talker, any number of listeners
    channel = g.channel;
    radio.setChannel(CHANNELS[channel].rf);
    radio.openWritingPipe(address);
    radio.openReadingPipe(1, address);
    radio.failureDetected = 0;
    radio.startListening();
    talker.reset();
    meter.reset();
    return true;
}

void send(VoiceFrame &f, int times) {
    if (!txCounter.take(f.ctr)) return;
    Packet p;
    wt::seal(p, f, unitId, CHANNELS[channel].rf, RADIO_KEY, kEncrypt);
    for (int i = 0; i < times; i++) {
        if (i) vTaskDelay(pdMS_TO_TICKS(2));
        radio.write(&p, sizeof(p));
    }
}

void beginTx() {
    radio.stopListening();
    talker.reset();
    meter.reset();
    g.talker  = 0;
    g.heardOn = -1;
    g.bars    = 0;
}

void endTx() {
    VoiceFrame f;
    while (xQueueReceive(txQueue, &f, 0) == pdTRUE) send(f, 1);   // the last syllable
    f = VoiceFrame();
    f.kind = FrameKind::End;
    send(f, 3);      // repeated, so at least one copy gets through
    radio.startListening();
}

void tune() {
    if (channel == g.channel) return;
    channel = g.channel;
    radio.stopListening();
    radio.setChannel(CHANNELS[channel].rf);
    radio.flush_rx();                      // packets from the old channel
    radio.startListening();
    talker.reset();
    meter.reset();
}

// Returns true if anything valid arrived.
bool receive() {
    bool heard = false;
    // The chip holds three packets. The limit matters if it is unplugged, when "packet
    // available" can read as true for ever.
    for (int i = 0; i < 6 && radio.available(); i++) {
        Packet p;
        radio.read(&p, sizeof(p));
        const bool strong = radio.testRPD();

        VoiceFrame f;
        if (!wt::open(p, f, CHANNELS[channel].rf, RADIO_KEY, kEncrypt)) continue;
        heard = true;

        uint32_t lost;
        switch (talker.check(p.src, f, millis(), lost)) {
            case wt::TalkerLock::Verdict::Duplicate:
            case wt::TalkerLock::Verdict::Busy:
                continue;
            case wt::TalkerLock::Verdict::NewTalker:
            case wt::TalkerLock::Verdict::Accept:
                break;
        }
        meter.packet(strong);
        meter.lost(lost);
        g.received = g.received + 1;
        g.lost     = g.lost + lost;
        xQueueSend(speakerQueue, &f, 0);
    }
    return heard;
}

}  // namespace

void radioTask(void *) {
    SPI.begin(NRF_SCK_PIN, NRF_MISO_PIN, NRF_MOSI_PIN, NRF_CSN_PIN);
    bool     ok = false, tx = false;
    uint32_t checkedMs = 0;

    for (;;) {
        const uint32_t now = millis();
        if (!ok) {
            ok = startRadio();
            g.radioOk = ok;
            tx = false;
            if (!ok) { vTaskDelay(pdMS_TO_TICKS(1000)); continue; }
            checkedMs = now;
            Serial.println("Radio ready");
        }

        if (g.txRequest != tx) {
            tx = !tx;
            // tune() first: PTT during a scan also changes the channel.
            if (tx) { tune(); beginTx(); } else endTx();
        }

        if (tx) {
            VoiceFrame f;
            if (xQueueReceive(txQueue, &f, pdMS_TO_TICKS(10)) == pdTRUE) send(f, 1);
            ok = !radio.failureDetected;
        } else {
            tune();
            xQueueReset(txQueue);   // a frame the mic finished just after PTT was released
            if (receive()) checkedMs = now;
            meter.update(now);
            const bool active = talker.active(now);
            g.talker  = active ? talker.talker() : 0;
            g.heardOn = active ? (int8_t)channel : -1;
            g.bars    = active ? meter.bars() : 0;
            if (now - checkedMs >= 1000) {
                checkedMs = now;
                ok = radio.isChipConnected() && !radio.failureDetected;
            }
            vTaskDelay(pdMS_TO_TICKS(active ? 2 : 5));
        }
        if (!ok) {
            g.radioOk = false;
            g.talker  = 0;
            g.heardOn = -1;
            g.bars    = 0;
            Serial.println("Radio not responding");
        }
    }
}
