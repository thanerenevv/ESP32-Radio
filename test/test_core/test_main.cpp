// Runs on a PC: pio test -e native
#include <unity.h>
#include <math.h>
#include <string.h>
#include <vector>
#include "config.h"
#include "wt_adpcm.h"
#include "wt_battery.h"
#include "wt_cipher.h"
#include "wt_dsp.h"
#include "wt_input.h"
#include "wt_packet.h"
#include "wt_playout.h"
#include "wt_ui.h"

using namespace wt;

void setUp() {}
void tearDown() {}

namespace {

const uint8_t KEY[32] = {1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31,32};
constexpr uint8_t CH = 42;
constexpr uint16_t UNIT_A = 0xA3F2, UNIT_B = 0x1B07;

// A 140 Hz buzz shaped like a vowel, with the loudness swinging at syllable rate.
std::vector<float> vowel(int samples, float amplitude) {
    std::vector<float> v(samples);
    for (int i = 0; i < samples; i++) {
        const float t = (float)i / kSampleRate;
        float s = 0;
        for (int h = 1; h * 140 < 3400; h++) {
            const float f = h * 140.0f;
            const float formant = 1 / (1 + powf((f - 700) / 250, 2)) + 0.5f / (1 + powf((f - 1800) / 300, 2));
            s += formant * sinf(2 * (float)M_PI * f * t + h);
        }
        v[i] = amplitude * s * (0.6f + 0.4f * sinf(2 * (float)M_PI * 3 * t));
    }
    return v;
}

std::vector<int16_t> toPcm(const std::vector<float> &v) {
    std::vector<int16_t> p(v.size());
    for (size_t i = 0; i < v.size(); i++) p[i] = softClip(v[i]);
    return p;
}

double snrDb(const int16_t *ref, const int16_t *got, int n) {
    double s = 0, e = 0;
    for (int i = 0; i < n; i++) {
        s += (double)ref[i] * ref[i];
        e += (double)(ref[i] - got[i]) * (ref[i] - got[i]);
    }
    return 10 * log10(s / (e + 1e-9));
}

VoiceFrame frame(uint32_t ctr, FrameKind kind = FrameKind::Voice) {
    VoiceFrame f;
    f.ctr = ctr;
    f.kind = kind;
    return f;
}

std::vector<VoiceFrame> encodeAll(const std::vector<int16_t> &pcm, uint32_t ctr) {
    std::vector<VoiceFrame> out;
    AdpcmState st;
    for (size_t i = 0; i + kFrameSamples <= pcm.size(); i += kFrameSamples) {
        VoiceFrame f = frame(ctr++);
        f.pred = st.pred;
        f.idx = st.idx;
        adpcmEncode(&pcm[i], f.data, kFrameSamples, st);
        out.push_back(f);
    }
    out.push_back(frame(ctr, FrameKind::End));
    return out;
}

// What the speaker task does, with `arrives` frames delivered one per 5 ms tick.
std::vector<int16_t> play(const std::vector<VoiceFrame> &frames, const std::vector<bool> &arrives,
                          Playout::Action &last) {
    Playout po;
    Concealer plc;
    std::vector<int16_t> out;
    last = Playout::Action::Wait;
    for (size_t tick = 0; tick < frames.size() + 40; tick++) {
        if (tick < frames.size() && arrives[tick]) po.push(frames[tick]);
        int16_t pcm[kFrameSamples];
        VoiceFrame f;
        const auto a = po.next(!po.buffering(), f);
        if (a == Playout::Action::Play) {
            AdpcmState st{f.pred, f.idx};
            adpcmDecode(f.data, pcm, kFrameSamples, st);
            plc.good(pcm);
        } else if (a == Playout::Action::Conceal) {
            plc.lost(pcm);
        } else {
            if (a != Playout::Action::Wait) last = a;
            continue;
        }
        out.insert(out.end(), pcm, pcm + kFrameSamples);
    }
    return out;
}

// ---- Cipher ------------------------------------------------------------------------

void test_chacha20_rfc8439_vector() {
    uint8_t key[32], out[64];
    for (int i = 0; i < 32; i++) key[i] = (uint8_t)i;
    const uint8_t nonce[12] = {0,0,0,9,0,0,0,0x4a,0,0,0,0};
    const uint8_t want[64] = {
        0x10,0xf1,0xe7,0xe4,0xd1,0x3b,0x59,0x15,0x50,0x0f,0xdd,0x1f,0xa3,0x20,0x71,0xc4,
        0xc7,0xd1,0xf4,0xc7,0x33,0xc0,0x68,0x03,0x04,0x22,0xaa,0x9a,0xc3,0xd4,0x6c,0x4e,
        0xd2,0x82,0x64,0x46,0x07,0x9f,0xaa,0x09,0x14,0xc2,0xd7,0x05,0xd9,0x8b,0x02,0xa2,
        0xb5,0x12,0x9c,0xd1,0xde,0x16,0x4e,0xb9,0xcb,0xd0,0x83,0xe8,0xa2,0x50,0x3c,0x4e};
    chacha20Block(key, 1, nonce, out);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(want, out, 64);
}

void test_siphash24_reference_vectors() {
    uint8_t key[16], msg[15];
    for (int i = 0; i < 16; i++) key[i] = (uint8_t)i;
    for (int i = 0; i < 15; i++) msg[i] = (uint8_t)i;
    TEST_ASSERT_TRUE(siphash24(key, msg, 0) == 0x726fdb47dd0e0e31ULL);
    TEST_ASSERT_TRUE(siphash24(key, msg, 8) == 0x93f5f5799a932462ULL);
    TEST_ASSERT_TRUE(siphash24(key, msg, 15) == 0xa129ca6149be45e5ULL);
}

// ---- Packets -----------------------------------------------------------------------

VoiceFrame sample() {
    VoiceFrame f = frame(77);
    f.idx = 30;
    f.pred = -1234;
    for (int i = 0; i < kFrameBytes; i++) f.data[i] = (uint8_t)(i * 7);
    return f;
}

void test_packet_round_trip() {
    for (int enc = 0; enc < 2; enc++) {
        Packet p;
        VoiceFrame got;
        seal(p, sample(), UNIT_A, CH, KEY, enc);
        TEST_ASSERT_TRUE(open(p, got, CH, KEY, enc));
        TEST_ASSERT_EQUAL_UINT32(77, got.ctr);
        TEST_ASSERT_EQUAL_INT16(-1234, got.pred);
        TEST_ASSERT_EQUAL_UINT8(30, got.idx);
        TEST_ASSERT_EQUAL_HEX8_ARRAY(sample().data, got.data, kFrameBytes);
    }
}

void test_packet_rejects_any_flipped_bit() {
    Packet p;
    VoiceFrame got;
    seal(p, sample(), UNIT_A, CH, KEY, true);
    for (int bit = 0; bit < 256; bit++) {
        Packet q = p;
        reinterpret_cast<uint8_t *>(&q)[bit / 8] ^= (uint8_t)(1 << (bit % 8));
        TEST_ASSERT_FALSE(open(q, got, CH, KEY, true));
    }
}

void test_packet_rejects_wrong_key_channel_and_mode() {
    Packet p;
    VoiceFrame got;
    uint8_t other[32];
    memcpy(other, KEY, 32);
    other[31] ^= 1;
    seal(p, sample(), UNIT_A, CH, KEY, true);
    TEST_ASSERT_FALSE(open(p, got, CH, other, true));
    TEST_ASSERT_FALSE(open(p, got, CH + 1, KEY, true));
    TEST_ASSERT_FALSE(open(p, got, CH, KEY, false));
}

void test_packet_rejects_step_index_outside_table() {
    VoiceFrame f = sample(), got;
    Packet p;
    f.idx = 89;
    seal(p, f, UNIT_A, CH, KEY, true);
    TEST_ASSERT_FALSE(open(p, got, CH, KEY, true));
}

// Two units with the same key and the same counter must not share keystream.
void test_units_never_share_keystream() {
    Packet a, b;
    seal(a, sample(), UNIT_A, CH, KEY, true);
    seal(b, sample(), UNIT_B, CH, KEY, true);
    int same = 0;
    for (int i = 0; i < kFrameBytes; i++) same += a.data[i] == b.data[i];
    TEST_ASSERT_LESS_THAN(4, same);
}

void test_unit_id_is_stable_and_not_zero() {
    TEST_ASSERT_EQUAL_HEX16(unitIdFromMac(0x246F28AABBCCULL), unitIdFromMac(0x246F28AABBCCULL));
    TEST_ASSERT_TRUE(unitIdFromMac(0x246F28AABBCCULL) != unitIdFromMac(0x246F28AABBCDULL));
    for (uint64_t m = 0; m < 2000; m++) TEST_ASSERT_NOT_EQUAL(0, unitIdFromMac(m));
}

void test_counter_never_repeats_across_power_cuts() {
    uint32_t flash = 1000, highest = 0;
    for (int boot = 0; boot < 5; boot++) {
        CounterReserve r;
        flash = r.begin(flash);
        const uint32_t packets = 10000u * (boot + 1) * 3;    // then the power is cut
        for (uint32_t i = 0; i < packets; i++) {
            uint32_t c;
            if (r.wantsMore(false)) { flash = r.nextLimit(); r.extend(); }
            TEST_ASSERT_TRUE(r.take(c));
            TEST_ASSERT_TRUE(c > highest);
            TEST_ASSERT_TRUE(c < flash);
            highest = c;
        }
    }
}

void test_counter_refuses_when_reserve_is_used_up() {
    CounterReserve r;
    uint32_t c;
    r.begin(0);
    for (uint32_t i = 0; i < CounterReserve::kBlock; i++) TEST_ASSERT_TRUE(r.take(c));
    TEST_ASSERT_FALSE(r.take(c));
}

void test_talker_lock() {
    using V = TalkerLock::Verdict;
    TalkerLock t;
    uint32_t lost;
    TEST_ASSERT_TRUE(V::NewTalker == t.check(UNIT_A, frame(10), 1000, lost));
    TEST_ASSERT_TRUE(V::Accept == t.check(UNIT_A, frame(11), 1005, lost));
    TEST_ASSERT_EQUAL_UINT32(0, lost);
    TEST_ASSERT_TRUE(V::Duplicate == t.check(UNIT_A, frame(11), 1006, lost));
    TEST_ASSERT_TRUE(V::Busy == t.check(UNIT_B, frame(500), 1007, lost));
    TEST_ASSERT_TRUE(V::Accept == t.check(UNIT_A, frame(14), 1020, lost));
    TEST_ASSERT_EQUAL_UINT32(2, lost);
    TEST_ASSERT_TRUE(t.active(1100));
    // END arrives three times; the channel is free for someone else right away.
    TEST_ASSERT_TRUE(V::Accept == t.check(UNIT_A, frame(15, FrameKind::End), 1025, lost));
    TEST_ASSERT_TRUE(V::Duplicate == t.check(UNIT_A, frame(15, FrameKind::End), 1026, lost));
    TEST_ASSERT_FALSE(t.active(1027));
    TEST_ASSERT_TRUE(V::NewTalker == t.check(UNIT_B, frame(501), 1030, lost));
    TEST_ASSERT_EQUAL_HEX16(UNIT_B, t.talker());
    // A lost END frees the channel after the hold time.
    TEST_ASSERT_TRUE(V::NewTalker == t.check(UNIT_A, frame(20), 1030 + TalkerLock::kHoldMs, lost));
}

void test_link_meter() {
    LinkMeter m;
    m.update(1000);
    for (int i = 0; i < 20; i++) m.packet(true);
    m.update(1100);                                    // quick first reading
    TEST_ASSERT_EQUAL_UINT8(4, m.bars());
    for (int i = 0; i < 100; i++) m.packet(true);
    m.update(1600);
    TEST_ASSERT_EQUAL_UINT8(4, m.bars());
    for (int i = 0; i < 100; i++) m.packet(false);
    m.update(2100);
    TEST_ASSERT_EQUAL_UINT8(3, m.bars());
    for (int i = 0; i < 60; i++) m.packet(true);
    m.lost(40);
    m.update(2600);
    TEST_ASSERT_EQUAL_UINT8(1, m.bars());
    m.update(3100);
    TEST_ASSERT_EQUAL_UINT8(0, m.bars());
}

// ---- Codec and playback ------------------------------------------------------------

void test_adpcm_quality() {
    const auto pcm = toPcm(vowel(kSampleRate, 6000));
    std::vector<uint8_t> enc(pcm.size() / 2);
    std::vector<int16_t> dec(pcm.size());
    AdpcmState e, d;
    adpcmEncode(pcm.data(), enc.data(), (int)pcm.size(), e);
    adpcmDecode(enc.data(), dec.data(), (int)pcm.size(), d);
    // 14.6 dB is what IMA ADPCM reaches on this signal; the bitstream was checked to be
    // identical to CPython's audioop.lin2adpcm.
    TEST_ASSERT_TRUE(snrDb(pcm.data(), dec.data(), (int)pcm.size()) > 14);
}

void test_link_without_loss_adds_no_damage() {
    const auto pcm = toPcm(vowel(kSampleRate, 6000));
    const auto frames = encodeAll(pcm, 1);
    Playout::Action last;
    const auto out = play(frames, std::vector<bool>(frames.size(), true), last);
    TEST_ASSERT_EQUAL_UINT32(pcm.size(), out.size());   // nothing cut off at the end
    TEST_ASSERT_TRUE(last == Playout::Action::Ended);
    TEST_ASSERT_TRUE(snrDb(pcm.data(), out.data(), (int)pcm.size()) > 14);
}

void test_concealment_beats_silence() {
    const auto pcm = toPcm(vowel(2 * kSampleRate, 6000));
    const auto frames = encodeAll(pcm, 1);
    std::vector<bool> ok(frames.size(), true);
    uint32_t rng = 1;
    for (size_t i = 10; i < ok.size() - 1; i++) {
        rng = rng * 1103515245u + 12345u;
        if ((rng >> 16) % 100 < 10) ok[i] = false;        // 10 % loss
    }
    Playout::Action last;
    const auto out = play(frames, ok, last);
    TEST_ASSERT_EQUAL_UINT32(pcm.size(), out.size());
    // Only look at the frames that were lost; playing silence there would score 0 dB.
    std::vector<int16_t> want, got;
    for (size_t i = 0; i + 1 < ok.size(); i++) {
        if (ok[i]) continue;
        want.insert(want.end(), &pcm[i * kFrameSamples], &pcm[i * kFrameSamples] + kFrameSamples);
        got.insert(got.end(), &out[i * kFrameSamples], &out[i * kFrameSamples] + kFrameSamples);
    }
    TEST_ASSERT_TRUE(snrDb(want.data(), got.data(), (int)want.size()) > 10);
}

void test_signal_loss_fades_out_and_stops() {
    const auto frames = encodeAll(toPcm(vowel(kSampleRate, 6000)), 1);
    std::vector<bool> ok(frames.size(), false);
    for (int i = 0; i < 50; i++) ok[i] = true;
    Playout::Action last;
    const auto out = play(frames, ok, last);
    TEST_ASSERT_TRUE(last == Playout::Action::Lost);
    TEST_ASSERT_EQUAL_UINT32((50 + Playout::kMaxConceal) * kFrameSamples, out.size());
    TEST_ASSERT_LESS_THAN(400, abs(out.back()));
}

void test_very_short_message_is_played() {
    Playout po;
    VoiceFrame f;
    po.push(frame(5));
    TEST_ASSERT_TRUE(po.next(false, f) == Playout::Action::Wait);
    po.push(frame(6, FrameKind::End));
    TEST_ASSERT_TRUE(po.next(false, f) == Playout::Action::Play);
    TEST_ASSERT_TRUE(po.next(false, f) == Playout::Action::Ended);
    TEST_ASSERT_TRUE(po.idle());
}

void test_late_packet_is_played_not_dropped() {
    Playout po;
    VoiceFrame f;
    for (uint32_t i = 0; i < 4; i++) po.push(frame(i));
    for (int i = 0; i < 4; i++) TEST_ASSERT_TRUE(po.next(false, f) == Playout::Action::Play);
    TEST_ASSERT_TRUE(po.next(true, f) == Playout::Action::Conceal);
    po.push(frame(4));
    TEST_ASSERT_TRUE(po.next(false, f) == Playout::Action::Play);
    TEST_ASSERT_EQUAL_UINT32(4, f.ctr);
    // One lost, already covered while waiting: no second made-up frame.
    TEST_ASSERT_TRUE(po.next(true, f) == Playout::Action::Conceal);
    po.push(frame(6));
    TEST_ASSERT_TRUE(po.next(false, f) == Playout::Action::Play);
}

// ---- Microphone --------------------------------------------------------------------

void feedMic(MicProcessor &m, const std::vector<float> &v, std::vector<int16_t> *out) {
    int32_t raw[kFrameSamples];
    for (size_t i = 0; i + kFrameSamples <= v.size(); i += kFrameSamples) {
        for (int k = 0; k < kFrameSamples; k++) raw[k] = (int32_t)(v[i + k] * 65536.0f);
        m.listen(raw);
        if (out) {
            int16_t pcm[kFrameSamples];
            m.produce(pcm);
            out->insert(out->end(), pcm, pcm + kFrameSamples);
        }
    }
}

std::vector<float> noise(int samples, float amplitude) {
    std::vector<float> v(samples);
    uint32_t r = 7;
    for (auto &x : v) { r = r * 1103515245u + 12345u; x = amplitude * (((r >> 16) & 0x7FFF) / 16384.0f - 1); }
    return v;
}

float tailRms(const std::vector<int16_t> &v) { return rms(&v[v.size() / 2], (int)(v.size() / 2)); }

// Quiet and loud speakers must end up at a similar level, and background noise far below.
void test_mic_levels() {
    std::vector<float> level;
    for (float amp : {30.0f, 120.0f, 1500.0f}) {
        MicProcessor m(24);
        feedMic(m, noise(8000, 4), nullptr);
        m.startTx();
        std::vector<int16_t> out;
        feedMic(m, vowel(32000, amp), &out);
        level.push_back(tailRms(out));
    }
    for (float l : level) {
        TEST_ASSERT_TRUE(l > 2000);
        TEST_ASSERT_TRUE(l < 9000);
    }
    MicProcessor m(24);
    feedMic(m, noise(16000, 8), nullptr);
    m.startTx();
    std::vector<int16_t> out;
    feedMic(m, noise(32000, 8), &out);
    TEST_ASSERT_TRUE(tailRms(out) < 60);
}

void test_mic_removes_dc_and_hides_ptt_click() {
    MicProcessor m(24);
    std::vector<float> dc(16000, 900.0f);
    feedMic(m, dc, nullptr);
    m.startTx();
    std::vector<int16_t> out;
    feedMic(m, dc, &out);
    TEST_ASSERT_LESS_THAN(5, abs(out.back()));
    m.startTx();
    out.clear();
    feedMic(m, vowel(800, 3000), &out);
    for (int i = 0; i < 160; i++) TEST_ASSERT_EQUAL_INT16(0, out[i]);
}

void test_vox() {
    Vox v;
    uint32_t t = 0;
    auto run = [&](float level, int frames, bool blocked = false) {
        bool on = false;
        for (int i = 0; i < frames; i++) on = v.update(level, 5, 2, blocked, t += kFrameMs);
        return on;
    };
    TEST_ASSERT_FALSE(run(20, 50));
    TEST_ASSERT_FALSE(run(500, 3));           // a click is too short
    TEST_ASSERT_FALSE(run(10, 1));
    TEST_ASSERT_TRUE(run(500, 10));
    TEST_ASSERT_TRUE(run(10, 100));           // 500 ms pause
    TEST_ASSERT_FALSE(run(10, 80));           // longer than the hang time
    TEST_ASSERT_FALSE(run(500, 50, true));    // our own speaker must not key it
    TEST_ASSERT_FALSE(v.update(5000, 5, 0, false, t));
}

void test_squelch_and_volume() {
    Squelch q;
    int16_t loud[kFrameSamples], quiet[kFrameSamples];
    for (int i = 0; i < kFrameSamples; i++) { loud[i] = i % 2 ? 5000 : -5000; quiet[i] = i % 2 ? 30 : -30; }
    int16_t b[kFrameSamples];
    memcpy(b, quiet, sizeof(b)); q.process(b, 2); TEST_ASSERT_EQUAL_INT16(0, b[39]);
    memcpy(b, loud, sizeof(b));  q.process(b, 2); TEST_ASSERT_EQUAL_INT16(5000, b[39]);
    memcpy(b, quiet, sizeof(b)); q.process(b, 2); TEST_ASSERT_EQUAL_INT16(30, b[39]);   // hold
    for (int i = 0; i < 70; i++) { memcpy(b, quiet, sizeof(b)); q.process(b, 2); }
    TEST_ASSERT_EQUAL_INT16(0, b[39]);
    memcpy(b, quiet, sizeof(b)); q.process(b, 0); TEST_ASSERT_EQUAL_INT16(30, b[39]);   // off

    TEST_ASSERT_EQUAL_FLOAT(0, volumeGain(0));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1, volumeGain(26));
    for (int i = 0; i < 30; i++) TEST_ASSERT_TRUE(volumeGain(i + 1) > volumeGain(i));
    TEST_ASSERT_EQUAL_INT16(1000, softClip(1000));
    TEST_ASSERT_TRUE(softClip(1e6f) > 32000);
    TEST_ASSERT_TRUE(softClip(-1e6f) < -32000);
}

// ---- Controls ----------------------------------------------------------------------

void test_button_debounce_and_repeat() {
    using E = Button::Event;
    Button b;
    TEST_ASSERT_TRUE(b.update(true, 100) == E::Press);        // no added delay
    for (uint32_t t = 101; t < 120; t++) TEST_ASSERT_TRUE(b.update(t % 2, t) == E::None);
    int repeats = 0;
    for (uint32_t t = 130; t < 1100; t += 10) repeats += b.update(true, t) == E::Repeat;
    TEST_ASSERT_INT_WITHIN(1, 5, repeats);                    // 450 ms, then every 110 ms
    TEST_ASSERT_TRUE(b.update(false, 1100) == E::Release);
    TEST_ASSERT_TRUE(b.update(true, 1105) == E::None);
    TEST_ASSERT_TRUE(b.update(false, 1200) == E::None);
}

void test_tx_control() {
    TxControl tx(1000);
    TEST_ASSERT_FALSE(tx.update(true, false, true, 0));       // held during power-up
    TEST_ASSERT_FALSE(tx.update(false, false, true, 10));
    TEST_ASSERT_TRUE(tx.update(true, false, true, 20));
    TEST_ASSERT_TRUE(tx.update(true, false, true, 1019));
    TEST_ASSERT_FALSE(tx.update(true, false, true, 1020));
    TEST_ASSERT_TRUE(tx.timedOut());
    TEST_ASSERT_FALSE(tx.update(true, false, true, 5000));    // stays off until released
    TEST_ASSERT_FALSE(tx.update(false, false, true, 5010));
    TEST_ASSERT_FALSE(tx.timedOut());
    TEST_ASSERT_TRUE(tx.update(false, true, true, 5020));     // VOX
    TEST_ASSERT_FALSE(tx.update(true, false, false, 5030));   // no radio
}

void test_releasing_ptt_stops_even_with_vox_open() {
    TxControl tx(0);
    tx.update(false, false, true, 0);
    TEST_ASSERT_TRUE(tx.update(true, false, true, 10));
    TEST_ASSERT_TRUE(tx.update(true, true, true, 20));
    TEST_ASSERT_FALSE(tx.update(false, true, true, 30));      // VOX is still in its hang time
    TEST_ASSERT_FALSE(tx.update(false, false, true, 900));
    TEST_ASSERT_TRUE(tx.update(false, true, true, 910));      // and works again afterwards
}

void test_menu_navigation() {
    Ui ui(11);
    Settings s;
    ui.key(Key::Up, false, 0, s);
    TEST_ASSERT_EQUAL_UINT8(1, s.channel);
    ui.key(Key::Down, false, 0, s);
    ui.key(Key::Down, false, 0, s);
    TEST_ASSERT_EQUAL_UINT8(10, s.channel);                   // wraps
    ui.key(Key::Up, true, 0, s);
    TEST_ASSERT_EQUAL_UINT8(10, s.channel);                   // holding does not

    ui.key(Key::Select, false, 0, s);
    TEST_ASSERT_TRUE(ui.page() == Page::Menu);
    for (int i = 0; i < 3; i++) ui.key(Key::Down, false, 0, s);
    for (int want : {1, 2, 3, 0}) { ui.key(Key::Select, false, 0, s); TEST_ASSERT_EQUAL_UINT8(want, s.vox); }
    TEST_ASSERT_TRUE(ui.page() == Page::Menu);
    ui.key(Key::Back, false, 0, s);
    TEST_ASSERT_TRUE(ui.page() == Page::Home);
}

void test_quick_volume_closes_itself() {
    Ui ui(11);
    Settings s;
    ui.key(Key::Back, false, 1000, s);
    TEST_ASSERT_TRUE(ui.page() == Page::Volume);
    ui.key(Key::Up, false, 2000, s);
    TEST_ASSERT_EQUAL_UINT8(21, s.volume);
    for (int i = 0; i < 40; i++) ui.key(Key::Up, true, 2000, s);
    TEST_ASSERT_EQUAL_UINT8(kVolumeMax, s.volume);
    ui.tick(3000, -1, s);
    TEST_ASSERT_TRUE(ui.page() == Page::Volume);
    ui.tick(2000 + Ui::kQuickVolumeMs, -1, s);
    TEST_ASSERT_TRUE(ui.page() == Page::Home);
}

void openItem(Ui &ui, Settings &s, Item it) {
    ui.key(Key::Select, false, 0, s);
    for (int i = 0; i < (int)it; i++) ui.key(Key::Down, false, 0, s);
    ui.key(Key::Select, false, 0, s);
}

void test_scan() {
    Settings s;
    s.channel = 9;
    {   // cancelling goes back to the channel you were on
        Ui ui(11);
        openItem(ui, s, Item::Scan);
        for (uint32_t t = 0; t < 1000; t += 10) ui.tick(t, -1, s);
        TEST_ASSERT_TRUE(ui.tunedChannel(s) != 9);
        ui.key(Key::Back, false, 1000, s);
        TEST_ASSERT_EQUAL_UINT8(9, ui.tunedChannel(s));
    }
    {   // so does talking
        Ui ui(11);
        openItem(ui, s, Item::Scan);
        for (uint32_t t = 0; t < 1000; t += 10) ui.tick(t, -1, s);
        ui.txStarted();
        TEST_ASSERT_EQUAL_UINT8(9, ui.tunedChannel(s));
    }
    {   // it stops on the channel where someone talks
        Ui ui(11);
        openItem(ui, s, Item::Scan);
        uint32_t t = 0;
        for (; t < 3000 && ui.page() == Page::Scan; t += 10) ui.tick(t, ui.tunedChannel(s) == 4 ? 4 : -1, s);
        TEST_ASSERT_TRUE(ui.page() == Page::Home);
        TEST_ASSERT_EQUAL_UINT8(4, s.channel);
        TEST_ASSERT_TRUE(ui.justFound(t));
    }
}

void test_settings_from_flash_are_checked() {
    Settings s, def;
    s.channel = 200; s.volume = 99; s.squelch = 50; s.vox = 9;
    s.clamp(11);
    TEST_ASSERT_TRUE(s == def);
}

void test_battery() {
    TEST_ASSERT_EQUAL_UINT8(100, lipoPercent(4250));
    TEST_ASSERT_EQUAL_UINT8(50, lipoPercent(3840));
    TEST_ASSERT_LESS_THAN(20, lipoPercent(3700));
    TEST_ASSERT_EQUAL_UINT8(0, lipoPercent(3000));
    for (int mv = 3000; mv < 4300; mv++) TEST_ASSERT_TRUE(lipoPercent(mv + 1) >= lipoPercent(mv));
    Battery b;
    b.add(150);
    TEST_ASSERT_FALSE(b.present());
    TEST_ASSERT_FALSE(b.critical());       // USB power is not an empty battery
    b.add(3900);
    TEST_ASSERT_TRUE(b.present());
    TEST_ASSERT_EQUAL_UINT16(3900, b.mv());
    b.add(3800);
    TEST_ASSERT_EQUAL_UINT16(3890, b.mv());
}

void test_channel_plan_is_inside_the_band() {
    for (int i = 0; i < CHANNEL_COUNT; i++) {
        TEST_ASSERT_TRUE(CHANNELS[i].rf >= 2);
        TEST_ASSERT_TRUE(CHANNELS[i].rf <= 82);
        TEST_ASSERT_TRUE(strlen(CHANNELS[i].name) <= 10);
        for (int k = 0; k < i; k++) TEST_ASSERT_TRUE(abs(CHANNELS[i].rf - CHANNELS[k].rf) >= 2);
    }
}

}  // namespace

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_chacha20_rfc8439_vector);
    RUN_TEST(test_siphash24_reference_vectors);
    RUN_TEST(test_packet_round_trip);
    RUN_TEST(test_packet_rejects_any_flipped_bit);
    RUN_TEST(test_packet_rejects_wrong_key_channel_and_mode);
    RUN_TEST(test_packet_rejects_step_index_outside_table);
    RUN_TEST(test_units_never_share_keystream);
    RUN_TEST(test_unit_id_is_stable_and_not_zero);
    RUN_TEST(test_counter_never_repeats_across_power_cuts);
    RUN_TEST(test_counter_refuses_when_reserve_is_used_up);
    RUN_TEST(test_talker_lock);
    RUN_TEST(test_link_meter);
    RUN_TEST(test_adpcm_quality);
    RUN_TEST(test_link_without_loss_adds_no_damage);
    RUN_TEST(test_concealment_beats_silence);
    RUN_TEST(test_signal_loss_fades_out_and_stops);
    RUN_TEST(test_very_short_message_is_played);
    RUN_TEST(test_late_packet_is_played_not_dropped);
    RUN_TEST(test_mic_levels);
    RUN_TEST(test_mic_removes_dc_and_hides_ptt_click);
    RUN_TEST(test_vox);
    RUN_TEST(test_squelch_and_volume);
    RUN_TEST(test_button_debounce_and_repeat);
    RUN_TEST(test_tx_control);
    RUN_TEST(test_releasing_ptt_stops_even_with_vox_open);
    RUN_TEST(test_menu_navigation);
    RUN_TEST(test_quick_volume_closes_itself);
    RUN_TEST(test_scan);
    RUN_TEST(test_settings_from_flash_are_checked);
    RUN_TEST(test_battery);
    RUN_TEST(test_channel_plan_is_inside_the_band);
    return UNITY_END();
}
