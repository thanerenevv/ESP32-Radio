// Host-side unit tests for the hardware-independent code:  pio test -e native
#include <unity.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "adpcm.h"
#include "crypto.h"
#include "packet.h"

void setUp() {}
void tearDown() {}

static const uint8_t KEY_A[32] = {1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,
                                  17,18,19,20,21,22,23,24,25,26,27,28,29,30,31,32};
static uint8_t KEY_B[32];

static void make_audio(Packet &p, uint32_t nonce, uint16_t unit, uint8_t fill) {
    memset(&p, 0, sizeof(p));
    p.typeLen   = pkt_make_typelen(PKT_AUDIO, PACKET_DATA_MAX);
    p.nonce     = nonce;
    p.unit      = unit;
    p.adpcmPred = -1234;
    p.adpcmIdx  = 42;
    for (uint8_t i = 0; i < PACKET_DATA_MAX; i++) p.data[i] = (uint8_t)(fill + i);
}

// ---- RFC 8439 vectors ------------------------------------------------------

void test_chacha20_rfc8439_block() {
    uint8_t key[32];
    for (int i = 0; i < 32; i++) key[i] = (uint8_t)i;
    const uint8_t nonce[12] = {0,0,0,9, 0,0,0,0x4a, 0,0,0,0};
    const uint8_t expect[16] = {0x10,0xf1,0xe7,0xe4,0xd1,0x3b,0x59,0x15,0x50,0x0f,0xdd,0x1f,0xa3,0x20,0x71,0xc4};
    uint8_t out[64];
    chacha20_block(key, 1, nonce, out);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expect, out, 16);
}

void test_poly1305_rfc8439() {
    const uint8_t key[32] = {0x85,0xd6,0xbe,0x78,0x57,0x55,0x6d,0x33,0x7f,0x44,0x52,0xfe,0x42,0xd5,0x06,0xa8,
                             0x01,0x03,0x80,0x8a,0xfb,0x0d,0xb2,0xfd,0x4a,0xbf,0xf6,0xaf,0x41,0x49,0xf5,0x1b};
    const char *msg = "Cryptographic Forum Research Group";
    const uint8_t expect[16] = {0xa8,0x06,0x1d,0xc1,0x30,0x51,0x36,0xc6,0xc2,0x2b,0x8b,0xaf,0x0c,0x01,0x27,0xa9};
    uint8_t mac[16];
    poly1305_mac(key, (const uint8_t *)msg, strlen(msg), mac);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expect, mac, 16);
}

// ---- Packet seal / open ----------------------------------------------------

void test_packet_roundtrip_encrypted() {
    Packet p, orig;
    make_audio(p, 1000, 0xBEEF, 7);
    orig = p;
    packet_seal(p, KEY_A, true, 3);
    TEST_ASSERT_TRUE(memcmp(p.data, orig.data, PACKET_DATA_MAX) != 0);   // really encrypted
    TEST_ASSERT_TRUE(packet_open(p, KEY_A, true, 3));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(orig.data, p.data, PACKET_DATA_MAX);
    TEST_ASSERT_EQUAL_INT16(-1234, p.adpcmPred);
}

void test_packet_roundtrip_open_link() {
    Packet p, orig;
    make_audio(p, 5, 1, 9);
    orig = p;
    packet_seal(p, KEY_A, false, 0);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(orig.data, p.data, PACKET_DATA_MAX);   // payload stays clear
    TEST_ASSERT_TRUE(packet_open(p, KEY_A, false, 0));
}

void test_packet_rejects_wrong_key_channel_and_tampering() {
    Packet p;
    make_audio(p, 77, 0x1234, 1);
    packet_seal(p, KEY_A, true, 2);

    Packet t = p;
    TEST_ASSERT_FALSE(packet_open(t, KEY_B, true, 2));    // wrong key
    t = p;
    TEST_ASSERT_FALSE(packet_open(t, KEY_A, true, 3));    // wrong channel
    for (size_t i = 0; i < PACKET_SIZE; i++) {            // any single flipped bit anywhere
        for (int bit = 0; bit < 8; bit++) {
            t = p;
            ((uint8_t *)&t)[i] ^= (uint8_t)(1 << bit);
            TEST_ASSERT_FALSE(packet_open(t, KEY_A, true, 2));
        }
    }
    t = p;
    TEST_ASSERT_TRUE(packet_open(t, KEY_A, true, 2));     // untouched copy still opens
}

void test_packet_header_state_is_authenticated() {
    Packet p;
    make_audio(p, 9, 0x4242, 3);
    packet_seal(p, KEY_A, true, 0);
    p.adpcmIdx = 127;                                      // attacker pushes an out-of-range index
    TEST_ASSERT_FALSE(packet_open(p, KEY_A, true, 0));
}

void test_packet_end_is_authenticated() {
    Packet e;
    memset(&e, 0, sizeof(e));
    e.typeLen = pkt_make_typelen(PKT_END, 0);
    e.nonce = 12; e.unit = 0x0A0A;
    packet_seal(e, KEY_A, true, 1);
    Packet t = e;
    TEST_ASSERT_TRUE(packet_open(t, KEY_A, true, 1));
    t = e;
    TEST_ASSERT_FALSE(packet_open(t, KEY_B, true, 1));     // forged END with another key is dropped
}

void test_packet_rejects_bad_length_and_type() {
    Packet p;
    make_audio(p, 1, 1, 1);
    packet_seal(p, KEY_A, true, 0);
    p.typeLen = pkt_make_typelen(PKT_AUDIO, 31);           // longer than the payload area
    TEST_ASSERT_FALSE(packet_open(p, KEY_A, true, 0));
    p.typeLen = pkt_make_typelen(5, 4);                    // unknown type
    TEST_ASSERT_FALSE(packet_open(p, KEY_A, true, 0));
    p.typeLen = pkt_make_typelen(PKT_AUDIO, 0);            // empty audio packet
    TEST_ASSERT_FALSE(packet_open(p, KEY_A, true, 0));
}

// Two units share the key and both count from the same nonce: with different unit
// IDs their keystreams must differ (the original bug let them XOR to plaintext^plaintext).
void test_different_units_never_share_keystream() {
    Packet a, b, oa, ob;
    make_audio(a, 32768, 0x1111, 5);
    make_audio(b, 32768, 0x2222, 5);          // same nonce, same plaintext, other unit
    oa = a; ob = b;
    packet_seal(a, KEY_A, true, 0);
    packet_seal(b, KEY_A, true, 0);
    TEST_ASSERT_TRUE(memcmp(a.data, b.data, PACKET_DATA_MAX) != 0);

    // and the same unit with a different nonce differs too
    Packet c;
    make_audio(c, 32769, 0x1111, 5);
    packet_seal(c, KEY_A, true, 0);
    TEST_ASSERT_TRUE(memcmp(a.data, c.data, PACKET_DATA_MAX) != 0);
    (void)oa; (void)ob;
}

// ---- ADPCM -----------------------------------------------------------------

void test_adpcm_sanitize_clamps_index() {
    AdpcmState s = adpcm_sanitize(100, 127);
    TEST_ASSERT_EQUAL_INT8(88, s.idx);
    s = adpcm_sanitize(100, -128);
    TEST_ASSERT_EQUAL_INT8(0, s.idx);
    s = adpcm_sanitize(-5, 40);
    TEST_ASSERT_EQUAL_INT8(40, s.idx);
    TEST_ASSERT_EQUAL_INT16(-5, s.pred);
}

static void gen_speechlike(int16_t *buf, int n, int phase0) {
    for (int i = 0; i < n; i++) {
        double t = (double)(phase0 + i) / 8000.0;
        buf[i] = (int16_t)(6000.0 * sin(2 * 3.14159265 * 220.0 * t) + 2500.0 * sin(2 * 3.14159265 * 1300.0 * t));
    }
}

void test_adpcm_roundtrip_tracks_signal() {
    int16_t in[36], out[36];
    uint8_t enc[18];
    AdpcmState e = {0, 0}, d = {0, 0};
    double err = 0, sig = 0;
    for (int blk = 0; blk < 40; blk++) {
        gen_speechlike(in, 36, blk * 36);
        AdpcmState start = e;
        adpcm_encode_block(in, enc, 36, e);
        // decode from the header state of this packet, exactly like the receiver
        d = adpcm_sanitize(start.pred, start.idx);
        adpcm_decode_block(enc, out, 18, d);
        TEST_ASSERT_EQUAL_INT16(e.pred, d.pred);           // encoder and decoder agree on the end state
        TEST_ASSERT_EQUAL_INT8(e.idx, d.idx);
        if (blk >= 4) for (int i = 0; i < 36; i++) { double x = in[i] - out[i]; err += x * x; sig += (double)in[i] * in[i]; }
    }
    TEST_ASSERT_TRUE(err / sig < 0.01);                    // > 20 dB SNR once adapted
}

// Dropping packets (squelch or loss) must not hurt the next one: it decodes from
// its own header state and gives the same samples as a decoder that saw everything.
void test_adpcm_packet_decodes_independently() {
    int16_t in[36], full[36], solo[36];
    uint8_t enc[18];
    AdpcmState e = {0, 0}, follower = {0, 0};
    AdpcmState start = {0, 0};
    for (int blk = 0; blk < 10; blk++) {
        gen_speechlike(in, 36, blk * 36);
        start = e;
        adpcm_encode_block(in, enc, 36, e);
        if (blk < 9) adpcm_decode_block(enc, full, 18, follower);     // receiver that heard everything
    }
    AdpcmState a = follower;
    adpcm_decode_block(enc, full, 18, a);
    AdpcmState b = adpcm_sanitize(start.pred, start.idx);              // receiver that missed blocks 0..8
    adpcm_decode_block(enc, solo, 18, b);
    TEST_ASSERT_EQUAL_INT16_ARRAY(full, solo, 36);
}

int main(int, char **) {
    for (int i = 0; i < 32; i++) KEY_B[i] = (uint8_t)(KEY_A[i] ^ (i == 7 ? 1 : 0));
    UNITY_BEGIN();
    RUN_TEST(test_chacha20_rfc8439_block);
    RUN_TEST(test_poly1305_rfc8439);
    RUN_TEST(test_packet_roundtrip_encrypted);
    RUN_TEST(test_packet_roundtrip_open_link);
    RUN_TEST(test_packet_rejects_wrong_key_channel_and_tampering);
    RUN_TEST(test_packet_header_state_is_authenticated);
    RUN_TEST(test_packet_end_is_authenticated);
    RUN_TEST(test_packet_rejects_bad_length_and_type);
    RUN_TEST(test_different_units_never_share_keystream);
    RUN_TEST(test_adpcm_sanitize_clamps_index);
    RUN_TEST(test_adpcm_roundtrip_tracks_signal);
    RUN_TEST(test_adpcm_packet_decodes_independently);
    return UNITY_END();
}
