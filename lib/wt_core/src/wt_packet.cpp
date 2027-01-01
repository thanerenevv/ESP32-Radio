#include "wt_packet.h"
#include <string.h>
#include "wt_cipher.h"

namespace wt {
namespace {

constexpr size_t kClearLen  = offsetof(Packet, idx);
constexpr size_t kSecretLen = offsetof(Packet, tag) - kClearLen;
constexpr size_t kTaggedLen = offsetof(Packet, tag);
static_assert(kSecretLen <= 32, "cipher and tag key must not share keystream bytes");

// The keystream depends on key, sender, counter, channel and packet type. Including the
// sender matters: units share one key, and two that reached the same counter value would
// otherwise use identical keystream, which lets an eavesdropper cancel the encryption out.
void keystream(const Packet &p, uint8_t rfChannel, const uint8_t key[32], uint8_t ks[64]) {
    uint8_t nonce[12] = {};
    nonce[0] = (uint8_t)p.ctr;
    nonce[1] = (uint8_t)(p.ctr >> 8);
    nonce[2] = (uint8_t)(p.ctr >> 16);
    nonce[3] = (uint8_t)(p.ctr >> 24);
    nonce[4] = (uint8_t)p.src;
    nonce[5] = (uint8_t)(p.src >> 8);
    nonce[6] = rfChannel;
    nonce[7] = p.type;
    chacha20Block(key, 0, nonce, ks);
}

void xorSecret(Packet &p, const uint8_t ks[64]) {
    uint8_t *b = reinterpret_cast<uint8_t *>(&p) + kClearLen;
    for (size_t i = 0; i < kSecretLen; i++) b[i] ^= ks[i];
}

uint16_t computeTag(const Packet &p, const uint8_t ks[64]) {
    return (uint16_t)siphash24(ks + 32, reinterpret_cast<const uint8_t *>(&p), kTaggedLen);
}

const uint8_t kNoKey[32] = {};

}  // namespace

void seal(Packet &out, const VoiceFrame &in, uint16_t src, uint8_t rfChannel,
          const uint8_t key[32], bool encrypt) {
    out.type = (uint8_t)((kProtocolVersion << 4) | (uint8_t)in.kind);
    out.src  = src;
    out.ctr  = in.ctr;
    out.idx  = in.idx;
    out.pred = in.pred;
    memcpy(out.data, in.data, sizeof(out.data));

    uint8_t ks[64];
    keystream(out, rfChannel, encrypt ? key : kNoKey, ks);
    if (encrypt) xorSecret(out, ks);
    out.tag = computeTag(out, ks);
}

bool open(const Packet &in, VoiceFrame &out, uint8_t rfChannel,
          const uint8_t key[32], bool encrypt) {
    if ((in.type >> 4) != kProtocolVersion || in.src == 0) return false;
    const uint8_t kind = in.type & 0x0F;
    if (kind != (uint8_t)FrameKind::Voice && kind != (uint8_t)FrameKind::End) return false;

    uint8_t ks[64];
    keystream(in, rfChannel, encrypt ? key : kNoKey, ks);
    if (in.tag != computeTag(in, ks)) return false;

    Packet p = in;
    if (encrypt) xorSecret(p, ks);
    if (p.idx > kAdpcmMaxIdx) return false;

    out.ctr  = p.ctr;
    out.kind = (FrameKind)kind;
    out.idx  = p.idx;
    out.pred = p.pred;
    memcpy(out.data, p.data, sizeof(out.data));
    return true;
}

uint16_t unitIdFromMac(uint64_t mac) {
    static const uint8_t k[16] = {'w','a','l','k','i','e','-','u','n','i','t','-','i','d','0','3'};
    uint8_t b[8];
    for (int i = 0; i < 8; i++) b[i] = (uint8_t)(mac >> (8 * i));
    const uint64_t h = siphash24(k, b, sizeof(b));
    for (int i = 0; i < 4; i++) {
        const uint16_t id = (uint16_t)(h >> (16 * i));
        if (id) return id;
    }
    return 1;
}

TalkerLock::Verdict TalkerLock::check(uint16_t src, const VoiceFrame &f,
                                      uint32_t nowMs, uint32_t &lost) {
    lost = 0;
    const bool fresh = src_ != 0 && nowMs - lastMs_ < kHoldMs;
    if (fresh && src == src_) {
        const int32_t step = (int32_t)(f.ctr - ctr_);
        if (step <= 0) return Verdict::Duplicate;
        const bool resumed = ended_;
        if (!resumed) lost = (uint32_t)step - 1;
        ctr_    = f.ctr;
        lastMs_ = nowMs;
        ended_  = f.kind == FrameKind::End;
        return resumed && !ended_ ? Verdict::NewTalker : Verdict::Accept;
    }
    if (fresh && !ended_) return Verdict::Busy;
    if (f.kind == FrameKind::End) return Verdict::Duplicate;   // end of something never heard
    src_ = src; ctr_ = f.ctr; lastMs_ = nowMs; ended_ = false;
    return Verdict::NewTalker;
}

void LinkMeter::update(uint32_t nowMs) {
    const bool firstReading = bars_ == 0 && got_ >= 20;   // 100 ms into a call
    if (nowMs - windowMs_ < 500 && !firstReading) return;
    windowMs_ = nowMs;
    const uint32_t total = got_ + lost_;
    if (got_ == 0) {
        bars_ = 0;
    } else {
        const uint32_t pct = 100 * got_ / total;
        bars_ = pct >= 98 ? 4 : pct >= 90 ? 3 : pct >= 70 ? 2 : 1;
        // The chip only reports "above / below -64 dBm". A perfect but weak link gets
        // three bars, so the fourth one means there is range to spare.
        if (bars_ == 4 && strong_ * 2 < got_) bars_ = 3;
    }
    got_ = lost_ = strong_ = 0;
}

}  // namespace wt
