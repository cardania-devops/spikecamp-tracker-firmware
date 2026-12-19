// SpikeCamp tracker firmware, based on Meshtastic(R).
// New file, added 2026-12-19 by SpikeCamp. GPL-3.0-only, like the rest of this program.
// See SpikeCampSosLogic.h.
#include "SpikeCampSosLogic.h"

#include <initializer_list>
#include <math.h>
#include <string.h>

namespace spikecamp
{

// ---------------------------------------------------------------------------------------------------------------------
// Packet
// ---------------------------------------------------------------------------------------------------------------------

uint8_t accCode(float m)
{
    if (!(m > 0))
        return 1;
    if (m <= 127) {
        float c = ceilf(m);
        return c < 1 ? 1 : (uint8_t)c;
    }
    float c = 128 + ceilf((m - 128) / 16);
    return c > 255 ? 255 : (uint8_t)c;
}

uint32_t accMetres(uint8_t code)
{
    return code < 128 ? code : 128 + (uint32_t)(code - 128) * 16;
}

float accFromDop(uint32_t hdopX100, uint32_t pdopX100)
{
    const uint32_t uereM = 5; // SpikeCamp's MESH_UERE_M (track/formats.ts)
    uint32_t dop = hdopX100 ? hdopX100 : pdopX100;
    return dop ? (float)(dop * uereM) / 100.0f : 0; // multiply first, so 1.8 x 5 is exactly 9, not 9.0000005
}

// The app's clean(): control characters become spaces, runs of white space become one space, and the ends are trimmed.
// Then the result is cut to at most `max` bytes at a UTF-8 character boundary. Returns the length written to `out`.
static size_t cleanClip(const char *s, uint8_t *out, size_t max)
{
    size_t n = 0;
    bool space = false;
    for (const unsigned char *p = (const unsigned char *)s; *p; p++) {
        unsigned char c = *p;
        bool ws = c < 0x20 || c == 0x7f || c == ' ';
        if (ws) {
            space = n > 0; // a space only between words, never leading
            continue;
        }
        if (space) {
            if (n >= max)
                break;
            out[n++] = ' ';
            space = false;
        }
        if (n >= max)
            break;
        out[n++] = c;
    }
    // Don't end inside a multi-byte character: drop a trailing lead byte and its partial continuation bytes.
    if (n > 0 && (out[n - 1] & 0x80)) {
        size_t i = n;
        while (i > 0 && (out[i - 1] & 0xc0) == 0x80)
            i--;
        if (i > 0) {
            unsigned char lead = out[i - 1];
            size_t want = (lead & 0xe0) == 0xc0 ? 2 : (lead & 0xf0) == 0xe0 ? 3 : (lead & 0xf8) == 0xf0 ? 4 : 1;
            if (n - (i - 1) < want)
                n = i - 1;
        }
    }
    // A trailing space can't happen (spaces are only written before a word), so nothing to trim.
    return n;
}

static void putU32(uint8_t *out, size_t &i, uint32_t v)
{
    out[i++] = v & 0xff;
    out[i++] = (v >> 8) & 0xff;
    out[i++] = (v >> 16) & 0xff;
    out[i++] = (v >> 24) & 0xff;
}

size_t encodeApp(const AppPacket &p, uint8_t *out, size_t cap)
{
    if (p.kind < KIND_OK || p.kind > KIND_RECEIPT || cap < APP_MAX_BYTES)
        return 0;
    size_t i = 0;
    out[i++] = APP_MAGIC;
    out[i++] = (uint8_t)(APP_PACKET_VERSION << 4 | p.kind);
    out[i++] = 0; // flags, filled in below
    out[i++] = p.id & 0xff;
    out[i++] = p.id >> 8;
    putU32(out, i, p.t);
    uint8_t flags = 0;
    bool posOk = p.hasPos && !(p.latI == 0 && p.lonI == 0) && p.latI >= -900000000 && p.latI <= 900000000 &&
                 p.lonI >= -1800000000 && p.lonI <= 1800000000;
    if (posOk) {
        flags |= FLAG_POS;
        putU32(out, i, (uint32_t)p.latI);
        putU32(out, i, (uint32_t)p.lonI);
    }
    if (p.accM > 0) {
        flags |= FLAG_ACC;
        out[i++] = accCode(p.accM);
    }
    if (p.battery >= 0 && p.battery <= 101) {
        flags |= FLAG_BAT;
        out[i++] = (uint8_t)p.battery;
    }
    if (p.callsign) {
        size_t n = cleanClip(p.callsign, out + i + 1, APP_CALLSIGN_MAX);
        if (n) {
            flags |= FLAG_CALL;
            out[i] = (uint8_t)n;
            i += 1 + n;
        }
    }
    if (p.note) {
        size_t n = cleanClip(p.note, out + i + 1, APP_NOTE_MAX);
        if (n) {
            flags |= FLAG_NOTE;
            out[i] = (uint8_t)n;
            i += 1 + n;
        }
    }
    if (p.par)
        flags |= FLAG_PAR;
    if (p.acked)
        flags |= FLAG_ACKED;
    out[2] = flags;
    return i;
}

bool decodeAppHeader(const uint8_t *b, size_t n, AppHeader &h)
{
    if (!b || n < APP_HEADER_BYTES || b[0] != APP_MAGIC || (b[1] >> 4) != APP_PACKET_VERSION)
        return false;
    uint8_t kind = b[1] & 15;
    if (kind < KIND_OK || kind > KIND_RECEIPT)
        return false;
    h.kind = kind;
    h.flags = b[2];
    h.id = (uint16_t)(b[3] | b[4] << 8);
    h.t = (uint32_t)b[5] | (uint32_t)b[6] << 8 | (uint32_t)b[7] << 16 | (uint32_t)b[8] << 24;
    size_t i = APP_HEADER_BYTES;
    if (h.flags & FLAG_POS)
        i += 8;
    if (h.flags & FLAG_ACC)
        i += 1;
    if (h.flags & FLAG_BAT)
        i += 1;
    if (i > n)
        return false;
    for (uint8_t f : {FLAG_CALL, FLAG_NOTE}) {
        if (!(h.flags & f))
            continue;
        if (i + 1 > n)
            return false;
        i += 1 + b[i];
        if (i > n)
            return false;
    }
    return true;
}

uint16_t appEventId(const char *seed)
{
    uint32_t h = 0x811c9dc5u;
    for (const unsigned char *p = (const unsigned char *)seed; *p; p++) {
        h ^= *p;
        h *= 0x01000193u;
    }
    return (uint16_t)((h ^ (h >> 16)) & 0xffff);
}

void isoSeed(uint32_t unixSeconds, char *out)
{
    // Days since 1970-01-01 to a civil date (Howard Hinnant's algorithm), so no platform gmtime is involved.
    uint32_t days = unixSeconds / 86400, secs = unixSeconds % 86400;
    int32_t z = (int32_t)days + 719468;
    int32_t era = z / 146097;
    uint32_t doe = (uint32_t)(z - era * 146097);
    uint32_t yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    int32_t y = (int32_t)yoe + era * 400;
    uint32_t doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    uint32_t mp = (5 * doy + 2) / 153;
    uint32_t d = doy - (153 * mp + 2) / 5 + 1;
    uint32_t m = mp < 10 ? mp + 3 : mp - 9;
    if (m <= 2)
        y++;
    unsigned hh = secs / 3600, mm = (secs / 60) % 60, ss = secs % 60;
    // Fixed width: "YYYY-MM-DDTHH:MM:SS.000Z"
    const unsigned vals[] = {(unsigned)y, m, d, hh, mm, ss};
    const uint8_t widths[] = {4, 2, 2, 2, 2, 2};
    const char seps[] = {'-', '-', 'T', ':', ':', '.'};
    size_t k = 0;
    for (int f = 0; f < 6; f++) {
        unsigned v = vals[f];
        for (int w = widths[f] - 1; w >= 0; w--) {
            out[k + w] = (char)('0' + v % 10);
            v /= 10;
        }
        k += widths[f];
        out[k++] = seps[f];
    }
    memcpy(out + k, "000Z", 5);
}

uint16_t sosEventId(uint32_t unixSeconds)
{
    char seed[25];
    isoSeed(unixSeconds, seed);
    return appEventId(seed);
}

// ---------------------------------------------------------------------------------------------------------------------
// Taps
// ---------------------------------------------------------------------------------------------------------------------

static inline bool reached(uint32_t now, uint32_t at)
{
    return (int32_t)(now - at) >= 0;
}

TapCounter::TapCounter(bool shadow, const TapRules &rules) : rules_(rules), shadow_(shadow) {}

void TapCounter::push(TapEventType type, uint8_t count)
{
    if (size_ == QUEUE) { // full: drop the oldest; the module drains every pass, so this doesn't happen in practice
        head_ = (head_ + 1) % QUEUE;
        size_--;
    }
    queue_[(head_ + size_) % QUEUE] = TapEvent{type, count};
    size_++;
}

bool TapCounter::next(TapEvent &e)
{
    if (!size_)
        return false;
    e = queue_[head_];
    head_ = (head_ + 1) % QUEUE;
    size_--;
    return true;
}

void TapCounter::close(bool byGap)
{
    if (count_ > 0) {
        last_ = seq_;
        if (byGap && count_ == 2)
            push(TAP_PING, 2);
        push(TAP_CLOSED, count_);
    }
    count_ = 0;
    seq_ = TapSequence();
    state_ = TS_IDLE;
}

void TapCounter::onButton(bool pressed, uint32_t now)
{
    if (pressed == pressed_)
        return;
    pressed_ = pressed;
    if (pressed) {
        pressStartMs_ = now;
        pressCancelled_ = false;
        if (state_ == TS_COUNTING && (uint32_t)(now - lastReleaseMs_) > rules_.gapMs)
            close(true);
        if (state_ == TS_QUIET && reached(now, quietUntilMs_))
            state_ = TS_IDLE;
        // Taps 8 and on: ignored during the countdown and the quiet time after sending.
        pressIgnored_ = state_ == TS_COUNTDOWN || state_ == TS_QUIET;
        return;
    }

    uint32_t held = now - pressStartMs_;
    if (pressCancelled_ || pressIgnored_) {
        pressCancelled_ = pressIgnored_ = false;
        return;
    }
    if (held < rules_.minTapMs)
        return; // contact bounce
    if (held > rules_.maxTapMs) {
        close(false); // a hold restarts the count
        return;
    }
    if (count_ > 0 && (uint32_t)(pressStartMs_ - lastReleaseMs_) > rules_.gapMs)
        close(true);
    if (count_ == 0)
        seq_.firstPressMs = pressStartMs_;
    else
        seq_.gapMs[count_ - 1] = (uint16_t)((pressStartMs_ - lastReleaseMs_) > 0xffff ? 0xffff : (pressStartMs_ - lastReleaseMs_));
    seq_.pressMs[count_] = (uint16_t)held;
    count_++;
    seq_.taps = count_;
    lastReleaseMs_ = now;
    state_ = TS_COUNTING;
    push(TAP_TICK, count_);
    if (count_ >= rules_.tapsToSend) {
        last_ = seq_;
        state_ = TS_COUNTDOWN;
        countdownStartMs_ = now;
        push(TAP_COUNTDOWN, count_);
    }
}

void TapCounter::tick(uint32_t now)
{
    switch (state_) {
    case TS_COUNTING:
        if (!pressed_ && (uint32_t)(now - lastReleaseMs_) > rules_.gapMs)
            close(true);
        break;
    case TS_COUNTDOWN:
        // Only a press that began inside the countdown can cancel it.
        if (pressed_ && pressIgnored_ && (uint32_t)(now - pressStartMs_) >= rules_.cancelHoldMs) {
            pressIgnored_ = false;
            pressCancelled_ = true;
            count_ = 0;
            seq_ = TapSequence();
            state_ = TS_IDLE;
            push(TAP_CANCELLED, rules_.tapsToSend);
        } else if ((uint32_t)(now - countdownStartMs_) >= rules_.countdownMs) {
            push(shadow_ ? TAP_SHADOW : TAP_SEND, rules_.tapsToSend);
            count_ = 0;
            seq_ = TapSequence();
            state_ = TS_QUIET;
            quietUntilMs_ = now + rules_.quietMs;
        }
        break;
    case TS_QUIET:
        if (!pressed_ && reached(now, quietUntilMs_))
            state_ = TS_IDLE;
        break;
    case TS_IDLE:
        break;
    }
}

} // namespace spikecamp
