// SpikeCamp tracker firmware, based on Meshtastic(R).
// New file, added 2026-12-19 by SpikeCamp. GPL-3.0-only, like the rest of this program.
//
// Native tests for the SpikeCamp SOS (src/modules/SpikeCampSosLogic.*):
//  - the packet encoder, byte for byte against the worked examples in SpikeCamp's docs/mesh-packet.md (the same vectors
//    the SpikeCamp app's scripts/mesh-relay-test.mts and the mesh bridge's test_serial_bridge.py check);
//  - the 7-tap rules from the SOS report (v2, section 1).
#include "modules/SpikeCampSosLogic.h"

#include "TestUtil.h"
#include <Arduino.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <unity.h>
#include <vector>

using namespace spikecamp;

// 2026-12-15 13:32:00 PST, the time of every worked example.
static const uint32_t T0 = 1797370320;
static const int32_t LAT = 336846123;    // 33.6846123
static const int32_t LON = -1175401234;  // -117.5401234

static std::vector<uint8_t> hex(const char *s)
{
    std::vector<uint8_t> out;
    std::string h;
    for (const char *p = s; *p; p++)
        if (*p != ' ')
            h += *p;
    for (size_t i = 0; i + 1 < h.size(); i += 2)
        out.push_back((uint8_t)strtol(h.substr(i, 2).c_str(), nullptr, 16));
    return out;
}

static void expectBytes(const AppPacket &p, const char *expected)
{
    uint8_t buf[APP_MAX_BYTES];
    size_t n = encodeApp(p, buf, sizeof(buf));
    std::vector<uint8_t> want = hex(expected);
    TEST_ASSERT_EQUAL_UINT32(want.size(), n);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(want.data(), buf, want.size());
    AppHeader h;
    TEST_ASSERT_TRUE(decodeAppHeader(buf, n, h));
    TEST_ASSERT_EQUAL_UINT8(p.kind, h.kind);
    TEST_ASSERT_EQUAL_UINT16(p.id, h.id);
    TEST_ASSERT_EQUAL_UINT32(p.t, h.t);
}

static AppPacket base(uint8_t kind, uint16_t id)
{
    AppPacket p;
    p.kind = kind;
    p.id = id;
    p.t = T0;
    p.hasPos = true;
    p.latI = LAT;
    p.lonI = LON;
    p.callsign = "Alpha 1";
    return p;
}

void setUp(void) {}
void tearDown(void) {}

// ---- the id and the seed ----

void test_iso_seed_and_sos_id(void)
{
    char seed[25];
    isoSeed(T0, seed);
    TEST_ASSERT_EQUAL_STRING("2026-12-15T21:32:00.000Z", seed);
    TEST_ASSERT_EQUAL_UINT16(60031, appEventId("2026-12-15T21:32:00.000Z")); // 0xea7f, docs/mesh-packet.md
    TEST_ASSERT_EQUAL_UINT16(0xea7f, sosEventId(T0));
    isoSeed(0, seed);
    TEST_ASSERT_EQUAL_STRING("1970-01-01T00:00:00.000Z", seed);
    isoSeed(951825600, seed); // a leap day
    TEST_ASSERT_EQUAL_STRING("2000-02-29T12:00:00.000Z", seed);
}

void test_accuracy_codes(void)
{
    TEST_ASSERT_EQUAL_UINT8(6, accCode(6));
    TEST_ASSERT_EQUAL_UINT8(9, accCode(8.2f)); // rounds up
    TEST_ASSERT_EQUAL_UINT8(127, accCode(127));
    TEST_ASSERT_EQUAL_UINT8(0x8b, accCode(300)); // read back as 304 m
    TEST_ASSERT_EQUAL_UINT32(304, accMetres(0x8b));
    TEST_ASSERT_EQUAL_UINT8(255, accCode(5000));
    TEST_ASSERT_EQUAL_UINT8(1, accCode(0));
    TEST_ASSERT_EQUAL_FLOAT(6.0f, accFromDop(120, 0)); // HDOP 1.2 x 5 m
    TEST_ASSERT_EQUAL_FLOAT(10.0f, accFromDop(0, 200)); // PDOP when there's no HDOP
    TEST_ASSERT_EQUAL_FLOAT(0.0f, accFromDop(0, 0));
}

// ---- the worked examples in docs/mesh-packet.md ----

void test_checkin_ok(void)
{
    AppPacket p = base(KIND_OK, 0x2c41);
    p.accM = 6;
    p.battery = 82;
    expectBytes(p, "53 11 0f 41 2c d0 b1 21 6b 2b dd 13 14 ee cc f0 b9 06 52 07 41 6c 70 68 61 20 31");
}

void test_sos(void)
{
    AppPacket p = base(KIND_SOS, 0xea7f);
    p.accM = 9;
    p.battery = 64;
    expectBytes(p, "53 15 0f 7f ea d0 b1 21 6b 2b dd 13 14 ee cc f0 b9 09 40 07 41 6c 70 68 61 20 31");
}

void test_sos_with_note(void)
{
    AppPacket p = base(KIND_SOS, 0xea7f);
    p.accM = 9;
    p.battery = 64;
    p.note = "ankle, can walk";
    expectBytes(p, "53 15 1f 7f ea d0 b1 21 6b 2b dd 13 14 ee cc f0 b9 09 40 07 41 6c 70 68 61 20 31 0f 61 6e 6b 6c 65 2c "
                   "20 63 61 6e 20 77 61 6c 6b");
}

void test_roll_call_needs_help(void)
{
    AppPacket p = base(KIND_HELP, 0x9e07);
    p.accM = 300;
    p.battery = 101;
    p.par = true;
    expectBytes(p, "53 12 2f 07 9e d0 b1 21 6b 2b dd 13 14 ee cc f0 b9 8b 65 07 41 6c 70 68 61 20 31");
}

void test_sos_cancel(void)
{
    AppPacket p;
    p.kind = KIND_SOS_CANCEL;
    p.id = 0xea7f;
    p.t = T0 + 600;
    p.callsign = "Alpha 1";
    expectBytes(p, "53 16 08 7f ea 28 b4 21 6b 07 41 6c 70 68 61 20 31");
}

void test_receipts(void)
{
    AppPacket heard;
    heard.kind = KIND_RECEIPT;
    heard.id = 0xea7f;
    heard.t = T0 + 4;
    expectBytes(heard, "53 17 00 7f ea d4 b1 21 6b");

    AppPacket acked = heard;
    acked.t = T0 + 95;
    acked.acked = true;
    acked.callsign = "Ops 1";
    expectBytes(acked, "53 17 48 7f ea 2f b2 21 6b 05 4f 70 73 20 31");

    // What the tracker reads from them.
    std::vector<uint8_t> b = hex("53 17 48 7f ea 2f b2 21 6b 05 4f 70 73 20 31");
    AppHeader h;
    TEST_ASSERT_TRUE(decodeAppHeader(b.data(), b.size(), h));
    TEST_ASSERT_EQUAL_UINT8(KIND_RECEIPT, h.kind);
    TEST_ASSERT_EQUAL_UINT16(0xea7f, h.id);
    TEST_ASSERT_TRUE(h.flags & FLAG_ACKED);
    // Cut short, or not ours: not read.
    TEST_ASSERT_FALSE(decodeAppHeader(b.data(), b.size() - 1, h));
    b[0] = 0x54;
    TEST_ASSERT_FALSE(decodeAppHeader(b.data(), b.size(), h));
    std::vector<uint8_t> reserved = hex("53 18 00 7f ea d4 b1 21 6b"); // kind 8 is reserved
    TEST_ASSERT_FALSE(decodeAppHeader(reserved.data(), reserved.size(), h));
}

// The tracker's own SOS: POS, ACC and the note "Tracker button"; no battery (the field is the phone's) and no callsign.
void test_tracker_sos(void)
{
    AppPacket p;
    p.kind = KIND_SOS;
    p.id = sosEventId(T0);
    p.t = T0;
    p.hasPos = true;
    p.latI = LAT;
    p.lonI = LON;
    p.accM = accFromDop(180, 0); // HDOP 1.8 -> 9 m
    p.note = TRACKER_SOS_NOTE;
    expectBytes(p, "53 15 13 7f ea d0 b1 21 6b 2b dd 13 14 ee cc f0 b9 09 0e 54 72 61 63 6b 65 72 20 62 75 74 74 6f 6e");

    // No fix yet: it goes without POS rather than waiting.
    p.hasPos = false;
    p.accM = 0;
    expectBytes(p, "53 15 10 7f ea d0 b1 21 6b 0e 54 72 61 63 6b 65 72 20 62 75 74 74 6f 6e");
}

void test_text_fields_are_cleaned_and_clipped(void)
{
    AppPacket p;
    p.kind = KIND_OK;
    p.id = 1;
    p.t = T0;
    p.callsign = "  Alpha\t\t1  ";
    expectBytes(p, "53 11 08 01 00 d0 b1 21 6b 07 41 6c 70 68 61 20 31");
    p.callsign = "Engine 12 Captain"; // 12 bytes at most
    expectBytes(p, "53 11 08 01 00 d0 b1 21 6b 0c 45 6e 67 69 6e 65 20 31 32 20 43 61");
    p.callsign = "Crew \xc3\xa9\xc3\xa9\xc3\xa9\xc3\xa9"; // "Crew éééé" is 13 bytes: cut before the last é, never inside it
    expectBytes(p, "53 11 08 01 00 d0 b1 21 6b 0b 43 72 65 77 20 c3 a9 c3 a9 c3 a9");
}

// ---- the 7-tap rules ----

struct Run {
    TapCounter c;
    uint32_t now = 1000;
    std::vector<TapEvent> events;
    explicit Run(bool shadow = false) : c(shadow) {}

    void drain()
    {
        TapEvent e;
        while (c.next(e))
            events.push_back(e);
    }
    // Let time pass, looking every 20 ms like the module does.
    void wait(uint32_t ms)
    {
        while (ms) {
            uint32_t step = ms < 20 ? ms : 20;
            now += step; // wraps like millis()
            ms -= step;
            c.tick(now);
            drain();
        }
    }
    void press(uint32_t ms)
    {
        c.onButton(true, now);
        drain();
        wait(ms);
        c.onButton(false, now);
        drain();
    }
    void taps(int n, uint32_t pressMs = 120, uint32_t gapMs = 400)
    {
        for (int i = 0; i < n; i++) {
            press(pressMs);
            if (i < n - 1)
                wait(gapMs);
        }
    }
    int count(TapEventType t) const
    {
        int k = 0;
        for (auto &e : events)
            k += e.type == t;
        return k;
    }
    uint8_t lastTick() const
    {
        uint8_t k = 0;
        for (auto &e : events)
            if (e.type == TAP_TICK)
                k = e.count;
        return k;
    }
};

void test_seven_taps_count_down_then_send(void)
{
    Run r;
    r.taps(7);
    TEST_ASSERT_EQUAL(7, r.count(TAP_TICK));
    TEST_ASSERT_EQUAL(7, r.lastTick());
    TEST_ASSERT_EQUAL(1, r.count(TAP_COUNTDOWN)); // at once, on tap 7
    TEST_ASSERT_EQUAL(0, r.count(TAP_SEND));
    r.wait(2900);
    TEST_ASSERT_EQUAL(0, r.count(TAP_SEND)); // still counting down
    r.wait(200);
    TEST_ASSERT_EQUAL(1, r.count(TAP_SEND));
    TEST_ASSERT_EQUAL(0, r.count(TAP_SHADOW));
    // The sequence: 7 presses of 120 ms, 6 gaps of 400 ms.
    const TapSequence &s = r.c.lastSequence();
    TEST_ASSERT_EQUAL_UINT8(7, s.taps);
    for (int i = 0; i < 7; i++)
        TEST_ASSERT_UINT16_WITHIN(20, 120, s.pressMs[i]);
    for (int i = 0; i < 6; i++)
        TEST_ASSERT_UINT16_WITHIN(20, 400, s.gapMs[i]);
}

void test_six_taps_then_a_pause_send_nothing(void)
{
    Run r;
    r.taps(6);
    r.wait(10000);
    TEST_ASSERT_EQUAL(6, r.lastTick());
    TEST_ASSERT_EQUAL(0, r.count(TAP_COUNTDOWN));
    TEST_ASSERT_EQUAL(0, r.count(TAP_SEND));
    TEST_ASSERT_EQUAL(1, r.count(TAP_CLOSED));
    TEST_ASSERT_EQUAL_UINT8(TapCounter::TS_IDLE, r.c.state());
    // The count starts again: one more tap is tap 1, not tap 7.
    r.taps(1);
    TEST_ASSERT_EQUAL(1, r.lastTick());
    TEST_ASSERT_EQUAL(0, r.count(TAP_COUNTDOWN));
}

void test_taps_2_1_s_apart_never_add_up(void)
{
    Run r;
    r.taps(10, 120, 2100);
    r.wait(5000);
    TEST_ASSERT_EQUAL(10, r.count(TAP_TICK));
    TEST_ASSERT_EQUAL(1, r.lastTick());
    for (auto &e : r.events)
        if (e.type == TAP_TICK)
            TEST_ASSERT_EQUAL_UINT8(1, e.count);
    TEST_ASSERT_EQUAL(0, r.count(TAP_COUNTDOWN));
    TEST_ASSERT_EQUAL(0, r.count(TAP_SEND));
    TEST_ASSERT_EQUAL(0, r.count(TAP_PING));
}

void test_taps_1_9_s_apart_do(void)
{
    Run r;
    r.taps(7, 120, 1900);
    TEST_ASSERT_EQUAL(1, r.count(TAP_COUNTDOWN));
    r.wait(3100);
    TEST_ASSERT_EQUAL(1, r.count(TAP_SEND));
}

void test_a_press_over_800_ms_restarts_the_count(void)
{
    Run r;
    r.taps(3);
    r.wait(400);
    r.press(900); // a hold, not a tap
    r.wait(400);
    r.taps(4);
    r.wait(3500);
    TEST_ASSERT_EQUAL(7, r.count(TAP_TICK));
    TEST_ASSERT_EQUAL(4, r.lastTick());
    TEST_ASSERT_EQUAL(0, r.count(TAP_COUNTDOWN));
    TEST_ASSERT_EQUAL(0, r.count(TAP_SEND));
    // 800 ms is still a tap.
    Run s;
    s.taps(7, 800, 300);
    TEST_ASSERT_EQUAL(1, s.count(TAP_COUNTDOWN));
}

void test_contact_bounce_is_not_a_tap(void)
{
    Run r;
    r.taps(3);
    r.wait(100);
    r.press(20); // bounce: neither a tap nor a reset
    r.wait(100);
    r.taps(4);
    TEST_ASSERT_EQUAL(7, r.lastTick());
    TEST_ASSERT_EQUAL(1, r.count(TAP_COUNTDOWN));
}

void test_a_mash_of_12_sends_once(void)
{
    Run r;
    r.taps(12, 90, 150);
    r.wait(4000);
    TEST_ASSERT_EQUAL(7, r.count(TAP_TICK)); // taps 8-12 are ignored
    TEST_ASSERT_EQUAL(1, r.count(TAP_COUNTDOWN));
    TEST_ASSERT_EQUAL(1, r.count(TAP_SEND));
    TEST_ASSERT_EQUAL(0, r.count(TAP_CANCELLED));
    // Taps in the 5 s after sending are ignored too.
    r.taps(7, 90, 150);
    r.wait(4000);
    TEST_ASSERT_EQUAL(1, r.count(TAP_SEND));
}

void test_a_hold_during_the_countdown_cancels(void)
{
    Run r;
    r.taps(7);
    r.wait(500);
    r.press(1100); // the cancel fires at 1 s, while still held
    TEST_ASSERT_EQUAL(1, r.count(TAP_CANCELLED));
    r.wait(10000);
    TEST_ASSERT_EQUAL(0, r.count(TAP_SEND));
    TEST_ASSERT_EQUAL_UINT8(TapCounter::TS_IDLE, r.c.state());
    // The release after the cancel isn't a tap.
    TEST_ASSERT_EQUAL(7, r.count(TAP_TICK));
}

void test_a_short_hold_during_the_countdown_does_not_cancel(void)
{
    Run r;
    r.taps(7);
    r.wait(300);
    r.press(900);
    r.wait(3000);
    TEST_ASSERT_EQUAL(0, r.count(TAP_CANCELLED));
    TEST_ASSERT_EQUAL(1, r.count(TAP_SEND));
}

void test_shadow_mode_never_sends(void)
{
    Run r(true);
    r.taps(7);
    TEST_ASSERT_EQUAL(7, r.count(TAP_TICK)); // it still ticks
    TEST_ASSERT_EQUAL(1, r.count(TAP_COUNTDOWN)); // and counts down
    r.wait(3500);
    TEST_ASSERT_EQUAL(1, r.count(TAP_SHADOW));
    // Again, and a mash: still nothing sent.
    r.wait(6000);
    r.taps(12, 90, 150);
    r.wait(8000); // past the countdown and the 5 s of ignored taps after it
    r.taps(7, 300, 1500);
    r.wait(6000);
    TEST_ASSERT_EQUAL(3, r.count(TAP_SHADOW));
    TEST_ASSERT_EQUAL(0, r.count(TAP_SEND));
    TEST_ASSERT_TRUE(r.c.shadow());
}

void test_two_taps_then_a_gap_ping(void)
{
    Run r;
    r.taps(2);
    TEST_ASSERT_EQUAL(0, r.count(TAP_PING)); // only once the 2 s gap closes it
    r.wait(2100);
    TEST_ASSERT_EQUAL(1, r.count(TAP_PING));
    // 3 taps don't ping (and no longer turn GPS off: the module does nothing at 3).
    Run s;
    s.taps(3);
    s.wait(2500);
    TEST_ASSERT_EQUAL(0, s.count(TAP_PING));
    TEST_ASSERT_EQUAL(1, s.count(TAP_CLOSED));
}

void test_millis_wraparound(void)
{
    Run r;
    r.now = 0xffffffffu - 1500;
    r.taps(7);
    r.wait(3100);
    TEST_ASSERT_EQUAL(1, r.count(TAP_SEND));
}

void setup()
{
    initializeTestEnvironment();
    UNITY_BEGIN();
    RUN_TEST(test_iso_seed_and_sos_id);
    RUN_TEST(test_accuracy_codes);
    RUN_TEST(test_checkin_ok);
    RUN_TEST(test_sos);
    RUN_TEST(test_sos_with_note);
    RUN_TEST(test_roll_call_needs_help);
    RUN_TEST(test_sos_cancel);
    RUN_TEST(test_receipts);
    RUN_TEST(test_tracker_sos);
    RUN_TEST(test_text_fields_are_cleaned_and_clipped);
    RUN_TEST(test_seven_taps_count_down_then_send);
    RUN_TEST(test_six_taps_then_a_pause_send_nothing);
    RUN_TEST(test_taps_2_1_s_apart_never_add_up);
    RUN_TEST(test_taps_1_9_s_apart_do);
    RUN_TEST(test_a_press_over_800_ms_restarts_the_count);
    RUN_TEST(test_contact_bounce_is_not_a_tap);
    RUN_TEST(test_a_mash_of_12_sends_once);
    RUN_TEST(test_a_hold_during_the_countdown_cancels);
    RUN_TEST(test_a_short_hold_during_the_countdown_does_not_cancel);
    RUN_TEST(test_shadow_mode_never_sends);
    RUN_TEST(test_two_taps_then_a_gap_ping);
    RUN_TEST(test_millis_wraparound);
    exit(UNITY_END());
}

void loop() {}
