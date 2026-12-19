// SpikeCamp tracker firmware, based on Meshtastic(R).
// New file, added 2026-12-19 by SpikeCamp. GPL-3.0-only, like the rest of this program.
//
// The parts of the SpikeCamp SOS that need no radio, GPS or buzzer, so the native (Portduino) tests can check them:
//
//   1. SpikeCamp's mesh packet, v1. One packet on the private-app port (256) carries a check-in, an SOS, an SOS cancel or
//      command's receipt. The byte layout is SpikeCamp's published format (docs/mesh-packet.md in the SpikeCamp app
//      repository, and supabase/functions/track/meshApp.ts there). This encoder writes the same bytes, and the native
//      tests hold it to that document's worked examples.
//
//   2. The 7-tap rules for the tracker's one button: what counts as a tap, the 2 s window, the countdown after tap 7,
//      the 1 s hold that cancels it, and the taps that are ignored. The tap counter only reports what happened; the
//      module (SpikeCampSosModule) decides what to play and send.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace spikecamp
{

// ---------------------------------------------------------------------------------------------------------------------
// SpikeCamp mesh packet v1
// ---------------------------------------------------------------------------------------------------------------------

static const uint16_t APP_PORT = 256; // Meshtastic PortNum PRIVATE_APP
static const uint8_t APP_MAGIC = 0x53;
static const uint8_t APP_PACKET_VERSION = 1;
static const size_t APP_HEADER_BYTES = 9;
static const size_t APP_CALLSIGN_MAX = 12; // most UTF-8 bytes a sender puts in the callsign
static const size_t APP_NOTE_MAX = 32;     // most UTF-8 bytes a sender puts in the note
// Header, POS, ACC, BAT, callsign and note at their limits.
static const size_t APP_MAX_BYTES = APP_HEADER_BYTES + 8 + 1 + 1 + (1 + APP_CALLSIGN_MAX) + (1 + APP_NOTE_MAX);

enum AppKind : uint8_t {
    KIND_OK = 1,
    KIND_HELP = 2,
    KIND_AT_SAFETY = 3,
    KIND_TO_SAFETY = 4,
    KIND_SOS = 5,
    KIND_SOS_CANCEL = 6,
    KIND_RECEIPT = 7,
};

enum AppFlag : uint8_t {
    FLAG_POS = 0x01,
    FLAG_ACC = 0x02,
    FLAG_BAT = 0x04,
    FLAG_CALL = 0x08,
    FLAG_NOTE = 0x10,
    FLAG_PAR = 0x20,
    FLAG_ACKED = 0x40,
};

/** What the tracker's SOS says in the note field. The board and pushes show it, so command knows how it was raised. */
static const char *const TRACKER_SOS_NOTE = "Tracker button";

struct AppPacket {
    uint8_t kind = 0;
    uint16_t id = 0;
    uint32_t t = 0; // Unix seconds: when the event happened, not when it was sent
    bool hasPos = false;
    int32_t latI = 0, lonI = 0; // degrees x 1e7, like Meshtastic's latitude_i
    float accM = 0;             // metres; 0 or less = none
    int16_t battery = -1;       // 0-100, 101 on external power; anything else = none
    const char *callsign = nullptr;
    const char *note = nullptr;
    bool par = false;
    bool acked = false;
};

/** Writes the packet to `out` (at least APP_MAX_BYTES) and returns its length, or 0 for an unknown kind. */
size_t encodeApp(const AppPacket &p, uint8_t *out, size_t cap);

/** The fixed part of a received packet. False for anything that isn't a SpikeCamp v1 packet with a known kind, or is cut
 * short. It checks that every flagged field fits, like the app's decoder, but doesn't copy the text fields out. */
struct AppHeader {
    uint8_t kind = 0;
    uint8_t flags = 0;
    uint16_t id = 0;
    uint32_t t = 0;
};
bool decodeAppHeader(const uint8_t *b, size_t n, AppHeader &out);

/** Metres to the one-byte accuracy code, rounded up, so a fix is never claimed tighter than it was. */
uint8_t accCode(float m);
/** The code back to metres. */
uint32_t accMetres(uint8_t code);
/** A radio's own accuracy estimate in metres, the way SpikeCamp reads it (HDOP x 5 m, else PDOP x 5 m). DOPs are in
 * hundredths, as Meshtastic's Position carries them. 0 when neither is known. */
float accFromDop(uint32_t hdopX100, uint32_t pdopX100);

/** FNV-1a of `seed`, folded to 16 bits: the app's appEventId. */
uint16_t appEventId(const char *seed);
/** The SOS time as the app's ISO seed, e.g. "2026-12-15T21:32:00.000Z". `out` needs 25 bytes. */
void isoSeed(uint32_t unixSeconds, char *out);
/** The id every copy of an SOS raised at `unixSeconds` carries: appEventId(isoSeed(t)). */
uint16_t sosEventId(uint32_t unixSeconds);

// ---------------------------------------------------------------------------------------------------------------------
// The 7-tap rules (report v2, section 1)
// ---------------------------------------------------------------------------------------------------------------------

struct TapRules {
    uint16_t minTapMs = 40;      // shorter is contact bounce: ignored, and it doesn't break the count
    uint16_t maxTapMs = 800;     // longer is a hold, not a tap: it restarts the count
    uint16_t gapMs = 2000;       // each tap within this long of the last one's release
    uint8_t tapsToSend = 7;      // tap 7 starts the countdown at once
    uint8_t doubleTickFrom = 5;  // from tap 5, each tick is a double note
    uint16_t countdownMs = 3000; // after tap 7
    uint16_t cancelHoldMs = 1000; // a hold this long during the countdown cancels it
    uint16_t quietMs = 5000;      // taps are ignored this long after sending
};

enum TapEventType : uint8_t {
    TAP_TICK,      // a tap counted; `count` is 1-7
    TAP_COUNTDOWN, // tap 7: the countdown started
    TAP_CANCELLED, // a 1 s hold ended the countdown: nothing is sent
    TAP_SEND,      // the countdown ran out: send the SOS. Never in shadow mode.
    TAP_SHADOW,    // shadow mode: the countdown ran out, and an SOS would have been sent. Log it; send nothing.
    TAP_PING,      // a sequence of exactly 2 taps closed with a gap: the stock double-press position ping
    TAP_CLOSED,    // a sequence of 1-6 taps ended (a gap, or a hold); `count` taps
};

struct TapEvent {
    TapEventType type;
    uint8_t count;
};

/** The taps of the sequence an event refers to. gapMs[i] is from tap i's release to tap i+1's press. */
struct TapSequence {
    uint8_t taps = 0;
    uint32_t firstPressMs = 0;
    uint16_t pressMs[7] = {0};
    uint16_t gapMs[6] = {0};
};

class TapCounter
{
  public:
    enum State : uint8_t { TS_IDLE, TS_COUNTING, TS_COUNTDOWN, TS_QUIET };

    explicit TapCounter(bool shadow, const TapRules &rules = TapRules());

    /** The button's state changed at `nowMs`. Repeats of the same state are ignored. */
    void onButton(bool pressed, uint32_t nowMs);
    /** Time passed: closes sequences, runs the countdown and the cancel hold. Call it often (every 20 ms or so) while
     * needsFastPoll() is true. */
    void tick(uint32_t nowMs);
    /** Takes the oldest event not yet taken. */
    bool next(TapEvent &e);

    State state() const { return state_; }
    uint8_t count() const { return count_; }
    bool shadow() const { return shadow_; }
    bool pressed() const { return pressed_; }
    bool needsFastPoll() const { return pressed_ || state_ != TS_IDLE; }
    /** The sequence the last TAP_COUNTDOWN, TAP_CLOSED or TAP_PING was about. */
    const TapSequence &lastSequence() const { return last_; }
    const TapRules &rules() const { return rules_; }

  private:
    void push(TapEventType type, uint8_t count);
    void close(bool byGap);

    TapRules rules_;
    bool shadow_;
    State state_ = TS_IDLE;
    bool pressed_ = false;
    bool pressIgnored_ = false; // this press began in the countdown or the quiet time: it is never a tap
    bool pressCancelled_ = false;
    uint32_t pressStartMs_ = 0;
    uint32_t lastReleaseMs_ = 0;
    uint32_t countdownStartMs_ = 0;
    uint32_t quietUntilMs_ = 0;
    uint8_t count_ = 0;
    TapSequence seq_;
    TapSequence last_;

    static const uint8_t QUEUE = 16;
    TapEvent queue_[QUEUE];
    uint8_t head_ = 0, size_ = 0;
};

} // namespace spikecamp
