// SpikeCamp tracker firmware, based on Meshtastic(R).
// New file, added 2026-12-19 by SpikeCamp. GPL-3.0-only, like the rest of this program.
//
// The SpikeCamp SOS on the tracker's one button (built only with -DSPIKECAMP_SOS=1):
//
//  - 7 taps, each within 2 s of the last, with a rising tick on every tap (a double tick from tap 5).
//  - Tap 7 starts a 3 s countdown with an alarm motif. Holding the button 1 s cancels it (a falling tone).
//  - Then it sends SpikeCamp's kind-5 SOS packet: port 256, broadcast on channel 0, priority ALERT, want_ack, hop limit 3,
//    with the position, its accuracy and the note "Tracker button", and hands a copy to the linked phone.
//  - It resends 1, 3 and 10 minutes apart until a receipt comes back (kind 7, to this radio, with the SOS's id).
//    Two short beeps: command has it. A long tone and a steady light: acknowledged.
//  - It turns GPS on if it was off, and beeps every 30 s until the SOS is acknowledged, so searchers can find the tracker.
//  - 7 taps again later send the same SOS (same id and time). Nothing on the tracker cancels a sent SOS: that is done from
//    the phone or the board.
//  - It replaces the stock no-screen double press (a position ping) with the same ping when a sequence of exactly 2 taps
//    ends, and the stock triple press (GPS off) with nothing.
//
// With -DSPIKECAMP_SOS_SHADOW=1 it counts, ticks and plays the countdown, then logs each 7-tap sequence (its time and the
// gaps between taps) and sends nothing. Every build keeps a short record of sequences of 3 taps or more in flash and prints
// it to the device log at boot and every minute on USB power, so a wear test can be read over USB afterwards.
#pragma once

#include "configuration.h"

#if SPIKECAMP_SOS

#include "SinglePortModule.h"
#include "SpikeCampSosLogic.h"
#include "concurrency/OSThread.h"

class SpikeCampSosModule : public SinglePortModule, private concurrency::OSThread
{
  public:
    SpikeCampSosModule();

    /** From the button interrupt: look at the button now. */
    void wakeFromIsr() { setIntervalFromNow(0); }

  protected:
    ProcessMessage handleReceived(const meshtastic_MeshPacket &mp) override;
    int32_t runOnce() override;

  private:
    // ---- taps ----
    spikecamp::TapCounter taps;
    bool lastPressed = false;
    void onTapEvent(const spikecamp::TapEvent &e, uint32_t now);

    // ---- the SOS ----
    bool active = false;   // an SOS was raised and isn't known to be over
    bool heard = false;    // a receipt said command has it: resends stop
    bool acked = false;    // a receipt said it was acknowledged: the locator beep stops
    uint16_t sosId = 0;
    uint32_t sosT = 0;
    uint8_t sends = 0; // copies sent by schedule (manual resends don't count)
    uint32_t lastSendMs = 0;
    uint32_t nextLocatorMs = 0;
    bool sentWithoutPos = false;
    void raiseSos(uint32_t now);
    void sendSos(uint32_t now, const char *why, bool scheduled);
    bool readFix(int32_t &latI, int32_t &lonI, float &accM);
    void gpsOn();

    // ---- sounds and the light ----
    struct Note {
        uint16_t hz;    // 0 = rest
        uint16_t ms;    // how long it sounds (or rests)
        uint16_t gapMs; // silence after it
    };
    static const uint8_t MAX_NOTES = 16;
    Note notes[MAX_NOTES];
    uint8_t noteCount = 0, notePos = 0;
    uint32_t nextNoteMs = 0;
    void play(const Note *seq, uint8_t n);
    void stepSound(uint32_t now);

    enum LedMode : uint8_t { LED_NONE, LED_BLINK_FAST, LED_STEADY };
    LedMode ledMode = LED_NONE;
    uint32_t ledUntilMs = 0;
    bool ledOn = false;
    void led(LedMode mode, uint32_t now, uint32_t forMs);
    void stepLed(uint32_t now);

    // ---- the record in flash ----
    bool dumped = false;
    uint32_t lastDumpMs = 0;
    void record(uint8_t result, const spikecamp::TapSequence &s);
    void dumpRecords(bool atBoot);
};

extern SpikeCampSosModule *spikeCampSosModule;

#endif
