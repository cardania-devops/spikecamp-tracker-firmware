// SpikeCamp tracker firmware, based on Meshtastic(R).
// New file, added 2026-12-19 by SpikeCamp. GPL-3.0-only, like the rest of this program.
// See SpikeCampSosModule.h.
#include "SpikeCampSosModule.h"

#if SPIKECAMP_SOS

#include "FSCommon.h"
#include "Led.h"
#include "MeshService.h"
#include "NodeDB.h"
#include "PowerStatus.h"
#include "RTC.h"
#include "SPILock.h"
#include "concurrency/LockGuard.h"
#include "input/ButtonThread.h"
#include "main.h"
#if !MESHTASTIC_EXCLUDE_GPS
#include "GPS.h"
#endif
#include <stdio.h>
#include <string.h>
#if !defined(ARCH_ESP32) && !defined(ARCH_RP2040) && !defined(ARCH_PORTDUINO)
#include "Tone.h"
#endif

#ifndef SPIKECAMP_SOS_SHADOW
#define SPIKECAMP_SOS_SHADOW 0
#endif

using namespace spikecamp;

extern ButtonThread *UserButtonThread;
extern meshtastic::PowerStatus *powerStatus;

SpikeCampSosModule *spikeCampSosModule;

namespace
{
// With no receipt yet, the SOS goes out again this long after each send, then stops: the phone's own schedule
// (app/src/native/mesh.ts SOS_RESEND_MS, docs/mesh-packet.md kind 5).
const uint32_t RESEND_MS[] = {60UL * 1000, 3UL * 60 * 1000, 10UL * 60 * 1000};
const uint8_t RESENDS = sizeof(RESEND_MS) / sizeof(RESEND_MS[0]);
const uint32_t LOCATOR_MS = 30UL * 1000;
const uint8_t SOS_HOP_LIMIT = 3;

// Results kept in the record.
enum : uint8_t { R_PARTIAL = 1, R_SENT = 2, R_SHADOW = 3, R_CANCELLED = 4 };
const char *resultName(uint8_t r)
{
    switch (r) {
    case R_PARTIAL:
        return "stopped-early";
    case R_SENT:
        return "sent";
    case R_SHADOW:
        return "would-send";
    case R_CANCELLED:
        return "cancelled";
    default:
        return "?";
    }
}

// ---- the record in flash: counters, and the last RECORDS sequences of 3 taps or more ----
const char *const RECORD_PATH = "/spikecamp_sos.bin";
const uint32_t RECORD_MAGIC = 0x31534353; // "SCS1"
const uint8_t RECORDS = 24;

struct __attribute__((packed)) Record {
    uint32_t t;       // Unix seconds, or 0 when the tracker didn't know the time
    uint32_t uptimeS; // seconds since boot
    uint16_t boot;    // which boot (the counter below)
    uint8_t result;
    uint8_t taps;
    uint16_t pressMs[7];
    uint16_t gapMs[6];
};

struct __attribute__((packed)) RecordFile {
    uint32_t magic;
    uint16_t boots;
    uint8_t head; // next slot to write
    uint8_t used;
    uint32_t stoppedAt[7]; // stoppedAt[n]: sequences that stopped after n taps (n = 3..6 used)
    uint32_t sent, shadow, cancelled;
    Record recs[RECORDS];
};

RecordFile file;
bool fileLoaded = false;
uint32_t bootIndex = 0;

void loadFile()
{
    if (fileLoaded)
        return;
    fileLoaded = true;
    memset(&file, 0, sizeof(file));
#ifdef FSCom
    concurrency::LockGuard g(spiLock);
    auto f = FSCom.open(RECORD_PATH, FILE_O_READ);
    if (f) {
        // Straight into the static copy: a second 1 KB buffer on the main loop's stack isn't worth the risk.
        if (f.read((uint8_t *)&file, sizeof(file)) != (int)sizeof(file) || file.magic != RECORD_MAGIC)
            memset(&file, 0, sizeof(file));
        f.close();
    }
#endif
    file.magic = RECORD_MAGIC;
    if (file.head >= RECORDS)
        file.head = 0;
    if (file.used > RECORDS)
        file.used = RECORDS;
    file.boots++;
    bootIndex = file.boots;
}

void saveFile()
{
#ifdef FSCom
    concurrency::LockGuard g(spiLock);
    FSCom.remove(RECORD_PATH);
    auto f = FSCom.open(RECORD_PATH, FILE_O_WRITE);
    if (f) {
        f.write((const uint8_t *)&file, sizeof(file));
        f.close();
    } else {
        LOG_WARN("SCSOS could not write %s", RECORD_PATH);
    }
#endif
}

uint32_t knownTime()
{
    // A time from the phone, the network or GPS. Without one the tracker counts from zero at boot, which isn't a date.
    return getValidTime(RTCQualityFromNet);
}

// "120,95,110" from n values. `out` needs 6 x 7 bytes.
void joinMs(const uint16_t *v, uint8_t n, char *out, size_t cap)
{
    size_t k = 0;
    out[0] = 0;
    for (uint8_t i = 0; i < n && k + 7 < cap; i++)
        k += snprintf(out + k, cap - k, i ? ",%u" : "%u", (unsigned)v[i]);
}

void logRecord(const char *prefix, const Record &r)
{
    char press[48], gaps[48], when[25] = "unset";
    uint16_t pressMs[7], gapMs[6]; // aligned copies: the record is packed
    memcpy(pressMs, r.pressMs, sizeof(pressMs));
    memcpy(gapMs, r.gapMs, sizeof(gapMs));
    joinMs(pressMs, r.taps > 7 ? 7 : r.taps, press, sizeof(press));
    joinMs(gapMs, r.taps > 1 ? (r.taps - 1 > 6 ? 6 : r.taps - 1) : 0, gaps, sizeof(gaps));
    if (r.t) {
        isoSeed(r.t, when);
        when[19] = 'Z'; // "YYYY-MM-DDTHH:MM:SSZ"
        when[20] = 0;
    }
    LOG_INFO("SCSOS %s result=%s taps=%u time=%s boot=%u uptime_s=%lu press_ms=%s gap_ms=%s", prefix, resultName(r.result),
             (unsigned)r.taps, when, (unsigned)r.boot, (unsigned long)r.uptimeS, press, gaps);
}

// Notes (Hz, ms, ms of silence after).
const uint16_t TICK_HZ[7] = {1047, 1175, 1319, 1397, 1568, 1760, 1976};

} // namespace

SpikeCampSosModule::SpikeCampSosModule()
    : SinglePortModule("SpikeCampSos", meshtastic_PortNum_PRIVATE_APP), concurrency::OSThread("SpikeCampSos"),
      taps(SPIKECAMP_SOS_SHADOW != 0)
{
    // Every packet on port 256 is also for the phone and the other modules: handleReceived never stops it.
    LOG_INFO("SCSOS SpikeCamp SOS on: 7 taps%s", SPIKECAMP_SOS_SHADOW ? ", SHADOW MODE (counts and logs, never sends)" : "");
}

// ---------------------------------------------------------------------------------------------------------------------
// Taps
// ---------------------------------------------------------------------------------------------------------------------

void SpikeCampSosModule::onTapEvent(const TapEvent &e, uint32_t now)
{
    switch (e.type) {
    case TAP_TICK: {
        uint16_t hz = TICK_HZ[(e.count >= 1 && e.count <= 7 ? e.count : 1) - 1];
        if (e.count >= taps.rules().doubleTickFrom) {
            const Note n[] = {{hz, 40, 40}, {hz, 40, 0}};
            play(n, 2);
        } else {
            const Note n[] = {{hz, 40, 0}};
            play(n, 1);
        }
        led(LED_STEADY, now, 60);
        LOG_DEBUG("SCSOS tap %u", (unsigned)e.count);
        break;
    }
    case TAP_COUNTDOWN: {
        // A fast three-note alarm, once a second through the 3 s countdown, and the light blinking fast.
        const Note n[] = {{1976, 60, 20}, {1568, 60, 20}, {1976, 60, 0}, {0, 780, 0}, {1976, 60, 20}, {1568, 60, 20},
                          {1976, 60, 0},  {0, 780, 0},  {1976, 60, 20}, {1568, 60, 20}, {1976, 60, 0}};
        play(n, sizeof(n) / sizeof(n[0]));
        led(LED_BLINK_FAST, now, taps.rules().countdownMs);
        LOG_INFO("SCSOS 7 taps: countdown %u ms; hold %u ms to cancel", (unsigned)taps.rules().countdownMs,
                 (unsigned)taps.rules().cancelHoldMs);
        break;
    }
    case TAP_CANCELLED: {
        const Note n[] = {{1319, 120, 20}, {988, 120, 20}, {659, 220, 0}};
        play(n, 3);
        led(LED_NONE, now, 0);
        record(R_CANCELLED, taps.lastSequence());
        break;
    }
    case TAP_SEND: {
        if (active) {
            // 7 taps again: the same SOS, same id and time. It never cancels one.
            sendSos(now, "7 taps again", false);
        } else {
            raiseSos(now);
        }
        const Note n[] = {{1568, 1000, 0}};
        play(n, 1);
        led(LED_BLINK_FAST, now, 10000);
        record(R_SENT, taps.lastSequence());
        break;
    }
    case TAP_SHADOW: {
        // Shadow mode: say "logged" with two low notes, and send nothing.
        const Note n[] = {{523, 150, 80}, {392, 250, 0}};
        play(n, 2);
        led(LED_NONE, now, 0);
        record(R_SHADOW, taps.lastSequence());
        break;
    }
    case TAP_PING: {
        // The stock double-press action, now on a sequence of exactly 2 taps.
        service->refreshLocalMeshNode();
        bool pos = service->trySendPosition(NODENUM_BROADCAST, true);
        const Note n[] = {{1319, 60, 30}, {1760, 60, 0}};
        play(n, 2);
        LOG_INFO("SCSOS 2 taps: %s ping sent", pos ? "position" : "node info");
        break;
    }
    case TAP_CLOSED:
        if (e.count >= 3)
            record(R_PARTIAL, taps.lastSequence());
        break;
    }
}

// ---------------------------------------------------------------------------------------------------------------------
// The SOS
// ---------------------------------------------------------------------------------------------------------------------

bool SpikeCampSosModule::readFix(int32_t &latI, int32_t &lonI, float &accM)
{
    if (localPosition.latitude_i != 0 || localPosition.longitude_i != 0) {
        latI = localPosition.latitude_i;
        lonI = localPosition.longitude_i;
        accM = accFromDop(localPosition.HDOP, localPosition.PDOP);
        return true;
    }
    meshtastic_NodeInfoLite *node = nodeDB->getMeshNode(nodeDB->getNodeNum());
    if (node && nodeDB->hasValidPosition(node)) {
        latI = node->position.latitude_i;
        lonI = node->position.longitude_i;
        accM = 0;
        return true;
    }
    return false;
}

void SpikeCampSosModule::gpsOn()
{
#if !MESHTASTIC_EXCLUDE_GPS
    if (gps && config.position.gps_mode == meshtastic_Config_PositionConfig_GpsMode_DISABLED) {
        LOG_INFO("SCSOS GPS was off: turning it on for the SOS");
        gps->toggleGpsMode();
    }
#endif
}

void SpikeCampSosModule::raiseSos(uint32_t now)
{
    uint32_t t = knownTime();
    if (!t) {
        // No time from the phone, the network or GPS yet. Send now anyway, with the tracker's own clock; an SOS never
        // waits. Every copy keeps this time and id.
        t = getTime();
        LOG_WARN("SCSOS no valid time yet: the SOS carries the tracker's own clock");
    }
    active = true;
    heard = acked = false;
    sosT = t;
    sosId = sosEventId(t);
    sends = 0;
    nextLocatorMs = now + LOCATOR_MS;
    sendSos(now, "7 taps", true);
    gpsOn();
}

void SpikeCampSosModule::sendSos(uint32_t now, const char *why, bool scheduled)
{
    meshtastic_MeshPacket *p = allocDataPacket();
    if (!p) {
        LOG_ERROR("SCSOS no packet free for the SOS");
        return;
    }
    AppPacket a;
    a.kind = KIND_SOS;
    a.id = sosId;
    a.t = sosT;
    a.note = TRACKER_SOS_NOTE;
    a.hasPos = readFix(a.latI, a.lonI, a.accM);
    size_t n = encodeApp(a, p->decoded.payload.bytes, sizeof(p->decoded.payload.bytes));
    if (!n) {
        packetPool.release(p);
        return;
    }
    p->decoded.payload.size = n;
    p->to = NODENUM_BROADCAST;
    p->channel = 0;
    p->want_ack = true;
    p->priority = meshtastic_MeshPacket_Priority_ALERT;
    p->hop_limit = SOS_HOP_LIMIT;
    // A copy to the linked phone: with signal, it uploads the SOS at once.
    service->sendToMesh(p, RX_SRC_LOCAL, true);
    sentWithoutPos = !a.hasPos;
    if (scheduled) {
        sends++;
        lastSendMs = now;
    }
    LOG_INFO("SCSOS SOS sent (%s): id=0x%04x copy=%u position=%s accuracy=%s", why, (unsigned)sosId, (unsigned)sends,
             a.hasPos ? "yes" : "none yet", a.accM > 0 ? "yes" : "none");
}

ProcessMessage SpikeCampSosModule::handleReceived(const meshtastic_MeshPacket &mp)
{
    if (!active || mp.which_payload_variant != meshtastic_MeshPacket_decoded_tag)
        return ProcessMessage::CONTINUE;
    AppHeader h;
    if (!decodeAppHeader(mp.decoded.payload.bytes, mp.decoded.payload.size, h))
        return ProcessMessage::CONTINUE;
    uint32_t now = millis();

    if (h.kind == KIND_RECEIPT && h.id == sosId && isToUs(&mp)) {
        if ((h.flags & FLAG_ACKED) && !acked) {
            acked = heard = true;
            const Note n[] = {{1319, 900, 0}};
            play(n, 1);
            led(LED_STEADY, now, 3000);
            LOG_INFO("SCSOS receipt: command acknowledged the SOS");
        } else if (!heard) {
            heard = true;
            const Note n[] = {{1760, 80, 80}, {1760, 80, 0}};
            play(n, 2);
            LOG_INFO("SCSOS receipt: command has the SOS");
        }
    } else if (h.kind == KIND_SOS_CANCEL && isFromUs(&mp) && (h.id == sosId || (h.id == 0 && h.t >= sosT))) {
        // The person's own phone cancelled it over the mesh. A phone that didn't raise the SOS has no id for it and sends
        // id 0 (docs/mesh-packet.md).
        active = false;
        const Note n[] = {{1319, 120, 20}, {988, 120, 20}, {659, 220, 0}};
        play(n, 3);
        LOG_INFO("SCSOS the phone cancelled the SOS");
    }
    // Never consume it: the phone and the other modules see every port-256 packet as before.
    return ProcessMessage::CONTINUE;
}

// ---------------------------------------------------------------------------------------------------------------------
// Sounds and the light. Non-blocking, so the button is still read during the countdown.
// ---------------------------------------------------------------------------------------------------------------------

void SpikeCampSosModule::play(const Note *seq, uint8_t n)
{
    if (n > MAX_NOTES)
        n = MAX_NOTES;
    memcpy(notes, seq, n * sizeof(Note));
    noteCount = n;
    notePos = 0;
    nextNoteMs = millis();
    stepSound(nextNoteMs);
}

void SpikeCampSosModule::stepSound(uint32_t now)
{
    if (notePos >= noteCount || (int32_t)(now - nextNoteMs) < 0)
        return;
    const Note &n = notes[notePos++];
#ifdef PIN_BUZZER
    // SOS sounds play whatever the buzzer mode says: they are safety signals for the wearer.
    uint8_t pin = config.device.buzzer_gpio ? config.device.buzzer_gpio : PIN_BUZZER;
    if (n.hz)
        tone(pin, n.hz, n.ms);
#endif
    nextNoteMs = now + n.ms + n.gapMs;
}

void SpikeCampSosModule::led(LedMode mode, uint32_t now, uint32_t forMs)
{
    ledMode = mode;
    ledUntilMs = now + forMs;
    stepLed(now);
}

void SpikeCampSosModule::stepLed(uint32_t now)
{
    bool on = false;
    if (ledMode != LED_NONE && (int32_t)(now - ledUntilMs) >= 0)
        ledMode = LED_NONE;
    if (ledMode == LED_STEADY)
        on = true;
    else if (ledMode == LED_BLINK_FAST)
        on = (now / 100) % 2 == 0;
    if (on != ledOn || ledMode == LED_NONE) {
        if (ledOn || on) // leave the light to the stock heartbeat when we have nothing to show
            ledForceOn.set(on);
        ledOn = on;
    }
}

// ---------------------------------------------------------------------------------------------------------------------
// The record
// ---------------------------------------------------------------------------------------------------------------------

void SpikeCampSosModule::record(uint8_t result, const TapSequence &s)
{
    loadFile();
    Record r;
    memset(&r, 0, sizeof(r));
    r.t = knownTime();
    r.uptimeS = millis() / 1000;
    r.boot = (uint16_t)bootIndex;
    r.result = result;
    r.taps = s.taps;
    memcpy(r.pressMs, s.pressMs, sizeof(r.pressMs));
    memcpy(r.gapMs, s.gapMs, sizeof(r.gapMs));
    switch (result) {
    case R_PARTIAL:
        if (s.taps < 7)
            file.stoppedAt[s.taps]++;
        break;
    case R_SENT:
        file.sent++;
        break;
    case R_SHADOW:
        file.shadow++;
        break;
    case R_CANCELLED:
        file.cancelled++;
        break;
    }
    file.recs[file.head] = r;
    file.head = (file.head + 1) % RECORDS;
    if (file.used < RECORDS)
        file.used++;
    saveFile();
    logRecord("sequence", r);
}

void SpikeCampSosModule::dumpRecords(bool atBoot)
{
    loadFile();
    if (atBoot)
        saveFile(); // keeps the boot count
    LOG_INFO("SCSOS record: boot=%u build=%s 7-tap: sent=%lu would-send=%lu cancelled=%lu; stopped after 3/4/5/6 taps: "
             "%lu/%lu/%lu/%lu; last %u kept:",
             (unsigned)bootIndex, SPIKECAMP_SOS_SHADOW ? "shadow" : "live", (unsigned long)file.sent,
             (unsigned long)file.shadow, (unsigned long)file.cancelled, (unsigned long)file.stoppedAt[3],
             (unsigned long)file.stoppedAt[4], (unsigned long)file.stoppedAt[5], (unsigned long)file.stoppedAt[6],
             (unsigned)file.used);
    // Oldest first.
    for (uint8_t i = 0; i < file.used; i++) {
        uint8_t slot = (file.head + RECORDS - file.used + i) % RECORDS;
        char prefix[16];
        snprintf(prefix, sizeof(prefix), "kept#%u", (unsigned)(i + 1));
        logRecord(prefix, file.recs[slot]);
    }
}

// ---------------------------------------------------------------------------------------------------------------------

int32_t SpikeCampSosModule::runOnce()
{
    uint32_t now = millis();
    if (!dumped) {
        dumped = true;
        lastDumpMs = now;
        dumpRecords(true);
    } else if (powerStatus && powerStatus->getHasUSB() && now - lastDumpMs >= 60000) {
        // On USB, print the record again every minute, so a wear test can be read with any serial terminal and no reboot.
        lastDumpMs = now;
        dumpRecords(false);
    }

    bool pressed = UserButtonThread && UserButtonThread->isHeld();
    if (pressed != lastPressed) {
        lastPressed = pressed;
        taps.onButton(pressed, now);
    }
    taps.tick(now);
    TapEvent e;
    while (taps.next(e))
        onTapEvent(e, now);

    if (active && !heard) {
        if (sends >= 1 && sends <= RESENDS && now - lastSendMs >= RESEND_MS[sends - 1]) {
            sendSos(now, "no receipt yet", true);
        } else if (sentWithoutPos) {
            int32_t la, lo;
            float acc;
            if (readFix(la, lo, acc))
                sendSos(now, "first fix", false); // the first copy had no position
        }
    }
    if (active && !acked && (int32_t)(now - nextLocatorMs) >= 0) {
        // The locator beep, until the SOS is acknowledged, so searchers can find the tracker.
        const Note n[] = {{2093, 70, 60}, {2093, 70, 0}};
        play(n, 2);
        led(LED_STEADY, now, 150);
        nextLocatorMs = now + LOCATOR_MS;
    }

    stepSound(now);
    stepLed(now);

    if (taps.needsFastPoll() || notePos < noteCount || ledMode != LED_NONE)
        return 20;
    return active ? 500 : 1000; // the button interrupt wakes it sooner
}

#endif
