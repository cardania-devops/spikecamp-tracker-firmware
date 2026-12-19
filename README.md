# SpikeCamp tracker firmware

**SpikeCamp tracker firmware, based on Meshtastic®.**

This is the firmware for the trackers SpikeCamp crews carry: Seeed SenseCAP T1000-E card trackers. It's the Meshtastic
2.7.15 release (`v2.7.15.567b8ea`) with a small set of changes for wildland fire crews. Everything else is upstream's
code, unchanged. It is not the official Meshtastic firmware, and the Meshtastic project doesn't make, support or endorse
it.

> Meshtastic® is a registered trademark of Meshtastic LLC. Meshtastic software components are released under various
> licenses, see GitHub for details. No warranty is provided - use at your own risk.

SpikeCamp ([spikecamp.app](https://spikecamp.app)) is a crew tracking and wildfire alert service. Its phones act as the
gateway between a crew's trackers and its servers.

## What's different

- **A 7-tap SOS on the tracker's button.** Tap the button 7 times, each tap within 2 s of the last. Every tap ticks a
  note higher, and from tap 5 each tick is a double note. Tap 7 starts a 3 s countdown with an alarm motif; holding the
  button for 1 s during the countdown cancels it. Then the tracker sends SpikeCamp's SOS packet with its GPS position,
  resends it until a receipt comes back, beeps when command has it and again when someone acknowledges it, and plays a
  locator beep every 30 s until then. The SOS is a manual alert: nothing sets it off automatically.
- **Shadow mode.** A second build counts, ticks and plays the countdown, then logs each 7-tap sequence and sends
  nothing. It's for wear tests before any build can send.
- **Button changes.** The triple press no longer turns GPS off. The double-press position ping still works, as a
  sequence of exactly 2 taps. The long hold to power off is unchanged.
- **Positions and telemetry at the interval you set.** On small meshes stock firmware sends a client's position and
  telemetry up to 1.7 times as often as configured (0.6 x the interval with 10 or fewer nodes). This build never sends
  more often than the set interval. Large meshes still slow down as stock.

The full list of changed files is in [SPIKECAMP-CHANGES.md](SPIKECAMP-CHANGES.md).

**It's a best-effort tool, not a 911 service.** An SOS reaches command only when a SpikeCamp phone on the mesh has a
link. SpikeCamp doesn't call 911. Keep your radio and follow your agency's emergency procedures.

## The SpikeCamp packet

The SOS is SpikeCamp's own mesh packet, version 1: one packet on Meshtastic's private-app port, 256, with a 9-byte
header (magic `0x53`, version and kind, flags, a 16-bit id, the event time) and optional position, accuracy, battery,
callsign and note fields. Kinds: 1-4 check-ins, 5 SOS, 6 SOS cancel, 7 receipt. The encoder is
`src/modules/SpikeCampSosLogic.cpp`; the native tests in `test/test_spikecamp_sos` hold it to the published worked
examples byte for byte.

A tracker SOS is broadcast on the primary channel with priority ALERT, `want_ack` and hop limit 3, with the note
"Tracker button". Like any Meshtastic packet it can be read only with the channel's key. Stock Meshtastic nodes with the
default rebroadcast setting relay it; the Meshtastic apps don't show it.

## Builds

| Environment | What it does |
|---|---|
| `tracker-t1000-e-spikecamp-shadow` | 7 taps tick and count down, then the sequence is logged. Nothing is sent. |
| `tracker-t1000-e-spikecamp` | 7 taps send the SOS. |

Both extend upstream's `tracker-t1000-e` environment (`variants/nrf52840/tracker-t1000-e-spikecamp/platformio.ini`).
GitHub Actions builds them on every push (`.github/workflows/spikecamp-tracker-firmware.yml`) and keeps `firmware.uf2`,
the OTA zip and their SHA-256 sums as artifacts. To build locally, install PlatformIO and run:

```
bin/build-nrf52.sh tracker-t1000-e-spikecamp
```

The version string is `2.7.15.567b8ea-sc1` (`version.properties`).

## Licence

GPL-3.0, like Meshtastic: see [LICENSE](LICENSE). Upstream's copyright and licence notices are kept. Each file we changed
carries a dated notice, and new files say they were added by SpikeCamp. Upstream's README is kept as
[README-upstream.md](README-upstream.md).

We don't send these changes upstream: the Meshtastic project has declined SOS features in its own firmware, and this fork
carries that responsibility itself.
