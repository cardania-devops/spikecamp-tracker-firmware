# Changes from Meshtastic 2.7.15

SpikeCamp tracker firmware, based on Meshtastic®. Base: upstream tag `v2.7.15.567b8ea`. Each change is behind a build flag
that only the SpikeCamp environments set, so upstream's own environments build as before.

GPL-3.0 section 5(a) notice: these files were modified or added by SpikeCamp on the dates shown.

| File | Date | Change |
|---|---|---|
| `src/modules/SpikeCampSosLogic.h`, `.cpp` | 2026-12-19 | New. SpikeCamp's mesh packet v1 encoder and header decoder, the event id rule, and the 7-tap rules. No hardware calls, so it's unit-tested on native. |
| `src/modules/SpikeCampSosModule.h`, `.cpp` | 2026-12-19 | New (`SPIKECAMP_SOS`). The SOS on the button: ticks, countdown, hold to cancel, the packet with a copy to the phone, resends, receipts, GPS on, locator beep, shadow mode (`SPIKECAMP_SOS_SHADOW`), and a record of tap sequences in flash printed to the device log at boot. |
| `src/main.cpp` | 2026-12-19 | `SPIKECAMP_SOS`: the button interrupt also wakes the SOS module; in the no-screen button setup, no stock beep per press, no triple-press GPS toggle, and the double-press ping moves into the module. |
| `src/modules/Modules.cpp` | 2026-12-19 | `SPIKECAMP_SOS`: creates `SpikeCampSosModule`. |
| `src/mesh/Default.h` | 2026-12-19 | `SPIKECAMP_EXACT_INTERVAL`: no speed-up below 40 online nodes (stock: 0.6x up to 10 nodes, 0.7x up to 20, 0.8x up to 30). Above 40 it slows down as stock. |
| `src/modules/PositionModule.cpp` | 2026-12-19 | `SPIKECAMP_EXACT_INTERVAL`: wakes on time for the next position instead of on the next 5 s tick. |
| `variants/nrf52840/tracker-t1000-e-spikecamp/platformio.ini` | 2026-12-19 | New. The two SpikeCamp environments. |
| `test/test_spikecamp_sos/test_main.cpp` | 2026-12-19 | New. Native tests: the packet against the worked examples, and the tap rules. |
| `version.properties`, `bin/readprops.py` | 2026-12-19 | A fixed version suffix: `2.7.15.567b8ea-sc1`. |
| `.github/workflows/` | 2026-12-19 | Upstream's workflows removed from this branch; one SpikeCamp workflow builds both environments and runs the native tests. |
| `README.md`, `README-upstream.md`, `SPIKECAMP-CHANGES.md` | 2026-12-19 | Our README; upstream's README kept under a new name; this file. |
