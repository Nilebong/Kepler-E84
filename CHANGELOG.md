# Changelog

All notable changes to the **KEPLER-E84** repository and documentation package.

## [2027-01-01] — Structured Documentation, Experiments & Licensing Audit

- Reorganized repository into the clean `KEPLER-E84` layout with dedicated `docs/`, `hardware/`, `models/`, `assets/`, `experiments/`, `results/`, `licenses/`, and `tests/` directories.
- Synced latest firmware sources (`proj_cm33_s/`, `proj_cm33_ns/`, `proj_cm55/`, `common_ui/`, `bsps/`, `configs/`, `COMPONENT_BSXLITE/`, `tests/`) including:
  - `kepler_reply.h` & `kepler_brief.h` (session incident memory, 6-second merge window, follow-up diffing, queue-commit checkpointing).
  - `kepler_audio_gate.h` (multi-feature physics gate over Mel-`SubAvg` + acoustic EMA smoothing).
  - `kepler_voice_stream.h` (explicit voice stream state machine with pause/flush/overrun handling).
  - `kepler_radar_zone.h` (independent `3.0–4.0 m` zone qualifier separating close hand reflections from zone returns).
  - `kepler_radio.h` (4-position Wi-Fi RSSI gradient survey with drift/spread/heading rejection).
  - `kepler_tuning.h` (`SET → TUNE` live session threshold panels).
  - `board_io.c` (50 kHz HW PWM flasks, manual flashlight isolation on `P17_4`, `P17_7` slew-limited servo, `P9_0..P9_3` `J5` button layout, per-source alert strobing).
- Added standalone interactive HTML replay (`experiments/Ask-Kepler.html`) and desktop C11 test programs (`replay.c`, `checks.c`, `ask_twice.c`).
- Added saved metrics and logs in `results/` (`cpu-samples.csv`, `memory-dec30.csv`, `audit.json`, `uart-excerpts.txt`).
- Added `licenses/` (`GPL-3.0.txt`, `Unicode-notice.txt`, `speech-files.csv`) and expanded `THIRD_PARTY_NOTICES.md` with a component-by-component licensing matrix (preserved Infineon EULA in `LICENSE`; no blanket MIT license).
- Removed stale build artifacts (`proj_cm33_s/nsc_veneer.o`, IDE metadata) and excluded `agent_sync.txt`, `.mp4` videos, `.zip` archives, raw WAV recordings, and private radio captures.
- Fixed clean README documentation with full performance table (explicitly labeled as saved pre-quantization classifier evaluation and 25 paired CPU samples).

## [2026-12-25] — Initial Public Push

- Initial upload of the ModusToolbox™ dual-core `PSOC_Edge_Sensor_Hub_IMU` firmware snapshot (CM33_S, CM33_NS, CM55 + Ethos-U55) with `ILI9341` HUD, `BGT60TR13C` 60 GHz radar, `BMI270`/`BMM350`/`SHT40`/`DPS368`, Wi-Fi/BLE scanners, `eSpeak NG` TTS port, `"Hey Kepler"` Voice Assistant export, and `conv2d-medium-balanced-0` acoustic classifier.
