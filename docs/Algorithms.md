# Algorithms & Decision Logic

Every core decision algorithm is isolated in small C11 headers so it can be exercised on a desktop without hardware (`experiments/` and `tests/`).

## 1. Acoustic Physics Gate (`proj_cm55/kepler_audio_gate.h`)

![Acoustic Gate](../assets/Diagrams/02-audio.png)

Rather than firing on a single high CNN softmax score, `kepler_audio_tuned()` smooths class scores with an EMA filter and requires sustained multi-feature evidence across the `20`-band Mel-`SubAvg` stream. Under synthetic sustained `97%` water input (`experiments/checks.c`), the first alert triggers at **`+1,700 ms`**, while a `1 s` burst produces **zero** alerts.

## 2. Incident Memory & Two-Question Replay

![Ask Kepler Twice](../assets/Diagrams/14-ask-twice.png)

- **`kepler_brief.h`** stores a `64`-entry circular incident log (`first`, `when`, `hits`, `flags`, `peak`). Identical flags arriving within **`6 s`** merge into the active incident (updating `when`, `hits`, and max `peak`) instead of spamming new entries.
- **`kepler_reply.h`** commits a `kr_memory_t` checkpoint **only when the speech queue actually accepts the message** (`kr_commit()`). If the first reply is dropped before playback, the follow-up gives a full report; if it was queued and nothing new arrived, Kepler replies: *"An alert awaits review. No new incidents since you asked."*

Try it interactively in [`../experiments/Ask-Kepler.html`](../experiments/Ask-Kepler.html) or run `experiments/ask_twice.c` and `experiments/replay.c`.

## 3. 60 GHz Radar DSP & Zone Qualifier (`radar_dsp.h`, `kepler_radar_zone.h`)

![Radar Pipeline](../assets/Diagrams/03-radar.png)

- Bounded shift-add **Q15 `128×16` FFT** (`0 SDIV`), slow-time MTI clutter cancellation, lag-1 autocorrelation + fine 4-chirp Doppler magnitude, `OS-CFAR` (`60th` percentile), and `α-β` tracking.
- **Honest physics:** With a single active RX real-ADC stream, KEPLER reports range and speed **magnitude** — no fabricated angle-of-arrival.
- **Zone qualifier (`kepler_radar_zone.h`):** Separates close hand reflections near the TFT from an independent **`3.0–4.0 m`** target band. Tested across `10` near-only + `40` mixed frames in `experiments/checks.c` (single report at frame `13`).

## 4. Sensor Fusion & Calibration (`kepler_sensor_fusion.h`, `kepler_mag_cal.h`)

![Fusion](../assets/Diagrams/09-fusion.png)

- Level magnetometer calibration spans `24` angular sectors and rejects incomplete sweeps before updating hard/soft-iron offsets and scale.
- Dead-reckoning uses quaternion attitude, ZUPT damping, and `int64_t` squared distance math (fixing an earlier `int32_t` overflow). Residual accelerometer bias still causes quadratic drift (`½ b t²`), so the map is labeled experimental.

## 5. Four-Position Wi-Fi RSSI Gradient Survey (`common_ui/kepler_radio.h`)

![Radio Survey](../assets/Diagrams/08-survey.png)

Tracks a target AP by BSSID without joining. Samples medians of 3 scans at `(start, +2 m forward, +2 m right, start)`. Rejects stop spread `> 6 dB`, heading change `> 20°`, origin drift `> 3 dB`, or weak gradient (`x² + y² < 100`, where `x = 2·M_right − (M_0 + M_3)` and `y = 2·M_fwd − (M_0 + M_3)`). On synthetic medians `(-70, -64, -62, -70 dBm)`, computes **`atan2(8, 6) = 53.13°`**.

## 6. `KLG2` 60/40 Logger (`proj_cm33_ns/kepler_ext_log.h`)

![Logger Map](../assets/Diagrams/05-log.png)

Stages structured sensor and warning records in separate sets inside external HyperRAM (`S70KS1283`) reserving `60%` for telemetry and `40%` for warnings/events so high-rate sensor data never overwrites incident records. *(See [`Limitations.md`](Limitations.md): persistence across power cycles awaits RAM-resident NOR flash commit.)*
