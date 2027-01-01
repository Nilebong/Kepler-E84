# Known Limitations & Future Work

An honest accounting of what is verified today versus what remains experimental or unmeasured.

## 1. Acoustic Classifier Evaluation
- Saved DEEPCRAFT™ Studio metrics (`93.93%` test accuracy, `94.12%` Studio-reported test F1, `98.42%` validation accuracy) are **pre-quantization** evaluations over heavily overlapping `10 ms`-stride windows (`results/audit.json`).
- `safe_ambient_test` generated `3,127` water false positives and `234` drone false positives before physics gating (`kepler_audio_gate.h`).
- Unseen multi-room false-alarm rate per listening hour and quantized `int8×8` confusion matrix across calibrated SPL distances have **not** been measured yet.
- An unconfirmed water-like bench trigger with no documented test stimulus is preserved in [`../assets/Demonstrations/unconfirmed.jpg`](../assets/Demonstrations/unconfirmed.jpg).

## 2. Session Storage Persistence (`KLG2`)
- `KLG2` currently stages all 4 sets inside **volatile external HyperRAM** (`S70KS1283`). Powering off or rebooting loses unsaved session history until dual-core RAM-resident (`.cy_ramfunc`) NOR flash commit routines are implemented so writes never stall XIP execution on either core.

## 3. Indoor Map & Wi-Fi Gradient Pointer
- Accelerometer residual bias grows as `½ b t²` (`0.02 m/s²` yields `1 m` error in `10 s`). Default stride length in fusion source is `0`. Treat the plotted path as a diagnostic trace, not navigation.
- The `4`-position Wi-Fi RSSI survey (`common_ui/kepler_radio.h`) is sensitive to walls, reflections, and body shielding. It has passed synthetic tests (`53.13°`) but needs multi-orientation real-world trials. The parked servo arm is ambiguous on its own (expired, weak, or centered).

## 4. Hardware Prototype & Power
- **No external resistors:** The bench prototype omits inline LED current-limiting resistors and `D882P` base resistors. A rev-2 carrier PCB should include sized resistors and a fused `5 V` servo boost stage.
- **Unvalidated battery pack:** The prototype `2× 18650 2,200 mAh` parallel pack + `TP4056` has no measured runtime, thermal test, or charge-under-load validation. Use USB power for bench reproduction.
- **Decorative parts:** The tall antenna and router optical diode module are visual props only.

## 5. Redistribution & Licensing Review
- `proj_cm55/espeak/` (GPL-3.0-or-later) is linked into `proj_cm55`, and generated DEEPCRAFT™ / Imagimob files (`model.*`, `Kepler_assitant/*`, `voice_assistant.*`) carry proprietary copyright headers. Complete a legal/EULA review before publishing any **compiled firmware binary download** (see [`../THIRD_PARTY_NOTICES.md`](../THIRD_PARTY_NOTICES.md)).

## 6. Deferred Concepts
- **Ghost Wake** (radar-gated microphone wake) was intentionally left on paper because shutting down listening between radar events would miss stationary acoustic anomalies.
