# Voice Assistant & Offline Speech Synthesis

KEPLER-E84 combines **DEEPCRAFT™ Voice Assistant** (wake word + NLU on `CM55` + `Ethos-U55`) with **eSpeak NG** (offline dynamic English TTS on `CM55`) and **explicit echo gating** (`va_mute`).

![Voice Assistant Pipeline](../assets/Diagrams/04-voice.png)

## 1. `"Hey Kepler"` Cloud Graph

![DEEPCRAFT Voice Assistant Graph](../assets/Demonstrations/voice-web.png)

- **Platform:** `PSOC Edge E84: CM55 + Ethos-U55`
- **Wake word:** `"Hey Kepler"`
- **Intents:** **28** (full phrase list in [`../models/Voice-Assistant/command_list_Kepler_assitant.txt`](../models/Voice-Assistant/command_list_Kepler_assitant.txt))
- **Slot variables:** `target` (`radar`, `audio`, `IMU`, `wifi`, `environment`, `bluetooth`, `magnetometer`, `accelerometer`, `gyroscope`), `onoroff` (`on`, `off`), `percent_of_volume` (`0..100` by `10`).
- **Portal slider values → exported JSON:**
  - `WWD Sensitivity: 50%` → `ww_false_fraction = 0.0005`
  - `WWD Max Non-Speech Time: 1000 ms` → `sod_ww_noactivity_timeout_ms = 1000`
  - `NLU Sensitivity: 30%` → `cmd_reject_fraction = 0.97`
  - `NLU Max Non-Speech Time: 1500 ms`
  - `NLU Max Duration Factor: 100%`

## 2. Echo Suppression & Barge-In

![Speech Playback & Echo Gate](../assets/Diagrams/10-speech.png)

- **Why `va_mute` is essential:** Without muting the voice-stream feed during speaker playback, KEPLER's own `J8` replies could trigger a new wake cycle.
- **Explicit stream FSM (`proj_cm55/kepler_voice_stream.h`):** Distinguishes `VOICE_WAIT`, `VOICE_FRAME`, `VOICE_OVERRUN`, `VOICE_FLUSH`, and `VOICE_RESUME` across playback pause/resume transitions.
- **Cancellation (`cancel_seq`):** Leaving a sensor page or pressing Select during narration increments `cancel_seq`, immediately stopping synthesis and playback.

## 3. eSpeak NG Port (`proj_cm55/espeak/`)

- Embedded English phoneme/language tables (`phontab`, `phonindex`, `phondata`, `intonations`, `en_dict`, `lang_en`, `voice_m3`) via `espeak_data_arrays.S`.
- `2 MB` custom arena allocator inside external `S70KS1283` HyperRAM (`0x64100000..0x64300000`).
- `22.05 kHz → 16 kHz` resampling + DC high-pass filter before pushing into the `65,536`-slot `SOCMEM_RAM` PCM ring consumed by `task_tts_player` (`TLV320DAC3100` @ `0x18`, `TDM0_TX`).
- Licensed under **GPL-3.0-or-later** — see [`../THIRD_PARTY_NOTICES.md`](../THIRD_PARTY_NOTICES.md) and [`../licenses/`](../licenses/).
