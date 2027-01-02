![KEPLER-E84 — Offline Edge AI Field Recorder in Edge City](assets/Cover/kepler-banner.jpg)

# KEPLER E84 — It remembers what you missed.

[![Main demonstration video poster — click to watch on YouTube](assets/Demonstrations/01-demo.jpg)](https://www.youtube.com/watch?v=aUX7d3fPZBg)

> **Watch the Main Demo:** Click the poster above to watch [KEPLER-E84 Main Demo on YouTube](https://www.youtube.com/watch?v=aUX7d3fPZBg), or read the full story on [Hackster.io](https://www.hackster.io/dipeshkumarpatel/kepler-d88ecb). No full `.mp4` video files are stored in this repository.

---

## Project Overview & PSOC Edge City Story

In **Pump Station 07** — our field scenario for **PSOC Edge City** (*Infineon Boss Battle in the AI Arena*) — brief acoustic or motion events happen while a technician's hands are busy inside a hatch. By the time you look up, the sound has stopped.

**KEPLER-E84** is a fully offline, handheld field recorder and voice-driven cyberdeck built around the **Infineon `KIT_PSE84_AI`** (`PSE846GPS2DBZC4A`: Cortex-M33 @ 200 MHz, Cortex-M55 @ 400 MHz, and Ethos-U55 NPU @ 400 MHz). Inspired by the Infineon Team's *Survival Sensor Box*, it uses peripheral flask lighting so anomalies catch your eye immediately — **and** keeps a structured session log so you can ask *"Hey Kepler, what happened?"* minutes later and hear an exact synthesized spoken account of what occurred, when it started, how many detections merged into the same incident, and whether anything new happened since you last asked.

- **Try the incident logic with no hardware:** Open [`experiments/Ask-Kepler.html`](experiments/Ask-Kepler.html) in any browser to test how moving a second water-like detection from `6 s` to `7 s` — or dropping the first queued reply — changes Kepler's follow-up spoken answer using real outputs from `kepler_reply.h`.

---

## Key Capabilities

- **Dual-listener shared microphone path:** `16 kHz` PDM capture (`IM73D122V01`) on Cortex-M33 feeds both the **DEEPCRAFT™ Voice Assistant** (`"Hey Kepler"`, **28 intents**, 3 slot variables) and the **Ethos-U55 acoustic CNN** (`drone`, `safe_ambient`, `water`, `unlabeled`) simultaneously with `ovf = 0`.
- **Sustained physics gating:** Multi-feature acoustic EMA gate (`proj_cm55/kepler_audio_gate.h`) separates sustained water/drone sounds from short spikes and speech transients before raising alerts.
- **Session incident memory & stateful replies:** `kepler_brief.h` merges repeated flags within a `6 s` window while preserving peak confidence and hit count; `kepler_reply.h` tracks the last **accepted** speech queue commit so follow-up questions accurately report *"No new incidents since you asked."* or count new detections.
- **Offline dynamic speech synthesis:** On-device **eSpeak NG** (`proj_cm55/espeak`, GPL-3.0-or-later) on Cortex-M55 generates live sentences combining temperatures, incident ages, and detection counts through the `TLV320DAC3100` Class-D amp (`J8`), gated by `va_mute` echo suppression.
- **60 GHz radar with zone qualification:** `BGT60TR13C` on `SCB3` SPI runs bounded Q15 `128×16` FFT, slow-time MTI, lag-1 Doppler, `OS-CFAR`, and `kepler_radar_zone.h` (`3.0–4.0 m` default band) to ignore close hand reflections near the TFT.
- **Multi-sensor suite & 320 × 240 cyberdeck HUD:** `BMI270` IMU, `BMM350` magnetometer (`I3C`), `SHT40` temp/humidity, `DPS368` barometer, `CYW55513` Wi-Fi 6 + BLE 5.4 scanners, dirty-rect SPI DMA on `ILI9341` + `XPT2046` touch, 3 themes (`Matrix`, `Violet`, `Amber`), and `SET → TUNE` live session tuning.
- **Physical actuation & peripheral lighting:** 3 translucent flask light pipes (`G:V`, `B:B`, `G:W` + matching backlights) driven by `50 kHz` hardware PWM, isolated manual tactical flashlight (`P17_4`), slew-limited `180°` micro servo (`P17_7`), and `J5` gloved-hand switches (`P9_0..P9_3`).

---

## System Architecture Diagram

![KEPLER-E84 System Architecture](assets/Diagrams/01-system.png)

*Three-processor dataflow across **Cortex-M33** (`proj_cm33_s` + `proj_cm33_ns` FreeRTOS), cache-line-aligned shared memory (`SOCMEM_RAM` @ `0x262FC000`), and **Cortex-M55 + Ethos-U55** (`proj_cm55`). See [`docs/Architecture.md`](docs/Architecture.md) and [`assets/Diagrams/`](assets/Diagrams/) for all 14 engineering figures.*

---

## Dashboard Screenshot Gallery

![KEPLER-E84 12-Screen TFT Dashboard Gallery](assets/Dashboard/09_kepler_ui_gallery.png)

*Real `320×240` RGB565 framebuffer captures (nearby Wi-Fi SSIDs and BLE MAC redacted in the composite). Open [`assets/Dashboard/Gallery.html`](assets/Dashboard/Gallery.html) to browse all 23 selected screens individually in [`assets/Dashboard/Selected/`](assets/Dashboard/Selected/).*

![Water alert animated capture](assets/Demonstrations/water-alert.gif)

---

## Performance and Evaluation Results

| Metric | Result |
|---|---:|
| Acoustic classifier test accuracy | **93.93%** |
| Test F1 score | **94.12%** |
| Model parameters | **25,842** |
| Model memory | **36,720 bytes** |
| Scratch memory | **16,384 bytes** |
| Voice intents | **28** |
| Cortex-M33 average load | **26.92%** |
| Cortex-M55 average load | **11.76%** |
| Dashboard resolution | **320 × 240** |
| Cloud dependency during inference | **None** |

> **Measurement disclosures:**
> - **Acoustic classifier metrics** (`93.93%` test accuracy, `94.12%` Studio-reported test F1, `25,842` parameters) are **saved pre-quantization evaluation results** from DEEPCRAFT™ Studio (`conv2d-medium-balanced-0`, `62,944` test windows across 4 sessions). Recomputing macro-averaged F1 directly from `results/audit.json` yields `92.44%` (drone `93.45%`, safe_ambient `95.70%`, water `88.19%`). Overlapping `SubAvg` windows and multi-room unseen backgrounds remain disclosed limitations.
> - **Processor loads** (`26.92%` M33 average, `11.76%` M55 average) are estimates computed from **25 paired UART samples** saved in [`results/cpu-samples.csv`](results/cpu-samples.csv) (M33 range `22–47%`, M55 range `0–39%`).
> - Full linker allocations live in [`results/memory-dec30.csv`](results/memory-dec30.csv), confusion matrices in [`results/audit.json`](results/audit.json), and UART excerpts in [`results/uart-excerpts.txt`](results/uart-excerpts.txt).

---

## Hardware Requirements and Pin Connections

Core build: **Infineon `KIT_PSE84_AI`**, **`2.8"` `ILI9341` SPI TFT + `XPT2046` touch**, compatible speaker on **`J8`**, **`J5` switches** (`UP`/`DOWN`/`PB1`/`PB2`), **3 flask diffusers + LEDs**, **`2× D882P` NPN drivers**, **flashlight LED**, **`180°` micro servo**, salvaged DVD-drive chassis, and `43 × 95 mm` copper-clad scrap PCB spine. *(Prototype handheld power uses `2× 18650 3.7 V 2,200 mAh` cells + `TP4056`; USB power is recommended for bench reproduction.)*

| Function | Board Pin | Header | Voltage / Timer |
|---|---|---|---|
| `DOWN` switch | `P9_0` | `J5.2` | `1.8 V`, internal pull-up |
| `UP` switch | `P9_1` | `J5.3` | `1.8 V`, internal pull-up |
| `SW2 / PB2` (lamp toggle; hold `800 ms`: Sensor Menu) | `P9_2` | `J5.4` | `1.8 V`, internal pull-up |
| `SW1 / PB1` (select / ack; hold `800 ms`: back) | `P9_3` | `J5.5` | `1.8 V`, internal pull-up |
| TFT `CS` / `DC` / `RST` / `BL` | `P16_6` / `P16_4` / `P16_5` / `P17_5` | `J14` | `3.3 V`, `SCB10` SPI (`25 MHz`) |
| Touch `CS` (`XPT2046`) | `P17_3` | `J14.16` | `3.3 V`, shared `SCB10` |
| Green + White flask LEDs | `P17_2` | `J14.15` | `3.3 V`, `50 kHz` PWM (`CNT258`) |
| Blue flask + backlight LEDs | `P17_0` | `J14.17` | `3.3 V`, `50 kHz` PWM (`CNT256`) |
| Violet flask + backlight LEDs | `P16_7` | `J14.11` | `3.3 V`, `50 kHz` PWM (`CNT279`) |
| Flashlight LED (`D882P` low-side) | `P17_4` | `J14.14` | `3.3 V`, `50 kHz` PWM (`CNT260`) |
| `180°` Micro Servo | `P17_7` | `J14.4` | `3.3 V`, `50 Hz` PWM (`CNT7`) |

See [`hardware/BOM.csv`](hardware/BOM.csv), [`hardware/Pinout.md`](hardware/Pinout.md), [`hardware/Schematics/`](hardware/Schematics/), [`hardware/Assembly/`](hardware/Assembly/), and [`docs/Hardware.md`](docs/Hardware.md).

> **As-built hardware note:** This bench prototype omits external inline LED current-limiting resistors and `D882P` base resistors; readers constructing a permanent build should size resistors for their own parts. The Cirkit Designer layout prints `2600 mAh` placeholder cell art (installed cells are `2200 mAh`).

---

## Installation, Compilation and Programming Instructions

1. Install **ModusToolbox™ 3.9** (Eclipse IDE, Library Manager, ModusShell, GCC_ARM, OpenOCD, KitProg3 drivers).
2. Clone or extract this repository into your ModusToolbox workspace and import the **top-level directory** (the one containing `Makefile`, `proj_cm33_s/`, `proj_cm33_ns/`, and `proj_cm55/`).
3. Fetch external dependencies listed in `proj_cm33_ns/deps/*.mtb` and `proj_cm55/deps/*.mtb`:
   ```sh
   make getlibs
   ```
   *(Or open **Library Manager 2.80** from the Quick Panel and click **Update**.)*
4. Build all three targets and confirm `build/app_combined.hex` is generated:
   ```sh
   make build -j4
   ```
   *(Note: clean builds compile ~950 objects in `proj_cm33_ns` and emit harmless upstream `lwip/errno.h` redefinition warnings; incremental builds are much faster.)*
5. Program all three cores from the **top-level** application folder (not `proj_cm33_ns` alone, which only flashes `CM33_NS`):
   ```sh
   make program
   ```
6. Open USB-UART at **`115200` baud** and verify `CM55 BOOTED`, `CM55 ESPEAK READY`, and `INTRO: complete, dashboard active`.
7. **No board?** Compile and run the desktop C11 checks in [`experiments/`](experiments/):
   ```sh
   cc -std=c11 -Wall -Wextra -Iproj_cm33_ns experiments/replay.c -lm -o replay && ./replay
   cc -std=c11 -Wall -Wextra -Iproj_cm33_ns experiments/ask_twice.c -lm -o ask_twice && ./ask_twice
   cc -std=c11 -Wall -Wextra -I. experiments/checks.c -lm -o checks && ./checks
   ```

Detailed build notes, `.mtb` versions, and debugging live in [`docs/Firmware.md`](docs/Firmware.md) and [`docs/Troubleshooting.md`](docs/Troubleshooting.md).

---

## AI Model Training Instructions

- **Acoustic classifier (`conv2d-medium-balanced-0`):** Captured on-device via `mtb-example-psoc-edge-ml-deepcraft-data-collection` over Wi-Fi (`COM13` Imagimob TSP Shell, port **`14325`**), transformed with streaming `512`-sample Hann FFT + Frobenius norm + `20`-band Mel (`50–8000 Hz`) + Log + **`SubAvg`** (`50×20` context patch), trained in DEEPCRAFT™ Studio, and exported via Vela `int8×8`. Full steps: [`docs/AI-Training.md`](docs/AI-Training.md), [`models/Dataset-Description.md`](models/Dataset-Description.md), [`models/Acoustic-Classifier/README.md`](models/Acoustic-Classifier/README.md), and [`models/Training-Results/`](models/Training-Results/).
- **Voice Assistant (`"Hey Kepler"`):** Built in the DEEPCRAFT™ Voice Assistant web editor with **28 intents** and **3 slot variables** (`target`, `onoroff`, `percent_of_volume`), exported to `proj_cm55/va/Kepler_assitant/`. Full steps: [`docs/Voice-Assistant.md`](docs/Voice-Assistant.md) and [`models/Voice-Assistant/README.md`](models/Voice-Assistant/README.md).

---

## Known Limitations

- **Saved acoustic evaluation vs. real rooms:** Studio metrics come from overlapping windows in recorded sessions; unseen multi-room false-alarm rates per hour remain unmeasured.
- **Volatile HyperRAM staging:** Session logs (`KLG2`) stage in HyperRAM; power loss clears unsaved session history until dual-core RAM-resident NOR commits are completed.
- **Dead-reckoning map drift:** Residual accelerometer bias grows as `½ b t²`; the plotted path and Wi-Fi RSSI gradient pointer (`common_ui/kepler_radio.h`) are experimental diagnostics rather than validated navigation.
- **Prototype power & resistors:** No measured battery runtime or charge-under-load validation; bench prototype omits inline LED/base resistors.
- **Licensing review pending for combined binary releases:** See [`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md) and **Credits and Licensing** below.

Full engineering disclosure: [`docs/Limitations.md`](docs/Limitations.md).

---

## Additional Demonstration Videos

Full `.mp4` videos are excluded from GitHub to keep the repository lightweight. All six published walkthroughs are embedded on [Hackster.io](https://www.hackster.io/dipeshkumarpatel/kepler-d88ecb) and linked below:

| # | Video | Duration | Preview Poster | Watch on YouTube |
|---:|---|---:|---|---|
| 1 | Main Sci-Fi Demo (`Whole story in short`) | `5:08` | [`01-demo.jpg`](assets/Demonstrations/01-demo.jpg) | [Watch (`aUX7d3fPZBg`)](https://www.youtube.com/watch?v=aUX7d3fPZBg) |
| 2 | Technical Deep-Dive Explainer | `3:37` | [`02-deep-dive.jpg`](assets/Demonstrations/02-deep-dive.jpg) | [Watch (`vUY9AlbzHCw`)](https://www.youtube.com/watch?v=vUY9AlbzHCw) |
| 3 | Full Voice Assistant Demo (All Commands) | `6:39` | [`03-voice.jpg`](assets/Demonstrations/03-voice.jpg) | [Watch (`bnMygrhHpqA`)](https://www.youtube.com/watch?v=bnMygrhHpqA) |
| 4 | Full UI Dashboard Demo | `2:55` | [`04-dashboard.jpg`](assets/Demonstrations/04-dashboard.jpg) | [Watch (`9MBJdVlBY8A`)](https://www.youtube.com/watch?v=9MBJdVlBY8A) |
| 5 | DEEPCRAFT™ Studio Training Walkthrough *(no audio)* | `13:47` | [`05-studio.jpg`](assets/Demonstrations/05-studio.jpg) | [Watch (`2r-L1M2Sc7g`)](https://www.youtube.com/watch?v=2r-L1M2Sc7g) |
| 6 | Bonus System Trace | `0:40` | [`06-trace.jpg`](assets/Demonstrations/06-trace.jpg) | [Watch (`PIT4H5ivl9Q`)](https://www.youtube.com/watch?v=PIT4H5ivl9Q) |
| 7 | ModusToolbox™ Library Manager 2.80 | `1:27` | [`07-libraries.jpg`](assets/Demonstrations/07-libraries.jpg) | *Poster preview only (not uploaded to YouTube)* |

---

## Credits and Licensing

- **No blanket MIT license is applied to this repository.**
- **Infineon EULA** is preserved verbatim in [`LICENSE`](LICENSE). Makefiles carry their original `Apache-2.0` SPDX headers.
- **Speech synthesis by [eSpeak NG](https://github.com/espeak-ng/espeak-ng)**, based on eSpeak by Jonathan Duddington, carried forward by Reece H. Dunn and contributors (**GPL-3.0-or-later**). Full texts and file hashes: [`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md), [`licenses/GPL-3.0.txt`](licenses/GPL-3.0.txt), [`licenses/Unicode-notice.txt`](licenses/Unicode-notice.txt), [`licenses/speech-files.csv`](licenses/speech-files.csv).
- **Generated DEEPCRAFT™ / Imagimob files** (`proj_cm55/acoustic_ml/model.*`, `proj_cm55/va/Kepler_assitant/*`, `proj_cm55/va/voice_assistant.*`) retain their original copyright headers; verify redistribution permissions against applicable EULAs and the [Infineon Boss Battle contest rules](https://www.hackster.io/contests/infineon-boss-battle/rules) before any binary release.
- **Inspiration & references:** [Infineon Survival Sensor Box](https://www.hackster.io/Infineon_Team/survival-sensor-box-taking-on-the-psoc-edge-ai-boss-battle-9e7664), [KIT_PSE84_AI IMU Project](https://www.hackster.io/Infineon_Team/psoc-edge-e84-ai-kit-imu-513cb5), [KIT_PSE84_AI Microphone Example](https://www.hackster.io/Infineon_Team/psoc-edge-ai-kit-microphone-2f4b32), and [Clark Jarvis's DEEPCRAFT™ Voice Assistant tutorial](https://www.youtube.com/watch?v=uOnClFzzKcc).

---

## Author — Dipesh Patel

Built for the **Infineon PSOC™ Edge AI Boss Battle** on Hackster.io.  
Project page: [Kepler on Hackster.io](https://www.hackster.io/dipeshkumarpatel/kepler-d88ecb) · Repository: [`Nilebong/Kepler-E84`](https://github.com/Nilebong/Kepler-E84)
