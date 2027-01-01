# Firmware Build & Dependency Guide

Built with **ModusToolbox™ 3.9**, **`APP_KIT_PSE84_AI`** BSP, and **`GCC_ARM`**.

## 1. Prerequisites

- ModusToolbox™ 3.9 (includes Eclipse IDE, Project Creator, Library Manager 2.80, Device Configurator, ModusShell, OpenOCD, KitProg3 drivers).
- `bash` available on `PATH` (required by the `bmm350_fix.bash` prebuild hook in `proj_cm33_ns/Makefile`).
- Keep `VFP_SELECT+=hardfp` in `proj_cm55/Makefile` to match the `COMPONENT_HARDFP` prebuilt libraries:
  - `audio-voice-core/release-v3.1.1/.../COMPONENT_HARDFP/TOOLCHAIN_LLVM_ARM/ifx_va.a`
  - `audio-voice-core/release-v3.1.1/.../COMPONENT_HARDFP/TOOLCHAIN_LLVM_ARM/sp_enh.a`

## 2. Exact `.mtb` Dependencies (Fetched via `make getlibs`)

### `proj_cm33_ns/deps/` (16 libraries)
| Library | Tag |
|---|---|
| `audio-voice-core` | `release-v3.1.1` |
| `btsdk-host-apps-bt-ble` | `release-v4.9.3` |
| `btstack-integration` | `release-v7.0.2` |
| `btstack` | `release-v5.0.6` |
| `CMSIS-DSP` | `v1.10.1` |
| `freertos` | `release-v10.6.203` |
| `retarget-io` | `release-v1.11.0` |
| `sensor-dsp` | `release-v1.0.0` |
| `sensor-motion-bmi270` | `release-v1.0.0` |
| `sensor-orientation-bmm350` | `release-v1.1.0` |
| `sensor-xensiv-bgt60trxx` | `release-v2.0.0` |
| `serial-memory` | `release-v3.3.0` |
| `whd-bsp-integration` | `release-v2.6.0` |
| `wifi-core-freertos-lwip-mbedtls` | `release-v4.0.0` |
| `xensiv-radar-gestures` | `release-v0.5.0` |
| `xensiv-radar-presence` | `release-v1.0.0` |

### `proj_cm55/deps/` (4 libraries)
| Library | Tag |
|---|---|
| `audio-voice-core` | `release-v3.1.1` |
| `ml-middleware` | `release-v3.5.0` |
| `ml-tflite-micro` | `release-v3.5.0` |
| `voice-assistant` | `release-v2.1.0` |

## 3. Build & Flash Commands

Run from the **top-level repository root** (containing `Makefile` with `MTB_PROJECTS=proj_cm33_s proj_cm33_ns proj_cm55`):

```sh
make getlibs
make build -j4
make program
```

- **Clean build time:** ~`15 min` on a typical Windows laptop (`proj_cm33_ns` compiles ~`950` objects including Wi-Fi 6 / LwIP / MbedTLS / BTStack). Incremental builds are fast.
- **Expected warnings:** `lwip/errno.h` (`STABLE-2_1_2_RELEASE`) redefines standard `errno` codes from `arm-none-eabi/include/sys/errno.h` during `proj_cm33_ns` compilation. These are harmless upstream SDK warnings.
- **Full 3-core image vs. single-core flash:** Always program from the **top-level application** so OpenOCD writes **`build/app_combined.hex`** (`CM33_S` + `CM33_NS` + `CM55`). Running `proj_cm33_ns` alone only flashes `proj_cm33_ns_shifted.hex`.

## 4. Key Source Files

- `proj_cm33_ns/main.c` — FreeRTOS tasks, `pdm_ch2_isr()`, radar loop, HUD & UART shell (`j` = log dump, `h` = reply replay trigger).
- `proj_cm33_ns/board_io.c` — `J5` buttons, `50 kHz` PWM LEDs (`Matrix` green, `Violet` purple, `Amber` onboard RGB, per-source alert strobes, isolated `P17_4` flashlight), `50 Hz` `P17_7` servo, `MXTCPWM v2` direct `CC0` writes.
- `proj_cm33_ns/cyber_hud.h` — `SCB10` `25 MHz` SPI driver & dirty-rectangle DMA transfers from `HUD_WORK_FB` (`0x26366000`).
- `proj_cm33_ns/kepler_brief.h` & `kepler_reply.h` — `64`-entry session incident log & stateful follow-up reply generator.
- `proj_cm33_ns/kepler_radar_zone.h` — Independent `3.0–4.0 m` radar zone qualifier.
- `proj_cm55/main.c` — Voice Assistant, acoustic CNN, `eSpeak NG` TTS (`22.05 → 16 kHz` + DC HPF), `3D` orb renderer, `KLG2` logger.
- `proj_cm55/kepler_audio_gate.h` — Multi-feature acoustic physics gate.
- `proj_cm55/kepler_voice_stream.h` — Voice stream pause/flush/overrun state machine.
- `common_ui/hud_render.h`, `kepler_panels.h`, `kepler_radio.h`, `kepler_tuning.h`, `kepler_intro.h`, `orb_render.h` — Shared UI rendering and `SET → TUNE` configuration panels.

## 5. `SET → TUNE` Session Controls

All thresholds (fusion, motion/env limits, radar zone boundaries/SNR/cooldown, acoustic thresholds/hit counts/repeat gap, output controls) can be tuned live during a session; rebooting restores compiled defaults.

*See [`../assets/Demonstrations/eclipse-workspace.png`](../assets/Demonstrations/eclipse-workspace.png) and [`../models/Training-Results/eclipse_library_manager_260.png`](../models/Training-Results/eclipse_library_manager_260.png) (Library Manager 2.80 dialog shown on a sibling Wi-Fi example; select `PSOC_Edge_Sensor_Hub_IMU` when reproducing KEPLER-E84).*
