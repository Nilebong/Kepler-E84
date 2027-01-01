# System Architecture

KEPLER-E84 splits real-time I/O, wireless scanning, display DMA, signal processing, neural inference, and speech synthesis across the **three execution domains** of the Infineon `PSE846GPS2DBZC4A` (`KIT_PSE84_AI`).

![KEPLER-E84 System Architecture](../assets/Diagrams/01-system.png)

## 1. Three Projects for Two CPU Cores

| Project Directory | Core / Domain | Clock | Role |
|---|---|---|---|
| `proj_cm33_s/` | Cortex-M33 Secure | `200 MHz` | Secure boot, clock setup, peripheral protection controllers, NSC handoff |
| `proj_cm33_ns/` | Cortex-M33 Non-Secure (FreeRTOS) | `200 MHz` | `pdm_ch2_isr()` mic capture, `task_radar` (`SCB3` SPI), `task_hud` (`SCB10` TFT/touch + `J5` buttons + `50 kHz` PWM LEDs/servo), `task_wifi` (`CYW55513`), `task_tts_player` (`TDM0_TX` + `va_mute`), `kepler_brief.h` / `kepler_reply.h` |
| `proj_cm55/` | Cortex-M55 + Ethos-U55 NPU | `400 MHz` | Acoustic CNN (`conv2d-medium-balanced-0`), Voice Assistant (`"Hey Kepler"`), `kepler_audio_gate.h`, `kepler_sensor_fusion.h`, `eSpeak NG` TTS + `22.05 → 16 kHz` resampling, `3D` plasma orb renderer, `KLG2` HyperRAM logger |

## 2. Inter-Processor Communication (`SOCMEM_RAM @ 0x262FC000`)

Cortex-M55 has `32 KB` I/D-Caches, so every producer/consumer boundary in `proj_cm33_ns/aegis_tts_ipc.h` uses single-writer **32-byte cache-line-aligned** structs with explicit clean/invalidate maintenance (`SCB_CleanDCache_by_Addr` / `SCB_InvalidateDCache_by_Addr`).

- **Mic stream:** `va_pcm` (`4,096` `int16_t` samples) written by `pdm_ch2_isr()` on CM33, drained by CM55 into both Voice Assistant and acoustic CNN.
- **Alert ring:** `8` alert slots plus monotonic sequence number (`CM55 → CM33`).
- **Voice command handoff:** Intent ID, slot variables (`target`, `onoroff`, `percent_of_volume`), and command sequence (`CM55 → CM33`).
- **TTS control:** `156`-byte text message + `cancel_seq` barge-in counter (`CM33 → CM55`).
- **TTS audio ring:** `65,536` `16 kHz` PCM slots (`CM55 → CM33` `TDM0_TX` playback).
- **Orb framebuffer:** `88×84` RGB565 plasma orb rendered on CM55, composited into `HUD_WORK_FB` (`0x26366000`) on CM33.

## 3. Memory Map Snapshot (`results/memory-dec30.csv`)

| Region | Allocated (bytes) | Region Size (bytes) | Utilization |
|---|---:|---:|---:|
| `m33s_nvm` | `30,492` | `2,097,152` | `1.5%` |
| `m33s_data` | `133,113` | `135,168` | `98.5%` |
| `m33_nvm` | `918,820` | `2,097,152` | `43.8%` |
| `m33_data` | `258,037` | `262,144` | `98.4%` |
| `m55_nvm` | `2,456,324` | `2,883,584` | `85.2%` |
| `m55_data` | `126,748` | `262,144` | `48.4%` |
| `m55_data_secondary` | `2,867,200` | `2,867,200` | `100.0%` |
| `m33_m55_shared` | `262,144` | `262,144` | `100.0%` |

*See also [`../assets/Diagrams/06-load.png`](../assets/Diagrams/06-load.png) and [`../assets/Diagrams/12-projects.png`](../assets/Diagrams/12-projects.png).*

## 4. Measured CPU Load (`results/cpu-samples.csv`)

Across **25 paired UART estimate samples**:
- **Cortex-M33:** mean **`26.92%`** (min `22%`, max `47%`)
- **Cortex-M55:** mean **`11.76%`** (min `0%`, max `39%`)

Prior to raising `CYBSP_SPI_CONTROLLER_IRQ` to `1UL`, moving PDM capture into `pdm_ch2_isr()` (`2UL`), and replacing the floating-point DFT with a shift-add Q15 FFT, M33 spiked above `93%` and starved the HUD.

## 5. Additional Architecture Diagrams

All 14 numbered vector-rendered engineering figures live in [`../assets/Diagrams/`](../assets/Diagrams/) (`01-system.png` through `14-ask-twice.png`).
