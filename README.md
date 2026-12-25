# KEPLER-E84 — Edge AI Tactical Sensor Cyberdeck

**Infineon PSOC™ Edge AI Boss Battle Entry (`KIT_PSE84_AI`)**

KEPLER-E84 is a standalone, dual-core + Ethos-U55 NPU edge-AI cyberdeck built on the **Infineon PSOC™ Edge E84 AI Kit (`PSE846GPS2DBZC4A`)** using **ModusToolbox™** and **DEEPCRAFT™ AI Suite**.

---

## Architecture Overview

| Core | Role | Key Workloads |
| :--- | :--- | :--- |
| **`proj_cm33_s`** | Secure Root | Clocks, pins, PPC peripheral firewalls (`SCB0/3/10`, `I3C`, `PDM0`, `TDM0_TX`, `SDHC0`, `U55`) |
| **`proj_cm33_ns`** | Sensor & UI Host (FreeRTOS) | 60 GHz Radar Q15 MTI/DFT, BMI270 IMU, SHT40/DPS368 Env, BMM350 I3C Mag, CYW55513 Wi-Fi/BLE scan, ILI9341 TFT + XPT2046 Touch HUD, TLV320DAC3100 audio & chimes |
| **`proj_cm55`** + **Ethos-U55 NPU** | Edge AI & DSP Core | DEEPCRAFT™ `Kepler_assitant` Voice AI (`"OK Kepler"`, 28 intents), DEEPCRAFT™ `conv2d-medium-balanced-0` `Int8x8` acoustic classifier (`DRONE` / `WATER` / `SAFE`), eSpeak NG TTS synthesis, 3D Plasma Orb rendering, inertial path mapping, anomaly fusion & external flash logging |

---

## Hardware & Peripherals (`KIT_PSE84_AI`)

### External Display & Touch (`J14`, 3.3 V `VDDIO6`, `SCB10`)
- **ILI9341 320×240 TFT:** `SCK=P16_0`, `MOSI=P16_1`, `MISO=P16_2`, `CS=P16_6`, `DC=P16_4`, `RST=P16_5`, `BL(PWM)=P17_5`
- **XPT2046 Resistive Touch:** `T_CLK=P16_0`, `T_DIN=P16_1`, `T_DO=P16_2`, `T_CS=P17_3`
- **Haptic / Plasma Containment LEDs:** `P17_4`

### Onboard Sensors, Memory & Audio
- **60 GHz Radar (`BGT60TR13C`):** `SCB3` (`P21_4..7`, `INT=P20_3`, `RST=P20_7`), Q15 MTI + 16-bin DFT
- **6-Axis IMU (`BMI270`):** `SCB0` (`0x68`)
- **Environmental (`SHT40` + `DPS368`):** `SCB0` (`0x44`, `0x77`)
- **Magnetometer (`BMM350`):** `I3C` (`P3_0`, `P3_1`)
- **Stereo PDM Mics (`PDM0`):** `P8_5`, `P8_6` (16 kHz feed to CM55 Voice AI & Acoustic Classifier)
- **Speaker Amp (`TLV320DAC3100`):** `SCB0` (`0x18`) + `TDM0_TX` (`P12_3`, `P21_1..3`)
- **Wi-Fi 6 / BLE (`CYW55513`):** `SDHC0` + `WICED_BLE`
- **External Memory:** 16 MB HyperRAM (`S70KS1283` @ `0x64000000`) + 48 MB External Flash (`S25HS512T`)

---

## DEEPCRAFT™ AI Models
1. **Voice Assistant (`proj_cm55/va/Kepler_assitant/`):** Wake word `"OK Kepler"`, 28 intents, 3 extracted variables (`target`, `onoroff`, `percent_of_volume`).
2. **Acoustic Classifier (`proj_cm55/acoustic_ml/`):** `conv2d-medium-balanced-0` (`Int8x8`, `36,720 B` model, `16,384 B` arena, `48,661` Ethos-U55 NPU cycles) classifying `drone`, `water`, and `safe_ambient` with 20-prediction sliding-window alerts (`FLOOD WARNING`, `DRONE WARNING`).

---

## Build & Flash (ModusToolbox™ 3.9)

From `modus-shell`:
```bash
make build -j4 && make program
```
Open a serial terminal at **115200 baud** on the KitProg3 USB-C (`J1`) port to view live telemetry (`T`, `P`, `ACC`, `MAG`, `RDR_SNR`, `M33%`, `M55%`, `AI_AUD`, `VA_DIAG`, `BLE`).

---

## Screenshots & Demo
*(DEEPCRAFT™ Studio training, confusion matrix, and hardware photos will be added to `docs/screenshots/`.)*
