# Acoustic AI Model Training (DEEPCRAFT™ Studio)

This guide reproduces the **`conv2d-medium-balanced-0`** acoustic anomaly classifier (`drone`, `safe_ambient`, `water`, `unlabeled`) running on `CM55` + `Ethos-U55`.

![Training Pipeline](../assets/Diagrams/13-training.png)

## 1. Capture Audio From the Target Microphone

1. In ModusToolbox™ Project Creator, select **`KIT_PSE84_AI`** and create the [`mtb-example-psoc-edge-ml-deepcraft-data-collection`](https://github.com/Infineon/mtb-example-psoc-edge-ml-deepcraft-data-collection) application. Build and program it.
2. Open a serial terminal (Tera Term on `COM13` in our capture) to the **Imagimob TSP Shell** and join Wi-Fi:
   ```text
   /$ wifi setup
   # Choose network number, enter password
   # Starts httpd on :80, tspd on :14325, and UPnP discovery
   ```
   *(If you run `wifi start` after it is already connected, `/system/net-up` prints harmless `HTTP server already started`, `Failed to create TSP server`, and `UPnP service already active` errors because ports `80` and `14325` are already open. Firmware `1.2.20261122.193259`, Protocol `2.3.20241218.0`.)*
3. In DEEPCRAFT™ Studio, connect to the board's IP on port **`14325`** and record `16 kHz` mono PCM directly from the onboard `IM73D122V01` PDM microphone (`+5 dB` track gain). See [`../assets/Demonstrations/studio-01-capture.png`](../assets/Demonstrations/studio-01-capture.png).

## 2. Label and Split Sessions

Label intervals for **`drone`**, **`safe_ambient`**, and **`water`** (leaving transitions `unlabeled`), split across 4 Train, 4 Validation, and 4 Test sessions (see [`../models/Dataset-Description.md`](../models/Dataset-Description.md)).

## 3. Streaming Preprocessor (Why Raw Log-Mel Failed)

Early `conv1d-small-balanced-*` models trained on raw uncentered log-mel energy either diverged to **`NaN`** (`balanced-0`) or collapsed to **`60–69%`** with **`0.06%` drone recall** (`balanced-3`) because absolute loudness dominated the gradients.

Adding **mean subtraction (`SubAvg`)** stabilized training across loudness variations:
- `16 kHz` mono stream → `512`-sample window (`stride 160` = `10 ms` / `100 Hz`)
- `Hann` window → `RealFFT` → `Frobenius Norm` → `20`-band Mel (`50–8000 Hz`)
- `Clip 1e-5` → `Log` → **`SubAvg`** → `50×20` context patch (`~522 ms`)

See [`../models/Training-Results/ml_01_failed_conv1d_table.png`](../models/Training-Results/ml_01_failed_conv1d_table.png) through [`ml_09_final_loss_plot.png`](../models/Training-Results/ml_09_final_loss_plot.png).

## 4. Selected Model & Export (`int8×8` Vela)

- **Architecture:** `conv2d-medium-balanced-0` (`25,842` parameters)
- **Saved pre-quantization evaluation:** `98.42%` validation accuracy, **`93.93%` test accuracy**, **`94.12%` Studio-reported test F1** (`92.44%` macro F1 recomputed from `results/audit.json`).
- **Ethos-U55 Vela `int8×8` export report:** `36,720 B` model memory, `16,384 B` tensor arena.
- **Deploy:** Replace `proj_cm55/acoustic_ml/model.c` and `model.h`, confirm `IMAI_DATA_OUT_SYMBOLS = {"unlabeled", "drone", "safe_ambient", "water"}`, and rebuild with `make build -j4`.
