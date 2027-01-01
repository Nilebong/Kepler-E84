# Acoustic Classifier (`conv2d-medium-balanced-0`)

The deployed acoustic anomaly classifier lives in the firmware tree at:
- `../../proj_cm55/acoustic_ml/model.h` (`8,188 B`)
- `../../proj_cm55/acoustic_ml/model.c` (`156,257 B`)

*(Not duplicated here to avoid redundant copies of generated files.)*

## Class Order & Interface

```c
#define IMAI_DATA_OUT_SYMBOLS {"unlabeled", "drone", "safe_ambient", "water"}
```

- **Preprocessor:** `16 kHz` → `512`-sample window (`stride 160` = `10 ms` / `100 Hz`) → `Hann` → `RealFFT` → `Frobenius Norm` → `20`-band Mel (`50–8000 Hz`) → `Clip 1e-5` → `Log` → **`SubAvg`** → `50×20` context patch (`~522 ms`).
- **Parameters:** `25,842`
- **Model memory / scratch (Vela `int8×8` report):** `36,720 B` model / `16,384 B` arena (`model.h` header reports ImagiNet `Buffers 14,360 B RAM`, `State 22,912 B RAM`, `Readonly 40,796 B Flash`).
- **Saved pre-quantization Studio results:** `93.93%` test accuracy, `94.12%` Studio-reported test F1 (`92.44%` macro F1 recomputed from `results/audit.json`). See [`../Dataset-Description.md`](../Dataset-Description.md) and [`../Training-Results/`](../Training-Results/).

## Licensing Notice

`model.h` and `model.c` carry the generated header:
`ImagiNet Compiler 5.16.7527.0 — Copyright © 2023- Imagimob AB, All Rights Reserved.`

Verify redistribution rights under the applicable Imagimob / Infineon DEEPCRAFT™ terms and the [contest rules](https://www.hackster.io/contests/infineon-boss-battle/rules) before redistributing compiled binaries or derivative packages.

## Regenerating From Scratch

Follow [`../../docs/AI-Training.md`](../../docs/AI-Training.md) in DEEPCRAFT™ Studio to capture audio via `mtb-example-psoc-edge-ml-deepcraft-data-collection`, train a `SubAvg` balanced `conv2d` model, run Ethos-U55 Vela `int8×8` export, and replace `proj_cm55/acoustic_ml/model.c` and `model.h`.
