# Dataset Description & Saved Evaluation Audit

No raw training `.wav` recordings are stored in this repository. All metrics below come strictly from the saved **pre-quantization** DEEPCRAFT™ Studio prediction audit in [`../results/audit.json`](../results/audit.json) (reproducible against local Studio outputs via [`../results/audit_export.py`](../results/audit_export.py)).

## Capture Setup

- **Hardware:** Onboard `IM73D122V01` PDM microphone on `KIT_PSE84_AI` (`16 kHz`, mono, `+5 dB` Studio track gain).
- **Project name:** `GlassBreakDetection` *(inherited template name — actual classes are `drone`, `safe_ambient`, and `water`, plus `unlabeled` margins).*
- **Duplicate audio check:** `identical_audio_samples: []` across all 12 SHA-256 session hashes in `audit.json`.

## Session Splits (`16 kHz`)

| Split | Session | Windows | Duration (s) | SHA-256 Prefix |
|---|---|---:|---:|---|
| Train | `drone` | 23,789 | 238.406 | `a27c586b6f4c` |
| Train | `safe_ambient` | 63,961 | 640.128 | `a82dd061a85e` |
| Train | `safe_ambient_normal_training` | 17,772 | 178.240 | `ab54c1ccdacf` |
| Train | `water` | 54,697 | 547.484 | `345c86363e54` |
| Validation | `drone_val` | 5,057 | 51.087 | `3b1664887ff8` |
| Validation | `safe_ambient_normal_val` | 17,048 | 170.998 | `537dfe2c22c0` |
| Validation | `safe_ambient_val` | 36,153 | 362.048 | `667ee9051b27` |
| Validation | `water_val` | 11,680 | 117.318 | `39321c52df4e` |
| Test | `drone_test` | 5,057 | 51.087 | `2ce331cd2d6b` |
| Test | `safe_ambient_normal_test` | 13,817 | 138.688 | `f19da33bcb57` |
| Test | `safe_ambient_test` | 32,390 | 324.416 | `d89faa889b48` |
| Test | `water_test` | 11,680 | 117.318 | `c5016710dd73` |

## Saved Pre-Quantization Confusion Matrices

- **Train:** `160,219 / 160,219` (`100.00%` — expected to overfit lightly before regularization/deployment checks)
- **Validation:** `68,831 / 69,938` (`98.42%`)
- **Test:** `59,121 / 62,944` (`93.93%`; DEEPCRAFT™ Studio UI reports **`94.12%` F1**)

Per-class breakdown recomputed from `results/audit.json` **Test** matrix (`actual` rows × `predicted` columns: `[drone, safe_ambient, water, unlabeled]`):

| Class | TP | FP | FN | Precision | Recall | F1 |
|---|---:|---:|---:|---:|---:|---:|
| `drone` | 4,948 | 585 | 109 | 89.43% | 97.84% | 93.45% |
| `safe_ambient` | 42,494 | 110 | 3,713 | 99.74% | 91.96% | 95.70% |
| `water` | 11,679 | 3,128 | 1 | 78.87% | 99.99% | 88.19% |

**Macro F1 (recomputed across 3 classes):** `92.44%`.

## Methodological Caveats

1. **Pre-quantization only:** Scores above come from the saved floating-point/pre-quantization Studio predictions, not an on-board quantized `int8×8` field trial.
2. **Overlapping windows:** Stride is `160` samples (`10 ms`) on `512`-sample frames (`50×20` patch), so adjacent windows overlap heavily.
3. **False positives in `safe_ambient_test`:** `3,127` ambient windows were predicted as `water` and `234` as `drone` — motivating our sustained multi-feature physics gate (`proj_cm55/kepler_audio_gate.h`).
4. **Unseen rooms:** Multi-room, calibrated-SPL evaluation remains future work.
