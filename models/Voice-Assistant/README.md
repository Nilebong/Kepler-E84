# Voice Assistant (`"Hey Kepler"`)

The generated DEEPCRAFT™ Voice Assistant files live in the firmware tree at:
- `../../proj_cm55/va/Kepler_assitant/` (12 generated files — note the intentional spelling `Kepler_assitant`, matching generated C symbols)
- `../../proj_cm55/va/voice_assistant.c` & `voice_assistant.h`

The human-readable command vocabulary is copied here as [`command_list_Kepler_assitant.txt`](command_list_Kepler_assitant.txt).

## Configuration Snapshot

- **Wake Word:** `"Hey Kepler"` (`PSOC Edge E84: CM55 + Ethos-U55`)
- **Intents:** **28**
- **Slot Variables:** **3** (`target`, `onoroff`, `percent_of_volume`)
- **Web editor settings (`assets/Demonstrations/voice-web.png`):**
  - `WWD Sensitivity`: `50%` (`ww_false_fraction = 0.0005`)
  - `WWD Max Non-Speech Time`: `1000 ms` (`sod_ww_noactivity_timeout_ms = 1000`)
  - `NLU Sensitivity`: `30%` (`cmd_reject_fraction = 0.97`)
  - `NLU Max Non-Speech Time`: `1500 ms`
  - `NLU Max Duration Factor`: `100%`

## Licensing Notice

Generated files in `proj_cm55/va/` carry **Infineon Technologies / Cypress Semiconductor EULA** copyright headers (`All rights reserved`). Check redistribution permissions against the Infineon EULA and [contest rules](https://www.hackster.io/contests/infineon-boss-battle/rules) before shipping compiled firmware binaries.

## Regenerating From Scratch

Recreate the project in the [DEEPCRAFT™ Voice Assistant web editor](https://www.infineon.com/design-resources/embedded-software/deepcraft-edge-ai-solutions/deepcraft-voice-assistant) using [`command_list_Kepler_assitant.txt`](command_list_Kepler_assitant.txt) and the settings above, export for `PSOC Edge E84: CM55 + Ethos-U55`, and drop the generated folder into `proj_cm55/va/Kepler_assitant/`. See [`../../docs/Voice-Assistant.md`](../../docs/Voice-Assistant.md).
