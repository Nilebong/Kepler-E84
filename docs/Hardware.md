# Hardware & Mechanical Build

KEPLER-E84 fits the **`KIT_PSE84_AI`** inside a salvaged **DVD drive chassis** with a scraped copper-clad PCB display spine (`43 × 95 mm`, `76 mm` overhang, `33 mm` scraped ground strip) and an insulated bare-copper rear plate.

- Complete Bill of Materials: [`../hardware/BOM.csv`](../hardware/BOM.csv)
- Exact MCU / header pin mapping: [`../hardware/Pinout.md`](../hardware/Pinout.md)
- Schematics & kit diagrams: [`../hardware/Schematics/`](../hardware/Schematics/)
- Lighting-enhanced bench photographs: [`../hardware/Assembly/`](../hardware/Assembly/)

## 1. Front Operator Face

- **`2.8"` `ILI9341` SPI TFT + `XPT2046` touch** seated on two layers of double-sided tape over the insulated upper PCB spine (`SCB10` @ `25 MHz`, `CS = P16_6`, touch `CS = P17_3`).
- **Three translucent flask diffusers** fixed in black epoxy + black tape directly under the screen:
  - Flask 1: **Green + Violet**
  - Flask 2: **Blue + Blue**
  - Flask 3: **Green + White** *(white shares the green PWM rail)*
  - Combined with matching backlight LEDs → **3 color rails** (`P17_2` Green+White, `P17_0` Blue, `P16_7` Violet) + common GND.
- **Left side:** `2× D882P` NPN low-side drivers on a `37 mm` bent aluminium bracket (`10 mm` / `7 mm` bend), `30 × 20 mm` curved speaker on two pen-refill standoffs (`J8`), and lower push switch.
- **Right side:** EMI-wrapped micro vibration motor, decorative `1 + 4 cm` fiber-optic pieces with blue cap, and consolidated switch/LED harnesses.
- **Between Flask 2 & 3:** salvaged router optical diode module (visual accent only — **no ranging role**; treat any optical diode with eye-safety caution).

![Lighting Group Schematic](../hardware/Schematics/11-lighting.png)

## 2. Rear Bay & Actuation

- **`KIT_PSE84_AI`** laid horizontally with USB ports accessible for programming and bench power.
- **`180°` micro servo** (`P17_7`, `J14.4`, `50 Hz` PWM, `500–2500 µs`, slew-limited `≤ 6° / 20 ms`).
- **Front tactical flashlight:** recycled TV-backlight LED inside a `9 V` metal battery shield + phone screen reflector, driven low-side via `D882P` on `P17_4` (`J14.14`). **Isolated from alerts** — follows manual flashlight mode only.
- **Switches (`J5`, `1.8 V`):** decorative antenna (unconnected), spring-return 2-way rocker, tall-plunger microswitch, and main power rocker.
- **Prototype-only handheld power:** `2× 18650 3.7 V 2,200 mAh` cells in parallel + `TP4056` charger module. **Use USB power for bench reproduction.**

![Cirkit Designer Schematic](../hardware/Schematics/10_cirkit_designer_schematic.jpg)

## 3. Power, Optical & As-Built Notes

1. **No external inline resistors on prototype:** As built, Dipesh's prototype omits inline LED current-limiting resistors and `D882P` base resistors. Anyone constructing a long-term unit should size resistors explicitly for their LEDs and transistors.
2. **Cirkit Designer placeholders:** Cell art prints `2600 mAh` while physical cells are **`2200 mAh`**; `D882P`, `TP4056 + DW01`, flashlight, vibration motor, and servo use generic symbols. Treat the schematic as a layout reference only.
3. **Battery safety:** Match `18650` voltages (`±20 mV`) before paralleling, use protected cells/BMS + inline fuse, and verify ideal-diode behavior (`002-41506 Rev. *B`, p. 21) before connecting USB and external power together.
4. **Servo voltage:** `SG90`-class servos are rated `4.8–5 V`; `3.7 V` operation reduces torque and can brown out during fast sweeps.
