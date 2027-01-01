# KEPLER-E84 Pinout & Header Mapping

Verified against `proj_cm33_ns/board_io.c`, `proj_cm33_ns/cyber_hud.h`, and Infineon User Guide `002-41506 Rev. *B` (`J14` p. 53 Fig. 51, `J5` p. 55 Fig. 55).

## 1. J5 Expansion Header (`1.8 V`, Tactile Switches)

`board_io.c` disables the BSP dead-time PWM (`CYBSP_DEAD_TIME_PWM` / `CNT7`) before configuring `P9_0..P9_3` as active-low inputs with internal pull-ups (`30 ms` debounce, `800 ms` long-press).

| Header Pin | MCU Pin | Firmware Macro | Function |
|---|---|---|---|
| `J5.2` | `P9_0` | `BOARD_BTN_DOWN_PIN` | `DOWN` navigation |
| `J5.3` | `P9_1` | `BOARD_BTN_UP_PIN` | `UP` navigation |
| `J5.4` | `P9_2` | `BOARD_BTN_PB2_PIN` | `SW2 / PB2`: Short = Flashlight toggle; Hold `800 ms` = Sensor Menu |
| `J5.5` | `P9_3` | `BOARD_BTN_PB1_PIN` | `SW1 / PB1`: Short = Select / Open / Ack; Hold `800 ms` = Exit / Back |
| `J5.1` | `GND` | — | Common switch return |

## 2. J14 Expansion Header (`3.3 V`, TFT, Touch, LEDs, Flashlight, Servo)

| Peripheral / Rail | MCU Pin | Header Pin | Timer / Bus | Firmware Note |
|---|---|---|---|---|
| TFT `CS` (`ILI9341`) | `P16_6` | `J14` | `SCB10` SPI | `HUD_TFT_CS_PIN` — white screen if misplaced! |
| TFT `DC` | `P16_4` | `J14` | GPIO | `HUD_TFT_DC_PIN` |
| TFT `RST` | `P16_5` | `J14` | GPIO | `HUD_TFT_RST_PIN` |
| TFT `BL` | `P17_5` | `J14.3` | GPIO | `HUD_TFT_BL_PIN` |
| Touch `CS` (`XPT2046`) | `P17_3` | `J14.16` | `SCB10` SPI | `HUD_TCH_CS_PIN` (shared SPI bus) |
| Green + White Flask LEDs | `P17_2` | `J14.15` | `TCPWM0` Grp1 `CNT2` (`258UL`) | `50.0 kHz` PWM (`Matrix` idle + non-radar/non-water alerts) |
| Blue Flask + Backlight LEDs | `P17_0` | `J14.17` (`I2C_SCL_3V3`) | `TCPWM0` Grp1 `CNT0` (`256UL`) | `50.0 kHz` PWM (Water alert strobe; repurposes unused cam I2C SCL) |
| Violet Flask + Backlight LEDs | `P16_7` | `J14.11` | `TCPWM0` Grp1 `CNT23` (`279UL`) | `50.0 kHz` PWM (`Violet` idle + Radar/Drone alert strobe) |
| High-Power Flashlight (`D882P`) | `P17_4` | `J14.14` | `TCPWM0` Grp1 `CNT4` (`260UL`) | `50.0 kHz` PWM, manual flashlight only (isolated from alerts) |
| `180°` Micro Servo | `P17_7` | `J14.4` | `TCPWM0` Grp0 `CNT7` (`7UL`) | `50.0 Hz` PWM (`500–2500 µs`, slew `≤ 6° / 20 ms`) |

> **As-built resistor note:** The author's bench prototype has **no external inline LED current-limiting resistors or `D882P` base resistors** installed. If building a permanent unit, add resistors sized to your LEDs and NPN base current.
>
> **Important MXTCPWM v2 fix:** On `PSE84`, `CC0_BUFF` does not copy into `CC0` on TC without a swap trigger — `board_io.c` disables compare swap and writes `Cy_TCPWM_PWM_SetCompare0Val()` directly.

## 3. Onboard Buses & Sensors (`KIT_PSE84_AI`)

| Component | Bus / Address | Notes |
|---|---|---|
| `BGT60TR13C` 60 GHz Radar | `SCB3` SPI (`1.8 V`, `P21_4..P21_7`, IRQ `P20_3`, RST `P20_7`) | `RSPI` IRQ priority `1UL` |
| `IM73D122V01` PDM Mic | `PDM0` Ch2/Ch3 (`16 kHz`) | `pdm_ch2_isr()` IRQ priority `2UL` |
| `TLV320DAC3100` Class-D Amp | I2C `0x18` + `TDM0_TX` (`J8` speaker) | Up to `2.5 W` mono BTL |
| `BMI270` 6-Axis IMU | `I2C_1V8` (`0x68`) | Motion + experimental fusion |
| `BMM350` 3-Axis Mag | `I3C` (`P3_0/P3_1`, `0x15`, `MAG_INT P6_4`) | Requires `bmm350_fix.bash` prebuild hook |
| `SHT40` Temp/RH | `I2C` (`0x44`) | Environment telemetry |
| `DPS368` Barometer | `I2C` (`0x77`) | Pressure / relative altitude |
| `S70KS1283` HyperRAM | `SMIF` (`16 MB` @ `0x64000000`) | eSpeak `2 MB` arena + `KLG2` log staging |
| `S25HS512T` NOR Flash | `SMIF0` (`512 Mbit` @ `0x61000000`) | Firmware XIP + reserved log target |
| `CYW55513` Wi-Fi 6 + BLE 5.4 | `SDHC0` + BT UART | Passive scanning |

See schematics and board orientation guides in [`Schematics/`](Schematics/).
