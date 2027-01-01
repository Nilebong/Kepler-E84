# Troubleshooting & Lessons Learned

Real hardware and firmware issues hit while building KEPLER-E84 — and the exact fixes committed to this repo.

| Symptom | Root Cause | Fix |
|---|---|---|
| **TFT distorted then snapped solid white (touch still worked)** | Misplaced TFT `CS` jumper wire (`P16_6`) | Matched harness to `P16_6` (`cyber_hud.h`), kept touch `CS` on `P17_3`, and ran `SCB10` at `25 MHz` with dirty-rect DMA |
| **`1/100` wake rate & dropped voice commands** | Polling `pdm_drain_to_va()` every `5 ms` silently overflowed the PDM FIFO | Moved capture into **`pdm_ch2_isr()`** at IRQ priority **`2UL`** → `ovf = 0` |
| **CM33 load spiking to `93%+` & HUD freezes** | `CYBSP_SPI_CONTROLLER_IRQ` at priority `3` dropped words during `2,048`-word radar bursts; naive floating-point DFT starved `task_hud` | Raised radar SPI IRQ to **`1UL`**, lowered `task_radar` priority to `2`, replaced DFT with shift-add Q15 `128-pt` FFT, FIFO-only reset, `Wi-Fi` scan `1.5 → 6.0 s` |
| **All LEDs and servo dead while buttons worked** | On `PSE84` `MXTCPWM v2`, `CC0_BUFF` never copies into `CC0` on TC without a swap trigger | Disabled compare swap and called `Cy_TCPWM_PWM_SetCompare0Val()` directly (`board_io.c`) |
| **Buttons non-functional on `J5` (`P9_0..P9_3`)** | BSP initializes `CYBSP_DEAD_TIME_PWM` (`CNT7`) on `P9_0`/`P9_2` | `board_io.c` explicitly disables `CNT7` and clears `P17_2` camera VSYNC IRQ before configuring GPIOs |
| **`BMM350` failed init after reset (`0x01D6000A`)** | Soft-reset dropped `BMM350` out of I3C mode; fast open-drain SCL NACKed | Enabled `bmm350_fix.bash` `PREBUILD` hook in `proj_cm33_ns/Makefile` + 5-attempt retry loop |
| **Signed overflow in map distance math** | `dx*dx + dy*dy` overflowed `int32_t` | Cast squared accumulation to `int64_t` |
| **Kepler woke itself from its own speaker** | Missing playback mute/flush | Added `va_mute` gating and explicit 5-state `kepler_voice_stream.h` FSM |
| **Hundreds of `lwip/errno.h` redefinition warnings** | Upstream `lwip` `STABLE-2_1_2_RELEASE` vs `newlib` `sys/errno.h` | Harmless vendor SDK warnings; builds link cleanly (`~15 min` clean build on Windows) |
| **Changes to `CM55` didn't appear after flashing** | Running `proj_cm33_ns` launch config only writes `proj_cm33_ns_shifted.hex` | Always flash from the **top-level `Makefile` / `PSOC_Edge_Sensor_Hub_IMU`** target (`build/app_combined.hex`) |
| **`wifi start` errors in DEEPCRAFT data collector** | Daemons already bound on `:80` and `:14325` | Ignore `HTTP server already started` / `Failed to create TSP server` / `UPnP service already active` and connect Studio directly |
| **Hand near screen triggered 60 GHz radar** | Strong close reflection masked target band | Check `kepler_radar_zone.h` boundaries (`3.0–4.0 m`), SNR, and cooldown inside `SET → TUNE` |
