# ESP32-S3 Bench Logger and Drive Firmware (docs/53, D-021)

> **NEVER TESTED ON HARDWARE.** The code has been reviewed and tested on a host only. First power-up: motor disconnected. Then check the E-stop input, the calibration, the current reading against a meter, and the cut-off time before connecting a motor. The scale check allows 25 %, so a wrong but accepted scale could let the 30 A limit act as late as about 40 A.
> **Safety notice:** A software current or temperature limit does **not** replace the 40 A fuse and the hardware latching E-stop in series with the 12 V 200 A relay coil. The 1 ms over-current cut-off is a **design target** and is **not met** by a 1 kHz (1 ms period) software sample loop alone.

## Pinout (ESP32-S3-DevKitC-1 N16R8)

Pin assignments follow the [ESP32-S3-WROOM-1 & WROOM-1U Datasheet](https://www.espressif.com/sites/default/files/documentation/esp32-s3-wroom-1_wroom-1u_datasheet_en.pdf) and [ESP32-S3-DevKitC-1 User Guide](https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32s3/esp32-s3-devkitc-1/user_guide.html):
- **Avoided:** `GPIO 35–37` (Octal SPI PSRAM on N16R8 / ESP32-S3R8), `GPIO 26–32` (internal SPI flash/PSRAM), `GPIO 0, 3, 45, 46` (strapping pins), `GPIO 19–20` (native USB D−/D+), and `GPIO 43–44` (UART0).

| Signal | GPIO | Peripheral | Notes |
| --- | --- | --- | --- |
| `ACS758_VOUT` | `GPIO 4` | ADC1_CH3 | Current sense (via 5 V -> 3.3 V divider if 5 V powered) |
| `VBUS_SENSE` | `GPIO 5` | ADC1_CH4 | 12 V rail divider |
| `AS5600_3_AN` | `GPIO 6` | ADC1_CH5 | AS5600 #3 analog `OUT` (lever or bare motor shaft) |
| `BTS_RPWM` | `GPIO 7` | LEDC CH0 | 20 kHz forward PWM |
| `BTS_LPWM` | `GPIO 8` | LEDC CH1 | 20 kHz reverse PWM |
| `BTS_EN` | `GPIO 9` | GPIO OUT | `R_EN` + `L_EN`; external 10 kΩ pull-down keeps motor OFF at boot |
| `ESTOP_IN` | `GPIO 10` | GPIO IN | NC contact to GND with pull-up: LOW = OK, HIGH (pressed or cut wire) = STOP |
| `I2C0_SDA` / `SCL` | `GPIO 11` / `12` | I2C_NUM_0 | AS5600 #1 (gear output), 400 kHz, 4.7 kΩ pull-ups |
| `I2C1_SDA` / `SCL` | `GPIO 13` / `14` | I2C_NUM_1 | AS5600 #2 (drum), 400 kHz, 4.7 kΩ pull-ups |
| `HX1_DOUT` / `SCK` | `GPIO 15` / `16` | GPIO | Load cell #1 |
| `HX2_DOUT` / `SCK` | `GPIO 17` / `18` | GPIO | Load cell #2 |
| `HX_RATE` | `GPIO 21` | GPIO OUT | Shared HX711 `RATE`: HIGH = 80 SPS, LOW = 10 SPS |
| `TEMP_CAN_DQ` | `GPIO 38` | 1-Wire | DS18B20 motor can probe (4.7 kΩ pull-up) |
| `TEMP_GEAR_DQ` | `GPIO 39` | 1-Wire | DS18B20 gearbox ring probe (4.7 kΩ pull-up) |

## Safety Modules (`bench_safety.c` & `bench_sensors.c`)

All drive limits and sensor/command wiring live in pure C99 (`bench_safety.c`, `bench_sensors.c`), compiled and tested on the host with `gcc` via `tests/test_bench_logger.py`:
- **Motor OFF at boot, reset, and uncalibrated:** `armed = false`, `calibrated = false`, `motor_enable = false`, `out_duty = 0.0`. `CAL ...` is accepted only while disarmed, clears any prior rest-current history, and requires ~100 ms of rest samples within `±1.0 A` under the new calibration before arming. Each command replies `# OK <cmd>` or `# ERR <cmd> <reason>`.
- **ACS758-50B scale & zero bounds:** At 5 V supply (`40 mV/A`, `2.5 V` zero) through a `0.66` divider (`5 V -> 3.3 V`) into a 12-bit `3.3 V` ADC (`4095` counts): nominal zero is `2.5 * 0.66 / 3.3 * 4095 = 2048` counts (accepted `±25%`: `[1536, 2560]`), and nominal scale is `(3.3 / 4095) / (0.040 * 0.66) = 0.0305 A/count` (accepted `±25%`: `[0.023, 0.038]` A/count).
- **Two-core split & independent hardware guard:** Core 0 runs `sensor_task` (1-Wire DS18B20, I2C AS5600, HX711) and `log_task` (USB CSV); Core 1 runs the 1 kHz `control_task` (ADC1 current/Vbus/analog enc, E-stop, `bench_safety_step`). An independent 1 kHz `gptimer` ISR (armed after the first good control tick, using a 32-bit atomic tick counter) cuts `PIN_MOTOR_EN` if `control_task` stalls (`> 5 ms`), and `sdkconfig.defaults` enables `CONFIG_ESP_TASK_WDT_PANIC=y` and `CONFIG_FREERTOS_HZ=1000`.
- **Worst-case over-current cut-off time:** With a 1 kHz (`1.0 ms` period) software sample loop, the worst-case software reaction time is **~1.06 ms** (`1.0 ms` sample-to-sample phase + `~40 µs` ADC1 read + `~20 µs` safety/GPIO update) **before** driver turn-off delay. Therefore **the 1 ms cut-off is NOT met by design** with a 1 kHz software loop alone (meeting 1 ms would require `>= 2 kHz` ADC sampling or a hardware comparator on `PIN_MOTOR_EN`).
- **Fail-safe sensors & expiry:** DS18B20 1-Wire reads check CRC-8 and start invalid with real reading timestamps; `bench_expire_slow_snapshot` expires temperature after `3 s` and HX711 load cells after 4 sample periods (`50 ms` at `80 SPS`, `400 ms` at `10 SPS`), emitting empty CSV cells; failed encoder reads emit empty CSV cells; `DUTY`/`ILIM`/`RAMP` reject `nan`/`inf`/malformed text; E-stop NC-to-GND fails safe on cut wire; current-limit mode starts at 0 duty, never exceeds requested duty, and faults on near-zero current while driven.
- **Hard limits (D-021, docs/53):** instantaneous cut-off above `max_current_a` (`30 A`), max `2 s` above `15 A` plus an $I^2 t$ budget with slow (1/10) cool-down, and thermal stop at `80 C` on `temp_can_c`.
- **Fault recovery & T8 note:** Any latched fault (including `g_hw_watchdog_tripped`) requires resetting or power-cycling the ESP32-S3 to clear. A full 12 V step from rest (T8) on a 775 (~0.18 Ω, ~66 A stall) will likely trip the `30 A` instantaneous limit.

## Build Status

- Host safety & sensor modules (`bench_safety.c`, `bench_sensors.c`): compiled with `gcc -Wall -Wextra -Werror` and unit-tested by `tests/test_bench_logger.py`.
- ESP32-S3 target (`main/bench_logger.c`): compiled with `espressif/idf:v5.4` (`idf.py set-target esp32s3 && idf.py build` -> `bench_logger.bin`, not flashed or run on hardware).
