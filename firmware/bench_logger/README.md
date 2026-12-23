# NOT SAFE TO FLASH — ESP32-S3 Bench Logger and Drive Firmware (WIP, docs/53, D-021)

> **NOT SAFE TO FLASH:** This firmware has known safety gaps under active remediation (including DS18B20 temperature reading, E-stop polarity, hardware timer/watchdog shutdown, command validation, current-limit/I^2t logic, calibration gating, and ESP-IDF compilation). Do not flash onto hardware.
> **Safety notice:** A software current or temperature limit does **not** replace the 40 A fuse and the hardware latching E-stop in series with the 12 V 200 A relay coil. The 1 ms over-current cut-off is a **design target** until measured on hardware; it has not been tested on a physical board.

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
| `ESTOP_IN` | `GPIO 10` | GPIO IN | Active-low NC E-stop sense (pull-up) |
| `I2C0_SDA` / `SCL` | `GPIO 11` / `12` | I2C_NUM_0 | AS5600 #1 (gear output), 400 kHz, 4.7 kΩ pull-ups |
| `I2C1_SDA` / `SCL` | `GPIO 13` / `14` | I2C_NUM_1 | AS5600 #2 (drum), 400 kHz, 4.7 kΩ pull-ups |
| `HX1_DOUT` / `SCK` | `GPIO 15` / `16` | GPIO | Load cell #1 |
| `HX2_DOUT` / `SCK` | `GPIO 17` / `18` | GPIO | Load cell #2 |
| `HX_RATE` | `GPIO 21` | GPIO OUT | Shared HX711 `RATE`: HIGH = 80 SPS, LOW = 10 SPS |
| `TEMP_CAN_DQ` | `GPIO 38` | 1-Wire | DS18B20 motor can probe (4.7 kΩ pull-up) |
| `TEMP_GEAR_DQ` | `GPIO 39` | 1-Wire | DS18B20 gearbox ring probe (4.7 kΩ pull-up) |

## Safety Module (`bench_safety.h` / `bench_safety.c`)

All drive limits live in the pure C99 module `bench_safety.c` (compiled and tested on the host with `gcc` via `tests/test_bench_logger.py`):
- **Motor OFF at boot and reset:** `armed = false`, `motor_enable = false`, `out_duty = 0.0`.
- **Fail-safe on watchdog, lost USB heartbeat, E-stop, or sensor faults:** trips `fault` and cuts `motor_enable = false`, `out_duty = 0.0` on missing/NaN/out-of-range/stuck current sensor, missing/out-of-range/stale temperature sensor, watchdog timeout, or lost USB heartbeat.
- **Hard limits (D-021, docs/53):** instantaneous cut-off above `max_current_a`, max `2 s` above `15 A`, and thermal stop at `80 C` on `temp_can_c`.

## Build Status

- Host safety module (`bench_safety.c`): compiled with `gcc` and unit-tested by `tests/test_bench_logger.py`.
- ESP32-S3 target (`main/bench_logger.c`): **not compiled** here (no ESP-IDF toolchain installed). Build with ESP-IDF `idf.py set-target esp32s3 && idf.py build`.
