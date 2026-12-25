---
title: 60 - 1 kHz leg-node balance loop in no_std Rust (P-096)
summary: Port of Rig.balance_loop to no_std Rust (f32 and f64), sensor/bus mapping, recorded and closed-loop parity, ESP32-S3 cycle estimate, and provisional C-vs-Rust recommendation.
section: Simulation, balance and walking
---

# 60 - 1 kHz leg-node balance loop in `no_std` Rust

## Scope and crate

`firmware/balance_loop_rs/` ports `Rig.balance_loop()` (and `torque_to_angle()`) from `tools/sim_tendon.py` at committed defaults into a `#![no_std]` Rust crate (`rlib` + `cdylib`, zero external dependencies, zero allocation).

- **Precision**: generic `BalanceLoop<T>` over `f32` (ESP32-S3 has a single-precision hardware FPU) and `f64` (port reference).
- **Fault / missing-sensor behavior**: non-finite `dt`, `mass`, `com`, `e`, `sole_pos`, or `foot_pos_xy` (or `dt <= 0` / `mass <= 0`) sets `out.fault = true` and holds the previous safe outputs without corrupting filter states; missing `cop_meas` (`cop_valid = false`) skips the disturbance-observer (`dist`) update; `NaN` foot load is treated as `0.0` (ungrounded).
- **Integer ticks (`u32`)**: `f32` absolute seconds fails at `t = 0.500 s` (`0.5000000000000003 as f32 == 0.5`, delaying `bal_start` by 1 ms) and loses 1 ms resolution after `8192 s` (~2.3 h). `BalanceLoop` uses wrapping `u32` 1 ms ticks (`tick.wrapping_sub(start_tick) >= bal_start_ms`) and integer `still_ticks` / `quiet_ticks` counters. Unit tests verify `u32` wraparound (`u32::MAX - 100`) and 5 h (`18_000_000` ms) match `t = 0` bit-for-bit.

## What the leg node could really know (sensor and bus table)

| Simulator input in `balance_loop()` | Planned hardware source | Bus / rate | Notes |
| --- | --- | --- | --- |
| `com` (CoM x, y, z), `e` (support offset) | Pelvis `BNO085` IMU + leg/torso `AS5600` FK + mass model (`docs/04`, `docs/26`) | Local I2C/SPI (`BNO085`) + `TCA9548A` I2C (`AS5600`) + **CAN** (torso/other-leg joints) | Not directly measured by one sensor |
| `sole_pos`, `sole_on`, `foot_pos_xy` | Leg `AS5600` FK + pelvis orientation + opposite leg's pose | Local I2C + **CAN** (`TWAI`, `SN65HVD230`) | Needs other leg's state |
| `loads`, `cop_meas` | 4 corner load sensors per sole (`docs/05`, `docs/07`, `docs/26`) | Local ADC / SPI ADC on each leg node + **CAN** for opposite foot | `HX711` (80 SPS max) is too slow for 1 kHz; SPI ADC needed |
| `head_gyro_xy` (`HEAD_IMU_GAIN = 0.0` default) | Head IMU (`head_imu_gyro`) on torso-upper node | **CAN** from torso-upper node | Unused when `HEAD_IMU_GAIN = 0.0` |
| `swing`, `balance_enabled`, `swing_land`, `swing_parallel`, `stage_b_ds` | Gait planner / brain | **CAN** command frames (`50 Hz` or event-driven) | Planner state, not a physical sensor |

## Parity (`tools/rust_balance_check.py`)

Python calls the compiled `cdylib` via `ctypes` only when `RUST_BALANCE` is set (`""` default = off, zero new import when off).

### Recorded-input parity (`--recorded`)

| Scene | Steps | `f64` max ctrl / timer err | `f32` max ctrl / timer err |
| --- | --- | --- | --- |
| `stand` | `4000` | `1.388e-17` / `2.744e-13` | `4.121e-07` / `2.785e-07` |
| `push30` | `4700` | `5.551e-17` / `5.418e-14` | `6.298e-07` / `1.287e-07` |
| `onefoot` | `21508` | `5.551e-17` / `3.428e-12` | `1.242e-06` / `1.862e-06` |

Mutating `cp_gain` from `1.0` to `1.5` fails recorded parity (`max_ctrl_err = 2.361e-02`).

### Closed-loop SIL (`--closed-loop`, `f64` and `f32`)

All 9 scenes (`stand`, `push10`, `push20`, `push30`, `push40`, `lean15`, `gust`, `onefoot`, `shift`) match `sim/baseline.json` in `STANDS` verdict and `flags` in both `f64` and `f32` (`stand`: `12.3` / `12.4 J`; `push10..40`: `19.3`, `28.6/28.7`, `34.1`, `43.6 J`; `lean15`: `54.2 J`; `gust`: `74.2 J`; `onefoot`: `562.0 J`; `shift`: `43.2 J`).

## State size, operation count, and 5 ms budget estimate

- **State size**: `BalanceLoop<f32>` = **408 bytes**; `BalanceLoop<f64>` = **792 bytes**.
- **Per-tick math (`BalanceLoop::step`)**: `0` trig calls; `2`–`3` `sqrt` calls (`omega`, `v`, and `dist_diff` when `lock_release_d >= 0`); ~`115`–`135` scalar `f32` add/sub/mul ops and `14`–`15` divisions.
- **ESP32-S3 compute estimate (labelled estimate, not measured)**: Xtensa LX7 at `240 MHz` has a single-precision hardware FPU (`1`–`5` cycles per add/mul, `~14`–`20` cycles per `f32` div/sqrt; [ESP32-S3 Technical Reference Manual](https://www.espressif.com/sites/default/files/documentation/esp32-s3_technical_reference_manual_en.pdf)), giving roughly **< 5 µs** pure compute per tick (well under `1 ms`).

| 5 ms loop budget component | Estimate / status | Source / notes |
| --- | --- | --- |
| `BalanceLoop<f32>::step` compute | **< 5 µs (estimate)** | ~135 `f32` ops + 15 divs + 3 `sqrt`s at `240 MHz` LX7 |
| `BNO085` IMU read | ~`0.5–1.0 ms` (400 kHz I2C) or `< 0.2 ms` (SPI) | `docs/26`; report rate up to 400 Hz (`2.5 ms` period) |
| 4 sole load cells | `< 0.2 ms` (SPI ADC) / `12.5 ms` (`HX711`, too slow) | `docs/26`; `HX711` max 80 SPS cannot hit 1 kHz |
| `AS5600` + `TCA9548A` leg encoders | ~`2–3 ms` per full leg scan (400 kHz I2C) | `docs/04` runs outer joint loop at `200 Hz` |
| `CAN` (`TWAI` 1 Mbps) inter-node sync & driver latency | ~`0.13 ms` / 8-byte frame (wire); **unknown** under bus contention | Needs board measurement |

## Rust or C recommendation (provisional)

**Provisional recommendation: keep the 1 kHz leg-node balance loop in C99** (matching `firmware/bench_logger/`), unless hardware testing shows a clear need for Rust's `no_std` type/overflow guarantees. `firmware/bench_logger` is already ESP-IDF C99 with host-tested safety logic; adding Rust for one loop introduces a second Xtensa toolchain (`espup` + `xtensa-esp32s3-none-elf`, ~1–2 GB, not installed here), dual-language CAN/driver bindings, and mixed-toolchain debugging.

**What would settle it**: flashing and measuring actual 1 kHz loop execution time, CAN/I2C bus jitter, and flash/RAM usage on an ESP32-S3 dev board with real `BNO085` and sole load-cell SPI reads.

## Not yet

- Board timing, CAN/I2C bus jitter, and flash/RAM footprint on real ESP32-S3 hardware (requires hardware purchase).
- `regress.py` does not run `cargo test` for `firmware/balance_loop_rs` or `tools/rust_balance_check.py` (CI does not run them yet).

## Next

- Decide on an ESP32-S3 + `BNO085` + SPI load-cell bench test if hardware timing is needed before choosing C vs Rust for leg-node firmware.
