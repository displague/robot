---
title: 60 - 1 kHz leg-node balance loop in no_std Rust (P-096)
summary: Port of Rig.balance_loop to no_std Rust (f32 and f64), sensor/bus mapping, recorded and closed-loop parity across 11 scenes, ESP32-S3 budget sum, and provisional C-vs-Rust recommendation.
section: Simulation, balance and walking
---

# 60 - 1 kHz leg-node balance loop in `no_std` Rust

> **5 ms budget summary:** Summing the unmeasured bus reads sequentially (`BNO085` `0.5–1.0 ms` I2C + sole SPI ADC `< 0.2 ms` + `AS5600`/`TCA9548A` scan `2–3 ms` + `CAN` `~0.13 ms/frame` = **`2.8–4.4+ ms`**) plus the **age of the `BNO085` sample (up to `2.5 ms` at `400 Hz`)** gives **`~5.3–6.9+ ms`**, exceeding **`5 ms`** before `BalanceLoop` compute (`~4–7 µs` assumed) and CAN/RTOS jitter. Meeting `5 ms` requires parallelizing/offloading the `200 Hz` `AS5600` scan (second core / DMA / separate task) and using SPI for `BNO085` and sole ADCs (`HX711` cannot serve this `1 kHz` loop, so `docs/26`'s load-cell choice needs an SPI ADC); per **D-044**, the architecture reverses if the `5 ms` budget cannot be met on hardware.

## Scope and crate

`firmware/balance_loop_rs/` ports `Rig.balance_loop()` (and `torque_to_angle()`) from `tools/sim_tendon.py` at committed defaults into a `#![no_std]` Rust crate (`rlib` + `cdylib`, zero external dependencies, zero allocation). The C FFI module (`pub mod ffi`) and `#[panic_handler]` are gated behind `--features ffi` so downstream Rust crates can link the `rlib` without symbol clashes. Plain `cargo test` and `cargo build` fail without `--lib` or `--features ffi` because the `cdylib` target requires `#[panic_handler]`: use `cargo test --lib` for unit tests and `cargo build --release --features ffi` for the `cdylib`.

- **Precision**: generic `BalanceLoop<T>` over `f32` (ESP32-S3 has a single-precision hardware FPU) and `f64` (port reference). All balance gains are passed at initialization via `Gains<T>` / `CGains`.
- **Fault / missing-sensor behavior**:
  - Non-finite `dt`, `mass`, `com`, `e`, `sole_pos`, or `foot_pos_xy` (or `dt <= 0` / `mass <= 0`) sets `out.fault = true`, increments `out.fault_age_ticks`, and holds the previous safe outputs without corrupting filter states; finite `roll_i_delta` is still applied once before the early fault return so planner shifts are not lost.
  - On recovery after a transient `1–100 ms` `NaN` gap or missed ticks, `BalanceLoop` uses `dt_eff = gap_ticks * dt` and re-seeds `v_prev` so derivative terms do not kick the ankles.
  - **Safe-state decision**: `BalanceLoop` itself is stateless with respect to hardware enable/disable; the **caller (supervisory leg-node controller)** monitors `out.fault` and `out.fault_age_ticks` to decide when a fault has persisted long enough to enter a safe state / disable motors.
  - Missing `cop_meas` (`cop_valid = false`) skips the disturbance-observer (`dist`) update.
  - `NaN` foot load sets `out.load_fault[i] = true` and leaves `load_f[i]` and `swing_free` unchanged (does **not** treat `NaN` as `0.0 N`; grounding comes from `sole_on`, not `loads`).
- **Integer ticks (`u32`)**: `f32` absolute seconds fails at `t = 0.500 s` (`0.5000000000000003 as f32 == 0.5`, delaying `bal_start` by 1 ms) and loses 1 ms resolution after `8192 s` (~2.3 h). `BalanceLoop` uses wrapping `u32` 1 ms ticks (`tick.wrapping_sub(start_tick) >= bal_start_ms`), `Scalar::from_u32` (no `u32 -> f64 -> f32` conversion), and integer `still_ticks` / `quiet_ticks` counters. Unit tests verify `u32` wraparound (`u32::MAX - 100`), 5 h (`18_000_000` ms), `1–100 ms` gaps, `roll_i_delta` on faulted ticks, and `NaN` loads (`cd firmware/balance_loop_rs && cargo test --lib`; plain `cargo test` fails without `--lib`).

## What the leg node could really know (sensor and bus table)

| Simulator input in `balance_loop()` | Planned hardware source | Bus / rate | Notes |
| --- | --- | --- | --- |
| `com` (CoM x, y, z) | Pelvis `BNO085` IMU + leg/torso `AS5600` FK + mass model (`docs/04`, `docs/26`) | Local I2C/SPI (`BNO085`) + `TCA9548A` I2C (`AS5600`) + **CAN** (torso/other-leg joints) | Not directly measured by one sensor |
| `e` (support offset) | Support-foot kinematics + `weight` share + `com_bias` | Local I2C + **CAN** | Includes weight sharing and `com_bias` |
| `mass` | Nominal robot mass + `FEEL_LOAD` carried-load estimate | Local config / **CAN** from planner or force estimate | Not constant when carrying loads |
| `sole_pos`, `foot_pos_xy` | Leg `AS5600` FK + pelvis orientation + opposite leg's pose | Local I2C + **CAN** (`TWAI`, `SN65HVD230`) | Needs other leg's state |
| `sole_on` | Foot load sensors + `UNLOAD_T` debounce + gait planner | Local SPI ADC + **CAN** planner state | Driven by loads/`UNLOAD_T`/planner, not FK |
| `loads`, `cop_meas` | 4 corner load sensors per sole (`docs/05`, `docs/07`, `docs/26`) | Local SPI ADC on each leg node + **CAN** for opposite foot | **`HX711` (80 SPS max) cannot serve this `1 kHz` loop; `docs/26`'s load-cell choice needs an SPI ADC** |
| `head_gyro_xy` (`HEAD_IMU_GAIN = 0.0` default) | Head IMU (`head_imu_gyro`) on torso-upper node | **CAN** from torso-upper node | Unused when `HEAD_IMU_GAIN = 0.0` |
| `swing`, `balance_enabled`, `swing_land`, `swing_parallel`, `stage_b_ds`, `roll_i_delta` | Gait planner / brain | **CAN** command frames (`50 Hz` or event-driven) | Planner state; **an increment (`roll_i_delta`) is the wrong form for a bus** (a lost or repeated CAN frame changes the stance for good — firmware should send the running total and let the loop take the difference) |

## Parity (`tools/rust_balance_check.py`)

Python calls the compiled `cdylib` (`cargo build --release --features ffi`; plain `cargo build` fails without `--features ffi`) via `ctypes` only when `RUST_BALANCE` is set (`""` default = off, zero new import when off).

### Recorded-input parity (`--recorded`)

| Scene | Steps | `f64` max ctrl / timer err | `f32` max ctrl / timer err |
| --- | --- | --- | --- |
| `stand` | `4000` | `1.388e-17` / `2.744e-13` | `4.121e-07` / `2.785e-07` |
| `push30` | `4700` | `5.551e-17` / `5.418e-14` | `6.298e-07` / `1.287e-07` |
| `onefoot` | `21508` | `5.551e-17` / `3.428e-12` | `1.242e-06` / `1.862e-06` |
| `step` | `46322` | `8.327e-17` / `3.428e-12` | `8.078e-07` / `1.892e-06` |
| `walk` | `90180` | `1.110e-16` / `3.428e-12` | `2.357e-06` / `1.907e-06` |

Mutating `cp_gain=1.5` (`2.361e-02`), `bal_tau=0.12` (`7.103e-02`), `roll_kd=0.5` (`6.679e-03`), and `cp_ki=1.0` (`1.859e-02`) all fail recorded parity as expected.

### Closed-loop SIL (`--closed-loop`, `f64` and `f32`)

All 11 scenes (`stand`, `push10`, `push20`, `push30`, `push40`, `lean15`, `gust`, `onefoot`, `shift`, `step`, `walk`) match `sim/baseline.json` in `STANDS` verdict and `flags` in both `f64` and `f32` (`stand`: `12.3` / `12.4 J`; `push10..40`: `19.3`, `28.6/28.7`, `34.1`, `43.6 J`; `lean15`: `54.2 J`; `gust`: `74.2 J`; `onefoot`: `562.0 J`; `shift`: `43.2 J`; `step`: `532.8 J`; `walk`: `1129.6 J`). Non-default `BAL_TAU=0.12` on `push30` (`f64`) matches Python (`83.95 J` vs `83.95 J`).

## State size, operation count, and 5 ms budget estimate

- **State size**: `BalanceLoop<f32>` = **440 bytes**; `BalanceLoop<f64>` = **840 bytes**.
- **Per-tick math (`BalanceLoop::step`)**: `0` trig calls; `2`–`3` `sqrt` calls (`omega`, `v`, and `dist_diff` when `lock_release_d >= 0`, which add `~12` divisions in Newton-Raphson/iterative hardware `sqrt`); ~`115`–`135` scalar `f32` add/sub/mul ops and `14`–`15` explicit divisions (`27` total divisions with `3` `sqrt`s).
- **ESP32-S3 compute estimate (assumed, not measured)**: Xtensa LX7 at `240 MHz` has a single-precision hardware FPU ([ESP32-S3 Technical Reference Manual](https://www.espressif.com/sites/default/files/documentation/esp32-s3_technical_reference_manual_en.pdf)); the TRM does not publish FPU instruction cycle counts, so assuming `1`–`5` cycles per add/mul and `~14`–`20` cycles per division/step gives roughly **`~4–7 µs`** pure compute per tick (well under `1 ms`).

| 5 ms loop budget component | Estimate / status | Assumed / parallelizable? | Source / notes |
| --- | --- | --- | --- |
| `BalanceLoop<f32>::step` compute | **`~4–7 µs` (assumed)** | Assumed FPU cycles | ~135 `f32` ops + 27 total divs (incl. 3 `sqrt`s) at `240 MHz` LX7 |
| `BNO085` IMU read | ~`0.5–1.0 ms` (400 kHz I2C) or `< 0.2 ms` (SPI) | Bus rate assumed; DMA/SPI can overlap | `docs/26`; report rate up to 400 Hz (`2.5 ms` period) |
| 4 sole load cells | `< 0.2 ms` (SPI ADC) / `12.5 ms` (`HX711`, too slow) | Bus rate assumed; SPI DMA can overlap | `docs/26`; `HX711` max 80 SPS cannot hit 1 kHz |
| `AS5600` + `TCA9548A` leg encoders | ~`2–3 ms` per full leg scan (400 kHz I2C) | **Must run in parallel** (other core / 200 Hz task) | `docs/04` runs outer joint loop at `200 Hz` |
| `CAN` (`TWAI` 1 Mbps) inter-node sync & driver latency | ~`0.13 ms` / 8-byte frame (wire); **unknown** under bus contention | Interrupt-driven RX overlaps compute | Needs board measurement |
| **Sequential reads + IMU sample age** | **`2.8–4.4+ ms` reads + up to `2.5 ms` IMU age (`~5.3–6.9+ ms` > `5 ms`)** | — | Plus CAN/RTOS jitter; **D-044** reverses if `5 ms` cannot be met on hardware |

## Rust or C recommendation (provisional)

**Provisional recommendation: keep the 1 kHz leg-node balance loop in C99** (matching `firmware/bench_logger/`), unless hardware testing shows a clear need for Rust's `no_std` type/overflow guarantees. `firmware/bench_logger` is already ESP-IDF C99 with host-tested safety logic; adding Rust for one loop introduces a second Xtensa toolchain (`espup` + `xtensa-esp32s3-none-elf`, ~1–2 GB, not installed here), dual-language CAN/driver bindings, and mixed-toolchain debugging.

**What would settle it**: flashing and measuring actual 1 kHz loop execution time, CAN/I2C bus jitter, and flash/RAM usage on an ESP32-S3 dev board with real `BNO085` and sole load-cell SPI reads.

## Not yet

- Board timing, CAN/I2C bus jitter, and flash/RAM footprint on real ESP32-S3 hardware (requires hardware purchase).
- `regress.py` does not run `cargo test` for `firmware/balance_loop_rs` or `tools/rust_balance_check.py` (CI does not run them yet).

## Next

- Decide on an ESP32-S3 + `BNO085` + SPI load-cell bench test if hardware timing is needed before choosing C vs Rust for leg-node firmware.
