---
title: 61 - Per-sensor latency and rate limits for the leg-node balance loop (P-097, D-085 proposed)
summary: Opt-in per-path causal sensor, CAN, and motor-command sweep (pelvis IMU, joint encoders, own sole loads, other-leg CAN, PCA9685 motor command); replaces D-044's single 5 ms rule with per-path limits and hardware requirements.
section: Simulation, balance and walking
---

# 61 - Per-sensor latency and rate limits for the leg-node balance loop

`docs/26` (D-044) set a single `5 ms` delay budget from `push40` using one shared delay on CoM and foot loads. `docs/60` showed that reading the planned buses sequentially (`BNO085` I2C + `AS5600`/`TCA9548A` scan + `CAN` + up to `2.5 ms` `BNO085` sample age) reaches `~5.3–6.9+ ms`. Because each path enters a different part of the controller, `tools/sensor_sweep.py` (`PerPathSensedRig`, opt-in, default off) now models each path independently with **causal sample-and-hold + transport age + jitter** and rebuilds CoM, `sole_pos`, and `foot_pos_xy` from delayed kinematics.

## Causal check on D-044 (`SensedRig._meas`)

`SensedRig._meas()` in `tools/sensor_sweep.py` linearly interpolates `com` between `b[j]` and `b[j+1]` where `b[j][0] <= t_now - delay < b[j+1][0]`. When `delay > 0`, `b[j+1]` was sampled in `(t_now - delay, t_now]` and has **not arrived yet** (`t_sample + delay > t_now`), making interpolation non-causal.

- At `1000 Hz` (`1 ms` sample spacing), causal zero-order hold (`PerPathSensedRig`) gives the same `push40` verdict as D-044 (`2 ms`: `44.5 J` stands; `5 ms`: `51.5 J` stands; `10 ms`: falls at `3.4 s`), so D-044's `5 ms` at `1 kHz` did **not** depend on non-causal interpolation; non-causal interpolation only masks lower sample rates (`100–200 Hz`, where `b[j+1]` is `5–10 ms` in the future).

## Architecture, zero-delay check, and what still sees truth

- **Two legs, two views**: Each leg node (`L`, `R`) runs its own copy of `balance_loop()` using fresh own-leg encoders (`enc`) and own-leg sole loads (`load`), plus `can`-delayed other-leg encoders, other-leg sole loads, and upper-body angles, and drives its own 6 motors directly (`cmd`). Thus `L` and `R` can disagree on CoM, CoP, and `_grounded`. (`_still` and `_quiet` take `min(L, R)` for lock safety; `com_share` and `hip_shift` average `L` and `R`; planner `_roll_i` shifts carry into both views.) Running one node for both legs (sending the other leg's motor commands over CAN) is **Not yet** (`cmd` sweep below shows CAN-sized `>= 5 ms` command lag breaks `step`/`walk`).
- **Zero-delay check (`tools/sensor_sweep.py zerocheck`) vs `st.Rig`**: All 8 sweep scenes match `st.Rig` in standing verdict and `flags`:
  - `push10`: `19.30 / 18.78 J` (`-2.65%`), `push20`: `28.66 / 28.20 J` (`-1.61%`), `push30`: `34.05 / 33.85 J` (`-0.61%`), `push40`: `43.61 / 41.42 J` (`-5.01%`), `gust`: `74.18 / 72.28 J` (`-2.55%`), `onefoot`: `562.00 / 561.61 J` (`-0.07%`), `step`: `532.84 / 530.63 J` (`-0.41%`), `walk`: `1129.58 / 1111.92 J` (`-1.56%`).
  - Rebuilt kinematics (`mj_kinematics` + `mj_comPos`) match `mj_forward(d.qpos)` to `0.000e+00` on `com_est`, `sole_pos`, and `foot_pos_xy` on `step` and `walk`. The remaining `-2.19 J` on `push40` is from `kd.subtree_com` being `1 ms` fresher than `d.subtree_com` (`mj_step` runs `mj_forward` at `t - dt`; using `d.subtree_com` with 4-corner CoP gives `43.51 J`, `-0.2%`).
- **What still sees simulator truth**:
  1. The gait planner's high-level phase gates (`soles()`, `com`, `unloaded()`) still read `st.Rig` truth (`50 Hz` planner cadence is out of scope here).
  2. The `imu` path carries `qpos[rq:rq+7]` (including pelvis world position `(x, y, z)`). A real IMU gives orientation and rate, not world position; relative CoM-to-foot geometry (`e`, margins) cancels world position, while `com_v` (`(com[:2] - e_prev) / dt`) uses world velocity and would be derived from stance-foot kinematics + IMU/joint rates in firmware.
  3. The inner motor/gear encoder (`phi`, `dphi`), motor current limit, lock and clutch stick/slip state, and carried-load low-pass `_felt_f` still read simulator truth.

## Baseline spread (`ideal`, `5×2%` paired jitter)

| `push10` | `push20` | `push30` | `push40` | `gust` | `onefoot` | `step` | `walk` |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `5/5` (`20.7±1.1 J`) | `5/5` (`28.1±0.7 J`) | `5/5` (`34.2±0.5 J`) | `5/5` (`42.1±1.4 J`) | `5/5` (`73.2±2.1 J`) | `5/5` (`561.7±0.9 J`) | `5/5` (`513.2±24.5 J`) | `5/5` (`1099.6±13.1 J`) |

Over `20` seeds (`0..19`, `2%` jitter), `ideal` `walk` is `20/20` (`1085.5±34.4 J`). `perpath_sweep` counts lift-gate timeouts (`Sg`) separately from clean passes (`S`).

## Single-path limits (`5×2%` jitter, `push10..40`, `gust`, `onefoot`, `step`, `walk`)

Each path is swept alone with all other paths at `1000 Hz`, `0 ms` age. Because arrivals `t + age + |N(0, jitter)|` round up to the next `1 ms` tick, `age=1 ms` with non-zero jitter acts as `>= 2 ms` effective transport age (plus `0..1/rate` sample-and-hold).

| Path | Tested points (effective transport age) | Pass limit (with margin) | Where it fails / degrades |
| --- | --- | --- | --- |
| **Pelvis IMU (`imu`)** | `1 kHz` (`2, 5, 8, 10 ms`); `400 Hz` (`1 ms + 0.5 ms` jit -> `>= 2 ms`); `200 Hz` (`2 ms + 0.5 ms` jit -> `>= 3 ms`); `100 Hz` (`2 ms`) | **`>= 400 Hz`, `<= 5 ms` age** (`400 Hz/1 ms`: `5/5` all 8 scenes, `push40` `48.3 J`, `step` `512.7 J`, `walk` `1144.2±27.3 J`; `1 kHz/5 ms`: `5/5`, `push40` `50.7 J`, `walk` `1247.9 J`) | `1 kHz / 8 ms` age: `push40` `0/5`, `step` `4/5`; `100 Hz / 2 ms`: `push40` `0/5`, `step` `4/5`; `200 Hz / 2 ms` stands `5/5` (`walk` `1314.0 J`) with thin margin |
| **Joint encoders (`enc`)** | `200 Hz` (`2 ms + 0.5 ms` jit -> `>= 3 ms`), `100 Hz` (`3 ms + 0.5 ms` -> `>= 4 ms`), `50 Hz` (`3 ms`), `1 kHz` (`5, 10 ms`) | **`>= 200 Hz`, `<= 5 ms` age** (`200 Hz/2 ms`: `5/5`, `walk` `1188.5±35.7 J`; `1 kHz/5 ms`: `5/5`, `walk` `1175.7±29.8 J`) | `50 Hz / 3 ms` raises `walk` to `1540.8±123.5 J` (`+441 J`). Split at `1 kHz/20 ms`: **`enc_in_joint` only** `walk` `1506.7±67.4 J` vs **`enc_in_bal` only** `1187.7±21.1 J` — joint-loop `dq` lag dominates |
| **Own sole loads (`load`)** | `80, 320, 1000 Hz` (`1 ms`); `1 kHz` (`5, 10, 20 ms`) | **`>= 320 Hz`, `<= 10 ms` age** (`320 Hz/1 ms`: `5/5` all 8 scenes, `step` `512.6 J`, `walk` `1103.8±30.1 J`; `1 kHz/10 ms`: `5/5`, `walk` `1064.2 J`) | `80 Hz` (`HX711`): `5/5` `push10..step`, `4/5` `walk` (`s2:Fg@w2@32.4s`, `1074.1±43.7 J`); `1 kHz / 20 ms`: `3/5` `walk` (`s1, s2` lift-gate timeout) |
| **Other-leg CAN (`can`)** | `50, 100, 200, 500 Hz` (`0 ms` extra age) | **`>= 200 Hz`** (`200 Hz`: `5/5`, `walk` `1104.2±8.3 J`); `100 Hz` usable (`20/20` `walk`, `1135.9±38.0 J`) | `50 Hz` (`20 ms` hold): `5/5` on 5 seeds (`1222.8±201.6 J`), `20/20` on 20 seeds (`1249.0±173.2 J`) — **5×** energy spread vs `ideal` (`34.4 J`) |
| **Motor command (`cmd`, 12-bit PCA9685)** | `1 kHz` (`1, 2, 5, 10 ms`, `quant=4096`); `200 Hz` (`2 ms`, `quant=4096`) | **`>= 1 kHz`, `<= 2 ms` age** (`1 kHz/2 ms`: `5/5`, `walk` `1196.1±75.0 J`, `onefoot` `564.6 J`) | **`1 kHz / 5 ms` fails `step` `2/5` and `walk` `2/5`** (`onefoot` `940.1 J`); `10 ms` fails `step`/`walk` `0/5`, `onefoot` `1/5`; `200 Hz` raises `walk` to `1534.0±85.3 J` |

- **Motor command timing assumptions (Point e)**: `PCA9685` ([NXP PCA9685 datasheet](https://www.nxp.com/docs/en/data-sheet/PCA9685.pdf)) provides `12-bit` (`4096`-step) PWM up to `1526 Hz` (`1 ms` frame at `1 kHz`) over `1 MHz` Fast-mode Plus I2C (`~0.5 ms` guess for 12 channels on one leg, `~1.2 ms` at `400 kHz`); `BTN7960B`/`BTS7960` ([Infineon BTN7960B datasheet](https://www.alldatasheet.com/datasheet-pdf/pdf/395014/INFINEON/BTN7960B.html)) switching delay is `< 10 µs` (negligible). Total command-path lag at `1 kHz` PWM + `1 MHz` I2C is therefore ~`1.5–2 ms`, right at the `2 ms` limit.

## Realistic combinations `(a)`–`(d)` (`5×2%` jitter, `Sg = 0` on all passes)

Exact `tools/sensor_sweep.py perpath` spec strings:
- **(a) Series as planned**: `imu:rate=400,age=0.004,jitter=0.0005;enc:rate=200,age=0.003,jitter=0.0005;load:rate=80,age=0.001;can:rate=50,age=0.002;cmd:rate=1000,age=0.002,quant=4096` (effective `imu >= 5 ms`, `enc >= 4 ms`)
- **(b) Encoders 200 Hz on 2nd core (`BNO085` 400 Hz, `0.5 ms` IMU jitter)**: `imu:rate=400,age=0.001,jitter=0.0005;enc:rate=200,age=0.002,jitter=0.0005;load:rate=1000,age=0.001;can:rate=200,age=0.002;cmd:rate=1000,age=0.002,quant=4096` (effective `imu >= 2 ms`, `enc >= 3 ms`)
- **(c) IMU on SPI at 1 kHz (`0.2 ms` IMU jitter)**: `imu:rate=1000,age=0.001,jitter=0.0002;enc:rate=200,age=0.002,jitter=0.0005;load:rate=1000,age=0.001;can:rate=200,age=0.002;cmd:rate=1000,age=0.002,quant=4096` (effective `imu >= 2 ms`, `enc >= 3 ms`; note `(b)` and `(c)` differ in both IMU rate and IMU jitter)
- **(d-80) `HX711` 80 SPS inside `(c)`**: `imu:rate=1000,age=0.001,jitter=0.0002;enc:rate=200,age=0.002,jitter=0.0005;load:rate=80,age=0.001;can:rate=200,age=0.002;cmd:rate=1000,age=0.002,quant=4096`
- **(d-320) 320 SPS ADC inside `(c)`**: `imu:rate=1000,age=0.001,jitter=0.0002;enc:rate=200,age=0.002,jitter=0.0005;load:rate=320,age=0.001;can:rate=200,age=0.002;cmd:rate=1000,age=0.002,quant=4096`

| Combination | `push40` (`5` seeds) | `step` (`5` seeds) | `walk` (`5` seeds) | `walk` (large sample, `Sg = 0`) |
| --- | --- | --- | --- | --- |
| **(a) Series as planned** | **`4/5`** (`59.3±3.1 J`, `s4` falls) | `5/5` (`587.7±16.8 J`) | **`4/5`** (`1672.0±131.9 J`, `s3:Fg@w3@46.1s`) | — |
| **(b) Encoders 200 Hz on 2nd core** (`400 Hz` IMU, `0.5 ms` jit) | `5/5` (`53.8±1.4 J`) | `5/5` (`588.1±30.7 J`) | — | **`34/40`** (`71–93%` Wilson, `1466.8±104.3 J`, Fisher `p = 0.026` vs `(c)`; fails `s10,15,27,30,31,35` `Fg@w2@33.7–35.2 s`) |
| **(c) IMU on SPI at 1 kHz** (`0.2 ms` jit) | `5/5` (`49.1±1.8 J`) | `5/5` (`592.8±25.4 J`) | `5/5` (`1465.9±146.4 J`) | **`40/40`** (`91–100%` Wilson; `0–19`: `1404.1±141.8 J`, `20–39`: `1385.7±96.2 J`; pooled **`1394.9±121.5 J`**, **+29%** vs `1085.5 J` `ideal` `0–19`) |
| **(d-80) `HX711` 80 SPS inside `(c)`** | `5/5` (`47.7±2.3 J`) | `5/5` (`542.0±19.0 J`) | — | **`33/40`** (`68–91%` Wilson, `1261.5±72.7 J`, Fisher `p = 0.012` vs `(c)`; fails `s15,16,20,25,31,36,38` `Fg`) |
| **(d-320) 320 SPS ADC inside `(c)`** | `5/5` (`49.0±2.0 J`) | `5/5` (`595.6±45.4 J`) | — | **`20/20`** (`84–100%` Wilson, `1348.1±100.7 J`, Fisher `p = 1` vs `(c)`) |

- With every other path at its `(c)` setting, a `400 Hz` IMU (with `0.5 ms` jitter) and an `80 SPS` load reading each lose walks that `(c)` does not (two comparisons, uncorrected Fisher `p = 0.026` and `0.012`; note `(b)` also has `0.5 ms` IMU jitter vs `0.2 ms` in `(c)`, so the comparison is `400 Hz` with that jitter, not rate alone). `320 Hz` load is not distinguishable from `1 kHz` at `20` seeds (`p = 1`).
- Even where `(c)` passes `40/40` on `walk`, its pooled mean energy (`1394.9 J`) is **+29%** above `ideal` (`1085.5 J`, seeds `0–19`).

## Candidate parts (provisional — noise, bias, 12-bit steps, and raw-IMU fusion unmodelled)

Because sensor noise, bias, `AS5600` 12-bit steps, and raw-IMU fusion lag/drift are not yet modelled, the parts below are **candidates**, not a purchase recommendation.

| Path | Planned part (`docs/04`, `05`, `07`) | Status in combination | Candidate property & parts (with datasheet links) |
| --- | --- | --- | --- |
| **Pelvis IMU** | `BNO085` (max `400 Hz`, I2C/SPI) | **Series `(a)`** `4/5` `push40`/`walk`; **`(b)`** (`400 Hz`, `0.5 ms` jit) `34/40` `walk` (`p = 0.026`) | Candidate: **`1 kHz` ODR over SPI** (`<= 2 ms` effective age), e.g., **TDK InvenSense `ICM-42688-P`** (SPI up to `24 MHz`, ODR up to `32 kHz`, already on BOM; [TDK product/datasheet](https://www.invensense.tdk.com/products/motion-tracking/6-axis/icm-42688-p/)) with ESP32 fusion (fusion lag/drift unmodelled) |
| **Joint encoders** | `AS5600` + `TCA9548A` (`200 Hz` I2C) | **Passes in `(c)`/`(d-320)` on 2nd core** (series `(a)` fails `push40`/`walk`) | Candidate: `200 Hz` (`<= 3 ms` effective age) on dedicated core/bus; 12-bit quantization unmodelled; SPI alternative: `AS5048A` (`docs/05`) |
| **Sole loads** | `HX711` (`80 SPS`) / `FSR 402` (`docs/07`, `05`) | **`(d-80)`** `33/40` `walk` (`p = 0.012`); **`(d-320)`** `20/20` (`p = 1`) | Candidate: **`>= 320 SPS` per sole** over **SPI** (or fast I2C), `>= 16-bit` with PGA: e.g., **TI `ADS131M04`** (4-ch simultaneous `24-bit`, SPI, up to `64 kSPS`; [TI ADS131M04](https://www.ti.com/product/ADS131M04)) or **TI `ADS1256`** (`24-bit` muxed SPI, up to `30 kSPS`; [TI ADS1256](https://www.ti.com/product/ADS1256)) |
| **Other-leg CAN** | `SN65HVD230` + `TWAI` (`50 Hz` planned) | **`200 Hz` passes in `(c)`/`(d-320)`** (`50 Hz` has `5×` `walk` energy spread) | Candidate: `1 Mbps` `TWAI` (`SN65HVD230`) at `200 Hz` (`2 ms` age); no hardware change |
| **Motor command** | `PCA9685` (`12-bit` I2C) + `BTN7960B`/`BTS7960` | **`1 kHz`, `<= 2 ms` passes in `(c)`/`(d-320)`** (`5 ms` single-path fails `step`/`walk` `2/5`) | Candidate: `1 kHz` PWM with `<= 2 ms` write+frame lag (`1 MHz` Fm+ I2C on `PCA9685`, or **ESP32-S3 native `MCPWM`/`LEDC`** for `< 0.1 ms` lag) |

## Proposed decision: `D-085 (proposed)`

Replace D-044's single `5 ms` uniform delay rule with per-path combination limits from `(c)` and `(d-320)` (single-path limits such as encoder `5 ms` or IMU `5 ms` are **not** budgets):
- **Pelvis IMU**: `1 kHz` at `2 ms` effective age (`0.2 ms` jitter).
- **Own sole loads**: `>= 320 Hz` (`1 ms` age).
- **Joint encoders**: `200 Hz` at `3 ms` effective age (on a dedicated core/bus).
- **Other-leg CAN**: `200 Hz` at `2 ms` age.
- **Motor command**: `1 kHz` at `2 ms` age (`12-bit` steps).

## Not yet

- Single-node balance loop driving both legs over CAN (would put the other leg's `cmd` across CAN, where `>= 5 ms` breaks `step`/`walk`).
- Unmodelled sensor effects: sensor noise and bias, `AS5600` 12-bit quantization steps (at `200 Hz`, one count is `~0.3 rad/s` of `dq`, and `dq` lag dominated the encoder split), and fusion lag/drift for a raw `ICM-42688-P` (where `BNO085` fuses internally).
- Real hardware loop timing and CAN bus contention measurements on ESP32-S3 boards.

## Next

- Review and accept `D-085 (proposed)` before ordering leg electronics (`SPI` pelvis IMU + `SPI` sole load ADC instead of `HX711`, and `1 MHz` I2C or native `MCPWM` for `BTN7960B`).
