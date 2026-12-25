---
title: 62 - Sensor noise, quantization, INL, and IMU fusion limits (P-098, D-085 proposed)
summary: Opt-in noise, 12-bit quantization, INL, and 1 kHz gyro+accel fusion sweeps on PerPathSensedRig; no combined run walks reliably yet (16/20 at best); single-error limits are ~0.5 deg fixed tilt, 0.1-0.25 deg RMS drifting tilt and ~0.1 deg INL; both IMUs need calibration, and naive foot-derived position is unusable.
section: Simulation, balance and walking
---

# 62 - Sensor noise, quantization, INL, and IMU fusion limits

`docs/61` (`D-085` proposed) found per-path rate and age limits on noiseless sensors. This study adds opt-in sensor quantization, integral non-linearity (INL), load noise, pelvis tilt/heading errors, a `1 kHz` gyro+accel fusion filter, and naive stance-foot pelvis position reconstruction to `PerPathSensedRig` in `tools/sensor_sweep.py` (all off by default; noise-off `(c)` `walk` seed `0` reproduces `1302.3 J` identically). **No part is chosen here.**

## Datasheet figures and assumptions

| Sensor / parameter | Figure used | Source (document, table / section) | Notes |
| --- | --- | --- | --- |
| **`AS5600` resolution** | `12-bit` (`4096` counts, `0.0879°` / `0.001534 rad` step; `~0.307 rad/s` `dq` step at `200 Hz`) | ams `AS5600` Datasheet (`DS000365` v1-12, Sec. 5 Electrical & Magnetic Characteristics) | Quantize angle first, then difference for `dq` |
| **`AS5600` RMS noise & LPF** | `0.015°` RMS (`2.2 ms` slow filter `SF=00`), `0.043°` RMS (`286 µs` fast filter `SF=11`) | ams `AS5600` Datasheet (`DS000365` v1-12, Sec. 5 / Fig. Output Noise) | — |
| **`AS5600` INL** | `±1.0°` max (`0.1°`, `0.25°`, `0.5°`, `1.0°` swept) | ams `AS5600` Datasheet (`DS000365` v1-12, Sec. 5 System INL) | Modelled as fixed smooth `A * sin(q + phase)` per joint |
| **`BNO085` Game Rotation Vector** | `1.5°` static, `2.5°` dynamic, `0.5°/min` (`0.00833°/s`) heading drift, max `400 Hz` ODR | CEVA / Hillcrest `BNO080/BNO085` Datasheet (`1000-3927` Rev 1.15, Sec. 6.9 / Sensor Performance table) | 6-DOF (no magnetometer); 9-DOF Rotation Vector is `2.0°` static / `3.5°` dynamic at `400 Hz` |
| **`ICM-42688-P` noise & ZRO** | Gyro `2.8 mdps/√Hz` (`~0.0011 rad/s` @ `500 Hz` BW), accel `70 µg/√Hz` (`~0.015 m/s²`), uncal ZRO `±0.5 °/s` (`0.0087 rad/s`) | TDK InvenSense `ICM-42688-P` Datasheet (`DS-000347` Rev 1.7, Table 1 & Table 2) | Uncal accel bias `±25 mg` (`0.25 m/s²`) **assumption** from typical MEMS ZG tolerance |
| **Calibrated `ICM-42688-P` biases** | Gyro bias `0.05 °/s` (`0.000873 rad/s`), accel bias `3 mg` (`0.02943 m/s²`) | **Assumption** (post-rest-calibration residual) | Used with `1 kHz` Mahony/complementary filter (`kp_acc=1.0`) |
| **Sole load cells** | `1%` per-corner gain spread, `0.5 N` RMS white noise | **Assumption** (`docs/26` `loadcell` case; TI `ADS131M04`/`ADS1256` 24-bit ADC noise floor is negligible by comparison) | Applied at `320 Hz` (`1 ms` age) |
| **Drum/gear encoder (`phi`, `dphi`)** | Ideal in this study | `docs/04` / `docs/05` (motor Hall / magnetic encoder on N20/JGB37/775) | Leaves inner gear loop ideal |

## One-at-a-time findings (`5×2%` paired jitter, `Sg` separated)

- **Sole loads (`load:rate=320,gain=0.01,noise=0.5`)**: `5/5` on `push40` (`41.8±1.9 J`), `step` (`505.3±32.7 J`), and `walk` (`1086.0±33.0 J`).
- **Naive stance-foot pelvis position (`pos_from_foot=1`)**: at `1 kHz` encoders it passes `5/5` (`walk` `1047.2 J`), but with `200 Hz` encoders (`enc:rate=200`) it jumps `step` to `1000.5±50.1 J` (`4/5`) and `walk` to `2801.9±128.7 J` (`4/5`) because `1 kHz` `com_v` differentiation hits `5 ms` ZOH encoder staircases and stance-switch re-anchoring. **This naive estimator is not usable**; a proper leg-odometry + IMU estimator is `Next`.
- **`AS5600` (`enc:rate=200`)**: `12-bit` quantization alone passes `5/5` (`push40` `52.6±1.6 J`, `step` `596.9±9.4 J`, `walk` `1350.2±32.3 J`), whereas uncalibrated `±1.0°` INL alone drops `push40` to `4/5`, `step` to `1/5` (`Sg=4`), and `walk` to `1/5` (`Sg=2`, `Fg=2`).
- **Uncalibrated IMUs**: `BNO085` Game Rotation Vector tilt (`0.8°` bias + `1.2°` OU + `0.2°` white + `0.5°/min` yaw drift, `400 Hz`) fails `step` and `walk` `0/5` across `tau = 0.5, 1.0, 2.0 s` (`push40` `1/5..3/5`). Uncalibrated `ICM-42688-P` `1 kHz` fusion (`±0.5 °/s` ZRO, `±25 mg` accel bias) fails `walk` `0/5` across `kp_acc = 0.5, 1.0, 2.0` (`~1.5°` tilt from `25 mg` accel bias alone).

## Threshold sweeps on `(c)` + `320 Hz` load (`5×2%` jitter, `Sg` separated)

Base spec: `imu:rate=1000,age=0.001,jitter=0.0002;enc:rate=200,age=0.002,jitter=0.0005;load:rate=320,age=0.001;can:rate=200,age=0.002;cmd:rate=1000,age=0.002,quant=4096`.

| Sweep | Level | `push40` | `step` | `walk` |
| --- | --- | --- | --- | --- |
| **1. Fixed tilt error** (`bias_fixed=1`, random dir) | `0.1°` | — | `5/5` (`594.1±51.2 J`) | `5/5` (`1365.7±59.6 J`) |
| | `0.25°` | — | `5/5` (`582.0±34.7 J`) | `4/5` (`1355.1±54.2 J`, `s0:Fg@w2@34.2s`) |
| | **`0.5°`** | `5/5` (`52.4±5.0 J`) | `5/5` (`586.2±41.3 J`) | **`5/5`** (`1474.4±143.8 J`) |
| | **`1.0°`** | `4/5` (`55.8±6.7 J`) | **`3/5`** (`Sg=1`, `601.1 J`) | **`3/5`** (`Sg=1`, `1407.1 J`) |
| **2. Slow tilt error** (`tau = 1.0 s` OU) | **`0.1°` RMS** | `5/5` (`49.4±1.7 J`) | `5/5` (`613.7±57.3 J`) | **`5/5`** (`1531.3±139.7 J`) |
| | **`0.25°` RMS** | `5/5` (`51.0±2.1 J`) | **`4/5`** (`640.1±34.0 J`) | **`4/5`** (`1508.8±69.4 J`) |
| | `0.5°` RMS | — | `2/5` (`822.9±74.8 J`) | `1/5` (`2124.5 J`) |
| **2b. Smooth tilt error** (`tilt_smooth_deg`, same RMS and `~1 s` correlation, finite rate) | `0.25°` RMS | — | — | **`5/5`** (`1455.1 J`) |
| | `0.5°` RMS | — | — | `3/5` (`1622.5 J`, `s2:Fg@w2@31.5s`, `s4:F@7@85.6s`) |
| **3. Fixed INL** (`bits=12`, `inl_fixed=1`) | **`0.1°`** | `4/5` (`55.6±2.5 J`, `s1:F@-@4.3s`) | `4/5` (`635.0±23.4 J`) | **`5/5`** (`1618.9±98.4 J`) |
| | `0.25°` | — | `4/5` (`Sg=1`, `693.4±68.2 J`) | `4/5` (`Sg=1`, `1792.4±150.9 J`) |
| | **`0.5°`** | `2/5` (`56.8±5.1 J`) | `2/5` (`706.4±88.7 J`) | **`0/5`** |
| **4. Calibrated `ICM-42688-P` fusion** (`0.05°/s`, `3 mg`, `kp_acc=1.0`) | — | — | `5/5` (`650.2±46.1 J`) | `3/5` (`1839.2±114.8 J`, `s1, s4:Fg`) |

The OU error in sweep 2 is not smooth: sampled at `1 kHz`, its step-to-step change is `~4.5 °/s` RMS for a `0.1°` RMS
error, and the controller differentiates the centre of mass at `1 kHz`, so part of what sweep 2 measures is velocity
noise. Sweep 2b repeats it with a differentiable error. It does better at both levels, but `5` seeds cannot show that
the difference is real. A real IMU's drift lies somewhere between the two.

## Combined `20`-seed `walk` runs (`load` `320 Hz` `1%`+`0.5 N`, `enc` `200 Hz` `12-bit`+`0.1°` INL, `can` `200 Hz`, `cmd` `1 kHz` `2 ms`)

| Run | IMU config | `walk` (`20` seeds `0..19`, `Sg = 0`) | Failures |
| --- | --- | --- | --- |
| **(i) Calibrated `ICM-42688-P` fusion** | `1 kHz` SPI (`2 ms` eff), `fusion=1`, `0.05°/s` gyro, `3 mg` accel, `kp_acc=1.0` | **`13/20`** (`2000.7±230.7 J`) | `7` `Fg` lift-gate timeouts (`s3,4,5,13,17,18,19`) |
| **(ii) `BNO085` `400 Hz` @ `0.1°` slow tilt** | `400 Hz` (`0.5 ms` jit), `0.1°` RMS OU (`tau=1.0 s`) | **`16/20`** (`1630.0±111.7 J`) | `2` falls (`s4, s8 @ 81–86 s`), `2` `Fg` (`s5, s12`) |

## Conclusions and `D-085 (proposed)` amendment

0. **No combination with noise walks reliably yet.** Without noise (`docs/61`), `(i)`'s rates give `20/20` and `(ii)`'s
   `400 Hz` IMU gives `34/40` (at `1 kHz` load). With noise they give `13/20` and `16/20`: `(i)` loses walks to noise, while
   `(ii)` is not distinguishable from its slower rate alone, at an optimistic `0.1°`. The limits below are for one error at a time: necessary, not shown to be sufficient.
1. **Tolerated tilt error**: `~0.5°` fixed bias (`1.0°` breaks `step`/`walk`), and `0.1–0.25°` RMS drifting (`~1 s`) error
   depending on how smooth it is; `0.5°` RMS drifting fails either way.
2. **Tolerated encoder INL**: `12-bit` quantization passes `5/5` alone, but uncalibrated `±1.0°` INL fails `1/5`; INL must be calibrated to `~0.1°` or better (`0.5°` fails `walk` `0/5`). At `0.1°`, `walk` is `5/5` but `step` and `push40` are each `4/5`, so `0.1°` is the edge, not a margin.
3. **Both IMUs need calibration**: uncalibrated `BNO085` (`1.5°`/`2.5°`) and uncalibrated `ICM-42688-P` (`±0.5°/s`, `±25 mg`) fail `walk` `0/5`; even with assumed `0.05°/s` + `3 mg` calibration and `kp_acc=1.0`, combined `walk` is `13/20` (`(i)`), vs `16/20` for `BNO085` `400 Hz` at an optimistic `0.1°` RMS (`(ii)`). The two runs differ in more than the part and `13/20` against `16/20` is within chance, so this does not favour either part.
4. **Position/velocity estimator missing**: `pos_from_foot` naive differentiation at `200 Hz` is unusable (`2801.9 J`); every other run here takes pelvis position from the simulation. A leg-odometry + IMU state estimator is required.

## Not yet / Next

- Leg-odometry + IMU pelvis position/velocity estimator (fusing joint rates with IMU accel/gyro without `5 ms` ZOH velocity spikes).
- Accel-gated EKF/Madgwick fusion for `ICM-42688-P` (rejecting walking linear accelerations rather than fixed `kp_acc=1.0`) and `AS5600` per-joint INL LUT calibration.
- Inner motor/gear encoder (`phi`, `dphi`) quantization/noise.
