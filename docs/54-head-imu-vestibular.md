---
title: "Head IMU vestibular channel"
summary: "Added a head IMU (ICM-42688, head_imu site + quat/gyro/acc sensors) to export_mjcf, export_standin, sim_tendon and sensor_sweep. Exposing the channel leaves the baseline unchanged; feeding raw head-gyro rate directly into the balance loop hurts lateral wind (1/3 to 2/3 vs 3/3) and adds 18% energy during neck pitch."
section: "Simulation, balance and walking"
---

# Head IMU vestibular channel

`docs/42-senses.md` (item 1) proposed adding an ICM-42688 IMU in the head next to the pelvis BNO085, modelling it with `docs/26-model-fidelity.md`'s delay, bias and noise, and testing whether the balance loop stands better with it while the head moves.

## Model and BOM

- `tools/export_mjcf.py`: added `HEAD_IMU_POS = (0.0, 0.0, 0.05)` m in the head frame, `<site name="head_imu"/>` on `head`, and `<sensor>` entries `head_imu_quat`, `head_imu_gyro`, `head_imu_acc`.
- `tools/export_standin.py`: added `<site name="head_imu"/>`, `head_imu_gyro`, and `head_imu_acc` alongside the existing `head_quat` sensor without reordering existing actuators or sensors.
- `tools/sim_tendon.py`: `Rig.head_imu()` returns `(quat_4, gyro_3, acc_3)` in the head frame; `HEAD_IMU_GAIN` (default `0.0`) optionally feeds head angular rate into the capture point.
- `tools/sensor_sweep.py`: `SensedRig.head_imu()` delays, biases (`head_gyro_bias`, `head_acc_bias`), and adds white noise (`head_gyro_noise`, `head_acc_noise`) to the head IMU at the loop `rate`.
- `docs/05-bom-estimate.md`: updated the ICM-42688-P breakout count from 3 to 4 (torso, head, and two feet; covered by the 4-pack GY-601N1 already listed).
- Sibling channel layout (`ai-embedded-dynamic-diversity`, `robot_tendon.py`): `head.qw..head.qz, head.wx..head.wz, head.ax..head.az` on the `imu` family (sibling PR pending).

## With and without the head IMU (3 seeds, `sensor_sweep.py`)

Tested with `HEAD_IMU_GAIN = 0.0` (without) vs `0.02` (raw head gyro fed to the capture point) across seeds `0, 1, 2` on `lc_fast`, `fsr_fast`, and `fsr_bad`:

| Scene | Sensor case | `HEAD_IMU_GAIN = 0.00` (stands / tilt / energy) | `HEAD_IMU_GAIN = 0.02` (stands / tilt / energy) |
| --- | --- | --- | --- |
| `stool_look` (neck pitch 0.5 rad & back) | `lc_fast` | 3/3, 5.0 deg, 119.5 J | 3/3, 4.9 deg, 140.8 J |
| `stool_look` | `fsr_fast` | 3/3, 5.0 deg, 119.4 J | 3/3, 4.9 deg, 141.1 J |
| `stool_look` | `fsr_bad` | 3/3, 5.2 deg, 259.6 J | 3/3, 5.1 deg, 261.2 J |
| `sit45` (chair trunk swing) | `lc_fast` | 3/3, 4.8 deg, 1053.2 J | 3/3, 5.0 deg, 1050.9 J |
| `sit45` | `fsr_fast` | 3/3, 4.8 deg, 1056.5 J | 3/3, 4.7 deg, 1057.1 J |
| `sit45` | `fsr_bad` | 3/3, 5.1 deg, 1291.2 J | 3/3, 4.9 deg, 1314.6 J |
| `wind_head12` (12 m/s, 1.5 m/s gusts) | `lc_fast` | 0/3, 87.9 deg, 280.2 J | 0/3, 87.9 deg, 285.3 J |
| `wind_head12` | `fsr_fast` | 0/3, 87.9 deg, 278.6 J | 0/3, 87.9 deg, 282.8 J |
| `wind_head12` | `fsr_bad` | 0/3, 87.9 deg, 394.6 J | 0/3, 87.9 deg, 350.7 J |
| `wind_left10` (10 m/s, 1.5 m/s gusts) | `lc_fast` | 3/3, 5.2 deg, 413.5 J | 2/3, 33.1 deg, 549.4 J |
| `wind_left10` | `fsr_fast` | 3/3, 5.3 deg, 414.1 J | 1/3, 64.4 deg, 694.5 J |
| `wind_left10` | `fsr_bad` | 3/3, 5.3 deg, 635.2 J | 2/3, 36.9 deg, 686.4 J |

Raw head-gyro feedback (`0.02`) fights lateral wind lean (`wind_left10` drops from 3/3 to 1/3–2/3) and adds 18% energy during intentional neck pitch (`stool_look`), because head angular rate includes neck motion relative to the trunk. `HEAD_IMU_GAIN` therefore stays `0.0` by default (D-082).

## Not yet

- Subtracting neck joint rates or fusing head IMU with vision in a learned policy (`robot_tendon.py`).

## Next

- Expose `head.qw..head.az` in `ai-embedded-dynamic-diversity` (`robot_tendon.py`) and evaluate a standing policy with head motion.
