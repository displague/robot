---
title: "Head IMU vestibular channel"
summary: "Added a head IMU (ICM-42688, head_imu site + quat/gyro/acc sensors) to export_mjcf, export_standin, sim_tendon and sensor_sweep. Exposing the channel leaves the baseline unchanged; feeding raw head-gyro rate directly into the balance loop hurts lateral wind (2/3 lc_fast and 1/3 fsr_fast vs 3/3) and adds ~22% energy during neck pitch."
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
- Sibling channel layout (`ai-embedded-dynamic-diversity`, `robot_tendon.py`): `head.qw..head.qz, head.wx..head.wz, head.ax..head.az` on the `imu` family (not started).

## With and without the head IMU (3 seeds, `sensor_sweep.py`)

Tested with `HEAD_IMU_GAIN = 0.0` (without) vs `0.02` (raw head gyro fed to the capture point) across seeds `0, 1, 2` on `lc_fast`, `fsr_fast`, and `fsr_bad`:

| Scene | Sensor case | `HEAD_IMU_GAIN = 0.00` (stands / tilt / energy) | `HEAD_IMU_GAIN = 0.02` (stands / tilt / energy) |
| --- | --- | --- | --- |
| `stool_look` (neck pitch 0.5 rad & back) | `lc_fast` | 3/3, 5.1 deg, 121.3 J | 3/3, 5.0 deg, 148.2 J |
| `stool_look` | `fsr_fast` | 3/3, 5.0 deg, 121.2 J | 3/3, 5.0 deg, 148.1 J |
| `stool_look` | `fsr_bad` | 3/3, 4.5 deg, 260.2 J | 3/3, 4.4 deg, 257.6 J |
| `sit45` (chair trunk swing) | `lc_fast` | 3/3, 4.9 deg, 1077.9 J | 3/3, 5.0 deg, 1107.2 J |
| `sit45` | `fsr_fast` | 3/3, 4.7 deg, 1078.3 J | 3/3, 4.7 deg, 1118.0 J |
| `sit45` | `fsr_bad` | 2/3, 33.2 deg, 1529.1 J | 2/3, 33.2 deg, 1520.0 J |
| `wind_head10` (10 m/s, 1.5 m/s gusts) | `lc_fast` | 1/3, 62.2 deg, 226.2 J | 1/3, 62.2 deg, 235.3 J |
| `wind_head10` | `fsr_fast` | 1/3, 62.2 deg, 223.9 J | 1/3, 62.2 deg, 238.5 J |
| `wind_head10` | `fsr_bad` | 1/3, 65.0 deg, 402.3 J | 0/3, 73.8 deg, 390.5 J |
| `wind_left10` (10 m/s, 1.5 m/s gusts) | `lc_fast` | 3/3, 5.4 deg, 410.4 J | 2/3, 37.6 deg, 725.5 J |
| `wind_left10` | `fsr_fast` | 3/3, 5.4 deg, 411.4 J | 1/3, 64.5 deg, 670.2 J |
| `wind_left10` | `fsr_bad` | 1/3, 64.1 deg, 765.9 J | 1/3, 60.7 deg, 718.3 J |

*(Note: `12 m/s` head wind with `1.5 m/s` gusts also falls `0/3` on `main`, so `wind_head10` is used above.)*

Raw head-gyro feedback (`0.02`) fights lateral wind lean (`wind_left10` drops from 3/3 to 1/3–2/3 on `lc_fast`/`fsr_fast`) and adds ~22% energy during intentional neck pitch (`stool_look`), because head angular rate includes neck motion relative to the trunk. `HEAD_IMU_GAIN` therefore stays `0.0` by default (D-083).

## Not yet

- Subtracting neck joint rates or fusing head IMU with vision in a learned policy (`robot_tendon.py`).

## Next

- Expose `head.qw..head.az` in `ai-embedded-dynamic-diversity` (`robot_tendon.py`) and evaluate a standing policy with head motion.
