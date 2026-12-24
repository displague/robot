# `sim_tendon_rs`

Zero-dependency Rust port of the core balance, step, walk, and sweep paths of `tools/sim_tendon.py` and `tools/step_sweep.py` using `libmujoco` C FFI (`src/mj_shim.c`) and `std::thread::scope` parallelism.

Python (`tools/sim_tendon.py`) remains the reference simulator, and `tools/regress.py` keeps using Python.

## Supported scope

- **Single scenarios (`--only`)**: `stand`, `push10`, `push20`, `push30`, `push40`, `shift`, `onefoot`, `step`, `walk`
- **Sweep (`--sweep`)**: `--scene step|walk`, `--lengths ...`, `--models base,stiff`, `--masses name=path,...`, `--jobs N`
- **Config keys**: `NOSLIP`, `FLOOR_MU`, `STEP_LEN`, `TP_B`, `TP_A`, `ROLL_KD`, `BAL_TAU`, `HEAD_IMU_GAIN`, `WALK_STEPS`

## Not covered (Python-only)

Any unsupported scene, sweep option, or config key is refused with a non-zero exit code rather than silently ignored:

- **Wind**: `WIND`, `WIND_GUST`, `WIND_DIR`, `wind` scenarios
- **Chairs / sit-to-stand**: `sit` / `chair` scenarios
- **Extra sensors**: only `head_imu_quat` / `head_imu_gyro` / `head_imu_acc`, joint/tendon positions, and sole contact forces are wired
- **Other scenarios & modes**: `sustained`, `1kg`, `squat`, `getup`, `duo`, and the full gauntlet
- **Experimental held-feet flags & other constants**: `CENTRE_LOAD_LOOP`, `STAGE_B_KEEP_DS`, `STAGE_B_VMAX`, and every other `sim_tendon` constant not listed under Supported scope above are refused with an error

## Build & test

```bash
cd tools/sim_tendon_rs
MUJOCO_PY_DIR=$(python3 -c "import mujoco, os; print(os.path.dirname(mujoco.__file__))") \
  cargo test --release -- --test-threads=4
```

Run `python3 tools/sim_tendon_rs/parity_check.py --fast` (or `cargo test --release`) whenever `tools/sim_tendon.py` changes to verify parity stays intact.
