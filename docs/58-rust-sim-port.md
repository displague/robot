# 58 — Rust port of `sim_tendon` and `step_sweep` (`tools/sim_tendon_rs`)

## Summary

`tools/sim_tendon_rs/` ports the core balance, `stand`, `push10..40`, `shift`, `onefoot`, `step`, `walk`, and parallel `step_sweep` paths of `tools/sim_tendon.py` and `tools/step_sweep.py` to Rust using `libmujoco` C FFI (`src/mj_shim.c`) and `std::thread::scope` parallelism. Python (`tools/sim_tendon.py`) remains the reference simulator, and `tools/regress.py` keeps using Python.

Unsupported scenes, sweep options, and config keys (`wind`, `sit`/`chair`, `sustained`, `1kg`, `squat`, `getup`, `duo`, extra sensors, and experimental `held-feet` flags) are documented in `tools/sim_tendon_rs/README.md` and refused with a non-zero exit code.

## Wall-clock timings (idle machine, `--jobs 6`, 7 mass sets × 2 models × 3 lengths × 3 configs = 126 runs each)

| Grid | Python (`step_sweep.py --one`, 6 workers) | Rust (`sim_tendon_rs --sweep --jobs 6`) | Speedup |
| --- | --- | --- | --- |
| `step` (`default`, `held`, `hard`) | `1938.07 s` (32m 18s) | `494.82 s` (8m 15s) | **3.92×** |
| `walk` (`default`, `held`, `hard`) | `4612.72 s` (76m 53s) | `1218.56 s` (20m 19s) | **3.79×** |

## Trajectory parity (`tools/sim_tendon_rs/parity_check.py`)

Largest per-step differences across the full run between Python and Rust:

| Scene | `NOSLIP` | Steps (Py / Rust) | `max |dqpos|` | `max |dload|` | `max |denergy|` |
| --- | --- | --- | --- | --- | --- |
| `stand` | `0` | `4000 / 4000` | `5.330e-03 rad/m` | `1.878e-01 N` | `5.649e-02 J` |
| `push30` | `0` | `4700 / 4700` | `4.674e-07 rad/m` | `1.291e-04 N` | `9.676e-06 J` |
| `step` | `0` | `46322 / 46036` | `1.873e+00 rad/m` | `1.177e+02 N` | `3.721e+01 J` |
| `walk` | `0` | `90180 / 89134` | `2.489e+00 rad/m` | `1.264e+02 N` | `5.063e+01 J` |
| `stand` | `5` | `4000 / 4000` | `4.623e-07 rad/m` | `5.939e-06 N` | `9.103e-06 J` |
| `push30` | `5` | `4700 / 4700` | `4.623e-07 rad/m` | `4.387e-05 N` | `9.103e-06 J` |
| `step` | `5` | `46667 / 46788` | `6.677e-01 rad/m` | `9.156e+01 N` | `1.556e+01 J` |
| `walk` | `5` | `90252 / 90403` | `1.112e+00 rad/m` | `1.022e+02 N` | `2.252e+01 J` |

On `stand` (`NOSLIP=5`) and `push30` (`NOSLIP=0, 5`), trajectories match to `~5e-7 rad/m`. In `step` and `walk`, identical foot-placement times and CoM errors match until a `~1e-7` rounding difference shifts a discrete `still`/lock gate by a few hundred ms, shifting subsequent step indices.

## 42-row grid parity (`default`, `held`: `NOSLIP=5`, `hard`: `NOSLIP=5 FLOOR_MU=0.4`)

| Grid | Python | Rust | Cell diffs | Outcome diffs |
| --- | --- | --- | --- | --- |
| `step` `default` | `42/42` | `42/42` | 5 | **0** (`±1 mm` on `775 0.110`, `stiff@775_layout 0.110`, `worm 0.110`) |
| `step` `held` | `42/42` | `41/42` | 9 | **1** (`stiff@775 0.110`: Py `S:+3,+4` vs Rust `F7:+3,-89`; 8 other cells `±1 mm`) |
| `step` `hard` | `36/42` | `37/42` | 23 | **7** (`base@775_small 0.090` `F4g->S`, `stiff@775_small 0.100` `F4g->S`, `stiff@775_small 0.110` `S->F4g`, `base@bldc_layout 0.110` `S->F7`, `stiff@bldc_layout 0.110` `F7->S`, `base@worm 0.110` `S->F4g`, `stiff@worm 0.110` `F4g->S`) |
| `walk` `default` | `40/42` | `39/42` | 15 | **2** (`stiff@775_layout 0.100`: Py `S` vs Rust `F7`; `stiff@775_layout 0.110`: Py `Fw2g` vs Rust `Fw3g`) |
| `walk` `held` | `25/42` | `24/42` | 35 | **17** (within Python's 3-run `24.67/42` scatter) |
| `walk` `hard` | `8/42` | `9/42` | 38 | **24** (chaotic; see perturbation check below) |

### Chaotic sensitivity on `walk/hard`

Re-running Python `walk/hard` with a `1e-12` perturbation to `qpos[0]` at `reset()` (`8` workers) changed the grid from `8/42` to `9/42` with **36 cell diffs (11 outcome diffs)** out of 42, confirming that `walk/hard` outcomes are sensitive to floating-point rounding at the `1e-12` level.
