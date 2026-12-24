---
title: "58 - A Rust port of the balance, step and walk simulation: same results, about 3.5 times faster (P-093)"
summary: "tools/sim_tendon_rs runs the stand, push, step and walk scenes and the 42-variant sweep about 3.5 times faster than Python and matches it in every cell of the default step, held step and default walk grids; two port bugs were found by comparing with a nudged Python run. Python stays the reference"
section: "Model fidelity"
---

# 58 - A Rust port of the balance, step and walk simulation: same results, about 3.5 times faster (P-093)

## Summary

`tools/sim_tendon_rs/` ports the core balance, `stand`, `push10..40`, `shift`, `onefoot`, `step`, `walk`, and parallel `step_sweep` paths of `tools/sim_tendon.py` and `tools/step_sweep.py` to Rust using `libmujoco` C FFI (`src/mj_shim.c`) and `std::thread::scope` parallelism. Python (`tools/sim_tendon.py`) remains the reference simulator, and `tools/regress.py` keeps using Python.

Unsupported scenes, sweep options, and config keys (`wind`, `sit`/`chair`, `sustained`, `1kg`, `squat`, `getup`, `duo`, extra sensors, `CENTRE_LOAD_LOOP`, `STAGE_B_KEEP_DS`, `STAGE_B_VMAX`, and every other unlisted `sim_tendon` constant) are documented in `tools/sim_tendon_rs/README.md` and refused with a non-zero exit code.

## Two port bugs found and fixed

Comparing Python-vs-Rust against Python-vs-nudged-Python (`qpos[0] += 1e-12` at `reset()`) on default `step` and `walk` showed nudged Python staying within `4.5e-7` over the whole run while Rust jumped at the first step of `place` (index 13413) and on `stand` (`5.3e-3`). Two port bugs were responsible: (1) `scenarios.rs` `place()` set `z = z_f + hover_h` on the first carry move instead of interpolating `a0[2] + (z_f + hover_h - a0[2]) * g`, and (2) `rig.rs` `reset()` ended with `md.forward()`, which Python's `reset()` does not call. Tightened `tools/sim_tendon_rs/parity_check.py --fast` (requiring equal step counts and `max |dqpos| < 1e-5` on `stand`, `push30`, `step`, and `walk` at `NOSLIP=0`) catches both: putting back the `reset()` `md.forward()` alone fails `stand` (`max |dqpos|=5.330e-03 >= 1e-5`), and putting back the `place()` `z` bug alone fails `step` (`46322` vs `46036` steps, `max |dqpos|=1.873e+00 >= 1e-5`).

## Wall-clock timings (`--jobs 6`, 7 mass sets × 2 models × 3 lengths × 3 configs = 126 runs each)

| Grid | Python (`step_sweep.py --one`, 6 workers, idle) | Rust (`sim_tendon_rs --sweep --jobs 6`, fixed build*) | Speedup |
| --- | --- | --- | --- |
| `step` (`default`, `held`, `hard`) | `1938.07 s` (32m 18s) | `563.67 s` (9m 24s) | **3.44×** |
| `walk` (`default`, `held`, `hard`) | `4612.72 s` (76m 53s) | `1298.43 s` (21m 38s) | **3.55×** |

\*The fixed-build Rust runs ran alongside 2 background test processes.

## Trajectory parity (`tools/sim_tendon_rs/parity_check.py`)

Largest per-step differences across the full run between Python and Rust:

| Scene | `NOSLIP` | Steps (Py / Rust) | `max |dqpos|` | `max |dload|` | `max |denergy|` |
| --- | --- | --- | --- | --- | --- |
| `stand` | `0` | `4000 / 4000` | `5.094e-08 rad/m` | `4.615e-07 N` | `6.797e-07 J` |
| `push30` | `0` | `4700 / 4700` | `3.622e-08 rad/m` | `5.528e-06 N` | `6.797e-07 J` |
| `step` | `0` | `46322 / 46322` | `3.498e-08 rad/m` | `9.934e-07 N` | `7.433e-07 J` |
| `walk` | `0` | `90180 / 90180` | `3.498e-08 rad/m` | `9.934e-07 N` | `7.433e-07 J` |
| `stand` | `5` | `4000 / 4000` | `9.262e-08 rad/m` | `1.274e-06 N` | `1.330e-06 J` |
| `push30` | `5` | `4700 / 4700` | `3.585e-08 rad/m` | `1.180e-06 N` | `6.655e-07 J` |
| `step` | `5` | `46667 / 46667` | `3.472e-08 rad/m` | `3.242e-06 N` | `1.089e-06 J` |
| `walk` | `5` | `90252 / 90254` | `3.110e-02 rad/m` | `1.582e+01 N` | `3.281e+00 J` |

All seven deterministic trajectories match to `3.5e-8`–`9.3e-8 rad/m`; `walk` at `NOSLIP=5` is rounding-sensitive (nudged Python also separates there).

## 42-row grid parity (`default`, `held`: `NOSLIP=5`, `hard`: `NOSLIP=5 FLOOR_MU=0.4`)

| Grid | Python | Rust | Rust vs Py (cells / outcomes) | Nudged Py (`+1e-12`) | Nudged Py vs Py (cells / outcomes) |
| --- | --- | --- | --- | --- | --- |
| `step` `default` | `42/42` | `42/42` | **0 / 0** | — | — |
| `step` `held` | `42/42` | `42/42` | **0 / 0** | — | — |
| `step` `hard` | `36/42` | `36/42` | **7 / 2** (`base@775 0.110` `S->F5/6g`, `stiff@bldc_layout 0.110` `F7->S`) | `36/42` | **6 / 2** (same 2 outcome rows: `base@775 0.110` `S->F5g`, `stiff@bldc_layout 0.110` `F7->S`) |
| `walk` `default` | `40/42` | `40/42` | **0 / 0** | — | — |
| `walk` `held` | `25/42` | `23/42` | **26 / 11** | `22/42` | **30 / 12** |
| `walk` `hard` | `8/42` | `8/42` | **38 / 12** | `9/42` | **36 / 11** |

Every differing row in `step/hard`, `walk/held`, and `walk/hard` occurs on grids where nudged Python (`qpos[0] += 1e-12`) produces comparable or larger cell/outcome differences (`6/2`, `30/12`, `36/11`), which is what rounding in a chaotic regime would give. It does not prove that no
smaller port difference is hidden in those three grids.

## Not yet

- The scenes and options listed as refused above, among them wind, the chair, the get-up and two robots.
- The option keys other than the defaults, `NOSLIP` and `FLOOR_MU` are compared on single runs only, not on a grid.
- Continuous integration does not build the port or run `parity_check.py`; the `tendon-sim` skill asks for it by hand
  when `tools/sim_tendon.py` changes.

## Next

- Use it for the repeated 42-variant sweeps a held-walk study needs (docs/57), and confirm the winner in Python.
