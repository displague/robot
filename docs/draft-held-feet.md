# Held-feet transfer and centring plan (`step-on-held-feet`)

Status: **Plan only** (baseline, traces, and control-law proposal before code changes; `NOSLIP` default, `sim/robot.xml`, and teacher data unchanged).

## Open draft overlap

- **PR #6** (`feat/head-imu-vestibular-channel`) and **PR #7** (`feat/walk-in-wind`) both edit `tools/sim_tendon.py`; PR #7 also touches `transfer_plan` gating for wind.
- PRs #1–#5 and #8 do not touch `tools/sim_tendon.py`.

## Baseline grids (42 variants each: 7 mass sets × 2 models × 3 step lengths)

Each row was run per mass set (`20kg=`, `775=sim/masses/rollup_775.json`, `775_layout=sim/masses/rollup_775_layout.json`, `775_small=sim/masses/rollup_775_small.json`, `bldc=sim/masses/rollup_bldc.json`, `bldc_layout=sim/masses/rollup_bldc_layout.json`, `worm=sim/masses/rollup_worm.json`) with:

```bash
python tools/step_sweep.py --scene <step|walk> --masses <name=path> "<cfg>"
```

where `<cfg>` is `"default: "`, `"held: NOSLIP=5"`, or `"hard: NOSLIP=5 FLOOR_MU=0.4"`, `--models base,stiff`, `--lengths 0.09,0.10,0.11` (6 jobs per invocation).

### Totals vs task numbers

| Scene | Config | Measured | Task / `docs/25` | Why it differs |
| --- | --- | --- | --- | --- |
| `step` | `default` | **42/42** | 42/42 | Matches |
| `step` | `held` (`NOSLIP=5`) | **42/42** | 23/42 → 40/42 | `TP_PRESS_FROM_LANDED=True` and `TP_SETTLE="load"` are now on by default (D-064) |
| `step` | `hard` (`NOSLIP=5 FLOOR_MU=0.4`) | **36/42** | 40/42 | D-064 defaults + 7-mass grid includes `775_small`, `bldc`, `bldc_layout` |
| `walk` | `default` | **40/42** | 42/42 | `775_layout` at `0.110 m` fails `Fw2g` on current `main` |
| `walk` | `held` (`NOSLIP=5`) | **25/42** | 16/42 → 23/42 | Within P-045 scatter (`11–24`) on current `main` |
| `walk` | `hard` (`NOSLIP=5 FLOOR_MU=0.4`) | **8/42** | 13/42 | 7-mass grid (`775_layout`, `775_small`, `bldc`, `worm` all `0/6`) |

### Per-row baseline results (`base` 0.090/0.100/0.110, then `stiff` 0.090/0.100/0.110)

**`step` — `default` (42/42):**
- `20kg` (6/6, worst 3 mm): `S:+3,+3  S:+3,+3  S:+3,+2  S:+3,+3  S:+3,+3  S:+3,+2`
- `775` (6/6, worst 3 mm): `S:+1,+3  S:+1,+3  S:+2,+3  S:+1,+3  S:+1,+3  S:+2,+3`
- `775_layout` (6/6, worst 5 mm): `S:+3,+4  S:+3,+5  S:+3,+4  S:+3,+4  S:+3,+5  S:+3,+4`
- `775_small` (6/6, worst 3 mm): `S:+1,+3  S:+1,+3  S:+1,+3  S:+1,+3  S:+1,+3  S:+1,+3`
- `bldc` (6/6, worst 3 mm): `S:+2,+3  S:+2,+3  S:+2,+3  S:+2,+3  S:+2,+3  S:+2,+3`
- `bldc_layout` (6/6, worst 4 mm): `S:+3,+3  S:+4,+3  S:+4,+3  S:+3,+3  S:+4,+3  S:+4,+3`
- `worm` (6/6, worst 3 mm): `S:+1,+3  S:+1,+3  S:+2,+3  S:+1,+3  S:+1,+3  S:+2,+3`

**`step` — `held` (`NOSLIP=5`, 42/42):**
- `20kg` (6/6, worst 3 mm): `S:+3,+3  S:+3,+2  S:+3,+3  S:+3,+3  S:+3,+2  S:+3,+3`
- `775` (6/6, worst 4 mm): `S:+2,+3  S:+2,+4  S:+3,+4  S:+2,+4  S:+2,+4  S:+3,+4`
- `775_layout` (6/6, worst 6 mm): `S:+3,+5  S:+3,+5  S:+3,+6  S:+3,+5  S:+3,+6  S:+3,+6`
- `775_small` (6/6, worst 4 mm): `S:+2,+3  S:+2,+3  S:+2,+4  S:+2,+3  S:+2,+3  S:+2,+4`
- `bldc` (6/6, worst 3 mm): `S:+2,+2  S:+3,+2  S:+2,+3  S:+2,+3  S:+3,+3  S:+2,+3`
- `bldc_layout` (6/6, worst 4 mm): `S:+3,+3  S:+3,+4  S:+4,+4  S:+3,+3  S:+3,+3  S:+4,+4`
- `worm` (6/6, worst 4 mm): `S:+2,+4  S:+2,+3  S:+2,+4  S:+2,+4  S:+2,+3  S:+2,+4`

**`step` — `hard` (`NOSLIP=5 FLOOR_MU=0.4`, 36/42):**
- `20kg` (6/6, worst 2 mm): `S:+2,+2  S:+2,+2  S:+2,+2  S:+2,+2  S:+2,+2  S:+2,+2`
- `775` (6/6, worst 6 mm): `S:+5,+1  S:+5,+4  S:+6,+4  S:+5,+3  S:+5,+4  S:+6,+4`
- `775_layout` (6/6, worst 8 mm): `S:+7,+3  S:+7,+3  S:+8,+4  S:+7,+1  S:+7,+3  S:+8,+4`
- `775_small` (4/6, worst 6 mm): `F4g:+5,-130  S:+5,+1  S:+6,+4  S:+5,+3  F4g:+5,-74  S:+6,+4`
- `bldc` (4/6, worst 3 mm): `S:+2,+3  S:+2,+2  S:+2,+2  S:+3,+3  F7:+3,+2  F7:+3,+2`
- `bldc_layout` (5/6, worst 3 mm): `S:+3,+3  S:+3,+2  S:+3,+3  S:+3,+3  S:+3,+3  F7:+3,+3`
- `worm` (5/6, worst 6 mm): `S:+5,+3  S:+5,+1  S:+6,+4  S:+5,+3  S:+5,+4  F4g:+5,+94`

**`walk` — `default` (40/42):**
- `20kg` (6/6, worst 3 mm): `S:+3,+2,+2,+2,+2  S:+3,+2,+2,+2,+2  S:+3,+3,+3,+3,+2  S:+3,+2,+2,+2,+2  S:+3,+3,+2,+2,+2  S:+3,+3,+3,+3,+2`
- `775` (6/6, worst 5 mm): `S:+1,+4,+4,+4,+3  S:+1,+4,+4,+4,+3  S:+2,+4,+4,+5,+4  S:+1,+4,+4,+4,+3  S:+1,+4,+4,+4,+3  S:+2,+4,+4,+4,+4`
- `775_layout` (4/6, worst 5 mm): `S:+3,+5,+5,+5,+4  S:+3,+5,+5,+5,+4  Fw2g:+3,-5,+5,-188,-15  S:+3,+5,+5,+5,+4  S:+3,+5,+5,+5,+3  Fw2g:+3,-4,+4,-187,-12`
- `775_small` (6/6, worst 5 mm): `S:+1,+4,+4,+4,+3  S:+1,+4,+4,+4,+3  S:+1,+4,+5,+4,+3  S:+1,+4,+4,+4,+3  S:+1,+4,+4,+4,+3  S:+1,+4,+5,+4,+3`
- `bldc` (6/6, worst 4 mm): `S:+2,+3,+3,+3,+2  S:+2,+3,+3,+3,+2  S:+2,+3,+4,+4,+2  S:+2,+3,+3,+3,+2  S:+2,+3,+3,+3,+2  S:+2,+3,+4,+4,+2`
- `bldc_layout` (6/6, worst 4 mm): `S:+3,+3,+3,+3,+3  S:+4,+4,+4,+3,+2  S:+4,+4,+4,+4,+3  S:+3,+3,+3,+3,+3  S:+4,+4,+4,+3,+2  S:+4,+4,+4,+4,+3`
- `worm` (6/6, worst 5 mm): `S:+1,+4,+4,+3,+3  S:+1,+4,+4,+3,+4  S:+2,+4,+5,+5,+3  S:+1,+4,+4,+4,+3  S:+1,+4,+4,+3,+4  S:+2,+4,+5,+5,+3`

**`walk` — `held` (`NOSLIP=5`, 25/42):**
- `20kg` (6/6, worst 4 mm): `S:+3,+3,+3,+3,+3  S:+3,+3,+3,+3,+3  S:+3,+3,+3,+3,+2  S:+3,+3,+3,+3,+3  S:+3,+3,+3,+3,+2  S:+3,+4,+3,+3,+3`
- `775` (2/6, worst 6 mm): `Fw3g:+2,+4,+4,-197,+47  S:+2,+6,+4,+4,+3  Fw3g:+3,+5,+4,-108,+1  Fw3g:+2,+5,+4,-203,+44  S:+2,+6,+4,+5,+5  Fw3g:+3,+5,+4,-1,-68`
- `775_layout` (3/6, worst 8 mm): `Fw3g:+3,+6,+5,-206,+73  Fw4g:+3,+7,+7,+6,+0  S:+3,+8,+6,+6,+2  Fw2g:+3,+6,+2,-141,-13  S:+3,+7,+7,+2,+6  S:+3,+7,-1,+6,+4`
- `775_small` (3/6, worst 5 mm): `S:+2,+4,+4,+4,+3  Fw2g:+2,+4,-215,+0,-116  S:+2,+5,+4,+5,+3  Fw3g:+2,+4,+3,-190,+46  Fw2g:+2,+4,-215,+0,-116  S:+2,+5,+4,+4,+2`
- `bldc` (4/6, worst 4 mm): `S:+2,+3,+3,+3,+2  Fw2g:+3,+3,-207,+0,-117  Fw3g:+2,+4,+4,-227,+49  S:+2,+3,+3,+3,+2  S:+3,+3,+4,+4,+2  S:+2,+4,+4,+4,+3`
- `bldc_layout` (4/6, worst 6 mm): `S:+3,+4,+4,+4,+3  S:+3,+5,+5,+4,+3  S:+4,+6,+4,+5,+3  S:+3,+4,+4,+4,+3  Fw3g:+3,+4,+4,-210,+51  Fw2g:+4,+6,+0,-181,+66`
- `worm` (3/6, worst 4 mm): `Fw3g:+2,+4,+5,-206,+46  S:+2,+4,+4,+4,+3  Fw3g:+2,+6,+4,-1,-85  S:+2,+4,+4,+4,+4  S:+2,+4,+4,+4,+3  Fw3g:+2,+6,+5,-1,-83`

**`walk` — `hard` (`NOSLIP=5 FLOOR_MU=0.4`, 8/42):**
- `20kg` (4/6, worst 4 mm): `S:+2,+2,+2,+2,+2  S:+2,+2,+2,+2,+2  S:+2,+4,+2,+4,+2  S:+2,+2,+2,+2,+2  F7:+2,+2,+3,+2,+2  Fw3g:+2,+6,+6,+0,-65`
- `775` (1/6, worst 5 mm): `F7:+5,+5,+4,+4,+4  Fw3g:+5,+3,+2,+0,+1  Fw2g:+6,+9,-105,-83,+1  Fw2g:+5,+4,-1,-23,+1  S:+5,+2,+5,+5,+1  Fw3g:+6,+9,+5,+1,-69`
- `775_layout` (0/6): `Fw3g:+7,-2,+5,-1,-62  Fw2g:+7,-2,+0,-157,-7  Fw3g:+8,+6,+10,+24,-91  Fw2g:+7,-2,-1,-157,-4  Fw2g:+7,-1,+0,-127,-3  Fw2g:+8,-4,-43,-167,+5`
- `775_small` (0/6): `F4g:+5,-221,+24,-187,+52  Fw3g:+5,+2,+5,-204,+35  Fw2g:+6,+6,-22,-189,+4  Fw2g:+5,+1,+0,-12,+29  F4g:+5,-152,+6,-182,-152  Fw3g:+6,+4,+5,-1,-82`
- `bldc` (0/6): `Fw4:+2,+3,+3,+4,+0  Fw2g:+2,+4,-210,-1,-117  Fw3g:+2,+7,+6,+20,-79  Fw2g:+3,+3,-1,-161,-6  Fw3g:+3,+3,+3,+0,-65  Fw2g:+3,+1,-72,-134,+8`
- `bldc_layout` (3/6, worst 5 mm): `Fw3g:+3,+3,+3,-4,-80  S:+3,+4,+4,+3,+3  Fw3g:+3,+5,+5,+2,-78  S:+3,+3,+3,+3,+3  Fw3g:+3,+4,+4,+1,+0  S:+3,+4,+2,+5,+3`
- `worm` (0/6): `Fw3g:+5,+3,+4,-1,-57  Fw4g:+5,+3,+5,+5,+81  Fw2g:+6,+9,-216,-1,-126  Fw2g:+5,+3,+0,-81,+4  Fw2g:+5,+4,+0,-146,-3  F4g:+5,-2,-149,-1,-124`

## Traces of failing rows (`tools/step_trace.py`)

### 1. `F4g` (`step`, `hard`: `base@775_small`, `STEP_LEN=0.09`, `NOSLIP=5 FLOOR_MU=0.4`)

- `t=15.12 s`: `R` placed 97 mm ahead (`ankle R (-93, -95, 60)`).
- `t=15.20..18.00 s` (`TP_SETTLE="load"`): `R` load bounces `29 -> 0 -> 25 -> 0 -> 162 -> 6 -> 44 -> 0 N` while `R` ankle drifts to `(-134, -57, 62)`. The `TP_SETTLE` gate (`load > LAND_LOAD*W` and `|v| < 0.02` for `0.3 s`) never clears and times out at `3.0 s`.
- `t=18.20..23.60 s` (stage A + B): at `t=23.60`, `loads = 86/195 N`, `e = (18, 6) mm`, `v = (-70, 10) mm/s`.
- `t=23.80 s`: trailing foot `L` unloads to `0/266 N` (`z=66 mm`) **before** the lift gate (`load < 0.1*W and |e_x| < 10 mm and |v_x| < 20 mm/s`) clears (`e_x=7`, `v_x=-80`). Because `L` load drops below `GROUND_LOAD*W` while `r.swing` is still `None`, `soles()` marks `L` ungrounded (`single = True`), `SWING_CLEAR` abducts `L`, and the CoM shoots past `R` (`e_x = -12 -> -144 -> -904 mm`, `pelvis roll -> 180 deg`).
- `t=34.12 s`: `transfer done: loads 56/0 N, NOT released`, followed by `lift gate timed out` and fall (`t=63.4 s`).

### 2. `Fw3g` (`walk`, `held`: `base@775`, `STEP_LEN=0.09`, `NOSLIP=5`)

- `w2 transfer` (`t=30.00..39.90 s`) also hits the `3.0 s` `TP_SETTLE` timeout (`loads 14..26 N`), then recovers during stage A+B.
- `w3 transfer` (`t=44.50..59.50 s`): `R` lands at `t=44.09 s` (`(-92, -278, 65)`). During `TP_SETTLE`, `R` load stays `0..27 N` (one spike `97 N` at `46.00`) while the single-support loop shifts `ankle R x` from `-92` to `-83 mm`; `TP_SETTLE` times out at `t=47.50 s` (`load 7 N`).
- At `t=52.50 s`, `loads = 22/237 N`, `e_x = 23 mm`, `v_x = -24 mm/s`; at `t=53.00 s`, `L` unloads to `0/269 N` (`z=66 mm`) with `released=False`, triggering the same uncommanded single-support collapse (`e_x -> -919 mm`, `lift gate timed out`).

### 3. `F7` (`step`, `hard`: `stiff@bldc`, `STEP_LEN=0.10`, `NOSLIP=5 FLOOR_MU=0.4`)

- `transfer_plan` completes cleanly at `t=25.44 s` (`loads 0/197 N, released`). `L` lands at `t=29.66 s`.
- `7 centre` (`t=29.80..45.70 s`): `centre_plan` has **no load loop**; it ramps `press` open-loop from `r0` to `REACH_0` over `1.0 s` and waits up to `3.0 s` for `load > 0.15*W`. `L` carries only `0..21 N` (`< 29.4 N`), so `centre_plan` times out at `t=32.8 s` and shifts `weight` to `(0.5, 0.5)` with `L` still carrying `5..15 N` vs `182..191 N` on `R`.
- When both knees straighten (`t=40.70..41.30 s`), `L` loses contact (`0 N` at `t=41.50`), `R` slides on `FLOOR_MU=0.4` (`-118 -> -97 mm`), and the robot falls in phase 7 (`t=45.7 s`).

## Cause

Two gaps in the current transfer and centring controllers:
1. **Unregulated landing load & lateral CoM coupling (`F4g`, `Fw3g`)**: `TP_SETTLE` only integrates `press` toward `LAND_LOAD` without holding the lateral CoM over the stance foot (`weight` stays near `(1, 0)` / `(0, 1)`, `restore_rolls` is blocked below `0.3*W`), so the landed foot bounces below `GROUND_LOAD` and leaves the balance loop in single support. Then stage B shifts `weight` to `(0, 1)` open-loop, unloading the trailing foot to `0 N` before `|e_x|` and `|v_x|` settle inside the lift gate.
2. **Open-loop `centre_plan` press (`F7`)**: `centre_plan` never regulates `press` on the landed foot's load, so on stiffer/lower-friction runs the landed foot carries `< 15 N` when both knees straighten and lifts off.

## Control-law plan (real-robot sensors only)

Sensors used (no simulator truth):
- **Foot vertical loads** (`r.cop()[1]`): sole corner load cells / calibrated FSRs (D-044).
- **CoM lateral offset and velocity** (`r._com_f[0]`, `r._com_v[0]` via `r.com_est()`): pelvis IMU + joint encoders + kinematics.
- **Joint angles & leg geometry**: joint encoders (`qpos`) + forward kinematics.

Proposed changes in `tools/sim_tendon.py`:
1. **Closed-loop `TP_SETTLE` load control with lateral CoM hold**:
   - During `TP_SETTLE`, keep `r.weight` on the stance foot (lateral CoM held over stance) while driving `press` with a proportional-integral load loop against `LAND_LOAD * m * g` (not stopping at a `0.3 s` timeout with `< LAND_LOAD`), and allow `restore_rolls` once `load > GROUND_LOAD * m * g` so the landed leg aligns with the parallelogram as soon as it is grounded.
2. **Closed-loop trailing-foot unload / stage-B CoM gate**:
   - In stage B, gate the weight-share ramp (and trailing-leg shortening) on `|e_x|` and `|v_x|` so the trailing foot is not driven to `0 N` while `|v_x|` is still high, and actively command the trailing leg's `reach` / `press` difference to unload the trailing foot to `< 0.1 * m * g` only after the leading foot carries `> 0.8 * m * g` and lateral CoM is settled (`|e_x| < 10 mm`, `|v_x| < 20 mm/s`).
3. **Closed-loop press in `centre_plan`**:
   - Replace the open-loop `1.0 s` press in `centre_plan` with the same `LAND_LOAD` load loop before shifting `weight` to `(0.5, 0.5)` and straightening both knees.

## Acceptance, scatter, and regression criteria

- **Success**: `42/42` on both `step` and `walk` grids with `NOSLIP=5` and with `NOSLIP=5 FLOOR_MU=0.4` (all 7 mass sets × 2 models × 3 step lengths).
- **Scatter vs real gain**: measure scatter with repeated perturbed runs (e.g. small initial yaw/pitch or mass perturbations across 5 seeds); a change is only accepted if all 42 variants stand consistently across seeds, not a single lucky tuning point (P-045 scatter was `11–24/42`).
- **Must not get worse**: `step` and `walk` `default` (no `NOSLIP`) grids (`>= 42/42` on `step`, `>= 40/42` — target `42/42` — on `walk`), full gauntlet (`tools/sim_tendon.py`), and random pushes (`>= 199/200`).
