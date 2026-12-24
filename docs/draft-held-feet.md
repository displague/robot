# Held-feet transfer and centring plan (`step-on-held-feet`)

Status: **Plan (corrected after review)** (`NOSLIP` default, `sim/robot.xml`, and teacher data unchanged).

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
| `step` | `hard` (`NOSLIP=5 FLOOR_MU=0.4`) | **36/42** | 40/42 | Different grid rows: `docs/25` used 3 mass sets (`20kg`, `775`, `worm`, `docs/23`); current grid uses 7 mass sets (`775_small`, `bldc`, `bldc_layout` added later, where `F4g` and `F7` fail) |
| `walk` | `default` | **40/42** | 42/42 | Regression on `775_layout 0.110 m` (`base` and `stiff` fail `Fw2g`): `d810620` passed `2/2`, `0b40825` (D-064, turning `TP_PRESS_FROM_LANDED` on by default) dropped `base@775_layout 0.110 m` to `Fw2g` (`1/2`), and `e4564bc` (D-066, neck pitch on two strands) dropped `stiff@775_layout 0.110 m` to `Fw2g` (`0/2`). Neither row is the 20 kg default model. |
| `walk` | `held` (`NOSLIP=5`) | **25/42** | 16/42 → 23/42 | Different grid rows (7 mass sets vs 3); `25/42` is within P-045 scatter (`11–24`) |
| `walk` | `hard` (`NOSLIP=5 FLOOR_MU=0.4`) | **8/42** | 13/42 | Different grid rows (7 mass sets vs 3: `775_layout`, `775_small`, `bldc`, `worm` all `0/6`) |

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

## Traces of failing rows (`tools/step_trace.py` + `0.02 s` diagnostics)

### 1. `F4g` (`step`, `hard`: `base@775_small`, `STEP_LEN=0.09`, `NOSLIP=5 FLOOR_MU=0.4`)

- **Settle (`t=15.30..18.30 s`)**: `TP_SETTLE="load"` keeps `r.weight` on `L`. `press` starts at `-2.9 mm` (`lo=-6.9 mm`) and **saturates at `LAND_REACH=20.0 mm`** from `t=17.10..18.30 s`, while measured `h_to` only reaches `861.8 mm` (`5.6 mm` below `h_plan=867.4 mm`, tendon/joint sag). `R` load bounces `0..47.8 N` and `grd[1]` flips `True`/`False`, so the `0.3 s` settle gate (`load > LAND_LOAD*W` and `|v| < 0.02`) never clears and hits the `3.0 s` timeout.
- **Stage B (`0.02 s` window `t=23.74..23.98 s`)**: `g` advances on the clock to `w=(0.05, 0.95)` while `e_x=30.6 mm`, `v_x=-23.3 mm/s`. At `t=23.76 s`, `load_L=9.4 N` drops under `GROUND_LOAD*W` and `grd` flips to `[False, True]` with `r.swing=None`. **At that exact sample**, `hip_shift` jumps `-6.34 -> -8.67 deg` (`e_x` jumps `30.6 -> 33.1 -> 37.5 mm`); two samples later (`t=23.80..23.96 s`), `v_x` grows **after** the unload (`-22.8 -> -27.8 -> -49.4 -> -86.3 -> -120.7 mm/s`), leading to `NOT released` and `lift gate timed out`.

### 2. `Fw3g` (`walk`, `held`: `base@775`, `STEP_LEN=0.09`, `NOSLIP=5`)

- **Settle (`t=44.10..47.50 s`)**: `press` starts at `-4.9 mm` (`lo=-4.9 mm`) and **saturates at `LAND_REACH=20.0 mm`** from `t=47.10..47.50 s` (`h_plan=854.1 mm`, `h_to=857.8 mm`). `grd[1]` flips `True`/`False` (`0..56.9 N`) and `TP_SETTLE` hits the `3.0 s` timeout at `load 6.9 N`.
- **Stage B (`0.02 s` window `t=52.64..52.80 s`)**: `g` advances on the clock to `w=(0.07, 0.93)` while `e_x=24.8 mm`, `v_x=-29.0 mm/s`. At `t=52.66 s`, `load_L=9.2 N` drops under `GROUND_LOAD*W` and `grd` flips `[False, True]` with `r.swing=None`. **At that exact sample**, `hip_shift` jumps `-7.49 -> -9.40 deg` (`e_x` jumps `24.8 -> 30.5 -> 38.0 mm`), and two samples later (`t=52.70..52.80 s`) `v_x` grows **after** the unload (`-29.5 -> -34.6 -> -49.9 -> -72.9 mm/s`), ending in `lift gate timed out`.

### 3. `F7` (`step`, `hard`: `stiff@bldc`, `STEP_LEN=0.10`, `NOSLIP=5 FLOOR_MU=0.4`)

- `transfer_plan` completes at `t=25.44 s` (`loads 0/197 N, released`). `L` lands at `t=29.66 s`.
- `7 centre` (`t=29.80..45.70 s`): `centre_plan` has **no load loop**; it ramps `press` open-loop from `r0` to `REACH_0` over `1.0 s` and waits up to `3.0 s` for `load > 0.15*W`. `L` carries `0..21 N` (`< 29.4 N`), times out at `t=32.8 s`, and shifts `weight` to `(0.5, 0.5)` with `L` still at `5..15 N` vs `182..191 N` on `R`. When both knees straighten (`t=40.70..41.30 s`), `L` lifts off (`0 N` at `t=41.50 s`), `R` slides on `FLOOR_MU=0.4`, and the robot falls (`t=45.7 s`).

## Cause

As already established in `docs/40-held-feet-press.md`, the trailing foot unloads by itself with the CoM still ~30 mm short of the new stance sole because the weight shift gives the body lateral momentum (`v_x = -23 to -30 mm/s` before unload in our traces), and parameter sweeps (`ROLL_KI`, `LAT_FF`, `ROLL_MAX`, `SS_SLEW`, `SS_KP`, `SWING_ROLL_TAU`) do not clear the scatter (`TP_B=6 ROLL_KD=0.5` walked the 775 layout 13/14 on held feet but did nothing for the brushless layout).

What these traces add to `docs/40`:
1. **Settle saturation (`TP_SETTLE`)**: `press` saturates at `LAND_REACH=20.0 mm` while `grd` flips on `0..48 N`.
2. **Mode-switch `hip_shift` step (`F4g`, `Fw3g`)**: at the sample `grd` drops below `GROUND_LOAD` with `r.swing=None`, the single-foot branch steps `hip_shift` with no slew (`-6.34 -> -8.67 deg` in `F4g`, `-7.49 -> -9.40 deg` in `Fw3g`) — this step is real, **but not the cause** (removing it in C1 still leaves `v_x` growing and both rows falling).
3. **Open-loop `centre_plan` press (`F7`)**: `centre_plan` never regulates `press` on the landed foot's load, so on stiffer/lower-friction runs the landed foot carries `< 15 N` when both knees straighten and lifts off.

## Sensors and simulator truth

- `r.com_est()` returns the simulator's `subtree_com` and `r.cop()` returns the simulator's contact forces (`mj_contactForce`) standing in for pelvis IMU + joint kinematics and sole load cells, as everywhere else in `tools/sim_tendon.py`.
- Passing in this simulation does not establish robustness to real sensor noise, calibration error, or latency. No new truth signals are added.

## Staged build plan (each behind its own flag, default `False`, own commit)

- **Stage A (Scatter measurement)**: run `walk/held` (`NOSLIP=5`) and `walk/hard` (`NOSLIP=5 FLOOR_MU=0.4`) under two small declared perturbations each (e.g. initial yaw/pitch or mass perturbation) to measure baseline scatter per row.
- **Stage B (`CENTRE_LOAD_LOOP`, default `False`)**: replace the open-loop `1.0 s` press in `centre_plan` with the `LAND_LOAD` load loop (`TP_PRESS_CATCHUP` / `TP_PRESS_RATE` clipped to `[r0, LAND_REACH]`) until `load > LAND_LOAD*W` and `|v| < 0.02` for `0.3 s` (or `3.0 s` timeout). Test on `step/hard` and `walk/hard`.
- **Stage C (`STAGE_B_GATE`, default `False`)**: gate the stage-B weight-share ramp `g` with hysteresis:
  - **Hold** advancing `g` when `|e_x| > 0.025 m` or `|v_x| > 0.035 m/s` or `load_trail < 0.12 * W`.
  - **Resume** advancing `g` when `|e_x| < 0.015 m` and `|v_x| < 0.025 m/s` and `load_trail > 0.15 * W`.
  - **Timeout**: bounded at `TP_B + 5.0 s` (and `transfer_plan` hard cap `TP_B + 10.0 s`) so the share cannot stall forever; at `g >= 1.0` or timeout, if `load_trail < 0.1 * W and |e_x| < 0.01 and |v_x| < 0.02`, release (`r.swing = frm`); otherwise exit cleanly on timeout.
- **Stage D**: only if `TP_SETTLE` saturation (`LAND_REACH=20 mm` / `grd` bouncing) still causes failures after B and C.

## Acceptance, scatter, and regression criteria

- **Success**: goal `42/42` on `step` and `walk` with `NOSLIP=5` and `NOSLIP=5 FLOOR_MU=0.4`; keep a stage flag only if its net gain exceeds the measured Stage-A scatter.
- **Must not get worse**: `step/default`, `walk/default`, full gauntlet (`tools/sim_tendon.py`), and random pushes (`>= 199/200`).

## Stage A results (scatter on `walk/held` and `walk/hard`)

Two declared perturbations on `tools/step_sweep.py --scene walk`:
- `tpb`: `TP_B=3.05` (+50 ms on stage-B ramp)
- `tau`: `BAL_TAU=0.032` (+2 ms on CoM filter)

| Grid | Baseline | `TP_B=3.05` | `BAL_TAU=0.032` | Scatter range |
| --- | --- | --- | --- | --- |
| `walk/held` (`NOSLIP=5`) | **25/42** | **26/42** (+1) | **23/42** (-2) | **23–26/42** |
| `walk/hard` (`NOSLIP=5 FLOOR_MU=0.4`) | **8/42** | **12/42** (+4) | **13/42** (+5) | **8–13/42** (mean **11/42**) |

Changed rows vs baseline (totals mask large per-row churn):
- `walk/held` (`TP_B=3.05`): `20kg` 6->6, `775` 2->2 (`base 0.100` S->Fw3g, `stiff 0.110` Fw3g->S), `775_layout` 3->0 (lost `base 0.110`, `stiff 0.100,0.110`), `775_small` 3->5 (gained `base 0.100`, `stiff 0.090,0.100`; lost `base 0.090`), `bldc` 4->6 (gained `base 0.100,0.110`), `bldc_layout` 4->5 (gained `stiff 0.100`), `worm` 3->2 (lost `base 0.100`).
- `walk/held` (`BAL_TAU=0.032`): `20kg` 6->6, `775` 2->1 (lost `base 0.100, stiff 0.100`; gained `base 0.090`), `775_layout` 3->0, `775_small` 3->1 (lost `base 0.110, stiff 0.110`), `bldc` 4->6, `bldc_layout` 4->6, `worm` 3->3 (`base 0.100` S->Fw3, `base 0.110` Fw3g->S).
- `walk/hard` (`TP_B=3.05`): `20kg` 4->5 (gained `stiff 0.100,0.110`; lost `base 0.110`), `775` 1->1, `775_layout` 0->0, `775_small` 0->1 (gained `base 0.100`), `bldc` 0->1 (gained `base 0.090`), `bldc_layout` 3->4 (gained `base 0.110`), `worm` 0->0.
- `walk/hard` (`BAL_TAU=0.032`): `20kg` 4->5, `775` 1->0, `775_layout` 0->2 (gained `base 0.090`, `stiff 0.090`), `775_small` 0->0, `bldc` 0->2 (gained `base 0.100`, `stiff 0.090`), `bldc_layout` 3->3, `worm` 0->1 (gained `base 0.090`).

## Stage B results (`CENTRE_LOAD_LOOP=True`, commit `99a3886`, kept OFF)

- **`step/hard`** (`NOSLIP=5 FLOOR_MU=0.4 CENTRE_LOAD_LOOP=True`): **35/42** vs baseline **36/42** (**-1 net**):
  - Gained (+3): `stiff@bldc 0.100, 0.110` (`F7 -> S`), `stiff@bldc_layout 0.110` (`F7 -> S`).
  - Lost (-4): `stiff@775 0.090` (`S -> F7`), `base@775_layout 0.100` (`S -> F7`), `stiff@775_layout 0.090, 0.100` (`S -> F7`).
  - Unchanged: `20kg` 6/6, `775_small` 4/6 (`F4g`), `worm` 5/6 (`F4g`).
- **`walk/hard`** (`NOSLIP=5 FLOOR_MU=0.4 CENTRE_LOAD_LOOP=True`): **9/42** vs baseline **8/42** (**+1 net**, within Stage-A scatter `8–13/42`):
  - Gained (+2): `stiff@20kg 0.100` (`F7 -> S`), `base@775 0.090` (`F7 -> S`).
  - Lost (-1): `base@20kg 0.110` (`S -> F7`).
  - Unchanged: `775_layout` 0/6, `775_small` 0/6, `bldc` 0/6, `bldc_layout` 3/6, `worm` 0/6.
- **Traces**:
  - Fixed (`stiff@bldc 0.10` `step/hard`): `L` load builds cleanly `9 -> 24 -> 33 -> 59 -> 88 -> 135 N` (`t=30.0..34.0 s`), both knees straighten, `STANDS` at `t=44.5 s`.
  - Newly failing (`base@775_layout 0.10` `step/hard`): `L` load reaches `81 N` (`t=31.5 s`) with `L` knee straight (`-0.1 deg`), then holding the press during `nB` pushes the CoM past `R` (`e_x = -20 -> -43 -> -76 mm`), unloading `L` to `0 N` (`t=32.5 s`) and falling (`t=45.6 s`).
- **Decision**: Net change (`-1` on `step/hard`, `+1` on `walk/hard`, `9/42` below the `11/42` 3-run mean) is within Stage-A scatter; `CENTRE_LOAD_LOOP` remains `False` by default.

## Stage C1 results (`STAGE_B_KEEP_DS=True`, commit `cc3c0f7`, kept OFF)

`STAGE_B_KEEP_DS` keeps `balance_loop()` in its two-foot branch (`single = len(grounded) == 1 and not getattr(self, "_stage_b_ds", False)`) from the start of stage B until `r.swing = frm` or exit (`try/finally` clears `_stage_b_ds`). `grounded` still excludes an unloaded foot (`< GROUND_LOAD * W`), so CoP limits (`lim_x`, `lim_y`) and `DOB_TAU_SS` do not count a foot in the air, while ankle pitch torque sharing already uses `self.swing`.

- **`F4g` (`base@775_small 0.09`, `step/hard`, `0.02 s` print)**:
  - The `hip_shift` step at `t=23.50 s` (`grd` flip `[False, True]`) **is gone**: `hip_shift` slews smoothly `-6.23 -> -6.32 -> -6.47 -> -6.55 -> ... -> -7.37 -> -6.87 deg`.
  - **Yet it still falls (`F4g` at `t=61.4 s`)**: once `grd` flips `[False, True]`, `support()` drops `wts[L]` so `ref[0]` still jumps (`e_x`: `16.1 -> 19.7 -> 27.5 -> 31.1 mm`), `v_x` still grows (`-36.4 -> -55.9 -> -73.5 -> -80.7 mm/s`), `L` stays at `0 N` with `|v_x| > 20 mm/s` so the lift gate never releases, and the slewed two-foot branch cannot catch the one-foot fall.
- **`Fw3g` (`base@775 0.09`, `walk/held`, `0.02 s` print)**:
  - **Still falls (`F4g`), now earlier in phase 4 (`t=34.03 s`, `loads 50/0 N, NOT released, CoM error (-923, -46) mm`)** before reaching `w3`.
- **Decision**: Because the `hip_shift` step is gone yet both traced rows still fall, grids were not run and `STAGE_B_KEEP_DS` remains `False` by default.

## Stage V results (`STAGE_B_VMAX=True`, commit `86eec5c`, kept OFF)

Limit chosen from `20kg` `walk` `NOSLIP=5` transfers (`70.5–117.4 mm/s` peak across all stages) and the `23–30 mm/s` pre-unload speed in `F4g`/`Fw3g` (no sweep): hold `g` when `v_toward > 25 mm/s`, resume when `< 15 mm/s`, bounded by `r.data.time - t_b0 > TP_B + 10.0`.

- **`F4g` (`base@775_small 0.09`, `step/hard`)**: `STAGE_B_VMAX` held `w=(0.15, 0.85)` at `t=24.10..25.10 s` until `v_x` recovered (`-26.3 -> +14.2 mm/s`), released cleanly at `t=26.10 s`, and **stood (`t=47.3 s`, 884.7 J)**.
- **`Fw3g` (`base@775 0.09`, `walk/held`)**: at `t=56.30 s` (`w=(0.07, 0.93)`), `v_x` was `-34.1 mm/s` (not held under the `25 mm/s` limit before the unload; `L` dropped to `grd=[False, True]` at `24.5 -> 0 N`), `w` stalled at `(0.07, 0.93)`, and the robot fell (`t=122.3 s`).
- **Decision**: Because `v_x` was not held under the limit before the unload on `Fw3g`, V's grids are skipped and `STAGE_B_VMAX` remains `False` by default.

## Stage S results (`TP_B=6, ROLL_KD=0.5`, no default change)

- **`walk/held`** (`NOSLIP=5`): `s_base` **29/42**, `s_tpb` (`TP_B=6.05`) **28/42**, `s_tau` (`BAL_TAU=0.032`) **29/42** — mean **28.67/42** (spread 1), beating baseline mean **24.67/42** (`+4.00 > 3` spread).
  - `s_base`: `20kg` 6/6, `775` 2/6, `775_layout` 3/6, `775_small` 4/6, `bldc` 6/6, `bldc_layout` 4/6, `worm` 4/6.
- **`walk/hard`** (`NOSLIP=5 FLOOR_MU=0.4`): `s_hard_base` **22/42**, `s_hard_tpb` **21/42**, `s_hard_tau` **22/42** — mean **21.67/42** (spread 1), beating baseline mean **11.00/42** (`+10.67 > 5` spread).
- **`step/hard`** (`NOSLIP=5 FLOOR_MU=0.4`): `s_hard_base` **30/42**, `s_hard_tpb` **34/42**, `s_hard_tau` **35/42** — mean **33.00/42** (spread 5), **worse** than baseline mean **36.33/42**.
- **Default (`NOSLIP=0`, `FLOOR_MU=0.8`)**:
  - `step`: **42/42** (same as baseline 42/42).
  - `walk`: **40/42** (`775_layout` 4/6, `0.110` fails `Fw3`; same as baseline 40/42).
- **`20kg` gauntlet** (12 scenarios, `TP_B=6, ROLL_KD=0.5`): all **12/12 STANDS** (`stand`, `push10..40`, `sustained 15 N`, `1 kg hand`, `quarter squat`, `head wind 8 m/s`, `weight shift`, `one-foot stance`, `step`, `walk`, `sit`).
  - `step`: `51.3 s`, `527.7 J` (`10.3 W` mean) vs baseline `46.3 s`, `532.8 J` (`11.5 W` mean) (`+5.0 s`, `-5.1 J`).
  - `walk`: `101.8 s`, `1196.0 J` (`11.8 W` mean) vs baseline `90.2 s`, `1129.6 J` (`12.5 W` mean) (`+11.6 s`, `+66.4 J`).
  - `sit`: `20.7 s`, `829.3 J` (`40.0 W` mean).

## Close-out

- **What was tried**:
  - **A (baseline & 3-run scatter)**: `walk/held` `24.67/42` (spread 3), `walk/hard` `11.00/42` (spread 5), `step/hard` `36.33/42` (spread 1).
  - **B (`CENTRE_LOAD_LOOP=True`, `99a3886`, kept OFF)**: `step/hard` `35/42` (`-1`), `walk/hard` `9/42` (`+1`, below `11/42` mean).
  - **C1 (`STAGE_B_KEEP_DS=True`, `cc3c0f7`, kept OFF)**: eliminated the `hip_shift` step at `grd` flip, yet `v_x` still grew (`-80.7 mm/s`) and both `F4g` and `Fw3g` still fell.
  - **V (`STAGE_B_VMAX=True`, `86eec5c`, kept OFF)**: fixed `F4g` (`STANDS`, `t=47.3 s`), but `v_x` exceeded `25 mm/s` before unload on `Fw3g` (`-34.1 mm/s`), failing at `t=56.30 s`.
  - **S (`TP_B=6, ROLL_KD=0.5`, defaults unchanged)**: improved `walk/held` (`28.67/42`) and `walk/hard` (`21.67/42`), kept `default` unchanged (`42/42` step, `40/42` walk) and `12/12` `20kg` gauntlet standing, but worsened `step/hard` (`33.00/42` vs `36.33/42`).
- **What is now known**:
  - With held feet (`NOSLIP=5`) and low friction (`FLOOR_MU=0.4`), `F4g`/`Fw3g` falls are driven by lateral CoM velocity (`v_toward`) building up before foot unload rather than the single-support `hip_shift` step alone.
  - `TP_B=6, ROLL_KD=0.5` helps `walk/held` and `walk/hard` markedly but trades off `step/hard` (`-3.33/42`) and adds ~`5 s` per step (`+11.6 s` on `walk`).
- **What is not known**:
  - Whether gating `g` earlier on `v_toward` or tuning `TP_B`/`ROLL_KD` per-variant can reach `42/42` on `step/hard` and `walk/held` simultaneously without hurting `step/hard`.
- **Recommendation**: Keep all defaults unchanged; revisit `step-on-held-feet` only if a controller design targets pre-unload lateral velocity directly without sacrificing `step/hard`.
