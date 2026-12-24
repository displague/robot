---
title: "55 - Static walk in wind: gating lift and transfer release on the leaned CoM and holding lateral settle press (P-090, D-084)"
summary: "Gating unloaded() and transfer_plan() release on the leaned lateral CoM (e[0] + lean_xy[0]) and blending non-retracting landed-leg press with lateral lean (min(1, |lean_xy[0]| / 0.002)) raises walk in steady 3-7 m/s wind from 6/12 to 9/12 conditions (7 m/s lateral 0/1 -> 1/1 on both sides, 5 m/s left 0/1 -> 1/1) while keeping step at 11/12 and no-wind regress.py identical to sim/baseline.json; gusts show no improvement"
section: "Walking & balance"
---

# 55 - Static walk in wind: gating lift and transfer release on the leaned CoM and holding lateral settle press (P-090, D-084)

`step` and `walk` (docs/19, docs/23) previously gated swing release and `unloaded()` on `abs(e[0]) < 0.01` and
`abs(_com_f[0]) < 0.01`. In a steady lateral wind (docs/25), the balance loop intentionally holds the CoM leaned
into the wind (`_com_f[0] = -lean_xy[0]`), so the unleaned gate timed out and the transfer waited at `0` until
the wind pushed the stance foot over.

## Changes (`tools/sim_tendon.py`)

1. **Leaned-CoM release gate** (`Rig.lean_xy`, `unloaded()`, `transfer_plan()`): `balance_loop` records the active
   lean offset `self.lean_xy = [lean[0] if LEAN_LATERAL else 0.0, lean[1]]`. `unloaded()` and `transfer_plan()`
   gate release on `abs(e[0] + r.lean_xy[0]) < 0.01` and `abs(r._com_f[0] + r.lean_xy[0]) < 0.01`.
2. **Blended lateral settle press** (`transfer_plan()`, `TP_SETTLE == "load"`): blended smoothly with lateral lean
   using `alpha = min(1.0, abs(r.lean_xy[0]) / 0.002)` so sagittal wind and still air keep `alpha = 0` without an
   on/off switch on a noisy estimate. At `alpha > 0`, the initial `lo` clamp allows up to `REACH_0 * alpha`
   (`0.005 m`) and `press` blends toward non-retracting (`max(0.0, min(1.0, err))`) while `load < target`.

## Ablation on steady wind (`tools/wind_sweep.py --scenes step,walk --speeds 3,5,7 --gusts 0 --seeds 0`, 12 conditions per scene)

| Variant | `step` (12) | `walk` (12) | Notes |
| --- | --- | --- | --- |
| `main` | 11/12 | 6/12 | `step` fails `tail 7`; `walk` fails `head 7`, `tail 7`, `left 5,7`, `right 5,7` |
| `press only` (lateral blended) | 11/12 | 6/12 | Same 11/12 and 6/12 as `main` |
| `gate only` | 11/12 | 8/12 | `walk` gains `left 7` and `right 7` (`0/1 -> 1/1`) |
| `both` (any `lean_xy != 0`) | 11/12 | 9/12 | `step` trades `head 7` (`1/1 -> 0/1`) for `tail 7` (`0/1 -> 1/1`); `walk` gains `left 5` |
| **`gate + lateral press` (kept)** | **11/12** | **9/12** | Keeps all 11/12 of `step`; `walk` gains `left 5`, `left 7`, `right 7` (`0/1 -> 1/1`) |

## Gusts (`tools/wind_sweep.py --scenes step,walk --speeds 5 --gusts 1.5 --seeds 0,1,2,3,4`, 5 seeds per direction)

Gusts show no improvement: at `5 m/s`, `gust 1.5` across 5 seeds, `main` stands in `9/20` `step` (`3/5` head,
`4/5` tail, `1/5` left, `1/5` right) and `1/20` `walk` (`0/5` head, `1/5` tail, `0/5` left, `0/5` right) (`10/40`
total), while `gate + lateral press` stands in `8/20` `step` (`3/5` head, `4/5` tail, `0/5` left, `1/5` right) and
`1/20` `walk` (`0/5` head, `1/5` tail, `0/5` left, `0/5` right) (`9/40` total).

## No-wind checks

- `tools/regress.py --jobs 6 --only stand,push40,gust,step,walk,sit45`: `nothing moved against sim/baseline.json`
  (`stand` `12.3 J`, `push40` `43.6 J`, `gust` `74.2 J`, `step` `532.8 J`, `walk` `1129.6 J`, `sit45` `835.7 J`).
- `tools/step_sweep.py`: `42/42` on `step` (`2 models x 3 lengths x 7 masses`); `40/42` on `walk` (identical to
  `main`, where `775lay` at `0.110 m` fails `Fw2g` on both).
- `tools/record_teacher.py --pushes 200`: `211 of 213` episodes stand (`13/13` named scenes + `198/200` random
  pushes).
