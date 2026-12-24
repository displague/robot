---
title: "53 - Static walk in wind: gating lift and transfer release on the leaned CoM and holding landed-leg press (P-081, D-082)"
summary: "Gating unloaded() and transfer_plan() release on the leaned lateral CoM (e[0] + lean_xy[0]) and holding landed-leg press non-retracting up to REACH_0 in wind raises walk in steady 3-7 m/s wind from 12/24 to 18/24 seeds (7 m/s lateral 0/2 -> 2/2 on both sides, 5 m/s left 0/2 -> 2/2) while keeping no-wind regress.py identical to sim/baseline.json"
section: "Walking & balance"
---

# 53 - Static walk in wind: gating lift and transfer release on the leaned CoM and holding landed-leg press (P-081, D-082)

`step` and `walk` (docs/19, docs/23) previously gated swing release and `unloaded()` on `abs(e[0]) < 0.01` and
`abs(_com_f[0]) < 0.01`. In a steady lateral wind (docs/25), the balance loop intentionally holds the CoM leaned
into the wind (`_com_f[0] = -lean_xy[0]`), so the unleaned gate timed out and the transfer waited at `0` until
the wind pushed the stance foot over.

## Changes (`tools/sim_tendon.py`)

1. **Leaned-CoM release gate** (`Rig.lean_xy`, `unloaded()`, `transfer_plan()`): `balance_loop` records the active
   lean offset `self.lean_xy = [lean[0] if LEAN_LATERAL else 0.0, lean[1]]`. `unloaded()` and `transfer_plan()`
   gate release on `abs(e[0] + r.lean_xy[0]) < 0.01` and `abs(r._com_f[0] + r.lean_xy[0]) < 0.01`.
2. **Non-retracting settle press in wind** (`transfer_plan()`, `TP_SETTLE == "load"`): when `np.any(r.lean_xy != 0)`,
   the initial `lo` clamp allows up to `REACH_0` (`0.005 m`) instead of `0.0`, and `press` only increases while
   `load < target` (`max(0.0, min(1.0, err))`) instead of retracting back off the floor when `load >= target` during
   the `0.3 s` settle window.

## Wind sweep (`tools/wind_sweep.py --scenes step,walk --speeds 3,5,7 --gusts 0,1.5 --seeds 0,1`)

| Scene | Wind (gust 0) | `main` (stood/seeds) | Now (stood/seeds) |
| --- | --- | --- | --- |
| `step` | head 3 / 5 / 7 m/s | 2/2, 2/2, 2/2 | 2/2, 2/2, 0/2 (`6@47s`) |
| `step` | tail 3 / 5 / 7 m/s | 2/2, 2/2, 0/2 | 2/2, 2/2, **2/2** |
| `step` | left 3 / 5 / 7 m/s | 2/2, 2/2, 2/2 | 2/2, 2/2, 2/2 |
| `step` | right 3 / 5 / 7 m/s | 2/2, 2/2, 2/2 | 2/2, 2/2, 2/2 |
| `walk` | head 3 / 5 / 7 m/s | 2/2, 2/2, 0/2 | 2/2, 2/2, 0/2 (`w2@47s`) |
| `walk` | tail 3 / 5 / 7 m/s | 2/2, 2/2, 0/2 | 2/2, 2/2, 0/2 (`w2@32s`) |
| `walk` | left 3 / 5 / 7 m/s | 2/2, 0/2, 0/2 | 2/2, **2/2**, **2/2** |
| `walk` | right 3 / 5 / 7 m/s | 2/2, 0/2, 0/2 | 2/2, 0/2 (`w3@47s`), **2/2** |

With `gust 1.5`: `step` improved from `9/24` to `10/24` (`head 5` `1/2 -> 2/2`); `walk` moved from `6/24` to `5/24`
(`tail 5` `1/2 -> 0/2`). Total across all 96 seeded runs: `55/96` against `49/96` on `main`.

## No-wind checks

- `tools/regress.py --jobs 6 --only stand,push40,gust,step,walk,sit45`: `nothing moved against sim/baseline.json`
  (`stand` `12.3 J`, `push40` `43.6 J`, `gust` `74.2 J`, `step` `532.8 J`, `walk` `1129.6 J`, `sit45` `835.7 J`).
- `tools/step_sweep.py`: `42/42` on `step` (`2 models x 3 lengths x 7 masses`); `40/42` on `walk` (identical to
  `main`, where `775lay` at `0.110 m` fails `Fw2g` on both).
- `tools/record_teacher.py --pushes 200`: `211 of 213` episodes stand (`13/13` named scenes + `198/200` random
  pushes).
