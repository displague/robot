---
title: Relaxed control and variability
summary: Testing three minimal-intervention relaxations (planted CoM deadband, looser swing-foot IK, carrying arm deadband); none is free across all scenes, so defaults stay unchanged.
section: control
---

# 59 — Relaxed control and variability

## Criterion for "free"

Before testing any flag, a relaxation was defined as "free" only if:
1. Paired per-seed energy difference (`variant - baseline` on identical 2%-jittered seeds) is negative beyond twice its standard error (`mean < -2 * SE`, or all 5 seeds negative); AND
2. Falls, clutch slip, worst line safety factor, and motor over-continuous time (`hot_s`) are no worse than baseline across `push10..40`, `gust`, `sit45`, `step`, `walk`, `step_held` (`NOSLIP=5`), `step_hard`/`walk_held`/`walk_hard` (20 seeds for falls), and the 8-seed `tools/chain.py` grid.

## Baseline (`5` seeds × `2%` controller/gait jitter + `8`-seed `chain.py`)

- **Gauntlet (`5×2%` jitter)**: `push10` `20.5 J` (spread `3.0`), `push20` `27.6 J` (`2.2`), `push30` `34.2 J` (`0.2`), `push40` `44.2 J` (`1.8`), `gust` `74.8 J` (`1.9`), `sit45` `838.2 J` (`12.5`, slip `13.0 deg`, SF `2.8`, hot `0.42 s`), `step` `503.2 J` (`50.6`, SF `3.9`), `walk` `1096.8 J` (`78.3`, SF `3.9`, stride `dt` std `[0.01, 0.22, 0.08, 0.08, 0.24] s`, landing error std `[0.49, 0.49, 0.40, 0.49, 0.49] mm`), `step_held` `665.2 J` (`119.0`, SF `4.0`).
- **Hard/held (`5×2%` jitter)**: `step_hard` `5/5`, `walk_held` `5/5`, `walk_hard` `3/5` (`5700 J` spread).
- **Chain (`tools/chain.py --runs 8`)**: `7/8 ok` (`2218..3628 J` on seeds `0..6`; seed `7` `heavybox` `F:walk` `8453 J`).

## Results by direction (one at a time)

| Direction | Mechanism | Short trace (`step` / `chain 0`) | Paired `5×2%` / `8`-seed `chain` result | Verdict |
| --- | --- | --- | --- | --- |
| **(a) Planted CoM deadband** | `COM_DEADBAND=0.008` m in `balance_loop()` when both feet planted (`swing is None`) | `step`: `503.2 J` vs `532.8 J` (`17473/45263` active steps) | Saves on `push10..40` (`-3.2` to `-4.8 J`, `5/5 <0`) and `step_held` (`-87.0 ± 23.9 J`, `5/5 <0`), but **costs `+28.2 ± 11.2 J` on `walk`** (`1/5 <0`, stride `dt` std up to `0.35 s`) and **`+2.3 ± 0.7 J` on `gust`** (`SF 6.3` vs `6.5`) | **NO** |
| **(b) Looser swing-foot path** | `SWING_IK_TAU=1.0` s (also tested `SWING_CARRY_DEADBAND=0.005/0.015`, `SWING_IK=False`) | `SWING_CARRY_DEADBAND=0.015`: `598.8 J` (`+66 J`); `SWING_IK=False`: `736.0 J` (`+203 J`); `SWING_IK_TAU=1.0`: `496.0 J` (`-36.8 J`) | `SWING_IK_TAU=1.0`: `step` `-2.9 ± 4.8 J` (`2/5 <0`), **`walk` `+4.2 ± 2.2 J`** (`1/5 <0`), `step_held` `-43.4 ± 23.1 J` with **`hot 0.04 s` vs `0.00 s`** | **NO** |
| **(c) Relaxed carry arms** | `ARM_CARRY_DEADBAND=0.03` rad on arm error while gripping an item (also tested `0.08`: `2322 J`) | `chain 0`: `2267 J` vs `2310 J` (`-43 J`) | Saves `-3` to `-92 J` on `jug`/`tall`/`grocery` (seeds `0..4`), but **costs `+378 J` and `+307 J` on `pillowbag`** (seeds `5..6`) and raises `grocery` hand peak `78 -> 133 N`; paired `dE` (`0..6`) `+70.6 ± 71.4 J` (`5/7 <0`) | **NO** |

Because none of the three directions passed alone, no combination was run and all defaults remain unchanged (`COM_DEADBAND = 0.0`, `ARM_CARRY_DEADBAND = 0.0`).

## Not yet

- State-dependent or load-dependent arm relaxation (e.g., scaling `ARM_CARRY_DEADBAND` by `held_load` so light bags are not allowed to bounce).
- Per-phase `COM_DEADBAND` restricted strictly to quiet standing (`shift`/`centre` excluded).

## Next

- Keep defaults unchanged; revisit minimal-intervention relaxations only with a phase- or load-gated controller.
