---
title: 59 - Relaxed control and variability (P-095)
summary: Testing three minimal-intervention relaxations (planted CoM deadband, looser swing-foot IK, carrying arm deadband); none is free at the tested settings, so defaults stay unchanged.
section: Simulation, balance and walking
---

# 59 - Relaxed control and variability

## Criterion and method

A tested setting counts as free only if:
1. The paired per-seed energy difference (`variant - baseline` on identical 2%-jittered seeds) is negative beyond twice its standard error (`±` below is the standard error of the paired differences); AND
2. Falls, clutch slip, worst line safety factor, and motor over-continuous time (`hot_s`) are no worse than baseline.

Paired runs are reproduced with `tools/relaxed_eval.py` (`run 5x2`, `run chain_repeats`, `cmp`, `cmp_chain`). Only the three settings below were run through the paired suite (`COM_DEADBAND=0.008` m, `SWING_IK_TAU=1.0` s, `ARM_CARRY_DEADBAND=0.03` rad); the 20-seed hard/held fall suites (`step_hard`, `walk_held`, `walk_hard`) were skipped because each direction had already failed on the non-hard scenes. Results apply to these tested settings, not to relaxation in general.

## Baseline (`5×2%` jitter and `8`-seed `chain.py`)

- **Gauntlet (`5×2%` jitter)**: `push10` `20.5 J` (spread `3.0`), `push20` `27.6 J` (`2.2`), `push30` `34.2 J` (`0.2`), `push40` `44.2 J` (`1.8`), `gust` `74.8 J` (`1.9`), `sit45` `838.2 J` (`12.5`, slip `13.0 deg`, SF `2.8`, hot `0.42 s`), `step` `503.2 J` (`50.6`, SF `3.9`), `walk` `1096.8 J` (`78.3`, SF `3.9`, stride `dt` std `[0.01, 0.22, 0.08, 0.08, 0.24] s`, landing error std `[0.49, 0.49, 0.40, 0.49, 0.49] mm`), `step_held` `665.2 J` (`119.0`, SF `4.0`).
- **Hard/held (`5×2%` jitter)**: `step_hard` `5/5`, `walk_held` `5/5`, `walk_hard` `3/5` (`5700 J` spread).
- **Chain (`tools/chain.py --runs 8`)**: `7/8 ok` (`2218..3628 J` on seeds `0..6`; seed `7` `heavybox` `F:walk` `8453 J`).

## Results

| Direction | Tested setting | Trace (`step` / `chain 0`) | Paired result | Verdict |
| --- | --- | --- | --- | --- |
| **(a) Planted CoM deadband** | `COM_DEADBAND=0.008` m | `step`: `503.2 J` vs `532.8 J` | Saves `push10..40` and `step_held`, costs `walk` and `gust` | **NO** |
| **(b) Looser swing-foot path** | `SWING_IK_TAU=1.0` s | `step`: `496.0 J` vs `532.8 J` | No measurable saving (`< 2 SE`), `hot 0.04 s` on `step_held` | **NO** |
| **(c) Relaxed carry arms** | `ARM_CARRY_DEADBAND=0.03` rad | `chain 0`: `2267 J` vs `2310 J` | Costs `+334..+348 J` on `pillowbag` (`5/5` repeats) | **NO** |

- **(a) Planted CoM deadband (`COM_DEADBAND=0.008` m)**: acted on `17473/45263` steps in `step`. Paired `5×2%` saves on `push10..40` (`-3.2` to `-4.8 J`, `5/5 <0`) and `step_held` (`-87.0 ± 23.9 J`, `5/5 <0`), but costs `+28.2 ± 11.2 J` on `walk` (`1/5 <0`, stride `dt` std up to `0.35 s`) and `+2.3 ± 0.7 J` on `gust` (`SF 6.3` vs `6.5`).
- **(b) Looser swing-foot path (`SWING_IK_TAU=1.0` s)**: `SWING_CARRY_DEADBAND=0.015` (`598.8 J`, `+66.0 J`), `0.005` (`583.1 J`, `+50.3 J`), and `SWING_IK=False` (`736.0 J`, `+203.2 J`) cost on `step`. `SWING_IK_TAU=1.0` gave no measurable saving (`step` `-2.9 ± 4.8 J`, `2/5 <0`; `walk` `+4.2 ± 2.2 J`, `1/5 <0`; `step_held` `-43.4 ± 23.1 J`, `4/5 <0`) and raised `step_held` `hot` from `0.00 s` to `0.04 s`.
- **(c) Relaxed carry arms (`ARM_CARRY_DEADBAND=0.03` rad)**: `0.08` rad cost `+12 J` on `chain` seed `0` (`2322 J`). On the 8-seed `chain.py` run, `0.03` rad saved `-3` to `-92 J` on `jug`/`tall`/`grocery` (seeds `0..4`) and cost `+378 J` and `+307 J` on `pillowbag` (seeds `5..6`). Five paired `2%`-jitter repeats on seeds `2`, `5`, and `6` confirmed the `pillowbag` cost (`seed 5`: `+347.8 ± 8.4 J`, `0/5 <0`; `seed 6`: `+333.9 ± 6.5 J`, `0/5 <0`; `dPeak` `0.0..+0.2 N`), while `seed 2` (`grocery`) showed `ok 3/5` vs `4/5`, `dE -72.8 ± 43.1 J`, `dPeak -38.6 ± 26.2 N` (so the unjittered `78 -> 133 N` hand-peak jump did not repeat).

Because none of the three tested settings passed alone, no combination was run and all defaults remain unchanged (`COM_DEADBAND = 0.0`, `ARM_CARRY_DEADBAND = 0.0`).

## Not yet

- State-dependent or load-dependent arm relaxation (e.g., scaling `ARM_CARRY_DEADBAND` by `held_load` so light bags are not allowed to bounce).
- Per-phase `COM_DEADBAND` restricted strictly to quiet standing (`shift`/`centre` excluded).

## Next

- Keep defaults unchanged; revisit minimal-intervention relaxations only with a phase- or load-gated controller.
