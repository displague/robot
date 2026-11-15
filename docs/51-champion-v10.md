---
title: "51 - The sibling's champion v10: chosen on its own world and on this robot, and shipped with this robot's roots (P-078, P-079, D-081)"
summary: "The sibling promoted model-core-champion-v10 (its release v0.6.0). It beats v09 in the cellular world on fresh evaluation seeds, and with roots trained on its frozen trunk it passes 12 of 30 named scenes of this robot's tendon gate and 93 of 100 random pushes over five seeds, against v09's 8 and 74. The trunk is evolution's; cloning the hand-written controller and PPO trained only the roots and picked the trunk. It is the best champion on this body, not the best controller: a plain network passes 22 of 30, and the 30 N push and the winds still fail"
section: "Learned control"
---

# 51 - The sibling's champion v10: chosen on its own world and on this robot, and shipped with this robot's roots (P-078, P-079, D-081)

P-078 confirmed that the sibling stays evolutionary. P-079 asked to continue its evolution through reinforcement
learning, supervised training and the rest, and to push for a new, more capable champion that is ready for this
humanoid in MuJoCo and for our tests.

The sibling now has one: `model-core-champion-v10` (its
[v0.6.0](https://github.com/displague/ai-embedded-dynamic-diversity/releases/tag/v0.6.0), PR #80, issue #79). This
doc records what this robot contributed, what the champion can do here, and what it cannot.

## What this robot is to the champion

| Role | What |
| --- | --- |
| The body | `sim/robot_standin.xml`: the champion's roots are trained on it |
| The supervisor | The hand-written controller's demonstrations (`tools/record_teacher.py`, `sim/out/teacher/teacher.npz`): the roots are cloned from them before any reinforcement learning |
| The judge | The full tendon model, through the sibling's gate (`rl.tendon_eval`): stand 10 s, pushes of 10, 20 and 30 N, head winds of 5 and 8 m/s, and 20 random pushes |

## Roots, and a frozen trunk

A champion has 48 anonymous inputs and 16 outputs. Until now it was put on this robot by widening those, so the
robot's joints fed the same inputs its cellular world used, and learning the robot overwrote the world.

Now the robot gets inputs and outputs of its own beside the champion's ("roots"). Only the trunk between them is
shared. How much the trunk may move while the robot is learned (seed 0):

| Trunk | Weight change | Its own world: fitness against v09 (legacy / `new_env_v1`) | Tendon gate: named scenes of 6, random pushes of 20 |
| --- | --- | --- | --- |
| Free | 7.2% | -0.091 / -0.045 | 3, 15 |
| Anchored loosely | 3.2% | -0.039 / -0.027 | 0, 10 |
| Anchored tightly | 0.3% | -0.013 / -0.012 | 3, 16 |
| Frozen | none | 0 / 0 | 2, 18 |

- Moving the trunk at all costs the champion its world: 0.3% of weight change is already seven standard errors down.
- It buys nothing here: the frozen trunk stands about as well.

So the trunk is frozen while this robot is learned (D-081), and the robot's part in the sibling's evolution is
selection: which evolved trunk carries this body best.

## The selection

1. **World first.** Nine cores evolved from v09 (docs/50) were re-scored with a paired measure: every core on the
   same worlds and noise. Three beat v09. docs/50 had called all nine "within noise"; the unpaired measure could
   not see it.
2. **Then this body.** Each of the three had roots trained on its frozen trunk and went through the tendon gate.
3. **Then confirmation.** The leader and v09 got three more seeds each, and the world score a fresh set of 48
   evaluation seeds.

| Core | Its world, fresh seeds (legacy / `new_env_v1`) | Named scenes by seed | Random pushes by seed |
| --- | --- | --- | --- |
| v09 | 0 / 0 | 2, 2, 1, 1, 2: **8 of 30** | 18, 18, 5, 17, 16: **74 of 100** |
| **v10** | +0.018 / +0.0068 (14 and 6 standard errors) | 3, 2, 2, 3, 2: **12 of 30** | 20, 18, 18, 19, 18: **93 of 100** |

- v10 is at least as good as v09 on every seed. On the three seeds run after it was picked: 7 named scenes
  against 4, 55 pushes against 38.
- The sibling's cross-eval ranks it first of four: 0.574 against v09's 0.567.
- The promotion rule was written down before the numbers (the sibling's #79). Both halves hold.

## What v10 does on this robot, and does not

The champion file carries this robot's roots (seed 0's). With them and no further training, on the tendon gate:

| Scene | v10 with its roots | The hand-written controller | A plain network, cloned (docs/31, five seeds) |
| --- | --- | --- | --- |
| Stand 10 s | Stands | Stands | |
| 10 N and 20 N pushes | Stands | Stands | |
| 30 N push | Falls | Stands | |
| Head wind 5 and 8 m/s | Falls | Stands | |
| Named scenes | 3 of 6 | 6 of 6 | 22 of 30 |
| Random pushes | 20 of 20 | 20 of 20 | 98 of 100 |
| Power standing still | 60 W | 3.6 W | |

- **It is the best champion on this body, not the best controller for it.** D-052 stands: for this robot's own
  skills the plain network is the baseline.
- **Its trunk is evolution's.** It came from coevolution in the sibling's cellular world. Cloning and
  reinforcement learning trained its roots and picked it; no gradient from this robot reached the trunk.
- **"Ready for all of our tests" is not met.** It is ready for the stand gate's easier half. The 30 N push and the
  winds fail on every seed, it idles at 60 W, and the get-up was not tried with it.

## Stopped, not finished

One background job was stopped when the machine ran short of memory (a stand run holds about 10 GB):
- two longer trainings of v10's roots finished and were not put through the gate;
- roots for the open RPO robot on v10 and v09 had only started.

Both are in the sibling's #81. They were not restarted.

## Not yet

- **The hard half of the gate:** 30 N, the winds, and the power.
- **Other open robots:** whether the trunk that carries this humanoid better also carries RPO better.
- **Body fitness inside the evolution,** generation by generation, not as a selection after it.
- **The get-up with a rooted core,** and eyes or ears in the gate (the sibling's #70).
- **More seeds:** five a side.

## Next

1. Gate the two longer root trainings and finish the RPO roots (the sibling's #81), two runs at a time.
2. Try the second-generation core (`g2-s11`, better than v09 in its world) on this body.
3. Put a short roots training and a stand-in score inside each generation, so the body shapes the trunk by
   selection every generation.
4. For this robot's own skills, keep the plain network (D-052) and the hand-written controller as the bar.
