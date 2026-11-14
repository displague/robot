---
title: "50 - Eyes on the head, a retina for training, a trainer to watch, and cross-training with the sibling's cellular world (P-076, P-077, D-079, D-080)"
summary: "Both models get three eyes: a pair 60 mm apart and a third that reads range. Rendering them costs about a hundred stand-in control ticks a frame, so the sibling's training computes receptor responses instead: a coarse periphery with a colour fovea overlaid in each eye, and the range eye apart. A trainer's body in view replays the hand-written get-up. Nothing learned used the trainer yet. Following its squat by sight was not learned (two seeds): at 1.2 to 3 m the squat is barely readable on so coarse a retina. Waiting for a shown or spoken command before getting up was not learned in four designs. Evolving the sibling's champion from MuJoCo-trained cores, or with eyes in its cellular world, did not beat the champion beyond evaluation noise. A weight anchor for training the champion in MuJoCo is built and not yet measured"
section: "Learned control"
---

# 50 - Eyes on the head, a retina for training, a trainer to watch, and cross-training with the sibling's cellular world (P-076, P-077, D-079, D-080)

P-076 asked whether binocular vision was in use. It was not: no camera in either model, no image in any policy.
P-077 asked for it across both projects:
- vision at several scales and wavelengths, overlaid as in a human eye or apart (a third eye for another property);
- the trainer's motion as guidance, along with the voiced instruction of docs/49;
- cross-training: the sibling's champion on its lighter embodiments, vetted and evolved on this robot and other
  open robots, trained in MuJoCo and expected to carry back to the lighter simulation, which should itself improve;
- this robot vetted in the sibling under supervision from the hand-written code, peer robots, MuJoCo, and proven
  open robots as the instructor or as the one being guided.

This doc records what was built and what each part measured. The tools work and are tested. Every learned
result is negative or within noise, and each table says how many seeds it stands on.

## Three eyes on the head

`tools/export_mjcf.EYES` puts three cameras in the head of both models (D-079):

| Eye | Place in the head's frame (left, forward, up), m | Read as |
| --- | --- | --- |
| `eye.L`, `eye.R` | 0.03 either side, 0.07 forward, 0.10 up: a 60 mm baseline (docs/42) | Light: brightness and colour |
| `eye.C` | centre, 0.07 forward, 0.14 up | Range, as a time-of-flight sensor gives |

- The stand-in also carries `eye.L_pos`, `eye.R_pos`, `eye.C_pos` and `head_quat` sensors and an `eyes` spec key,
  so a training loop knows where each eye is and which way the head faces. Joints are unchanged; the sibling's
  169 tests pass against the new export.
- The eyes are fixed in the head. The skeleton's eye pan and tilt joints are still not built, so the gaze moves
  with the neck.
- `tools/regress.py` reports nothing moved: cameras add no mass and no contact.

`python tools/eyes.py --duo` renders what robot B sees of robot A in docs/48's two-robot scene:

![eyes](img/eyes.png)

At 0.16 m the two eyes' pictures differ by 59 of 320 pixels, and by 2.9 pixels at 16 x 16: a coarse retina still
carries depth at arm's length.

## What seeing costs

`python tools/eyes.py --cost` on this machine (RTX 5080, MuJoCo's own renderer, one process):

| Picture side, px | Colour frame, ms | Range frame, ms | Three eyes for one robot, ms |
| ---: | ---: | ---: | ---: |
| 8 | 2.5 | 3.3 | 8.3 |
| 32 | 3.2 | 3.7 | 10.2 |
| 128 | 2.4 | 2.8 | 7.6 |
| 320 | 4.9 | 13.1 | 22.9 |

- A stand-in control tick is 0.09 ms of physics for one robot. Rendering three eyes costs about a hundred times that
  at any size up to 128 px: the cost is the render call, not the pixels.
- The sibling trains 2,048 robots at once. Rendering their eyes would take about 17 s a tick against 66 ms of
  physics. This answers docs/42's open step: rendered images are out of reach for training here without a batch
  renderer.

So training sees through a computed retina (D-079), as it hears through computed band energies (D-077).

## The retina the sibling trains on

The sibling's `rl/vision.py` (its issue #73) computes what a few receptors see, each looking along one direction
with an angular size, from the scene's geometry: a patterned floor, a sky, a light level between dusk and daylight,
and the trainer's body as coloured balls. It runs on the GPU: 7 ms for all 2,048 robots.

| Sheet | Field | Receptors | Channels |
| --- | --- | --- | --- |
| Periphery, in each eye of the pair | 120 x 72 degrees | 5 x 3 | Brightness |
| Fovea, overlaid on its centre | 24 x 24 degrees | 3 x 3 | Brightness, red against green, blue against yellow |
| Third eye | 80 x 60 degrees | 4 x 3 | Range (nearness) |

- **Scales:** the periphery is wide and coarse, the fovea narrow and fine, on the same retina.
- **Wavelengths:** brightness everywhere; two colour-opponent pairs in the fovea only, with noise that grows as the
  light falls, as cones need light.
- **Overlaid or apart:** `--eyes pair` is the two overlaid eyes (84 channels), `--eyes third` the range eye alone
  (12), `--eyes three` all of them (96).
- Each eye of the pair adapts to its own mean brightness. Depth is in the difference between the two.

What a simple reader (a linear fit to one frame) can tell about a trainer 1.2 to 3 m away, from the half-kneel:

| Eyes | Trainer within | Light | Trainer up or waiting (chance 50%) | Its side | Its distance: mean error, m (0.44 guessing the mean) |
| --- | --- | --- | --- | --- | --- |
| Pair | 15 degrees | Day | 95% | 95% | 0.25 |
| Pair | 15 degrees | Near dark | 77% | 80% | 0.38 |
| Pair | 40 degrees | Day | 78% | 85% | 0.35 |
| Third | 15 degrees | Day or near dark | 91% | 94% | 0.24 |
| Third | 40 degrees | Day or near dark | 85% | 94% | 0.30 |
| Three | 15 degrees | Day | 97% | 96% | 0.19 |
| Three | 15 degrees | Near dark | 93% | 94% | 0.22 |
| Three | 40 degrees | Day | 89% | 95% | 0.26 |

- The pair fails in the dark; the range eye does not notice it. Together they are best in every row.
- A trainer off to the side is read worse, because it leaves the fovea. The robot would have to turn its head.

## A trainer to watch

The sibling's `rl/coach.Figure` puts a body in front of the robot, where the coach's voice comes from. Its motion
is the guidance. Who it is can be chosen (`--trainer`):

| Trainer | Its motion | Which of P-077's supervisors |
| --- | --- | --- |
| `demo` | This repo's hand-written get-up, recorded on the full tendon model: `python tools/eyes.py --demo` writes `sim/getup_demo.json`, 18 links ten times a second over 9.1 s (D-080) | The hand-written code |
| `tendon32` | The stand-in moved from the half-kneel to standing | A peer robot |
| `rpo23` | Roboparty's open humanoid from a crouch to standing | A proven open robot as instructor |
| `squat` | The stand-in squatting and rising | A peer robot, for the mirror task below |

- For the get-up it waits low, rises at the command and paces the learner (always a step ahead), with its arms
  raised until the learner stands. Unlike a word, its posture is held: the command is in every frame.
- The learner can also be the open robot: `--body rpo23` with the eyes, this trainer and the helper's hands runs
  (the robot guiding an open robot). It was only smoke-tested, not trained.

## Results in the sibling

All on the stand-in, plain MLP, 2,048 robots. Tests use the policy's mean action and never the helper.

### Following a trainer by sight (the mirror task)

The simplest use of a trainer's motion: the robot stands, the trainer squats to a depth it changes every 2 to 4 s,
and the reward is for the pelvis following it (down by up to 7% of standing height). 1,300 iterations, two seeds;
the test is 64 robots for 20 s (`rl.mirror_eval`).

| Test | Height error, seed 0 / 1 (share of standing height) | Error of just standing still | Height follows the trainer (correlation) | Fell, of 64 |
| --- | --- | --- | --- | --- |
| As trained | 0.019 / 0.020 | 0.019 / 0.019 | 0.02 / 0.03 | 3 / 12 |
| Trainer hidden | 0.019 / 0.019 | 0.019 / 0.018 | 0.00 / 0.03 | 7 / 11 |
| Eyes shut | 0.022 / 0.025 | 0.021 / 0.022 | -0.02 / -0.01 | 15 / 42 |
| Near dark (darker than any training episode) | 0.024 / 0.024 | 0.021 / 0.021 | 0.00 / -0.01 | 39 / 63 |

- **It did not follow.** Both policies settled at one height, 0.977 of standing, which is the best a robot that
  cannot see the trainer can do. Hiding the trainer changes nothing.
- **The cause is the retina, not the learning.** A linear reader recovers the squat's depth from one frame with a
  correlation of 0.40 (error 0.22 against 0.25 for guessing). The squat moves the trainer's pelvis 9 cm and its hands
  25 cm; at 1.2 to 3 m that is 2 to 12 degrees, and the fovea's receptors are 8 degrees apart. The get-up's
  "up or waiting" is a 45 cm change, which is why the table above reads it at 97%.
- **The policies lean on their eyes to stand.** They fall more with the eyes shut or in the dark. Both conditions
  are outside what they trained on, so this shows dependence, not that sight helps balance.

### Getting up with eyes, and waiting for a command (one seed each)

| Run | Unaided rise | Note |
| --- | --- | --- |
| No eyes (docs/49, three seeds) | 52% | |
| Two eyes, no trainer, 800 iterations | 45% | With its eyes shut it never rises: it relies on them and gains nothing from them |

Waiting for the command (rise only after the trainer rises, or after "get up" is said), four designs:

| Design | Shown command: rises when told / false starts | Spoken command: rises when told / false starts |
| --- | --- | --- |
| 1. The wait begins once the rise is learned (docs/49's staging) | 10% / 53% | 0% / none (docs/49) |
| 2. The wait from the first episode, the clock starting at the command | 0% / 0% | 0% / 2% |
| 3. The script from the first episode, the wait enforced once the rise is learned | 0% / 45% | 7% / 44% |
| 4. Design 3, then a false start forfeits the rise's pay | 0% / 0% | 0% / 0% |

Three faults in the task were found and fixed on the way, and none was enough:
1. **The clock.** A wait ate the time in which a rise pays back, so staying down won. The episode now runs its full
   length from the command.
2. **A new sight on the day the wait began.** Until then the trainer had always been rising, and "stay" had never
   been said. The script now runs from the first episode.
3. **Rising early paid best.** Standing through the command lost half a point a tick during the wait and gained two
   after. A false start now forfeits the rise's pay.

What is left is the rise itself. It succeeds about half the time and ends about a third of episodes in an
overloaded line, so once any rise can be punished, not rising is the safe policy and PPO finds it within a hundred
iterations. This holds whether the command is seen or heard. docs/49 blamed the policy's lack of memory for the
spoken case; these runs do not support that: the shown command needs no memory and fails the same way.

### Cross-training with the cellular world

The sibling's champion (`model-core-champion-v09`) lives in its lighter simulation, a 3D cellular world. Three
things were tried, each scored there over 16 evaluation seeds on its `new_env_v1` world (one evaluation's spread is
about 0.006, so a mean is known to about 0.002):

| Arm (three evolutions each, 40 generations of 6) | Fitness on `new_env_v1`, by seed | Mean |
| --- | --- | --- |
| The champion, not evolved further | | 0.0176 |
| Evolved from the champion | 0.0231, 0.0182, 0.0154 | 0.0189 |
| Evolved from the champion with eyes in the cellular world, scored without them | 0.0239, 0.0224, 0.0164 | 0.0209 |
| The same three, scored with the eyes | 0.0209, 0.0184, 0.0149 | 0.0181 |
| Evolved from the champion and two cores trained on this robot in MuJoCo | 0.0223, 0.0168, 0.0171 | 0.0187 |

- **Eyes in the cellular world** (`sim/world.py`, off by default): the same layout on that world's fields. A
  periphery and a fovea see life as brightness and resource channels as colour, where the light falls; a third eye
  reads stress whatever the light. 20 channels in the observation's free slots.
- **Nothing beats the champion beyond the spread between seeds.** Seeding the evolution with MuJoCo-trained cores
  neither helped nor hurt. The champion is unchanged.
- The evaluation noise is the limit: differences of 0.003 cannot be told apart in 16 evaluations.

Also built, and only smoke-tested: `rl.cli train --anchor`, which holds the champion's weights near their values
while it learns a body in MuJoCo (the sibling's earlier finding was that learning a body overwrites the old world
in proportion to what is learned).

## What this says about the plan

1. **Vision is in, and nothing learned uses the trainer yet.** The eyes read a large change (a trainer up or down)
   and not a small one (a squat's depth). The first fix is in the retina: a finer fovea, or a trainer who stands
   closer and moves more.
2. **A computed retina is the way to train here.** Rendered eyes cost a hundred physics ticks a frame.
3. **A command needs a skill that is safe to attempt.** Four designs fixed three real faults and still ended in a
   robot that stays down. The get-up is too costly to fail for a condition to be learned on top of it.
4. **The two simulations do not yet feed each other.** Cores trained in MuJoCo come back to the cellular world no
   better as seeds, and the cellular world's measure is too noisy to see small gains.

## Not yet

- **Rendered images in training:** needs a batch renderer (Madrona, MuJoCo Warp; docs/42's references).
- **Eye movement:** the eyes are fixed; the neck would have to turn to bring a trainer into the fovea.
- **The robot seeing itself or a second robot in training:** the retina sees a floor, a sky and the trainer only.
- **A commanded get-up:** not learned, seen or heard.
- **Following a trainer's motion:** not learned; the squat is not readable at this resolution.
- **The anchor:** `--anchor` is not measured, so whether it limits forgetting is unknown.
- **Seeds:** the mirror task has two; the get-up runs with eyes have one each.
- **The open robot as learner:** `--body rpo23` with the trainer and the hands runs, and was not trained.
- **More open robots:** only Roboparty's RPO is in the sibling. A MuJoCo Menagerie humanoid needs a gains table, a
  default pose and foot and impact bodies (the sibling's `rl/rpo_body.py` is the pattern).
- **The tendon gate with eyes and ears:** a policy that sees or hears cannot be judged on the full model yet
  (sibling #70).
- **Thermal or other wavelengths:** the third eye reads range only.

## Next

1. Make the squat readable, then repeat the mirror task: a finer fovea (5 x 5 over 24 degrees), the trainer at 1 to
   1.5 m, and the probe above as the gate (a correlation above 0.8 before any training run).
2. Then the commanded skill on something safe to fail: stand and squat on command, by sight and by word, three
   seeds, with the trainer hidden and the coach muted as controls.
3. A paired, lower-noise evaluation for the cellular world (the same worlds and seeds for every checkpoint) before
   any more evolution is judged.
4. Eyes and ears in the sibling's tendon gate (its #70), so the mirror policy can be run on the full model.

The sibling carries 1 to 3 as its issues #75, #76 and #78, and the anchor's measurement as #77 (its PR #74 landed
the code).
