---
title: "52 - Champion v10 with longer-trained roots: 19 of 30 gate scenes against v09's 15, and what the open robot and the second generation showed (P-080)"
summary: "The runs stopped for memory in P-079 were run again, one at a time. With 300 more PPO iterations on the frozen trunk, v10 passes 19 of 30 named scenes of the tendon gate and v09 15, five seeds a side; v10 holds the 30 N push on four seeds and v09 on none. The sibling's champion file now carries the better roots (its release v0.6.1, same trunk). Both winds still fail everywhere. On the open RPO robot neither core's roots learned to stand, and the second-generation core is worse on this body"
section: "Learned control"
---

# 52 - Champion v10 with longer-trained roots: 19 of 30 gate scenes against v09's 15, and what the open robot and the second generation showed (P-080)

docs/51 ended with one background job stopped for memory. P-080 ("continue", then the choice to restart the runs
one at a time) asked for them. They ran serially overnight; nothing was reaped.

## Longer roots training

Each seed's roots (docs/51) got 300 more PPO iterations on the frozen trunk, with the same pushes and wind. The
tendon gate on the full model, five seeds a side:

| Core | Named scenes by seed | Random pushes by seed | Seeds that hold the 30 N push | Power standing still, by seed |
| --- | --- | --- | --- | --- |
| v09 | 3, 3, 3, 3, 3: **15 of 30** | 20, 20, 19, 19, 20: **98 of 100** | 0 of 5 | 17, 15, 47, 105, 55 W |
| **v10** | 4, 4, 4, 3, 4: **19 of 30** | 20, 20, 19, 20, 20: **99 of 100** | 4 of 5 | 73, 44, 23, 164, 39 W |

- Longer training lifted both cores by seven scenes (v10 from 12, v09 from 8). v10 keeps a lead of four.
- The whole difference is the 30 N push. Both head winds fail on every seed of both cores.
- The random pushes no longer tell the cores apart.
- Power is not better for v10: its median is 44 W against v09's 47 W, and the hand-written controller draws 3.6 W.

## The champion's body

The sibling's champion file now carries seed 1's longer-trained roots (its
[v0.6.1](https://github.com/displague/ai-embedded-dynamic-diversity/releases/tag/v0.6.1), PR #83, issue #82). The
trunk is the same, bit for bit.

| Scene | v10 as first shipped (v0.6.0) | v10 now (v0.6.1) | The hand-written controller |
| --- | --- | --- | --- |
| Stand 10 s, 10 N and 20 N pushes | Stands | Stands | Stands |
| 30 N push | Falls | Stands | Stands |
| Head wind 5 and 8 m/s | Falls | Falls | Stands |
| Named scenes | 3 of 6 | 4 of 6 | 6 of 6 |
| Random pushes | 20 of 20 | 20 of 20 | 20 of 20 |
| Power standing still | 60 W | 44 W | 3.6 W |

The seed whose roots ship was chosen on the gate itself. The five-seed table above is the comparison.

## The open RPO robot

Roots for the Roboparty RPO on each frozen trunk: 150 iterations, no demonstrations, two seeds.

| Core | Standing fraction at the end, by seed | Whole episodes stood |
| --- | --- | --- |
| v09 | 0.72, 0.69 | None |
| v10 | 0.73, 0.71 | None |

Neither stands, and the difference is within the spread between seeds. Whether the trunk that carries this
humanoid better also carries another robot better is not answered: roots alone, without a teacher, did not learn
RPO in this budget.

## The second-generation core

`g2-s11` scores higher than v10 in the sibling's legacy world. On this body, with roots on its frozen trunk:

| Core | Named scenes by seed | Random pushes by seed |
| --- | --- | --- |
| v10 (same recipe, docs/51) | 3, 2 | 20, 18 |
| `g2-s11` | 2, 2 | 19, 18 |

It loses the 20 N push on both seeds. Being better in the cellular world did not make it better here, so it is
not promoted.

## Not yet

- **The winds.** No core passes either one. A plain network (docs/31) passes 22 of 30 named scenes.
- **A second body.** RPO needs a teacher or a much longer run before it can compare trunks.
- **Body fitness inside the evolution,** generation by generation.
- **The get-up with a rooted core.**

## Next

1. Find out why the winds fail with roots when a plain network learns them: wider roots or a second root layer
   (the sibling's #81).
2. Give RPO roots a teacher (a plain RPO policy's demonstrations) and repeat the comparison.
3. Put a short roots training and a stand-in score inside each generation.
