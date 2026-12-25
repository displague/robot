# Decision log

Format: ID, date, decision, why, what would reverse it.

## D-001 (2026-10-25) Tendon-driven with winches, not servos at the joints

Why: a motor at every joint (InMoov style) puts mass at the extremities, needs a 180-degree servo
per DOF, and gets expensive past 40 DOF. Winches in regional banks keep limbs light, allow any
motor to drive any joint through PTFE sheath, and lock pose for free.
Reverses if: Phase 0 shows line wear or creep that homing cannot absorb.

## D-002 (2026-10-25) Braided PE fishing line in 2/4 mm PTFE Bowden tube

Why: < 2 % stretch, 130-900 N per strand at $10 a spool, slides in PTFE with near-zero friction,
and the tube is the one every printer owner has. Monofilament rejected for 10-25 % stretch.
Reverses if: abrasion at tube exits proves unsolvable with radiused lips (then Kevlar cord).

## D-003 (2026-10-25) One motor per tendon in regional banks; no central clutch-based tensioner

Why: a modulated printable clutch plus its actuator and encoder is not cheaper than a $4 N20, and
position control through slipping clutches is a research project. Packaging benefit of
"central" is kept by putting all winches of a region in one block.
Reverses if: the face needs 6+ DOF and a shared-motor cam/clutch bank proves simpler there.

## D-004 (2026-10-25) ROM parity, underactuated hands (7 motors per hand)

Why: human-looking range with a quarter of the actuators. One tendon per finger with 10/7/5 mm
moment arms produces a natural curl and adaptive grasp.
Reverses if: a task needs independent PIP control (unlikely for a home humanoid).

## D-005 (2026-10-25) W-mini = N20 100:1 without a worm; lock via gearbox + hold current

Why: calculator shows the worm costs half the power and makes a finger take 4 s to close. The
100:1 N20 closes in 0.5 s and still pinches 42 N peak; a 0.1 A hold is cheaper than a worm.
Reverses if: Phase 0 hold test fails (then ratchet + pawl, D-005b).

## D-006 (provisional, 2026-10-25) W-max = 775 brushed motor + printed 1:40 planetary

Why: walking is a goal (P-002), and the calculator's walking scenarios need ~65 W at the ankle
and ~35 W at the hip. The wiper motor peaks near 18 W and weighs 21 kg across the body: retired
for legs. The 775 + printed planetary is ~113 W peak, 0.45 kg, ~$11, and meets every walking
scenario with margin. Risk: printed PETG gears at 100 W.
Confirmed or reversed by: the Phase 2 entry test (one hour at 100 W on a rope brake, then to
destruction; must survive 2x the 20 N m walking peak). Fallback: 5010/5208 gimbal BLDC +
printed cycloid + SimpleFOC, ~2x the price, back-drivable.

## D-011 (2026-10-25) Walking and balancing are requirements, not stretch goals

Why: stated in P-002. Consequences: leg W-max chosen by walking power (D-006); pelvis and foot
IMUs, four force sensors per foot, AS5600 on every leg DOF; balance controller on the leg and
torso ESP32 nodes with no Pi in the loop; all leg motors in the pelvis and thigh so shank and
foot stay light; a series elastic element in the ankle plantarflexor tendon; roadmap Phase 5
(stand, balance) and Phase 6a/6b (static, dynamic walking) with exit tests.
Reverses if: nothing planned; the mass budget is the thing most likely to force a trade.

## D-013 (2026-10-25) Straight tendon runs are lined with hollow piercing needles; nothing is inserted mid-print

Why: suggested in P-003. Stainless hypodermic tubing in piercing-needle form is ~$13 per
hundred, cut to length with a rotary tool, and a press fit (OD + 0.1 mm) holds it in a printed
channel after printing. It removes channel abrasion, the main wear mode of a braided line in
plastic. Printed countersunk mouths take the bend; PTFE tube takes any curved path. The same
rule applies to every insert in the robot: liners, tubes, pins, bearings, magnets, heat-set
inserts all go in post-print, so there is never a print pause.
Reverses if: the cut needle rims prove impossible to deburr reliably at home (then PTFE liners
everywhere, at the cost of a larger channel).

## D-014 (2026-10-25) Reverse stroke: elastic for fingers, closed loop on one drum for everything else; crimp terminations

Why: asked in P-004. A closed loop (both ends of one line on one drum, wound opposite ways,
midpoint anchored to the joint pulley by a crimped stop bead) gives stiff motion both ways from
a single motor with no slack, provided both sides have equal moment arms and both runs are
sheathed. Fingers violate the equal-arm rule (9 / 6.5 / 4.5 mm palmar vs a different dorsal path),
so they keep the elastic antagonist. Pretension via a bicycle barrel adjuster on one sheath end.
Terminations: stopper knots for prototypes, fishing crimp sleeves and crimped stop beads for
production, a needle toggle for the highest loads. Mechanical stops in both directions on every
DOF are the homing reference.
Reverses if: Phase 1 wrist loops show the loop binding or creeping (then look at pulley radius
matching and sheath seating before anything else).

## D-015 (2026-10-25) Passive balance = locked statue + long feet + foot ballast; no bladder; reaction wheel deferred

Why: asked in P-005. A locked robot tips at ~18 N at shoulder height; foot length adds about
1 N per cm, 2 kg of shot per foot adds ~4 N. Passive ankle springs would need 176 N m/rad to
stand alone, beyond any elastic. A liquid bladder worsens lean (free-surface effect) and pumps
too slowly for stepping. A torso reaction wheel is the one "natural" balancer worth revisiting.
Reverses if: Phase 5 push tests show the ankle strategy cannot cover the gap between the statue
margin and the 20 N target (then the reaction wheel moves into Phase 6).

## D-016 (2026-10-25) Springs and compliance policy

Why: asked in P-005. Constant-force spools (or badge reels) replace elastic cords for finger
extensors in the Phase 1 trial; zero-free-length elastic counterbalance on shoulder flexion and
abduction cancels the arm's own 9 N m; series elastic ankle; closed loops pretensioned by barrel
adjuster except on neck and spine where a spring seat may self-tension. Compliance: tendon
stretch plus elastic antagonists plus drag slip as the safety floor, series-spring force
sensing (encoder minus joint sensor) feeding an impedance mode, and a limp mode for falls and
hand-guiding. Locked joints are deliberately non-backdrivable.
Reverses if: impedance mode proves too slow for safe arm contact (then add a true backdrivable
BLDC W-max on the arms).

## D-017 (2026-10-25) Two mechanical primitives: the knuckle chain and the ring joint

Why: asked in P-007. Generalising the finger shows that fork-and-tongue knuckles with tendon
channels cover 36 of the 50 DOF across 26 joint instances, and axial ring joints cover 8 more.
One generator (`chain.py`) now builds all knuckle instances from presets. Two rules came out of
it and are binding for the shell pass: joints that a later tendon must cross use bearings with
stub axles so the tongue centre stays solid and the crossing runs pass through the axis with no
coupling; and section width is sized by that routing check, not by strength.
Reverses if: the stub-axle press fit in PETG proves unable to hold under hip loads (then a
through-shaft with the crossing runs offset symmetrically above and below the axis, with the
resulting pitch-into-yaw coupling compensated in firmware).

## D-018 (2026-10-25) Ring joint: printed ball race on airsoft BBs, rotor as its own pulley, pin-in-track stop

Why: asked in P-009. The eight axial DOF get one generator (`ring.py`). A four-wall PETG race on
6 or 8 mm BBs is free and loaded through a plugged hole; a bought thin-section bearing stays as a
drop-in preset. The closed loop wraps the rotor rim itself, so the moment arm equals the joint
radius. Everything downstream passes through the bore on the axis (twist cost sqrt(L^2 + (rho
theta)^2)). The stop is a pin in an arc track of length 2 x ROM, hidden inside the joint.
Reverses if: the printed race wears or rattles in Phase 2 (then the 6808-class bearing preset,
same hub and rotor interfaces).

## D-019 (2026-10-25) Long bones are bought pipe, not printed shells

Why: suggested in P-009. Humerus, forearm, femur, tibia, spine and neck are undifferentiated
tubes between printed joint ends: Schedule 40 PVC/ABS in 1", 1-1/4", 1-1/2", 2", cut to length,
in printed sockets (OD + 0.4 mm) with two M3 set screws, tendons and wires inside. Stiffer than a
printed shell, a dollar each, and the print-time budget halves. PEX and vinyl rejected as too
flexible; aluminium tube or conduit is the stiffer upgrade.
Reverses if: the socket set screws loosen under leg loads (then a cross bolt through pipe and
socket).

## D-020 (2026-10-25) Simulation pipeline: skeleton.json -> URDF -> MuJoCo now, Isaac Lab later

Why: asked in P-009. One joint table feeds the Blender rig, the URDF and later the firmware, so
signs and limits cannot drift. MuJoCo loads the URDF directly and already reproduces the
balance doc's push margin (stands at 20 N, falls at 30 N). Isaac Lab is the target for Phase 6b
training, with primo's task layout and microban's walk conventions as references.
Reverses if: nothing planned; the next step inside this decision is MuJoCo spatial tendons.

## D-012 (2026-10-25) Every set of work records the prompt that caused it

Why: asked in P-002. `docs/prompt-log.md` holds each prompt verbatim with the files and
decisions it produced; commit messages quote the prompt ID and text for the work they contain.

## D-007 (2026-10-25) ESP32 limb nodes on CAN; Pi-class brain optional and deferred to Phase 4

Why: motion control needs nothing more than an ESP32 per limb; the brain is for autonomy only.
Buying it later costs nothing and avoids designing around a board that may change.

## D-008 (2026-10-25) Joint-side AS5600 angle sensing on every DOF

Why: tendon stretch, creep and drum wind-up make motor-side encoders lie about joint angle. $1
per joint buys the truth and makes homing and slip detection trivial.

## D-009 (2026-10-25) Blender for kinematics, ROM, excursion and mass; FreeCAD FEM for stress

Why: Blender has no FE solver. Its strengths (rigging, drivers, Python, rendering) are what the
kinematic side needs. Stress on the few life-critical parts goes to CalculiX via FreeCAD.

## D-010 (2026-10-25) Single waist joint, not a flexible spine

Why: one universal + yaw bearing delivers most visible torso motion at a fraction of the parts.
Reverses if: a use case needs a bending back (none planned).

## D-021 (2026-10-26) The simulation carries the drive train per DOF, and the driver's current limit sits below the clutch

Why: asked in P-010 ("will the tensions on the lines and other mechanisms be expressed").
`tools/export_mjcf.py` builds, for every DOF, a DC-curve motor on a gear hinge, a self-lock, a
stick/slip drag clutch, a drum, and the two one-sided elastic runs of the closed loop, from the
same calculator figures as the docs, so tensions, slack and slip are read per step. Building it
showed every winch class had stall torque above its clutch slip torque, so a saturated servo
slipped its own clutch; the firmware therefore limits motor current to 90 % of the slip torque,
and the clutch protects against external overloads only. The controller structure that works is
a position loop on the gear (motor encoder) with the joint sensor trimming the gear target, not
a voltage loop on joint error.
Reverses if: bench tests show a clutch that re-sticks cleanly under motor overload (then the
limit can move up to stall).

## D-022 (2026-10-26) Closed-loop pretension is 25 % of the continuous line force, not 10 %

Why: the loop's stiffness is 2k(n r_p)^2 while both runs are taut and half that once the
unloaded run goes slack. At 10 % the standing ankle load slackened one run and the ankle sagged
8 degrees; at 25 % every leg loop stays taut through standing, 20 N pushes and a quarter squat
(`13`). The cost is 72 N resting in each W-max loop, a tenth of the line's break strength.
Reverses if: creep at the higher rest tension proves faster than the re-home interval absorbs.

## D-023 (2026-10-26) W-mini joints (neck, wrist) get 25 mm pulleys; CAD presets to follow

Why: the chain presets' 10 mm neck and 12 mm wrist lugs give 1-1.3 N m/rad through W-mini lines;
the simulated neck cannot lift the head back from its stop and the wrist exceeds the continuous
rating holding 1 kg. The `--stiff-mini` variant (25 mm, 25 % pretension) fixes both in every test.
The `chain.py` wrist and neck presets have not been regenerated yet; the neck yaw already uses a
25 mm ring rotor. Alternative under this decision: move neck pitch/roll to the ring primitive.
Reverses if: a 2:1 tackle at the existing lug radius tests better than a larger lug.

## D-024 (2026-10-26) Standing balance is a centre-of-pressure controller on the capture point; the ankle is a torque source through its lines; no sagittal hip lean

Why: P-011 asked for the hip strategy toward the gauntlet. Building it in `tools/sim_tendon.py`
showed the previous ankle loop (angle offsets from the CoM error) could not hold a sustained
15 N chest push because its velocity estimate was wrong and it never asked the sole for more
than a fraction of what the toe line allows. The loop that works: the CoP the feet must produce
is (1 + k)(x + v/omega) plus an integral on the CoM offset, clamped 30 mm inside the toe and
heel lines; the ankle torque that puts it there is converted to a gear position through the
measured line stiffness (the lines are the series spring), with a disturbance observer that
turns the CoM acceleration the IMU sees, less what the measured CoP explains, into an external
force, so a push is answered in the first 100 ms. With it the ankle alone holds a sustained
15 N and a 30 N impulse; 40 N needs a step. A hip lean against the push was tried in three
forms (slow lean back, fast lean back, flexion toward the push): every one lifted the heels
through the reaction on the pelvis and fell sooner than the ankle alone, so the sagittal hip
term is in the code with zero gain. The ankle may lock (zero power) only after its torque
demand has been steady for a second; locking and unlocking inside the loop rocked the sole.
Reverses if: the real line stiffness differs from k = EA / (n L) by more than the integral can
absorb (then tension sensing at the ankle, already planned for Phase 6b, closes the torque loop).

## D-025 (2026-10-26) The simulation's collision shapes are the printed envelope, and self-collision is on

Why: P-011 asked whether the segments could pass through each other. The MJCF now carries
capsules (thigh 60 mm, shank 50, upper arm 45, forearm 35, neck 35, head 80 radius) and boxes
(pelvis 280 x 160 x 100, trunk 260 x 160 x 400, hand 80 x 30 x 180 mm) instead of 50 mm sticks,
with MuJoCo's default contact filter (parent and child never collide, everything else does).
Zero body-to-body contacts occur in standing, the squat and an arm bend; the hinges sit at the
bone heads so adjacent segments cannot separate or interpenetrate. Masses are unchanged. The
winch gear and drum discs are visual only.
Reverses if: shell geometry from `chain.py` and `ring.py` replaces the primitives (then the
primitives become the collision proxies of the meshes).

## D-026 (2026-10-26) Lateral weight shift is a hip-roll parallelogram with the ankles following geometrically; feet are grounded by load, and the planner declares the swing foot

Why: the first lateral loop let both ankles run CoP control in double support and oscillated,
swinging 100 N between the feet with a 10 mm CoM motion: two planted legs are a closed chain,
and an ankle roll inside it is a very stiff way to move weight. Now the hip rolls shift the
pelvis (P + I + D on the lateral CoM error, slewed at 0.15 rad/s), the ankle rolls follow with
the opposite angle so the soles stay flat, and only a stance foot in single support runs the
lateral CoP loop. A foot counts as support when its force sensors carry more than 5 % of the
weight (15 % to re-enter) and the planner has not declared it the swing foot. With this the
robot puts 95 % of its weight on one foot with the CoM over that sole; the single-support hold
itself is still open (`14`).
Reverses if: a whole-body (QP) controller replaces the cascade; then the chain is handled by
the optimiser and the ankles can take part again.

## D-027 (2026-10-27) Single support: the stance ankle positions the leg, the stance hip levels the pelvis, one capture-point loop commands both; the swing foot comes up behind

Why: the one-foot hold of `14` fell within a second of the lift. The trace (`15`) showed four
separate causes, each masking the next: the stance ankle's target stepped by the shift angle at
the mode switch; the torque-mode ankle dropped its proportional term and went soft at the lift;
the velocity estimate saw the support reference jump; and the knee-first lift pushed the sole
into the floor. With those removed, the controller that holds is: the stance ankle in position
mode keeping the parallelogram term, the stance hip commanded from the lateral capture point
(1.5 rad/m, 1.0 rad/(m s), 0.5 rad/s slew; sign measured: + stance hip roll moves the CoM left
because the ankle target follows the hip and the leg leans over the foot), the swing foot
folded 10 degrees of hip and 50 of knee with the sole level so it hangs 0.2 m behind the stance
foot, the swing hip at 3 degrees of abduction, a foot leaving support only after 0.15 s unloaded
unless the planner declared it the swing foot, and the disturbance observer at 0.25 s in single
support. Exit test of `06` Phase 5 passed in simulation: 10 s on one foot, CoM within 5 mm of
the sole centre in steady state.
Reverses if: stepping needs lateral authority beyond the sole (then a trunk-roll hip strategy
is added on top, with the heel-lift reaction of `14` to manage), or the real sole's CoP
measurement is too noisy for the 0.25 s observer.

## D-028 (2026-10-27) Hip roll on the 60 mm pulley with tackle 3

Why: in single support the stance hip roll carries 15 to 25 N m (the trunk and the swing leg
hanging off it). On the 50 mm pulley with tackle 2 the loop's pretension range is 14 N m, so one
run is slack 27 % of the hold and the loop is half as stiff whenever it matters; on 60 mm with
tackle 3 the range is 26 N m and the run is slack 7 % of the time, with the same 288 N rating on
the line (232 N peak, SF 3.8). The controller of D-027 holds on either; the pulley is for the
lines staying taut, which is what the tension sensing of Phase 6b will rely on. Cost: a 60 mm
pulley at the hip and one more strand. `export_mjcf.HIP_ROLL_60` is now True; `--hip50`
restores the old geometry for comparison.
Reverses if: the hip housing of `11` cannot take a 60 mm pulley at the roll axis (then tackle 3
on 50 mm, range 22 N m, is the fallback).

## D-029 (2026-10-27) The static step is planned from measurement, with the leading knee as a torque source

Why: the first static step (`16`) fell eleven different ways, and the controller of `14`/`15`
needed only small changes (the swing ankle in position mode, the sagittal ankle torque shared by
the CoM position between the soles, CoP limits from the soles on the ground). The rest is the
planner: every leg pose from geometry (the leg leaning most straight, the others' knees from the
law of cosines) on the feet, CoM and hip positions as measured, the hip offsets held through each
transfer; the leading knee of a staggered stance as a torque source carrying its share of the
weight (a bent knee held in position gives as its lines stretch and the foot flickers on and off
the floor); the trailing foot declared the swing foot once a transfer has unloaded it below a
tenth of the weight; placement in two moves (level to 40 mm above the mark, then down); the arms
held 10 degrees clear of the thighs. The step completes on the baseline and on `--hip50`, with
every leg line inside its rating on the baseline (255 N of 288). No winch class or pulley
changes; on `--hip50` the hip roll reaches 304 N, which confirms D-028.
Reverses if: a learned policy (hub task `policy-training-humanoid-tendon32`) steps more reliably
than the planner, or the real knee's line stiffness is too low for the torque mode to hold a share
of the weight.

## D-030 (2026-10-27) The ground-contact debounce advances once per control step

Why: the debounce timer advanced on every call to `Rig.soles()`, and the balance loop, the
planner, the trace and the recorder all call it, so watching the robot changed what it did; the
same step stood in the console and fell in the recorder. It now advances once per step in
`control()` and every other call reads it. `UNLOAD_T` is 0.075 s, which is what the controller of
`15` was tuned on (0.15 s counted twice a step). The gauntlet is unchanged to the joule except the
one-foot hold (still stands, 27 W to 38 W). On the robot this is the firmware's contact state:
one estimate per control tick, read by everything else.
Reverses if: never; a controller whose state depends on how often it is observed is a bug.

## D-031 (2026-10-27) Learned control trains on a fast stand-in and is judged on the tendon model

Why: the tendon model (`13`) is the truth about lines, slack, clutches and locks but runs well under
real time; PPO needs hundreds of millions of steps. `tools/export_standin.py` makes a stand-in of the
same skeleton with each drive train as one position servo (line-loop stiffness, motor back-EMF damping,
clutch slip torque) that runs at about 190,000 control steps per second on this machine's 24 cores,
and exports per DOF the figures for the same damage gates (line force from joint torque, rating,
pretension). Training happens there, in the sibling project (`feat/standin-rl`); a policy counts only
once it passes on the tendon model (`17`). The policy network is the sibling's model core grown from
its champion, and the hand-written controller of `14` to `16` is a teacher (`tools/record_teacher.py`,
`Rig.applied`): cloning it first was the largest effect in the first ladder (90 % standing under pushes
against 45 % from random weights). The first gate run fails (the cloned policy leans over within 10 s
on the tendon model), so the stand-in has to grow the drum locks and the slack run next.
Reverses if: the gap cannot be closed in the stand-in, in which case training moves to a GPU port of
the tendon model itself (MJX or Isaac Lab with the tendon equalities), or the hand-written controller
stays the controller of record and learning is kept to residual corrections on top of it.

## D-032 (2026-10-28) W-mini presets regenerated: neck pitch/roll 25 mm lugs, wrist 18 mm; both sections widened

Why: D-023's fix, now in the CAD. Measured on the tendon model, holding the head standing still: 10 mm
neck lugs 82 N on a 37 N line, 18 mm 37 N, 25 mm 29 N; a 2:1 tackle at 10 mm gave 28 N standing but fell
in the one-foot hold. The wrist with 1 kg in the hand: 12 mm 78 N, 18 mm 72 N, 25 mm 57 N; no lug size
brings the hand's pitch line under 37 N there, so the wrist takes 18 mm (the size its 66 mm section
allows without growing the hand) and the hand load stays a W-mini rating question. A larger lug needs a
wider tongue for the yaw runs: neck 52 x 42 -> 80 x 52 mm (the neck capsule in the model grows from
35 to 40 mm radius), wrist 58 -> 66 mm wide with a 3 mm shell. Pretension is unchanged (the
`--stiff-mini` variant's 25 % was not needed). Effect on the gauntlet: the neck is within its rating
standing, in the 10 and 20 N pushes, the squat and the weight shift, at it in the arm hold (38 N), above
it in the 30 N push, the sustained push and the one-foot hold (42 to 54 N); the 40 N push now stands; the first static step now falls
(the right foot lands 22 mm long, then the planner places the left 333 mm behind), the same failure the
`--stiff-mini` variant showed, so the swing-leg controller is next on this branch.
Alternative: a 2:1 tackle at the old lug (kept the section, fell in the one-foot hold); neck pitch/roll
on the ring primitive (D-023's alternative), not needed at this load.
Reverses if: the printed neck's mass at real infill exceeds the skeleton's 0.3 kg budget enough to move
the head's CoM, or the bench test of the W-mini line rating comes in well above 37 N.

## D-033 (2026-10-28) The swing leg is placed by world-frame IK on the model's own chain; step changes are judged on a 6-variant grid

Why: placing the swing foot from the planner's geometry relative to the CoM and hips lands it 18 to 29 mm
long, and correcting it from the measured foot fought the balance loop (`16`). IK on a scratch copy of the
model from the low-passed measured pose puts the ankle on a path fixed on the floor; landings come within 0
to 13 mm. Holding the free foot's width in the world as well removes the 3 Hz lateral ring of single support
that the parallel-roll scheme fed. Judging on one deterministic run misled every earlier step change: the
open-loop step stands in 1 to 2 of 6 variants of model and step length, so `tools/step_sweep.py` is the test.
The IK stays off by default (`SWING_IK`) until the step stands on the grid, because the weight transfer, not
the landing, is where most variants fall (`18`).
Alternative: a learned swing-leg policy on the stand-in (docs/17), with this IK as its teacher.
Reverses if: the bench robot's joint sensors and IMU are too noisy for a per-step IK at 1 kHz (then the IK
runs on the planner's model and only the slow pelvis attitude is fed back).

## D-034 (2026-10-28) The drums do not self-lock while the robot steps; the step's transfers come from planned geometry in stages

Why: with locks on, the weight shift rocks the body foot to foot at 1 to 2 Hz (+-33 N per foot): a drum locks
when its joint is still and on target and releases when the balance loop moves the target, a stick-slip cycle
inside the loop. Turned off from the first weight shift to the end of the centring, the ripple drops to
+-5 N, the step becomes repeatable, and with the transfers rebuilt (`19`) it stands in 14 of 14 grid variants
with both feet within 4 mm, no line above its rating, and 444 J instead of 1259 J. Locks stay the standing
hold (zero power once the robot stands still).
Alternative: keep locks and widen their hysteresis or lock only joints whose targets are steady (the ankle
roll at 1 deg of tolerance cut the ripple to +-28 N only).
Reverses if: the bench winch shows real holding current costs far above the model's, so that stepping
unlocked drains the battery (then lock per joint, only the stance leg's unloaded axes), or the real drum
releases without the stick-slip the model has.

## D-035 (2026-10-28) The parts list names the parts the model is built from; the neck and wrist motors are bought by name

Why: asked in P-028 ("Are there specific parts that can be recommended"). The line ratings and margins of
docs 13 to 19 come from `tendon_calc.py`'s motor figures, so `05` now names a part per drive with those
figures: the neck and wrist W-minis are Pololu 298:1 HP 6V (the model's motor; no-name N20s deliver 60 to
70 % of it, hobby encoder N20s far less), the fingers and face stay 100:1 of any brand (D-005), the W-max
775 must be rated about 12 000 rpm at 12 V. Prices checked against live listings put the full body at
about $1,940 (the 2026-10-25 estimate was $1,070).
Alternative: every W-mini a no-name N20 (~$1,750), with the neck and wrist re-rated in the model first.
Reverses if: the Phase 0/1 bench test measures a no-name 298:1 N20 at the model's stall torque (then buy
budget motors throughout), or a part in the model changes (then its row in `05` changes in the same commit).

## D-036 (2026-10-28) The mass is rolled up from the parts, not budgeted; the 20 kg model stays the baseline until mass comes off

Why: hub task `printed-mass-rollup` (P-031). `tools/mass_rollup.py` adds every generated part at print
settings, the parts with no generator yet and the bought parts' listed weights: about 26 kg against the 20 kg
budget, half of it the 21 W-max drives (12.4 kg). On those masses (`ROBOT_MASSES`) the model stands through
the gauntlet, but the one-foot hold's stance ankle line peaks at 306 of 288 N and its clutch slips, and the
step stands in 11 of 14 grid variants (14 of 14 at 20 kg). The controllers were tuned at 20 kg, so the
committed model keeps `skeleton.json`'s masses; every change to the legs or the balance is also run with
`ROBOT_MASSES` on the roll-up, and the mass budget is now the roll-up's total.
Alternative: switch the model to the rolled-up masses now and re-tune the step and the hold on them.
Reverses if: mass comes off to about 22 kg or less (then the model moves to the roll-up), or the parts are
built and weighed.

## D-037 (2026-10-28) The landed leg's press is found from the foot's load, not set

Why: hub task `step-mass-robust` (P-035). A fixed 20 mm press on landing was right only for the 20 kg model:
on the rolled-up masses (`20`) it kicked the landed foot back up and rolled the body over the stance foot
(11 and 2 of 14 grid variants), and a zero press broke the 20 kg model. The transfer now settles the landing
first, deepening the press while the landed foot carries less than 15 % of the weight and holding it once
the foot is loaded and the CoM still. The step stands in 42 of 42 variants (2 models x 7 lengths x 3 mass
sets), landings within 4 mm; the rest of the gauntlet is unchanged.
Alternative: a press scaled by the measured stance-leg sag, or a press per mass set.
Reverses if: the real foot's load sensor (FSRs, docs/07) is too noisy or slow to close this loop; then the
press from the measured hip height above the stance ankle.

## D-038 (2026-10-28) The drums lock only when the whole robot is still, and every lock releases on a push

Why: hub task `locks-off-while-balancing` (P-036). D-034's finding holds beyond the step: the per-drum lock
rule hurts any active balancing. With locks as they were the hand-written controller stood 184 of 200 random
pushes; with none, 199. Now no locks while the weight shift and the one-foot hold run, and a whole-body gate
(`LOCK_STILL`): a drum may lock only after the CoM has moved under 20 mm/s for 0.5 s, and every lock releases
once it moves over 80 mm/s. 199 of 200 pushes stand, every gauntlet scene stands, energy is lower in 9 of 11
scenes (the one-foot hold 562 J against 811; standing 12 J against 21), the step grid stays 42 of 42. The
arm-with-a-load scene costs more (162 J against 114): unlocked, the balance loop sways under the load.
Alternative: the gate on the legs only (197 of 200) or on all but the arms (198 of 200).
Reverses if: the real drums' hold current or lock wear makes frequent release costly, or the IMU-based CoM
speed is too noisy to gate on.

## D-039 (2026-10-28) A transfer starts from the crouch the stance leg has

Why: hub task `gait-cycle-static` (P-037). The walk generalises the step (`take_step(r, n_steps)`); from the
second step on the stance leg is crouched when the transfer begins (TP_KEEP_CROUCH), and the transfer's settle
planned it straight, so it straightened at the plan's slew rate, threw the body and kicked the new foot off
the floor. The walk stood in 16 of 42 grid variants (2 of 28 on the rolled-up masses). Starting the transfer
from the stance leg's crouch (none after the first lift) makes it 42 of 42, landings within 6 mm; the single
step is unchanged.
Alternative tried: the CoM further forward after each transfer, a deeper crouch, the stance hip sinking while a
straight swing leg cannot reach the floor (all worse or no better; flags off).
Reverses if: a gait without the kept crouch (straight-legged stance) is wanted; then the swing needs the reach
another way.

## D-040 (2026-10-29) No bench tests before buying: motor figures are sourced ranges and the design must hold across them

Why: the owner will not buy motors until the outcome is reasonably certain and cannot run the bench tests
(P-038). So the figures the model runs on (stall torque, speed, current, gearbox efficiency, line strength)
come from sources (datasheets, the sellers' curves, reference projects that published measurements, the
physics of the motor's own numbers), each with a low and a high value and where it came from, and a build is
only recommended if the walk, the one-foot hold and the push set stand at the pessimistic end of its range.
The bench tests (`bench-load-tests`) become checks after purchase, not gates before it.
Alternative: buy one of each motor and measure (the owner declined: cost and time before the design is sure).
Reverses if: the owner gets the parts in hand; then the measured values replace the ranges.

## D-041 (2026-10-29) A motor case moves the parts, not the settings; lines are anchored by wraps, not knots

Why: docs/24 (P-038). With `ROBOT_MOTORS=low|nom|high` the model runs every drive and line at one end of its
sourced range. What the builder sets stays put across the cases: the pretension (barrel adjuster, from the model's
continuous rating), the clutch's slip force (a third of the spool label, or 0.95 of the motor's stall) and the
line stiffness. So a weaker line shows as a lower safety factor at the same clutch, and a weaker motor as less
margin over it, instead of the model quietly re-tuning itself. And since a knot carrying the load keeps 0.3 to
0.75 of the label (Instron knot tests) and a crimp on bare braid slips, every line is wrapped at least three turns
on the drum and on the joint pulley before its crimp; the line's effective strength is then 0.72 / 0.90 / 1.10 of
the label, never under 2.2 times the clutch force.
Alternative: the clutch and pretension re-derived from each case's figures (hides the weak-line case); knots or
bare crimps (at 0.3 of label the line breaks before the clutch slips).
Reverses if: a bench check after purchase shows the wrapped anchor slipping or the braid failing on the drum
before the knot figures would.

## D-042 (2026-10-29) Wind is MuJoCo's drag on each body; a sustained force is carried by leaning into it

Why: hub task `wind-gauntlet` (P-038, docs/25). Wind is `opt.density` 1.2 and `opt.wind` set every step (the
inertia-box drag of each body's shell: 26 N at 10 m/s head-on, CdA 0.43 m^2, centre of drag 0.95 m up), the mean
plus Ornstein-Uhlenbeck gusts. Standing, the robot fell at 10 m/s head-on (8 stood) for two reasons, fixed:
(1) a wind building up slowly keeps the body still, so the D-038 gate locked every drum and the locked ankles
carried a growing load until the body tipped; the gate now also resets when the disturbance estimate has moved
20 mm since the body went still (`LOCK_RELEASE_D`). (2) The balance loop held the CoM over the sole centre and
carried the force on the CoP alone (about 21 N, 9 m/s); it now leans (`LEAN`): the slow part of the disturbance
estimate (`LEAN_TAU` 0.4 s, lateral `LEAN_TAU_X` 1.5 s, beyond a 20 mm dead band, at most 80 mm) moves the
ankles' planned angle and the lateral shift's target, so the CoP returns toward the sole centre and gravity
carries the force. The capture-point integral alone could not do it: the ankle is a spring about its planned
angle and the integral can hold only ~25 N m of it off the plan. The ankle part fades out in a staggered stance
(`LEAN_STAGGER`), where tilting both ankles fights the legs.
Alternative tried: the lean through the integral alone, faster integral gains (no change); no dead band (the step
and pushes cost 10 to 20 % more); a 0.4 s lateral lean (192 of 200 random pushes).
Reverses if: a learned controller carries wind better, or a stepping strategy (a capture step downwind) replaces
the lean for gusts beyond the sole.

## D-043 (2026-10-29) Contact creep is a model artifact: the step and the walk are judged with the feet held

Why: P-039 (docs/25). MuJoCo's soft contact lets a loaded foot slide slowly under a sustained side force, at any
friction: in a 10 m/s head wind both feet slid 78 mm in 20 s at 16 % of a friction of 1.0, which a real sole does
not do. With the no-slip solver (`NOSLIP=5`, 1.6 mm) the gauntlet and the standing wind map are unchanged, seed by
seed, but the step grid stands 23 of 42 and the walk 16 of 42: the transfer relied on the feet
creeping apart. Until the transfer is fixed, the default stays the soft contact and its results stand with this
caveat. A step or walk change from here on is also run with `NOSLIP=5` and `FLOOR_MU=0.4` (a hard floor's
friction). Once the step passes those grids, `NOSLIP=5` becomes the default.
Alternative: an elliptic cone with impratio 10 (5 mm of creep, no extra cost), kept as a fallback if no-slip is
too slow for the teacher data. A compliant sole in the model (a few mm of elastic shear) is the physical middle
and may replace both.
Reverses if: a printed sole on a bench shows centimetres of creep under a steady side load (it should not).

## D-044 (2026-10-29) Silicone pad feet, a 1 kHz balance loop, and bowing as the next wind strategy

Why: P-040 (docs/26). (1) Feet: an adhesive silicone non-slip pad (1 mm, bonded with 3M 9448A on its adhesive
side) on every sole, friction low / nom / high 0.5 / 0.9 / 1.2 (sourced from rubber figures; no silicone figure
found). It shears by microns, so the held-feet model (`NOSLIP=5`, D-043) is the right one. (2) Sensors: on
modelled sensors (`tools/sensor_sweep.py`) the wind is felt as well as from the simulator's truth; what breaks is
latency: 10 ms loses the 40 N push, 5 ms stands. The balance loop runs at about 1 kHz on the leg nodes, IMU and
foot loads to motor command within 5 ms (docs/04's 200 Hz loop stays for the joints). Calibrated FSRs and load
cells score the same; uncalibrated FSRs (15 %) stop the step at the lift gate. (3) Wind: bowing 35 deg into a
head wind raises standing from 12 to 14 m/s steady and 10 to 12 with gusts, if begun within about a second of
the lean nearing its limit and done in 0.5 s; squatting, folding the arms, turning the hands and twisting do not
help. A bow reflex is the next wind work; nothing posture-based helps from the side.
Alternative: FSR 402s alone (their 20 N range needs a load-sharing pad and per-sensor calibration); a load cell
per corner is the safer part, decided after the step works on held feet.
Reverses if: the pad measures under 0.5 on a ramp, or the balance loop cannot close in 5 ms on the ESP32.

## D-045 (2026-10-29) One main pack in the pelvis; the logic on its own supply; energy per metre judges the W-max

Why: P-041 (docs/27). On the sourced motor figures the 26 kg build walks at 59 W of motor power (peaks 63 A),
standing 14 W; a 111 Wh pack walks about 18 m in 1.2 h, and wind up to what the walk survives changes that by
under 10 %. Nearly all of it is the W-max holding the body through the 775's 66 A stall current. USB power banks
cannot feed the drives (5 V, 1 to 3 A, low-load cut-off), store less per kg than the LiPo, and in the legs add
swing mass on the weakest drive. So: the main pack stays in the pelvis (a second pack or 21700 cells in the spine
pipe if more is needed); the 5 V logic gets its own supply (a buck with hold-up capacitance, or one bank with an
always-on mode) so a 63 A peak cannot brown out the balance loop; and the W-max choice (`wmax-stands-at-low`) is
also judged on walking energy per metre at the sourced nominal. More ESP32 nodes cost about 0.3 W each and are
not a constraint.
Alternative: banks distributed in the bones (rejected above); a larger pack (linear runtime, but its mass costs
energy per metre and W-max margin).
Reverses if: the drives move to a self-locking or higher-ratio stage that holds the stance without current,
making the electronics the main load.

## D-046 (2026-10-31) The transfer has no hold after its sagittal stage

Why: P-045 (docs/27, docs/23). The 1 s hold after the transfer's sagittal stage (`TP_HOLD`) is not needed. Without
it, the step grid and the walk grid stand 42 of 42 on soft contact, and the held-feet walk stands 21 against 23,
within that grid's scatter (11 to 24 across P-045's sweep). The walk takes 92 s instead of 99, and its energy on
the 26 kg build at the sourced nominal drops 4 % (5.90 to 5.68 kJ, 14.7 to 14.2 kJ/m).
Alternative: the other stages shorter (`TP_A` 2 s stands 39, `TP_B` 2 s 41); `COM_REF_BACK` (the CoM target toward
the ankle) saves a third of standing power but drops the arm hold and the walk grid.
Reverses if: a gated transfer needs a settled CoM between its stages.

## D-047 (2026-11-01) Tackles stay at 2:1 and 3:1; no 6:1 block

Why: P-046 (docs/27). The owner asked about a 6:1 hoist. The joints already use 2:1 and 3:1 tackles. A 4:1 ankle
pitch cuts the 26 kg walk's energy by 6 % and keeps both grids at 42 of 42, but the gauntlet's 1 kg arm hold then
falls: the slower ankle cannot catch the lean. 6:1 saves no more than 4:1 and loses two walk variants. A 6:1 hip
roll halves the balance loop's roll speed, and the walk falls. Real sheave friction (about 88 % through a 6-strand
block, not modelled) and n times the line travel make it worse.
Alternative: a 4:1 ankle with the arm hold retuned; `TACKLE_OVERRIDE` keeps that one setting away.
Reverses if: a faster ankle drive or a retuned arm hold makes 4:1 pass the gauntlet.

## D-048 (2026-11-02) Ceramic ring guides at bends and mouths; needles stay in straight runs; sheaves stay in tackles

Why: P-048 (docs/02). Fishing-rod guide rings and textile thread-guide eyelets are polished alumina or SiC made
for braided line rubbing at an angle, at about $0.15 each in repair kits. A needle liner is a tube for straight
runs, and the line's bends today sit on printed countersinks and PTFE ends, which are the softest surfaces it
rubs. A ring is a fixed surface, so it pays the capstan loss on every degree of wrap: fine to about 30 to 45
degrees, but in a 180-degree tackle wrap it would lose a quarter to half of the force against a sheave's 3 to 5 %.
Provisional until `mu` for braid on ceramic is measured.
Alternative: needles and PTFE only (D-013 as it was); sheaves at every bend (heavier, more parts).
Reverses if: the capstan test finds `mu` for braid on ceramic above about 0.25, or pressed rings work loose in
PETG.

## D-049 (2026-11-03) A carried bag hangs on a passive palm hook or forearm strap, not the finger grip

Why: P-049 (docs/28). With the planned 100:1 finger motors, a hook grip on a bag handle holds about 2.4 kg
continuously: each flexor pulls 0.55 times the bag's weight through its 6.5 mm moment arm at the PIP. So bread and
eggs are at the edge, and a gallon of milk is past it. The arm and legs carry more: lifted over 1.5 s, the 20 kg
build stands with 11.3 kg in one hand, and walks with 3.9 kg (a gallon of milk). A printed J-hook at the heel of
the palm, or a strap loop on the forearm, carries the bag at no power, and the hand only places the handle.
Alternative: the 298:1 grip motor in the fingers (about 6.9 kg continuous, but a 1.6 s close).
Reverses if: the fingers get a lock (a ratchet or a self-locking stage) that holds a closed grip without current.

## D-050 (2026-11-03) The stand-in carries the drive's cascade, fitted to the tendon model; the learned stand policy is not used yet

Why: P-050 (docs/29). On step responses the old stand-in's joints were slow and soft (a held knee reached 16 % of a
step in 1 s, the tendon model 91 %): its damping was the motor's back-EMF at the joint, and it had no integral
action, where the firmware's outer loop trims out the line stretch. The stand-in now has 0.1 of that damping, a
30 ms target lag and the outer loop (`outer_loop` in its JSON, run by the training environment), fitted on six
joints (error 0.84 against 2.41). Retrained on three seeds, policies on either stand-in stand 10 s on the tendon
model; the refit's gain on the gate is within the seed spread. No policy passes the 30 N push and the 8 m/s wind
together, and they use 50 to 130 W standing still against 3.6 W, so the hand-written balance stays.
Alternative: keep the plain servo (simpler, and as good on the gate so far); fine-tune on the tendon model.
Reverses if: a policy passes the whole gate within the hand-written controller's power, on more than one seed.

## D-051 (2026-11-04) Learned control order: settle whether the sibling's core helps, then rests and locks, then other bodies

Why: P-051 (docs/30). The gains so far come from cloning the hand-written controller; the sibling's core beat
random weights of its own architecture on one seed, and there is no plain-network baseline. Rests and locks are
the furthest gap (15 to 35 times the power), but under a policy the tendon model's stillness gate never runs, so
no lock can engage in the gate; that is fixed before any training for it. Cross-training on other MuJoCo bodies
(only RPO so far, one seed) is worth its cost only if the core helps. Order: sibling #51 with a plain-network arm;
rests and locks (the gate's stillness and power first, then the stand-in's power and lock, then three seeds); #50;
#49; multi-body training. The sibling's voxel-world issues (#8, #9, #13, #16, #17, #18) are parked.
Alternative: rests and locks first (the user's first idea); the seed study first is cheaper and decides whether
the rest of the sibling work is worth doing on this robot.
Reverses if: #51 shows no difference between the core and a plain network, then the robot's learned control uses
a plain network and the sibling's work for this robot stops at what it already gave.

## D-052 (2026-11-04) The learned stand policy is a plain network; rest is trained with held loads; the drums may lock under a policy

Why: P-052 (docs/31). Over five seeds on the tendon gate, a plain MLP of the core's size beats the sibling's grown
champion core in every arm (cloned: 22 against 17 of 30 named scenes, 98 against 89 of 100 pushes; uncloned: 18
against 0). D-051's reverse condition is met, harder: the robot's learned control uses a plain network, trained
with the sibling's `rl/` trainer; the sibling's core and pretraining stop at what they gave (the trainer, the
gate, RPO transfer). `Rig.still_gate` lets the drums lock under any controller, as the firmware's gate would, and
the gate counts power. Training the fast stand-in to rest failed (exploration noise keeps the drums unlocked;
less noise does not transfer); training with 0 to 4 kg in one hand cut median idle power from 175 W to 38 W (best
10.6 W) and is kept. The hand-written balance stays: no learned policy holds the 8 m/s wind or rests within 2
times its power.
A plain GRU of the same size does as well as the MLP (20 of 30, 100 of 100), so memory is not what the core adds.
Alternative: keep the core for its RPO transfer (a reliable head start on a new body).
Reverses if: a core (or a recurrent network) beats the plain network on the gate over five seeds.

## D-053 (2026-11-04) Getting up is a dynamic rise from a half-kneel; the 8 m/s wind waits for the ankle's torque mode in the policy

Why: P-052 (docs/32). With the ankle's 20 degrees of dorsiflexion no one-leg pose puts the CoM over a flat foot below a
pelvis height of 0.90 m (`tools/rise_static.py`; 0.85 m before the P-053 review fixed its sole offset); more ankle range helps only to 0.80 m before the knee and hip drives
run out. A two-knee kneel does not rest; one half-kneel does. A learned lunge from it rises 61 % of the time in the
stand-in, with the forearm lines at 2.3 times their rating. For the wind: drag agrees between the models, widening
the action range and an all-windy tendon fine-tune both failed; the ankle line's stretch under a steady
lean, which the hand-written controller handles in torque mode and the policies do not have, is part of it: with the
hand-written ankles under them, 2 of 10 policies hold the 8 m/s wind (0 alone) and 9 of 10 the 5 m/s (7 alone);
trained with their own ankles in torque mode, 0 of 10. The policies miss the balance loop's ankle strategy, not
its drive mode. As a hybrid (the hand-written balance loop on the ankles, plus its hip lean and hip-roll shift added to
the policy's hip targets; the policy on every joint but the ankles) two plain policies pass
all six named scenes, at the cost of push recovery (77 of 100 random pushes against 98 alone).
Alternative: more ankle dorsiflexion (a geometry change in the shank-foot joint) for a slower rise; hands in the
get-up.
Reverses if: a policy holds the 8 m/s wind without the hand-written ankles, or a slow rise is found with the hands.

## D-054 (2026-11-05) The repository is public, without a licence yet

Why: P-054. At v0.4.0 the design, the models and the learned-control results are documented end to end, and the
sibling project is already public. A pre-publication audit of all history found no credentials, keys or tokens, no
local paths, only GitHub noreply and Anthropic noreply addresses, and no file over 6 MB (the largest are the
gauntlet and step GIFs). The prompt log, which quotes every prompt verbatim, and the Agent Hub references
(`docs/references.md`, the project-loop skill) are published as they are.
Alternative: stay private until something is printed.
Not yet: a licence (settled by D-055).
Reverses if: something that should not be public is found in the history.

## D-055 (2026-11-05) Code is MIT; the printable designs are CC BY-SA 4.0

Why: P-055. The user's choice: MIT for code in this repo and the sibling; CC BY-SA 4.0 for the printables (the
generated STLs and release STL zips, the part geometry the generators define, the part renders), so prints and
remixes are free but derived designs stay open and credit the project. `LICENSE` (MIT) and `LICENSE-PRINTABLES.md`.
Settles D-054's "Not yet".
Alternative: CERN-OHL-S for the hardware.
Reverses if: the user changes it.

## D-056 (2026-11-05) Sitting: a CoM-keeping descent and a trunk-swing, knee-led rise; the spine's drive and the forward reach set the lowest seat

Why: P-056 (docs/33, hub task sit-and-stand-chair). On the 20 kg model the robot sits on and stands again from
0.40, 0.45 and 0.50 m seats, with or without armrests, and not from 0.35 m (it sits but cannot rise). The hip's 110
degrees of flexion, the ankle's 20 degrees of dorsiflexion and the spine's drive (the arms held forward load it past its
29.7 N m clutch) stop the CoM 6 to 10 cm behind the sole centre at seat-off. So no slow rise exists within the drives,
and every rise is a trunk swing followed by a knee-led extension gated on the measured CoM. The hands cannot use the
armrests: they push at most 9 to 25 N each and cannot reach a 0.20 m rest at 0.40 and 0.45 m (the wrist's 1.3 N m, the
elbow's 8.9 N m, a 0.44 m forearm and hand). Hip lines peak at a safety factor of 3.2 to 3.5. The neck's W-mini slips
through the swing. Seated, the robot draws 17 to 44 W, because the elbows hold more than their self-lock.
Alternative: a static rise with more hip flexion or a stronger spine; armrest pushes with a stronger wrist.
Reverses if: a hip range, spine drive or arm change moves the reach (re-run `tools/sit_static.py` and
`tools/chair_sweep.py`), or the 26 kg build or the pessimistic motors lose a seat height.

## D-057 (2026-11-05) The chair rise stays tuned on the 20 kg model; the 26 kg build stands again only from 0.50 m

Why: P-057 (docs/33, the full grid). Across the 20 kg model and the 26 kg build, each on the nominal and pessimistic
motors, the 20 kg model keeps 0.40 and 0.45 m on every motor case (0.50 m loses the case without armrests on the
weak motors); the 26 kg build stands again only from 0.50 m. Its extra mass is in the pelvis and trunk, so the CoM is
12 to 17 cm behind the sole centre at seat-off, and thirteen variants of the rise gained no lower seat. 25 degrees of
spine overshoot (against 15) fixes the 26 kg nominal 0.50 m case but loses two others, so it is not adopted. Another
reason for the 20 kg target (D-036): the chair needs the weight out of the pelvis and trunk.
Alternative: retune the rise per build; a stronger spine drive.
Reverses if: the 26 kg build's mass moves forward or down to the shanks, or the spine drive changes.

## D-058 (2026-11-07) The brushless W-max is a model variant, its servo tuned to the 775's stiffness; the trunk's mass, not the total, decides

Why: P-058 (docs/34, hub task wmax-mass-down). `ROBOT_WMAX=bldc` runs every W-max joint on the 5010 on 1:25 at 24 V:
no self-lock, FOC energy (copper loss plus shaft power), and gains scaled by the stall-torque ratio (2.09) so the
drum stiffness matches the 775's. On the model's masses it passes the gauntlet (the step judged on its grid, 12 of
12) and holds one foot on 36 % less energy; unscaled it loses the 40 N push. On the 19.9 kg brushless roll-up the
chair rise falls with either motor: the trunk is 5.8 kg against the model's 3.5.
Alternative: retune every gain per drive; keep the 775 and accept 25 kg.
Reverses if: the bench shows the 5010's continuous current or the printed 1:25's efficiency far below the sourced
range, or a FOC position loop cannot reach the 775's stiffness.

## D-059 (2026-11-07) The torso and pelvis are keyed thin shells, the structure and the cover in one

Why: P-059 (docs/35), from a lifecaster's mother mold: thin rigid sections that part along planned lines and
register on keys. `cad/blender/shell.py`: a 1.2 mm ribbed wall split into panels that print flat on a 256 mm bed,
joined by lap strips with keys and M3 screws into heat-set inserts, with bosses for the drive banks. The torso is
711 g and the pelvis 259 g; with 350 g of brackets they replace the 1.4 kg of frame guesses for 0.1 kg less, and
the robot has its cover (a plain cover alone would be about 620 g on the torso). The trunk's mass is in its drives,
wiring and fasteners, which the shell does not reach.
Alternative: an inner frame with a separate cover; a 0.8 mm wall (0.33 kg lighter, untested).
Reverses if: a printed panel is too flexible to carry the drive banks, or the laps do not fit.

## D-060 (2026-11-08) The hip drives ride on the thighs and the battery sits in the torso; the trunk's mass is not the chair's problem

Context: docs/34 and 35 blamed the brushless build's lost 0.45 m chair on its 5.9 kg trunk. docs/36 measured the
static reach (the CoM behind the sole centre at seat-off) per kilogram per segment. The pelvis costs +1.2 cm/kg and
the trunk only +0.4. The forearms and hands help the most (-1.8 and -2.6), and they are 1 kg lighter in the roll-up
than in the model.
Decision: the planned layout puts the 6 hip W-max on the thighs (3 each) and the battery and E-stop in the torso
(`mass_rollup.py --spread --hips-on-thighs --battery-up`; snapshots `sim/masses/rollup_bldc_layout.json` and
`rollup_775_layout.json`). With it the brushless build stands again from 0.45 m, passes the gauntlet, and stands
6/6 on the step grid and 5/6 on the walk grid (4/6 on the 20 kg masses). The 26 kg 775 build stands from 0.45 m
(was 0.50 only), with step and walk 6/6. Moving the shoulder drives into the pelvis (docs/35's Next) is rejected:
reach +1.4 cm. Wiring, fasteners, line and joint sensors are booked over the segments (`--spread`).
Alternative: the old layout (hip bank and battery in the pelvis); the shoulder drives in the pelvis.
Reverses if: the thigh bank cannot be packaged (its lines must cross the hip to the pelvis), the heavier swing leg
fails the full step grid, or the printed arms come out as heavy as the model's guesses.
On hold (D-061, docs/37): the layout fails the full grid on held feet.

## D-061 (2026-11-09) The model stays on the 20 kg masses: the layout loses held feet; D-060 is on hold

Why: P-061, docs/37. On the full grids (7 lengths) the D-060 layout holds on soft contact and on `ROBOT_MOTORS=low`,
but on held feet (`NOSLIP=5`, the contact D-043 chose) the 775 layout stands 0 of 14 steps and 0 of 14 walks
(old roll-up 8 and 3, 20 kg model 14 and 14), and the brushless layout 6 and 2. It falls moving its weight onto
the front foot. That meets D-060's reversal condition "the heavier swing leg fails the full step grid". The
brushless layout's 19.8 kg meets D-036's mass trigger, but `cad/skeleton.json` keeps the 20 kg model's masses, and
D-060 is on hold until the run that separates the two moves is done.
Alternative: move the model to the layout's roll-up now and retune the transfer on held feet.
Reverses if: a layout (one move, both, or part of the hip bank on the thighs) passes held feet at the old roll-up's
level or better, and the 0.45 m chair.
Update (P-062): the hip drives on the thighs cost held feet, and the battery move does not. With 2, 4 or 6 hip
drives on the thighs, no build passes both, so the battery-up move stays and the hip bank waits on a forward
transfer retuned for held feet.

Update (P-064, D-064, docs/40): with the press from the landed length, the layouts step on held feet (775 14 of 14,
brushless 10). Their held walk is 4 of 14, so the model stays on 20 kg.

## D-062 (2026-11-09) Skills are also judged chained, with a hand-back between them; the felt weight stays off

Why: P-063, docs/38. Starting each skill from a fresh stand hid a hand-off bug. The walk leaves the planner's
swing flags, a 7-degree hip shift and the arms out, and a chair after it cannot stand. `tools/chain.py` runs random
orders of pick, walk, sit and place with six free bags (`export_mjcf.ITEMS`). `Rig.to_stand()` hands back a quiet
stand between skills: 10 of 24 chains done with it, 6 without. Walking with a bag in the hand fails in 9 of 10
chains, and feeding the felt grip weight into the balance loop's CoM did not help (6 raw, 8 low-passed), so
`FEEL_LOAD` is off by default. Changes to the balance, the step or the chair are also run on the chain grid.
Alternative: keep judging skills only from a fresh stand.
Reverses if: the chain grid turns out to add no failures beyond the single scenes' once the bag walk is fixed.
Update (P-064, D-063): `FEEL_LOAD` is now on, with the grip damped (`GRIP_DAMP`); the hand-back stands.

## D-063 (2026-11-09) A held item's grip is damped and its felt weight goes to the balance loop

Why: P-064, docs/39. Walking with a gripped bag failed because the balance loop did not know about the bag, not
because of the swing (under 8 degrees until the fall). Given the bag's true moving CoM, 5 of 7 weights walk; its mass
at the hand, 1 of 6; nothing, 0 of 7. No estimate of the swing from the wrist force worked. Damping the bag against
the hand (`GRIP_DAMP` 0.5 N m s/rad, the fingers' or a palm hook's friction) and feeding the felt weight
(`FEEL_LOAD`) walks 0.8 to 2.3 kg. On the chain grid it does 13 of 24 chains against 10, and 6 of 10 walks with a bag
against 1. Both are now on by default. They act only on items, and the gauntlet is identical. This reverses D-062's
"`FEEL_LOAD` off".
For the hardware: a palm hook with a rubber pad or a strap (D-049), not a free pivot, and a vertical load cell at
the wrist or palm.
Alternative: a swing observer from a 3-axis wrist force (tried: it does not track the swing).
Reverses if: an implicit grip model (a soft weld) shows the damping is a step-size artefact, or the hardware's grip
pivots freely.

## D-064 (2026-11-09) The landed leg's press starts from its measured length by default

Why: P-064, docs/40. The D-060 layout's held-feet step failure (docs/37) was the transfer's press. It replanned the
landed leg at its unpressed length, so the leg pulled up, and the heavier leg's landing kicked the body sideways
over the stance foot. `TP_PRESS_FROM_LANDED` (P-042) fixes it:
- the 775 layout's held step: 0 to 14 of 14; the brushless layout's: 6 to 10.
- 20 kg grids: equal or better (`ROBOT_MOTORS=low` step 7 to 9, walk 3 to 7).
- The gauntlet: all 14 scenes stand; the step costs 66 J more and the walk 70 J.
- The chain grid: 12 of 24 against 13, within the scatter.
It is now on by default. The layouts' held walk is still 4 of 14, so D-061 (the model stays on the 20 kg masses)
stands.
Alternative: keep it off and judge held feet with it as a variant (docs/25's choice, made for a soft-walk cost that
does not show on this grid).
Reverses if: a broader soft-contact walk grid loses more than the scatter with it on.

## D-065 (2026-11-09) The planner sets a held bag down before it sits

Why: P-064, docs/39. Carrying a bag into a sit failed in 5 of 5 chains. Seated, the bag lands on the floor, and the
seat-off plan cannot account for a load that comes back as the robot rises. Putting the felt load into the sit's
plan made it worse. Setting the bag down on a top first, then taking it up again after standing, does all 5, and
the chain grid goes from 12 to 17 of 24 (`chain.SIT_SETDOWN`).
Alternative: carry the bag through the sit with the forearm raised, or on the lap. The second needs the items to
collide with the robot.
Reverses if: a sit that holds the bag clear passes the chain grid as well.

## D-066 (2026-11-09) The neck's pitch runs on two strands

Why: P-064, docs/41. The chair's trunk swing loaded the neck's W-mini to twice its 37 N line rating and slipped its
clutch (23 degrees in the gauntlet's 0.45 m chair, and up to 534 in docs/33). It also cost the brushless layout the
0.50 m chair (docs/36). Letting the head follow the trunk made it worse. Two strands at the pitch cut the peak to 36
to 52 N with no slip, on the 20 kg model and the brushless layout, at 0.45 and 0.50 m. The gauntlet stands (the
chair 1025 J to 954 J), and the 20 kg walk and step grids stay at 14 of 14.
Cost: the neck pitches at half speed, and needs one running sheave.
Alternative: a W-max at the neck (heavier), or the head allowed to follow the trunk (tried: worse).
Reverses if: the head's pitch speed turns out to matter (a look-around task).

## D-067 (2026-11-09) The chair's rise paces the hips at 22.5 degrees per second

Why: P-064, docs/41. In the rise the trunk leaves the thighs while the hips extend at about 37 deg/s. The pelvis
rotates back under the lagging trunk, and the spine folds to its 40 degree stop, with the extensor at its clutch
(the 775 layout's spine slipped 87 degrees). Capping the hip extension at 22.5 deg/s (`SIT_HIP_RATE`):
- stands all six chair cases (3 builds x 0.45 and 0.50 m), with no spine slip;
- cuts the rises' energy by 10 to 48%;
- keeps the gauntlet standing (the chair 954 to 842 J) and the chain grid at 17 of 24.
20 and 27.5 deg/s each lose cases.
Alternative: gate the knees on the spine's error (`SIT_SPINE_GATE`, kept as an option): no slip, but it lost the
brushless layout's 0.50 m rise and cost energy.
Reverses if: a faster rise is needed (the limit adds about a second).


## D-068 (2026-11-09) The docs are indexed from their own front matter, not the README

Why: P-065. The README's repository map had grown to 41 doc rows. Each numbered doc now starts with YAML front
matter (`title`, `summary`, `section`), and `tools/docs_index.py` generates `docs/index.md` from it, grouped by
section. The mkdocs build regenerates the index (`tools/mkdocs_hooks.py`), and the committed copy serves readers on
GitHub. CI checks that it is current. The README keeps the tools and paths, and points at the index.
Alternative: keep the README table, or generate the index only inside the build (GitHub readers would lose it).
Reverses if: the site is dropped, or the index stops being read.

## D-069 (2026-11-10) The next training rounds bring in a fading helper; overload through it fails, and withdrawal needs both conditions

Why: P-067, docs/43. The owner queued the hub's senses, loose-control, nurturing-helper, role-flip, shelter and Rust
proposals into the next training rounds. The helper is scripted first: a give-and-take admittance law on two mocap
hands the robot grips. It is tried first on the 0.35 m chair rise with the hand-written controller, and faded in four
phases. Two rules hold throughout:
1. A line driven past its rating through contact with the helper fails the episode.
2. The helper counts as withdrawn only when both hold:
   - its impulse is under 10% of the Phase A baseline;
   - the unassisted gates pass at their pre-helper rate or better.

Rust goes to the ESP32 balance loop as a parallel spike; the simulation stays in Python.
Alternative: a learned helper or a second tendon body first (Grok's plan and this one both put it after withdrawal),
or withdrawal judged on impulse alone. A policy could then lean on the helper and still pass.
Reverses if: the owner rules otherwise on either rule (they were defaults, not the owner's answers), or Phase A's logs
show the 10% threshold is the wrong scale.

## D-070 (2026-11-10) The helper holds the wrists, pulls along the arms by the balance's need, and is judged against the unassisted arms

Why: P-068, docs/44. The first helper, leading the hands along the rise's planned path and holding them at the grip
point, pulled across the arms. The elbow lines reached 2.7x their rating and the wrist clutches slipped, and the
robot fell forward once up. The helper v0 therefore:
- holds the wrists;
- pulls in tension along the arm, by how far the CoM is behind the feet;
- follows the body with a damping that sets its give;
- takes hold only once the arm is out straight;
- lets go at 90 degrees of knee, while the robot holds its arms forward until then (`SIT_ARMS_HOLD`).

With it the 0.35 m rise stands, on the hand-written controller.

D-069's two laws, as applied:
1. **Overload:** the arm lines while held are judged against their unassisted peak over the same rise window, plus
   10%, as well as their rating. The unassisted rise already runs the elbows at 1.42x their rating.
2. **The withdrawal baseline:** the firmest setting that passes the overload law (give 0.25, 107 N s), since the firm
   Phase A fails it (elbows 2.35x).

Alternative: the literal "past its rating", which every run fails, helped or not; or Phase A's impulse as the
baseline, which would let a helper that overloads the arms set the scale.
Reverses if: the elbows' unassisted load is fixed (then the rating alone is the test), or the owner rules on D-069's
first law.

## D-071 (2026-11-11) The rise is trained by search on the full model; the trained sets stay out of the defaults until robust

Why: P-069, docs/45. Training round 1's first question, whether the robot's own rise can be weaned off the helper,
can be asked of the hand-written rise's 11 parameters directly. That runs on the full tendon model, where the helper
lives, with no stand-in port and no network. The answer:
- the 0.35 m seat stands with no helper;
- a control with no helper found it sooner than the helper's curriculum did, and kept more of the chair grid;
- both withdrawn sets stand in only 5 of 12 runs with every parameter jittered by 2%;
- no single set covers the whole grid: the control's loses the 0.50 m seats.

So:
- the sets are kept in `sim/rise_params.json`, not in `sim_tendon`'s defaults;
- the drunken wander for training is 4 N, since 8 N already fails the scripted rise through wrist-clutch slip;
- every generation scores the 0.40 m seat with no helper (D-069's second law), after the first run traded it away.

Alternative: adopt the control's set, or a seat-scheduled pair (the trained set to 0.45 m, the defaults above), as
the default now. That would gain the 0.35 m chair, but on a 5-in-12 margin. Or go straight to a learned policy with the
helper on the stand-in, which needs the helper ported there first.
Reverses if: a set (or a seat-scheduled pair) stands across the grid and holds under jitter. Then it becomes the
default after a gauntlet run.

## D-072 (2026-11-12) Seats under 0.42 m rise with the trained low-seat set

Why: P-070, docs/45. Trained with 2% parameter jitter and all four seats in the score (`rise_train.py --robust`),
one set stands on 0.35 m 23 of 24 times and on 0.40 m 24 of 24. The defaults stand on 0.35 m 0 of 12 times.
The same set is weaker high up: 0.45 m 20 of 24, 0.50 m 11 of 24, against the defaults' 12 of 12 and 11 of 12. So:
- the set is `sim_tendon.SIT_LOW`, used for seats under `SIT_LOW_BELOW` = 0.42 m;
- higher seats keep the old defaults.

The planner knows the seat height, so this needs no sensing it does not already have. The result:
- all 8 chair scenes stand;
- the default gauntlet stands 14 of 14, unchanged, since its chair is 0.45 m.

This meets D-071's condition for adopting a trained set.

Alternative: one set for every seat, which the search did not find (the low seats want a momentum rise, the 0.50 m
seat the old one). Or keep the defaults and leave the 0.35 m seat to the helper.
Reverses if: a single set holds the whole grid under jitter, or a learned policy replaces the scripted rise.

## D-073 (2026-11-12) The get-up's helper lifts under the arms, only what the feet leave, and below standing height

Why: P-071, docs/46. Every version of the get-up helper that held the wrists ran the elbow lines at 2.3 to 3.0x their
rating, at every arm angle tried, as the stand-in's learned get-up did (docs/32). Holding each upper arm at the elbow
brings the worst arm line to 0.9x. The get-up's helper (`getup.Lifter`) therefore:
- holds under the arms (`GETUP_GRIP=elbow`);
- moves toward an anchor by a stiffness (its give), capped;
- lifts no more than the weight the soles leave uncarried, plus about 30 N a side;
- keeps its anchor below the standing grip height (15 to 21 cm below, searched), since otherwise it hangs the robot
  off its feet;
- eases its stiffness to zero over the stand-up before letting go.

The chair's helper (D-070) keeps the wrists: there the arms carry only a pull along themselves, within the law.

The overload law is judged as in D-070, against the chair's unassisted elbow peak (1.42x) plus 10%, since a get-up
has no unassisted run to measure.

The withdrawal law is not met: the scripted get-up still needs about 60 N a side (impulse about 620 N s), because a
slow rise from a half-kneel is geometrically impossible on this ankle (docs/32).

Alternative: the wrists, with a stronger elbow drive; or a helper that only steadies (no lift), which leaves the slow
rise impossible.
Reverses if: the elbows get a drive that carries the lift, or a learned dynamic get-up needs no lift and only
steadying.

## D-074 (2026-11-13) A robot helper cradles the other's upper arms; it does not lift with its hands

Why: P-072, docs/47. Statics along docs/46's get-up show a second robot of the same build cannot carry the helper's
forces in its hands. Its wrists run at 5 to 17x their rating and its elbows at 3 to 8x, even at a quarter of the
force: the arm's far drives are an order of magnitude weaker than its legs and spine. Carried near its own elbows
(cradling the other's upper arms on its forearms), 74 of 94 samples are within every rating, with its CoP inside its
feet. So:
- the role flip's helper cradles;
- the two-robot simulation joins the robots elbow to elbow;
- the get-up is reshaped so the catch at the lean and the last of the stand-up do not need a robot helper.

Alternative: stronger wrist and elbow drives (W-mid at the wrist, W-max at the elbow), at mass and cost in the arm; or
a helper that only steadies, which leaves the get-up without its lift (docs/46).
Reverses if: the arm's drives are upsized, or a learned get-up needs only steadying.

## D-075 (2026-11-13) Two robots share one model: a rig each on the same data, the cradle a soft connect

Why: P-073, docs/48. The role flip needs two bodies that touch. The second robot is a copy of `sim/robot.xml`
attached under a name prefix (MuJoCo's spec attach), so both run the same drives, clutches and balance loop:
- `sim_tendon.Rig` takes a model, data, prefix and standing place. Only the first rig resets and steps the data. It
  runs its partners' controllers before each step and their readouts after it.
- A rig reads world positions in its own heading frame (`Rig.loc`) and counts only its own contacts.
- The cradle is a soft connect between the two robots' elbow sites, and their arms do not collide with each other.
  Every other contact between them is real.

With one robot nothing changes (the gauntlet scenes compared print the same tables).

Alternative: two simulations coupled by a force each step. It needs no change to `Rig`, but an explicit coupling
between two light arms is unstable at 1 ms, and the robots could not touch.
Reverses if: the cradle becomes a contact (a forearm under an upper arm), or a third robot shows the partner scheme
does not scale.

## D-076 (2026-11-13) A robot helper stands close, carries beside its body, and never pulls down; the helped robot stands up where it is

Why: P-073, docs/48. Each rule came from a run that failed:
- **Close, feet apart.** The W-max clutch slips at 1.03 of the line's continuous rating. A helper that bows 35
  degrees with its arms forward folds at the spine with nothing in them, and one that takes 46 N at 0.2 m of reach
  folds within a second. So the helper stands about 0.6 m from the kneeling robot's pelvis, its feet 0.44 m apart
  astride the other's front foot, and plans its posture with each joint's static torque under 0.7 of its rating.
- **The perch.** Once it holds, the helper does not chase the scripted anchor. The anchor moves to the helper's
  strong spot: its elbows just ahead of its soles' centre at about 1.1 m, upper arms near vertical. The helped robot
  comes to it.
- **Never down.** The cradle carries and holds fore and aft, but its vertical force is never downward.
- **Stand up in place.** The get-up plants its stepping foot under the body and stands up in a stride
  (`getup.STRIDE`). docs/46's get-up ends 0.4 m further forward, where the helper stands.

Alternative: a helper that steps back as the other rises (it cannot step while loaded yet); a stronger spine drive
or a 2:1 tackle on it, at mass in the trunk.
Reverses if: the helper can step under load, or the spine's drive is upsized.

## D-077 (2026-11-13) A coach speaks to the learned policy through two ears; sound is band energies, and the ears are on the stand-in

Why: P-074, docs/49. The owner asked for a hands-off form of support in the sibling's training stages: a heard
"stand up", "get up" or "come here" and spoken instruction, as a physical trainer gives, with or instead of the
helping hands.
- **Words, not a command vector.** The coach's words reach the policy as sound at two ears, so the same channel
  later carries anything else that makes sound (the robot's own contacts, another robot), and direction comes with it.
- **Band energies at the control rate.** A word is a sequence of syllables, each a pattern over 8 frequency bands;
  each ear gets spreading, the head's shadow, ambient noise and the robot's own drive noise, and the time difference
  between the ears is one more channel, and an echo of the last second eight more. No waveform is synthesised: at 50 Hz a policy could not use one, and a
  microphone front end on an ESP32 would deliver band energies anyway.
- **The ears belong to the body.** `export_mjcf.EARS` puts two sites on the head of both models, 0.15 m apart, with position
  sensors. The sibling's `rl/coach.py` renders to them, and falls back to head height above the root on a body
  without ears.
- **Both supports are withdrawn.** The cues are given on a share of episodes, and the hands fade and may quit
  part-way (the owner's point of 2026-11-11, hub record `marques-withdrawal-laws-response-20261111`). The test is
  `rl.getup_eval`: never with the hands, and with the voice reduced to the command or muted.

Alternative: a one-hot command in the observation (simpler, but it is not hearing, and it carries no direction);
waveforms through a learned front end; SoundSpaces room acoustics (docs/42), once a room matters.
Reverses if: real microphones on a printed head show the band model misleads (the drive noise is the likely place).
The first test already went against the memoryless policy: it did not learn to wait for the word (docs/49), so
the next policy that listens is recurrent.

## D-078 (2026-11-13) A reset restores every switch a scene flipped; changes are judged by tools/regress.py against sim/baseline.json

Why: P-074, docs/49. Building a baseline showed that one gauntlet scene gave different numbers alone and after
others (the 0.45 m chair: 835.7 J alone, 841.5 J in the full gauntlet, with a different flagged forearm). The
weight-shift and one-foot scenes turn the drum locks off, and `Rig.reset()` did not turn them on again, so every
later scene in the same process ran without locks.
- `Rig.reset()` now restores `lock_enabled`, the balance loop's memories and the lock friction. A caller that wants
  locks off sets it after `reset()`.
- `tools/regress.py` runs each scene in its own process against `sim/baseline.json` (outcome, flags, energy within
  2%), checks the generated models are current, and with `--more` the get-up and two-robot jitter counts.
- Published numbers from before today that came from a full gauntlet run may differ by up to about 1% in energy for
  the step, the walk and the chair. None changed its outcome.

Alternative: keep comparing printed tables by eye (what P-073 did); a pytest suite (heavier than this repo needs
while one command covers it).
Reverses if: the gauntlet grows past what one command can run in a few minutes; then it moves to CI on a runner
with MuJoCo.

## D-079 (2026-11-14) Three eyes fixed in the head; training sees through a computed retina, not rendered images

Why: P-077, docs/50. The head gets a pair of cameras 60 mm apart (docs/42's baseline) and a third above them read
as range (`export_mjcf.EYES`, both models; position and head-orientation sensors on the stand-in). Rendering one
robot's three eyes costs 8 to 10 ms at any size up to 128 px, about a hundred stand-in control ticks, and the
sibling trains 2,048 robots at once. So its `rl/vision.py` computes receptor responses from the scene's geometry on
the GPU (7 ms for all of them): in each eye of the pair a wide coarse periphery with a narrow colour fovea overlaid,
and the range eye apart. The same choice as D-077 made for hearing.

Alternative: a batch renderer (Madrona, MuJoCo Warp) for real images; eyes that move in the head (the skeleton
names pan and tilt joints, not built).
Reverses if: a task needs texture or shape the computed scene does not have; then a batch renderer is the next
step, and `tools/eyes.py --cost` is the measure to beat.

## D-080 (2026-11-14) The hand-written get-up is the trainer's demonstration: sim/getup_demo.json

Why: P-077 asked for supervision from the hand-written code. `tools/eyes.py --demo` runs the committed get-up
(sim/getup_params.json, firm, the helper under the arms) and records every skeleton link's position ten times a
second. The sibling's trainer figure replays it in front of a learning policy's eyes. The file is generated, like
the models: re-run `--demo` when the get-up or its parameters change.

Alternative: joint angles replayed by forward kinematics (the sibling does this for the bodies that have no scripted
get-up: its `tendon32` and `rpo23` trainers).
Reverses if: the trainer needs to show more than a rise (a walk, a reach); then demonstrations become a folder with
one file per skill.

## D-081 (2026-11-14) The sibling's champion learns this robot through roots on a frozen trunk; the robot judges it on the tendon gate

Why: P-079, docs/51. A champion put on this robot by widening its inputs lost its own world as it learned the body.
With inputs and outputs of the robot's own beside the champion's ("roots"), any movement of the shared trunk still
cost the champion's world (0.3% of weight change: seven standard errors) and did not help on the gate. So the trunk
is frozen while the robot is learned, and this robot's part in the sibling's evolution is selection among evolved
trunks: roots cloned from the hand-written controller, then PPO, then the tendon gate. `model-core-champion-v10`
was promoted on that (12 of 30 named scenes and 93 of 100 pushes over five seeds, against v09's 8 and 74), with the
rule written before the results.

Alternative: let the trunk learn the body under an anchor (measured: worse for the world, no better here); a plain
network (still the baseline for this robot's own skills, D-052).
Reverses if: body fitness inside each generation produces a trunk that a free or anchored trunk cannot match; or a
second body shows the frozen trunk does not carry over.

## D-082 (2026-12-06) Bench measurements enter the model as a measured case file; the defaults move only by a decision

Why: P-081, docs/53. The bench rig is ordered and its results will arrive a few figures at a time, from one drive,
with a spread. Writing them straight into `tendon_calc.MOTORS` and the `export_mjcf` constants would change every
committed result at once and lose the sourced ranges. So `tools/bench_fit.py` writes `sim/bench_fit.json` in the
format of `sim/motor_ranges.json` (case `bench`, run with `ROBOT_MOTORS=sim/bench_fit.json:bench`), plus a
`settings` block for what a motor case deliberately leaves alone (D-041): clutch slip torque, line stretch and
damping, the unpowered hold, rotor inertia, creep and guide `mu`, read behind `ROBOT_BENCH`. The gauntlet, the walk
grid and the one-foot hold run on the bench case first; the model's defaults change in a later decision that names
what moved (`tools/regress.py --update`, D-078).

Alternative: edit the constants as each test lands (fast, but results stop being comparable across the bench
period); keep the bench out of the model until every test is done (the slowest; the walk question waits on T2 and
T4 alone).
Reverses if: the bench and the sourced nominal agree within their spreads, so a separate case adds nothing; or the
bench is extended to many drives and the case file is better replaced by per-drive calibration in firmware.
## D-083 (2026-12-23) Add the head IMU channel to the models and sensor sweep; keep raw head-gyro balance gain at zero

Why: docs/54, docs/42 item 1. Adding `head_imu` (`head_imu_quat`, `head_imu_gyro`, `head_imu_acc`) to `export_mjcf.py`,
`export_standin.py`, `sim_tendon.py` (`Rig.head_imu()`), `sensor_sweep.py` (with docs/26 delay, bias and noise), and
`docs/05-bom-estimate.md` (4 ICM-42688-P breakouts) exposes the vestibular channel without moving `sim/baseline.json`.
Feeding raw head gyro directly into the capture point (`HEAD_IMU_GAIN = 0.02`) drops `wind_left10` from 3/3 to 2/3
(`lc_fast`) and 1/3 (`fsr_fast`) across 3 seeds and adds ~22% energy during `stool_look` neck pitch because head
angular rate mixes neck motion with body fall rate.

Alternative: enable `HEAD_IMU_GAIN > 0` by default (hurts lateral wind and neck-pitch energy).
Reverses if: subtracting neck joint rates or learned sensor fusion in the sibling policy uses the head IMU to improve
standing under head motion.
## D-084 (2026-12-24) Gate step/walk release on the leaned CoM and blend settle press with lateral lean in wind

Why: P-090, docs/55. In steady lateral wind, `balance_loop` holds `_com_f[0]` at `-lean_xy[0]` (into the wind).
Gating `unloaded()` and `transfer_plan()` release on `abs(e[0]) < 0.01` waited for an unleaned CoM that the
controller actively avoids, while `TP_SETTLE == "load"` retracted the landed leg whenever `load > target` during
the settle hold, letting the foot bounce off the floor. Recording `Rig.lean_xy`, gating on `e[0] + lean_xy[0]`,
and blending non-retracting `press` (with initial `lo` up to `REACH_0 * alpha`) with `alpha = min(1.0,
abs(lean_xy[0]) / 0.002)` raises `walk` in steady 3-7 m/s wind from 6/12 to 9/12 conditions while keeping `step`
at 11/12 (zero regressions) and leaving no-wind `regress.py` unchanged; gusts show no improvement (9/40 vs 10/40
at 5 m/s, gust 1.5, 5 seeds).

Alternative: gate only (8/12 `walk`, misses 5 m/s left); press only (6/12 `walk`, no gain); apply press change to
sagittal lean too (`any(lean_xy != 0)`, 9/12 `walk`, but loses `step` head 7 m/s); also disable `LEAN_STAGGER`
height snap during `swing is None` (breaks 5 m/s headwind `w4`).
Reverses if: a gait controller replaces `take_step` / `transfer_plan` or handles wind lean in single support.

## D-085 (proposed, 2026-12-25) Replace D-044's single 5 ms delay rule with per-path combination limits

Why: P-097, P-098, docs/61, docs/62. Extending `tools/sensor_sweep.py` (`PerPathSensedRig`, opt-in, default off)
with causal sample-and-hold + age + jitter and rebuilt CoM/sole kinematics shows that D-044's single 5 ms limit
hides large per-path differences. Reading the planned buses sequentially (`(a)`) fails `push40` (`4/5`) and `walk`
(`4/5`). With every other path at `(c)`, a `400 Hz` IMU with `0.5 ms` jitter (`(b)`: `34/40` `walk`, `p = 0.026`)
and an `80 SPS` sole load (`(d-80)`: `33/40` `walk`, `p = 0.012`) each lose walks that `(c)` (`40/40`, `1394.9±121.5 J`,
`+29%` vs `1085.5 J` `ideal`) does not; `320 Hz` load (`(d-320)`: `20/20`, `p = 1`) is not distinguishable from
`1 kHz`. Single-path limits (e.g. encoder `5 ms`, IMU `5 ms`) are not budgets; the rate/age limits below come from
`(c)` and `(d-320)` as combinations (`Sg = 0`).

Adding sensor noise, `12-bit` quantization, INL, and `1 kHz` gyro+accel fusion (`docs/62`, `P-098`) shows:
- No combination with noise walks reliably yet (`1 kHz` IMU `13/20`, against `20/20` without noise; `400 Hz` IMU
  `16/20`, against `34/40`). The error limits below were found one at a time: necessary, not shown to be sufficient.
- Tolerated pelvis tilt error is `~0.5°` fixed bias (`1.0°` drops `walk` to `3/5`) and `0.1-0.25°` RMS drifting (`~1 s`)
  error (`0.25°` gives `4/5` rough, `5/5` smooth; `0.5°` gives `1/5` and `3/5`).
- `AS5600` `12-bit` quantization passes `5/5` alone, but tolerated encoder INL is `~0.1°` (`0.5°` fails `walk` `0/5`;
  uncalibrated `±1.0°` INL fails `1/5`).
- **Both IMUs need calibration**: uncalibrated `BNO085` (`1.5°`/`2.5°`) and uncalibrated `ICM-42688-P` (`±0.5°/s`,
  `±25 mg`) fail `walk` `0/5`; in 20-seed combined `walk` (`320 Hz` load noise + `12-bit` + `0.1°` INL), calibrated
  `ICM-42688-P` (`0.05°/s`, `3 mg`, `kp_acc=1.0`) passes `13/20` and `BNO085` (`400 Hz` @ `0.1°` slow tilt) passes
  `16/20`.
- A **pelvis position/velocity estimator** (leg odometry + IMU) is still missing: naive stance-foot differentiation at
  `200 Hz` (`pos_from_foot`) inflates `walk` to `2801.9 J` (`4/5`).

Proposed limits:
- Pelvis IMU: `1 kHz` at `2 ms` effective age (`0.2 ms` jitter), calibrated to `<= 0.5°` fixed / `~0.1°` RMS drifting tilt;
- Own sole loads (`load`): `>= 320 Hz` (`1 ms` age; `1%` gain + `0.5 N` noise tolerated);
- Joint encoders (`enc`): `200 Hz` at `3 ms` effective age, on a dedicated core/bus, `12-bit`, INL calibrated to `<= 0.1°`;
- Other-leg CAN (`can`): `200 Hz` at `2 ms` age;
- Motor command (`cmd`): `1 kHz` at `2 ms` age (`12-bit` steps).

Alternative: keep D-044's single 5 ms uniform limit (cannot be met sequentially with `BNO085`/`AS5600`/`HX711`).
Reverses if: accel-gated EKF fusion, leg-odometry `com_v` estimation, or hardware bench tests on ESP32-S3 change the
combination limits or a single-node CAN controller is adopted.
