---
title: "53 - The one-drive bench: which measurement replaces which model figure, and the log the refit reads (D-082)"
summary: "Test plan for the ordered bench rig: ten tests on one W-max drive, its 200 lb line, clutch and guides, each mapped to the constant it replaces in tendon_calc, export_mjcf or motor_ranges.json, with procedure, parts and the expected range. Measurements enter the model as a bench case file, not by editing constants (D-082)"
section: "Drives, mass and energy"
---

# 53 - The one-drive bench: which measurement replaces which model figure, and the log the refit reads (D-082)

The owner ordered the bench rig in full (hub `records/bench-rig-ordered-20261205`; the list is
`records/bench-rig-decision-yes-488-20261124`). The first parts arrive on 2026-12-10 at the earliest, the rest
later. This doc is the plan written before they land: what to measure, with which part, how, what range to
expect, and which figure in the model each result replaces. A script that turns the bench logs into model
figures is a hub task (`bench-refit-script`); the log format below is its contract.

Nothing here has been measured. Every "expected" figure is the model's own value or the sourced range of
`sim/motor_ranges.json` (docs/24).

## What the bench is for

docs/49 (direction 1) names three numbers every simulated result rests on and that are datasheet values today:
the **guide friction**, the **line's stretch and creep**, and the **torque at which the clutch slips**. The same
drive also settles the 775 questions docs/21 and docs/24 left open: its **Kt and stall current** (the model's
25 A against a sourced 66 A), the **printed planetary's efficiency** (0.35 to 0.65, the widest unknown, and at
the low end the robot falls), and the **continuous rating** (model 0.30 of stall, sourced 0.13). And it tests
one assumption nobody has questioned: that an unpowered W-max **holds** at 0.8 of its stall torque.

## Rig, as ordered

| Part (qty) | Used for |
| --- | --- |
| 775 12 V 12 000 rpm (2) | the drive under test; the second one bare (T1) or as a spare after T6 |
| BTS7960 43 A driver (4-pack), VNH5019 30 A (if bought) | the drive; the VNH5019 is the robot's planned driver (docs/21) |
| 12 V 30 A supply, 40 A fuses, latching E-stop, 200 A relay | power, with the E-stop opening the relay coil |
| ESP32-S3 DevKitC (3) | logger and controller (two I2C buses; see the encoder note below) |
| AS5600 (10) + 6 x 2.5 mm diametric magnets | angles: gear output, drum, lever (and the bare motor shaft in T1 at low speed) |
| ACS758 50 A | motor current |
| DS18B20 (2) | motor can and gearbox ring temperature |
| S-type 100 kg load cell + HX711 (2) | line force; the two together give the force either side of a guide |
| 200 lb 8-strand braid, crimp pliers + sleeves | the line and its terminations |
| Ceramic guide ring kit, PFA 2 x 4 mm tube | the guides and the Bowden sheath |
| 608-2RS, 625ZZ bearings, M3 inserts and screws, PETG | the printed gearbox, drum, clutch, lever pivot |
| 10 lb cast plates (3) | dead weights: 133 N of plate on a 2:1 lever is 267 N on the line |
| 2x4 and plywood (if bought) | base and lever |

Not on the list and needed:

- **The printed W-max drive itself** (`cad/blender/winch_max.py`, `docs/img/winch_max.png`): generates the
  split-housing 1:40 two-stage planetary (Stage 1: `S1=12, P1=18, R1=48`, `m=1.25 mm`, `Np=3`, `5.0:1`; Stage 2:
  `S2=12, P2=36, R2=84`, `m=1.00 mm`, `Np=3`, `8.0:1`; exact `40.0:1`), 15 mm drum on a double-supported
  `8 mm` steel shaft (`2 x 608-2RS`), separate keyed friction disc + `8 mm` clutch collar (`3 x M3` inserts
  pressing `4 x` steel Belleville disc springs), dual `1:1` (`28:28`) AS5600 encoder idlers on `625ZZ`
  bearings + `6 x 2.5 mm` magnet pockets, T3/T7 lock-pin holes, ceramic guide-ring exit, and the T11
  `capstan_jig` (`20/45/90/180` deg). Print in PETG, 0.2 mm layers, 4 walls, 100 % infill on gears,
  carriers, drum, friction disc and collar (25-30 % gyroid on housing sections, tailstock and jig).
  Solid PETG masses from Blender: `winch_max_output_housing` 175.2 g, `winch_max_ring1` 103.9 g,
  `winch_max_motor_plate` 70.1 g, `winch_max_ring2` 52.7 g, `winch_max_drum` 25.1 g, `winch_max_carrier2`
  21.4 g, `winch_max_tailstock` 16.8 g, `winch_max_planet2` 14.0 g (x3), `winch_max_clutch_collar` 11.9 g,
  `winch_max_carrier1` 11.7 g, `winch_max_clutch_collar` 11.6 g, `winch_max_tailstock` 11.6 g,
  `winch_max_friction_disc` 10.6 g, `winch_max_as5600_bracket` 5.9 g (x2), `winch_max_thrust_collar` 3.4 g,
  `winch_max_drum_enc` 2.8 g, `winch_max_gear_enc` 2.8 g, `winch_max_pressure_plate` 2.3 g,
  `winch_max_planet1` 2.2 g (x3), `winch_max_sun1` 1.8 g, `capstan_jig` 43.0 g. Cross-section:
  `docs/img/winch_max_section.png`.
  - **Extra parts not on the bench order** (required for assembly): `1x 8 mm x 110 mm` steel output shaft,
    `3x 5 mm x 16 mm` steel dowel pins (Stage 1), `3x 5 mm x 20 mm` steel dowel pins (Stage 2),
    `2x 5 mm x 14 mm` steel dowel pins (encoder idlers), `4x 3 mm x 28 mm` steel cross-pins (`carrier2`,
    `thrust_collar`, `friction_disc`, `clutch_collar`; retained by light press fit + Loctite 609/638 in the
    8 mm shaft, with `carrier2`'s pin also captured inside `ring2`), `8x` Schnorr DIN 2093 Group 2
    `18 x 8.2 x 0.7 mm` (`l0 = 1.25 mm`, `h0 = 0.55 mm`) steel Belleville disc springs (`2p x 4s` stack,
    free length `7.80 mm` in an `8.4 mm` bay), `1x` steel `26 x 8.2 x 3 mm` pressure washer,
    `2x M4 x 10 mm` screws (775 mount), `M3 x 12-16 mm` screws + `M3` heat-set inserts.
  - **What a printed 1:40 PETG planetary cannot carry**:
    - *Teeth*: at `T5` clutch slip (`4.45 N m`) and `1.2x` overload (`5.34 N m`), Stage 2 `12T` sun Lewis
      bending stress is `12.2-14.6 MPa` (within PETG's `15 MPa` allowable = `50 MPa / 3.3`). At full 775 stall
      (`14.4-24.8 N m`), Stage 2 sun stress reaches `39-68 MPa` and **will strip/shear PETG teeth** (do not
      pin the clutch for `T7` above ~`6 N m`).
    - *Output shaft, planet pins & spring*: a printed `7.9 mm` PETG shaft fails (`35 MPa` at `70 N`, `150 MPa`
      bending + `46 MPa` torsion at `T5`), printed `4.9 mm` PETG Stage 2 pins fail (`43-50 MPa` at `T5`), and
      a printed PETG wave spring flattens at ~`180-206 N` (~`68 MPa`) before reaching `T3`/`T5` preloads.
      Steel shaft (`8 mm`), steel pins (`5 mm`), and steel Belleville washers are required.
    - *Heat*: at `100 W` input (`eta ~ 0.50`), `50 W` of gear loss inside an enclosed PETG ring will soften
      PETG above `60 C` on sustained runs.
  - **T3 preload vs screw turns** (Schnorr DIN 2093 `18x8.2x0.7 mm`, `l0 = 1.25 mm`, `h0 = 0.55 mm`, `2p x 4s`,
    DIN 2092 formula from first contact, counting **both** friction faces `18.17 + 11.27 = 29.44 mm` at
    assumed `mu = 0.28`): `0.25 turns` -> `127 N` (`70 N` / `1.05 N m`), `0.48 turns` -> `242 N` (`133 N` /
    `2.00 N m`), `0.75 turns` -> `364 N` (`200 N` / `3.00 N m`), `1.04 turns` -> `486 N` (`267 N` / `4.00 N m`);
    target `T5` (`297 N` / `4.45 N m`) `1.18 turns` (`540 N`, `180 N` per M3 insert). **Set preload by
    measured slip torque; turns are only a starting point because `mu = 0.28` is a guess.**
  - **Torque path (motor to line, `T5 = 4.45 N m` / `297 N`)**:
    | Joint | Method | Load at T5 | Capacity |
    | --- | --- | --- | --- |
    | `775` 5 mm shaft -> `sun1` | D-flat (0.5 mm) + M3 set screw | 0.223 N m (89 N, 3.0 MPa) | 15 MPa PETG |
    | `sun1` -> `planet1` -> `carrier1` | `m=1.25` teeth + 3 x 5 mm steel pins | 0.556 N m (13.3 N/pin, 2.9 MPa) | 15 MPa PETG / 250 MPa steel |
    | `carrier1` (`sun2`) -> `planet2` -> `carrier2` | `m=1.00` teeth + 3 x 5 mm steel pins | 4.45 N m (12.2 MPa tooth, 50.5 MPa pin) | 15 MPa PETG / 250 MPa steel |
    | `carrier2` -> 8 mm steel shaft | 3 mm steel cross-pin (r=4..14 mm) | 4.45 N m (78.7 MPa pin, 8.2 MPa PETG) | 150 MPa steel / 15 MPa PETG |
    | 8 mm steel shaft -> `friction_disc` + `thrust_collar` | 3 mm steel cross-pins | 4.45 N m (78.7 MPa pin, 8.2 MPa PETG) | 150 MPa steel / 15 MPa PETG |
    | `friction_disc` + `thrust_collar` -> `drum` | Dual axial friction (`18.17 + 11.27 mm`, `mu=0.28`) | 4.45 N m at 540 N preload | 0.80 / 1.30 MPa PETG |
    | `drum` -> 200 lb line | 1.6 mm anchor + knot counterbore | 297 N | >890 N braid |
  - **Axial force loop (clutch at `540 N` preload; zero axial load on `608-2RS` bearings)**:
    | Contact face | Radii (mm) | Stress at 540 N |
    | --- | --- | --- |
    | 8 mm shaft <-> `clutch_collar` (3 mm steel cross-pin) | r = 4.0 (pin), 4..14 (collar) | 38.2 MPa steel / 9.0 MPa PETG |
    | `clutch_collar` (3 x M3) -> `pressure_plate` (steel washer) | r = 12.0 -> r = 4.1..13.0 | 3.0 MPa |
    | `pressure_plate` -> `2p x 4s` Belleville (`18x8.2x0.7`) | r = 4.1..9.0 | 1450 N flat (>540 N) |
    | Belleville -> `friction_disc` -> `drum` | r = 15.0..21.0 | 0.80 MPa PETG |
    | `drum` -> `thrust_collar` <-> 8 mm shaft (3 mm pin) | r = 8.0..14.0 | 1.30 MPa PETG / 38.2 MPa steel |
- **Logger firmware** for the ESP32-S3 writing the format below. Hub task `bench-logger-firmware`.
- **A third I2C bus or a mux**: the AS5600 has one fixed address and the S3 has two I2C buses. Read the third
  encoder from the AS5600's analog OUT pin on an ADC input, or put it on the second S3. A TCA9548A is the clean fix
  (docs/04 already plans them for the robot).
- **HX711 at 80 SPS**: most boards ship strapped to 10 SPS (RATE pin low). Lift RATE for T3 and T5, which need the
  slip onset; 10 SPS is fine for the static tests.
- A kitchen scale (part masses, plate masses) and a multimeter (current sensor gain).

## The figures the bench replaces

The model's W-max drive is `CLASSES["W-max"]` in `tools/export_mjcf.py` on `MOTORS["775_PLAN40"]` and
`LINES["braid_200lb"]` in `tools/tendon_calc.py`. `winch_params()` derives the rest. At the 15 mm drum:

| Figure | Where | Model | Sourced range (docs/24) | Test |
| --- | --- | --- | --- | --- |
| Motor Kt (N m/A) | implied by `775_PLAN40` (0.6 N m / 25 A) | 0.024 | 0.0088 / 0.0095 / 0.0100 | T1 |
| Winding resistance (ohm) | implied (12 V / 25 A) | 0.48 | 0.28 / 0.18 / 0.14 | T1 |
| Stall current at 12 V (A) | `stall_current_a` | 25 | 45 / 66 / 87 | T1 (from R, never by stalling) |
| No-load speed, output (rpm) | `noload_rpm` | 300 | 270 / 300 / 325 | T1, T4 |
| Stall torque, output before eta (N m) | `stall_torque_nm` | 24.0 | 16.0 / 24.8 / 32.0 | T1 x 40 |
| Gearbox efficiency | `CLASSES["W-max"]["eta"]` | 0.60 | 0.35 / 0.50 / 0.65 | T2 |
| Drum stall torque (N m) | `t_stall` (derived) | 14.4 | 5.6 / 12.4 / 20.8 | T1 x T2, checked by T4 |
| Continuous fraction | `cont_fraction` | 0.30 (288 N line) | 0.125 / 0.13 / 0.16 (47 / 107 / 222 N) | T6 |
| Drive mass (g) | `mass_g` | 450 | 337 to 366 in the ranges file; the printed gearbox is a guess | scale |
| Rotor inertia (kg m^2) | `rotor_J` | 1.1e-5 | none | T8 |
| Unpowered hold, fraction of stall | `hold` | 0.8 | none | T7 |
| Clutch slip torque at the drum (N m) | `t_clutch` = `CLUTCH_LINE_FRACTION` x label x r_drum | 4.45 (297 N on the line) | a setting; none | T5 |
| Line stretch at a quarter of break | `STRETCH_AT_QUARTER_BREAK` | 0.02 (EA 11 125 N) | none | T9a |
| Line damping (s) | `LINE_DAMPING` | 0.02 (unmeasured; docs/13) | none | T9b |
| Line creep | not modelled (docs/13 "Not yet") | 0 | none | T9c |
| Line break as terminated (N) | `LINES["braid_200lb"]`, `lines.braid_200lb.break_n` | 890 | 641 / 801 / 979 | T10 (crimp proof only) |
| Guide friction `mu` | not modelled (docs/02: `LINE_DAMPING` is viscous only) | none | 0.1 assumed for PTFE (docs/10); 0.2 pessimistic | T11 |

## Tests

Every run writes one log (format below). "N" is the number of repeats; the refit reports the spread.

### By delivery

| When it can run | Tests |
| --- | --- |
| Supply, driver, motor, ESP32, ACS758 in hand | T0 calibration (current), T1 bare motor, T6 thermal (bare can) |
| Load cells, plates, line, crimps, lumber | T0 calibration (force), T9 line, T10 crimp proof |
| Guide rings and PFA tube | T11 guide friction |
| Printed drive (`bench-wmax-drive-print`) | T2 efficiency, T3 clutch sweep, T4 torque-speed, T5 clutch at the rated force, T7 hold, T8 inertia, T6 again on the geared drive |

### T0 - Calibrations (before anything else, and again after a week)

- **Plates:** weigh each on the kitchen scale; record grams. The lever arms: measure pivot to line and pivot to
  plate hanger in mm.
- **Load cells:** each alone, hanging 0, 1, 2, 3 plates (and the hanger): gain and offset, linearity, and a
  10-minute hold at 3 plates for the cell's own creep. They are no-name and unrated: reject a cell that drifts
  more than 1 % in 10 minutes or is non-linear by more than 2 %.
- **ACS758:** zero at no current; gain against the multimeter in series at about 2, 5 and 10 A through a power
  resistor or the stalled motor at low duty. The ESP32 ADC is non-linear near its ends: calibrate in the range
  used.
- **AS5600:** magnet centred, air gap 0.5 to 3 mm; check the reading over a full turn against a printed
  protractor (expect better than 0.5 degree after a linearity table).

### T1 - Bare 775: resistance, Kt, no-load speed and current

Replaces: `stall_current_a`, the motor torque in `stall_torque_nm` (with T2), and `motor_kt_nm_per_a`,
`motor_r_ohm` in the ranges file.

1. **R:** rotor clamped, apply 0.5 to 1.5 V (low PWM duty with the bench supply's 12 V, or a lab supply),
   read V at the terminals and I. Turn the rotor 30 degrees between readings (brush position): 6 positions,
   N = 3. R = V / I at each; report the mean and the spread. Keep each reading under 2 s.
   Expected 0.14 to 0.28 ohm. Stall current at 12 V = 12 / R: expected 45 to 87 A. **Never stall it at 12 V.**
2. **Kv / Kt:** free-running at 4, 6, 8, 10, 12 V, read V, I0 and speed. Speed from the gearbox output encoder x 40
   once the drive is built; before that, a magnet on the bare shaft read at low voltage only (the AS5600 cannot
   follow 12 000 rpm over I2C), or the second 775 coupled shaft to shaft as a generator: its open-circuit voltage
   over the first one's speed is Ke = Kt directly. Kt = (V - I0 R) / omega. Expected 0.0088 to 0.0100 N m/A,
   about 12 000 rpm and 1 to 2 A at 12 V.
3. **Torque per amp:** a printed 50 mm arm on the shaft pressing the load cell, current-limited at 3, 6, 9, 12,
   15 A in 1 s pulses. T = F x arm against I gives Kt (check against step 2) and the friction torque I0 x Kt.
   Expected 0.6 N m at the sourced stall would need 63 A: do not go there; extrapolate.

### T2 - Gearbox efficiency (needs the printed 1:40)

Replaces: `CLASSES["W-max"]["eta"]`, `eta` in the ranges file.

- **Forward:** output locked on the drum lever against the load cell, current-limited at 3 to 18 A in steps of
  3 A, 2 s each, N = 3 per step. eta = T_out / (40 x Kt x (I - I0)), with Kt from T1. Report eta against
  output torque: printed planetaries lose more at light load.
- **Moving:** lift the 2:1 lever with 1, 2, 3 plates at 12 V; mechanical power out (weight x lift speed) over
  electrical power in, minus copper loss I^2 R. This is the figure the walk uses.
- **Back-driven:** lower the same weights with the motor open-circuit and with its terminals shorted; the torque
  the weight needs to back-drive the gearbox gives the reverse efficiency.
- Expected 0.35 to 0.65 forward. Below 0.40, the model's low case is the real one: re-run docs/24's walk grid at
  the measured figure before anything else.

### T3 - Clutch: slip force against spring preload (needs the drive)

Replaces: the clutch's calibration curve, which sets `t_clutch` (T5) and D-021's current limit (90 % of slip).

- Gear output locked (motor shorted, a pin through the planet carrier). Line from the drum to the lever with
  the load cell in series. Add plates until the drum slips; the force at slip onset is the static slip force,
  the force while it slides at about 10 mm/s is the dynamic one (lever encoder against drum encoder gives the
  slip).
- Repeat at 4 spring preloads (the clutch screw at 4 settings), N = 5 each: slip force against preload.
- The lever reaches 267 N with 3 plates, just under the 297 N target, so the sweep stays below the target and the
  curve is extrapolated to it; T5 checks the extrapolation with the motor.
- Expected: static over dynamic 1.1 to 1.5 for a printed friction pair; spread under 10 % within a setting.
  A spread above 15 % means the clutch is not a protection the model can count on.

### T4 - Torque-speed line (needs the drive)

Replaces: `noload_rpm` and a check on `t_stall` at the drum (T1 x T2).

- 12 V on the BTS7960 (and the VNH5019), duty 100 %, lifting the lever with 0, 1, 2, 3 plates; speed from the
  drum encoder, line force from the load cell, current from the ACS758; N = 3. Fit force against speed: the
  intercepts are the drum stall force and the no-load line speed.
- Expected no-load line speed 424 to 511 mm/s (model 471); the fitted drum stall 5.6 to 20.8 N m (model 14.4).
  The model's walking points need 312 mm/s at 213 N (ankle) and 168 mm/s at 210 N (hip): report the measured
  speeds at those forces directly. This is the one test that says whether the 775 walks.

### T5 - Clutch at the rated force, and re-stick under motor overload (needs the drive)

Replaces: `t_clutch` (as a measured N m) and answers D-021's "Reverses if".

- Line from the drum to the load cell on a fixed anchor (no lever). Clutch set from T3's curve for 297 N. Ramp
  the motor current from 0 at 2 A/s up to the D-021 limit and then past it (to 1.2 x the slip torque, needing
  about 25 to 30 A at the sourced Kt and eta 0.5; the VNH5019's 30 A peak may not reach it, the BTS7960 will).
  Record the slip force, the slip, and whether the clutch re-sticks cleanly when the current drops.
- N = 10 at room temperature, N = 5 after T6 warmed the drive.
- Expected 297 N within 10 %. A clutch that re-sticks cleanly under motor overload lets the current limit move up
  to stall (D-021), which gives the W-max a peak torque it does not have today (docs/49: "the W-max clutch slips
  at 1.03 of its continuous rating, so there is no peak torque").

### T6 - Thermal: the continuous rating

Replaces: `cont_fraction`.

- DS18B20 on the motor can (thermal paste, tape) and on the gearbox ring. Output locked through the load cell
  (or the bare motor clamped), constant current at 7, 10 and 15 A, until the can is steady (change under 1 C in
  5 minutes) or reaches 80 C; stop at 80 C. A second run at 10 A with the fan turning (output lifting and
  lowering the lever) because the 775's own fan cools only while it turns.
- The continuous current is the highest that settles under 80 C at a 25 C room; for the gearbox, the ring
  stays under 60 C (PETG softens near 80 C). cont_fraction = Kt (I_cont - I0) / motor stall torque.
- Expected 7 to 15 A, a fraction of 0.125 to 0.16 (47 to 222 N continuous on the line; the model has 288 N).
- Room temperature in every log.

### T7 - Unpowered hold (needs the drive)

Replaces: `CLASSES["W-max"]["hold"]`, and with it whether a W-max can stand at zero power as the model's locks do
(D-015, docs/22).

- Motor open-circuit, then shorted. Clutch locked (pinned). Plates on the lever one at a time until the drive
  back-drives; then a 10-minute hold at the plate below that, reading the drum encoder for creep.
- Model: 0.8 x 14.4 = 11.5 N m at the drum (768 N on the line). A printed 1:40 planetary is likely to back-drive
  far below that. If it does, the W-max has no lock and the model's statue (locks at stillness) is wrong for
  every W-max joint: then it needs a brake, a worm (`ROBOT_TORSO_WORM`), or a hold current in the energy budget
  (docs/27). Expect this to be the surprise of the bench.

### T8 - Reflected inertia (needs the drive)

Replaces: `rotor_J` (through `armature = rotor_J x ratio^2`).

- No load on the drum: a 12 V step from rest and the spin-down after cutting power, drum encoder at 500 Hz or
  faster. From the step, the mechanical time constant tau = J R / Kt^2 with R and Kt from T1; from the spin-down,
  J = friction torque x time to stop / speed. N = 5 each.
- Expected 1.1e-5 kg m^2 at the motor (a ballpark from rotor mass and radius); within a factor of two is enough.

### T9 - Line: stretch, damping, creep

Replaces: `STRETCH_AT_QUARTER_BREAK`, `LINE_DAMPING`, and adds creep.

- **T9a stretch:** 1.00 m of braid between two crimped loops, from a fixed hook through the load cell to the
  lever. Plates on and off in steps (0, 1, 2, 3 and back), 30 s at each; elongation from the lever encoder x
  arm. EA = force / strain; report the loading and unloading branches and the first cycle apart from the fifth
  (new braid beds in). Expected: model 2 % at 222 N (1.6 % at 178 N, 2.4 % at 267 N), EA about 11 000 N; braided PE is often quoted at 3 to 4 %
  at break, which would make it stiffer than the model.
- **T9b damping:** the lever with 3 plates on the line, lifted 5 mm and dropped: a mass on a spring. The log
  decrement of the force ring-down gives the damping ratio zeta; the model's damping time is
  b / k = 2 zeta / omega_n. Expected: the model's 0.02 s (docs/13: 0.003 sways, 0.02 to 0.03 settles). Repeat
  with the line run through 1 m of PFA tube, which is where the model's damping mostly comes from.
- **T9c creep:** the same 1 m at 267 N (3 plates on the lever) for 1 hour, then overnight, logging every 10 s;
  then at about 89 N (1 plate on the lever, near the 72 N pretension of D-022) for 24 hours. Expected: fractions
  of a millimetre per day at these loads (docs/02). Creep sets how often the pretension (D-022) needs topping up.

### T10 - Crimp proof (not a break test)

Replaces nothing in the model; it qualifies the termination the model assumes.

- The plates cannot break a 200 lb line (267 N against 890 N label), and the motor would through the drum only
  with the clutch pinned, which is the failure the clutch exists to prevent. So this is a proof, not a break:
  each sleeve size that fits 0.75 mm braid, two crimps per loop as docs/02 terminates it, held at 267 N for 10
  minutes with a mark on the line at the sleeve. Pass: no slip at the mark.
- Then, once T5 works, one loop at the clutch force (297 N) for 10 minutes through the drive.
- A true break test (`lines.braid_200lb.break_n`) needs about 1 kN and a guard: not on this rig.

### T11 - Guide friction: the capstan test

Replaces nothing yet: the model has no guide friction. It gives the `mu` the refit writes and that a later
model change adds as `frictionloss` on each tendon by its wrap angle (D-082).

- Two load cells, one either side of the guide. A printed jig holds the guide and sets the wrap at 20, 45, 90 and
  180 degrees. Line pulled slowly (about 10 mm/s, the lever or the drive) under a plate on the far side.
  mu = ln(T_out / T_in) / phi, with phi in radians. Pull both ways; N = 5 per angle.
- Surfaces: alumina ring, SiC ring (if the kit has one), PFA tube cut end, a printed PETG countersink, and 1 m of
  PFA sheath bent through a known total angle (the Bowden run, docs/10).
- Expected: 0.1 assumed for PE in PTFE (docs/10); 0.2 is the pessimistic table of docs/02. At mu 0.2 a 90-degree
  ring costs 27 % of the line force and a tackle on rings loses a third to half its gain (D-047).
- Also the loss across a 608 sheave at 180 degrees: expected 3 to 5 %.

## Safety

- E-stop in series with the relay coil, fuse at the supply, and the E-stop within reach in every test.
- No 12 V stall of the 775 (66 A, about 800 W). Current limits in firmware from the ACS758 reading, and pulses
  under 2 s above 15 A.
- A line under 267 N stores energy: stand off the line's axis, put a catch strap on the plates and the lever,
  and wear eye protection when a crimp, the clutch or a printed part is under load.
- Thermal runs attended, with a stop at 80 C on the can.

## Log format (the refit's input)

Each run is two files in `bench/logs/`, named `<test>-<yyyymmdd>-<nn>`:

- `<name>.csv`: one header row, then one row per sample. Columns, SI units, any not used left empty:
  `t_s, v_bus_v, duty, i_a, enc_motor_rad, enc_gear_rad, enc_drum_rad, enc_lever_rad, f1_n, f2_n, temp_can_c,
  temp_gear_c`. Angles unwrapped. Forces after calibration.
- `<name>.json`: `test` (T1 to T11 and the step, such as `T1.R`), `date`, `operator`, `room_c`, `driver`
  (`BTS7960` or `VNH5019`), `calibration` (the T0 run it uses), `geometry` (`lever_line_mm`, `lever_plate_mm`,
  `drum_r_mm`, `ratio`, `line_len_m`, `wrap_deg`, `guide`), `load` (plates and their grams), `setting` (clutch
  preload, current limit, `terminals` as `"open"` or `"shorted"` for T2 back-driven and T7, `fan` boolean for T6
  fan-turning runs, `cycle` number for T9a, `mark_slip_mm` for T10), `notes`.

Raw HX711 counts and ADC counts may ride along as extra columns; the refit ignores columns it does not know.

## How results enter the model (D-082)

The refit (`tools/bench_fit.py`, hub task `bench-refit-script`) reads `bench/logs/` and writes:

1. `sim/bench_fit.json` in the format of `sim/motor_ranges.json` with one case, `bench`, holding the measured
   `775_PLAN40` figures (`stall_torque_nm`, `noload_rpm`, `stall_current_a`, `cont_fraction`, `eta`, `mass_g`,
   `motor_kt_nm_per_a`, `motor_r_ohm`) and `braid_200lb` where measured, each with its spread and the logs it
   came from. It runs today with `ROBOT_MOTORS=sim/bench_fit.json:bench` and needs no model change.
2. A `settings` block in the same file for what `ROBOT_MOTORS` deliberately does not move (D-041): the measured
   clutch slip torque, the line stretch, `LINE_DAMPING`, the hold fraction, `rotor_J`, creep, and `mu` per guide.
   Reading it needs a small `export_mjcf` change behind a `ROBOT_BENCH=<file>` variable, which the refit task adds.
3. A table, measured against model against the sourced range, per figure, flagged where the measurement falls
   outside the sourced range.

The committed `sim/robot.xml` does not change from the bench alone. The gauntlet, the walk grid and the one-foot
hold run on the bench case first; the model's defaults move only with a decision naming what moved
(`tools/regress.py --update`, D-078).

## Not yet

- No measurement. Every figure above is the model's or a source's.
- The logger firmware does not exist yet (`bench-logger-firmware`), and hardware delivery status is unconfirmed.
- The N20, JGB37 and 5010 tests of `bench-load-tests` are not on this rig (none of those parts were ordered).
- Whether the VNH5019 and the lumber were bought, and which parts come on 2026-12-10.

## Next

1. On the first delivery: T0, T1 (R and Kt), T6 on the bare can, T9 and T10 as their parts arrive.
2. Print the drive (`bench-wmax-drive-print`), then T2, T4, T7 first: efficiency, the walking speeds and the hold
   are the three results that can change the drive plan (D-006).
3. Run `tools/bench_fit.py` after each batch and the gauntlet on `ROBOT_MOTORS=sim/bench_fit.json:bench`.
