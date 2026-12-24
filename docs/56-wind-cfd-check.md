---
title: "56 - An independent check of the wind drag with OpenFOAM: head-on agrees within about 8%, side-on is not determined (P-091)"
summary: "OpenFOAM steady k-omega SST on the standing shell gives CdA 0.465 m^2 head-on against the model's 0.43, but the same set-up underpredicts a smooth cylinder by 41%, so the agreement is tentative and the side drag is not determined; the model is unchanged"
section: "Model fidelity"
---

# 56 - An independent check of the wind drag with OpenFOAM: head-on agrees within about 8%, side-on is not determined (P-091)

## Plan (before running CFD)

Every wind result in `docs/25-wind.md` and the static-walk wind checks uses MuJoCo's fluid-box drag model (`opt.density = 1.2 kg/m^3`, `Cd = 1` on each body's inertia box), which gives `CdA = 0.43 m^2` (centre of drag `0.95 m`) head-on and `0.37 m^2` (`0.88 m`) from the side. This study checks those numbers with an independent solver (OpenFOAM steady RANS) on the standing shell exported from `sim/robot.xml`.

### Container image and limits

- Official OpenFOAM image pinned by digest:
  `opencfd/openfoam-default@sha256:dd5aa20630a55722663bf83ba0cb74870cba130081303e32e3865007fa2aa35a` (`opencfd/openfoam-default:2406`).
- Max 6 CPU cores (`decomposePar` + `mpirun -np 6`), 24 GB RAM, under 60 minutes per run.
- Case setup scripts/templates go in the repo; generated meshes, fields, and STL files over 1 MB stay out of git.

### Geometry, domain, and boundary conditions

- **Validation shape (step 3)**: a sharp-edged cube of side $L = 0.50\text{ m}$ centered at $(0, 0, 1.0)\text{ m}$ in uniform $7\text{ m/s}$ flow ($Re = U L / \nu \approx 2.33 \times 10^5$), where Hoerner (*Fluid-Dynamic Drag*, 1965, Ch. 3) gives $C_d = 1.05$ for a cube normal to flow (Reynolds-independent above $Re > 10^4$). Must fall within $\pm 15\%$ ($0.89$–$1.21$) before running the robot.
- **Robot shell (step 4)**: standing shell exported directly from `sim/robot.xml` at standing pose (`qpos0`, feet on $z = 0$) using `export_mjcf.SHELL` primitives (boxes and capsules tessellated into a closed STL), plus frontal area computed from the exported mesh alongside MuJoCo's `0.43 / 0.37 m^2`.
- **Domain**: $x_{\text{stream}} \in [-6, 14]\text{ m}$, $y_{\text{cross}} \in [-4, 4]\text{ m}$, $z \in [0, 5]\text{ m}$ (blockage $< 2\%$).
- **Boundary conditions**:
  - Inlet: uniform `fixedValue` $U = 7\text{ m/s}$ (air $\rho = 1.2\text{ kg/m}^3$, $\nu = 1.5 \times 10^{-5}\text{ m}^2/\text{s}$), low free-stream turbulence ($I = 1\%$, $\ell = 0.05\text{ m}$).
  - Outlet: `zeroGradient` velocity, `fixedValue` $p = 0$.
  - Ground ($z = 0$): `noSlip` wall for the standing robot; `slip` on side/top domain walls (and all outer walls for the free-stream cube).
  - Body surface: `noSlip` wall with standard wall functions (`nutkWallFunction`, `kqRWallFunction`, `omegaWallFunction`).

### Turbulence model, solver, and mesh refinement

- Steady incompressible RANS: `simpleFoam` with `kOmegaSST`.
- Three mesh resolutions for the robot headwind (`coarse`, `medium`, `fine`) via `blockMesh` + `snappyHexMesh` (base cell sizes `0.28 m`, `0.21 m`, `0.16 m` with 3-level surface refinement and wake box refinement) to quantify mesh spread rather than assuming mesh independence.
- Sidewind (`left` / $+x$ to $-x$ or $+y$ cross-stream rotation) at `medium` resolution at $7\text{ m/s}$ (plus $3$ and $12\text{ m/s}$ on `medium` if cheap).

### Convergence and comparison rules (registered before seeing results)

- **Convergence**: residuals $< 10^{-4}$ for $p, U, k, \omega$ or `simpleFoam` run to 1,500 iterations with $C_d A$ and centre-of-drag height $z_{\text{cop}}$ (from total pitching moment about $z = 0$ divided by drag force: $z_{\text{cop}} = M_{\text{pitch}} / F_{\text{drag}}$) varying by $< 1\%$ over the final 200 iterations.
- **Comparison rule**:
  - **Within 20%** of MuJoCo's `CdA` (`0.43 / 0.37 m^2`) and centre of drag (`0.95 / 0.88 m`): supports the MuJoCo drag model.
  - **More than 20% difference**: the wind maps in `docs/25-wind.md` and `docs/55-walk-in-wind.md` need re-reading at the corrected force/moment; do **not** modify `sim/robot.xml` or `tools/sim_tendon.py`.

## Step 3: Validation (cube and circular cylinder at $U = 7\text{ m/s}$)

1. **Cube** ($L = 0.50\text{ m}$, $Re \approx 2.33 \times 10^5$, `655,835` cells, `1,200` iterations, `tail_spread = 0.007%`):
   - Measured: $F_x = 7.778\text{ N}$, $C_d A = 0.2646\text{ m}^2$, **$C_d = 1.058$**, $z_{\text{cop}} = 1.000\text{ m}$.
   - Published Hoerner (1965, Ch. 3) $C_d = 1.05$: **+0.78% error** (passes $\pm 15\%$ gate for sharp-edged bluff bodies).
2. **Circular cylinder** ($D = 0.10\text{ m}$ spanning slip walls at $z = 1.0\text{ m}$, $Re \approx 4.67 \times 10^4$, `785,232` cells, `800` iterations, `tail_spread = 0.16%`, surface cell size $\approx 0.13 D$ matching the robot's `0.08–0.12 m` capsule limbs):
   - Measured: $F_x = 16.669\text{ N}$, $F_z = -5.58\text{ N}$, $C_d A = 0.5670\text{ m}^2$, **$C_d = 0.709$**, $z_{\text{cop}} = 1.000\text{ m}$.
   - Published Hoerner (1965, Ch. 3) / Schlichting subcritical $C_d \approx 1.20$: **-40.9% error (FAILS the $\pm 15\%$ gate)**. The steady vertical force of `-5.58 N` (a third of the `16.67 N` drag) on a symmetric shape shows asymmetric steady convergence; delayed separation from wall-function steady RANS is a likely cause, not a shown one.

## Step 4–6: Standing robot shell (`sim/robot.xml`, $U = 7\text{ m/s}$, $q = 29.4\text{ Pa}$)

Exported the 17 standing shell bodies (`export_mjcf.SHELL` plus `foot.L/R`, excluding prop `chair_*` and gear/drum boxes) at `qpos0` resting on $z = 0$ ($z \in [0, 1.7425]\text{ m}$).

- **Projected frontal area** (geometric area bracket, not a CFD drag claim):
  - Head-on / tail-on: **`0.4721 m^2`** (MuJoCo effective `CdA = 0.430 m^2`, `0.431 m^2` on the same shell boxes).
  - Side-on ($0^\circ$ exact alignment): **`0.2100 m^2`**; $15^\circ$ off side-on: **`0.2916 m^2`** (MuJoCo effective `CdA = 0.370 m^2`, `0.364 m^2` on the same shell boxes, because MuJoCo sums box-face drag on both arms and both legs without aerodynamic shadowing).

| Case | Cells | Projected area ($\text{m}^2$) | Force at $7\text{ m/s}$ (N) | $C_d A$ ($\text{m}^2$) | $C_d$ | Centre of drag $z_{\text{cop}}$ (m) | Last-200-iter spread | Status |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| MuJoCo head / tail | — | — | 12.64 | 0.430 | — | 0.950 | — | baseline |
| CFD `tail_coarse` (`+90°`, at `6d2fa96`) | 147,710 | 0.4721 | 15.13 | 0.515 | 1.090 | 0.893 | 0.07% | converged (tailwind) |
| CFD `tail_medium` (`+90°`, at `6d2fa96`) | 319,864 | 0.4721 | 13.73 | 0.467 | 0.989 | 0.896 | 0.29% | converged (tailwind) |
| CFD `tail_fine` (`+90°`, at `6d2fa96`) | 694,031 | 0.4721 | 13.42 | 0.456 | 0.967 | 0.893 | 0.16% | converged (tailwind) |
| **CFD `head_medium` (`-90°`, true headwind)** | **319,864** | **0.4721** | **13.68** | **0.465** | **0.985** | **0.902** | **0.06%** | **converged (headwind)** |
| MuJoCo side | — | — | 10.88 | 0.370 | — | 0.880 | — | baseline |
| CFD `side_medium` ($0^\circ$, left, at `6d2fa96`) | 319,864 | 0.2100 | 4.32 | 0.147 | 0.700 | 0.833 | 1.98% | **fails `< 1%` rule; cylinder failed** |
| CFD `side_15_medium` ($15^\circ$ off, right) | 320,405 | 0.2916 | 5.86 | 0.199 | 0.684 | 0.833 | 0.19% | **cylinder failed** |

Note: the recorded `tail_*` and `side_medium` rows came from the earlier `head_*` and `side_medium` runs at `6d2fa96` (`+90°` / `180°` rotation); current `--case tail_*` (`yaw_deg = 180°`) reproduces that tailwind orientation.

### Comparison and what is supported

- **Headwind / tailwind (caveated)**: True `head_medium` (`0.465 m^2`, `z_cop = 0.902 m`) and `tail_medium`/`tail_fine` (`0.467`/`0.456 m^2`, `z_cop = 0.896`/`0.893 m`) agree with MuJoCo's `0.43 m^2` and `0.95 m` within ~6–8%, with a `2.3%` medium-to-fine mesh spread on `CdA`. **Caveat**: the standing shell includes smooth capsule limbs, and the cylinder validation showed this steady RANS wall-function setup underpredicts smooth-cylinder drag by `40.9%` (`Cd = 0.709` vs `1.20`).
- **Sidewind (not determined by this method)**: Because the cylinder validation failed (`-40.9%`), `side_medium` also failed the `< 1%` convergence rule (`1.98%`) on a single mesh, and `side_15_medium` shows a `38.9%` jump in projected area (`0.210 -> 0.292 m^2`) off exact alignment, the CFD sidewind `CdA` (`0.147` at `0°`, `0.199` at `15°`, `Cd ~ 0.68–0.70`) is **not determined by this method**. What is supported: MuJoCo sums both arms and both legs without shadowing (geometric projected area is `0.210–0.292 m^2` vs MuJoCo's `0.364–0.370 m^2`), so MuJoCo's sidewind drag is probably too high, though the size of that difference is not established here. Neither `sim/robot.xml` nor `tools/sim_tendon.py` was modified.

### What steady RANS with coarse walls cannot tell us

- Steady `kOmegaSST` with `nutkWallFunction` (`addLayers false`) time-averages over wake shedding (notice `1.98%` tail spread on `side_medium`), so it cannot capture peak unsteady vortex-shedding buffeting or boundary-layer transition on the smooth capsule limbs (`thigh`, `shank`, `upperarm`, `head`).
- The rigid standing shell excludes walking posture changes (stance stagger, limb swing, torso lean) and atmospheric boundary-layer wind shear (uniform inlet used here).

## Not yet

- The side drag. It needs a method that passes the cylinder check first (resolved boundary layers or a transition
  model, and an unsteady run), on three meshes, at 0 and 15 degrees off side-on.

## Next

- If the side drag matters for a decision, pass the smooth cylinder within 15% before running the robot again. Until
  then the side-wind results in `docs/25-wind.md` and `docs/55-walk-in-wind.md` use a drag that is probably too high.
