---
title: "Draft - Independent wind drag check with OpenFOAM steady RANS"
summary: "Plan and setup for checking MuJoCo's standing wind drag (CdA 0.43 / 0.37 m^2, centre of drag 0.95 / 0.88 m) against OpenFOAM steady k-omega SST RANS on the exported standing shell, starting with a cube validation at Re ~ 2.3e5"
section: "Model fidelity"
---

# Draft - Independent wind drag check with OpenFOAM steady RANS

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
  - **More than 20% difference**: the wind maps in `docs/25-wind.md` and PR #7 need re-reading at the corrected force/moment; do **not** modify `sim/robot.xml` or `tools/sim_tendon.py`.

## Step 3: Cube validation ($L = 0.50\text{ m}$, $U = 7\text{ m/s}$, $Re \approx 2.33 \times 10^5$)

- Mesh: `655,835` cells (`base_cell = 0.16 m`, `surf_levels = (3, 4)`, `wake_level = 2`), `1,200` iterations, `tail_spread = 6.6e-5`.
- Measured: $F_x = 7.778\text{ N}$, $C_d A = 0.2646\text{ m}^2$, **$C_d = 1.058$**, $z_{\text{cop}} = 1.000\text{ m}$.
- Published Hoerner (1965, Ch. 3) $C_d = 1.05$: **+0.78% error**, passing the $\pm 15\%$ validation gate.
