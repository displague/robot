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

## Step 4–6: Standing robot shell (`sim/robot.xml`, $U = 7\text{ m/s}$, $q = 29.4\text{ Pa}$)

Exported the 17 standing shell bodies (`export_mjcf.SHELL` plus `foot.L/R`, excluding prop `chair_*` and gear/drum boxes) at `qpos0` resting on $z = 0$ ($z \in [0, 1.7425]\text{ m}$).

- **Projected frontal area**:
  - Head-on: **`0.4721 m^2`** (MuJoCo effective `CdA = 0.43 m^2`).
  - Side-on: **`0.2100 m^2`** (MuJoCo effective `CdA = 0.37 m^2`, inflated because MuJoCo sums box-face drag on both arms and both legs without aerodynamic shadowing).

| Case | Cells | Projected area ($\text{m}^2$) | Force at $7\text{ m/s}$ (N) | $C_d A$ ($\text{m}^2$) | $C_d$ | Centre of drag $z_{\text{cop}}$ (m) | Last-200-iter spread |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| MuJoCo head | — | — | 12.64 | 0.430 | — | 0.950 | — |
| CFD `head_coarse` | 147,710 | 0.4721 | 15.13 | 0.515 | 1.090 | 0.893 | 0.07% |
| CFD `head_medium` | 319,864 | 0.4721 | 13.73 | 0.467 | 0.989 | 0.896 | 0.29% |
| **CFD `head_fine`** | **694,031** | **0.4721** | **13.42** | **0.456** | **0.967** | **0.893** | **0.16%** |
| MuJoCo side | — | — | 10.88 | 0.370 | — | 0.880 | — |
| **CFD `side_medium`** | **319,864** | **0.2100** | **4.32** | **0.147** | **0.700** | **0.833** | **1.98%** |

### Comparison and impact on wind maps

- **Headwind (supports MuJoCo within 20%)**: `head_fine` gives `CdA = 0.456 m^2` (**+6.1%** vs MuJoCo's `0.43 m^2`, mesh spread `0.456–0.515 m^2`, `2.3%` from medium to fine) and `z_cop = 0.893 m` (**-6.0%** vs `0.95 m`). Overturning moment about $z = 0$ is nearly identical ($0.456 \times 0.893 = 0.407$ vs $0.43 \times 0.95 = 0.4085\text{ m}^3$, `-0.3%`).
- **Sidewind (differs by > 20% — wind maps need re-reading)**: `side_medium` gives `CdA = 0.147 m^2` (**-60.3%** vs MuJoCo's `0.37 m^2`) and `z_cop = 0.833 m` (**-5.3%** vs `0.88 m`). Because $F \propto C_d A \, U^2$, the same drag force occurs at $\sqrt{0.37 / 0.147} \approx 1.59\times$ higher wind speed: MuJoCo's `left`/`right` limits in `docs/25-wind.md` and PR #7 (`stand` `10 m/s`, `walk` `5–7 m/s`) are conservative by ~60% in force (~1.59x in speed) for the standing shell. Neither `sim/robot.xml` nor `tools/sim_tendon.py` was modified.

### What steady RANS with coarse walls cannot tell us

- Steady `kOmegaSST` with `nutkWallFunction` (`addLayers false`) time-averages over wake shedding (notice `1.98%` tail spread on `side_medium`), so it cannot capture peak unsteady vortex-shedding buffeting or boundary-layer transition on the smooth capsule limbs (`thigh`, `shank`, `upperarm`, `head`).
- The rigid standing shell excludes walking posture changes (stance stagger, limb swing, torso lean) and atmospheric boundary-layer wind shear (uniform inlet used here).
