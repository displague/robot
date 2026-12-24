"""Independent OpenFOAM steady RANS (k-omega SST) check of MuJoCo standing wind drag.

Runs inside the pinned official OpenFOAM container:
  opencfd/openfoam-default@sha256:dd5aa20630a55722663bf83ba0cb74870cba130081303e32e3865007fa2aa35a

Case meshes/fields are written to a scratch directory (default /tmp/wind-cfd-runs) so
large STLs, meshes, and field files stay out of git.
"""
from __future__ import annotations

import argparse
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys

import numpy as np

IMAGE = (
    "opencfd/openfoam-default"
    "@sha256:dd5aa20630a55722663bf83ba0cb74870cba130081303e32e3865007fa2aa35a"
)
REPO = Path(__file__).resolve().parents[1]
RHO = 1.2
NU = 1.5e-5


def _write_ascii_stl(path: Path, tris: np.ndarray, solid: str = "body") -> None:
    lines = [f"solid {solid}"]
    for tri in tris:
        v0, v1, v2 = tri
        n = np.cross(v1 - v0, v2 - v0)
        norm = float(np.linalg.norm(n))
        if norm > 1e-12:
            n = n / norm
        else:
            n = np.array([0.0, 0.0, 1.0])
        lines.append(f"  facet normal {n[0]:.6e} {n[1]:.6e} {n[2]:.6e}")
        lines.append("    outer loop")
        for v in (v0, v1, v2):
            lines.append(f"      vertex {v[0]:.6e} {v[1]:.6e} {v[2]:.6e}")
        lines.append("    endloop")
        lines.append("  endfacet")
    lines.append(f"endsolid {solid}")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def _box_tris(half_sizes: np.ndarray) -> np.ndarray:
    hx, hy, hz = half_sizes
    v = np.array([
        [-hx, -hy, -hz], [+hx, -hy, -hz], [+hx, +hy, -hz], [-hx, +hy, -hz],
        [-hx, -hy, +hz], [+hx, -hy, +hz], [+hx, +hy, +hz], [-hx, +hy, +hz],
    ])
    idx = [
        (0, 2, 1), (0, 3, 2),  # -z
        (4, 5, 6), (4, 6, 7),  # +z
        (0, 1, 5), (0, 5, 4),  # -y
        (2, 3, 7), (2, 7, 6),  # +y
        (0, 4, 7), (0, 7, 3),  # -x
        (1, 2, 6), (1, 6, 5),  # +x
    ]
    return np.array([[v[a], v[b], v[c]] for a, b, c in idx], dtype=float)


def _capsule_tris(radius: float, half_len: float, n_lon: int = 16, n_lat: int = 6) -> np.ndarray:
    """Closed capsule along local Z with hemispherical caps."""
    tris = []
    # Build rings from bottom pole to top pole
    rings = []
    # Bottom hemisphere (theta from -pi/2 to 0)
    for i in range(1, n_lat + 1):
        phi = -0.5 * math.pi + 0.5 * math.pi * (i / n_lat)
        r = radius * math.cos(phi)
        z = -half_len + radius * math.sin(phi)
        rings.append([(r * math.cos(2 * math.pi * j / n_lon), r * math.sin(2 * math.pi * j / n_lon), z)
                      for j in range(n_lon)])
    # Top hemisphere (theta from 0 to +pi/2)
    for i in range(n_lat):
        phi = 0.5 * math.pi * (i / n_lat)
        r = radius * math.cos(phi)
        z = +half_len + radius * math.sin(phi)
        rings.append([(r * math.cos(2 * math.pi * j / n_lon), r * math.sin(2 * math.pi * j / n_lon), z)
                      for j in range(n_lon)])
    bot_pole = np.array([0.0, 0.0, -half_len - radius])
    top_pole = np.array([0.0, 0.0, +half_len + radius])
    for j in range(n_lon):
        jn = (j + 1) % n_lon
        tris.append([bot_pole, rings[0][jn], rings[0][j]])
    for r0, r1 in zip(rings, rings[1:]):
        for j in range(n_lon):
            jn = (j + 1) % n_lon
            tris.append([r0[j], r0[jn], r1[jn]])
            tris.append([r0[j], r1[jn], r1[j]])
    for j in range(n_lon):
        jn = (j + 1) % n_lon
        tris.append([rings[-1][j], rings[-1][jn], top_pole])
    return np.array(tris, dtype=float)


def write_cube_stl(path: Path, size: float = 0.5, center: tuple[float, float, float] = (0.0, 0.0, 1.0)) -> float:
    tris = _box_tris(np.array([size / 2, size / 2, size / 2])) + np.array(center)
    _write_ascii_stl(path, tris)
    return size * size


def write_cylinder_stl(path: Path, diameter: float = 0.10, length: float = 8.2, center: tuple[float, float, float] = (0.0, 0.0, 2.5), n_lon: int = 48) -> float:
    """Closed circular cylinder spanning Y (cross-stream slip walls) at x=0, z=2.5."""
    r = diameter / 2.0
    hy = length / 2.0
    cx, cy, cz = center
    ring0 = [(cx + r * math.cos(2 * math.pi * j / n_lon), cy - hy, cz + r * math.sin(2 * math.pi * j / n_lon)) for j in range(n_lon)]
    ring1 = [(cx + r * math.cos(2 * math.pi * j / n_lon), cy + hy, cz + r * math.sin(2 * math.pi * j / n_lon)) for j in range(n_lon)]
    p0 = np.array([cx, cy - hy, cz])
    p1 = np.array([cx, cy + hy, cz])
    tris = []
    for j in range(n_lon):
        jn = (j + 1) % n_lon
        tris.append([p0, ring0[jn], ring0[j]])
        tris.append([ring0[j], ring0[jn], ring1[jn]])
        tris.append([ring0[j], ring1[jn], ring1[j]])
        tris.append([ring1[j], ring1[jn], p1])
    _write_ascii_stl(path, np.array(tris, dtype=float))
    # Domain y spans [-4, 4] (8.0 m), so exposed frontal area inside the domain is diameter * 8.0
    return diameter * 8.0


def write_robot_stl(path: Path, yaw_deg: float = 0.0) -> tuple[float, tuple[float, float]]:
    """Export standing shell geoms from sim/robot.xml, feet resting on z=0.

    In sim/robot.xml, forward is -Y and left is +X. Rotating by -90 deg about Z
    maps forward (-Y) to -X (facing into the +X inflow = headwind); yaw_deg=90
    leaves the axes unrotated so -X (right side) faces into +X inflow (right-side
    wind) and +X (left side) is downstream; yaw_deg=180 is tailwind.
    """
    import mujoco

    model = mujoco.MjModel.from_xml_path(str(REPO / "sim/robot.xml"))
    data = mujoco.MjData(model)
    mujoco.mj_resetData(model, data)
    mujoco.mj_forward(model, data)

    # Align robot forward (-Y in MuJoCo) with -X (facing into +X inflow), plus yaw_deg
    ang = math.radians(-90.0 + yaw_deg)
    Rz = np.array([
        [math.cos(ang), -math.sin(ang), 0.0],
        [math.sin(ang), math.cos(ang), 0.0],
        [0.0, 0.0, 1.0],
    ])

    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import export_mjcf
    shell_bases = frozenset(export_mjcf.SHELL) | {"foot"}

    all_tris = []
    for g in range(model.ngeom):
        bname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, model.geom_bodyid[g]) or ""
        if bname.split(".")[0] not in shell_bases:
            continue
        gtype = model.geom_type[g]
        if gtype == mujoco.mjtGeom.mjGEOM_PLANE:
            continue
        size = model.geom_size[g]
        pos = data.geom_xpos[g]
        mat = data.geom_xmat[g].reshape(3, 3)
        if gtype == mujoco.mjtGeom.mjGEOM_BOX:
            local = _box_tris(size)
        elif gtype == mujoco.mjtGeom.mjGEOM_CAPSULE:
            local = _capsule_tris(float(size[0]), float(size[1]))
        else:
            continue
        world = (local @ mat.T) + pos
        world = world @ Rz.T
        all_tris.append(world)

    tris = np.concatenate(all_tris, axis=0)
    min_z = float(tris[:, :, 2].min())
    tris[:, :, 2] -= min_z
    _write_ascii_stl(path, tris)
    area = projected_area(tris)
    z_range = (float(tris[:, :, 2].min()), float(tris[:, :, 2].max()))
    return area, z_range


def projected_area(tris: np.ndarray, res: float = 0.002) -> float:
    """Compute projected frontal area onto the Y-Z plane (for +X inflow) by triangle rasterization."""
    y0, y1 = float(tris[:, :, 1].min()) - res, float(tris[:, :, 1].max()) + res
    z0, z1 = float(tris[:, :, 2].min()) - res, float(tris[:, :, 2].max()) + res
    ny = int(math.ceil((y1 - y0) / res))
    nz = int(math.ceil((z1 - z0) / res))
    grid = np.zeros((ny, nz), dtype=bool)
    for tri in tris:
        py = tri[:, 1]
        pz = tri[:, 2]
        iy0 = max(0, int(math.floor((py.min() - y0) / res)))
        iy1 = min(ny - 1, int(math.ceil((py.max() - y0) / res)))
        iz0 = max(0, int(math.floor((pz.min() - z0) / res)))
        iz1 = min(nz - 1, int(math.ceil((pz.max() - z0) / res)))
        if iy1 < iy0 or iz1 < iz0:
            continue
        yy = y0 + (np.arange(iy0, iy1 + 1) + 0.5) * res
        zz = z0 + (np.arange(iz0, iz1 + 1) + 0.5) * res
        Y, Z = np.meshgrid(yy, zz, indexing="ij")
        # Edge functions in (y, z)
        e0 = (py[1] - py[0]) * (Z - pz[0]) - (pz[1] - pz[0]) * (Y - py[0])
        e1 = (py[2] - py[1]) * (Z - pz[1]) - (pz[2] - pz[1]) * (Y - py[1])
        e2 = (py[0] - py[2]) * (Z - pz[2]) - (pz[0] - pz[2]) * (Y - py[2])
        inside = ((e0 >= 0) & (e1 >= 0) & (e2 >= 0)) | ((e0 <= 0) & (e1 <= 0) & (e2 <= 0))
        grid[iy0 : iy1 + 1, iz0 : iz1 + 1] |= inside
    return float(grid.sum()) * (res * res)


def build_case(
    case_dir: Path,
    stl_path: Path,
    *,
    speed: float = 7.0,
    ground_slip: bool = False,
    base_cell: float = 0.21,
    surf_levels: tuple[int, int] = (3, 4),
    wake_level: int = 2,
    end_time: int = 800,
    np_cores: int = 6,
) -> None:
    if case_dir.exists():
        shutil.rmtree(case_dir)
    for sub in ("0", "constant/triSurface", "system"):
        (case_dir / sub).mkdir(parents=True, exist_ok=True)
    shutil.copy2(stl_path, case_dir / "constant/triSurface/body.stl")

    # Domain: x in [-6, 14], y in [-4, 4], z in [0, 5]
    nx = max(10, round(20.0 / base_cell))
    ny = max(8, round(8.0 / base_cell))
    nz = max(6, round(5.0 / base_cell))

    # Free-stream turbulence: I = 1%, length scale l = 0.05 m
    k_val = 1.5 * (0.01 * speed) ** 2
    omega_val = (k_val ** 0.5) / ((0.09 ** 0.25) * 0.05)

    ground_u = "type slip;" if ground_slip else "type noSlip;"
    ground_p = "type zeroGradient;"
    ground_nut = "type zeroGradient;" if ground_slip else "type nutkWallFunction; value uniform 0;"
    ground_k = "type zeroGradient;" if ground_slip else f"type kqRWallFunction; value uniform {k_val:.6e};"
    ground_w = "type zeroGradient;" if ground_slip else f"type omegaWallFunction; value uniform {omega_val:.6e};"

    (case_dir / "0/U").write_text(f"""FoamFile
{{
    version 2.0; format ascii; class volVectorField; object U;
}}
dimensions [0 1 -1 0 0 0 0];
internalField uniform ({speed} 0 0);
boundaryField
{{
    inlet {{ type fixedValue; value uniform ({speed} 0 0); }}
    outlet {{ type inletOutlet; inletValue uniform ({speed} 0 0); value uniform ({speed} 0 0); }}
    sides {{ type slip; }}
    ground {{ {ground_u} }}
    body {{ type noSlip; }}
}}
""", encoding="utf-8")

    (case_dir / "0/p").write_text("""FoamFile
{
    version 2.0; format ascii; class volScalarField; object p;
}
dimensions [0 2 -2 0 0 0 0];
internalField uniform 0;
boundaryField
{
    inlet { type zeroGradient; }
    outlet { type fixedValue; value uniform 0; }
    sides { type slip; }
    ground { type zeroGradient; }
    body { type zeroGradient; }
}
""", encoding="utf-8")

    (case_dir / "0/k").write_text(f"""FoamFile
{{
    version 2.0; format ascii; class volScalarField; object k;
}}
dimensions [0 2 -2 0 0 0 0];
internalField uniform {k_val:.6e};
boundaryField
{{
    inlet {{ type fixedValue; value uniform {k_val:.6e}; }}
    outlet {{ type inletOutlet; inletValue uniform {k_val:.6e}; value uniform {k_val:.6e}; }}
    sides {{ type slip; }}
    ground {{ {ground_k} }}
    body {{ type kqRWallFunction; value uniform {k_val:.6e}; }}
}}
""", encoding="utf-8")

    (case_dir / "0/omega").write_text(f"""FoamFile
{{
    version 2.0; format ascii; class volScalarField; object omega;
}}
dimensions [0 0 -1 0 0 0 0];
internalField uniform {omega_val:.6e};
boundaryField
{{
    inlet {{ type fixedValue; value uniform {omega_val:.6e}; }}
    outlet {{ type inletOutlet; inletValue uniform {omega_val:.6e}; value uniform {omega_val:.6e}; }}
    sides {{ type slip; }}
    ground {{ {ground_w} }}
    body {{ type omegaWallFunction; value uniform {omega_val:.6e}; }}
}}
""", encoding="utf-8")

    (case_dir / "0/nut").write_text(f"""FoamFile
{{
    version 2.0; format ascii; class volScalarField; object nut;
}}
dimensions [0 2 -1 0 0 0 0];
internalField uniform 0;
boundaryField
{{
    inlet {{ type calculated; value uniform 0; }}
    outlet {{ type calculated; value uniform 0; }}
    sides {{ type slip; }}
    ground {{ {ground_nut} }}
    body {{ type nutkWallFunction; value uniform 0; }}
}}
""", encoding="utf-8")

    (case_dir / "constant/transportProperties").write_text(f"""FoamFile
{{
    version 2.0; format ascii; class dictionary; object transportProperties;
}}
transportModel Newtonian;
nu {NU:.6e};
""", encoding="utf-8")

    (case_dir / "constant/turbulenceProperties").write_text("""FoamFile
{
    version 2.0; format ascii; class dictionary; object turbulenceProperties;
}
simulationType RAS;
RAS
{
    RASModel kOmegaSST;
    turbulence on;
    printCoeffs on;
}
""", encoding="utf-8")

    (case_dir / "system/blockMeshDict").write_text(f"""FoamFile
{{
    version 2.0; format ascii; class dictionary; object blockMeshDict;
}}
scale 1;
vertices
(
    (-6 -4 0) (14 -4 0) (14 4 0) (-6 4 0)
    (-6 -4 5) (14 -4 5) (14 4 5) (-6 4 5)
);
blocks
(
    hex (0 1 2 3 4 5 6 7) ({nx} {ny} {nz}) simpleGrading (1 1 1)
);
boundary
(
    inlet {{ type patch; faces ((0 4 7 3)); }}
    outlet {{ type patch; faces ((1 2 6 5)); }}
    ground {{ type wall; faces ((0 3 2 1)); }}
    sides {{ type patch; faces ((0 1 5 4) (3 7 6 2) (4 5 6 7)); }}
);
""", encoding="utf-8")

    (case_dir / "system/snappyHexMeshDict").write_text(f"""FoamFile
{{
    version 2.0; format ascii; class dictionary; object snappyHexMeshDict;
}}
castellatedMesh true;
snap true;
addLayers false;

geometry
{{
    body.stl {{ type triSurfaceMesh; name body; }}
    wake {{ type searchableBox; min (-1.0 -1.2 0.0); max (4.5 1.2 2.0); }}
}};

castellatedMeshControls
{{
    maxLocalCells 2000000;
    maxGlobalCells 6000000;
    minRefinementCells 10;
    maxLoadUnbalance 0.10;
    nCellsBetweenLevels 3;
    features ();
    refinementSurfaces
    {{
        body {{ level ({surf_levels[0]} {surf_levels[1]}); patchInfo {{ type wall; }} }}
    }}
    resolveFeatureAngle 30;
    refinementRegions
    {{
        wake {{ mode inside; levels ((1E15 {wake_level})); }}
    }}
    locationInMesh (3.0 0.0 3.0);
    allowFreeStandingZoneFaces true;
}}

snapControls
{{
    nSmoothPatch 3;
    tolerance 2.0;
    nSolveIter 30;
    nRelaxIter 5;
}}

addLayersControls
{{
    relativeSizes true;
    layers {{}}
    expansionRatio 1.2;
    finalLayerThickness 0.3;
    minThickness 0.1;
    nGrow 0;
    featureAngle 60;
    nRelaxIter 3;
    nSmoothSurfaceNormals 1;
    nSmoothNormals 3;
    nSmoothThickness 10;
    maxFaceThicknessRatio 0.5;
    maxThicknessToMedialRatio 0.3;
    minMedialAxisAngle 90;
    nBufferCellsNoExtrude 0;
    nLayerIter 50;
}}

meshQualityControls
{{
    maxNonOrtho 65;
    maxBoundarySkewness 20;
    maxInternalSkewness 4;
    maxConcave 80;
    minVol 1e-13;
    minTetQuality -1e30;
    minArea -1;
    minTwist 0.02;
    minDeterminant 0.001;
    minFaceWeight 0.05;
    minVolRatio 0.01;
    minTriangleTwist -1;
    nSmoothScale 4;
    errorReduction 0.75;
}}

mergeTolerance 1e-6;
""", encoding="utf-8")

    (case_dir / "system/decomposeParDict").write_text(f"""FoamFile
{{
    version 2.0; format ascii; class dictionary; object decomposeParDict;
}}
numberOfSubdomains {np_cores};
method scotch;
""", encoding="utf-8")

    (case_dir / "system/controlDict").write_text(f"""FoamFile
{{
    version 2.0; format ascii; class dictionary; object controlDict;
}}
application simpleFoam;
startFrom startTime;
startTime 0;
stopAt endTime;
endTime {end_time};
deltaT 1;
writeControl timeStep;
writeInterval {end_time};
purgeWrite 1;
writeFormat ascii;
writePrecision 6;
timeFormat general;
timePrecision 6;
runTimeModifiable true;

functions
{{
    forces
    {{
        type forces;
        libs ("libforces.so");
        writeControl timeStep;
        writeInterval 1;
        patches (body);
        rho rhoInf;
        rhoInf {RHO};
        CofR (0 0 0);
    }}
}}
""", encoding="utf-8")

    (case_dir / "system/fvSchemes").write_text("""FoamFile
{
    version 2.0; format ascii; class dictionary; object fvSchemes;
}
ddtSchemes { default steadyState; }
gradSchemes { default cellLimited Gauss linear 1; }
divSchemes
{
    default none;
    div(phi,U) bounded Gauss linearUpwind grad(U);
    div(phi,k) bounded Gauss upwind;
    div(phi,omega) bounded Gauss upwind;
    div((nuEff*dev2(T(grad(U))))) Gauss linear;
}
laplacianSchemes { default Gauss linear limited corrected 0.5; }
interpolationSchemes { default linear; }
snGradSchemes { default limited corrected 0.5; }
wallDist { method meshWave; }
""", encoding="utf-8")

    (case_dir / "system/fvSolution").write_text("""FoamFile
{
    version 2.0; format ascii; class dictionary; object fvSolution;
}
solvers
{
    p { solver GAMG; tolerance 1e-6; relTol 0.01; smoother GaussSeidel; }
    "(U|k|omega)" { solver smoothSolver; smoother symGaussSeidel; tolerance 1e-6; relTol 0.05; }
}
SIMPLE
{
    nNonOrthogonalCorrectors 1;
    consistent yes;
    residualControl
    {
        p 1e-4;
        U 1e-4;
        "(k|omega)" 1e-4;
    }
}
relaxationFactors
{
    fields { p 0.3; }
    equations { U 0.7; k 0.7; omega 0.7; }
}
""", encoding="utf-8")


def run_openfoam(case_dir: Path, np_cores: int = 6) -> None:
    script = (
        f"cd /case && "
        f"blockMesh > log.blockMesh 2>&1 && "
        f"decomposePar -force > log.decompose1 2>&1 && "
        f"mpirun --allow-run-as-root -np {np_cores} snappyHexMesh -parallel -overwrite > log.snappy 2>&1 && "
        f"reconstructParMesh -constant > log.reconstructMesh 2>&1 && "
        f"rm -rf processor* && "
        f"decomposePar -force > log.decompose 2>&1 && "
        f"mpirun --allow-run-as-root -np {np_cores} checkMesh -parallel > log.checkMesh 2>&1 && "
        f"mpirun --allow-run-as-root -np {np_cores} simpleFoam -parallel > log.simpleFoam 2>&1; "
        f"rc=$?; chmod -R a+rwX /case; exit $rc"
    )
    cmd = [
        "docker", "run", "--rm",
        "-v", f"{case_dir}:/case",
        "-w", "/case",
        IMAGE,
        "bash", "-c", script,
    ]
    subprocess.run(cmd, check=True)


def parse_forces(case_dir: Path, speed: float, area: float) -> dict:
    fpath = case_dir / "postProcessing/forces/0/force.dat"
    mpath = case_dir / "postProcessing/forces/0/moment.dat"
    if not fpath.exists():
        # OpenFOAM 2406 writes forces.dat or force.dat depending on version
        alt = list((case_dir / "postProcessing/forces/0").glob("force*.dat"))
        fpath = alt[0]
    def _tail(p: Path) -> list[tuple[float, float, float, float]]:
        rows = []
        for line in p.read_text(encoding="utf-8").splitlines():
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            nums = [float(x) for x in line.replace("(", " ").replace(")", " ").split()]
            rows.append((nums[0], nums[1], nums[2], nums[3]))
        return rows

    f_rows = _tail(fpath)
    last_n = f_rows[-min(200, len(f_rows)):]
    fx = float(np.mean([r[1] for r in last_n]))
    fx_spread = float(max(r[1] for r in last_n) - min(r[1] for r in last_n)) / max(1e-9, abs(fx))
    q = 0.5 * RHO * speed * speed
    cda = fx / q
    cd = cda / area
    z_cop = None
    if mpath.exists() or list((case_dir / "postProcessing/forces/0").glob("moment*.dat")):
        mp = mpath if mpath.exists() else list((case_dir / "postProcessing/forces/0").glob("moment*.dat"))[0]
        m_rows = _tail(mp)[-min(200, len(f_rows)):]
        my = float(np.mean([r[2] for r in m_rows]))
        z_cop = my / fx if abs(fx) > 1e-9 else 0.0
    cells = None
    cm_log = case_dir / "log.checkMesh"
    if cm_log.exists():
        for line in cm_log.read_text(encoding="utf-8").splitlines():
            if "cells:" in line:
                cells = int(line.split()[-1])
                break
    iters = int(f_rows[-1][0])
    return dict(iters=iters, cells=cells, fx=fx, cda=cda, cd=cd, z_cop=z_cop, tail_spread=fx_spread)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--case",
        choices=(
            "cube",
            "cylinder",
            "head_coarse",
            "head_medium",
            "head_fine",
            "tail_coarse",
            "tail_medium",
            "tail_fine",
            "side_medium",
            "side_15_medium",
            "all",
        ),
        default="cube",
    )
    ap.add_argument("--speed", type=float, default=7.0)
    ap.add_argument("--runs-dir", type=Path, default=Path("/tmp/wind-cfd-runs"))
    args = ap.parse_args()

    args.runs_dir.mkdir(parents=True, exist_ok=True)
    cases = (
        ["head_coarse", "head_medium", "head_fine", "side_medium"]
        if args.case == "all"
        else [args.case]
    )
    for name in cases:
        cdir = args.runs_dir / f"{name}_{int(args.speed)}"
        stl = args.runs_dir / f"{name}.stl"
        if name == "cube":
            area = write_cube_stl(stl, size=0.5, center=(0.0, 0.0, 1.0))
            build_case(cdir, stl, speed=args.speed, ground_slip=True, base_cell=0.16, surf_levels=(3, 4), wake_level=2)
        elif name == "cylinder":
            area = write_cylinder_stl(stl, diameter=0.10, length=8.2, center=(0.0, 0.0, 1.0))
            build_case(cdir, stl, speed=args.speed, ground_slip=True, base_cell=0.21, surf_levels=(3, 4), wake_level=2)
            # Expand wake box across y in [-4, 4] so the spanning cylinder sits inside level-2 refinement
            shm = (cdir / "system/snappyHexMeshDict").read_text(encoding="utf-8")
            old_wake = "min (-1.0 -1.2 0.0); max (4.5 1.2 2.0);"
            assert old_wake in shm, f"missing wake box in {cdir / 'system/snappyHexMeshDict'}"
            shm = shm.replace(old_wake, "min (-1.0 -4.0 0.0); max (4.5 4.0 2.0);", 1)
            (cdir / "system/snappyHexMeshDict").write_text(shm, encoding="utf-8")
        else:
            yaw = (
                90.0 if name == "side_medium"
                else 105.0 if name == "side_15_medium"
                else 180.0 if name.startswith("tail_")
                else 0.0
            )
            area, z_range = write_robot_stl(stl, yaw_deg=yaw)
            base = {"coarse": 0.28, "medium": 0.21, "fine": 0.16}[name.split("_")[-1]]
            build_case(cdir, stl, speed=args.speed, ground_slip=False, base_cell=base, surf_levels=(3, 4), wake_level=2)
            print(f"{name}: projected_area={area:.4f} m^2, z_range={z_range}")
        run_openfoam(cdir, np_cores=6)
        res = parse_forces(cdir, args.speed, area)
        print(f"{name} @ {args.speed} m/s: {res}")


if __name__ == "__main__":
    main()
