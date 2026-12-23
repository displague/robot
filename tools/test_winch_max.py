"""Verify winch_max.py geometry: planetary math, manifold STLs, interference, pockets, and gear clearance.

Run headless:
    blender -b -P tools/test_winch_max.py
"""

import math
import os
import sys
import tempfile

import bmesh
import bpy
from mathutils.bvhtree import BVHTree

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "cad", "blender"))

import winch_max  # noqa: E402


def check_planetary_math():
    p = winch_max.P
    assert p["r1"] == p["s1"] + 2 * p["p1"], "Stage 1 mesh equation failed"
    assert p["r2"] == p["s2"] + 2 * p["p2"], "Stage 2 mesh equation failed"
    assert (p["s1"] + p["r1"]) % p["np1"] == 0, "Stage 1 planets cannot be equally spaced"
    assert (p["s2"] + p["r2"]) % p["np2"] == 0, "Stage 2 planets cannot be equally spaced"
    ratio1 = 1 + p["r1"] / p["s1"]
    ratio2 = 1 + p["r2"] / p["s2"]
    assert math.isclose(ratio1 * ratio2, 40.0), f"Expected 1:40, got 1:{ratio1 * ratio2}"
    # Planet-to-planet addendum clearance
    for s, pl, m, np in ((p["s1"], p["p1"], p["m1"], p["np1"]), (p["s2"], p["p2"], p["m2"], p["np2"])):
        rc = 0.5 * m * (s + pl)
        dist = 2.0 * rc * math.sin(math.pi / np)
        tip_d = m * (pl + 2.0)
        assert dist > tip_d + 1.0, f"Planets collide: center dist {dist:.2f} <= tip dia {tip_d:.2f}"


def check_dimensions():
    p = winch_max.P
    # 775 motor
    assert math.isclose(p["motor_mount_spacing"], 29.0)
    assert p["motor_mount_d"] >= 4.2
    assert p["motor_shaft_d"] == 5.0
    assert p["motor_shaft_d"] + p["motor_shaft_clear"] > 5.0
    # 608-2RS & 625ZZ bearing fits
    assert p["b608_od"] + p["bearing_od_clear"] > 22.0
    assert p["b608_id"] - p["bearing_id_clear"] < 8.0
    assert p["b625_od"] + p["bearing_od_clear"] > 16.0
    assert p["b625_id"] - p["bearing_id_clear"] < 5.0
    # 6 x 2.5 mm magnet pockets & M3 inserts
    assert p["mag_d"] + p["mag_d_clear"] > 6.0
    assert p["mag_h"] + p["mag_h_clear"] > 2.5
    assert 3.8 <= p["insert_m3_d"] <= 4.2
    assert p["insert_m3_depth"] >= 5.0
    # 15 mm drum & gear mesh backlash
    assert p["drum_r"] == 15.0
    assert p["backlash_mm"] >= 0.12


def check_no_interference():
    """Verify assembled parts do not overlap beyond a 0.05 mm surface-contact tolerance."""
    objs = {o.name: o for o in bpy.context.scene.objects if o.type == "MESH" and o.name != "capstan_jig"}
    trees = {}
    for name, obj in objs.items():
        bm = bmesh.new()
        bm.from_mesh(obj.data)
        bm.transform(obj.matrix_world)
        # Shrink each vertex inward by 0.05 mm along its normal so flush contact faces don't trigger overlap
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
        for v in bm.verts:
            v.co -= v.normal * 0.05
        trees[name] = BVHTree.FromBMesh(bm)
        bm.free()

    names = sorted(trees)
    for i, a in enumerate(names):
        for b in names[i + 1 :]:
            hits = trees[a].overlap(trees[b])
            assert not hits, f"Interference between {a} and {b}: {len(hits)} triangle pairs"


def check_stls_reimport(out_dir):
    for fname in sorted(os.listdir(out_dir)):
        if not fname.endswith(".stl"):
            continue
        path = os.path.join(out_dir, fname)
        bpy.ops.wm.read_factory_settings(use_empty=True)
        bpy.ops.import_mesh.stl(filepath=path)
        obj = bpy.context.active_object
        bm = bmesh.new()
        bm.from_mesh(obj.data)
        nm = sum(1 for e in bm.edges if not e.is_manifold)
        vol = bm.calc_volume(signed=False)
        bm.free()
        assert nm == 0, f"{fname} re-imported with {nm} non-manifold edges"
        assert vol > 500.0, f"{fname} volume unexpectedly small: {vol}"


def main():
    check_planetary_math()
    check_dimensions()
    with tempfile.TemporaryDirectory(prefix="test_wmax_") as tmp:
        winch_max.main(tmp)
        check_no_interference()
        check_stls_reimport(tmp)
    print("PASS: planetary math, dimensions, interference, and manifold STL checks all passed.")


if __name__ == "__main__":
    main()
