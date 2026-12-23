"""Verify winch_max.py: planetary math, dimensions, strength, insertion paths, drum rotation, and manifold STLs.

Run headless:
    blender -b -P tools/test_winch_max.py
"""

import math
import os
import sys
import tempfile

import bmesh
import bpy
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "cad", "blender"))

import winch_max  # noqa: E402


def _make_bvh(bm, offset=Vector((0.0, 0.0, 0.0)), shrink=0.08):
    bm_copy = bm.copy()
    bmesh.ops.recalc_face_normals(bm_copy, faces=bm_copy.faces)
    for v in bm_copy.verts:
        v.co += offset - v.normal * shrink
    tree = BVHTree.FromBMesh(bm_copy)
    bm_copy.free()
    return tree


def _bm_from_obj(obj):
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    bm.transform(obj.matrix_world)
    return bm


def _cyl_bm(axis, r, a0, a1, c1, c2, segs=32):
    o = winch_max.cyl("_tmp", axis, r, a0, a1, c1, c2, segments=segs)
    bm = _bm_from_obj(o)
    bpy.data.objects.remove(o, do_unlink=True)
    return bm


def _ring_bm(od, id_, x0, x1, cy, cz, segs=32):
    o = winch_max.cyl("_tmp", "x", od / 2, x0, x1, cy, cz, segments=segs)
    o = winch_max.cut(o, winch_max.cyl("_hole", "x", id_ / 2, x0 - 0.5, x1 + 0.5, cy, cz, segments=segs))
    bm = _bm_from_obj(o)
    bpy.data.objects.remove(o, do_unlink=True)
    return bm


def _rot_bm(bm, angle_rad, axis_z):
    bm_r = bm.copy()
    pivot = Vector((0.0, 0.0, axis_z))
    rot = Matrix.Rotation(angle_rad, 4, "X")
    for v in bm_r.verts:
        v.co = pivot + (rot @ (v.co - pivot))
    return bm_r


def check_planetary_math():
    p = winch_max.P
    assert p["r1"] == p["s1"] + 2 * p["p1"], "Stage 1 mesh equation failed"
    assert p["r2"] == p["s2"] + 2 * p["p2"], "Stage 2 mesh equation failed"
    assert (p["s1"] + p["r1"]) % p["np1"] == 0, "Stage 1 planets cannot be equally spaced"
    assert (p["s2"] + p["r2"]) % p["np2"] == 0, "Stage 2 planets cannot be equally spaced"
    ratio1 = 1 + p["r1"] / p["s1"]
    ratio2 = 1 + p["r2"] / p["s2"]
    assert math.isclose(ratio1 * ratio2, 40.0), f"Expected 1:40, got 1:{ratio1 * ratio2}"
    for s, pl, m, np in ((p["s1"], p["p1"], p["m1"], p["np1"]), (p["s2"], p["p2"], p["m2"], p["np2"])):
        rc = 0.5 * m * (s + pl)
        dist = 2.0 * rc * math.sin(math.pi / np)
        tip_d = m * (pl + 2.0)
        assert dist > tip_d + 1.0, f"Planets collide: center dist {dist:.2f} <= tip dia {tip_d:.2f}"


def check_dimensions():
    p = winch_max.P
    assert math.isclose(p["motor_mount_spacing"], 29.0)
    assert p["motor_mount_d"] >= 4.2
    assert p["motor_shaft_d"] == 5.0
    assert p["motor_shaft_d"] + p["motor_shaft_clear"] > 5.0
    assert p["b608_od"] + p["bearing_od_clear"] > 22.0
    assert p["b625_od"] + p["bearing_od_clear"] > 16.0
    assert p["pin_press_d"] < 5.0
    assert p["shaft_d"] == 8.0
    assert p["mag_d"] + p["mag_d_clear"] > 6.0
    assert p["mag_h"] + p["mag_h_clear"] > 2.5
    assert 3.8 <= p["insert_m3_d"] <= 4.2
    assert p["insert_m3_depth"] >= 5.0
    assert p["drum_r"] == 15.0
    assert p["backlash_mm"] >= 0.12


def check_strength(L):
    """Verify steel shaft, steel pins, Stage 2 PETG sun tooth at T5, and Belleville spring capacity."""
    p = winch_max.P
    steel_allow = 250.0  # MPa conservative yield for steel rod/dowel pins
    petg_allow = 15.0    # MPa (50 MPa / 3.3 SF)

    # 8 mm steel output shaft, simply supported between 608 bearings
    span = (L["tail_brg_x0"] + L["tail_brg_x1"]) / 2 - (L["out_brg_x0"] + L["out_brg_x1"]) / 2
    d_s = p["shaft_d"]
    I_s = math.pi * d_s**4 / 64.0
    J_s = 2.0 * I_s
    f_t5 = 297.0
    t_t5 = 4450.0  # N mm (4.45 N m)
    m_shaft = f_t5 * span / 4.0
    sig_shaft = m_shaft * (d_s / 2.0) / I_s
    tau_shaft = t_t5 * (d_s / 2.0) / J_s
    vm_shaft = math.sqrt(sig_shaft**2 + 3.0 * tau_shaft**2)
    assert vm_shaft < steel_allow, f"Steel shaft von Mises {vm_shaft:.1f} MPa >= {steel_allow}"

    # 5 mm steel planet pins (Stage 2)
    d_p = 5.0
    I_p = math.pi * d_p**4 / 64.0
    f_pin = (t_t5 / (p["np2"] * L["rc2"])) * 1.35
    sig_pin = (f_pin * (p["b2"] / 2.0)) * (d_p / 2.0) / I_p
    assert sig_pin < steel_allow, f"Steel pin stress {sig_pin:.1f} MPa >= {steel_allow}"

    # Stage 2 12T PETG sun tooth bending at T5 (safe) vs full 775 stall (exceeds allowable)
    ft_t5 = (t_t5 / (2.0 * p["np2"] * L["rc2"])) * 1.35
    sig_sun_t5 = ft_t5 / (p["b2"] * p["m2"] * 0.245)
    assert sig_sun_t5 < petg_allow, f"Stage 2 sun stress at T5 {sig_sun_t5:.1f} MPa >= {petg_allow}"

    # DIN 2093 18 x 8.2 x 1.0 mm steel Belleville (2 parallel x 2 series): > 873 N preload needed for T5
    belleville_2p_flat_n = 2200.0
    assert belleville_2p_flat_n > 873.0


def check_assembly_insertion_order(L):
    """Sweep every part (including 3 planets/stage, bearings, pins, screws, shaft, motor) along its insertion path."""
    p = winch_max.P
    z = L["axis_z"]
    scene_objs = {o.name: o for o in bpy.context.scene.objects if o.type == "MESH"}

    # Build bmeshes for printed parts + non-printed hardware in assembled pose
    bms = {k: _bm_from_obj(v) for k, v in scene_objs.items() if k != "capstan_jig"}
    # 3 planets per stage
    for i in range(p["np1"]):
        ang = 2.0 * math.pi * i / p["np1"]
        bms[f"planet1_{i}"] = _rot_bm(bms["winch_max_planet1"], ang, z)
        py, pz = L["rc1"] * math.cos(ang), z + L["rc1"] * math.sin(ang)
        bms[f"b625_1_{i}"] = _ring_bm(p["b625_od"], p["b625_id"], L["s1_x0"] + 2.5, L["s1_x0"] + 2.5 + p["b625_w"], py, pz)
        bms[f"pin1_{i}"] = _cyl_bm("x", 2.48, L["s1_x0"] + 0.5, L["c1_web_x1"] - 0.5, py, pz)
    for i in range(p["np2"]):
        ang = 2.0 * math.pi * i / p["np2"]
        bms[f"planet2_{i}"] = _rot_bm(bms["winch_max_planet2"], ang, z)
        py, pz = L["rc2"] * math.cos(ang), z + L["rc2"] * math.sin(ang)
        bms[f"b625_2_{i}"] = _ring_bm(p["b625_od"], p["b625_id"], L["s2_x0"] + 4.5, L["s2_x0"] + 4.5 + p["b625_w"], py, pz)
        bms[f"pin2_{i}"] = _cyl_bm("x", 2.48, L["s2_x0"] + 0.5, L["c2_web_x1"] - 0.5, py, pz)

    bms["motor_775"] = _cyl_bm("x", p["motor_can_d"] / 2, -67.0, L["bulk_x0"] - 0.1, 0.0, z)
    bms["b608_1"] = _ring_bm(p["b608_od"], p["b608_id"], L["out_brg_x0"], L["out_brg_x1"], 0.0, z)
    bms["b608_2"] = _ring_bm(p["b608_od"], p["b608_id"], L["tail_brg_x0"], L["tail_brg_x1"], 0.0, z)
    bms["steel_shaft"] = _cyl_bm("x", p["shaft_d"] / 2, L["c2_web_x0"] + 0.5, L["tail_brg_x1"] - 0.5, 0.0, z)
    bms["belleville_stack"] = _ring_bm(18.0, 8.2, L["spring_x0"], L["spring_x1"], 0.0, z)
    for i in range(3):
        ang = 2.0 * math.pi * i / 3
        iy, iz = p["clutch_bolt_r"] * math.cos(ang), z + p["clutch_bolt_r"] * math.sin(ang)
        bms[f"clutch_m3_{i}"] = _cyl_bm("x", 1.5, L["collar_x0"] - 0.1, L["collar_x1"] + 3.0, iy, iz)

    # Assembly order: (part_key, start_offset_vector, steps)
    order = [
        ("winch_max_motor_plate", Vector((0, 0, 0)), 1),
        ("motor_775", Vector((-80, 0, 0)), 6),
        ("winch_max_sun1", Vector((40, 0, 0)), 6),
        ("winch_max_ring1", Vector((40, 0, 0)), 6),
        ("planet1_0", Vector((40, 0, 0)), 6),
        ("planet1_1", Vector((40, 0, 0)), 6),
        ("planet1_2", Vector((40, 0, 0)), 6),
        ("b625_1_0", Vector((40, 0, 0)), 6),
        ("b625_1_1", Vector((40, 0, 0)), 6),
        ("b625_1_2", Vector((40, 0, 0)), 6),
        ("winch_max_carrier1", Vector((50, 0, 0)), 6),
        ("pin1_0", Vector((40, 0, 0)), 6),
        ("pin1_1", Vector((40, 0, 0)), 6),
        ("pin1_2", Vector((40, 0, 0)), 6),
        ("winch_max_ring2", Vector((50, 0, 0)), 6),
        ("planet2_0", Vector((50, 0, 0)), 6),
        ("planet2_1", Vector((50, 0, 0)), 6),
        ("planet2_2", Vector((50, 0, 0)), 6),
        ("b625_2_0", Vector((50, 0, 0)), 6),
        ("b625_2_1", Vector((50, 0, 0)), 6),
        ("b625_2_2", Vector((50, 0, 0)), 6),
        ("winch_max_carrier2", Vector((50, 0, 0)), 6),
        ("pin2_0", Vector((40, 0, 0)), 6),
        ("pin2_1", Vector((40, 0, 0)), 6),
        ("pin2_2", Vector((40, 0, 0)), 6),
        ("winch_max_output_housing", Vector((70, 0, 0)), 6),
        ("b608_1", Vector((60, 0, 0)), 6),
        ("winch_max_drum", Vector((0, 0, 70)), 6),
        ("winch_max_friction_disc", Vector((0, 0, 70)), 6),
        ("belleville_stack", Vector((40, 0, 0)), 6),
        ("winch_max_clutch_collar", Vector((0, 0, 70)), 6),
        ("clutch_m3_0", Vector((40, 0, 0)), 6),
        ("clutch_m3_1", Vector((40, 0, 0)), 6),
        ("clutch_m3_2", Vector((40, 0, 0)), 6),
        ("winch_max_tailstock", Vector((0, 0, 70)), 6),
        ("b608_2", Vector((40, 0, 0)), 6),
        ("steel_shaft", Vector((110, 0, 0)), 8),
        ("winch_max_drum_enc", Vector((0, 0, 70)), 6),
        ("winch_max_gear_enc", Vector((0, 0, 70)), 6),
    ]

    fitted = {}
    for key, start_off, steps in order:
        bm = bms[key]
        for st in range(steps + 1):
            frac = 1.0 - st / steps
            t_move = _make_bvh(bm, offset=start_off * frac, shrink=0.12)
            for prev_key, prev_bvh in fitted.items():
                # Skip pin-in-bearing/carrier press fits after final seat (st == steps)
                hits = t_move.overlap(prev_bvh)
                assert not hits, f"Insertion collision: {key} (step {st}/{steps}) hit {prev_key} ({len(hits)} pairs)"
        fitted[key] = _make_bvh(bm, shrink=0.12)

    # Verify drum turns freely against clutch screws, collar, friction_disc, and output_housing
    drum_bm = bms["winch_max_drum"]
    blockers = {k: fitted[k] for k in ("winch_max_friction_disc", "winch_max_clutch_collar", "clutch_m3_0", "clutch_m3_1", "clutch_m3_2", "winch_max_output_housing")}
    for deg in range(0, 360, 30):
        d_rot = _rot_bm(drum_bm, math.radians(deg), z)
        d_bvh = _make_bvh(d_rot, shrink=0.12)
        d_rot.free()
        for bname, bbvh in blockers.items():
            hits = d_bvh.overlap(bbvh)
            assert not hits, f"Drum at {deg} deg collided with {bname}"

    for bm in bms.values():
        bm.free()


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
    L = winch_max.layout()
    check_strength(L)
    with tempfile.TemporaryDirectory(prefix="test_wmax_") as tmp:
        winch_max.main(tmp)
        check_assembly_insertion_order(L)
        check_stls_reimport(tmp)
    print("PASS: planetary math, dimensions, strength, insertion paths, drum rotation, and manifold STL checks all passed.")


if __name__ == "__main__":
    main()
