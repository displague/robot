"""Verify winch_max.py: planetary math, torque path, axial loop, insertion paths (<=1 mm steps), drum rotation, and STLs.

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


def _box_bm(x0, x1, y0, y1, z0, z1):
    o = winch_max.box("_tmp", x0, x1, y0, y1, z0, z1)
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


def check_torque_path_and_axial_loop(L):
    """Verify every joint in the torque path and axial-force loop against allowable stress."""
    p = winch_max.P
    steel_shear = 150.0  # MPa
    steel_allow = 250.0  # MPa
    petg_allow = 15.0    # MPa (50 MPa / 3.3 SF)

    t_t5 = 4450.0  # N mm (4.45 N m at T5)
    f_t5 = 297.0   # N line force at T5

    # 1. 775 5 mm shaft D-flat -> sun1
    t_motor = t_t5 / (40.0 * 0.5)
    chord = 2.0 * math.sqrt(2.5**2 - 2.0**2)
    sig_d = (t_motor / 2.25) / (chord * p["b1"])
    assert sig_d < petg_allow, f"sun1 D-flat stress {sig_d:.1f} MPa >= {petg_allow}"

    # 2. Stage 2 sun tooth & 5 mm steel pins
    ft_t5 = (t_t5 / (2.0 * p["np2"] * L["rc2"])) * 1.35
    sig_sun = ft_t5 / (p["b2"] * p["m2"] * 0.245)
    assert sig_sun < petg_allow, f"Stage 2 sun stress {sig_sun:.1f} MPa >= {petg_allow}"
    f_pin2 = (t_t5 / (p["np2"] * L["rc2"])) * 1.35
    sig_pin2 = (f_pin2 * (p["b2"] / 2.0)) * 2.5 / (math.pi * 5.0**4 / 64.0)
    assert sig_pin2 < steel_allow, f"Stage 2 steel pin stress {sig_pin2:.1f} MPa >= {steel_allow}"

    # 3. 3 mm steel cross-pins (carrier2 -> shaft -> friction_disc)
    a_pin3 = math.pi * 3.0**2 / 4.0
    tau_xpin = (t_t5 / (2.0 * 4.0)) / a_pin3
    sig_petg_xpin = (t_t5 / (2.0 * 9.0)) / (3.0 * 10.0)
    assert tau_xpin < steel_shear, f"3 mm cross-pin shear {tau_xpin:.1f} MPa >= {steel_shear}"
    assert sig_petg_xpin < petg_allow, f"PETG cross-pin bearing {sig_petg_xpin:.1f} MPa >= {petg_allow}"

    # 4. 8 mm steel output shaft between 608-2RS bearings
    span = (L["tail_brg_x0"] + L["tail_brg_x1"]) / 2 - (L["out_brg_x0"] + L["out_brg_x1"]) / 2
    I_s = math.pi * 8.0**4 / 64.0
    sig_s = (f_t5 * span / 4.0) * 4.0 / I_s
    tau_s = t_t5 * 4.0 / (2.0 * I_s)
    vm_s = math.sqrt(sig_s**2 + 3.0 * tau_s**2)
    assert vm_s < steel_allow, f"8 mm steel shaft von Mises {vm_s:.1f} MPa >= {steel_allow}"

    # 5. Belleville 2p x 4s (Schnorr DIN 2093 18x8.2x0.7): free stack fits bay, slip over both faces protects sun2
    free_len = winch_max.spring_free_length_mm()
    bay_len = L["pplate_x0"] - L["friction_x1"]
    assert free_len < bay_len, f"Free spring stack {free_len:.2f} mm >= bay {bay_len:.2f} mm"
    rows = winch_max.belleville_turns_table()
    # Expected values in docs/53 (both faces: rf_eff = 29.44 mm, mu = 0.28)
    expected_turns = [0.25, 0.48, 0.75, 1.04, 1.18]
    for (line_n, slip_nm, fn, turns), exp_t in zip(rows, expected_turns):
        assert math.isclose(turns, exp_t, abs_tol=0.02), f"Turns mismatch for {line_n} N: {turns:.2f} vs {exp_t}"
    # Slip torque at T5 preload across both rubbing faces stays >= T5 (4.455 N m) and below sun2 15 MPa tooth limit (~5.49 N m)
    fn_t5 = rows[-1][2]
    rf_eff = (2.0 / 3.0) * (21.0**3 - 15.0**3) / (21.0**2 - 15.0**2) + (2.0 / 3.0) * (14.0**3 - 8.0**3) / (14.0**2 - 8.0**2)
    t_slip = 0.28 * fn_t5 * rf_eff
    ft_slip = (t_slip / (2.0 * p["np2"] * L["rc2"])) * 1.35
    sig_sun_slip = ft_slip / (p["b2"] * p["m2"] * 0.245)
    assert t_slip >= t_t5 - 1.0 and sig_sun_slip < petg_allow, f"Slip {t_slip/1000:.2f} Nm, sun {sig_sun_slip:.1f} MPa"
    # Axial loop stresses at T5 preload (540.5 N)
    assert (fn_t5 / (2.0 * a_pin3)) < steel_shear
    assert (fn_t5 / (3.0 * 20.0)) < petg_allow
    assert (fn_t5 / (math.pi * (21.0**2 - 15.0**2))) < petg_allow
    assert (fn_t5 / (math.pi * (14.0**2 - 8.0**2))) < petg_allow


def check_assembly_insertion_order(L):
    """Sweep every part (<= 1 mm steps) in assembly order, including pins, keys, screws, magnets, and AS5600 PCBs."""
    p = winch_max.P
    z = L["axis_z"]
    scene_objs = {o.name: o for o in bpy.context.scene.objects if o.type == "MESH"}
    bms = {k: _bm_from_obj(v) for k, v in scene_objs.items() if k != "capstan_jig"}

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
    shaft_obj = winch_max.cyl("_shaft", "x", p["shaft_d"] / 2, L["c2_web_x0"] + 0.5, L["tail_brg_x1"] - 0.5, 0.0, z)
    for xpin_x in (
        (L["c2_web_x0"] + L["c2_web_x1"]) / 2,
        (L["thrust_x0"] + L["thrust_x1"]) / 2,
        (L["friction_x0"] + L["friction_x1"]) / 2,
        (L["collar_x0"] + L["collar_x1"]) / 2,
    ):
        shaft_obj = winch_max.cut(shaft_obj, winch_max.cyl("_shole", "y", p["cross_pin_d"] / 2, -5.0, 5.0, xpin_x, z, segments=24))
    bms["steel_shaft"] = _bm_from_obj(shaft_obj)
    bpy.data.objects.remove(shaft_obj, do_unlink=True)
    bms["belleville_stack"] = _ring_bm(p["spring_od"], 8.2, L["spring_x0"], L["spring_x0"] + winch_max.spring_free_length_mm(), 0.0, z)
    bms["xpin_carrier2"] = _cyl_bm("y", 1.5, -14.0, 14.0, (L["c2_web_x0"] + L["c2_web_x1"]) / 2, z)
    bms["xpin_thrust"] = _cyl_bm("y", 1.5, -14.0, 14.0, (L["thrust_x0"] + L["thrust_x1"]) / 2, z)
    bms["xpin_friction"] = _cyl_bm("y", 1.5, -14.0, 14.0, (L["friction_x0"] + L["friction_x1"]) / 2, z)
    bms["xpin_clutch"] = _cyl_bm("y", 1.5, -14.0, 14.0, (L["collar_x0"] + L["collar_x1"]) / 2, z)
    for i in range(3):
        ang = math.radians(30.0 + 120.0 * i)
        iy, iz = p["clutch_bolt_r"] * math.cos(ang), z + p["clutch_bolt_r"] * math.sin(ang)
        bms[f"clutch_m3_{i}"] = _cyl_bm("x", 1.5, L["collar_x0"] - 0.1, L["collar_x1"] + 3.0, iy, iz)

    # Encoder pins (from west pod), magnets (in east face), and AS5600 PCBs (east pod)
    for tag, side, idl_x0 in (("drum", -1, L["drum_x0"] - p["enc_b"]), ("gear", 1, L["friction_x1"] + 0.2)):
        ey = side * L["enc_cd"]
        bms[f"enc_pin_{tag}"] = _cyl_bm("x", 2.48, idl_x0 - 5.4, idl_x0 + p["b625_w"] - 0.4, ey, z)
        bms[f"mag_{tag}"] = _cyl_bm("x", p["mag_d"] / 2, idl_x0 + p["enc_b"] + 3.5 - p["mag_h"], idl_x0 + p["enc_b"] + 3.5, ey, z)
        bms[f"as5600_{tag}"] = _box_bm(idl_x0 + p["enc_b"] + 3.4, idl_x0 + p["enc_b"] + 5.0, ey - 11.0, ey + 11.0, z - 11.0, z + 11.0)

    order = [
        ("winch_max_motor_plate", Vector((0, 0, 0))),
        ("motor_775", Vector((-80, 0, 0))),
        ("winch_max_sun1", Vector((40, 0, 0))),
        ("winch_max_ring1", Vector((40, 0, 0))),
        ("planet1_0", Vector((40, 0, 0))),
        ("planet1_1", Vector((40, 0, 0))),
        ("planet1_2", Vector((40, 0, 0))),
        ("b625_1_0", Vector((40, 0, 0))),
        ("b625_1_1", Vector((40, 0, 0))),
        ("b625_1_2", Vector((40, 0, 0))),
        ("winch_max_carrier1", Vector((50, 0, 0))),
        ("pin1_0", Vector((40, 0, 0))),
        ("pin1_1", Vector((40, 0, 0))),
        ("pin1_2", Vector((40, 0, 0))),
        ("winch_max_ring2", Vector((50, 0, 0))),
        ("planet2_0", Vector((50, 0, 0))),
        ("planet2_1", Vector((50, 0, 0))),
        ("planet2_2", Vector((50, 0, 0))),
        ("b625_2_0", Vector((50, 0, 0))),
        ("b625_2_1", Vector((50, 0, 0))),
        ("b625_2_2", Vector((50, 0, 0))),
        ("winch_max_carrier2", Vector((50, 0, 0))),
        ("pin2_0", Vector((40, 0, 0))),
        ("pin2_1", Vector((40, 0, 0))),
        ("pin2_2", Vector((40, 0, 0))),
        ("winch_max_output_housing", Vector((70, 0, 0))),
        ("b608_1", Vector((60, 0, 0))),
        ("winch_max_thrust_collar", Vector((0, 0, 70))),
        ("enc_pin_drum", Vector((35, 0, 0))),
        ("winch_max_drum_enc", Vector((35, 0, 0))),
        ("mag_drum", Vector((35, 0, 0))),
        ("winch_max_drum", Vector((45, 0, 0))),
        ("as5600_drum", Vector((0, 0, 70))),
        ("winch_max_as5600_bracket", Vector((0, 0, 70))),
        ("winch_max_friction_disc", Vector((0, 0, 70))),
        ("enc_pin_gear", Vector((35, 0, 0))),
        ("winch_max_gear_enc", Vector((35, 0, 0))),
        ("mag_gear", Vector((35, 0, 0))),
        ("as5600_gear", Vector((0, 0, 70))),
        ("belleville_stack", Vector((40, 0, 0))),
        ("winch_max_pressure_plate", Vector((0, 0, 70))),
        ("winch_max_clutch_collar", Vector((0, 0, 70))),
        ("clutch_m3_0", Vector((40, 0, 0))),
        ("clutch_m3_1", Vector((40, 0, 0))),
        ("clutch_m3_2", Vector((40, 0, 0))),
        ("winch_max_tailstock", Vector((0, 0, 70))),
        ("b608_2", Vector((40, 0, 0))),
        ("steel_shaft", Vector((125, 0, 0))),
        ("xpin_carrier2", Vector((0, -60, 0))),
        ("xpin_thrust", Vector((0, 40, 0))),
        ("xpin_friction", Vector((0, -40, 0))),
        ("xpin_clutch", Vector((0, -40, 0))),
    ]

    fitted = {}
    for key, start_off in order:
        bm = bms[key]
        steps = max(1, int(math.ceil(start_off.length)))  # <= 1.0 mm per step
        for st in range(steps + 1):
            frac = 1.0 - st / steps
            t_move = _make_bvh(bm, offset=start_off * frac, shrink=0.12)
            for prev_key, prev_bvh in fitted.items():
                hits = t_move.overlap(prev_bvh)
                assert not hits, f"Insertion collision: {key} (step {st}/{steps}) hit {prev_key} ({len(hits)} pairs)"
        fitted[key] = _make_bvh(bm, shrink=0.12)

    drum_bm = bms["winch_max_drum"]
    blockers = {k: fitted[k] for k in ("winch_max_friction_disc", "winch_max_pressure_plate", "winch_max_clutch_collar", "clutch_m3_0", "clutch_m3_1", "clutch_m3_2", "winch_max_output_housing")}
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
    L = winch_max.layout()
    check_torque_path_and_axial_loop(L)
    with tempfile.TemporaryDirectory(prefix="test_wmax_") as tmp:
        winch_max.main(tmp)
        check_assembly_insertion_order(L)
        check_stls_reimport(tmp)
    print("PASS: planetary math, torque path, axial loop, <=1 mm insertion paths, drum rotation, and manifold STLs passed.")


if __name__ == "__main__":
    main()
