"""
winch_max.py - parametric generator for the bench W-max drive (775 + 1:40 two-stage
planetary, 15 mm drum, steel-spring drag clutch) and the T11 capstan friction jig.

Coordinate frame: X along the motor/drum axis (775 motor at low X, drum at high X),
Z up (axis at z = axis_z). All parts are exported in their assembled pose (except
capstan_jig, which sits beside the drive) so interference and insertion paths can be
checked directly. Units: 1 Blender unit = 1 mm, STL exported unscaled.

Run headless (Blender 3.2+ / 4.2+ / 5.x):
    blender -b -P cad/blender/winch_max.py -- --out cad/out

Non-printed hardware required (in addition to the bench order):
- 1x 8 mm x 95 mm steel output shaft (supported by 2x 608-2RS bearings)
- 3x 5 mm x 16 mm steel dowel pins (Stage 1 planets on 625ZZ)
- 3x 5 mm x 20 mm steel dowel pins (Stage 2 planets on 625ZZ)
- 2x 5 mm x 14 mm steel dowel pins (1:1 gear-output & drum AS5600 encoder idlers on 625ZZ)
- 4x DIN 2093 18 x 8.2 x 1.0 mm steel Belleville disc springs (2-parallel x 2-series)
- 2x M4 x 10 mm socket screws (775 motor mount), M3 x 12-16 mm screws + M3 heat-set inserts

Engineering limits:
- Stage 1: S1=12, P1=18, R1=48 (m=1.25 mm, Np=3, ratio 1+48/12 = 5.000, (12+48)/3 = 20)
- Stage 2: S2=12, P2=36, R2=84 (m=1.00 mm, Np=3, ratio 1+84/12 = 8.000, (12+84)/3 = 32)
- Total ratio: 5 * 8 = 40.000 exact.
- At T5 clutch slip (4.45 N m) and overload (5.34 N m), Stage 2 sun Lewis bending stress
  is 12.2-14.6 MPa (within PETG's 15 MPa allowable = 50 MPa / 3.3). At full 775 stall
  (14.4-24.8 N m), Stage 2 sun stress reaches 39-68 MPa and WILL strip PETG teeth.
- At 100 W input (50 W gear loss at eta=0.5), sustained runs will soften PETG above 60 C.
"""

import math
import os
import sys

import bmesh
import bpy

# ----------------------------------------------------------------------------- parameters (mm)
P = {
    # 775 motor (Mabuchi RS-775WC / standard 775 face)
    "motor_can_d": 44.5,
    "motor_clear": 0.5,
    "motor_pilot_d": 17.5,
    "motor_pilot_clear": 0.3,
    "motor_mount_spacing": 29.0,  # 2 x M4 on 29 mm bolt circle
    "motor_mount_d": 4.4,         # M4 clearance
    "motor_shaft_d": 5.0,
    "motor_shaft_clear": 0.15,
    "motor_bulk_t": 6.0,
    # Stage 1 planetary (5.000:1)
    "m1": 1.25,
    "s1": 12,
    "p1": 18,
    "r1": 48,
    "np1": 3,
    "b1": 10.0,
    # Stage 2 planetary (8.000:1)
    "m2": 1.0,
    "s2": 12,
    "p2": 36,
    "r2": 84,
    "np2": 3,
    "b2": 14.0,
    # 1:1 AS5600 encoder idler gears (gear output & drum)
    "enc_z": 28,
    "enc_m": 1.0,
    "enc_b": 5.0,
    "pressure_angle_deg": 20.0,
    "backlash_mm": 0.18,
    # Bearings & hardware
    "b608_od": 22.0,
    "b608_id": 8.0,
    "b608_w": 7.0,
    "b625_od": 16.0,
    "b625_id": 5.0,
    "b625_w": 5.0,
    "bearing_od_clear": 0.15,
    "pin_press_d": 4.95,          # 5 mm steel dowel pin press fit in PETG
    "shaft_d": 8.0,               # 8 mm steel output shaft
    "shaft_key_clear": 0.15,
    "shaft_drum_clear": 0.25,     # drum slips freely on 8 mm steel shaft
    "insert_m3_d": 4.0,
    "insert_m3_depth": 5.5,
    "m3_clear_d": 3.4,
    "pin_lock_d": 3.2,
    # 6 x 2.5 mm diametric magnets + AS5600
    "mag_d": 6.0,
    "mag_h": 2.5,
    "mag_d_clear": 0.20,
    "mag_h_clear": 0.15,
    "as5600_hole_span": 17.0,
    # 15 mm drum (CLASSES["W-max"]["r_drum"] = 0.015 m)
    "drum_r": 15.0,
    "drum_flange_r": 21.0,
    "drum_w": 16.0,
    "drum_flange_t": 2.5,
    "anchor_hole_d": 1.6,
    "anchor_cbore_d": 4.0,
    "anchor_cbore_depth": 1.5,
    # Steel Belleville clutch (east of drum, all rotating with 8 mm steel shaft)
    "clutch_od": 40.0,
    "clutch_bolt_r": 12.0,        # 3 x M3 preload screws in 8 mm collar
    "spring_stack_len": 8.4,      # 8x Schnorr DIN 2093 18x8.2x0.7 mm (2p x 4s, free 7.80 mm + 0.60 mm clr)
    "spring_od": 18.0,
    "spring_id": 8.2,
    "spring_t": 0.70,
    "spring_l0": 1.25,            # Schnorr DIN 2093 Group 2 (h0 = 0.55 mm)
    "spring_h0": 0.55,
    "pressure_plate_t": 3.0,
    "thrust_collar_t": 5.0,
    "cross_pin_d": 3.1,           # 3 mm steel cross-pin bore
    # Housing & line exit
    "wall": 4.5,
    "base_t": 6.0,
    "bolt_d": 5.5,
    "guide_ring_od": 6.5,
    "guide_ring_depth": 3.0,
    "line_bore_d": 2.5,
    "segments": 73,
    "gear_pts": 7,
}


# ----------------------------------------------------------------------------- helpers
def _activate(obj):
    bpy.ops.object.select_all(action="DESELECT")
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj


def box(name, x0, x1, y0, y1, z0, z1):
    bpy.ops.mesh.primitive_cube_add(
        size=1.0, location=((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2)
    )
    o = bpy.context.active_object
    o.name = name
    o.scale = (x1 - x0, y1 - y0, z1 - z0)
    _activate(o)
    bpy.ops.object.transform_apply(scale=True)
    return o


def cyl(name, axis, r, a0, a1, c1, c2, segments=None):
    length = a1 - a0
    mid = (a0 + a1) / 2
    if axis == "x":
        loc, rot = (mid, c1, c2), (0, math.pi / 2, 0)
    elif axis == "y":
        loc, rot = (c1, mid, c2), (math.pi / 2, 0, 0)
    else:
        loc, rot = (c1, c2, mid), (0, 0, 0)
    bpy.ops.mesh.primitive_cylinder_add(
        vertices=segments or P["segments"],
        radius=r,
        depth=length,
        location=loc,
        rotation=rot,
    )
    o = bpy.context.active_object
    o.name = name
    _activate(o)
    bpy.ops.object.transform_apply(rotation=True)
    return o


def boolean(target, tool, op):
    _activate(target)
    m = target.modifiers.new(name=op, type="BOOLEAN")
    m.operation = op
    m.solver = "EXACT"
    m.object = tool
    with bpy.context.temp_override(object=target, active_object=target, selected_objects=[target]):
        bpy.ops.object.modifier_apply(modifier=m.name)
    bpy.data.objects.remove(tool, do_unlink=True)
    return target


def cut(target, tool):
    return boolean(target, tool, "DIFFERENCE")


def join(target, tool):
    return boolean(target, tool, "UNION")


def volume_mm3(obj):
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    bm.transform(obj.matrix_world)
    v = bm.calc_volume(signed=False)
    bm.free()
    return v


def non_manifold_count(obj):
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    bad = sum(1 for e in bm.edges if not e.is_manifold)
    bm.free()
    return bad


def export_stl(obj, path):
    _activate(obj)
    try:
        bpy.ops.wm.stl_export(filepath=path, export_selected_objects=True, apply_modifiers=True)
    except AttributeError:
        bpy.ops.export_mesh.stl(filepath=path, use_selection=True)


# ----------------------------------------------------------------------------- involute gear builder
def _involute_ring_pts(z, m, backlash=0.0, internal=False):
    alpha = math.radians(P["pressure_angle_deg"])
    rp = 0.5 * m * z
    rb = rp * math.cos(alpha)
    if internal:
        ra = rp - 1.0 * m
        rf = rp + 1.25 * m
    else:
        ra = rp + 1.0 * m
        rf = max(rp - 1.25 * m, 0.5 * m)

    half_tooth = (math.pi / (2.0 * z)) - (backlash / (2.0 * rp))
    if internal:
        half_tooth = (math.pi / (2.0 * z)) + (backlash / (2.0 * rp))
    inv_alpha = math.tan(alpha) - alpha
    theta_p = half_tooth + inv_alpha

    pts = []
    n_pts = P["gear_pts"]
    r_start = max(rb, rf if not internal else ra)
    r_end = ra if not internal else rf

    for i in range(z):
        base_ang = 2.0 * math.pi * i / z
        if not internal and rf < rb:
            pts.append((rf * math.cos(base_ang - theta_p), rf * math.sin(base_ang - theta_p)))
        pts.append((r_start * math.cos(base_ang - theta_p), r_start * math.sin(base_ang - theta_p)))
        for k in range(n_pts):
            r = r_start + (r_end - r_start) * (k + 1) / n_pts
            phi = math.acos(min(1.0, rb / r))
            inv = math.tan(phi) - phi
            ang = base_ang - (theta_p - inv)
            pts.append((r * math.cos(ang), r * math.sin(ang)))
        for k in range(n_pts - 1, -1, -1):
            r = r_start + (r_end - r_start) * (k + 1) / n_pts
            phi = math.acos(min(1.0, rb / r))
            inv = math.tan(phi) - phi
            ang = base_ang + (theta_p - inv)
            pts.append((r * math.cos(ang), r * math.sin(ang)))
        pts.append((r_start * math.cos(base_ang + theta_p), r_start * math.sin(base_ang + theta_p)))
        if not internal and rf < rb:
            pts.append((rf * math.cos(base_ang + theta_p), rf * math.sin(base_ang + theta_p)))
    return pts


def make_spur_gear(name, z, m, x0, x1, cy=0.0, cz=0.0, backlash=0.0, phase=0.0):
    pts = _involute_ring_pts(z, m, backlash=backlash, internal=False)
    mesh = bpy.data.meshes.new(name)
    bm = bmesh.new()
    c, s = math.cos(phase), math.sin(phase)
    v0 = [bm.verts.new((x0, cy + y * c - z0 * s, cz + y * s + z0 * c)) for y, z0 in pts]
    v1 = [bm.verts.new((x1, cy + y * c - z0 * s, cz + y * s + z0 * c)) for y, z0 in pts]
    bm.faces.new(list(reversed(v0)))
    bm.faces.new(v1)
    n = len(pts)
    for i in range(n):
        j = (i + 1) % n
        bm.faces.new([v0[i], v0[j], v1[j], v1[i]])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(mesh)
    bm.free()
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.scene.collection.objects.link(obj)
    return obj


def make_ring_gear(name, z, m, x0, x1, outer_r, cz, backlash=0.0, phase=0.0):
    pts_in = _involute_ring_pts(z, m, backlash=backlash, internal=True)
    n = len(pts_in)
    mesh = bpy.data.meshes.new(name)
    bm = bmesh.new()
    c, s = math.cos(phase), math.sin(phase)
    pts_in = [(y * c - z0 * s, y * s + z0 * c) for y, z0 in pts_in]
    v0_in = [bm.verts.new((x0, y, cz + z0)) for y, z0 in pts_in]
    v1_in = [bm.verts.new((x1, y, cz + z0)) for y, z0 in pts_in]
    v0_out, v1_out = [], []
    for y, z0 in pts_in:
        ang = math.atan2(z0, y)
        oy, oz = outer_r * math.cos(ang), outer_r * math.sin(ang)
        v0_out.append(bm.verts.new((x0, oy, cz + oz)))
        v1_out.append(bm.verts.new((x1, oy, cz + oz)))
    for i in range(n):
        j = (i + 1) % n
        bm.faces.new([v0_in[i], v0_out[i], v0_out[j], v0_in[j]])
        bm.faces.new([v1_in[j], v1_out[j], v1_out[i], v1_in[i]])
        bm.faces.new([v0_in[j], v1_in[j], v1_in[i], v0_in[i]])
        bm.faces.new([v0_out[i], v1_out[i], v1_out[j], v0_out[j]])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(mesh)
    bm.free()
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.scene.collection.objects.link(obj)
    return obj


# ----------------------------------------------------------------------------- layout
def layout():
    L = {}
    L["rc1"] = 0.5 * P["m1"] * (P["s1"] + P["p1"])  # 18.75 mm
    L["rc2"] = 0.5 * P["m2"] * (P["s2"] + P["p2"])  # 24.00 mm
    L["r1_pitch_r"] = 0.5 * P["m1"] * P["r1"]       # 30.00 mm
    L["r2_pitch_r"] = 0.5 * P["m2"] * P["r2"]       # 42.00 mm
    L["outer_r"] = L["r2_pitch_r"] + 1.25 * P["m2"] + P["wall"]  # 47.75 mm
    L["axis_z"] = P["base_t"] + L["outer_r"] + 2.0
    L["W"] = 2.0 * L["outer_r"]
    L["bolt_r"] = L["outer_r"] + 6.0                # 4 x M3 flange bolt circle
    L["enc_cd"] = P["enc_m"] * P["enc_z"]           # 20.0 mm center distance for 1:1 encoder gears

    # X stations along drive axis (split housing joints at X_split1, X_split2, X_split3)
    L["bulk_x0"] = 0.0
    L["bulk_x1"] = P["motor_bulk_t"]                # 6.0
    L["s1_x0"] = L["bulk_x1"] + 2.5                 # 8.5 (clears 1.8 mm spigot lip)
    L["s1_x1"] = L["s1_x0"] + P["b1"]               # 17.0
    L["c1_web_x0"] = L["s1_x1"] + 0.8               # 17.8
    L["c1_web_x1"] = L["c1_web_x0"] + 4.5           # 22.3
    L["s2_x0"] = L["c1_web_x1"] + 1.0               # 23.3
    L["s2_x1"] = L["s2_x0"] + P["b2"]               # 37.3
    L["c2_web_x0"] = L["s2_x1"] + 0.8               # 38.1
    L["c2_web_x1"] = L["c2_web_x0"] + 6.5           # 44.6
    L["out_brg_x0"] = L["c2_web_x1"] + 1.0          # 45.6
    L["out_brg_x1"] = L["out_brg_x0"] + P["b608_w"] # 52.6
    # Thrust collar + Drum + friction disc + Belleville stack + pressure plate + 8 mm collar + tailstock 608
    L["thrust_x0"] = L["out_brg_x1"] + 0.8          # 53.4
    L["thrust_x1"] = L["thrust_x0"] + P["thrust_collar_t"]  # 58.4
    L["drum_x0"] = L["thrust_x1"] + P["enc_b"] + 0.5  # 63.9 (room west of flange for 1:1 drum encoder gear)
    L["drum_x1"] = L["drum_x0"] + P["drum_w"] + 2 * P["drum_flange_t"]  # 84.9
    L["friction_x0"] = L["drum_x1"] + 0.3           # 85.2
    L["friction_x1"] = L["friction_x0"] + 6.0       # 91.2 (holds 1:1 gear-output encoder gear)
    L["spring_x0"] = L["friction_x1"] + 0.2         # 91.4
    L["spring_x1"] = L["spring_x0"] + P["spring_stack_len"]  # 98.2
    L["pplate_x0"] = L["spring_x1"] + 0.2           # 98.4
    L["pplate_x1"] = L["pplate_x0"] + P["pressure_plate_t"]  # 101.4
    L["collar_x0"] = L["pplate_x1"] + 0.2           # 101.6
    L["collar_x1"] = L["collar_x0"] + 8.0           # 109.6 (8 mm thick -> 5.5 mm M3 inserts)
    L["tail_brg_x0"] = L["collar_x1"] + 4.5         # 114.1 (clears 3 mm M3 screw heads)
    L["tail_brg_x1"] = L["tail_brg_x0"] + P["b608_w"]  # 121.1
    L["L"] = L["tail_brg_x1"]
    return L


def spring_free_length_mm():
    """Free length of 2p x 4s Schnorr DIN 2093 18x8.2x0.7 mm stack (4 x (2*t + h0))."""
    return 4.0 * (2.0 * P["spring_t"] + P["spring_h0"])


def belleville_turns_table():
    """Return [(line_n, slip_nm, preload_n, turns_m3)] using DIN 2092 and both friction faces."""
    E, nu = 206000.0, 0.30
    De, Di, t, h0 = P["spring_od"], P["spring_id"], P["spring_t"], P["spring_h0"]
    delta = De / Di
    k1 = (1.0 / math.pi) * ((delta - 1.0) / delta) ** 2 / ((delta + 1.0) / (delta - 1.0) - 2.0 / math.log(delta))

    def force_single(s):
        return (4.0 * E / (1.0 - nu**2)) * (t**4 / (k1 * De**2)) * (s / t) * (
            (h0 / t - s / t) * (h0 / t - s / (2.0 * t)) + 1.0
        )

    pitch = 0.50  # mm/turn (M3)
    mu = 0.28
    rf1 = (2.0 / 3.0) * (21.0**3 - 15.0**3) / (21.0**2 - 15.0**2)  # friction_disc: 18.17 mm
    rf2 = (2.0 / 3.0) * (14.0**3 - 8.0**3) / (14.0**2 - 8.0**2)    # thrust_collar: 11.27 mm
    rf_eff = rf1 + rf2  # both rubbing faces carry the same axial preload
    rows = []
    for line_n in (70.0, 133.0, 200.0, 267.0, 297.0):
        slip_nm = line_n * (P["drum_r"] / 1000.0)
        preload_n = (slip_nm * 1000.0) / (mu * rf_eff)
        lo, hi = 0.0, h0
        for _ in range(50):
            mid = 0.5 * (lo + hi)
            if 2.0 * force_single(mid) < preload_n:
                lo = mid
            else:
                hi = mid
        s_stack = 4.0 * 0.5 * (lo + hi)
        turns = s_stack / pitch
        rows.append((line_n, slip_nm, preload_n, turns))
    return rows


def _flange_ears(obj, x0, x1, r_outer, r_bolt, z, hole_d, depth=None):
    """Add 4 corner bolt lugs around a cylindrical section for splitting."""
    for ang_deg in (45, 135, 225, 315):
        rad = math.radians(ang_deg)
        ey, ez = r_bolt * math.cos(rad), z + r_bolt * math.sin(rad)
        obj = join(obj, cyl(f"lug_{ang_deg}", "x", 6.5, x0 + 0.1, x1 - 0.1, ey, ez, segments=37))
    for ang_deg in (45, 135, 225, 315):
        rad = math.radians(ang_deg)
        ey, ez = r_bolt * math.cos(rad), z + r_bolt * math.sin(rad)
        hx0 = x0 - 0.5 if depth is None else x1 - depth
        obj = cut(obj, cyl(f"lug_h_{ang_deg}", "x", hole_d / 2, hx0, x1 + 0.5, ey, ez, segments=33))
    return obj


# ----------------------------------------------------------------------------- housing sections (bolted + spigot-located)
def make_motor_plate(L):
    z = L["axis_z"]
    h = box("winch_max_motor_plate", -12.0, L["bulk_x1"], -L["W"] / 2, L["W"] / 2, 0.0, P["base_t"])
    for by in (-L["W"] / 2 + 7.0, L["W"] / 2 - 7.0):
        h = cut(h, cyl("bolt", "z", P["bolt_d"] / 2, -1.0, P["base_t"] + 1.0, -6.0, by, segments=33))
    h = join(h, box("saddle", L["bulk_x0"], L["bulk_x1"], -28.0, 28.0, P["base_t"] - 0.5, z - 10.0))
    h = join(h, cyl("bulk", "x", L["outer_r"], L["bulk_x0"], L["bulk_x1"], 0.0, z))
    # Spigot lip into ring1
    h = join(h, cyl("spigot", "x", L["r1_pitch_r"] + 3.8, L["bulk_x1"] - 0.1, L["bulk_x1"] + 1.8, 0.0, z))
    h = cut(h, cyl("spigot_in", "x", L["r1_pitch_r"] + 1.5, L["bulk_x1"] - 0.5, L["bulk_x1"] + 2.5, 0.0, z))
    h = cut(h, cyl("pilot", "x", (P["motor_pilot_d"] + P["motor_pilot_clear"]) / 2, L["bulk_x0"] - 1.0, L["bulk_x1"] + 1.0, 0.0, z))
    for s in (-1, 1):
        h = cut(h, cyl("m4", "x", P["motor_mount_d"] / 2, L["bulk_x0"] - 1.0, L["bulk_x1"] + 1.0, s * P["motor_mount_spacing"] / 2, z))
    h = _flange_ears(h, L["bulk_x0"], L["bulk_x1"], L["outer_r"], L["bolt_r"], z, P["m3_clear_d"])
    return h


def make_ring1(L):
    z = L["axis_z"]
    x0, x1 = L["bulk_x1"], L["c1_web_x1"]
    h = cyl("winch_max_ring1", "x", L["outer_r"], x0, x1, 0.0, z)
    h = cut(h, cyl("cham", "x", L["r1_pitch_r"] + 2.2, x0 - 0.5, x1 + 0.5, 0.0, z))
    # Spigot recess on west face
    h = cut(h, cyl("spigot_rec", "x", L["r1_pitch_r"] + 4.0, x0 - 0.5, x0 + 2.0, 0.0, z))
    h = join(
        h,
        make_ring_gear(
            "ring1_teeth", P["r1"], P["m1"], L["s1_x0"] - 0.4, L["s1_x1"] + 0.4, L["r1_pitch_r"] + 4.5, z,
            backlash=P["backlash_mm"], phase=math.pi / P["r1"],
        ),
    )
    h = _flange_ears(h, x0, x1, L["outer_r"], L["bolt_r"], z, P["insert_m3_d"], depth=P["insert_m3_depth"])
    return h


def make_ring2(L):
    z = L["axis_z"]
    x0, x1 = L["c1_web_x1"], L["c2_web_x1"]
    h = cyl("winch_max_ring2", "x", L["outer_r"], x0, x1, 0.0, z)
    h = cut(h, cyl("cham", "x", L["r2_pitch_r"] + 2.2, x0 - 0.5, x1 + 0.5, 0.0, z))
    h = join(
        h,
        make_ring_gear(
            "ring2_teeth", P["r2"], P["m2"], L["s2_x0"] - 0.4, L["s2_x1"] + 0.4, L["r2_pitch_r"] + 3.5, z,
            backlash=P["backlash_mm"], phase=math.pi / P["r2"],
        ),
    )
    h = _flange_ears(h, x0, x1, L["outer_r"], L["bolt_r"], z, P["m3_clear_d"])
    # T3 carrier lock-pin hole (+Z) and cross-pin assembly access hole (+Y) directly over carrier2's web
    h = cut(h, cyl("t3_lock", "z", P["pin_lock_d"] / 2, z + L["rc2"] - 2.0, z + L["outer_r"] + 2.0, (L["c2_web_x0"] + L["c2_web_x1"]) / 2, 0.0, segments=33))
    h = cut(h, cyl("xpin_access", "y", P["m3_clear_d"] / 2, -L["outer_r"] - 2.0, -L["r2_pitch_r"], (L["c2_web_x0"] + L["c2_web_x1"]) / 2, z, segments=33))
    return h


def make_output_housing(L):
    z = L["axis_z"]
    x0, x1 = L["c2_web_x1"], L["out_brg_x1"]
    # Base plate spanning from output bulkhead to tailstock
    h = box("winch_max_output_housing", x0, L["L"] + 6.0, -L["W"] / 2, L["W"] / 2, 0.0, P["base_t"])
    for by in (-L["W"] / 2 + 7.0, L["W"] / 2 - 7.0):
        h = cut(h, cyl("bolt", "z", P["bolt_d"] / 2, -1.0, P["base_t"] + 1.0, L["L"], by, segments=33))
    # M3 insert pockets in base plate for bolted tailstock pillow block
    for by in (-16.0, 16.0):
        h = cut(h, cyl("tail_ins", "z", P["insert_m3_d"] / 2, P["base_t"] - P["insert_m3_depth"], P["base_t"] + 1.0, (L["tail_brg_x0"] + L["tail_brg_x1"]) / 2, by, segments=31))
    # Front 608 bearing bulkhead
    h = join(h, box("saddle1", x0, x1, -28.0, 28.0, P["base_t"] - 0.5, z - 10.0))
    h = join(h, cyl("out_bulk", "x", L["outer_r"], x0, x1, 0.0, z))
    h = cut(h, cyl("out_608_bore", "x", (P["b608_od"] + P["bearing_od_clear"]) / 2, x0 - 0.5, x1 + 0.5, 0.0, z))
    h = _flange_ears(h, x0, x1, L["outer_r"], L["bolt_r"], z, P["insert_m3_d"], depth=P["insert_m3_depth"])

    # Tangent ceramic guide-ring exit boss (no T3 hole here: T3 hole is in ring2 over carrier2 web)
    exit_x = (L["drum_x0"] + L["drum_x1"]) / 2
    exit_z = z - P["drum_r"]
    h = join(h, box("exit_block", exit_x - 7.0, exit_x + 7.0, P["drum_flange_r"] + 2.0, L["W"] / 2 + 4.0, P["base_t"] - 0.5, exit_z + 7.0))
    h = cut(h, cyl("line_bore", "y", P["line_bore_d"] / 2, P["drum_flange_r"], L["W"] / 2 + 5.0, exit_x, exit_z, segments=33))
    h = cut(
        h,
        cyl(
            "guide_seat",
            "y",
            P["guide_ring_od"] / 2,
            L["W"] / 2 + 4.0 - P["guide_ring_depth"],
            L["W"] / 2 + 5.0,
            exit_x,
            exit_z,
            segments=41,
        ),
    )

    # Dual AS5600 encoder pods: 5 mm steel pin anchored on WEST pod; bolted AS5600 bracket on EAST baseplate
    for side, idl_x0 in ((-1, L["drum_x0"] - P["enc_b"]), (1, L["friction_x1"] + 0.2)):
        ey = side * L["enc_cd"]
        y0, y1 = (ey - 11.0, -22.0) if side < 0 else (22.0, ey + 11.0)
        pin_x0 = max(idl_x0 - 8.0, L["out_brg_x1"] + 0.5)
        h = join(h, box(f"enc_pin_pod_{side}", pin_x0, idl_x0 - 0.5, y0, y1, P["base_t"] - 0.5, z + 10.0))
        h = cut(h, cyl(f"enc_pin_{side}", "x", P["pin_press_d"] / 2, pin_x0 - 0.5, idl_x0, ey, z, segments=37))
        sens_x0 = idl_x0 + P["enc_b"] + 5.0
        for sy in (-7.0, 7.0):
            h = cut(h, cyl(f"as5600_base_{side}_{sy}", "z", P["insert_m3_d"] / 2, P["base_t"] - P["insert_m3_depth"], P["base_t"] + 1.0, sens_x0 + 4.0, ey + sy, segments=31))
    return h


def make_as5600_bracket(L):
    """Bolted AS5600 sensor bracket (print x2: one at drum encoder, one at gear encoder)."""
    z = L["axis_z"]
    idl_x0 = L["drum_x0"] - P["enc_b"]
    ey = -L["enc_cd"]
    sens_x0 = idl_x0 + P["enc_b"] + 5.0
    b = box("winch_max_as5600_bracket", sens_x0, sens_x0 + 8.0, ey - 12.0, ey + 12.0, P["base_t"], z + 12.0)
    for sy in (-7.0, 7.0):
        b = cut(b, cyl(f"b_clr_{sy}", "z", P["m3_clear_d"] / 2, P["base_t"] - 0.5, P["base_t"] + 10.0, sens_x0 + 4.0, ey + sy, segments=33))
        b = cut(b, box(f"b_cut_{sy}", sens_x0 - 0.5, sens_x0 + 8.5, ey + sy - 4.0 if sy < 0 else ey + sy - 4.0, ey + sy + 4.0, P["base_t"] + 6.0, z + 13.0))
    for sy in (-1, 1):
        for sz in (-1, 1):
            b = cut(b, cyl(f"as5600_{sy}_{sz}", "x", P["insert_m3_d"] / 2, sens_x0 - 0.5, sens_x0 + P["insert_m3_depth"], ey + sy * P["as5600_hole_span"] / 2, z + sz * P["as5600_hole_span"] / 2, segments=33))
    return b


def make_tailstock(L):
    """Bolted tailstock pillow block holding the east 608-2RS bearing."""
    z = L["axis_z"]
    t = box("winch_max_tailstock", L["tail_brg_x0"], L["tail_brg_x1"], -20.0, 20.0, P["base_t"], z + 16.0)
    t = cut(t, cyl("tail_608_bore", "x", (P["b608_od"] + P["bearing_od_clear"]) / 2, L["tail_brg_x0"] - 0.5, L["tail_brg_x1"] + 0.5, 0.0, z))
    for by in (-16.0, 16.0):
        t = cut(t, cyl("tail_clr", "z", P["m3_clear_d"] / 2, P["base_t"] - 0.5, P["base_t"] + 10.0, (L["tail_brg_x0"] + L["tail_brg_x1"]) / 2, by, segments=33))
        t = cut(t, box(f"tail_cut_{by}", L["tail_brg_x0"] - 0.5, L["tail_brg_x1"] + 0.5, min(by - 5.0, -12.0) if by < 0 else 12.0, max(by + 5.0, 12.0) if by > 0 else -12.0, P["base_t"] + 8.0, z + 17.0))
    return t


# ----------------------------------------------------------------------------- internal gears & carriers
def make_sun1(L):
    z = L["axis_z"]
    s = make_spur_gear("winch_max_sun1", P["s1"], P["m1"], L["s1_x0"], L["s1_x1"], 0.0, z, backlash=P["backlash_mm"])
    bore_r = (P["motor_shaft_d"] + P["motor_shaft_clear"]) / 2
    s = cut(s, cyl("bore", "x", bore_r, L["s1_x0"] - 1.0, L["s1_x1"] + 1.0, 0.0, z))
    # 0.5 mm D-flat key on the 5 mm motor shaft
    flat_z = z + P["motor_shaft_d"] / 2 - 0.5 + P["motor_shaft_clear"] / 2
    s = join(s, box("d_flat", L["s1_x0"], L["s1_x1"], -bore_r - 0.05, bore_r + 0.05, flat_z, z + bore_r + 0.05))
    return s


def make_planet1(L):
    z = L["axis_z"]
    p = make_spur_gear(
        "winch_max_planet1", P["p1"], P["m1"], L["s1_x0"], L["s1_x1"], L["rc1"], z,
        backlash=P["backlash_mm"], phase=math.pi / P["p1"],
    )
    p = cut(p, cyl("brg", "x", (P["b625_od"] + P["bearing_od_clear"]) / 2, L["s1_x0"] - 1.0, L["s1_x1"] + 1.0, L["rc1"], z))
    return p


def make_carrier1(L):
    z = L["axis_z"]
    c = cyl("winch_max_carrier1", "x", L["rc1"] + 5.0, L["c1_web_x0"], L["c1_web_x1"], 0.0, z)
    # 3 x 5 mm steel pin press holes (no printed pins!)
    for i in range(P["np1"]):
        ang = 2.0 * math.pi * i / P["np1"]
        py, pz = L["rc1"] * math.cos(ang), z + L["rc1"] * math.sin(ang)
        c = cut(c, cyl(f"pin1_hole_{i}", "x", P["pin_press_d"] / 2, L["c1_web_x0"] - 0.5, L["c1_web_x1"] + 0.5, py, pz, segments=37))
    c = join(c, make_spur_gear("sun2", P["s2"], P["m2"], L["c1_web_x1"] - 0.2, L["s2_x1"], 0.0, z, backlash=P["backlash_mm"]))
    return c


def make_planet2(L):
    z = L["axis_z"]
    p = make_spur_gear(
        "winch_max_planet2", P["p2"], P["m2"], L["s2_x0"], L["s2_x1"], L["rc2"], z,
        backlash=P["backlash_mm"], phase=math.pi / P["p2"],
    )
    p = cut(p, cyl("brg", "x", (P["b625_od"] + P["bearing_od_clear"]) / 2, L["s2_x0"] - 1.0, L["s2_x1"] + 1.0, L["rc2"], z))
    return p


def make_carrier2(L):
    z = L["axis_z"]
    c = cyl("winch_max_carrier2", "x", L["rc2"] + 5.5, L["c2_web_x0"], L["c2_web_x1"], 0.0, z)
    # 3 x 5 mm steel pin press holes
    for i in range(P["np2"]):
        ang = 2.0 * math.pi * i / P["np2"]
        py, pz = L["rc2"] * math.cos(ang), z + L["rc2"] * math.sin(ang)
        c = cut(c, cyl(f"pin2_hole_{i}", "x", P["pin_press_d"] / 2, L["c2_web_x0"] - 0.5, L["c2_web_x1"] + 0.5, py, pz, segments=37))
    # Bore for 8 mm steel output shaft + 3 mm steel cross-pin bore (carries 4.45 N m)
    c = cut(c, cyl("shaft_bore", "x", (P["shaft_d"] + P["shaft_key_clear"]) / 2, L["c2_web_x0"] - 0.5, L["c2_web_x1"] + 0.5, 0.0, z))
    c = cut(c, cyl("cross_pin", "y", P["cross_pin_d"] / 2, -(L["rc2"] + 6.5), 14.5, (L["c2_web_x0"] + L["c2_web_x1"]) / 2, z, segments=33))
    # T3 radial lock-pin notch
    c = cut(c, cyl("t3_pin", "z", P["pin_lock_d"] / 2, z, z + L["rc2"] + 6.0, (L["c2_web_x0"] + L["c2_web_x1"]) / 2, 0.0, segments=33))
    return c


def make_drum(L):
    z = L["axis_z"]
    d = cyl("winch_max_drum", "x", P["drum_flange_r"], L["drum_x0"], L["drum_x0"] + P["drum_flange_t"], 0.0, z)
    d = join(d, cyl("core", "x", P["drum_r"], L["drum_x0"] + P["drum_flange_t"] - 0.1, L["drum_x1"] - P["drum_flange_t"] + 0.1, 0.0, z))
    d = join(d, cyl("flange2", "x", P["drum_flange_r"], L["drum_x1"] - P["drum_flange_t"], L["drum_x1"], 0.0, z))
    # 1:1 encoder drive teeth west of west flange (meshes with drum AS5600 idler at -Y)
    d = join(d, make_spur_gear("drum_enc_drv", P["enc_z"], P["enc_m"], L["drum_x0"] - P["enc_b"], L["drum_x0"] + 0.2, 0.0, z, backlash=P["backlash_mm"]))
    # Free-running clearance bore on 8 mm steel shaft (no screws ever pass through drum)
    d = cut(d, cyl("shaft_bore", "x", (P["shaft_d"] + P["shaft_drum_clear"]) / 2, L["drum_x0"] - P["enc_b"] - 1.0, L["drum_x1"] + 1.0, 0.0, z))
    # Line anchor + knot counterbore
    ar = (P["drum_r"] + P["drum_flange_r"]) / 2
    d = cut(d, cyl("anchor", "x", P["anchor_hole_d"] / 2, L["drum_x1"] - P["drum_flange_t"] - 0.5, L["drum_x1"] + 0.5, 0.0, z + ar, segments=33))
    d = cut(d, cyl("cbore", "x", P["anchor_cbore_d"] / 2, L["drum_x1"] - P["anchor_cbore_depth"], L["drum_x1"] + 0.5, 0.0, z + ar, segments=33))
    # T7 clutch lock-pin hole (pins drum to friction_disc)
    d = cut(d, cyl("t7_pin", "x", P["pin_lock_d"] / 2, L["drum_x1"] - P["drum_flange_t"] - 0.5, L["drum_x1"] + 0.5, -ar, z, segments=33))
    return d


def make_thrust_collar(L):
    """5 mm thick thrust collar pinned to 8 mm steel shaft; closes the 873 N drum axial force."""
    z = L["axis_z"]
    t = cyl("winch_max_thrust_collar", "x", 14.0, L["thrust_x0"], L["thrust_x1"], 0.0, z)
    t = cut(t, cyl("shaft_bore", "x", (P["shaft_d"] + P["shaft_key_clear"]) / 2, L["thrust_x0"] - 0.5, L["thrust_x1"] + 0.5, 0.0, z))
    t = cut(t, cyl("cross_pin", "y", P["cross_pin_d"] / 2, -14.5, 14.5, (L["thrust_x0"] + L["thrust_x1"]) / 2, z, segments=33))
    return t


def make_friction_disc(L):
    """Separate friction disc (east of drum) with 3 mm cross-pin slot + 1:1 gear-output encoder teeth."""
    z = L["axis_z"]
    f = cyl("winch_max_friction_disc", "x", P["clutch_od"] / 2, L["friction_x0"], L["friction_x1"], 0.0, z)
    f = join(f, make_spur_gear("gear_enc_drv", P["enc_z"], P["enc_m"], L["friction_x1"] - 0.2, L["friction_x1"] + P["enc_b"] + 0.2, 0.0, z, backlash=P["backlash_mm"]))
    f = cut(f, cyl("spring_seat", "x", 10.0, L["friction_x1"], L["friction_x1"] + P["enc_b"] + 0.5, 0.0, z, segments=41))
    f = cut(f, cyl("shaft_bore", "x", (P["shaft_d"] + P["shaft_key_clear"]) / 2, L["friction_x0"] - 0.5, L["friction_x1"] + 0.5, 0.0, z))
    # Axial cross-pin slot so friction_disc transmits 4.45 N m from 8 mm shaft while sliding axially
    f = cut(f, box("cross_slot", L["friction_x0"] + 0.8, L["friction_x1"] - 0.8, -P["clutch_od"] / 2 - 0.5, 14.5, z - P["cross_pin_d"] / 2, z + P["cross_pin_d"] / 2))
    ar = (P["drum_r"] + P["drum_flange_r"]) / 2
    f = cut(f, cyl("t7_pin", "x", P["pin_lock_d"] / 2, L["friction_x0"] - 0.5, L["friction_x1"] + 0.5, -ar, z, segments=33))
    return f


def make_pressure_plate(L):
    """3 mm thick pressure ring bridging 3 x M3 screws (r=12 mm) to Belleville stack (r=4.1..9 mm)."""
    z = L["axis_z"]
    p = cyl("winch_max_pressure_plate", "x", 14.5, L["pplate_x0"], L["pplate_x1"], 0.0, z)
    p = cut(p, cyl("shaft_bore", "x", (P["shaft_d"] + P["shaft_drum_clear"]) / 2, L["pplate_x0"] - 0.5, L["pplate_x1"] + 0.5, 0.0, z))
    return p


def make_clutch_collar(L):
    """8 mm thick collar pinned to 8 mm steel shaft; holds 3 x M3 heat-set inserts (5.5 mm deep)."""
    z = L["axis_z"]
    c = cyl("winch_max_clutch_collar", "x", P["clutch_od"] / 2, L["collar_x0"], L["collar_x1"], 0.0, z)
    c = cut(c, cyl("shaft_bore", "x", (P["shaft_d"] + P["shaft_key_clear"]) / 2, L["collar_x0"] - 0.5, L["collar_x1"] + 0.5, 0.0, z))
    c = cut(c, cyl("cross_pin", "y", P["cross_pin_d"] / 2, -P["clutch_od"] / 2 - 0.5, 14.5, (L["collar_x0"] + L["collar_x1"]) / 2, z, segments=33))
    for i in range(3):
        ang = math.radians(30.0 + 120.0 * i)
        iy, iz = P["clutch_bolt_r"] * math.cos(ang), z + P["clutch_bolt_r"] * math.sin(ang)
        c = cut(c, cyl(f"tip_m3_{i}", "x", P["m3_clear_d"] / 2, L["collar_x0"] - 0.5, L["collar_x1"] + 0.5, iy, iz, segments=33))
        c = cut(c, cyl(f"ins_m3_{i}", "x", P["insert_m3_d"] / 2, L["collar_x1"] - P["insert_m3_depth"], L["collar_x1"] + 1.0, iy, iz, segments=37))
    return c


def make_encoder_idler(name, x0, side, L):
    """1:1 spur gear on 625ZZ bearing holding 6 x 2.5 mm diametric magnet facing AS5600."""
    z = L["axis_z"]
    ey = side * L["enc_cd"]
    g = make_spur_gear(name, P["enc_z"], P["enc_m"], x0, x0 + P["enc_b"], ey, z, backlash=P["backlash_mm"], phase=math.pi / P["enc_z"])
    g = cut(g, cyl("brg_625", "x", (P["b625_od"] + P["bearing_od_clear"]) / 2, x0 - 0.5, x0 + P["b625_w"] + 0.5, ey, z))
    # Magnet hub on east face of idler
    g = join(g, cyl("mag_hub", "x", 5.5, x0 + P["enc_b"] - 0.2, x0 + P["enc_b"] + 3.5, ey, z, segments=41))
    g = cut(g, cyl("mag_pock", "x", (P["mag_d"] + P["mag_d_clear"]) / 2, x0 + P["enc_b"] + 3.5 - P["mag_h"] - P["mag_h_clear"], x0 + P["enc_b"] + 4.0, ey, z, segments=37))
    return g


def make_capstan_jig(L):
    """T11 capstan friction jig: central ceramic guide-ring / 608 seat + 20/45/90/180 deg wrap guides."""
    x_off = L["L"] + 40.0
    j = box("capstan_jig", x_off, x_off + 70.0, -35.0, 35.0, 0.0, 6.0)
    cx, cy = x_off + 35.0, 0.0
    j = join(j, cyl("post", "z", 8.0, 5.0, 24.0, cx, cy))
    j = cut(j, cyl("ring_seat", "z", P["guide_ring_od"] / 2, 21.0, 25.0, cx, cy, segments=71))
    j = cut(j, cyl("m3_pin", "z", P["insert_m3_d"] / 2, 16.0, 21.5, cx, cy, segments=67))
    for deg in (0, 20, 45, 90, 180):
        rad = math.radians(deg)
        px, py = cx + 21.0 * math.cos(rad), cy + 21.0 * math.sin(rad)
        j = join(j, cyl(f"peg_{deg}", "z", 2.5, 5.0, 22.0, px, py, segments=37))
    for bx in (x_off + 8.0, x_off + 61.0):
        for by in (-27.0, 27.0):
            j = cut(j, cyl("mnt", "z", P["bolt_d"] / 2, -1.0, 7.0, bx, by, segments=33))
    return j


# ----------------------------------------------------------------------------- main
def main(out_dir):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    L = layout()
    parts = [
        make_motor_plate(L),
        make_ring1(L),
        make_ring2(L),
        make_output_housing(L),
        make_tailstock(L),
        make_sun1(L),
        make_planet1(L),
        make_carrier1(L),
        make_planet2(L),
        make_carrier2(L),
        make_thrust_collar(L),
        make_drum(L),
        make_friction_disc(L),
        make_pressure_plate(L),
        make_clutch_collar(L),
        make_encoder_idler("winch_max_drum_enc", L["drum_x0"] - P["enc_b"], -1, L),
        make_encoder_idler("winch_max_gear_enc", L["friction_x1"] + 0.2, 1, L),
        make_as5600_bracket(L),
        make_capstan_jig(L),
    ]
    os.makedirs(out_dir, exist_ok=True)
    print(
        "\nW-max drive: %.1f x %.1f x %.1f mm (L x W x H), axis z=%.1f, ratio 1:%d"
        % (L["L"], L["W"], L["axis_z"] + L["outer_r"], L["axis_z"], (1 + P["r1"] // P["s1"]) * (1 + P["r2"] // P["s2"]))
    )
    for o in parts:
        nm = non_manifold_count(o)
        v = volume_mm3(o)
        path = os.path.join(out_dir, o.name + ".stl")
        export_stl(o, path)
        print("  %-26s volume %8.0f mm^3 (~%5.1f g solid PETG) non-manifold %d -> %s" % (o.name, v, v * 1.27e-3, nm, path))
        if nm != 0:
            raise RuntimeError(f"{o.name} has {nm} non-manifold edges")


if __name__ == "__main__":
    argv = sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else []
    out = "cad/out"
    if "--out" in argv:
        out = argv[argv.index("--out") + 1]
    main(os.path.abspath(out))
