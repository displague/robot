"""
winch_max.py - parametric generator for the bench W-max drive (775 + 1:40 two-stage
planetary, 15 mm drum, wave-spring drag clutch) and the T11 capstan friction jig.

Coordinate frame: X along the motor/drum axis (775 motor at low X, drum at high X),
Z up (axis at z = axis_z). All parts are exported in their assembled pose (except
capstan_jig, which sits beside the drive) so interference can be checked directly.
Units: 1 Blender unit = 1 mm, STL exported unscaled.

Run headless (Blender 3.2+ / 4.2+ / 5.x):
    blender -b -P cad/blender/winch_max.py -- --out cad/out

Engineering limits (PETG, 15 MPa allowable bending stress = 50 MPa yield / 3.3):
- Stage 1: S1=12, P1=18, R1=48 (m=1.25 mm, Np=3, ratio 1+48/12 = 5.000, (12+48)/3 = 20)
- Stage 2: S2=12, P2=36, R2=84 (m=1.00 mm, Np=3, ratio 1+84/12 = 8.000, (12+84)/3 = 32)
- Total ratio: 5 * 8 = 40.000 exact.
- At T5 clutch slip (4.45 N m) and overload (5.34 N m), Stage 2 sun Lewis bending stress
  is 12.2-14.6 MPa (safe). At full 775 stall (14.4-24.8 N m), Stage 2 sun stress reaches
  39-68 MPa and WILL strip PETG teeth. At 100 W input (50 W gear loss at eta=0.5),
  sustained runs will soften PETG above 60 C.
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
    "pressure_angle_deg": 20.0,
    "backlash_mm": 0.18,
    "stage_gap": 3.0,
    # Bearings & hardware (bench order)
    "b608_od": 22.0,
    "b608_id": 8.0,
    "b608_w": 7.0,
    "b625_od": 16.0,
    "b625_id": 5.0,
    "b625_w": 5.0,
    "bearing_od_clear": 0.15,
    "bearing_id_clear": 0.10,
    "insert_m3_d": 4.0,
    "insert_m3_depth": 5.5,
    "m3_clear_d": 3.4,
    "pin_lock_d": 3.2,
    # 6 x 2.5 mm diametric magnets + AS5600
    "mag_d": 6.0,
    "mag_h": 2.5,
    "mag_d_clear": 0.20,
    "mag_h_clear": 0.15,
    "as5600_gap": 1.5,
    "as5600_pcb": 23.0,
    "as5600_hole_span": 17.0,
    # 15 mm drum (CLASSES["W-max"]["r_drum"] = 0.015 m)
    "drum_r": 15.0,
    "drum_flange_r": 21.0,
    "drum_w": 16.0,
    "drum_flange_t": 2.5,
    "drum_clear": 0.6,
    "anchor_hole_d": 1.6,
    "anchor_cbore_d": 4.0,
    "anchor_cbore_depth": 1.5,
    # Wave-spring drag clutch
    "clutch_od": 40.0,
    "clutch_id": 28.0,
    "clutch_t": 2.0,
    "clutch_wave_amp": 2.5,
    "clutch_waves": 3,
    "clutch_bolt_r": 12.0,       # 3 x M3 preload screws
    # Housing & line exit
    "wall": 4.5,
    "base_t": 6.0,
    "bolt_d": 5.5,                # plywood mounting bolts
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
    """Return 2D (y, z) polygon points for a spur gear extruded along X."""
    alpha = math.radians(P["pressure_angle_deg"])
    rp = 0.5 * m * z
    rb = rp * math.cos(alpha)
    if internal:
        ra = rp - 1.0 * m
        rf = rp + 1.25 * m
    else:
        ra = rp + 1.0 * m
        rf = max(rp - 1.25 * m, 0.5 * m)

    # Half tooth angular thickness at pitch circle (positive for tooth, widened space for internal)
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
        # Root point (drop radially to rf when rf < rb on low-tooth-count pinions)
        if not internal and rf < rb:
            pts.append((rf * math.cos(base_ang - theta_p), rf * math.sin(base_ang - theta_p)))
        pts.append((r_start * math.cos(base_ang - theta_p), r_start * math.sin(base_ang - theta_p)))
        # Rising flank
        for k in range(n_pts):
            r = r_start + (r_end - r_start) * (k + 1) / n_pts
            phi = math.acos(min(1.0, rb / r))
            inv = math.tan(phi) - phi
            ang = base_ang - (theta_p - inv)
            pts.append((r * math.cos(ang), r * math.sin(ang)))
        # Falling flank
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
    """Annular internal ring gear from outer_r inward to teeth."""
    pts_in = _involute_ring_pts(z, m, backlash=backlash, internal=True)
    n = len(pts_in)
    mesh = bpy.data.meshes.new(name)
    bm = bmesh.new()
    c, s = math.cos(phase), math.sin(phase)
    pts_in = [(y * c - z0 * s, y * s + z0 * c) for y, z0 in pts_in]
    # Bridge inner gear profile to outer cylinder cleanly using quad strips
    v0_in = [bm.verts.new((x0, y, cz + z0)) for y, z0 in pts_in]
    v1_in = [bm.verts.new((x1, y, cz + z0)) for y, z0 in pts_in]
    v0_out = []
    v1_out = []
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

    # X stations along drive axis
    L["bulk_x0"] = 0.0
    L["bulk_x1"] = P["motor_bulk_t"]
    L["s1_x0"] = L["bulk_x1"] + 1.0
    L["s1_x1"] = L["s1_x0"] + P["b1"]
    L["c1_web_x0"] = L["s1_x1"] + 0.8
    L["c1_web_x1"] = L["c1_web_x0"] + 4.5
    L["s2_x0"] = L["c1_web_x1"] + 1.0
    L["s2_x1"] = L["s2_x0"] + P["b2"]
    L["c2_web_x0"] = L["s2_x1"] + 0.8
    L["c2_web_x1"] = L["c2_web_x0"] + 6.5
    L["out_brg_x0"] = L["c2_web_x1"] + 1.0
    L["out_brg_x1"] = L["out_brg_x0"] + P["b608_w"]
    L["friction_x0"] = L["out_brg_x1"] + 1.0
    L["friction_x1"] = L["friction_x0"] + 4.0
    L["wave_x0"] = L["friction_x1"] + 0.5
    L["wave_x1"] = L["wave_x0"] + P["clutch_t"] + P["clutch_wave_amp"]
    L["drum_x0"] = L["wave_x1"] + 0.5
    L["drum_x1"] = L["drum_x0"] + P["drum_w"] + 2 * P["drum_flange_t"]
    L["cap_x0"] = L["drum_x1"] + 0.5
    L["cap_x1"] = L["cap_x0"] + 4.0
    L["end_x0"] = L["cap_x1"] + 2.0
    L["end_x1"] = L["end_x0"] + 5.0
    L["L"] = L["end_x1"]
    return L


# ----------------------------------------------------------------------------- parts
def make_housing(L):
    z = L["axis_z"]
    # Base plate for bolting to plywood
    h = box("winch_max_housing", -12.0, L["L"] + 6.0, -L["W"] / 2, L["W"] / 2, 0.0, P["base_t"])
    for bx in (-6.0, L["L"]):
        for by in (-L["W"] / 2 + 7.0, L["W"] / 2 - 7.0):
            h = cut(h, cyl("bolt", "z", P["bolt_d"] / 2, -1.0, P["base_t"] + 1.0, bx, by))

    # Continuous outer housing barrel + saddle web into base plate (no tangent/coplanar shells)
    h = join(h, box("saddle", L["bulk_x0"], L["out_brg_x1"], -28.0, 28.0, P["base_t"] - 0.5, z - 10.0))
    h = join(h, cyl("barrel", "x", L["outer_r"], L["bulk_x0"], L["out_brg_x1"], 0.0, z))
    h = cut(h, cyl("pilot", "x", (P["motor_pilot_d"] + P["motor_pilot_clear"]) / 2, L["bulk_x0"] - 1.0, L["bulk_x1"] + 1.0, 0.0, z))
    for s in (-1, 1):
        h = cut(h, cyl("m4", "x", P["motor_mount_d"] / 2, L["bulk_x0"] - 1.0, L["bulk_x1"] + 1.0, s * P["motor_mount_spacing"] / 2, z))

    # Carve internal chambers from the solid barrel, then embed ring1 & ring2 inside the wall
    h = cut(h, cyl("s1_cham", "x", L["r1_pitch_r"] + 2.2, L["bulk_x1"], L["s1_x1"] + 0.6, 0.0, z))
    h = cut(h, cyl("s2_cham", "x", L["r2_pitch_r"] + 2.2, L["s1_x1"] + 0.5, L["out_brg_x0"], 0.0, z))
    h = join(
        h,
        make_ring_gear(
            "ring1",
            P["r1"],
            P["m1"],
            L["s1_x0"] - 0.4,
            L["s1_x1"] + 0.4,
            L["r1_pitch_r"] + 4.5,
            z,
            backlash=P["backlash_mm"],
            phase=math.pi / P["r1"],
        ),
    )
    h = join(
        h,
        make_ring_gear(
            "ring2",
            P["r2"],
            P["m2"],
            L["s2_x0"] - 0.4,
            L["s2_x1"] + 0.4,
            L["r2_pitch_r"] + 3.5,
            z,
            backlash=P["backlash_mm"],
            phase=math.pi / P["r2"],
        ),
    )

    h = cut(
        h,
        cyl(
            "out_608_bore",
            "x",
            (P["b608_od"] + P["bearing_od_clear"]) / 2,
            L["out_brg_x0"] - 0.5,
            L["out_brg_x1"] + 1.0,
            0.0,
            z,
        ),
    )
    # T3 radial lock-pin bore into Stage 2 carrier web
    h = cut(h, cyl("t3_lock", "z", P["pin_lock_d"] / 2, z, z + L["outer_r"] + 2.0, (L["c2_web_x0"] + L["c2_web_x1"]) / 2, 0.0))

    # Rear drum AS5600 end-bracket & ceramic ring-guide exit boss
    h = join(h, box("end_post", L["end_x0"], L["end_x1"], -14.0, 14.0, P["base_t"] - 0.5, z + 14.0))
    for sy in (-1, 1):
        for sz in (-1, 1):
            h = cut(
                h,
                cyl(
                    "as5600_ins",
                    "x",
                    P["insert_m3_d"] / 2,
                    L["end_x0"] - 0.5,
                    L["end_x0"] + P["insert_m3_depth"],
                    sy * P["as5600_hole_span"] / 2,
                    z + sz * P["as5600_hole_span"] / 2,
                ),
            )
    # Tangent line exit with ceramic guide ring seat
    exit_x = (L["drum_x0"] + L["drum_x1"]) / 2
    exit_z = z - P["drum_r"]
    h = join(h, box("exit_block", exit_x - 7.0, exit_x + 7.0, P["drum_flange_r"] + 2.0, L["W"] / 2 + 4.0, P["base_t"] - 0.5, exit_z + 7.0))
    h = cut(h, cyl("line_bore", "y", P["line_bore_d"] / 2, P["drum_flange_r"], L["W"] / 2 + 5.0, exit_x, exit_z))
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
        ),
    )
    return h


def make_sun1(L):
    z = L["axis_z"]
    s = make_spur_gear("winch_max_sun1", P["s1"], P["m1"], L["s1_x0"], L["s1_x1"], 0.0, z, backlash=P["backlash_mm"])
    s = cut(s, cyl("bore", "x", (P["motor_shaft_d"] + P["motor_shaft_clear"]) / 2, L["s1_x0"] - 1.0, L["s1_x1"] + 1.0, 0.0, z))
    return s


def make_planet1(L):
    z = L["axis_z"]
    p = make_spur_gear(
        "winch_max_planet1",
        P["p1"],
        P["m1"],
        L["s1_x0"],
        L["s1_x1"],
        L["rc1"],
        z,
        backlash=P["backlash_mm"],
        phase=math.pi / P["p1"],
    )
    p = cut(p, cyl("brg", "x", (P["b625_od"] + P["bearing_od_clear"]) / 2, L["s1_x0"] - 1.0, L["s1_x1"] + 1.0, L["rc1"], z))
    return p


def make_carrier1(L):
    z = L["axis_z"]
    c = cyl("winch_max_carrier1", "x", L["rc1"] + 5.0, L["c1_web_x0"], L["c1_web_x1"], 0.0, z)
    # 3 x 625ZZ planet pins reaching into Stage 1
    for i in range(P["np1"]):
        ang = 2.0 * math.pi * i / P["np1"]
        py, pz = L["rc1"] * math.cos(ang), z + L["rc1"] * math.sin(ang)
        c = join(c, cyl(f"pin1_{i}", "x", (P["b625_id"] - P["bearing_id_clear"]) / 2, L["s1_x0"] + 0.5, L["c1_web_x0"] + 0.5, py, pz))
    # Integral Stage 2 sun gear
    c = join(c, make_spur_gear("sun2", P["s2"], P["m2"], L["c1_web_x1"] - 0.2, L["s2_x1"], 0.0, z, backlash=P["backlash_mm"]))
    return c


def make_planet2(L):
    z = L["axis_z"]
    p = make_spur_gear(
        "winch_max_planet2",
        P["p2"],
        P["m2"],
        L["s2_x0"],
        L["s2_x1"],
        L["rc2"],
        z,
        backlash=P["backlash_mm"],
        phase=math.pi / P["p2"],
    )
    p = cut(p, cyl("brg", "x", (P["b625_od"] + P["bearing_od_clear"]) / 2, L["s2_x0"] - 1.0, L["s2_x1"] + 1.0, L["rc2"], z))
    return p


def make_carrier2(L):
    z = L["axis_z"]
    c = cyl("winch_max_carrier2", "x", L["rc2"] + 5.5, L["c2_web_x0"], L["c2_web_x1"], 0.0, z)
    # 3 x 625ZZ planet pins reaching into Stage 2
    for i in range(P["np2"]):
        ang = 2.0 * math.pi * i / P["np2"]
        py, pz = L["rc2"] * math.cos(ang), z + L["rc2"] * math.sin(ang)
        c = join(c, cyl(f"pin2_{i}", "x", (P["b625_id"] - P["bearing_id_clear"]) / 2, L["s2_x0"] + 0.5, L["c2_web_x0"] + 0.5, py, pz))
    # Output shaft through 608-2RS bearing + friction disc
    c = join(c, cyl("out_shaft", "x", (P["b608_id"] - P["bearing_id_clear"]) / 2, L["c2_web_x1"] - 0.5, L["drum_x1"] - 3.5, 0.0, z))
    c = join(c, cyl("friction_disc", "x", P["clutch_od"] / 2, L["friction_x0"], L["friction_x1"], 0.0, z))
    # 6 x 2.5 mm diametric magnet pocket on gear output (west face of carrier2)
    c = cut(
        c,
        cyl(
            "mag_gear",
            "x",
            (P["mag_d"] + P["mag_d_clear"]) / 2,
            L["c2_web_x0"] - 0.5,
            L["c2_web_x0"] + P["mag_h"] + P["mag_h_clear"],
            0.0,
            z,
        ),
    )
    # 3 x M3 heat-set insert pockets in friction disc for clutch preload screws
    for i in range(3):
        ang = 2.0 * math.pi * i / 3
        iy, iz = P["clutch_bolt_r"] * math.cos(ang), z + P["clutch_bolt_r"] * math.sin(ang)
        c = cut(
            c,
            cyl(
                f"ins_m3_{i}",
                "x",
                P["insert_m3_d"] / 2,
                L["friction_x1"] - P["insert_m3_depth"],
                L["friction_x1"] + 0.5,
                iy,
                iz,
            ),
        )
    # T3 carrier lock-pin hole
    c = cut(c, cyl("t3_pin", "z", P["pin_lock_d"] / 2, z, z + L["rc2"] + 6.0, (L["c2_web_x0"] + L["c2_web_x1"]) / 2, 0.0))
    return c


def make_wave_spring(L):
    z = L["axis_z"]
    n_seg = 72
    r_in, r_out = P["clutch_id"] / 2, P["clutch_od"] / 2
    mesh = bpy.data.meshes.new("winch_max_wave_spring")
    bm = bmesh.new()
    v_in_b, v_in_t, v_out_b, v_out_t = [], [], [], []
    for i in range(n_seg):
        th = 2.0 * math.pi * i / n_seg
        x_wave = L["wave_x0"] + 0.5 * P["clutch_wave_amp"] * (1.0 + math.sin(P["clutch_waves"] * th))
        c, s = math.cos(th), math.sin(th)
        v_in_b.append(bm.verts.new((x_wave, r_in * c, z + r_in * s)))
        v_in_t.append(bm.verts.new((x_wave + P["clutch_t"], r_in * c, z + r_in * s)))
        v_out_b.append(bm.verts.new((x_wave, r_out * c, z + r_out * s)))
        v_out_t.append(bm.verts.new((x_wave + P["clutch_t"], r_out * c, z + r_out * s)))
    for i in range(n_seg):
        j = (i + 1) % n_seg
        bm.faces.new([v_in_b[i], v_out_b[i], v_out_b[j], v_in_b[j]])
        bm.faces.new([v_in_t[j], v_out_t[j], v_out_t[i], v_in_t[i]])
        bm.faces.new([v_in_b[j], v_in_t[j], v_in_t[i], v_in_b[i]])
        bm.faces.new([v_out_b[i], v_out_t[i], v_out_t[j], v_out_b[j]])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(mesh)
    bm.free()
    obj = bpy.data.objects.new("winch_max_wave_spring", mesh)
    bpy.context.scene.collection.objects.link(obj)
    return obj


def make_drum(L):
    z = L["axis_z"]
    d = cyl("winch_max_drum", "x", P["drum_flange_r"], L["drum_x0"], L["drum_x0"] + P["drum_flange_t"], 0.0, z)
    d = join(d, cyl("core", "x", P["drum_r"], L["drum_x0"] + P["drum_flange_t"] - 0.1, L["drum_x1"] - P["drum_flange_t"] + 0.1, 0.0, z))
    d = join(d, cyl("flange2", "x", P["drum_flange_r"], L["drum_x1"] - P["drum_flange_t"], L["drum_x1"], 0.0, z))
    d = cut(d, cyl("shaft_bore", "x", (P["b608_id"] + P["bearing_id_clear"]) / 2, L["drum_x0"] - 1.0, L["drum_x1"] - 3.0, 0.0, z))
    # 6 x 2.5 mm diametric magnet pocket on outer drum axis face
    d = cut(
        d,
        cyl(
            "mag_drum",
            "x",
            (P["mag_d"] + P["mag_d_clear"]) / 2,
            L["drum_x1"] - P["mag_h"] - P["mag_h_clear"],
            L["drum_x1"] + 0.5,
            0.0,
            z,
        ),
    )
    # Line anchor + knot counterbore
    ar = (P["drum_r"] + P["drum_flange_r"]) / 2
    d = cut(d, cyl("anchor", "x", P["anchor_hole_d"] / 2, L["drum_x1"] - P["drum_flange_t"] - 0.5, L["drum_x1"] + 0.5, 0.0, z + ar))
    d = cut(
        d,
        cyl(
            "cbore",
            "x",
            P["anchor_cbore_d"] / 2,
            L["drum_x1"] - P["anchor_cbore_depth"],
            L["drum_x1"] + 0.5,
            0.0,
            z + ar,
        ),
    )
    # T7 clutch lock-pin hole (pins drum to clutch cap / shaft)
    d = cut(d, cyl("t7_pin", "x", P["pin_lock_d"] / 2, L["drum_x0"] - 0.5, L["drum_x1"] + 0.5, -ar, z))
    return d


def make_clutch_cap(L):
    z = L["axis_z"]
    c = cyl("winch_max_clutch_cap", "x", P["drum_flange_r"], L["cap_x0"], L["cap_x1"], 0.0, z)
    c = cut(c, cyl("mag_window", "x", (P["mag_d"] + 2.0) / 2, L["cap_x0"] - 0.5, L["cap_x1"] + 0.5, 0.0, z))
    for i in range(3):
        ang = 2.0 * math.pi * i / 3
        iy, iz = P["clutch_bolt_r"] * math.cos(ang), z + P["clutch_bolt_r"] * math.sin(ang)
        c = cut(c, cyl(f"m3_clr_{i}", "x", P["m3_clear_d"] / 2, L["cap_x0"] - 0.5, L["cap_x1"] + 0.5, iy, iz))
    return c


def make_capstan_jig(L):
    """T11 capstan friction jig: central ceramic guide-ring / 608 seat + 20/45/90/180 deg wrap guides."""
    x_off = L["L"] + 40.0
    j = box("capstan_jig", x_off, x_off + 70.0, -35.0, 35.0, 0.0, 6.0)
    cx, cy = x_off + 35.0, 0.0
    # Central post with ceramic guide ring seat & 608 bearing pin
    j = join(j, cyl("post", "z", 8.0, 5.0, 24.0, cx, cy))
    j = cut(j, cyl("ring_seat", "z", P["guide_ring_od"] / 2, 21.0, 25.0, cx, cy, segments=71))
    j = cut(j, cyl("m3_pin", "z", P["insert_m3_d"] / 2, 16.0, 21.5, cx, cy, segments=67))
    # Wrap angle alignment pegs at 20, 45, 90, 180 degrees (radius 21 mm from post)
    for deg in (0, 20, 45, 90, 180):
        rad = math.radians(deg)
        px, py = cx + 21.0 * math.cos(rad), cy + 21.0 * math.sin(rad)
        j = join(j, cyl(f"peg_{deg}", "z", 2.5, 5.0, 22.0, px, py, segments=37))
    # Mounting holes to plywood
    for bx in (x_off + 8.0, x_off + 61.0):
        for by in (-27.0, 27.0):
            j = cut(j, cyl("mnt", "z", P["bolt_d"] / 2, -1.0, 7.0, bx, by, segments=33))
    return j


# ----------------------------------------------------------------------------- main
def main(out_dir):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    L = layout()
    parts = [
        make_housing(L),
        make_sun1(L),
        make_planet1(L),
        make_carrier1(L),
        make_planet2(L),
        make_carrier2(L),
        make_wave_spring(L),
        make_drum(L),
        make_clutch_cap(L),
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
        print("  %-24s volume %8.0f mm^3 (~%5.1f g solid PETG) non-manifold %d -> %s" % (o.name, v, v * 1.27e-3, nm, path))
        if nm != 0:
            raise RuntimeError(f"{o.name} has {nm} non-manifold edges")


if __name__ == "__main__":
    argv = sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else []
    out = "cad/out"
    if "--out" in argv:
        out = argv[argv.index("--out") + 1]
    main(os.path.abspath(out))
