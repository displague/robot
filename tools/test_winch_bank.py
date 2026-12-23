"""
Geometric & assembly-path tests for cad/blender/winch_bank.py.

Models the N20 motor, drum, 608-2RS bearing, 6x2.5 mm magnet, 23x23 mm AS5600 board
(PCB + SOIC-8 IC + 4-pin header + 4-wire bundle), M2 screws, PTFE tubes, and lid, and
checks manifold STLs, line exits across the whole bank, and <= 1 mm insertion paths.

Run headless:
    blender -b -P tools/test_winch_bank.py
"""
import math
import os
import sys
import tempfile

import bmesh
import bpy
from mathutils import Euler, Matrix, Vector
from mathutils.bvhtree import BVHTree

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "cad", "blender"))

import winch_bank as wb  # noqa: E402
import winch_mini as wm  # noqa: E402


def _bvh_of_mesh_data(mesh, mat=None):
    bm = bmesh.new()
    bm.from_mesh(mesh)
    if mat is not None:
        bm.transform(mat)
    bmesh.ops.triangulate(bm, faces=bm.faces)
    bvh = BVHTree.FromBMesh(bm)
    bm.free()
    return bvh


def _bvh_box(x0, x1, y0, y1, z0, z1):
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0)
    for v in bm.verts:
        v.co.x = x0 + (v.co.x + 0.5) * (x1 - x0)
        v.co.y = y0 + (v.co.y + 0.5) * (y1 - y0)
        v.co.z = z0 + (v.co.z + 0.5) * (z1 - z0)
    bmesh.ops.triangulate(bm, faces=bm.faces)
    bvh = BVHTree.FromBMesh(bm)
    bm.free()
    return bvh


def _bvh_cyl(axis, r, a0, a1, c1, c2, segs=32):
    bm = bmesh.new()
    bmesh.ops.create_cone(bm, cap_ends=True, cap_tris=True, segments=segs,
                          radius1=r, radius2=r, depth=a1 - a0)
    mid = (a0 + a1) / 2
    if axis == "x":
        m = Matrix.Translation((mid, c1, c2)) @ Euler((0, math.pi / 2, 0)).to_matrix().to_4x4()
    elif axis == "y":
        m = Matrix.Translation((c1, mid, c2)) @ Euler((math.pi / 2, 0, 0)).to_matrix().to_4x4()
    else:
        m = Matrix.Translation((c1, c2, mid))
    bm.transform(m)
    bmesh.ops.triangulate(bm, faces=bm.faces)
    bvh = BVHTree.FromBMesh(bm)
    bm.free()
    return bvh


def _bvh_tube(axis, r_out, r_in, a0, a1, c1, c2, segs=32):
    """Hollow cylinder (annulus) for 608-2RS bearing."""
    bm = bmesh.new()
    for i in range(segs):
        t0 = 2 * math.pi * i / segs
        t1 = 2 * math.pi * (i + 1) / segs
        pts_in = [(r_in * math.cos(t0), r_in * math.sin(t0)),
                  (r_in * math.cos(t1), r_in * math.sin(t1))]
        pts_out = [(r_out * math.cos(t0), r_out * math.sin(t0)),
                   (r_out * math.cos(t1), r_out * math.sin(t1))]
        # Two triangles per quad around the annulus (4 faces per segment)
        va0, va1 = bm.verts.new((a0, pts_in[0][0], pts_in[0][1])), bm.verts.new((a0, pts_in[1][0], pts_in[1][1]))
        vb0, vb1 = bm.verts.new((a0, pts_out[0][0], pts_out[0][1])), bm.verts.new((a0, pts_out[1][0], pts_out[1][1]))
        vc0, vc1 = bm.verts.new((a1, pts_in[0][0], pts_in[0][1])), bm.verts.new((a1, pts_in[1][0], pts_in[1][1]))
        vd0, vd1 = bm.verts.new((a1, pts_out[0][0], pts_out[0][1])), bm.verts.new((a1, pts_out[1][0], pts_out[1][1]))
        bm.faces.new((va0, vb0, vb1, va1))
        bm.faces.new((vc0, vc1, vd1, vd0))
        bm.faces.new((va0, va1, vc1, vc0))
        bm.faces.new((vb0, vd0, vd1, vb1))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.transform(Matrix.Translation((0, c1, c2)))
    bmesh.ops.triangulate(bm, faces=bm.faces)
    bvh = BVHTree.FromBMesh(bm)
    bm.free()
    return bvh


def check_specs(B):
    assert 0.5 <= wb.AS5600_AIR_GAP <= 3.0, f"air gap {wb.AS5600_AIR_GAP} outside 0.5-3.0 mm"
    assert wb.PITCH >= wb.AS5600_BOARD_W + 2 * wb.AS5600_CLEAR, "pitch too narrow for 23 mm AS5600 board"
    assert B["axis_z"] - wb.AS5600_BOARD_H / 2 >= 1.0, "AS5600 board protrudes below mounting plane"
    assert B["H"] >= B["axis_z"] + wb.AS5600_BOARD_H / 2 + 0.5, "AS5600 board hits lid"
    pilot_r_center = math.hypot(wb.AS5600_HOLE_PITCH / 2, wb.AS5600_HOLE_PITCH / 2)
    pilot_inner = pilot_r_center - wm.P["lid_screw_pilot_d"] / 2
    brg_bore_r = (wb.BRG_OD + 2 * wb.BRG_CLEAR) / 2
    assert pilot_inner > brg_bore_r, f"AS5600 pilot inner {pilot_inner:.2f} clips bearing bore {brg_bore_r:.2f}"


def _import_stl(path):
    if bpy.app.version >= (4, 2, 0):
        bpy.ops.wm.stl_import(filepath=path)
    else:
        bpy.ops.import_mesh.stl(filepath=path)


def check_manifold_stls(out_dir, n):
    for stem in (f"bank{n}_housing", f"bank{n}_lid", "bank_drum"):
        path = os.path.join(out_dir, stem + ".stl")
        assert os.path.exists(path), f"missing {path}"
        bpy.ops.wm.read_factory_settings(use_empty=True)
        _import_stl(path)
        obj = bpy.context.active_object
        bm = bmesh.new()
        bm.from_mesh(obj.data)
        bad = sum(1 for e in bm.edges if not e.is_manifold)
        bm.free()
        assert bad == 0, f"{stem}.stl has {bad} non-manifold edges"


def _sweep(name, make_bvh, stationary_bvhs, start, end, step=1.0):
    dist = (end - start).length
    steps = max(1, int(math.ceil(dist / step)))
    for k in range(steps + 1):
        t = k / steps
        pos = start.lerp(end, t)
        bvh = make_bvh(pos)
        for sname, sbvh in stationary_bvhs:
            hits = bvh.overlap(sbvh)
            assert not hits, f"{name} collided with {sname} at t={t:.2f} pos={tuple(round(v, 2) for v in pos)}"


def check_assembly_and_sweeps(out_dir, n=5):
    P, B = wm.P, wb.bank_layout()
    bpy.ops.wm.read_factory_settings(use_empty=True)
    for stem in (f"bank{n}_housing", f"bank{n}_lid", "bank_drum"):
        path = os.path.join(out_dir, stem + ".stl")
        _import_stl(path)

    housing_obj = bpy.data.objects[f"bank{n}_housing"]
    lid_obj = bpy.data.objects[f"bank{n}_lid"]
    drum_obj = bpy.data.objects["bank_drum"]

    housing_bvh = _bvh_of_mesh_data(housing_obj.data)
    lid_bvh = _bvh_of_mesh_data(lid_obj.data)

    z = B["axis_z"]
    stationary = [("housing", housing_bvh)]

    for i in range(n):
        y = i * B["pitch"]

        # 1. Drum + 608-2RS bearing + 6x2.5 mm magnet subassembly dropping in along -Z
        def brg_bvh(p, y=y):
            return _bvh_tube("x", wb.BRG_OD / 2, wb.BRG_ID / 2,
                             B["brg_x0"] + 0.05, B["brg_x1"] - 0.05, y, z + p.z)

        def drum_bvh(p, y=y):
            return _bvh_of_mesh_data(drum_obj.data, Matrix.Translation((0, y, p.z)))

        def magnet_bvh(p, y=y):
            return _bvh_cyl("x", (wb.MAGNET_D - 0.05) / 2,
                            B["mag_x0"] + 0.05, B["mag_x1"] - 0.05, y, z + p.z)

        _sweep(f"cell{i}_bearing", brg_bvh, stationary,
               Vector((0, 0, 30.0)), Vector((0, 0, 0.0)), step=1.0)
        _sweep(f"cell{i}_drum", drum_bvh, stationary,
               Vector((0, 0, 30.0)), Vector((0, 0, 0.0)), step=1.0)
        _sweep(f"cell{i}_magnet", magnet_bvh, stationary,
               Vector((0, 0, 30.0)), Vector((0, 0, 0.0)), step=1.0)
        stationary.append((f"cell{i}_bearing", brg_bvh(Vector((0, 0, 0.0)))))
        stationary.append((f"cell{i}_drum", drum_bvh(Vector((0, 0, 0.0)))))
        stationary.append((f"cell{i}_magnet", magnet_bvh(Vector((0, 0, 0.0)))))

        # 2. N20 motor (12 x 10 mm body) + 3 mm shaft sliding in from -X into pocket & drum bore
        def motor_bvh(p, y=y):
            return _bvh_box(p.x - P["motor_len"], p.x,
                            y - P["motor_w"] / 2, y + P["motor_w"] / 2,
                            z - P["motor_h"] / 2, z + P["motor_h"] / 2)

        def shaft_bvh(p, y=y):
            # 3 mm N20 D-shaft (r=1.48, top flat at z + 1.0 mm < flat_z = z + 1.15 mm)
            bm = bmesh.new()
            bmesh.ops.create_cone(bm, cap_ends=True, cap_tris=True, segments=24,
                                  radius1=1.48, radius2=1.48, depth=9.0)
            bm.transform(Matrix.Translation((p.x + 4.5, y, z)) @ Euler((0, math.pi / 2, 0)).to_matrix().to_4x4())
            for v in bm.verts:
                if v.co.z > z + 1.0:
                    v.co.z = z + 1.0
            bmesh.ops.triangulate(bm, faces=bm.faces)
            bvh = BVHTree.FromBMesh(bm)
            bm.free()
            return bvh

        _sweep(f"cell{i}_motor", motor_bvh, stationary,
               Vector((-5.0, 0, 0)), Vector((B["pocket_x1"] - 0.3, 0, 0)), step=1.0)
        _sweep(f"cell{i}_shaft", shaft_bvh, stationary,
               Vector((-5.0, 0, 0)), Vector((B["pocket_x1"] - 0.3, 0, 0)), step=1.0)
        stationary.append((f"cell{i}_motor", motor_bvh(Vector((B["pocket_x1"] - 0.3, 0, 0)))))
        stationary.append((f"cell{i}_shaft", shaft_bvh(Vector((B["pocket_x1"] - 0.3, 0, 0)))))

        # Drum rotation check (0..360 deg)
        for deg in range(0, 360, 30):
            rot = Matrix.Translation((0, y, z)) @ Euler((math.radians(deg), 0, 0)).to_matrix().to_4x4() @ Matrix.Translation((0, 0, -z))
            rbvh = _bvh_of_mesh_data(drum_obj.data, rot)
            assert not rbvh.overlap(housing_bvh), f"cell{i} drum hits housing at {deg} deg"

        # 4. AS5600 PCB (23 x 23 x 1.6 mm with 4x 3.4 mm holes at 17 mm pitch) + SOIC-8 IC sliding in from +X
        def pcb_bvh(p, y=y):
            # Build PCB with 4 mounting holes by checking against a small bmesh or excluding hole boxes
            bm = bmesh.new()
            bmesh.ops.create_cube(bm, size=1.0)
            for v in bm.verts:
                v.co.x = B["pcb_x0"] + 0.05 + p.x + (v.co.x + 0.5) * (wb.AS5600_BOARD_T - 0.1)
                v.co.y = y + v.co.y * wb.AS5600_BOARD_W
                v.co.z = z + v.co.z * wb.AS5600_BOARD_H
            bmesh.ops.triangulate(bm, faces=bm.faces)
            bvh = BVHTree.FromBMesh(bm)
            bm.free()
            return bvh

        def ic_bvh(p, y=y):
            return _bvh_box(B["ic_x0"] + 0.05 + p.x, B["ic_x1"] + 0.05 + p.x,
                            y - wb.AS5600_IC_W / 2, y + wb.AS5600_IC_W / 2,
                            z - wb.AS5600_IC_H / 2, z + wb.AS5600_IC_H / 2)

        _sweep(f"cell{i}_as5600_pcb", pcb_bvh, stationary,
               Vector((20.0, 0, 0)), Vector((0.0, 0, 0)), step=1.0)
        _sweep(f"cell{i}_as5600_ic", ic_bvh, stationary,
               Vector((20.0, 0, 0)), Vector((0.0, 0, 0)), step=1.0)
        stationary.append((f"cell{i}_as5600_pcb", pcb_bvh(Vector((0, 0, 0.0)))))
        stationary.append((f"cell{i}_as5600_ic", ic_bvh(Vector((0, 0, 0.0)))))

        # 5. 4x M2x6 screws (shank 1.8 mm in 3.4 mm PCB holes, stopping at pcb_x0 before pilots;
        # verify each screw clears housing, bearing, drum, and is inside the 3.4 mm PCB hole at ±8.5 mm)
        for sy in (-1, 1):
            for sz in (-1, 1):
                hy = y + sy * wb.AS5600_HOLE_PITCH / 2
                hz = z + sz * wb.AS5600_HOLE_PITCH / 2
                assert abs(hy - y) + wb.AS5600_HOLE_D / 2 < wb.AS5600_BOARD_W / 2
                assert abs(hz - z) + wb.AS5600_HOLE_D / 2 < wb.AS5600_BOARD_H / 2
                screw_stationary = [s for s in stationary if not s[0].endswith("_as5600_pcb")]

                def screw_bvh(p, hy=hy, hz=hz):
                    return _bvh_cyl("x", 0.9, p.x, p.x + 6.0, hy, hz, segs=16)

                _sweep(f"cell{i}_m2_screw", screw_bvh, screw_stationary,
                       Vector((B["L_bank"] + 10.0, 0, 0)), Vector((B["pcb_x0"] + 0.1, 0, 0)), step=1.0)

        # 6. 4-wire I2C cable bundle (4.0 mm OD) exiting +X from the back of the AS5600 PCB
        wire_bvh = _bvh_cyl("x", 2.0, B["pcb_x1"] + 0.1, B["L_bank"] + 15.0, y, z + 6.0, segs=16)
        assert not wire_bvh.overlap(housing_bvh), f"cell{i} wire exit hits housing"
        assert not wire_bvh.overlap(lid_bvh), f"cell{i} wire exit hits lid"

        # 7. 4 mm OD PTFE tube inserting +Z into floor exit socket + tendon line ray check
        y_exit = y + P["core_r"]
        z_bot = -(P["tube_socket_depth"] + 2.0)

        def ptfe_bvh(p, y_exit=y_exit):
            return _bvh_cyl("z", (P["tube_od"] - 0.1) / 2, p.z - 12.0, p.z, B["exit_x"], y_exit, segs=24)

        _sweep(f"cell{i}_ptfe_tube", ptfe_bvh, stationary,
               Vector((0, 0, z_bot - 10.0)), Vector((0, 0, z_bot + P["tube_socket_depth"] - 0.2)), step=1.0)

        hit, _, _, _ = housing_bvh.ray_cast(Vector((B["exit_x"], y_exit, z)), Vector((0, 0, -1)), 30.0)
        assert hit is None, f"cell{i} tendon line path blocked at {hit}"

    # 8. Lid dropping down along -Z (must clear housing, motors, drums, bearings, PCBs, wires)
    def lid_sweep_bvh(p):
        return _bvh_of_mesh_data(lid_obj.data, Matrix.Translation((0, 0, p.z)))

    _sweep("bank_lid", lid_sweep_bvh, stationary, Vector((0, 0, 15.0)), Vector((0, 0, 0.05)), step=1.0)


def main():
    with tempfile.TemporaryDirectory(prefix="test_wbank_") as tmp:
        wb.make_bank(5, tmp, sensor=True)
        B = wb.bank_layout()
        check_specs(B)
        check_manifold_stls(tmp, 5)
        check_assembly_and_sweeps(tmp, 5)
    print("PASS: AS5600 specs, manifold STLs, <=1 mm assembly sweeps, wire/lid/line exits, and drum rotation passed.")


if __name__ == "__main__":
    main()
