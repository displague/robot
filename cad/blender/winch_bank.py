"""
winch_bank.py - a row of N W-mini winches as one printed block (a "regional winch bank", D-003).

Built from winch_mini's parameters: N open-top housings side by side along Y, one lid, N drums,
N 608-2RS tail bearings, N 6x2.5 mm diametric magnets, and N 23x23 mm AS5600 breakout seats.
The tendon exit is moved from the side wall to the FLOOR (a tangent socket boss under each drum
pointing -Z), so the sockets of a whole row point the same way and the sheaths leave the bank
as one bundle toward the limb. Two mounting tabs with M3 clearance holes on a 20 mm pitch match
the pad grids on the chain segments.

AS5600 breakout reference (Amazon B0D3WMK5MT / eBay 174320770372, ams AS5600 datasheet):
  - PCB 23.0 x 23.0 x 1.6 mm, SOIC-8 IC ~1.0 mm proud at centre
  - 4x ~3.2-3.6 mm mounting holes on a 17.0 x 17.0 mm square
  - Air gap 0.5-3.0 mm (nominal 1.5 mm from 6x2.5 mm diametric magnet face to IC face)

Run headless:
    blender -b -P cad/blender/winch_bank.py -- --out cad/out --n 5
"""
import math
import os
import sys

import bpy

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import winch_mini as wm  # noqa: E402

PAD_PITCH = 20.0

# AS5600 breakout & 608-2RS tail bearing dimensions (mm)
AS5600_BOARD_W = 23.0
AS5600_BOARD_H = 23.0
AS5600_BOARD_T = 1.6
AS5600_IC_W = 4.9
AS5600_IC_H = 3.9
AS5600_IC_T = 1.0
AS5600_HOLE_PITCH = 17.0
AS5600_HOLE_D = 3.4
AS5600_CLEAR = 0.5
AS5600_AIR_GAP = 1.5        # 0.5-3.0 mm per ams AS5600 datasheet

MAGNET_D = 6.0
MAGNET_T = 2.5
MAGNET_CLEAR = 0.2

BRG_ID = 8.0
BRG_OD = 22.0
BRG_W = 7.0
BRG_CLEAR = 0.15

PITCH = 25.4                # >= 23 + 2*0.5 + 1.4 rib; also clears 22.3 mm 608-2RS bore
END_WALL = 2.5


def bank_layout():
    """Derived coordinates for the W-mini bank with 608-2RS bearing and AS5600 sensor bay."""
    P = wm.P
    B = dict(wm.layout())
    # Raise axis_z so the 23 mm tall AS5600 board (axis_z +/- 11.5) stays above z=0
    B["axis_z"] = 12.8
    B["floor_z"] = B["axis_z"] - P["motor_clear"] - P["motor_h"] / 2          # 7.5
    B["cham_z0"] = B["axis_z"] - P["flange_r"] - P["drum_clear"]              # 7.3
    B["H"] = 25.0                                                             # clears 12.8 + 11.5 = 24.3
    # Axial (X) stations
    B["cham_x0"] = B["bulk_x1"]                                               # 28.8
    B["drum_x0"] = B["cham_x0"] + 0.7                                         # 29.5 (knot cbore room)
    B["drum_x1"] = B["drum_x0"] + B["drum_len"]                               # 37.5
    B["core_x0"] = B["drum_x0"] + P["flange_t"]
    B["core_x1"] = B["core_x0"] + P["core_w"]
    B["exit_x"] = (B["core_x0"] + B["core_x1"]) / 2
    B["cham_x1"] = B["drum_x1"] + 0.5                                         # 38.0
    B["brg_x0"] = B["cham_x1"]                                                # 38.0
    B["brg_x1"] = B["brg_x0"] + BRG_W                                         # 45.0
    B["mag_x1"] = B["brg_x1"] - 0.2                                           # 44.8 (0.2 mm axial clear to seat_x0)
    B["mag_x0"] = B["mag_x1"] - MAGNET_T                                      # 42.3
    B["ic_x0"] = B["mag_x1"] + AS5600_AIR_GAP                                 # 46.3 (1.5 mm air gap)
    B["ic_x1"] = B["ic_x0"] + AS5600_IC_T                                     # 47.5
    B["pcb_x0"] = B["ic_x1"]                                                  # 47.5
    B["pcb_x1"] = B["pcb_x0"] + AS5600_BOARD_T                                # 49.1
    B["seat_x0"] = B["brg_x1"]                                                # 45.0
    B["seat_x1"] = B["pcb_x0"]                                                # 47.5
    B["L_bank"] = 52.5                                                        # protective side cheeks past PCB
    B["pitch"] = PITCH
    B["cell_half_y"] = AS5600_BOARD_W / 2 + AS5600_CLEAR                      # 12.0
    return B


def make_cell_cutouts(bank, B, P, y_off):
    """Carve one W-mini cell (motor, drum, floor exit, 608-2RS cradle, AS5600 seat & wire exit)."""
    z = B["axis_z"]
    # Motor pocket (open -X and +Z)
    bank = wm.cut(bank, wm.box("pocket", -1, B["pocket_x1"],
                               y_off - P["motor_w"] / 2 - P["motor_clear"],
                               y_off + P["motor_w"] / 2 + P["motor_clear"],
                               B["floor_z"], B["H"] + 1))
    # Drum chamber (open +Z)
    bank = wm.cut(bank, wm.box("chamber", B["cham_x0"], B["cham_x1"],
                               y_off - B["inner_w"] / 2, y_off + B["inner_w"] / 2,
                               B["cham_z0"], B["H"] + 1))
    # Bulkhead: shaft bore + 2x M1.6 mounting holes
    bank = wm.cut(bank, wm.cyl("shaft_bore", "x", (P["shaft_d"] + 0.6) / 2,
                               B["bulk_x0"] - 1, B["bulk_x1"] + 1, y_off, z))
    for s in (-1, 1):
        bank = wm.cut(bank, wm.cyl("mount_hole", "x", P["mount_hole_d"] / 2,
                                   B["bulk_x0"] - 1, B["bulk_x1"] + 1,
                                   y_off + s * P["mount_hole_spacing"] / 2, z))
    # Floor PTFE exit boss + socket + line hole
    y_exit = y_off + P["core_r"]
    sr = (P["tube_od"] + P["tube_clear"]) / 2
    boss_r = sr + P["tube_boss_wall"]
    z_bot = -(P["tube_socket_depth"] + 2.0)
    bank = wm.join(bank, wm.cyl("boss", "z", boss_r, z_bot, 0.01, B["exit_x"], y_exit, 40))
    bank = wm.cut(bank, wm.cyl("tube_socket", "z", sr, z_bot - 1, z_bot + P["tube_socket_depth"],
                               B["exit_x"], y_exit, 41))
    bank = wm.cut(bank, wm.cyl("line_hole", "z", P["line_hole_d"] / 2,
                               z_bot + P["tube_socket_depth"] - 0.5, B["cham_z0"] + 0.5,
                               B["exit_x"], y_exit, 19))
    # 608-2RS U-shaped bearing cradle (drop-in from +Z); odd segments & -0.05 overlap into chamber
    brg_r = (BRG_OD + 2 * BRG_CLEAR) / 2
    bank = wm.cut(bank, wm.cyl("brg_cradle", "x", brg_r, B["brg_x0"] - 0.05, B["brg_x1"], y_off, z, 47))
    bank = wm.cut(bank, wm.box("brg_slot", B["brg_x0"] - 0.05, B["brg_x1"],
                               y_off - brg_r, y_off + brg_r, z - 0.05, B["H"] + 1))
    # AS5600 sensor bay: centre clearance hole through seat wall (magnet + IC), open +X & +Z behind pcb_x0
    bank = wm.cut(bank, wm.cyl("ic_window", "x", 7.0, B["seat_x0"] - 0.5, B["seat_x1"] + 0.5, y_off, z, 37))
    bank = wm.cut(bank, wm.box("sensor_bay", B["pcb_x0"], B["L_bank"] + 1,
                               y_off - B["cell_half_y"], y_off + B["cell_half_y"],
                               z - AS5600_BOARD_H / 2 - AS5600_CLEAR, B["H"] + 1))
    # 4x M2 self-tapping pilot holes (1.6 mm) at 17 x 17 mm pitch for the AS5600 PCB
    # (at r = 12.02 mm > 11.15 mm 608-2RS bore, so they clear the bearing seat)
    for sy in (-1, 1):
        for sz in (-1, 1):
            bank = wm.cut(bank, wm.cyl("as5600_pilot", "x", P["lid_screw_pilot_d"] / 2,
                                       B["seat_x0"] - 1.5, B["seat_x1"] + 0.5,
                                       y_off + sy * AS5600_HOLE_PITCH / 2,
                                       z + sz * AS5600_HOLE_PITCH / 2, 17))
    return bank


def make_bank_drum(B, P):
    """W-mini drum with -X knot counterbore and +X 608-2RS journal + 6x2.5 mm magnet pocket."""
    z = B["axis_z"]
    d = wm.cyl("bank_drum", "x", P["flange_r"], B["drum_x0"], B["drum_x0"] + P["flange_t"], 0, z)
    d = wm.join(d, wm.cyl("core", "x", P["core_r"], B["core_x0"] - 0.01, B["core_x1"] + 0.01, 0, z))
    d = wm.join(d, wm.cyl("flange2", "x", P["flange_r"], B["core_x1"], B["drum_x1"], 0, z))
    # +X 608-2RS journal (7.9 mm OD) with 0.5 mm shoulder before brg_x0
    d = wm.join(d, wm.cyl("brg_boss", "x", (BRG_ID - 0.1) / 2, B["drum_x1"] - 0.01, B["mag_x1"], 0, z, 48))
    # 6 x 2.5 mm diametric magnet pocket on the axis at +X end
    d = wm.cut(d, wm.cyl("magnet_pocket", "x", (MAGNET_D + MAGNET_CLEAR) / 2,
                         B["mag_x0"], B["mag_x1"] + 0.5, 0, z, 48))
    # D-bore from motor side through flange1 + core
    bore_r = (P["shaft_d"] + 2 * P["shaft_bore_clear"]) / 2
    d = wm.cut(d, wm.cyl("bore", "x", bore_r, B["drum_x0"] - 1, B["core_x1"], 0, z))
    flat_z = z + P["shaft_d"] / 2 - P["shaft_flat_depth"] + P["shaft_bore_clear"]
    d = wm.join(d, wm.box("flat", B["drum_x0"], B["core_x1"], -bore_r - 0.01, bore_r + 0.01, flat_z, z + bore_r + 0.01))
    # Line anchor hole + knot counterbore on -X face of flange1 (clear of D-bore and +X bearing)
    ar = 3.7
    d = wm.cut(d, wm.cyl("anchor", "x", P["anchor_hole_d"] / 2, B["drum_x0"] - 1, B["core_x0"] + 0.5, 0, z + ar))
    d = wm.cut(d, wm.cyl("cbore", "x", P["anchor_cbore_d"] / 2, B["drum_x0"] - 1, B["drum_x0"] + 0.5, 0, z + ar))
    return d


def lid_screw_positions(n, B, y0, y1):
    """(x, y) coordinates for M2 lid screws in solid housing walls."""
    P = wm.P
    pts = []
    # Front (x=1.4) and bulkhead (x=27.55) across outer walls and inter-cell walls
    ys = [y0 + P["lid_screw_inset"], y1 - P["lid_screw_inset"]]
    for i in range(n - 1):
        ys.append((i + 0.5) * B["pitch"])
    for x in (P["lid_screw_inset"], (B["bulk_x0"] + B["bulk_x1"]) / 2):
        for y in ys:
            pts.append((x, y))
    # Sensor bulkhead (x=46.25) on the two outer 2.5 mm walls
    for y in (y0 + P["lid_screw_inset"], y1 - P["lid_screw_inset"]):
        pts.append(((B["seat_x0"] + B["seat_x1"]) / 2, y))
    return pts


def make_default_housing_floor_exit(L, P):
    """Today's winch_mini housing with the PTFE socket in a boss under the floor."""
    h = wm.box("housing", 0, L["L"], -L["W"] / 2, L["W"] / 2, 0, L["H"])
    h = wm.cut(h, wm.box("pocket", -1, L["pocket_x1"], -P["motor_w"] / 2 - P["motor_clear"], P["motor_w"] / 2 + P["motor_clear"],
                         P["floor"], L["H"] + 1))
    h = wm.cut(h, wm.box("chamber", L["cham_x0"], L["cham_x1"], -L["inner_w"] / 2, L["inner_w"] / 2,
                         L["axis_z"] - P["flange_r"] - P["drum_clear"], L["H"] + 1))
    h = wm.cut(h, wm.cyl("shaft_bore", "x", (P["shaft_d"] + 0.6) / 2, L["bulk_x0"] - 1, L["bulk_x1"] + 1, 0, L["axis_z"]))
    for s in (-1, 1):
        h = wm.cut(h, wm.cyl("mount_hole", "x", P["mount_hole_d"] / 2, L["bulk_x0"] - 1, L["bulk_x1"] + 1,
                             s * P["mount_hole_spacing"] / 2, L["axis_z"]))
    h = wm.cut(h, wm.cyl("stub_bore", "x", (P["stub_d"] + 2 * P["stub_bore_clear"]) / 2, L["cham_x1"] - 0.5,
                         L["cham_x1"] + P["stub_len"] + 0.5, 0, L["axis_z"]))
    y_exit = P["core_r"]
    sr = (P["tube_od"] + P["tube_clear"]) / 2
    boss_r = sr + P["tube_boss_wall"]
    z_bot = -(P["tube_socket_depth"] + 2.0)
    h = wm.join(h, wm.cyl("boss", "z", boss_r, z_bot, 0.01, L["exit_x"], y_exit, 40))
    h = wm.cut(h, wm.cyl("tube_socket", "z", sr, z_bot - 1, z_bot + P["tube_socket_depth"], L["exit_x"], y_exit, 41))
    h = wm.cut(h, wm.cyl("line_hole", "z", P["line_hole_d"] / 2, z_bot + P["tube_socket_depth"] - 0.5,
                         L["axis_z"] - P["flange_r"], L["exit_x"], y_exit, 19))
    for x in (P["lid_screw_inset"], L["L"] - P["lid_screw_inset"]):
        for y in (-L["W"] / 2 + P["lid_screw_inset"], L["W"] / 2 - P["lid_screw_inset"]):
            h = wm.cut(h, wm.cyl("pilot", "z", P["lid_screw_pilot_d"] / 2, L["H"] - P["lid_screw_depth"], L["H"] + 1, x, y, 17))
    return h


def make_default_bank(n, out_dir):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    P, L = wm.P, wm.layout()
    pitch = L["W"] - P["wall"] + 0.3
    span = pitch * (n - 1) + L["W"]
    bank = None
    for i in range(n):
        h = make_default_housing_floor_exit(L, P)
        h.location.y = i * pitch
        wm._activate(h)
        bpy.ops.object.transform_apply(location=True)
        bank = h if bank is None else wm.join(bank, h)
    bank.name = "bank%d_housing" % n
    y0, y1 = -L["W"] / 2, -L["W"] / 2 + span
    for ys, sgn in ((y0, -1), (y1, 1)):
        tab = wm.box("tab", 4.0, L["L"] - 4.0, ys - 12.0 if sgn < 0 else ys - 0.01, ys + 0.01 if sgn < 0 else ys + 12.0, 0.02, 3.0)
        bank = wm.join(bank, tab)
        for x in (L["L"] / 2 - PAD_PITCH / 2, L["L"] / 2 + PAD_PITCH / 2):
            bank = wm.cut(bank, wm.cyl("m3", "z", 1.7, -1, 4, x, ys + sgn * 6.0, 19))
    lid = wm.box("bank%d_lid" % n, 0, L["L"], y0, y1, L["H"], L["H"] + P["lid_t"])
    for i in range(n):
        for x in (P["lid_screw_inset"], L["L"] - P["lid_screw_inset"]):
            for yy in (-L["W"] / 2 + P["lid_screw_inset"], L["W"] / 2 - P["lid_screw_inset"]):
                lid = wm.cut(lid, wm.cyl("clear", "z", P["lid_screw_clear_d"] / 2, L["H"] - 1, L["H"] + P["lid_t"] + 1,
                                         x, yy + i * pitch, 17))
    drum = wm.make_drum(L)
    drum.name = "bank_drum"
    os.makedirs(out_dir, exist_ok=True)
    print("\nW-mini bank x%d: %.1f x %.1f x %.1f mm (L x W x H) + lid %.0f, floor sockets on a %.1f mm pitch, tabs on %.0f mm holes" %
          (n, L["L"], span + 24, L["H"], P["lid_t"], pitch, PAD_PITCH))
    for o in (bank, lid, drum):
        v = wm.volume_mm3(o)
        path = os.path.join(out_dir, o.name + ".stl")
        wm._activate(o)
        if bpy.app.version >= (4, 2, 0):
            bpy.ops.wm.stl_export(filepath=path, export_selected_objects=True, apply_modifiers=True)
        else:
            bpy.ops.export_mesh.stl(filepath=path, use_selection=True)
        print("  %-18s volume %7.0f mm^3  (~%.0f g solid PETG) -> %s" % (o.name, v, v * 1.27e-3, path))


def make_bank(n, out_dir, sensor=False):
    if not sensor:
        return make_default_bank(n, out_dir)
    bpy.ops.wm.read_factory_settings(use_empty=True)
    P, B = wm.P, bank_layout()
    y0 = -B["cell_half_y"] - END_WALL
    y1 = (n - 1) * B["pitch"] + B["cell_half_y"] + END_WALL
    span = y1 - y0

    bank = wm.box("bank%d_housing" % n, 0, B["L_bank"], y0, y1, 0, B["H"])
    for i in range(n):
        bank = make_cell_cutouts(bank, B, P, i * B["pitch"])

    # Mounting tabs at both ends of the row, M3 clearance holes on the 20 mm pad pitch
    for ys, sgn in ((y0, -1), (y1, 1)):
        tab_y0 = ys - 12.0 if sgn < 0 else ys - 0.01
        tab_y1 = ys + 0.01 if sgn < 0 else ys + 12.0
        tab = wm.box("tab", 4.0, B["L_bank"] - 4.0, tab_y0, tab_y1, 0.02, 3.0)
        bank = wm.join(bank, tab)
        for x in (B["L_bank"] / 2 - PAD_PITCH / 2, B["L_bank"] / 2 + PAD_PITCH / 2):
            bank = wm.cut(bank, wm.cyl("m3", "z", 1.7, -1, 4, x, ys + sgn * 6.0, 19))

    for x, y in lid_screw_positions(n, B, y0, y1):
        bank = wm.cut(bank, wm.cyl("pilot", "z", P["lid_screw_pilot_d"] / 2,
                                   B["H"] - P["lid_screw_depth"], B["H"] + 1, x, y, 19))

    # Lid: flat top plate + downward bearing-retention saddles over each 608-2RS
    lid = wm.box("bank%d_lid" % n, 0, B["L_bank"], y0, y1, B["H"], B["H"] + P["lid_t"])
    brg_top = B["axis_z"] + BRG_OD / 2 + BRG_CLEAR
    for i in range(n):
        saddle = wm.box("saddle", B["brg_x0"] + 0.3, B["brg_x1"] - 0.3,
                        i * B["pitch"] - 6.0, i * B["pitch"] + 6.0, brg_top, B["H"] + 0.5)
        lid = wm.join(lid, saddle)
    for x, y in lid_screw_positions(n, B, y0, y1):
        c = wm.cyl("clear", "z", P["lid_screw_clear_d"] / 2,
                   B["H"] - 1, B["H"] + P["lid_t"] + 1, x, y, 21)
        c.rotation_euler.z = 0.13
        wm._activate(c)
        bpy.ops.object.transform_apply(rotation=True)
        lid = wm.cut(lid, c)

    drum = make_bank_drum(B, P)

    os.makedirs(out_dir, exist_ok=True)
    print("\nW-mini bank x%d: %.1f x %.1f x %.1f mm (L x W x H) + lid %.0f, pitch %.1f mm, tabs on %.0f mm holes" %
          (n, B["L_bank"], span + 24, B["H"], P["lid_t"], B["pitch"], PAD_PITCH))
    for o in (bank, lid, drum):
        v = wm.volume_mm3(o)
        path = os.path.join(out_dir, o.name + ".stl")
        wm._activate(o)
        if bpy.app.version >= (4, 2, 0):
            bpy.ops.wm.stl_export(filepath=path, export_selected_objects=True, apply_modifiers=True)
        else:
            bpy.ops.export_mesh.stl(filepath=path, use_selection=True)
        print("  %-18s volume %7.0f mm^3  (~%.0f g solid PETG) -> %s" % (o.name, v, v * 1.27e-3, path))


def main(out_dir, n=5, sensor=False):
    make_bank(int(n), out_dir, sensor=sensor)


if __name__ == "__main__":
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    out = argv[argv.index("--out") + 1] if "--out" in argv else "cad/out"
    n = int(argv[argv.index("--n") + 1]) if "--n" in argv else 5
    main(os.path.abspath(out), n, sensor=("--sensor" in argv))
