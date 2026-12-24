"""Unit tests for tools/wind_cfd.py STL export, frontal area, case builder, and force parser."""
from pathlib import Path
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parent))
import wind_cfd as wc


def test_cube_stl_area():
    with tempfile.TemporaryDirectory() as tmp:
        area = wc.write_cube_stl(Path(tmp) / "cube.stl", size=0.5)
        assert abs(area - 0.25) < 1e-9


def test_robot_stl_excludes_props_and_measures_projected_area():
    with tempfile.TemporaryDirectory() as tmp:
        head_stl = Path(tmp) / "head.stl"
        side_stl = Path(tmp) / "side.stl"
        head_area, head_z = wc.write_robot_stl(head_stl, yaw_deg=0.0)
        side_area, side_z = wc.write_robot_stl(side_stl, yaw_deg=90.0)
        assert 1.65 <= head_z[1] <= 1.85
        assert abs(head_z[0]) < 1e-9
        assert abs(side_z[1] - head_z[1]) < 1e-6
        assert abs(head_area - 0.4721) < 0.005
        assert abs(side_area - 0.2100) < 0.005
        # Verify headwind (yaw=0) faces -X (toes extend further toward -X than +X)
        xs = [float(line.split()[1]) for line in head_stl.read_text().splitlines() if line.strip().startswith("vertex")]
        assert abs(min(xs)) > abs(max(xs))

        # Verify sidewind (yaw=90) hits right side (-X) while left side (+X) is downstream
        import mujoco
        m = mujoco.MjModel.from_xml_path(str(wc.REPO / "sim/robot.xml"))
        d = mujoco.MjData(m)
        mujoco.mj_resetData(m, d)
        mujoco.mj_forward(m, d)
        left_hand_x = float(d.xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "hand.L")][0])
        assert left_hand_x > 0.15  # +X in MuJoCo; unrotated at yaw=90 puts hand.L downstream (+X)


def test_build_case_and_parse_forces():
    with tempfile.TemporaryDirectory() as tmp:
        tmp_path = Path(tmp)
        stl = tmp_path / "cube.stl"
        area = wc.write_cube_stl(stl, size=0.5)
        cdir = tmp_path / "case"
        wc.build_case(cdir, stl, speed=7.0, ground_slip=True, base_cell=0.28)
        assert (cdir / "system/controlDict").exists()
        assert (cdir / "constant/triSurface/body.stl").exists()
        fdir = cdir / "postProcessing/forces/0"
        fdir.mkdir(parents=True)
        (fdir / "force.dat").write_text("# t fx fy fz\n800 (7.778 0 0)\n", encoding="utf-8")
        (fdir / "moment.dat").write_text("# t mx my mz\n800 (0 7.778 0)\n", encoding="utf-8")
        res = wc.parse_forces(cdir, 7.0, area)
        assert res["iters"] == 800
        assert abs(res["cd"] - 1.058) < 0.01
        assert abs(res["z_cop"] - 1.0) < 1e-6
