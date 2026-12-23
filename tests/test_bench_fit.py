"""Unit tests for tools/bench_fit.py and ROBOT_BENCH in tools/export_mjcf.py.

All logs are synthetic, generated into pytest's temporary directory (tmp_path),
and never committed. No real bench measurements exist yet.
"""
from __future__ import annotations

import csv
import json
import math
import os
import subprocess
import sys

import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))

import bench_fit as bf  # noqa: E402

COLS = list(bf.EXPECTED_COLS) + ["raw_hx711_counts", "extra_adc"]


def _write_synthetic_log(tmp_path, name: str, meta: dict, rows: list[dict], seed: int = 0):
    csv_path = tmp_path / f"{name}.csv"
    json_path = tmp_path / f"{name}.json"
    meta_full = {
        "notes": "SYNTHETIC test log",
        **meta,
    }
    json_path.write_text(json.dumps(meta_full, indent=2))
    with open(csv_path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=COLS)
        w.writeheader()
        for idx, r in enumerate(rows):
            out = {c: "" for c in COLS}
            out.update(r)
            out["raw_hx711_counts"] = str(1000 + idx)
            out["extra_adc"] = "42"
            w.writerow(out)
    return str(csv_path)


def test_t1_recovers_r_kt_noload_and_stall_with_noise_and_empty_cells(tmp_path):
    rng = np.random.default_rng(1)
    true_r = 0.21
    true_kt = 0.0094
    true_i0 = 1.3
    ratio = 40.0

    # T1.R: locked rotor at low V, with empty cells and noise
    r_rows = []
    for k in range(30):
        i_val = 4.0 + 0.1 * (k % 3)
        v_val = i_val * true_r + rng.normal(0, 0.005)
        r_rows.append({"t_s": k * 0.05, "v_bus_v": v_val, "duty": 1.0, "i_a": i_val})
    r_rows[5]["i_a"] = ""  # empty cell must be ignored cleanly
    _write_synthetic_log(tmp_path, "T1.R-20261223-01", {"test": "T1.R", "geometry": {"ratio": ratio}}, r_rows)

    # T1.Kv: free-running at 8 V and 12 V
    for idx, v_bus in enumerate((8.0, 12.0), start=1):
        omega_m = (v_bus - true_i0 * true_r) / true_kt
        kv_rows = []
        for k in range(40):
            t = k * 0.01
            kv_rows.append({
                "t_s": t,
                "v_bus_v": v_bus,
                "duty": "",  # empty duty -> use v_bus_v directly
                "i_a": true_i0 + rng.normal(0, 0.02),
                "enc_motor_rad": omega_m * t + rng.normal(0, 0.002),
            })
        _write_synthetic_log(
            tmp_path,
            f"T1.Kv-20261223-0{idx}",
            {"test": "T1.Kv", "geometry": {"ratio": ratio}, "load": {"mass_g": 355.0}},
            kv_rows,
        )

    runs = bf.load_logs(str(tmp_path))
    res = bf.fit_t1(runs)
    assert res["motor_r_ohm"]["mean"] == pytest.approx(true_r, abs=0.01)
    assert res["motor_kt_nm_per_a"]["mean"] == pytest.approx(true_kt, abs=0.0005)
    assert res["stall_current_a"]["mean"] == pytest.approx(12.0 / true_r, rel=0.05)
    expected_rpm = ((12.0 - true_i0 * true_r) / true_kt) * 60.0 / (2 * math.pi) / ratio
    assert res["noload_rpm"]["mean"] == pytest.approx(expected_rpm, rel=0.03)
    assert res["mass_g"]["mean"] == pytest.approx(355.0, abs=1e-6)
    assert res["motor_r_ohm"]["n"] == 1
    assert res["motor_kt_nm_per_a"]["n"] == 2


def test_t2_recovers_forward_moving_and_backdriven_eta(tmp_path):
    rng = np.random.default_rng(2)
    kt = 0.0095
    r_ohm = 0.18
    i0 = 1.2
    ratio = 40.0
    drum_r_mm = 15.0
    true_eta_fwd = 0.52
    true_eta_mov = 0.49
    true_eta_back = 0.35

    fwd_rows = []
    for k in range(25):
        i_a = 6.0 + 2.0 * (k % 3)
        f_n = (true_eta_fwd * ratio * kt * (i_a - i0)) / (drum_r_mm / 1000.0) + rng.normal(0, 0.5)
        fwd_rows.append({"t_s": k * 0.05, "i_a": i_a, "f1_n": f_n})
    _write_synthetic_log(
        tmp_path,
        "T2.forward-20261223-01",
        {"test": "T2.forward", "geometry": {"ratio": ratio, "drum_r_mm": drum_r_mm}},
        fwd_rows,
    )

    mov_rows = []
    v_line = 0.25  # m/s
    w_drum = v_line / (drum_r_mm / 1000.0)
    f_lift = 140.0
    i_mov = 9.0
    v_bus = (f_lift * v_line / true_eta_mov + (i_mov ** 2) * r_ohm) / i_mov
    for k in range(40):
        t = k * 0.02
        mov_rows.append({
            "t_s": t,
            "v_bus_v": v_bus,
            "duty": 1.0,
            "i_a": i_mov + rng.normal(0, 0.03),
            "enc_drum_rad": w_drum * t + rng.normal(0, 0.0005),
            "f1_n": f_lift + rng.normal(0, 0.4),
        })
    _write_synthetic_log(
        tmp_path,
        "T2.moving-20261223-01",
        {"test": "T2.moving", "geometry": {"ratio": ratio, "drum_r_mm": drum_r_mm}},
        mov_rows,
    )

    back_rows = []
    f_back = 180.0
    t_out = f_back * (drum_r_mm / 1000.0)
    i_back = (true_eta_back * t_out) / (ratio * kt)
    for k in range(20):
        back_rows.append({"t_s": k * 0.05, "f1_n": f_back + rng.normal(0, 0.3), "i_a": i_back})
    _write_synthetic_log(
        tmp_path,
        "T2.back-20261223-01",
        {"test": "T2.back", "geometry": {"ratio": ratio, "drum_r_mm": drum_r_mm}},
        back_rows,
    )

    res = bf.fit_t2(bf.load_logs(str(tmp_path)), kt=kt, r_ohm=r_ohm, i0=i0)
    assert res["eta_forward"]["mean"] == pytest.approx(true_eta_fwd, abs=0.02)
    assert res["eta_moving"]["mean"] == pytest.approx(true_eta_mov, abs=0.02)
    assert res["eta_backdriven"]["mean"] == pytest.approx(true_eta_back, abs=0.02)
    assert res["eta"]["mean"] == pytest.approx(true_eta_mov, abs=0.02)


def test_t3_clutch_sweep_static_dynamic_and_curve(tmp_path):
    for idx, (preload, f_stat, f_dyn) in enumerate([(1.0, 120.0, 95.0), (2.0, 220.0, 175.0)], start=1):
        rows = []
        for k in range(30):
            t = k * 0.05
            if k < 15:
                rows.append({"t_s": t, "enc_drum_rad": 0.0, "f1_n": f_stat * (k + 1) / 15.0})
            else:
                rows.append({"t_s": t, "enc_drum_rad": 0.5 * (t - 0.75), "f1_n": f_dyn})
        _write_synthetic_log(
            tmp_path,
            f"T3-20261223-0{idx}",
            {"test": "T3", "setting": {"preload": preload}},
            rows,
        )
    res = bf.fit_t3(bf.load_logs(str(tmp_path)))
    assert res["static_slip_n"]["mean"] == pytest.approx(170.0, abs=2.0)
    assert res["dynamic_slip_n"]["mean"] == pytest.approx(135.0, abs=2.0)
    assert res["preload_curve"]["slope_n_per_unit"] == pytest.approx(100.0, abs=2.0)


def test_t4_torque_speed_intercepts_and_walking_points(tmp_path):
    drum_r_mm = 15.0
    v_noload = 480.0  # mm/s
    f_stall = 800.0  # N
    for idx, force in enumerate((0.0, 100.0, 200.0, 300.0), start=1):
        v = v_noload * (1.0 - force / f_stall)
        w_drum = (v / 1000.0) / (drum_r_mm / 1000.0)
        rows = [{"t_s": k * 0.02, "enc_drum_rad": w_drum * k * 0.02, "f1_n": force} for k in range(25)]
        _write_synthetic_log(
            tmp_path,
            f"T4-20261223-0{idx}",
            {"test": "T4", "geometry": {"drum_r_mm": drum_r_mm}},
            rows,
        )
    res = bf.fit_t4(bf.load_logs(str(tmp_path)))
    assert res["v_noload_mm_s"] == pytest.approx(v_noload, abs=2.0)
    assert res["stall_force_n"] == pytest.approx(f_stall, abs=5.0)
    assert res["speed_at_213n_mm_s"] == pytest.approx(v_noload * (1.0 - 213.0 / f_stall), abs=2.0)
    assert res["speed_at_210n_mm_s"] == pytest.approx(v_noload * (1.0 - 210.0 / f_stall), abs=2.0)


def test_t5_clutch_slip_torque_and_restick(tmp_path):
    drum_r_mm = 15.0
    true_f_slip = 295.0
    rows = []
    for k in range(40):
        t = k * 0.05
        if k < 15:
            rows.append({"t_s": t, "enc_drum_rad": 0.0, "f1_n": true_f_slip * k / 15.0})
        elif k < 28:
            rows.append({"t_s": t, "enc_drum_rad": 0.4 * (t - 0.75), "f1_n": true_f_slip})
        else:
            rows.append({"t_s": t, "enc_drum_rad": 0.4 * (28 * 0.05 - 0.75), "f1_n": 200.0})
    _write_synthetic_log(
        tmp_path,
        "T5-20261223-01",
        {"test": "T5", "geometry": {"drum_r_mm": drum_r_mm}},
        rows,
    )
    res = bf.fit_t5(bf.load_logs(str(tmp_path)))
    assert res["slip_force_n"]["mean"] == pytest.approx(true_f_slip, abs=1.0)
    assert res["t_clutch_nm"]["mean"] == pytest.approx(true_f_slip * 0.015, abs=0.02)
    assert res["re_stick"] is True


def test_t6_thermal_i_cont_and_cont_fraction(tmp_path):
    # Can settles at 25 + 0.5 * I^2 -> hits 80 C at sqrt(110) = 10.488 A
    # Gear settles at 25 + 0.2 * I^2 -> hits 60 C at sqrt(175) = 13.229 A -> limit is 10.488 A
    for idx, i_val in enumerate((7.0, 10.0, 14.0), start=1):
        t_can = 25.0 + 0.5 * (i_val ** 2)
        t_gear = 25.0 + 0.2 * (i_val ** 2)
        rows = [{"t_s": k * 10.0, "i_a": i_val, "temp_can_c": t_can, "temp_gear_c": t_gear} for k in range(10)]
        _write_synthetic_log(tmp_path, f"T6-20261223-0{idx}", {"test": "T6", "room_c": 25.0}, rows)
    res = bf.fit_t6(bf.load_logs(str(tmp_path)), kt=0.0095, i0=1.0, stall_torque_motor_nm=0.62)
    expected_i = math.sqrt(110.0)
    assert res["i_cont_a"]["mean"] == pytest.approx(expected_i, abs=0.1)
    assert res["cont_fraction"]["mean"] == pytest.approx(0.0095 * (expected_i - 1.0) / 0.62, abs=0.005)


def test_t7_unpowered_hold_and_creep(tmp_path):
    drum_r_mm = 15.0
    t_stall = 12.4
    bd_force = 248.0  # 248 * 0.015 = 3.72 Nm -> hold = 0.30
    bd_rows = []
    for k in range(25):
        t = k * 0.1
        moving = k >= 10
        bd_rows.append({
            "t_s": t,
            "enc_drum_rad": 0.2 * (t - 1.0) if moving else 0.0,
            "f1_n": bd_force if moving else 100.0 + 10.0 * k,
        })
    _write_synthetic_log(tmp_path, "T7-20261223-01", {"test": "T7", "geometry": {"drum_r_mm": drum_r_mm}}, bd_rows)
    hold_rows = [{"t_s": k * 10.0, "enc_drum_rad": 0.001 * k * 10.0, "f1_n": 200.0} for k in range(10)]
    _write_synthetic_log(tmp_path, "T7.hold-20261223-01", {"test": "T7.hold", "geometry": {"drum_r_mm": drum_r_mm}}, hold_rows)

    res = bf.fit_t7(bf.load_logs(str(tmp_path)), t_stall_nm=t_stall)
    assert res["hold_fraction"]["mean"] == pytest.approx(0.30, abs=0.01)
    assert res["creep_rad_per_s"]["mean"] == pytest.approx(0.001, abs=1e-4)


def test_t8_rotor_inertia_step_and_spindown(tmp_path):
    true_j = 1.4e-5
    r_ohm = 0.18
    kt = 0.0095
    tau = true_j * r_ohm / (kt ** 2)
    w_ss = 1000.0
    # Step response: integral of w_ss * (1 - exp(-t/tau))
    step_rows = []
    for k in range(200):
        t = k * 0.001
        theta = w_ss * (t + tau * (math.exp(-t / tau) - 1.0))
        step_rows.append({"t_s": t, "enc_motor_rad": theta})
    _write_synthetic_log(tmp_path, "T8.step-20261223-01", {"test": "T8.step"}, step_rows)

    res = bf.fit_t8(bf.load_logs(str(tmp_path)), r_ohm=r_ohm, kt=kt)
    assert res["rotor_j"]["mean"] == pytest.approx(true_j, rel=0.08)


def test_t9_stretch_damping_and_creep(tmp_path):
    true_ea = 12000.0
    line_len = 1.0
    drum_r_mm = 15.0
    stretch_rows = []
    for f_n in (0.0, 90.0, 180.0, 270.0, 180.0, 90.0, 0.0):
        dl = f_n * line_len / true_ea
        stretch_rows.append({"t_s": len(stretch_rows) * 1.0, "f1_n": f_n, "enc_drum_rad": dl / 0.015})
    _write_synthetic_log(
        tmp_path,
        "T9a-20261223-01",
        {"test": "T9a", "geometry": {"line_len_m": line_len, "drum_r_mm": drum_r_mm}},
        stretch_rows,
    )

    # T9b: damped sinusoid f(t) = 200 + 40 * exp(-zeta*omega_n*t) * cos(omega_d*t)
    true_bk = 0.025  # 2 * zeta / omega_n
    omega_n = 2.0 * math.pi * 5.0
    zeta = true_bk * omega_n / 2.0
    omega_d = omega_n * math.sqrt(1.0 - zeta ** 2)
    damp_rows = []
    for k in range(300):
        t = k * 0.004
        f = 200.0 + 40.0 * math.exp(-zeta * omega_n * t) * math.cos(omega_d * t)
        damp_rows.append({"t_s": t, "f1_n": f})
    _write_synthetic_log(tmp_path, "T9b-20261223-01", {"test": "T9b"}, damp_rows)

    # T9c: creep 0.25 mm/m/h
    creep_rows = [{"t_s": k * 360.0, "enc_drum_rad": (0.25 * (k * 360.0 / 3600.0) / 1000.0) / 0.015} for k in range(11)]
    _write_synthetic_log(
        tmp_path,
        "T9c-20261223-01",
        {"test": "T9c", "geometry": {"line_len_m": 1.0, "drum_r_mm": drum_r_mm}},
        creep_rows,
    )

    res = bf.fit_t9(bf.load_logs(str(tmp_path)))
    assert res["ea_n"]["mean"] == pytest.approx(true_ea, rel=0.02)
    assert res["stretch_at_quarter_break"]["mean"] == pytest.approx((890.0 / 4.0) / true_ea, rel=0.02)
    assert res["line_damping_s"]["mean"] == pytest.approx(true_bk, rel=0.08)
    assert res["creep_mm_per_m_per_h"]["mean"] == pytest.approx(0.25, abs=0.01)


def test_t10_crimp_proof_pass_fail(tmp_path):
    _write_synthetic_log(tmp_path, "T10-20261223-01", {"test": "T10", "setting": {"mark_slip_mm": 0.0}}, [{"t_s": 0.0, "f1_n": 267.0}])
    res_ok = bf.fit_t10(bf.load_logs(str(tmp_path)))
    assert res_ok["passed"] is True

    _write_synthetic_log(tmp_path, "T10-20261223-02", {"test": "T10", "setting": {"mark_slip_mm": 2.0}}, [{"t_s": 0.0, "f1_n": 267.0}])
    res_fail = bf.fit_t10(bf.load_logs(str(tmp_path)))
    assert res_fail["passed"] is False


def test_t11_capstan_mu_per_guide_and_angle(tmp_path):
    true_mu = {"alumina": 0.14, "pfa": 0.09}
    for guide, mu in true_mu.items():
        for idx, deg in enumerate((45.0, 90.0), start=1):
            phi = math.radians(deg)
            t1 = 100.0
            t2 = t1 * math.exp(mu * phi)
            # Pull both ways (f1/f2 swapped on second half)
            rows = [{"t_s": k * 0.1, "f1_n": t1 if k < 5 else t2, "f2_n": t2 if k < 5 else t1} for k in range(10)]
            _write_synthetic_log(
                tmp_path,
                f"T11.{guide}-20261223-0{idx}",
                {"test": "T11", "geometry": {"guide": guide, "wrap_deg": deg}},
                rows,
            )
    res = bf.fit_t11(bf.load_logs(str(tmp_path)))
    assert res["by_guide"]["alumina"]["mean"] == pytest.approx(0.14, abs=0.005)
    assert res["by_guide"]["pfa"]["mean"] == pytest.approx(0.09, abs=0.005)


def test_subset_missing_tests_and_export_mjcf_hooks(tmp_path):
    # Only T1.R and T5 present (many tests missing -> no error, missing fields omitted)
    _write_synthetic_log(tmp_path, "T1.R-20261223-01", {"test": "T1.R"}, [{"t_s": 0.0, "v_bus_v": 1.0, "duty": 1.0, "i_a": 5.0}])
    _write_synthetic_log(
        tmp_path,
        "T5-20261223-01",
        {"test": "T5", "geometry": {"drum_r_mm": 15.0}},
        [{"t_s": 0.0, "enc_drum_rad": 0.0, "f1_n": 250.0}, {"t_s": 0.1, "enc_drum_rad": 0.1, "f1_n": 250.0}],
    )
    out_json = tmp_path / "bench_fit.json"
    rc = bf.main(["--logs", str(tmp_path), "--out", str(out_json)])
    assert rc == 0
    fit = json.loads(out_json.read_text())
    assert fit["motors"]["775_PLAN40"]["motor_r_ohm"]["bench"] == pytest.approx(0.20, abs=1e-6)
    assert "eta" not in fit["motors"]["775_PLAN40"]
    assert fit["settings"]["t_clutch_nm"]["value"] == pytest.approx(250.0 * 0.015, abs=1e-6)

    # Verify table flags out-of-range value
    table = bf.format_table(bf.comparison_rows(fit))
    assert "motor_r_ohm" in table

    # Verify ROBOT_MOTORS=<file>:bench and ROBOT_BENCH=<file> work cleanly in export_mjcf
    fit["settings"]["stretch_at_quarter_break"] = {"value": 0.03}
    fit["settings"]["hold_fraction"] = {"value": 0.4}
    out_json.write_text(json.dumps(fit))
    env = dict(os.environ, ROBOT_MOTORS=f"{out_json}:bench", ROBOT_BENCH=str(out_json))
    p = subprocess.run(
        [
            sys.executable,
            "-c",
            "import sys; sys.path.insert(0, 'tools'); import export_mjcf as em; "
            "wp = em.winch_params('ankle', 'pitch', 'W-max'); "
            "print(wp['i_stall'], wp['t_clutch'], wp['t_hold']/wp['t_stall'], em.STRETCH_AT_QUARTER_BREAK)",
        ],
        cwd=ROOT,
        env=env,
        capture_output=True,
        text=True,
        check=True,
    )
    vals = [float(x) for x in p.stdout.strip().split()]
    assert vals[0] == pytest.approx(60.0, abs=0.1)
    assert vals[1] == pytest.approx(250.0 * 0.015, abs=0.01)
    assert vals[2] == pytest.approx(0.4, abs=1e-6)
    assert vals[3] == pytest.approx(0.03, abs=1e-6)
