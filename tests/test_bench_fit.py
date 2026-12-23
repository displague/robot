"""Unit tests for tools/bench_fit.py and ROBOT_BENCH in tools/export_mjcf.py.

All logs are synthetic, built from the docs/53-bench-test-plan.md procedure
with complete sidecars, AS5600 encoder quantization (2*pi/4096), load-cell and
current noise, empty cells, and unknown columns, written into pytest's tmp_path.
No real bench measurements exist yet.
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
AS5600_STEP = 2.0 * math.pi / 4096.0


def _q_enc(rad: float) -> float:
    return round(rad / AS5600_STEP) * AS5600_STEP


def _sidecar(test: str, **overrides) -> dict:
    base = {
        "test": test,
        "date": "2026-12-23",
        "operator": "synthetic",
        "room_c": 25.0,
        "driver": "BTS7960",
        "calibration": "T0-20261223-01",
        "geometry": {
            "lever_line_mm": 150.0,
            "lever_plate_mm": 300.0,
            "drum_r_mm": 15.0,
            "ratio": 40.0,
            "line_len_m": 1.0,
            "wrap_deg": 90.0,
            "guide": "alumina",
        },
        "load": {"plates": 0, "grams": 0},
        "setting": {"preload": 1.0, "current_limit_a": 30.0},
        "notes": "SYNTHETIC test log (docs/53 procedure)",
    }
    for k, v in overrides.items():
        if isinstance(v, dict) and isinstance(base.get(k), dict):
            base[k] = {**base[k], **v}
        else:
            base[k] = v
    return base


def _write_synthetic_log(tmp_path, name: str, meta: dict, rows: list[dict]):
    csv_path = tmp_path / f"{name}.csv"
    json_path = tmp_path / f"{name}.json"
    json_path.write_text(json.dumps(meta, indent=2))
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


def test_t1_recovers_r_kt_noload_and_stall_with_quantization_and_empty_cells(tmp_path):
    rng = np.random.default_rng(1)
    true_r = 0.21
    true_kt = 0.0094
    true_i0 = 1.3
    ratio = 40.0

    # T1.R: 2 runs so std is populated, with empty cells and current/voltage noise
    for run_i in (1, 2):
        r_rows = []
        for k in range(30):
            i_val = 4.0 + 0.2 * (k % 3) + rng.normal(0, 0.03)
            v_val = i_val * true_r + rng.normal(0, 0.005)
            r_rows.append({"t_s": k * 0.05, "v_bus_v": v_val, "duty": 1.0, "i_a": i_val})
        r_rows[5]["i_a"] = ""
        _write_synthetic_log(tmp_path, f"T1.R-20261223-0{run_i}", _sidecar("T1.R"), r_rows)

    for idx, v_bus in enumerate((8.0, 12.0), start=1):
        omega_m = (v_bus - true_i0 * true_r) / true_kt
        kv_rows = []
        for k in range(40):
            t = k * 0.01
            kv_rows.append({
                "t_s": t,
                "v_bus_v": v_bus,
                "duty": "",
                "i_a": true_i0 + rng.normal(0, 0.03),
                "enc_motor_rad": _q_enc(omega_m * t + rng.normal(0, 0.001)),
            })
        _write_synthetic_log(
            tmp_path,
            f"T1.Kv-20261223-0{idx}",
            _sidecar("T1.Kv", load={"mass_g": 355.0} if idx == 1 else {}),
            kv_rows,
        )

    res = bf.fit_t1(bf.load_logs(str(tmp_path)))
    assert res["motor_r_ohm"]["mean"] == pytest.approx(true_r, abs=0.01)
    assert res["motor_r_ohm"]["std"] is not None
    assert res["motor_kt_nm_per_a"]["mean"] == pytest.approx(true_kt, abs=0.0005)
    assert res["stall_current_a"]["mean"] == pytest.approx(12.0 / true_r, rel=0.05)
    expected_rpm = ((12.0 - true_i0 * true_r) / true_kt) * 60.0 / (2 * math.pi) / ratio
    assert res["noload_rpm"]["mean"] == pytest.approx(expected_rpm, rel=0.03)
    assert res["mass_g"]["std"] is None  # n == 1 -> null, not 0.0
    assert res["stall_torque_nm"]["std"] is not None


def test_t2_forward_uses_drum_r_not_lever_line_and_separates_open_vs_shorted_backdrive(tmp_path):
    rng = np.random.default_rng(2)
    kt = 0.0095
    r_ohm = 0.18
    i0 = 1.2
    ratio = 40.0
    drum_r_mm = 15.0
    true_eta_fwd = 0.52
    true_eta_mov = 0.49
    true_eta_back_short = 0.35

    # Complete sidecar has lever_line_mm=150.0 AND drum_r_mm=15.0 -> must use drum_r_mm!
    fwd_rows = []
    for k in range(25):
        i_a = 6.0 + 2.0 * (k % 3) + rng.normal(0, 0.03)
        f_n = (true_eta_fwd * ratio * kt * (i_a - i0)) / (drum_r_mm / 1000.0) + rng.normal(0, 0.5)
        fwd_rows.append({"t_s": k * 0.05, "i_a": i_a, "f1_n": f_n})
    _write_synthetic_log(tmp_path, "T2.forward-20261223-01", _sidecar("T2.forward"), fwd_rows)

    mov_rows = []
    v_line = 0.25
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
            "enc_drum_rad": _q_enc(w_drum * t),
            "f1_n": f_lift + rng.normal(0, 0.5),
        })
    _write_synthetic_log(tmp_path, "T2.moving-20261223-01", _sidecar("T2.moving"), mov_rows)

    # Open-circuit backdrive (i_a == 0)
    open_rows = [{"t_s": k * 0.05, "f1_n": 120.0 + rng.normal(0, 0.5), "i_a": 0.0} for k in range(20)]
    _write_synthetic_log(
        tmp_path,
        "T2.back-20261223-01",
        _sidecar("T2.back", setting={"terminals": "open"}),
        open_rows,
    )

    # Shorted backdrive (i_a != 0)
    f_back = 180.0
    i_back = (true_eta_back_short * f_back * (drum_r_mm / 1000.0)) / (ratio * kt)
    short_rows = [{"t_s": k * 0.05, "f1_n": f_back + rng.normal(0, 0.5), "i_a": i_back} for k in range(20)]
    _write_synthetic_log(
        tmp_path,
        "T2.back-20261223-02",
        _sidecar("T2.back", setting={"terminals": "shorted"}),
        short_rows,
    )

    res = bf.fit_t2(bf.load_logs(str(tmp_path)), kt=kt, r_ohm=r_ohm, i0=i0)
    assert res["eta_forward"]["mean"] == pytest.approx(true_eta_fwd, abs=0.02)
    assert res["eta_moving"]["mean"] == pytest.approx(true_eta_mov, abs=0.02)
    assert res["backdrive_open_nm"]["mean"] == pytest.approx(120.0 * 0.015, abs=0.05)
    assert res["eta_backdriven_shorted"]["mean"] == pytest.approx(true_eta_back_short, abs=0.02)


def test_t3_static_slip_ignores_as5600_quantization_noise(tmp_path):
    rng = np.random.default_rng(3)
    for idx, (preload, f_stat, f_dyn) in enumerate([(1.0, 120.0, 95.0), (2.0, 220.0, 175.0)], start=1):
        rows = []
        for k in range(40):
            t = k * 0.02  # 50 Hz: 1 AS5600 count / 0.02 s = 0.077 rad/s > 0.05!
            if k < 20:
                drum_ang = rng.choice([-AS5600_STEP, 0.0, AS5600_STEP])
                f_val = f_stat * (k + 1) / 20.0 + rng.normal(0, 0.5)
            else:
                drum_ang = _q_enc(0.5 * (t - 0.38))
                f_val = f_dyn + rng.normal(0, 0.5)
            rows.append({
                "t_s": t,
                "enc_lever_rad": 0.0,
                "enc_drum_rad": drum_ang,
                "f1_n": f_val,
            })
        _write_synthetic_log(tmp_path, f"T3-20261223-0{idx}", _sidecar("T3", setting={"preload": preload}), rows)

    res = bf.fit_t3(bf.load_logs(str(tmp_path)))
    assert res["static_slip_n"]["mean"] == pytest.approx(170.0, abs=3.0)
    assert res["dynamic_slip_n"]["mean"] == pytest.approx(135.0, abs=3.0)
    assert res["preload_curve"]["slope_n_per_unit"] == pytest.approx(100.0, abs=3.0)


def test_t4_torque_speed_intercepts_and_walking_points(tmp_path):
    drum_r_mm = 15.0
    v_noload = 480.0
    f_stall = 800.0
    for idx, force in enumerate((0.0, 100.0, 200.0, 300.0), start=1):
        v = v_noload * (1.0 - force / f_stall)
        w_drum = (v / 1000.0) / (drum_r_mm / 1000.0)
        rows = [{"t_s": k * 0.02, "enc_drum_rad": _q_enc(w_drum * k * 0.02), "f1_n": force} for k in range(30)]
        _write_synthetic_log(tmp_path, f"T4-20261223-0{idx}", _sidecar("T4"), rows)
    res = bf.fit_t4(bf.load_logs(str(tmp_path)))
    assert res["v_noload_mm_s"] == pytest.approx(v_noload, abs=3.0)
    assert res["stall_force_n"] == pytest.approx(f_stall, abs=8.0)
    assert res["speed_at_213n_mm_s"] == pytest.approx(v_noload * (1.0 - 213.0 / f_stall), abs=3.0)
    assert res["speed_at_210n_mm_s"] == pytest.approx(v_noload * (1.0 - 210.0 / f_stall), abs=3.0)
    assert res["noload_rpm"]["std"] is not None


def test_t5_fixed_anchor_uses_gear_minus_drum_for_restick_yes_and_no(tmp_path):
    true_f_slip = 295.0
    # Case 1: re_stick = False (drum fixed on anchor; gear keeps slipping even as current ramps down)
    rows_no = []
    for k in range(50):
        t = k * 0.05
        if k < 15:
            gear_ang = 0.0
            i_a = 2.0 * k
            f1 = true_f_slip * k / 15.0
        elif k < 35:
            gear_ang = _q_enc(0.6 * (t - 0.7))
            i_a = 30.0
            f1 = true_f_slip
        else:
            gear_ang = _q_enc(0.6 * (t - 0.7))  # keeps slipping!
            i_a = 10.0
            f1 = 220.0
        rows_no.append({"t_s": t, "i_a": i_a, "enc_gear_rad": gear_ang, "enc_drum_rad": 0.0, "f1_n": f1})
    _write_synthetic_log(tmp_path, "T5-20261223-01", _sidecar("T5"), rows_no)
    res_no = bf.fit_t5(bf.load_logs(str(tmp_path)))
    assert res_no["t_clutch_nm"]["mean"] == pytest.approx(true_f_slip * 0.015, abs=0.05)
    assert res_no["re_stick"] is False

    # Case 2: re_stick = True (gear stops slipping when current drops)
    rows_yes = []
    for k in range(50):
        t = k * 0.05
        if k < 15:
            gear_ang = 0.0
            i_a = 2.0 * k
            f1 = true_f_slip * k / 15.0
        elif k < 35:
            gear_ang = _q_enc(0.6 * (t - 0.7))
            i_a = 30.0
            f1 = true_f_slip
        else:
            gear_ang = _q_enc(0.6 * (34 * 0.05 - 0.7))  # re-stuck!
            i_a = 10.0
            f1 = 220.0
        rows_yes.append({"t_s": t, "i_a": i_a, "enc_gear_rad": gear_ang, "enc_drum_rad": 0.0, "f1_n": f1})
    tmp2 = tmp_path / "yes"
    tmp2.mkdir()
    _write_synthetic_log(tmp2, "T5-20261223-01", _sidecar("T5"), rows_yes)
    res_yes = bf.fit_t5(bf.load_logs(str(tmp2)))
    assert res_yes["re_stick"] is True


def test_t6_excludes_unsettled_80c_stop_and_separates_fan_run(tmp_path):
    # Settled runs at 7 A and 10 A (can = 25 + 0.5 * I^2 -> 80 C at sqrt(110) = 10.49 A)
    for idx, i_val in enumerate((7.0, 10.0), start=1):
        t_can = 25.0 + 0.5 * (i_val ** 2)
        t_gear = 25.0 + 0.2 * (i_val ** 2)
        rows = [{"t_s": k * 30.0, "i_a": i_val, "temp_can_c": t_can, "temp_gear_c": t_gear} for k in range(15)]
        _write_synthetic_log(tmp_path, f"T6-20261223-0{idx}", _sidecar("T6"), rows)

    # Unsettled 15 A run stopped at 80 C while still rising rapidly (> 1 C in last 5 min)
    unsettled_rows = [
        {"t_s": k * 30.0, "i_a": 15.0, "temp_can_c": 25.0 + 55.0 * (k / 14.0), "temp_gear_c": 35.0}
        for k in range(15)
    ]
    _write_synthetic_log(tmp_path, "T6-20261223-03", _sidecar("T6"), unsettled_rows)

    # Fan-turning run kept separate
    fan_rows = [{"t_s": k * 30.0, "i_a": 12.0, "temp_can_c": 65.0, "temp_gear_c": 40.0} for k in range(15)]
    _write_synthetic_log(tmp_path, "T6.fan-20261223-01", _sidecar("T6", setting={"fan": True}), fan_rows)

    res = bf.fit_t6(bf.load_logs(str(tmp_path)), kt=0.0095, i0=1.0, stall_torque_motor_nm=0.62)
    expected_i = math.sqrt(110.0)
    assert res["i_cont_a"]["mean"] == pytest.approx(expected_i, abs=0.05)
    assert res["i_cont_a"]["n"] == 2
    assert res["fan_turning"] is not None

    # Only 1 settled run -> returns None, not highest current tried
    tmp_one = tmp_path / "one_settled"
    tmp_one.mkdir()
    _write_synthetic_log(
        tmp_one,
        "T6-20261223-01",
        _sidecar("T6"),
        [{"t_s": k * 30.0, "i_a": 7.0, "temp_can_c": 49.5, "temp_gear_c": 34.8} for k in range(15)],
    )
    _write_synthetic_log(tmp_one, "T6-20261223-02", _sidecar("T6"), unsettled_rows)
    res_one = bf.fit_t6(bf.load_logs(str(tmp_one)), kt=0.0095, i0=1.0, stall_torque_motor_nm=0.62)
    assert res_one["i_cont_a"] is None


def test_t7_backdrive_hold_and_lower_bound_with_creep_logs(tmp_path):
    # Case 1: back-drives at 248 N
    bd_rows = [
        {"t_s": k * 0.1, "enc_drum_rad": _q_enc(0.2 * (k * 0.1 - 1.0)) if k >= 10 else 0.0, "f1_n": 248.0 if k >= 10 else 100.0}
        for k in range(25)
    ]
    _write_synthetic_log(tmp_path, "T7-20261223-01", _sidecar("T7"), bd_rows)
    _write_synthetic_log(
        tmp_path,
        "T7.hold-20261223-01",
        _sidecar("T7.hold"),
        [{"t_s": k * 10.0, "enc_drum_rad": _q_enc(0.001 * k * 10.0), "f1_n": 200.0} for k in range(10)],
    )
    res = bf.fit_t7(bf.load_logs(str(tmp_path)), t_stall_nm=12.4)
    assert res["hold_fraction"]["mean"] == pytest.approx(0.30, abs=0.01)
    assert res["lower_bound"] is False
    assert "T7.hold-20261223-01" not in res["hold_torque_nm"]["logs"]
    assert "T7.hold-20261223-01" not in res["hold_fraction"]["logs"]
    assert "T7.hold-20261223-01" in res["creep_rad_per_s"]["logs"]

    # Case 2: never back-drives -> lower bound
    tmp_lb = tmp_path / "lb"
    tmp_lb.mkdir()
    _write_synthetic_log(
        tmp_lb,
        "T7-20261223-01",
        _sidecar("T7"),
        [{"t_s": k * 0.1, "enc_drum_rad": 0.0, "f1_n": 267.0} for k in range(20)],
    )
    res_lb = bf.fit_t7(bf.load_logs(str(tmp_lb)), t_stall_nm=12.4)
    assert res_lb["lower_bound"] is True
    assert res_lb["hold_fraction"]["lower_bound"] is True
    assert res_lb["hold_fraction"]["mean"] == pytest.approx(267.0 * 0.015 / 12.4, abs=0.01)


def test_t8_step_and_spindown_with_zero_current_uses_t1_i0(tmp_path):
    true_j = 1.4e-5
    r_ohm = 0.18
    kt = 0.0095
    i0 = 1.3
    tau = true_j * r_ohm / (kt ** 2)
    w_ss = 1000.0
    step_rows = [
        {"t_s": k * 0.001, "enc_motor_rad": _q_enc(w_ss * (k * 0.001 + tau * (math.exp(-k * 0.001 / tau) - 1.0)))}
        for k in range(200)
    ]
    _write_synthetic_log(tmp_path, "T8.step-20261223-01", _sidecar("T8.step"), step_rows)

    # Spin-down: power cut -> i_a == 0, decelerates at -i0*kt/J
    decel = (i0 * kt) / true_j
    w0 = 800.0
    spin_rows = [
        {"t_s": k * 0.002, "i_a": 0.0, "enc_motor_rad": _q_enc(w0 * (k * 0.002) - 0.5 * decel * (k * 0.002) ** 2)}
        for k in range(150)
    ]
    _write_synthetic_log(tmp_path, "T8.spindown-20261223-01", _sidecar("T8.spindown"), spin_rows)

    res = bf.fit_t8(bf.load_logs(str(tmp_path)), r_ohm=r_ohm, kt=kt, i0=i0)
    assert res["rotor_j"]["mean"] == pytest.approx(true_j, rel=0.08)
    assert res["rotor_j"]["n"] == 2


def test_t9_load_unload_cycles_noisy_damping_and_pfa_separation(tmp_path):
    rng = np.random.default_rng(9)
    true_ea_1 = 11000.0
    true_ea_5 = 12500.0
    for cyc, ea in ((1, true_ea_1), (5, true_ea_5)):
        rows = []
        forces = [0.0, 90.0, 180.0, 270.0, 180.0, 90.0, 0.0]
        for k, f_n in enumerate(forces):
            dl = f_n * 1.0 / ea
            rows.append({"t_s": float(k), "f1_n": f_n, "enc_lever_rad": _q_enc(dl / 0.15)})
        _write_synthetic_log(
            tmp_path,
            f"T9a-20261223-0{cyc}",
            _sidecar("T9a", setting={"cycle": cyc}),
            rows,
        )

    # T9b bare with 0.5 N noise
    true_bk = 0.025
    omega_n = 2.0 * math.pi * 5.0
    zeta = true_bk * omega_n / 2.0
    omega_d = omega_n * math.sqrt(1.0 - zeta ** 2)
    damp_rows = [
        {
            "t_s": k * 0.004,
            "f1_n": 200.0 + 40.0 * math.exp(-zeta * omega_n * k * 0.004) * math.cos(omega_d * k * 0.004) + rng.normal(0, 0.5),
        }
        for k in range(300)
    ]
    _write_synthetic_log(tmp_path, "T9b-20261223-01", _sidecar("T9b", geometry={"guide": "bare"}), damp_rows)

    # T9b PFA tube (higher damping 0.045 s at 2 Hz) kept apart from bare
    omega_n_pfa = 2.0 * math.pi * 2.0
    zeta_pfa = 0.045 * omega_n_pfa / 2.0
    omega_d_pfa = omega_n_pfa * math.sqrt(1.0 - zeta_pfa ** 2)
    pfa_rows = [
        {
            "t_s": k * 0.004,
            "f1_n": 200.0 + 40.0 * math.exp(-zeta_pfa * omega_n_pfa * k * 0.004) * math.cos(omega_d_pfa * k * 0.004) + rng.normal(0, 0.5),
        }
        for k in range(400)
    ]
    _write_synthetic_log(tmp_path, "T9b.pfa-20261223-01", _sidecar("T9b", geometry={"guide": "pfa"}), pfa_rows)

    # T9c creep 0.25 mm/m/h over a 10-hour overnight hold
    creep_rows = [{"t_s": k * 3600.0, "enc_lever_rad": _q_enc((0.25 * k / 1000.0) / 0.15)} for k in range(11)]
    _write_synthetic_log(tmp_path, "T9c-20261223-01", _sidecar("T9c"), creep_rows)

    res = bf.fit_t9(bf.load_logs(str(tmp_path)))
    assert res["ea_cycle1_n"]["mean"] == pytest.approx(true_ea_1, rel=0.02)
    assert res["ea_cycle5_n"]["mean"] == pytest.approx(true_ea_5, rel=0.02)
    assert res["ea_loading_n"] is not None
    assert res["ea_unloading_n"] is not None
    assert res["line_damping_bare_s"]["mean"] == pytest.approx(true_bk, rel=0.10)
    assert res["line_damping_pfa_s"]["mean"] == pytest.approx(0.045, rel=0.15)
    assert res["creep_mm_per_m_per_h"]["mean"] == pytest.approx(0.25, abs=0.02)
    fit = bf.fit_all(bf.load_logs(str(tmp_path)))
    assert fit["settings"]["line_damping_s"]["source"] == "pfa"
    assert fit["settings"]["line_damping_s"]["value"] == pytest.approx(0.045, rel=0.15)
    assert fit["settings"]["stretch_at_quarter_break"]["source"] == "cycle5"
    assert fit["settings"]["stretch_at_quarter_break"]["value"] == pytest.approx((890.0 / 4.0) / true_ea_5, rel=0.02)


def test_t10_crimp_proof_pass_fail(tmp_path):
    _write_synthetic_log(tmp_path, "T10-20261223-01", _sidecar("T10", setting={"mark_slip_mm": 0.0}), [{"t_s": 0.0, "f1_n": 267.0}])
    assert bf.fit_t10(bf.load_logs(str(tmp_path)))["passed"] is True
    _write_synthetic_log(tmp_path, "T10-20261223-02", _sidecar("T10", setting={"mark_slip_mm": 2.0}), [{"t_s": 0.0, "f1_n": 267.0}])
    assert bf.fit_t10(bf.load_logs(str(tmp_path)))["passed"] is False


def test_t11_capstan_mu_per_guide_and_angle(tmp_path):
    true_mu = {"alumina": 0.14, "pfa": 0.09}
    for guide, mu in true_mu.items():
        for idx, deg in enumerate((45.0, 90.0), start=1):
            phi = math.radians(deg)
            t1 = 100.0
            t2 = t1 * math.exp(mu * phi)
            rows = [{"t_s": k * 0.1, "f1_n": t1 if k < 5 else t2, "f2_n": t2 if k < 5 else t1} for k in range(10)]
            _write_synthetic_log(
                tmp_path,
                f"T11.{guide}-20261223-0{idx}",
                _sidecar("T11", geometry={"guide": guide, "wrap_deg": deg}),
                rows,
            )
    res = bf.fit_t11(bf.load_logs(str(tmp_path)))
    assert res["by_guide"]["alumina"]["mean"] == pytest.approx(0.14, abs=0.005)
    assert res["by_guide"]["pfa"]["mean"] == pytest.approx(0.09, abs=0.005)


def test_no_silent_model_defaults_empty_logs_exits_nonzero_and_export_hooks(tmp_path):
    # Empty logs directory -> exits non-zero and leaves existing file alone
    existing = tmp_path / "existing.json"
    existing.write_text('{"keep": true}')
    empty_dir = tmp_path / "empty_logs"
    empty_dir.mkdir()
    assert bf.main(["--logs", str(empty_dir), "--out", str(existing)]) != 0
    assert existing.read_text() == '{"keep": true}'

    # With T1.Kv alone (no T1.R) -> must NOT silently assume 0.18 ohm to compute Kt
    sub_dir = tmp_path / "no_r"
    sub_dir.mkdir()
    _write_synthetic_log(
        sub_dir,
        "T1.Kv-20261223-01",
        _sidecar("T1.Kv"),
        [{"t_s": k * 0.01, "v_bus_v": 12.0, "i_a": 1.3, "enc_motor_rad": _q_enc(1000.0 * k * 0.01)} for k in range(20)],
    )
    fit_no_r = bf.fit_all(bf.load_logs(str(sub_dir)))
    assert "motor_kt_nm_per_a" not in fit_no_r.get("motors", {}).get("775_PLAN40", {})

    # Subset with T1.R and T5 -> writes bench_fit.json and hooks into export_mjcf
    logs_dir = tmp_path / "subset"
    logs_dir.mkdir()
    _write_synthetic_log(logs_dir, "T1.R-20261223-01", _sidecar("T1.R"), [{"t_s": 0.0, "v_bus_v": 1.0, "duty": 1.0, "i_a": 5.0}])
    _write_synthetic_log(
        logs_dir,
        "T5-20261223-01",
        _sidecar("T5"),
        [
            {"t_s": 0.0, "i_a": 20.0, "enc_gear_rad": 0.0, "enc_drum_rad": 0.0, "f1_n": 250.0},
            {"t_s": 0.1, "i_a": 20.0, "enc_gear_rad": 0.5, "enc_drum_rad": 0.0, "f1_n": 250.0},
        ],
    )
    out_json = tmp_path / "bench_fit.json"
    assert bf.main(["--logs", str(logs_dir), "--out", str(out_json)]) == 0
    fit = json.loads(out_json.read_text())
    assert fit["motors"]["775_PLAN40"]["motor_r_ohm"]["bench"] == pytest.approx(0.20, abs=1e-6)
    assert fit["motors"]["775_PLAN40"]["motor_r_ohm"]["std"] is None
    assert fit["settings"]["t_clutch_nm"]["value"] == pytest.approx(250.0 * 0.015, abs=1e-6)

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
