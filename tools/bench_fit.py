#!/usr/bin/env python3
"""
bench_fit.py - turn bench rig logs into sim/bench_fit.json (docs/53, D-082).

Reads bench/logs/<test>-<yyyymmdd>-<nn>.csv and its .json sidecar, runs one
fit per test (T1-T11), prints a comparison table against the model and sourced
ranges (sim/motor_ranges.json), and writes sim/bench_fit.json with:
  - motors.775_PLAN40 / lines.braid_200lb in the format of sim/motor_ranges.json
    under case "bench" (usable directly with ROBOT_MOTORS=sim/bench_fit.json:bench)
  - settings (t_clutch_nm, stretch_at_quarter_break, line_damping_s, hold_fraction,
    rotor_j, creep, guide_mu) for ROBOT_BENCH=sim/bench_fit.json.

Run:  python tools/bench_fit.py [--logs bench/logs] [--out sim/bench_fit.json]
"""
from __future__ import annotations

import argparse
import csv
import glob
import json
import math
import os
import sys
from dataclasses import dataclass
from typing import Any

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
from tendon_calc import LINES as LINES_MODEL, MOTORS as MOTORS_MODEL  # noqa: E402

EXPECTED_COLS = (
    "t_s",
    "v_bus_v",
    "duty",
    "i_a",
    "enc_motor_rad",
    "enc_gear_rad",
    "enc_drum_rad",
    "enc_lever_rad",
    "f1_n",
    "f2_n",
    "temp_can_c",
    "temp_gear_c",
)

DEFAULT_RATIO = 40.0
DEFAULT_DRUM_R_MM = 15.0
BRAID_200LB_LABEL_N = 890.0


@dataclass
class BenchRun:
    name: str
    test: str
    meta: dict[str, Any]
    data: dict[str, np.ndarray]


def _parse_float(val: str | None) -> float:
    if val is None:
        return math.nan
    s = val.strip()
    if not s:
        return math.nan
    try:
        return float(s)
    except ValueError:
        return math.nan


def load_run(csv_path: str) -> BenchRun:
    """Load one <name>.csv and its <name>.json sidecar; unknown columns ignored, empty cells -> NaN."""
    stem = os.path.splitext(csv_path)[0]
    json_path = stem + ".json"
    meta: dict[str, Any] = {}
    if os.path.exists(json_path):
        with open(json_path) as f:
            meta = json.load(f)
    cols: dict[str, list[float]] = {c: [] for c in EXPECTED_COLS}
    with open(csv_path, newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            for c in EXPECTED_COLS:
                cols[c].append(_parse_float(row.get(c)))
    data = {c: np.asarray(vals, dtype=float) for c, vals in cols.items()}
    name = os.path.basename(stem)
    test = str(meta.get("test") or name.split("-", 1)[0]).strip()
    return BenchRun(name=name, test=test, meta=meta, data=data)


def load_logs(logs_dir: str) -> list[BenchRun]:
    """Load all *.csv + *.json pairs in logs_dir sorted by filename."""
    if not os.path.isdir(logs_dir):
        return []
    return [load_run(p) for p in sorted(glob.glob(os.path.join(logs_dir, "*.csv")))]


def _stat(values: list[float], logs: list[str]) -> dict[str, Any] | None:
    clean = [float(v) for v in values if v is not None and math.isfinite(v)]
    if not clean:
        return None
    arr = np.asarray(clean, dtype=float)
    return {
        "mean": float(np.mean(arr)),
        "std": float(np.std(arr, ddof=1)) if len(arr) > 1 else 0.0,
        "n": int(len(arr)),
        "logs": sorted(set(logs)),
    }


def _valid_mask(*arrays: np.ndarray) -> np.ndarray:
    mask = np.ones(len(arrays[0]), dtype=bool)
    for arr in arrays:
        mask &= np.isfinite(arr)
    return mask


def _derivative(t: np.ndarray, y: np.ndarray) -> np.ndarray:
    mask = _valid_mask(t, y)
    out = np.full_like(t, math.nan, dtype=float)
    if np.count_nonzero(mask) < 2:
        return out
    out[mask] = np.gradient(y[mask], t[mask])
    return out


def _effective_voltage(d: dict[str, np.ndarray]) -> np.ndarray:
    v = d["v_bus_v"]
    duty = d["duty"]
    has_duty = np.isfinite(duty)
    return np.where(has_duty, v * duty, v)


def _geom(run: BenchRun, key: str, default: float) -> float:
    g = run.meta.get("geometry") or {}
    val = g.get(key)
    return float(val) if val is not None else default


# ------------------------------------------------------------------ per-test fits (T1-T11)


def fit_t1(runs: list[BenchRun]) -> dict[str, Any]:
    """T1: R (locked, low V), Kt = (V - I0 R)/omega, torque per amp; stall current 12/R."""
    r_vals, r_logs = [], []
    kt_vals, kt_logs = [], []
    i0_vals, i0_logs = [], []
    rpm12_vals, rpm12_logs = [], []
    mass_vals, mass_logs = [], []

    for run in runs:
        d = run.data
        sub = run.test.upper()
        ratio = _geom(run, "ratio", DEFAULT_RATIO)
        v_eff = _effective_voltage(d)
        if "MASS" in run.meta:
            mass_vals.append(float(run.meta["MASS"]))
            mass_logs.append(run.name)
        elif isinstance(run.meta.get("load"), dict) and run.meta["load"].get("mass_g") is not None:
            mass_vals.append(float(run.meta["load"]["mass_g"]))
            mass_logs.append(run.name)
        if sub in ("T1.R", "T1R"):
            mask = _valid_mask(v_eff, d["i_a"]) & (d["i_a"] > 0.1) & (v_eff > 0.05)
            if np.any(mask):
                r_vals.append(float(np.median(v_eff[mask] / d["i_a"][mask])))
                r_logs.append(run.name)
        elif sub in ("T1.TORQUE", "T1.KT_TORQUE", "T1T"):
            arm_m = _geom(run, "lever_line_mm", 50.0) / 1000.0
            mask = _valid_mask(d["i_a"], d["f1_n"]) & (d["i_a"] > 0.2)
            if np.count_nonzero(mask) >= 2:
                tau = d["f1_n"][mask] * arm_m
                slope, intercept = np.polyfit(d["i_a"][mask], tau, 1)
                if slope > 0:
                    kt_vals.append(float(slope))
                    kt_logs.append(run.name)
                    if intercept < 0:
                        i0_vals.append(float(-intercept / slope))
                        i0_logs.append(run.name)

    r_stat = _stat(r_vals, r_logs)
    r_ohm = r_stat["mean"] if r_stat else MOTORS_MODEL["775_PLAN40"].r_ohm or 0.18

    for run in runs:
        d = run.data
        sub = run.test.upper()
        ratio = _geom(run, "ratio", DEFAULT_RATIO)
        v_eff = _effective_voltage(d)
        if sub in ("T1.KV", "T1.KT", "T1.NOLOAD", "T1"):
            t = d["t_s"]
            omega_m = _derivative(t, d["enc_motor_rad"])
            if np.count_nonzero(np.isfinite(omega_m)) < 2:
                omega_m = _derivative(t, d["enc_gear_rad"]) * ratio
            mask = _valid_mask(v_eff, d["i_a"], omega_m) & (np.abs(omega_m) > 5.0)
            if np.any(mask):
                kt_sample = (v_eff[mask] - d["i_a"][mask] * r_ohm) / np.abs(omega_m[mask])
                kt_vals.append(float(np.median(kt_sample)))
                kt_logs.append(run.name)
                i0_vals.append(float(np.median(d["i_a"][mask])))
                i0_logs.append(run.name)
                # Extrapolate output no-load rpm to 12 V
                ke = float(np.median(kt_sample))
                i0_est = float(np.median(d["i_a"][mask]))
                omega_12 = max(0.0, (12.0 - i0_est * r_ohm) / ke)
                rpm12_vals.append(float(omega_12 * 60.0 / (2.0 * math.pi) / ratio))
                rpm12_logs.append(run.name)

    kt_stat = _stat(kt_vals, kt_logs)
    i0_stat = _stat(i0_vals, i0_logs)
    rpm_stat = _stat(rpm12_vals, rpm12_logs)
    i_stall_vals = [12.0 / r for r in r_vals if r > 0]
    i_stall_stat = _stat(i_stall_vals, r_logs)
    out: dict[str, Any] = {
        "motor_r_ohm": r_stat,
        "motor_kt_nm_per_a": kt_stat,
        "stall_current_a": i_stall_stat,
        "noload_rpm": rpm_stat,
        "i0_a": i0_stat,
        "mass_g": _stat(mass_vals, mass_logs),
    }
    if kt_stat and i_stall_stat:
        i0 = i0_stat["mean"] if i0_stat else 0.0
        stall_torque = kt_stat["mean"] * max(i_stall_stat["mean"] - i0, 0.0) * DEFAULT_RATIO
        out["stall_torque_nm"] = {
            "mean": float(stall_torque),
            "std": 0.0,
            "n": min(kt_stat["n"], i_stall_stat["n"]),
            "logs": sorted(set(kt_stat["logs"] + i_stall_stat["logs"])),
        }
    return out


def fit_t2(
    runs: list[BenchRun],
    kt: float | None = None,
    r_ohm: float | None = None,
    i0: float = 0.0,
) -> dict[str, Any]:
    """T2: eta forward (locked), moving (lift power / (VI - I^2 R)), back-driven."""
    kt_eff = kt if kt is not None else 0.0095
    r_eff = r_ohm if r_ohm is not None else 0.18
    fwd_vals, fwd_logs = [], []
    mov_vals, mov_logs = [], []
    back_vals, back_logs = [], []

    for run in runs:
        d = run.data
        sub = run.test.upper()
        ratio = _geom(run, "ratio", DEFAULT_RATIO)
        drum_r = _geom(run, "drum_r_mm", DEFAULT_DRUM_R_MM) / 1000.0
        lever_line = _geom(run, "lever_line_mm", 0.0) / 1000.0
        arm = lever_line if lever_line > 0 else drum_r
        if sub in ("T2.FORWARD", "T2.FWD", "T2"):
            mask = _valid_mask(d["i_a"], d["f1_n"]) & (d["i_a"] > i0 + 0.5) & (d["f1_n"] > 0)
            if np.any(mask):
                t_out = d["f1_n"][mask] * arm
                t_in = ratio * kt_eff * (d["i_a"][mask] - i0)
                eta_s = t_out / t_in
                fwd_vals.append(float(np.median(eta_s)))
                fwd_logs.append(run.name)
        elif sub in ("T2.MOVING", "T2.MOVE", "T2.LIFT"):
            v_eff = _effective_voltage(d)
            w_drum = np.abs(_derivative(d["t_s"], d["enc_drum_rad"]))
            v_line = w_drum * drum_r
            mask = _valid_mask(v_eff, d["i_a"], d["f1_n"], v_line) & (v_line > 1e-3) & (d["i_a"] > 0.2)
            if np.any(mask):
                p_mech = d["f1_n"][mask] * v_line[mask]
                p_elec_net = v_eff[mask] * d["i_a"][mask] - (d["i_a"][mask] ** 2) * r_eff
                valid_p = p_elec_net > 0.1
                if np.any(valid_p):
                    mov_vals.append(float(np.median(p_mech[valid_p] / p_elec_net[valid_p])))
                    mov_logs.append(run.name)
        elif sub in ("T2.BACK", "T2.BACKDRIVEN", "T2.REVERSE"):
            mask = _valid_mask(d["f1_n"], d["i_a"]) & (d["f1_n"] > 0)
            if np.any(mask):
                t_out = d["f1_n"][mask] * arm
                t_motor = ratio * kt_eff * np.abs(d["i_a"][mask])
                eta_rev = np.where(t_out > 0, t_motor / t_out, math.nan)
                eta_rev = eta_rev[np.isfinite(eta_rev)]
                if len(eta_rev):
                    back_vals.append(float(np.median(eta_rev)))
                    back_logs.append(run.name)

    primary_vals = mov_vals if mov_vals else fwd_vals
    primary_logs = mov_logs if mov_vals else fwd_logs
    return {
        "eta": _stat(primary_vals, primary_logs),
        "eta_forward": _stat(fwd_vals, fwd_logs),
        "eta_moving": _stat(mov_vals, mov_logs),
        "eta_backdriven": _stat(back_vals, back_logs),
    }


def fit_t3(runs: list[BenchRun]) -> dict[str, Any]:
    """T3: slip force vs preload, static and dynamic."""
    preloads, static_vals, dyn_vals, logs = [], [], [], []
    for run in runs:
        d = run.data
        setting = run.meta.get("setting") or {}
        preload = setting.get("preload")
        if preload is None:
            preload = setting.get("clutch_preload")
        slip_speed = np.abs(_derivative(d["t_s"], d["enc_drum_rad"]))
        mask = _valid_mask(d["f1_n"], slip_speed)
        if not np.any(mask):
            continue
        f = d["f1_n"][mask]
        spd = slip_speed[mask]
        moving = spd > 0.05
        if np.any(moving):
            first_move = int(np.argmax(moving))
            f_stat = float(np.max(f[: max(first_move + 1, 1)]))
            f_dyn = float(np.median(f[moving]))
        else:
            f_stat = float(np.max(f))
            f_dyn = float(np.median(f))
        static_vals.append(f_stat)
        dyn_vals.append(f_dyn)
        logs.append(run.name)
        if preload is not None:
            preloads.append(float(preload))

    curve = None
    if len(preloads) >= 2 and len(preloads) == len(static_vals):
        slope, intercept = np.polyfit(preloads, static_vals, 1)
        curve = {"slope_n_per_unit": float(slope), "intercept_n": float(intercept)}
    ratios = [s / dy for s, dy in zip(static_vals, dyn_vals) if dy > 0]
    return {
        "static_slip_n": _stat(static_vals, logs),
        "dynamic_slip_n": _stat(dyn_vals, logs),
        "static_over_dynamic": _stat(ratios, logs),
        "preload_curve": curve,
    }


def fit_t4(runs: list[BenchRun]) -> dict[str, Any]:
    """T4: linear fit of line force vs speed at 12 V: intercepts, and speeds at 213 N and 210 N."""
    forces, speeds_mm_s, logs = [], [], []
    drum_r_mm = DEFAULT_DRUM_R_MM
    for run in runs:
        d = run.data
        drum_r_mm = _geom(run, "drum_r_mm", DEFAULT_DRUM_R_MM)
        v_mm_s = np.abs(_derivative(d["t_s"], d["enc_drum_rad"])) * drum_r_mm
        mask = _valid_mask(d["f1_n"], v_mm_s)
        if not np.any(mask):
            continue
        forces.append(float(np.median(d["f1_n"][mask])))
        speeds_mm_s.append(float(np.median(v_mm_s[mask])))
        logs.append(run.name)

    if len(forces) < 2:
        return {
            "noload_rpm": None,
            "stall_force_n": None,
            "stall_torque_nm": None,
            "speed_at_213n_mm_s": None,
            "speed_at_210n_mm_s": None,
            "logs": sorted(set(logs)),
        }
    # Fit speed_mm_s = v0 + slope * force  (slope < 0)
    slope, v0 = np.polyfit(forces, speeds_mm_s, 1)
    f_stall = float(-v0 / slope) if slope != 0 else math.nan
    t_stall = f_stall * (drum_r_mm / 1000.0)
    noload_rpm = float((v0 / 1000.0) / (drum_r_mm / 1000.0) * 60.0 / (2.0 * math.pi))
    v_213 = float(v0 + slope * 213.0)
    v_210 = float(v0 + slope * 210.0)
    return {
        "noload_rpm": {"mean": noload_rpm, "std": 0.0, "n": len(logs), "logs": sorted(set(logs))},
        "v_noload_mm_s": float(v0),
        "stall_force_n": float(f_stall),
        "stall_torque_nm": float(t_stall),
        "speed_at_213n_mm_s": float(v_213),
        "speed_at_210n_mm_s": float(v_210),
        "logs": sorted(set(logs)),
    }


def fit_t5(runs: list[BenchRun]) -> dict[str, Any]:
    """T5: slip torque at the setting, re-stick yes/no."""
    tq_vals, f_vals, restick_vals, logs = [], [], [], []
    for run in runs:
        d = run.data
        drum_r = _geom(run, "drum_r_mm", DEFAULT_DRUM_R_MM) / 1000.0
        slip_spd = np.abs(_derivative(d["t_s"], d["enc_drum_rad"]))
        mask = _valid_mask(d["f1_n"], slip_spd)
        if not np.any(mask):
            continue
        f = d["f1_n"][mask]
        spd = slip_spd[mask]
        moving = spd > 0.05
        f_slip = float(np.max(f[moving])) if np.any(moving) else float(np.max(f))
        f_vals.append(f_slip)
        tq_vals.append(f_slip * drum_r)
        if np.any(moving):
            last_move = int(np.max(np.nonzero(moving)[0]))
            tail = spd[last_move + 1 :] if last_move + 1 < len(spd) else spd[-1:]
            restick_vals.append(bool(np.median(tail) < 0.02))
        else:
            restick_vals.append(True)
        logs.append(run.name)
    return {
        "slip_force_n": _stat(f_vals, logs),
        "t_clutch_nm": _stat(tq_vals, logs),
        "re_stick": all(restick_vals) if restick_vals else None,
        "re_stick_count": sum(1 for r in restick_vals if r),
    }


def fit_t6(
    runs: list[BenchRun],
    kt: float | None = None,
    i0: float = 0.0,
    stall_torque_motor_nm: float | None = None,
) -> dict[str, Any]:
    """T6: steady-state temperature vs current, I_cont at 80 C can / 60 C gearbox, cont_fraction."""
    currents, can_norm, gear_norm, logs = [], [], [], []
    for run in runs:
        d = run.data
        room = float(run.meta.get("room_c", 25.0))
        shift = room - 25.0
        mask_i = np.isfinite(d["i_a"])
        mask_c = np.isfinite(d["temp_can_c"])
        if not (np.any(mask_i) and np.any(mask_c)):
            continue
        i_mean = float(np.median(d["i_a"][mask_i]))
        t_can = float(np.median(d["temp_can_c"][mask_c][-max(1, len(d["temp_can_c"][mask_c]) // 5) :])) - shift
        currents.append(i_mean)
        can_norm.append(t_can)
        mask_g = np.isfinite(d["temp_gear_c"])
        if np.any(mask_g):
            t_gear = float(np.median(d["temp_gear_c"][mask_g][-max(1, len(d["temp_gear_c"][mask_g]) // 5) :])) - shift
            gear_norm.append(t_gear)
        logs.append(run.name)

    if not currents:
        return {"i_cont_a": None, "cont_fraction": None}

    i2 = np.asarray(currents, dtype=float) ** 2
    i_limits = []
    if len(currents) >= 2:
        k_can, t0_can = np.polyfit(i2, can_norm, 1)
        if k_can > 0 and 80.0 > t0_can:
            i_limits.append(math.sqrt((80.0 - t0_can) / k_can))
        if len(gear_norm) == len(currents):
            k_gear, t0_gear = np.polyfit(i2, gear_norm, 1)
            if k_gear > 0 and 60.0 > t0_gear:
                i_limits.append(math.sqrt((60.0 - t0_gear) / k_gear))
    if i_limits:
        i_cont = float(min(i_limits))
    else:
        under = [c for c, t in zip(currents, can_norm) if t <= 80.0]
        i_cont = float(max(under)) if under else float(min(currents))

    kt_eff = kt if kt is not None else 0.0095
    if stall_torque_motor_nm and stall_torque_motor_nm > 0:
        frac = kt_eff * max(i_cont - i0, 0.0) / stall_torque_motor_nm
    else:
        stall_m = MOTORS_MODEL["775_PLAN40"].stall_torque_nm / DEFAULT_RATIO
        frac = kt_eff * max(i_cont - i0, 0.0) / stall_m
    return {
        "i_cont_a": {"mean": i_cont, "std": 0.0, "n": len(logs), "logs": sorted(set(logs))},
        "cont_fraction": {"mean": float(frac), "std": 0.0, "n": len(logs), "logs": sorted(set(logs))},
    }


def fit_t7(runs: list[BenchRun], t_stall_nm: float | None = None) -> dict[str, Any]:
    """T7: back-drive torque as a fraction of drum stall; creep rate at the hold."""
    hold_fracs, t_holds, creep_rates, logs = [], [], [], []
    t_stall = t_stall_nm if t_stall_nm and t_stall_nm > 0 else 14.4
    for run in runs:
        d = run.data
        drum_r = _geom(run, "drum_r_mm", DEFAULT_DRUM_R_MM) / 1000.0
        sub = run.test.upper()
        if "HOLD" in sub or "CREEP" in sub:
            mask = _valid_mask(d["t_s"], d["enc_drum_rad"])
            if np.count_nonzero(mask) >= 2:
                slope, _ = np.polyfit(d["t_s"][mask], d["enc_drum_rad"][mask], 1)
                creep_rates.append(float(abs(slope)))
                logs.append(run.name)
        else:
            w = np.abs(_derivative(d["t_s"], d["enc_drum_rad"]))
            mask = _valid_mask(d["f1_n"], w)
            if not np.any(mask):
                continue
            moving = w[mask] > 0.02
            f_bd = float(np.min(d["f1_n"][mask][moving])) if np.any(moving) else float(np.max(d["f1_n"][mask]))
            t_h = f_bd * drum_r
            t_holds.append(t_h)
            hold_fracs.append(t_h / t_stall)
            logs.append(run.name)
    return {
        "hold_torque_nm": _stat(t_holds, logs),
        "hold_fraction": _stat(hold_fracs, logs),
        "creep_rad_per_s": _stat(creep_rates, logs),
    }


def fit_t8(runs: list[BenchRun], r_ohm: float | None = None, kt: float | None = None) -> dict[str, Any]:
    """T8: J from step time constant and spin-down."""
    r_eff = r_ohm if r_ohm is not None else 0.18
    kt_eff = kt if kt is not None else 0.0095
    j_vals, logs = [], []
    for run in runs:
        d = run.data
        sub = run.test.upper()
        ratio = _geom(run, "ratio", DEFAULT_RATIO)
        t = d["t_s"]
        w_m = _derivative(t, d["enc_motor_rad"])
        if np.count_nonzero(np.isfinite(w_m)) < 2:
            w_m = _derivative(t, d["enc_drum_rad"]) * ratio
        mask = _valid_mask(t, w_m)
        if np.count_nonzero(mask) < 4:
            continue
        ts, ws = t[mask], np.abs(w_m[mask])
        if "SPIN" in sub or "DOWN" in sub:
            w0 = float(ws[0])
            if w0 <= 1.0:
                continue
            # Estimate friction torque from initial steady current if available, else 1.0 * Kt
            i_valid = d["i_a"][np.isfinite(d["i_a"])]
            i0 = float(np.median(i_valid[: max(1, len(i_valid) // 10)])) if len(i_valid) else 1.0
            t_fric = max(i0, 0.2) * kt_eff
            slope, _ = np.polyfit(ts, ws, 1)
            if slope < 0:
                j_vals.append(float(t_fric / (-slope)))
                logs.append(run.name)
        else:
            w_ss = float(np.median(ws[-max(2, len(ws) // 5) :]))
            if w_ss <= 1.0:
                continue
            # Fit ln(1 - w/w_ss) = -t / tau over the rising window (10% to 85% of w_ss)
            rise = (ws > 0.1 * w_ss) & (ws < 0.85 * w_ss)
            if np.count_nonzero(rise) >= 2:
                slope, _ = np.polyfit(ts[rise], np.log(1.0 - ws[rise] / w_ss), 1)
                if slope < 0:
                    tau = -1.0 / float(slope)
                    j_vals.append(float(tau * (kt_eff ** 2) / r_eff))
                    logs.append(run.name)
    return {"rotor_j": _stat(j_vals, logs)}


def fit_t9(runs: list[BenchRun]) -> dict[str, Any]:
    """T9: EA from load/unload branches, damping ratio from log decrement -> b/k seconds, creep mm/m per hour."""
    ea_vals, ea_logs = [], []
    damp_vals, damp_logs = [], []
    creep_vals, creep_logs = [], []

    for run in runs:
        d = run.data
        sub = run.test.upper()
        line_len = _geom(run, "line_len_m", 1.0)
        lever_line = _geom(run, "lever_line_mm", 0.0) / 1000.0
        drum_r = _geom(run, "drum_r_mm", DEFAULT_DRUM_R_MM) / 1000.0
        if sub in ("T9A", "T9.A", "T9.STRETCH"):
            if np.any(np.isfinite(d["enc_lever_rad"])) and lever_line > 0:
                dl = np.abs(d["enc_lever_rad"]) * lever_line
            else:
                dl = np.abs(d["enc_drum_rad"]) * drum_r
            mask = _valid_mask(d["f1_n"], dl)
            if np.count_nonzero(mask) >= 2:
                strain = dl[mask] / line_len
                ea, _ = np.polyfit(strain, d["f1_n"][mask], 1)
                if ea > 0:
                    ea_vals.append(float(ea))
                    ea_logs.append(run.name)
        elif sub in ("T9B", "T9.B", "T9.DAMPING"):
            mask = _valid_mask(d["t_s"], d["f1_n"])
            if np.count_nonzero(mask) >= 6:
                ts = d["t_s"][mask]
                fs = d["f1_n"][mask] - np.mean(d["f1_n"][mask][-max(3, len(fs := d["f1_n"][mask]) // 4) :])
                peaks = [i for i in range(1, len(fs) - 1) if fs[i] > fs[i - 1] and fs[i] >= fs[i + 1] and fs[i] > 0]
                if len(peaks) >= 2:
                    decs = [math.log(fs[peaks[i]] / fs[peaks[i + 1]]) for i in range(len(peaks) - 1) if fs[peaks[i + 1]] > 0]
                    periods = [ts[peaks[i + 1]] - ts[peaks[i]] for i in range(len(peaks) - 1)]
                    if decs and periods:
                        delta = float(np.mean(decs))
                        period = float(np.mean(periods))
                        zeta = delta / math.sqrt(4.0 * math.pi ** 2 + delta ** 2)
                        omega_n = 2.0 * math.pi / period
                        damp_vals.append(float(2.0 * zeta / omega_n))
                        damp_logs.append(run.name)
        elif sub in ("T9C", "T9.C", "T9.CREEP"):
            if np.any(np.isfinite(d["enc_lever_rad"])) and lever_line > 0:
                dl_mm = np.abs(d["enc_lever_rad"]) * lever_line * 1000.0
            else:
                dl_mm = np.abs(d["enc_drum_rad"]) * drum_r * 1000.0
            mask = _valid_mask(d["t_s"], dl_mm)
            if np.count_nonzero(mask) >= 2:
                hours = d["t_s"][mask] / 3600.0
                mm_per_m = dl_mm[mask] / line_len
                slope, _ = np.polyfit(hours, mm_per_m, 1)
                creep_vals.append(float(max(0.0, slope)))
                creep_logs.append(run.name)

    ea_stat = _stat(ea_vals, ea_logs)
    stretch_stat = None
    if ea_stat and ea_stat["mean"] > 0:
        stretch_vals = [(BRAID_200LB_LABEL_N / 4.0) / ea for ea in ea_vals if ea > 0]
        stretch_stat = _stat(stretch_vals, ea_logs)
    return {
        "ea_n": ea_stat,
        "stretch_at_quarter_break": stretch_stat,
        "line_damping_s": _stat(damp_vals, damp_logs),
        "creep_mm_per_m_per_h": _stat(creep_vals, creep_logs),
    }


def fit_t10(runs: list[BenchRun]) -> dict[str, Any]:
    """T10: pass/fail from the mark."""
    passed, logs = [], []
    for run in runs:
        setting = run.meta.get("setting") or {}
        load = run.meta.get("load") or {}
        slip_mm = setting.get("mark_slip_mm")
        if slip_mm is None:
            slip_mm = load.get("mark_slip_mm")
        if slip_mm is not None:
            passed.append(float(slip_mm) <= 0.5)
        else:
            notes = str(run.meta.get("notes") or "").lower()
            passed.append("fail" not in notes and "slip" not in notes)
        logs.append(run.name)
    return {
        "passed": all(passed) if passed else None,
        "n": len(passed),
        "logs": sorted(set(logs)),
    }


def fit_t11(runs: list[BenchRun]) -> dict[str, Any]:
    """T11: mu = ln(T2/T1)/phi per guide and angle."""
    by_guide: dict[str, list[float]] = {}
    logs_by_guide: dict[str, list[str]] = {}
    by_angle: dict[str, list[float]] = {}

    for run in runs:
        d = run.data
        guide = str((run.meta.get("geometry") or {}).get("guide") or "unknown")
        wrap_deg = _geom(run, "wrap_deg", 90.0)
        phi = math.radians(wrap_deg)
        if phi <= 0:
            continue
        mask = _valid_mask(d["f1_n"], d["f2_n"]) & (d["f1_n"] > 0.1) & (d["f2_n"] > 0.1)
        if not np.any(mask):
            continue
        t1 = np.minimum(d["f1_n"][mask], d["f2_n"][mask])
        t2 = np.maximum(d["f1_n"][mask], d["f2_n"][mask])
        mu = float(np.median(np.log(t2 / t1) / phi))
        by_guide.setdefault(guide, []).append(mu)
        logs_by_guide.setdefault(guide, []).append(run.name)
        by_angle.setdefault(f"{guide}@{wrap_deg:g}deg", []).append(mu)

    return {
        "by_guide": {g: _stat(vals, logs_by_guide[g]) for g, vals in sorted(by_guide.items())},
        "by_angle": {k: float(np.mean(vals)) for k, vals in sorted(by_angle.items())},
    }


# ------------------------------------------------------------------ aggregation & output


def _group_runs(runs: list[BenchRun]) -> dict[str, list[BenchRun]]:
    groups: dict[str, list[BenchRun]] = {f"T{i}": [] for i in range(1, 12)}
    for r in runs:
        t = r.test.upper()
        for i in range(11, 0, -1):
            prefix = f"T{i}"
            if t == prefix or t.startswith(prefix + ".") or t.startswith(prefix + "A") or t.startswith(prefix + "B") or t.startswith(prefix + "C"):
                groups[prefix].append(r)
                break
    return groups


def fit_all(runs: list[BenchRun]) -> dict[str, Any]:
    """Run all T1-T11 fits on available logs and build the bench_fit.json payload."""
    g = _group_runs(runs)
    t1 = fit_t1(g["T1"])
    kt = t1["motor_kt_nm_per_a"]["mean"] if t1.get("motor_kt_nm_per_a") else None
    r_ohm = t1["motor_r_ohm"]["mean"] if t1.get("motor_r_ohm") else None
    i0 = t1["i0_a"]["mean"] if t1.get("i0_a") else 0.0
    t2 = fit_t2(g["T2"], kt=kt, r_ohm=r_ohm, i0=i0)
    t3 = fit_t3(g["T3"])
    t4 = fit_t4(g["T4"])
    t5 = fit_t5(g["T5"])
    stall_m = (t1["stall_torque_nm"]["mean"] / DEFAULT_RATIO) if t1.get("stall_torque_nm") else None
    t6 = fit_t6(g["T6"], kt=kt, i0=i0, stall_torque_motor_nm=stall_m)
    eta = t2["eta"]["mean"] if t2.get("eta") else 0.60
    t_stall_drum = (t1["stall_torque_nm"]["mean"] * eta) if t1.get("stall_torque_nm") else t4.get("stall_torque_nm")
    t7 = fit_t7(g["T7"], t_stall_nm=t_stall_drum)
    t8 = fit_t8(g["T8"], r_ohm=r_ohm, kt=kt)
    t9 = fit_t9(g["T9"])
    t10 = fit_t10(g["T10"])
    t11 = fit_t11(g["T11"])

    motor_bench: dict[str, Any] = {}
    for field in ("stall_torque_nm", "stall_current_a", "mass_g", "motor_kt_nm_per_a", "motor_r_ohm"):
        if t1.get(field):
            st = t1[field]
            motor_bench[field] = {"bench": st["mean"], "std": st["std"], "n": st["n"], "logs": st["logs"]}
    noload = t4.get("noload_rpm") or t1.get("noload_rpm")
    if noload:
        motor_bench["noload_rpm"] = {"bench": noload["mean"], "std": noload["std"], "n": noload["n"], "logs": noload["logs"]}
    if t2.get("eta"):
        st = t2["eta"]
        motor_bench["eta"] = {"bench": st["mean"], "std": st["std"], "n": st["n"], "logs": st["logs"]}
    if t6.get("cont_fraction"):
        st = t6["cont_fraction"]
        motor_bench["cont_fraction"] = {"bench": st["mean"], "std": st["std"], "n": st["n"], "logs": st["logs"]}

    settings: dict[str, Any] = {}
    if t5.get("t_clutch_nm"):
        st = t5["t_clutch_nm"]
        settings["t_clutch_nm"] = {"value": st["mean"], "std": st["std"], "n": st["n"], "logs": st["logs"]}
    if t9.get("stretch_at_quarter_break"):
        st = t9["stretch_at_quarter_break"]
        settings["stretch_at_quarter_break"] = {"value": st["mean"], "std": st["std"], "n": st["n"], "logs": st["logs"]}
    if t9.get("line_damping_s"):
        st = t9["line_damping_s"]
        settings["line_damping_s"] = {"value": st["mean"], "std": st["std"], "n": st["n"], "logs": st["logs"]}
    if t7.get("hold_fraction"):
        st = t7["hold_fraction"]
        settings["hold_fraction"] = {"value": st["mean"], "std": st["std"], "n": st["n"], "logs": st["logs"]}
    if t8.get("rotor_j"):
        st = t8["rotor_j"]
        settings["rotor_j"] = {"value": st["mean"], "std": st["std"], "n": st["n"], "logs": st["logs"]}
    if t9.get("creep_mm_per_m_per_h"):
        st = t9["creep_mm_per_m_per_h"]
        settings["creep"] = {"value": st["mean"], "std": st["std"], "n": st["n"], "logs": st["logs"], "unit": "mm/m/h"}
    if t11.get("by_guide"):
        settings["guide_mu"] = {
            guide: {"value": st["mean"], "std": st["std"], "n": st["n"], "logs": st["logs"]}
            for guide, st in t11["by_guide"].items()
            if st
        }

    return {
        "about": "Bench-fitted drive and line parameters (tools/bench_fit.py, docs/53, D-082).",
        "motors": {"775_PLAN40": motor_bench} if motor_bench else {},
        "lines": {},
        "settings": settings,
        "tests": {
            "T1": t1,
            "T2": t2,
            "T3": t3,
            "T4": t4,
            "T5": t5,
            "T6": t6,
            "T7": t7,
            "T8": t8,
            "T9": t9,
            "T10": t10,
            "T11": t11,
        },
    }


def comparison_rows(fit: dict[str, Any], ranges_path: str | None = None) -> list[dict[str, Any]]:
    """Build comparison rows: figure, model, sourced range, measured, flag if outside the range."""
    rp = ranges_path or os.path.join(ROOT, "sim", "motor_ranges.json")
    ranges = json.load(open(rp))["motors"]["775_PLAN40"] if os.path.exists(rp) else {}
    m0 = MOTORS_MODEL["775_PLAN40"]
    mb = fit.get("motors", {}).get("775_PLAN40", {})
    st = fit.get("settings", {})

    specs = [
        ("motor_kt_nm_per_a", m0.stall_torque_nm / DEFAULT_RATIO / m0.stall_current_a, ranges.get("motor_kt_nm_per_a"), mb.get("motor_kt_nm_per_a", {}).get("bench")),
        ("motor_r_ohm", 12.0 / m0.stall_current_a, ranges.get("motor_r_ohm"), mb.get("motor_r_ohm", {}).get("bench")),
        ("stall_current_a", m0.stall_current_a, ranges.get("stall_current_a"), mb.get("stall_current_a", {}).get("bench")),
        ("noload_rpm", m0.noload_rpm, ranges.get("noload_rpm"), mb.get("noload_rpm", {}).get("bench")),
        ("stall_torque_nm", m0.stall_torque_nm, ranges.get("stall_torque_nm"), mb.get("stall_torque_nm", {}).get("bench")),
        ("eta", 0.60, ranges.get("eta"), mb.get("eta", {}).get("bench")),
        ("cont_fraction", m0.cont_fraction, ranges.get("cont_fraction"), mb.get("cont_fraction", {}).get("bench")),
        ("mass_g", m0.mass_g, ranges.get("mass_g"), mb.get("mass_g", {}).get("bench")),
        ("t_clutch_nm", (1.0 / 3.0) * BRAID_200LB_LABEL_N * 0.015, None, st.get("t_clutch_nm", {}).get("value")),
        ("stretch_at_quarter_break", 0.02, None, st.get("stretch_at_quarter_break", {}).get("value")),
        ("line_damping_s", 0.02, None, st.get("line_damping_s", {}).get("value")),
        ("hold_fraction", 0.80, None, st.get("hold_fraction", {}).get("value")),
        ("rotor_j", 1.1e-5, None, st.get("rotor_j", {}).get("value")),
    ]
    rows = []
    for fig, model_v, rng, meas in specs:
        flag = ""
        rng_str = "none"
        if rng:
            lo = min(rng["low"], rng["high"])
            hi = max(rng["low"], rng["high"])
            rng_str = f"{rng['low']:g} / {rng['nom']:g} / {rng['high']:g}"
            if meas is not None and (meas < lo or meas > hi):
                flag = "OUTSIDE"
        rows.append(
            {
                "figure": fig,
                "model": model_v,
                "sourced_range": rng_str,
                "measured": meas,
                "flag": flag,
            }
        )
    return rows


def format_table(rows: list[dict[str, Any]]) -> str:
    lines = [f"{'figure':<26} {'model':>10} {'sourced range':>24} {'measured':>12} {'flag':>8}"]
    lines.append("-" * 84)
    for r in rows:
        meas_s = f"{r['measured']:.4g}" if r["measured"] is not None else "-"
        lines.append(
            f"{r['figure']:<26} {r['model']:>10.4g} {r['sourced_range']:>24} {meas_s:>12} {r['flag']:>8}"
        )
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Fit bench logs into sim/bench_fit.json")
    ap.add_argument("--logs", default=os.path.join(ROOT, "bench", "logs"), help="Directory of <test>-<date>-<nn>.csv/.json")
    ap.add_argument("--out", default=os.path.join(ROOT, "sim", "bench_fit.json"), help="Output JSON path")
    args = ap.parse_args(argv)

    runs = load_logs(args.logs)
    fit = fit_all(runs)
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out, "w") as f:
        json.dump(fit, f, indent=2, sort_keys=True)
    print(format_table(comparison_rows(fit)))
    print(f"\nwrote {args.out} from {len(runs)} log(s)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
