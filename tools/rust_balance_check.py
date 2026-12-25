#!/usr/bin/env python3
"""Parity and closed-loop SIL check for firmware/balance_loop_rs (docs/60).

Usage:
    python tools/rust_balance_check.py --recorded
    python tools/rust_balance_check.py --closed-loop
"""
import argparse
import contextlib
import ctypes
import io
import json
import os
import sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
LIB_PATH = os.path.join(REPO, "firmware", "balance_loop_rs", "target", "release", "libbalance_loop_rs.so")


class CGains(ctypes.Structure):
    _fields_ = [
        ("cp_gain", ctypes.c_double),
        ("cp_gain_x", ctypes.c_double),
        ("cp_ki", ctypes.c_double),
        ("cp_imax", ctypes.c_double),
        ("bal_tau", ctypes.c_double),
        ("dob_tau", ctypes.c_double),
        ("dob_tau_ss", ctypes.c_double),
        ("dob_max", ctypes.c_double),
        ("cop_margin_y", ctypes.c_double),
        ("cop_limit_x", ctypes.c_double),
        ("cop_hip", ctypes.c_double),
        ("hip_gain", ctypes.c_double),
        ("hip_rate", ctypes.c_double),
        ("hip_leak", ctypes.c_double),
        ("hip_max", ctypes.c_double),
        ("hip_slew", ctypes.c_double),
        ("ankle_quiet", ctypes.c_double),
        ("ankle_blend", ctypes.c_double),
        ("lock_release_v", ctypes.c_double),
        ("lock_still_v", ctypes.c_double),
        ("lock_release_d", ctypes.c_double),
        ("roll_kp", ctypes.c_double),
        ("roll_ki", ctypes.c_double),
        ("roll_kd", ctypes.c_double),
        ("roll_max", ctypes.c_double),
        ("roll_slew", ctypes.c_double),
        ("ss_kp", ctypes.c_double),
        ("ss_ki", ctypes.c_double),
        ("ss_slew", ctypes.c_double),
        ("swing_clear", ctypes.c_double),
        ("swing_roll_tau", ctypes.c_double),
        ("ss_ankle_torque", ctypes.c_uint8),
        ("bal_start_ms", ctypes.c_uint32),
        ("sole_half", ctypes.c_double * 2),
        ("ground_load", ctypes.c_double),
        ("lat_ff", ctypes.c_uint8),
        ("lean", ctypes.c_uint8),
        ("lean_tau", ctypes.c_double),
        ("lean_tau_x", ctypes.c_double),
        ("lean_max", ctypes.c_double),
        ("lean_dead", ctypes.c_double),
        ("lean_stagger", ctypes.c_double),
        ("lean_slew", ctypes.c_double),
        ("lean_lateral", ctypes.c_uint8),
        ("head_imu_gain", ctypes.c_double),
        ("com_deadband", ctypes.c_double),
        ("k_both_pitch", ctypes.c_double),
        ("tau_lin_pitch", ctypes.c_double),
        ("k_both_roll", ctypes.c_double),
        ("tau_lin_roll", ctypes.c_double),
        ("leg", ctypes.c_double),
    ]


class CInputs(ctypes.Structure):
    _fields_ = [
        ("dt", ctypes.c_double),
        ("tick", ctypes.c_uint32),
        ("mass", ctypes.c_double),
        ("balance_enabled", ctypes.c_uint8),
        ("still_gate", ctypes.c_uint8),
        ("stage_b_ds", ctypes.c_uint8),
        ("swing", ctypes.c_int8),
        ("swing_land", ctypes.c_uint8),
        ("swing_parallel", ctypes.c_uint8),
        ("swing_ik", ctypes.c_uint8),
        ("sole_on", ctypes.c_uint8 * 2),
        ("cop_valid", ctypes.c_uint8),
        ("com", ctypes.c_double * 3),
        ("e", ctypes.c_double * 2),
        ("sole_pos", (ctypes.c_double * 3) * 2),
        ("foot_pos_xy", (ctypes.c_double * 2) * 2),
        ("loads", ctypes.c_double * 2),
        ("cop_meas", ctypes.c_double * 2),
        ("head_gyro_xy", ctypes.c_double * 2),
        ("roll_i_delta", ctypes.c_double),
    ]


class COutputs(ctypes.Structure):
    _fields_ = [
        ("ankle_off", ctypes.c_double * 2),
        ("ankle_offset", ctypes.c_double),
        ("ankle_roll", ctypes.c_double * 2),
        ("hip_lean", ctypes.c_double),
        ("hip_shift", ctypes.c_double),
        ("hip_roll_cmd", ctypes.c_double * 2),
        ("lean_xy", ctypes.c_double * 2),
        ("lean_q", ctypes.c_double),
        ("com_share", ctypes.c_double * 2),
        ("cop_cmd", ctypes.c_double * 2),
        ("com_f", ctypes.c_double * 2),
        ("com_v", ctypes.c_double * 2),
        ("still", ctypes.c_double),
        ("quiet", ctypes.c_double),
        ("fault_age_ticks", ctypes.c_uint32),
        ("ankle_roll_valid", ctypes.c_uint8 * 2),
        ("load_fault", ctypes.c_uint8 * 2),
        ("fault", ctypes.c_uint8),
    ]


def load_lib():
    lib = ctypes.CDLL(LIB_PATH)
    lib.bl_size_f64.restype = ctypes.c_size_t
    lib.bl_size_f32.restype = ctypes.c_size_t
    for suffix in ("f64", "f32"):
        getattr(lib, f"bl_init_{suffix}").argtypes = [
            ctypes.c_void_p, ctypes.POINTER(CGains), ctypes.c_double, ctypes.c_double,
        ]
        getattr(lib, f"bl_step_{suffix}").argtypes = [
            ctypes.c_void_p, ctypes.POINTER(CInputs), ctypes.POINTER(COutputs),
        ]
    return lib


def foot_params(rig):
    def kb_tl(name):
        p = rig.by_name[name]["p"]
        n_rp = p["tackle"] * p["r_p"]
        return 2.0 * p["k"] * n_rp ** 2, 2.0 * p["pre"] * n_rp
    return (*kb_tl("foot.L_pitch"), *kb_tl("foot.L_roll"))


def build_cgains(rig, st, **overrides):
    kb_p, tl_p, kb_r, tl_r = foot_params(rig)
    cg = CGains(
        cp_gain=st.CP_GAIN,
        cp_gain_x=st.CP_GAIN_X,
        cp_ki=st.CP_KI,
        cp_imax=st.CP_IMAX,
        bal_tau=st.BAL_TAU,
        dob_tau=st.DOB_TAU,
        dob_tau_ss=st.DOB_TAU_SS,
        dob_max=st.DOB_MAX,
        cop_margin_y=st.COP_MARGIN_Y,
        cop_limit_x=st.COP_LIMIT_X,
        cop_hip=st.COP_HIP,
        hip_gain=st.HIP_GAIN,
        hip_rate=st.HIP_RATE,
        hip_leak=st.HIP_LEAK,
        hip_max=st.HIP_MAX,
        hip_slew=st.HIP_SLEW,
        ankle_quiet=st.ANKLE_QUIET,
        ankle_blend=st.ANKLE_BLEND,
        lock_release_v=st.LOCK_RELEASE_V,
        lock_still_v=st.LOCK_STILL_V,
        lock_release_d=-1.0 if st.LOCK_RELEASE_D is None else st.LOCK_RELEASE_D,
        roll_kp=st.ROLL_KP,
        roll_ki=st.ROLL_KI,
        roll_kd=st.ROLL_KD,
        roll_max=st.ROLL_MAX,
        roll_slew=st.ROLL_SLEW,
        ss_kp=st.SS_KP,
        ss_ki=st.SS_KI,
        ss_slew=st.SS_SLEW,
        swing_clear=st.SWING_CLEAR,
        swing_roll_tau=st.SWING_ROLL_TAU,
        ss_ankle_torque=int(bool(st.SS_ANKLE_TORQUE)),
        bal_start_ms=int(round(st.BAL_START * 1000.0)),
        sole_half=(ctypes.c_double * 2)(float(st.SOLE_HALF[0]), float(st.SOLE_HALF[1])),
        ground_load=st.GROUND_LOAD,
        lat_ff=int(bool(st.LAT_FF)),
        lean=int(bool(st.LEAN)),
        lean_tau=st.LEAN_TAU,
        lean_tau_x=st.LEAN_TAU_X,
        lean_max=st.LEAN_MAX,
        lean_dead=st.LEAN_DEAD,
        lean_stagger=st.LEAN_STAGGER,
        lean_slew=st.LEAN_SLEW,
        lean_lateral=int(bool(st.LEAN_LATERAL)),
        head_imu_gain=st.HEAD_IMU_GAIN,
        com_deadband=st.COM_DEADBAND,
        k_both_pitch=kb_p,
        tau_lin_pitch=tl_p,
        k_both_roll=kb_r,
        tau_lin_roll=tl_r,
        leg=rig.leg,
    )
    for k, v in overrides.items():
        setattr(cg, k, v)
    return cg


def make_c_inputs(rig, st):
    d = rig.data
    e, _, _ = rig.support()
    com = rig.com_est()
    s = rig.soles()
    cop_meas, loads = rig.cop()
    inp = CInputs()
    inp.dt = rig.model.opt.timestep
    inp.tick = rig.steps
    inp.mass = rig.mass + getattr(rig, "_felt_f", (0.0, None))[0]
    inp.balance_enabled = int(bool(rig.balance))
    inp.still_gate = int(bool(rig.still_gate))
    inp.stage_b_ds = int(bool(getattr(rig, "_stage_b_ds", False)))
    inp.swing = 0 if rig.swing == "L" else (1 if rig.swing == "R" else -1)
    inp.swing_land = int(bool(rig.swing_land))
    inp.swing_parallel = int(bool(rig.swing_parallel))
    inp.swing_ik = int(bool(st.SWING_IK))
    for i in range(2):
        inp.sole_on[i] = int(bool(s[i][1]))
        for k in range(3):
            inp.sole_pos[i][k] = float(s[i][0][k])
        fp = rig.loc(d.xpos[rig.feet[i]])
        inp.foot_pos_xy[i][0] = float(fp[0])
        inp.foot_pos_xy[i][1] = float(fp[1])
        inp.loads[i] = float(loads[i])
    for k in range(3):
        inp.com[k] = float(com[k])
    for k in range(2):
        inp.e[k] = float(e[k])
    inp.cop_valid = int(cop_meas is not None)
    if cop_meas is not None:
        inp.cop_meas[0] = float(cop_meas[0])
        inp.cop_meas[1] = float(cop_meas[1])
    if st.HEAD_IMU_GAIN:
        _, hg, _ = rig.head_imu()
        inp.head_gyro_xy[0] = float(hg[0])
        inp.head_gyro_xy[1] = float(hg[1])
    inp.roll_i_delta = float(getattr(rig, "_rust_roll_i_delta", 0.0))
    return inp


class RustBalanceBridge:
    def __init__(self, rig, mode):
        import sim_tendon as st
        self.st = st
        self.mode = mode
        self.lib = load_lib()
        cg = build_cgains(rig, st)
        pre = rig.torque_to_angle("foot.L_pitch", rig.mass * 9.81 * -st.SOLE_CENTRE[1] / 2.0)
        self.buf = ctypes.create_string_buffer(getattr(self.lib, f"bl_size_{mode}")())
        getattr(self.lib, f"bl_init_{mode}")(self.buf, ctypes.byref(cg), rig.mass, pre)
        self.cout = COutputs()

    def step(self, rig):
        st = self.st
        e, heel, toe = rig.support()
        rig.com_margin = (heel, toe)
        if st.FEEL_LOAD and rig.items:
            rig._felt_update()
        cinp = make_c_inputs(rig, st)
        rig._rust_roll_i_delta = 0.0
        getattr(self.lib, f"bl_step_{self.mode}")(self.buf, ctypes.byref(cinp), ctypes.byref(self.cout))
        o = self.cout
        rig.ankle_off["L"], rig.ankle_off["R"] = o.ankle_off[0], o.ankle_off[1]
        rig.ankle_offset = o.ankle_offset
        for i, side in enumerate("LR"):
            rig.ankle_roll[side] = o.ankle_roll[i] if o.ankle_roll_valid[i] else None
        rig.hip_lean = o.hip_lean
        rig.hip_shift = o.hip_shift
        rig.hip_roll_cmd["L"], rig.hip_roll_cmd["R"] = o.hip_roll_cmd[0], o.hip_roll_cmd[1]
        rig.lean_xy[0], rig.lean_xy[1] = o.lean_xy[0], o.lean_xy[1]
        rig._lean_q = o.lean_q
        rig.com_share = (o.com_share[0], o.com_share[1])
        rig.cop_cmd[0], rig.cop_cmd[1] = o.cop_cmd[0], o.cop_cmd[1]
        rig._com_f = np.array([o.com_f[0], o.com_f[1]])
        rig._com_v = np.array([o.com_v[0], o.com_v[1]])
        rig._still = o.still
        rig._quiet = o.quiet


def record_and_compare(scenes=("stand", "push30", "onefoot", "step", "walk"), **overrides):
    sys.path.insert(0, HERE)
    import sim_tendon as st
    lib = load_lib()
    rig = st.Rig()
    pre = rig.torque_to_angle("foot.L_pitch", rig.mass * 9.81 * -st.SOLE_CENTRE[1] / 2.0)

    max_err = {"f64": 0.0, "f32": 0.0}
    for sc in scenes:
        rig.reset()
        trace = []
        orig_bl = rig.balance_loop
        try:
            def wrapped_bl():
                cinp = make_c_inputs(rig, st)
                rig._rust_roll_i_delta = 0.0
                orig_bl()
                trace.append((
                    cinp,
                    dict(
                        ankle_off=(rig.ankle_off["L"], rig.ankle_off["R"]),
                        ankle_offset=rig.ankle_offset,
                        ankle_roll=(rig.ankle_roll["L"], rig.ankle_roll["R"]),
                        hip_lean=rig.hip_lean,
                        hip_shift=rig.hip_shift,
                        hip_roll_cmd=(rig.hip_roll_cmd["L"], rig.hip_roll_cmd["R"]),
                        lean_xy=(float(rig.lean_xy[0]), float(rig.lean_xy[1])),
                        lean_q=float(rig._lean_q),
                        com_share=(float(rig.com_share[0]), float(rig.com_share[1])),
                        cop_cmd=(float(rig.cop_cmd[0]), float(rig.cop_cmd[1])),
                        still=rig._still,
                        quiet=rig._quiet,
                    ),
                ))

            rig.balance_loop = wrapped_bl
            fn = dict((k, f) for k, _, _, f in st.scenarios())[sc]
            with contextlib.redirect_stdout(io.StringIO()):
                fn(rig)
        finally:
            rig.balance_loop = orig_bl

        cg = build_cgains(rig, st, **overrides)
        for mode in ("f64", "f32"):
            buf = ctypes.create_string_buffer(getattr(lib, f"bl_size_{mode}")())
            getattr(lib, f"bl_init_{mode}")(buf, ctypes.byref(cg), rig.mass, pre)
            cout = COutputs()
            sc_max, sc_timer = 0.0, 0.0
            for cinp, py_out in trace:
                getattr(lib, f"bl_step_{mode}")(buf, ctypes.byref(cinp), ctypes.byref(cout))
                ar_l = cout.ankle_roll[0] if cout.ankle_roll_valid[0] else None
                ar_r = cout.ankle_roll[1] if cout.ankle_roll_valid[1] else None
                assert (ar_l is None) == (py_out["ankle_roll"][0] is None)
                assert (ar_r is None) == (py_out["ankle_roll"][1] is None)
                diffs = [
                    abs(cout.ankle_off[0] - py_out["ankle_off"][0]),
                    abs(cout.ankle_off[1] - py_out["ankle_off"][1]),
                    abs(cout.ankle_offset - py_out["ankle_offset"]),
                    0.0 if ar_l is None else abs(ar_l - py_out["ankle_roll"][0]),
                    0.0 if ar_r is None else abs(ar_r - py_out["ankle_roll"][1]),
                    abs(cout.hip_lean - py_out["hip_lean"]),
                    abs(cout.hip_shift - py_out["hip_shift"]),
                    abs(cout.hip_roll_cmd[0] - py_out["hip_roll_cmd"][0]),
                    abs(cout.hip_roll_cmd[1] - py_out["hip_roll_cmd"][1]),
                    abs(cout.lean_xy[0] - py_out["lean_xy"][0]),
                    abs(cout.lean_xy[1] - py_out["lean_xy"][1]),
                    abs(cout.lean_q - py_out["lean_q"]),
                    abs(cout.com_share[0] - py_out["com_share"][0]),
                    abs(cout.com_share[1] - py_out["com_share"][1]),
                    abs(cout.cop_cmd[0] - py_out["cop_cmd"][0]),
                    abs(cout.cop_cmd[1] - py_out["cop_cmd"][1]),
                ]
                sc_max = max(sc_max, max(diffs))
                sc_timer = max(sc_timer, abs(cout.still - py_out["still"]), abs(cout.quiet - py_out["quiet"]))
            max_err[mode] = max(max_err[mode], sc_max)
            tag = ",".join(f"{k}={v}" for k, v in overrides.items()) or "default"
            print(f"RECORDED {sc:8s} {mode} ({tag}, steps={len(trace)}): max_ctrl_err={sc_max:.3e}, max_timer_err={sc_timer:.3e}")
    return max_err


def closed_loop_check():
    sys.path.insert(0, HERE)
    import sim_tendon as st
    base = json.load(open(os.path.join(REPO, "sim", "baseline.json")))["gauntlet"]
    scenes = ("stand", "push10", "push20", "push30", "push40", "lean15", "gust", "onefoot", "shift", "step", "walk")
    for mode in ("f64", "f32"):
        st.RUST_BALANCE = mode
        rig = st.Rig()
        for sc in scenes:
            rig.reset()
            fn = dict((k, f) for k, _, _, f in st.scenarios())[sc]
            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                fn(rig)
                rig.report(sc, top=2)
            txt = buf.getvalue()
            flags_line = [ln.strip() for ln in txt.splitlines() if ln.strip().startswith("flags:")]
            flags = flags_line[-1].replace("flags:", "").strip() if flags_line else "none"
            standing = rig.standing()
            energy = sum(s["e_j"] for s in rig.stats.values())
            b = base[sc]
            b_stand = b["outcome"] == "STANDS"
            assert standing == b_stand, f"{mode} {sc}: standing {standing} != {b_stand}"
            assert flags == b["flags"], f"{mode} {sc}: flags '{flags}' != '{b['flags']}'"
            print(f"SIL {mode} {sc:8s}: STANDS={standing} E={energy:6.1f} J (base {b['energy_j']:6.1f} J) | flags={flags}")
    # Also verify non-default BAL_TAU=0.12 propagates to Rust and matches Python
    st.BAL_TAU = 0.12
    st.RUST_BALANCE = ""
    r_py = st.Rig(); r_py.reset()
    with contextlib.redirect_stdout(io.StringIO()):
        dict((k, f) for k, _, _, f in st.scenarios())["push30"](r_py)
    e_py = sum(s["e_j"] for s in r_py.stats.values())
    st.RUST_BALANCE = "f64"
    r_rs = st.Rig(); r_rs.reset()
    with contextlib.redirect_stdout(io.StringIO()):
        dict((k, f) for k, _, _, f in st.scenarios())["push30"](r_rs)
    e_rs = sum(s["e_j"] for s in r_rs.stats.values())
    assert abs(e_py - e_rs) < 1e-6, f"BAL_TAU=0.12 mismatch: py={e_py} rs={e_rs}"
    print(f"SIL f64 push30 BAL_TAU=0.12: py={e_py:.2f} J, rs={e_rs:.2f} J (matched)")
    st.BAL_TAU = 0.03
    st.RUST_BALANCE = ""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--recorded", action="store_true")
    ap.add_argument("--closed-loop", action="store_true")
    args = ap.parse_args()
    if args.recorded:
        errs = record_and_compare()
        assert errs["f64"] < 1e-9, f"f64 max_err {errs['f64']} >= 1e-9"
        for mut in (dict(cp_gain=1.5), dict(bal_tau=0.12), dict(roll_kd=0.5), dict(cp_ki=1.0)):
            scene = ("onefoot",) if "roll_kd" in mut else ("push30",)
            bad = record_and_compare(scenes=scene, **mut)
            assert bad["f64"] > 1e-4, f"expected failure for {mut}, got {bad['f64']}"
            print(f"GAIN_MUTATION_CAUGHT {mut} -> max_err={bad['f64']:.3e}")
    if args.closed_loop:
        closed_loop_check()


if __name__ == "__main__":
    main()
