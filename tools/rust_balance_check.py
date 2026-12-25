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

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
LIB_PATH = os.path.join(REPO, "firmware", "balance_loop_rs", "target", "release", "libbalance_loop_rs.so")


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
        ("still", ctypes.c_double),
        ("quiet", ctypes.c_double),
        ("ankle_roll_valid", ctypes.c_uint8 * 2),
        ("fault", ctypes.c_uint8),
    ]


def load_lib():
    lib = ctypes.CDLL(LIB_PATH)
    lib.bl_size_f64.restype = ctypes.c_size_t
    lib.bl_size_f32.restype = ctypes.c_size_t
    for suffix in ("f64", "f32"):
        getattr(lib, f"bl_init_{suffix}").argtypes = [
            ctypes.c_void_p,
            ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_double,
            ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_double,
        ]
        getattr(lib, f"bl_step_{suffix}").argtypes = [
            ctypes.c_void_p, ctypes.POINTER(CInputs), ctypes.POINTER(COutputs)
        ]
    return lib


def foot_params(rig):
    def kb_tl(name):
        p = rig.by_name[name]["p"]
        n_rp = p["tackle"] * p["r_p"]
        return 2.0 * p["k"] * n_rp ** 2, 2.0 * p["pre"] * n_rp
    return (*kb_tl("foot.L_pitch"), *kb_tl("foot.L_roll"))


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
    return inp


def record_and_compare(scenes=("stand", "push30", "onefoot"), cp_gain=1.0):
    sys.path.insert(0, HERE)
    import sim_tendon as st
    lib = load_lib()
    rig = st.Rig()
    kb_p, tl_p, kb_r, tl_r = foot_params(rig)
    pre = rig.torque_to_angle("foot.L_pitch", rig.mass * 9.81 * -st.SOLE_CENTRE[1] / 2.0)

    max_err = {"f64": 0.0, "f32": 0.0}
    for sc in scenes:
        rig.reset()
        trace = []
        orig_bl = rig.balance_loop
        try:
            def wrapped_bl():
                cinp = make_c_inputs(rig, st)
                orig_bl()
                trace.append((
                    cinp,
                    dict(
                        ankle_off=(rig.ankle_off["L"], rig.ankle_off["R"]),
                        ankle_offset=rig.ankle_offset,
                        hip_lean=rig.hip_lean,
                        hip_shift=rig.hip_shift,
                        hip_roll_cmd=(rig.hip_roll_cmd["L"], rig.hip_roll_cmd["R"]),
                        lean_xy=(float(rig.lean_xy[0]), float(rig.lean_xy[1])),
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

        for mode in ("f64", "f32"):
            buf = ctypes.create_string_buffer(getattr(lib, f"bl_size_{mode}")())
            getattr(lib, f"bl_init_{mode}")(buf, kb_p, tl_p, kb_r, tl_r, rig.leg, rig.mass, pre, cp_gain)
            cout = COutputs()
            sc_max, sc_timer = 0.0, 0.0
            for cinp, py_out in trace:
                getattr(lib, f"bl_step_{mode}")(buf, ctypes.byref(cinp), ctypes.byref(cout))
                diffs = [
                    abs(cout.ankle_off[0] - py_out["ankle_off"][0]),
                    abs(cout.ankle_off[1] - py_out["ankle_off"][1]),
                    abs(cout.ankle_offset - py_out["ankle_offset"]),
                    abs(cout.hip_lean - py_out["hip_lean"]),
                    abs(cout.hip_shift - py_out["hip_shift"]),
                    abs(cout.hip_roll_cmd[0] - py_out["hip_roll_cmd"][0]),
                    abs(cout.hip_roll_cmd[1] - py_out["hip_roll_cmd"][1]),
                    abs(cout.lean_xy[0] - py_out["lean_xy"][0]),
                    abs(cout.lean_xy[1] - py_out["lean_xy"][1]),
                    abs(cout.com_share[0] - py_out["com_share"][0]),
                    abs(cout.com_share[1] - py_out["com_share"][1]),
                    abs(cout.cop_cmd[0] - py_out["cop_cmd"][0]),
                    abs(cout.cop_cmd[1] - py_out["cop_cmd"][1]),
                ]
                sc_max = max(sc_max, max(diffs))
                sc_timer = max(sc_timer, abs(cout.still - py_out["still"]), abs(cout.quiet - py_out["quiet"]))
            max_err[mode] = max(max_err[mode], sc_max)
            print(f"RECORDED {sc:8s} {mode} (cp_gain={cp_gain}, steps={len(trace)}): max_ctrl_err={sc_max:.3e}, max_timer_err={sc_timer:.3e}")
    return max_err


class RustBalanceBridge:
    def __init__(self, rig, mode):
        import sim_tendon as st
        self.st = st
        self.mode = mode
        self.lib = load_lib()
        kb_p, tl_p, kb_r, tl_r = foot_params(rig)
        pre = rig.torque_to_angle("foot.L_pitch", rig.mass * 9.81 * -st.SOLE_CENTRE[1] / 2.0)
        self.buf = ctypes.create_string_buffer(getattr(self.lib, f"bl_size_{mode}")())
        getattr(self.lib, f"bl_init_{mode}")(self.buf, kb_p, tl_p, kb_r, tl_r, rig.leg, rig.mass, pre, st.CP_GAIN)
        self.cout = COutputs()

    def step(self, rig):
        st = self.st
        e, heel, toe = rig.support()
        rig.com_margin = (heel, toe)
        if st.FEEL_LOAD and rig.items:
            rig._felt_update()
        cinp = make_c_inputs(rig, st)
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
        rig._still = o.still
        rig._quiet = o.quiet


def closed_loop_check():
    sys.path.insert(0, HERE)
    import sim_tendon as st
    base = json.load(open(os.path.join(REPO, "sim", "baseline.json")))["gauntlet"]
    scenes = ("stand", "push10", "push20", "push30", "push40", "lean15", "gust", "onefoot", "shift")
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
    st.RUST_BALANCE = ""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--recorded", action="store_true")
    ap.add_argument("--closed-loop", action="store_true")
    args = ap.parse_args()
    if args.recorded:
        errs = record_and_compare()
        assert errs["f64"] < 1e-9, f"f64 max_err {errs['f64']} >= 1e-9"
        bad = record_and_compare(scenes=("push30",), cp_gain=1.5)
        assert bad["f64"] > 1e-3, f"expected failure when cp_gain=1.5, got {bad['f64']}"
        print(f"GAIN_MUTATION_CAUGHT cp_gain=1.5 -> max_err={bad['f64']:.3e}")
    if args.closed_loop:
        closed_loop_check()


if __name__ == "__main__":
    main()
