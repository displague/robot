#!/usr/bin/env python3
"""Measure step-by-step and grid parity between tools/sim_tendon.py and tools/sim_tendon_rs."""
import argparse
import os
import subprocess
import sys
import tempfile

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(REPO, "tools"))
import sim_tendon as st

RS_BIN = os.path.join(REPO, "tools", "sim_tendon_rs", "target", "release", "sim_tendon_rs")
MASSES_ARG = (
    "20kg=,"
    "775=sim/masses/rollup_775.json,"
    "775_small=sim/masses/rollup_775_small.json,"
    "775_layout=sim/masses/rollup_775_layout.json,"
    "bldc=sim/masses/rollup_bldc.json,"
    "bldc_layout=sim/masses/rollup_bldc_layout.json,"
    "worm=sim/masses/rollup_worm.json"
)


def run_py_trace(scene, noslip, perturb=0.0):
    st.NOSLIP = noslip
    rig = st.Rig()
    rows = []

    def hook(r):
        _, loads = r.cop()
        e_j = sum(s["e_j"] for s in r.stats.values())
        rows.append((r.data.time, e_j, loads[0], loads[1], r.data.qpos.copy()))

    rig.reset()
    if perturb != 0.0:
        rig.data.qpos[0] += perturb
        import mujoco
        mujoco.mj_forward(rig.model, rig.data)
    rig.hook = hook
    fn = dict((k, f) for k, _, _, f in st.scenarios())[scene]
    fn(rig)
    return rows


def run_rs_trace(scene, noslip, trace_path):
    cmd = [RS_BIN, "--only", scene, f"NOSLIP={noslip}", "--dump-trace", trace_path]
    env = os.environ.copy()
    env["LD_LIBRARY_PATH"] = (
        os.path.dirname(st.mujoco.__file__)
        + (":" + env["LD_LIBRARY_PATH"] if env.get("LD_LIBRARY_PATH") else "")
    )
    subprocess.run(cmd, cwd=REPO, env=env, check=True, stdout=subprocess.DEVNULL)
    rows = []
    with open(trace_path) as f:
        for line in f:
            parts = [float(x) for x in line.strip().split(",")]
            rows.append((parts[0], parts[1], parts[2], parts[3], parts[4:]))
    return rows


def compare_traces(py_rows, rs_rows):
    n = min(len(py_rows), len(rs_rows))
    max_qpos = 0.0
    max_load = 0.0
    max_energy = 0.0
    for i in range(n):
        _, pe, pl0, pl1, pq = py_rows[i]
        _, re, rl0, rl1, rq = rs_rows[i]
        max_energy = max(max_energy, abs(pe - re))
        max_load = max(max_load, abs(pl0 - rl0), abs(pl1 - rl1))
        for a, b in zip(pq, rq):
            max_qpos = max(max_qpos, abs(a - b))
    return len(py_rows), len(rs_rows), max_qpos, max_load, max_energy


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--fast", action="store_true", help="Only run stand/push30/step at NOSLIP=0")
    args = ap.parse_args()

    scenes = ["stand", "push30", "step"] if args.fast else ["stand", "push30", "step", "walk"]
    noslips = [0] if args.fast else [0, 5]

    with tempfile.TemporaryDirectory() as td:
        for ns in noslips:
            for sc in scenes:
                py_rows = run_py_trace(sc, ns)
                rs_rows = run_rs_trace(sc, ns, os.path.join(td, f"{sc}_{ns}.csv"))
                np_, nr, dq, dl, de = compare_traces(py_rows, rs_rows)
                print(
                    f"PARITY {sc:6s} NOSLIP={ns}: steps py={np_} rs={nr} | "
                    f"max |dqpos|={dq:.3e} rad/m, max |dload|={dl:.3e} N, max |denergy|={de:.3e} J"
                )
                if args.fast:
                    if sc == "push30" and (np_ != nr or dq > 1e-5 or dl > 1e-3 or de > 1e-4):
                        sys.exit(1)
                    if sc == "stand" and (np_ != nr or dq > 0.01 or dl > 0.5 or de > 0.1):
                        sys.exit(1)
                    if sc == "step" and abs(np_ - nr) > 1000:
                        sys.exit(1)


if __name__ == "__main__":
    main()
