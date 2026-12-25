#!/usr/bin/env python3
"""Paired 2%-jitter evaluation for relaxed-control experiments (docs/59).

Usage:
    python tools/relaxed_eval.py run 5x2 out.json [KEY=VAL ...]
    python tools/relaxed_eval.py run chain_repeats out.json [KEY=VAL ...]
    python tools/relaxed_eval.py cmp base.json var.json
    python tools/relaxed_eval.py cmp_chain base.json var.json
"""
from concurrent.futures import ProcessPoolExecutor
import contextlib
import io
import json
import math
import os
import re
import sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
JITTER_KEYS = [
    "CP_GAIN", "CP_KI", "BAL_TAU", "ROLL_KP", "ROLL_KD",
    "TP_A", "TP_B", "STEP_LEN", "HOVER_H", "LAND_LOAD", "KG", "KDG",
]


def _apply_jitter(st, jitter_seed):
    rng = np.random.default_rng(jitter_seed)
    for k in JITTER_KEYS:
        v = getattr(st, k)
        dv = 0.02 * (abs(v) if abs(v) > 0.05 else 0.05) * float(rng.standard_normal())
        nv = v + dv
        if k in ("BAL_TAU", "TP_A", "TP_B", "STEP_LEN", "HOVER_H", "LAND_LOAD", "KG", "KDG"):
            nv = max(1e-4, nv)
        setattr(st, k, nv)


def run_one(task):
    scene, noslip, floor_mu, seed, extra_kvs = task
    os.chdir(REPO)
    if HERE not in sys.path:
        sys.path.insert(0, HERE)
    import importlib
    import sim_tendon as st
    importlib.reload(st)
    st.NOSLIP = noslip
    st.FLOOR_MU = floor_mu
    for k, v in extra_kvs:
        setattr(st, k, v)
    if seed is not None:
        _apply_jitter(st, seed)

    rig = st.Rig()
    rig.reset()
    fn = dict((k, f) for k, _, _, f in st.scenarios())[scene]
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        fn(rig)
    txt = buf.getvalue()

    energy = sum(s["e_j"] for s in rig.stats.values())
    slip_deg = max(math.degrees(s["slip"]) for s in rig.stats.values())
    hot_s = max(s["hot_max"] for s in rig.stats.values())
    min_sf = min(
        (w["p"]["break_n"] / max(s["fA"], s["fB"], 1e-9))
        for w in rig.w
        for s in (rig.stats[w["name"]],)
    )
    matches = re.findall(
        r"placed at t=([\d.]+) s, (-?\d+) mm ahead of the other \(planned (-?\d+)\)", txt
    )
    return dict(
        scene=scene, noslip=noslip, floor_mu=floor_mu, seed=seed,
        standing=rig.standing(), energy=energy, slip_deg=slip_deg,
        hot_s=hot_s, min_sf=min_sf,
        times=[float(t) for t, _, _ in matches],
        errs=[int(a) - int(b) for _, a, b in matches],
    )


def run_chain_one(task):
    chain_seed, jitter_seed, extra_kvs = task
    os.chdir(REPO)
    if HERE not in sys.path:
        sys.path.insert(0, HERE)
    import importlib
    import chain as ch
    import export_mjcf
    item, order = ch.order_for(chain_seed)
    export_mjcf.ITEMS = ch.items_for(item)
    export_mjcf.STOOLS = 4
    import sim_tendon as st
    importlib.reload(st)
    st.STOOL_HALF = export_mjcf.STOOL_HALF
    for k, v in extra_kvs:
        setattr(st, k, v)
    _apply_jitter(st, 1000 + jitter_seed)

    r = st.Rig()
    r.reset()
    segs, _, carry = ch.segments(st, r, item)
    peak = [0.0]

    def hook(_r):
        peak[0] = max(peak[0], max(_r.held_load(h, n) for h, n in carry))

    r.hook = hook
    failed = None
    with contextlib.redirect_stdout(io.StringIO()):
        for name in order:
            try:
                segs[name](r)
                if ch.HANDBACK:
                    r.to_stand()
                if not r.standing():
                    raise ch.Fail("fell")
            except ch.Fail:
                failed = name
                break
    return dict(
        chain_seed=chain_seed, item=item, jitter_seed=jitter_seed,
        ok=(failed is None), failed=failed,
        energy=sum(s["e_j"] for s in r.stats.values()),
        hand_peak=peak[0], time=r.data.time,
    )


def run_suite(mode, out_json, extra_kvs):
    if mode == "5x2":
        cases = [
            ("push10", "push10", 0, None), ("push20", "push20", 0, None),
            ("push30", "push30", 0, None), ("push40", "push40", 0, None),
            ("gust", "gust", 0, None), ("sit45", "sit45", 0, None),
            ("step", "step", 0, None), ("walk", "walk", 0, None),
            ("step_held", "step", 5, None),
        ]
        tasks = [(sc, ns, mu, s, extra_kvs) for _, sc, ns, mu in cases for s in range(5)]
        with ProcessPoolExecutor(max_workers=8) as pool:
            results = list(pool.map(run_one, tasks))
        data, idx = {}, 0
        for label, _, _, _ in cases:
            data[label] = results[idx : idx + 5]
            idx += 5
    elif mode == "chain_repeats":
        chain_seeds = [2, 5, 6]
        tasks = [(cs, js, extra_kvs) for cs in chain_seeds for js in range(5)]
        with ProcessPoolExecutor(max_workers=8) as pool:
            results = list(pool.map(run_chain_one, tasks))
        data, idx = {}, 0
        for cs in chain_seeds:
            data[f"seed_{cs}"] = results[idx : idx + 5]
            idx += 5
    else:
        raise SystemExit(f"unknown mode {mode}")
    with open(out_json, "w") as f:
        json.dump(data, f, indent=2)
    print(f"Wrote {out_json}")


def compare(base_json, var_json):
    base, var = json.load(open(base_json)), json.load(open(var_json))
    for label in base:
        b_rows, v_rows = base[label], var[label]
        b_ok = sum(1 for r in b_rows if r["standing"])
        v_ok = sum(1 for r in v_rows if r["standing"])
        diffs = [v["energy"] - b["energy"] for b, v in zip(b_rows, v_rows)]
        mean_d = float(np.mean(diffs))
        se_d = float(np.std(diffs, ddof=1) / math.sqrt(len(diffs)))
        neg = sum(1 for d in diffs if d < 0)
        print(
            f"{label:12s}: stand {v_ok}/{len(v_rows)} (base {b_ok}/{len(b_rows)}) | "
            f"dE {mean_d:+6.1f} +- {se_d:4.1f} J ({neg}/{len(diffs)} <0) | "
            f"slip {max(r['slip_deg'] for r in v_rows):4.1f} (base {max(r['slip_deg'] for r in b_rows):4.1f}) | "
            f"SF {min(r['min_sf'] for r in v_rows):3.1f} (base {min(r['min_sf'] for r in b_rows):3.1f}) | "
            f"hot {max(r['hot_s'] for r in v_rows):4.2f} (base {max(r['hot_s'] for r in b_rows):4.2f})"
        )


def compare_chain(base_json, var_json):
    base, var = json.load(open(base_json)), json.load(open(var_json))
    for label in base:
        b_rows, v_rows = base[label], var[label]
        b_ok = sum(1 for r in b_rows if r["ok"])
        v_ok = sum(1 for r in v_rows if r["ok"])
        diffs = [v["energy"] - b["energy"] for b, v in zip(b_rows, v_rows)]
        pdiffs = [v["hand_peak"] - b["hand_peak"] for b, v in zip(b_rows, v_rows)]
        mean_d = float(np.mean(diffs))
        se_d = float(np.std(diffs, ddof=1) / math.sqrt(len(diffs)))
        mean_p = float(np.mean(pdiffs))
        se_p = float(np.std(pdiffs, ddof=1) / math.sqrt(len(pdiffs)))
        neg = sum(1 for d in diffs if d < 0)
        print(
            f"{label:8s} ({b_rows[0]['item']:9s}): ok {v_ok}/5 (base {b_ok}/5) | "
            f"dE {mean_d:+6.1f} +- {se_d:5.1f} J ({neg}/5 <0) | "
            f"dPeak {mean_p:+5.1f} +- {se_p:4.1f} N "
            f"(base {np.mean([r['hand_peak'] for r in b_rows]):.0f}, var {np.mean([r['hand_peak'] for r in v_rows]):.0f})"
        )


def main():
    cmd = sys.argv[1]
    if cmd == "run":
        extra = [(k, eval(v)) for k, v in (a.split("=", 1) for a in sys.argv[4:])]
        run_suite(sys.argv[2], sys.argv[3], extra)
    elif cmd == "cmp":
        compare(sys.argv[2], sys.argv[3])
    elif cmd == "cmp_chain":
        compare_chain(sys.argv[2], sys.argv[3])
    else:
        raise SystemExit(f"unknown cmd {cmd}")


if __name__ == "__main__":
    main()
