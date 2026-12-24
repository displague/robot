#!/usr/bin/env python3
"""Dump export_mjcf.build() XML and winch metadata for sim_tendon_rs."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import export_mjcf

if "--stiff-mini" in sys.argv:
    export_mjcf.STIFF_MINI = True

xml, winches, _ = export_mjcf.build()
out = sys.stdout
out.write(f"WINCHES {len(winches)}\n")
for name, p, host in winches:
    m = p["motor"]
    vals = [
        name, host,
        repr(p["r_p"]), repr(p["r_d"]), repr(p["tackle"]), repr(p["k"]), repr(p["pre"]),
        repr(p["t_clutch"]), repr(p["t_hold"]), repr(p["t_stall"]), repr(p["w_noload"]),
        repr(p["i_stall"]), repr(p["volt"]), repr(p["r_ohm"]), repr(p["eta"]),
        "1" if p["bldc"] else "0", repr(p["f_cont"]), repr(p["break_n"]),
        repr(p["kg_scale"]), repr(m.cont_fraction),
    ]
    out.write(" ".join(vals) + "\n")
xml_bytes = xml.encode("utf-8")
out.write(f"XML {len(xml_bytes)}\n")
out.flush()
sys.stdout.buffer.write(xml_bytes)
sys.stdout.buffer.flush()
