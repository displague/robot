#!/usr/bin/env python3
"""
bench_capture.py - Host capture and T0 calibration tool for the ESP32-S3 bench logger (docs/53).

Captures USB-serial CSV lines from firmware/bench_logger to:
  bench/logs/<test>-<yyyymmdd>-<nn>.csv
  bench/logs/<test>-<yyyymmdd>-<nn>.json

Also provides T0 calibration mode (load cells with known plate masses; ACS758
current gain/offset from a series multimeter reading).
"""
from __future__ import annotations

import argparse
import csv
import datetime as dt
import glob
import io
import json
import os
import sys
from typing import Any, Iterable

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)

DOCS53_COLS = (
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

RAW_COLS = (
    "raw_i_adc",
    "raw_hx1",
    "raw_hx2",
    "raw_enc_gear",
    "raw_enc_drum",
    "raw_enc_lever",
    "fault_code",
)

ALL_COLS = DOCS53_COLS + RAW_COLS


def next_run_paths(out_dir: str, test: str, date_str: str | None = None) -> tuple[str, str]:
    """Return next (<csv_path>, <json_path>) named <test>-<yyyymmdd>-<nn> in out_dir."""
    d = date_str or dt.date.today().strftime("%Y%m%d")
    os.makedirs(out_dir, exist_ok=True)
    existing = glob.glob(os.path.join(out_dir, f"{test}-{d}-*.csv"))
    nums = []
    for p in existing:
        stem = os.path.splitext(os.path.basename(p))[0]
        tail = stem.rsplit("-", 1)[-1]
        if tail.isdigit():
            nums.append(int(tail))
    nn = (max(nums) + 1) if nums else 1
    stem = os.path.join(out_dir, f"{test}-{d}-{nn:02d}")
    return stem + ".csv", stem + ".json"


def build_sidecar(
    test: str,
    date_iso: str | None = None,
    operator: str = "",
    room_c: float = 25.0,
    driver: str = "BTS7960",
    calibration: str = "",
    geometry: dict[str, Any] | None = None,
    load: dict[str, Any] | None = None,
    setting: dict[str, Any] | None = None,
    notes: str = "",
) -> dict[str, Any]:
    """Build a complete docs/53 .json sidecar including terminals, fan, cycle, and mark_slip_mm."""
    geom = {
        "lever_line_mm": 150.0,
        "lever_plate_mm": 300.0,
        "drum_r_mm": 15.0,
        "ratio": 40.0,
        "line_len_m": 1.0,
        "wrap_deg": 90.0,
        "guide": "alumina",
    }
    if geometry:
        geom.update({k: v for k, v in geometry.items() if v is not None})
    sett: dict[str, Any] = {
        "preload": None,
        "current_limit_a": 30.0,
        "terminals": None,
        "fan": False,
        "cycle": None,
        "mark_slip_mm": None,
    }
    if setting:
        sett.update(setting)
    return {
        "test": test,
        "date": date_iso or dt.date.today().isoformat(),
        "operator": operator,
        "room_c": float(room_c),
        "driver": driver,
        "calibration": calibration,
        "geometry": geom,
        "load": load or {"plates": 0, "grams": 0},
        "setting": sett,
        "notes": notes,
    }


def capture_lines(
    lines: Iterable[str],
    out_dir: str,
    sidecar: dict[str, Any],
    date_str: str | None = None,
) -> tuple[str, str, int]:
    """Parse firmware CSV lines into docs/53 <test>-<yyyymmdd>-<nn>.csv and .json."""
    csv_path, json_path = next_run_paths(out_dir, sidecar["test"], date_str=date_str)
    header: list[str] | None = None
    written = 0
    with open(csv_path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=ALL_COLS)
        writer.writeheader()
        for raw_line in lines:
            s = raw_line.strip()
            if not s or s.startswith("#"):
                continue
            parts = [p.strip() for p in s.split(",")]
            if header is None and parts[0] == "t_s":
                header = parts
                continue
            cols = header or list(ALL_COLS)
            row = {c: "" for c in ALL_COLS}
            for k, val in zip(cols, parts):
                if k in row:
                    row[k] = val
            writer.writerow(row)
            written += 1
    with open(json_path, "w") as f:
        json.dump(sidecar, f, indent=2)
    return csv_path, json_path, written


def t0_calibrate_load_cell(raw_counts: list[float], known_masses_kg: list[float]) -> dict[str, float]:
    """Fit linear load cell calibration F_n = (raw - offset) * n_per_count."""
    if len(raw_counts) < 2 or len(raw_counts) != len(known_masses_kg):
        raise ValueError("Need at least 2 matching (raw_counts, known_masses_kg) points")
    forces = np.asarray(known_masses_kg, dtype=float) * 9.80665
    raw = np.asarray(raw_counts, dtype=float)
    slope, intercept = np.polyfit(raw, forces, 1)
    if slope == 0:
        raise ValueError("Zero load cell slope")
    offset = -intercept / slope
    return {"offset_counts": float(offset), "n_per_count": float(slope)}


def t0_calibrate_current(raw_adc: list[float], multimeter_amps: list[float]) -> dict[str, float]:
    """Fit linear ACS758 calibration I_a = (raw - zero_adc) * a_per_count."""
    if len(raw_adc) < 2 or len(raw_adc) != len(multimeter_amps):
        raise ValueError("Need at least 2 matching (raw_adc, multimeter_amps) points")
    amps = np.asarray(multimeter_amps, dtype=float)
    raw = np.asarray(raw_adc, dtype=float)
    slope, intercept = np.polyfit(raw, amps, 1)
    if slope == 0:
        raise ValueError("Zero current sensor slope")
    zero_adc = -intercept / slope
    return {"zero_adc": float(zero_adc), "a_per_count": float(slope)}


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Capture bench logs or run T0 calibration")
    sub = ap.add_subparsers(dest="cmd", required=True)

    cap = sub.add_parser("capture", help="Capture CSV stream to bench/logs/")
    cap.add_argument("--port", help="Serial port (e.g. /dev/ttyACM0); omit with --input")
    cap.add_argument("--baud", type=int, default=115200)
    cap.add_argument("--input", help="Read CSV lines from a local file instead of serial")
    cap.add_argument("--out-dir", default=os.path.join(ROOT, "bench", "logs"))
    cap.add_argument("--test", required=True)
    cap.add_argument("--room-c", type=float, default=25.0)
    cap.add_argument("--driver", default="BTS7960", choices=["BTS7960", "VNH5019"])
    cap.add_argument("--calibration", default="")
    cap.add_argument("--terminals", choices=["open", "shorted"], default=None)
    cap.add_argument("--fan", action="store_true")
    cap.add_argument("--cycle", type=int, default=None)
    cap.add_argument("--guide", default="alumina")
    cap.add_argument("--wrap-deg", type=float, default=90.0)
    cap.add_argument("--notes", default="")

    t0p = sub.add_parser("t0", help="Compute T0 load cell and ACS758 calibrations")
    t0p.add_argument("--raw-hx", nargs="+", type=float, required=True)
    t0p.add_argument("--masses-kg", nargs="+", type=float, required=True)
    t0p.add_argument("--raw-adc", nargs="+", type=float, required=True)
    t0p.add_argument("--amps", nargs="+", type=float, required=True)
    t0p.add_argument("--out", required=True)

    args = ap.parse_args(argv)
    if args.cmd == "t0":
        cal = {
            "date": dt.date.today().isoformat(),
            "load_cell": t0_calibrate_load_cell(args.raw_hx, args.masses_kg),
            "acs758": t0_calibrate_current(args.raw_adc, args.amps),
        }
        os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
        with open(args.out, "w") as f:
            json.dump(cal, f, indent=2)
        print(f"wrote {args.out}")
        return 0

    sidecar = build_sidecar(
        test=args.test,
        room_c=args.room_c,
        driver=args.driver,
        calibration=args.calibration,
        geometry={"guide": args.guide, "wrap_deg": args.wrap_deg},
        setting={
            "terminals": args.terminals,
            "fan": args.fan,
            "cycle": args.cycle,
        },
        notes=args.notes,
    )
    if args.input:
        with open(args.input) as f:
            csv_p, json_p, n = capture_lines(f, args.out_dir, sidecar)
    elif args.port:
        try:
            import serial  # type: ignore
        except ImportError as exc:
            print(f"pyserial required for --port capture: {exc}", file=sys.stderr)
            return 1
        with serial.Serial(args.port, args.baud, timeout=0.5) as ser:
            ser.write(b"HB\n")
            lines = (io.TextIOWrapper(ser, encoding="utf-8", errors="replace"))
            csv_p, json_p, n = capture_lines(lines, args.out_dir, sidecar)
    else:
        print("Specify --input or --port", file=sys.stderr)
        return 1
    print(f"captured {n} rows -> {csv_p} + {json_p}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
