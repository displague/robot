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
import json
import os
import sys
import time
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
    operator: str | None = None,
    room_c: float | None = None,
    driver: str | None = None,
    calibration: str | None = None,
    geometry: dict[str, Any] | None = None,
    load: dict[str, Any] | None = None,
    setting: dict[str, Any] | None = None,
    notes: str = "",
) -> dict[str, Any]:
    """Build a docs/53 .json sidecar without inventing unentered geometry/room defaults."""
    geom = {
        "lever_line_mm": None,
        "lever_plate_mm": None,
        "drum_r_mm": None,
        "ratio": None,
        "line_len_m": None,
        "wrap_deg": None,
        "guide": None,
    }
    if geometry:
        geom.update({k: v for k, v in geometry.items() if v is not None})
    sett: dict[str, Any] = {
        "preload": None,
        "current_limit_a": None,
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
        "room_c": float(room_c) if room_c is not None else None,
        "driver": driver,
        "calibration": calibration,
        "geometry": geom,
        "load": load,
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


def format_cal_command(cal: dict[str, Any]) -> str:
    """Format a 9-arg CAL command from a T0 calibration JSON; requires all sensor calibrations."""
    missing = [k for k in ("acs758", "load_cell_1", "load_cell_2", "vbus_v_per_count", "analog_encoder") if k not in cal]
    if missing:
        raise ValueError(f"Calibration JSON missing required field(s): {', '.join(missing)}")
    acs = cal["acs758"]
    lc1 = cal["load_cell_1"]
    lc2 = cal["load_cell_2"]
    vbus_scale = cal["vbus_v_per_count"]
    ang = cal["analog_encoder"]
    return (
        f"CAL {acs['zero_adc']:.6g} {acs['a_per_count']:.6g} {vbus_scale:.6g} "
        f"{lc1['offset_counts']:.6g} {lc1['n_per_count']:.6g} "
        f"{lc2['offset_counts']:.6g} {lc2['n_per_count']:.6g} "
        f"{ang['adc_min']:.6g} {ang['adc_max']:.6g}"
    )


def capture_serial(
    ser: Any,
    out_dir: str,
    sidecar: dict[str, Any],
    cal: dict[str, Any] | None = None,
    cmd: str | None = None,
    duration_s: float = 10.0,
    hb_interval_s: float = 0.25,
    rest_wait_s: float = 0.15,
    date_str: str | None = None,
) -> tuple[str, str, int]:
    """Drive a serial connection (real or mock) with CAL, 100 ms rest wait, HB, cmd, and STOP on exit."""
    captured: list[str] = []
    start = time.monotonic()
    last_hb = start - hb_interval_s
    cmd_sent = cmd is None
    cal_sent_at: float | None = None
    try:
        if cal is not None:
            ser.write((format_cal_command(cal) + "\n").encode("ascii"))
            cal_sent_at = time.monotonic()
        elif not cmd_sent:
            ser.write((cmd.strip() + "\n").encode("ascii"))
            cmd_sent = True
        while True:
            now = time.monotonic()
            if not cmd_sent and cal_sent_at is not None and (now - cal_sent_at) >= rest_wait_s:
                ser.write((cmd.strip() + "\n").encode("ascii"))
                cmd_sent = True
            if duration_s > 0 and (now - start) >= duration_s:
                break
            if now - last_hb >= hb_interval_s:
                ser.write(b"HB\n")
                last_hb = now
            raw = ser.readline()
            if not raw:
                if hasattr(ser, "eof") and ser.eof:
                    if not cmd_sent:
                        ser.write((cmd.strip() + "\n").encode("ascii"))
                        cmd_sent = True
                    break
                continue
            line = raw.decode("utf-8", errors="replace") if isinstance(raw, (bytes, bytearray)) else str(raw)
            if line.strip().startswith("# ERR"):
                raise RuntimeError(f"Firmware refused command: {line.strip()}")
            captured.append(line)
    finally:
        try:
            ser.write(b"STOP\n")
        except Exception:
            pass
    return capture_lines(captured, out_dir, sidecar, date_str=date_str)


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


def t0_calibrate_analog(raw_adc: list[float]) -> dict[str, float]:
    """Record calibrated [adc_min, adc_max] span for AS5600 analog OUT over a full turn."""
    if len(raw_adc) < 2:
        raise ValueError("Need at least 2 analog encoder samples")
    lo = float(min(raw_adc))
    hi = float(max(raw_adc))
    if hi - lo < 500.0:
        raise ValueError("Analog encoder span too small for a full turn")
    return {"adc_min": lo, "adc_max": hi}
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


def _prompt_float(label: str) -> float | None:
    s = input(f"{label} (blank for null): ").strip()
    return float(s) if s else None


def _prompt_str(label: str) -> str | None:
    s = input(f"{label} (blank for null): ").strip()
    return s or None


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Capture bench logs or run T0 calibration")
    sub = ap.add_subparsers(dest="cmd", required=True)

    cap = sub.add_parser("capture", help="Capture CSV stream to bench/logs/")
    cap.add_argument("--port", help="Serial port (e.g. /dev/ttyACM0); omit with --input")
    cap.add_argument("--baud", type=int, default=115200)
    cap.add_argument("--input", help="Read CSV lines from a local file instead of serial")
    cap.add_argument("--out-dir", default=os.path.join(ROOT, "bench", "logs"))
    cap.add_argument("--test", required=True)
    cap.add_argument("--room-c", type=float, default=None)
    cap.add_argument("--driver", default=None, choices=["BTS7960", "VNH5019"])
    cap.add_argument("--calibration", default=None)
    cap.add_argument("--cal-file", help="T0 calibration JSON to upload before driving")
    cap.add_argument("--drive-cmd", help="Drive command to send (e.g. 'DUTY 0.4' or 'RAMP 25')")
    cap.add_argument("--duration", type=float, default=10.0)
    cap.add_argument("--terminals", choices=["open", "shorted"], default=None)
    cap.add_argument("--fan", action="store_true")
    cap.add_argument("--cycle", type=int, default=None)
    cap.add_argument("--lever-line-mm", type=float, default=None)
    cap.add_argument("--lever-plate-mm", type=float, default=None)
    cap.add_argument("--drum-r-mm", type=float, default=None)
    cap.add_argument("--ratio", type=float, default=None)
    cap.add_argument("--line-len-m", type=float, default=None)
    cap.add_argument("--guide", default=None)
    cap.add_argument("--wrap-deg", type=float, default=None)
    cap.add_argument("--prompt", action="store_true", help="Prompt interactively for missing sidecar metadata")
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

    room_c = args.room_c
    lever_line_mm = args.lever_line_mm
    drum_r_mm = args.drum_r_mm
    guide = args.guide
    if args.prompt:
        if room_c is None:
            room_c = _prompt_float("Room temp C")
        if lever_line_mm is None:
            lever_line_mm = _prompt_float("Lever line arm mm")
        if drum_r_mm is None:
            drum_r_mm = _prompt_float("Drum radius mm")
        if guide is None:
            guide = _prompt_str("Guide surface")

    sidecar = build_sidecar(
        test=args.test,
        room_c=room_c,
        driver=args.driver,
        calibration=args.calibration,
        geometry={
            "lever_line_mm": lever_line_mm,
            "lever_plate_mm": args.lever_plate_mm,
            "drum_r_mm": drum_r_mm,
            "ratio": args.ratio,
            "line_len_m": args.line_len_m,
            "guide": guide,
            "wrap_deg": args.wrap_deg,
        },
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
        cal_obj = json.load(open(args.cal_file)) if args.cal_file else None
        with serial.Serial(args.port, args.baud, timeout=0.2) as ser:
            csv_p, json_p, n = capture_serial(
                ser,
                args.out_dir,
                sidecar,
                cal=cal_obj,
                cmd=args.drive_cmd,
                duration_s=args.duration,
            )
    else:
        print("Specify --input or --port", file=sys.stderr)
        return 1
    print(f"captured {n} rows -> {csv_p} + {json_p}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
