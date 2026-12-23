"""Host tests for firmware/bench_logger/bench_safety.c and tools/bench_capture.py.

Compiles bench_safety.c with gcc into tmp_path and verifies all fail-safe
transitions, plus proves tools/bench_capture.py writes docs/53 logs that
tools/bench_fit.py parses and fits end-to-end.
"""
from __future__ import annotations

import ctypes
import json
import math
import os
import subprocess
import sys

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FW_DIR = os.path.join(ROOT, "firmware", "bench_logger")
sys.path.insert(0, os.path.join(ROOT, "tools"))

import bench_capture as bc  # noqa: E402
import bench_fit as bf  # noqa: E402


class SafetyConfig(ctypes.Structure):
    _fields_ = [
        ("max_current_a", ctypes.c_float),
        ("cont_current_limit_a", ctypes.c_float),
        ("over_15a_limit_us", ctypes.c_uint64),
        ("max_can_temp_c", ctypes.c_float),
        ("watchdog_timeout_us", ctypes.c_uint64),
        ("usb_timeout_us", ctypes.c_uint64),
        ("temp_timeout_us", ctypes.c_uint64),
        ("stuck_current_ticks", ctypes.c_uint32),
        ("ramp_rate_a_per_s", ctypes.c_float),
    ]


class SensorInput(ctypes.Structure):
    _fields_ = [
        ("now_us", ctypes.c_uint64),
        ("estop_asserted", ctypes.c_bool),
        ("usb_heartbeat_seen", ctypes.c_bool),
        ("i_a", ctypes.c_float),
        ("raw_i_adc", ctypes.c_int32),
        ("current_valid", ctypes.c_bool),
        ("temp_can_c", ctypes.c_float),
        ("temp_valid", ctypes.c_bool),
        ("temp_updated", ctypes.c_bool),
    ]


class SafetyState(ctypes.Structure):
    _fields_ = [
        ("cfg", SafetyConfig),
        ("mode", ctypes.c_int),
        ("armed", ctypes.c_bool),
        ("fault", ctypes.c_int),
        ("target_duty", ctypes.c_float),
        ("target_current_a", ctypes.c_float),
        ("out_duty", ctypes.c_float),
        ("motor_enable", ctypes.c_bool),
        ("last_tick_us", ctypes.c_uint64),
        ("last_usb_us", ctypes.c_uint64),
        ("last_temp_us", ctypes.c_uint64),
        ("over_15a_us", ctypes.c_uint64),
        ("last_raw_i_adc", ctypes.c_int32),
        ("same_raw_i_count", ctypes.c_uint32),
        ("ramp_current_a", ctypes.c_float),
        ("has_tick", ctypes.c_bool),
    ]


FAULT_NONE = 0
FAULT_ESTOP = 1
FAULT_OVER_CURRENT = 2
FAULT_OVER_15A_2S = 3
FAULT_OVER_TEMP = 4
FAULT_WATCHDOG = 5
FAULT_USB_LOST = 6
FAULT_SENSOR_CURRENT = 7
FAULT_SENSOR_TEMP = 8

MODE_OFF = 0
MODE_DUTY = 1


@pytest.fixture(scope="module")
def safety_lib(tmp_path_factory):
    build_dir = tmp_path_factory.mktemp("safety_build")
    so_path = build_dir / "libbench_safety.so"
    subprocess.run(
        [
            "gcc",
            "-std=c99",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-shared",
            "-fPIC",
            os.path.join(FW_DIR, "bench_safety.c"),
            "-lm",
            "-o",
            str(so_path),
        ],
        check=True,
    )
    lib = ctypes.CDLL(str(so_path))
    lib.bench_safety_default_config.restype = SafetyConfig
    lib.bench_safety_init.argtypes = [ctypes.POINTER(SafetyState), ctypes.POINTER(SafetyConfig), ctypes.c_uint64]
    lib.bench_safety_disarm.argtypes = [ctypes.POINTER(SafetyState)]
    lib.bench_safety_clear_fault.argtypes = [ctypes.POINTER(SafetyState), ctypes.POINTER(SensorInput)]
    lib.bench_safety_clear_fault.restype = ctypes.c_bool
    lib.bench_safety_set_command.argtypes = [
        ctypes.POINTER(SafetyState),
        ctypes.c_int,
        ctypes.c_float,
        ctypes.c_float,
        ctypes.c_uint64,
    ]
    lib.bench_safety_step.argtypes = [ctypes.POINTER(SafetyState), ctypes.POINTER(SensorInput)]
    return lib


def _ok_input(now_us: int, i_a: float = 5.0, raw_adc: int = 2170, temp_c: float = 30.0, hb: bool = True) -> SensorInput:
    return SensorInput(
        now_us=now_us,
        estop_asserted=False,
        usb_heartbeat_seen=hb,
        i_a=i_a,
        raw_i_adc=raw_adc,
        current_valid=True,
        temp_can_c=temp_c,
        temp_valid=True,
        temp_updated=True,
    )


def test_boot_and_reset_keep_motor_off(safety_lib):
    st = SafetyState()
    cfg = safety_lib.bench_safety_default_config()
    safety_lib.bench_safety_init(ctypes.byref(st), ctypes.byref(cfg), 0)
    assert st.armed is False
    assert st.motor_enable is False
    assert st.out_duty == 0.0

    # Arm and run, then reset -> motor off again
    safety_lib.bench_safety_set_command(ctypes.byref(st), MODE_DUTY, 0.5, 30.0, 2000)
    inp = _ok_input(2000)
    safety_lib.bench_safety_step(ctypes.byref(st), ctypes.byref(inp))
    assert st.motor_enable is True and st.out_duty == pytest.approx(0.5)

    safety_lib.bench_safety_init(ctypes.byref(st), ctypes.byref(cfg), 4000)
    assert st.armed is False
    assert st.motor_enable is False
    assert st.out_duty == 0.0


def test_estop_watchdog_and_usb_loss_fail_safe(safety_lib):
    cfg = safety_lib.bench_safety_default_config()

    # 1. E-stop asserted -> cuts immediately and latches until cleared
    st = SafetyState()
    safety_lib.bench_safety_init(ctypes.byref(st), ctypes.byref(cfg), 0)
    safety_lib.bench_safety_set_command(ctypes.byref(st), MODE_DUTY, 0.4, 30.0, 0)
    inp = _ok_input(2000)
    inp.estop_asserted = True
    safety_lib.bench_safety_step(ctypes.byref(st), ctypes.byref(inp))
    assert st.fault == FAULT_ESTOP
    assert st.motor_enable is False and st.out_duty == 0.0
    assert safety_lib.bench_safety_clear_fault(ctypes.byref(st), ctypes.byref(inp)) is False

    # 2. Watchdog timeout (dt > 20 ms)
    st = SafetyState()
    safety_lib.bench_safety_init(ctypes.byref(st), ctypes.byref(cfg), 0)
    safety_lib.bench_safety_set_command(ctypes.byref(st), MODE_DUTY, 0.4, 30.0, 0)
    safety_lib.bench_safety_step(ctypes.byref(st), ctypes.byref(_ok_input(2000)))
    safety_lib.bench_safety_step(ctypes.byref(st), ctypes.byref(_ok_input(50000)))
    assert st.fault == FAULT_WATCHDOG
    assert st.motor_enable is False and st.out_duty == 0.0

    # 3. Lost USB link (> 1.5 s without heartbeat)
    st = SafetyState()
    safety_lib.bench_safety_init(ctypes.byref(st), ctypes.byref(cfg), 0)
    safety_lib.bench_safety_set_command(ctypes.byref(st), MODE_DUTY, 0.4, 30.0, 0)
    t = 0
    for k in range(1, 90):
        t += 18000  # 18 ms (< 20 ms watchdog), no heartbeat
        safety_lib.bench_safety_step(ctypes.byref(st), ctypes.byref(_ok_input(t, raw_adc=2170 + (k % 2), hb=False)))
        if st.fault != FAULT_NONE:
            break
    assert st.fault == FAULT_USB_LOST
    assert st.motor_enable is False and st.out_duty == 0.0


def test_missing_stuck_and_out_of_range_sensors_fail_safe(safety_lib):
    cfg = safety_lib.bench_safety_default_config()

    # Missing / NaN / rail-fault current sensor
    for bad_i, bad_adc, valid in [(5.0, 2100, False), (float("nan"), 2100, True), (5.0, 2, True), (75.0, 3900, True)]:
        st = SafetyState()
        safety_lib.bench_safety_init(ctypes.byref(st), ctypes.byref(cfg), 0)
        safety_lib.bench_safety_set_command(ctypes.byref(st), MODE_DUTY, 0.4, 30.0, 0)
        inp = _ok_input(2000, i_a=bad_i, raw_adc=bad_adc)
        inp.current_valid = valid
        safety_lib.bench_safety_step(ctypes.byref(st), ctypes.byref(inp))
        assert st.fault == FAULT_SENSOR_CURRENT
        assert st.motor_enable is False and st.out_duty == 0.0

    # Stuck current sensor while active
    st = SafetyState()
    safety_lib.bench_safety_init(ctypes.byref(st), ctypes.byref(cfg), 0)
    safety_lib.bench_safety_set_command(ctypes.byref(st), MODE_DUTY, 0.4, 30.0, 0)
    for k in range(1, 260):
        safety_lib.bench_safety_step(ctypes.byref(st), ctypes.byref(_ok_input(k * 2000, raw_adc=2170)))
        if st.fault != FAULT_NONE:
            break
    assert st.fault == FAULT_SENSOR_CURRENT
    assert st.motor_enable is False

    # Missing / -127 C / stale temperature sensor
    for bad_t, valid in [(30.0, False), (-127.0, True), (160.0, True)]:
        st = SafetyState()
        safety_lib.bench_safety_init(ctypes.byref(st), ctypes.byref(cfg), 0)
        safety_lib.bench_safety_set_command(ctypes.byref(st), MODE_DUTY, 0.4, 30.0, 0)
        inp = _ok_input(2000, temp_c=bad_t)
        inp.temp_valid = valid
        safety_lib.bench_safety_step(ctypes.byref(st), ctypes.byref(inp))
        assert st.fault == FAULT_SENSOR_TEMP
        assert st.motor_enable is False


def test_over_current_2s_above_15a_and_80c_limits(safety_lib):
    cfg = safety_lib.bench_safety_default_config()

    # Instantaneous > 30 A
    st = SafetyState()
    safety_lib.bench_safety_init(ctypes.byref(st), ctypes.byref(cfg), 0)
    safety_lib.bench_safety_set_command(ctypes.byref(st), MODE_DUTY, 0.8, 30.0, 0)
    safety_lib.bench_safety_step(ctypes.byref(st), ctypes.byref(_ok_input(2000, i_a=31.0)))
    assert st.fault == FAULT_OVER_CURRENT
    assert st.motor_enable is False

    # > 15 A allowed up to 2.0 s, trips past 2.0 s
    st = SafetyState()
    safety_lib.bench_safety_init(ctypes.byref(st), ctypes.byref(cfg), 0)
    safety_lib.bench_safety_set_command(ctypes.byref(st), MODE_DUTY, 0.8, 30.0, 0)
    for k in range(1, 1050):
        safety_lib.bench_safety_step(
            ctypes.byref(st), ctypes.byref(_ok_input(k * 2000, i_a=18.0, raw_adc=2500 + (k % 2)))
        )
        if k <= 999:
            assert st.fault == FAULT_NONE and st.motor_enable is True
        if st.fault != FAULT_NONE:
            break
    assert st.fault == FAULT_OVER_15A_2S
    assert st.motor_enable is False

    # >= 80 C on can probe (including DS18B20 85 C POR)
    st = SafetyState()
    safety_lib.bench_safety_init(ctypes.byref(st), ctypes.byref(cfg), 0)
    safety_lib.bench_safety_set_command(ctypes.byref(st), MODE_DUTY, 0.5, 30.0, 0)
    safety_lib.bench_safety_step(ctypes.byref(st), ctypes.byref(_ok_input(2000, temp_c=80.0)))
    assert st.fault == FAULT_OVER_TEMP
    assert st.motor_enable is False


def test_t0_calibration_and_simulated_capture_runs_through_bench_fit(tmp_path):
    lc = bc.t0_calibrate_load_cell([1000.0, 11000.0, 21000.0], [0.0, 5.0, 10.0])
    assert lc["offset_counts"] == pytest.approx(1000.0, abs=1e-3)
    assert lc["n_per_count"] == pytest.approx(5.0 * 9.80665 / 10000.0, rel=1e-5)

    cur = bc.t0_calibrate_current([2048.0, 2298.0, 2548.0], [0.0, 10.0, 20.0])
    assert cur["zero_adc"] == pytest.approx(2048.0, abs=1e-3)
    assert cur["a_per_count"] == pytest.approx(0.04, rel=1e-5)

    logs_dir = tmp_path / "logs"
    # Simulate T1.R capture
    t1_stream = [
        "t_s,v_bus_v,duty,i_a,enc_motor_rad,enc_gear_rad,enc_drum_rad,enc_lever_rad,f1_n,f2_n,temp_can_c,temp_gear_c,raw_i_adc",
        "0.002,1.05,1.0,5.0,,,,,,,,,2173",
        "0.004,1.05,1.0,5.0,,,,,,,,,2173",
    ]
    bc.capture_lines(t1_stream, str(logs_dir), bc.build_sidecar("T1.R"), date_str="20261223")

    # Simulate T2.back with terminals="open"
    t2_stream = [
        "t_s,v_bus_v,duty,i_a,enc_motor_rad,enc_gear_rad,enc_drum_rad,enc_lever_rad,f1_n,f2_n,temp_can_c,temp_gear_c",
        "0.05,0.0,0.0,0.0,,,,,120.0,,25.0,25.0",
        "0.10,0.0,0.0,0.0,,,,,120.0,,25.0,25.0",
    ]
    bc.capture_lines(
        t2_stream,
        str(logs_dir),
        bc.build_sidecar("T2.back", setting={"terminals": "open"}),
        date_str="20261223",
    )

    # Simulate T9a cycle=5
    t9_stream = [
        "t_s,v_bus_v,duty,i_a,enc_motor_rad,enc_gear_rad,enc_drum_rad,enc_lever_rad,f1_n,f2_n,temp_can_c,temp_gear_c",
        "0.0,,,,,,,0.0,0.0,,25.0,25.0",
        "1.0,,,,,,,0.1,187.5,,25.0,25.0",
    ]
    bc.capture_lines(
        t9_stream,
        str(logs_dir),
        bc.build_sidecar("T9a", setting={"cycle": 5}),
        date_str="20261223",
    )

    out_fit = tmp_path / "bench_fit.json"
    assert bf.main(["--logs", str(logs_dir), "--out", str(out_fit)]) == 0
    fit = json.loads(out_fit.read_text())
    assert fit["motors"]["775_PLAN40"]["motor_r_ohm"]["bench"] == pytest.approx(0.21, abs=1e-4)
    assert fit["tests"]["T2"]["backdrive_open_nm"]["mean"] == pytest.approx(120.0 * 0.015, abs=1e-4)
    assert fit["settings"]["stretch_at_quarter_break"]["source"] == "cycle5"
