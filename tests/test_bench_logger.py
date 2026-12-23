"""Host tests for firmware/bench_logger (bench_safety.c + bench_sensors.c) and tools/bench_capture.py.

Compiles bench_safety.c and bench_sensors.c with gcc -Wall -Wextra -Werror
into tmp_path and tests items 1-12, including feeding C-formatted CSV lines
through bench_capture into tools/bench_fit.py.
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
        ("i2t_limit_a2s", ctypes.c_float),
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
        ("calibrated", ctypes.c_bool),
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
        ("i2t_a2s", ctypes.c_float),
        ("last_raw_i_adc", ctypes.c_int32),
        ("same_raw_i_count", ctypes.c_uint32),
        ("zero_i_count", ctypes.c_uint32),
        ("ramp_current_a", ctypes.c_float),
        ("has_tick", ctypes.c_bool),
        ("rest_zero_ticks", ctypes.c_uint32),
    ]


class CalStruct(ctypes.Structure):
    _fields_ = [
        ("acs_zero_adc", ctypes.c_float),
        ("acs_a_per_count", ctypes.c_float),
        ("vbus_v_per_count", ctypes.c_float),
        ("hx1_offset", ctypes.c_float),
        ("hx1_n_per_count", ctypes.c_float),
        ("hx2_offset", ctypes.c_float),
        ("hx2_n_per_count", ctypes.c_float),
        ("analog_adc_min", ctypes.c_float),
        ("analog_adc_max", ctypes.c_float),
    ]


class UnwrapStruct(ctypes.Structure):
    _fields_ = [
        ("initialized", ctypes.c_bool),
        ("last_raw", ctypes.c_uint16),
        ("turns", ctypes.c_int32),
        ("rad", ctypes.c_double),
    ]


class SlowSnapshotStruct(ctypes.Structure):
    _fields_ = [
        ("enc_gear_rad", ctypes.c_double),
        ("gear_valid", ctypes.c_bool),
        ("raw_enc_gear", ctypes.c_uint16),
        ("enc_drum_rad", ctypes.c_double),
        ("drum_valid", ctypes.c_bool),
        ("raw_enc_drum", ctypes.c_uint16),
        ("raw_hx1", ctypes.c_int32),
        ("f1_n", ctypes.c_float),
        ("f1_valid", ctypes.c_bool),
        ("f1_us", ctypes.c_uint64),
        ("raw_hx2", ctypes.c_int32),
        ("f2_n", ctypes.c_float),
        ("f2_valid", ctypes.c_bool),
        ("f2_us", ctypes.c_uint64),
        ("temp_can_c", ctypes.c_float),
        ("temp_can_valid", ctypes.c_bool),
        ("temp_can_us", ctypes.c_uint64),
        ("temp_gear_c", ctypes.c_float),
        ("temp_gear_valid", ctypes.c_bool),
        ("temp_gear_us", ctypes.c_uint64),
    ]


class LogRowStruct(ctypes.Structure):
    _fields_ = [
        ("t_s", ctypes.c_double),
        ("v_bus_v", ctypes.c_float),
        ("vbus_valid", ctypes.c_bool),
        ("duty", ctypes.c_float),
        ("i_a", ctypes.c_float),
        ("i_valid", ctypes.c_bool),
        ("enc_gear_rad", ctypes.c_double),
        ("gear_valid", ctypes.c_bool),
        ("enc_drum_rad", ctypes.c_double),
        ("drum_valid", ctypes.c_bool),
        ("enc_lever_rad", ctypes.c_double),
        ("lever_valid", ctypes.c_bool),
        ("f1_n", ctypes.c_float),
        ("f1_valid", ctypes.c_bool),
        ("f2_n", ctypes.c_float),
        ("f2_valid", ctypes.c_bool),
        ("temp_can_c", ctypes.c_float),
        ("temp_can_valid", ctypes.c_bool),
        ("temp_gear_c", ctypes.c_float),
        ("temp_gear_valid", ctypes.c_bool),
        ("raw_i_adc", ctypes.c_int32),
        ("raw_hx1", ctypes.c_int32),
        ("raw_hx2", ctypes.c_int32),
        ("raw_enc_gear", ctypes.c_uint16),
        ("raw_enc_drum", ctypes.c_uint16),
        ("raw_enc_lever", ctypes.c_int32),
        ("fault", ctypes.c_int),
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
MODE_CURRENT_LIMIT = 2


@pytest.fixture(scope="module")
def fw_lib(tmp_path_factory):
    build_dir = tmp_path_factory.mktemp("fw_build")
    so_path = build_dir / "libbench_fw.so"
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
            os.path.join(FW_DIR, "bench_sensors.c"),
            "-lm",
            "-o",
            str(so_path),
        ],
        check=True,
    )
    lib = ctypes.CDLL(str(so_path))
    lib.bench_safety_default_config.restype = SafetyConfig
    lib.bench_safety_init.argtypes = [ctypes.POINTER(SafetyState), ctypes.POINTER(SafetyConfig), ctypes.c_uint64]
    lib.bench_safety_set_calibrated.argtypes = [ctypes.POINTER(SafetyState), ctypes.c_bool]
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
    lib.bench_safety_set_command.restype = ctypes.c_bool
    lib.bench_safety_step.argtypes = [ctypes.POINTER(SafetyState), ctypes.POINTER(SensorInput)]

    lib.bench_estop_is_tripped.argtypes = [ctypes.c_int]
    lib.bench_estop_is_tripped.restype = ctypes.c_bool
    lib.bench_ds18b20_crc8.argtypes = [ctypes.POINTER(ctypes.c_uint8), ctypes.c_size_t]
    lib.bench_ds18b20_crc8.restype = ctypes.c_uint8
    lib.bench_ds18b20_parse.argtypes = [ctypes.POINTER(ctypes.c_uint8), ctypes.POINTER(ctypes.c_float)]
    lib.bench_ds18b20_parse.restype = ctypes.c_bool
    lib.bench_unwrap_analog.argtypes = [ctypes.POINTER(UnwrapStruct), ctypes.c_int32, ctypes.c_float, ctypes.c_float]
    lib.bench_unwrap_analog.restype = ctypes.c_double
    lib.bench_expire_slow_snapshot.argtypes = [ctypes.POINTER(SlowSnapshotStruct), ctypes.c_uint64, ctypes.c_int]
    lib.bench_parse_and_apply_command.argtypes = [
        ctypes.c_char_p,
        ctypes.POINTER(SafetyState),
        ctypes.POINTER(CalStruct),
        ctypes.c_uint64,
        ctypes.POINTER(ctypes.c_bool),
        ctypes.POINTER(ctypes.c_int),
        ctypes.c_char_p,
        ctypes.c_size_t,
    ]
    lib.bench_parse_and_apply_command.restype = ctypes.c_bool
    lib.bench_format_csv_row.argtypes = [ctypes.c_char_p, ctypes.c_size_t, ctypes.POINTER(LogRowStruct)]
    lib.bench_format_csv_row.restype = ctypes.c_int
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


def test_item1_ds18b20_crc_parsing_and_invalid_temp_empty_csv(fw_lib):
    # Valid DS18B20 scratchpad for 80.0 C (raw = 80 * 16 = 1280 = 0x0500)
    sp = (ctypes.c_uint8 * 9)(0x00, 0x05, 0x4B, 0x46, 0x7F, 0xFF, 0x0C, 0x10, 0x00)
    sp[8] = fw_lib.bench_ds18b20_crc8(sp, 8)
    out_t = ctypes.c_float(0.0)
    assert fw_lib.bench_ds18b20_parse(sp, ctypes.byref(out_t)) is True
    assert out_t.value == pytest.approx(80.0, abs=1e-4)

    # Corrupt CRC -> rejected
    sp[8] ^= 0x01
    assert fw_lib.bench_ds18b20_parse(sp, ctypes.byref(out_t)) is False

    # Floating bus (all 0xFF) and shorted bus (all 0x00) -> rejected
    assert fw_lib.bench_ds18b20_parse((ctypes.c_uint8 * 9)(*([0xFF] * 9)), ctypes.byref(out_t)) is False
    assert fw_lib.bench_ds18b20_parse((ctypes.c_uint8 * 9)(*([0x00] * 9)), ctypes.byref(out_t)) is False

    # Invalid temp_can_valid -> empty CSV cell (never invented 25.0)
    row = LogRowStruct(t_s=0.1, vbus_valid=False, duty=0.0, i_valid=False, temp_can_valid=False, temp_gear_valid=False)
    buf = ctypes.create_string_buffer(256)
    fw_lib.bench_format_csv_row(buf, 256, ctypes.byref(row))
    cols = buf.value.decode().strip().split(",")
    assert cols[10] == ""  # temp_can_c empty!
    assert cols[11] == ""  # temp_gear_c empty!


def test_item2_estop_nc_polarity_cut_wire_trips_stop(fw_lib):
    # NC contact to GND with pull-up: LOW (0) = OK, HIGH (1, pressed or cut wire) = STOP
    assert fw_lib.bench_estop_is_tripped(0) is False
    assert fw_lib.bench_estop_is_tripped(1) is True


def test_item3_and_7_watchdog_and_1khz_fast_budget(fw_lib):
    cfg = fw_lib.bench_safety_default_config()
    assert cfg.watchdog_timeout_us <= 5000  # 1 kHz fast path -> <= 5 ms watchdog
    st = SafetyState()
    fw_lib.bench_safety_init(ctypes.byref(st), ctypes.byref(cfg), 0)
    fw_lib.bench_safety_set_calibrated(ctypes.byref(st), True)
    for k in range(105):
        fw_lib.bench_safety_step(ctypes.byref(st), ctypes.byref(_ok_input(k * 1000, i_a=0.0)))
    assert fw_lib.bench_safety_set_command(ctypes.byref(st), MODE_DUTY, 0.4, 30.0, 105000) is True
    fw_lib.bench_safety_step(ctypes.byref(st), ctypes.byref(_ok_input(106000)))
    assert st.motor_enable is True
    # Simulated hung loop (> 5 ms)
    fw_lib.bench_safety_step(ctypes.byref(st), ctypes.byref(_ok_input(113000)))
    assert st.fault == FAULT_WATCHDOG
    assert st.motor_enable is False and st.out_duty == 0.0


def test_item4_rejects_nan_inf_and_malformed_commands(fw_lib):
    cfg = fw_lib.bench_safety_default_config()
    st = SafetyState()
    cal = CalStruct()
    fw_lib.bench_safety_init(ctypes.byref(st), ctypes.byref(cfg), 0)
    fw_lib.bench_safety_set_calibrated(ctypes.byref(st), True)

    for bad in (b"DUTY nan", b"DUTY inf", b"DUTY -inf", b"DUTY 1.5", b"DUTY 0.5abc", b"ILIM nan 10", b"RAMP nan"):
        rep = ctypes.create_string_buffer(64)
        assert fw_lib.bench_parse_and_apply_command(bad, ctypes.byref(st), ctypes.byref(cal), 1000, None, None, rep, 64) is False
        assert rep.value.startswith(b"# ERR ")
        assert st.armed is False
        assert st.motor_enable is False
        assert st.out_duty == 0.0


def test_item5_current_limit_starts_at_zero_caps_at_requested_and_detects_zero_current(fw_lib):
    cfg = fw_lib.bench_safety_default_config()
    st = SafetyState()
    fw_lib.bench_safety_init(ctypes.byref(st), ctypes.byref(cfg), 0)
    fw_lib.bench_safety_set_calibrated(ctypes.byref(st), True)
    for k in range(105):
        fw_lib.bench_safety_step(ctypes.byref(st), ctypes.byref(_ok_input(k * 1000, i_a=0.0)))
    assert fw_lib.bench_safety_set_command(ctypes.byref(st), MODE_CURRENT_LIMIT, 0.3, 15.0, 105000) is True
    assert st.out_duty == 0.0

    # With 0.3 requested and 1 A read, duty starts near 0 and NEVER exceeds 0.3
    for k in range(1, 200):
        fw_lib.bench_safety_step(ctypes.byref(st), ctypes.byref(_ok_input(k * 1000, i_a=1.0, raw_adc=2073 + (k % 2))))
        assert 0.0 <= st.out_duty <= 0.30001

    # Disconnected current sensor reading near 0 A while driven >= 0.25 -> faults!
    for k in range(200, 500):
        fw_lib.bench_safety_step(ctypes.byref(st), ctypes.byref(_ok_input(k * 1000, i_a=0.0, raw_adc=2048 + (k % 2))))
        if st.fault != FAULT_NONE:
            break
    assert st.fault == FAULT_SENSOR_CURRENT
    assert st.motor_enable is False and st.out_duty == 0.0


def test_item6_pulsed_29a_1p6s_of_3p2s_trips_fault(fw_lib):
    cfg = fw_lib.bench_safety_default_config()
    st = SafetyState()
    fw_lib.bench_safety_init(ctypes.byref(st), ctypes.byref(cfg), 0)
    fw_lib.bench_safety_set_calibrated(ctypes.byref(st), True)
    for k in range(105):
        fw_lib.bench_safety_step(ctypes.byref(st), ctypes.byref(_ok_input(k * 1000, i_a=0.0)))
    fw_lib.bench_safety_set_command(ctypes.byref(st), MODE_DUTY, 0.9, 30.0, 105000)

    # Pulse 29 A for 1.6 s, 5 A for 1.6 s, repeated -> must trip instead of cycling 60 s!
    tripped_at_s = None
    for ms in range(1, 20000):
        phase = ms % 3200
        i_a = 29.0 if phase < 1600 else 5.0
        fw_lib.bench_safety_step(ctypes.byref(st), ctypes.byref(_ok_input(ms * 1000, i_a=i_a, raw_adc=2500 + (ms % 2))))
        if st.fault != FAULT_NONE:
            tripped_at_s = ms / 1000.0
            break
    assert st.fault == FAULT_OVER_15A_2S
    assert tripped_at_s is not None and tripped_at_s < 5.0
    assert st.motor_enable is False and st.out_duty == 0.0


def test_item8_refuses_to_arm_until_calibrated_and_rejects_bad_cal(fw_lib):
    cfg = fw_lib.bench_safety_default_config()
    st = SafetyState()
    cal = CalStruct()
    rep = ctypes.create_string_buffer(64)
    fw_lib.bench_safety_init(ctypes.byref(st), ctypes.byref(cfg), 0)
    assert st.calibrated is False
    assert fw_lib.bench_parse_and_apply_command(b"DUTY 0.4", ctypes.byref(st), ctypes.byref(cal), 1000, None, None, rep, 64) is False
    assert rep.value == b"# ERR DUTY uncalibrated\n"

    # Prior rest samples at old default zero (2048) while board's real zero is 2200
    for k in range(1, 110):
        fw_lib.bench_safety_step(ctypes.byref(st), ctypes.byref(_ok_input(k * 1000, i_a=0.0, raw_adc=2200)))

    # Bad CAL: wrong scale 0.005 (< 0.023) and wrong zero 2600 (> 2560) are rejected!
    assert fw_lib.bench_parse_and_apply_command(b"CAL 2048 0.005 0.0044 0 0.001 0 0.001 410 3685", ctypes.byref(st), ctypes.byref(cal), 110000, None, None, rep, 64) is False
    assert rep.value == b"# ERR CAL out-of-range\n"
    assert fw_lib.bench_parse_and_apply_command(b"CAL 2600 0.0305 0.0044 0 0.001 0 0.001 410 3685", ctypes.byref(st), ctypes.byref(cal), 111000, None, None, rep, 64) is False
    assert rep.value == b"# ERR CAL out-of-range\n"

    # Valid CAL for board zero 2200 clears rest_zero_ticks, so immediate DUTY is refused (# ERR DUTY not-at-rest)
    assert fw_lib.bench_parse_and_apply_command(b"CAL 2200 0.0305 0.0044 0 0.001 0 0.001 410 3685", ctypes.byref(st), ctypes.byref(cal), 112000, None, None, rep, 64) is True
    assert rep.value == b"# OK CAL\n"
    assert fw_lib.bench_parse_and_apply_command(b"DUTY 0.4", ctypes.byref(st), ctypes.byref(cal), 113000, None, None, rep, 64) is False
    assert rep.value == b"# ERR DUTY not-at-rest\n"

    # After 100 ms of rest samples under the new calibration, DUTY succeeds and CAL while armed is refused
    for k in range(114, 220):
        fw_lib.bench_safety_step(ctypes.byref(st), ctypes.byref(_ok_input(k * 1000, i_a=0.0, raw_adc=2200)))
    assert fw_lib.bench_parse_and_apply_command(b"DUTY 0.4", ctypes.byref(st), ctypes.byref(cal), 220000, None, None, rep, 64) is True
    assert rep.value == b"# OK DUTY\n"
    assert st.armed is True
    assert fw_lib.bench_parse_and_apply_command(b"CAL 2200 0.0305 0.0044 0 0.001 0 0.001 410 3685", ctypes.byref(st), ctypes.byref(cal), 221000, None, None, rep, 64) is False
    assert rep.value == b"# ERR CAL armed\n"


def test_sensor_expiry_clears_stale_temp_and_load_cells(fw_lib):
    snap = SlowSnapshotStruct(
        f1_n=100.0,
        f1_valid=True,
        f1_us=1000000,
        f2_n=50.0,
        f2_valid=True,
        f2_us=1000000,
        temp_can_c=30.0,
        temp_can_valid=True,
        temp_can_us=1000000,
        temp_gear_c=28.0,
        temp_gear_valid=True,
        temp_gear_us=1000000,
    )
    # Within 50 ms at 80 SPS: load cells and temps stay valid
    fw_lib.bench_expire_slow_snapshot(ctypes.byref(snap), 1040000, 80)
    assert snap.f1_valid is True and snap.temp_can_valid is True

    # Past 50 ms at 80 SPS (e.g. 60 ms): load cells expire, temps stay valid
    fw_lib.bench_expire_slow_snapshot(ctypes.byref(snap), 1060000, 80)
    assert snap.f1_valid is False and snap.f2_valid is False
    assert snap.temp_can_valid is True and snap.temp_gear_valid is True

    # Past 3 s: temperatures expire too
    fw_lib.bench_expire_slow_snapshot(ctypes.byref(snap), 4100000, 80)
    assert snap.temp_can_valid is False and snap.temp_gear_valid is False


def test_simulated_clock_60s_two_core_timing_with_18ms_ds18b20_reads(fw_lib):
    """Simulate Core 1 (1 kHz) + Core 0 (slow I2C/HX711 + DS18B20) over 60 s using assumed driver durations (not executing ESP-IDF code)."""
    cfg = fw_lib.bench_safety_default_config()
    st = SafetyState()
    fw_lib.bench_safety_init(ctypes.byref(st), ctypes.byref(cfg), 0)
    fw_lib.bench_safety_set_calibrated(ctypes.byref(st), True)
    for k in range(105):
        fw_lib.bench_safety_step(ctypes.byref(st), ctypes.byref(_ok_input(k * 1000, i_a=0.0)))
    # Core 0 slow sensor task state
    core0_busy_until_us = 0
    last_temp_start_us = 0
    temp_can_us = 0
    temp_can_valid = False
    last_seen_temp_us = 0
    max_control_dt_us = 0
    prev_control_us = 0
    armed_at_ms = None

    for ms in range(105, 61001):
        tick_start_us = ms * 1000
        # Core 0 slow task advances independently of Core 1
        if tick_start_us >= core0_busy_until_us:
            if tick_start_us - last_temp_start_us >= 1000000:
                # 2x DS18B20 read (6.8 ms each) + 2x convert start (2.1 ms each) = 17.8 ms on Core 0
                core0_busy_until_us = tick_start_us + 17800
                temp_can_us = tick_start_us + 6800
                temp_can_valid = True
                last_temp_start_us = tick_start_us
            else:
                # 2x I2C (300 us) + 2x HX711 (50 us)
                core0_busy_until_us = tick_start_us + 350

        # Core 1 control_task: ADC1 (40 us) + safety/GPIO (20 us) = 60 us (never blocked by Core 0!)
        ctrl_done_us = tick_start_us + 60
        assert (ctrl_done_us - tick_start_us) < 1000
        dt = ctrl_done_us - prev_control_us
        if ms > 105:
            max_control_dt_us = max(max_control_dt_us, dt)
        prev_control_us = ctrl_done_us

        temp_updated = temp_can_valid and (temp_can_us != last_seen_temp_us) and (ctrl_done_us >= temp_can_us)
        if temp_updated:
            last_seen_temp_us = temp_can_us

        if armed_at_ms is None and temp_can_valid and ctrl_done_us >= temp_can_us:
            assert fw_lib.bench_safety_set_command(ctypes.byref(st), MODE_DUTY, 0.4, 30.0, ctrl_done_us) is True
            armed_at_ms = ms

        hb = (ms % 250) == 0
        inp = SensorInput(
            now_us=ctrl_done_us,
            estop_asserted=False,
            usb_heartbeat_seen=hb,
            i_a=5.0 if armed_at_ms is not None else 0.0,
            raw_i_adc=2173 + (ms % 2),
            current_valid=True,
            temp_can_c=35.0,
            temp_valid=temp_can_valid,
            temp_updated=temp_updated,
        )
        fw_lib.bench_safety_step(ctypes.byref(st), ctypes.byref(inp))
        assert st.fault == FAULT_NONE
        if armed_at_ms is not None:
            assert st.motor_enable is True

    assert armed_at_ms is not None
    assert max_control_dt_us <= 1060
    assert st.motor_enable is True and st.fault == FAULT_NONE


def test_items9_11_12_capture_empty_cells_analog_unwrap_and_firmware_to_bench_fit(fw_lib, tmp_path):
    # Item 11: analog unwrap across wrap-around within [410, 3685]
    u = UnwrapStruct()
    a1 = fw_lib.bench_unwrap_analog(ctypes.byref(u), 3600, 410.0, 3685.0)
    a2 = fw_lib.bench_unwrap_analog(ctypes.byref(u), 450, 410.0, 3685.0)
    assert a2 > a1  # wrapped forward past 2*pi cleanly

    # Item 12: sidecar does not invent unentered geometry/room defaults
    sc_blank = bc.build_sidecar("T1.R")
    assert sc_blank["room_c"] is None
    assert sc_blank["geometry"]["lever_line_mm"] is None
    assert sc_blank["geometry"]["drum_r_mm"] is None
    assert sc_blank["geometry"]["guide"] is None

    # Item 6: format_cal_command requires load_cell_1, load_cell_2, vbus_v_per_count, analog_encoder
    with pytest.raises(ValueError, match="load_cell_2"):
        bc.format_cal_command({"acs758": {"zero_adc": 2048.0, "a_per_count": 0.04}, "load_cell_1": {"offset_counts": 0.0, "n_per_count": 0.001}})

    # Item 5: bench_fit returns None and names missing_fields instead of crashing or inventing 15 mm / 25 C
    blank_dir = tmp_path / "blanks"
    bc.capture_lines(
        ["t_s,v_bus_v,duty,i_a,enc_drum_rad,f1_n,temp_can_c", "0.0,,,10.0,0.0,250.0,50.0", "350.0,,,10.0,0.5,250.0,50.0"],
        str(blank_dir),
        bc.build_sidecar("T5"),
        date_str="20261223",
    )
    bc.capture_lines(
        ["t_s,v_bus_v,duty,i_a,temp_can_c", "0.0,,,10.0,50.0", "350.0,,,10.0,50.0"],
        str(blank_dir),
        bc.build_sidecar("T6"),
        date_str="20261223",
    )
    fit_blanks = bf.fit_all(bf.load_logs(str(blank_dir)))
    assert fit_blanks["tests"]["T5"]["t_clutch_nm"] is None
    assert "drum_r_mm" in fit_blanks["tests"]["T5"]["missing_fields"]
    assert fit_blanks["tests"]["T6"]["i_cont_a"] is None
    assert "room_c" in fit_blanks["tests"]["T6"]["missing_fields"]

    # Item 9: mock serial sends CAL, drive command, HB, and STOP on exit
    class MockSerial:
        def __init__(self, lines):
            self.lines = [l.encode() for l in lines]
            self.written = []
            self.eof = False

        def write(self, b):
            self.written.append(b.decode())

        def readline(self):
            if not self.lines:
                self.eof = True
                return b""
            return self.lines.pop(0)

    # Generate real firmware-formatted CSV lines via C bench_format_csv_row
    hdr = (
        "t_s,v_bus_v,duty,i_a,enc_motor_rad,enc_gear_rad,enc_drum_rad,enc_lever_rad,"
        "f1_n,f2_n,temp_can_c,temp_gear_c,raw_i_adc,raw_hx1,raw_hx2,raw_enc_gear,raw_enc_drum,raw_enc_lever,fault_code\n"
    )
    buf = ctypes.create_string_buffer(320)
    fw_rows = [hdr]
    for k in range(4):
        r = LogRowStruct(
            t_s=0.05 * k,
            v_bus_v=1.05,
            vbus_valid=True,
            duty=1.0,
            i_a=5.0,
            i_valid=True,
            gear_valid=False,  # failed encoder read -> empty cell!
            drum_valid=False,
            lever_valid=False,
            f1_valid=False,
            f2_valid=False,
            temp_can_c=26.0,
            temp_can_valid=True,
            temp_gear_c=25.5,
            temp_gear_valid=True,
            raw_i_adc=2173,
        )
        fw_lib.bench_format_csv_row(buf, 320, ctypes.byref(r))
        line = buf.value.decode()
        assert ",," in line  # failed encoder cells left empty
        fw_rows.append(line)

    ser = MockSerial(fw_rows)
    cal = {
        "load_cell_1": {"offset_counts": 0.0, "n_per_count": 0.001},
        "load_cell_2": {"offset_counts": 0.0, "n_per_count": 0.001},
        "acs758": {"zero_adc": 2048.0, "a_per_count": 0.0305},
        "vbus_v_per_count": 0.0044,
        "analog_encoder": {"adc_min": 410.0, "adc_max": 3685.0},
    }
    logs_dir = tmp_path / "logs"
    bc.capture_serial(
        ser,
        str(logs_dir),
        bc.build_sidecar("T1.R", room_c=24.0, driver="BTS7960"),
        cal=cal,
        cmd="DUTY 0.5",
        duration_s=5.0,
        hb_interval_s=0.0,
        rest_wait_s=0.0,
        date_str="20261223",
    )
    assert any(w.startswith("CAL ") for w in ser.written)
    assert "DUTY 0.5\n" in ser.written
    assert "HB\n" in ser.written
    assert ser.written[-1] == "STOP\n"

    # Host stops with RuntimeError if firmware refuses a command (# ERR ...)
    err_ser = MockSerial(["# ERR DUTY not-at-rest\n"])
    with pytest.raises(RuntimeError, match="Firmware refused command"):
        bc.capture_serial(err_ser, str(tmp_path / "err"), bc.build_sidecar("T1.R"), cmd="DUTY 0.5", rest_wait_s=0.0)
    assert err_ser.written[-1] == "STOP\n"

    out_fit = tmp_path / "bench_fit.json"
    assert bf.main(["--logs", str(logs_dir), "--out", str(out_fit)]) == 0
    fit = json.loads(out_fit.read_text())
    assert fit["motors"]["775_PLAN40"]["motor_r_ohm"]["bench"] == pytest.approx(0.21, abs=1e-4)
