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
    lib.bench_parse_and_apply_command.argtypes = [
        ctypes.c_char_p,
        ctypes.POINTER(SafetyState),
        ctypes.POINTER(CalStruct),
        ctypes.c_uint64,
        ctypes.POINTER(ctypes.c_bool),
        ctypes.POINTER(ctypes.c_int),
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
    fw_lib.bench_safety_set_command(ctypes.byref(st), MODE_DUTY, 0.4, 30.0, 0)
    fw_lib.bench_safety_step(ctypes.byref(st), ctypes.byref(_ok_input(1000)))
    assert st.motor_enable is True
    # Simulated hung loop (> 5 ms)
    fw_lib.bench_safety_step(ctypes.byref(st), ctypes.byref(_ok_input(7000)))
    assert st.fault == FAULT_WATCHDOG
    assert st.motor_enable is False and st.out_duty == 0.0


def test_item4_rejects_nan_inf_and_malformed_commands(fw_lib):
    cfg = fw_lib.bench_safety_default_config()
    st = SafetyState()
    cal = CalStruct()
    fw_lib.bench_safety_init(ctypes.byref(st), ctypes.byref(cfg), 0)
    fw_lib.bench_safety_set_calibrated(ctypes.byref(st), True)

    for bad in (b"DUTY nan", b"DUTY inf", b"DUTY -inf", b"DUTY 1.5", b"DUTY 0.5abc", b"ILIM nan 10", b"RAMP nan"):
        assert fw_lib.bench_parse_and_apply_command(bad, ctypes.byref(st), ctypes.byref(cal), 1000, None, None) is False
        assert st.armed is False
        assert st.motor_enable is False
        assert st.out_duty == 0.0


def test_item5_current_limit_starts_at_zero_caps_at_requested_and_detects_zero_current(fw_lib):
    cfg = fw_lib.bench_safety_default_config()
    st = SafetyState()
    fw_lib.bench_safety_init(ctypes.byref(st), ctypes.byref(cfg), 0)
    fw_lib.bench_safety_set_calibrated(ctypes.byref(st), True)
    assert fw_lib.bench_safety_set_command(ctypes.byref(st), MODE_CURRENT_LIMIT, 0.3, 15.0, 0) is True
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
    fw_lib.bench_safety_set_command(ctypes.byref(st), MODE_DUTY, 0.9, 30.0, 0)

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


def test_item8_refuses_to_arm_until_calibrated(fw_lib):
    cfg = fw_lib.bench_safety_default_config()
    st = SafetyState()
    cal = CalStruct()
    fw_lib.bench_safety_init(ctypes.byref(st), ctypes.byref(cfg), 0)
    assert st.calibrated is False
    assert fw_lib.bench_parse_and_apply_command(b"DUTY 0.4", ctypes.byref(st), ctypes.byref(cal), 1000, None, None) is False
    assert st.armed is False and st.motor_enable is False

    # Load calibration via CAL command -> now arming succeeds
    assert (
        fw_lib.bench_parse_and_apply_command(
            b"CAL 2048 0.04 0.0044 0 0.001 0 0.001", ctypes.byref(st), ctypes.byref(cal), 2000, None, None
        )
        is True
    )
    assert st.calibrated is True
    assert fw_lib.bench_parse_and_apply_command(b"DUTY 0.4", ctypes.byref(st), ctypes.byref(cal), 3000, None, None) is True
    assert st.armed is True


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
        "load_cell": {"offset_counts": 0.0, "n_per_count": 0.001},
        "acs758": {"zero_adc": 2048.0, "a_per_count": 0.04},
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
        date_str="20261223",
    )
    assert any(w.startswith("CAL ") for w in ser.written)
    assert "DUTY 0.5\n" in ser.written
    assert "HB\n" in ser.written
    assert ser.written[-1] == "STOP\n"

    out_fit = tmp_path / "bench_fit.json"
    assert bf.main(["--logs", str(logs_dir), "--out", str(out_fit)]) == 0
    fit = json.loads(out_fit.read_text())
    assert fit["motors"]["775_PLAN40"]["motor_r_ohm"]["bench"] == pytest.approx(0.21, abs=1e-4)
