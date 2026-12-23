"""Tests for the head IMU vestibular channel across export_mjcf, export_standin, sim_tendon, and sensor_sweep."""

import os
import sys

import mujoco
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))

import export_mjcf as em  # noqa: E402
import export_standin as es  # noqa: E402
import sensor_sweep as ss  # noqa: E402
import sim_tendon as st  # noqa: E402


def test_models_include_head_imu_sensors():
    m = mujoco.MjModel.from_xml_path(os.path.join(ROOT, "sim", "robot.xml"))
    names = {m.sensor(i).name for i in range(m.nsensor)}
    assert {"head_imu_quat", "head_imu_gyro", "head_imu_acc"} <= names

    ms = mujoco.MjModel.from_xml_path(os.path.join(ROOT, "sim", "robot_standin.xml"))
    snames = {ms.sensor(i).name for i in range(ms.nsensor)}
    assert {"head_quat", "head_imu_gyro", "head_imu_acc"} <= snames

    # Exporters match committed files
    assert open(os.path.join(ROOT, "sim", "robot.xml")).read() == em.build()[0]
    assert open(os.path.join(ROOT, "sim", "robot_standin.xml")).read() == es.build()[0]


def test_head_imu_reads_motion_and_sensor_sweep_adds_delay_bias_noise():
    rig = st.Rig()
    rig.reset()
    rig.target["neck_pitch"] = 0.5
    rig.run(0.3)
    q, g, a = rig.head_imu()
    assert q.shape == (4,) and g.shape == (3,) and a.shape == (3,)
    assert np.linalg.norm(g) > 0.05

    # "truth" returns the raw Rig.head_imu() reading
    truth = ss.SensedRig("truth", seed=0)
    truth.reset()
    truth.target["neck_pitch"] = 0.5
    truth.run(0.3)
    tq, tg, ta = truth.head_imu()
    assert np.allclose(tq, q) and np.allclose(tg, g) and np.allclose(ta, a)

    # Delay check: a step in head rate appears ~delay (20 ms in delay20) later
    delayed = ss.SensedRig("delay20", seed=0)
    delayed.reset()
    delayed.run(0.1)
    delayed.target["neck_pitch"] = 0.8
    delayed.run(0.018)
    _, g_raw_now, _ = st.Rig.head_imu(delayed)
    _, g_delayed_now, _ = delayed.head_imu()
    assert g_raw_now[0] > 0.15 and g_delayed_now[0] < -0.10
    delayed.run(0.025)
    _, g_after, _ = delayed.head_imu()
    assert g_after[0] > 0.15

    # Different seeds differ in bias/noise
    s1 = ss.SensedRig("lc_fast", seed=0)
    s2 = ss.SensedRig("lc_fast", seed=1)
    for r in (s1, s2):
        r.reset()
        r.target["neck_pitch"] = 0.5
        r.run(0.3)
    _, g1, a1 = s1.head_imu()
    _, g2, a2 = s2.head_imu()
    assert not np.allclose(g1, g2)
    assert not np.allclose(a1, a2)


def test_head_imu_rng_does_not_shift_com_or_foot_sensors():
    r1 = ss.SensedRig("fsr_fast", seed=3)
    r1.reset()
    r1.run(0.2)
    com1, pos1, f1 = r1._meas()

    orig = dict(ss.CASES["fsr_fast"])
    ss.CASES["fsr_fast"] = orig | dict(
        head_gyro_bias=5.0, head_gyro_noise=2.0, head_acc_bias=5.0, head_acc_noise=2.0
    )
    try:
        r2 = ss.SensedRig("fsr_fast", seed=3)
        r2.reset()
        r2.run(0.2)
        com2, pos2, f2 = r2._meas()
    finally:
        ss.CASES["fsr_fast"] = orig

    assert np.array_equal(com1, com2)
    assert np.array_equal(pos1, pos2)
    assert np.array_equal(f1, f2)
