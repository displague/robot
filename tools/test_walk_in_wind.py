"""Smoke tests for walk-in-wind leaned-CoM gating in tools/sim_tendon.py."""

import contextlib
import io
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sim_tendon as st


@pytest.fixture(autouse=True)
def _restore_wind():
    prev = st.WIND
    try:
        yield
    finally:
        st.WIND = prev


def test_lean_xy_is_zero_without_wind_and_nonzero_in_wind():
    st.WIND = None
    rig = st.Rig()
    rig.reset()
    rig.run(1.0)
    assert float(abs(rig.lean_xy[0])) == 0.0
    assert float(abs(rig.lean_xy[1])) == 0.0

    st.WIND = dict(mean=7.0, gust=0.0, dir="left", seed=0)
    rig.reset()
    rig.run(3.0)
    assert abs(float(rig.lean_xy[0])) > 0.002


def test_walk_stands_in_5ms_left_wind():
    st.WIND = dict(mean=5.0, gust=0.0, dir="left", seed=0)
    rig = st.Rig()
    rig.reset()
    fns = {k: fn for k, _, _, fn in st.scenarios()}
    with contextlib.redirect_stdout(io.StringIO()):
        fns["walk"](rig)
    assert rig.standing()
