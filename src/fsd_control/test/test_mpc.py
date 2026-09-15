"""MPC sanity tests.

These used to be skipped behind an importorskip("cvxpy") guard, which silently
disabled them for good: cvxpy needs NumPy >= 2 and this workspace is pinned to
1.26. The controller was rewritten to assemble the QP and call OSQP directly for
exactly that reason, so the guard only hid the solver's only coverage.
"""

import math

import numpy as np
import pytest

pytest.importorskip("osqp")

from fsd_control.core.vehicle_dynamics import BicycleParams
from fsd_control.core.mpc import MpcController, build_reference


def _straight_path(length=200.0, n=200):
    xs = np.linspace(0.0, length, n)
    return np.column_stack([xs, np.zeros(n)])


def test_build_reference_shape_and_heading():
    path = _straight_path()
    ref = build_reference(path, np.full(len(path), 8.0), (0.0, 0.0, 0.0), 20, 0.05)
    assert ref.shape == (21, 4)
    assert np.allclose(ref[:, 2], 0.0, atol=1e-6)   # straight -> zero heading
    assert ref[1, 0] > ref[0, 0]                    # advances forward


def test_mpc_on_straight_commands_near_zero_steer():
    p = BicycleParams()
    mpc = MpcController(params=p, horizon=15, dt=0.05)
    path = _straight_path()
    vprof = np.full(len(path), 8.0)
    # on the line, aligned, at speed -> optimal steer ~ 0
    ref = build_reference(path, vprof, (0.0, 0.0, 0.0), mpc.horizon, mpc.dt)
    u0, pred = mpc.solve(np.array([0.0, 0.0, 0.0, 8.0]), ref, np.array([0.0, 0.0]))
    assert u0 is not None
    assert abs(u0[1]) < 0.02              # negligible steering
    assert abs(u0[0]) < 0.5               # negligible accel (already at target v)


def test_mpc_corrects_lateral_offset():
    p = BicycleParams()
    mpc = MpcController(params=p, horizon=20, dt=0.05)
    path = _straight_path()
    vprof = np.full(len(path), 8.0)
    ref = build_reference(path, vprof, (0.0, 1.0, 0.0), mpc.horizon, mpc.dt)
    # car is 1 m left of the line -> should steer right (negative) to return
    u0, _ = mpc.solve(np.array([0.0, 1.0, 0.0, 8.0]), ref, np.array([0.0, 0.0]))
    assert u0 is not None
    assert u0[1] < 0.0
