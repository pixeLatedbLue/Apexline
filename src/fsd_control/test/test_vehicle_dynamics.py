"""Known-answer tests for the bicycle models + the MPC linearisation."""

import math

import numpy as np

from fsd_control.core.vehicle_dynamics import (
    BicycleParams, kinematic_continuous, kinematic_linearize,
    dynamic_continuous, rk4_step, understeer_gradient,
)

P = BicycleParams()


def test_kinematic_straight():
    # zero steer, zero accel -> straight line at constant speed, constant yaw
    z = np.array([0.0, 0.0, 0.0, 5.0])
    dz = kinematic_continuous(z, [0.0, 0.0], P)
    assert np.allclose(dz, [5.0, 0.0, 0.0, 0.0])


def test_kinematic_yaw_rate_matches_geometry():
    v, delta = 8.0, 0.1
    z = np.array([0.0, 0.0, 0.0, v])
    dz = kinematic_continuous(z, [0.0, delta], P)
    assert math.isclose(dz[2], v * math.tan(delta) / P.L, rel_tol=1e-9)


def test_linearization_reproduces_euler_step():
    # A z + B u + g must equal the forward-Euler step z + dt*f(z,u) exactly
    z = np.array([1.0, 2.0, 0.3, 7.0])
    u = np.array([0.5, 0.08])
    dt = 0.05
    A, B, g = kinematic_linearize(z, u, P, dt)
    lhs = A @ z + B @ u + g
    rhs = z + dt * kinematic_continuous(z, u, P)
    assert np.allclose(lhs, rhs, atol=1e-9)


def test_dynamic_straight_no_lateral():
    # going straight (vy=0, r=0, delta=0) produces no lateral/yaw acceleration
    z = np.array([0.0, 0.0, 0.0, 10.0, 0.0, 0.0])
    dz = dynamic_continuous(z, [0.0, 0.0], P)
    assert abs(dz[4]) < 1e-9 and abs(dz[5]) < 1e-9
    assert math.isclose(dz[0], 10.0, rel_tol=1e-9)   # x_dot = vx


def test_dynamic_low_speed_falls_back_kinematic():
    # below v_min_dyn the model must not blow up (no 1/vx singularity)
    z = np.array([0.0, 0.0, 0.0, 0.5, 0.0, 0.0])
    dz = dynamic_continuous(z, [1.0, 0.2], P)
    assert np.all(np.isfinite(dz))


def test_dynamic_turn_yaws_correctly():
    # positive steer at speed -> positive yaw rate develops (turns left)
    z = np.array([0.0, 0.0, 0.0, 10.0, 0.0, 0.0])
    for _ in range(20):
        z = rk4_step(dynamic_continuous, z, [0.0, 0.1], 0.02, P)
    assert z[5] > 0.0   # yaw rate r > 0


def test_understeer_gradient_sign():
    # with the default params (stiffer/longer rear) the car is mildly understeer
    assert understeer_gradient(P) > 0.0
