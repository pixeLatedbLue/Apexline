"""Bicycle vehicle models for the MPC controller.

Two models, one parameter set:
  - kinematic bicycle  z = [x, y, yaw, v]            (robust at all speeds; the
    MPC prediction model and the low-speed plant)
  - dynamic bicycle    z = [x, y, yaw, vx, vy, r]     (the VD-faithful plant the
    harness integrates as "truth"; linear tyre model, valid above v_min)

All parameters are Formula-Student ESTIMATES (TODO: replace with measured values
from the VD/CAD team). Pure NumPy, no ROS - unit-testable and reusable.

References: Rajamani, "Vehicle Dynamics and Control", Ch. 2 (dynamic bicycle).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


@dataclass
class BicycleParams:
    # --- geometry / mass (FS estimates) ---
    m: float = 230.0          # kg, car + driver
    lf: float = 0.80          # m, CG -> front axle
    lr: float = 0.78          # m, CG -> rear axle   (wheelbase L = lf + lr = 1.58)
    Iz: float = 130.0         # kg m^2, yaw inertia (~ m*lf*lr estimate)
    # --- tyres (linear cornering stiffness per axle, N/rad; slick estimate) ---
    Cf: float = 50000.0
    Cr: float = 55000.0       # slightly stiffer rear (mild understeer)
    mu: float = 1.5           # tyre-road friction (slicks)
    g: float = 9.81
    # --- actuator / dynamic limits ---
    max_steer: float = 0.49   # rad (~28 deg, matches control_node/sim)
    max_steer_rate: float = 4.0   # rad/s
    max_accel: float = 4.0    # m/s^2
    max_decel: float = 8.0    # m/s^2
    v_min_dyn: float = 1.5    # m/s; below this the dynamic model is singular -> kinematic

    @property
    def L(self) -> float:
        return self.lf + self.lr


# ── kinematic bicycle  z = [x, y, yaw, v],  u = [a, delta] ───────────────────

def kinematic_continuous(z, u, p: BicycleParams):
    x, y, yaw, v = z
    a, delta = u
    return np.array([
        v * math.cos(yaw),
        v * math.sin(yaw),
        v * math.tan(delta) / p.L,
        a,
    ])


def kinematic_linearize(z, u, p: BicycleParams, dt: float):
    """Discrete affine LTV model  z+ = A z + B u + g  (forward-Euler Jacobians),
    linearised about the operating point (z, u). Used by the MPC."""
    _, _, yaw, v = z
    _, delta = u
    cos_d = math.cos(delta)
    A = np.eye(4)
    A[0, 2] += dt * (-v * math.sin(yaw))
    A[0, 3] += dt * math.cos(yaw)
    A[1, 2] += dt * (v * math.cos(yaw))
    A[1, 3] += dt * math.sin(yaw)
    A[2, 3] += dt * (math.tan(delta) / p.L)
    B = np.zeros((4, 2))
    B[2, 1] = dt * v / (p.L * cos_d * cos_d)   # d(yaw_dot)/d(delta)
    B[3, 0] = dt                                # d(v_dot)/d(a)
    f = kinematic_continuous(z, u, p)
    z = np.asarray(z, float)
    u = np.asarray(u, float)
    g = z + dt * f - A @ z - B @ u             # affine offset of the linearisation
    return A, B, g


# ── dynamic bicycle  z = [x, y, yaw, vx, vy, r],  u = [a, delta] ─────────────

def dynamic_continuous(z, u, p: BicycleParams):
    x, y, yaw, vx, vy, r = z
    a, delta = u
    if abs(vx) < p.v_min_dyn:
        # fall back to kinematic to avoid the 1/vx singularity at low speed;
        # decay any residual lateral velocity / yaw rate instead of freezing
        # them (a stopped car should not keep a stale vy/r)
        kz = np.array([x, y, yaw, vx])
        kd = kinematic_continuous(kz, u, p)
        return np.array([kd[0], kd[1], kd[2], kd[3], -5.0 * vy, -5.0 * r])
    # linear-tyre slip angles
    af = delta - math.atan2(vy + p.lf * r, vx)
    ar = -math.atan2(vy - p.lr * r, vx)
    Fyf = p.Cf * af
    Fyr = p.Cr * ar
    vx_dot = a - (Fyf * math.sin(delta)) / p.m + vy * r
    vy_dot = (Fyf * math.cos(delta) + Fyr) / p.m - vx * r
    r_dot = (p.lf * Fyf * math.cos(delta) - p.lr * Fyr) / p.Iz
    return np.array([
        vx * math.cos(yaw) - vy * math.sin(yaw),
        vx * math.sin(yaw) + vy * math.cos(yaw),
        r,
        vx_dot,
        vy_dot,
        r_dot,
    ])


def rk4_step(f, z, u, dt, p: BicycleParams):
    """One RK4 integration step of continuous dynamics f(z, u, p)."""
    z = np.asarray(z, float)
    k1 = f(z, u, p)
    k2 = f(z + 0.5 * dt * k1, u, p)
    k3 = f(z + 0.5 * dt * k2, u, p)
    k4 = f(z + dt * k3, u, p)
    return z + (dt / 6.0) * (k1 + 2 * k2 + 2 * k3 + k4)


def understeer_gradient(p: BicycleParams) -> float:
    """K_us (rad per m/s^2) - sign tells under/oversteer. Useful sanity check."""
    return p.m * (p.lr * p.Cr - p.lf * p.Cf) / (p.L * p.Cf * p.Cr)
