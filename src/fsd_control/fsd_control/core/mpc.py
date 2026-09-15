"""Model-predictive path-tracking controller (kinematic-prediction LTV-MPC).

Each step it linearises the kinematic bicycle around the reference trajectory,
builds a quadratic program over a horizon, and solves for the steering + accel
that minimise tracking error subject to actuator and grip limits. The plant it is
evaluated against (in the harness / sim) is the *dynamic* bicycle, so this is a
VD-faithful evaluation even though the prediction model is kinematic - the
robust, widely-used FS choice. The dynamic effects enter as constraints
(friction-ellipse speed cap) and via the dynamic plant.

Dependencies: numpy, scipy, osqp. The QP is assembled and solved with OSQP
DIRECTLY (no cvxpy) so it runs under the ROS NumPy-1.26 stack -- cvxpy's wheels
require NumPy>=2 and won't import there. ~2 ms/solve, warm-started.

Real-time note: this rebuilds the sparse QP each solve (simple + correct). Since
the sparsity pattern is fixed, the Jetson path is osqp.update() on the cached
problem instead of setup() each tick; structure is kept close to that.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from .vehicle_dynamics import BicycleParams, kinematic_linearize


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def build_reference(path, speed_profile, pose, n, dt, *, closed=True):
    """Sample (n+1) reference states [x, y, yaw, v] ahead of the car along the
    path, spaced by the local reference speed * dt (so the horizon covers the
    distance the car will actually travel)."""
    path = np.asarray(path, float)
    speed_profile = np.asarray(speed_profile, float)
    m = len(path)
    px, py, _ = pose
    i0 = int(np.argmin(np.linalg.norm(path - [px, py], axis=1)))

    # cumulative arc length along the (closed) path
    pts = np.vstack([path, path[0]]) if closed else path
    seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    total = s[-1]

    ref = np.zeros((n + 1, 4))
    cur_s = s[i0]
    for k in range(n + 1):
        ss = cur_s % total if closed else min(cur_s, total)
        j = int(np.searchsorted(s, ss) - 1)
        j = max(0, min(j, m - 1))
        jn = (j + 1) % m
        denom = (s[j + 1] - s[j]) if (s[j + 1] - s[j]) > 1e-6 else 1.0
        frac = (ss - s[j]) / denom
        x = path[j, 0] + frac * (path[jn, 0] - path[j, 0])
        y = path[j, 1] + frac * (path[jn, 1] - path[j, 1])
        yaw = math.atan2(path[jn, 1] - path[j, 1], path[jn, 0] - path[j, 0])
        v = float(speed_profile[j])
        ref[k] = [x, y, yaw, v]
        # advance arc length by the distance covered this step
        cur_s += max(v, 0.5) * dt
    # make yaw continuous so the MPC doesn't see +-pi jumps
    for k in range(1, n + 1):
        ref[k, 2] = ref[k - 1, 2] + _wrap(ref[k, 2] - ref[k - 1, 2])
    return ref


@dataclass
class MpcWeights:
    # Stability-biased starting point (see MPC.md "tuning"): position + heading
    # tracking, secondary speed, and deliberately STRONG steer-effort/rate +
    # terminal weights so the first run tracks smoothly instead of chattering.
    # The harness `tune()` sweep refines these on the first Linux run.
    q_pos: float = 2.0        # x, y tracking
    q_yaw: float = 1.0        # heading tracking
    q_v: float = 0.5          # speed tracking (secondary to path)
    r_accel: float = 0.01     # accel effort
    r_steer: float = 0.3      # steer effort (discourage big absolute steer)
    rd_accel: float = 0.01    # accel rate
    rd_steer: float = 8.0     # steer rate -> smoothness, the key anti-oscillation knob
    terminal_scale: float = 10.0   # strong terminal weight -> closed-loop stability


@dataclass
class MpcController:
    params: BicycleParams = field(default_factory=BicycleParams)
    horizon: int = 20
    dt: float = 0.05
    weights: MpcWeights = field(default_factory=MpcWeights)

    def __post_init__(self):
        w = self.weights
        self.Q = np.diag([w.q_pos, w.q_pos, w.q_yaw, w.q_v])
        self.Qf = self.Q * w.terminal_scale
        self.R = np.diag([w.r_accel, w.r_steer])
        self.Rd = np.diag([w.rd_accel, w.rd_steer])

    def _feedforward(self, ref, k):
        """Operating-point input (a_ff, delta_ff) for linearising step k."""
        p = self.params
        v = max(ref[k, 3], 0.5)
        if k + 1 <= self.horizon:
            dyaw = ref[k + 1, 2] - ref[k, 2]
            ds = max(v * self.dt, 1e-3)
            kappa = dyaw / ds
            a_ff = (ref[k + 1, 3] - ref[k, 3]) / self.dt
        else:
            kappa, a_ff = 0.0, 0.0
        delta_ff = math.atan(p.L * kappa)
        delta_ff = float(np.clip(delta_ff, -p.max_steer, p.max_steer))
        a_ff = float(np.clip(a_ff, -p.max_decel, p.max_accel))
        return np.array([a_ff, delta_ff])

    def solve(self, state_xyyawv, ref, u_prev, v_cap=None):
        """Solve for the next (accel, steer). state is [x, y, yaw, v]; ref is the
        (n+1, 4) output of build_reference; u_prev is the last applied input.
        Returns (u0, predicted_states) or (None, None) if infeasible.

        Assembles the LTV-MPC as a sparse QP and solves it with OSQP directly
        (no cvxpy) so it runs under the ROS NumPy 1.26 stack and warm-starts fast.
        Decision vector x = [Z_0..Z_n (4 each), U_0..U_{n-1} (2 each), S (n slacks)].
        """
        import osqp
        from scipy import sparse

        p, n, dt = self.params, self.horizon, self.dt
        z0 = np.asarray(state_xyyawv, float).copy()
        z0[2] = ref[0, 2] + _wrap(z0[2] - ref[0, 2])   # keep yaw on the ref branch
        u_prev = np.asarray(u_prev, float)

        nz, nu = 4 * (n + 1), 2 * n
        use_slack = v_cap is not None
        ns = n if use_slack else 0
        N = nz + nu + ns

        def zi(k, i):  # index of state i (0..3) at step k (0..n)
            return 4 * k + i

        def ui(k, j):  # index of input j (0..1) at step k (0..n-1)
            return nz + 2 * k + j

        def si(k):     # index of slack at step k
            return nz + nu + k

        qd = np.diag(self.Q).astype(float)      # Q, R, Rd are diagonal by construction
        qfd = np.diag(self.Qf).astype(float)
        rd = np.diag(self.R).astype(float)
        rdd = np.diag(self.Rd).astype(float)

        # ── cost: 0.5 x' P x + q' x  (P upper-triangular for OSQP) ──
        Pr, Pc, Pv = [], [], []
        q = np.zeros(N)

        def padd(i, j, v):   # accumulate into the upper triangle
            Pr.append(min(i, j)); Pc.append(max(i, j)); Pv.append(v)

        for k in range(n + 1):
            qk = qfd if k == n else qd
            for i in range(4):
                padd(zi(k, i), zi(k, i), 2.0 * qk[i])
                q[zi(k, i)] += -2.0 * qk[i] * ref[k, i]
        for k in range(n):
            for j in range(2):
                padd(ui(k, j), ui(k, j), 2.0 * rd[j])            # input effort R
                padd(ui(k, j), ui(k, j), 2.0 * rdd[j])           # rate: own term
                if k == 0:
                    q[ui(0, j)] += -2.0 * rdd[j] * u_prev[j]     # rate vs u_prev
                else:
                    padd(ui(k - 1, j), ui(k - 1, j), 2.0 * rdd[j])
                    padd(ui(k - 1, j), ui(k, j), -2.0 * rdd[j])  # cross (upper)
        for k in range(ns):
            padd(si(k), si(k), 100.0)   # 2 * 50 * S^2
            q[si(k)] += 200.0           # 200 * S

        P = sparse.csc_matrix((Pv, (Pr, Pc)), shape=(N, N))

        # ── constraints: l <= A x <= u ──
        Ar, Ac, Av, lo, hi = [], [], [], [], []
        row = [0]

        def add(pairs, l_, u_):
            for c, v in pairs:
                Ar.append(row[0]); Ac.append(c); Av.append(v)
            lo.append(l_); hi.append(u_); row[0] += 1

        INF = np.inf
        for i in range(4):                                   # Z0 == z0
            add([(zi(0, i), 1.0)], z0[i], z0[i])
        a_lat_max = max(p.mu * p.g, 1e-3)
        for k in range(n):                                   # dynamics Z_{k+1}=A Z_k+B U_k+g
            u_op = self._feedforward(ref, k)
            A, B, g = kinematic_linearize(ref[k], u_op, p, dt)
            for i in range(4):
                pairs = [(zi(k + 1, i), 1.0)]
                for jj in range(4):
                    if A[i, jj] != 0.0:
                        pairs.append((zi(k, jj), -float(A[i, jj])))
                for jj in range(2):
                    if B[i, jj] != 0.0:
                        pairs.append((ui(k, jj), -float(B[i, jj])))
                add(pairs, float(g[i]), float(g[i]))
        for k in range(n):                                   # input + friction-ellipse cap
            v_ref = ref[k, 3]
            dyaw = ref[k + 1, 2] - ref[k, 2]
            kappa = dyaw / max(v_ref * dt, 1e-3)
            a_lat = v_ref * v_ref * abs(kappa)
            a_acc = p.max_accel * math.sqrt(max(0.0, 1.0 - min(1.0, a_lat / a_lat_max) ** 2))
            add([(ui(k, 0), 1.0)], -p.max_decel, a_acc)
            add([(ui(k, 1), 1.0)], -p.max_steer, p.max_steer)
            if k == 0:                                        # steer rate vs u_prev
                add([(ui(0, 1), 1.0)], u_prev[1] - p.max_steer_rate * dt,
                    u_prev[1] + p.max_steer_rate * dt)
            else:
                add([(ui(k, 1), 1.0), (ui(k - 1, 1), -1.0)],
                    -p.max_steer_rate * dt, p.max_steer_rate * dt)
            add([(zi(k + 1, 3), 1.0)], 0.0, INF)              # v >= 0
            if use_slack:                                    # soft speed cap
                add([(zi(k + 1, 3), 1.0), (si(k), -1.0)], -INF, float(v_cap[k + 1]))
                add([(si(k), 1.0)], 0.0, INF)                # slack >= 0

        A_mat = sparse.csc_matrix((Av, (Ar, Ac)), shape=(row[0], N))
        prob = osqp.OSQP()
        try:
            prob.setup(P=P, q=q, A=A_mat, l=np.array(lo), u=np.array(hi),
                       verbose=False, warm_start=True, polish=True)
            res = prob.solve()
        except Exception:
            return None, None
        if res.x is None or res.info.status_val not in (1, 2):   # solved / solved_inaccurate
            return None, None
        x = np.asarray(res.x)
        if not np.all(np.isfinite(x)):
            return None, None
        u0 = np.array([x[ui(0, 0)], x[ui(0, 1)]])
        return u0, x[:nz].reshape(n + 1, 4)
