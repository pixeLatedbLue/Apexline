"""Standalone closed-loop MPC test harness + auto-tuner (no ROS / no Gazebo).

Runs the MPC against the DYNAMIC bicycle plant on a closed test track, scores the
result (cross-track error, steering smoothness, feasibility), and can sweep the
key weights to pick a good starting tune. This is the offline iteration loop.

    python -m fsd_control.core.harness        # auto-tune, then run+plot the best
    python -m fsd_control.core.harness run     # just run the default tune
    python -m fsd_control.core.harness tune    # just the weight sweep

Needs: numpy, cvxpy, osqp, matplotlib.
"""

from __future__ import annotations

import math
import sys

import numpy as np

from .vehicle_dynamics import BicycleParams, dynamic_continuous, rk4_step
from .mpc import MpcController, MpcWeights, build_reference


# ── test tracks ──────────────────────────────────────────────────────────────

def make_oval(a=32.0, b=20.0, n=240):
    t = np.linspace(0.0, 2.0 * np.pi, n, endpoint=False)
    return np.column_stack([a * np.cos(t), b * np.sin(t)])


def curvature(path):
    ahead = np.roll(path, -1, axis=0)
    behind = np.roll(path, 1, axis=0)
    d1 = (ahead - behind) / 2.0
    d2 = ahead - 2.0 * path + behind
    num = np.abs(d1[:, 0] * d2[:, 1] - d1[:, 1] * d2[:, 0])
    return num / (d1[:, 0] ** 2 + d1[:, 1] ** 2 + 1e-9) ** 1.5


def speed_profile(path, p, vmax=18.0, vmin=3.0):
    v = np.sqrt(p.mu * p.g / np.maximum(curvature(path), 1e-4))
    return np.clip(v, vmin, vmax)


def cross_track(p, path, closed=True):
    """True distance from point p to the polyline (segment-projected).
    Nearest-WAYPOINT distance has a floor of half the point spacing, which
    would swamp the tracking metric; project onto the segments instead."""
    a = path
    b = np.roll(path, -1, axis=0)
    if not closed:
        a, b = path[:-1], path[1:]
    ab = b - a
    ap = np.asarray(p, float) - a
    t = np.clip(np.einsum("ij,ij->i", ap, ab) /
                (np.einsum("ij,ij->i", ab, ab) + 1e-12), 0.0, 1.0)
    proj = a + t[:, None] * ab
    return float(np.min(np.linalg.norm(proj - np.asarray(p, float), axis=1)))


# ── closed-loop simulation + metrics ─────────────────────────────────────────

def simulate(weights=None, p=None, dt=0.05, t_end=30.0, start_offset=0.0):
    """Run MPC vs the dynamic plant around the oval. start_offset puts the car
    that many metres laterally off the line at t=0 (tests correction)."""
    p = p or BicycleParams()
    mpc = MpcController(params=p, horizon=20, dt=dt, weights=weights or MpcWeights())
    path = make_oval()
    vprof = speed_profile(path, p)

    x0, y0 = path[0]
    yaw0 = math.atan2(path[1, 1] - path[0, 1], path[1, 0] - path[0, 0])
    # offset perpendicular to the start heading
    nx, ny = -math.sin(yaw0), math.cos(yaw0)
    z = np.array([x0 + start_offset * nx, y0 + start_offset * ny, yaw0,
                  max(vprof[0], 3.0), 0.0, 0.0])
    u_prev = np.array([0.0, 0.0])

    xs, ys, vs, steers, elat, ts = [], [], [], [], [], []
    infeasible = 0
    steps = int(t_end / dt)
    for i in range(steps):
        state = np.array([z[0], z[1], z[2], z[3]])
        ref = build_reference(path, vprof, (z[0], z[1], z[2]), mpc.horizon, dt)
        u0, _ = mpc.solve(state, ref, u_prev)
        if u0 is None:
            u0 = np.array([-p.max_decel, 0.0])
            infeasible += 1
        u_prev = u0
        z = rk4_step(dynamic_continuous, z, u0, dt, p)
        d = cross_track([z[0], z[1]], path, closed=True)
        xs.append(z[0]); ys.append(z[1]); vs.append(z[3])
        steers.append(u0[1]); elat.append(d); ts.append(i * dt)

    elat = np.array(elat)
    steers = np.array(steers)
    # steering oscillation: sign changes of the steering rate, per second
    dsteer = np.diff(steers)
    reversals = int(np.sum(np.abs(np.diff(np.sign(dsteer))) > 0))
    metrics = {
        "rms_lat": float(np.sqrt(np.mean(elat ** 2))),
        "max_lat": float(elat.max()),
        "mean_v": float(np.mean(vs)),
        "min_v": float(np.min(vs)),
        "reversals_per_s": reversals / max(t_end, 1e-6),
        "infeasible_frac": infeasible / max(steps, 1),
    }
    log = {"x": xs, "y": ys, "v": vs, "steer": steers, "e_lat": elat,
           "t": ts, "path": path, "metrics": metrics}
    return log


def _score(m):
    """Lower is better: tight tracking + smooth steering + feasible + no blow-up."""
    return (m["rms_lat"]
            + 0.10 * m["reversals_per_s"]
            + 50.0 * m["infeasible_frac"]
            + 10.0 * max(0.0, m["max_lat"] - 3.0))


# ── entry points ─────────────────────────────────────────────────────────────

def run(weights=None, plot=True):
    log = simulate(weights=weights)
    m = log["metrics"]
    print("rms_lat=%.3f m  max_lat=%.3f m  mean_v=%.1f  min_v=%.1f  "
          "reversals/s=%.2f  infeasible=%.1f%%  score=%.3f"
          % (m["rms_lat"], m["max_lat"], m["mean_v"], m["min_v"],
             m["reversals_per_s"], 100 * m["infeasible_frac"], _score(m)))
    if plot:
        try:
            import matplotlib
            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
            path = log["path"]
            fig, ax = plt.subplots(1, 3, figsize=(16, 5))
            ax[0].plot(path[:, 0], path[:, 1], "k--", lw=1, label="raceline")
            ax[0].plot(log["x"], log["y"], "b", lw=1.5, label="MPC + dynamic plant")
            ax[0].axis("equal"); ax[0].legend(); ax[0].set_title("track")
            ax[1].plot(log["t"], log["v"]); ax[1].set_title("speed (m/s)")
            ax[2].plot(log["t"], log["e_lat"]); ax[2].set_title("cross-track (m)")
            fig.tight_layout(); fig.savefig("mpc_harness.png", dpi=110)
            print("saved mpc_harness.png")
        except Exception as exc:  # pragma: no cover
            print("plot skipped: %s" % exc)
    return log


def tune():
    """Sweep the key weights, score each, print a ranked table, return the best."""
    grid_rd_steer = [3.0, 8.0, 20.0]   # steer-rate (smoothness)
    grid_q_pos = [1.5, 3.0]            # tracking aggressiveness
    results = []
    print("auto-tuning (this runs the sim several times)...")
    for rd in grid_rd_steer:
        for q in grid_q_pos:
            w = MpcWeights(q_pos=q, rd_steer=rd)
            m = simulate(weights=w, t_end=18.0, start_offset=1.5)["metrics"]
            s = _score(m)
            results.append((s, q, rd, m))
            print("  q_pos=%4.1f rd_steer=%4.1f -> score=%.3f "
                  "(rms_lat=%.3f reversals/s=%.2f infeasible=%.0f%%)"
                  % (q, rd, s, m["rms_lat"], m["reversals_per_s"],
                     100 * m["infeasible_frac"]))
    results.sort(key=lambda r: r[0])
    best = results[0]
    print("\nBEST: q_pos=%.1f rd_steer=%.1f  (score %.3f)" % (best[1], best[2], best[0]))
    print("Paste into MpcWeights:  q_pos=%.1f, rd_steer=%.1f" % (best[1], best[2]))
    return MpcWeights(q_pos=best[1], rd_steer=best[2])


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else "all"
    if mode == "run":
        run()
    elif mode == "tune":
        tune()
    else:
        best = tune()
        print("\nrunning the best tune with a full lap + plot:")
        run(weights=best)


if __name__ == "__main__":
    main()
