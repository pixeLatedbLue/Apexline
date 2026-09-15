"""Skidpad figure-eight geometry, reconstructed from perceived cones.

The FSG skidpad (D4.1) is two tangent circles: a right circle and a left circle,
centre-to-centre 18.25 m, driving-lane centreline radius 9.125 m.  The car drives
the right circle clockwise, then the left circle counter-clockwise (a figure of
eight), warm-up laps first and then timed laps.

Unlike a normal track, the generic cone->centreline pipeline cannot trace a
self-intersecting figure-eight, so we recover the geometry directly: fit a circle
to each circle's cones, then drive each circle in turn as its own closed loop.
No ROS here -- pure numpy so it can be unit-tested.
"""

import numpy as np

# FSG D4.1 nominal geometry, used only to sanity-check the perceived fit.
NOMINAL_RADIUS = 9.125
NOMINAL_SEPARATION = 18.25


def fit_circle(points):
    """Least-squares circle fit. Returns (centre[2], radius) or None."""
    pts = np.asarray(points, float)
    if pts.ndim != 2 or len(pts) < 3:
        return None
    x, y = pts[:, 0], pts[:, 1]
    a = np.column_stack([2.0 * x, 2.0 * y, np.ones(len(x))])
    b = x * x + y * y
    try:
        sol, *_ = np.linalg.lstsq(a, b, rcond=None)
    except np.linalg.LinAlgError:
        return None
    cx, cy, c = sol
    r2 = c + cx * cx + cy * cy
    if not np.isfinite(r2) or r2 <= 0.0:
        return None
    return np.array([cx, cy]), float(np.sqrt(r2))


def circle_path(centre, radius, clockwise, k=160):
    """A closed polyline around *centre* ordered in the traversal direction
    (clockwise=True -> decreasing angle), so pure-pursuit follows it correctly."""
    a = np.linspace(0.0, 2.0 * np.pi, k, endpoint=False)
    if clockwise:
        a = -a
    return np.asarray(centre, float) + radius * np.column_stack([np.cos(a), np.sin(a)])


def fit_skidpad(right_cones, left_cones,
                radius_bounds=(6.0, 13.0), separation_bounds=(12.0, 25.0)):
    """Fit both circles and validate against the nominal skidpad geometry.

    right_cones / left_cones: Nx2 arrays of the two circles' cones (in the sim
    these are the blue and yellow cones respectively).
    Returns dict(center_r, center_l, radius, crossing) or None if not confident.
    """
    fr = fit_circle(right_cones)
    fl = fit_circle(left_cones)
    if fr is None or fl is None:
        return None
    center_r, rr = fr
    center_l, rl = fl
    radius = 0.5 * (rr + rl)
    separation = float(np.linalg.norm(center_r - center_l))
    if not (radius_bounds[0] <= radius <= radius_bounds[1]):
        return None
    if not (separation_bounds[0] <= separation <= separation_bounds[1]):
        return None
    return {
        "center_r": center_r,
        "center_l": center_l,
        "radius": radius,
        "crossing": 0.5 * (center_r + center_l),
    }
