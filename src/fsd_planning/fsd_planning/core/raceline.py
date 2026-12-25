import numpy as np
from scipy.optimize import minimize
from scipy.signal import find_peaks

from .geometry import (as_points, boundary_halfwidths, normals_of_loop,
                       curvature_along, resample_loop)


def minimum_curvature_raceline(centerline, left_cones, right_cones,
                               car_width=1.5, safety=0.2, return_info=False):
    if car_width <= 0.0:
        raise ValueError("car_width must be positive.")
    if safety < 0.0:
        raise ValueError("safety must be non-negative.")
    centerline = as_points(centerline, "centerline", min_points=3)
    left_cones = as_points(left_cones, "left_cones", min_points=3)
    right_cones = as_points(right_cones, "right_cones", min_points=3)
    normals = normals_of_loop(centerline)
    half_width, left_clearance, right_clearance = boundary_halfwidths(
        centerline, left_cones, right_cones)
    allowed = np.clip(half_width - (car_width / 2 + safety), 0.0, None)

    def second_difference(points):
        return (np.roll(points, -1, axis=0) - 2.0 * points
                + np.roll(points, 1, axis=0))

    def total_bending(shift):
        """Bending energy and its exact gradient with respect to `shift`.

        The gradient matters for more than speed. Without it SciPy estimates one
        by finite differences, which costs len(shift) + 1 evaluations per step
        and exhausts L-BFGS-B's default 15000-evaluation budget long before the
        line converges. The run then reports failure and the safety net below
        returns the centreline.
        """
        bend = second_difference(centerline + shift[:, None] * normals)
        gradient = 2.0 * np.sum(second_difference(bend) * normals, axis=1)
        return np.sum(bend ** 2), gradient

    bounds = [(-a, a) for a in allowed]
    result = minimize(total_bending, np.zeros(len(centerline)), jac=True,
                      method="L-BFGS-B", bounds=bounds,
                      options={"maxiter": 5000, "ftol": 1e-9})
    shift = result.x
    raceline = centerline + shift[:, None] * normals

    # Safety net: if the optimiser failed, returned a non-finite line, or pushed
    # the line outside the allowed track corridor, drive the centreline instead
    # of an unvalidated raceline.
    out_of_bounds = bool(np.any(np.abs(shift) > allowed + 1e-6))
    fallback = (not bool(result.success)) or out_of_bounds \
        or not np.all(np.isfinite(raceline))
    if fallback:
        raceline = centerline.copy()
        shift = np.zeros(len(centerline))

    # Re-establish uniform arc-length spacing so curvature/speed estimates are
    # accurate at the apexes (where the lateral shift is largest).
    raceline = resample_loop(raceline, len(centerline))

    # NOTE: `shift` is the optimiser's raw per-centreline-point decision vector.
    # After the re-resampling above it is NO LONGER index-aligned to `raceline`
    # (raceline != centerline + shift*normals anymore). Treat shift as a
    # diagnostic only; do not index it against the returned raceline. Likewise
    # the info clearance/allowed_shift arrays are per original centreline point.
    if not return_info:
        return raceline, shift
    info = {
        "optimizer_success": bool(result.success),
        "optimizer_message": str(result.message),
        "optimizer_iterations": int(result.get("nit", 0)),
        "fallback_to_centerline": bool(fallback),
        "min_half_width": float(np.min(half_width)) if len(half_width) else 0.0,
        "mean_half_width": float(np.mean(half_width)) if len(half_width) else 0.0,
        "left_clearance": left_clearance,
        "right_clearance": right_clearance,
        "allowed_shift": allowed,
    }
    return raceline, shift, info


def find_apexes(raceline, min_gap=12, height_fraction=0.4, flat_rel_std=0.1):
    if len(raceline) < 3:
        return np.array([], dtype=int)
    curv = curvature_along(raceline, closed=True)
    if curv.max() <= 1e-12:
        return np.array([], dtype=int)
    # Near-constant curvature (skidpad / large sweeping circle) has no real
    # apexes; find_peaks on a flat profile returns only noise, so bail out.
    if curv.std() / (curv.mean() + 1e-9) < flat_rel_std:
        return np.array([], dtype=int)
    wrapped = np.concatenate([curv, curv[:min_gap]])
    peaks, _ = find_peaks(wrapped, distance=min_gap,
                          height=height_fraction * curv.max(),
                          prominence=height_fraction * (curv.max() - curv.min()))
    return np.unique(peaks % len(curv))
