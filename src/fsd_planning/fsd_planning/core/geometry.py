import numpy as np


def as_points(points, name="points", min_points=0):
    arr = np.asarray(points, float)
    if arr.size == 0:
        arr = np.zeros((0, 2), dtype=float)
    if arr.ndim == 1 and arr.size % 2 != 0:
        raise ValueError(f"{name} must be an Nx2 coordinate array.")
    try:
        arr = arr.reshape(-1, 2)
    except ValueError as exc:
        raise ValueError(f"{name} must be an Nx2 coordinate array.") from exc
    if len(arr) < min_points:
        raise ValueError(f"{name} must contain at least {min_points} points.")
    if not np.all(np.isfinite(arr)):
        raise ValueError(f"{name} contains NaN or infinite coordinates.")
    return arr


def unit(v):
    n = np.linalg.norm(v)
    return v / n if n > 1e-12 else v


def remove_duplicates(points, tolerance=0.01):
    kept = []
    for p in points:
        if all(np.linalg.norm(p - q) > tolerance for q in kept):
            kept.append(p)
    return np.array(kept) if kept else np.zeros((0, 2))


def normals_of_loop(points):
    ahead = np.roll(points, -1, axis=0)
    behind = np.roll(points, 1, axis=0)
    travel = ahead - behind
    travel = travel / (np.linalg.norm(travel, axis=1, keepdims=True) + 1e-12)
    return np.column_stack([-travel[:, 1], travel[:, 0]])


def smooth_loop(points, window):
    if window < 2 or len(points) < window:
        return points
    n = len(points)
    half = window // 2
    out = np.zeros_like(points)
    for i in range(n):
        idx = [(i + j) % n for j in range(-half, half + 1)]
        out[i] = points[idx].mean(axis=0)
    return out


def resample_loop(points, n_points):
    loop = np.vstack([points, points[0]])
    step = np.linalg.norm(np.diff(loop, axis=0), axis=1)
    distance = np.concatenate([[0.0], np.cumsum(step)])
    if distance[-1] < 1e-9:
        base = points[0] if len(points) else np.zeros(2)
        return np.repeat(np.asarray(base, float)[None, :], n_points, axis=0)
    wanted = np.linspace(0.0, distance[-1], n_points, endpoint=False)
    x = np.interp(wanted, distance, loop[:, 0])
    y = np.interp(wanted, distance, loop[:, 1])
    return np.column_stack([x, y])


def curvature_along(points, closed=False):
    pts = np.asarray(points, float)
    if closed and len(pts) >= 3:
        ahead = np.roll(pts, -1, axis=0)
        behind = np.roll(pts, 1, axis=0)
        d1 = (ahead - behind) / 2.0
        d2 = ahead - 2.0 * pts + behind
        dx, dy = d1[:, 0], d1[:, 1]
        ddx, ddy = d2[:, 0], d2[:, 1]
    else:
        dx, dy = np.gradient(pts[:, 0]), np.gradient(pts[:, 1])
        ddx, ddy = np.gradient(dx), np.gradient(dy)
    return np.abs(dx * ddy - dy * ddx) / (dx * dx + dy * dy + 1e-9) ** 1.5


def _side_distance(point, normal, tangent, cones, fallback, tangent_window):
    if len(cones) == 0:
        return fallback
    rel = cones - point
    signed = rel @ normal
    along = np.abs(rel @ tangent)
    local = signed[(signed > 0.0) & (along <= tangent_window)]
    if len(local):
        return float(np.min(local))
    ahead = signed[signed > 0.0]
    if len(ahead):
        return float(np.min(ahead))
    return fallback


def reject_boundary_outliers(centerline, left_cones, right_cones,
                             min_offset=0.5, mad_k=3.5, max_drop_frac=0.25):
    """Repair the boundary sets: RE-SIDE mis-classified cones, drop only phantoms.

    The raceline is only as good as the boundaries it is built from. A cone that
    was mis-CLASSIFIED (a yellow seen as blue) sits on the wrong side of the
    track and corrupts two things at once: the measured width collapses there,
    and the centreline is pulled off course -- so the planned line ends up
    passing far too close to real cones on that corner.

    The fix is NOT to delete it. A mis-classified cone is still a PHYSICALLY
    REAL cone; removing it from the boundary set removes it from the width
    constraint and the optimiser will happily route the line straight through
    where it actually stands. (Measured: deleting them made the planned line
    WORSE -- worst clearance 0.55 -> 0.47 m.) So cones on the wrong side are
    MOVED to the side their geometry says they belong to.

    Only genuinely unusable points are dropped: cones sitting essentially ON the
    centreline (< min_offset), which cannot be a boundary of a track the car is
    driving down and are almost always perception phantoms. `max_drop_frac` is a
    safety valve -- if the test wants to discard a large fraction, the centreline
    itself is suspect, so nothing is dropped.

    Returns (left_clean, right_clean, n_changed).
    """
    line = as_points(centerline, "centerline", min_points=3)
    left = as_points(left_cones, "left_cones")
    right = as_points(right_cones, "right_cones")
    if len(left) == 0 or len(right) == 0:
        return left, right, 0
    normals = normals_of_loop(line)

    def signed_offsets(cones):
        if len(cones) == 0:
            return np.zeros(0)
        d = np.linalg.norm(cones[:, None, :] - line[None, :, :], axis=2)
        idx = np.argmin(d, axis=1)
        rel = cones - line[idx]
        return np.einsum("ij,ij->i", rel, normals[idx])

    lo, ro = signed_offsets(left), signed_offsets(right)
    # normals_of_loop's sign is not guaranteed; orient so "left" is positive,
    # using medians (robust to the very outliers being hunted)
    if np.median(lo) - np.median(ro) < 0.0:
        lo, ro, flip = -lo, -ro, True
    else:
        flip = False

    all_pts = np.vstack([left, right])
    all_off = np.concatenate([lo, ro])
    # phantoms: sitting on the centreline of a track we are driving down
    phantom = np.abs(all_off) < min_offset
    if phantom.mean() > max_drop_frac:
        phantom = np.zeros(len(all_pts), bool)      # centreline suspect: keep all
    keep = ~phantom
    pts, off = all_pts[keep], all_off[keep]
    # re-side by geometry rather than by the (fallible) colour label
    new_left = pts[off > 0.0]
    new_right = pts[off <= 0.0]
    if len(new_left) == 0 or len(new_right) == 0:
        return left, right, 0                       # refuse to gut a boundary

    moved = (len(new_left) - len(left)) if not flip else (len(new_left) - len(left))
    n_changed = int(phantom.sum() + abs(moved))
    return new_left, new_right, n_changed


def _loop_median_filter(values, window=5):
    """Rolling median of a per-point profile around a CLOSED loop.

    Width is measured per centreline point as the distance to the nearest cone
    on each side, so a single mis-mapped or mis-classified cone collapses that
    one point's measurement to a fraction of the true width (observed: a 0.13 m
    half-width on a track that is never narrower than ~1.4 m). A genuine
    narrowing spans many consecutive points, a bad cone spans one -- so a
    rolling median keeps real narrowings and rejects the dropouts.
    """
    v = np.asarray(values, float)
    n = len(v)
    if n < window or window < 3:
        return v
    k = window // 2
    idx = (np.arange(n)[:, None] + np.arange(-k, k + 1)[None, :]) % n
    return np.median(v[idx], axis=1)


def boundary_halfwidths(centerline, left_cones, right_cones, fallback_width=3.0,
                        robust_window=5):
    line = as_points(centerline, "centerline", min_points=3)
    left = as_points(left_cones, "left_cones")
    right = as_points(right_cones, "right_cones")
    normals = normals_of_loop(line)
    tangents = np.column_stack([normals[:, 1], -normals[:, 0]])
    nearest = nearest_cone_halfwidth(line, left, right)

    votes = []
    if len(left) and len(right):
        for i, point in enumerate(line):
            normal = normals[i]
            ldist = np.linalg.norm(left - point, axis=1)
            rdist = np.linalg.norm(right - point, axis=1)
            lnear = left[np.argsort(ldist)[:min(6, len(left))]]
            rnear = right[np.argsort(rdist)[:min(6, len(right))]]
            lproj = (lnear - point) @ normal
            rproj = (rnear - point) @ normal
            votes.append(np.median(lproj) - np.median(rproj))
        if votes and np.median(votes) < 0.0:
            normals = -normals

    widths = []
    left_clearance = []
    right_clearance = []
    for i, point in enumerate(line):
        normal = normals[i]
        fallback = max(float(nearest[i]), fallback_width)
        tangent_window = max(2.0 * fallback, 4.0)
        ldist = _side_distance(point, normal, tangents[i], left, fallback, tangent_window)
        rdist = _side_distance(point, -normal, tangents[i], right, fallback, tangent_window)
        left_clearance.append(ldist)
        right_clearance.append(rdist)
        widths.append(min(ldist, rdist))
    # Reject single-point dropouts caused by a stray/mis-sided cone before the
    # profile is used to constrain the raceline.
    widths = _loop_median_filter(widths, robust_window)
    left_clearance = _loop_median_filter(left_clearance, robust_window)
    right_clearance = _loop_median_filter(right_clearance, robust_window)
    return np.asarray(widths), np.asarray(left_clearance), np.asarray(right_clearance)


def nearest_cone_halfwidth(centerline, left_cones, right_cones):
    centerline = as_points(centerline, "centerline", min_points=1)
    left = as_points(left_cones, "left_cones")
    right = as_points(right_cones, "right_cones")
    all_cones = np.vstack([left, right])
    if len(all_cones) == 0:
        raise ValueError("At least one cone is required to estimate track width.")
    return np.array([np.min(np.linalg.norm(all_cones - p, axis=1))
                     for p in centerline])


def speed_profile_from_curvature(points, mu=1.2, g=9.81, max_speed=18.0,
                                 min_speed=3.0, max_accel=4.0, max_decel=6.0):
    pts = as_points(points, "points", min_points=2)
    curv = curvature_along(pts, closed=True)
    a_lat_max = mu * g
    # cornering grip ceiling per point; cap at max_speed but do NOT floor to
    # min_speed here - the floor must never push a tight corner above grip.
    ceiling = np.sqrt(a_lat_max / np.maximum(curv, 1e-4))
    speed = np.minimum(ceiling, max_speed)

    closed = np.vstack([pts, pts[0]])
    ds = np.linalg.norm(np.diff(closed, axis=0), axis=1)
    n = len(speed)

    def long_accel(limit, v, k):
        # friction ellipse: grip spent cornering is not available longitudinally
        a_lat = (v * v) * k
        scale = max(0.0, 1.0 - (a_lat / a_lat_max) ** 2)
        return limit * np.sqrt(scale)

    for _ in range(3):
        for step_idx in range(n):                 # forward pass (acceleration)
            i = (step_idx + 1) % n
            prev = step_idx % n
            a = long_accel(max_accel, speed[prev], curv[prev])
            speed[i] = min(speed[i], np.sqrt(speed[prev] ** 2 + 2.0 * a * ds[prev]))
        for step_idx in range(n - 1, -1, -1):     # backward pass (braking)
            i = step_idx
            nxt = (i + 1) % n
            a = long_accel(max_decel, speed[nxt], curv[nxt])
            speed[i] = min(speed[i], np.sqrt(speed[nxt] ** 2 + 2.0 * a * ds[i]))
    # floor to min_speed only where grip allows it (never above the ceiling)
    floor = np.minimum(min_speed, ceiling)
    return np.clip(speed, floor, max_speed)


def path_metrics(points, closed=True):
    pts = np.asarray(points, float)
    if len(pts) < 2:
        return {
            "length": 0.0,
            "max_curvature": 0.0,
            "mean_curvature": 0.0,
            "closure_error": 0.0,
        }
    loop = np.vstack([pts, pts[0]]) if closed else pts
    step = np.linalg.norm(np.diff(loop, axis=0), axis=1)
    curv = curvature_along(pts, closed=closed) if len(pts) >= 3 else np.zeros(len(pts))
    return {
        "length": float(np.sum(step)),
        "max_curvature": float(np.max(curv)) if len(curv) else 0.0,
        "mean_curvature": float(np.mean(curv)) if len(curv) else 0.0,
        "closure_error": float(np.linalg.norm(pts[-1] - pts[0])) if closed else 0.0,
    }


def confidence_from_metrics(metrics, min_width=None, curvature_limit=0.65):
    score = 1.0
    if metrics.get("length", 0.0) <= 1e-6:
        score *= 0.0
    if metrics.get("max_curvature", 0.0) > curvature_limit:
        score *= 0.65
    if min_width is not None:
        if min_width < 1.0:
            score *= 0.35
        elif min_width < 1.8:
            score *= 0.7
    return float(np.clip(score, 0.0, 1.0))
