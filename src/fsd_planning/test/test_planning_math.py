"""Known-answer tests for the planning core math (curvature, speed profile,
raceline bounds, fallback). Needs numpy/scipy (present in the ROS env)."""

import numpy as np
import pytest

from fsd_planning.core.geometry import (
    curvature_along, speed_profile_from_curvature, resample_loop,
)
from fsd_planning.core.raceline import minimum_curvature_raceline


def _circle(radius, n=200):
    t = np.linspace(0.0, 2.0 * np.pi, n, endpoint=False)
    return np.column_stack([radius * np.cos(t), radius * np.sin(t)])


def test_curvature_of_circle_is_one_over_r():
    R = 10.0
    curv = curvature_along(_circle(R), closed=True)
    assert np.allclose(curv, 1.0 / R, rtol=0.02)


def test_speed_profile_matches_lateral_grip_on_circle():
    R, mu, g = 12.0, 1.0, 9.81
    speed = speed_profile_from_curvature(
        _circle(R), mu=mu, g=g, max_speed=30.0, min_speed=1.0)
    expected = np.sqrt(mu * g * R)
    assert np.allclose(speed, expected, rtol=0.05)


def test_resample_loop_keeps_point_count():
    out = resample_loop(_circle(5.0, n=37), 120)
    assert out.shape == (120, 2)
    assert np.all(np.isfinite(out))


def test_raceline_stays_inside_corridor():
    R = 15.0
    center = _circle(R, n=160)
    inner = _circle(R - 1.5, n=80)
    outer = _circle(R + 1.5, n=80)
    line, shift, info = minimum_curvature_raceline(
        center, inner, outer, car_width=1.0, safety=0.1, return_info=True)
    assert np.all(np.isfinite(line))
    assert len(line) == len(center)
    # must remain within ~one corridor half-width of the centreline radius
    radial = np.abs(np.linalg.norm(line, axis=1) - R)
    assert radial.max() <= 1.6
    assert "fallback_to_centerline" in info


def test_raceline_converges_at_planner_resolution():
    """Regression: the optimiser used to run out of function evaluations at the
    planner's default 240 points, so every lap silently drove the centreline."""
    t = np.linspace(0.0, 2.0 * np.pi, 720, endpoint=False)
    radius = 40.0 + 6.0 * np.cos(3.0 * t) + 2.5 * np.sin(5.0 * t)
    outline = np.column_stack([radius * np.cos(t), radius * np.sin(t)])
    center = resample_loop(outline, 240)
    dense = resample_loop(outline, 480)
    tangent = np.roll(dense, -1, axis=0) - np.roll(dense, 1, axis=0)
    tangent /= np.linalg.norm(tangent, axis=1, keepdims=True)
    normal = np.column_stack([-tangent[:, 1], tangent[:, 0]])
    line, shift, info = minimum_curvature_raceline(
        center, dense + 1.5 * normal, dense - 1.5 * normal, return_info=True)

    def bending(points):
        bend = np.roll(points, -1, axis=0) - 2.0 * points + np.roll(points, 1, axis=0)
        return np.sum(bend ** 2)

    assert info["optimizer_success"], info["optimizer_message"]
    assert not info["fallback_to_centerline"]
    assert np.max(np.abs(shift)) > 0.3          # it actually uses the track width
    assert bending(line) < bending(center)


def test_zero_width_track_falls_back_to_centerline():
    R = 8.0
    center = _circle(R, n=120)
    # cones almost on the centreline -> no allowed lateral shift
    inner = _circle(R - 0.05, n=60)
    outer = _circle(R + 0.05, n=60)
    line, shift, info = minimum_curvature_raceline(
        center, inner, outer, car_width=1.0, safety=0.2, return_info=True)
    radial = np.abs(np.linalg.norm(line, axis=1) - R)
    assert radial.max() <= 0.3


def test_too_few_cones_raises():
    center = _circle(6.0, n=40)
    with pytest.raises(ValueError):
        minimum_curvature_raceline(center, np.zeros((2, 2)), np.zeros((2, 2)))
