"""Offline, deterministic validation of slam_node loop closure.

Runs the REAL SlamNode mapping code (via _cones_cb) around a known circular
track for several laps, injecting a monotonic translational odom drift, and
compares the final map size with loop closure OFF vs ON. No Gazebo, no random
worlds, no planner feedback -- just the mapping logic, so the result is
repeatable and isolates the algorithm.

Expectation:
    OFF: map grows ~ n_cones * laps  (drift re-lays the track every lap)
    ON : map stays ~ n_cones         (re-observations merge)

Run with:
    ros2 run my_detection_package validate_loop_closure
"""
import math

import numpy as np
import rclpy
from builtin_interfaces.msg import Time

from my_custom_msgs.msg import Cone, ConeArray
from my_detection_package.slam_node import SlamNode

R = 20.0                 # centreline radius (m)
R_BLUE, R_YEL = 18.0, 22.0
N = 48                   # cones per boundary
LAPS = 3
STEPS_PER_LAP = 360
SENSOR_RANGE = 15.0
FOV = 0.6                # rad half-angle
DRIFT_PER_M = 0.016      # ~2 m translational drift per ~125 m lap
PROJ_NOISE = 0.15        # base_link projection noise stdev (m), scaled by range
FLICKER = 0.3            # prob a detection's class flips (models YOLO instability)
SEED = 0


def _track():
    ang = np.linspace(0, 2 * math.pi, N, endpoint=False)
    blue = [(R_BLUE * math.cos(a), R_BLUE * math.sin(a), Cone.BLUE) for a in ang]
    yel = [(R_YEL * math.cos(a), R_YEL * math.sin(a), Cone.YELLOW) for a in ang]
    return blue + yel


def _run(enable_loop_closure):
    rng = np.random.default_rng(SEED)
    node = SlamNode()
    node.loop_closure = enable_loop_closure
    node.assoc = 2.0
    node.map_max_range = 10.0
    node.min_hits = 3
    node.world_frame = 'odom'

    cones = _track()
    ds = 2 * math.pi * R / STEPS_PER_LAP
    s = 0.0
    for i in range(LAPS * STEPS_PER_LAP):
        theta = 2 * math.pi * (i / STEPS_PER_LAP)
        cx, cy = R * math.cos(theta), R * math.sin(theta)
        cth = theta + math.pi / 2          # tangent (CCW)
        s += ds
        odom = (cx + DRIFT_PER_M * s, cy, cth)   # monotonic translational drift

        msg = ConeArray()
        msg.header.stamp = Time()
        msg.header.frame_id = 'base_link'
        for wx, wy, cl in cones:
            dx, dy = wx - cx, wy - cy
            bx = math.cos(cth) * dx + math.sin(cth) * dy
            by = -math.sin(cth) * dx + math.cos(cth) * dy
            rng_m = math.hypot(bx, by)
            if bx <= 0 or rng_m > SENSOR_RANGE or abs(math.atan2(by, bx)) > FOV:
                continue
            noise = PROJ_NOISE * (1 + rng_m / 5.0)
            c = Cone()
            c.x = bx + float(rng.normal(0, noise))
            c.y = by + float(rng.normal(0, noise))
            # model YOLO class instability: sometimes flip blue<->yellow
            c.classification = (Cone.YELLOW if cl == Cone.BLUE else Cone.BLUE) \
                if rng.random() < FLICKER else cl
            msg.cones.append(c)
        node.pose = odom
        node._cones_cb(msg)

    published = sum(1 for h in node.hits if h >= node.min_hits)
    node.destroy_node()
    return published


def main(args=None):
    rclpy.init(args=args)
    truth = 2 * N
    off = _run(False)
    on = _run(True)
    print('true cones on track : %d' % truth)
    print('map size, LC OFF    : %d   (%.1fx)' % (off, off / truth))
    print('map size, LC ON     : %d   (%.1fx)' % (on, on / truth))
    # realistic bar (default run has flicker + drift): loop closure should
    # meaningfully cut duplication and stay well-bounded.
    ok = on < 0.7 * off and on <= 1.5 * truth
    print('RESULT: %s' % ('PASS' if ok else 'FAIL'))
    rclpy.shutdown()


if __name__ == '__main__':
    main()
