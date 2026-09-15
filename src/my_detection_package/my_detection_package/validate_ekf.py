"""Offline validation for the slam_ekf estimation layer.

Drives the real SlamEkf around a synthetic circular track for several laps while
injecting a growing odometry drift, and checks that (a) the pose-corrected map
stays self-consistent (cone count near the true count instead of tripling), and
(b) the corrected trajectory tracks the truth at least as well as raw odom after
a rigid alignment. Deterministic; no Gazebo needed.

    ros2 run my_detection_package validate_ekf
"""
import math

import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry

from my_custom_msgs.msg import Cone, ConeArray
from my_detection_package.slam_ekf import SlamEkf

R, RB, RY, N = 20.0, 18.0, 22.0, 48
LAPS, SPL = 3, 360
SENSOR, FOV, NOISE = 14.0, 0.6, 0.10
DRIFT_X, DRIFT_TH = 0.015, 0.0002   # per-step accumulating odom drift


def _odom(x, y, th):
    m = Odometry()
    m.header.stamp = Time()
    m.child_frame_id = 'base_link'
    m.pose.pose.position.x = x
    m.pose.pose.position.y = y
    m.pose.pose.orientation.z = math.sin(th / 2)
    m.pose.pose.orientation.w = math.cos(th / 2)
    return m


def _align_rmse(est, tru):
    est, tru = np.array(est), np.array(tru)
    me, mt = est.mean(0), tru.mean(0)
    h = (est - me).T @ (tru - mt)
    u, _, vt = np.linalg.svd(h)
    d = np.sign(np.linalg.det(vt.T @ u.T))
    r = vt.T @ np.diag([1, d]) @ u.T
    al = (r @ est.T).T + (mt - r @ me)
    return math.sqrt(((al - tru) ** 2).sum(1).mean())


def main(args=None):
    ang = np.linspace(0, 2 * math.pi, N, endpoint=False)
    lm = [(RB * math.cos(a), RB * math.sin(a), Cone.BLUE) for a in ang] + \
         [(RY * math.cos(a), RY * math.sin(a), Cone.YELLOW) for a in ang]
    rclpy.init(args=args)
    node = SlamEkf()
    rng = np.random.default_rng(0)
    drift = np.zeros(3)
    corr, odo, tru = [], [], []
    for i in range(LAPS * SPL):
        if i == SPL:
            node.frozen = True     # mapping lap done -> freeze (as the planner signals)
        th = 2 * math.pi * (i / SPL)
        tx, ty = R * math.cos(th), R * math.sin(th)
        tth = th + math.pi / 2
        drift += np.array([DRIFT_X, 0.0, DRIFT_TH])
        ox, oy, oth = tx + drift[0], ty + drift[1], tth + drift[2]
        node._odom_cb(_odom(ox, oy, oth))
        if i % 3 == 0:
            msg = ConeArray()
            msg.header.stamp = Time()
            msg.header.frame_id = 'base_link'
            ct, st = math.cos(tth), math.sin(tth)
            for wx, wy, cl in lm:
                dx, dy = wx - tx, wy - ty
                bx, by = ct * dx + st * dy, -st * dx + ct * dy
                if bx <= 0 or math.hypot(bx, by) > SENSOR or abs(math.atan2(by, bx)) > FOV:
                    continue
                c = Cone()
                c.x = bx + float(rng.normal(0, NOISE))
                c.y = by + float(rng.normal(0, NOISE))
                c.classification = cl
                msg.cones.append(c)
            node._cones_cb(msg)
        corr.append([node.pose[0], node.pose[1]])
        odo.append([ox, oy])
        tru.append([tx, ty])
    raw, ekf = _align_rmse(odo, tru), _align_rmse(corr, tru)
    mc = sum(1 for h in node.hits if h >= node.min_hits)
    print('aligned trajectory RMSE  raw odom: %.2f m   EKF: %.2f m' % (raw, ekf))
    print('map cones: %d (true %d)' % (mc, 2 * N))
    print('RESULT: %s' % ('PASS' if ekf <= raw and mc < 1.3 * 2 * N else 'FAIL'))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
