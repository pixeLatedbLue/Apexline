"""Auto-label camera frames using the simulator's known cone positions.

Because the sim knows exactly where every cone is, we can project them into the
camera image and write perfect YOLO bounding-box labels with zero hand-marking.
Drive the car around (manually or with the planner) and this records an
image + label pair every few frames into a ready-to-train YOLO dataset.

It reuses the same ground-truth cones the track_monitor loads, transforms them
into the camera, and projects with the live camera_info intrinsics.

Output layout (YOLO):
    <dataset_dir>/images/frame_000001.jpg
    <dataset_dir>/labels/frame_000001.txt      # "<class> cx cy w h" normalised
    <dataset_dir>/dataset.yaml                  # class names + paths
"""

import math
import os

import numpy as np
import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image, CameraInfo
from nav_msgs.msg import Odometry
from cv_bridge import CvBridge
import cv2

from fs_track_generator.artifacts import latest_generated_world, read_structured_file


# rule cone dimensions (m): height, radius
CONE_DIMS = {"small": (0.325, 0.114), "large": (0.505, 0.1425)}
CLASS_NAMES = {0: "blue", 1: "yellow", 2: "orange"}


class AutoLabeler(Node):
    def __init__(self):
        super().__init__("auto_labeler")
        self.declare_parameter("dataset_dir", os.path.expanduser("~/fs_yolo_dataset"))
        self.declare_parameter("generated_dir", "")
        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/camera_info")
        self.declare_parameter("odom_topic", "/odometry/wheels")
        self.declare_parameter("capture_every", 5)
        self.declare_parameter("max_range", 18.0)
        self.declare_parameter("min_range", 0.6)
        self.declare_parameter("camera_x_offset", -0.37)
        self.declare_parameter("camera_height", 1.10)
        self.declare_parameter("camera_pitch", 0.0)
        self.declare_parameter("blue_class", 0)
        self.declare_parameter("yellow_class", 1)
        self.declare_parameter("orange_class", 2)
        self.declare_parameter("start_yaw", float("nan"))
        self.declare_parameter("start_x", float("nan"))
        self.declare_parameter("start_y", float("nan"))

        # expand ~ here: the launch file passes its default '~/fs_yolo_dataset'
        # through raw, which would otherwise create a literal './~' directory
        self.dataset_dir = os.path.expanduser(self.get_parameter("dataset_dir").value)
        self.img_dir = os.path.join(self.dataset_dir, "images")
        self.lbl_dir = os.path.join(self.dataset_dir, "labels")
        os.makedirs(self.img_dir, exist_ok=True)
        os.makedirs(self.lbl_dir, exist_ok=True)
        self.capture_every = int(self.get_parameter("capture_every").value)
        self.max_range = float(self.get_parameter("max_range").value)
        self.min_range = float(self.get_parameter("min_range").value)
        self.cam_x = float(self.get_parameter("camera_x_offset").value)
        self.cam_z = float(self.get_parameter("camera_height").value)
        self.cam_pitch = float(self.get_parameter("camera_pitch").value)
        self.cls = {
            "blue": int(self.get_parameter("blue_class").value),
            "yellow": int(self.get_parameter("yellow_class").value),
            "orange": int(self.get_parameter("orange_class").value),
        }

        self.cones_odom = self._load_cones()
        self._write_dataset_yaml()

        self.bridge = CvBridge()
        self.K = None
        self.pose = None
        self.frame_count = 0
        self.saved = 0

        self.create_subscription(
            CameraInfo, self.get_parameter("camera_info_topic").value, self._on_info, 10)
        self.create_subscription(
            Odometry, self.get_parameter("odom_topic").value, self._on_odom, 20)
        self.create_subscription(
            Image, self.get_parameter("image_topic").value, self._on_image, 10)
        self.get_logger().info("auto_labeler writing to %s" % self.dataset_dir)

    def _load_cones(self):
        gd = self.get_parameter("generated_dir").value or None
        files = latest_generated_world(gd)
        cones = read_structured_file(files["cones"]).get("cones", [])
        sx = float(self.get_parameter("start_x").value)
        sy = float(self.get_parameter("start_y").value)
        syaw = float(self.get_parameter("start_yaw").value)
        if any(math.isnan(v) for v in (sx, sy, syaw)):
            sx = sy = syaw = 0.0
            if files.get("meta") and files["meta"].exists():
                sp = read_structured_file(files["meta"]).get("start_pose")
                if sp:
                    sx, sy, syaw = float(sp["x"]), float(sp["y"]), float(sp["yaw"])
        c, s = math.cos(-syaw), math.sin(-syaw)
        out = []
        for cone in cones:
            color = str(cone.get("color", "")).lower()
            if color not in self.cls:
                continue
            dx, dy = float(cone["x"]) - sx, float(cone["y"]) - sy
            ox, oy = c * dx - s * dy, s * dx + c * dy
            size = "large" if cone.get("size") == "large" else "small"
            out.append((ox, oy, color, size))
        self.get_logger().info("loaded %d ground-truth cones" % len(out))
        return out

    def _write_dataset_yaml(self):
        names = {self.cls[k]: k for k in self.cls}
        lines = ["path: %s" % self.dataset_dir, "train: images", "val: images",
                 "names:"]
        for idx in sorted(names):
            lines.append("  %d: %s" % (idx, names[idx]))
        with open(os.path.join(self.dataset_dir, "dataset.yaml"), "w") as fh:
            fh.write("\n".join(lines) + "\n")

    def _on_info(self, msg):
        if self.K is None:
            self.K = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])  # fx, fy, cx, cy

    def _on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (p.x, p.y, yaw)

    def _project(self, bx, by, height):
        """Project a point at car-frame (bx, by, height) to pixel (u, v) or None."""
        dx, dy, dz = bx - self.cam_x, by, height - self.cam_z
        cp, sp = math.cos(self.cam_pitch), math.sin(self.cam_pitch)
        z = dx * cp + dz * sp            # optical forward
        if z < self.min_range:
            return None
        ox = -dy                         # optical right
        oy = dx * sp - dz * cp           # optical down
        fx, fy, cx, cy = self.K
        return (fx * ox / z + cx, fy * oy / z + cy, z)

    def _on_image(self, msg):
        self.frame_count += 1
        if self.K is None or self.pose is None:
            return
        if self.frame_count % self.capture_every != 0:
            return

        px, py, pyaw = self.pose
        c, s = math.cos(-pyaw), math.sin(-pyaw)
        labels = []
        for ox, oy, color, size in self.cones_odom:
            ex, ey = ox - px, oy - py
            bx = c * ex - s * ey
            by = s * ex + c * ey
            if bx <= 0 or math.hypot(bx, by) > self.max_range:
                continue
            h, r = CONE_DIMS[size]
            bottom = self._project(bx, by, 0.0)
            top = self._project(bx, by, h)
            if bottom is None or top is None:
                continue
            u_bottom, v_bottom, z = bottom
            u_top, v_top, _ = top
            half_w = self.K[0] * r / z
            u_min, u_max = u_bottom - half_w, u_bottom + half_w
            v_min, v_max = min(v_top, v_bottom), max(v_top, v_bottom)
            labels.append((self.cls[color], u_min, v_min, u_max, v_max))

        img = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        h_img, w_img = img.shape[:2]
        rows = []
        for cls_id, u_min, v_min, u_max, v_max in labels:
            u_min = max(0.0, min(w_img, u_min))
            u_max = max(0.0, min(w_img, u_max))
            v_min = max(0.0, min(h_img, v_min))
            v_max = max(0.0, min(h_img, v_max))
            if u_max - u_min < 2 or v_max - v_min < 2:
                continue
            cxn = (u_min + u_max) / 2.0 / w_img
            cyn = (v_min + v_max) / 2.0 / h_img
            wn = (u_max - u_min) / w_img
            hn = (v_max - v_min) / h_img
            rows.append("%d %.6f %.6f %.6f %.6f" % (cls_id, cxn, cyn, wn, hn))

        if not rows:
            return
        name = "frame_%06d" % self.saved
        cv2.imwrite(os.path.join(self.img_dir, name + ".jpg"), img)
        with open(os.path.join(self.lbl_dir, name + ".txt"), "w") as fh:
            fh.write("\n".join(rows) + "\n")
        self.saved += 1
        if self.saved % 25 == 0:
            self.get_logger().info("saved %d labeled frames" % self.saved)


def main(args=None):
    rclpy.init(args=args)
    node = AutoLabeler()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
