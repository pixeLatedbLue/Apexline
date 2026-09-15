import os

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge

from my_custom_msgs.msg import Cone, ConeArray


class ConeDetectionNode(Node):
    """YOLO + depth -> 3D cone positions in base_link.

    Back-projects each detection's box centre with the aligned depth image, then
    applies the camera -> base_link extrinsic (mount offset + pitch) so the cones
    are in the vehicle frame, not the camera frame. Set the extrinsic parameters
    (camera_x_offset / camera_y_offset / camera_z_offset / camera_pitch) to the
    measured mounting on the real car; they default to a no-op (camera at the
    base_link origin) so behaviour is unchanged until measured.
    """

    def __init__(self):
        super().__init__('cone_detection_node')
        self.declare_parameter('image_topic', '/camera/color_image')
        self.declare_parameter('depth_topic', '/camera/depth_image')
        self.declare_parameter('camera_info_topic', '/camera/color_info')
        self.declare_parameter('cones_topic', '/cones')
        self.declare_parameter('model_path', 'best.pt')
        self.declare_parameter('frame_id', 'base_link')
        self.declare_parameter('depth_scale', 0.001)
        self.declare_parameter('depth_window', 5)        # median over a (2w+1)^2 patch
        self.declare_parameter('blue_class', 0)
        self.declare_parameter('yellow_class', 1)
        self.declare_parameter('conf', 0.4)
        self.declare_parameter('max_range', 18.0)

        # Camera -> base_link extrinsic. TODO: measure on the assembled car.
        #   *_offset are the camera optical centre position in base_link metres
        #   (x forward, y left, z up). camera_pitch is the downward tilt in rad
        #   (positive = nose down). A matching static TF is published in
        #   deploy.launch.py; keep the two consistent.
        self.declare_parameter('camera_x_offset', 0.0)
        self.declare_parameter('camera_y_offset', 0.0)
        self.declare_parameter('camera_z_offset', 0.0)
        self.declare_parameter('camera_pitch', 0.0)

        self.frame_id = self.get_parameter('frame_id').value
        self.depth_scale = float(self.get_parameter('depth_scale').value)
        self.depth_window = int(self.get_parameter('depth_window').value)
        self.blue_class = int(self.get_parameter('blue_class').value)
        self.yellow_class = int(self.get_parameter('yellow_class').value)
        self.conf = float(self.get_parameter('conf').value)
        self.max_range = float(self.get_parameter('max_range').value)
        self.cam_x = float(self.get_parameter('camera_x_offset').value)
        self.cam_y = float(self.get_parameter('camera_y_offset').value)
        self.cam_z = float(self.get_parameter('camera_z_offset').value)
        self.cam_pitch = float(self.get_parameter('camera_pitch').value)

        self.bridge = CvBridge()
        self.K = None
        self.depth = None

        model_file = self._resolve_model(self.get_parameter('model_path').value)
        from ultralytics import YOLO
        self.model = YOLO(model_file)
        self.get_logger().info("Loaded detection model: %s" % model_file)

        # sensor-data QoS: keep only the freshest frame, drop stale ones instead
        # of buffering a backlog when YOLO can't keep up with the publish rate.
        self.create_subscription(CameraInfo,
                                 self.get_parameter('camera_info_topic').value,
                                 self._info_cb, qos_profile_sensor_data)
        self.create_subscription(Image, self.get_parameter('depth_topic').value,
                                 self._depth_cb, qos_profile_sensor_data)
        self.create_subscription(Image, self.get_parameter('image_topic').value,
                                 self._image_cb, qos_profile_sensor_data)
        self.pub = self.create_publisher(ConeArray,
                                         self.get_parameter('cones_topic').value, 10)

    def _resolve_model(self, model_path):
        """Find the weights file, failing loudly if it is missing.

        Tries the path as given, then the installed package share dir. The team
        drops the trained best.pt at one of these locations; without it the node
        must not silently start with an empty/garbage model.
        """
        if model_path and os.path.isfile(model_path):
            return model_path
        try:
            from ament_index_python.packages import get_package_share_directory
            share = get_package_share_directory('my_detection_package')
            candidate = os.path.join(share, os.path.basename(model_path or 'best.pt'))
            if os.path.isfile(candidate):
                return candidate
        except Exception:
            pass
        msg = ("Detection model not found: '%s'. Train the YOLO model and place "
               "best.pt at that path or in the my_detection_package share dir, "
               "or pass an absolute model_path." % model_path)
        self.get_logger().fatal(msg)
        raise FileNotFoundError(msg)

    def _info_cb(self, msg):
        self.K = np.array(msg.k, dtype=float).reshape(3, 3)

    def _depth_cb(self, msg):
        self.depth = self.bridge.imgmsg_to_cv2(msg, 'passthrough')

    def _classify(self, cls):
        if cls == self.blue_class:
            return Cone.BLUE
        if cls == self.yellow_class:
            return Cone.YELLOW
        return Cone.UNKNOWN

    def _sample_depth(self, u, v, w, h):
        """Median valid depth (metres) over a small patch, robust to dead pixels."""
        r = self.depth_window
        u0, u1 = max(0, u - r), min(w, u + r + 1)
        v0, v1 = max(0, v - r), min(h, v + r + 1)
        patch = np.asarray(self.depth[v0:v1, u0:u1], dtype=float) * self.depth_scale
        valid = patch[(patch > 0.1) & (patch <= self.max_range)]
        if valid.size == 0:
            return None
        return float(np.median(valid))

    def _to_base_link(self, forward, left, up):
        """Rotate by the camera pitch (about the left axis) and translate by the
        mount offset, mapping a point from the camera frame to base_link."""
        p = self.cam_pitch
        cp, sp = np.cos(p), np.sin(p)
        x = cp * forward + sp * up
        z = -sp * forward + cp * up
        y = left
        return x + self.cam_x, y + self.cam_y, z + self.cam_z

    def _image_cb(self, msg):
        if self.K is None or self.depth is None:
            return
        img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        result = self.model(img, conf=self.conf, verbose=False)[0]
        h, w = self.depth.shape[:2]
        fx, fy = self.K[0, 0], self.K[1, 1]
        cx, cy = self.K[0, 2], self.K[1, 2]

        out = ConeArray()
        out.header = msg.header
        out.header.frame_id = self.frame_id
        for box in result.boxes:
            cls = int(box.cls[0])
            x1, y1, x2, y2 = box.xyxy[0].tolist()
            u = int(np.clip((x1 + x2) / 2.0, 0, w - 1))
            v = int(np.clip((y1 + y2) / 2.0, 0, h - 1))
            d = self._sample_depth(u, v, w, h)
            if d is None:
                continue
            # camera optical frame (x right, y down, z forward) -> forward/left/up
            forward = d
            left = -(u - cx) / fx * d
            up = -(v - cy) / fy * d
            bx, by, bz = self._to_base_link(forward, left, up)
            cone = Cone()
            cone.x, cone.y, cone.z = float(bx), float(by), float(bz)
            cone.classification = self._classify(cls)
            out.cones.append(cone)
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ConeDetectionNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
