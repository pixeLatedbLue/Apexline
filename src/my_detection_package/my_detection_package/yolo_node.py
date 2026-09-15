import math
import os
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge

from rclpy.time import Time as RclTime
from tf2_ros import Buffer, TransformListener, TransformException

from my_custom_msgs.msg import Cone, ConeArray
from ament_index_python.packages import get_package_share_directory


class YoloNode(Node):
    def __init__(self):
        super().__init__('yolo_node')
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/camera_info')
        self.declare_parameter('cones_topic', '/cones')
        # absolute default: a relative path resolves against the launching
        # shell's CWD, which is how this node ended up dying on FileNotFoundError
        self.declare_parameter(
            'model_path',
            os.path.join(get_package_share_directory('my_detection_package'), 'best.pt'))
        self.declare_parameter('frame_id', 'base_link')
        self.declare_parameter('blue_class', 0)
        self.declare_parameter('yellow_class', 1)
        self.declare_parameter('conf', 0.4)
        self.declare_parameter('camera_height', 0.6)
        self.declare_parameter('camera_x_offset', 1.2)
        self.declare_parameter('camera_pitch', 0.0)
        # WHERE THE CAMERA IS. Preferred source is TF, which the URDF already
        # publishes -- so moving the sensor in the model moves perception with it,
        # and full orientation (roll and yaw, not just pitch) comes for free. The
        # camera_height/x_offset/pitch parameters below are a FALLBACK for bring-up
        # on hardware before a URDF exists; they are a second source of truth for
        # the same number, which is exactly how the map ended up 4.5% out of scale
        # (a launch file said 1.1 m while the model said 1.1286 m).
        self.declare_parameter('use_tf_extrinsics', True)
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('optical_frame', 'camera_link_optical')
        # base radius of a small FS cone; see _ground_project
        self.declare_parameter('cone_radius', 0.114)
        self.declare_parameter('max_range', 18.0)
        # Near-field phantom rejection. At a low conf threshold YOLO fires on the
        # car's own chassis/nose, projecting phantom cones a couple of metres
        # dead ahead that wreck the local centreline. A blanket min_range=2 m
        # killed those but ALSO discarded ~half the real BLUE detections (the
        # inner boundary the racing line hugs sits <2 m away), starving the
        # planner's blue side. So instead reject only the NOSE BOX -- close AND
        # nearly straight ahead -- keeping near cones that are off to the side
        # (notable |y|), which real boundary cones are and nose phantoms are not.
        self.declare_parameter('nose_reject_x', 2.2)   # forward extent of the nose box (m)
        self.declare_parameter('nose_reject_y', 0.7)   # half-width of the nose box (m)
        self.declare_parameter('min_range', 0.0)       # kept for compatibility; 0 = off

        self.frame_id = self.get_parameter('frame_id').value
        self.blue_class = int(self.get_parameter('blue_class').value)
        self.yellow_class = int(self.get_parameter('yellow_class').value)
        self.conf = float(self.get_parameter('conf').value)
        self.height = float(self.get_parameter('camera_height').value)
        self.x_offset = float(self.get_parameter('camera_x_offset').value)
        self.pitch = float(self.get_parameter('camera_pitch').value)
        self.use_tf = bool(self.get_parameter('use_tf_extrinsics').value)
        self.base_frame = self.get_parameter('base_frame').value
        self.optical_frame = self.get_parameter('optical_frame').value
        self.cam_R = None            # optical -> base rotation (3x3)
        self.cam_t = None            # camera origin in base_frame
        self._tf_warned = False
        if self.use_tf:
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
        self.cone_radius = float(self.get_parameter('cone_radius').value)
        self.max_range = float(self.get_parameter('max_range').value)
        self.min_range = float(self.get_parameter('min_range').value)
        self.nose_x = float(self.get_parameter('nose_reject_x').value)
        self.nose_y = float(self.get_parameter('nose_reject_y').value)

        self.bridge = CvBridge()
        self.K = None

        from ultralytics import YOLO
        self.model = YOLO(self.get_parameter('model_path').value)

        self.create_subscription(CameraInfo,
                                 self.get_parameter('camera_info_topic').value,
                                 self._info_cb, 10)
        self.create_subscription(Image, self.get_parameter('image_topic').value,
                                 self._image_cb, 10)
        self.pub = self.create_publisher(ConeArray,
                                         self.get_parameter('cones_topic').value, 10)
        self.get_logger().info('yolo_node ready')

    def _info_cb(self, msg):
        self.K = np.array(msg.k, dtype=float).reshape(3, 3)

    def _resolve_extrinsics(self):
        """Cache base_frame <- optical_frame from TF. Fixed joint, so look it up once.

        Returns True when the transform is available. On failure the node keeps
        using the parameter fallback and says so, loudly and once.
        """
        if self.cam_R is not None:
            return True
        if not self.use_tf:
            return False
        try:
            tf = self.tf_buffer.lookup_transform(
                self.base_frame, self.optical_frame, RclTime())
        except TransformException as exc:
            if not self._tf_warned:
                self._tf_warned = True
                self.get_logger().warn(
                    "No %s <- %s transform (%s); falling back to the camera_height/"
                    "camera_x_offset/camera_pitch parameters. These are a SECOND source "
                    "of truth for the sensor mount and will drift from the model -- fix "
                    "TF instead of tuning them."
                    % (self.base_frame, self.optical_frame, exc))
            return False

        q = tf.transform.rotation
        x, y, z, w = q.x, q.y, q.z, q.w
        self.cam_R = np.array([
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w),     2 * (x * z + y * w)],
            [2 * (x * y + z * w),     1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w),     2 * (y * z + x * w),     1 - 2 * (x * x + y * y)],
        ], float)
        t = tf.transform.translation
        self.cam_t = np.array([t.x, t.y, t.z], float)
        self.get_logger().info(
            "camera extrinsics from TF: origin (%.4f, %.4f, %.4f) in %s"
            % (t.x, t.y, t.z, self.base_frame))

        # Cross-check the fallback parameters against the model and complain on a
        # mismatch -- this is the check that would have caught 1.1 vs 1.1286.
        if abs(t.z - self.height) > 0.02 or abs(t.x - self.x_offset) > 0.02:
            self.get_logger().warn(
                "camera_height/camera_x_offset (%.4f, %.4f) DISAGREE with TF "
                "(%.4f, %.4f). TF wins; update or delete the parameters. Ground-plane "
                "range scales directly with height, so this is a %.1f%% range error."
                % (self.height, self.x_offset, t.z, t.x,
                   100.0 * abs(t.z - self.height) / max(t.z, 1e-6)))
        return True

    def _ground_project(self, u, v):
        # back-project the pixel to a ray, rotate optical->base, intersect ground
        fx, fy = self.K[0, 0], self.K[1, 1]
        cx, cy = self.K[0, 2], self.K[1, 2]
        if self._resolve_extrinsics():
            # Mount-agnostic: back-project to a ray in the OPTICAL frame (OpenCV
            # convention, x right / y down / z forward), rotate the ray and the
            # camera origin into the vehicle frame with TF, intersect the ground.
            # No assumption about where or how the camera is mounted.
            d = self.cam_R @ np.array([(u - cx) / fx, (v - cy) / fy, 1.0])
            o = self.cam_t
            if d[2] >= -1e-6:               # ray points at or above the horizon
                return None
            k = -o[2] / d[2]
            if k <= 0.0:
                return None
            x, y = o[0] + k * d[0], o[1] + k * d[1]
            ox, oy = o[0], o[1]
        else:
            r = np.array([1.0, -(u - cx) / fx, -(v - cy) / fy])
            c, s = np.cos(self.pitch), np.sin(self.pitch)
            r = np.array([c * r[0] + s * r[2], r[1], -s * r[0] + c * r[2]])
            if r[2] >= -1e-3:
                return None
            t = -self.height / r[2]
            x, y = self.x_offset + t * r[0], t * r[1]
            ox, oy = self.x_offset, 0.0

        # The bottom of the bounding box is the lowest VISIBLE point of the cone --
        # the base rim on the near side, not the cone's axis. Un-corrected that
        # reports every cone one base-radius too close (MEASURED: -0.125 m at 0-5 m,
        # against a 0.114 m base radius). Push the point out along the view ray to
        # the cone's centre.
        if self.cone_radius > 0.0:
            dx, dy = x - ox, y - oy
            n = math.hypot(dx, dy)
            if n > 1e-6:
                x += self.cone_radius * dx / n
                y += self.cone_radius * dy / n
        return x, y

    def _classify(self, cls):
        if cls == self.blue_class:
            return Cone.BLUE
        if cls == self.yellow_class:
            return Cone.YELLOW
        return Cone.UNKNOWN

    def _image_cb(self, msg):
        if self.K is None:
            return
        img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        result = self.model(img, conf=self.conf, verbose=False)[0]

        out = ConeArray()
        out.header = msg.header
        out.header.frame_id = self.frame_id
        for box in result.boxes:
            cls = int(box.cls[0])
            x1, y1, x2, y2 = box.xyxy[0].tolist()
            pos = self._ground_project((x1 + x2) / 2.0, y2)
            if pos is None:
                continue
            x, y = pos
            r = np.hypot(x, y)
            if x <= 0.0 or r > self.max_range or r < self.min_range:
                continue
            # drop nose-box phantoms (close AND nearly straight ahead); keep near
            # side cones (the inner boundary the racing line hugs)
            if x < self.nose_x and abs(y) < self.nose_y:
                continue
            cone = Cone()
            cone.x, cone.y, cone.z = float(x), float(y), 0.0
            cone.classification = self._classify(cls)
            out.cones.append(cone)
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = YoloNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
