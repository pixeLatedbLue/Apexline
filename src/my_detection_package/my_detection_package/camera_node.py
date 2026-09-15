import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge
import pyrealsense2 as rs


class CameraNode(Node):
    def __init__(self):
        super().__init__('camera_node')
        self.declare_parameter('frame_id', 'camera_optical_frame')
        self.frame_id = self.get_parameter('frame_id').value

        # sensor-data QoS (best-effort, depth 1): consumers always get the newest
        # frame, stale frames are dropped rather than buffered.
        self.pub_color = self.create_publisher(Image, '/camera/color_image', qos_profile_sensor_data)
        self.pub_depth = self.create_publisher(Image, '/camera/depth_image', qos_profile_sensor_data)
        self.pub_info = self.create_publisher(CameraInfo, '/camera/color_info', qos_profile_sensor_data)
        self.bridge = CvBridge()

        self.pipeline = rs.pipeline()
        config = rs.config()
        config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
        config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
        try:
            profile = self.pipeline.start(config)
        except Exception as exc:
            self.get_logger().fatal("RealSense pipeline failed to start: %s" % exc)
            raise
        intr = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        self.info = CameraInfo()
        self.info.width = intr.width
        self.info.height = intr.height
        self.info.k = [intr.fx, 0.0, intr.ppx, 0.0, intr.fy, intr.ppy, 0.0, 0.0, 1.0]
        # aligned color stream is rectified -> zero distortion
        self.info.distortion_model = 'plumb_bob'
        self.info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        self.align = rs.align(rs.stream.color)

        self.timer = self.create_timer(0.1, self.publish_frames)

    def publish_frames(self):
        # wait_for_frames blocks and RAISES on a USB/sensor stall (~5 s timeout);
        # an exception out of a timer callback would kill the node and silently
        # halt perception, so swallow transient stalls and try again next tick.
        try:
            composite = self.pipeline.wait_for_frames()
        except RuntimeError as exc:
            self.get_logger().warn("RealSense wait_for_frames stalled: %s" % exc,
                                   throttle_duration_sec=2.0)
            return
        frames = self.align.process(composite)
        depth_frame = frames.get_depth_frame()
        color_frame = frames.get_color_frame()
        if not depth_frame or not color_frame:
            return
        stamp = self.get_clock().now().to_msg()

        color = self.bridge.cv2_to_imgmsg(np.asanyarray(color_frame.get_data()), 'bgr8')
        depth = self.bridge.cv2_to_imgmsg(np.asanyarray(depth_frame.get_data()), 'passthrough')
        for m in (color, depth):
            m.header.stamp = stamp
            m.header.frame_id = self.frame_id
        self.info.header = color.header

        self.pub_color.publish(color)
        self.pub_depth.publish(depth)
        self.pub_info.publish(self.info)


def main(args=None):
    rclpy.init(args=args)
    node = CameraNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
