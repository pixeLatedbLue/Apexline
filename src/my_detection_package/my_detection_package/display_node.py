import numpy as np
import cv2
import rclpy
from rclpy.node import Node

from my_custom_msgs.msg import Cone, ConeArray


class DisplayNode(Node):
    def __init__(self):
        super().__init__('display_node')
        self.declare_parameter('cones_topic', '/cones')
        self.declare_parameter('range', 20.0)
        self.range = float(self.get_parameter('range').value)
        self.create_subscription(ConeArray, self.get_parameter('cones_topic').value,
                                 self._cb, 10)

    def _cb(self, msg):
        size = 600
        img = np.full((size, size, 3), 24, np.uint8)
        scale = (size / 2) / self.range
        cx, cy = size // 2, size - 40

        def to_px(x, y):
            return int(cx - y * scale), int(cy - x * scale)

        for r in range(5, int(self.range) + 1, 5):
            cv2.circle(img, (cx, cy), int(r * scale), (40, 44, 52), 1)
        cv2.drawMarker(img, (cx, cy), (230, 230, 230), cv2.MARKER_TRIANGLE_UP, 16, 2)

        for cone in msg.cones:
            if cone.classification == Cone.BLUE:
                col = (246, 130, 60)
            elif cone.classification == Cone.YELLOW:
                col = (60, 196, 244)
            else:
                col = (160, 160, 160)
            cv2.circle(img, to_px(cone.x, cone.y), 5, col, -1)

        cv2.putText(img, f"{len(msg.cones)} cones", (10, 24),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 200), 1)
        cv2.imshow('perception (car frame)', img)
        cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)
    node = DisplayNode()
    rclpy.spin(node)
    node.destroy_node()
    cv2.destroyAllWindows()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
