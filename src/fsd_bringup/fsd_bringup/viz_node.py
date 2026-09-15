"""Live RViz visualisation + telemetry HUD for the TOR27_dv stack.

Turns the stack's internal data into things RViz can draw, so you get real
visual feedback instead of reading topics by hand. Works in sim and on the car.

Publishes:
  /viz/cones  (visualization_msgs/MarkerArray) - the accumulated cone map and the
              current detections, coloured by class (blue/yellow/orange).
  /viz/hud    (visualization_msgs/Marker, TEXT_VIEW_FACING) - a telemetry panel
              floating above the car: AS state, measured + target speed, |cmd|.

Subscribes: /map/cones, /cones, /odometry/filtered (or sim /odometry/wheels),
            /as/state, /cmd_vel.
"""

import math

import rclpy
from rclpy.node import Node

from std_msgs.msg import String
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker, MarkerArray

from my_custom_msgs.msg import Cone, ConeArray

# class -> (r, g, b)
_COLORS = {
    Cone.BLUE:   (0.10, 0.35, 1.0),
    Cone.YELLOW: (1.0, 0.85, 0.10),
    Cone.UNKNOWN: (1.0, 0.5, 0.0),
}


class VizNode(Node):
    def __init__(self):
        super().__init__("viz_node")
        self.declare_parameter("odom_topic", "/odometry/filtered")
        self.declare_parameter("cmd_topic", "/cmd_vel")
        self.declare_parameter("cone_scale", 0.3)
        self.declare_parameter("hud_frame", "base_link")

        self.cone_scale = float(self.get_parameter("cone_scale").value)
        self.hud_frame = self.get_parameter("hud_frame").value

        self.state = "—"
        self.speed = 0.0
        self.target = 0.0

        self.create_subscription(ConeArray, "/map/cones", self._on_map, 10)
        self.create_subscription(ConeArray, "/cones", self._on_cones, 10)
        self.create_subscription(
            Odometry, self.get_parameter("odom_topic").value, self._on_odom, 20)
        self.create_subscription(String, "/as/state", self._on_state, 10)
        self.create_subscription(
            Twist, self.get_parameter("cmd_topic").value, self._on_cmd, 10)

        self.cones_pub = self.create_publisher(MarkerArray, "/viz/cones", 1)
        self.hud_pub = self.create_publisher(Marker, "/viz/hud", 1)
        self.create_timer(0.2, self._publish_hud)   # 5 Hz HUD refresh

    # ── inputs ───────────────────────────────────────────────────────────
    def _on_odom(self, msg):
        v = msg.twist.twist.linear
        self.speed = math.hypot(v.x, v.y)

    def _on_state(self, msg):
        self.state = msg.data

    def _on_cmd(self, msg):
        self.target = msg.linear.x

    def _on_map(self, msg):
        self.cones_pub.publish(self._cone_markers(msg, ns="map_cones", scale=self.cone_scale))

    def _on_cones(self, msg):
        # current detections, drawn smaller and semi-transparent
        self.cones_pub.publish(
            self._cone_markers(msg, ns="detections", scale=self.cone_scale * 0.7, alpha=0.5))

    # ── markers ──────────────────────────────────────────────────────────
    def _cone_markers(self, msg, ns, scale, alpha=1.0):
        # Use a short lifetime instead of DELETEALL: in RViz2 DELETEALL clears
        # every namespace, so the map and detection arrays would wipe each other.
        # Lifetime auto-expires stale markers per-namespace as the map refreshes.
        out = MarkerArray()
        for i, cone in enumerate(msg.cones):
            m = Marker()
            m.header = msg.header
            m.ns = ns
            m.id = i
            m.type = Marker.CYLINDER
            m.action = Marker.ADD
            m.pose.position.x = float(cone.x)
            m.pose.position.y = float(cone.y)
            m.pose.position.z = float(cone.z) + scale
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = scale
            m.scale.z = scale * 2.0
            r, g, b = _COLORS.get(cone.classification, _COLORS[Cone.UNKNOWN])
            m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, alpha
            m.lifetime.sec = 1
            out.markers.append(m)
        return out

    def _publish_hud(self):
        m = Marker()
        m.header.frame_id = self.hud_frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = "hud"
        m.id = 0
        m.type = Marker.TEXT_VIEW_FACING
        m.action = Marker.ADD
        m.pose.position.z = 2.0
        m.pose.orientation.w = 1.0
        m.scale.z = 0.5   # text height
        m.color.r = m.color.g = m.color.b = m.color.a = 1.0
        m.text = ("AS: %s\nspeed: %.1f m/s\ntarget: %.1f m/s"
                  % (self.state, self.speed, self.target))
        self.hud_pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = VizNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
