"""Assert the AS start-up signals in simulation.

On the real car the ASMS switch, the RES "Go", the mission select, and the
TS/brake/ASB status all arrive from the VCU over CAN (can_adapter). The Gazebo
sim has no VCU, so this node stands in for it: it publishes the mission and
ASMS-on immediately, then presses "Go" after a short delay, so the AS state
machine (in fsd_planning) progresses Off -> Ready -> Driving and the car drives.

It publishes periodically (not latched) so it works regardless of node start
order. It is a SIM-ONLY helper - never run it on the car.
"""

import rclpy
from rclpy.node import Node

from std_msgs.msg import Bool, String


class SimSignals(Node):
    def __init__(self):
        super().__init__("sim_signals")
        self.declare_parameter("mission", "trackdrive")
        self.declare_parameter("go_delay", 3.0)   # s after start before "Go"
        self.declare_parameter("rate", 5.0)
        # auto_arm=True: also assert ASMS + Go so the car drives itself (headless
        # / batch runs). auto_arm=False: only publish the mission + hardware
        # safety stand-ins and leave ASMS + Go to a human (the control_gui's
        # ASMS/GO buttons) -- so the car does NOT start on its own.
        self.declare_parameter("auto_arm", True)

        self.mission = self.get_parameter("mission").value
        self.go_delay = float(self.get_parameter("go_delay").value)
        self.auto_arm = bool(self.get_parameter("auto_arm").value)
        # with use_sim_time the clock reads 0 until the first /clock message,
        # so capture t0 lazily from the first live tick or go_delay is bypassed
        self.t0 = None

        self.mission_pub = self.create_publisher(String, "/as/mission", 10)
        self.asms_pub = self.create_publisher(Bool, "/as/asms_on", 10)
        self.go_pub = self.create_publisher(Bool, "/as/go", 10)
        # Stand in for the hardware safety checks so the AS arms even if it is
        # left in require_safety_checks mode.
        self.ts_pub = self.create_publisher(Bool, "/as/ts_active", 10)
        self.brakes_pub = self.create_publisher(Bool, "/as/brakes_engaged", 10)
        self.asb_pub = self.create_publisher(Bool, "/as/asb_ok", 10)
        self.loc_pub = self.create_publisher(Bool, "/as/localization_ok", 10)

        self.create_timer(1.0 / float(self.get_parameter("rate").value), self._tick)
        self.get_logger().info(
            "sim_signals: mission=%s, auto_arm=%s%s (SIM ONLY)."
            % (self.mission, self.auto_arm,
               ", Go in %.1fs" % self.go_delay if self.auto_arm else " (waiting for GUI ASMS+GO)"))

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _tick(self):
        now = self._now()
        if self.t0 is None and now > 0.0:
            self.t0 = now
        self.mission_pub.publish(String(data=self.mission))
        # hardware safety stand-ins are always asserted (they mirror the VCU's
        # ok signals, not a human decision)
        for pub in (self.ts_pub, self.brakes_pub, self.asb_pub, self.loc_pub):
            pub.publish(Bool(data=True))
        if not self.auto_arm:
            return   # ASMS + Go come from the operator (GUI), not this node
        self.asms_pub.publish(Bool(data=True))
        go = self.t0 is not None and (now - self.t0) >= self.go_delay
        self.go_pub.publish(Bool(data=go))


def main(args=None):
    rclpy.init(args=args)
    node = SimSignals()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
