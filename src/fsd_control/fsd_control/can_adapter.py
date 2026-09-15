"""CAN bridge between the autonomy stack and the car's VCU.

This is the ONE place that knows the car's CAN database. The control logic stays
hardware-agnostic and only deals with /actuator/* and /as/* topics; this node
translates those to and from raw CAN frames.

It speaks can_msgs/Frame on /to_can_bus and /from_can_bus, which is what
ros2_socketcan's sender/receiver nodes bridge to the real `can0` interface:

    sudo ip link set can0 up type can bitrate 500000
    ros2 run ros2_socketcan socket_can_sender_node --ros-args -p interface:=can0
    ros2 run ros2_socketcan socket_can_receiver_node --ros-args -p interface:=can0

==============================  FILL THIS IN  ==============================
The CAN ids, byte layout, and scaling below are PLACEHOLDERS. Replace them
with your VCU's actual CAN database (.dbc) values before driving the car.
The rolling-counter and checksum SCHEME below is also a placeholder: keep the
mechanism but match the exact algorithm/byte positions to your .dbc (T11.9).
===========================================================================
"""

import math
import struct

import rclpy
from rclpy.node import Node

from std_msgs.msg import Float64, Bool

try:
    from can_msgs.msg import Frame
    HAVE_CAN_MSGS = True
except ImportError:  # pragma: no cover
    HAVE_CAN_MSGS = False


# ── CAN database (PLACEHOLDER — set from your .dbc) ──────────────────────────
CAN_ID_ACTUATOR = 0x100   # frame the autonomy stack sends to the VCU
CAN_ID_STATUS = 0x200     # frame the VCU sends back (AS signals + speed)
STEER_SCALE = 1000.0      # rad   -> int16  (milliradians)
THROTTLE_SCALE = 100.0    # 0..1  -> uint8  (percent)
BRAKE_SCALE = 100.0       # 0..1  -> uint8  (percent)
SPEED_SCALE = 100.0       # uint16 -> m/s   (centimetres/s)
MAX_SPEED = 40.0          # m/s   sanity bound on decoded vehicle speed


def _checksum(data):
    """Placeholder integrity check: XOR of the first 7 bytes. Replace with the
    .dbc-specified algorithm (often a sum or CRC over a defined byte range)."""
    c = 0
    for b in data[:7]:
        c ^= b
    return c & 0xFF


class CanAdapter(Node):
    def __init__(self):
        super().__init__("can_adapter")
        if not HAVE_CAN_MSGS:
            # Fail loud: a missing safety-bridge dependency must abort so the
            # process supervisor sees it, not spin an inert zombie node.
            raise RuntimeError(
                "can_msgs not found. Install ros2_socketcan / can_msgs to use the CAN adapter.")

        self.declare_parameter("send_rate", 50.0)
        # Drive the car to safe state if no valid status frame arrives within
        # this window. T11.9 requires the reaction within <500 ms, so leave
        # headroom: detection = status_timeout + watchdog period (20 ms) + CAN
        # brake actuation must stay < 500 ms. 0.35 s leaves ~130 ms for that.
        # Set watchdog_enabled False to disable on bench.
        self.declare_parameter("status_timeout", 0.35)
        self.declare_parameter("watchdog_enabled", True)
        # consecutive valid frames with the e-stop bit before latching a stop
        self.declare_parameter("estop_confirm", 2)
        # if /actuator/* stop arriving (control_node died) command safe state
        self.declare_parameter("actuator_timeout", 0.3)
        rate = float(self.get_parameter("send_rate").value)
        self.status_timeout = float(self.get_parameter("status_timeout").value)
        self.watchdog_enabled = bool(self.get_parameter("watchdog_enabled").value)
        self.estop_confirm = int(self.get_parameter("estop_confirm").value)
        self.actuator_timeout = float(self.get_parameter("actuator_timeout").value)

        self.steer = 0.0
        self.throttle = 0.0
        self.brake = 0.0
        self.tx_counter = 0
        self.last_actuator = None      # time of last /actuator/* message
        self.last_status = None        # time of last valid status frame
        self.last_rx_counter = None
        self._estop_count = 0
        self.fault_latched = False

        self.create_subscription(Float64, "/actuator/steering_angle", self._on_steer, 10)
        self.create_subscription(Float64, "/actuator/throttle", self._on_throttle, 10)
        self.create_subscription(Float64, "/actuator/brake", self._on_brake, 10)
        self.create_subscription(Frame, "/from_can_bus", self._on_can, 50)

        self.tx = self.create_publisher(Frame, "/to_can_bus", 10)
        self.asms_pub = self.create_publisher(Bool, "/as/asms_on", 10)
        self.go_pub = self.create_publisher(Bool, "/as/go", 10)
        self.estop_pub = self.create_publisher(Bool, "/as/emergency", 10)
        self.ts_pub = self.create_publisher(Bool, "/as/ts_active", 10)
        self.brakes_pub = self.create_publisher(Bool, "/as/brakes_engaged", 10)
        self.asb_pub = self.create_publisher(Bool, "/as/asb_ok", 10)
        self.speed_pub = self.create_publisher(Float64, "/vehicle/speed", 20)

        self.create_timer(1.0 / rate, self._send_actuators)
        self.create_timer(0.02, self._check_watchdog)   # 50 Hz: low sampling jitter
        self.get_logger().info("can_adapter up (/actuator/* <-> CAN <-> /as/*, /vehicle/speed).")

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_steer(self, msg):
        self.steer = msg.data
        self.last_actuator = self._now()

    def _on_throttle(self, msg):
        self.throttle = msg.data
        self.last_actuator = self._now()

    def _on_brake(self, msg):
        self.brake = msg.data
        self.last_actuator = self._now()

    def _send_actuators(self):
        # If control_node stops publishing (process death), do NOT keep resending
        # the last live command (e.g. a held throttle). Command a safe state -
        # no throttle, full brake - while the counter keeps advancing so the VCU
        # acts on the brake. This is the TX-side complement of the RX watchdog.
        if (self.last_actuator is None
                or (self._now() - self.last_actuator) > self.actuator_timeout):
            steer, throttle, brake = 0.0, 0.0, 1.0
            if self.last_actuator is not None:
                self.get_logger().warn(
                    "No /actuator/* within %.2fs - commanding brake." % self.actuator_timeout,
                    throttle_duration_sec=2.0)
        else:
            steer, throttle, brake = self.steer, self.throttle, self.brake
        # TODO: match your VCU's actuator frame layout and scaling.
        steer_i = int(max(-32768, min(32767, steer * STEER_SCALE)))
        thr_i = int(max(0, min(255, throttle * THROTTLE_SCALE)))
        brk_i = int(max(0, min(255, brake * BRAKE_SCALE)))
        payload = struct.pack("<hBB", steer_i, thr_i, brk_i)
        data = list(payload) + [0] * (8 - len(payload))
        # rolling counter (low nibble of byte 6) + checksum (byte 7) per T11.9
        data[6] = (data[6] & 0xF0) | (self.tx_counter & 0x0F)
        data[7] = _checksum(data)
        self.tx_counter = (self.tx_counter + 1) & 0x0F
        frame = Frame()
        frame.id = CAN_ID_ACTUATOR
        frame.is_extended = False
        frame.dlc = 8
        frame.data = data
        self.tx.publish(frame)

    def _on_can(self, frame):
        if frame.id != CAN_ID_STATUS:
            return
        # TODO: match your VCU's status frame layout.
        data = bytes(frame.data)
        if len(data) != 8:
            self.get_logger().warn(
                "Status frame wrong length (%d) - ignoring." % len(data),
                throttle_duration_sec=2.0)
            return
        if data[7] != _checksum(list(data)):
            self.get_logger().warn("Status frame checksum mismatch - ignoring.",
                                   throttle_duration_sec=2.0)
            return
        # Rolling-counter continuity: a frozen (repeated) counter means a stuck
        # VCU or a replayed frame. Reject it so the liveness watchdog still trips
        # instead of being fooled into thinking the link is alive.
        counter = data[6] & 0x0F
        if self.last_rx_counter is not None and counter == self.last_rx_counter:
            self.get_logger().warn("Status frame counter frozen - ignoring.",
                                   throttle_duration_sec=2.0)
            return
        self.last_rx_counter = counter
        self.last_status = self._now()

        flags = data[0]
        self.asms_pub.publish(Bool(data=bool(flags & 0x01)))
        self.go_pub.publish(Bool(data=bool(flags & 0x02)))
        # De-bounce the e-stop bit: require N consecutive valid frames before
        # latching, so a single corrupted-but-valid frame (weak XOR checksum)
        # cannot irrecoverably stop the car. Still fail-safe and fast (<=N/rate).
        if flags & 0x04:
            self._estop_count += 1
        else:
            self._estop_count = 0
        estop = self.fault_latched or self._estop_count >= self.estop_confirm
        if estop:
            self.fault_latched = True
        self.estop_pub.publish(Bool(data=estop))
        self.ts_pub.publish(Bool(data=bool(flags & 0x08)))
        self.brakes_pub.publish(Bool(data=bool(flags & 0x10)))
        self.asb_pub.publish(Bool(data=bool(flags & 0x20)))
        speed = struct.unpack("<H", data[1:3])[0] / SPEED_SCALE
        # reject a physically impossible decode (e.g. corrupt frame) before it
        # is fused into the EKF with high confidence
        if math.isfinite(speed) and 0.0 <= speed <= MAX_SPEED:
            self.speed_pub.publish(Float64(data=float(speed)))
        else:
            self.get_logger().warn("Implausible CAN speed %.1f m/s - dropping." % speed,
                                   throttle_duration_sec=2.0)

    def _check_watchdog(self):
        """Latch an emergency if the VCU status frame stops arriving (liveness)."""
        if not self.watchdog_enabled or self.fault_latched:
            if self.fault_latched:
                self.estop_pub.publish(Bool(data=True))
            return
        if self.last_status is None:
            return   # no status yet; wait for the first frame before arming
        if (self._now() - self.last_status) > self.status_timeout:
            self.get_logger().error(
                "No valid CAN status within %.2fs - latching emergency." % self.status_timeout,
                throttle_duration_sec=2.0)
            self.fault_latched = True
            self.estop_pub.publish(Bool(data=True))


def main(args=None):
    rclpy.init(args=args)
    node = CanAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
