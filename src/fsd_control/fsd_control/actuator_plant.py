"""Synthetic actuator plant: the physical layer between control and the car.

The controller emits an IDEALISED actuator request -- normalised throttle and
brake plus a steering ANGLE -- exactly what the VCU/actuators consume on the
real car. Real actuators do not follow that request instantly: commands arrive
over CAN after a delay, pedals/servos have a deadband, they slew at a finite
rate, and they lag behind their setpoint. This node models those effects and
emits the resulting PHYSICAL command (wheel torques + steering angle) that the
Gazebo plugin applies in `drive_mode:=torque`.

Why it matters: a controller tuned against an instantaneous, unlimited actuator
will very often be unstable on hardware, because latency and rate limits eat
phase margin. Modelling them here catches that in software instead of on track.

    /actuator/throttle       (Float64, 0..1)
    /actuator/brake          (Float64, 0..1)   ->  ActuatorPlant  ->  /cmd_drive
    /actuator/steering_angle (Float64, rad)                            (Twist)

/cmd_drive reuses Twist as a carrier (see the Gazebo plugin):
    linear.x  = drive torque   [N m]
    linear.y  = brake torque   [N m]
    angular.z = steering angle [rad]

Models: transport latency, deadband, rate limit, first-order lag, a single
SIGNED torque request (drive and brake are mutually exclusive by construction),
and the Formula Student APPS / brake-pedal plausibility interlock.

NOTE: every parameter here is an ESTIMATE until the real actuators are measured
(steering step response, brake pressure rise time, motor torque map). The
STRUCTURE and the latency/rate effects transfer to hardware; the exact numbers
do not. See MPC_TUNING.md for the same caveat on vehicle-dynamics params.
"""

import math
from collections import deque

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, String
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class Channel:
    """One actuator channel: latency -> deadband -> rate limit -> first-order lag.

    The order matters and mirrors the physical chain: the command is delayed in
    transport, the mechanism ignores tiny commands (deadband), it can only slew
    so fast (rate limit), and it still lags its setpoint (finite bandwidth).
    """

    def __init__(self, latency=0.0, deadband=0.0, rate_limit=None, tau=0.0,
                 lo=None, hi=None):
        self.latency = float(latency)
        self.deadband = float(deadband)
        self.rate_limit = rate_limit          # units/s, None = unlimited
        self.tau = float(tau)                 # first-order time constant [s]
        self.lo, self.hi = lo, hi
        self._queue = deque()                 # (stamp, value) awaiting transport
        self._cmd = 0.0                       # latest delivered command
        self._filt = 0.0                      # command after actuator bandwidth (lag)
        self.value = 0.0                      # actual actuator position/output

    @property
    def commanded(self):
        """The command as DELIVERED (post-transport-latency), before the mechanism's
        deadband, rate limit and lag. This is the analogue of a pedal-position
        sensor: what was asked for, not where the actuator has got to."""
        return self._cmd

    def push(self, value, now):
        self._queue.append((now + self.latency, float(value)))

    def _deliver(self, now):
        while self._queue and self._queue[0][0] <= now:
            self._cmd = self._queue.popleft()[1]
        return self._cmd

    def step(self, now, dt):
        target = self._deliver(now)
        # deadband: a small command does not move the mechanism at all
        if abs(target) < self.deadband:
            target = 0.0
        if self.lo is not None:
            target = max(self.lo, target)
        if self.hi is not None:
            target = min(self.hi, target)

        # 1) first-order lag models the actuator's finite BANDWIDTH, so it
        #    filters the COMMAND.
        if self.tau > 1e-6 and dt > 0.0:
            self._filt += (dt / (self.tau + dt)) * (target - self._filt)
        else:
            self._filt = target

        # 2) the rate limit caps how fast the mechanism can actually MOVE
        #    toward that filtered command.
        #    (These must be applied in this order. Rate-limiting first and then
        #    lagging compounds them multiplicatively -- the lag advances only a
        #    fraction alpha of an already-limited step, making the actuator
        #    ~1/alpha times too slow. A unit test caught exactly that.)
        delta = self._filt - self.value
        if self.rate_limit is not None and dt > 0.0:
            step = self.rate_limit * dt
            delta = max(-step, min(step, delta))
        self.value += delta

        if self.lo is not None:
            self.value = max(self.lo, self.value)
        if self.hi is not None:
            self.value = min(self.hi, self.value)
        return self.value


class PlausibilityInterlock:
    """Formula Student APPS / brake-pedal plausibility check.

    Rule shape: if the brake is actuated while the accelerator signals more than
    ~25% travel, motor power must be shut down completely, and must STAY shut
    down until the accelerator falls below ~5% -- whether or not the brake is
    still applied. The latch is the whole point: releasing the brake alone must
    not restore power.

    Pure logic, no ROS, so it can be unit-tested. Check your season's rulebook
    for the exact clause and thresholds.
    """

    def __init__(self, brake_threshold=0.10, cut=0.25, reset=0.05, enabled=True):
        self.brake_threshold = float(brake_threshold)
        self.cut = float(cut)
        self.reset = float(reset)
        self.enabled = bool(enabled)
        self.tripped = False

    def update(self, throttle, brake):
        """Return True if drive power is allowed."""
        if not self.enabled:
            return True
        if not self.tripped:
            if brake > self.brake_threshold and throttle > self.cut:
                self.tripped = True
        elif throttle < self.reset:
            self.tripped = False
        return not self.tripped


class MotorMap:
    """Speed-dependent motor torque envelope.

    A traction motor is TORQUE-limited at low speed (flat ceiling set by current)
    and POWER-limited at high speed (tau = P/omega, falling as 1/omega). The knee
    between them is the base speed. Modelling this matters because a flat
    "torque = throttle * constant" makes the car accelerate just as hard at
    30 m/s as at 0, which no real powertrain does -- and it lets the controller
    ask for torque that the motor could never deliver.
    """

    def __init__(self, max_torque=250.0, base_speed=12.0, wheel_radius=0.2286):
        self.max_torque = float(max_torque)        # N m at the wheels
        self.base_speed = float(base_speed)        # m/s, knee of the envelope
        self.wheel_radius = float(wheel_radius)
        # constant-power plateau above the knee
        self.max_power = self.max_torque * (self.base_speed / self.wheel_radius)

    def available(self, speed):
        """Max wheel torque available at this road speed [m/s]."""
        v = abs(float(speed))
        if v <= self.base_speed:
            return self.max_torque
        omega = max(v / self.wheel_radius, 1e-6)
        return min(self.max_torque, self.max_power / omega)

    def torque(self, throttle, speed):
        return max(0.0, min(1.0, float(throttle))) * self.available(speed)


class BrakeModel:
    """Pedal travel -> hydraulic pressure -> brake torque.

    Pedal-to-pressure is not linear (pad/piston take-up then a stiffening
    curve), so a gamma shapes it. Total torque is split across the axles by the
    brake bias, which the Gazebo plugin applies to the front/rear wheels.
    """

    def __init__(self, max_torque=1200.0, gamma=1.3):
        self.max_torque = float(max_torque)
        self.gamma = float(gamma)

    def torque(self, pedal):
        p = max(0.0, min(1.0, float(pedal)))
        return (p ** self.gamma) * self.max_torque


class ActuatorPlant(Node):
    def __init__(self):
        super().__init__("actuator_plant")
        # ── transport ──
        self.declare_parameter("can_latency", 0.015)        # s, command transport delay
        self.declare_parameter("rate", 100.0)               # Hz, plant update rate
        # ── throttle actuator ──
        self.declare_parameter("throttle_deadband", 0.02)   # fraction
        self.declare_parameter("throttle_rate", 4.0)        # 1/s (0->100% in 250 ms)
        self.declare_parameter("throttle_tau", 0.05)        # s
        # ── brake actuator (hydraulics are slower than throttle) ──
        self.declare_parameter("brake_deadband", 0.02)
        self.declare_parameter("brake_rate", 3.0)           # 1/s
        self.declare_parameter("brake_tau", 0.08)           # s
        # ── steering actuator ──
        self.declare_parameter("steer_deadband", 0.005)     # rad
        self.declare_parameter("steer_rate", 3.0)           # rad/s slew limit
        self.declare_parameter("steer_tau", 0.06)           # s
        self.declare_parameter("max_steer", 0.5)            # rad
        # ── force conversion (STEP 4 replaces with a real map) ──
        self.declare_parameter("max_drive_torque", 250.0)   # N m at the wheels
        self.declare_parameter("max_brake_torque", 1200.0)  # N m at the wheels
        self.declare_parameter("base_speed", 12.0)          # m/s, torque/power knee
        self.declare_parameter("wheel_radius", 0.2286)      # m
        self.declare_parameter("brake_gamma", 1.3)          # pedal feel curve
        self.declare_parameter("odom_topic", "/odometry/wheels")
        self.declare_parameter("command_timeout", 0.5)      # s; coast+brake if stale
        # ── APPS / brake-pedal plausibility (Formula Student rules) ──────────
        # If the brake is actuated while the accelerator signals more than
        # ~25% travel, motor power must be shut down completely, and must STAY
        # down until the accelerator drops below ~5% -- whether or not the brake
        # is still applied. Check your season's rulebook for the exact clause
        # and thresholds; they move between editions.
        self.declare_parameter("apps_bse_enabled", True)
        self.declare_parameter("bse_brake_threshold", 0.10)   # brake "actuated"
        self.declare_parameter("apps_cut_threshold", 0.25)    # trip above this
        self.declare_parameter("apps_reset_threshold", 0.05)  # release below this

        gp = self.get_parameter
        lat = float(gp("can_latency").value)
        self.max_drive_torque = float(gp("max_drive_torque").value)
        self.max_brake_torque = float(gp("max_brake_torque").value)
        self.max_steer = float(gp("max_steer").value)
        self.command_timeout = float(gp("command_timeout").value)

        self.throttle = Channel(lat, float(gp("throttle_deadband").value),
                                float(gp("throttle_rate").value),
                                float(gp("throttle_tau").value), 0.0, 1.0)
        self.brake = Channel(lat, float(gp("brake_deadband").value),
                             float(gp("brake_rate").value),
                             float(gp("brake_tau").value), 0.0, 1.0)
        self.steer = Channel(lat, float(gp("steer_deadband").value),
                             float(gp("steer_rate").value),
                             float(gp("steer_tau").value),
                             -self.max_steer, self.max_steer)

        self.apps_bse_enabled = bool(gp("apps_bse_enabled").value)
        self.bse_thr = float(gp("bse_brake_threshold").value)
        self.apps_cut = float(gp("apps_cut_threshold").value)
        self.apps_reset = float(gp("apps_reset_threshold").value)
        self.interlock = PlausibilityInterlock(
            brake_threshold=self.bse_thr, cut=self.apps_cut,
            reset=self.apps_reset, enabled=self.apps_bse_enabled)
        self.fault = "OK"

        self.motor = MotorMap(self.max_drive_torque,
                              float(gp("base_speed").value),
                              float(gp("wheel_radius").value))
        self.brakes = BrakeModel(self.max_brake_torque,
                                 float(gp("brake_gamma").value))
        self.speed = 0.0

        self.dt = 1.0 / float(gp("rate").value)
        self.last_cmd_time = None

        self.create_subscription(Float64, "/actuator/throttle", self._on_throttle, 10)
        self.create_subscription(Float64, "/actuator/brake", self._on_brake, 10)
        self.create_subscription(Float64, "/actuator/steering_angle", self._on_steer, 10)
        self.create_subscription(Odometry, gp("odom_topic").value, self._on_odom, 20)
        self.drive_pub = self.create_publisher(Twist, "/cmd_drive", 10)
        self.status_pub = self.create_publisher(String, "/actuator/status", 10)
        self.create_timer(self.dt, self.step)
        self.get_logger().info(
            "actuator_plant up: latency=%.0f ms, throttle(rate %.1f/s tau %.0f ms), "
            "brake(rate %.1f/s tau %.0f ms), steer(rate %.1f rad/s tau %.0f ms)"
            % (lat * 1e3, float(gp("throttle_rate").value), float(gp("throttle_tau").value) * 1e3,
               float(gp("brake_rate").value), float(gp("brake_tau").value) * 1e3,
               float(gp("steer_rate").value), float(gp("steer_tau").value) * 1e3))

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_throttle(self, m):
        self.throttle.push(m.data, self._now()); self.last_cmd_time = self._now()

    def _on_brake(self, m):
        self.brake.push(m.data, self._now()); self.last_cmd_time = self._now()

    def _on_odom(self, m):
        v = m.twist.twist.linear
        self.speed = math.hypot(v.x, v.y)

    def _on_steer(self, m):
        self.steer.push(m.data, self._now()); self.last_cmd_time = self._now()

    def step(self):
        now = self._now()
        # Fail safe: if the controller stops talking, stop driving and brake.
        stale = (self.last_cmd_time is None
                 or (now - self.last_cmd_time) > self.command_timeout)
        if stale:
            self.throttle.push(0.0, now)
            self.brake.push(1.0, now)

        thr = self.throttle.step(now, self.dt)
        brk = self.brake.step(now, self.dt)
        srv = self.steer.step(now, self.dt)

        # ── APPS / brake-pedal plausibility interlock ───────────────────────
        # Latching by design: once tripped, power stays off until the
        # accelerator is released, even if the driver lifts off the brake.
        # Judge the DEMAND, not the actuator states. A real VCU compares the APPS
        # and BSE sensor signals -- the driver's demand -- and the controller's
        # demand is strictly mutually exclusive (throttle or brake, never both).
        # Feeding the post-lag channel values instead made the plant trip itself:
        # on every throttle->brake handoff the throttle channel is still decaying
        # through its lag while the brake channel rises, so the two independently
        # lagged states overlap even though nothing ever commanded both. The
        # interlock latches until throttle < apps_reset, which took another lag
        # time, so power was cut almost continuously -- the car crawled at the
        # 4 m/s converge cap, lapped in 121 s instead of 55 s, and one run never
        # moved at all.
        thr_cmd = self.throttle.commanded
        brk_cmd = self.brake.commanded
        was = self.interlock.tripped
        power_ok = self.interlock.update(thr_cmd, brk_cmd)
        if self.interlock.tripped and not was:
            self.get_logger().warn(
                "APPS/BSE implausibility: brake %.2f while throttle %.2f (> %.2f) "
                "-- cutting drive power until throttle < %.2f"
                % (brk_cmd, thr_cmd, self.apps_cut, self.apps_reset))
        elif was and not self.interlock.tripped:
            self.get_logger().info("APPS/BSE plausibility restored - power re-enabled.")

        # ── single SIGNED torque request ────────────────────────────────────
        # Drive and brake are mutually exclusive on a real car: any brake demand
        # removes drive torque. Expressing it as one signed axis makes that
        # impossible to violate (the old actuator_to_twist just subtracted the
        # two, silently allowing both at once).
        drive_frac = 0.0 if (not power_ok or brk > self.bse_thr) else thr
        brake_frac = brk

        if self.interlock.tripped:
            self.fault = "APPS_BSE_IMPLAUSIBLE"
        elif stale:
            self.fault = "COMMAND_TIMEOUT"
        else:
            self.fault = "OK"

        out = Twist()
        out.linear.x = self.motor.torque(drive_frac, self.speed)
        out.linear.y = self.brakes.torque(brake_frac)
        out.angular.z = srv
        self.drive_pub.publish(out)
        self.status_pub.publish(String(
            data="%s thr=%.2f brk=%.2f steer=%.3f drive_Nm=%.0f brake_Nm=%.0f"
                 % (self.fault, thr, brk, srv,
                    out.linear.x, out.linear.y)))


def main(args=None):
    rclpy.init(args=args)
    node = ActuatorPlant()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
