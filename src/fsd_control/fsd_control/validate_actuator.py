"""Deterministic unit tests for the synthetic actuator dynamics (no ROS/Gazebo).

Each effect is checked in isolation against its closed-form expectation, so a
regression in the actuator model is caught in milliseconds instead of via a
sim run.

    ros2 run fsd_control validate_actuator
"""
import math

from fsd_control.actuator_plant import (Channel, PlausibilityInterlock,
                                        MotorMap, BrakeModel)


def _run(ch, cmd, secs, dt=0.001, t0=0.0):
    """Drive `ch` with a constant command, return (times, outputs)."""
    ts, ys = [], []
    n = int(secs / dt)
    for k in range(n):
        t = t0 + k * dt
        ch.push(cmd, t)
        ys.append(ch.step(t, dt))
        ts.append(t)
    return ts, ys


def main(args=None):
    ok = True

    # ── 1. transport latency ────────────────────────────────────────────────
    ch = Channel(latency=0.020, deadband=0.0, rate_limit=None, tau=0.0)
    ts, ys = _run(ch, 1.0, 0.05)
    before = max(y for t, y in zip(ts, ys) if t < 0.019)
    after = [y for t, y in zip(ts, ys) if t > 0.025][0]
    p1 = (before == 0.0) and (after > 0.99)
    ok &= p1
    print("1) latency 20 ms : out before 19 ms = %.3f (want 0), after 25 ms = %.3f (want 1)  %s"
          % (before, after, "PASS" if p1 else "FAIL"))

    # ── 2. deadband ─────────────────────────────────────────────────────────
    ch = Channel(latency=0.0, deadband=0.05, rate_limit=None, tau=0.0)
    _, small = _run(ch, 0.03, 0.02)
    ch2 = Channel(latency=0.0, deadband=0.05, rate_limit=None, tau=0.0)
    _, big = _run(ch2, 0.20, 0.02)
    p2 = (small[-1] == 0.0) and (abs(big[-1] - 0.20) < 1e-9)
    ok &= p2
    print("2) deadband 0.05 : cmd 0.03 -> %.3f (want 0), cmd 0.20 -> %.3f (want 0.20)  %s"
          % (small[-1], big[-1], "PASS" if p2 else "FAIL"))

    # ── 3. rate limit ───────────────────────────────────────────────────────
    # 4.0 /s means a 0->1 step needs 250 ms; check the slope and the arrival.
    ch = Channel(latency=0.0, deadband=0.0, rate_limit=4.0, tau=0.0)
    ts, ys = _run(ch, 1.0, 0.5)
    at_100ms = [y for t, y in zip(ts, ys) if t >= 0.100][0]
    p3 = abs(at_100ms - 0.4) < 0.02 and abs(ys[-1] - 1.0) < 1e-6
    ok &= p3
    print("3) rate 4.0/s    : at 100 ms = %.3f (want 0.40), settles at %.3f (want 1.0)  %s"
          % (at_100ms, ys[-1], "PASS" if p3 else "FAIL"))

    # ── 4. first-order lag ──────────────────────────────────────────────────
    # A first-order system reaches 1-1/e = 63.2% of a step after one tau.
    tau = 0.050
    ch = Channel(latency=0.0, deadband=0.0, rate_limit=None, tau=tau)
    ts, ys = _run(ch, 1.0, 0.4)
    at_tau = [y for t, y in zip(ts, ys) if t >= tau][0]
    p4 = abs(at_tau - 0.632) < 0.02
    ok &= p4
    print("4) lag tau 50 ms : at t=tau = %.3f (want 0.632)  %s"
          % (at_tau, "PASS" if p4 else "FAIL"))

    # ── 5. combined chain + clamping ────────────────────────────────────────
    ch = Channel(latency=0.010, deadband=0.02, rate_limit=4.0, tau=0.05, lo=0.0, hi=1.0)
    ts, ys = _run(ch, 5.0, 1.0)          # over-range command must clamp to 1.0
    p5 = (ys[0] == 0.0) and (abs(ys[-1] - 1.0) < 1e-3) and max(ys) <= 1.0 + 1e-9
    ok &= p5
    print("5) chain+clamp   : starts %.3f (want 0), settles %.3f (want 1.0), never exceeds 1  %s"
          % (ys[0], ys[-1], "PASS" if p5 else "FAIL"))

    # ── 6. steering is symmetric and clamped ───────────────────────────────
    ch = Channel(latency=0.0, deadband=0.0, rate_limit=3.0, tau=0.0, lo=-0.5, hi=0.5)
    _, ys = _run(ch, -2.0, 1.0)
    p6 = abs(ys[-1] + 0.5) < 1e-9
    ok &= p6
    print("6) steer clamp   : cmd -2.0 rad -> %.3f (want -0.5)  %s"
          % (ys[-1], "PASS" if p6 else "FAIL"))

    # ── 7-10. APPS/BSE plausibility interlock ───────────────────────────────
    il = PlausibilityInterlock(brake_threshold=0.10, cut=0.25, reset=0.05)
    p7 = il.update(0.80, 0.00) is True                    # throttle only: fine
    p7 &= il.update(0.20, 0.50) is True                   # brake + low throttle: fine
    ok &= p7
    print("7) interlock ok  : throttle-only and brake+low-throttle allowed  %s"
          % ("PASS" if p7 else "FAIL"))

    p8 = il.update(0.60, 0.50) is False                   # brake + >25% throttle: TRIP
    ok &= p8
    print("8) interlock trip: brake 0.50 + throttle 0.60 -> power cut  %s"
          % ("PASS" if p8 else "FAIL"))

    # latched: releasing the BRAKE alone must NOT restore power
    p9 = il.update(0.60, 0.00) is False
    ok &= p9
    print("9) latch holds   : brake released, throttle still 0.60 -> still cut  %s"
          % ("PASS" if p9 else "FAIL"))

    # only dropping the accelerator below the reset threshold restores power
    p10 = (il.update(0.04, 0.00) is True) and (il.update(0.80, 0.00) is True)
    ok &= p10
    print("10) latch clears : throttle < 0.05 -> power restored  %s"
          % ("PASS" if p10 else "FAIL"))

    # ── 11-13. motor torque envelope ────────────────────────────────────────
    mm = MotorMap(max_torque=250.0, base_speed=12.0, wheel_radius=0.2286)
    p11 = (abs(mm.available(0.0) - 250.0) < 1e-6
           and abs(mm.available(11.9) - 250.0) < 1e-6)
    ok &= p11
    print("11) torque region: flat 250 Nm at 0 and 11.9 m/s  %s"
          % ("PASS" if p11 else "FAIL"))

    # above the knee the motor is power-limited: tau must fall as 1/omega
    t24 = mm.available(24.0)
    p12 = abs(t24 - 125.0) < 1.0          # double the base speed -> half torque
    ok &= p12
    print("12) power region : at 2x base speed tau = %.1f Nm (want ~125)  %s"
          % (t24, "PASS" if p12 else "FAIL"))

    # power must be CONSTANT above the knee
    def power(v):
        return mm.available(v) * (v / 0.2286)
    p13 = abs(power(15.0) - power(28.0)) / max(power(15.0), 1e-9) < 0.02
    ok &= p13
    print("13) const power  : P(15)=%.0f W vs P(28)=%.0f W (should match)  %s"
          % (power(15.0), power(28.0), "PASS" if p13 else "FAIL"))

    # ── 14. brake pedal curve ───────────────────────────────────────────────
    bm = BrakeModel(max_torque=1200.0, gamma=1.3)
    p14 = (abs(bm.torque(0.0)) < 1e-9 and abs(bm.torque(1.0) - 1200.0) < 1e-6
           and bm.torque(0.5) < 0.5 * 1200.0)     # gamma>1 => softer initial bite
    ok &= p14
    print("14) brake curve  : 0->%.0f, 1->%.0f, 0.5->%.0f Nm (< half: soft bite)  %s"
          % (bm.torque(0.0), bm.torque(1.0), bm.torque(0.5), "PASS" if p14 else "FAIL"))

    print("\nRESULT: %s" % ("PASS" if ok else "FAIL"))
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())

def test_15_handoff_does_not_trip_interlock():
    """A throttle -> brake handoff must NOT trip APPS/BSE.

    The controller's demand is mutually exclusive, but the two channels lag
    independently, so their OUTPUTS overlap during the switch. Judging the
    outputs made the plant cut its own power on every corner entry.
    """
    from fsd_control.actuator_plant import Channel, PlausibilityInterlock
    thr = Channel(latency=0.02, tau=0.15, rate_limit=5.0, lo=0.0, hi=1.0)
    brk = Channel(latency=0.02, tau=0.15, rate_limit=5.0, lo=0.0, hi=1.0)
    lock = PlausibilityInterlock(brake_threshold=0.10, cut=0.25, reset=0.05)
    t, dt = 0.0, 0.01
    for _ in range(60):                      # hard on the throttle
        thr.push(0.8, t); brk.push(0.0, t)
        thr.step(t, dt); brk.step(t, dt)
        lock.update(thr.commanded, brk.commanded)
        t += dt
    tripped_on_outputs = False
    for _ in range(60):                      # hand off to the brake
        thr.push(0.0, t); brk.push(0.6, t)
        a, b = thr.step(t, dt), brk.step(t, dt)
        if b > 0.10 and a > 0.25:
            tripped_on_outputs = True        # the OLD test would have fired here
        lock.update(thr.commanded, brk.commanded)
        t += dt
    assert tripped_on_outputs, "expected the channel outputs to overlap"
    assert not lock.tripped, "interlock must not trip on a legitimate handoff"
    return "handoff: outputs overlap (as expected) but interlock stays clear"
