"""Unit tests for the AS state machine (T14.8 timing, EBS latch, safety gating).

Pure Python - no ROS or hardware required. Run with: colcon test  (or pytest).
"""

from fsd_planning.core.autonomous_system import (
    AutonomousSystem, AS_OFF, AS_READY, AS_DRIVING, AS_EMERGENCY,
    READY_HOLD_S, DRIVING_HOLD_S,
)

DT = 0.1


def _drive(asys, seconds, **kw):
    for _ in range(int(seconds / DT)):
        asys.update(DT, **kw)


def test_reaches_r2d_and_motion_after_holds_bench():
    asys = AutonomousSystem(require_safety_checks=False)
    asys.select_mission("trackdrive")
    asys.set_asms(True)
    asys.press_go()

    # before the ready hold elapses it must NOT be driving
    asys.update(DT)
    assert asys.state == AS_READY
    assert not asys.motion_allowed

    _drive(asys, READY_HOLD_S + 0.5)
    assert asys.r2d
    assert asys.state == AS_DRIVING

    # must not allow motion until the driving delay has elapsed
    assert not asys.motion_allowed
    _drive(asys, DRIVING_HOLD_S + 0.5)
    assert asys.motion_allowed


def test_no_go_means_no_r2d():
    asys = AutonomousSystem(require_safety_checks=False)
    asys.select_mission("autocross")
    asys.set_asms(True)
    _drive(asys, READY_HOLD_S + 2.0)   # never press go
    assert not asys.r2d
    assert asys.state == AS_READY


def test_emergency_latches():
    asys = AutonomousSystem(require_safety_checks=False)
    asys.select_mission("trackdrive")
    asys.set_asms(True)
    asys.press_go()
    _drive(asys, READY_HOLD_S + DRIVING_HOLD_S + 1.0)
    assert asys.motion_allowed

    asys.trigger_emergency()
    asys.update(DT)
    assert asys.state == AS_EMERGENCY
    assert not asys.motion_allowed
    # stays latched
    _drive(asys, 2.0)
    assert asys.state == AS_EMERGENCY


def test_safety_checks_gate_ready_when_required():
    asys = AutonomousSystem(require_safety_checks=True)
    asys.select_mission("trackdrive")
    asys.set_asms(True)
    asys.press_go()
    _drive(asys, READY_HOLD_S + 2.0)
    assert not asys.r2d                 # asb/ts/localization not confirmed
    assert asys.state == AS_OFF

    asys.set_asb_ok(True)
    asys.set_ts_active(True)
    asys.set_localization_ok(True)
    asys.set_brakes_engaged(True)
    _drive(asys, READY_HOLD_S + 0.5)
    assert asys.r2d
    assert asys.state == AS_DRIVING
