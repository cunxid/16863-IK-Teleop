"""Tests for the real-robot boundary — no hardware, no SDK import needed.

The driver's per-tick math (``arm_setpoints``) is tested here; the SDK
lifecycle and command pipeline use a fake SDK in test_booster_driver.py.
All tests use the K1 layout without moving hardware.
"""

import pytest

from teleop.booster import BoosterRobot
from teleop.booster_commands import (
    JOINT_TO_MOTOR,
    MOTOR_COUNT,
    WEIGHT_MAX,
    arm_setpoints,
    handback_weights,
)
from teleop.real_robot import DryRunRobot, make_robot
from teleop.robot import K1, Robot


def test_joint_to_motor_covers_exactly_the_arm_joints():
    spec_joints = [n for arm in K1.arms for n in arm.joint_names]
    assert sorted(JOINT_TO_MOTOR) == sorted(spec_joints)
    # JointIndexK1: head 0–1, arms 2–9, legs 10–21.
    assert sorted(JOINT_TO_MOTOR.values()) == list(range(2, 10))


def test_motor_count_matches_the_sdk_layout():
    assert MOTOR_COUNT == 22  # kJointCntK1


def test_make_robot_returns_the_right_backend_without_the_sdk():
    assert isinstance(make_robot("dryrun"), DryRunRobot)
    # Building the hardware driver must not import the SDK (that happens in
    # connect).
    driver = make_robot("k1", stand=True, iface="eth0")
    assert isinstance(driver, BoosterRobot)
    assert driver.stand
    assert driver.iface == "eth0"


def test_arm_setpoints_blends_from_measured_start_to_target():
    joint = "left_elbow_yaw_joint"
    motor = JOINT_TO_MOTOR[joint]
    targets, start = {joint: 1.0}, {joint: 0.0}
    assert arm_setpoints(targets, start, 0.0) == {motor: 0.0}
    assert arm_setpoints(targets, start, 1.0) == {motor: 1.0}
    assert abs(arm_setpoints(targets, start, 0.5)[motor] - 0.5) < 1e-12


def test_arm_setpoints_reclamps_to_joint_limits():
    joint = "left_elbow_yaw_joint"
    limits = {joint: (-1.0, 1.0)}
    out = arm_setpoints({joint: 99.0}, {joint: 1.0}, 1.0, limits=limits)
    assert out == {JOINT_TO_MOTOR[joint]: 1.0}


def test_arm_setpoints_skips_joints_that_are_not_arm_motors():
    assert arm_setpoints({"not_a_joint": 1.0}, {}, 1.0) == {}
    assert arm_setpoints({"left_hip_pitch_joint": 1.0}, {}, 1.0) == {}


def test_rpc_retries_timeouts_only(monkeypatch):
    # Vendor practice: code 100 (timeout, usually the first RPC racing DDS
    # discovery) is retried; any other code is a real answer and must raise.
    import teleop.booster as booster
    monkeypatch.setattr(booster, "RPC_RETRY_DELAY", 0.0)
    driver = BoosterRobot()

    calls = {"n": 0}
    def flaky():
        calls["n"] += 1
        if calls["n"] < 3:
            raise RuntimeError("API call failed, code = 100")
        return "ok"
    assert driver._rpc(flaky, "test") == "ok"
    assert calls["n"] == 3

    def rejected():
        raise RuntimeError("API call failed, code = 400")
    with pytest.raises(RuntimeError, match="code = 400"):
        driver._rpc(rejected, "test")

    def always_times_out():
        raise RuntimeError("API call failed, code = 100")
    with pytest.raises(RuntimeError, match="code = 100"):
        driver._rpc(always_times_out, "test")  # gives up after RPC_RETRIES


def test_weight_cap_honors_the_vendor_example():
    # Booster's arm-SDK example clamps the blend weight to 0.5 — the onboard
    # controller must always keep at least half the authority on old firmware.
    assert 0.0 < WEIGHT_MAX <= 0.5


def test_handback_weights_fade_monotonically_to_zero():
    weights = handback_weights(50)
    assert len(weights) == 50
    assert all(w < WEIGHT_MAX for w in weights)  # starts below the cap
    assert all(a > b for a, b in zip(weights, weights[1:]))  # strictly fading
    assert weights[-1] == 0.0  # ends with the onboard controller fully back


def test_robot_joint_limits_cover_all_arm_joints():
    robot = Robot()
    limits = robot.joint_limits()
    assert sorted(limits) == sorted(JOINT_TO_MOTOR)
    for lo, hi in limits.values():
        assert lo < hi
