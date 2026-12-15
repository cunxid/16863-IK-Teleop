"""Exercise the real command boundary with an in-memory SDK; never move hardware."""

import signal
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from teleop import booster, booster_commands, ik, run_real
from teleop.booster import BoosterRobot
from teleop.booster_feedback import STATE_STALE
from teleop.robot import K1, Robot
from teleop.sources.pico import PicoSource


@pytest.fixture
def hardware(monkeypatch):
    clock = SimpleNamespace(now=0.0)
    monkeypatch.setattr(booster.time, "monotonic", lambda: clock.now)
    monkeypatch.setattr(booster.time, "sleep", lambda seconds: None)
    state = SimpleNamespace(motor_state_parallel=[
        SimpleNamespace(q=0.0, lost=0) for _ in range(22)
    ])
    subscriber = Mock()

    def subscribe(callback):
        subscriber.receive = callback
        subscriber.InitChannel.side_effect = lambda: callback(state)
        return subscriber

    publisher = Mock()
    publisher.Write.return_value = True
    client = Mock()
    client.GetMode.return_value = SimpleNamespace(mode=3)
    sdk = SimpleNamespace(
        ChannelFactory=Mock(), B1LocoClient=Mock(return_value=client),
        B1LowStateSubscriber=subscribe, B1LowCmdPublisher=Mock(return_value=publisher),
        RobotMode=SimpleNamespace(kWalking=3, kPrepare=2),
        LowCmdType=SimpleNamespace(PARALLEL=0), LowCmd=SimpleNamespace,
        MotorCmd=lambda: SimpleNamespace(q=0.0, dq=0.0, tau=0.0, kp=0.0,
                                         kd=0.0, mode=0, weight=0.0),
    )
    monkeypatch.setitem(sys.modules, "booster_robotics_sdk_python", sdk)
    return SimpleNamespace(clock=clock, state=state, subscriber=subscriber,
                           publisher=publisher, client=client)


def legacy_takeover(enabled):
    if enabled:
        raise RuntimeError("API call failed, code = 400")


@pytest.mark.parametrize("legacy", [False, True])
def test_pico_motion_reaches_arm_commands(hardware, legacy):
    brain = Robot()
    initial = brain.joint_targets()
    driver = BoosterRobot(joint_limits=brain.joint_limits())
    for joint, motor in booster.JOINT_TO_MOTOR.items():
        hardware.state.motor_state_parallel[motor].q = initial[joint]
    if legacy:
        hardware.client.UpperBodyCustomControl.side_effect = legacy_takeover
    driver.connect()
    try:
        driver.send_joint_targets(initial)
        source = PicoSource(brain.targets())
        hand = {"pos": [0, 0, 0], "quat_xyzw": [0, 0, 0, 1], "grip": True, "trigger": 0}
        source.ingest({"left": hand})
        source.get_targets(0)  # grip edge anchors without moving
        hand["pos"] = [0, 0, -0.08]  # WebXR forward → robot +x
        for tick in range(60):
            hardware.clock.now = 2.1 + tick * 0.02
            hardware.subscriber.receive(hardware.state)
            source.ingest({"left": hand})
            brain.set_targets(source.get_targets(tick * 0.02))
            ik.step(brain, 0.02)
            driver.send_joint_targets(brain.joint_targets())
            command = hardware.publisher.Write.call_args.args[0]
            for joint, motor in booster.JOINT_TO_MOTOR.items():
                assert command.motor_cmd[motor].q == pytest.approx(brain.joint_targets()[joint])
                if legacy:
                    assert command.motor_cmd[motor].weight == booster.WEIGHT_MAX
                else:
                    assert command.motor_cmd[motor].mode == booster_commands.POSITION_MODE
                hardware.state.motor_state_parallel[motor].q = command.motor_cmd[motor].q
            for motor in set(range(booster.MOTOR_COUNT)) - set(booster.JOINT_TO_MOTOR.values()):
                assert command.motor_cmd[motor].kp == command.motor_cmd[motor].kd == 0
                assert command.motor_cmd[motor].weight == 0
        assert any(abs(brain.joint_targets()[j] - initial[j]) > 0.01
                   for j in K1.arms[0].joint_names)
        frozen = source.get_targets(0).left.pos.copy()
        hand.update(grip=False, pos=[5, 5, 5])
        source.ingest({"left": hand})
        np.testing.assert_allclose(source.get_targets(0).left.pos, frozen)
    finally:
        driver.disconnect()
    assert all(m.weight == 0 for m in hardware.publisher.Write.call_args.args[0].motor_cmd)
    hardware.subscriber.CloseChannel.assert_called_once()


def test_no_response_is_an_error_and_handback_still_sends_zero(hardware):
    hardware.client.UpperBodyCustomControl.side_effect = legacy_takeover
    driver = BoosterRobot()
    driver.connect()
    target = {"left_elbow_yaw_joint": 0.4}
    driver.send_joint_targets(target)
    hardware.clock.now = 2.1
    hardware.subscriber.receive(hardware.state)
    driver.send_joint_targets(target)
    hardware.clock.now = 5.2
    hardware.subscriber.receive(hardware.state)
    with pytest.raises(RuntimeError, match="no arm response: motor 5"):
        driver.send_joint_targets(target)
    driver.disconnect()
    driver.disconnect()
    assert hardware.publisher.Write.call_args.args[0].motor_cmd[5].weight == 0
    hardware.publisher.CloseChannel.assert_called_once()
    hardware.subscriber.CloseChannel.assert_called_once()


def test_partial_blend_response_does_not_require_exact_tracking(hardware):
    driver = BoosterRobot()
    driver.connect()
    driver.send_joint_targets({"left_elbow_yaw_joint": 0.4})
    for now in (2.1, 5.2, 10.0):
        hardware.clock.now = now
        hardware.state.motor_state_parallel[5].q = 0.1
        hardware.subscriber.receive(hardware.state)
        driver.send_joint_targets({"left_elbow_yaw_joint": 0.4})
    driver.disconnect()
    assert hardware.client.UpperBodyCustomControl.call_args.args == (False,)


@pytest.mark.parametrize("fault", ["stale", "nan", "lost", "short", "write"])
def test_feedback_and_transport_faults_stop_commands(hardware, fault):
    driver = BoosterRobot()
    driver.connect()
    if fault == "stale":
        hardware.clock.now = STATE_STALE + 0.01
    elif fault == "write":
        hardware.publisher.Write.return_value = False
    else:
        if fault == "nan":
            hardware.state.motor_state_parallel[5].q = float("nan")
        elif fault == "lost":
            hardware.state.motor_state_parallel[5].lost = 1
        else:
            hardware.state.motor_state_parallel.pop()
        hardware.subscriber.receive(hardware.state)
    with pytest.raises(RuntimeError, match="stale|invalid|DDS arm-command write failed"):
        driver.send_joint_targets({"left_elbow_yaw_joint": 0.4})
    driver.disconnect()


def test_rejected_takeover_does_not_select_weight_fallback(hardware):
    hardware.client.UpperBodyCustomControl.side_effect = RuntimeError("API call failed, code = 403")
    driver = BoosterRobot()
    with pytest.raises(RuntimeError, match="403"):
        driver.connect()
    assert not driver._weight_mode
    hardware.publisher.InitChannel.assert_not_called()
    driver.disconnect()
    hardware.subscriber.CloseChannel.assert_called_once()


def test_no_takeover_or_handback_before_walking(hardware, monkeypatch):
    monkeypatch.setattr(booster, "MODE_CHECK_SECONDS", 0.0)
    hardware.client.GetMode.return_value.mode = 0
    driver = BoosterRobot()
    with pytest.raises(RuntimeError, match="not walking"):
        driver.connect()
    driver.disconnect()
    hardware.client.UpperBodyCustomControl.assert_not_called()
    hardware.publisher.InitChannel.assert_not_called()


def test_early_handback_never_increases_weight_and_closes_after_write_failure(hardware):
    hardware.client.UpperBodyCustomControl.side_effect = legacy_takeover
    driver = BoosterRobot()
    driver.connect()
    driver.send_joint_targets({"left_elbow_yaw_joint": 0.4})
    hardware.clock.now = 0.2
    hardware.subscriber.receive(hardware.state)
    driver.send_joint_targets({"left_elbow_yaw_joint": 0.4})
    last_weight = hardware.publisher.Write.call_args.args[0].motor_cmd[5].weight
    hardware.publisher.Write.reset_mock()
    hardware.publisher.Write.side_effect = [False, True]  # retry release with zero weights
    driver.disconnect()
    weights = [call.args[0].motor_cmd[5].weight for call in hardware.publisher.Write.call_args_list]
    assert all(0 <= weight <= last_weight for weight in weights)
    assert weights[-1] == 0
    hardware.publisher.CloseChannel.assert_called_once()
    hardware.subscriber.CloseChannel.assert_called_once()


@pytest.mark.parametrize("failure", ["start", "connect", "send_joint_targets", "interrupt"])
def test_main_always_cleans_up_and_ignores_repeated_ctrl_c(monkeypatch, failure):
    source, real = Mock(), Mock()
    source.get_targets.return_value = None
    if failure == "interrupt":
        real.connect.side_effect = KeyboardInterrupt
    elif failure == "start":
        source.start.side_effect = RuntimeError("startup failed")
    else:
        getattr(real, failure).side_effect = RuntimeError("robot failed")
    previous = signal.getsignal(signal.SIGINT)

    def disconnect():
        assert signal.getsignal(signal.SIGINT) == signal.SIG_IGN
        signal.raise_signal(signal.SIGINT)
        signal.raise_signal(signal.SIGINT)

    real.disconnect.side_effect = disconnect
    monkeypatch.setattr(sys, "argv", ["test-in-real"])
    monkeypatch.setattr(run_real, "make_source", lambda *args, **kwargs: source)
    monkeypatch.setattr(run_real, "make_robot", lambda *args, **kwargs: real)
    if failure == "interrupt":
        run_real.main()
    else:
        with pytest.raises(SystemExit) as error:
            run_real.main()
        assert error.value.code == 1
    real.disconnect.assert_called_once()
    source.stop.assert_called_once()
    assert signal.getsignal(signal.SIGINT) == previous


@pytest.mark.parametrize("arguments", [
    ["--robot", "unsupported"],
    ["--robot-spec", "other"],
    ["--stand"],
    ["--robot", "k1", "--source", "trajectory"],
    ["--robot", "k1", "--source", "webcam"],
    ["--robot", "k1", "--rate", "6"],
])
def test_cli_rejects_unsafe_or_unsupported_options(monkeypatch, arguments):
    make_robot = Mock()
    monkeypatch.setattr(sys, "argv", ["test-in-real", *arguments])
    monkeypatch.setattr(run_real, "make_robot", make_robot)
    with pytest.raises(SystemExit) as error:
        run_real.main()
    assert error.value.code == 2
    make_robot.assert_not_called()
