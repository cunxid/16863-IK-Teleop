"""IK joint targets → K1 arm commands; the onboard controller keeps balance (§9).

Connect only in walking mode. Blend from measured angles, clamp joint limits,
and stop on stale feedback or missing initial arm response. Older firmware
may use the vendor's weight blend (cap 0.5) when the takeover RPC returns 400.
Disconnect returns arm control without switching a standing robot to damping.
"""

from __future__ import annotations

import time
from typing import Any, Callable

from teleop.booster_commands import (
    JOINT_TO_MOTOR, MOTOR_COUNT, WEIGHT_MAX,
    arm_setpoints, handback_weights, pack_arm_command,
)
from teleop.booster_feedback import ArmFeedback
from teleop.real_robot import RealRobot

BLEND_SECONDS = 2.0  # soft-start: measured pose → commanded pose
HANDBACK_SECONDS = 1.0  # weight fallback: fade our authority out on disconnect

# RPC timeouts (code 100) are transient — the first call after Init races DDS
# discovery. Booster's own arm controller retries exactly this code, 5 × 1 s.
RPC_RETRIES = 5
RPC_RETRY_DELAY = 1.0
PREPARE_SECONDS = 8.0  # generous wait for the stand-up to finish
WALK_SETTLE_SECONDS = 2.0  # let the balance controller settle before takeover
MODE_CHECK_SECONDS = 5.0  # how long to wait for the robot to report kWalking


class BoosterRobot(RealRobot):
    """Borrow the eight K1 arm motors while its controller balances the legs.

    ``stand=True`` requests prepare then walking mode before arm takeover.
    Otherwise the robot must already be standing in walking mode.
    """

    def __init__(
        self,
        joint_limits: dict[str, tuple[float, float]] | None = None,
        stand: bool = False,
        iface: str = "",
    ) -> None:
        self.joint_limits = dict(joint_limits or {})
        self.stand = stand
        self.iface = iface  # network interface to the robot; "" lets DDS pick
        self._sdk = None  # the lazily imported booster_robotics_sdk_python
        self._client = None
        self._publisher = None
        self._feedback: ArmFeedback | None = None
        self._q_start: dict[str, float] = {}  # measured arm pose at takeover
        self._t_first: float | None = None  # when the first command went out
        self._weight_mode = False  # old firmware: blend via weights, no RPC
        self._takeover_requested = False
        self._last_weight = 0.0
        self._last_setpoints: dict[int, float] = {}  # held during hand-back

    def connect(self) -> None:
        try:
            import booster_robotics_sdk_python as sdk
        except ImportError as exc:
            raise RuntimeError(
                "Booster SDK not installed — it is the optional hardware "
                "extra:  uv sync --extra real   (Linux only; see lesson §9)"
            ) from exc
        self._sdk = sdk
        sdk.ChannelFactory.Instance().Init(0, self.iface)  # Fast DDS over LAN
        self._client = sdk.B1LocoClient()
        self._client.Init()
        if self.stand:
            self._stand_up()
        self._require_walking()
        self._feedback = ArmFeedback(sdk, MOTOR_COUNT, list(JOINT_TO_MOTOR.values()))
        measured = self._feedback.start()
        self._q_start = {name: measured[motor] for name, motor in JOINT_TO_MOTOR.items()}
        print(f"[k1] taking over the arms (legs keep balancing on their own)")
        self._takeover_requested = True
        try:
            self._rpc(lambda: self._client.UpperBodyCustomControl(True),
                      "arm takeover")
        except RuntimeError as exc:
            if "code = 400" not in str(exc):
                raise
            self._weight_mode = True
            print(f"[k1] firmware rejected UpperBodyCustomControl ({exc})")
            print(f"[k1] falling back to weight blending "
                  f"(cap {WEIGHT_MAX:g}); arm response is not yet verified")
        self._publisher = sdk.B1LowCmdPublisher()
        self._publisher.InitChannel()

    def _rpc(self, call: Callable[[], Any], description: str) -> Any:
        """Call an SDK RPC, retrying timeouts the way Booster's own code does.

        ``code = 100`` means the robot never answered within 1 s — usually the
        first RPC after ``Init`` racing DDS discovery, so a retry succeeds.
        Any other code is an *answer* from the firmware; it is not retried,
        the caller decides what it means (e.g. 400 = unknown API ⇒ fallback).
        """
        for attempt in range(RPC_RETRIES):
            try:
                return call()
            except RuntimeError as exc:
                if "code = 100" not in str(exc) or attempt == RPC_RETRIES - 1:
                    raise
                print(f"[k1] {description}: RPC timed out, retrying "
                      f"({attempt + 1}/{RPC_RETRIES})...")
                time.sleep(RPC_RETRY_DELAY)

    def _require_walking(self) -> None:
        """Refuse to take the arms unless the balance controller is active.

        ``GetMode`` is old enough that every firmware understands it. Without
        this check, a robot left in damping mode would accept arm commands
        while nothing balances it.
        """
        walking = int(self._sdk.RobotMode.kWalking)
        deadline = time.monotonic() + MODE_CHECK_SECONDS
        mode = int(self._rpc(self._client.GetMode, "mode check").mode)
        while mode != walking and time.monotonic() < deadline:
            time.sleep(0.2)
            mode = int(self._rpc(self._client.GetMode, "mode check").mode)
        if mode != walking:
            raise RuntimeError(
                f"robot reports mode {mode}, not walking ({walking}) — it is "
                f"not standing and balancing. Stand it up first: pass --stand, "
                f"or use Booster's remote."
            )

    def _stand_up(self) -> None:
        """Prepare pose, then the balance controller — then the robot stands."""
        mode = self._sdk.RobotMode
        print(f"[k1] standing up: prepare pose ({PREPARE_SECONDS:.0f} s)...")
        self._rpc(lambda: self._client.ChangeMode(mode.kPrepare), "prepare pose")
        time.sleep(PREPARE_SECONDS)
        print(f"[k1] standing up: switching to the balance controller...")
        self._rpc(lambda: self._client.ChangeMode(mode.kWalking), "balance controller")
        time.sleep(WALK_SETTLE_SECONDS)
        print(f"[k1] standing and balancing")

    def send_joint_targets(self, targets: dict[str, float]) -> None:
        now = time.monotonic()
        if self._t_first is None:
            self._t_first = now
        blend = min(1.0, (now - self._t_first) / BLEND_SECONDS)
        setpoints = arm_setpoints(targets, self._q_start, blend, self.joint_limits)
        if blend < 1.0:
            self._feedback.read()
        else:
            self._feedback.check_response(setpoints)
        # In weight mode the same soft-start ramp also phases in our
        # authority: weight 0 (all onboard) → the vendor cap.
        self._write_arm_command(setpoints, weight=WEIGHT_MAX * blend)

    def _write_arm_command(self, setpoints: dict[int, float], weight: float) -> None:
        """Pack one LowCmd: arm motors commanded, everything else left alone."""
        command = pack_arm_command(self._sdk, setpoints, weight, self._weight_mode)
        if not self._publisher.Write(command):
            raise RuntimeError("DDS arm-command write failed; check the robot connection")
        self._last_setpoints = setpoints
        self._last_weight = weight

    def disconnect(self) -> None:
        try:
            if self._weight_mode and self._publisher is not None and self._last_setpoints:
                try:
                    for weight in handback_weights(int(HANDBACK_SECONDS / 0.02),
                                                   self._last_weight):
                        self._write_arm_command(self._last_setpoints, weight)
                        time.sleep(0.02)
                finally:
                    self._write_arm_command(self._last_setpoints, weight=0.0)
                print(f"[k1] zero arm weights sent; onboard controller retains balance")
            elif self._takeover_requested and not self._weight_mode:
                self._rpc(lambda: self._client.UpperBodyCustomControl(False), "arm hand-back")
                print(f"[k1] arms handed back; robot keeps standing")
        except Exception as exc:
            print(f"[k1] could not hand back cleanly: {exc}")
        finally:
            self._takeover_requested = False
            self._client = None
            publisher, self._publisher = self._publisher, None
            try:
                if publisher is not None:
                    publisher.CloseChannel()
            finally:
                if self._feedback is not None:
                    self._feedback.close()
