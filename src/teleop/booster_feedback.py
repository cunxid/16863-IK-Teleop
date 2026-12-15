"""Robot feedback → measured takeover pose and initial arm-response checks (§9).

A successful DDS write only means we published a command. Keep reading the
robot to distinguish that from arm motion, without sending a test movement.
"""

from __future__ import annotations

import math
import threading
import time
from types import ModuleType
from typing import Any

STATE_WAIT = 5.0
STATE_STALE = 0.5
RESPONSE_WAIT = 3.0
MIN_COMMAND = 0.1  # [rad] requested change from the measured takeover pose
MIN_RESPONSE = 0.01  # [rad] motion large enough to exceed encoder noise


class ArmFeedback:
    def __init__(self, sdk: ModuleType, motor_count: int, arm_motors: list[int]) -> None:
        self.motor_count = motor_count
        self.arm_motors = arm_motors
        self._lock = threading.Lock()
        self._ready = threading.Event()
        self._latest: tuple[float, dict[int, float]] | None = None
        self._error: str | None = None
        self._initial: dict[int, float] = {}
        self._demand_since: dict[int, float] = {}
        self._responded: set[int] = set()
        self._subscriber = sdk.B1LowStateSubscriber(self._receive)

    def start(self) -> dict[int, float]:
        """Subscribe and return the measured arm angles [rad], keyed by motor."""
        self._subscriber.InitChannel()
        if not self._ready.wait(STATE_WAIT):
            raise RuntimeError("no robot state after 5 s; check power/network/--iface")
        self._initial = self.read()
        return self._initial.copy()

    def _receive(self, msg: Any) -> None:
        try:
            motors = msg.motor_state_parallel
            if len(motors) != self.motor_count:
                raise ValueError(f"expected {self.motor_count} motors, got {len(motors)}")
            angles = {}
            for index in self.arm_motors:
                motor = motors[index]
                if not math.isfinite(motor.q) or motor.lost:
                    raise ValueError(f"invalid/lost feedback for arm motor {index}")
                angles[index] = float(motor.q)
            with self._lock:
                self._latest = (time.monotonic(), angles)
        except (AttributeError, TypeError, ValueError) as exc:
            with self._lock:
                self._error = f"invalid robot state: {exc}"
        finally:
            self._ready.set()

    def read(self) -> dict[int, float]:
        """Read a fresh snapshot; missing, invalid or stale feedback stops control."""
        with self._lock:
            snapshot, error = self._latest, self._error
        if error is not None:
            raise RuntimeError(error)
        if snapshot is None or time.monotonic() - snapshot[0] > STATE_STALE:
            raise RuntimeError("robot joint feedback is stale; stopping arm commands")
        return snapshot[1].copy()

    def check_response(self, setpoints: dict[int, float]) -> None:
        """Confirm initial motion per requested joint, allowing legacy blend offsets."""
        measured = self.read()
        now = time.monotonic()
        for motor, target in setpoints.items():
            if motor in self._responded:
                continue
            requested = target - self._initial[motor]
            moved = measured[motor] - self._initial[motor]
            if abs(moved) >= MIN_RESPONSE and moved * requested > 0:
                self._responded.add(motor)
            elif abs(requested) < MIN_COMMAND:
                self._demand_since.pop(motor, None)
            elif now - self._demand_since.setdefault(motor, now) >= RESPONSE_WAIT:
                raise RuntimeError(
                    f"no arm response: motor {motor}, requested change "
                    f"{requested:+.3f} rad, measured {moved:+.3f} rad. "
                    "Commands are being published, but arm control is not responding. "
                    "Check onboard arm-control firmware/configuration and SDK "
                    "compatibility with Booster; reconnecting PICO cannot grant "
                    "motor authority."
                )

    def close(self) -> None:
        subscriber, self._subscriber = self._subscriber, None
        if subscriber is not None:
            subscriber.CloseChannel()
