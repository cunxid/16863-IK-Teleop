"""K1 joint targets → clamped, blended arm-only SDK messages (lesson §9).

This stage contains the motor layout and command math. It never connects to
hardware; booster.py owns publishing, takeover and handback.
"""

from __future__ import annotations

from types import ModuleType
from typing import Any

# Vendor joint names → K1 SDK motor indices (head 0–1, arms 2–9, legs 10–21).
JOINT_TO_MOTOR: dict[str, int] = {
    "aaleft_shoulder_pitch_joint": 2,
    "left_shoulder_roll_joint": 3,
    "left_elbow_pitch_joint": 4,
    "left_elbow_yaw_joint": 5,
    "aaright_shoulder_pitch_joint": 6,
    "right_shoulder_roll_joint": 7,
    "right_elbow_pitch_joint": 8,
    "right_elbow_yaw_joint": 9,
}
MOTOR_COUNT = 22  # Every LowCmd includes all motors; non-arm gains stay zero.

# Arm position-control gains. Booster's own arm examples use kp=60 with
# kd 1.5–3; we take the soft end. 0x0A is the SDK's position-control mode
# (set by the vendor's RPC-era code; their weight-era example leaves mode 0).
ARM_KP = 60.0
ARM_KD = 1.5
POSITION_MODE = 0x0A

# Weight fallback (old firmware): 0 = onboard controller owns the motor.
# 0.5 is the vendor example's cap — never exceed it.
WEIGHT_MAX = 0.5

def arm_setpoints(
    targets: dict[str, float],
    start: dict[str, float],
    blend: float,
    limits: dict[str, tuple[float, float]] | None = None,
) -> dict[int, float]:
    """One tick of pure math: clamp to limits, blend from the measured start.

    Returns ``{motor index: commanded angle [rad]}`` for the arm motors only.
    ``blend`` runs 0 → 1 over the first seconds: 0 holds the pose the arms
    were measured in at takeover, 1 follows ``targets`` exactly. A joint
    absent from ``targets`` is simply not commanded (the robot keeps it).
    """
    out: dict[int, float] = {}
    for name, motor in JOINT_TO_MOTOR.items():
        if name not in targets:
            continue
        q = targets[name]
        if limits and name in limits:
            lo, hi = limits[name]
            q = min(max(q, lo), hi)
        out[motor] = (1.0 - blend) * start.get(name, q) + blend * q
    return out


def handback_weights(steps: int, start_weight: float = WEIGHT_MAX) -> list[float]:
    """Fade from the last transmitted weight down to exactly 0.

    Mirror image of the take-over ramp: while these weights fade, the onboard
    controller takes the arms back as smoothly as we borrowed them.
    """
    return [start_weight * (1.0 - (i + 1) / steps) for i in range(steps)]


def pack_arm_command(
    sdk: ModuleType, setpoints: dict[int, float], weight: float, weight_mode: bool,
) -> Any:
    """Build one K1 LowCmd, leaving every non-arm motor at zero gains."""
    command = sdk.LowCmd()
    # PARALLEL matches the motor_state_parallel we read; for the arm
    # motors the two encodings are identical anyway (they differ in legs).
    command.cmd_type = sdk.LowCmdType.PARALLEL
    motors = []
    for index in range(MOTOR_COUNT):
        motor = sdk.MotorCmd()
        motor.dq = 0.0
        motor.tau = 0.0
        if index in setpoints:
            motor.q = setpoints[index]
            motor.kp = ARM_KP
            motor.kd = ARM_KD
            if weight_mode:
                motor.weight = weight  # our share; the rest stays onboard
            else:
                motor.mode = POSITION_MODE  # vendor RPC-era convention
        else:
            motor.q = 0.0  # zero gains (and weight 0) ⇒ onboard keeps it
            motor.kp = 0.0
            motor.kd = 0.0
            motor.weight = 0.0
        motors.append(motor)
    command.motor_cmd = motors
    return command
