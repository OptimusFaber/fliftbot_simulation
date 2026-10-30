"""Kinematics shared by the real-style wheel command and Gazebo."""
from __future__ import annotations

import math

from fliftbot_sim.support.robot_geometry import (
    DRIVE_WHEEL_X_M, ENCODER_SPEED_TO_BODY_SIGN,
)

WHEELBASE_M = DRIVE_WHEEL_X_M
MAX_STEERING_RAD = math.pi / 2.0


def approach_without_overshoot(value, target, max_step):
    """Move toward target by at most max_step and never cross the target."""
    step = max(0.0, float(max_step))
    value, target = float(value), float(target)
    return value + max(-step, min(step, target - value))


def update_drive_speed(current, target, dt, acceleration, deceleration):
    """Rate-limit drive speed, braking to zero before any direction change.

    A zero target is braking, never reverse.  An explicitly opposite target
    first produces exactly zero; reverse acceleration may start only on a
    later controller update.
    """
    current, target = float(current), float(target)
    dt = max(0.0, float(dt))
    acceleration = max(0.0, float(acceleration))
    deceleration = max(0.0, float(deceleration))
    if current * target < 0.0:
        return approach_without_overshoot(current, 0.0, deceleration * dt)
    accelerating = abs(target) >= abs(current) and current * target >= 0.0
    rate = acceleration if accelerating else deceleration
    return approach_without_overshoot(current, target, rate * dt)


def wheel_command_to_body(speed, steering, wheelbase=WHEELBASE_M):
    """(drive-wheel speed, wheel angle) -> rear-axle body (vx, wz)."""
    u = ENCODER_SPEED_TO_BODY_SIGN * float(speed)
    delta = max(-MAX_STEERING_RAD, min(MAX_STEERING_RAD, float(steering)))
    return u * math.cos(delta), u * math.sin(delta) / float(wheelbase)


def body_twist_to_wheel(vx, wz, wheelbase=WHEELBASE_M):
    """Rear-axle body (vx, wz) -> equivalent drive-wheel command."""
    lateral_at_wheel = float(wz) * float(wheelbase)
    if abs(vx) < 1e-12:
        speed = abs(lateral_at_wheel)
        steering = math.copysign(MAX_STEERING_RAD, wz)
    else:
        direction = 1.0 if vx > 0.0 else -1.0
        speed = direction * math.hypot(float(vx), lateral_at_wheel)
        steering = math.atan2(
            direction * lateral_at_wheel, direction * float(vx))
    return speed / ENCODER_SPEED_TO_BODY_SIGN, steering


def drive_twist_to_wheel(
    vx,
    wz,
    wheelbase=WHEELBASE_M,
    max_steer=math.radians(22.0),
    pivot_vx=0.05,
    pivot_wz=0.20,
):
    """Body twist → wheel, with a yaw-rate deadband so noise does not slap ±90°.

    Real in-place turns (this truck pivots about the rear axle) still command
    full steering.  The unused max_steer/pivot_* args are kept for callers.
    """
    del max_steer, pivot_vx, pivot_wz
    if abs(wz) < 0.04:
        wz = 0.0
    return body_twist_to_wheel(vx, wz, wheelbase)
