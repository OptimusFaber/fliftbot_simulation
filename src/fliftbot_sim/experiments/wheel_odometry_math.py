"""ROS-independent SE(2) math for the wheel calibration experiment."""
from __future__ import annotations

import math

from fliftbot_sim.support.robot_geometry import (
    DRIVE_WHEEL_X_M, ENCODER_SPEED_TO_BODY_SIGN,
)


def normalize_angle(value: float) -> float:
    return math.atan2(math.sin(value), math.cos(value))


def compose(pose, delta):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return [
        pose[0] + c * delta[0] - s * delta[1],
        pose[1] + s * delta[0] + c * delta[1],
        normalize_angle(pose[2] + delta[2]),
    ]


def relative_pose(origin, current):
    dx, dy = current[0] - origin[0], current[1] - origin[1]
    c, s = math.cos(origin[2]), math.sin(origin[2])
    return [
        c * dx + s * dy,
        -s * dx + c * dy,
        normalize_angle(current[2] - origin[2]),
    ]


def bicycle_increment(speed, steering, dt, wheelbase=DRIVE_WHEEL_X_M):
    """Rear-ICR motion using only enc_v and enc_dgr."""
    body_speed = ENCODER_SPEED_TO_BODY_SIGN * float(speed)
    vx = body_speed * math.cos(float(steering))
    wz = body_speed * math.sin(float(steering)) / float(wheelbase)
    theta = wz * float(dt)
    if abs(wz) < 1e-10:
        return [vx * dt, 0.0, theta]
    return [
        vx * math.sin(theta) / wz,
        vx * (1.0 - math.cos(theta)) / wz,
        theta,
    ]
