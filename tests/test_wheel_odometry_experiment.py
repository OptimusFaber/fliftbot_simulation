import math

from fliftbot_sim.experiments.wheel_odometry_math import (
    bicycle_increment,
    compose,
    relative_pose,
)
from fliftbot_sim.control.tricycle_model import update_drive_speed


def test_straight_forward_and_reverse_are_opposites():
    forward = bicycle_increment(0.25, 0.0, 4.0)
    reverse = bicycle_increment(-0.25, 0.0, 4.0)
    assert forward == [-1.0, 0.0, -0.0]
    assert reverse == [1.0, 0.0, 0.0]


def test_reverse_changes_yaw_sign_for_same_physical_steering_angle():
    forward = bicycle_increment(0.25, math.radians(30.0), 1.0)
    reverse = bicycle_increment(-0.25, math.radians(30.0), 1.0)
    assert math.isclose(forward[2], -reverse[2], rel_tol=1e-12)


def test_relative_pose_inverts_origin_transform():
    origin = [2.0, -1.0, math.radians(35.0)]
    delta = [1.2, -0.3, math.radians(20.0)]
    assert all(
        math.isclose(a, b, abs_tol=1e-12)
        for a, b in zip(relative_pose(origin, compose(origin, delta)), delta)
    )


def test_forward_braking_never_produces_reverse_speed():
    speeds = [0.25]
    for _ in range(10):
        speeds.append(update_drive_speed(speeds[-1], 0.0, 0.1, 1.0, 0.4))
    assert all(speed >= 0.0 for speed in speeds)
    assert all(a >= b for a, b in zip(speeds, speeds[1:]))
    assert speeds[-1] == 0.0


def test_reverse_braking_never_produces_forward_speed():
    speeds = [-0.25]
    for _ in range(10):
        speeds.append(update_drive_speed(speeds[-1], 0.0, 0.1, 1.0, 0.4))
    assert all(speed <= 0.0 for speed in speeds)
    assert all(abs(a) >= abs(b) for a, b in zip(speeds, speeds[1:]))
    assert speeds[-1] == 0.0


def test_direction_change_has_explicit_zero_speed_phase():
    speed = 0.03
    speed = update_drive_speed(speed, -0.25, 0.1, 1.0, 1.0)
    assert speed == 0.0
    speed = update_drive_speed(speed, -0.25, 0.1, 1.0, 1.0)
    assert speed < 0.0
