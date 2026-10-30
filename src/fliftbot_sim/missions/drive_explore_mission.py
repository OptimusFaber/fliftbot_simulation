#!/usr/bin/env python3
"""Explore open warehouse space using lidar gap-following + map bounds."""
from __future__ import annotations

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


def yaw_from_quat(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def ang_diff(a, b):
    return (a - b + math.pi) % (2.0 * math.pi) - math.pi


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def sector_min(msg: LaserScan | None, center: float, half: float) -> float:
    if msg is None:
        return float('inf')
    best = float('inf')
    angle = float(msg.angle_min)
    inc = float(msg.angle_increment)
    for r in msg.ranges:
        if math.isfinite(r) and msg.range_min < r < msg.range_max:
            if abs(ang_diff(angle, center)) <= half:
                best = min(best, r)
        angle += inc
    return best


def gap_heading(msg: LaserScan, window_deg: float = 18.0):
    """Angle (rad, +left) and clearance (m) of the best open gap."""
    inc = float(msg.angle_increment)
    window = max(3, int(math.radians(window_deg) / inc))
    n = len(msg.ranges)
    best_angle = 0.0
    best_clear = 0.0
    angle = float(msg.angle_min)
    for i in range(n):
        r = msg.ranges[i]
        if not (math.isfinite(r) and msg.range_min < r < msg.range_max):
            angle += inc
            continue
        lo = max(0, i - window // 2)
        hi = min(n, i + window // 2 + 1)
        vals = [
            msg.ranges[j] for j in range(lo, hi)
            if math.isfinite(msg.ranges[j])
            and msg.range_min < msg.ranges[j] < msg.range_max
        ]
        if not vals:
            angle += inc
            continue
        score = 0.65 * min(vals) + 0.35 * (sum(vals) / len(vals))
        a = float(msg.angle_min) + i * inc
        # Prefer forward-ish gaps when scores are close.
        score *= 1.0 + 0.35 * math.cos(a)
        if score > best_clear:
            best_clear = score
            best_angle = a
        angle += inc
    return best_angle, best_clear


class DriveExploreMission(Node):
    def __init__(self):
        super().__init__('drive_explore_mission')
        self.declare_parameter('duration_s', 120.0)
        self.declare_parameter('linear_speed', 0.5)
        self.declare_parameter('turn_linear_speed', 0.5)
        self.declare_parameter('max_angular_speed', 0.15)
        self.declare_parameter('stop_distance', 2.4)
        self.declare_parameter('slow_distance', 4.5)
        self.declare_parameter('critical_distance', 1.4)
        self.declare_parameter('x_min', -10.0)
        self.declare_parameter('x_max', 15.0)
        self.declare_parameter('y_min', -23.0)
        self.declare_parameter('y_max', 16.0)
        self.declare_parameter('top_topic', '/lidar_top/scan')
        self.declare_parameter('left_topic', '/lidar_left/scan')
        self.declare_parameter('right_topic', '/lidar_right/scan')

        self.duration_s = float(self.get_parameter('duration_s').value)
        self.v = float(self.get_parameter('linear_speed').value)
        self.v_turn = float(self.get_parameter('turn_linear_speed').value)
        self.w_max = float(self.get_parameter('max_angular_speed').value)
        self.stop_dist = float(self.get_parameter('stop_distance').value)
        self.slow_dist = float(self.get_parameter('slow_distance').value)
        self.crit_dist = float(self.get_parameter('critical_distance').value)
        self.x_min = float(self.get_parameter('x_min').value)
        self.x_max = float(self.get_parameter('x_max').value)
        self.y_min = float(self.get_parameter('y_min').value)
        self.y_max = float(self.get_parameter('y_max').value)

        top_t = self.get_parameter('top_topic').get_parameter_value().string_value
        left_t = self.get_parameter('left_topic').get_parameter_value().string_value
        right_t = self.get_parameter('right_topic').get_parameter_value().string_value

        self.pose = None
        self.t0 = time.time()
        self._scan_top = None
        self._scan_left = None
        self._scan_right = None

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self._odom, 10)
        self.create_subscription(LaserScan, top_t, self._on_top, 10)
        self.create_subscription(LaserScan, left_t, self._on_left, 10)
        self.create_subscription(LaserScan, right_t, self._on_right, 10)
        self.create_timer(0.05, self._tick)
        self.get_logger().info(
            f'Gap explorer: v={self.v:.2f} m/s, steering_max={self.w_max:.2f} rad, '
            f'turn_v={self.v_turn:.2f} m/s, duration={self.duration_s:.0f}s')

    def _on_top(self, msg: LaserScan):
        self._scan_top = msg

    def _on_left(self, msg: LaserScan):
        self._scan_left = msg

    def _on_right(self, msg: LaserScan):
        self._scan_right = msg

    def _odom(self, msg: Odometry):
        p = msg.pose.pose.position
        self.pose = (
            p.x, p.y,
            yaw_from_quat(msg.pose.pose.orientation),
        )

    def _boundary_heading(self) -> float:
        """World-frame escape direction converted to robot-relative heading."""
        if self.pose is None:
            return 0.0
        x, y, yaw = self.pose
        wx, wy = 0.0, 0.0
        margin = 1.0
        if x > self.x_max - margin:
            wx -= 1.0
        elif x < self.x_min + margin:
            wx += 1.0
        if y > self.y_max - margin:
            wy -= 1.0
        elif y < self.y_min + margin:
            wy += 1.0
        if wx == 0.0 and wy == 0.0:
            return 0.0
        target = math.atan2(wy, wx)
        return ang_diff(target, yaw)

    def _stop(self):
        self.cmd_pub.publish(Twist())

    def _tick(self):
        if time.time() - self.t0 >= self.duration_s:
            self._stop()
            self.get_logger().info('Patrol finished')
            raise SystemExit(0)

        if self._scan_top is None:
            self._stop()
            return

        front = sector_min(self._scan_top, 0.0, math.radians(30.0))
        side_l = sector_min(self._scan_left, 0.0, math.radians(35.0))
        side_r = sector_min(self._scan_right, 0.0, math.radians(35.0))
        gap_angle, gap_clear = gap_heading(self._scan_top)

        # Blend gap direction with map boundary (stay in open floor area).
        steer = gap_angle
        boundary = self._boundary_heading()
        if abs(boundary) > 0.01:
            steer = ang_diff(
                math.atan2(
                    0.7 * math.sin(gap_angle) + 0.3 * math.sin(boundary),
                    0.7 * math.cos(gap_angle) + 0.3 * math.cos(boundary),
                ),
                0.0,
            )

        # Side clearance — nudge away from shelves.
        if side_l < 1.2 and side_r > side_l + 0.2:
            steer = max(steer, math.radians(18.0))
        elif side_r < 1.2 and side_l > side_r + 0.2:
            steer = min(steer, -math.radians(18.0))

        cmd = Twist()
        # /cmd_vel uses the real drive interface: wheel speed + steering angle.
        cmd.angular.z = clamp(1.6 * steer, -self.w_max, self.w_max)

        if front <= self.crit_dist:
            cmd.linear.x = 0.0
            cmd.angular.z = clamp(2.2 * steer, -self.w_max, self.w_max)
        elif front <= self.stop_dist:
            cmd.linear.x = self.v_turn
        elif front <= self.slow_dist:
            t = (front - self.crit_dist) / max(self.slow_dist - self.crit_dist, 0.01)
            # Slow only because an obstacle is close.  Steering by itself must
            # not reduce the drive-wheel speed (same behaviour as the robot).
            cmd.linear.x = max(self.v_turn, self.v * t)
        else:
            cmd.linear.x = self.v

        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    node = DriveExploreMission()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node._stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
