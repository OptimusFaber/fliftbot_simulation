#!/usr/bin/env python3
"""Passive side-by-side comparison of /odom and the fused lower-LiDAR matcher.

This node never publishes to /cmd_vel. Run it in its own terminal while
teleop or another navigation node drives the simulator.
"""

from __future__ import annotations

import argparse
import csv
import math
import os
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


WORKSPACE = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(WORKSPACE / 'fliftbot_data_collect'))
from live_mapping import LiveState, RoughLidarMapper  # noqa: E402


class Comparison(Node):
    def __init__(self, output: Path, settle_seconds: float):
        super().__init__('lower_lidar_odom_comparison')
        self.started = time.monotonic()
        self.settle_seconds = settle_seconds
        self.lock = threading.Lock()
        self.latest_scans = {}
        self.last_pair = None
        self.origin = None
        self.origin_yaw = None
        self.gt = None
        self.sim_time = 0.0
        self.last_counts = (0, 0)
        self.last_plain_output = 0.0
        self.settled = False
        self.csv_handle = (output / 'comparison.csv').open('w', newline='', buffering=1)
        self.csv_writer = csv.writer(self.csv_handle)
        self.csv_writer.writerow([
            'sim_time_s', 'gt_x_m', 'gt_y_m', 'gt_yaw_deg',
            'lidar_x_m', 'lidar_y_m', 'lidar_yaw_deg',
            'error_x_m', 'error_y_m', 'error_yaw_deg',
            'match_score', 'left_points', 'right_points',
        ])

        mapper_args = SimpleNamespace(
            map_resolution=0.06, mapping_every=1,
            map_observation_range=12.0, mapping_range=10.0,
            match_points=96, search_translation=0.40,
            search_rotation_deg=12.0, min_match_score=0.12,
            max_map_cells=60000, hit_increment=3, miss_decay=2,
            display_threshold=5, evidence_cap=15,
            max_display_speed=3.0, speed_smoothing=0.25,
            lidar_offset_x=0.0, lidar_offset_y=0.0,
            map_point_stride=1, occluded_decay_every=0,
            pose_events=None,
        )
        self.state = LiveState()
        self.mapper = RoughLidarMapper(mapper_args, self.state)
        self.create_subscription(LaserScan, '/lidar_left/scan',
                                 lambda msg: self.on_scan('left', msg), 10)
        self.create_subscription(LaserScan, '/lidar_right/scan',
                                 lambda msg: self.on_scan('right', msg), 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.display_timer = self.create_timer(0.25, self.display)
        self.get_logger().info(
            f'Passive comparison; output: {output / "comparison.csv"}; '
            'this node does not publish /cmd_vel')

    @staticmethod
    def stamp(msg):
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def on_scan(self, side: str, msg: LaserScan):
        x0, y0, yaw = ((1.630, 0.370, 0.785398) if side == 'left'
                       else (1.630, -0.370, -0.785398))
        c, s = math.cos(yaw), math.sin(yaw)
        points = []
        for i, distance in enumerate(msg.ranges):
            if (not math.isfinite(distance)
                    or distance < max(msg.range_min, 0.12)
                    or distance > min(msg.range_max, 10.0)):
                continue
            angle = msg.angle_min + i * msg.angle_increment
            sx, sy = distance * math.cos(angle), distance * math.sin(angle)
            x, y = x0 + c * sx - s * sy, y0 + s * sx + c * sy
            # Ignore returns from the body and fork rails.
            if -0.8 <= x <= 1.25 and abs(y) <= 0.43:
                continue
            if 1.0 < x < 2.45 and 0.13 < abs(y) < 0.27:
                continue
            points.append((x, y))
        stamp = self.stamp(msg)
        with self.lock:
            self.latest_scans[side] = (stamp, points)
            self.last_counts = (
                len(self.latest_scans.get('left', (0, []))[1]),
                len(self.latest_scans.get('right', (0, []))[1]),
            )
            left = self.latest_scans.get('left')
            right = self.latest_scans.get('right')
            if left and right and abs(left[0] - right[0]) <= 0.15:
                pair = (left[0], right[0])
                if pair != self.last_pair:
                    self.last_pair = pair
                    fused = left[1] + right[1]
                else:
                    fused = None
            else:
                fused = None
        if fused is not None:
            self.mapper.submit(fused, max(left[0], right[0]))

    def on_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        elapsed = time.monotonic() - self.started
        if self.origin is None:
            self.origin, self.origin_yaw = (p.x, p.y), yaw
        if not self.settled and elapsed >= self.settle_seconds:
            # Ignore the few centimetres of spawn settling. Start both traces
            # from the same pose, after the initial scan has been received.
            with self.lock:
                have_both = 'left' in self.latest_scans and 'right' in self.latest_scans
            if have_both:
                self.origin, self.origin_yaw = (p.x, p.y), yaw
                self.mapper.reset()
                self.settled = True
        dx, dy = p.x - self.origin[0], p.y - self.origin[1]
        c, s = math.cos(self.origin_yaw), math.sin(self.origin_yaw)
        gt_yaw = math.degrees(math.atan2(
            math.sin(yaw - self.origin_yaw), math.cos(yaw - self.origin_yaw)))
        self.gt = (c * dx + s * dy, -s * dx + c * dy, gt_yaw)
        self.sim_time = self.stamp(msg)

    def display(self):
        if self.gt is None:
            return
        state = self.state.snapshot(include_map=False)
        lx, ly, lyaw = state['pose']
        gx, gy, gyaw = self.gt
        ex, ey = gx - lx, gy - ly
        eyaw = math.atan2(math.sin(math.radians(gyaw - lyaw)),
                          math.cos(math.radians(gyaw - lyaw)))
        eyaw = math.degrees(eyaw)
        with self.lock:
            left_count, right_count = self.last_counts
        if self.settled:
            status = 'СБОР ИДЁТ — управляй роботом через teleop'
        else:
            status = f'Стабилизация старта ({self.settle_seconds:.1f} с), не двигай робот'

        text = (
            '\033[2J\033[H'
            'Сравнение поз: GT /odom слева, объединённые нижние лидары справа\n'
            f'{status}\n\n'
            '┌────────────── GT /odom ──────────────┬──────────── LiDAR matcher ───────────┐\n'
            f'│ X: {gx:+9.3f} м                        │ X: {lx:+9.3f} м                       │\n'
            f'│ Y: {gy:+9.3f} м                        │ Y: {ly:+9.3f} м                       │\n'
            f'│ Yaw: {gyaw:+8.2f}°                       │ Yaw: {lyaw:+8.2f}°                      │\n'
            '└──────────────────────────────────────┴─────────────────────────────────────┘\n'
            f'Разница: ΔX={ex:+.3f} м  ΔY={ey:+.3f} м  ΔYaw={eyaw:+.2f}°   '
            f'score={state["match_score"]:.3f}\n'
            f'Точек в объединённом скане: left={left_count}, right={right_count}\n'
            f'CSV: {self.csv_handle.name}\n'
            'Ctrl+C — закончить; этот узел не публикует команды движения.\n'
        )
        if sys.stdout.isatty():
            print(text, end='', flush=True)
        elif time.monotonic() - self.last_plain_output >= 1.0:
            self.last_plain_output = time.monotonic()
            print(text.replace('\033[2J\033[H', ''), flush=True)
        if self.settled:
            self.csv_writer.writerow([
                f'{self.sim_time:.4f}', f'{gx:.4f}', f'{gy:.4f}', f'{gyaw:.3f}',
                f'{lx:.4f}', f'{ly:.4f}', f'{lyaw:.3f}',
                f'{ex:.4f}', f'{ey:.4f}', f'{eyaw:.3f}',
                f'{state["match_score"]:.3f}', left_count, right_count,
            ])

    def close(self):
        self.mapper.close()
        self.csv_handle.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path,
                        default=Path('/home/optimus/ros-projects/ros-data/results/sim/lower_lidar_odom_live'))
    parser.add_argument('--settle-seconds', type=float, default=3.0,
                        help='wait before setting the shared (0,0,0) origin')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)

    rclpy.init()
    node = Comparison(args.output, args.settle_seconds)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
