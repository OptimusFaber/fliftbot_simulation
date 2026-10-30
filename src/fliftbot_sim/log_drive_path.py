#!/usr/bin/env python3
"""Log /odom poses to drive_path.jsonl for later automatic replay.

Each line:
  {"t": <sec>, "x": m, "y": m, "yaw": rad, "vx": m/s, "wz": rad/s}

Also writes drive_path.meta.json (sample count, bounds) for sanity checks.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node

from fliftbot_sim.support.layout import default_maps_run_dir, is_legacy_recording_dir
from fliftbot_sim.support.source_detect import detect_source


def yaw_from_quat(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class DrivePathLogger(Node):
    def __init__(self):
        super().__init__('log_drive_path')
        self.declare_parameter('output_dir', '')
        self.declare_parameter('path_name', 'drive_path.jsonl')
        self.declare_parameter('min_distance_m', 0.05)
        self.declare_parameter('min_yaw_rad', 0.05)
        self.declare_parameter('max_dt_s', 0.5)
        self.declare_parameter('odom_topic', '/odom')

        out_raw = (
            self.get_parameter('output_dir').get_parameter_value().string_value
        )
        if is_legacy_recording_dir(out_raw):
            source_name = detect_source('auto')
            if source_name not in ('sim', 'real'):
                source_name = 'sim'
            out = default_maps_run_dir(source_name)
        else:
            out = Path(out_raw).expanduser().resolve()
        out.mkdir(parents=True, exist_ok=True)
        name = self.get_parameter('path_name').get_parameter_value().string_value
        self.path_file = out / name
        self.meta_file = out / 'drive_path.meta.json'
        self.min_dist = float(self.get_parameter('min_distance_m').value)
        self.min_yaw = float(self.get_parameter('min_yaw_rad').value)
        self.max_dt = float(self.get_parameter('max_dt_s').value)
        topic = self.get_parameter('odom_topic').get_parameter_value().string_value

        # Fresh file each session so replay is not polluted by old appends.
        self._fp = open(self.path_file, 'w', encoding='utf-8')
        self._last = None
        self._latest = None
        self._first = None
        self._count = 0
        self._odom_seen = False
        self.create_subscription(Odometry, topic, self._on_odom, 20)
        self.create_timer(2.0, self._watchdog)
        self.get_logger().info(f'Logging drive path → {self.path_file}')
        self.get_logger().info(
            f'Replay later: ./replay_path.sh {self.path_file}')

    def _watchdog(self):
        if not self._odom_seen:
            self.get_logger().warn(
                'No /odom yet — drive_path.jsonl empty until odometry flows '
                '(./gazebo.sh + ./build.sh).')
        elif self._count == 0:
            self.get_logger().warn(
                'Receiving /odom but no path samples yet — drive the robot.')

    def _on_odom(self, msg: Odometry):
        self._odom_seen = True
        t = float(msg.header.stamp.sec) + 1e-9 * float(msg.header.stamp.nanosec)
        x = float(msg.pose.pose.position.x)
        y = float(msg.pose.pose.position.y)
        yaw = yaw_from_quat(msg.pose.pose.orientation)
        vx = float(msg.twist.twist.linear.x)
        wz = float(msg.twist.twist.angular.z)

        record = {
            't': t,
            'x': round(x, 4),
            'y': round(y, 4),
            'yaw': round(yaw, 5),
            'vx': round(vx, 4),
            'wz': round(wz, 4),
        }
        self._latest = record

        if self._last is not None:
            dx = x - self._last['x']
            dy = y - self._last['y']
            dyaw = abs(math.atan2(
                math.sin(yaw - self._last['yaw']),
                math.cos(yaw - self._last['yaw']),
            ))
            dt = abs(t - self._last['t'])
            moved = math.hypot(dx, dy) >= self.min_dist or dyaw >= self.min_yaw
            timed = dt >= self.max_dt and (abs(vx) > 1e-3 or abs(wz) > 1e-3)
            if not moved and not timed:
                return

        self._write(record)

    def _write(self, record: dict):
        self._fp.write(json.dumps(record, separators=(',', ':')) + '\n')
        self._fp.flush()
        if self._first is None:
            self._first = record
        self._last = record
        self._count += 1
        if self._count == 1 or self._count % 50 == 0:
            self.get_logger().info(
                f'path samples={self._count} '
                f'last=({record["x"]:.2f},{record["y"]:.2f},'
                f'yaw={record["yaw"]:.2f})')

    def _write_meta(self):
        meta = {
            'path_file': str(self.path_file),
            'samples': self._count,
            'odom_seen': self._odom_seen,
            'replayable': self._count >= 2,
            'start': self._first,
            'end': self._last,
        }
        self.meta_file.write_text(
            json.dumps(meta, indent=2) + '\n', encoding='utf-8')

    def destroy_node(self):
        # Always flush the final pose so replay reaches the true end.
        if self._latest is not None and (
                self._last is None
                or self._latest.get('t') != self._last.get('t')
                or self._latest.get('x') != self._last.get('x')
                or self._latest.get('y') != self._last.get('y')
                or self._latest.get('yaw') != self._last.get('yaw')):
            self._write(self._latest)
        try:
            self._write_meta()
        except Exception:
            pass
        try:
            self._fp.close()
        except Exception:
            pass
        super().destroy_node()


def main():
    rclpy.init()
    node = DrivePathLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.get_logger().info(
            f'Saved {node._count} path samples → {node.path_file} '
            f'(replayable={node._count >= 2})')
        if node._count < 2:
            node.get_logger().error(
                'Need ≥2 path samples for ./replay_path.sh — drive longer.')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
