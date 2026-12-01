#!/usr/bin/python3
"""Live lower-lidar ICP (last 10 scans) versus Gazebo /odom.

Records GT trajectory, ICP trajectory, and each original LaserScan separately.
This node is passive and never publishes to /cmd_vel.
"""
import argparse
import csv
import json
import math
import sys
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

SIM_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(SIM_ROOT / 'scripts' / 'lidar_benchmark'))
from compare import ICP, cloud, downsample, relative  # noqa: E402


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def yaw_from_quaternion(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y),
                      1 - 2 * (q.y * q.y + q.z * q.z))


class LiveICP(Node):
    def __init__(self, out: Path):
        super().__init__('lower_lidar_icp10_live')
        self.out = out
        self.gt_file = (out / 'gt_trajectory.csv').open('w', newline='', buffering=1)
        self.icp_file = (out / 'icp_trajectory.csv').open('w', newline='', buffering=1)
        self.scans_file = (out / 'lidar_scans.jsonl').open('w', buffering=1)
        self.gt_writer = csv.writer(self.gt_file)
        self.icp_writer = csv.writer(self.icp_file)
        self.gt_writer.writerow(['stamp_s', 'world_x_m', 'world_y_m', 'world_yaw_rad',
                                 'local_x_m', 'local_y_m', 'local_yaw_rad'])
        self.icp_writer.writerow(['stamp_s', 'x_m', 'y_m', 'yaw_rad', 'residual_rmse_m',
                                  'overlap', 'weak_geometry', 'gt_x_m', 'gt_y_m',
                                  'gt_yaw_rad', 'position_error_m', 'yaw_error_deg'])
        self.gt_buffer = deque(maxlen=5000)
        self.scans = {'left': deque(maxlen=20), 'right': deque(maxlen=20)}
        self.last_pair = None
        self.origin = None
        self.gt_written_through = -float('inf')
        self.matcher = ICP(10)
        self.latest = None
        self.last_print = 0.
        self.create_subscription(Odometry, '/odom', self.on_odom, 100)
        for side in ('left', 'right'):
            self.create_subscription(LaserScan, f'/lidar_{side}/scan',
                                     lambda msg, s=side: self.on_scan(s, msg), 100)
        self.create_timer(.1, self.pair_scans)

    def on_odom(self, msg):
        p = msg.pose.pose.position
        yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        t = stamp(msg)
        self.gt_buffer.append((t, p.x, p.y, yaw))
        if self.origin is not None and t >= self.origin[0] and t > self.gt_written_through:
            self.write_gt((t, p.x, p.y, yaw))

    def write_gt(self, row):
        t, x, y, yaw = row
        local = self.local_gt(t, x, y, yaw)
        self.gt_writer.writerow([f'{t:.9f}', f'{x:.6f}', f'{y:.6f}', f'{yaw:.8f}',
                                 *(f'{v:.6f}' for v in local)])
        self.gt_written_through = t

    def local_gt(self, t, x, y, yaw):
        if self.origin is None:
            return (0., 0., 0.)
        _, ox, oy, oyaw = self.origin
        c, s = math.cos(oyaw), math.sin(oyaw)
        dx, dy = x - ox, y - oy
        return (c * dx + s * dy, -s * dx + c * dy,
                math.atan2(math.sin(yaw - oyaw), math.cos(yaw - oyaw)))

    def gt_at(self, t):
        if len(self.gt_buffer) < 2:
            return None
        rows = list(self.gt_buffer)
        for a, b in zip(rows, rows[1:]):
            if a[0] <= t <= b[0]:
                u = (t - a[0]) / max(b[0] - a[0], 1e-12)
                dyaw = math.atan2(math.sin(b[3] - a[3]), math.cos(b[3] - a[3]))
                return (a[1] + u * (b[1] - a[1]), a[2] + u * (b[2] - a[2]),
                        a[3] + u * dyaw)
        return None

    def on_scan(self, side, msg):
        t = stamp(msg)
        entry = (t, msg)
        self.scans[side].append(entry)
        ranges = [float(v) if math.isfinite(v) else None for v in msg.ranges]
        self.scans_file.write(json.dumps({
            'sensor': side, 'stamp_s': t, 'frame_id': msg.header.frame_id,
            'angle_min': msg.angle_min, 'angle_max': msg.angle_max,
            'angle_increment': msg.angle_increment, 'time_increment': msg.time_increment,
            'scan_time': msg.scan_time, 'range_min': msg.range_min,
            'range_max': msg.range_max, 'ranges_m': ranges,
        }, allow_nan=False) + '\n')

    def pair_scans(self):
        left_q, right_q = self.scans['left'], self.scans['right']
        while left_q and right_q:
            lt, lm = left_q[0]
            rt, rm = right_q[0]
            if abs(lt - rt) <= .025:
                left_q.popleft(); right_q.popleft()
                t = (lt + rt) / 2
                if self.last_pair is not None and t <= self.last_pair:
                    continue
                self.last_pair = t
                truth = self.gt_at(t)
                if truth is None:
                    continue
                if self.origin is None:
                    self.origin = (t, *truth)
                    for row in self.gt_buffer:
                        if row[0] >= t:
                            self.write_gt(row)
                points = downsample(np.concatenate((cloud(self.scan_dict(lm), 'left'),
                                                    cloud(self.scan_dict(rm), 'right'))))
                pose, rmse, overlap, weak = self.matcher.step(points)
                gt_local = self.local_gt(t, *truth)
                err = np.linalg.norm(pose[:2] - np.array(gt_local[:2]))
                yaw_err = math.degrees(math.atan2(math.sin(pose[2] - gt_local[2]),
                                                  math.cos(pose[2] - gt_local[2])))
                self.icp_writer.writerow([f'{t:.9f}', *(f'{v:.6f}' for v in pose),
                                          f'{rmse:.6f}', f'{overlap:.4f}', int(weak),
                                          *(f'{v:.6f}' for v in gt_local),
                                          f'{err:.6f}', f'{yaw_err:.4f}'])
                self.latest = (t, pose, gt_local, rmse, overlap, weak, err, yaw_err)
            elif lt < rt:
                left_q.popleft()
            else:
                right_q.popleft()

    @staticmethod
    def scan_dict(msg):
        return {'ranges': [float(v) if math.isfinite(v) else None for v in msg.ranges],
                'angle_min': msg.angle_min, 'angle_max': msg.angle_max}

    def display(self):
        if self.latest is None:
            return
        t, p, g, rmse, overlap, weak, err, yaw_err = self.latest
        if time.monotonic() - self.last_print < .5:
            return
        self.last_print = time.monotonic()
        print('\033[2J\033[H' +
              'GT /odom слева | ICP по последним 10 объединённым сканам справа\n' +
              f'Время скана: {t:.3f} с  Условие геометрии слабое: {weak}\n' +
              f'GT:  X={g[0]:+8.3f} м  Y={g[1]:+8.3f} м  yaw={math.degrees(g[2]):+7.2f}°\n' +
              f'ICP: X={p[0]:+8.3f} м  Y={p[1]:+8.3f} м  yaw={math.degrees(p[2]):+7.2f}°\n' +
              f'Ошибка позиции={err:.3f} м  yaw={yaw_err:+.2f}°  '
              f'RMSE={rmse:.3f} м  overlap={overlap:.2f}\n' +
              f'Файлы: {self.out}\nCtrl+C — завершить; узел пассивный, /cmd_vel не публикует.\n',
              end='', flush=True)

    def close(self):
        for f in (self.gt_file, self.icp_file, self.scans_file):
            f.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=None,
                        help='directory for CSV/JSONL outputs; default creates timestamped folder')
    args = parser.parse_args()
    out = args.output or Path('/home/optimus/ros-projects/ros-data/results/sim') / \
        f'lower_lidar_icp10_{datetime.now().strftime("%Y%m%d_%H%M%S")}'
    out.mkdir(parents=True, exist_ok=False)
    rclpy.init()
    node = LiveICP(out)
    node.create_timer(.1, node.display)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    print(f'\nЗапись сохранена: {out}', flush=True)


if __name__ == '__main__':
    main()
