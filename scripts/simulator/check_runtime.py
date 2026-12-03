#!/usr/bin/env python3
"""Require fresh messages from the complete simulation sensor/control graph."""
import argparse
import math
import os
from pathlib import Path
import time


def wait_for_topics(timeout=60.0, processes=(), upper_profile=None):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Image, LaserScan
    from geometry_msgs.msg import TwistStamped

    profile = upper_profile or os.environ.get('SIM_LIDAR')
    if profile is None:
        root = Path(__file__).resolve().parents[2]
        data_root = Path(os.environ.get('ROS_DATA_ROOT', root.parent / 'ros-data'))
        state = data_root / '.runtime' / 'simulation.env'
        if state.is_file():
            for row in state.read_text(encoding='utf-8').splitlines():
                if row.startswith('SIM_LIDAR='):
                    profile = row.partition('=')[2].strip()
                    break
    profile = str(profile or 'rplidar_old').lower()
    has_upper = profile not in ('none', 'no_top', 'no_upper', 'without')
    topics = {
        '/clock': Clock,
        '/odom': Odometry,
        '/lidar_left/scan': LaserScan,
        '/lidar_right/scan': LaserScan,
        '/camera_up/image': Image,
        '/wheel_odometry': TwistStamped,
        '/wheel_encoder_odom': Odometry,
    }
    if has_upper:
        topics['/lidar_top/scan'] = LaserScan
    stamps = {name: set() for name in topics}
    usable_scans = set()

    def received(name, msg):
        if isinstance(msg, LaserScan):
            if any(math.isfinite(value) and msg.range_min + 1e-4 < value < msg.range_max
                   for value in msg.ranges):
                usable_scans.add(name)
        stamp = msg.clock if name == '/clock' else msg.header.stamp
        stamps[name].add((stamp.sec, stamp.nanosec))
        # Two distinct simulation timestamps prove that time is advancing.
        if len(stamps[name]) > 2:
            stamps[name].pop()

    rclpy.init()
    node = rclpy.create_node('fliftbot_sim_readiness')
    subscriptions = [node.create_subscription(
        kind, name, lambda msg, name=name: received(name, msg), qos_profile_sensor_data,
    ) for name, kind in topics.items()]
    try:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            for name, process in processes:
                if process.poll() is not None:
                    raise RuntimeError(f'{name} exited with status {process.returncode}')
            rclpy.spin_once(node, timeout_sec=0.2)
            if (all(len(values) >= 2 for values in stamps.values())
                    and all(name in usable_scans for name, kind in topics.items()
                            if kind is LaserScan)):
                print('READY: ' + ', '.join(topics), flush=True)
                return
        missing = [name for name, values in stamps.items() if len(values) < 2]
        missing.extend(name + ' (no usable ranges; check GPU render engine)'
                       for name, kind in topics.items()
                       if kind is LaserScan and name not in usable_scans)
        raise RuntimeError('No advancing data on: ' + ', '.join(missing))
    finally:
        for subscription in subscriptions:
            node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--timeout', type=float, default=30.0)
    parser.add_argument('--upper-profile', default=os.environ.get('SIM_LIDAR', 'rplidar_old'))
    args = parser.parse_args()
    try:
        wait_for_topics(args.timeout, upper_profile=args.upper_profile)
    except (RuntimeError, KeyboardInterrupt) as exc:
        parser.exit(1, f'{exc}\n')
