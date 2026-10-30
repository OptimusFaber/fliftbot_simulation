#!/usr/bin/env python3
"""Require fresh messages from the complete simulation sensor/control graph."""
import argparse
import time


def wait_for_topics(timeout=60.0, processes=()):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Image, LaserScan
    from geometry_msgs.msg import TwistStamped

    topics = {
        '/clock': Clock,
        '/odom': Odometry,
        '/lidar_top/scan': LaserScan,
        '/camera_up/image': Image,
        '/wheel_odometry': TwistStamped,
        '/wheel_encoder_odom': Odometry,
    }
    stamps = {name: set() for name in topics}

    def received(name, msg):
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
            if all(len(values) >= 2 for values in stamps.values()):
                print('READY: ' + ', '.join(topics), flush=True)
                return
        missing = [name for name, values in stamps.items() if len(values) < 2]
        raise RuntimeError('No advancing data on: ' + ', '.join(missing))
    finally:
        for subscription in subscriptions:
            node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--timeout', type=float, default=30.0)
    args = parser.parse_args()
    try:
        wait_for_topics(args.timeout)
    except (RuntimeError, KeyboardInterrupt) as exc:
        parser.exit(1, f'{exc}\n')
