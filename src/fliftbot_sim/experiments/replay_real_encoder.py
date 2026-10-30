#!/usr/bin/env python3
"""Replay real enc_v/enc_dgr and record Gazebo GT plus wheel feedback."""
from __future__ import annotations

import json, math
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node


def stamp_sec(stamp):
    return float(stamp.sec) + 1e-9 * float(stamp.nanosec)


def yaw_from_quat(q):
    return math.atan2(2.0*(q.w*q.z+q.x*q.y), 1.0-2.0*(q.y*q.y+q.z*q.z))


class RealEncoderReplay(Node):
    def __init__(self):
        super().__init__('replay_real_encoder')
        self.declare_parameter('encoder_file', '')
        self.declare_parameter('output_file', '/tmp/fliftbot_encoder_replay.jsonl')
        self.declare_parameter('stationary_test_s', 7.0)
        self.declare_parameter('actuator_lookahead_s', 0.20)
        self.declare_parameter('speed_sign', 1.0)
        source = Path(str(self.get_parameter('encoder_file').value))
        if not source.is_file():
            raise SystemExit(f'encoder_file not found: {source}')
        self.samples = [json.loads(line) for line in source.read_text().splitlines() if line.strip()]
        self.samples.sort(key=lambda x: float(x['enc_unix']))
        self.source_t0 = float(self.samples[0]['enc_unix'])
        self.duration = float(self.samples[-1]['enc_unix']) - self.source_t0
        output = Path(str(self.get_parameter('output_file').value))
        output.parent.mkdir(parents=True, exist_ok=True)
        self.fp = output.open('w', encoding='utf-8')
        self.stationary_s = float(self.get_parameter('stationary_test_s').value)
        self.lookahead_s = float(self.get_parameter('actuator_lookahead_s').value)
        self.speed_sign = float(self.get_parameter('speed_sign').value)
        self.started_at = None; self.index = 0; self.command_index = 0
        self.latest_odom = None; self.latest_wheel = None
        self.pub = self.create_publisher(Twist, '/encoder_replay_cmd', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 50)
        self.create_subscription(TwistStamped, '/wheel_odometry', self.on_wheel, 50)
        self.create_timer(0.02, self.tick)
        self.get_logger().info(
            f'Loaded {len(self.samples)} encoder samples, duration={self.duration:.1f}s; '
            f'stationary steering test={self.stationary_s:.1f}s; '
            f'speed_sign={self.speed_sign:g}; '
            f'actuator lookahead={self.lookahead_s:.2f}s; output={output}')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, msg):
        self.latest_odom = {
            'stamp': stamp_sec(msg.header.stamp), 'x': float(msg.pose.pose.position.x),
            'y': float(msg.pose.pose.position.y), 'yaw': yaw_from_quat(msg.pose.pose.orientation),
            'vx': float(msg.twist.twist.linear.x), 'wz': float(msg.twist.twist.angular.z),
        }

    def on_wheel(self, msg):
        self.latest_wheel = {
            'stamp': stamp_sec(msg.header.stamp), 'enc_v': float(msg.twist.linear.x),
            'enc_dgr': math.degrees(float(msg.twist.linear.y)),
        }

    def publish(self, speed, steer_deg):
        msg = Twist(); msg.linear.x = float(speed); msg.angular.z = math.radians(float(steer_deg))
        self.pub.publish(msg)

    def tick(self):
        now = self.now()
        if self.started_at is None:
            if self.latest_odom is None or self.latest_wheel is None:
                return
            self.started_at = now
        elapsed = now - self.started_at
        if elapsed < self.stationary_s:
            phase = int(elapsed // 2.0)
            steering = (60.0, -60.0, 0.0, 0.0)[min(phase, 3)]
            self.publish(0.0, steering)
            source = {'enc_v': 0.0, 'enc_dgr': steering, 'enc_unix': None}
            command = source
            replay_t = -self.stationary_s + elapsed
        else:
            replay_t = elapsed - self.stationary_s
            while (self.index + 1 < len(self.samples)
                   and float(self.samples[self.index + 1]['enc_unix']) - self.source_t0 <= replay_t):
                self.index += 1
            source = self.samples[self.index]
            command_t = replay_t + self.lookahead_s
            while (self.command_index + 1 < len(self.samples)
                   and float(self.samples[self.command_index + 1]['enc_unix']) - self.source_t0 <= command_t):
                self.command_index += 1
            command = self.samples[self.command_index]
            self.publish(self.speed_sign * float(command['enc_v']), command['enc_dgr'])
        record = {'sim_t': now, 'replay_t': replay_t, 'source': {
            'enc_unix': source.get('enc_unix'), 'enc_v': float(source['enc_v']),
            'enc_dgr': float(source['enc_dgr'])}, 'command': {
            'enc_unix': command.get('enc_unix'), 'enc_v': float(command['enc_v']),
            'enc_dgr': float(command['enc_dgr'])}, 'odom': self.latest_odom,
            'wheel': self.latest_wheel}
        self.fp.write(json.dumps(record, separators=(',', ':')) + '\n')
        if self.index % 1000 == 0:
            self.fp.flush()
        if replay_t >= self.duration + 1.0:
            self.publish(0.0, float(source['enc_dgr']))
            self.fp.flush(); self.fp.close()
            self.get_logger().info('Replay complete')
            raise SystemExit(0)


def main():
    rclpy.init(); node = RealEncoderReplay()
    try: rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit): pass
    finally:
        try: node.publish(0.0, 0.0)
        except Exception: pass
        try:
            if not node.fp.closed: node.fp.close()
        except Exception: pass
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__': main()
