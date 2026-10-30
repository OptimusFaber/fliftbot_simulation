#!/usr/bin/env python3
"""Compare local enc_v/enc_dgr integration with Gazebo ground truth /odom."""
from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState

from fliftbot_sim.support.robot_geometry import DRIVE_WHEEL_X_M
from .wheel_odometry_math import (
    bicycle_increment, compose, normalize_angle, relative_pose,
)


def yaw_from_quaternion(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


@dataclass(frozen=True)
class Case:
    name: str
    distance_m: float
    speed_mps: float
    steering_deg: float


CASES = (
    Case('straight_forward_5m', 5.0, 0.25, 0.0),
    Case('straight_reverse_5m', 5.0, -0.25, 0.0),
    Case('arc_left_15deg_2m', 2.0, 0.25, 15.0),
    Case('arc_right_15deg_2m', 2.0, 0.25, -15.0),
    Case('arc_left_30deg_2m', 2.0, 0.25, 30.0),
    Case('arc_right_30deg_2m', 2.0, 0.25, -30.0),
    Case('arc_left_45deg_2m', 2.0, 0.25, 45.0),
    Case('arc_right_45deg_2m', 2.0, 0.25, -45.0),
    Case('arc_left_60deg_2m', 2.0, 0.25, 60.0),
    Case('arc_right_60deg_2m', 2.0, 0.25, -60.0),
    Case('reverse_arc_left_15deg_2m', 2.0, -0.25, 15.0),
    Case('reverse_arc_right_15deg_2m', 2.0, -0.25, -15.0),
    Case('reverse_arc_left_30deg_2m', 2.0, -0.25, 30.0),
    Case('reverse_arc_right_30deg_2m', 2.0, -0.25, -30.0),
    Case('reverse_arc_left_45deg_2m', 2.0, -0.25, 45.0),
    Case('reverse_arc_right_45deg_2m', 2.0, -0.25, -45.0),
    Case('reverse_arc_left_60deg_2m', 2.0, -0.25, 60.0),
    Case('reverse_arc_right_60deg_2m', 2.0, -0.25, -60.0),
)


class WheelOdometryExperiment(Node):
    def __init__(self):
        super().__init__('wheel_odometry_experiment')
        self.declare_parameter('output_dir', '')
        self.declare_parameter('settle_s', 1.0)
        self.declare_parameter('wheelbase_m', DRIVE_WHEEL_X_M)
        output = str(self.get_parameter('output_dir').value).strip()
        if not output:
            raise ValueError('output_dir parameter is required')
        self.output_dir = Path(output).expanduser().resolve()
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.sample_path = self.output_dir / 'samples.jsonl'
        self.summary_path = self.output_dir / 'summary.json'
        self.sample_fp = self.sample_path.open('w', encoding='utf-8')
        self.settle_s = float(self.get_parameter('settle_s').value)
        self.wheelbase = float(self.get_parameter('wheelbase_m').value)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self._on_odom, 50)
        self.create_subscription(TwistStamped, '/wheel_odometry', self._on_wheel, 50)
        self.create_subscription(JointState, '/joint_state', self._on_joints, 20)
        self.create_timer(0.02, self._tick)

        self.gt_pose = None
        self.local_pose = [0.0, 0.0, 0.0]
        self.last_wheel_t = None
        self.latest_wheel = None
        self.joint_names = set()
        self.case_index = -1
        self.case_start_gt = None
        self.case_start_local = None
        self.case_distance = 0.0
        self.results = []
        self.phase = 'wait_inputs'
        self.phase_started = self._now()
        self.done = False
        self.get_logger().info(f'Writing calibration data to {self.output_dir}')

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        self.gt_pose = [float(p.x), float(p.y), yaw_from_quaternion(msg.pose.pose.orientation)]

    def _on_joints(self, msg: JointState):
        self.joint_names.update(str(name) for name in msg.name)

    def _on_wheel(self, msg: TwistStamped):
        if self.done:
            return
        stamp = float(msg.header.stamp.sec) + 1e-9 * msg.header.stamp.nanosec
        speed = float(msg.twist.linear.x)
        steering = float(msg.twist.linear.y)
        if self.last_wheel_t is not None:
            dt = stamp - self.last_wheel_t
            if 0.0 < dt <= 0.2:
                self.local_pose = compose(
                    self.local_pose,
                    bicycle_increment(speed, steering, dt, self.wheelbase),
                )
                if self.phase == 'run':
                    self.case_distance += abs(speed) * dt
        self.last_wheel_t = stamp
        self.latest_wheel = (stamp, speed, steering)
        record = {
            't': stamp,
            'case': (
                CASES[self.case_index].name
                if 0 <= self.case_index < len(CASES) else None
            ),
            'phase': self.phase,
            'enc_v': speed,
            'enc_dgr': math.degrees(steering),
            'local_pose': list(self.local_pose),
            'gt_pose': None if self.gt_pose is None else list(self.gt_pose),
        }
        self.sample_fp.write(json.dumps(record, separators=(',', ':')) + '\n')

    def _publish_case(self, case: Case | None):
        msg = Twist()
        if case is not None:
            msg.linear.x = case.speed_mps
            msg.angular.z = math.radians(case.steering_deg)
        self.cmd_pub.publish(msg)

    def _start_next_case(self):
        self.case_index += 1
        if self.case_index >= len(CASES):
            self._finish()
            return
        case = CASES[self.case_index]
        self.case_start_gt = list(self.gt_pose)
        self.case_start_local = list(self.local_pose)
        self.case_distance = 0.0
        self.phase = 'run'
        self.phase_started = self._now()
        self.get_logger().info(
            f'CASE {case.name}: distance={case.distance_m:.1f}m, '
            f'v={case.speed_mps:+.2f}m/s, steering={case.steering_deg:+.1f}deg')

    def _complete_case(self):
        case = CASES[self.case_index]
        self._publish_case(None)
        gt = relative_pose(self.case_start_gt, self.gt_pose)
        local = relative_pose(self.case_start_local, self.local_pose)
        xy_error = math.hypot(local[0] - gt[0], local[1] - gt[1])
        yaw_error = normalize_angle(local[2] - gt[2])
        self.results.append({
            'name': case.name,
            'requested_distance_m': case.distance_m,
            'command_speed_mps': case.speed_mps,
            'command_steering_deg': case.steering_deg,
            'integrated_wheel_distance_m': self.case_distance,
            'local_delta': local,
            'gt_delta': gt,
            'translation_error_m': xy_error,
            'yaw_error_deg': math.degrees(yaw_error),
            'gt_translation_m': math.hypot(gt[0], gt[1]),
        })
        self.get_logger().info(
            f'  local=({local[0]:+.3f},{local[1]:+.3f},'
            f'{math.degrees(local[2]):+.2f}deg) '
            f'GT=({gt[0]:+.3f},{gt[1]:+.3f},'
            f'{math.degrees(gt[2]):+.2f}deg) '
            f'error={xy_error:.3f}m/{math.degrees(yaw_error):+.2f}deg')
        self.phase = 'settle'
        self.phase_started = self._now()

    def _finish(self):
        self._publish_case(None)
        summary = {
            'contract': {
                'local_odometry_inputs': ['enc_v', 'enc_dgr'],
                'ground_truth_topic': '/odom',
                'ground_truth_used_for_control': False,
                'wheelbase_m': self.wheelbase,
            },
            'model_observation': {
                'joint_names': sorted(self.joint_names),
                'drive_wheel_joint_observed': 'drive_wheel_joint' in self.joint_names,
                'note': (
                    'Current SDF declares drive_wheel_joint fixed and drives the '
                    'model with VelocityControl; /wheel_odometry is controller-state '
                    'telemetry, not physical joint feedback.'),
            },
            'cases': self.results,
        }
        self.summary_path.write_text(json.dumps(summary, indent=2) + '\n', encoding='utf-8')
        self.sample_fp.flush()
        self.sample_fp.close()
        self.done = True
        self.get_logger().info(f'Experiment complete: {self.summary_path}')

    def _tick(self):
        if self.done:
            raise SystemExit(0)
        if self.gt_pose is None or self.latest_wheel is None:
            self._publish_case(None)
            return
        now = self._now()
        if self.phase == 'wait_inputs':
            self.phase = 'settle'
            self.phase_started = now
        if self.phase == 'settle':
            self._publish_case(None)
            if now - self.phase_started >= self.settle_s:
                self._start_next_case()
            return
        case = CASES[self.case_index]
        if self.case_distance >= case.distance_m:
            self._complete_case()
        else:
            self._publish_case(case)

    def destroy_node(self):
        self._publish_case(None)
        if not self.sample_fp.closed:
            self.sample_fp.close()
        return super().destroy_node()


def main():
    rclpy.init()
    node = WheelOdometryExperiment()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
