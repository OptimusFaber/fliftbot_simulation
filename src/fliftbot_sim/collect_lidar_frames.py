#!/usr/bin/env python3
"""Record lidar frames + encoder stream for flifltbot sensor experiments.

Fast path (same as ~/Desktop/Work/LiDAR-data):
  horizon/*.npz  — ~0° ring from /lidar_top/points (Pandar) or LaserScan (2D)
  encoder.jsonl  — every wheel-feedback sample; no global pose
  encoder_10hz.jsonl / encoder_20hz.jsonl — timestamp-based comparison streams

Optional:
  left/*.npz, right/*.npz  — dock 2D scans
  all_channels/*.npz       — full 3D cloud (save_all_channels:=true)

Mapping reads horizon/*.npz via load_horizon_npz_frame (xy/xyz/intensity/t).

Extrinsics (rotation-center frame, metres): +X head, +Y left, +Z up
  floor lidars @ z≈0.135: (1.71, ±0.385, 0.135), yaw ±45°
  up lidar @ (1.015, 0, 1.645) with forks down; real up uses config UP_LIDAR_X
"""
from __future__ import annotations

import json
import math
import time
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan, PointCloud2

from fliftbot_sim.support.sensor_geometry import CAMERA_POSE_BODY
from fliftbot_sim.support.robot_geometry import DRIVE_WHEEL_X_M
from fliftbot_sim.support.robot_geometry import (
    UP_LIDAR_X_FORKS_DOWN_M, UP_LIDAR_X_FORKS_UP_M,
)
from fliftbot_sim.support.layout import default_maps_run_dir, is_legacy_recording_dir
from fliftbot_sim.support.npz_log import (
    AsyncNpzWriter,
    cloud_as_numpy,
    enc_time_str,
    extract_horizon_from_xyz,
    point_times_from_azimuth,
    point_times_from_gazebo_layout,
    point_times_from_cloud,
    horizon_npz_arrays,
    laserscan_to_horizon,
    safe_ts_name,
)
from fliftbot_sim.support.source_detect import detect_source

SENSOR_MIN_RANGE = 0.15

# Gazebo ros_gz_bridge publishes RELIABLE. Best-effort (sensor_data) would
# silently match nothing and log zero frames.
LIDAR_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    history=HistoryPolicy.KEEP_LAST,
    depth=20,
)


def _stamp_sec(msg) -> float:
    return float(msg.header.stamp.sec) + 1e-9 * float(msg.header.stamp.nanosec)


def _scan_to_horizon(msg: LaserScan, min_keep: float = SENSOR_MIN_RANGE):
    t0 = _stamp_sec(msg)
    return laserscan_to_horizon(
        msg.ranges,
        float(msg.angle_min),
        float(msg.angle_increment),
        float(msg.range_min),
        float(msg.range_max),
        t0,
        time_increment=float(msg.time_increment or 0.0),
        scan_time=float(msg.scan_time or 0.0),
        min_keep=min_keep,
    ) + (t0,)


class LidarFrameCollector(Node):
    LEFT_POSE = CAMERA_POSE_BODY['left']
    RIGHT_POSE = CAMERA_POSE_BODY['right']
    UP_POSE = CAMERA_POSE_BODY['up']

    def __init__(self):
        super().__init__('collect_lidar_frames')

        self.declare_parameter('output_dir', '')
        self.declare_parameter('duration_s', 0.0)
        self.declare_parameter('map_cameras', ['up'])
        self.declare_parameter('left_topic', '/lidar_left/scan')
        self.declare_parameter('right_topic', '/lidar_right/scan')
        self.declare_parameter('up_topic', '/lidar_top/scan')
        self.declare_parameter('up_points_topic', '/lidar_top/points')
        self.declare_parameter('save_dock_npz', True)
        self.declare_parameter('save_all_channels', False)
        self.declare_parameter('min_range', 0.3)
        self.declare_parameter('max_range', 200.0)
        self.declare_parameter('fork_state', 'down')
        self.declare_parameter('expected_lidar_hz', 10.0)
        self.declare_parameter('sample_hz', 0.0)
        self.declare_parameter('encoder_sample_hz', 0.0)
        self.declare_parameter('odom_sample_hz', 0.0)
        self.declare_parameter('lidar_type', 'pandar')

        out = self.get_parameter('output_dir').get_parameter_value().string_value
        if is_legacy_recording_dir(out):
            source_name = detect_source('auto')
            if source_name not in ('sim', 'real'):
                source_name = 'sim'
            self.output_dir = default_maps_run_dir(source_name)
        else:
            self.output_dir = Path(out).expanduser().resolve()
        self.output_dir.mkdir(parents=True, exist_ok=True)
        # Every new recording carries the same machine-readable extrinsic
        # contract.  The suffix is deliberately ``.config`` (not lidar.json)
        # so readers never have to choose between two recording formats.
        selected_lidar = str(self.get_parameter('lidar_type').value).lower()
        lidar_profiles = {
            '2d': ('rplidar', 'RPLIDAR', {'x': 1.015, 'y': 0.0, 'z': 1.620}),
            'rplidar_old': (
                'rplidar', 'RPLIDAR', {'x': 1.015, 'y': 0.0, 'z': 1.620},
            ),
            'rplidar': (
                'rplidar', 'RPLIDAR', {'x': 1.1005, 'y': 0.3425, 'z': 1.790},
            ),
            'rplidar_box': (
                'rplidar', 'RPLIDAR', {'x': 1.1005, 'y': 0.3425, 'z': 1.790},
            ),
            'dephan': (
                'dephan_m360', 'DePHAN_M360',
                {'x': 1.376, 'y': 0.301, 'z': 2.104},
            ),
            'dephan_stick': (
                'dephan_m360', 'DePHAN_M360',
                {'x': 1.376, 'y': 0.301, 'z': 2.104},
            ),
            'pandar': (
                'pandar40p', 'Pandar40P',
                {'x': 1.015, 'y': 0.0, 'z': 1.673},
            ),
        }
        if selected_lidar not in lidar_profiles:
            raise ValueError(
                f'lidar_type must be one of {sorted(lidar_profiles)}, '
                f'got {selected_lidar!r}')
        lidar_type, lidar_sensor, lidar_position = lidar_profiles[selected_lidar]
        # PointCloud2 is only required by the simulated 3D Pandar.  The 2D
        # RPLIDAR profiles publish a LaserScan and should not produce Pandar
        # fallback warnings just because the generic points topic is silent.
        self.lidar_type = lidar_type
        self.UP_POSE = tuple(lidar_position[key] for key in ('x', 'y', 'z')) + (0.0, 0.0, 0.0)
        (self.output_dir / 'lidar.config').write_text(json.dumps({
            'format': 'lidar.config.v1', 'lidar_type': lidar_type,
            'schema': 'fliftbot.component_config.v1', 'component': 'lidar',
            'name': 'simulation_' + lidar_type, 'frame': 'rotation_axis',
            'points_frame': 'sensor', 'encoder_speed_sign': -1.0,
            'max_range_m': float(self.get_parameter('max_range').value),
            'sensor': lidar_sensor,
            'coordinate_system': {'frame': 'rotation_axis', 'units': 'm',
                                  'x': 'forward', 'y': 'left', 'z': 'up'},
            'position_m': lidar_position,
            'orientation_deg': {'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0},
            # Kept explicit even when no empirical correction is needed:
            # downstream marker projection requires this three-axis contract.
            'ray_correction_deg': {'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0},
            'source': 'simulation_robot_geometry',
        }, indent=2) + '\n', encoding='utf-8')
        from fliftbot_sim.support.robot_geometry import DRIVE_WHEEL_X_M
        (self.output_dir / 'liftbot.config').write_text(json.dumps({
            'schema': 'fliftbot.component_config.v1', 'component': 'robot',
            'name': 'simulation', 'frame': 'rotation_axis',
            'wheelbase_m': DRIVE_WHEEL_X_M, 'steering_sign': 1.0,
            'steering_offset_deg': 0.0,
        }, indent=2) + '\n', encoding='utf-8')
        self.horizon_dir = self.output_dir / 'horizon'
        self.horizon_dir.mkdir(parents=True, exist_ok=True)
        self.encoder_path = self.output_dir / 'encoder.jsonl'
        self.odom_path = self.output_dir / 'odom.json'
        # One canonical wheel stream per recording.  Downsampled encoder and
        # absolute odometry logs are derived products and belong in results/.
        self.encoder_rate_paths = {}

        self.duration_s = float(self.get_parameter('duration_s').value)
        self.map_cameras = list(self.get_parameter('map_cameras').value)
        self.save_dock = bool(self.get_parameter('save_dock_npz').value)
        self.save_all_channels = bool(self.get_parameter('save_all_channels').value)
        self.min_range = float(self.get_parameter('min_range').value)
        self.max_range = float(self.get_parameter('max_range').value)
        expected_hz = float(self.get_parameter('expected_lidar_hz').value)
        self.sample_hz = float(self.get_parameter('sample_hz').value)
        if self.sample_hz < 0.0:
            raise ValueError('sample_hz must be >= 0 (0 means every received frame)')
        self._sample_period_s = 1.0 / self.sample_hz if self.sample_hz > 0.0 else 0.0
        self._last_saved_stamp = None
        # ros_gz_bridge may redeliver old RELIABLE LaserScan messages when
        # Gazebo runs below real time.  A LiDAR frame is identified by its
        # sensor timestamp, so persist every timestamp at most once even when
        # sample_hz=0 ("every received frame").
        self._seen_horizon_stamps_ns = set()
        self._duplicate_horizon_stamps = 0
        self._cloud_scan_period_s = 1.0 / max(expected_hz, 1e-6)
        self._last_cloud_stamp = None
        self.fork_state = str(self.get_parameter('fork_state').value).lower()
        if self.fork_state not in ('down', 'up'):
            raise ValueError("fork_state must be 'down' or 'up'")

        if self.save_dock:
            (self.output_dir / 'left').mkdir(parents=True, exist_ok=True)
            (self.output_dir / 'right').mkdir(parents=True, exist_ok=True)
        if self.save_all_channels:
            (self.output_dir / 'all_channels').mkdir(parents=True, exist_ok=True)

        left_t = self.get_parameter('left_topic').get_parameter_value().string_value
        right_t = self.get_parameter('right_topic').get_parameter_value().string_value
        up_t = self.get_parameter('up_topic').get_parameter_value().string_value
        points_t = self.get_parameter('up_points_topic').get_parameter_value().string_value

        self.latest_scan = {'left': None, 'right': None, 'up': None}
        self.latest_wheel_odom = None
        self.frame_id = 0
        self.t_start = None
        self._enc_fp = open(self.encoder_path, 'w', encoding='utf-8')
        self._odom_fp = open(self.odom_path, 'w', encoding='utf-8')
        self._odom_fp.write(
            '{\n  "format": "fliftbot.sim.odom.v1",\n'
            '  "source_topic": "/odom",\n'
            '  "clock": "ROS/Gazebo simulation time",\n'
            '  "samples": [\n')
        self._enc_rate_fps = {
            rate: open(path, 'w', encoding='utf-8')
            for rate, path in self.encoder_rate_paths.items()
        }
        self._enc_rate_last = {rate: None for rate in self.encoder_rate_paths}
        self._last_encoder_stamp = None
        self.encoder_sample_hz = float(
            self.get_parameter('encoder_sample_hz').value)
        if self.encoder_sample_hz < 0.0:
            raise ValueError(
                'encoder_sample_hz must be >= 0 (0 means every received sample)')
        self._encoder_sample_period_s = (
            1.0 / self.encoder_sample_hz
            if self.encoder_sample_hz > 0.0 else 0.0
        )
        self.odom_sample_hz = float(self.get_parameter('odom_sample_hz').value)
        if self.odom_sample_hz < 0.0:
            raise ValueError(
                'odom_sample_hz must be >= 0 (0 means every received sample)')
        self._odom_sample_period_s = (
            1.0 / self.odom_sample_hz if self.odom_sample_hz > 0.0 else 0.0
        )
        self._last_odom_stamp = None
        self._odom_count = 0
        self._enc_since_flush = 0
        self._writer = AsyncNpzWriter(max_queue=64)
        self._prefer_points = False
        self._clouds_seen = 0
        self._cloud_time_source = None
        self._scans_seen = 0
        self._horizon_queued = 0
        self._horizon_dropped = 0
        self._skipped_empty = 0
        self._last_log = 0.0
        self._wall_start = time.monotonic()
        self._hz_t0 = None
        self._hz_n0 = 0

        meta = {
            'format': 'npz',
            'sensor': 'gazebo_gpu_lidar',
            'topic_scan': up_t,
            'topic_points': points_t,
            'expected_hz': expected_hz,
            'sample_hz': self.sample_hz,
            'point_time_model': {
                'stamp_reference': 'first_ray',
                'start_azimuth_rad': -math.pi,
                'direction': '+azimuth',
                'period': ('LaserScan scan_time (or time_increment × beam_count); '
                           'fallback 0.1 s'),
                'laser_scan': 'per-beam time = stamp + beam_index / N × period',
                'pointcloud': 'Pandar/Gazebo azimuth or organized-column timing',
            },
            'horizon': {
                'dir': 'horizon/',
                'format': 'npz',
                'description': (
                    '~0° elevation from PointCloud2 (Pandar 40-ch) or '
                    '2D LaserScan fallback; uncompressed npz '
                    '(xy/xyz/intensity/t/stamp/frame/channel)'
                ),
            },
            'range_filter_m': [self.min_range, self.max_range],
            'save_dock_npz': self.save_dock,
            'save_all_channels': self.save_all_channels,
            'map_cameras': self.map_cameras,
            'odometry': 'wheel_feedback_plus_separate_gazebo_ground_truth',
            'wheel_odometry_topic': '/wheel_odometry',
            'encoder_sample_hz': self.encoder_sample_hz,
            'odom_topic': '/odom',
            'odom_file': 'odom.json',
            'odom_sample_hz': self.odom_sample_hz,
            'encoder_semantics': {
                'version': 1,
                'enc_v': 'signed_drive_wheel_speed_mps',
                'enc_dgr': 'physical_steering_angle_deg',
                'body_speed_model': 'body_vx_at_wheel_direction=-enc_v',
                'yaw_model': '-enc_v*sin(enc_dgr)/wheelbase',
                'source': 'wheel_feedback_topic_not_cmd_vel',
                'streams': {
                    'encoder.jsonl': 'every unique feedback message (canonical stream)',
                },
            },
            'fork_state': self.fork_state,
            'robot_geometry_m': {
                'rotation_axis_to_drive_wheel': DRIVE_WHEEL_X_M,
                'rotation_axis_to_up_lidar': (
                    UP_LIDAR_X_FORKS_UP_M
                    if self.fork_state == 'up'
                    else UP_LIDAR_X_FORKS_DOWN_M
                ),
            },
            'note': (
                'Same npz layout as LiDAR-data/log_pandar40p_frames.py. '
                'Horizon ring is chosen by elevation ≈ 0°, not Pandar ch13 '
                '(Gazebo vertical samples are uniform).'
            ),
        }
        (self.output_dir / 'run_meta.json').write_text(
            json.dumps(meta, indent=2) + '\n', encoding='utf-8')

        self.create_subscription(LaserScan, left_t, self._on_left, LIDAR_QOS)
        self.create_subscription(LaserScan, right_t, self._on_right, LIDAR_QOS)
        self.create_subscription(LaserScan, up_t, self._on_up_scan, LIDAR_QOS)
        self.create_subscription(PointCloud2, points_t, self._on_cloud, LIDAR_QOS)
        self.create_subscription(
            TwistStamped, '/wheel_odometry', self._on_wheel_odom, 20)
        self.create_subscription(Odometry, '/odom', self._on_odom, 20)

        self.get_logger().info(
            f'Saving horizon/*.npz + encoder.jsonl to {self.output_dir}')
        self.get_logger().info(
            f'Topics: {left_t} {right_t} {up_t} {points_t}')
        self.get_logger().info(
            f'Extrinsics L={self.LEFT_POSE[:3]} R={self.RIGHT_POSE[:3]} '
            f'U={self.UP_POSE[:3]}; drop sensor range < {SENSOR_MIN_RANGE} m')
        self.create_timer(5.0, self._check_data)

    def _check_data(self):
        elapsed = time.monotonic() - self._wall_start
        if self.frame_id > 0:
            return
        missing = []
        if self.latest_scan['left'] is None:
            missing.append('left')
        if self.latest_scan['right'] is None:
            missing.append('right')
        if self._clouds_seen == 0 and self._scans_seen == 0:
            missing.append('up/points')
        if missing:
            self.get_logger().warn(
                f'No lidar frames yet after {elapsed:.0f}s '
                f'(missing: {", ".join(missing)}). '
                'Run ./gazebo.sh and ./bridges.sh.')
        elif self.lidar_type == 'pandar40p' and self._clouds_seen == 0:
            self.get_logger().warn(
                f'No {self.get_parameter("up_points_topic").value} after '
                f'{elapsed:.0f}s — falling back to LaserScan. '
                'Pandar 3D horizon needs PointCloud2 (bridges remap '
                '/lidar_top/scan/points → /lidar_top/points).')
        elif self._scans_seen > 0 and self._skipped_empty > 0:
            self.get_logger().warn(
                f'Upper LiDAR is configured as {self.lidar_type}; received '
                f'{self._scans_seen} LaserScan messages but no usable '
                f'horizon points ({self._skipped_empty} empty scans). '
                'PointCloud2/Pandar is not expected for this profile; check '
                'the LaserScan ranges and whether the sensor is occluded.')

    def _on_wheel_odom(self, msg: TwistStamped):
        self.latest_wheel_odom = msg
        self._write_encoder_feedback(msg)

    def _on_left(self, msg: LaserScan):
        self.latest_scan['left'] = msg

    def _on_right(self, msg: LaserScan):
        self.latest_scan['right'] = msg

    def _on_up_scan(self, msg: LaserScan):
        self._scans_seen += 1
        self.latest_scan['up'] = msg
        if self._prefer_points:
            return
        # Wait briefly for PointCloud2 so Pandar does not log its −25° slice.
        if (
            self.lidar_type == 'pandar40p'
            and self._clouds_seen == 0
            and (time.monotonic() - self._wall_start) < 1.5
        ):
            return
        xy, xyz, intensity, times, channel, t0 = _scan_to_horizon(msg)
        self._save_horizon(xy, xyz, intensity, times, channel, t0, source='scan')

    def _on_cloud(self, msg: PointCloud2):
        self._clouds_seen += 1
        if not self._prefer_points:
            self._prefer_points = True
            self.get_logger().info(
                f'Using PointCloud2 {msg.height}×{msg.width} for horizon '
                f'(ignoring LaserScan slice)')
        arr = cloud_as_numpy(msg)
        names = arr.dtype.names or ()
        intensity = arr['intensity'] if 'intensity' in names else None
        rings = arr['ring'] if 'ring' in names else None
        t0 = _stamp_sec(msg)
        if self._last_cloud_stamp is not None:
            measured = t0 - self._last_cloud_stamp
            if 0.01 <= measured <= 1.0:
                # Smooth scheduler jitter while still adapting to 5/10/15/20 Hz.
                self._cloud_scan_period_s = (
                    0.8 * self._cloud_scan_period_s + 0.2 * measured
                )
        self._last_cloud_stamp = t0
        cloud_times, time_source = point_times_from_cloud(arr, t0)
        usable_times = False
        if cloud_times is not None and len(cloud_times) == len(arr):
            finite = np.asarray(cloud_times)[np.isfinite(cloud_times)]
            usable_times = finite.size > 1 and float(np.ptp(finite)) > 1e-5
        if not usable_times:
            cloud_times = point_times_from_gazebo_layout(
                len(arr), int(msg.height), int(msg.width), t0,
                scan_period=self._cloud_scan_period_s,
            )
            if cloud_times is not None:
                time_source = 'gazebo_organized_column_from_first_ray'
            else:
                cloud_times = point_times_from_azimuth(
                    arr['x'], arr['y'], t0,
                    scan_period=self._cloud_scan_period_s,
                    start_azimuth=-math.pi,
                    direction=1,
                )
                time_source = 'gazebo_azimuth_from_first_ray'
        if time_source != self._cloud_time_source:
            self._cloud_time_source = time_source
            self.get_logger().info(
                f'Point time source: {time_source} '
                f'(fields={list(names)})')
        xy, xyz, inten, times, channel = extract_horizon_from_xyz(
            arr['x'], arr['y'], arr['z'],
            intensity=intensity,
            rings=rings,
            point_times=cloud_times,
            height=int(msg.height),
            width=int(msg.width),
            stamp_t=t0,
            min_range=self.min_range,
            max_range=self.max_range,
        )
        self._save_horizon(
            xy, xyz, inten, times, channel, t0, source='points', cloud=arr,
            cloud_times=cloud_times)

    def _linear_speed(self) -> float:
        """Signed drive-wheel speed (enc_v)."""
        if self.latest_wheel_odom is None:
            return 0.0
        return float(self.latest_wheel_odom.twist.linear.x)

    def _wheel_travel_dir_deg(self) -> float:
        """Physical steering angle (enc_dgr): 0 straight, +left, -right."""
        if self.latest_wheel_odom is None:
            return 0.0
        return float(math.degrees(self.latest_wheel_odom.twist.linear.y))

    def _on_odom(self, msg: Odometry):
        """Persist Gazebo ground truth independently from wheel feedback."""
        stamp = _stamp_sec(msg)
        if (
            self._odom_sample_period_s > 0.0
            and self._last_odom_stamp is not None
            and stamp - self._last_odom_stamp < self._odom_sample_period_s - 1e-9
        ):
            return
        if self._last_odom_stamp is not None and stamp <= self._last_odom_stamp:
            return
        self._last_odom_stamp = stamp
        pose = msg.pose.pose
        twist = msg.twist.twist
        q = pose.orientation
        roll = math.atan2(
            2.0 * (q.w * q.x + q.y * q.z),
            1.0 - 2.0 * (q.x * q.x + q.y * q.y),
        )
        pitch_arg = 2.0 * (q.w * q.y - q.z * q.x)
        pitch = math.asin(max(-1.0, min(1.0, pitch_arg)))
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        record = {
            'timestamp_sec': stamp,
            'frame_id': msg.header.frame_id,
            'child_frame_id': msg.child_frame_id,
            'position_m': {
                'x': float(pose.position.x),
                'y': float(pose.position.y),
                'z': float(pose.position.z),
            },
            'orientation_xyzw': {
                'x': float(q.x), 'y': float(q.y),
                'z': float(q.z), 'w': float(q.w),
            },
            'orientation_rpy_rad': {
                'roll': roll, 'pitch': pitch, 'yaw': yaw,
            },
            'linear_velocity_m_per_s': {
                'x': float(twist.linear.x),
                'y': float(twist.linear.y),
                'z': float(twist.linear.z),
            },
            'angular_velocity_rad_per_s': {
                'x': float(twist.angular.x),
                'y': float(twist.angular.y),
                'z': float(twist.angular.z),
            },
        }
        if self._odom_count:
            self._odom_fp.write(',\n')
        self._odom_fp.write('    ' + json.dumps(record, separators=(',', ':')))
        self._odom_count += 1
        if self._odom_count % 20 == 0:
            self._odom_fp.flush()

    def _write_encoder_feedback(self, msg: TwistStamped):
        """Persist one unique feedback message independently of LiDAR rate."""
        enc_unix = (
            float(msg.header.stamp.sec)
            + 1e-9 * float(msg.header.stamp.nanosec)
        )
        if (
            self._encoder_sample_period_s > 0.0
            and self._last_encoder_stamp is not None
            and enc_unix - self._last_encoder_stamp
            < self._encoder_sample_period_s - 1e-9
        ):
            return
        if self._last_encoder_stamp is not None and enc_unix <= self._last_encoder_stamp:
            return
        self._last_encoder_stamp = enc_unix
        record = {
            'enc_t': enc_time_str(enc_unix),
            'enc_unix': enc_unix,
            'enc_v': round(float(msg.twist.linear.x), 4),
            'enc_dgr': round(math.degrees(float(msg.twist.linear.y)), 3),
            'encoder_semantics_version': 1,
            'enc_available': True,
        }
        line = json.dumps(record, separators=(',', ':')) + '\n'
        self._enc_fp.write(line)
        self._enc_since_flush += 1
        if self._enc_since_flush >= 20:
            self._enc_fp.flush()
            self._enc_since_flush = 0

    def _save_dock(self, frame_id: int, safe_ts: str):
        if not self.save_dock:
            return
        for name in ('left', 'right'):
            msg = self.latest_scan.get(name)
            if msg is None:
                continue
            xy, xyz, intensity, times, channel, _t0 = _scan_to_horizon(msg)
            path = self.output_dir / name / f'{frame_id:05d}_{safe_ts}.npz'
            self._writer.submit(path, horizon_npz_arrays(
                xy, xyz, intensity, times, _t0, frame_id, channel))

    def _save_full_cloud(
        self, arr: np.ndarray, point_times: np.ndarray,
        stamp_t: float, frame_id: int, safe_ts: str,
    ):
        if not self.save_all_channels:
            return
        names = arr.dtype.names or ()
        x = np.asarray(arr['x'], dtype=np.float32)
        y = np.asarray(arr['y'], dtype=np.float32)
        z = np.asarray(arr['z'], dtype=np.float32)
        point_times = np.asarray(point_times, dtype=np.float64).reshape(-1)
        if point_times.size != x.size:
            raise ValueError('full-cloud point_times length mismatch')
        rxy = np.hypot(x, y)
        mask = (
            np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
            & (rxy >= self.min_range) & (rxy <= self.max_range)
        )
        payload = {
            'x': x[mask],
            'y': y[mask],
            'z': z[mask],
            't': point_times[mask],
            'stamp': np.asarray(stamp_t, dtype=np.float64),
            'frame': np.asarray(frame_id, dtype=np.int32),
        }
        if 'intensity' in names:
            payload['intensity'] = np.asarray(arr['intensity'][mask], dtype=np.float32)
        if 'ring' in names:
            payload['ring'] = np.asarray(arr['ring'][mask], dtype=np.uint16)
        path = self.output_dir / 'all_channels' / f'{frame_id:05d}_{safe_ts}.npz'
        self._writer.submit(path, payload)

    def _save_horizon(
        self, xy, xyz, intensity, times, channel, stamp_t,
        source: str, cloud=None, cloud_times=None,
    ):
        stamp_ns = int(round(float(stamp_t) * 1_000_000_000.0))
        if stamp_ns in self._seen_horizon_stamps_ns:
            self._duplicate_horizon_stamps += 1
            return

        if self.t_start is None:
            self.t_start = stamp_t
            self._hz_t0 = time.monotonic()
            self._hz_n0 = 0
        if self.duration_s > 0.0 and (stamp_t - self.t_start) > self.duration_s:
            self.get_logger().info('duration_s reached, shutting down')
            raise SystemExit(0)

        # Throttle only persisted lidar frames. Encoder samples continue to be
        # written on their own 10 Hz stream, so interpolation remains correct.
        if (
            self._sample_period_s > 0.0
            and self._last_saved_stamp is not None
            and stamp_t - self._last_saved_stamp < self._sample_period_s - 1e-9
        ):
            return

        n = int(np.asarray(xy).shape[0])
        if n == 0:
            self._skipped_empty += 1
            return

        self._seen_horizon_stamps_ns.add(stamp_ns)
        self.frame_id += 1
        self._last_saved_stamp = stamp_t
        ts_str = datetime.fromtimestamp(stamp_t, tz=timezone.utc).isoformat()
        safe_ts = safe_ts_name(ts_str)
        h_path = self.horizon_dir / f'{self.frame_id:05d}_{safe_ts}.npz'
        ok = self._writer.submit(
            h_path,
            horizon_npz_arrays(
                xy, xyz, intensity, times, stamp_t, self.frame_id, channel),
        )
        if ok:
            self._horizon_queued += 1
        else:
            self._horizon_dropped += 1

        self._save_dock(self.frame_id, safe_ts)
        if cloud is not None:
            self._save_full_cloud(
                cloud, cloud_times, stamp_t, self.frame_id, safe_ts)
        now = time.monotonic()
        if self.frame_id == 1 or (now - self._last_log) >= 2.0:
            self._last_log = now
            hz = 0.0
            if self._hz_t0 is not None:
                dt = now - self._hz_t0
                if dt > 0:
                    hz = (self._horizon_queued - self._hz_n0) / dt
                self._hz_t0 = now
                self._hz_n0 = self._horizon_queued
            self.get_logger().info(
                f'frame {self.frame_id}: horizon={n} ch={channel} '
                f'src={source} hz={hz:.1f} saved={self._writer._saved} '
                f'drop={self._horizon_dropped} empty={self._skipped_empty} '
                f'-> {h_path.name}')

    def close(self):
        stats = self._writer.close()
        try:
            self._enc_fp.flush()
            self._enc_fp.close()
            self._odom_fp.write('\n  ]\n}\n')
            self._odom_fp.flush()
            self._odom_fp.close()
            for handle in self._enc_rate_fps.values():
                handle.flush()
                handle.close()
        except Exception:
            pass
        summary = {
            'format': 'npz',
            'frames_received': self.frame_id,
            'horizon_frames_queued': self._horizon_queued,
            'horizon_dropped': self._horizon_dropped,
            'skipped_empty': self._skipped_empty,
            'duplicate_timestamps_skipped': self._duplicate_horizon_stamps,
            'writer_saved': stats['saved'],
            'writer_dropped': stats['dropped'],
            'writer_pending_at_stop': stats['pending'],
            'clouds_seen': self._clouds_seen,
            'scans_seen': self._scans_seen,
            'odom_samples': self._odom_count,
            'prefer_points': self._prefer_points,
        }
        try:
            (self.output_dir / 'recording_summary.json').write_text(
                json.dumps(summary, indent=2) + '\n', encoding='utf-8')
        except Exception:
            pass
        return summary


def main():
    rclpy.init()
    node = LidarFrameCollector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    except Exception as exc:
        if type(exc).__name__ != 'ExternalShutdownException':
            raise
    finally:
        summary = node.close()
        msg = (
            f"Saved horizon queued={summary['horizon_frames_queued']} "
            f"written={summary['writer_saved']} "
            f"drop={summary['horizon_dropped']} "
            f"to {node.output_dir}"
        )
        try:
            if rclpy.ok():
                node.get_logger().info(msg)
            else:
                print(msg)
        except Exception:
            print(msg)
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
