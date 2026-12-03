"""Record the simulated ceiling camera and measured drive-wheel feedback.

The node deliberately does not subscribe to /odom or /cmd_vel.  Wheel samples
come from /wheel_odometry, which the simulator controller produces from the
measured Gazebo joint velocity and steering-joint position.
"""
from __future__ import annotations

import csv
import json
import math
from pathlib import Path
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


# Gazebo camera/image and encoder-like streams may use BEST_EFFORT. A
# RELIABLE-only subscriber is incompatible with those publishers and silently
# receives zero samples. SensorDataQoS accepts both best-effort and reliable.
SENSOR_QOS = qos_profile_sensor_data


def _stamp_sec(msg) -> float:
    return float(msg.header.stamp.sec) + 1e-9 * float(msg.header.stamp.nanosec)


def _camera_from_sdf(path: Path, sensor_name: str) -> dict:
    root = ET.parse(path).getroot()
    sensor = next(
        (item for item in root.iter('sensor') if item.get('name') == sensor_name),
        None,
    )
    if sensor is None:
        raise ValueError(f'Camera sensor {sensor_name!r} not found in {path}')
    camera = sensor.find('camera')
    image = camera.find('image') if camera is not None else None
    if camera is None or image is None:
        raise ValueError(f'Incomplete camera description for {sensor_name!r}')
    pose = [float(value) for value in sensor.findtext('pose', '').split()]
    if len(pose) != 6:
        raise ValueError(f'Camera pose must contain x y z roll pitch yaw: {pose}')
    # Sensor poses are relative to their containing link.  The recording
    # contract is relative to the robot rotation axis, so include base_link's
    # translation (currently Z=+0.10 m) rather than writing the local SDF Z.
    parent_link = next(
        (link for link in root.iter('link') if sensor in list(link.iter('sensor'))),
        None,
    )
    link_pose = [float(value) for value in parent_link.findtext('pose', '').split()] if parent_link is not None else [0.0] * 6
    if len(link_pose) != 6:
        raise ValueError(f'Parent link pose must contain six values: {link_pose}')
    body_pose = pose.copy()
    body_pose[:3] = [pose[i] + link_pose[i] for i in range(3)]
    return {
        'sensor_name': sensor_name,
        'topic': '/' + sensor.findtext('topic', '').lstrip('/'),
        'frame_id': sensor.findtext('ignition_frame_id', sensor_name),
        'update_rate_hz': float(sensor.findtext('update_rate', '0')),
        'pose': pose,
        'body_pose': body_pose,
        'horizontal_fov_rad': float(camera.findtext('horizontal_fov')),
        'width': int(image.findtext('width')),
        'height': int(image.findtext('height')),
        'pixel_format': image.findtext('format', 'R8G8B8'),
        'near_clip_m': float(camera.findtext('clip/near', 'nan')),
        'far_clip_m': float(camera.findtext('clip/far', 'nan')),
        'sdf_path': str(path.resolve()),
    }


def _image_as_bgr(msg: Image) -> np.ndarray:
    channels_by_encoding = {
        'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4, 'mono8': 1,
    }
    encoding = msg.encoding.lower()
    if encoding not in channels_by_encoding:
        raise ValueError(
            f'Unsupported image encoding {msg.encoding!r}; expected '
            f'{sorted(channels_by_encoding)}')
    channels = channels_by_encoding[encoding]
    packed = int(msg.width) * channels
    raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(int(msg.height), int(msg.step))
    frame = raw[:, :packed].reshape(int(msg.height), int(msg.width), channels)
    if encoding == 'rgb8':
        return cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
    if encoding == 'rgba8':
        return cv2.cvtColor(frame, cv2.COLOR_RGBA2BGR)
    if encoding == 'bgra8':
        return cv2.cvtColor(frame, cv2.COLOR_BGRA2BGR)
    if encoding == 'mono8':
        return cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
    return np.ascontiguousarray(frame)


class CeilingCameraRecorder(Node):
    def __init__(self):
        super().__init__('ceiling_camera_recorder')
        self.declare_parameter('output_dir', '')
        self.declare_parameter('camera_hz', 10.0)
        self.declare_parameter('wheel_hz', 20.0)
        self.declare_parameter('duration_s', 0.0)
        self.declare_parameter('camera_topic', '/camera_up/image')
        self.declare_parameter('camera_sensor_name', 'camera_up')
        self.declare_parameter('video_filename', 'nav_video.mp4')

        output = str(self.get_parameter('output_dir').value)
        if not output:
            raise ValueError('output_dir is required')
        self.output_dir = Path(output).expanduser().resolve()
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.camera_hz = float(self.get_parameter('camera_hz').value)
        self.wheel_hz = float(self.get_parameter('wheel_hz').value)
        self.duration_s = float(self.get_parameter('duration_s').value)
        if self.camera_hz <= 0.0 or self.wheel_hz <= 0.0:
            raise ValueError('camera_hz and wheel_hz must be positive')
        if self.duration_s < 0.0:
            raise ValueError('duration_s must be >= 0')

        model_path = Path(get_package_share_directory('fliftbot_sim')) / (
            'simulation/models/flifltbot/model.sdf')
        sensor_name = str(self.get_parameter('camera_sensor_name').value)
        self.camera = _camera_from_sdf(model_path, sensor_name)
        if self.camera['update_rate_hz'] and self.camera_hz > self.camera['update_rate_hz']:
            raise ValueError(
                f'requested camera_hz={self.camera_hz:g} exceeds Gazebo sensor '
                f'rate {self.camera["update_rate_hz"]:g} Hz')

        topic = str(self.get_parameter('camera_topic').value)
        self.video_path = self.output_dir / str(
            self.get_parameter('video_filename').value)
        self._frame_csv_file = (self.output_dir / 'frame_timestamps.csv').open(
            'w', newline='', encoding='utf-8')
        self._frame_csv = csv.writer(self._frame_csv_file)
        self._frame_csv.writerow(['frame_index', 'time_take_img_sec'])
        self._wheel_csv_file = (self.output_dir / 'wheel_encoder_data.csv').open(
            'w', newline='', encoding='utf-8')
        self._wheel_csv = csv.writer(self._wheel_csv_file)
        self._wheel_csv.writerow([
            'timestamp_sec', 'linear_velocity_m_per_s', 'wheel_angle_rad'])

        self._video = None
        self._frame_count = 0
        self._wheel_count = 0
        self._first_stamp = None
        self._last_frame_stamp = None
        self._last_wheel_stamp = None
        self._last_flush_wall = time.monotonic()
        self._closed = False
        self._write_camera_sidecars()

        self.create_subscription(Image, topic, self._on_image, SENSOR_QOS)
        self.create_subscription(
            TwistStamped, '/wheel_odometry', self._on_wheel, SENSOR_QOS)
        self.create_timer(2.0, self._status)
        self.get_logger().info(
            f'Recording {topic} at <= {self.camera_hz:g} Hz and measured wheel '
            f'feedback at <= {self.wheel_hz:g} Hz to {self.output_dir}')

    def _write_camera_sidecars(self):
        width, height = self.camera['width'], self.camera['height']
        scale = float(max(width, height))
        focal_px = width / (2.0 * math.tan(self.camera['horizontal_fov_rad'] / 2.0))
        name = f'{width} {height} brown gazebo_sdf'
        camera_json = {
            name: {
                'projection_type': 'brown',
                'width': width,
                'height': height,
                'focal_x': focal_px / scale,
                'focal_y': focal_px / scale,
                'c_x': 0.0,
                'c_y': 0.0,
                'k1': 0.0,
                'k2': 0.0,
                'p1': 0.0,
                'p2': 0.0,
                'k3': 0.0,
            }
        }
        (self.output_dir / 'camera.json').write_text(
            json.dumps(camera_json, indent=2) + '\n', encoding='utf-8')
        x, y, z, roll, pitch, yaw = self.camera['body_pose']
        (self.output_dir / 'camera_position.txt').write_text(
            f'{x * 100:.9f} {y * 100:.9f} {z * 100:.9f}\n'
            f'{roll:.12g} {pitch:.12g} {yaw:.12g}\n',
            encoding='utf-8')
        metadata = {
            'format': 'fliftbot.sim.ceiling_camera_recording.v1',
            'clock': 'ROS/Gazebo simulation time from message header stamps',
            'video': self.video_path.name,
            'video_codec': 'mp4v',
            'requested_camera_hz': self.camera_hz,
            'requested_wheel_hz': self.wheel_hz,
            'wheel_source_topic': '/wheel_odometry',
            'wheel_source': (
                'measured drive_wheel_joint velocity and drive_steering_joint '
                'position; not /odom and not /cmd_vel'),
            'camera_source': self.camera,
            'intrinsics_source': (
                'computed from SDF image width/height/horizontal_fov; '
                'Brown distortion coefficients are zero because no distortion '
                'is configured in the Gazebo camera'),
            'camera_position_contract': (
                'line 1: body-frame x y z in centimetres; '
                'line 2: SDF roll pitch yaw in radians'),
        }
        (self.output_dir / 'recording_metadata.json').write_text(
            json.dumps(metadata, indent=2) + '\n', encoding='utf-8')

    @staticmethod
    def _due(stamp: float, previous: float | None, hz: float) -> bool:
        return previous is None or stamp - previous >= (1.0 / hz) - 1e-9

    def _track_duration(self, stamp: float):
        if self._first_stamp is None:
            self._first_stamp = stamp
        if self.duration_s > 0.0 and stamp - self._first_stamp >= self.duration_s:
            self.get_logger().info('duration_s reached, shutting down')
            # Leave the executor before shutting down the ROS context. Calling
            # shutdown inside this subscription can deadlock Humble and prevent
            # VideoWriter.release() from writing the MP4 index.
            raise SystemExit(0)

    def _on_image(self, msg: Image):
        stamp = _stamp_sec(msg)
        if not self._due(stamp, self._last_frame_stamp, self.camera_hz):
            return
        frame = _image_as_bgr(msg)
        height, width = frame.shape[:2]
        if self._video is None:
            if (width, height) != (self.camera['width'], self.camera['height']):
                raise ValueError(
                    f'image topic is {width}x{height}, SDF says '
                    f'{self.camera["width"]}x{self.camera["height"]}')
            self._video = cv2.VideoWriter(
                str(self.video_path), cv2.VideoWriter_fourcc(*'mp4v'),
                self.camera_hz, (width, height))
            if not self._video.isOpened():
                raise RuntimeError(f'Cannot open video writer: {self.video_path}')
        self._video.write(frame)
        self._frame_csv.writerow([self._frame_count, f'{stamp:.9f}'])
        self._frame_count += 1
        self._last_frame_stamp = stamp
        self._track_duration(stamp)
        self._flush_periodically()

    def _on_wheel(self, msg: TwistStamped):
        stamp = _stamp_sec(msg)
        if not self._due(stamp, self._last_wheel_stamp, self.wheel_hz):
            return
        self._wheel_csv.writerow([
            f'{stamp:.9f}', f'{float(msg.twist.linear.x):.9f}',
            f'{float(msg.twist.linear.y):.9f}'])
        self._wheel_count += 1
        self._last_wheel_stamp = stamp
        self._track_duration(stamp)
        self._flush_periodically()

    def _flush_periodically(self):
        if time.monotonic() - self._last_flush_wall >= 1.0:
            self._frame_csv_file.flush()
            self._wheel_csv_file.flush()
            self._last_flush_wall = time.monotonic()

    def _status(self):
        self.get_logger().info(
            f'recorded frames={self._frame_count}, wheel={self._wheel_count}')

    def close(self):
        if self._closed:
            return
        self._closed = True
        if self._video is not None:
            self._video.release()
        self._frame_csv_file.flush()
        self._frame_csv_file.close()
        self._wheel_csv_file.flush()
        self._wheel_csv_file.close()
        summary = {
            'video_frames': self._frame_count,
            'wheel_samples': self._wheel_count,
            'first_stamp': self._first_stamp,
            'last_frame_stamp': self._last_frame_stamp,
            'last_wheel_stamp': self._last_wheel_stamp,
        }
        (self.output_dir / 'recording_summary.json').write_text(
            json.dumps(summary, indent=2) + '\n', encoding='utf-8')


def main():
    rclpy.init()
    node = CeilingCameraRecorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    except Exception as exc:
        if type(exc).__name__ != 'ExternalShutdownException':
            raise
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
