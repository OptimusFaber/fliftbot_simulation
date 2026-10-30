"""Publish the four robot camera feeds as one labelled 2×2 ROS image."""

from __future__ import annotations

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image


CAMERAS = (
    ('UP', '/camera_up/image'),
    ('FORWARD LEFT', '/camera_forward_left/image'),
    ('FORWARD RIGHT', '/camera_forward_right/image'),
    ('FORK CENTER', '/camera_fork_center/image'),
)


class CameraMosaic(Node):
    """Keeps the newest frame from each camera and publishes a 2×2 mosaic."""

    def __init__(self) -> None:
        super().__init__('camera_mosaic')
        self._frames: dict[str, np.ndarray] = {}
        self._publisher = self.create_publisher(Image, '/camera_mosaic/image', 10)
        for label, topic in CAMERAS:
            self.create_subscription(Image, topic, lambda msg, label=label: self._receive(label, msg), 10)
        self.create_timer(0.1, self._publish)

    def _receive(self, label: str, message: Image) -> None:
        if message.height <= 0 or message.width <= 0:
            return
        channels = 1 if message.encoding == 'mono8' else 3
        expected = message.height * message.width * channels
        data = np.frombuffer(message.data, dtype=np.uint8)
        if data.size < expected:
            self.get_logger().warning(f'Ignoring malformed {label} frame')
            return
        image = data[:expected].reshape((message.height, message.width, channels))
        if channels == 1:
            image = np.repeat(image, 3, axis=2)
        if message.encoding == 'bgr8':
            image = image[:, :, ::-1]
        self._frames[label] = image

    def _publish(self) -> None:
        available = list(self._frames.values())
        if not available:
            return
        height, width = available[0].shape[:2]
        tiles = []
        for label, _ in CAMERAS:
            image = self._frames.get(label)
            if image is None:
                image = np.zeros((height, width, 3), dtype=np.uint8)
            elif image.shape[:2] != (height, width):
                image = np.resize(image, (height, width, 3))
            image = image.copy()
            cv2.rectangle(image, (0, 0), (min(width, 190), 34), (0, 0, 0), -1)
            cv2.putText(image, label, (10, 25), cv2.FONT_HERSHEY_SIMPLEX,
                        0.65, (255, 255, 255), 2, cv2.LINE_AA)
            tiles.append(image)
        mosaic = np.vstack((np.hstack(tiles[:2]), np.hstack(tiles[2:])))
        message = Image()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'base_footprint'
        message.height, message.width = mosaic.shape[:2]
        message.encoding = 'rgb8'
        message.is_bigendian = False
        message.step = message.width * 3
        message.data = mosaic.tobytes()
        self._publisher.publish(message)


def main() -> None:
    rclpy.init()
    node = CameraMosaic()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
