#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped

class OdometryToTF(Node):
    def __init__(self):
        super().__init__('odometry_to_tf')

        # Create transform broadcaster
        self.tf_broadcaster = TransformBroadcaster(self)

        # Subscribe to odometry topic
        self.odom_sub = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10)

        self.get_logger().info('Odometry to TF node started, waiting for /odom...')
        self.message_count = 0
        # Create a timer to check if we're receiving messages
        self.timer = self.create_timer(5.0, self.check_subscription)

    def odom_callback(self, msg):
        transform = TransformStamped()

        # Copy header information
        transform.header.stamp = msg.header.stamp
        transform.header.frame_id = msg.header.frame_id  # Usually 'odom'
        transform.child_frame_id = msg.child_frame_id    # Usually 'base_link'

        # Copy position
        transform.transform.translation.x = msg.pose.pose.position.x
        transform.transform.translation.y = msg.pose.pose.position.y
        transform.transform.translation.z = msg.pose.pose.position.z

        # Copy orientation
        transform.transform.rotation = msg.pose.pose.orientation

        # Broadcast the transform
        self.tf_broadcaster.sendTransform(transform)

        # Log first few messages to verify it's working
        self.message_count += 1
        if self.message_count <= 5:
            self.get_logger().info(f'Published TF: {transform.header.frame_id} -> {transform.child_frame_id} (x={transform.transform.translation.x:.2f}, y={transform.transform.translation.y:.2f})')

    def check_subscription(self):
        """Check if we're receiving odometry messages"""
        if self.message_count == 0:
            self.get_logger().warn(
                'No odometry messages received yet! '
                'Run ./gazebo.sh and ./bridges.sh (or ./build.sh).')
        else:
            self.get_logger().info(f'Receiving odometry messages: {self.message_count} messages so far')

def main():
    rclpy.init()
    node = OdometryToTF()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
