"""Couple the fork lift to the longitudinal rear-axle/body slide."""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64


class ForkLiftCoupler(Node):
    """Map 0..6 cm fork travel to 0..7 cm rear-axle travel."""

    def __init__(self):
        super().__init__('fork_lift_coupler')
        self.declare_parameter('fork_command_topic', '/flifltbot/fork_height/command')
        self.declare_parameter('fork_state_topic', '/flifltbot/fork_height/state')
        self.declare_parameter('fork_joint_topic', '/model/flifltbot/fork_cmd')
        self.declare_parameter('axle_joint_topic', '/model/flifltbot/rear_axle_cmd')
        self.declare_parameter('max_fork_lift_m', 0.06)
        self.declare_parameter('max_axle_shift_m', 0.07)
        self.max_fork_lift = float(self.get_parameter('max_fork_lift_m').value)
        self.max_axle_shift = float(self.get_parameter('max_axle_shift_m').value)
        self.fork_pub = self.create_publisher(
            Float64, self.get_parameter('fork_joint_topic').value, 10)
        self.axle_pub = self.create_publisher(
            Float64, self.get_parameter('axle_joint_topic').value, 10)
        self.state_pub = self.create_publisher(
            Float64, self.get_parameter('fork_state_topic').value, 10)
        self.create_subscription(
            Float64, self.get_parameter('fork_command_topic').value,
            self._on_command, 10)
        self.create_subscription(JointState, '/joint_state', self._on_joint_state, 20)

    def _on_command(self, msg):
        height = max(0.0, min(self.max_fork_lift, float(msg.data)))
        # Rear wheels and their reference frame travel +X relative to the fixed
        # body by 7 cm as the forks rise by 6 cm.
        ratio = height / self.max_fork_lift if self.max_fork_lift else 0.0
        fork_cmd = Float64(data=height)
        axle_cmd = Float64(data=ratio * self.max_axle_shift)
        self.fork_pub.publish(fork_cmd)
        self.axle_pub.publish(axle_cmd)

    def _on_joint_state(self, msg):
        try:
            index = msg.name.index('fork_lift_joint')
        except ValueError:
            return
        if index < len(msg.position):
            self.state_pub.publish(Float64(data=float(msg.position[index])))


def main():
    rclpy.init()
    node = ForkLiftCoupler()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
