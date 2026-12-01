"""Drive the physical Gazebo steering and wheel joints.

Input  /cmd_vel  (linear.x=drive-wheel speed, angular.z=wheel angle [rad])
Output joint commands; feedback /joint_state → /wheel_odometry

This is the same bicycle update as robot_dyn_model.py: wheel speed remains
non-zero at +/-90 degrees while the rear axle has vx=0 and rotates in place.
Speed acceleration, braking and steering slew are also applied as in that
reference simulator.
"""
import math

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from fliftbot_sim.support.robot_geometry import (
    DRIVE_WHEEL_DIAMETER_M, ENCODER_SPEED_TO_BODY_SIGN,
    ROBOT_ACCELERATION_MPS2, ROBOT_BRAKE_DECELERATION_MPS2,
    ROBOT_STEERING_RATE_DEG_S,
)

from .tricycle_model import (
    WHEELBASE_M, approach_without_overshoot, update_drive_speed,
)
from .wheel_odometry_math import bicycle_increment, compose


class RearPivotCmdVel(Node):
    def __init__(self):
        super().__init__('rear_pivot_cmd_vel')
        self.declare_parameter('input_topic', '/cmd_vel')
        self.declare_parameter('measured_replay_topic', '/encoder_replay_cmd')
        self.declare_parameter('wheel_command_topic', '/drive_wheel_cmd')
        self.declare_parameter('steering_command_topic', '/drive_steering_cmd')
        self.declare_parameter('wheel_radius_m', DRIVE_WHEEL_DIAMETER_M / 2.0)
        # The SDF/model origin is already the midpoint of the rear wheels.
        self.declare_parameter('pivot_x', 0.0)
        self.declare_parameter('wheelbase_m', WHEELBASE_M)
        self.declare_parameter('acceleration_mps2', ROBOT_ACCELERATION_MPS2)
        self.declare_parameter(
            'deceleration_mps2', ROBOT_BRAKE_DECELERATION_MPS2)
        self.declare_parameter(
            'steering_rate_rad_s', math.radians(ROBOT_STEERING_RATE_DEG_S))
        self.declare_parameter('steering_start_tolerance_deg', 0.5)
        self.declare_parameter('command_timeout_s', 1.0)
        # LaunchConfiguration values ``10`` / ``20`` are parsed by ROS 2 as
        # INTEGER.  Declaring this as DOUBLE made the drive node die before it
        # could subscribe to /cmd_vel whenever --odom-rate was supplied.
        self.declare_parameter('odom_rate_hz', 20)

        inp = self.get_parameter('input_topic').value
        wheel_topic = self.get_parameter('wheel_command_topic').value
        steering_topic = self.get_parameter('steering_command_topic').value
        self.pivot_x = float(self.get_parameter('pivot_x').value)
        self.nominal_wheelbase = float(self.get_parameter('wheelbase_m').value)
        self.wheelbase = self.nominal_wheelbase
        self.wheel_radius = float(self.get_parameter('wheel_radius_m').value)
        self.acceleration = float(self.get_parameter('acceleration_mps2').value)
        self.deceleration = float(self.get_parameter('deceleration_mps2').value)
        self.steering_rate = float(self.get_parameter('steering_rate_rad_s').value)
        self.steering_start_tolerance = math.radians(float(
            self.get_parameter('steering_start_tolerance_deg').value))
        self.command_timeout = float(self.get_parameter('command_timeout_s').value)
        self.odom_rate_hz = float(self.get_parameter('odom_rate_hz').value)
        if self.odom_rate_hz not in (10.0, 20.0):
            raise ValueError(
                f'odom_rate_hz must be 10 or 20, got {self.odom_rate_hz:g}')
        self.odom_publish_period = 1.0 / self.odom_rate_hz

        self.target_speed = 0.0
        self.target_steering = 0.0
        self.speed = 0.0
        self.steering = 0.0
        now = self.get_clock().now().nanoseconds * 1e-9
        self.last_update_t = now
        self.last_command_t = now
        self.replay_until_t = -1.0

        self.wheel_cmd_pub = self.create_publisher(Float64, wheel_topic, 10)
        self.steering_cmd_pub = self.create_publisher(Float64, steering_topic, 10)
        self.wheel_odom_pub = self.create_publisher(
            TwistStamped, '/wheel_odometry', 10)
        # This is deliberately a separate topic: /wheel_odometry is retained
        # for the existing logger, while Cartographer requires nav_msgs/Odometry.
        # Its pose is integrated only from measured wheel velocity and measured
        # steering joint angle, never from Gazebo /odom or command /cmd_vel.
        self.wheel_encoder_odom_pub = self.create_publisher(
            Odometry, '/wheel_encoder_odom', 10)
        self.encoder_pose = [0.0, 0.0, 0.0]
        self.encoder_previous = None
        self.last_odom_publish_stamp = None
        self.create_subscription(Twist, inp, self._on_cmd, 10)
        self.create_subscription(
            Twist, self.get_parameter('measured_replay_topic').value,
            self._on_measured_replay, 10)
        self.create_subscription(JointState, '/joint_state', self._on_joint_state, 50)
        self.create_timer(0.02, self._update)
        self.get_logger().info(
            f'Tricycle wheel command {inp} → {wheel_topic}, {steering_topic} '
            f'(wheelbase={self.wheelbase:.3f} m, radius={self.wheel_radius:.3f} m, '
            f'odom_rate={self.odom_rate_hz:g} Hz)')

    def _on_joint_state(self, msg: JointState):
        try:
            wheel_i = msg.name.index('drive_wheel_joint')
            steering_i = msg.name.index('drive_steering_joint')
        except ValueError:
            return
        try:
            axle_slide_i = msg.name.index('rear_axle_slide_joint')
        except ValueError:
            axle_slide_i = None
        if axle_slide_i is not None and axle_slide_i < len(msg.position):
            # The rear axle translates +X relative to the body as forks rise,
            # shortening the wheelbase from the moving ICR.
            self.wheelbase = max(
                0.10, self.nominal_wheelbase - float(msg.position[axle_slide_i]))
        if wheel_i >= len(msg.velocity) or steering_i >= len(msg.position):
            return
        measured_speed = (
            float(msg.velocity[wheel_i]) * self.wheel_radius
            / ENCODER_SPEED_TO_BODY_SIGN
        )
        measured_steering = float(msg.position[steering_i])
        stamp_s = (float(msg.header.stamp.sec)
                   + float(msg.header.stamp.nanosec) * 1e-9)
        if self.encoder_previous is not None:
            prev_stamp, prev_speed, prev_steering = self.encoder_previous
            dt = stamp_s - prev_stamp
            if 0.0 < dt <= 0.5:
                delta = bicycle_increment(
                    0.5 * (prev_speed + measured_speed),
                    0.5 * (prev_steering + measured_steering),
                    dt, wheelbase=self.wheelbase,
                )
                self.encoder_pose = compose(self.encoder_pose, delta)
        self.encoder_previous = (stamp_s, measured_speed, measured_steering)

        # Gazebo can publish /joint_state at its physics rate (typically
        # 1000 Hz).  Keep integrating every measured sample, but expose the
        # encoder streams at the experiment's configured sensor rate.
        if (self.last_odom_publish_stamp is not None
                and stamp_s - self.last_odom_publish_stamp
                < self.odom_publish_period - 1e-9):
            return
        self.last_odom_publish_stamp = stamp_s

        wheel = TwistStamped()
        wheel.header = msg.header
        wheel.header.frame_id = 'base_footprint'
        wheel.twist.linear.x = measured_speed
        wheel.twist.linear.y = measured_steering
        wheel.twist.angular.z = (
            ENCODER_SPEED_TO_BODY_SIGN * measured_speed
            * math.sin(measured_steering) / self.wheelbase
        )
        self.wheel_odom_pub.publish(wheel)

        odom = Odometry()
        odom.header = msg.header
        odom.header.frame_id = 'wheel_odom'
        # Cartographer tracks base_link.  Publishing the measured encoder pose
        # directly for that frame avoids joining its map->wheel_odom tree to
        # the simulator's unrelated global odom->base_footprint tree.
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.encoder_pose[0]
        odom.pose.pose.position.y = self.encoder_pose[1]
        odom.pose.pose.orientation.z = math.sin(self.encoder_pose[2] * 0.5)
        odom.pose.pose.orientation.w = math.cos(self.encoder_pose[2] * 0.5)
        body_speed = ENCODER_SPEED_TO_BODY_SIGN * measured_speed
        odom.twist.twist.linear.x = body_speed * math.cos(measured_steering)
        odom.twist.twist.angular.z = (
            body_speed * math.sin(measured_steering) / self.wheelbase
        )
        self.wheel_encoder_odom_pub.publish(odom)

    def _on_cmd(self, msg: Twist):
        self.target_speed = float(msg.linear.x)
        self.target_steering = max(
            -math.pi / 2.0, min(math.pi / 2.0, float(msg.angular.z)))
        self.last_command_t = self.get_clock().now().nanoseconds * 1e-9

    def _on_measured_replay(self, msg: Twist):
        """Apply already measured enc_v/enc_dgr without a second rate limiter."""
        now = self.get_clock().now().nanoseconds * 1e-9
        self.target_speed = self.speed = float(msg.linear.x)
        self.target_steering = self.steering = max(
            -math.pi / 2.0, min(math.pi / 2.0, float(msg.angular.z)))
        self.last_command_t = now
        self.replay_until_t = now + 0.15

    @staticmethod
    def _approach(value, target, max_step):
        return approach_without_overshoot(value, target, max_step)

    def _update(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        dt = max(0.0, min(0.1, now - self.last_update_t))
        self.last_update_t = now
        if now - self.last_command_t > self.command_timeout:
            self.target_speed = 0.0

        direct_replay = now <= self.replay_until_t
        effective_target_speed = self.target_speed
        # When starting from rest, finish positioning the steering wheel before
        # engaging the drive.  Steering changes made while already moving are
        # applied continuously and do not reduce the wheel speed.
        if (abs(self.speed) < 0.01
                and abs(self.target_speed) > 0.0
                and abs(self.target_steering - self.steering)
                > self.steering_start_tolerance):
            effective_target_speed = 0.0

        if not direct_replay:
            self.steering = self._approach(
                self.steering, self.target_steering, self.steering_rate * dt)
            self.speed = update_drive_speed(
                self.speed, effective_target_speed, dt,
                self.acceleration, self.deceleration)

        wheel_cmd = Float64()
        wheel_cmd.data = (
            ENCODER_SPEED_TO_BODY_SIGN * self.speed / self.wheel_radius
        )
        steering_cmd = Float64()
        steering_cmd.data = self.steering
        self.wheel_cmd_pub.publish(wheel_cmd)
        self.steering_cmd_pub.publish(steering_cmd)


def main():
    rclpy.init()
    node = RearPivotCmdVel()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
