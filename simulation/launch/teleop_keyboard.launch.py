"""Keyboard teleop — prefer ./teleop.sh (needs a real TTY; do not ros2 launch)."""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='fliftbot_sim',
            executable='teleop_keyboard',
            name='teleop_keyboard',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'speed': 0.5,
                'turn': 1.5707963267948966,
            }],
            remappings=[('cmd_vel', '/cmd_vel')],
        ),
    ])
