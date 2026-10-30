from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    share = get_package_share_directory('fliftbot_sim')
    mapper = os.path.join(share, 'simulation', 'config', 'sim', 'mapper.yaml')
    rviz = os.path.join(
        share, 'simulation', 'config', 'common', 'loader_map.rviz'
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[mapper, {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'minimum_travel_distance': 0.25,
                'minimum_travel_heading': 0.25,
                'map_update_interval': 2.0,
            }],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz],
            parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
        ),
    ])
