"""Live SLAM map + RViz + optional lidar JSON logging for manual exploration."""
import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from fliftbot_sim.support.layout import default_maps_run_dir, is_legacy_recording_dir


def _resolved_output_dir(context):
    raw = LaunchConfiguration('output_dir').perform(context)
    if is_legacy_recording_dir(raw):
        return str(default_maps_run_dir('sim'))
    return raw


def _lidar_nodes(context, *args, **kwargs):
    output_dir = _resolved_output_dir(context)
    duration_s = LaunchConfiguration('duration_s')
    sample_hz = LaunchConfiguration('sample_hz')
    record_lidar = LaunchConfiguration('record_lidar')
    lidar_type = LaunchConfiguration('lidar_type')
    return [
        Node(
            package='fliftbot_sim',
            executable='collect_lidar_frames',
            name='collect_lidar_frames',
            output='screen',
            condition=IfCondition(record_lidar),
            parameters=[{
                'output_dir': output_dir,
                'duration_s': ParameterValue(duration_s, value_type=float),
                'sample_hz': ParameterValue(sample_hz, value_type=float),
                'lidar_type': lidar_type,
                'map_cameras': ['up'],
                'left_topic': '/lidar_left/scan',
                'right_topic': '/lidar_right/scan',
                'up_topic': '/lidar_top/scan',
                'up_points_topic': '/lidar_top/points',
                'use_sim_time': True,
            }],
        ),
        Node(
            package='fliftbot_sim',
            executable='log_drive_path',
            name='log_drive_path',
            output='screen',
            condition=IfCondition(record_lidar),
            parameters=[{
                'output_dir': output_dir,
                'path_name': 'drive_path.jsonl',
                'use_sim_time': True,
            }],
        ),
    ]


def generate_launch_description():
    share = get_package_share_directory('fliftbot_sim')
    mapper = os.path.join(share, 'simulation', 'config', 'sim', 'mapper.yaml')
    rviz = os.path.join(
        share, 'simulation', 'config', 'sim', 'rviz', 'flifltbot_mapping.rviz'
    )

    slam_overrides = {
        'use_sim_time': True,
        'minimum_travel_distance': 0.25,
        'minimum_travel_heading': 0.25,
        'map_update_interval': 2.0,
    }

    return LaunchDescription([
        DeclareLaunchArgument('record_lidar', default_value='true'),
        DeclareLaunchArgument('output_dir', default_value=''),
        DeclareLaunchArgument('duration_s', default_value='0.0'),
        DeclareLaunchArgument('sample_hz', default_value='0.0'),
        DeclareLaunchArgument('lidar_type', default_value='pandar'),

        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[mapper, slam_overrides],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz],
            parameters=[{'use_sim_time': True}],
        ),
        OpaqueFunction(function=_lidar_nodes),
    ])
