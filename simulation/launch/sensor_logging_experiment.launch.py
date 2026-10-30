from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from fliftbot_sim.support.layout import default_maps_run_dir, is_legacy_recording_dir


def _resolved_output_dir(context):
    raw = LaunchConfiguration('output_dir').perform(context)
    if is_legacy_recording_dir(raw):
        return str(default_maps_run_dir('sim'))
    return raw


def _nodes(context, *args, **kwargs):
    output_dir = _resolved_output_dir(context)
    duration_s = LaunchConfiguration('duration_s')
    return [
        Node(
            package='fliftbot_sim',
            executable='drive_explore_mission',
            name='drive_explore',
            output='screen',
            parameters=[{
                'duration_s': ParameterValue(duration_s, value_type=float),
                'linear_speed': 0.5,
                # Steering must not stop the driven wheel.  Zero speed is used
                # only by the mission's critical-obstacle emergency stop.
                'turn_linear_speed': 0.5,
                'max_angular_speed': 0.15,
                'stop_distance': 2.4,
                'slow_distance': 4.5,
                'critical_distance': 1.4,
                'x_min': -10.0,
                'x_max': 15.0,
                'y_min': -23.0,
                'y_max': 16.0,
            }],
        ),
        Node(
            package='fliftbot_sim',
            executable='collect_lidar_frames',
            name='collect_lidar_frames',
            output='screen',
            parameters=[{
                'output_dir': output_dir,
                'duration_s': ParameterValue(duration_s, value_type=float),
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
            parameters=[{
                'output_dir': output_dir,
                'path_name': 'drive_path.jsonl',
                'use_sim_time': True,
            }],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('duration_s', default_value='120.0'),
        DeclareLaunchArgument('output_dir', default_value=''),
        OpaqueFunction(function=_nodes),
    ])
