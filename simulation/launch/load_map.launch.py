from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'map',
            description='Absolute path to map.yaml under ros-data/results',
        ),
        LifecycleNode(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            namespace='',
            output='screen',
            parameters=[{'yaml_filename': LaunchConfiguration('map'), 'use_sim_time': True}]
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager',
            output='screen',
            parameters=[{
                'autostart': True,
                'use_sim_time': True,
                'node_names': ['map_server']
            }]
        )
    ])
