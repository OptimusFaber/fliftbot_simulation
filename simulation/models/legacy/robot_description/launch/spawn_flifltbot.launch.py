from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare("flifltbot")

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("gazebo_ros"),
                "launch",
                "gazebo.launch.py",
            ])
        )
    )

    model = PathJoinSubstitution([pkg, "robot_description", "models", "flifltbot", "model.sdf"])
    pallet_model = PathJoinSubstitution([pkg, "robot_description", "models", "pallet", "model.sdf"])

    spawn_robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("gazebo_ros"),
                "launch",
                "spawn_entity.launch.py",
            ])
        ),
        launch_arguments={
            "entity": "flifltbot",
            "file": model,
            "x": LaunchConfiguration("x"),
            "y": LaunchConfiguration("y"),
            "z": LaunchConfiguration("z"),
            "Y": LaunchConfiguration("yaw"),
        }.items(),
    )

    spawn_pallet = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("gazebo_ros"),
                "launch",
                "spawn_entity.launch.py",
            ])
        ),
        launch_arguments={
            "entity": "wooden_pallet",
            "file": pallet_model,
            "x": LaunchConfiguration("pallet_x"),
            "y": LaunchConfiguration("pallet_y"),
            "z": LaunchConfiguration("pallet_z"),
            "Y": LaunchConfiguration("pallet_yaw"),
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument("x", default_value="0.0", description="Initial robot X [m]"),
        DeclareLaunchArgument("y", default_value="0.0", description="Initial robot Y [m]"),
        DeclareLaunchArgument("z", default_value="0.05", description="Initial robot Z [m]"),
        DeclareLaunchArgument("yaw", default_value="0.0", description="Initial robot yaw [rad]"),
        DeclareLaunchArgument("pallet_x", default_value="-2.0", description="Pallet X [m]"),
        DeclareLaunchArgument("pallet_y", default_value="0.0", description="Pallet Y [m]"),
        DeclareLaunchArgument("pallet_z", default_value="0.0", description="Pallet Z [m]"),
        DeclareLaunchArgument("pallet_yaw", default_value="0.0", description="Pallet yaw [rad]"),
        gazebo,
        spawn_robot,
        spawn_pallet,
    ])
