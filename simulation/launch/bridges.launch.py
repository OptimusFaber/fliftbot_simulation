import os
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from fliftbot_sim.support.robot_geometry import DRIVE_WHEEL_DIAMETER_M, DRIVE_WHEEL_X_M


def generate_launch_description():
    share = get_package_share_directory('fliftbot_sim')
    runtime_sdf = os.environ.get('FLIFTBOT_SIM_MODEL', os.path.join(
        share, 'simulation', 'models', '.runtime', 'flifltbot', 'model.sdf'))
    source_sdf = os.path.join(
        share, 'simulation', 'models', 'flifltbot', 'model.sdf')
    # gazebo.sh assembles the selected 2d / DePHAN / Pandar profile here.
    # Using the same file keeps robot_state_publisher and Gazebo sensor frames
    # on one physical mount instead of silently publishing the default model.
    sdf_path = runtime_sdf if os.path.isfile(runtime_sdf) else source_sdf
    if not os.path.isfile(sdf_path):
        raise FileNotFoundError(
            f'flifltbot SDF not found at {sdf_path}. '
            'Run gazebo.sh once and rebuild fliftbot_sim.'
        )
    with open(sdf_path, 'r') as infp:
        robot_desc = infp.read()

    model_name = 'flifltbot'
    lidar_profile = os.environ.get('SIM_LIDAR', '2d').strip().lower()
    # Lidar topics match model.sdf <topic>lidar_*/scan</topic> (not full world paths).
    bridge_args = [
        # Commands must flow only ROS -> Gazebo.  A bidirectional bridge also
        # publishes on /cmd_vel_gz and can feed stale commands back into the
        # controller/bridge graph.
        f'/model/{model_name}/drive_wheel_cmd@std_msgs/msg/Float64]gz.msgs.Double',
        f'/model/{model_name}/drive_steering_cmd@std_msgs/msg/Float64]gz.msgs.Double',
        f'/model/{model_name}/odometry@nav_msgs/msg/Odometry@gz.msgs.Odometry',
        f'/model/{model_name}/pose@geometry_msgs/msg/Pose@gz.msgs.Pose',
        '/lidar_top/scan@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan',
        '/camera_up/image@sensor_msgs/msg/Image@gz.msgs.Image',
        '/joint_state@sensor_msgs/msg/JointState[gz.msgs.Model',
    ]
    # A 2D lidar's PointCloudPacked topic contains the same samples as its
    # LaserScan.  Bridging both makes Fortress perform two costly GPU readback
    # / conversion paths and can reduce real-time factor below 0.2.  Pandar is
    # genuinely 3D, so its point cloud remains available.
    if lidar_profile == 'pandar':
        bridge_args.append(
            '/lidar_top/scan/points@sensor_msgs/msg/PointCloud2@gz.msgs.PointCloudPacked')
    bridge_remappings = [
        (f'/model/{model_name}/drive_wheel_cmd', '/drive_wheel_cmd'),
        (f'/model/{model_name}/drive_steering_cmd', '/drive_steering_cmd'),
        (f'/model/{model_name}/odometry', '/odom'),
        ('/clock', '/clock'),
    ]
    if lidar_profile == 'pandar':
        bridge_remappings.append(('/lidar_top/scan/points', '/lidar_top/points'))
    # Ignition Gazebo publishes its simulation clock on the global /clock
    # topic.  The world-scoped aliases shown by `ign topic -l` are not
    # independently advertised on all Fortress builds; bridging those names
    # can therefore leave ROS /clock completely silent.  Keep one canonical
    # GZ -> ROS bridge so nodes using use_sim_time keep their timers alive.
    bridge_args.append('/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock')

    odom_rate_hz = LaunchConfiguration('odom_rate_hz')
    return LaunchDescription([
        DeclareLaunchArgument(
            'odom_rate_hz', default_value='20',
            description='Published wheel odometry rate: 10 or 20 Hz'),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='flifltbot_bridge',
            output='screen',
            arguments=bridge_args,
            remappings=bridge_remappings,
        ),
        Node(
            package='fliftbot_sim',
            executable='rear_pivot_cmd_vel',
            name='rear_pivot_cmd_vel',
            output='screen',
            parameters=[{
                # Command shaping must keep running on wall time.  A GPU
                # lidar can temporarily starve Gazebo's simulation clock in
                # a dense scene; tying this timer to /clock would then stop
                # forwarding teleop commands altogether.  Gazebo still
                # consumes the resulting joint commands on its own clock.
                'use_sim_time': False,
                'input_topic': '/cmd_vel',
                'wheel_command_topic': '/drive_wheel_cmd',
                'steering_command_topic': '/drive_steering_cmd',
                'wheel_radius_m': DRIVE_WHEEL_DIAMETER_M / 2.0,
                'pivot_x': 0.0,
                'wheelbase_m': DRIVE_WHEEL_X_M,
                'odom_rate_hz': odom_rate_hz,
            }],
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'use_sim_time': True, 'robot_description': robot_desc}],
            arguments=[sdf_path],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_base_footprint_to_base_link',
            arguments=['0', '0', '0.10', '0', '0', '0', 'base_footprint', 'base_link'],
            parameters=[{'use_sim_time': True}],
        ),
        Node(
            package='fliftbot_sim',
            executable='publish_tf_from_odom',
            name='tf_from_odom',
            output='screen',
            parameters=[{'use_sim_time': True}],
        ),
    ])
