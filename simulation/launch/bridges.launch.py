import os
import xml.etree.ElementTree as ET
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
    # gazebo.sh assembles the selected upper configuration here.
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
    sdf_root = ET.fromstring(robot_desc)

    base_link_el = sdf_root.find(".//link[@name='base_link']")
    base_pose = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    if base_link_el is not None and base_link_el.find('pose') is not None:
        base_pose = [float(v) for v in base_link_el.find('pose').text.split()]

    def static_sensor_tf(child_frame, pose, relative_to_base=False):
        """Publish the sensor frames missing from robot_state_publisher's SDF input."""
        values = [float(v) for v in pose.split()]
        if relative_to_base:
            values = [values[i] - base_pose[i] for i in range(3)] + values[3:]
        x, y, z, roll, pitch, yaw = values
        return Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name=f'{child_frame}_static_tf',
            arguments=[str(x), str(y), str(z), str(yaw), str(pitch), str(roll),
                       'base_link', child_frame],
            output='screen',
        )

    # Humble's robot_state_publisher does not publish fixed joints from this SDF.
    # Explicit sensor TFs let RViz transform LaserScan points into base_link.
    sensor_tf_nodes = []
    for frame in ('lidar_left', 'lidar_right'):
        link = sdf_root.find(f".//link[@name='{frame}']")
        if link is not None and link.find('pose') is not None:
            sensor_tf_nodes.append(
                static_sensor_tf(frame, link.find('pose').text, relative_to_base=True))

    camera = base_link_el.find("sensor[@name='camera_up']") if base_link_el is not None else None
    if camera is not None and camera.find('pose') is not None:
        sensor_tf_nodes.append(static_sensor_tf('camera_up', camera.find('pose').text))

    upper_lidar = sdf_root.find(".//link[@name='lidar_top']")
    if upper_lidar is not None and upper_lidar.find('pose') is not None:
        sensor_tf_nodes.append(
            static_sensor_tf('lidar_top', upper_lidar.find('pose').text,
                             relative_to_base=True))

    model_name = 'flifltbot'
    lidar_profile = os.environ.get('SIM_LIDAR', 'rplidar_old').strip().lower()
    # Lidar topics match model.sdf <topic>lidar_*/scan</topic> (not full world paths).
    bridge_args = [
        # Commands must flow only ROS -> Gazebo.  A bidirectional bridge also
        # publishes on /cmd_vel_gz and can feed stale commands back into the
        # controller/bridge graph.
        f'/model/{model_name}/drive_wheel_cmd@std_msgs/msg/Float64]gz.msgs.Double',
        f'/model/{model_name}/drive_steering_cmd@std_msgs/msg/Float64]gz.msgs.Double',
        f'/model/{model_name}/fork_cmd@std_msgs/msg/Float64]gz.msgs.Double',
        f'/model/{model_name}/rear_axle_cmd@std_msgs/msg/Float64]gz.msgs.Double',
        f'/model/{model_name}/odometry@nav_msgs/msg/Odometry@gz.msgs.Odometry',
        f'/model/{model_name}/pose@geometry_msgs/msg/Pose@gz.msgs.Pose',
        '/lidar_left/scan@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan',
        '/lidar_right/scan@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan',
        '/camera_up/image@sensor_msgs/msg/Image@gz.msgs.Image',
        '/joint_state@sensor_msgs/msg/JointState[gz.msgs.Model',
    ]
    if lidar_profile not in ('none', 'no_top', 'no_upper', 'without'):
        bridge_args.append('/lidar_top/scan@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan')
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
            executable='fork_lift_coupler',
            name='fork_lift_coupler',
            output='screen',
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
            remappings=[('/joint_states', '/joint_state')],
        ),
        *sensor_tf_nodes,
        Node(
            package='fliftbot_sim',
            executable='publish_tf_from_odom',
            name='tf_from_odom',
            output='screen',
            parameters=[{'use_sim_time': True}],
        ),
    ])
