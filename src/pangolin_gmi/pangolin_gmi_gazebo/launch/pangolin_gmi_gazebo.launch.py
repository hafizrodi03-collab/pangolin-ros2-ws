import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, PathJoinSubstitution, TextSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    pkg_gazebo = get_package_share_directory('pangolin_gmi_gazebo')
    pkg_desc = get_package_share_directory('pangolin_gmi_description')
    # World that Gazebo opens (files in pangolin_gmi_gazebo/worlds). It was: mrworld_adr_obstacle.world
    world_file = os.path.join(pkg_gazebo, 'worlds', 'open_hall.world')
    urdf_file = os.path.join(pkg_desc, 'urdf', 'assembly.urdf.xacro')

    robot_description = ParameterValue(
        Command(['xacro ', urdf_file]),
        value_type=str
    )

    # Gazebo finds model://pangolin_gmi_description/meshes/... by looking inside these
    # folders, so each one must be the PARENT of a package's share folder.
    share_dirs = []
    for pkg_share in (pkg_desc, pkg_gazebo):
        parent = os.path.dirname(pkg_share)
        if parent not in share_dirs:
            share_dirs.append(parent)

    gazebo_env = [
        AppendEnvironmentVariable(name=var_name, value=share_dir)
        for var_name in ('GZ_SIM_RESOURCE_PATH', 'IGN_GAZEBO_RESOURCE_PATH')
        for share_dir in share_dirs
    ]

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('ros_gz_sim'),
                'launch', 'gz_sim.launch.py'
            ])
        ),
        launch_arguments={
            'gz_args': [TextSubstitution(text='-r '), world_file],
            'on_exit_shutdown': 'true',
        }.items()
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True
        }]
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'pangolin_gmi',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.5',
            '-Y', '0.0',
        ],
        output='screen'
    )

    # Wheel joints only (publishes zeros for now, so the wheels stay still in RViz).
    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        parameters=[{'use_sim_time': True}],
    )

    # ROS <-> Gazebo bridge.   '[' = Gazebo -> ROS,   ']' = ROS -> Gazebo
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',            # odom -> base_footprint (DiffDrive)
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',    # lidar scan used by SLAM
            '/scan/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
            '/imu/center/data@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/camera/front/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
        ],
        # Gazebo's /scan/points is published to ROS as /lidar/center/cloud
        remappings=[('/scan/points', '/lidar/center/cloud')],
        output='screen'
    )

    # Safety net: if this Gazebo build ignores <ignition_frame_id>, the scan keeps Gazebo's
    # default frame name (model/link/sensor).  This ties that name to the real lidar frame so
    # SLAM still works.  It is harmless (an unused leaf frame) when the override works.
    scan_frame_alias = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='scan_frame_alias',
        arguments=[
            '--x', '0', '--y', '0', '--z', '0',
            '--roll', '0', '--pitch', '0', '--yaw', '0',
            '--frame-id', 'robosense_link',
            '--child-frame-id', 'pangolin_gmi/base_footprint/robosense',
        ],
    )

    return LaunchDescription([
        *gazebo_env,
        gazebo_launch,
        robot_state_publisher,
        spawn_robot,
        joint_state_publisher,
        bridge,
        scan_frame_alias,
    ])
