import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():

    pkg_path = get_package_share_directory('pangolin_gmi_description')
    urdf_file = os.path.join(pkg_path, 'urdf', 'assembly.urdf.xacro')

    joint_state_enable     = LaunchConfiguration('joint_state_enable')
    joint_state_gui_enable = LaunchConfiguration('joint_state_gui_enable')

    robot_description = ParameterValue(
        Command(['xacro ', urdf_file]),
        value_type=str
    )

    return LaunchDescription([

        DeclareLaunchArgument('joint_state_enable',     default_value='false'),
        DeclareLaunchArgument('joint_state_gui_enable', default_value='true'),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{'robot_description': robot_description}]
        ),

        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            condition=IfCondition(joint_state_gui_enable)
        ),

        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',
            condition=IfCondition(joint_state_enable)
        ),
    ])
