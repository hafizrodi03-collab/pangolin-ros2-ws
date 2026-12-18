import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():

    pkg_path = get_package_share_directory('pangolin_gmi_control')

    joy_config = os.path.join(pkg_path, 'cfg', 'joy.yaml')
    teleop_config = os.path.join(pkg_path, 'cfg', 'teleop_twist.yaml')
    twist_mux_config = os.path.join(pkg_path, 'cfg', 'twist_mux.yaml')

    return LaunchDescription([

        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            parameters=[joy_config],
            respawn=True
        ),

        Node(
            package='teleop_twist_joy',
            executable='teleop_node',
            name='teleop_twist',
            parameters=[teleop_config],
            remappings=[('cmd_vel', 'joy_teleop/cmd_vel')],
            respawn=True
        ),

        Node(
            package='teleop_twist_keyboard',
            executable='teleop_twist_keyboard',
            name='teleop_twist_keyboard',
            remappings=[('cmd_vel', 'keyboard_teleop/cmd_vel')],
            respawn=True,
            prefix='xterm -e'
        ),

        Node(
            package='twist_mux',
            executable='twist_mux',
            name='twist_mux',
            parameters=[twist_mux_config],
            respawn=True
        ),

    ])
