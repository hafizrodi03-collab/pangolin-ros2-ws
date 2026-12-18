import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    pkg_nav = get_package_share_directory('pangolin_gmi_navigation')

    slam_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        parameters=[os.path.join(pkg_nav, 'cfg', 'slam_toolbox.yaml')],
        output='screen'
    )

    return LaunchDescription([slam_node])
