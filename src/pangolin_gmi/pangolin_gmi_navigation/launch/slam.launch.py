import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_nav = get_package_share_directory('pangolin_gmi_navigation')

    use_rviz = LaunchConfiguration('rviz')

    # SLAM Toolbox (online / asynchronous mapping).  Everything runs on Gazebo's clock.
    slam_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        parameters=[
            os.path.join(pkg_nav, 'cfg', 'slam_toolbox.yaml'),
            {'use_sim_time': True},
        ],
        output='screen'
    )

    # RViz2 with the mapping layout (Fixed Frame = map, /scan, /map, robot model, TF).
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(pkg_nav, 'rviz', 'rviz_mapping.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(use_rviz),
        output='log'
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'rviz', default_value='true',
            description='Open RViz2 with the mapping layout (use rviz:=false if RViz is already open)'),
        slam_node,
        rviz_node,
    ])
