import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():

    pkg_nav    = get_package_share_directory('pangolin_gmi_navigation')
    pkg_gazebo = get_package_share_directory('pangolin_gmi_gazebo')

    mapping    = LaunchConfiguration('mapping')
    use_rviz   = LaunchConfiguration('rviz')
    simulation = LaunchConfiguration('simulation')

    return LaunchDescription([

        DeclareLaunchArgument('mapping',    default_value='false'),
        DeclareLaunchArgument('rviz',       default_value='true'),
        DeclareLaunchArgument('simulation', default_value='true'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_gazebo, 'launch', 'pangolin_gmi_gazebo.launch.py')
            ),
            condition=IfCondition(simulation)
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', os.path.join(pkg_nav, 'rviz', 'rviz_mapping.rviz')],
            condition=IfCondition(use_rviz)
        ),

        Node(
            package='pointcloud_to_laserscan',
            executable='pointcloud_to_laserscan_node',
            name='pointcloud_to_laserscan_obstacle',
            remappings=[
                ('cloud_in', '/lidar/center/obstacle_cloud_filtered'),
                ('scan',     '/lidar/center/obstacle_scan'),
            ],
            parameters=[{
                'target_frame': 'base_link',
                'min_height': -0.5,
                'max_height': 1.5,
                'angle_min': -3.14159,
                'angle_max': 3.14159,
                'angle_increment': 0.00872,
                'scan_time': 0.1,
                'range_min': 0.1,
                'range_max': 100.0,
                'use_inf': True,
            }]
        ),

        Node(
            package='pointcloud_to_laserscan',
            executable='pointcloud_to_laserscan_node',
            name='pointcloud_to_laserscan_slam',
            remappings=[
                ('cloud_in', '/lidar/center/slam_cloud_filtered'),
                ('scan',     '/lidar/center/slam_scan_filtered'),
            ],
            parameters=[{
                'target_frame': 'base_link',
                'min_height': -0.5,
                'max_height': 1.5,
                'angle_min': -3.14159,
                'angle_max': 3.14159,
                'angle_increment': 0.00872,
                'scan_time': 0.1,
                'range_min': 0.1,
                'range_max': 100.0,
                'use_inf': True,
            }]
        ),

        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox_node',
            parameters=[os.path.join(pkg_nav, 'cfg', 'gmapping.yaml')],
            remappings=[
                ('scan', '/lidar/center/slam_scan_filtered'),
                ('map',  '/reference/map'),
            ],
            condition=IfCondition(mapping)
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory('nav2_bringup'),
                    'launch', 'navigation_launch.py'
                )
            ),
            launch_arguments={
                'params_file': os.path.join(pkg_nav, 'cfg', 'move_base.yaml'),
            }.items(),
            condition=IfCondition(mapping)
        ),
    ])
# This file was already replaced, so let's just check RViz2
