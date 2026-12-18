import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction)
from launch.conditions import IfCondition
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# One command for everything, on a map you saved earlier:
#   ros2 launch pangolin_gmi_navigation navigation.launch.py
#   ros2 launch pangolin_gmi_navigation navigation.launch.py map:=/full/path/my_map.yaml
# Gazebo already running in another terminal?  add  simulation:=false
# Do not run it together with mapping.launch.py: both would publish the map -> odom transform.

# The map that "Save map" writes (the installer fills in the maps folder of your workspace).
DEFAULT_MAP = '/home/hafiz/ros2_ws/maps/open_hall.yaml'


def stop_with_message(text):
    first_line = text.splitlines()[0]
    return [LogInfo(msg=text), EmitEvent(event=Shutdown(reason=first_line))]


def launch_setup(context, *args, **kwargs):
    map_path = os.path.abspath(os.path.expanduser(LaunchConfiguration('map').perform(context)))
    if not os.path.isfile(map_path):
        return stop_with_message(
            'No map found: %s\n'
            'Make one first: run the task "Start simulation (Gazebo + SLAM + RViz)", drive around, then run the task "Save map".\n'
            '(A map from somewhere else:  ros2 launch pangolin_gmi_navigation navigation.launch.py map:=/full/path/name.yaml)'
            % map_path)
    try:
        pkg_nav2 = get_package_share_directory('nav2_bringup')
    except PackageNotFoundError:
        return stop_with_message(
            'Nav2 is not installed. Install it once with:\n'
            '  sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup')
    pkg_gazebo = get_package_share_directory('pangolin_gmi_gazebo')

    # Gazebo with the robot (same launch file as for mapping)
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_gazebo, 'launch', 'pangolin_gmi_gazebo.launch.py')),
        condition=IfCondition(LaunchConfiguration('simulation'))
    )

    # Nav2 on a saved map: map server + AMCL (map -> odom) + planner + controller + costmaps + behaviours
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_nav2, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': map_path,
            'params_file': LaunchConfiguration('params_file'),
            'use_sim_time': 'true',
            'slam': 'False',
            'autostart': 'true',
        }.items()
    )

    # RViz2 with the navigation layout (map, costmaps, paths, Nav2 panel, "Nav2 Goal" tool)
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', LaunchConfiguration('rviz_config')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='log'
    )

    return [LogInfo(msg='[navigation] map: %s' % map_path), gazebo, nav2, rviz]


def generate_launch_description():
    pkg_nav = get_package_share_directory('pangolin_gmi_navigation')

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=DEFAULT_MAP,
                              description='Full path to the map .yaml (made with the task "Save map")'),
        DeclareLaunchArgument('params_file', default_value=os.path.join(pkg_nav, 'cfg', 'nav2_params.yaml'),
                              description='Nav2 settings'),
        DeclareLaunchArgument('rviz_config', default_value=os.path.join(pkg_nav, 'rviz', 'rviz_navigation.rviz'),
                              description='RViz2 layout'),
        DeclareLaunchArgument('simulation', default_value='true',
                              description='Also start Gazebo and the robot'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Open RViz2 with the navigation layout'),
        OpaqueFunction(function=launch_setup),
    ])
