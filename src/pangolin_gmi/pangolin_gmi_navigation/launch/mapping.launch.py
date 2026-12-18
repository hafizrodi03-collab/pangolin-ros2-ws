import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    # One command for everything:  Gazebo + robot  +  SLAM Toolbox  +  RViz2
    #   ros2 launch pangolin_gmi_navigation mapping.launch.py
    # Gazebo already running in another terminal?  add  simulation:=false
    pkg_nav = get_package_share_directory('pangolin_gmi_navigation')
    pkg_gazebo = get_package_share_directory('pangolin_gmi_gazebo')

    simulation = LaunchConfiguration('simulation')
    use_rviz = LaunchConfiguration('rviz')

    return LaunchDescription([
        DeclareLaunchArgument('simulation', default_value='true',
                              description='Also start Gazebo and the robot'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Open RViz2 with the mapping layout'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_gazebo, 'launch', 'pangolin_gmi_gazebo.launch.py')
            ),
            condition=IfCondition(simulation)
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_nav, 'launch', 'slam.launch.py')
            ),
            launch_arguments={'rviz': use_rviz}.items()
        ),
    ])
