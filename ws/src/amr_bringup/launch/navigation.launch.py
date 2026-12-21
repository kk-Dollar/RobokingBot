"""Warehouse sim + one AMR navigating on the saved map.

    ros2 launch amr_bringup navigation.launch.py
Send goals with "2D Goal Pose" in RViz (the robot starts localized at PARK1).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup = get_package_share_directory('amr_bringup')
    rviz_cfg = os.path.join(get_package_share_directory('amr_description'), 'rviz', 'nav.rviz')
    pose = {k: LaunchConfiguration(k) for k in ('x', 'y', 'yaw')}

    def include(name, **args):
        # GroupAction scopes the include's arguments (so 'rviz' etc. don't leak back here)
        return GroupAction([IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', name)),
            launch_arguments=args.items())])

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('x', default_value='-12.5'),
        DeclareLaunchArgument('y', default_value='-8.3'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        include('sim.launch.py', headless=LaunchConfiguration('headless'), rviz='false', **pose),
        include('nav2.launch.py', ns='', **pose),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_cfg],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
