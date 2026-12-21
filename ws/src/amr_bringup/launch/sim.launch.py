"""Warehouse + one AMR (no namespace), optionally RViz.

    ros2 launch amr_bringup sim.launch.py [rviz:=true] [headless:=true]
Drive it:  ros2 run teleop_twist_keyboard teleop_twist_keyboard
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup = get_package_share_directory('amr_bringup')
    rviz_cfg = os.path.join(get_package_share_directory('amr_description'), 'rviz', 'amr.rviz')

    def include(name, **args):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', name)),
            launch_arguments={k: LaunchConfiguration(v) if v in ARGS else v
                              for k, v in args.items()}.items())

    ARGS = ['headless', 'x', 'y', 'yaw', 'use_meshes', 'rviz']
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('use_meshes', default_value='false'),
        DeclareLaunchArgument('x', default_value='-12.5'),
        DeclareLaunchArgument('y', default_value='-8.3'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        include('gazebo.launch.py', headless='headless'),
        # give the Gazebo server a moment to load the world before spawning
        TimerAction(period=3.0, actions=[
            include('spawn_robot.launch.py', ns='', x='x', y='y', yaw='yaw',
                    use_meshes='use_meshes')]),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_cfg, '-f', 'odom'],
             parameters=[{'use_sim_time': True}], condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
