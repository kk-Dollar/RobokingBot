"""Build the warehouse map with slam_toolbox (single robot, teleop).

    ros2 launch amr_bringup mapping.launch.py
    ros2 run teleop_twist_keyboard teleop_twist_keyboard      # drive every aisle, ~0.5 m/s
    ros2 run nav2_map_server map_saver_cli -f src/amr_bringup/maps/warehouse   # when done

Tip: drive a big loop first (south corridor -> east area -> north corridor ->
west area) so loop closure locks the outline, then go through each aisle.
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
    rviz_cfg = os.path.join(get_package_share_directory('amr_description'), 'rviz', 'amr.rviz')
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        # rviz:=false for the sim, so it doesn't open a second RViz. The GroupAction
        # scopes it: without the group, an include's launch_arguments overwrite the
        # caller's own 'rviz' too, and no RViz opens at all.
        GroupAction([IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'sim.launch.py')),
            launch_arguments={'headless': LaunchConfiguration('headless'),
                              'rviz': 'false'}.items())]),
        Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
             output='screen',
             parameters=[os.path.join(bringup, 'config', 'slam_toolbox.yaml'),
                         {'use_sim_time': True}]),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_cfg],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
