"""Start the FMS (needs the robot(s) + Nav2 running, e.g. amr_bringup navigation.launch.py).

    ros2 launch amr_fms fms.launch.py [generator_period_s:=60]
    ros2 launch amr_fms fms.launch.py config:=fms_multi.yaml        # 3-robot fleet
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    cfg_dir = os.path.join(get_package_share_directory('amr_fms'), 'config')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value='fms.yaml',
                              description='fms.yaml (one robot) or fms_multi.yaml (3 robots)'),
        DeclareLaunchArgument('generator_period_s', default_value='0.0',
                              description='> 0: random task every N seconds'),
        Node(package='amr_fms', executable='fms_node', name='fms', output='screen',
             parameters=[PathJoinSubstitution([cfg_dir, LaunchConfiguration('config')]),
                         {'generator_period_s': LaunchConfiguration('generator_period_s')}]),
    ])
