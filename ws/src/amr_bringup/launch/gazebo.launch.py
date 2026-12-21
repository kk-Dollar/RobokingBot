"""Start Gazebo Fortress with the warehouse world (no robots) and bridge /clock.

    ros2 launch amr_bringup gazebo.launch.py [headless:=true]
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    gazebo_pkg = get_package_share_directory('amr_gazebo')
    # package://amr_description/meshes/... resolves against this path
    mesh_root = os.path.dirname(get_package_share_directory('amr_description'))
    world = os.path.join(gazebo_pkg, 'worlds', 'warehouse.sdf')

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false',
                              description='true: server only, no Gazebo window'),
        # Gazebo transport uses multicast discovery; keep it on loopback.
        SetEnvironmentVariable('IGN_IP', '127.0.0.1'),
        SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', mesh_root),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': [
                '-r ', PythonExpression(["'-s --headless-rendering ' if '",
                                         LaunchConfiguration('headless'), "' == 'true' else ''"]),
                world]}.items()),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='clock_bridge',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
             parameters=[{'use_sim_time': True}]),
    ])
