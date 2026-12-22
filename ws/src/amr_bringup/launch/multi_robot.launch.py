"""Warehouse + 3 AMRs, each with its own Nav2 stack in its own namespace.

    ros2 launch amr_bringup multi_robot.launch.py
    ros2 launch amr_fms fms.launch.py config:=fms_multi.yaml

robot1 starts at PARK1, robot2 at PARK2, robot3 at PARK3. Each robot has its own
TF tree (/robotN/tf), sensors, EKF, AMCL and Nav2; the map is shared (same file).
They see each other with their LiDARs like any other obstacle; the FMS adds the
traffic rules (zone reservations, deadlock handling) on top.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            SetEnvironmentVariable, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROBOTS = [  # namespace, x, y, yaw  (= PARK1, PARK2, PARK3 in the zone graph)
    ('robot1', '-12.5', '-8.3', '0.0'),
    ('robot2', '-12.5', '8.3', '0.0'),
    ('robot3', '12.5', '-8.3', '3.14159'),
]


def generate_launch_description():
    bringup = get_package_share_directory('amr_bringup')
    rviz_cfg = os.path.join(get_package_share_directory('amr_description'), 'rviz', 'multi.rviz')

    def include(name, delay=0.0, **args):
        inc = GroupAction([IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', name)),
            launch_arguments=args.items())])
        return TimerAction(period=delay, actions=[inc]) if delay else inc

    actions = [
        # Top level on purpose: the includes below are scoped GroupActions, so variables set
        # inside gazebo.launch.py would not reach the robots' ros_gz bridges, and a bridge
        # without IGN_IP=127.0.0.1 never finds the Gazebo server (no sensor data at all).
        SetEnvironmentVariable('IGN_IP', '127.0.0.1'),
        # CycloneDDS: with 3 full Nav2 stacks on one machine the default FastDDS sometimes
        # times out lifecycle service replies at start-up and a robot's Nav2 never activates.
        # Other terminals (FMS, CLI, RViz) must use the same: source ws/src/amr_bringup/config/multi_robot_env.sh
        SetEnvironmentVariable('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp'),
        # loopback-only, unicast discovery (multicast is often unavailable on laptop Wi-Fi)
        SetEnvironmentVariable('CYCLONEDDS_URI', 'file://' + os.path.join(bringup, 'config',
                                                                          'cyclonedds_localhost.xml')),
        SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH',
                               os.path.dirname(get_package_share_directory('amr_description'))),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        include('gazebo.launch.py', headless=LaunchConfiguration('headless')),
    ]
    for i, (ns, x, y, yaw) in enumerate(ROBOTS):
        # Staggered start. Each robot's Nav2 starts only once its robot publishes odometry
        # (the controller's activation waits for TF; if that takes too long the lifecycle
        # manager aborts the bringup), and 15 s apart so three activations don't overlap.
        actions.append(include('spawn_robot.launch.py', delay=3.0 + 3.0 * i, ns=ns, x=x, y=y, yaw=yaw))
        actions.append(include('nav2.launch.py', delay=25.0 + 15.0 * i, ns=ns, x=x, y=y, yaw=yaw))
    # RViz follows robot1's TF tree for the map frame; all robots are drawn by the FMS markers
    actions.append(Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_cfg],
                        parameters=[{'use_sim_time': True}],
                        remappings=[('/tf', '/robot1/tf'), ('/tf_static', '/robot1/tf_static')],
                        condition=IfCondition(LaunchConfiguration('rviz'))))
    return LaunchDescription(actions)
