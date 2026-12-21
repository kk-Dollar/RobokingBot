"""Spawn one AMR into a running Gazebo and start its base software.

    ros2 launch amr_bringup spawn_robot.launch.py ns:=robot1 x:=-12.5 y:=-8.3 yaw:=0

Per robot (all inside namespace `ns`, "" = no namespace):
  robot_state_publisher, Gazebo entity, ROS<->Gazebo bridge, EKF,
  pointcloud_to_laserscan (3D LiDAR -> 360 deg scan_3d for SLAM / AMCL).
Each robot has its own TF tree on <ns>/tf, so frame names stay plain
(map, odom, base_footprint) and Nav2 / SLAM configs are shared by every robot.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch_ros.actions import Node, PushRosNamespace, SetParameter
import xacro

TF_REMAPS = [('/tf', 'tf'), ('/tf_static', 'tf_static')]


def bridge_args(ns):
    p = f'/{ns}' if ns else ''
    return [
        f'{p}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
        f'{p}/wheel_odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        f'{p}/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
        f'{p}/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
        f'{p}/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
        f'{p}/lidar3d/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
        f'{p}/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
        f'{p}/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
        f'{p}/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        f'{p}/camera/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
    ]


def spawn(context):
    ns = context.launch_configurations['ns']
    use_meshes = context.launch_configurations['use_meshes']
    xacro_file = os.path.join(get_package_share_directory('amr_description'),
                              'urdf', 'amr.urdf.xacro')
    urdf = xacro.process_file(xacro_file, mappings={'ns': ns, 'use_meshes': use_meshes}).toxml()
    cfg = os.path.join(get_package_share_directory('amr_bringup'), 'config')
    ekf = os.path.join(cfg, 'ekf.yaml')
    lc = context.launch_configurations

    return [GroupAction([
        PushRosNamespace(ns),
        SetParameter('use_sim_time', True),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf}], remappings=TF_REMAPS),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-string', urdf, '-name', ns or 'amr',
                        '-x', lc['x'], '-y', lc['y'], '-z', '0.02', '-Y', lc['yaw']]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge',
             arguments=bridge_args(ns)),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             parameters=[ekf], remappings=TF_REMAPS + [('odometry/filtered', 'odom')]),
        Node(package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
             name='pointcloud_to_laserscan',
             parameters=[os.path.join(cfg, 'pointcloud_to_laserscan.yaml')],
             remappings=[('cloud_in', 'lidar3d/points'), ('scan', 'scan_3d')]),
    ])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('ns', default_value='', description='Robot namespace'),
        DeclareLaunchArgument('x', default_value='-12.5'),
        DeclareLaunchArgument('y', default_value='-8.3'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('use_meshes', default_value='true',
                              description='true: Fusion 360 CAD meshes, false: primitive shapes'),
        OpaqueFunction(function=spawn),
    ])
