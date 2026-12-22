"""Nav2 stack for ONE robot (localization + navigation + safety), namespaced.

    ros2 launch amr_bringup nav2.launch.py ns:=robot1 x:=-12.5 y:=-8.3 yaw:=0.0

Started inside namespace `ns` (TF on <ns>/tf):
  localization : map_server, amcl                     (initial pose = x, y, yaw)
  navigation   : planner (Smac 2D), controller (RotationShim + RPP), smoother,
                 behaviors, bt_navigator, waypoint_follower, velocity_smoother,
                 collision_monitor (2D LiDAR safety stop)
  two lifecycle managers that bring the nodes up in order.

Velocity chain: controller -> cmd_vel_nav -> velocity_smoother -> cmd_vel_smoothed
-> collision_monitor -> cmd_vel -> Gazebo.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch_ros.actions import Node, PushRosNamespace, SetParameter
from nav2_common.launch import ReplaceString, RewrittenYaml

TF = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
LOCALIZATION = ['map_server', 'amcl']
NAVIGATION = ['controller_server', 'smoother_server', 'planner_server', 'behavior_server',
              'bt_navigator', 'waypoint_follower', 'velocity_smoother', 'collision_monitor']


def nav_stack(context):
    lc = context.launch_configurations
    ns = lc['ns']
    bringup = get_package_share_directory('amr_bringup')

    # 1) <robot_namespace> -> "/robot1" (or ""), 2) node keys under the namespace
    params = ReplaceString(source_file=lc['params_file'],
                           replacements={'<robot_namespace>': f'/{ns}' if ns else ''})
    params = RewrittenYaml(source_file=params, root_key=ns, param_rewrites={},
                           convert_types=True).perform(context)

    def node(pkg, exe, name=None, remaps=(), extra=None, ros_args=None):
        p = [params] + ([extra] if extra else [])
        return Node(package=pkg, executable=exe, name=name or exe, output='screen',
                    parameters=p, remappings=TF + list(remaps), ros_arguments=ros_args)

    # The local costmap's voxel layer prints "Sensor origin ... is out of map bounds ... cannot
    # raytrace for it" about 10x/s for the depth camera on some runs (cause not found; it only
    # means that camera's clearing rays are skipped, the LiDARs still clear). Hide it by setting
    # that one logger to ERROR: real costmap errors stay visible. Logger name = namespace.node.
    costmap_logger = (f'{ns}.' if ns else '') + 'local_costmap.local_costmap'

    initial_pose = {'initial_pose.x': float(lc['x']), 'initial_pose.y': float(lc['y']),
                    'initial_pose.yaw': float(lc['yaw'])}
    cmd_vel_nav = [('cmd_vel', 'cmd_vel_nav')]

    return [GroupAction([
        PushRosNamespace(ns),
        SetParameter('use_sim_time', True),
        # ---- localization
        node('nav2_map_server', 'map_server', extra={'yaml_filename': lc['map']}),
        node('nav2_amcl', 'amcl', extra=initial_pose),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', output='screen',
             parameters=[{'autostart': True, 'node_names': LOCALIZATION}]),
        # ---- navigation
        node('nav2_controller', 'controller_server', remaps=cmd_vel_nav,
             ros_args=['--log-level', f'{costmap_logger}:=error']),
        node('nav2_smoother', 'smoother_server'),
        node('nav2_planner', 'planner_server'),
        node('nav2_behaviors', 'behavior_server', remaps=cmd_vel_nav),
        node('nav2_bt_navigator', 'bt_navigator', extra={
            # our through-poses tree: drops passed via-points reliably (see the XML header)
            'default_nav_through_poses_bt_xml': os.path.join(bringup, 'config', 'navigate_through_poses.xml')}),
        node('nav2_waypoint_follower', 'waypoint_follower'),
        node('nav2_velocity_smoother', 'velocity_smoother', remaps=cmd_vel_nav),
        node('nav2_collision_monitor', 'collision_monitor'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[{'autostart': True, 'node_names': NAVIGATION,
                          'bond_timeout': 10.0}]),
    ])]


def generate_launch_description():
    bringup = get_package_share_directory('amr_bringup')
    return LaunchDescription([
        DeclareLaunchArgument('ns', default_value=''),
        DeclareLaunchArgument('x', default_value='-12.5'),
        DeclareLaunchArgument('y', default_value='-8.3'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('map', default_value=os.path.join(bringup, 'maps', 'warehouse.yaml')),
        DeclareLaunchArgument('params_file', default_value=os.path.join(bringup, 'config', 'nav2.yaml')),
        OpaqueFunction(function=nav_stack),
    ])
