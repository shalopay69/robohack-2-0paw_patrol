"""Physical Go1 sensors, mapping and navigation on ROS time."""

import json
from math import isfinite
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml

from onsite.task2_contract import CAMERA_TOPICS


ROOT = Path(__file__).resolve().parents[1]


def physical_nodes(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    offset = list(map(float, value('lidar_xyz').split()))
    if len(offset) != 3 or not all(map(isfinite, offset)):
        raise ValueError('lidar_xyz must contain three finite coordinates')
    enabled = value('enable_motion') == 'true'
    mode = value('mode')
    processes = [
        Node(package='ldlidar_stl_ros2', executable='ldlidar_stl_ros2_node',
             name='task2_lidar', output='screen', parameters=[{
                 'product_name': value('lidar_model'), 'topic_name': 'scan',
                 'frame_id': 'base_scan', 'port_name': value('lidar_port'),
                 'port_baudrate': 230400, 'enable_angle_crop_func': False,
                 'laser_scan_dir': value('lidar_ccw') == 'true',
             }]),
        Node(package='tf2_ros', executable='static_transform_publisher', name='task2_lidar_tf',
             arguments=['--x', str(offset[0]), '--y', str(offset[1]), '--z', str(offset[2]),
                        '--frame-id', 'trunk', '--child-frame-id', 'base_scan']),
        Node(package='realsense2_camera', executable='realsense2_camera_node', name='camera',
             output='screen', parameters=[{'camera_name': 'camera', 'enable_color': True,
                                            'enable_depth': False, 'enable_sync': False,
                                            'rgb_camera.color_profile': '640,480,15'}]),
        ExecuteProcess(cmd=['python3', str(ROOT / 't5_aruco.py'), '--ros-args',
                            '-p', 'use_sim_time:=false', '-p', 'compressed:=true',
                            '-p', f'image_topics:={json.dumps(CAMERA_TOPICS)}'], output='screen'),
    ]
    if mode == 'sensors':
        if enabled:
            raise ValueError('The sensors profile does not run the motion driver')
        return supervise(processes)

    processes += [
        Node(package='tf2_ros', executable='static_transform_publisher', name='task2_imu_tf',
             arguments=['--frame-id', 'trunk', '--child-frame-id', 'imu_link']),
        ExecuteProcess(cmd=['python3', '-m', 'onsite.task2_highlevel',
                            '--ros-args', '-p', f'enable_motion:={str(enabled).lower()}',
                            '-p', f'local_ip:={value("robot_lan_ip")}'], output='screen'),
        ExecuteProcess(cmd=['python3', '-c', 'from t4_node import main; main(False)',
                            '--ros-args', '-p', f'lidar_offset:={json.dumps(offset)}'], output='screen'),
    ]
    if mode == 'mapping':
        processes.append(Node(package='slam_toolbox', executable='async_slam_toolbox_node',
                              name='slam_toolbox', output='screen', parameters=[{
                                  'use_sim_time': False, 'mode': 'mapping', 'scan_topic': '/scan',
                                  'base_frame': 'trunk', 'odom_frame': 'odom', 'map_frame': 'map',
                                  'resolution': 0.05, 'minimum_travel_distance': 0.12,
                                  'minimum_travel_heading': 0.12, 'max_laser_range': 8.0,
                              }]))
    else:
        map_path = Path(value('map_yaml'))
        if not map_path.is_file():
            raise ValueError(f'Saved map does not exist: {map_path}')
        processes.extend(localization(map_path))
        processes.extend(navigation(value('inspection_poses')))
    return supervise(processes)


def localization(map_path):
    return [
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             parameters=[{'use_sim_time': False, 'yaml_filename': str(map_path)}], output='screen'),
        Node(package='nav2_amcl', executable='amcl', name='amcl',
             parameters=[{'use_sim_time': False, 'base_frame_id': 'trunk', 'odom_frame_id': 'odom',
                          'global_frame_id': 'map', 'scan_topic': '/scan',
                          'robot_model_type': 'nav2_amcl::OmniMotionModel',
                          'update_min_d': 0.08, 'update_min_a': 0.08}], output='screen'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization',
             parameters=[{'use_sim_time': False, 'autostart': True, 'node_names': ['map_server', 'amcl']}],
             output='screen'),
    ]


def navigation(inspection_poses):
    namespace = 't5_nav2'
    params = RewrittenYaml(
        source_file=str(ROOT / 't5_nav2.yaml'), root_key=namespace, convert_types=True,
        param_rewrites={'use_sim_time': 'false',
                        'local_costmap.local_costmap.ros__parameters.obstacle_layer.lidar.topic': '/scan'},
    )
    nodes = [
        Node(package=package, executable=name, name=name, namespace=namespace,
             parameters=[params], remappings=[('cmd_vel', '/cmd_vel')], output='screen')
        for package, name in (('nav2_controller', 'controller_server'), ('nav2_planner', 'planner_server'),
                              ('nav2_behaviors', 'behavior_server'))
    ]
    nodes.extend([
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
             namespace=namespace, parameters=[params, {
                 'default_nav_to_pose_bt_xml': str(ROOT / 't5_navigate.xml'),
                 'default_nav_through_poses_bt_xml': str(ROOT / 't5_navigate_through.xml'),
             }], output='screen'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', namespace=namespace, parameters=[params], output='screen'),
        ExecuteProcess(cmd=['python3', '-c', 'from t5_goal import main; main(False)',
                            '--ros-args', '-p', f'inspection_poses:={json.dumps(inspection_poses)}'], output='screen'),
    ])
    return nodes


def supervise(processes):
    return [
        *[RegisterEventHandler(OnProcessExit(
            target_action=process,
            on_exit=[EmitEvent(event=Shutdown(reason='A physical Go1 component exited'))],
        )) for process in processes],
        *processes,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='sensors', choices=['sensors', 'mapping', 'navigation']),
        DeclareLaunchArgument('enable_motion', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('robot_lan_ip', default_value='192.168.123.200'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('lidar_model', default_value='LDLiDAR_LD19'),
        DeclareLaunchArgument('lidar_ccw', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('lidar_xyz', default_value='0.22 0.0 0.11'),
        DeclareLaunchArgument('map_yaml', default_value='/maps/arena.yaml'),
        DeclareLaunchArgument('inspection_poses', default_value='[]'),
        OpaqueFunction(function=physical_nodes),
    ])
