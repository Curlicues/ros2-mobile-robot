#!/usr/bin/env python3

import os
import time
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource, AnyLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition

def generate_launch_description():
    # 1. Путь к оригинальному лаунчу лидара
    ldlidar_arg = DeclareLaunchArgument('lidar', default_value='true')
    ldlidar_on = LaunchConfiguration('lidar')
    ldlidar_dir = get_package_share_directory('ldlidar_node')
    ldlidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ldlidar_dir, 'launch', 'ldlidar_with_mgr.launch.py')
        ),
        condition=IfCondition(ldlidar_on),
        launch_arguments={'use_sim_time': 'false'}.items(),
    )

    foxglove_arg = DeclareLaunchArgument('foxglove', default_value='false')
    stream_foxglove = LaunchConfiguration('foxglove')

    foxglove_dir = get_package_share_directory('foxglove_bridge')
    included_launch = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            os.path.join(foxglove_dir, 'launch', 'foxglove_bridge_launch.xml')
        ),
        condition=IfCondition(stream_foxglove)
    )

    # 3. Остальные ноды робота
    driver_node = Node(
        package='robot_driver',
        executable='robot_driver_node',
        name='robot_driver_node',
        output='screen',
        parameters=[{'use_sim_time': False}]
    )
    cam_arg = DeclareLaunchArgument('cam', default_value='true')
    camera_scale = DeclareLaunchArgument(
        'camera_scale', default_value='0.5', choices=['0.5', '1.0'],
        description='JPEG stream scale: 0.5 for 320x240, 1.0 for 640x480 recording',
    )
    cam_on = LaunchConfiguration('cam')
    cam_node = Node(
        package='usb_cam_publisher',
        executable='camera_node',
        name='camera_node',
        parameters=[{'width': 640, 'height': 480, 'publish_raw': False, 'target_fps': 15.0,
                     'scale': LaunchConfiguration('camera_scale')}],
        output='log',
        condition=IfCondition(cam_on)
    )

    # lidar_scan_node = Node(
    #     package='high_level',
    #     executable='scan_node',
    #     name='scan_node',
    #     output='log'
    # )

    lidar_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_ldlidar_tf',
        # Начало base_link — середина ведущей оси. Лидар на 20 мм позади неё.
        arguments=['-0.02', '0.0', '0.14', '-1.57', '0.0', '0.0', 'base_link', 'ldlidar_base'],
        parameters=[{'use_sim_time': False}],
        condition=IfCondition(ldlidar_on)
    )

    return LaunchDescription([
        ldlidar_arg,
        ldlidar_launch,
        foxglove_arg,
        included_launch,
        driver_node,
        cam_arg,
        camera_scale,
        cam_node,
        lidar_tf
        # lidar_scan_node
    ])
