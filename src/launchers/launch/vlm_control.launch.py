#!/usr/bin/env python3

import os
import time
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # 1. Путь к оригинальному лаунчу лидара
    ldlidar_dir = get_package_share_directory('ldlidar_node')
    ldlidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ldlidar_dir, 'launch', 'ldlidar_with_mgr.launch.py')
        )
    )

    # 3. Остальные ноды робота
    driver_node = Node(
        package='robot_driver',
        executable='robot_driver_node',
        name='robot_driver_node',
        output='screen'
    )

    cam_node = Node(
        package='usb_cam_publisher',
        executable='camera_node',
        name='camera_node',
        parameters=[{'width': 640, 'height': 480}],
        output='log'
    )

    lidar_scan_node = Node(
        package='high_level',
        executable='scan_node',
        name='scan_node',
        output='log'
    )

    return LaunchDescription([
        ldlidar_launch,
        driver_node,
        cam_node,
        lidar_scan_node
    ])
