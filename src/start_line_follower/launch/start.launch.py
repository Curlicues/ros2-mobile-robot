#!/usr/bin/env python3

# # старт
# ros2 service call /start_follower std_srvs/srv/Empty {}
# # стоп
# ros2 service call /stop_follower std_srvs/srv/Empty {}
import os
from launch import LaunchDescription
from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import AnyLaunchDescriptionSource

from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition

def generate_launch_description():
    foxglove_arg = DeclareLaunchArgument('foxglove', default_value='false')
    stream_foxglove = LaunchConfiguration('foxglove')

    foxglove_dir = get_package_share_directory('foxglove_bridge')
    included_launch = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            os.path.join(foxglove_dir, 'launch', 'foxglove_bridge_launch.xml')
        ),
        condition=IfCondition(stream_foxglove)
    )

    driver_node = Node(
        package='robot_driver',
        executable='robot_driver_node',
        name='robot_driver_node'
    )

    cam_node = Node(
        package='usb_cam_publisher',
        executable='camera_node',
        name='camera_node'
    )

    line_follower_node = Node(
        package='line_follower_core',
        executable='lf_node',
        name='lf_node'
    )

    return LaunchDescription([
        foxglove_arg,
        included_launch,
        driver_node,
        cam_node,
        line_follower_node
    ])
