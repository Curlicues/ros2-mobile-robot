#!/usr/bin/env python3

import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource, AnyLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition, UnlessCondition


def generate_launch_description():
    # 1. Путь к стандартному launch-файлу slam_toolbox
    foxglove_arg = DeclareLaunchArgument('foxglove', default_value='false')
    stream_foxglove = LaunchConfiguration('foxglove')

    foxglove_dir = get_package_share_directory('foxglove_bridge')
    included_launch = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            os.path.join(foxglove_dir, 'launch', 'foxglove_bridge_launch.xml')
        ),
        condition=IfCondition(stream_foxglove)
    )

    slam_arg = DeclareLaunchArgument('slam_loc', default_value='false')
    localization = LaunchConfiguration('slam_loc')
    
    slam_toolbox_dir = get_package_share_directory('slam_toolbox')
    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_toolbox_dir, 'launch', 'online_sync_launch.py')
        ),
        launch_arguments={
            'slam_params_file': '/home/delchik/robot_project/robot_pc/slam_param.yaml',
            'use_sim_time': 'false',
        }.items(),
        condition=UnlessCondition(localization)
    )

    slam_localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_toolbox_dir, 'launch', 'localization_launch.py')
        ),
        launch_arguments={
            'slam_params_file': '/home/delchik/robot_project/robot_pc/slam_localization.yaml',
            'use_sim_time': 'false',
        }.items(),
        condition=IfCondition(localization)
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        parameters=[{'use_sim_time': False}],
        condition=UnlessCondition(stream_foxglove)
    )

    return LaunchDescription([
        foxglove_arg,
        included_launch,
        slam_arg,
        slam_launch,
        slam_localization,
        rviz_node,
    ])
