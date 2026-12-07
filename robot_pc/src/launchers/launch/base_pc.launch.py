#!/usr/bin/env python3

import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource, AnyLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.conditions import IfCondition, UnlessCondition


def generate_launch_description():
    share = get_package_share_directory('launchers')
    config = os.path.join(share, 'config')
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
            'slam_params_file': os.path.join(config, 'slam_param.yaml'),
            'use_sim_time': 'false',
        }.items(),
        condition=UnlessCondition(localization)
    )

    slam_localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_toolbox_dir, 'launch', 'localization_launch.py')
        ),
        launch_arguments={
            'slam_params_file': RewrittenYaml(
                source_file=os.path.join(config, 'slam_localization.yaml'),
                param_rewrites={'map_file_name': LaunchConfiguration('map_file')},
            ),
            'use_sim_time': 'false',
        }.items(),
        condition=IfCondition(localization)
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('nav2_bringup'), 'launch', 'navigation_launch.py'])),
        launch_arguments={
            'use_sim_time': 'false',
            'autostart': 'true',
            'params_file': LaunchConfiguration('nav_params_file'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('nav')),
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
        DeclareLaunchArgument('nav', default_value=localization,
                              description='Start Nav2 (defaults to the slam_loc setting)'),
        DeclareLaunchArgument('nav_params_file', default_value=os.path.join(config, 'nav_param.yaml')),
        DeclareLaunchArgument('map_file', default_value=os.path.join(share, 'maps', '2_floor'),
                              description='Serialized SLAM graph path without extension'),
        slam_launch,
        slam_localization,
        navigation,
        rviz_node,
    ])
