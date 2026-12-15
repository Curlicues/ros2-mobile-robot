#!/usr/bin/env python3

import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource, AnyLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import AndSubstitution, LaunchConfiguration, PathJoinSubstitution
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

    nav_params = os.path.join(config, 'nav_param.yaml')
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

    room_dispatcher = Node(
        package='room_navigation', executable='room_dispatcher', output='screen',
        condition=IfCondition(AndSubstitution(LaunchConfiguration('nav'),
                                              LaunchConfiguration('room_commands'))),
        parameters=[{key: ParameterValue(LaunchConfiguration(key), value_type=str)
                     for key in ('rooms_file', 'interpreter', 'model_url', 'model_name')},
                    {'room_search': ParameterValue(LaunchConfiguration('room_search'),
                                                   value_type=bool)}],
    )

    room_preview = Node(
        package='room_navigation', executable='room_preview', output='screen',
        condition=IfCondition(LaunchConfiguration('room_preview')),
        parameters=[{'rooms_file': ParameterValue(LaunchConfiguration('rooms_file'),
                                                  value_type=str)}],
    )

    laya_node = Node(
        package='laya_control', executable='laya_control', output='screen',
        condition=IfCondition(LaunchConfiguration('laya')),
        parameters=[{'model_path': ParameterValue(LaunchConfiguration('laya_model_path'),
                                                  value_type=str)}],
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
        DeclareLaunchArgument('map_file', default_value=os.path.join(share, 'maps', '2_floor'),
                              description='Serialized SLAM graph path without extension'),
        DeclareLaunchArgument('room_search', default_value='false',
                              description='Search all planned views for find commands'),
        DeclareLaunchArgument('room_commands', default_value='false',
                              description='Accept room commands when Nav2 is enabled'),
        DeclareLaunchArgument('nav_params_file', default_value=nav_params),
        DeclareLaunchArgument('rooms_file', default_value=[LaunchConfiguration('map_file'), '_rooms.yaml'],
                              description='Room catalog for the active map'),
        DeclareLaunchArgument('interpreter', default_value='llm', choices=['phrases', 'llm']),
        DeclareLaunchArgument('model_url', default_value='http://localhost:9931/v1'),
        DeclareLaunchArgument('model_name', default_value='qwen3-vl-8b-instruct'),
        DeclareLaunchArgument('laya', default_value='false',
                              description='Observe the forward camera with Laya Vision'),
        DeclareLaunchArgument('laya_model_path', default_value='~/llm/global_models/laya-vision'),
        laya_node,
        slam_launch,
        slam_localization,
        navigation,
        DeclareLaunchArgument('room_preview', default_value='false',
                              description='Show room search viewpoints on the map'),
        room_preview,
        room_dispatcher,
        rviz_node,
    ])
