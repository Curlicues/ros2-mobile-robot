"""Start the apartment, simulated sensors, AMCL and Nav2 in a local ROS domain."""
import math
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml


def prepare_world(share, directory, scenario):
    scene = ET.parse(share / 'worlds/apartment.sdf')
    world = scene.getroot().find('world')
    if scenario != 'blocked':
        world.remove(world.find("model[@name='closed_door']"))
    if scenario == 'empty':
        world.remove(world.find("model[@name='green_cube']"))
    scene.write(directory / 'world.sdf', encoding='utf-8')

    # Rasterize wall collisions in map coordinates. The movable door is sensed live.
    walls = []
    for model in world.findall('model'):
        size = model.find("link[@name='wall']/collision/geometry/box/size")
        if size is not None and model.get('name') != 'closed_door':
            x, y = map(float, model.findtext('pose').split()[:2])
            dx, dy, _ = map(float, size.text.split())
            walls.append((x, y, dx / 2, dy / 2))
    resolution = 0.02
    width, height = 300, 150
    origin = [-2.75, -1.50, 0.0]
    pixels = bytearray()
    for row in range(height):
        y = origin[1] + (height - row - 0.5) * resolution
        for col in range(width):
            x = origin[0] + (col + 0.5) * resolution
            in_room = (-2.55 <= x <= -0.55 or 1.05 <= x <= 3.05) and abs(y) <= 1.30
            in_hall = -0.55 <= x <= 1.05 and abs(y) <= 0.65
            wall = any(abs(x - cx) <= rx and abs(y - cy) <= ry for cx, cy, rx, ry in walls)
            pixels.append(254 if (in_room or in_hall) and not wall else 0)
    (directory / 'map.pgm').write_bytes(f'P5\n{width} {height}\n255\n'.encode() + pixels)
    (directory / 'map.yaml').write_text(yaml.safe_dump(dict(
        image='map.pgm', resolution=resolution, origin=origin, negate=0,
        occupied_thresh=0.65, free_thresh=0.25, mode='trinary')))


def start(context):
    share = Path(get_package_share_directory('robot_sim'))
    nav = Path(get_package_share_directory('nav2_bringup'))
    tmp = tempfile.TemporaryDirectory(prefix='robot_sim_')
    directory = Path(tmp.name)
    scenario = LaunchConfiguration('scenario').perform(context)
    prepare_world(share, directory, scenario)

    # Keep Jazzy's installed bringup defaults for the other lifecycle servers.
    params = yaml.safe_load((nav / 'params/nav2_params.yaml').read_text())
    def settings(node):
        return params[node]['ros__parameters']

    settings('amcl').update(base_frame_id='base_link', scan_topic='/ldlidar_node/scan',
                            update_min_d=0.04, update_min_a=0.05,
                            set_initial_pose=True, initial_pose=dict(x=0.0, y=0.0, z=0.0, yaw=0.0))
    for name in ('local_costmap', 'global_costmap'):
        p = params[name][name]['ros__parameters']
        p.pop('robot_radius', None)
        p['footprint'] = '[[0.07,0.12],[0.07,-0.12],[-0.15,-0.12],[-0.15,0.12]]'
        p['inflation_layer'].update(inflation_radius=0.22, cost_scaling_factor=6.0)
        layer = 'voxel_layer' if name == 'local_costmap' else 'obstacle_layer'
        p[layer]['scan']['topic'] = '/ldlidar_node/scan'
    controller = settings('controller_server')
    controller['FollowPath'] = dict(
        plugin='nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
        desired_linear_vel=0.20, lookahead_dist=0.25, rotate_to_heading_angular_vel=0.8)
    controller['general_goal_checker'].update(xy_goal_tolerance=0.08, yaw_goal_tolerance=0.10)
    controller['progress_checker']['required_movement_radius'] = 0.10
    settings('planner_server')['GridBased'].update(tolerance=0.08, allow_unknown=False)
    monitor = settings('collision_monitor')
    monitor['base_frame_id'] = 'base_link'
    monitor['scan'].update(topic='/ldlidar_node/scan', min_height=0.0)
    params_file = directory / 'navigation.yaml'
    params_file.write_text(yaml.safe_dump(params))

    def nav_launch(filename, **extra):
        args = dict(use_sim_time='true', use_composition='False',
                    params_file=str(params_file), **extra)
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(nav / 'launch' / filename)), launch_arguments=args.items())

    def transform(child, xyz, rpy):
        return Node(package='tf2_ros', executable='static_transform_publisher',
                    name='base_to_' + child, parameters=[{'use_sim_time': True}],
                    arguments=['--frame-id', 'base_link', '--child-frame-id', child,
                               '--x', str(xyz[0]), '--y', str(xyz[1]), '--z', str(xyz[2]),
                               '--roll', str(rpy[0]), '--pitch', str(rpy[1]), '--yaw', str(rpy[2])])

    gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
    gz = ['gz', 'sim', '-r'] + ([] if gui else ['-s', '--headless-rendering'])
    return [
        SetEnvironmentVariable('ROS_DOMAIN_ID', LaunchConfiguration('domain')),
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
        SetEnvironmentVariable('ROS_STATIC_PEERS', ''),
        SetEnvironmentVariable('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp'),
        SetEnvironmentVariable('CYCLONEDDS_URI', '<CycloneDDS><Domain><General><Interfaces>'
                               '<NetworkInterface name="lo"/></Interfaces></General></Domain></CycloneDDS>'),
        SetEnvironmentVariable('GZ_IP', '127.0.0.1'),
        SetEnvironmentVariable('GZ_PARTITION', directory.name),
        ExecuteProcess(cmd=gz + [str(directory / 'world.sdf')], output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[{'config_file': str(share / 'config/bridge.yaml'), 'use_sim_time': True}]),
        transform('ldlidar_base', (0.02, 0, 0.14), (0, 0, -math.pi / 2)),
        transform('camera_optical_frame', (0.065, 0, 0.050), (-math.pi / 2, 0, -math.pi / 2)),
        nav_launch('localization_launch.py', map=str(directory / 'map.yaml')),
        nav_launch('navigation_launch.py'),
        Node(package='robot_sim', executable='find_cube', output='screen',
             condition=IfCondition(LaunchConfiguration('search')),
             parameters=[{'use_sim_time': True, **{
                 key: ParameterValue(LaunchConfiguration(key), value_type=str)
                 for key in ('mission', 'interpreter', 'model_url', 'model_name')}}]),
        RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=lambda context: tmp.cleanup())])),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scenario', default_value='found', choices=['found', 'empty', 'blocked']),
        DeclareLaunchArgument('mission', default_value='workshop',
                              choices=['workshop', 'two_rooms', 'interactive']),
        DeclareLaunchArgument('interpreter', default_value='phrases', choices=['phrases', 'llm']),
        DeclareLaunchArgument('model_url', default_value='http://localhost:9931/v1'),
        DeclareLaunchArgument('model_name', default_value='qwen3-vl-8b-instruct'),
        DeclareLaunchArgument('gui', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('search', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('domain', default_value='71', description='Dedicated local simulation domain'),
        OpaqueFunction(function=start),
    ])
