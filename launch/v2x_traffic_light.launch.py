"""Task 4 (Option 1): V2X traffic light at a 4-way intersection with 3 TurtleBot3.

    ros2 launch tb3_v2x v2x_traffic_light.launch.py
    ros2 launch tb3_v2x v2x_traffic_light.launch.py duration:=180 label:=emergency
    ros2 launch tb3_v2x v2x_traffic_light.launch.py emergency:=false duration:=180 label:=baseline

Args: gui, rviz (true), duration (s, 0 = until Ctrl+C), label (added to result names),
      emergency (true: robot3 is an emergency vehicle from emergency_start to emergency_end s),
      emergency_start (60), emergency_end (150), green (10 s), yellow (2 s), allred (1.5 s),
      loss (0.05), latency (0.05 s), range_v2v (6 m), range_i2v (5 m), cruise (0.18 m/s),
      priority (true; false = robot3 drives as an emergency vehicle but never asks the light),
      seed (0 = all robots start together; 1, 2, ... = random start delays up to 12 s),
      record (false: true saves an overhead-camera MP4 with the light state to ~/task4_results).
"""
import os
import random
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable,
                            TimerAction)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from tb3_v2x.common import SPAWN, robots

ARGS = {'gui': 'true', 'rviz': 'true', 'duration': '0', 'label': '', 'emergency': 'true',
        'emergency_robot': 'robot3', 'emergency_start': '60', 'emergency_end': '150',
        'green': '10', 'yellow': '2', 'allred': '1.5', 'loss': '0.05', 'latency': '0.05',
        'range_v2v': '6.0', 'range_i2v': '5.0', 'cruise': '0.18', 'record': 'false', 'priority': 'true', 'seed': '0'}


def _find(*cands):
    for c in cands:
        if os.path.exists(c):
            return c
    raise FileNotFoundError(f'none of {cands}')


def setup(context):
    lc = lambda k: LaunchConfiguration(k).perform(context)
    names = robots(3)
    model = 'burger'
    gz = get_package_share_directory('turtlebot3_gazebo')
    me = get_package_share_directory('tb3_v2x')
    sdf_src = os.path.join(gz, 'models', f'turtlebot3_{model}', 'model.sdf')
    try:
        desc = get_package_share_directory('turtlebot3_description')
    except Exception:
        desc = gz
    urdf = _find(os.path.join(gz, 'urdf', f'turtlebot3_{model}.urdf'),
                 os.path.join(desc, 'urdf', f'turtlebot3_{model}.urdf'))
    with open(urdf) as f:
        robot_desc = f.read()
    sim = {'use_sim_time': True}
    gazebo_ros = get_package_share_directory('gazebo_ros')
    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gazebo_ros, 'launch', 'gzserver.launch.py')),
            launch_arguments={'world': os.path.join(me, 'worlds', 'tb3_v2x.world')}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gazebo_ros, 'launch', 'gzclient.launch.py')),
            condition=IfCondition(LaunchConfiguration('gui'))),
    ]
    later = []
    em_on = lc('emergency').lower() == 'true'
    seed = int(lc('seed'))
    rng = random.Random(seed)
    delays = {n: (0.0 if seed == 0 else round(rng.uniform(0.0, 12.0), 1)) for n in names}
    for name in names:
        x, y, yaw = SPAWN[name]
        tree = ET.parse(sdf_src)
        for t in tree.getroot().iter('odometry_frame'):
            t.text = f'{name}/odom'
        for t in tree.getroot().iter('robot_base_frame'):
            t.text = f'{name}/base_footprint'
        for t in tree.getroot().iter('frame_name'):
            t.text = f'{name}/base_scan'
        sdf_path = f'/tmp/tb3_v2x_{name}.sdf'
        with open(sdf_path, 'w') as f:
            f.write('<?xml version="1.0" ?>\n' + ET.tostring(tree.getroot(), encoding='unicode'))
        actions += [
            Node(package='robot_state_publisher', executable='robot_state_publisher',
                 namespace=name, output='log',
                 parameters=[sim, {'robot_description': robot_desc, 'frame_prefix': f'{name}/'}]),
            Node(package='gazebo_ros', executable='spawn_entity.py', output='log',
                 arguments=['-entity', name, '-file', sdf_path, '-robot_namespace', name,
                            '-x', str(x), '-y', str(y), '-z', '0.01', '-Y', str(yaw)]),
            # shared "world" frame: each robot's odometry starts at its spawn pose
            Node(package='tf2_ros', executable='static_transform_publisher', output='log',
                 arguments=['--x', str(x), '--y', str(y), '--z', '0', '--yaw', str(yaw),
                            '--frame-id', 'world', '--child-frame-id', f'{name}/odom']),
        ]
        later.append(Node(
            package='tb3_v2x', executable='agent', name='agent', namespace=name, output='screen',
            parameters=[sim, {'robot': name, 'cruise': float(lc('cruise')),
                              'emergency': em_on and name == lc('emergency_robot'),
                              'emergency_start': float(lc('emergency_start')),
                              'emergency_end': float(lc('emergency_end')),
                              'request_priority': lc('priority').lower() == 'true',
                              'start_delay': delays[name]}]))
    later += [
        Node(package='tb3_v2x', executable='traffic_light', output='screen',
             parameters=[sim, {'green_s': float(lc('green')), 'yellow_s': float(lc('yellow')),
                               'allred_s': float(lc('allred'))}]),
        Node(package='tb3_v2x', executable='v2x_network', output='screen',
             parameters=[sim, {'loss_prob': float(lc('loss')), 'latency_s': float(lc('latency')),
                               'range_v2v': float(lc('range_v2v')),
                               'range_i2v': float(lc('range_i2v'))}]),
    ]
    metrics = Node(package='tb3_v2x', executable='metrics', output='screen',
                   parameters=[sim, {'duration_s': float(lc('duration')), 'label': lc('label')}])
    later.append(metrics)
    if lc('record').lower() == 'true':
        later.append(Node(package='tb3_v2x', executable='recorder', output='screen',
                          parameters=[sim, {'label': lc('label')}]))
    if lc('rviz').lower() == 'true':
        later.append(Node(package='rviz2', executable='rviz2', output='log',
                          arguments=['-d', os.path.join(me, 'rviz', 'v2x.rviz')],
                          parameters=[sim]))
    stop = RegisterEventHandler(OnProcessExit(target_action=metrics,
                                              on_exit=[EmitEvent(event=Shutdown())]))
    return actions + [TimerAction(period=8.0, actions=later), stop]


def generate_launch_description():
    return LaunchDescription(
        [SetEnvironmentVariable('TURTLEBOT3_MODEL', 'burger')] +
        [DeclareLaunchArgument(k, default_value=v) for k, v in ARGS.items()] +
        [OpaqueFunction(function=setup)])
