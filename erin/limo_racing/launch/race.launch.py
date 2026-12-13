#!/usr/bin/env python3
"""[Q1 / Q2 주행] Gazebo + 위치추정(map_server+AMCL) + global path + adapter + racer + RViz

  ros2 launch limo_racing race.launch.py                       # Q1 (장애물 없는 기본 트랙)
  ros2 launch limo_racing race.launch.py world:=/경로/xxx.world # Q2 (USB의 장애물 world)

"READY" 로그가 뜨면 다른 터미널에서 출발:
  ros2 run limo_racing go

옵션: v_max:=1.0  x:=0 y:=0 yaw:=0 (출발 위치; 맵핑 시작 위치 기준)  rviz:=false
      map:=...yaml raceline:=...csv
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, LogInfo, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import ADAPTER, MAP_YAML, RACELINE  # noqa: E402


def setup(context):
    A = lambda n: LaunchConfiguration(n).perform(context)
    share = get_package_share_directory('limo_racing')
    limo = get_package_share_directory('limo_car')
    world, map_yaml, raceline = A('world'), A('map'), A('raceline')
    x, y, yaw = float(A('x')), float(A('y')), float(A('yaw'))
    v_max = float(A('v_max'))
    for f, what in ((map_yaml, 'map'), (raceline, 'raceline')):
        if not os.path.isfile(f):
            raise RuntimeError('%s not found: %s  (run mapping + "ros2 run limo_racing save_map" first)'
                               % (what, f))
    if world and not os.path.isfile(world):
        raise RuntimeError('world file not found: ' + world)

    sim_args = {'rviz': 'false', 'spawn_x': str(x), 'spawn_y': str(y), 'spawn_yaw': str(yaw)}
    if world:
        sim_args['world'] = world
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(limo, 'launch', 'roboracer_sim.launch.py')),
        launch_arguments=sim_args.items())

    map_server = Node(package='nav2_map_server', executable='map_server', name='map_server',
                      output='screen', parameters=[{'use_sim_time': True, 'yaml_filename': map_yaml}])
    amcl = Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen',
                parameters=[os.path.join(share, 'config', 'amcl.yaml'),
                            {'initial_pose.x': x, 'initial_pose.y': y, 'initial_pose.yaw': yaw}])
    lifecycle = Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                     name='lifecycle_manager_localization', output='screen',
                     parameters=[{'use_sim_time': True, 'autostart': True, 'bond_timeout': 0.0,
                                  'node_names': ['map_server', 'amcl']}])
    gpath = Node(package='limo_racing', executable='global_path_publisher', name='global_path_publisher',
                 output='screen', parameters=[{'raceline_csv': raceline, 'use_sim_time': True}])
    racer = Node(package='limo_racing', executable='racer', name='racer', output='screen',
                 parameters=[{'raceline_csv': raceline, 'avoid': True, 'v_max': v_max,
                              'autostart': False, 'use_sim_time': True,
                              'debug_log': os.path.join(os.path.dirname(raceline), 'racer_debug.jsonl')}])
    adapter = ExecuteProcess(cmd=['python3', ADAPTER], name='ackermann_twist_adapter', output='screen')
    actions = [
        LogInfo(msg='[limo_racing] world=%s map=%s raceline=%s v_max=%.2f start=(%.2f,%.2f,%.2f)'
                % (world or '(default track)', map_yaml, raceline, v_max, x, y, yaw)),
        sim, adapter,
        TimerAction(period=6.0, actions=[map_server, amcl, lifecycle, gpath]),
        TimerAction(period=9.0, actions=[racer]),
    ]
    if A('rviz').lower() in ('true', '1'):
        actions.append(TimerAction(period=7.0, actions=[Node(
            package='rviz2', executable='rviz2', name='racing_rviz', output='log',
            arguments=['-d', os.path.join(share, 'config', 'racing.rviz')],
            parameters=[{'use_sim_time': True}])]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='', description='Q2 obstacle .world (empty = Q1 track)'),
        DeclareLaunchArgument('map', default_value=MAP_YAML),
        DeclareLaunchArgument('raceline', default_value=RACELINE),
        DeclareLaunchArgument('v_max', default_value='0.8'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=setup),
    ])
