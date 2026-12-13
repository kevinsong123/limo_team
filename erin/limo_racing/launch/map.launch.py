#!/usr/bin/env python3
"""[Q1 준비 1단계] 맵핑: Gazebo + slam_toolbox + 조교님 adapter + RViz

  ros2 launch limo_racing map.launch.py

다른 터미널에서 키보드로 한 바퀴 운전:
  ros2 run teleop_twist_keyboard teleop_twist_keyboard
한 바퀴(+출발점 1~2 m 더) 돌면 저장 + global path 생성:
  ros2 run limo_racing save_map
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, ExecuteProcess, TimerAction, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import ADAPTER  # noqa: E402


def generate_launch_description():
    share = get_package_share_directory('limo_racing')
    limo = get_package_share_directory('limo_car')
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(limo, 'launch', 'roboracer_sim.launch.py')),
        launch_arguments={'rviz': 'false'}.items())
    slam = Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
                output='screen', parameters=[os.path.join(share, 'config', 'slam.yaml'),
                                             {'use_sim_time': True}])
    adapter = ExecuteProcess(cmd=['python3', ADAPTER], name='ackermann_twist_adapter', output='screen')
    rviz = Node(package='rviz2', executable='rviz2', name='mapping_rviz', output='log',
                arguments=['-d', os.path.join(share, 'config', 'racing.rviz')],
                parameters=[{'use_sim_time': True}])
    return LaunchDescription([
        sim,
        adapter,
        TimerAction(period=5.0, actions=[slam]),
        TimerAction(period=6.0, actions=[rviz, LogInfo(msg=(
            '[limo_racing] MAPPING READY -> new terminal: '
            'ros2 run teleop_twist_keyboard teleop_twist_keyboard  (z: slower, i: forward)  '
            '| after one lap: ros2 run limo_racing save_map'))]),
    ])
