"""Display Q1 map, AMCL /initialpose, RViz, without feeding the race controller.

IMPORTANT: do not also run static world->odom while AMCL owns map->odom.
map->world static is *display only*; default identity needs verification of
map/world alignment from the user's generated SLAM map.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    map_yaml = LaunchConfiguration('map')
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    rviz = LaunchConfiguration('rviz')
    static_world = LaunchConfiguration('static_world')
    map_world_x = LaunchConfiguration('map_world_x')
    map_world_y = LaunchConfiguration('map_world_y')
    map_world_yaw = LaunchConfiguration('map_world_yaw')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('map', default_value='/home/lcb/LIMO_GAZEBO/ws_limo_humble/maps/completemap.yaml'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('static_world', default_value='true'),
        DeclareLaunchArgument('map_world_x', default_value='0'),
        DeclareLaunchArgument('map_world_y', default_value='0'),
        DeclareLaunchArgument('map_world_yaw', default_value='0'),
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[{'yaml_filename': map_yaml, 'use_sim_time': use_sim_time}]),
        Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen',
             parameters=[{'use_sim_time': use_sim_time, 'global_frame_id': 'map',
                          'odom_frame_id': 'odom', 'base_frame_id': 'base_link',
                          'scan_topic': '/scan', 'tf_broadcast': True}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', output='screen',
             parameters=[{'use_sim_time': use_sim_time, 'autostart': True,
                          'node_names': ['map_server', 'amcl']}]),
        Node(package='tf2_ros', executable='static_transform_publisher',
             condition=IfCondition(static_world),
             arguments=['--x', map_world_x, '--y', map_world_y, '--z', '0',
                        '--roll', '0', '--pitch', '0', '--yaw', map_world_yaw,
                        '--frame-id', 'map', '--child-frame-id', 'world']),
        Node(package='rviz2', executable='rviz2', output='screen',
             parameters=[{'use_sim_time': use_sim_time}],
             arguments=['-d', PathJoinSubstitution([FindPackageShare('limo_racing'), 'rviz', 'localization.rviz'])],
             condition=IfCondition(rviz)),
    ])
