"""Launch the Gazebo race or the LIMO Ackermann race."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from limo_racing.drive_profile import drive_profile
from limo_racing.limo_driver_stop import require_stop_fix


def race_nodes(context):
    def argument(name):
        return LaunchConfiguration(name).perform(context)

    def number(name):
        value = argument(name)
        return float(value) if value else None

    profile = drive_profile(
        real=argument('real') == 'true',
        enable_motion=argument('enable_motion') == 'true',
        max_speed=number('max_speed'), wheelbase=number('wheelbase'), max_steer=number('max_steer'))
    real = profile.ackermann
    limo_twist = real and argument('limo_twist') == 'true'
    twist_hardware = limo_twist and profile.enable_motion
    if twist_hardware:
        require_stop_fix()
    drive_topic = '/cmd_vel' if limo_twist else '/limo/ack_cmd'
    require_amcl = real and argument('require_amcl') == 'true'
    reverse_speed = .12 if require_amcl else (0. if real else float(argument('reverse_speed')))
    clock = {'use_sim_time': not real}
    geometry = {'wheelbase': profile.wheelbase, 'max_steer': profile.max_steer}
    map_settings = {**clock, 'map_file': argument('map_file')}
    planning = {**map_settings, **geometry, 'max_speed': profile.max_speed}
    odom_topic = argument('odom_topic')
    odom_remap = [('/odom', odom_topic)] if odom_topic != '/odom' else []
    strategy = argument('drive_strategy')
    lite = argument('lite') == 'true'
    return [
        Node(package='limo_racing', executable='live_global', output='screen',
             remappings=odom_remap,
             parameters=[{**planning,
                          'lite': lite,
                          'wall_min_clearance': float(argument('wall_min_clearance')),
                          'wall_target_clearance': float(argument('wall_target_clearance'))}]),
        Node(package='limo_racing', executable='live_safety', output='screen',
             remappings=odom_remap,
             parameters=[{**map_settings, 'disable_wall_filter': require_amcl}]),
        Node(package='limo_racing', executable='live_local', output='screen',
             remappings=odom_remap,
             parameters=[{**planning, 'drive_strategy': strategy,
                          'replan_interval': .30 if lite else .18,
                          'disable_wall_filter': require_amcl}]),
        Node(package='limo_racing', executable='live_cmd_guard', output='screen',
             parameters=[{**clock, **geometry, 'ackermann': real, 'enable_motion': profile.enable_motion,
                          'limo_twist': limo_twist,
                          'max_speed': profile.max_speed,
                          'max_reverse_speed': reverse_speed if real else 0.}]),
        Node(package='limo_racing', executable='live_controller', output='screen',
             remappings=odom_remap,
             parameters=[{**clock, **geometry, 'max_speed': profile.max_speed,
                          'reverse_speed': reverse_speed,
                          'reverse_distance': .35 if require_amcl else .50,
                          'recovery_enabled': not real or require_amcl,
                          'reverse_timeout': 7.0 if require_amcl else 6.0,
                          'scan_base_frame': 'base_link' if real else '',
                          'hardware_cmd_topic': drive_topic if profile.enable_motion else '',
                          'limo_twist_control': twist_hardware,
                          'require_amcl': require_amcl,
                          'reuse_localization': require_amcl and argument('reuse_localization') == 'true',
                          'cmd_topic': '/live/controller_cmd',
                          'allow_legacy_start': False,
                          'drive_strategy': strategy,
                          'auto_start': not real and argument('auto_start') == 'true'}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map_file', default_value='',
                              description='YAML map override; otherwise use /map from localization'),
        DeclareLaunchArgument('real', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('enable_motion', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('limo_twist', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('odom_topic', default_value='/odom', choices=['/odom', '/wheel/odom']),
        DeclareLaunchArgument('max_speed', default_value=''),
        DeclareLaunchArgument('wheelbase', default_value=''),
        DeclareLaunchArgument('max_steer', default_value=''),
        DeclareLaunchArgument('wall_min_clearance', default_value='0.34'),
        DeclareLaunchArgument('wall_target_clearance', default_value='0.43'),
        DeclareLaunchArgument('reverse_speed', default_value='1.0'),
        DeclareLaunchArgument('auto_start', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('require_amcl', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('lite', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('reuse_localization', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('drive_strategy', default_value='race', choices=['race', 'global']),
        OpaqueFunction(function=race_nodes),
    ])
