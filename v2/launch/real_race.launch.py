"""Own map_server, AMCL, and the real race stack in one launch session."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    race_args = {
        'enable_motion': 'false',
        'limo_twist': 'false',
        'odom_topic': '/odom',
        'max_speed': '0.20',
        'wheelbase': '0.20',
        'max_steer': '0.42',
        'wall_min_clearance': '0.34',
        'wall_target_clearance': '0.43',
        'drive_strategy': 'race',
        'lite': 'false',
        'reuse_localization': 'false',
    }
    args = {'map_file': None, 'rviz': 'false', 'start_localization': 'true', **race_args}
    declarations = [
        DeclareLaunchArgument(name) if default is None
        else DeclareLaunchArgument(name, default_value=default)
        for name, default in args.items()
    ]
    def include(name, arguments, condition=None):
        path = PathJoinSubstitution([FindPackageShare('limo_racing'), 'launch', name])
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(path), launch_arguments=arguments.items(), condition=condition)

    localization = include('localization.launch.py', {
        'map': LaunchConfiguration('map_file'),
        'use_sim_time': 'false',
        'static_world': 'false',
        'rviz': LaunchConfiguration('rviz'),
    }, IfCondition(LaunchConfiguration('start_localization')))
    racing = include('live_race.launch.py', {
        **{name: LaunchConfiguration(name) for name in race_args},
        'map_file': LaunchConfiguration('map_file'),
        'real': 'true',
        'auto_start': 'false',
        'require_amcl': 'true',
    })
    return LaunchDescription([*declarations, localization, racing])
