"""Start controller + independent /cmd_vel watchdog. Global/Local must run first."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('max_speed',default_value='1.0'),
        DeclareLaunchArgument('reverse_speed',default_value='1.0'),
        DeclareLaunchArgument('auto_start',default_value='false'),
        Node(package='limo_racing',executable='live_cmd_guard',output='screen',
             parameters=[{'use_sim_time':True}]),
        Node(package='limo_racing',executable='live_controller',output='screen',
             parameters=[{'use_sim_time':True,'max_speed':LaunchConfiguration('max_speed'),
                          'reverse_speed':LaunchConfiguration('reverse_speed'),
                          'cmd_topic':'/live/controller_cmd',
                          'allow_legacy_start':False,
                          'auto_start':ParameterValue(LaunchConfiguration('auto_start'),value_type=bool)}]),
    ])
