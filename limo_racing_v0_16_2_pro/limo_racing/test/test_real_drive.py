import importlib.util
import math
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace as NS

import numpy as np
import pytest

from limo_racing.drive_profile import drive_profile
from limo_racing.continuity_policy import needs_local_rejoin, route_priority
from limo_racing.guard_policy import ackermann_command, forward_ackermann
from limo_racing.live_console import launch_args
from limo_racing.localization import launch_cmd
from limo_racing.safety import front_obstacle_distance


def test_real_console_targets_preview_until_motion_selected():
    preview = launch_args('race', '', .34, .43, drive_profile(real=True))
    assert {'real:=true', 'enable_motion:=false', 'auto_start:=false',
            'reverse_speed:=0.0', 'max_speed:=0.2'} <= set(preview)
    enabled = launch_args('global', '', .34, .43, drive_profile(real=True, enable_motion=True))
    assert 'enable_motion:=true' in enabled
    assert drive_profile().wheelbase == .24
    with pytest.raises(ValueError, match='requires real mode'):
        drive_profile(enable_motion=True)


def test_real_localization_applies_wall_time_without_world_transform():
    args = launch_cmd('/home/wego/maps/track.yaml', rviz=False, real=True)
    assert {'map:=/home/wego/maps/track.yaml', 'use_sim_time:=false',
            'static_world:=false', 'rviz:=false'} <= set(args)


def test_race_console_launches_one_disarmed_session_with_the_saved_map():
    args = launch_args('race', '/maps/track.yaml', .34, .43,
                       drive_profile(real=True, enable_motion=True), standalone=True)
    assert args[:4] == ['ros2', 'launch', 'limo_racing', 'real_race.launch.py']
    assert {'map_file:=/maps/track.yaml', 'rviz:=false', 'enable_motion:=true',
            'drive_strategy:=race'} <= set(args)
    assert 'auto_start:=true' not in args
    twist = drive_profile(real=True, enable_motion=True, limo_twist=True)
    assert {'limo_twist:=true', 'odom_topic:=/wheel/odom'} <= set(
        launch_args('race', '/maps/track.yaml', .34, .43, twist, standalone=True,
                    odom_topic='/wheel/odom'))


def test_off_route_vehicle_waits_for_a_local_rejoin():
    segment = np.array([(0., 0.), (1., 0.)])
    assert needs_local_rejoin((0., .42, 0.), segment)
    assert needs_local_rejoin((0., .02, math.pi / 2), segment)
    assert not needs_local_rejoin((0., .02, 0.), segment)
    assert route_priority('race', 'GLOBAL', False, must_rejoin=True) == ()
    assert route_priority('race', 'GLOBAL', True, must_rejoin=True) == ('LOCAL',)


@pytest.mark.parametrize('direction', (1., -1.))
def test_ackermann_preserves_curvature_when_capping_speed(direction):
    wheelbase = .20
    steer = direction * .31
    speed = .6
    yaw_rate = speed * math.tan(steer) / wheelbase
    converted_speed, converted_steer = forward_ackermann(speed, yaw_rate, wheelbase, .2, .42)
    assert converted_speed == .2
    assert converted_steer == pytest.approx(steer)


@pytest.mark.parametrize('steer', (.3, -.3))
def test_single_session_caps_reverse_and_preserves_steering_sign(steer):
    speed = -.4
    yaw_rate = speed * math.tan(steer) / .20
    reverse_speed, reverse_steer = ackermann_command(speed, yaw_rate, .20, .20, .42, .12)
    assert reverse_speed == -.12
    assert reverse_steer == pytest.approx(steer)


@pytest.mark.parametrize('speed,yaw_rate', ((0., 1.), (-.2, .5), (.2, math.nan), (math.inf, 0.)))
def test_zero_reverse_and_corrupt_commands_stop(speed, yaw_rate):
    assert forward_ackermann(speed, yaw_rate, .20, .20, .42) == (0., 0.)


def test_steering_and_front_scan_limits():
    assert forward_ackermann(.2, 2., .20, .20, .42) == (.2, .42)
    scan = NS(angle_min=0., angle_increment=math.pi, ranges=[2., .4], range_min=.1, range_max=8.)
    assert front_obstacle_distance(scan) == 2.
    assert front_obstacle_distance(scan, sensor_yaw=math.pi) == .4


def stub_module(monkeypatch, name, **attrs):
    mod = ModuleType(name)
    mod.__dict__.update(attrs)
    monkeypatch.setitem(sys.modules, name, mod)


def load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_one_launch_passes_saved_map_to_both_localization_and_racing(monkeypatch):
    stub_module(monkeypatch, 'launch', LaunchDescription=list)
    stub_module(monkeypatch, 'launch.actions',
                DeclareLaunchArgument=lambda name, default_value=None: (name, default_value),
                IncludeLaunchDescription=lambda path, launch_arguments: (path[-1], dict(launch_arguments)))
    stub_module(monkeypatch, 'launch.launch_description_sources',
                PythonLaunchDescriptionSource=lambda path: path)
    stub_module(monkeypatch, 'launch.substitutions',
                LaunchConfiguration=lambda name: ('config', name),
                PathJoinSubstitution=lambda parts: parts)
    stub_module(monkeypatch, 'launch_ros.substitutions', FindPackageShare=lambda pkg: pkg)
    path = Path(__file__).resolve().parents[1] / 'launch' / 'real_race.launch.py'
    localization, racing = load_module('test_integrated_launch', path).generate_launch_description()[-2:]
    assert localization[0] == 'localization.launch.py'
    assert racing[0] == 'live_race.launch.py'
    assert localization[1]['map'] == racing[1]['map_file'] == ('config', 'map_file')
    assert localization[1]['use_sim_time'] == localization[1]['static_world'] == 'false'
    assert racing[1]['auto_start'] == 'false'
    assert racing[1]['require_amcl'] == 'true'


def test_real_launch_shares_geometry_clock_and_arming_with_all_nodes(monkeypatch):
    stub_module(monkeypatch, 'launch', LaunchDescription=list)
    stub_module(monkeypatch, 'launch.actions',
                DeclareLaunchArgument=lambda name, default_value, **_: (name, default_value),
                OpaqueFunction=lambda function: function)

    class Config:
        def __init__(self, name):
            self.name = name

        def perform(self, context):
            return context[self.name]

    stub_module(monkeypatch, 'launch.substitutions', LaunchConfiguration=Config)
    stub_module(monkeypatch, 'launch_ros.actions', Node=NS)
    path = Path(__file__).resolve().parents[1] / 'launch' / 'live_race.launch.py'
    launch = load_module('test_real_race_launch', path)
    monkeypatch.setattr(launch, 'require_stop_fix', lambda: None)
    description = launch.generate_launch_description()
    defaults = dict(description[:-1])

    for real, motion, amcl in ((False, False, False), (True, False, False),
                               (True, True, False), (True, True, True)):
        nodes = description[-1]({**defaults, 'real': str(real).lower(),
                                  'enable_motion': str(motion).lower(), 'auto_start': 'true',
                                  'require_amcl': str(amcl).lower()})
        params = {node.executable: node.parameters[0] for node in nodes}
        assert all(node['use_sim_time'] is not real for node in params.values())
        control = params['live_controller']
        guard = params['live_cmd_guard']
        assert guard['ackermann'] is real
        assert guard['enable_motion'] is motion
        assert control['auto_start'] is not real
        assert control['recovery_enabled'] is (not real or amcl)
        if amcl:
            assert control['reverse_distance'] == .35
            assert control['reverse_speed'] == guard['max_reverse_speed'] == .12
        assert control['hardware_cmd_topic'] == ('/limo/ack_cmd' if motion else '')
        for name in ('live_global', 'live_local', 'live_cmd_guard'):
            assert params[name]['wheelbase'] == control['wheelbase']
            assert params[name]['max_steer'] == control['max_steer']
            assert params[name]['max_speed'] == control['max_speed']
    twist_nodes = description[-1]({**defaults, 'real': 'true', 'require_amcl': 'true',
                                   'enable_motion': 'true', 'limo_twist': 'true',
                                   'odom_topic': '/wheel/odom'})
    params = {node.executable: node.parameters[0] for node in twist_nodes}
    assert params['live_controller']['hardware_cmd_topic'] == '/cmd_vel'
    assert params['live_controller']['limo_twist_control']
    assert params['live_cmd_guard']['limo_twist']
    assert not params['live_cmd_guard']['use_sim_time']
    for node in twist_nodes:
        if node.executable != 'live_cmd_guard':
            assert node.remappings == [('/odom', '/wheel/odom')]


@pytest.mark.parametrize('motion,twist,topic', (
    (False, False, '/live/ackermann_preview'), (True, False, '/limo/ack_cmd'),
    (False, True, '/live/twist_preview'), (True, True, '/cmd_vel'),
))
def test_guard_uses_one_output_and_stops_stale_commands(monkeypatch, motion, twist, topic):
    class Twist:
        def __init__(self, speed=0., yaw=0.):
            self.linear = NS(x=speed)
            self.angular = NS(z=yaw)

    class FakeNode:
        def __init__(self, name):
            self.params = {'ackermann': True, 'enable_motion': motion, 'limo_twist': twist}
            self.published = []
            self.mode_published = []

        def declare_parameter(self, name, default):
            self.params.setdefault(name, default)

        def get_parameter(self, name):
            return NS(value=self.params[name])

        def create_subscription(self, *_):
            pass

        def create_publisher(self, _type, output, _depth):
            if output == '/live/limo_ackermann_ok':
                return NS(publish=self.mode_published.append)
            self.output = output
            return NS(publish=self.published.append)

        def create_timer(self, *_args, **_kwargs):
            pass

        def get_logger(self):
            return NS(info=lambda *_: None, warning=lambda *_: None)

    stub_module(monkeypatch, 'rclpy')
    stub_module(monkeypatch, 'rclpy.clock', Clock=NS, ClockType=NS(STEADY_TIME=1))
    stub_module(monkeypatch, 'rclpy.node', Node=FakeNode)
    stub_module(monkeypatch, 'geometry_msgs.msg', Twist=Twist)
    stub_module(monkeypatch, 'std_msgs.msg', Bool=NS)
    if twist:
        monkeypatch.setitem(sys.modules, 'ackermann_msgs.msg', None)
        stub_module(monkeypatch, 'limo_msgs.msg', LimoStatus=NS)
    else:
        stub_module(monkeypatch, 'ackermann_msgs.msg', AckermannDrive=NS)
    path = Path(__file__).resolve().parents[1] / 'limo_racing' / 'cmd_guard.py'
    guard_module = load_module('limo_racing.test_guard_module', path)
    clock = [10.]
    monkeypatch.setattr(guard_module, 'time', NS(monotonic=lambda: clock[0]))
    guard = guard_module.CommandGuard()
    assert guard.output == topic
    def last_speed():
        last = guard.published[-1]
        return last.linear.x if twist else last.speed

    guard.on_cmd(Twist(.8, .5))
    guard.on_active(NS(data=True))
    guard.tick()
    assert last_speed() == 0.
    if twist and motion:
        guard.on_cmd(Twist(.8, .5))
        guard.tick()
        assert last_speed() == 0.
        guard.on_mode(NS(motion_mode=1, error_code=0))
    guard.on_cmd(Twist(.8, .5))
    guard.tick()
    assert last_speed() == .20
    if twist:
        assert guard.published[-1].angular.z == pytest.approx(.5 * .20 / .8)
    else:
        assert guard.published[-1].steering_angle == pytest.approx(math.atan2(.2*.5, .8))
    if twist and motion:
        guard.on_mode(NS(motion_mode=0, error_code=0))
        guard.tick()
        assert last_speed() == 0. and not guard.mode_published[-1].data
        clock[0] += .51
        guard.on_cmd(Twist(.8, .5))
        guard.on_active(NS(data=True))
        guard.tick()
        assert last_speed() == 0. and not guard.mode_published[-1].data
    clock[0] += .36
    guard.tick()
    assert last_speed() == 0.
    guard.on_cmd(Twist(.2, .1))
    guard.on_active(NS(data=True))
    guard.tick()
    guard.on_active(NS(data=False))
    assert last_speed() == 0.
