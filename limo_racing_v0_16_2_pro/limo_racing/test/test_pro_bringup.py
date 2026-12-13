import sys
from types import ModuleType, SimpleNamespace

import pytest

from limo_racing import pro_bringup


class FakeProcess:
    pid = 137

    def poll(self):
        return None


def stub_module(monkeypatch, name, **attrs):
    module = ModuleType(name)
    module.__dict__.update(attrs)
    monkeypatch.setitem(sys.modules, name, module)


@pytest.mark.parametrize('output,frame,preexisting,expected', (
    ('/cmd_vel', 'odom', None, 'success'),
    ('/limo/ack_cmd', 'odom', None, 'success'),
    ('/cmd_vel', 'wrong_frame', None, '차체 준비 시간 초과'),
    ('/cmd_vel', 'odom', '/map', '기존 차체'),
))
def test_pro_waits_for_fresh_scan_odom_tf_and_driver(monkeypatch, tmp_path, output, frame,
                                                preexisting, expected):
    clock = 0.
    process = FakeProcess()
    events = []
    subscriptions = {}

    def start(command, **options):
        assert options['start_new_session'] is True
        events.append('start')
        return process

    class FakeNode:
        def create_subscription(self, _type, topic, callback, _qos):
            subscriptions[topic] = callback

        def count_publishers(self, topic):
            return int(topic == preexisting or ('start' in events and topic in ('/scan', '/wheel/odom')))

        def get_subscriptions_info_by_topic(self, topic):
            if 'start' in events and topic == output:
                return [SimpleNamespace(node_name='limo_base', topic_type=pro_bringup.DRIVE_TYPES[topic])]
            return []

        def destroy_node(self):
            events.append('probe closed')

    class FakeExecutor:
        def __init__(self, context):
            assert context is not None

        def add_node(self, _node):
            pass

        def remove_node(self, _node):
            pass

        def shutdown(self):
            pass

        def spin_once(self, timeout_sec):
            nonlocal clock
            clock += timeout_sec
            if 'start' in events:
                subscriptions['/scan'](SimpleNamespace(header=SimpleNamespace(frame_id='laser_link'), ranges=[1.]))
                subscriptions['/wheel/odom'](SimpleNamespace(header=SimpleNamespace(frame_id=frame)))

    stub_module(monkeypatch, 'nav_msgs.msg', Odometry=object())
    stub_module(monkeypatch, 'sensor_msgs.msg', LaserScan=object())
    stub_module(monkeypatch, 'rclpy.context', Context=lambda: SimpleNamespace(
        init=lambda **_: None, shutdown=lambda: None))
    stub_module(monkeypatch, 'rclpy.executors', SingleThreadedExecutor=FakeExecutor)
    stub_module(monkeypatch, 'rclpy.node', Node=lambda *_a, **_k: FakeNode())
    stub_module(monkeypatch, 'rclpy.qos', qos_profile_sensor_data=object())
    stub_module(monkeypatch, 'rclpy.time', Time=object)
    stub_module(monkeypatch, 'tf2_ros', Buffer=lambda: SimpleNamespace(
        can_transform=lambda *_: True), TransformListener=lambda *_a: object())
    monkeypatch.setattr(pro_bringup, 'time', SimpleNamespace(monotonic=lambda: clock))
    monkeypatch.setattr(pro_bringup.subprocess, 'Popen', start)
    monkeypatch.setattr(pro_bringup, 'stop_launch', lambda _: events.append('stop'))
    if expected == 'success':
        assert pro_bringup.start_with_sensors(['launch'], tmp_path / 'driver.log', timeout=1.) == (
            process, output, '/wheel/odom')
        assert events == ['start', 'probe closed']
    else:
        with pytest.raises(RuntimeError, match=expected):
            pro_bringup.start_with_sensors(['launch'], tmp_path / 'driver.log', timeout=1.)
        assert events == (['probe closed'] if preexisting else ['start', 'stop', 'probe closed'])


def test_driver_cleanup_runs_after_console(monkeypatch, tmp_path):
    events = []
    process = FakeProcess()
    monkeypatch.setattr(pro_bringup, 'pro_launch_command', lambda _: ['launch'])
    monkeypatch.setattr(pro_bringup, 'start_with_sensors', lambda *_: (process, '/cmd_vel', '/odom'))
    monkeypatch.setattr(pro_bringup, 'stop_launch', lambda _: events.append('driver stop'))
    with pytest.raises(KeyboardInterrupt):
        with pro_bringup.pro_bringup(tmp_path) as config:
            assert config == ('/cmd_vel', '/odom')
            events.append('race stop')
            raise KeyboardInterrupt
    assert events == ['race stop', 'driver stop']


def test_pro_rejects_two_chassis_subscribers_on_one_topic():
    driver = SimpleNamespace(node_name='limo_base', topic_type='geometry_msgs/msg/Twist')
    node = SimpleNamespace(get_subscriptions_info_by_topic=
                           lambda topic: [driver, driver] if topic == '/cmd_vel' else [])
    with pytest.raises(RuntimeError, match='중복'):
        pro_bringup.drive_topic(node)
