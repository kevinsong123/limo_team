#!/usr/bin/env python3
"""LIMO Pro console using an RViz pose, a saved map and the reference racer."""

import argparse
import fcntl
from importlib.util import find_spec
import math
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import tempfile
import time

import yaml

from race_route import load_route_points, paired_route, validate_route_on_map


ROOT = Path(__file__).resolve().parent
REQUIRED_PACKAGES = ('wego', 'rviz2', 'nav2_bringup')
COMMAND_TYPES = {'/limo/ack_cmd': 'ackermann_msgs/msg/AckermannDrive',
                 '/cmd_vel': 'geometry_msgs/msg/Twist'}


def stop_child(process):
    if process is None or process.poll() is not None:
        return
    for sig, grace in ((signal.SIGINT, 5.), (signal.SIGTERM, 2.), (signal.SIGKILL, 2.)):
        try:
            os.killpg(process.pid, sig)
            process.wait(timeout=grace)
            return
        except ProcessLookupError:
            return
        except subprocess.TimeoutExpired:
            continue


def check_known_twist_stop():
    """Catch the known LIMO driver's unguarded Ackermann stop branch."""
    from install_driver_patch import STOP_CASE

    setup = os.environ.get('LIMO_DRIVER_SETUP')
    if not setup:
        return
    src = Path(setup).resolve().parent.parent / 'src'
    for path in src.glob('**/limo_base/src/limo_driver.cpp'):
        source = path.read_text(encoding='utf-8', errors='replace')
        if STOP_CASE.search(source):
            raise ValueError('차체 드라이버의 Ackermann 속도 0 처리가 필요합니다. '
                             f'본체 세션을 종료한 뒤 python3 {ROOT / "install_driver_patch.py"} --fix-stop을 확인하세요. '
                             f'({path})')


def lap_direction(points, key):
    x0, y0 = points[0]
    edges = zip(points, points[1:] + points[:1])
    area = sum((x - x0) * (v - y0) - (y - y0) * (u - x0) for (x, y), (u, v) in edges)
    if abs(area) < .01:
        raise ValueError('CSV의 한 바퀴 진행 방향을 판별할 수 없습니다.')
    csv_ccw = area > 0
    return 1 if csv_ccw == (key == 'l') else -1


def heading_at_pose(points, x, y, yaw, direction):
    nearest = math.inf
    heading_error = math.inf
    for (x1, y1), (x2, y2) in zip(points, points[1:] + points[:1]):
        dx, dy = x2 - x1, y2 - y1
        fraction = max(0., min(1., ((x - x1) * dx + (y - y1) * dy) / (dx * dx + dy * dy)))
        distance = math.hypot(x - (x1 + dx * fraction), y - (y1 + dy * fraction))
        if distance < nearest:
            nearest = distance
            heading_error = abs(math.remainder(math.atan2(dy * direction, dx * direction) - yaw, math.tau))
    return nearest, heading_error


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def yaw_of(quaternion):
    return math.atan2(2. * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
                      1. - 2. * (quaternion.y ** 2 + quaternion.z ** 2))


def manual_amcl_params(destination):
    params = yaml.safe_load((ROOT / 'nav2_params_limopro.yaml').read_text())
    amcl = params['amcl']['ros__parameters']
    amcl['set_initial_pose'] = False
    amcl.pop('initial_pose', None)
    destination.write_text(yaml.safe_dump(params))
    return destination


def describe_track(map_yaml, route):
    points = load_route_points(route)
    validate_route_on_map(map_yaml, route)
    lap_direction(points, 'l')
    print(f'지도: {map_yaml}\n경로: {route} ({len(points)}점)', flush=True)
    return points


def check_packages():
    from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
    for package in REQUIRED_PACKAGES:
        try:
            get_package_share_directory(package)
        except PackageNotFoundError as exc:
            raise ValueError(f'ROS 패키지 {package}를 찾을 수 없습니다. Humble 및 wego_ws 환경을 확인하세요.') from exc


def driver_process_running():
    processes = subprocess.run(['ps', '-eo', 'args='], capture_output=True, text=True, check=True)
    for line in processes.stdout.splitlines():
        command = line.split()
        if command and (Path(command[0]).name in ('limo_base', 'limo_base_node', 'limo_ackerman_node')
                        or ('teleop_launch.py' in command and 'wego' in command)):
            return True
    return False


def run(args, map_yaml, route_csv, points, params_file):
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry, Path as RosPath
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Bool, Float32MultiArray
    from tf2_ros import Buffer, TransformException, TransformListener
    from pure_pursuit import STATUS_OK, STATUS_SIZE

    if not sys.stdin.isatty():
        raise ValueError('본체 터미널에서 대화형으로 실행하세요.')
    check_packages()
    env = dict(os.environ, LIMO_REAL_SESSION='1', LIMO_ROUTE_CSV=str(route_csv), PYTHONUNBUFFERED='1')

    def start(*command, child_env=None):
        return subprocess.Popen(command, cwd=ROOT, env=child_env or env,
                                stdin=subprocess.DEVNULL, start_new_session=True)

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('limo_pro_race_session')
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    gate = node.create_publisher(Bool, '/localization_ok', 10)
    seen = {}
    pose_request = amcl_request = None
    request_counter = 0
    avoidance_ok = False
    avoidance_sub = None
    direction_args = ()
    active_topic = None
    planner_deadline = 0.
    next_gate = 0.
    can_use_ack = find_spec('ackermann_msgs') is not None
    driver = rviz = localization = generator = global_path = planner = controller = None

    def mark(stream):
        seen[stream] = time.monotonic()

    def on_initialpose(msg):
        nonlocal pose_request, request_counter, amcl_request
        request_counter += 1
        amcl_request = None
        position, orientation = msg.pose.pose.position, msg.pose.pose.orientation
        if (msg.header.frame_id == 'map' and stamp_ns(msg.header.stamp) > 0
                and all(math.isfinite(v) for v in (position.x, position.y, yaw_of(orientation)))):
            pose_request = stamp_ns(msg.header.stamp)
            print('수동 위치를 받았습니다. AMCL이 지도에 반영하는 중입니다.', flush=True)
        else:
            pose_request = None

    def on_amcl(msg):
        nonlocal amcl_request
        position = msg.pose.pose.position
        if (pose_request is not None and msg.header.frame_id == 'map'
                and stamp_ns(msg.header.stamp) >= pose_request
                and all(math.isfinite(v) for v in (position.x, position.y, yaw_of(msg.pose.pose.orientation)))):
            amcl_request = request_counter

    def on_path(msg):
        if msg.header.frame_id == 'map' and len(msg.poses) >= 3:
            mark('path')
        else:
            seen.pop('path', None)

    def on_scan(msg):
        if msg.angle_increment > 0 and any(msg.range_min < beam < msg.range_max for beam in msg.ranges):
            mark('scan')
        else:
            seen.pop('scan', None)

    def on_avoidance(msg):
        nonlocal avoidance_ok
        avoidance_ok = len(msg.data) >= STATUS_SIZE and msg.data[STATUS_OK] > .5
        mark('avoidance')

    def fresh(stream, limit):
        return stream in seen and time.monotonic() - seen[stream] < limit

    def drive_topic():
        for topic, type_name in COMMAND_TYPES.items():
            if topic == '/limo/ack_cmd' and not can_use_ack:
                continue
            endpoints = node.get_subscriptions_info_by_topic(topic)
            if any(endpoint.topic_type == type_name and 'limo' in endpoint.node_name.lower()
                   for endpoint in endpoints):
                return topic
        return None

    def robot_pose():
        if amcl_request != request_counter or pose_request is None:
            return None
        try:
            map_odom = buffer.lookup_transform('map', 'odom', Time())
            base = buffer.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return None
        map_stamp = stamp_ns(map_odom.header.stamp)
        if (map_stamp < pose_request or
                abs(node.get_clock().now().nanoseconds - map_stamp) > 1_500_000_000):
            return None
        transform = base.transform
        pose = transform.translation.x, transform.translation.y, yaw_of(transform.rotation)
        return pose if all(map(math.isfinite, pose)) else None

    def stop_driving():
        nonlocal planner, controller, active_topic, avoidance_ok, avoidance_sub
        gate.publish(Bool(data=False))
        stop_child(controller)
        stop_child(planner)
        controller = planner = None
        active_topic = None
        avoidance_ok = False
        seen.pop('avoidance', None)
        if avoidance_sub is not None:
            node.destroy_subscription(avoidance_sub)
            avoidance_sub = None

    def command_busy(topic, with_controller):
        return any(node.count_publishers(command_topic) > int(with_controller and command_topic == topic)
                   for command_topic in COMMAND_TYPES)

    def readiness(topic, pose, with_controller=False):
        waiting = []
        if points is None or not fresh('path', 2.5):
            waiting.append('글로벌 경로')
        if pose is None:
            waiting.append('RViz 수동 위치/AMCL TF')
        if not (fresh('scan', .8) and fresh('odom', .8)):
            waiting.append('LiDAR/오도메트리')
        if topic is None or command_busy(topic, with_controller):
            waiting.append('차체 연결 또는 다른 주행 명령 노드')
        if node.count_publishers('/map') != 1 or node.count_publishers('/amcl_pose') != 1:
            waiting.append('지도/AMCL 발행 노드')
        if node.count_publishers('/localization_ok') > 1 or node.count_publishers('/global_path') > 1:
            waiting.append('중복 경로 또는 위치 감시 노드')
        return waiting

    try:
        node.create_subscription(LaserScan, '/scan', on_scan, qos_profile_sensor_data)
        for topic in ('/odom', '/odometry/filtered'):
            node.create_subscription(Odometry, topic, lambda _: mark('odom'), qos_profile_sensor_data)
        node.create_subscription(RosPath, '/global_path', on_path, 10)
        node.create_subscription(PoseWithCovarianceStamped, '/initialpose', on_initialpose, 10)
        node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', on_amcl, qos_profile_sensor_data)
        discovery_until = time.monotonic() + 1.5
        while time.monotonic() < discovery_until:
            rclpy.spin_once(node, timeout_sec=.1)
        protected = ('/map', '/global_path', '/avoid_status', '/amcl_pose', '/local_path')
        if (any(node.count_publishers(topic) for topic in protected)
                or node.count_publishers('/localization_ok') > 1 or command_busy(None, False)):
            raise ValueError('기존 매핑·위치 추정·키보드 조종·주행 창을 먼저 종료하세요.')

        if not any(node.count_publishers(topic) for topic in ('/scan', '/odom', '/odometry/filtered')):
            if driver_process_running():
                raise ValueError('다른 환경에서 실행 중인 차체가 있습니다. 기존 런치를 종료한 뒤 실행하세요.')
            driver = start('ros2', 'launch', 'wego', 'teleop_launch.py')
        rviz = start('rviz2', '-d', ROOT / 'limo_limopro.rviz')
        sensor_deadline = time.monotonic() + 30.
        while not (fresh('scan', .8) and fresh('odom', .8) and drive_topic()):
            if rviz.poll() is not None:
                raise ValueError('RViz가 종료됐습니다. 위에 나온 DISPLAY 또는 Qt 오류를 확인하세요.')
            if time.monotonic() >= sensor_deadline or (driver is not None and driver.poll() is not None):
                raise ValueError('차체 명령 구독, /scan 또는 오도메트리를 받지 못했습니다. 차체 런치 로그를 확인하세요.')
            rclpy.spin_once(node, timeout_sec=.15)

        localization = start('ros2', 'launch', 'nav2_bringup', 'localization_launch.py',
                             f'map:={map_yaml}', f'params_file:={params_file}', 'use_sim_time:=false')
        if points is None:
            print('저장 경로가 없어 원본 최적화기로 생성합니다. 결과는 지도 옆에 저장됩니다.', flush=True)
            generator = start(sys.executable, ROOT / 'prepare_pro_route.py', map_yaml, route_csv)
        else:
            global_path = start(sys.executable, ROOT / 'global_path_publisher.py')
        print('RViz 지도에서 2D Pose Estimate로 로봇 위치와 실제 정면을 지정하세요.', flush=True)
        print('r 시계 방향 | l 반시계 방향 | s 정지 | q 종료 | Enter로 입력', flush=True)
        startup_deadline = time.monotonic() + 60.
        map_started = False
        last_ready = False
        armed_request = None
        attempt = 0

        while rclpy.ok():
            for name, process in (('차체', driver), ('RViz', rviz), ('AMCL', localization), ('글로벌 경로', global_path)):
                if process is not None and process.poll() is not None:
                    raise ValueError(f'{name} 노드가 종료됐습니다. 위 로그를 확인하세요.')
            if generator is not None and generator.poll() is not None:
                if generator.returncode:
                    raise ValueError('경로 생성이 실패했습니다. 위 로그를 확인하세요.')
                points = describe_track(map_yaml, route_csv)
                global_path = start(sys.executable, ROOT / 'global_path_publisher.py')
                generator = None

            rclpy.spin_once(node, timeout_sec=.04)
            now = time.monotonic()
            map_started = map_started or (node.count_publishers('/map') == 1 and node.count_publishers('/amcl_pose') == 1)
            if not map_started and now >= startup_deadline:
                raise ValueError('지도 서버 또는 AMCL을 시작하지 못했습니다. Nav2 로그와 YAML의 image 경로를 확인하세요.')
            topic = drive_topic()
            pose = robot_pose()
            waiting = readiness(topic, pose, controller is not None)
            ready = not waiting
            avoid_ready = avoidance_ok and fresh('avoidance', 1.)
            if planner is not None:
                reason = None
                if request_counter != armed_request:
                    reason = '수동 위치가 다시 지정됐습니다.'
                elif waiting or topic != active_topic:
                    reason = '위치·센서 또는 ROS 연결을 다시 확인해야 합니다.'
                elif planner.poll() is not None or (controller is not None and controller.poll() is not None):
                    reason = '회피 또는 주행 노드가 종료됐습니다.'
                elif controller is not None and not avoid_ready:
                    reason = '회피 상태를 잃었습니다.'
                elif controller is None and now >= planner_deadline and not avoid_ready:
                    reason = '회피 노드가 20초 안에 준비되지 않았습니다.'
                if reason:
                    stop_driving()
                    print(f'{reason} 정지했습니다. 준비됐을 때 r 또는 l을 다시 입력하세요.', flush=True)
                    ready = False
                elif controller is None and avoid_ready:
                    controller = start(sys.executable, ROOT / 'pure_pursuit_limopro.py', *direction_args,
                                       child_env=dict(env, LIMO_DRIVE_TOPIC=active_topic))
                    print('주행 시작. s 정지 | q 종료', flush=True)
                if controller is not None and now >= next_gate:
                    gate.publish(Bool(data=True))
                    next_gate = now + .15
            elif ready and not last_ready:
                print('READY — r 시계 방향 / l 반시계 방향', flush=True)
            last_ready = ready

            if not select.select([sys.stdin], [], [], 0)[0]:
                continue
            line = sys.stdin.readline()
            key = line.strip().lower()
            if not line or key == 'q':
                return 0
            if key == 's':
                stop_driving()
                print('정지했습니다.', flush=True)
                continue
            if key not in ('r', 'l'):
                print('r 시계 방향 | l 반시계 방향 | s 정지 | q 종료', flush=True)
                continue
            if planner is not None:
                print('방향을 바꾸려면 s로 정지한 뒤 로봇을 새 방향으로 배치하세요.', flush=True)
                continue
            if not ready:
                print('출발 대기 — ' + ', '.join(waiting), flush=True)
                continue
            direction = lap_direction(points, key)
            distance, heading_error = heading_at_pose(points, *pose, direction)
            if distance > .65 or heading_error > math.radians(75):
                print('로봇을 경로 가까이 두고 선택한 진행 방향을 향하게 한 뒤, RViz에서 위치를 다시 지정하세요.', flush=True)
                continue
            if topic == '/cmd_vel':
                try:
                    check_known_twist_stop()
                except ValueError as exc:
                    print(exc, flush=True)
                    continue
            armed_request, active_topic = request_counter, topic
            attempt += 1
            status_topic = f'/limo_pro_race/status_{os.getpid()}_{attempt}'
            avoidance_sub = node.create_subscription(Float32MultiArray, status_topic, on_avoidance, 10)
            direction_args = ('--ros-args', '-p', f'direction:={direction}', '-p', f'v_max:={args.speed}',
                              '-r', f'/avoid_status:={status_topic}')
            planner = start(sys.executable, ROOT / 'local_path_planner_limopro.py', *direction_args)
            planner_deadline = time.monotonic() + 20.
            print('선택한 방향으로 회피 노드를 준비하는 중입니다.', flush=True)
    finally:
        stop_driving()
        for child in (generator, global_path, localization, rviz, driver):
            stop_child(child)
        listener.unregister()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('map', type=Path, help='Path to the saved map YAML')
    parser.add_argument('--route', type=Path, help='Use a specific CSV generated from this map')
    parser.add_argument('--speed', type=float, default=.20, help='Speed limit in m/s (default: 0.20)')
    offline = parser.add_mutually_exclusive_group()
    offline.add_argument('--check-map', action='store_true', help='Check the map and CSV without ROS')
    offline.add_argument('--prepare-map', action='store_true', help='Generate and check the CSV without ROS')
    args = parser.parse_args()
    try:
        if not math.isfinite(args.speed) or not .10 <= args.speed <= 1.0:
            raise ValueError('속도 상한은 0.10~1.0 m/s로 지정하세요.')
        map_yaml = args.map.expanduser().resolve(strict=True)
        if not map_yaml.is_file():
            raise ValueError(f'지도 YAML을 찾을 수 없습니다: {map_yaml}')
        route = args.route.expanduser().resolve(strict=True) if args.route else paired_route(map_yaml)
        route = route or map_yaml.with_name(f'{map_yaml.stem}_global_path.csv')
        if args.prepare_map and not route.is_file():
            from prepare_pro_route import generate_route
            generate_route(map_yaml, route)
        points = describe_track(map_yaml, route) if route.is_file() else None
        if args.check_map or args.prepare_map:
            if points is None:
                raise ValueError(f'지도에 대응하는 CSV가 없습니다: {route}')
            return 0
        lock_path = Path(tempfile.gettempdir()) / f'limo-pro-race-{os.getuid()}.lock'
        with lock_path.open('a') as lock, tempfile.TemporaryDirectory(prefix='limo-pro-run-') as directory:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                raise ValueError('이미 이 계정에서 주행 세션이 실행 중입니다.') from exc
            return run(args, map_yaml, route, points, manual_amcl_params(Path(directory) / 'localization.yaml'))
    except KeyboardInterrupt:
        return 130
    except (OSError, ValueError, KeyError, ImportError, TypeError, subprocess.CalledProcessError, yaml.YAMLError) as exc:
        parser.exit(1, f'실행 중단: {exc}\n')


if __name__ == '__main__':
    sys.exit(main())
