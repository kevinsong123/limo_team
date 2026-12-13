"""Start a single LIMO Pro chassis/LiDAR launch before the race console."""
import fcntl
import os
from contextlib import contextmanager
from pathlib import Path
import signal
import subprocess
import time


PRO_LAUNCHES = (('limo_bringup', 'limo_start.launch.py'),
                ('limo_base', 'start_limo.launch.py'),
                ('wego', 'teleop_launch.py'))
ODOM_TOPICS = ('/odom', '/wheel/odom')
DRIVE_TYPES = {
    '/cmd_vel': 'geometry_msgs/msg/Twist',
    '/limo/ack_cmd': 'ackermann_msgs/msg/AckermannDrive',
}


def pro_launch_command(override=None):
    from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

    for package, filename in (override,) if override else PRO_LAUNCHES:
        try:
            share = Path(get_package_share_directory(package))
        except PackageNotFoundError:
            continue
        if (share / 'launch' / filename).is_file():
            return ['ros2', 'launch', package, filename]
    raise RuntimeError('LIMO Pro 차체·LiDAR launch를 찾지 못했습니다. 드라이버 작업공간을 불러오거나 '
                       '--pro-launch 패키지명 파일명 으로 해당 장비의 launch를 지정하세요.')


def is_limo_drive_endpoint(endpoint, msg_type):
    return endpoint.topic_type == msg_type and 'limo' in endpoint.node_name.lower()


def drive_topic(node):
    endpoints = [topic for topic, msg_type in DRIVE_TYPES.items()
                 for info in node.get_subscriptions_info_by_topic(topic)
                 if is_limo_drive_endpoint(info, msg_type)]
    if len(endpoints) > 1:
        raise RuntimeError('LIMO 차체 명령 구독이 중복됐습니다. 차체 launch를 하나로 정리하세요.')
    return endpoints[0] if endpoints else None


def occupied_topics(node, topics):
    return [topic for topic in topics if node.count_publishers(topic)]


def stop_launch(process):
    for sig, limit in ((signal.SIGINT, 6), (signal.SIGTERM, 3), (signal.SIGKILL, None)):
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            process.wait()
            return
        try:
            process.wait(timeout=limit)
            return
        except subprocess.TimeoutExpired:
            continue


def start_with_sensors(command, log_path, timeout=30.):
    from nav_msgs.msg import Odometry
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from tf2_ros import Buffer, TransformListener

    ctx = Context()
    ctx.init(args=[])
    node = executor = process = None
    try:
        node = Node('limo_pro_startup', context=ctx)
        executor = SingleThreadedExecutor(context=ctx)
        executor.add_node(node)
        buffer = Buffer()
        listener = TransformListener(buffer, node)
        received = {}

        def mark(topic, msg):
            if msg.header.frame_id:
                received[topic] = time.monotonic(), msg.header.frame_id

        def on_scan(msg):
            if len(msg.ranges) > 0:
                mark('/scan', msg)

        node.create_subscription(LaserScan, '/scan', on_scan, qos_profile_sensor_data)
        for topic in ODOM_TOPICS:
            node.create_subscription(Odometry, topic, lambda msg, t=topic: mark(t, msg),
                                     qos_profile_sensor_data)

        preflight_topics = ('/scan', *ODOM_TOPICS, '/map', *DRIVE_TYPES)
        deadline = time.monotonic()+2.
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.15)
        occupied = occupied_topics(node, preflight_topics)
        if occupied or drive_topic(node):
            raise RuntimeError('기존 차체·LiDAR·SLAM·주행 노드를 종료한 뒤 다시 실행하세요. '
                               f'사용 중인 토픽: {", ".join(occupied) or "차체 명령 구독"}')

        print(f'차체·LiDAR 시작: {" ".join(command)}\n로그: {log_path}', flush=True)
        with log_path.open('w') as log:
            process = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=log,
                                       stderr=subprocess.STDOUT, start_new_session=True)

        deadline = time.monotonic()+timeout
        missing = '센서와 차체 명령 토픽'
        while time.monotonic() < deadline:
            if process.poll() is not None:
                raise RuntimeError(f'프로 차체 launch가 종료됐습니다. 로그: {log_path}')
            executor.spin_once(timeout_sec=.10)
            blocked = occupied_topics(node, ('/map', *DRIVE_TYPES))
            if blocked:
                raise RuntimeError(f'다른 지도 또는 주행 명령 발행자가 있습니다: {", ".join(blocked)}')
            if any(node.count_publishers(topic) > 1 for topic in ('/scan', *ODOM_TOPICS)):
                raise RuntimeError('LiDAR 또는 오도메트리 발행자가 중복됐습니다.')

            now = time.monotonic()
            fresh = {topic: frame for topic, (seen, frame) in received.items() if now-seen < .75}
            odom = next((topic for topic in ODOM_TOPICS if fresh.get(topic) == 'odom'), None)
            output = drive_topic(node)
            missing = []
            if '/scan' not in fresh:
                missing.append('/scan')
            if odom is None:
                missing.append('/odom 또는 /wheel/odom (frame: odom)')
            if output is None:
                missing.append('LIMO 차체 명령 구독')
            if '/scan' in fresh and (not buffer.can_transform('odom', 'base_link', Time()) or
                                     not buffer.can_transform('odom', fresh['/scan'], Time())):
                missing.append('odom → base_link / LiDAR TF')
            if not missing:
                print(f'센서 수신 완료: /scan, {odom}. 차체 명령: {output}', flush=True)
                return process, output, odom
        raise RuntimeError(f'차체 준비 시간 초과: {", ".join(missing)}. 로그: {log_path}')
    except BaseException:
        if process is not None:
            stop_launch(process)
        raise
    finally:
        if node is not None and executor is not None:
            executor.remove_node(node)
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        ctx.shutdown()


@contextmanager
def pro_bringup(log_dir, override=None):
    command = pro_launch_command(override)
    directory = Path(log_dir).expanduser()
    directory.mkdir(parents=True, exist_ok=True)
    domain = int(os.environ.get('ROS_DOMAIN_ID', '0'))
    lock_path = directory / f'limo_pro_domain_{domain}.lock'
    with lock_path.open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError('같은 ROS 도메인에서 LIMO Pro 실행 창이 이미 열려 있습니다.') from exc
        log_path = directory / f'pro_driver_{time.strftime("%Y%m%d_%H%M%S")}.log'
        process, output, odom = start_with_sensors(command, log_path)
        try:
            yield output, odom
        finally:
            stop_launch(process)
