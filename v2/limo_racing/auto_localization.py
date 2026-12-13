"""Find a stationary LIMO's initial pose with Nav2 AMCL on a saved map."""

import argparse
from collections import deque
from contextlib import contextmanager
from dataclasses import dataclass
from itertools import combinations
import math
from pathlib import Path
import signal
import subprocess
import time

from .localization import launch_cmd
from .pro_bringup import pro_bringup, stop_launch

LOCALIZATION_TIMEOUT = 60.


@dataclass(frozen=True)
class PoseSample:
    stamp: int
    x: float
    y: float
    yaw: float
    position_sigma: float
    yaw_sigma: float


def read_pose(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    cov = msg.pose.covariance
    xx, xy, yy, yaw_var = cov[0], (cov[1] + cov[6]) / 2., cov[7], cov[35]
    stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
    if msg.header.frame_id != 'map' or stamp <= 0:
        return None
    if not all(map(math.isfinite, (p.x, p.y, q.x, q.y, q.z, q.w, xx, xy, yy, yaw_var))):
        return None
    if min(xx, yy, yaw_var) < 0. or xx * yy - xy * xy < -1e-12:
        return None
    norm = math.hypot(q.x, q.y, q.z, q.w)
    if not .99 <= norm <= 1.01:
        return None
    x, y, z, w = (value / norm for value in (q.x, q.y, q.z, q.w))
    yaw = math.atan2(2. * (w * z + x * y), 1. - 2. * (y * y + z * z))
    position_var = (xx + yy + math.hypot(xx - yy, 2. * xy)) / 2.
    return PoseSample(stamp, p.x, p.y, yaw, math.sqrt(position_var), math.sqrt(yaw_var))


class PoseWindow:
    def __init__(self, since):
        self.last_stamp = since
        self.samples = deque(maxlen=5)
        self.received = 0

    def add(self, pose):
        if pose.stamp <= self.last_stamp:
            return
        self.last_stamp = pose.stamp
        self.received += 1
        self.samples.append(pose)

    def stable_pose(self, now):
        if len(self.samples) < self.samples.maxlen:
            return None
        first, last = self.samples[0], self.samples[-1]
        if not 0 <= now - last.stamp <= 2 * 10**9 or last.stamp - first.stamp < 2 * 10**9:
            return None
        for pose in self.samples:
            if pose.position_sigma > .20 or pose.yaw_sigma > math.radians(15.):
                return None
        for pose, other in combinations(self.samples, 2):
            if math.hypot(pose.x - other.x, pose.y - other.y) > .15:
                return None
            if abs(math.remainder(pose.yaw - other.yaw, math.tau)) > math.radians(12.):
                return None
        return last


class InitialPosePending(Exception):
    pass


class AutoLocalization:
    def __init__(self, node, executor, process):
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from lifecycle_msgs.srv import GetState
        from nav_msgs.msg import OccupancyGrid
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from rclpy.time import Time
        from std_srvs.srv import Empty
        from tf2_ros import Buffer, TransformListener

        self.node, self.executor, self.process = node, executor, process
        self.map_seen = False
        self.manual_pose = False
        self.waiting_for_manual = False
        self.window = None
        self.latest_time = Time()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, node)
        self.state = node.create_client(GetState, '/amcl/get_state')
        self.global_localization = node.create_client(Empty, '/reinitialize_global_localization')
        self.nomotion = node.create_client(Empty, '/request_nomotion_update')
        node.create_subscription(OccupancyGrid, '/map', self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_pose, 10)
        node.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_manual_pose, 10)

    def on_map(self, msg):
        self.map_seen = msg.header.frame_id == 'map' and 0 in msg.data

    def on_pose(self, msg):
        if self.window is not None:
            pose = read_pose(msg)
            if pose is not None:
                self.window.add(pose)

    def on_manual_pose(self, msg):
        pose = read_pose(msg)
        if pose is not None:
            self.manual_pose = pose
            self.window = PoseWindow(self.node.get_clock().now().nanoseconds)

    def spin_until(self, predicate, deadline, hint):
        while time.monotonic() < deadline:
            if self.process.poll() is not None:
                raise RuntimeError('지도 서버 또는 AMCL launch가 종료됐습니다. 위에 출력된 로그를 확인하세요.')
            if self.manual_pose and not self.waiting_for_manual:
                raise InitialPosePending('RViz에서 수동 초기 위치를 입력했습니다. AMCL이 추적을 이어갑니다.')
            result = predicate()
            if result:
                return result
            self.executor.spin_once(timeout_sec=min(.1, max(0., deadline - time.monotonic())))
        raise InitialPosePending(hint)

    def request(self, client, request, deadline, hint):
        self.spin_until(client.service_is_ready, deadline, hint)
        future = client.call_async(request)
        try:
            self.spin_until(future.done, deadline, hint)
            return future.result()
        finally:
            if not future.done():
                client.remove_pending_request(future)

    def wait_for_amcl(self, deadline):
        from lifecycle_msgs.msg import State
        from lifecycle_msgs.srv import GetState

        hint = '저장된 지도 또는 AMCL 준비를 확인하지 못했습니다. 실행 로그를 확인하세요.'

        def map_ready():
            return (self.map_seen and self.node.count_publishers('/map') == 1 and
                    any(endpoint.node_name == 'amcl'
                        for endpoint in self.node.get_subscriptions_info_by_topic('/map')))

        self.spin_until(map_ready, deadline, hint)
        while True:
            result = self.request(self.state, GetState.Request(), deadline, hint)
            settle = time.monotonic() + .5
            self.spin_until(lambda: time.monotonic() >= settle, deadline, hint)
            if result.current_state.id == State.PRIMARY_STATE_ACTIVE:
                return

    def initialize(self, timeout):
        from std_srvs.srv import Empty

        deadline = time.monotonic() + timeout
        self.wait_for_amcl(deadline)
        print('저장된 지도와 LiDAR로 초기 위치를 찾는 중입니다. 리모를 정지 상태로 두세요.', flush=True)
        self.request(self.global_localization, Empty.Request(), deadline,
                     'AMCL 전역 위치 검색 서비스에서 응답을 받지 못했습니다.')
        self.window = PoseWindow(self.node.get_clock().now().nanoseconds)
        return self.collect_estimate(deadline)

    def wait_for_manual_estimate(self):
        self.waiting_for_manual = True
        print('주행 준비를 계속하려면 RViz에서 2D Pose Estimate를 입력하세요.', flush=True)
        self.spin_until(lambda: self.manual_pose, math.inf, '')
        while True:
            try:
                return self.collect_estimate(time.monotonic() + LOCALIZATION_TIMEOUT)
            except InitialPosePending as exc:
                print(f'{exc}\n실제 위치와 방향을 다시 지정하세요.', flush=True)
                previous = self.manual_pose
                self.spin_until(lambda: self.manual_pose is not previous, math.inf, '')

    def collect_estimate(self, deadline):
        from std_srvs.srv import Empty

        def pose_with_tf():
            estimate = self.window.stable_pose(self.node.get_clock().now().nanoseconds)
            if not estimate or not self.tf_buffer.can_transform('map', 'base_link', self.latest_time):
                return None
            if self.manual_pose:
                dx, dy = estimate.x - self.manual_pose.x, estimate.y - self.manual_pose.y
                angle = math.remainder(estimate.yaw - self.manual_pose.yaw, math.tau)
                if math.hypot(dx, dy) > .75 or abs(angle) > math.radians(40.):
                    return None
            return estimate

        while True:
            hint = ('새 /amcl_pose를 받지 못했습니다. /scan과 LiDAR TF를 확인하세요.'
                    if not self.window.received else
                    '위치·방향 추정이 충분히 안정되지 않았거나 map → base_link TF를 확인하지 못했습니다.')
            self.request(self.nomotion, Empty.Request(), deadline, hint)
            next_update = time.monotonic() + .8
            result = self.spin_until(lambda: pose_with_tf() or time.monotonic() >= next_update,
                                     deadline, hint)
            if isinstance(result, PoseSample):
                return result


def estimate_pose(process, timeout=LOCALIZATION_TIMEOUT, *, continue_after_manual=False):
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node

    context = Context()
    context.init(args=[])
    node = executor = None
    try:
        node = Node('limo_auto_localization', context=context)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        monitor = AutoLocalization(node, executor, process)
        try:
            pose = monitor.initialize(timeout)
        except InitialPosePending as exc:
            print(str(exc), flush=True)
            if not continue_after_manual:
                print('필요하면 RViz의 2D Pose Estimate로 위치와 방향을 지정하세요.', flush=True)
                return None
            pose = monitor.wait_for_manual_estimate()
        print(f'위치 추정 완료: x={pose.x:.2f} m, y={pose.y:.2f} m, '
              f'방향={math.degrees(pose.yaw):.0f}°.', flush=True)
        return pose
    finally:
        if executor is not None:
            executor.remove_node(node)
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        context.shutdown()


@contextmanager
def localization_session(map_file, rviz, log_dir):
    log_path = Path(log_dir).expanduser() / f'auto_localization_{time.strftime("%Y%m%d_%H%M%S")}.log'
    print(f'지도·AMCL 로그: {log_path}', flush=True)
    with log_path.open('w') as log:
        process = subprocess.Popen(launch_cmd(map_file, rviz=rviz, real=True),
                                   stdin=subprocess.DEVNULL, stdout=log,
                                   stderr=subprocess.STDOUT, start_new_session=True)
    try:
        yield process
    finally:
        stop_launch(process)


def main():
    parser = argparse.ArgumentParser(description='Start LIMO LiDAR, saved map and stationary AMCL localization')
    parser.add_argument('map', type=Path)
    parser.add_argument('--pro-launch', nargs=2, metavar=('PACKAGE', 'FILE'))
    parser.add_argument('--rviz', dest='rviz', action='store_true', default=True)
    parser.add_argument('--no-rviz', dest='rviz', action='store_false')
    parser.add_argument('--timeout', type=float, default=LOCALIZATION_TIMEOUT,
                        help='Automatic localization time limit in seconds')
    args = parser.parse_args()
    map_file = args.map.expanduser().resolve()
    if not map_file.is_file():
        parser.error(f'지도 YAML을 찾을 수 없습니다: {map_file}')
    if not math.isfinite(args.timeout) or args.timeout <= 0.:
        parser.error('--timeout must be positive and finite')

    def interrupt(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt)
    log_dir = Path('/tmp/limo_live_race_logs')
    try:
        with pro_bringup(log_dir, args.pro_launch):
            with localization_session(map_file, args.rviz, log_dir) as process:
                estimate_pose(process, args.timeout)
                print('지도와 AMCL은 계속 실행됩니다. 종료하려면 Ctrl+C를 누르세요.', flush=True)
                process.wait()
                raise RuntimeError(f'지도·AMCL launch가 종료됐습니다 (코드 {process.returncode}).')
    except KeyboardInterrupt:
        return 130
    except (OSError, RuntimeError, ValueError) as exc:
        parser.exit(1, f'{exc}\n')
