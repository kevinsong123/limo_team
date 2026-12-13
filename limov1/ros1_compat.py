"""
[agilex LIMO (ROS1 Melodic) 용] ROS2(rclpy) 코드를 ROS1(rospy)에서 돌리기 위한 연결 모듈

pure_pursuit.py / local_path_planner.py / global_path_publisher.py 는 ROS2(rclpy, tf2_ros)로 작성됨.
이 모듈의 install() 을 먼저 부르면 'import rclpy', 'from tf2_ros import ...' 가
아래의 ROS1 버전으로 연결되어, 원래 파일을 고치지 않고 ROS1 에서 실행할 수 있음.

- 구독/발행/타이머/로그/시계/파라미터: rospy 로 변환
- 콜백은 하나씩 순서대로 실행 (rclpy 기본 실행 방식과 같게, 동시에 실행되어 값이 꼬이지 않도록)
- TF: Melodic 의 tf2_ros 는 python3 에서 안 되므로 /tf, /tf_static 을 직접 구독해서 계산 (2D: x, y, yaw)
"""
import math
import sys
import threading
import types
from collections import deque

import rospy

_lock = threading.RLock()       # 모든 콜백을 하나씩 실행


def _locked(cb):
    def run(*args):
        with _lock:
            cb(*args)
    return run


# ---------------- rclpy.time / clock ----------------
class _Now:
    def __init__(self, t):
        self._t = t
        self.nanoseconds = t.to_nsec()

    def to_msg(self):
        return self._t


class _Clock:
    def now(self):
        return _Now(rospy.Time.now())


class Time:
    # lookup_transform(…, Time()) 의 '최신값' 표시용
    def __init__(self, *args, **kwargs):
        pass


# ---------------- 로그 ----------------
class _Logger:
    def _log(self, fn, throttle_fn, msg, throttle_duration_sec=None, **kwargs):
        if throttle_duration_sec:
            throttle_fn(throttle_duration_sec, msg)
        else:
            fn(msg)

    def info(self, msg, **kw):
        self._log(rospy.loginfo, rospy.loginfo_throttle, msg, **kw)

    def warning(self, msg, **kw):
        self._log(rospy.logwarn, rospy.logwarn_throttle, msg, **kw)

    warn = warning

    def error(self, msg, **kw):
        self._log(rospy.logerr, rospy.logerr_throttle, msg, **kw)

    def debug(self, msg, **kw):
        self._log(rospy.logdebug, rospy.logdebug_throttle, msg, **kw)


# ---------------- 파라미터 ----------------
class _Param:
    def __init__(self, value):
        self.value = value


# ---------------- Node ----------------
class _PublisherWrap:
    def __init__(self, topic, msg_type, latch=False):
        self._pub = rospy.Publisher(topic, msg_type, queue_size=10, latch=latch)

    def publish(self, msg):
        self._pub.publish(msg)


class Node:
    def __init__(self, name, **kwargs):
        if not rospy.core.is_initialized():
            rospy.init_node(name, anonymous=False)
        self._name = name
        self._logger = _Logger()
        self._clock = _Clock()
        self._subs = []
        self._timers = []

    def get_name(self):
        return self._name

    def get_logger(self):
        return self._logger

    def get_clock(self):
        return self._clock

    def declare_parameter(self, name, default=None, *args, **kwargs):
        return _Param(rospy.get_param('~' + name, default))

    def get_parameter(self, name):
        return _Param(rospy.get_param('~' + name, None))

    def create_subscription(self, msg_type, topic, callback, qos=None, **kwargs):
        sub = rospy.Subscriber(topic, msg_type, _locked(callback), queue_size=10)
        self._subs.append(sub)
        return sub

    def create_publisher(self, msg_type, topic, qos=None, **kwargs):
        latch = getattr(qos, 'durability', None) == DurabilityPolicy.TRANSIENT_LOCAL
        return _PublisherWrap(topic, msg_type, latch=latch)

    def create_timer(self, period, callback, **kwargs):
        cb = _locked(callback)
        t = rospy.Timer(rospy.Duration(period), lambda event: cb())
        self._timers.append(t)
        return t

    def destroy_node(self):
        for t in self._timers:
            t.shutdown()
        for s in self._subs:
            s.unregister()


# ---------------- rclpy.qos ----------------
class DurabilityPolicy:
    VOLATILE = 'volatile'
    TRANSIENT_LOCAL = 'transient_local'


class ReliabilityPolicy:
    RELIABLE = 'reliable'
    BEST_EFFORT = 'best_effort'


class QoSProfile:
    def __init__(self, depth=10, durability=None, reliability=None, **kwargs):
        self.depth = depth
        self.durability = durability
        self.reliability = reliability


qos_profile_sensor_data = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)


# ---------------- tf2_ros (2D) ----------------
class TransformException(Exception):
    pass


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _compose(a, b):
    # a, b: (x, y, yaw).  a 다음에 b
    x, y, t = a
    c, s = math.cos(t), math.sin(t)
    return (x + c * b[0] - s * b[1], y + s * b[0] + c * b[1], t + b[2])


def _inverse(a):
    x, y, t = a
    c, s = math.cos(t), math.sin(t)
    return (-(c * x + s * y), -(-s * x + c * y), -t)


class _Vec:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = x, y, z


class _Quat:
    def __init__(self, yaw):
        self.x, self.y = 0.0, 0.0
        self.z, self.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class _Transform:
    def __init__(self, x, y, yaw):
        self.translation = _Vec(x, y, 0.0)
        self.rotation = _Quat(yaw)


class _TransformStamped:
    def __init__(self, parent, child, pose):
        self.header = types.SimpleNamespace(frame_id=parent)
        self.child_frame_id = child
        self.transform = _Transform(*pose)


class Buffer:
    def __init__(self, *args, **kwargs):
        self._edges = {}            # (parent, child) -> (x, y, yaw)

    def _set(self, parent, child, pose):
        self._edges[(parent.lstrip('/'), child.lstrip('/'))] = pose

    def lookup_transform(self, target_frame, source_frame, time=None, *args, **kwargs):
        # target_frame 기준 source_frame 의 위치 (tf2 와 같은 뜻)
        target, source = target_frame.lstrip('/'), source_frame.lstrip('/')
        if target == source:
            return _TransformStamped(target, source, (0.0, 0.0, 0.0))

        graph = {}
        for (p, c), pose in list(self._edges.items()):
            graph.setdefault(p, []).append((c, pose))               # p 에서 c 로
            graph.setdefault(c, []).append((p, _inverse(pose)))     # c 에서 p 로

        # target 에서 source 까지 너비 우선 탐색, 변환을 누적
        queue = deque([(target, (0.0, 0.0, 0.0))])
        seen = {target}
        while queue:
            frame, acc = queue.popleft()
            for nxt, pose in graph.get(frame, []):
                if nxt in seen:
                    continue
                total = _compose(acc, pose)
                if nxt == source:
                    return _TransformStamped(target, source, total)
                seen.add(nxt)
                queue.append((nxt, total))

        raise TransformException(f'"{target}" 에서 "{source}" 로 가는 TF 가 없습니다')


class TransformListener:
    def __init__(self, buffer, node=None, *args, **kwargs):
        from tf2_msgs.msg import TFMessage
        self._buffer = buffer
        self._subs = [
            rospy.Subscriber('/tf', TFMessage, self._on_tf, queue_size=100),
            rospy.Subscriber('/tf_static', TFMessage, self._on_tf, queue_size=100),
        ]

    def _on_tf(self, msg):
        for t in msg.transforms:
            tr = t.transform
            self._buffer._set(t.header.frame_id, t.child_frame_id,
                              (tr.translation.x, tr.translation.y, _yaw(tr.rotation)))


# ---------------- agilex LIMO 공통 도우미 ----------------
def tf_robot_pose(node):
    # 지도 위 로봇 위치를 TF(map -> base_link) 하나로 계산
    # agilex LIMO 는 odom -> base_link 를 robot_pose_ekf 가 내보내서, /odom 메시지 위치와 다를 수 있음
    # -> /odom 은 신선도(받고 있는지) 확인에만 쓰고, 위치는 TF 로 구함
    if node.odom_pose is None:
        return None
    try:
        t = node.tf_buffer.lookup_transform(node.map_frame, node.robot_frame, Time())
    except TransformException as e:
        node.get_logger().warning(f'map->{node.robot_frame} TF 조회 실패: {e}', throttle_duration_sec=1.0)
        return None
    tr = t.transform
    return tr.translation.x, tr.translation.y, _yaw(tr.rotation)


def detect_ackermann(default=False):
    # /limo_status 의 motion_mode 로 애커만 모드인지 확인 (0: 4륜 차동, 1: 애커만, 2: 메카넘)
    # 메시지 패키지가 로봇마다 다름: agilex ROS1 LIMO 는 limo_base/LimoStatus, ROS2 쪽은 limo_msgs
    LimoStatus = None
    for mod in ('limo_base.msg', 'limo_msgs.msg'):
        try:
            LimoStatus = __import__(mod, fromlist=['LimoStatus']).LimoStatus
            break
        except Exception:
            continue
    if LimoStatus is None:
        rospy.logwarn('LimoStatus 메시지를 불러올 수 없어 모드 자동 판단 실패 -> 기본값 사용')
        return default, None
    try:
        msg = rospy.wait_for_message('/limo_status', LimoStatus, timeout=3.0)
        return int(msg.motion_mode) == 1, int(msg.motion_mode)
    except Exception as e:
        rospy.logwarn('/limo_status 를 받지 못해 모드 자동 판단 실패 -> 기본값 사용 ({})'.format(e))
        return default, None


# ---------------- rclpy 최상위 함수 ----------------
def init(args=None, **kwargs):
    pass


def spin(node=None):
    rospy.spin()


def spin_once(node=None, timeout_sec=None):
    rospy.sleep(timeout_sec or 0.01)


def ok():
    return not rospy.is_shutdown()


def shutdown():
    if not rospy.is_shutdown():
        rospy.signal_shutdown('shutdown')


def install():
    # 'import rclpy', 'from rclpy.node import Node', 'from tf2_ros import ...' 를 이 모듈로 연결
    me = sys.modules[__name__]

    rclpy = types.ModuleType('rclpy')
    for fn in ('init', 'spin', 'spin_once', 'ok', 'shutdown'):
        setattr(rclpy, fn, getattr(me, fn))

    node_mod = types.ModuleType('rclpy.node')
    node_mod.Node = Node
    time_mod = types.ModuleType('rclpy.time')
    time_mod.Time = Time
    qos_mod = types.ModuleType('rclpy.qos')
    for name in ('QoSProfile', 'DurabilityPolicy', 'ReliabilityPolicy', 'qos_profile_sensor_data'):
        setattr(qos_mod, name, getattr(me, name))

    rclpy.node, rclpy.time, rclpy.qos = node_mod, time_mod, qos_mod

    tf2 = types.ModuleType('tf2_ros')
    tf2.Buffer, tf2.TransformListener, tf2.TransformException = Buffer, TransformListener, TransformException

    sys.modules.update({
        'rclpy': rclpy, 'rclpy.node': node_mod, 'rclpy.time': time_mod, 'rclpy.qos': qos_mod,
        'tf2_ros': tf2,
    })
