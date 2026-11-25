#!/usr/bin/env python3
"""
global_path_generator.py : 지도(.yaml/.pgm)에서 트랙 중앙선을 계산해 전역 경로를 만드는 노드

[동작 원리]
  1) 지도 읽기     : map.yaml 의 해상도/원점/임계값으로 .pgm 을 벽(occupied) / 주행 가능(free) / 미탐색으로 분류
  2) 트랙 영역     : 벽 조각 사이 작은 빈틈을 이어 붙이고(닫힘 연산), 로봇 위치와 연결된 free 영역만 남김
                     트랙 안의 작은 구멍(잡음, 미탐색 점)은 메움
  3) 출발선 자르기 : 로봇 위치를 지나고 진행 방향에 수직인 '출발선'으로 고리 모양 트랙을 한 번 자름
  4) 진행 거리     : 출발선 앞쪽에서 시작해 트랙을 따라가는 최단 거리(geodesic distance)를 모든 칸에 계산
                     (Dijkstra, 8방향)
  5) 중앙선        : 진행 거리 0.1 m 구간마다 '벽에서 가장 먼 칸'을 골라 순서대로 이으면 트랙 중앙선
  6) 평활화        : 이동평균으로 부드럽게 하고 0.1 m 간격으로 재샘플 -> nav_msgs/Path 로 /global_path 발행
  * 로봇 위치/방향은 TF(map -> base_link, AMCL)에서 자동으로 읽음 (없으면 START_X/Y/YAW 사용)

[사용법] (컨테이너 안, 지도+AMCL 위치추정이 켜지고 초기 위치를 맞춘 뒤)
  python3 /root/global_path_generator.py
  python3 /root/global_path_generator.py /경로/map.yaml
"""
import heapq
import math
import os
import sys
from collections import deque

import numpy as np

# ================= 파라미터 =================
MAP_YAML = '/home/woojin/Downloads/LIMO_GAZEBO/ws_limo_humble/roboracer_map.yaml'
START_X, START_Y, START_YAW = 0.0, 1.0, 0.0   # 예비 출발선 위치 (스폰 위치, 아래쪽 직선 구간, map 좌표)
FRAME_ID = 'map'
BASE_FRAME = 'base_link'
PATH_TOPIC = '/global_path'
DS = 0.1                  # 경로 점 간격 [m]
SMOOTH_WIN = 1.0          # 평활화 반경 [m]
WALL_GAP = 0.30           # 벽에 이보다 작은 빈틈(스캔 빈틈)은 막음 (벽을 절반만큼 두껍게 함) [m]
HOLE_MAX_AREA = 1.0       # 트랙 안 이보다 작은 구멍은 메움 [m^2]
OUT_CSV = '/root/global_path.csv'
OUT_IMG = '/root/global_path.ppm'
# ============================================


# ---------- 지도 읽기 ----------
def read_yaml(path):
    info = {}
    with open(path) as f:
        for line in f:
            line = line.split('#')[0].strip()
            if ':' in line:
                k, v = line.split(':', 1)
                info[k.strip()] = v.strip()
    img = info['image'].strip('"\'')
    if not os.path.isabs(img):
        img = os.path.join(os.path.dirname(os.path.abspath(path)), img)
    return {
        'image': img,
        'res': float(info['resolution']),
        'origin': [float(t) for t in info['origin'].strip('[]').split(',')],
        'negate': int(float(info.get('negate', 0))),
        'free_thresh': float(info.get('free_thresh', 0.196)),
        'occ_thresh': float(info.get('occupied_thresh', 0.65)),
    }


def read_pgm(path):
    with open(path, 'rb') as f:
        data = f.read()
    tokens, i = [], 0
    while len(tokens) < 4:
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b'#':
            while data[i:i + 1] not in (b'\n', b''):
                i += 1
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        tokens.append(data[i:j])
        i = j
    i += 1
    magic, w, h, maxv = tokens[0], int(tokens[1]), int(tokens[2]), int(tokens[3])
    if magic != b'P5':
        raise ValueError('P5(binary) pgm 만 지원')
    dtype = np.uint8 if maxv < 256 else '>u2'
    return np.frombuffer(data[i:], dtype=dtype, count=w * h).reshape(h, w).astype(float) * (255.0 / maxv)


# ---------- 이진 영상 처리 ----------
def shift(a, dy, dx):
    out = np.zeros_like(a)
    h, w = a.shape
    ys, yd = (slice(0, h - dy), slice(dy, h)) if dy >= 0 else (slice(-dy, h), slice(0, h + dy))
    xs, xd = (slice(0, w - dx), slice(dx, w)) if dx >= 0 else (slice(-dx, w), slice(0, w + dx))
    out[yd, xd] = a[ys, xs]
    return out


def dilate(a, r):
    out = a.copy()
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            if dy * dy + dx * dx <= r * r:
                out |= shift(a, dy, dx)
    return out


def erode(a, r):
    return ~dilate(~a, r)


N4 = [(-1, 0), (1, 0), (0, -1), (0, 1)]
N8 = N4 + [(-1, -1), (-1, 1), (1, -1), (1, 1)]


def flood(mask, sy, sx, nb=N4):
    out = np.zeros_like(mask)
    if not mask[sy, sx]:
        return out
    h, w = mask.shape
    out[sy, sx] = True
    q = deque([(sy, sx)])
    while q:
        y, x = q.popleft()
        for dy, dx in nb:
            ny, nx = y + dy, x + dx
            if 0 <= ny < h and 0 <= nx < w and mask[ny, nx] and not out[ny, nx]:
                out[ny, nx] = True
                q.append((ny, nx))
    return out


def fill_small_holes(track, max_px):
    """트랙으로 둘러싸인 작은 구멍을 메움 (안쪽 섬처럼 큰 영역은 그대로)"""
    out = track.copy()
    rest = ~track
    seen = np.zeros_like(rest)
    h, w = rest.shape
    for sy, sx in zip(*np.nonzero(rest)):
        if seen[sy, sx]:
            continue
        comp = flood(rest, sy, sx, N8)
        seen |= comp
        ys, xs = np.nonzero(comp)
        border = ys.min() == 0 or xs.min() == 0 or ys.max() == h - 1 or xs.max() == w - 1
        if not border and len(ys) <= max_px:
            out[comp] = True
    return out


def wall_distance(track):
    """각 트랙 칸에서 가장 가까운 비트랙 칸까지 거리 [픽셀] (BFS, 8방향)"""
    h, w = track.shape
    d = np.full(track.shape, -1, dtype=np.int32)
    q = deque()
    for y, x in zip(*np.nonzero(~track)):
        d[y, x] = 0
        q.append((y, x))
    while q:
        y, x = q.popleft()
        for dy, dx in N8:
            ny, nx = y + dy, x + dx
            if 0 <= ny < h and 0 <= nx < w and d[ny, nx] < 0:
                d[ny, nx] = d[y, x] + 1
                q.append((ny, nx))
    return d


def geodesic(mask, seeds):
    """seeds 에서 mask 안을 따라가는 최단거리 [픽셀] (Dijkstra, 8방향)"""
    h, w = mask.shape
    dist = np.full(mask.shape, np.inf)
    pq = []
    for y, x in seeds:
        dist[y, x] = 0.0
        pq.append((0.0, y, x))
    heapq.heapify(pq)
    while pq:
        d, y, x = heapq.heappop(pq)
        if d > dist[y, x]:
            continue
        for dy, dx in N8:
            ny, nx = y + dy, x + dx
            if 0 <= ny < h and 0 <= nx < w and mask[ny, nx]:
                nd = d + (1.4142 if dy and dx else 1.0)
                if nd < dist[ny, nx]:
                    dist[ny, nx] = nd
                    heapq.heappush(pq, (nd, ny, nx))
    return dist


class GenError(RuntimeError):
    def __init__(self, msg, dbg=None):
        super().__init__(msg)
        self.dbg = dbg


# ---------- 경로 후처리 ----------
def resample_closed(pts, ds=DS):
    P = list(pts) + [pts[0]]
    seg = [math.hypot(x1 - x0, y1 - y0) for (x0, y0), (x1, y1) in zip(P, P[1:])]
    total = sum(seg)
    n = max(3, int(round(total / ds)))
    step = total / n
    out, i, acc = [], 0, 0.0
    for k in range(n):
        target = k * step
        while i < len(seg) - 1 and acc + seg[i] < target:
            acc += seg[i]
            i += 1
        t = 0.0 if seg[i] == 0 else (target - acc) / seg[i]
        (x0, y0), (x1, y1) = P[i], P[i + 1]
        out.append((x0 + (x1 - x0) * t, y0 + (y1 - y0) * t))
    return out


def smooth_closed(pts, w):
    a = np.array(pts)
    out = np.zeros_like(a)
    for k in range(-w, w + 1):
        out += np.roll(a, k, axis=0)
    return [tuple(p) for p in out / (2 * w + 1)]


def generate(yaml_path, start=(START_X, START_Y, START_YAW), log=print):
    m = read_yaml(yaml_path)
    raw = read_pgm(m['image'])
    h, w = raw.shape
    res, (ox, oy) = m['res'], m['origin'][:2]
    occ = raw / 255.0 if m['negate'] else (255.0 - raw) / 255.0
    unknown = np.abs(raw - 205.0) <= 3.0
    occupied = (occ > m['occ_thresh']) & ~unknown
    free = (occ < m['free_thresh']) & ~unknown

    def w2p(x, y):
        return int(round(h - 1 - (y - oy) / res)), int(round((x - ox) / res))

    def p2w(r, c):
        return ox + (c + 0.5) * res, oy + (h - 1 - r + 0.5) * res

    # 1) 벽 빈틈 잇기 + 트랙 영역
    r = max(1, int(round(WALL_GAP / 2 / res)))
    walls = dilate(occupied, r)            # 벽을 r 만큼 두껍게 -> r*2 보다 작은 빈틈이 막힘
    free &= ~walls
    free = dilate(erode(free, 1), 1)
    sy, sx = w2p(start[0], start[1])
    if not (0 <= sy < h and 0 <= sx < w):
        raise RuntimeError('로봇 위치가 지도 밖입니다 (초기 위치 확인)')
    if not free[sy, sx]:
        ys, xs = np.nonzero(free)
        k = int(np.argmin((ys - sy) ** 2 + (xs - sx) ** 2))
        sy, sx = int(ys[k]), int(xs[k])
    track = flood(free, sy, sx)
    track = fill_small_holes(track, int(HOLE_MAX_AREA / res ** 2))
    ys, xs = np.nonzero(track)
    log(f'지도 {w}x{h} ({w * res:.1f} x {h * res:.1f} m), 트랙 영역 {len(ys) * res * res:.1f} m^2')
    if ys.min() == 0 or xs.min() == 0 or ys.max() == h - 1 or xs.max() == w - 1:
        log('경고: 트랙 영역이 지도 테두리까지 이어짐 -> 벽에 큰 빈틈이 있을 수 있음 (WALL_GAP 를 키워 보세요)')

    # 2) 출발선으로 자르기
    c, s = math.cos(start[2]), math.sin(start[2])
    X = (xs - sx).astype(float)           # 픽셀 좌표 -> (오른쪽 +x, 위쪽 +y)
    Y = (sy - ys).astype(float)
    along = X * c + Y * s
    perp = -X * s + Y * c
    # 출발선: 로봇 위치에서 좌/우로 벽(트랙 밖)에 닿을 때까지 그은 선
    def reach(sign):
        t = 0.0
        while t < 400:
            t += 0.5
            r_ = int(round(sy - sign * c * t))
            c_ = int(round(sx - sign * s * t))
            if not (0 <= r_ < h and 0 <= c_ < w) or not track[r_, c_]:
                return t
        return t
    left, right = reach(1.0), reach(-1.0)
    log(f'출발선 길이 {(left + right) * res:.2f} m (트랙 폭)')
    inside = (perp <= left + 1.0) & (perp >= -right - 1.0)
    gate_sel = (np.abs(along) <= 1.0) & inside
    gate = np.zeros_like(track)
    gate[ys[gate_sel], xs[gate_sel]] = True
    cut = track & ~gate
    seed_sel = (along > 1.0) & (along <= 2.5) & inside
    seeds = list(zip(ys[seed_sel], xs[seed_sel]))
    back_sel = (along < -1.0) & (along >= -2.5) & inside
    dbg = (raw, track, w2p, gate)
    if not seeds or not back_sel.any():
        raise GenError('출발선 앞/뒤 트랙을 찾지 못함 (로봇 방향/위치 확인)', dbg)

    # 3) 트랙을 따라가는 진행 거리
    geo = geodesic(cut, seeds)
    wd = wall_distance(track)
    loop_len = float(geo[ys[back_sel], xs[back_sel]].min()) * res   # 출발선 뒤쪽에 도착한 거리 = 한 바퀴
    if not np.isfinite(loop_len):
        raise GenError('트랙을 한 바퀴 따라 출발선 뒤로 돌아오지 못함 (트랙이 끊겼거나 벽 처리 문제)', dbg)
    if loop_len < 3.0:
        raise GenError(f'한 바퀴 길이가 {loop_len:.1f} m 로 너무 짧음 -> 출발선이 트랙을 다 자르지 못함 '
                       '(로봇을 직선 구간에 두고 다시 실행)', dbg)
    gy, gx = np.nonzero(np.isfinite(geo) & track & (geo * res <= loop_len))
    sg = geo[gy, gx] * res                 # [m]
    log(f'트랙 한 바퀴 길이(진행 거리 기준) 약 {loop_len:.1f} m')

    # 4) 구간마다 벽에서 가장 먼 칸 = 중앙선
    bins = (sg / DS).astype(int)
    order = np.lexsort((-wd[gy, gx], bins))
    pts, last = [], -1
    for k in order:
        b = bins[k]
        if b != last:
            pts.append(p2w(gy[k], gx[k]))
            last = b
    if len(pts) < 20:
        raise GenError('중앙선 점이 너무 적음 (지도/위치 확인)', dbg)

    # 고리가 닫히는지 확인: 마지막 점이 시작점 근처여야 함
    gap = math.hypot(pts[-1][0] - pts[0][0], pts[-1][1] - pts[0][1])
    if gap > 1.0:
        raise GenError(f'경로가 한 바퀴로 닫히지 않음 (끝-시작 {gap:.1f} m). 로봇이 직선 구간에서 '
                           '트랙 방향을 보고 있는지, RViz 초기 위치가 맞는지 확인 후 다시 실행', dbg)

    pts = resample_closed(pts)
    pts = smooth_closed(pts, max(1, int(SMOOTH_WIN / DS)))
    pts = resample_closed(pts)
    a = np.array(pts)
    i0 = int(np.argmin((a[:, 0] - start[0]) ** 2 + (a[:, 1] - start[1]) ** 2))
    pts = pts[i0:] + pts[:i0]
    length = sum(math.hypot(pts[k + 1][0] - pts[k][0], pts[k + 1][1] - pts[k][1]) for k in range(len(pts) - 1))
    log(f'전역 경로 {len(pts)}점, 길이 {length:.1f} m')
    return pts, dbg


def save_outputs(pts, dbg):
    raw, track, w2p, gate = dbg
    if pts:
        with open(OUT_CSV, 'w') as f:
            f.write('x,y\n')
            for x, y in pts:
                f.write(f'{x:.3f},{y:.3f}\n')
    img = np.stack([raw, raw, raw], axis=2).astype(np.uint8)
    img[track] = (200, 230, 255)
    img[raw < 100] = (0, 0, 0)
    img[gate] = (255, 160, 0)
    for x, y in pts:
        r, c = w2p(x, y)
        if 0 <= r < img.shape[0] and 0 <= c < img.shape[1]:
            img[max(0, r - 1):r + 2, max(0, c - 1):c + 2] = (220, 0, 0)
    if pts:
        r, c = w2p(pts[0][0], pts[0][1])
        img[max(0, r - 3):r + 4, max(0, c - 3):c + 4] = (0, 160, 0)
    with open(OUT_IMG, 'wb') as f:
        f.write(f'P6 {img.shape[1]} {img.shape[0]} 255\n'.encode())
        f.write(img.tobytes())


def main():
    yaml_path = sys.argv[1] if len(sys.argv) > 1 else MAP_YAML

    import rclpy
    from rclpy.node import Node
    from rclpy.time import Time
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from nav_msgs.msg import Path
    from geometry_msgs.msg import PoseStamped
    from tf2_ros import Buffer, TransformListener

    rclpy.init()
    node = Node('global_path_generator')
    log = node.get_logger().info

    # 로봇 현재 위치 (AMCL: map -> base_link)
    tfb = Buffer()
    TransformListener(tfb, node)
    start = None
    t_end = node.get_clock().now().nanoseconds * 1e-9 + 10.0
    while rclpy.ok() and node.get_clock().now().nanoseconds * 1e-9 < t_end:
        rclpy.spin_once(node, timeout_sec=0.2)
        try:
            t = tfb.lookup_transform(FRAME_ID, BASE_FRAME, Time())
            q = t.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            start = (t.transform.translation.x, t.transform.translation.y, yaw)
            break
        except Exception:
            pass
    if start is None:
        node.get_logger().warn(f'TF {FRAME_ID}->{BASE_FRAME} 없음 (AMCL/초기 위치 확인) -> 기본 시작 위치 사용')
        start = (START_X, START_Y, START_YAW)
    log(f'로봇 위치 (map): x={start[0]:.2f}, y={start[1]:.2f}, 방향={math.degrees(start[2]):.0f}deg')

    try:
        try:
            pts, dbg = generate(yaml_path, start, log)
        except GenError as e0:
            node.get_logger().warn(f'로봇 위치 기준 생성 실패: {e0}')
            node.get_logger().warn(f'예비 출발선(x={START_X}, y={START_Y}, 스폰 위치)으로 다시 생성')
            pts, dbg = generate(yaml_path, (START_X, START_Y, START_YAW), log)
            a = np.array(pts)                     # 로봇과 가장 가까운 점부터 시작하도록 회전
            i0 = int(np.argmin((a[:, 0] - start[0]) ** 2 + (a[:, 1] - start[1]) ** 2))
            pts = pts[i0:] + pts[:i0]
    except GenError as e:
        node.get_logger().error(str(e))
        if e.dbg is not None:
            save_outputs([], e.dbg)
            node.get_logger().error(f'확인용 그림 저장: {OUT_IMG} (하늘색=트랙 영역, 주황=출발선)')
        node.destroy_node()
        rclpy.shutdown()
        return
    save_outputs(pts, dbg)
    log(f'저장: {OUT_CSV}, {OUT_IMG} (빨강=전역 경로, 초록=시작점)')

    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
    pub = node.create_publisher(Path, PATH_TOPIC, qos)
    msg = Path()
    msg.header.frame_id = FRAME_ID
    n = len(pts)
    for k, (x, y) in enumerate(pts):
        nx, ny = pts[(k + 1) % n]
        yaw = math.atan2(ny - y, nx - x)
        ps = PoseStamped()
        ps.header.frame_id = FRAME_ID
        ps.pose.position.x, ps.pose.position.y = float(x), float(y)
        ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        msg.poses.append(ps)

    def tick():
        # stamp 은 0 으로 둠 -> RViz 가 시간 맞추기 없이 최신 TF 로 그림 (sim time 과 시계 불일치로 깜빡임 방지)
        pub.publish(msg)

    tick()
    node.create_timer(1.0, tick)
    log(f'{PATH_TOPIC} 발행 중 ({n}점) - RViz 에서 Path 로 확인')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
