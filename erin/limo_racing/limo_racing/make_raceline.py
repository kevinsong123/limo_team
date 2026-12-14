#!/usr/bin/env python3
"""[Global Planner] 지도(.yaml/.pgm) -> 중심선 -> 레이싱 라인 CSV (x_m,y_m,v_mps)

    ros2 run limo_racing make_raceline <map.yaml> <out_raceline.csv> [--start X Y] [--yaw YAW]

1) 지도에서 트랙 통로(출발점이 있는 연결 영역)를 찾고, 안쪽 벽까지 거리 = 바깥쪽 벽까지 거리인
   곡선을 중심선으로 사용 (Raceline-Optimization 입력 형식 x,y,w_right,w_left 로도 저장)
2) 중심선의 좌우 오프셋을 최적화: 길이(=1 m/s 제한에서는 랩타임) 최소 + 곡률 제한(조향 한계)
   + 벽 여유(차 반폭 + margin). TUM Raceline-Optimization 의 min-curvature / shortest-path 아이디어를
   LIMO(최고 1 m/s)에 맞게 단순화한 것.
3) 곡률 기반 속도 프로파일 (횡가속 제한 + 가감속 제한)

필요: numpy, scipy, PyYAML, Pillow  (+ scikit-image 또는 matplotlib)
   pip3 install scipy pillow scikit-image
"""
import argparse
import math
import os

import numpy as np
import yaml
from scipy.optimize import minimize
from scipy import ndimage as nd


def zero_contour(f):
    """longest 0-level contour of f as (row, col) array."""
    try:
        from skimage import measure
        return max(measure.find_contours(f, 0.0), key=len)
    except ImportError:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        cs = plt.contour(f, levels=[0.0])
        segs = cs.allsegs[0]
        plt.close('all')
        c = max(segs, key=len)  # (x=col, y=row)
        return np.c_[c[:, 1], c[:, 0]]


def load_map(yaml_path):
    with open(yaml_path) as f:
        info = yaml.safe_load(f)
    img_path = info['image']
    if not os.path.isabs(img_path):
        img_path = os.path.join(os.path.dirname(yaml_path), img_path)
    from PIL import Image
    img = np.array(Image.open(img_path).convert('L'), dtype=np.float32)
    img = np.flipud(img)  # row 0 = lowest y (map origin)
    neg = int(info.get('negate', 0))
    p = (img / 255.0) if neg else (255.0 - img) / 255.0  # occupancy probability
    # map_saver writes unknown as 205 (p=0.196). Some yamls use free_thresh 0.25, which would
    # turn unknown space into 'free' -> keep unknown blocked.
    free = p < min(float(info.get('free_thresh', 0.25)), 0.19)
    occ = p > float(info.get('occupied_thresh', 0.65))
    res = float(info['resolution'])
    ox, oy = float(info['origin'][0]), float(info['origin'][1])
    return free, occ, res, ox, oy


def compute_centerline(free, res, ox, oy, start_xy=(0.0, 0.0), start_yaw=0.0,
                       close_gap=0.25, step=0.1, smooth=7):
    """free: bool grid (row=y). Everything not free (walls + unknown) is blocked."""
    blocked = ~free
    # 1) close small leaks in walls (dotted walls, scan holes) for topology only
    r = max(1, int(round(close_gap / res)))
    yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
    disk = (xx ** 2 + yy ** 2) <= r * r
    blocked_d = nd.binary_dilation(blocked, structure=disk)
    lab, nlab = nd.label(~blocked_d)

    def loop_of(k):
        """component k -> (filled, inner) if it is a closed loop around an island, else reason str"""
        rg = lab == k
        if rg[0].any() or rg[-1].any() or rg[:, 0].any() or rg[:, -1].any():
            return 'Track corridor is not closed (leaks to map border). Increase --close-gap or clean the map image.'
        fl = nd.binary_fill_holes(rg)
        hl, hn = nd.label(fl & ~rg)
        if hn == 0:
            return 'Corridor has no inner island (not a loop).'
        areas = nd.sum(fl & ~rg, hl, range(1, hn + 1)) * res * res
        if not (areas > 0.5).any():
            return 'Corridor has no inner island (not a loop).'
        return fl, np.isin(hl, 1 + np.flatnonzero(areas > 0.5))  # ignore tiny noise holes

    si = int((start_xy[1] - oy) / res); sj = int((start_xy[0] - ox) / res)
    si = min(max(si, 0), lab.shape[0] - 1); sj = min(max(sj, 0), lab.shape[1] - 1)
    if lab[si, sj] == 0:  # start too close to a wall after dilation: take nearest comp
        d, (ii, jj) = nd.distance_transform_edt(lab == 0, return_indices=True)
        si, sj = ii[si, sj], jj[si, sj]
    res_k = loop_of(lab[si, sj])
    if isinstance(res_k, str):
        # start point is not on the track (exam map: start chosen later) -> largest loop in the map
        sizes = nd.sum(np.ones_like(lab), lab, range(1, nlab + 1))
        for k in 1 + np.argsort(sizes)[::-1]:
            r2 = loop_of(k)
            if not isinstance(r2, str):
                print('start (%.2f, %.2f) is not on a loop -> using the largest loop in the map' % tuple(start_xy))
                res_k = r2
                break
    if isinstance(res_k, str):
        raise RuntimeError(res_k)
    filled, inner = res_k
    ring = filled & ~inner
    d_in = nd.distance_transform_edt(~inner)
    d_out = nd.distance_transform_edt(filled)
    f = d_in - d_out
    f[~ring] = np.where(inner[~ring], -1e3, 1e3)
    c = zero_contour(f)  # (row, col) float
    xy = np.c_[ox + (c[:, 1] + 0.5) * res, oy + (c[:, 0] + 0.5) * res]
    if np.hypot(*(xy[0] - xy[-1])) < 2 * res:
        xy = xy[:-1]
    # rotate so the loop starts nearest the start pose
    k0 = int(np.argmin(np.hypot(xy[:, 0] - start_xy[0], xy[:, 1] - start_xy[1])))
    xy = np.roll(xy, -k0, axis=0)
    # driving direction
    hd = xy[min(5, len(xy) - 1)] - xy[0]
    if hd[0] * math.cos(start_yaw) + hd[1] * math.sin(start_yaw) < 0:
        xy = xy[::-1]
    # 4) smooth + resample
    if smooth > 1:
        kk = np.ones(smooth) / smooth
        xy = np.c_[np.convolve(np.r_[xy[-smooth:, 0], xy[:, 0], xy[:smooth, 0]], kk, 'same')[smooth:-smooth],
                   np.convolve(np.r_[xy[-smooth:, 1], xy[:, 1], xy[:smooth, 1]], kk, 'same')[smooth:-smooth]]
    seg = np.hypot(*np.diff(np.r_[xy, xy[:1]], axis=0).T)
    s = np.r_[0, np.cumsum(seg)]
    L = s[-1]
    sn = np.arange(0, L, step)
    xyc = np.r_[xy, xy[:1]]
    xs = np.interp(sn, s, xyc[:, 0]); ys = np.interp(sn, s, xyc[:, 1])
    # 5) widths from the true (undilated) free space
    dist = nd.distance_transform_edt(free) * res
    ii = np.clip(((ys - oy) / res).astype(int), 0, free.shape[0] - 1)
    jj = np.clip(((xs - ox) / res).astype(int), 0, free.shape[1] - 1)
    w = dist[ii, jj]
    return np.c_[xs, ys, w, w], L


def resample(xy, step):
    pts = np.r_[xy, xy[:1]]
    s = np.r_[0, np.cumsum(np.hypot(*np.diff(pts, axis=0).T))]
    sn = np.arange(0, s[-1], step)
    return np.c_[np.interp(sn, s, pts[:, 0]), np.interp(sn, s, pts[:, 1])], sn


def optimise(cl, step=0.15, half_width=0.155, margin=0.15, kappa_max=1.1,
             w_len=1.0, w_curv=0.01, w_kpen=20000.0):
    """Analytic-gradient L-BFGS-B over lateral offsets a_i along centerline normals."""
    xy, _ = resample(cl[:, :2], step)
    idx = np.argmin(np.hypot(xy[:, None, 0] - cl[None, :, 0], xy[:, None, 1] - cl[None, :, 1]), axis=1)
    wr, wl = cl[idx, 2], cl[idx, 3]
    t = np.roll(xy, -1, 0) - np.roll(xy, 1, 0)
    t /= np.linalg.norm(t, axis=1, keepdims=True)
    nrm = np.c_[-t[:, 1], t[:, 0]]  # left normal
    lo = np.minimum(-(wr - half_width - margin), -0.02)
    hi = np.maximum(wl - half_width - margin, 0.02)
    h = step
    R = lambda v, k: np.roll(v, k, 0)

    def fg(a):
        p = xy + a[:, None] * nrm
        d = R(p, -1) - p
        dn = np.linalg.norm(d, axis=1, keepdims=True) + 1e-12
        u = d / dn
        L = dn.sum()
        gL = R(u, 1) - u
        e = R(p, -1) - 2 * p + R(p, 1)
        en = np.linalg.norm(e, axis=1, keepdims=True) + 1e-12
        k = en[:, 0] / h ** 2
        c1 = w_curv / h ** 3
        E1 = c1 * np.sum(en ** 2)
        g1 = 2 * c1 * e
        ex = np.maximum(k - kappa_max, 0)
        P = w_kpen * np.sum(ex ** 2)
        g2 = (2 * w_kpen * ex / h ** 2)[:, None] * e / en
        ge = g1 + g2
        gC = R(ge, 1) - 2 * ge + R(ge, -1)
        gp = w_len * gL + gC
        return w_len * L + E1 + P, np.sum(gp * nrm, axis=1)

    a = np.zeros(len(xy))
    w_final = w_kpen
    for w_kpen in (10.0, 100.0, 1000.0, w_final):  # continuation: soft -> hard curvature limit
        res = minimize(fg, a, jac=True, method='L-BFGS-B', bounds=list(zip(lo, hi)),
                       options=dict(maxiter=100000, maxfun=200000, ftol=1e-14, gtol=1e-10))
        a = res.x
    p = xy + a[:, None] * nrm
    return p, res



def main():
    import sys
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    from limo_racing.env import workspace
    _ws = workspace()
    ap.add_argument('map_yaml', nargs='?', default='')
    ap.add_argument('out_csv', nargs='?', default=os.path.join(_ws, 'maps', 'exam_raceline.csv'))
    ap.add_argument('--start', nargs=2, type=float, default=[0.0, 0.0], help='트랙 위 한 점 (출발 위치)')
    ap.add_argument('--yaw', type=float, default=0.0, help='출발 위치에서 주행 방향 [rad]')
    ap.add_argument('--close-gap', type=float, default=0.25, help='벽 구멍 메우기 크기 [m]')
    ap.add_argument('--margin', type=float, default=0.15, help='벽과 레이싱 라인 사이 여유 [m]')
    ap.add_argument('--kappa-max', type=float, default=1.1, help='최대 곡률 [1/m]')
    ap.add_argument('--v-max', type=float, default=1.0)
    ap.add_argument('--plot', default='', help='결과 그림 저장 경로 (.png)')
    a = ap.parse_args()
    if not a.map_yaml:  # no map given -> use the (only) map saved in maps/
        import glob
        cands = sorted(glob.glob(os.path.join(_ws, 'maps', '*.yaml')), key=os.path.getmtime)
        if not cands:
            raise SystemExit('[FAIL] no map in %s/maps. Save the map first (map_saver_cli -f maps/<name>)' % _ws)
        a.map_yaml = cands[-1]
        print('map: %s' % a.map_yaml)
    from limo_racing.racing_core import speed_profile
    free, occ, res, ox, oy = load_map(a.map_yaml)
    gaps = [a.close_gap] + [g for g in (0.35, 0.45, 0.55, 0.65) if g > a.close_gap]
    for i, g in enumerate(gaps):  # wall holes in the map -> close bigger gaps automatically
        try:
            cl, L = compute_centerline(free, res, ox, oy, a.start, a.yaw, g)
            break
        except RuntimeError:
            if i == len(gaps) - 1:
                raise SystemExit('[FAIL] track walls have big holes in the map. Keep SLAM running, '
                                 'drive slowly along the broken wall, save the map again.')
            print('wall hole found -> retry with close-gap %.2f m' % gaps[i + 1])
    cl_path = os.path.splitext(a.out_csv)[0] + '_centerline.csv'
    np.savetxt(cl_path, cl, delimiter=',', fmt='%.4f', header='x_m,y_m,w_tr_right_m,w_tr_left_m')
    print('centerline: %d pts, %.2f m, min width %.2f m -> %s' % (len(cl), L, 2 * cl[:, 2].min(), cl_path))
    from limo_racing.env import REAL
    if not REAL and not (45.5 <= L <= 49.0):  # Gazebo track only
        print('[WARN] track length %.1f m is unusual (normal ~47 m) -> map may be bent. Re-map if possible.' % L)
    p, res_ = optimise(cl, margin=a.margin, kappa_max=a.kappa_max)
    from scipy.ndimage import gaussian_filter1d
    p = np.c_[gaussian_filter1d(p[:, 0], 1.5, mode='wrap'), gaussian_filter1d(p[:, 1], 1.5, mode='wrap')]
    xy, v = speed_profile(p, v_max=a.v_max)
    np.savetxt(a.out_csv, np.c_[xy, v], delimiter=',', fmt='%.4f', header='x_m,y_m,v_mps')
    L1 = np.hypot(*np.diff(np.r_[xy, xy[:1]], axis=0).T).sum()
    print('raceline: %.2f m (centerline %.2f m) -> %s' % (L1, L, a.out_csv))
    print('[OK] global path ready. Next: localization, then  ros2 run limo_racing racer')
    if a.plot:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        plt.figure(figsize=(16, 7))
        plt.imshow(np.where(occ, 0, np.where(free, 1, .6)), origin='lower', cmap='gray',
                   extent=[ox, ox + free.shape[1] * res, oy, oy + free.shape[0] * res])
        plt.plot(cl[:, 0], cl[:, 1], 'b--', lw=.8, label='centerline')
        plt.plot(xy[:, 0], xy[:, 1], 'r-', lw=1.5, label='raceline')
        plt.plot(xy[0, 0], xy[0, 1], 'go', label='start')
        plt.legend(); plt.axis('equal')
        plt.savefig(a.plot, dpi=90, bbox_inches='tight')
        print('plot ->', a.plot)


if __name__ == '__main__':
    main()
