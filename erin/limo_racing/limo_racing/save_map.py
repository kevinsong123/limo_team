#!/usr/bin/env python3
"""[Q1 준비 2단계] 맵 저장 + 맵 검사 + global path(레이싱 라인) 생성 — 한 번에

  ros2 run limo_racing save_map

  1) 이전 exam_map / exam_raceline 파일 삭제
  2) /map 을 maps/exam_map.(pgm|yaml) 로 저장 (nav2 map_saver_cli)
  3) 중심선 추출 → 맵 검사 (트랙이 닫혔는지, 길이가 정상인지)
  4) 레이싱 라인 최적화 → maps/exam_raceline.csv, 그림 maps/exam_raceline.png
"""
import argparse
import glob
import os
import subprocess
import sys
import time

import numpy as np

from limo_racing.env import REAL, workspace

WS = workspace()
EXPECTED_LENGTH = (45.5, 49.0)  # IFAC roboracer track centerline length [m]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dir', default=os.path.join(WS, 'maps'))
    ap.add_argument('--no-save', action='store_true', help='skip map_saver (only regenerate the raceline)')
    a, _ = ap.parse_known_args()
    os.makedirs(a.dir, exist_ok=True)
    base = os.path.join(a.dir, 'exam_map')
    yaml_path = base + '.yaml'
    out_csv = os.path.join(a.dir, 'exam_raceline.csv')

    if not a.no_save:
        for f in glob.glob(base + '.*') + glob.glob(os.path.join(a.dir, 'exam_raceline*')):
            os.remove(f)
        print('[1/3] saving map ->', base)
        cmd = ['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', base,
               '--ros-args', '-p', 'use_sim_time:=%s' % ('false' if REAL else 'true'),
               '-p', 'save_map_timeout:=10.0']  # default 2 s is too short on a slow LIMO
        r = subprocess.run(cmd, timeout=60)
        for _ in range(20):
            if os.path.isfile(yaml_path):
                break
            time.sleep(0.25)
        if r.returncode != 0 or not os.path.isfile(yaml_path):
            print('\n[FAIL] map was not saved. Is SLAM (map.launch.py) still running?')
            sys.exit(1)

    try:
        from limo_racing.make_raceline import load_map, compute_centerline, optimise
        from limo_racing.racing_core import speed_profile
        from scipy.ndimage import gaussian_filter1d
    except ImportError as e:
        print('[FAIL] missing python package (%s). Install once with internet: pip3 install scipy pillow' % e)
        sys.exit(1)

    print('[2/3] checking map + centerline')
    free, occ, res, ox, oy = load_map(yaml_path)
    try:
        cl, L = compute_centerline(free, res, ox, oy, (0.0, 0.0), 0.0, 0.25)
    except Exception as e:
        print('\n[FAIL] %s\n  -> track is not one closed loop in the map. Drive the missing part again '
              '(keep SLAM running) and re-run save_map.' % e)
        sys.exit(1)
    ok = REAL or EXPECTED_LENGTH[0] <= L <= EXPECTED_LENGTH[1]  # real track: length unknown
    print('   centerline length %.2f m (normal %.1f~%.1f m), narrowest %.2f m'
          % (L, EXPECTED_LENGTH[0], EXPECTED_LENGTH[1], 2 * cl[:, 2].min()))

    print('[3/3] optimizing raceline')
    p, _ = optimise(cl)
    p = np.c_[gaussian_filter1d(p[:, 0], 1.5, mode='wrap'), gaussian_filter1d(p[:, 1], 1.5, mode='wrap')]
    xy, v = speed_profile(p, v_max=1.0)
    np.savetxt(out_csv, np.c_[xy, v], delimiter=',', fmt='%.4f', header='x_m,y_m,v_mps')
    L1 = np.hypot(*np.diff(np.r_[xy, xy[:1]], axis=0).T).sum()
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        plt.figure(figsize=(16, 7))
        plt.imshow(np.where(occ, 0, np.where(free, 1, .6)), origin='lower', cmap='gray',
                   extent=[ox, ox + free.shape[1] * res, oy, oy + free.shape[0] * res])
        plt.plot(cl[:, 0], cl[:, 1], 'b--', lw=.8, label='centerline %.2f m' % L)
        plt.plot(xy[:, 0], xy[:, 1], 'r-', lw=1.5, label='raceline %.2f m' % L1)
        plt.plot(0, 0, 'go', label='start (0,0)')
        plt.legend(); plt.axis('equal')
        plt.savefig(os.path.join(a.dir, 'exam_raceline.png'), dpi=80, bbox_inches='tight')
    except Exception:
        pass
    print('\n   raceline %.2f m -> %s' % (L1, out_csv))
    if ok and REAL:
        print('\n[OK] raceline saved. Check exam_raceline.png, then SLAM off -> localization -> racer')
    elif ok:
        print('\n[OK] map looks good. Next: Ctrl+C the mapping launch, then\n'
              '     ros2 launch limo_racing race.launch.py')
    else:
        print('\n[WARN] track length is unusual -> map is probably bent/duplicated.\n'
              '       Better: re-map slowly and close the loop (drive 1-2 m past the start).')


if __name__ == '__main__':
    main()
