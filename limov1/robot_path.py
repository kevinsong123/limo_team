import os
import shutil
import subprocess
import sys

# LIMO 안에서 global path 만들기 (localglobal_agilex.py / localglobal_limopro.py 에서 사용)
# - Raceline-Optimization: 이 폴더 안(git 에 포함) 또는 ~/Raceline-Optimization
# - 필요한 파이썬 패키지는 처음 한 번:  python3 install_raceline.py
# - 실제 방은 넓어서 폭 제한이 필요 -> 1.0 -> 0.8 -> 0.7 -> 0.6 -> 0.5 m 순서로 자동 시도

WS_DIR = os.path.dirname(os.path.abspath(__file__))
PY_MODULES = ['numpy', 'scipy', 'matplotlib', 'skimage', 'networkx', 'yaml', 'PIL',
              'quadprog', 'trajectory_planning_helpers']
WIDTHS = [1.0, 0.8, 0.7, 0.6, 0.5]
# [추가] 직선 구간에서 가운데 칸막이까지 목표 거리 (m). global_path_maker.py 의 LIMO_STRAIGHT_INNER_GAP
STRAIGHT_INNER_GAP = '0.7'


def raceline_dir():
    for d in (os.environ.get('LIMO_RACELINE_DIR'),
              os.path.join(os.path.dirname(WS_DIR), 'Raceline-Optimization'),
              os.path.expanduser('~/Raceline-Optimization'),
              os.path.join(WS_DIR, 'Raceline-Optimization')):
        if d and os.path.isfile(os.path.join(d, 'main_globaltraj_f110.py')):
            return d
    return None


def missing_modules():
    code = ('import importlib, sys\nm = []\nfor n in {!r}:\n    try:\n        importlib.import_module(n)\n'
            '    except Exception:\n        m.append(n)\nprint(" ".join(m))').format(PY_MODULES)
    env = dict(os.environ, MPLBACKEND='Agg')
    r = subprocess.run([sys.executable, '-c', code], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                       universal_newlines=True, env=env)
    return r.stdout.split() if r.returncode == 0 else list(PY_MODULES)


def scipy_too_new():
    # scipy 1.16 이상이면 trajectory_planning_helpers 가 실패함
    r = subprocess.run([sys.executable, '-c', 'import scipy; print(scipy.__version__)'],
                       stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, universal_newlines=True)
    try:
        major, minor = [int(x) for x in r.stdout.strip().split('.')[:2]]
    except ValueError:
        return False
    return (major, minor) >= (1, 16)


TPH_OLD = '    s = interpolate.splev(t_glob, path)\n'
TPH_NEW = '    s = np.asarray(interpolate.splev(t_glob, path)).reshape(-1)\n'


def patch_tph(log=print):
    # trajectory_planning_helpers 0.79 는 요즘 numpy/scipy 에서 "Input vector should be 1-D" 로 실패
    # -> 노트북 컨테이너와 같은 한 줄 수정 적용 (spline_approximation.py). 성공/이미 적용이면 True
    r = subprocess.run([sys.executable, '-c', 'import trajectory_planning_helpers.spline_approximation as m; '
                        'print(m.__file__)'], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                       universal_newlines=True)
    path = r.stdout.strip()
    if not path or not os.path.isfile(path):
        return False
    src = open(path).read()
    if TPH_NEW in src:
        return True
    if TPH_OLD not in src:
        return True   # 다른 버전: 그대로 사용
    try:
        with open(path, 'w') as f:
            f.write(src.replace(TPH_OLD, TPH_NEW, 1))
        log('trajectory_planning_helpers 수정 적용: ' + path)
        return True
    except OSError:
        log('trajectory_planning_helpers 를 수정할 권한이 없습니다: ' + path + '\n'
            '  python3 install_raceline.py 로 사용자 폴더에 다시 설치하세요.')
        return False


def available(log=print):
    if raceline_dir() is None:
        return False
    miss = missing_modules() + (['scipy<1.16'] if scipy_too_new() else [])
    if miss:
        log('LIMO 안에서 경로를 만들려면 패키지 설치가 필요합니다 (없음: {}).\n'
            '  처음 한 번:  python3 install_raceline.py   (인터넷 필요)'.format(', '.join(miss)))
        return False
    return patch_tph(log)


def copy_map_here(map_yaml, map_name, log=print):
    # global_path_maker.py 는 이 폴더의 맵이름.yaml 을 읽음 -> 다른 곳(maps/, ~)의 지도면 복사
    local_yaml = os.path.join(WS_DIR, map_name + '.yaml')
    if os.path.abspath(local_yaml) == os.path.abspath(map_yaml):
        return
    log('지도를 이 폴더로 복사해서 사용: ' + local_yaml)
    src_dir = os.path.dirname(map_yaml)
    shutil.copy2(map_yaml, local_yaml)
    for line in open(map_yaml):
        if line.strip().startswith('image:'):
            img = line.split(':', 1)[1].strip()
            img_path = img if os.path.isabs(img) else os.path.join(src_dir, img)
            shutil.copy2(img_path, os.path.join(WS_DIR, os.path.basename(img)))


def make(map_yaml, map_name, log=print, widths=None, validate=None):
    # 성공하면 True (이 폴더의 global_path.csv 가 새로 만들어짐)
    copy_map_here(map_yaml, map_name, log)
    csv = os.path.join(WS_DIR, 'global_path.csv')
    maker = os.path.join(WS_DIR, 'global_path_maker.py')
    widths = widths or WIDTHS
    # [추가] 직선에서는 가운데 칸막이(안쪽 벽)에서 약 STRAIGHT_INNER_GAP m 로 지나가게 (최소 곡률 경로가 직선에서
    # 바깥벽 쪽으로 크게 돌던 문제). 환경변수 LIMO_STRAIGHT_INNER_GAP 로 바꿀 수 있고, 빈 값이면 끔.
    # 이 설정으로 모두 실패하면 예전 방식(끔)으로 한 번 더 시도
    gap = os.environ.get('LIMO_STRAIGHT_INNER_GAP', STRAIGHT_INNER_GAP)
    tries = [(mh, gap) for mh in widths] + ([(widths[0], '')] if gap else [])
    for i, (mh, g) in enumerate(tries):
        before = os.path.getmtime(csv) if os.path.isfile(csv) else None
        log('경로 계산 (중심선 양쪽 최대 {:.1f} m{}, {}/{}) - 1~3분 걸릴 수 있음'.format(
            mh, ', 직선은 칸막이에서 {} m'.format(g) if g else '', i + 1, len(tries)))
        env = dict(os.environ, LIMO_MAX_HALF_WIDTH=str(mh), MPLBACKEND='Agg',
                   LIMO_RACELINE_DIR=raceline_dir() or '', LIMO_STRAIGHT_INNER_GAP=g)
        r = subprocess.run([sys.executable, maker, map_name], cwd=WS_DIR, env=env)
        after = os.path.getmtime(csv) if os.path.isfile(csv) else None
        if r.returncode == 0 and after is not None and after != before:
            try:
                if validate is not None:
                    validate(csv)
            except ValueError as exc:
                log('경로 검사 실패: ' + str(exc))
            else:
                log('global path 생성 완료: ' + csv)
                return True
        if i < len(tries) - 1:
            log('  이 설정으로는 실패 -> 다른 설정으로 다시 시도')
    log('global path 생성 실패 (지도가 한 바퀴 닫혀 있는지 확인하세요)')
    return False
