#!/usr/bin/env python3
import os
import subprocess
import sys
from importlib.util import find_spec

# LIMO 안에서 global path 를 만들 수 있게 필요한 파이썬 패키지 설치 (처음 한 번, 인터넷 필요)
#   python3 install_raceline.py
# Raceline-Optimization 코드는 이 폴더(git)에 이미 들어 있음. 설치 후:
#   python3 localglobal.py 새지도이름      # LIMO 안에서 경로 생성까지

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import robot_path  # noqa: E402

# trajectory_planning_helpers 0.79 는 scipy 1.16+ 에서 깨짐 ("Input vector should be 1-D")
# -> 노트북 컨테이너에서 검증된 범위로 제한 (numpy 1.26 / scipy 1.15)
PIP_NAME = {'numpy': 'numpy<2', 'scipy': 'scipy<1.16', 'matplotlib': 'matplotlib', 'skimage': 'scikit-image',
            'networkx': 'networkx', 'yaml': 'PyYAML', 'PIL': 'Pillow', 'quadprog': 'quadprog'}
APT_NAME = {'numpy': 'python3-numpy', 'scipy': 'python3-scipy', 'matplotlib': 'python3-matplotlib',
            'skimage': 'python3-skimage', 'networkx': 'python3-networkx', 'yaml': 'python3-yaml',
            'PIL': 'python3-pil'}


# [추가 12/13] 이 스크립트가 새로 설치한 패키지를 기록 -> 시험 후 cleanup.py 가 그것만 지움 (원래 있던 패키지는 안 건드림)
RECORD = os.path.expanduser('~/.limo_pip_installed')


def user_pkgs():
    r = subprocess.run([sys.executable, '-m', 'pip', 'list', '--user', '--format=freeze'],
                       stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, universal_newlines=True)
    return set(line.strip() for line in r.stdout.splitlines() if '==' in line)


def save_record(before):
    new = sorted(set(line.split('==')[0] for line in user_pkgs() - before))
    if not new:
        return
    old = []
    if os.path.isfile(RECORD):
        old = [x.strip() for x in open(RECORD) if x.strip()]
    with open(RECORD, 'w') as f:
        f.write('\n'.join(sorted(set(old + new))) + '\n')
    print('[install_raceline] 새로 설치한 패키지 기록 (cleanup.py 가 지움): ' + ', '.join(new))


def pip(args):
    cmd = [sys.executable, '-m', 'pip', 'install', '--user'] + args
    print('[install_raceline] ' + ' '.join(cmd), flush=True)
    return subprocess.call(cmd) == 0


def main():
    if sys.argv[1:] == ['--race-only']:
        providers = {'numpy': 'numpy<2', 'scipy': 'scipy<1.16', 'PIL': 'Pillow',
                     'yaml': 'PyYAML', 'contourpy': 'contourpy'}
        missing = [package for module, package in providers.items() if find_spec(module) is None]
        if missing:
            import atexit
            atexit.register(save_record, user_pkgs())
            constraints = ['numpy<2'] if 'numpy<2' not in missing else []
            if not pip(missing + constraints):
                sys.exit('[install_raceline] limov4 지도 도구 설치 실패')
        return
    miss = robot_path.missing_modules()
    if not miss and not robot_path.scipy_too_new():
        robot_path.patch_tph()
        print('[install_raceline] 이미 모두 설치되어 있습니다. LIMO 안에서 경로를 만들 수 있습니다.')
        return
    print('[install_raceline] 설치할 것: ' + ', '.join(miss), flush=True)
    import atexit
    atexit.register(save_record, user_pkgs())

    if subprocess.call([sys.executable, '-m', 'pip', '--version'],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL) != 0:
        print('[install_raceline] pip 이 없습니다. 먼저:  sudo apt install python3-pip  후 다시 실행하세요.')
        sys.exit(1)

    # Ubuntu 18.04 의 오래된 pip 은 ARM(Jetson)용 미리 빌드된 패키지를 못 받아 전부 빌드하려 함 -> pip 먼저 업데이트
    r = subprocess.run([sys.executable, '-m', 'pip', '--version'], stdout=subprocess.PIPE,
                       universal_newlines=True)
    try:
        pip_major = int(r.stdout.split()[1].split('.')[0])
    except (IndexError, ValueError):
        pip_major = 0
    if pip_major < 20:
        pip(['--upgrade', 'pip<22'])

    normal = [PIP_NAME[m] for m in miss if m in PIP_NAME]
    if normal or robot_path.scipy_too_new():
        # 다른 패키지가 numpy 2 / 최신 scipy 를 끌어오지 않도록 항상 범위 지정
        normal = [n for n in normal if not n.startswith(('numpy', 'scipy'))] + ['numpy<2', 'scipy<1.16']
        pip(normal)
    if 'trajectory_planning_helpers' in miss:
        # trajectory-planning-helpers 는 오래된 quadprog==0.1.7 을 요구해서 설치가 잘 깨짐
        # -> 의존성 없이 설치 (필요한 것은 위에서 따로 설치)
        pip(['--no-deps', 'trajectory-planning-helpers==0.79'])

    miss = robot_path.missing_modules() + (['scipy<1.16'] if robot_path.scipy_too_new() else [])
    if miss:
        apt = [APT_NAME[m] for m in miss if m in APT_NAME]
        print('\n[install_raceline] 아직 없는 것: ' + ', '.join(miss))
        if apt:
            print('  apt 로 설치해 보세요:  sudo apt install ' + ' '.join(apt) + '\n  그 다음 다시:  python3 install_raceline.py')
        if 'quadprog' in miss:
            print('  quadprog 빌드가 필요하면:  sudo apt install build-essential python3-dev  후  pip3 install --user cython quadprog')
        sys.exit(1)
    if not robot_path.patch_tph():
        sys.exit(1)
    print('\n[install_raceline] 설치 완료. 이제 LIMO 안에서:  python3 localglobal.py 지도이름')


if __name__ == '__main__':
    main()
