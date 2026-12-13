#!/usr/bin/env python3
import os
import shutil
import subprocess
import sys

# [시험 끝난 뒤 LIMO 정리] clone 한 이 저장소와 우리가 LIMO 에 남긴 것을 한 번에 지움
#   python3 ~/LIMO/cleanup.py          # 확인 질문 후 정리
#   python3 ~/LIMO/cleanup.py --yes    # 묻지 않고 정리
#
# 하는 일 (순서대로)
#   1) 드라이버 조향 제한 원래대로 (42도 -> 28도) + limo_base 다시 빌드  (install_driver_patch.py --undo)
#   2) install_raceline.py 가 새로 설치한 파이썬 패키지만 삭제 (~/.limo_pip_installed 기록 기준, 원래 있던 건 안 건드림)
#   3) ~/.bashrc 에 넣은 단축 명령 줄 삭제 (install_limopro_shortcuts.sh 를 썼다면)
#   4) ROS 로그(~/.ros/log), 분석 스크립트(~/ana), 드라이버 원본 백업(~/limo_driver.h.orig) 삭제
#   5) 이 저장소 폴더 전체 삭제 (코드, 지도, 주행 기록 bags 포함)
# 하지 않는 것: SSH 키(~/.ssh/authorized_keys), 명령 기록(~/.bash_history) -> 끝에 방법만 안내
# 끝나면 로봇을 한 번 껐다 켜야(ros2 launch wego teleop_launch.py) 원래 드라이버로 돌아감

REPO = os.path.dirname(os.path.abspath(__file__))
HOME = os.path.expanduser('~')
RECORD = os.path.join(HOME, '.limo_pip_installed')
# 기록 파일이 없을 때(이전 버전 install_raceline): 우리만 설치했을 패키지 중 --user 에 있는 것만
FALLBACK_PKGS = ['trajectory-planning-helpers', 'quadprog', 'scikit-image', 'networkx']


def say(msg):
    print('[cleanup] ' + msg, flush=True)


def user_pkg_names():
    r = subprocess.run([sys.executable, '-m', 'pip', 'list', '--user', '--format=freeze'],
                       stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, universal_newlines=True)
    return set(line.split('==')[0].lower() for line in r.stdout.splitlines() if '==' in line)


def step_driver():
    sys.path.insert(0, REPO)
    try:
        import install_driver_patch as dp
    except Exception as e:
        say(f'1) 드라이버: install_driver_patch.py 를 못 불러옴 ({e}) -> 건너뜀')
        return
    if not os.path.isfile(dp.HEADER):
        say('1) 드라이버: LIMO Pro 드라이버 파일 없음 -> 건너뜀')
        return
    value = dp.current_value(open(dp.HEADER).read())
    has_stop_fix = os.path.isfile(dp.DRIVER) and dp.STOP_GUARD in open(dp.DRIVER).read()
    if value is not None and abs(value - dp.ORIGINAL) < 1e-3 and not has_stop_fix:
        say('1) 드라이버: 이미 원래 값(28도) -> 건너뜀')
        return
    say('1) 드라이버 조향 제한 원래대로 (28도) + 다시 빌드')
    if subprocess.call([sys.executable, os.path.join(REPO, 'install_driver_patch.py'), '--undo']):
        sys.exit('[cleanup] 드라이버 원복 실패. 저장소와 기록은 삭제하지 않았습니다.')


def step_pip():
    if os.path.isfile(RECORD):
        names = [x.strip() for x in open(RECORD) if x.strip()]
        src = '설치 기록'
    else:
        names = FALLBACK_PKGS
        src = '기록 없음 -> 기본 목록'
    have = user_pkg_names()
    names = [n for n in names if n.lower() in have]
    names.sort(key=lambda n: n.lower() == 'pip')     # pip 자신은 마지막에
    if not names:
        say(f'2) 파이썬 패키지: 지울 것 없음 ({src})')
    else:
        say(f'2) 파이썬 패키지 삭제 ({src}): ' + ', '.join(names))
        subprocess.call([sys.executable, '-m', 'pip', 'uninstall', '-y'] + names)
    if os.path.isfile(RECORD):
        os.remove(RECORD)


def step_bashrc():
    path = os.path.join(HOME, '.bashrc')
    if not os.path.isfile(path):
        return
    lines = open(path).read().split('\n')
    keep = [l for l in lines if 'LIMO 저장소 단축 명령' not in l and 'alias rviz-limo=' not in l]
    if len(keep) != len(lines):
        open(path, 'w').write('\n'.join(keep))
        say(f'3) ~/.bashrc 단축 명령 {len(lines) - len(keep)}줄 삭제')
    else:
        say('3) ~/.bashrc: 지울 것 없음')


def remove(path, label):
    if os.path.isdir(path):
        shutil.rmtree(path, ignore_errors=True)
    elif os.path.isfile(path):
        os.remove(path)
    else:
        return
    if label:
        say(f'   삭제: {label}')


def step_files():
    say('4) 로그/분석 스크립트/백업 삭제')
    log = os.path.join(HOME, '.ros', 'log')
    if os.path.isdir(log):
        for name in os.listdir(log):
            remove(os.path.join(log, name), '')
        say('   삭제: ~/.ros/log/*')
    remove(os.path.join(HOME, 'ana'), '~/ana')
    remove(os.path.join(HOME, 'limo_driver.h.orig'), '~/limo_driver.h.orig')


def main():
    if os.path.realpath(REPO) in (os.path.realpath(HOME), '/'):
        say('저장소 위치가 이상합니다 (홈 또는 / ) -> 중단')
        sys.exit(1)
    if '--yes' not in sys.argv:
        bags = os.path.join(REPO, 'bags')
        print(f'다음을 지웁니다:\n'
              f'  - 드라이버 조향 제한 원래대로(28도) + 다시 빌드\n'
              f'  - 우리가 설치한 파이썬 패키지, ~/.bashrc 단축 명령, ~/.ros/log, ~/ana\n'
              f'  - 저장소 폴더 전체: {REPO}'
              + (f'\n    (주행 기록 {bags} 도 같이 지워짐 - 필요하면 먼저 노트북으로 복사)' if os.path.isdir(bags) else ''))
        if input('정말 지울까요? (y/N) ').strip().lower() != 'y':
            say('취소했습니다')
            return

    step_driver()
    step_pip()
    step_bashrc()
    step_files()
    say(f'5) 저장소 삭제: {REPO}')
    os.chdir(HOME)
    shutil.rmtree(REPO, ignore_errors=True)

    print('\n[cleanup] 완료. 남은 할 일:\n'
          '  - 로봇 껐다 켜기 (원래 드라이버 적용): ros2 launch wego teleop_launch.py\n'
          '  - 이 터미널은 지워진 폴더 안에 있으므로:  cd ~\n'
          '  - (선택) 노트북 SSH 키 삭제: nano ~/.ssh/authorized_keys 에서 내 노트북 줄 삭제\n'
          '  - (선택) 명령 기록 삭제: history -c && rm -f ~/.bash_history')


if __name__ == '__main__':
    main()
