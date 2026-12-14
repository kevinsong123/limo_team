import os
import shlex
import sys

# mapping.py / pure_pursuit.py 같은 기본 이름으로 실행했을 때 로봇을 알아서 구분
#   agilex LIMO (ROS1 Melodic)  -> 이름_agilex.py
#   LIMO Pro (~/wego_ws 있음)    -> 이름_limopro.py
#   그 외 (노트북 / Gazebo)      -> 원래 파일 그대로 실행


def robot():
    if os.path.isdir('/opt/ros/melodic'):
        return 'agilex'
    if os.path.isdir(os.path.expanduser('~/wego_ws')):
        return 'limopro'
    return None


def redirect(script):
    r = robot()
    if r is None or os.environ.get('LIMO_ROBOT_SELECTED'):
        return
    os.environ['LIMO_ROBOT_SELECTED'] = '1'   # 한 번만 전환 (무한 반복 방지)
    base = os.path.splitext(os.path.abspath(script))[0]
    target = base + '_' + r + '.py'
    if os.path.isfile(target):
        print('[{}] {} 감지 -> {}'.format(os.path.basename(script),
              'agilex LIMO' if r == 'agilex' else 'LIMO Pro', os.path.basename(target)), flush=True)
    else:
        target = os.path.abspath(script)       # 로봇용 파일이 없으면 (예: LIMO Pro map_save) 원래 파일
    cmd = [sys.executable, target] + sys.argv[1:]
    setup = ros_setup(r)
    if setup:
        # 새 터미널에서 source 를 안 했어도 ROS 환경을 불러와서 실행
        os.execv('/bin/bash', ['bash', '-c', setup + '; exec ' + ' '.join(shlex.quote(c) for c in cmd)])
    if target != os.path.abspath(script):
        os.execv(sys.executable, cmd)


def ros_setup(r):
    # 이미 source 되어 있으면 '' (터미널 설정을 그대로 사용)
    if r == 'agilex':
        if 'limo_ws' in os.environ.get('ROS_PACKAGE_PATH', ''):
            return ''
        return ('source /opt/ros/melodic/setup.bash; '
                'source ~/limo_ws/devel/setup.bash 2>/dev/null')
    if 'wego_ws' in os.environ.get('AMENT_PREFIX_PATH', ''):
        return ''
    return ('source /opt/ros/humble/setup.bash; '
            'source ~/wego_ws/install/setup.bash 2>/dev/null; '
            'export ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-1}')
