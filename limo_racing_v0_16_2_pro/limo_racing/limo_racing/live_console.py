"""Interactive supervisor. Run in a real terminal (docker exec -it).

Type `global` to launch ONLY global path preparation; `race` to launch
GLOBAL+LOCAL+independent safety+controller+command watchdog. `g` starts
motion via controller service, `s` stops, `q` ends the session.

ros2 launch processes do not pass interactive stdin to component nodes;
this dedicated foreground console owns keyboard input instead.
"""
import argparse
import os
import signal
import subprocess
import sys
from threading import Thread
import time
from pathlib import Path

from .drive_profile import drive_profile


def launch_args(mode, map_file, wall_min, wall_target, profile=None, *, standalone=False,
                rviz=False, odom_topic='/odom'):
    if mode not in ('global','race'):
        raise ValueError('choose global or race')
    # Both modes prepare a CONTROLLER; GLOBAL ignores LOCAL in normal driving.
    # LOCAL stays available for collision recovery in GLOBAL mode.
    profile = profile or drive_profile()
    if standalone and (not profile.ackermann or not map_file):
        raise ValueError('The real race session requires a saved map and an Ackermann profile')
    filename='real_race.launch.py' if standalone else 'live_race.launch.py'
    args=['ros2','launch','limo_racing',filename,
          f'max_speed:={profile.max_speed}', f'wheelbase:={profile.wheelbase}',
          f'max_steer:={profile.max_steer}',
          f'wall_min_clearance:={wall_min}', f'wall_target_clearance:={wall_target}']
    if map_file:
        args.append(f'map_file:={map_file}')
    if standalone:
        return args + [f'enable_motion:={str(profile.enable_motion).lower()}',
                       f'limo_twist:={str(profile.limo_twist).lower()}',
                       f'drive_strategy:={mode}', f'rviz:={str(rviz).lower()}',
                       f'odom_topic:={odom_topic}']
    args += ['reverse_speed:=0.0' if profile.ackermann else 'reverse_speed:=1.0',
             'auto_start:=false', f'drive_strategy:={mode}']
    if profile.ackermann:
        args += ['real:=true', f'enable_motion:={str(profile.enable_motion).lower()}']
    return args


def ready_cmd():
    return ['ros2','service','call','/live/ready','std_srvs/srv/Trigger']


def service_cmd(enabled):
    return ['ros2','service','call','/live/race_enable','std_srvs/srv/SetBool',
            '{data: true}' if enabled else '{data: false}']


class RaceConsole:
    def __init__(self, map_file, wall_min, wall_target, log_dir, profile=None, *,
                 standalone=False, rviz=False, odom_topic='/odom'):
        self.profile = profile or drive_profile()
        self.map_file=map_file
        self.wall_min=wall_min
        self.wall_target=wall_target
        self.log_dir=Path(log_dir).expanduser()
        self.log_dir.mkdir(parents=True,exist_ok=True)
        self.child=None
        self.log_handle=None
        self.log_path=None
        self.mode=None
        self.standalone=standalone
        self.rviz=rviz
        self.odom_topic=odom_topic

    def service(self, enabled, quiet=False):
        if self.mode not in ('global','race') or self.child is None or self.child.poll() is not None:
            if not quiet:print('먼저 race 모드를 실행하세요.')
            return False
        try:
            p=subprocess.run(service_cmd(enabled),capture_output=True,text=True,
                             timeout=7,check=False)
            result=(p.stdout+' '+p.stderr).strip()
            ok=p.returncode==0 and 'success=True' in result.replace(' ','')
            if not quiet:
                print(('START 요청 전달' if enabled else 'STOP 요청 전달') if ok
                      else f'서비스 응답 확인 실패: {result[-350:]}')
            return ok
        except (subprocess.TimeoutExpired,OSError) as exc:
            if not quiet:print(f'서비스 호출 실패: {exc}')
            return False

    def stop(self):
        if self.child is None:return
        if self.mode in ('global','race') and self.child.poll() is None:
            self.service(False,quiet=True)
            time.sleep(.2)
        if self.child.poll() is None:
            try:
                os.killpg(self.child.pid,signal.SIGINT)
                self.child.wait(timeout=5.)
            except (ProcessLookupError,subprocess.TimeoutExpired):
                if self.child.poll() is None:
                    os.killpg(self.child.pid,signal.SIGTERM)
                    try:self.child.wait(timeout=3.)
                    except subprocess.TimeoutExpired:
                        os.killpg(self.child.pid,signal.SIGKILL)
                        self.child.wait()
        self.child=None
        self.mode=None
        if self.log_handle is not None:
            self.log_handle.close()
            self.log_handle=None

    def launch(self,mode):
        self.stop()
        args=launch_args(mode,self.map_file,self.wall_min,self.wall_target,self.profile,
                         standalone=self.standalone,rviz=self.rviz,odom_topic=self.odom_topic)
        self.log_path=self.log_dir/(f'{mode}_{time.strftime("%Y%m%d_%H%M%S")}.log')
        self.log_handle=open(self.log_path,'w',buffering=1)
        try:
            self.child=subprocess.Popen(args,stdin=subprocess.DEVNULL,
                                        stdout=self.log_handle,stderr=subprocess.STDOUT,
                                        start_new_session=True)
        except OSError as exc:
            print(f'실행 실패: {exc}')
            self.log_handle.close();self.log_handle=None
            return
        self.mode=mode
        print(f'[{mode.upper()}] 실행됨 (PID {self.child.pid})')
        print(f'로그: {self.log_path}')
        if self.standalone:
            print('RViz의 Fixed Frame을 map으로 설정하고 2D Pose Estimate로 위치와 방향을 지정하세요.')
        print(('GLOBAL 전용 추종 준비 중 (막히면 LOCAL 복구 사용). ' if mode=='global'
               else 'GLOBAL + LOCAL 추종 준비 중. ') + '차량은 G 전까지 정지합니다.')
        if self.standalone:
            Thread(target=self.announce_ready, args=(self.child,), daemon=True).start()
        else:
            self.wait_ready(timeout=18.0)

    def announce_ready(self, child):
        while child is self.child and child.poll() is None:
            ok, _ = self.ready()
            if ok and child is self.child and child.poll() is None:
                print('\nREADY: g + Enter로 출발합니다.', flush=True)
                return
            time.sleep(1.0)

    def ready(self):
        if self.child is None or self.child.poll() is not None:
            return False, '노드가 실행 중이지 않습니다.'
        try:
            p=subprocess.run(ready_cmd(),capture_output=True,text=True,timeout=3,check=False)
            msg=(p.stdout+' '+p.stderr).strip()
            ok=p.returncode==0 and 'success=True' in msg.replace(' ','')
            return ok, msg[-350:]
        except (subprocess.TimeoutExpired,OSError) as exc:
            return False, str(exc)

    def wait_ready(self,timeout=18.0):
        start=time.monotonic()
        print('경로·센서 준비 상태 검사 중... (G 입력 전 주행 없음)')
        why=''
        while self.child is not None and self.child.poll() is None and time.monotonic()-start<timeout:
            ok,why=self.ready()
            if ok:
                print('READY: 지금 G를 입력하면 출발 가능합니다.')
                return True
            time.sleep(.7)
        print('아직 준비되지 않았습니다. status로 원인을 확인하세요. G는 READY 전에는 거절됩니다.')
        if why: print('최근 상태:',why[-200:])
        return False

    def show_tail(self):
        if self.log_path is None or not self.log_path.exists():
            print('로그가 없습니다.');return
        lines=self.log_path.read_text(errors='replace').splitlines()
        print('\n'.join(lines[-25:]) or '(로그 없음)')

    def run(self, prepare=None):
        if not sys.stdin.isatty():
            print('TTY가 필요합니다. docker exec -it ... 및 ros2 run ...으로 실행하세요.',file=sys.stderr)
            return 2
        print('LIMO Race Console v0.16.2')
        if self.profile.ackermann:
            if self.profile.limo_twist:
                output = '/cmd_vel' if self.profile.enable_motion else '/live/twist_preview'
            else:
                output = '/limo/ack_cmd' if self.profile.enable_motion else '/live/ackermann_preview'
            print(f'Ackermann output: {output} | speed limit: {self.profile.max_speed:.2f} m/s')
        print('명령: global (GLOBAL 추종 준비) | race (GLOBAL+LOCAL 준비) | g (출발) | s (정지) | status | logs | q')
        try:
            if prepare:
                self.launch(prepare)
            while True:
                if self.child is not None and self.child.poll() is not None:
                    print(f'[{self.mode}] 프로세스 종료 (code={self.child.returncode}); logs 확인')
                    self.stop()
                cmd=input('limo> ').strip().lower()
                if cmd in ('global','race'):
                    self.launch(cmd)
                elif cmd=='g':
                    self.service(True)
                elif cmd=='s':
                    self.service(False)
                elif cmd=='status':
                    ok,why=self.ready()
                    print(f'mode={self.mode or "none"}, ready={ok}, alive={bool(self.child and self.child.poll() is None)}, log={self.log_path}')
                    if not ok: print('reason:',why)
                elif cmd=='logs':
                    self.show_tail()
                elif cmd in ('q','quit','exit'):
                    break
                elif cmd in ('help','?'):
                    print('global / race / g / s / status / logs / q')
                elif cmd:
                    print(f'알 수 없는 명령: {cmd}')
        except (KeyboardInterrupt,EOFError):
            print('\n콘솔 종료')
        finally:
            self.stop()
        return 0


def main():
    parser=argparse.ArgumentParser(description='LIMO interactive race console')
    parser.add_argument('--map',default='',help='YAML override; default: use /map from localization')
    parser.add_argument('--prepare',choices=('race','global'),help='Prepare this mode when the console opens')
    parser.add_argument('--real', action='store_true', help='Use wall time and Ackermann commands')
    parser.add_argument('--enable-motion', action='store_true', help='Send real commands to /limo/ack_cmd')
    parser.add_argument('--max-speed', type=float, help='Forward limit in m/s (real default: 0.20)')
    parser.add_argument('--wheelbase', type=float, help='Wheelbase in metres (real default: 0.20)')
    parser.add_argument('--max-steer', type=float, help='Maximum virtual wheel angle in radians (default: 0.42)')
    parser.add_argument('--wall-min',type=float,default=.34)
    parser.add_argument('--wall-target',type=float,default=.43)
    parser.add_argument('--log-dir',default='/tmp/limo_live_race_logs')
    args=parser.parse_args()
    try:
        profile = drive_profile(args.real, args.enable_motion, args.max_speed, args.wheelbase, args.max_steer)
    except ValueError as exc:
        parser.error(str(exc))

    def handle_hangup(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGHUP, handle_hangup)
    return RaceConsole(args.map,args.wall_min,args.wall_target,args.log_dir,profile).run(args.prepare)


def real_main():
    from yaml import YAMLError
    from .map_geometry import load_saved_map

    parser=argparse.ArgumentParser(description='Load a saved map and race with the real Ackermann LIMO')
    parser.add_argument('map', type=Path, help='Path to the saved YAML with its matching PGM')
    parser.add_argument('--preview', action='store_true', help='Publish preview commands only')
    parser.add_argument('--limo-twist', action='store_true',
                        help='Use the LIMO chassis Twist interface in Ackermann mode')
    parser.add_argument('--pro-bringup', action='store_true',
                        help='Start the LIMO Pro chassis and LiDAR before the race')
    parser.add_argument('--pro-launch', nargs=2, metavar=('PACKAGE', 'FILE'),
                        help='Override the PRO chassis and LiDAR launch')
    parser.add_argument('--rviz', action='store_true', help='Open RViz in this machine')
    parser.add_argument('--max-speed', type=float, default=.20, help='Forward limit in m/s')
    parser.add_argument('--log-dir', default='/tmp/limo_live_race_logs')
    args=parser.parse_args()
    if args.pro_launch and not args.pro_bringup:
        parser.error('--pro-launch requires --pro-bringup')
    map_file=args.map.expanduser().resolve()
    try:
        load_saved_map(map_file)
        profile=drive_profile(real=True,enable_motion=not args.preview,max_speed=args.max_speed,
                              limo_twist=args.limo_twist)
    except (OSError, TypeError, ValueError, YAMLError) as exc:
        parser.error(str(exc))
    def handle_hangup(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGHUP, handle_hangup)
    if args.pro_bringup:
        from .limo_driver_stop import require_stop_fix
        from .pro_bringup import pro_bringup

        if not sys.stdin.isatty():
            parser.error('LIMO Pro 실행에는 본체 터미널이나 docker exec -it가 필요합니다.')
        signal.signal(signal.SIGTERM, handle_hangup)
        try:
            with pro_bringup(args.log_dir, args.pro_launch) as (output, odom_topic):
                limo_twist = output == '/cmd_vel'
                if args.limo_twist and not limo_twist:
                    parser.error('Pro 차체가 /cmd_vel을 구독하지 않습니다.')
                if limo_twist and not args.preview:
                    require_stop_fix()
                profile = drive_profile(real=True, enable_motion=not args.preview,
                                        max_speed=args.max_speed, limo_twist=limo_twist)
                return RaceConsole(str(map_file),.34,.43,args.log_dir,profile,standalone=True,
                                   rviz=args.rviz,odom_topic=odom_topic).run('race')
        except KeyboardInterrupt:
            return 130
        except (OSError, RuntimeError, ValueError) as exc:
            parser.error(str(exc))
    return RaceConsole(str(map_file),.34,.43,args.log_dir,profile,
                       standalone=True,rviz=args.rviz).run('race')


if __name__ == '__main__':
    sys.exit(main())
