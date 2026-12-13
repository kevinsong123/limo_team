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
from threading import Lock, Thread
import time
from pathlib import Path

from .drive_profile import drive_profile


def launch_args(mode, map_file, wall_min, wall_target, profile=None, *, standalone=False,
                rviz=False, odom_topic='/odom', reuse_localization=False):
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
        if reuse_localization:
            args += ['start_localization:=false', 'reuse_localization:=true', 'lite:=true']
        return args + [f'enable_motion:={str(profile.enable_motion).lower()}',
                       f'limo_twist:={str(profile.limo_twist).lower()}',
                       f'drive_strategy:={mode}', f'rviz:={str(rviz).lower()}',
                       f'odom_topic:={odom_topic}']
    args += ['reverse_speed:=0.0' if profile.ackermann else 'reverse_speed:=1.0',
             'auto_start:=false', f'drive_strategy:={mode}']
    if profile.ackermann:
        args += ['real:=true', f'enable_motion:={str(profile.enable_motion).lower()}']
    return args


class RaceServices:
    """Keep one DDS participant for repeated readiness/enable calls."""

    def __init__(self):
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from std_srvs.srv import SetBool, Trigger

        self.lock = Lock()
        self.context = Context()
        self.context.init(args=[])
        self.node = Node('limo_race_console', context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.ready_client = self.node.create_client(Trigger, '/live/ready')
        self.enable_client = self.node.create_client(SetBool, '/live/race_enable')
        self.Trigger, self.SetBool = Trigger, SetBool
        self.closed = False

    def call(self, client, request, timeout):
        with self.lock:
            if self.closed:
                return False, '주행 콘솔이 종료됐습니다.'
            deadline = time.monotonic() + timeout
            if not client.wait_for_service(timeout_sec=timeout):
                return False, f'{client.srv_name} 서비스를 찾지 못했습니다. logs로 컨트롤러를 확인하세요.'
            future = client.call_async(request)
            try:
                self.executor.spin_until_future_complete(future, timeout_sec=max(0., deadline-time.monotonic()))
                if not future.done():
                    return False, f'{client.srv_name} 서비스가 요청에 응답하지 않았습니다.'
                response = future.result()
                return response.success, response.message
            except Exception as exc:
                return False, f'{client.srv_name}: {exc}'
            finally:
                if not future.done():
                    client.remove_pending_request(future)

    def ready(self):
        return self.call(self.ready_client, self.Trigger.Request(), 2.)

    def enable(self, enabled, timeout=5.):
        return self.call(self.enable_client, self.SetBool.Request(data=enabled), timeout)

    def close(self):
        with self.lock:
            self.closed = True
            self.executor.remove_node(self.node)
            self.executor.shutdown()
            self.node.destroy_node()
            self.context.shutdown()


class RaceConsole:
    def __init__(self, map_file, wall_min, wall_target, log_dir, profile=None, *,
                 standalone=False, rviz=False, odom_topic='/odom', reuse_localization=False):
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
        self.reuse_localization = reuse_localization
        self.services = None

    def service(self, enabled, quiet=False):
        if self.mode not in ('global','race') or self.child is None or self.child.poll() is not None:
            if not quiet:print('먼저 race 모드를 실행하세요.')
            return False
        ok, result = self.services.enable(enabled, timeout=1. if quiet else 5.)
        if not quiet:
            print(('START 요청 전달' if enabled else 'STOP 요청 전달') if ok else result)
        return ok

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
                         standalone=self.standalone,rviz=self.rviz,odom_topic=self.odom_topic,
                         reuse_localization=self.reuse_localization)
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
        if self.standalone and not self.reuse_localization:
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
        return self.services.ready()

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
        print('v2')
        if self.profile.ackermann:
            if self.profile.limo_twist:
                output = '/cmd_vel' if self.profile.enable_motion else '/live/twist_preview'
            else:
                output = '/limo/ack_cmd' if self.profile.enable_motion else '/live/ackermann_preview'
            print(f'Ackermann output: {output} | speed limit: {self.profile.max_speed:.2f} m/s')
        print('명령: global (GLOBAL 추종 준비) | race (GLOBAL+LOCAL 준비) | g (출발) | s (정지) | status | logs | q')
        self.services = RaceServices()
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
            try:
                self.stop()
            finally:
                self.services.close()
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
    from .map_geometry import load_saved_map, validate_race_map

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
    parser.add_argument('--auto-localize', action='store_true',
                        help='Establish a stationary AMCL pose before starting the lightweight race stack')
    parser.add_argument('--wait-for-pose', action='store_true',
                        help='Wait for a manual initial pose from an external RViz if automatic localization fails')
    parser.add_argument('--max-speed', type=float, default=.20, help='Forward limit in m/s')
    parser.add_argument('--wheelbase', type=float, help='Ackermann wheelbase in metres')
    parser.add_argument('--max-steer', type=float, help='Maximum virtual wheel angle in radians')
    parser.add_argument('--log-dir', default='/tmp/limo_live_race_logs')
    args=parser.parse_args()
    if args.pro_launch and not args.pro_bringup:
        parser.error('--pro-launch requires --pro-bringup')
    if args.auto_localize and not args.pro_bringup:
        parser.error('--auto-localize requires --pro-bringup')
    map_file=args.map.expanduser().resolve()
    wall_min, wall_target = .34, .43
    try:
        raster, _ = load_saved_map(map_file)
        if args.auto_localize:
            try:
                validate_race_map(raster, wall_min)
            except RuntimeError as exc:
                raise ValueError(f'주행 지도 검사 실패 ({map_file}): {exc}') from exc
        profile=drive_profile(real=True,enable_motion=not args.preview,max_speed=args.max_speed,
                              wheelbase=args.wheelbase,max_steer=args.max_steer,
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
                                        max_speed=args.max_speed, wheelbase=args.wheelbase,
                                        max_steer=args.max_steer, limo_twist=limo_twist)
                if args.auto_localize:
                    from .auto_localization import estimate_pose, localization_session

                    with localization_session(map_file, args.rviz, args.log_dir) as localization:
                        pose = estimate_pose(localization, continue_after_manual=args.rviz or args.wait_for_pose)
                        if pose is None:
                            raise RuntimeError('위치 추정을 확인하지 못했습니다. --rviz로 다시 실행해 위치를 지정할 수 있습니다.')
                        if localization.poll() is not None:
                            raise RuntimeError('지도·AMCL launch가 종료됐습니다.')
                        return RaceConsole(str(map_file),wall_min,wall_target,args.log_dir,profile,standalone=True,
                                           odom_topic=odom_topic,reuse_localization=True).run('race')
                return RaceConsole(str(map_file),wall_min,wall_target,args.log_dir,profile,standalone=True,
                                   rviz=args.rviz,odom_topic=odom_topic).run('race')
        except KeyboardInterrupt:
            return 130
        except (OSError, RuntimeError, ValueError) as exc:
            parser.error(str(exc))
    return RaceConsole(str(map_file),wall_min,wall_target,args.log_dir,profile,
                       standalone=True,rviz=args.rviz).run('race')


if __name__ == '__main__':
    sys.exit(main())
