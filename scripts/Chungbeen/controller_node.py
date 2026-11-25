"""Global-first controller with LiDAR-triggered LOCAL detour switching.

GLOBAL: follow the saved-map full-lap racing line; LOCAL: follow a LiDAR A*
detour. Local planner runs throughout as a collision/safety monitor. Stops
on invalid/stale data. Gazebo world obstacles are never read by this package.
"""
import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry, Path, OccupancyGrid
from tf2_ros import Buffer, TransformListener, TransformException
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32MultiArray, String, Int32
from std_srvs.srv import SetBool, Trigger
from geometry_msgs.msg import Twist, PointStamped
from .common import (path_from_ros, yaw_from_quat, wrap, latched_qos,
                     nearest_forward_index, segment_points, path_to_ros, bicycle_step)
from .route_selector import RouteSelector
from .plan_protocol import decode_plan
from .handover import local_plan_cap
from .map_tf import odom_pose_to_map
from .safety import front_obstacle_distance, obstacle_speed_cap
from .speed_policy import fastest_safe_command, accelerate_with_safety_cap
from .aggression_policy import recovery_level
from .recovery import (Breadcrumbs, GlobalBacktrack, FailedRouteMemory,
                       reverse_steer, reverse_rollout, reverse_speed_command)


class LiveController(Node):
    def __init__(self):
        super().__init__('live_controller')
        self.declare_parameter('max_speed',1.0)
        self.declare_parameter('drive_strategy','race')
        self.declare_parameter('wheelbase',0.24)
        self.declare_parameter('max_steer',0.42)
        self.declare_parameter('max_yaw_rate',1.55)
        self.declare_parameter('detour_speed',1.0)
        self.declare_parameter('control_hz',20.0)
        self.declare_parameter('max_forward_accel',1.3)
        self.declare_parameter('max_scan_age',0.35)
        self.declare_parameter('max_grid_age',0.50)
        self.declare_parameter('emergency_range',0.30)
        self.declare_parameter('finish_near',0.75)
        self.declare_parameter('finish_fraction',0.90)
        self.declare_parameter('global_horizon',4.0)
        self.declare_parameter('rejoin_distance',0.40)
        self.declare_parameter('clear_frames',3)
        self.declare_parameter('braking_reaction',0.25)
        self.declare_parameter('braking_decel',1.6)
        self.declare_parameter('front_clearance',0.28)
        # Unlimited retry cycles, but reverse is NEVER permitted without a
        # verified global-track corridor (rear 120 degrees are unobserved).
        self.declare_parameter('recovery_enabled',True)
        self.declare_parameter('stuck_timeout',1.4)
        self.declare_parameter('blocked_timeout',0.85)
        self.declare_parameter('reverse_speed',1.0)  # target cap, NOT guaranteed constant
        self.declare_parameter('max_reverse_accel',1.3)
        self.declare_parameter('reverse_brake_decel',1.6)
        self.declare_parameter('reverse_reaction_time',0.10)
        self.declare_parameter('reverse_stop_margin',0.035)
        self.declare_parameter('auto_start',False)
        self.declare_parameter('allow_legacy_start',False)
        self.declare_parameter('cmd_topic','/cmd_vel')
        self.declare_parameter('max_local_plan_age',1.5)
        self.declare_parameter('local_grace_speed',0.35)
        self.declare_parameter('keyboard_control',False)
        self.declare_parameter('reverse_distance',0.50)
        self.declare_parameter('reverse_timeout',6.0)
        self.declare_parameter('recovery_retry_pause',1.5)
        self.declare_parameter('replan_pause',1.0)
        self.strategy=str(self.get_parameter('drive_strategy').value).lower()
        if self.strategy not in ('global','race'):
            raise ValueError('drive_strategy must be global or race')
        self.tf_buffer=Buffer();self.tf_listener=TransformListener(self.tf_buffer,self)
        self.global_path=None;self.speed_profile=None;self.local_path=None
        self.local_seen=0;self.grid=None;self.grid_seen=0
        self.static_grid=None;self.static_grid_seen=0
        self.local_ok=False;self.ok_seen=0
        self.scan=None;self.scan_seen=0
        self.pose=None;self.curr_v=0.;self.pose_seen=0
        self.enable=False;self.laps_completed=0;self.prev_steer=0.;self.prev_v=0.
        self.start_xy=None;self.global_nearest=None;self.steps=0
        self.last_mode='STOP';self.mode_seen=0.0;self.mode_stamp=None
        self.local_stamp=None;self.processed_stamp=None
        self.atomic_plan_received=False;self.local_plan_reason=''
        self.selector=RouteSelector(
            clear_frames=int(self.get_parameter('clear_frames').value),
            rejoin_distance=float(self.get_parameter('rejoin_distance').value))
        self.reported_drive_mode=None
        self.breadcrumbs=Breadcrumbs()
        self.odom_xy=None
        self.forward_progress_xy=None
        self.forward_progress_time=time.monotonic()
        self.last_forward_command=0.0
        self.failure_since=None
        self.recovery_stage='NORMAL'
        self.stage_since=0.0
        self.reverse_origin=None
        self.global_backtrack=None
        self.reverse_distance_odom=0.0
        self.reverse_last_odom=None
        self.recovery_wait_reason=''
        self.last_attempted_path=None
        self.failed_routes=FailedRouteMemory(max_routes=16)
        self.recovery_episode=False
        self.recovery_attempts=0
        self.recovery_level=0
        self.force_local_until_rejoin=False
        self.recovery_progress_start=None
        self.recovery_reason=''
        self.active_path_sent=0.0
        self.last_speed_status=0.0
        self.matched_profile=False
        self._keyboard_fd=None
        self._keyboard_previous=None
        self.create_subscription(Path,'/live/global_path',self.on_global,latched_qos())
        self.create_subscription(Float32MultiArray,'/live/global_speed',self.on_speed,latched_qos())
        self.create_subscription(Path,'/live/local_path',self.on_local,latched_qos())
        self.create_subscription(String,'/live/local_plan',self.on_atomic_local_plan,1)
        self.create_subscription(Bool,'/live/local_ok',self.on_ok,latched_qos())
        self.create_subscription(OccupancyGrid,'/live/safety_grid',self.on_grid,1)
        self.create_subscription(OccupancyGrid,'/live/static_grid',self.on_static_grid,1)
        self.create_subscription(String,'/live/local_mode',self.on_mode,1)
        self.create_subscription(Odometry,'/odom',self.on_odom,qos_profile_sensor_data)
        self.create_subscription(LaserScan,'/scan',self.on_scan,qos_profile_sensor_data)
        # Legacy Bool start topic remains for compatibility. Prefer this node's
        # SetBool service: no separate live_start process is necessary.
        if bool(self.get_parameter('allow_legacy_start').value):
            self.create_subscription(Bool,'/live/enable',self.on_enable,latched_qos())
        self.create_service(SetBool,'/live/race_enable',self.on_race_enable_service)
        self.create_service(Trigger,'/live/ready',self.on_ready_service)
        self.race_active_pub=self.create_publisher(Bool,'/live/race_active',latched_qos())
        self.pub=self.create_publisher(Twist,str(self.get_parameter('cmd_topic').value),1)
        self.status_pub=self.create_publisher(String,'/live/status',latched_qos())
        self.speed_status_pub=self.create_publisher(String,'/live/speed_status',1)
        self.drive_mode_pub=self.create_publisher(String,'/live/drive_mode',latched_qos())
        self.active_path_pub=self.create_publisher(Path,'/live/active_path',1)
        self.recovery_block_pub=self.create_publisher(PointStamped,'/live/recovery_block',1)
        self.failed_path_pub=self.create_publisher(Path,'/live/recovery_failed_path',1)
        self.recovery_clear_pub=self.create_publisher(Bool,'/live/recovery_clear',1)
        self.recovery_level_pub=self.create_publisher(Int32,'/live/recovery_level',latched_qos())
        self.create_timer(1./max(2.,float(self.get_parameter('control_hz').value)),self.tick)
        self.recovery_level_pub.publish(Int32(data=0))
        self.get_logger().info(f'{self.strategy.upper()} controller ready; /live/race_enable starts/stops.')
        if bool(self.get_parameter('auto_start').value):
            self._set_race_enabled(True,'auto_start')
        else:
            self.race_active_pub.publish(Bool(data=False))

    def on_global(self,msg):
        if msg.header.frame_id!='map':
            self.get_logger().error('Refusing global path not in map frame');return
        p=path_from_ros(msg)
        if len(p)>100:
            self.global_path=p;self.global_nearest=None;self.steps=0;self.start_xy=None;self.laps_completed=0
            self.selector.reset()
            self.get_logger().info('Controller got global racing line (GLOBAL preferred).')

    def on_speed(self,msg):
        self.speed_profile=np.asarray(msg.data,dtype=float)

    def on_local(self,msg):
        if self.atomic_plan_received:return
        if msg.header.frame_id!='map':return
        p=path_from_ros(msg)
        if len(p)>1:
            self.local_path=p
            self.local_stamp=(int(msg.header.stamp.sec),int(msg.header.stamp.nanosec))
            self.local_seen=time.monotonic()

    def on_ok(self,msg):
        if self.atomic_plan_received:return
        self.local_ok=bool(msg.data);self.ok_seen=time.monotonic()

    def on_grid(self,msg):
        if msg.header.frame_id!='map':return
        self.grid=msg;self.grid_seen=time.monotonic()

    def on_static_grid(self,msg):
        if msg.header.frame_id!='map':return
        self.static_grid=msg;self.static_grid_seen=time.monotonic()

    def on_mode(self,msg):
        if self.atomic_plan_received:return
        # Pair the status with the exact path from the same local planning cycle.
        try:
            kind,sec,nsec=msg.data.rsplit('|',2)
            stamp=(int(sec),int(nsec))
            if kind not in ('FOLLOW','DETOUR','DETOUR_UNSMOOTHED','STOP'):
                raise ValueError(kind)
        except (ValueError,TypeError):
            self.get_logger().warning('Malformed local mode message; holding STOP.',throttle_duration_sec=3.)
            self.last_mode='STOP';self.mode_stamp=None
            return
        self.last_mode=kind
        self.mode_stamp=stamp
        self.mode_seen=time.monotonic()

    def on_atomic_local_plan(self,msg):
        """Commit path/mode together: DDS message interleaving cannot mix cycles."""
        try:
            mode,path,stamp,reason=decode_plan(msg.data)
        except (ValueError,TypeError,KeyError,OverflowError) as exc:
            self.get_logger().warning(f'Invalid atomic LOCAL plan: {exc}',throttle_duration_sec=3.)
            self.local_ok=False
            self.last_mode='STOP'
            self.local_plan_reason='INVALID_ATOMIC_PLAN'
            return
        now=time.monotonic()
        self.atomic_plan_received=True
        self.last_mode=mode
        self.mode_seen=now
        self.mode_stamp=stamp
        self.local_stamp=stamp if mode!='STOP' else None
        self.local_path=path if mode!='STOP' else None
        self.local_seen=now
        self.local_ok=(mode!='STOP')
        self.ok_seen=now
        self.local_plan_reason=reason
        if mode=='STOP' and reason:
            self.get_logger().warning(f'LOCAL planner STOP: {reason}',throttle_duration_sec=2.)

    def _report_drive_mode(self,mode):
        if self.reported_drive_mode!=mode:
            self.reported_drive_mode=mode
            self.drive_mode_pub.publish(String(data=mode))
            self.get_logger().info(f'DRIVE MODE -> {mode}')

    def on_odom(self,msg):
        p=msg.pose.pose
        odom=(p.position.x,p.position.y,yaw_from_quat(p.orientation))
        try:
            transform=self.tf_buffer.lookup_transform('map','odom',Time())
            self.pose=odom_pose_to_map(odom,transform)
            self.pose_seen=time.monotonic()
        except TransformException:
            self.pose=None
        self.curr_v=msg.twist.twist.linear.x
        self.odom_xy=np.array([odom[0],odom[1]],dtype=float)
        if self.forward_progress_xy is None:
            self.forward_progress_xy=self.odom_xy.copy()
            self.forward_progress_time=time.monotonic()
        elif np.linalg.norm(self.odom_xy-self.forward_progress_xy)>=0.045:
            self.forward_progress_xy=self.odom_xy.copy()
            self.forward_progress_time=time.monotonic()
        if self.recovery_stage=='NORMAL' and self.pose is not None:
            self.breadcrumbs.add(self.pose,self.curr_v)

    def on_scan(self,msg):
        self.scan=msg;self.scan_seen=time.monotonic()

    def on_enable(self,msg):
        # Compatibility with old /live/enable publisher (live_start).
        self._set_race_enabled(bool(msg.data),'legacy /live/enable')

    def _readiness_issues(self,now):
        """Minimum fresh data for safe immediate motion; never bypass live grid."""
        issues=[]
        if self.pose is None or now-self.pose_seen>.50:issues.append('AMCL/odom/TF')
        if self.global_path is None:issues.append('GLOBAL path')
        if self.grid is None or now-self.grid_seen>float(self.get_parameter('max_grid_age').value):
            issues.append('live LiDAR safety grid')
        if self.scan is None or now-self.scan_seen>float(self.get_parameter('max_scan_age').value):
            issues.append('scan')
        if self.strategy=='race' and not self.atomic_plan_received:
            issues.append('LOCAL planner initial response')
        return issues

    def on_ready_service(self,request,response):
        issues=self._readiness_issues(time.monotonic())
        response.success=not issues
        response.message=(f'{self.strategy.upper()} READY (G=start)' if not issues else
                          'Not ready: '+', '.join(issues))
        return response

    def on_race_enable_service(self,request,response):
        if request.data:
            issues=self._readiness_issues(time.monotonic())
            if issues:
                response.success=False
                response.message='Cannot start yet: '+', '.join(issues)
                return response
        self._set_race_enabled(bool(request.data),'controller service')
        response.success=True
        response.message=('Race started; active safety monitor remains enabled.'
                          if self.enable else 'Race stopped; /cmd_vel=0.')
        return response

    def _set_race_enabled(self,enabled,source):
        old=self.enable
        self.enable=bool(enabled)
        if self.enable and not old:
            if self.pose is not None:
                self.start_xy=self.pose[:2].copy()
                self.steps=0;self.global_nearest=None;self.laps_completed=0
            self.recovery_stage='NORMAL';self.failure_since=None
            self.recovery_attempts=0
            self.recovery_level=0
            self.force_local_until_rejoin=False
            self.recovery_level_pub.publish(Int32(data=0))
            self.recovery_clear_pub.publish(Bool(data=True))
            self.global_backtrack=None;self.recovery_episode=False
            self.last_attempted_path=None
            self.failed_routes.clear()
            self.breadcrumbs.reset()
            self.recovery_progress_start=None
            self.last_forward_command=0.0
            self.forward_progress_time=time.monotonic()
            self.get_logger().info(f'RACE START via {source}; awaiting safety checks.')
        if not self.enable:
            self.recovery_stage='NORMAL';self.failure_since=None
            self.last_forward_command=0.0
            self.global_backtrack=None
            self.stop()
            if old:self.get_logger().info(f'RACE STOP via {source}.')
        if old!=self.enable:
            self.race_active_pub.publish(Bool(data=self.enable))

    def start_keyboard(self):
        """Optional G/S keys inside `ros2 run ... live_controller` TTY."""
        import sys,termios,tty
        if not sys.stdin.isatty():
            self.get_logger().warning('No controller TTY; use /live/race_enable or auto_start.')
            return
        try:
            self._keyboard_fd=sys.stdin.fileno()
            self._keyboard_previous=termios.tcgetattr(self._keyboard_fd)
            tty.setcbreak(self._keyboard_fd)
            self.create_timer(.05,self._keyboard_tick)
            self.get_logger().info('Controller keys: G=start, S=stop, Ctrl+C=exit.')
        except (OSError,termios.error) as exc:
            self.get_logger().warning(f'Unable to enable keyboard: {exc}')
            self.stop_keyboard()

    def _keyboard_tick(self):
        import sys,select
        if self._keyboard_fd is None:return
        ready,_,_=select.select([sys.stdin],[],[],0.)
        if ready:
            key=sys.stdin.read(1).lower()
            if key=='g':self._set_race_enabled(True,'controller G key')
            elif key=='s':self._set_race_enabled(False,'controller S key')

    def stop_keyboard(self):
        if self._keyboard_fd is None or self._keyboard_previous is None:return
        import termios
        try:termios.tcsetattr(self._keyboard_fd,termios.TCSADRAIN,self._keyboard_previous)
        except termios.error:pass
        self._keyboard_fd=None;self._keyboard_previous=None

    def stop(self):
        # At ROS context shutdown the publisher no longer exists; do not raise
        # another exception from destroy_node. Press S *before* Ctrl+C.
        if rclpy.ok():
            try:
                self.pub.publish(Twist())
            except Exception:
                self.get_logger().warning('Unable to publish STOP at shutdown.',throttle_duration_sec=2.)
        self.prev_v=0.0
        self.prev_steer=0.0
        self.last_forward_command=0.0

    def _safe_xy(self,x,y,static=False):
        g=self.static_grid if static else self.grid
        if g is None:return False
        res=g.info.resolution
        if res<=0:return False
        c=int(math.floor((x-g.info.origin.position.x)/res))
        r=int(math.floor((y-g.info.origin.position.y)/res))
        if not (0<=c<g.info.width and 0<=r<g.info.height):return False
        return g.data[r*g.info.width+c]==0

    def _front_too_close(self):
        return (front_obstacle_distance(self.scan) <=
                float(self.get_parameter('emergency_range').value))

    def _approach_speed_limit(self, maximum):
        return obstacle_speed_cap(
            front_obstacle_distance(self.scan),
            maximum_speed=maximum,
            # Old scan data consumes a portion of reaction distance at 1 m/s.
            reaction_time=(float(self.get_parameter('braking_reaction').value)
                           +max(0.0,time.monotonic()-self.scan_seen)),
            brake_decel=float(self.get_parameter('braking_decel').value),
            front_clearance=float(self.get_parameter('front_clearance').value))

    def _recovery_inputs_fresh(self,now):
        return (self.pose is not None and self.odom_xy is not None and
                self.grid is not None and self.scan is not None and
                now-self.pose_seen<0.50 and
                now-self.scan_seen<float(self.get_parameter('max_scan_age').value) and
                now-self.grid_seen<float(self.get_parameter('max_grid_age').value) and
                self.static_grid is not None and
                now-self.static_grid_seen<float(self.get_parameter('max_grid_age').value))

    def _failed_forward_path(self):
        if self.last_attempted_path is not None and len(self.last_attempted_path)>1:
            return self.last_attempted_path
        if self.global_path is None or self.pose is None:
            return None
        i=nearest_forward_index(self.global_path,self.pose[:2])
        return np.vstack((self.pose[:2],segment_points(self.global_path,i,3.0)))

    def _set_recovery_level(self,level):
        level=max(0,min(3,int(level)))
        if level!=self.recovery_level:
            self.recovery_level=level
            self.recovery_level_pub.publish(Int32(data=level))
            self.get_logger().warning(f'RECOVERY ROUTE LEVEL {level}/3: more clearance and novelty')

    def _request_recovery(self,reason,now):
        if not bool(self.get_parameter('recovery_enabled').value):
            self.stop();self._report_drive_mode('STOP')
            return False
        if self.recovery_stage!='NORMAL':
            return False
        self.recovery_attempts+=1  # informational only: NEVER caps retries
        self._set_recovery_level(recovery_level(self.recovery_attempts))
        self.recovery_episode=True
        self.recovery_progress_start=self.odom_xy.copy() if self.odom_xy is not None else None
        self.recovery_reason=str(reason)
        self.recovery_stage='BRAKE'
        self.stage_since=now
        self.reverse_origin=self.odom_xy.copy() if self.odom_xy is not None else None
        self.reverse_last_odom=self.reverse_origin.copy() if self.reverse_origin is not None else None
        self.reverse_distance_odom=0.0
        self.global_backtrack=None
        enough_history=(self.pose is not None and
                        self.breadcrumbs.previous_target(
                            self.pose,lookback=float(self.get_parameter('reverse_distance').value)) is not None)
        if self.global_path is not None and enough_history:
            try:
                ref=GlobalBacktrack(self.global_path,
                    distance=float(self.get_parameter('reverse_distance').value))
                if ref.begin(self.pose):
                    self.global_backtrack=ref
                    reverse_preview=np.asarray([
                        ref.point_at(ref.start_s-d) for d in
                        np.linspace(0.,ref.distance,26)],dtype=float)
                    self.active_path_pub.publish(path_to_ros(
                        reverse_preview,'map',self.get_clock().now().to_msg()))
            except ValueError as exc:
                self.get_logger().warning(f'Global reverse reference unavailable: {exc}')
        self.failure_since=None
        self.last_forward_command=0.0
        # Do not blindly reverse 0.5m when the car has not traversed 0.5m!
        # This commonly happens when GLOBAL is initially too near a wall.
        if not enough_history:
            self.recovery_stage='REPLAN'
            self.stage_since=now
        # Record the FULL failed route, so the local planner must search for
        # a materially different and safer route before resuming.
        route=self._failed_forward_path()
        if route is not None:
            self.failed_routes.add(route)
            self.failed_path_pub.publish(path_to_ros(route,'map',self.get_clock().now().to_msg()))
        # Do NOT synthesize a hard obstacle 0.65m in front of the robot.
        # v0.11 stamped an unobserved phantom block for every planner failure,
        # which could seal a valid narrow corridor and cause endless REPLAN.
        # Real obstacles come from the LiDAR map; failure memory only imposes
        # a SOFT penalty plus route novelty (never fabricates occupied cells).
        self.get_logger().warning(
            f'RECOVERY #{self.recovery_attempts}: {reason}; '
            + ('global-track reverse 0.50m (target up to 1.0 m/s)'
               if enough_history else 'SKIP REVERSE (less than 0.5m verified driving history)')
            + '; reject repeated LOCAL route; unlimited retries.')
        self.stop();self._report_drive_mode('RECOVERY_BRAKE' if enough_history
                                            else 'RECOVERY_REPLAN')
        return True

    def _on_blocked(self,reason,now):
        self.stop();self._report_drive_mode('STOP')
        if self.failure_since is None:
            self.failure_since=now
            return
        if now-self.failure_since>=float(self.get_parameter('blocked_timeout').value):
            self._request_recovery(reason,now)

    def _reverse_safety_failure(self,steer,speed):
        """Specific failure for diagnostics; None means mapped checks passed.

        This cannot detect new obstacles in the rear scan blind zone.
        """
        ref=self.global_backtrack
        if ref is None:return 'GLOBAL reference missing'
        if not self._recovery_inputs_fresh(time.monotonic()):
            return 'scan / odom / costmap / AMCL stale'
        speed=float(speed)
        if not math.isfinite(speed) or speed<=0.:
            return 'invalid reverse speed'
        remaining=max(0.,ref.distance-(ref.start_s-ref.current_s))
        brake=max(.2,float(self.get_parameter('reverse_brake_decel').value))
        preview=min(remaining+.01,max(.22,
                    speed*float(self.get_parameter('reverse_reaction_time').value)
                    +speed*speed/(2.*brake)+.08))
        horizon=preview/speed
        origin=self.pose[:2]
        for x,y in reverse_rollout(
                self.pose,steer,speed=-speed,
                wheelbase=float(self.get_parameter('wheelbase').value),
                horizon=horizon):
            displacement=float(np.linalg.norm(np.array([x,y])-origin))
            if not ref.on_corridor((x,y),tolerance=.20):
                return f'GLOBAL corridor deviation at {displacement:.2f}m'
            if not self.breadcrumbs.near_history((x,y),margin=.20):
                return f'visited driving corridor missing at {displacement:.2f}m'
            if not self._safe_xy(x,y,static=True):
                return f'static mapped corridor blocked at {displacement:.2f}m'
            if displacement>.12 and not self._safe_xy(x,y):
                return f'live inflated LiDAR grid blocked at {displacement:.2f}m'
        return None

    def _reverse_is_safe(self,steer,speed):
        return self._reverse_safety_failure(steer,speed) is None

    def _reverse_candidate(self):
        """Compute safe candidate when attempting/retrying reverse."""
        ref=self.global_backtrack
        if ref is None or self.pose is None:
            return None,0.,'GLOBAL reference unavailable'
        if ref.update(self.pose) is None:
            return None,0.,'GLOBAL projection unavailable'
        steer=reverse_steer(self.pose,ref.target(lookbehind=.20),
                            wheelbase=float(self.get_parameter('wheelbase').value),
                            max_steer=float(self.get_parameter('max_steer').value))
        if steer is None:
            return None,0.,'rearward steering geometry invalid'
        remaining=max(0.,ref.distance-(ref.start_s-ref.current_s))
        speed=reverse_speed_command(
            target=float(self.get_parameter('reverse_speed').value),
            previous=max(0.,-self.prev_v),measured=self.curr_v,
            remaining=remaining,
            dt=1./max(2.,float(self.get_parameter('control_hz').value)),
            accel=float(self.get_parameter('max_reverse_accel').value),
            brake_decel=float(self.get_parameter('reverse_brake_decel').value),
            reaction_time=float(self.get_parameter('reverse_reaction_time').value),
            stop_margin=float(self.get_parameter('reverse_stop_margin').value),
            max_yaw_rate=float(self.get_parameter('max_yaw_rate').value),
            steer=steer,wheelbase=float(self.get_parameter('wheelbase').value))
        if speed<=.01:
            return steer,0.,'brake / acceleration limit at reverse waypoint'
        return steer,speed,self._reverse_safety_failure(steer,speed)

    def _wait_recovery(self,now,why):
        self.stop();self.recovery_wait_reason=why
        self.recovery_stage='WAIT_SAFE';self.stage_since=now
        self._report_drive_mode('RECOVERY_WAIT')
        self.get_logger().warning(f'RECOVERY WAIT: {why}; will retry when safe.',throttle_duration_sec=2.)

    def _recover_tick(self,now):
        if self.recovery_stage=='WAIT_SAFE':
            self.stop();self._report_drive_mode('RECOVERY_WAIT')
            if now-self.stage_since < float(self.get_parameter('recovery_retry_pause').value):
                return
            if not self._recovery_inputs_fresh(now):
                self.stage_since=now
                return
            if self.global_backtrack is None:
                try:
                    ref=GlobalBacktrack(self.global_path,
                        distance=float(self.get_parameter('reverse_distance').value))
                    if ref.begin(self.pose):self.global_backtrack=ref
                except (ValueError,TypeError):pass
            if self.global_backtrack is None:
                why='GLOBAL projection unavailable'
            else:
                progress=self.global_backtrack.update(self.pose)
                if (progress is not None and
                        progress>=self.global_backtrack.distance-.04 and
                        self.reverse_distance_odom>=self.global_backtrack.distance-.085 and
                        abs(self.curr_v)<.09):
                    self._finish_reverse(now)
                    return
                _steer,_speed,why=self._reverse_candidate()
            # Do not jump to BRAKE merely because the pause expired. Confirm
            # the actual reverse corridor is clear before changing mode.
            if why is None:
                self.recovery_stage='BRAKE'
                self.stage_since=now
                self.get_logger().info('Reverse corridor re-validated; retrying brake/reverse.')
            else:
                if why!=self.recovery_wait_reason:
                    self.get_logger().warning(f'RECOVERY WAIT detail: {why}')
                self.recovery_wait_reason=why
                self.stage_since=now
            return
        if not self._recovery_inputs_fresh(now):
            self._wait_recovery(now,'stale scan / odometry / costmap / localization')
            return
        if self.recovery_stage=='BRAKE':
            self.stop();self._report_drive_mode('RECOVERY_BRAKE')
            if now-self.stage_since>=.30 and abs(self.curr_v)<.055:
                if self.global_backtrack is None:
                    self._wait_recovery(now,'cannot safely project pose onto GLOBAL line')
                else:
                    self.recovery_stage='REVERSE';self.stage_since=now
            return
        if self.recovery_stage=='REVERSE':
            ref=self.global_backtrack
            progress=ref.update(self.pose) if ref is not None else None
            if progress is None:
                self._wait_recovery(now,'lost proximity to GLOBAL reverse corridor')
                return
            if (self.reverse_last_odom is not None and self.odom_xy is not None):
                moved=float(np.linalg.norm(self.odom_xy-self.reverse_last_odom))
                if self.curr_v < -.025 and .001<moved<.085:
                    self.reverse_distance_odom+=moved
                self.reverse_last_odom=self.odom_xy.copy()
            # A small stopping margin is required at high commanded speed.
            # Complete within 4cm of the planned 0.50m, only once the car is
            # nearly stopped and odometry confirms genuine backward travel.
            if (progress>=ref.distance-.04 and
                    self.reverse_distance_odom>=ref.distance-.085 and
                    abs(self.curr_v)<.09):
                self._finish_reverse(now)
                return
            if progress>=ref.distance+.055 or now-self.stage_since>=float(
                    self.get_parameter('reverse_timeout').value):
                self._wait_recovery(now,'reverse progress/timeout mismatch')
                return
            steer=reverse_steer(self.pose,ref.target(lookbehind=.20),
                                wheelbase=float(self.get_parameter('wheelbase').value),
                                max_steer=float(self.get_parameter('max_steer').value))
            if steer is None:
                self._wait_recovery(now,'reverse steering target invalid')
                return
            remaining=max(0.,ref.distance-progress)
            speed=reverse_speed_command(
                target=float(self.get_parameter('reverse_speed').value),
                previous=max(0.,-self.prev_v),
                measured=self.curr_v,remaining=remaining,
                dt=1./max(2.,float(self.get_parameter('control_hz').value)),
                accel=float(self.get_parameter('max_reverse_accel').value),
                brake_decel=float(self.get_parameter('reverse_brake_decel').value),
                reaction_time=float(self.get_parameter('reverse_reaction_time').value),
                stop_margin=float(self.get_parameter('reverse_stop_margin').value),
                max_yaw_rate=float(self.get_parameter('max_yaw_rate').value),
                steer=steer,wheelbase=float(self.get_parameter('wheelbase').value))
            if speed>0.01:
                failure=self._reverse_safety_failure(steer,speed)
                if failure is not None:
                    self._wait_recovery(now,failure)
                    return
            if speed<=0.01:
                # Hard command stop when predicted braking needs the remaining
                # space. Resume creeping if odometry shows the car actually
                # stopped short of the 0.5m reverse target.
                self.stop();self._report_drive_mode('RECOVERY_BRAKE')
                return
            v=-speed
            cmd=Twist();cmd.linear.x=v
            cmd.angular.z=v*math.tan(steer)/float(self.get_parameter('wheelbase').value)
            self.pub.publish(cmd)
            self.prev_v=v;self.prev_steer=steer
            self._report_drive_mode('RECOVERY_REVERSE')
            if now-self.last_speed_status>=.5:
                self.speed_status_pub.publish(String(data=(
                    f'mode=RECOVERY_REVERSE desired=-1.00 cap={speed:.2f} '
                    f'cmd={v:.2f} measured={self.curr_v:.2f} m/s')))
                self.last_speed_status=now
            return
        if self.recovery_stage=='REPLAN':
            self.stop();self._report_drive_mode('RECOVERY_REPLAN')
            # Keep searching forever; systematically prefer safer alternatives
            # while waiting instead of endlessly requesting the same plan.
            self._set_recovery_level(recovery_level(self.recovery_attempts,now-self.stage_since))
            if now-self.stage_since<float(self.get_parameter('replan_pause').value):
                return
            # Only accept a newly issued matched path, and avoid any old
            # failed forward corridor; local node enforces route novelty.
            ready=(self.local_ok and self.last_mode in ('DETOUR','FOLLOW') and
                   self.mode_stamp is not None and self.mode_stamp==self.local_stamp and
                   now-self.mode_seen<.7 and now-self.local_seen<.7 and
                   now-self.grid_seen<.7 and
                   self.local_seen>self.stage_since and
                   self.local_path is not None and
                   self.failed_routes.different(self.local_path))
            if ready:
                self.recovery_stage='NORMAL'
                self.selector.reset()
                self.selector.active='LOCAL'  # explicitly take the new safe path
                self.force_local_until_rejoin=True
                self.processed_stamp=self.mode_stamp
                self.failure_since=None
                self.forward_progress_xy=self.odom_xy.copy()
                self.forward_progress_time=now
                self.last_attempted_path=self.local_path.copy()
                self.get_logger().info('Different collision-checked LOCAL path ready: resuming.')
            return  # no timeout/counter: search and wait as long as required

    def _finish_reverse(self,now):
        self.stop()
        self.breadcrumbs.trim_to_pose(self.pose)
        self.recovery_stage='REPLAN'
        self.stage_since=now
        self.global_backtrack=None
        self.get_logger().info('0.5 m GLOBAL arc-length reverse completed. Waiting for different LOCAL route.')

    def _desired_steer(self,path):
        xy=self.pose[:2];yaw=self.pose[2]
        distances=np.linalg.norm(path-xy,axis=1)
        k=int(np.argmin(distances))
        lookahead=max(0.47,min(0.83,0.48+0.32*max(0.,self.curr_v)))
        run=0.;target=path[-1]
        for i in range(k+1,len(path)):
            run+=float(np.linalg.norm(path[i]-path[i-1]))
            if run>=lookahead:
                target=path[i];break
        dx=float(target[0]-xy[0]);dy=float(target[1]-xy[1])
        dist=max(.1,math.hypot(dx,dy))
        alpha=wrap(math.atan2(dy,dx)-yaw)
        steer=math.atan2(2.*float(self.get_parameter('wheelbase').value)*math.sin(alpha),dist)
        return float(np.clip(steer,-float(self.get_parameter('max_steer').value),
                              float(self.get_parameter('max_steer').value))),k

    def _best_command(self,path,steer_ref,v_cap):
        return fastest_safe_command(
            path,self.pose,v_cap,steer_ref,self.prev_steer,
            self._safe_xy,
            wheelbase=float(self.get_parameter('wheelbase').value),
            max_steer=float(self.get_parameter('max_steer').value),
            max_yaw_rate=float(self.get_parameter('max_yaw_rate').value))

    def _lap_done(self):
        if self.global_path is None or self.pose is None:return False
        n=len(self.global_path)
        k=nearest_forward_index(self.global_path,self.pose[:2],self.global_nearest,window=55)
        if self.global_nearest is not None:
            forward=(k-self.global_nearest)%n
            if 0<forward<max(10,n//12):self.steps+=forward
        self.global_nearest=k
        if self.start_xy is None:
            self.start_xy=self.pose[:2].copy()
            return False
        return (self.steps>n*float(self.get_parameter('finish_fraction').value)
                and np.linalg.norm(self.pose[:2]-self.start_xy)
                   <float(self.get_parameter('finish_near').value))

    def tick(self):
        # Controller heartbeat; independent cmd_vel watchdog consumes it.
        self.race_active_pub.publish(Bool(data=bool(self.enable)))
        if not self.enable:
            self.stop()
            self._report_drive_mode('STOP')
            return
        now=time.monotonic()
        if self.recovery_stage!='NORMAL':
            self._recover_tick(now)
            return
        issues=self._readiness_issues(now)
        if issues:
            self.failure_since=None
            self.stop();self._report_drive_mode('WAIT_SENSORS')
            self.get_logger().warning('WAIT/STOP: '+', '.join(issues),throttle_duration_sec=2.)
            return
        local_valid=(self.atomic_plan_received and self.local_path is not None and
                     self.local_ok and self.last_mode in ('FOLLOW','DETOUR','DETOUR_UNSMOOTHED') and
                     self.mode_stamp == self.local_stamp and
                     now-self.local_seen<float(self.get_parameter('max_local_plan_age').value) and
                     now-self.mode_seen<float(self.get_parameter('max_local_plan_age').value))
        # LOCAL STOP or temporary planner lag is not by itself a collision.
        # Always try the GLOBAL line with a CURRENT collision-checked rollout.
        # If it is blocked, _on_blocked initiates reverse/replan.
        if self.strategy=='race' and not local_valid:
            self.get_logger().warning('LOCAL unavailable: testing GLOBAL fallback against fresh LiDAR grid',
                                      throttle_duration_sec=2.)
        # Full-lap trajectory is cyclic: count the lap, reset the lap-progress
        # accumulator, and keep driving. Only S or safety interlocks stop it.
        if self._lap_done():
            self.laps_completed += 1
            self.steps = 0
            self.get_logger().info(f'LAP {self.laps_completed} COMPLETE: continuing next lap.')
            self.status_pub.publish(String(data=f'LAP {self.laps_completed} COMPLETE; CONTINUING'))
        if self._front_too_close():
            self._on_blocked('front obstacle too close',now)
            self.get_logger().warning('EMERGENCY FRONT: braking, then considering reverse',throttle_duration_sec=1.)
            return

        # Apply each paired local-planning frame once. DETOUR enters LOCAL
        # immediately; FOLLOW returns to GLOBAL only after several successive
        # clear frames AND a close, safe rejoin to the global racing line.
        nearest=nearest_forward_index(self.global_path,self.pose[:2],self.global_nearest)
        dist_to_global=float(np.linalg.norm(self.global_path[nearest]-self.pose[:2]))
        if local_valid and self.processed_stamp!=self.mode_stamp:
            if self.strategy=='race' or self.force_local_until_rejoin:
                self.selector.update(self.last_mode,dist_to_global)
            self.processed_stamp=self.mode_stamp
        if (self.force_local_until_rejoin and self.selector.active=='GLOBAL'
                and dist_to_global<=float(self.get_parameter('rejoin_distance').value)):
            self.force_local_until_rejoin=False
            self.get_logger().info('Recovery complete: returned to GLOBAL line')
        use_local=(local_valid and self.selector.active=='LOCAL' and
                   (self.strategy=='race' or self.force_local_until_rejoin))

        if use_local:
            path=self.local_path
            mode='LOCAL'
        else:
            # A short WRAPPED section of the true global racing line (not the
            # local planner's FOLLOW preview). Works across the lap seam.
            segment=segment_points(self.global_path,nearest,
                float(self.get_parameter('global_horizon').value))
            path=np.vstack((self.pose[:2],segment))
            mode='GLOBAL'

        if len(path)<2 or np.linalg.norm(self.pose[:2]-path[0])>0.7:
            self._on_blocked('local route disconnected',now)
            self.get_logger().warning('Selected path starts too far from car',throttle_duration_sec=2.)
            return
        target_steer,_=self._desired_steer(path)
        vmax=float(self.get_parameter('max_speed').value)
        # The global speed profile is valid for the GLOBAL curvature only.
        # Evaluate the LOCAL route using its own collision-checked rollouts.
        if (not use_local and self.speed_profile is not None and
                len(self.speed_profile)==len(self.global_path)):
            vmax=min(vmax,float(self.speed_profile[nearest]))
        if use_local:
            vmax=min(vmax,float(self.get_parameter('detour_speed').value))
        # Short grace only for an already valid atomic plan. An independent,
        # fresh LiDAR grid and per-cycle rollout still constrain every command.
        # Do not continue at racing speed if LOCAL replanning is slow.
        local_age=now-self.local_seen
        if use_local and local_age>0.65:
            vmax=local_plan_cap(vmax,local_age,grace_speed=float(self.get_parameter('local_grace_speed').value))
            self.get_logger().warning(f'LOCAL planning delay {local_age:.2f}s: crawl on validated route',
                                      throttle_duration_sec=2.)
        # LOCAL detours may cruise at 1.0 m/s only after speed-specific
        # trajectory / Ackermann and obstacle safety checks pass.
        vmax=self._approach_speed_limit(vmax)
        if vmax<0.09:
            self._on_blocked('insufficient forward LiDAR clearance',now)
            self.get_logger().warning('BRAKE/STOP: insufficient front room',throttle_duration_sec=1.)
            return
        choice=self._best_command(path,target_steer,vmax)
        if choice is None:
            self._on_blocked('no safe Ackermann rollout',now)
            self.get_logger().warning('NO SAFE ACKERMANN ROLLOUT',throttle_duration_sec=1.)
            return
        v,steer=choice
        if (self.last_forward_command>0.15 and
                now-self.forward_progress_time>=float(self.get_parameter('stuck_timeout').value)):
            self._request_recovery('forward command without odometry motion (possible collision)',now)
            return
        # After a meaningful successful reroute, clear this recovery episode.
        # Failed cycles are unlimited; this counter is only for diagnostics.
        if self.recovery_progress_start is None:
            self.recovery_progress_start=self.odom_xy.copy() if self.odom_xy is not None else None
        elif (self.recovery_episode and self.odom_xy is not None and
              np.linalg.norm(self.odom_xy-self.recovery_progress_start)>1.2):
            self.recovery_attempts=0
            self.recovery_episode=False
            self._set_recovery_level(0)
            self.recovery_clear_pub.publish(Bool(data=True))
            self.failed_routes.clear()
            self.recovery_progress_start=self.odom_xy.copy()
        self.failure_since=None
        dt=1./max(2.,float(self.get_parameter('control_hz').value))
        v=accelerate_with_safety_cap(
            v,self.prev_v,dt,
            float(self.get_parameter('max_forward_accel').value),vmax)
        w=v*math.tan(steer)/float(self.get_parameter('wheelbase').value)
        cmd=Twist();cmd.linear.x=float(v);cmd.angular.z=float(w)
        self.pub.publish(cmd)
        self.prev_steer=steer;self.prev_v=v
        self.last_attempted_path=np.asarray(path,dtype=float).copy()
        self.last_forward_command=v
        self._report_drive_mode(mode)
        if now-self.last_speed_status>=.5:
            self.speed_status_pub.publish(String(data=(
                f'mode={mode} desired=1.00 cap={vmax:.2f} '
                f'cmd={v:.2f} measured={self.curr_v:.2f} m/s')))
            self.last_speed_status=now
        if now-self.active_path_sent>0.25:
            self.active_path_pub.publish(path_to_ros(path,'map',self.get_clock().now().to_msg()))
            self.active_path_sent=now

    def destroy_node(self):
        self.stop_keyboard()
        for _ in range(3):self.stop()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args);n=LiveController()
    try:
        if bool(n.get_parameter('keyboard_control').value):n.start_keyboard()
        rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:
        n.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
