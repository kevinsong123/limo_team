"""Map-based LiDAR detours. Static track is from saved Q1 PGM only.
No Gazebo world files are used. Live scan obstacles are locally inflated.
A bounded forward-bicycle search builds turnable detours. A* with curvature
validation is a fallback; otherwise stop. Paths and safety grid use map frame.
"""
import math
import time
import copy
from concurrent.futures import ThreadPoolExecutor
from collections import deque
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry, Path
from tf2_ros import Buffer, TransformListener, TransformException
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PointStamped
from std_msgs.msg import Bool, String, Int32
from limo_racing.world_parser import world_to_grid, grid_to_world
from limo_racing.planner_core import _astar, _smooth_open_safe
from .common import latched_qos, path_from_ros, path_to_ros, yaw_from_quat, nearest_forward_index, segment_points
from .map_geometry import DEFAULT_MAP
from .map_input import RaceMap, static_corridor
from .scan_projection import ScanProjection
from .route_timing import estimated_route_time
from .map_tf import odom_pose_to_map
from .safety import path_curvature_safe
from .hybrid_detour import hybrid_detour
from .recovery import FailedRouteMemory
from .plan_protocol import encode_plan
from .handover import reanchor_route
from .aggression_policy import route_score, clearance_weight
from .continuity_policy import display_local_path, needs_local_rejoin
from .erin_track import lateral_rejoin_candidates


class LiveLocal(Node):
    def __init__(self):
        super().__init__('live_local')
        self.declare_parameter('map_file',DEFAULT_MAP)
        self.declare_parameter('drive_strategy','race')
        self.declare_parameter('resolution',0.05)
        self.declare_parameter('wall_margin',0.19)  # includes LIMO half width + tracking buffer
        self.declare_parameter('obstacle_radius',0.25) # inflate observed obstacle points
        self.declare_parameter('scan_range',4.0)
        self.declare_parameter('horizon',4.0)
        self.declare_parameter('max_speed',1.0)
        self.wheelbase=self.declare_parameter('wheelbase',.24).value
        self.max_steer=self.declare_parameter('max_steer',.42).value
        self.declare_parameter('persist_sec',0.9)
        self.declare_parameter('local_rate',10.0)  # fast callback/poll loop; planning runs in one worker
        self.replan_interval = self.declare_parameter('replan_interval', .18).value
        self.declare_parameter('hybrid_max_nodes',2200)
        self.declare_parameter('disable_wall_filter',False)
        self.declare_parameter('recovery_block_radius',0.27)
        self.declare_parameter('recovery_block_ttl',30.0)
        self.declare_parameter('route_novelty_min',0.17)
        self.pose=None; self.pose_seen=0.0; self.entry_speed=0.0
        self.tf_buffer=Buffer();self.tf_listener=TransformListener(self.tf_buffer,self)
        self.projector=ScanProjection(self.tf_buffer)
        self.global_path=None; self.last_index=None
        self.observations=deque(maxlen=12)
        self.recovery_blocks=deque(maxlen=25)
        self.failed_routes=FailedRouteMemory(max_routes=16)
        self.recovery_mode=False
        self.recovery_level=0
        self.last_ok=False
        self._planner=ThreadPoolExecutor(max_workers=1,thread_name_prefix='local_plan')
        self._future=None
        self._future_origin=None
        self._last_dispatch=0.0
        self._last_stop_publish=0.0
        self._last_failure=''
        self._generation=0
        self._future_generation=None
        self.create_subscription(Odometry,'/odom',self.on_odom,qos_profile_sensor_data)
        self.create_subscription(LaserScan,'/scan',self.projector.on_scan,qos_profile_sensor_data)
        self.create_subscription(Path,'/live/global_path',self.on_global,latched_qos())
        self.create_subscription(PointStamped,'/live/recovery_block',self.on_recovery_block,10)
        self.create_subscription(Path,'/live/recovery_failed_path',self.on_failed_path,10)
        self.create_subscription(Bool,'/live/recovery_clear',self.on_recovery_clear,10)
        self.create_subscription(Int32,'/live/recovery_level',self.on_recovery_level,latched_qos())
        self.path_pub=self.create_publisher(Path,'/live/local_path',latched_qos())
        self.atomic_pub=self.create_publisher(String,'/live/local_plan',1)
        self.mode_pub=self.create_publisher(String,'/live/local_mode',1)
        self.ok_pub=self.create_publisher(Bool,'/live/local_ok',latched_qos())
        # Safety grids are published by independent live_safety process.
        # Slow route planning must never block their refresh.
        self.raster=None;self.static_ok=None;self.wall_distance=None
        self.map_input=RaceMap(self,self.on_map)
        self.create_timer(1.0/max(1.,float(self.get_parameter('local_rate').value)),self.tick)

    def on_map(self,raster,known_free):
        self.static_ok,self.wall_distance=static_corridor(
            raster,known_free,float(self.get_parameter('wall_margin').value))
        self.raster=raster
        self.get_logger().info(f'Local track grid ready ({raster.width}x{raster.height}).')

    def on_odom(self,msg):
        p=msg.pose.pose
        odom=(p.position.x,p.position.y,yaw_from_quat(p.orientation))
        try:
            transform=self.tf_buffer.lookup_transform('map','odom',Time())
            self.pose=odom_pose_to_map(odom,transform)
            self.pose_seen=time.monotonic()
            self.entry_speed=float(msg.twist.twist.linear.x)
        except TransformException:
            self.pose=None

    def on_global(self,msg):
        if msg.header.frame_id!='map':
            self.get_logger().error('Global path must be in map coordinates')
            return
        points=path_from_ros(msg)
        if len(points)>=100:
            self.global_path=points
            self.last_index=None
            self._generation+=1
            self.get_logger().info(f'Global racing line received ({len(points)} points).')

    def on_recovery_block(self,msg):
        if msg.header.frame_id!='map':
            return
        x,y=float(msg.point.x),float(msg.point.y)
        if math.isfinite(x) and math.isfinite(y):
            self.recovery_blocks.append((time.monotonic(),x,y))
            self.get_logger().warning(
                'Recovery memory: temporarily excluding previously blocked forward corridor')

    def on_failed_path(self,msg):
        if msg.header.frame_id!='map':
            return
        if self.failed_routes.add(path_from_ros(msg)):
            self.recovery_mode=True
            self._generation+=1
            self.get_logger().warning(
                f'Failed corridor stored ({len(self.failed_routes.routes)} routes); '
                'identical local plans will be rejected')

    def on_recovery_clear(self,msg):
        if msg.data:
            self.recovery_mode=False
            self.recovery_level=0
            self._generation+=1
            self.failed_routes.clear()
            self.recovery_blocks.clear()
            self.get_logger().info('Recovery succeeded; cleared failed route memory.')

    def on_recovery_level(self,msg):
        level=max(0,min(3,int(msg.data)))
        if level != self.recovery_level:
            self.recovery_level=level
            self._generation+=1
            self.get_logger().warning(f'LOCAL route preference level={level} (0=aggressive, 3=clearance-first)')

    def _memory_penalty(self,walk,failed_routes=None):
        failed_routes = self.failed_routes if failed_routes is None else failed_routes
        if not failed_routes.routes:
            return None
        marks=np.full(walk.shape,255,dtype=np.uint8)
        for route in failed_routes.routes:
            for p in route:
                r,c=world_to_grid(float(p[0]),float(p[1]),self.raster)
                if 0<=r<walk.shape[0] and 0<=c<walk.shape[1]:
                    cv2.circle(marks,(c,r),2,0,-1)
        dist=cv2.distanceTransform(marks,cv2.DIST_L2,5)*self.raster.resolution
        return np.exp(-dist/.28).astype(np.float32)

    def _choose_safe_route(self,choices,walk,clearance,failed_routes,recovery_mode,level,entry_speed):
        best=None;best_score=(False,float('-inf'))
        speed_limit=float(self.get_parameter('max_speed').value)
        for route,kind,remaining in choices:
            if (route is None or len(route)<2 or not self._safe_direct_segment(route,walk)
                    or (kind=='DETOUR' and not path_curvature_safe(route,self.wheelbase,self.max_steer))):
                continue
            if not failed_routes.different(
                    route,float(self.get_parameter('route_novelty_min').value)):
                continue
            if recovery_mode:
                sample=FailedRouteMemory.sample(route,begin=.15,end=2.8,spacing=.12)
                if len(sample)<2:continue
                cells=[world_to_grid(float(p[0]),float(p[1]),self.raster) for p in sample]
                distances=[float(clearance[r,c])*self.raster.resolution
                           for r,c in cells if 0<=r<walk.shape[0] and 0<=c<walk.shape[1]]
                if len(distances)<len(cells):continue
                length=float(np.sum(np.linalg.norm(np.diff(route,axis=0),axis=1)))
                score=route_score(length, float(np.percentile(distances,15)),
                                  float(np.mean(distances)), failed_routes.novelty(route), level)
            else:
                # Compare at one horizon; charge the remaining distance if
                # another obstacle prevents a full rejoin there.
                score=-estimated_route_time(route,speed_limit,entry_speed)-remaining/speed_limit
            rank=(recovery_mode or remaining==0.,score)
            if rank>best_score:
                best_score=rank;best=(route,kind)
        return best

    def _dynamic_points(self):
        now=time.monotonic();ttl=float(self.get_parameter('persist_sec').value)
        valid=[xy for t,xy in self.observations if now-t<ttl and len(xy)>0]
        return np.vstack(valid) if valid else np.zeros((0,2))

    def _build_walk(self):
        walk=self.static_ok.astype(np.uint8)
        pts=self._dynamic_points()
        if len(pts):
            # Clip to a rolling 5m neighborhood and limit repeated scan points.
            near=np.sum((pts-self.pose[:2])**2,axis=1)<5.0**2
            pts=pts[near][::3]
            pixels=max(1,int(math.ceil(float(self.get_parameter('obstacle_radius').value)/self.raster.resolution)))
            for xy in pts:
                row,col=world_to_grid(float(xy[0]),float(xy[1]),self.raster)
                if 0<=row<walk.shape[0] and 0<=col<walk.shape[1]:
                    cv2.circle(walk,(col,row),pixels,0,-1)
        # Remember sites where the controller physically stalled / could not
        # proceed, including wall/model errors that a fresh scan may miss.
        now=time.monotonic()
        ttl=float(self.get_parameter('recovery_block_ttl').value)
        for stamp,x,y in list(self.recovery_blocks):
            if now-stamp>=ttl:continue
            row,col=world_to_grid(x,y,self.raster)
            if 0<=row<walk.shape[0] and 0<=col<walk.shape[1]:
                radius=max(1,int(math.ceil(float(
                    self.get_parameter('recovery_block_radius').value)/self.raster.resolution)))
                cv2.circle(walk,(col,row),radius,0,-1)
        return walk.astype(bool),len(pts)

    def _is_free(self,xy,walk):
        row,col=world_to_grid(float(xy[0]),float(xy[1]),self.raster)
        return 0<=row<walk.shape[0] and 0<=col<walk.shape[1] and bool(walk[row,col])

    def _safe_direct_segment(self,points,walk):
        if len(points)<2:return False
        for a,b in zip(points[:-1],points[1:]):
            # Sampling at < 2.5cm; no diagonal grid corner cutting.
            length=float(np.linalg.norm(b-a));n=max(2,int(math.ceil(length/0.023)))
            for f in np.linspace(0.,1.,n):
                if not self._is_free(a+(b-a)*f,walk):return False
        return True

    def _add_rejoin_choices(self,choices,route,segment,goal_index):
        goal=segment[goal_index]
        if np.linalg.norm(route[-1]-goal)>1e-6:
            route=np.vstack((route,goal))
        tail=segment[goal_index+1:]
        choices.append((np.vstack((route,tail)),'DETOUR',0.))
        if len(tail):
            remaining=float(np.linalg.norm(np.diff(segment[goal_index:],axis=0),axis=1).sum())
            choices.append((route,'DETOUR',remaining))

    def _find_route(self,walk,cur_idx,pose,path,failed_routes,recovery_mode,level,entry_speed):
        p0=pose[:2]
        seg=segment_points(path,cur_idx,float(self.get_parameter('horizon').value))
        baseline=np.vstack([p0,seg])
        can_follow=(not needs_local_rejoin(pose,seg) and self._safe_direct_segment(baseline,walk))
        if can_follow and not recovery_mode:
            return baseline,'FOLLOW'
        sr,sc=world_to_grid(float(p0[0]),float(p0[1]),self.raster)
        if not self._is_free(p0,walk):return None,'UNSAFE_POSE'
        options=list(dict.fromkeys(min(len(seg)-1,j) for j in
                                   [len(seg)-1,int(len(seg)*.80),int(len(seg)*.65)]))
        if not options:return None,'NO_TARGET'
        clearance=cv2.distanceTransform(walk.astype(np.uint8),cv2.DIST_L2,5)
        if not recovery_mode:
            offsets = ((route, 'DETOUR', 0.) for route in lateral_rejoin_candidates(seg, pose))
            detour = self._choose_safe_route(offsets,walk,clearance,failed_routes,False,level,entry_speed)
            if detour is not None:
                return detour
        penalty=self._memory_penalty(walk,failed_routes)
        choices=[]
        if can_follow:
            choices.append((baseline,'FOLLOW',0.))
        for j in options:
            goal=seg[j]
            if not self._is_free(goal,walk):continue
            tangent=seg[j]-seg[max(0,j-3)]
            if np.linalg.norm(tangent)<1e-6:continue
            goal_yaw=math.atan2(float(tangent[1]),float(tangent[0]))
            # Recovery memory biases the search away from failed corridors.
            vehicle_route=hybrid_detour(pose,goal,goal_yaw,walk,self.raster,
                                        clearance=clearance, wheelbase=self.wheelbase,
                                        max_steer=self.max_steer,
                                        max_nodes=int(self.get_parameter('hybrid_max_nodes').value),
                                        avoid_penalty=penalty,
                                        clearance_weight=clearance_weight(level))
            if vehicle_route is not None:
                self._add_rejoin_choices(choices,vehicle_route,seg,j)
            # If the first solution repeats the obstacle approach, explicitly
            # try left/right-biased alternatives, without violating steer bounds.
            if recovery_mode and (
                    vehicle_route is None or not failed_routes.different(
                        vehicle_route,float(self.get_parameter('route_novelty_min').value))):
                for bias in (-1.,1.):
                    alt=hybrid_detour(pose,goal,goal_yaw,walk,self.raster,
                                      clearance=clearance, wheelbase=self.wheelbase,
                                      max_steer=self.max_steer,
                                      max_nodes=int(self.get_parameter('hybrid_max_nodes').value),
                                      avoid_penalty=penalty,steering_bias=bias,
                                      clearance_weight=clearance_weight(level))
                    if alt is not None:
                        self._add_rejoin_choices(choices,alt,seg,j)
            # The A* fallback is accepted only if its smoothed path is drivable.
            gr,gc=world_to_grid(float(goal[0]),float(goal[1]),self.raster)
            route=_astar((sr,sc),(gr,gc),walk,clearance,self.raster.resolution,
                         padding_cells=int(math.ceil(2.0/self.raster.resolution)))
            if route is None or len(route)<2:continue
            raw=np.asarray([grid_to_world(c,r,self.raster) for r,c in route],dtype=float)
            raw[0]=p0;raw[-1]=goal
            if not self._safe_direct_segment(raw,walk):continue
            try:
                smooth=_smooth_open_safe(raw,self.raster,walk)
            except Exception:
                smooth=raw
            if self._safe_direct_segment(smooth,walk) and path_curvature_safe(smooth,self.wheelbase,self.max_steer):
                self._add_rejoin_choices(choices,smooth,seg,j)
        chosen=self._choose_safe_route(choices,walk,clearance,failed_routes,recovery_mode,level,entry_speed)
        if chosen is not None:
            return chosen
        if recovery_mode:
            return None,'NO_DISTINCT_SAFE_LOCAL_PATH'
        return None,'NO_COLLISION_FREE_ACKERMANN_DETOUR'

    def _publish_result(self,route,kind,reason=''):
        stamp=self.get_clock().now().to_msg()
        planstamp=(int(stamp.sec),int(stamp.nanosec))
        if route is None:
            self.last_ok=False
            self.ok_pub.publish(Bool(data=False))
            self.mode_pub.publish(String(data=f'STOP|{stamp.sec}|{stamp.nanosec}'))
            self.atomic_pub.publish(String(data=encode_plan('STOP',None,planstamp,reason or kind)))
            if reason and reason!=self._last_failure:
                self.get_logger().warning(f'LOCAL STOP: {reason}')
            self._last_failure=reason or kind
            self._last_stop_publish=time.monotonic()
            return
        self.last_ok=True
        self._last_failure=''
        # In GLOBAL mode, do not draw a normal LOCAL path as if it were the
        # controller's active route. Recovery plans remain visible. The
        # atomic plan is still sent for the recovery controller.
        if display_local_path(str(self.get_parameter('drive_strategy').value).lower(),
                              self.recovery_mode):
            self.path_pub.publish(path_to_ros(route,'map',stamp))
        self.ok_pub.publish(Bool(data=True))
        self.mode_pub.publish(String(data=f'{kind}|{stamp.sec}|{stamp.nanosec}'))
        # This SINGLE message commits both mode and path, atomically.
        self.atomic_pub.publish(String(data=encode_plan(kind,route,planstamp)))
        if kind=='DETOUR':
            self.get_logger().info(f'LIVE detour: {len(route)} points',throttle_duration_sec=2.)

    def tick(self):
        now=time.monotonic()
        if self.raster is not None:
            self.observations.extend(self.projector.observations(
                now,self.raster,self.wall_distance,float(self.get_parameter('scan_range').value),
                not self.get_parameter('disable_wall_filter').value,.35))
        inputs_ready=(self.raster is not None and self.pose is not None
                      and now-self.pose_seen<=.50 and self.global_path is not None
                      and now-self.projector.last_seen<=.35)
        # Poll the planner without blocking scan, odometry and recovery callbacks.
        if self._future is not None and self._future.done():
            future=self._future
            self._future=None
            try:
                route,kind=future.result()
                if not inputs_ready:
                    route=None
                    kind='WAITING_FOR_SCAN_POSE_OR_GLOBAL'
                elif self._future_generation!=self._generation:
                    route=None
                    kind='PLAN_SUPERSEDED_BY_NEW_RECOVERY_STATE'
                elif (route is not None and self.pose is not None and
                        np.linalg.norm(self.pose[:2]-self._future_origin)>0.25):
                    route=reanchor_route(route,self.pose[:2])
                    if route is None:
                        kind='PLAN_POSE_MOVED_OFF_ROUTE'
                if route is not None:
                    # Revalidate against a NEW scan-built map before publish.
                    new_walk,_=self._build_walk()
                    if (np.linalg.norm(self.pose[:2]-route[0])>0.60 or
                            not self._safe_direct_segment(route,new_walk)):
                        route=None
                        kind='PLAN_INVALIDATED_BY_NEW_SCAN'
                self._publish_result(route,kind,kind if route is None else '')
            except Exception as exc:
                self.get_logger().error(f'LOCAL planner exception: {exc}',throttle_duration_sec=2.)
                self._publish_result(None,'STOP','PLANNER_EXCEPTION')
        if not inputs_ready:
            if now-self._last_stop_publish>0.5:
                self._publish_result(None,'STOP','WAITING_FOR_SCAN_POSE_OR_GLOBAL')
            return
        if self._future is not None:
            if now-self._last_dispatch>1.0:
                self.get_logger().warning('LOCAL planner still calculating; safety grid continues independently.',
                                          throttle_duration_sec=3.)
            return
        if now-self._last_dispatch<self.replan_interval:
            return
        self.last_index=nearest_forward_index(self.global_path,self.pose[:2],self.last_index)
        walk,count=self._build_walk()
        # Immutable per-cycle data: background worker must not read live pose
        # or live failed-route memory (both mutate in ROS callbacks).
        pose=np.asarray(self.pose,dtype=float).copy()
        path=self.global_path.copy()
        failed_routes=copy.deepcopy(self.failed_routes)
        recovering=bool(self.recovery_mode)
        level=int(self.recovery_level)
        self._future_origin=pose[:2].copy()
        self._future_generation=self._generation
        self._last_dispatch=now
        self._future=self._planner.submit(self._find_route,walk,self.last_index,
                                          pose,path,failed_routes,recovering,level,self.entry_speed)

    def destroy_node(self):
        self._planner.shutdown(wait=False,cancel_futures=True)
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args); node=LiveLocal()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
