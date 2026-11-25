"""SLAM map derived minimum-time racing line (map frame, not .world)."""
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener, TransformException
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Float32MultiArray
from .common import path_to_ros,latched_qos,yaw_from_quat,nearest_forward_index
from .map_tf import odom_pose_to_map
from .map_geometry import DEFAULT_MAP,plan_saved_map,load_saved_map
from limo_racing.world_parser import world_to_grid


class LiveGlobal(Node):
    def __init__(self):
        super().__init__('live_global')
        self.declare_parameter('map_file',DEFAULT_MAP)
        self.declare_parameter('max_speed',1.0)
        self.declare_parameter('wall_min_clearance',0.34)
        self.declare_parameter('wall_target_clearance',0.43)
        self.declare_parameter('auto_orient',True)
        self.odom=None;self.sent=False
        self.tf_buffer=Buffer();self.tf_listener=TransformListener(self.tf_buffer,self)
        self.create_subscription(Odometry,'/odom',self.on_odom,qos_profile_sensor_data)
        self.pub=self.create_publisher(Path,'/live/global_path',latched_qos())
        self.spub=self.create_publisher(Float32MultiArray,'/live/global_speed',latched_qos())
        self.create_timer(.5,self.tick)

    def on_odom(self,msg):
        p=msg.pose.pose
        self.odom=(p.position.x,p.position.y,yaw_from_quat(p.orientation))

    def tick(self):
        if self.sent or self.odom is None:return
        try:
            transform=self.tf_buffer.lookup_transform('map','odom',Time())
        except TransformException:
            self.get_logger().warning('Waiting for AMCL map->odom: set RViz 2D Pose Estimate.',throttle_duration_sec=5.)
            return
        try:
            # Verify AMCL map pose is on known free space BEFORE computing a lap.
            fname=self.get_parameter('map_file').value
            raster,free=load_saved_map(fname)
            pose=odom_pose_to_map(self.odom,transform)
            row,col=world_to_grid(float(pose[0]),float(pose[1]),raster)
            if not (0<=row<raster.height and 0<=col<raster.width and free[row,col]):
                raise RuntimeError('AMCL vehicle position is not on known free pixels of saved map; check 2D Pose Estimate.')
            self.get_logger().info(f'Optimizing racing path ONLY from mapped {fname}, pose=({pose[0]:.2f},{pose[1]:.2f})')
            points,speeds,lap,notes,raster,corridor=plan_saved_map(
                fname,max_speed=float(self.get_parameter('max_speed').value),
                wall_min_clearance=float(self.get_parameter('wall_min_clearance').value),
                wall_target_clearance=float(self.get_parameter('wall_target_clearance').value))
            d2=np.sum((points-pose[:2])**2,axis=1)
            idx=int(np.argmin(d2))
            dist=float(math.sqrt(float(d2[idx])))
            if dist>1.25:
                raise RuntimeError(f'AMCL pose {dist:.2f} m from racing path: check map alignment.')
            tangent=points[(idx+3)%len(points)]-points[(idx-3)%len(points)]
            dot=math.cos(pose[2])*tangent[0]+math.sin(pose[2])*tangent[1]
            if dot<0 and self.get_parameter('auto_orient').value:
                points=points[::-1].copy();speeds=speeds[::-1].copy()
            self.pub.publish(path_to_ros(points,'map',self.get_clock().now().to_msg()))
            self.spub.publish(Float32MultiArray(data=speeds.astype(float).tolist()))
            self.sent=True
            self.get_logger().info(f'GLOBAL READY FROM SAVED MAP: {len(points)} points, est lap {lap:.2f}s. No .world read.')
            for note in notes[-3:]:self.get_logger().info(str(note))
        except Exception as e:
            self.get_logger().error(f'Map-based global plan failed: {e}',throttle_duration_sec=7.)


def main(args=None):
    rclpy.init(args=args);node=LiveGlobal()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
