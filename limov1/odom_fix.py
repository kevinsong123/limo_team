import time

from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data

# [LIMO Pro 전용] 위치 계산에 쓰는 오도메트리를 TF 와 같은 것으로 맞춤
# LIMO Pro 는 ekf_filter_node_odom (바퀴 + IMU) 이 odom -> base_link TF 와 /odometry/filtered 를 내보내고,
# 드라이버의 /odom 은 바퀴만 쓴 값이라 둘이 점점 벌어짐 (12/12 실측: 3 m 이상 차이)
# pure_pursuit.py / local_path_planner.py 는 '/odom 위치 + TF(map -> odom)' 로 로봇 위치를 계산하므로
# /odom 을 쓰면 위치가 수 m 틀어짐 -> 벽을 장애물로 보고, 경로 반대 방향이라며 후진
# -> /odometry/filtered 가 들어오면 그것을 쓰고, 없으면(EKF 없는 설정) 예전처럼 /odom 사용


class FilteredOdomMixin:

    def __init__(self):
        self._filtered_time = 0.0
        super().__init__()
        self.create_subscription(Odometry, '/odometry/filtered', self._on_filtered_odom,
                                 qos_profile_sensor_data)

    def _on_filtered_odom(self, msg):
        if self._filtered_time == 0.0:
            self.get_logger().info('위치 계산: /odometry/filtered 사용 (odom -> base_link TF 와 같은 EKF 값)')
        self._filtered_time = time.time()
        super().on_odom(msg)

    def on_odom(self, msg):
        # 드라이버의 /odom: EKF 값이 들어오고 있으면 무시
        if time.time() - self._filtered_time < 0.5:
            return
        super().on_odom(msg)
