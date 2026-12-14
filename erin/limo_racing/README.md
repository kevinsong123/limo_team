# limo_racing — LIMO 자율주행 (Q1 / Q2)

## 구조
| 단계 | 구현 |
|---|---|
| Mapping | slam_toolbox (키보드 수동 주행) → `save_map` 이 저장 + 검사 |
| Localization | map_server + AMCL (초기 위치 = 출발 위치 자동 설정) |
| Global Path | 맵 → 중앙선 → 레이싱 라인 최적화(길이+곡률, 벽 여유, 조향 한계) → 속도 프로파일 |
| Lookahead | L_d = 0.45 + 0.6·v (0.45~1.2 m), 회피 중 0.5 m |
| Controller | Pure Pursuit (뒷바퀴축 기준) → /cmd_vel → 조교님 adapter |
| Obstacle Detector | 맵 벽에서 0.25 m 이상 떨어진 LiDAR 점 = 장애물 |
| Local Planner | 레이싱 라인 기준 좌우 오프셋 후보 → 직사각형 충돌 검사(실시간 LiDAR 벽) → 비용 최소 |
| 보조 (Gap Follower 계열) | **위치추정이 틀어졌을 때만** LiDAR 기반 주행, 회복되면 global path 복귀 |

모드: GLOBAL(평소) ↔ AVOID(장애물이 global path 근처) / LIDAR(위치추정 이상 시 보조)

## 시험 순서 (수업 표준 명령어 + 내 패키지 노드)
```
# 각 터미널: docker exec -it limo_gazebo_ackermann /bin/bash
export ROS_DOMAIN_ID=42
source /opt/ros/humble/setup.bash
cd /home/erin/ws_limo_humble_ackermann
source install/setup.bash

# Q1 준비
rm -f maps/*
ros2 launch limo_car roboracer_sim.launch.py                                                   # T1
ros2 launch slam_toolbox online_async_launch.py slam_params_file:=slam_params.yaml use_sim_time:=true   # T2
python3 src/limo_ros2/limo_car/scripts/ackermann_twist_adapter.py                              # T3 (계속 켜둠)
ros2 run teleop_twist_keyboard teleop_twist_keyboard                                           # T4 한 바퀴
ros2 run nav2_map_server map_saver_cli -f maps/exam_map                                        # T4
ros2 run limo_racing make_raceline                                                            # T4 (기본: maps/exam_map.yaml -> maps/exam_raceline.csv)
ros2 launch nav2_bringup localization_launch.py map:=maps/exam_map.yaml params_file:=nav2_localization_params.yaml use_sim_time:=true  # T2 (SLAM 끄고)
# RViz 2D Pose Estimate
ros2 run limo_racing racer      # T4 -> READY
ros2 run limo_racing go         # T5 출발

# Q2: T1/T2/T4 Ctrl+C, world 복사 후
ros2 launch limo_car roboracer_sim.launch.py world:=/home/erin/ws_limo_humble_ackermann/<파일>.world
(localization 다시) -> 2D Pose Estimate -> ros2 run limo_racing racer -> ros2 run limo_racing go
```
`map.launch.py` / `race.launch.py` 는 연습·디버깅용 묶음 실행.

## 실물 LIMO Pro (limo_humble 도커 안)
시뮬은 그대로이고, 실물에서는 `LIMO_REAL=1`만 켜면 실물 설정(v_max 0.3, 휠베이스 0.20, 후진 0.12 m/s, use_sim_time 끔)으로 바뀜.
Gazebo, adapter, map.launch.py / race.launch.py 는 실물에서 안 씀.

```
# 처음 한 번 (도커 안)
mkdir -p /home/agilex/Documents/erin_ws/src /home/agilex/Documents/erin_ws/maps
cp -r /home/agilex/Documents/limo_team/erin/limo_racing /home/agilex/Documents/erin_ws/src/
cp /home/agilex/Documents/limo_team/erin/*.yaml /home/agilex/Documents/erin_ws/
cd /home/agilex/Documents/erin_ws && source /opt/ros/humble/setup.bash
colcon build --packages-select limo_racing --symlink-install

# 각 터미널 (sudo docker exec -it limo_humble bash)
export LIMO_REAL=1
export LIMO_WS=/home/agilex/Documents/erin_ws
export ROS_DOMAIN_ID=30
source /opt/ros/humble/setup.bash
source <드라이버 install/setup.bash>
cd $LIMO_WS && source install/setup.bash

# 순서
(차체+LiDAR launch)                                                                              # T1
ros2 launch slam_toolbox online_async_launch.py slam_params_file:=slam_params.yaml use_sim_time:=false  # T2, 리모컨으로 한 바퀴
ros2 run limo_racing save_map                                                                    # T3 (맵 저장 + raceline)
ros2 launch nav2_bringup localization_launch.py map:=maps/exam_map.yaml params_file:=nav2_localization_params.yaml use_sim_time:=false  # T2 (SLAM 끄고)
rviz2   # 2D Pose Estimate
ros2 run limo_racing racer      # T3 -> READY
ros2 run limo_racing go         # T4 출발 / ros2 run limo_racing go stop
```
팀 패키지(limo_racing_v0_16_2_pro)와 패키지 이름이 같으므로 같은 터미널에서 두 install을 함께 source하지 말 것.

## v12: 넓은 쪽 선택 + 방향 고정 (바퀴 좌우 흔들림 감소)
- 장애물을 처음 보면 왼쪽/오른쪽 후보 중 여유 공간(벽+장애물까지 최소 거리)이 큰 쪽을 골라 고정.
  비슷하면(3 cm 이내) 덜 돌아가는 쪽. 고른 쪽이 막히면 반대쪽으로 옮겨 다시 고정(되돌아가지 않음).
  장애물이 안 보인 지 8번 계획(0.8 s) 지나거나 GLOBAL 복귀하면 해제.
- 차 뒤(뒤 범퍼보다 뒤)의 장애물은 무시 -> 지나간 장애물 때문에 복귀 경로가 막혀 방향이 뒤집히던 문제 해결
- horizon 2.5 m, plan_rate 10 Hz
- 시뮬레이션(207회, 3 cm LiDAR 노이즈): 통과한 경우 좌우 전환 38 -> 12, 장애물 접촉 0
- 로그: "obstacle ahead -> pass on the LEFT (free: left 0.31 m, right 0.30 m)"

## v11: 짧은 local path (동적 장애물 대응)
- horizon 3.5 -> 2.0 m, 회피 전환 길이 0.5/0.8/1.2 m, 복귀 0.8 m
- plan_rate 10 -> 15 Hz, obstacle_memory 1.2 -> 0.5 s (움직이는 장애물 잔상 빨리 사라짐)
- 계산 4.7 -> 3.1 ms (테스트 PC 기준), 0.5 m 앞 갑작스러운 장애물: 0.30 m 비켜가며 0.35 m/s 감속

## v10: 덜 돌아가는 회피 + Wi-Fi 끈 뒤 안정
- avoid_trigger_clearance 0.15, want_clearance 0.08, wall_margin 0.28, offset_weight 2.0 (새 파라미터)
  -> 같은 장애물에서 옆으로 비켜가는 폭 0.50 m -> 0.40 m (장애물과 0.12 m 여유, 범퍼 포함)
- exam.sh: ROS_LOCALHOST_ONLY=1 (Wi-Fi 끄기 전후로 통신 안 끊김), ros2 daemon 재시작

## v9: 부드럽고 빠른 회피
- 회피 계산 2.5배 가볍게 (후보 간격 10 cm, 전환 길이 0.6/1.0/1.5 m) -> 리모 CPU에서 제어 끊김 감소
- 일찍 피하기: horizon 3.5 m, avoid_trigger_clearance 0.25 m, wall_margin 0.22 m(벽 근처 장애물도 인식)
- 부드럽게: 가속 1.2 / 감속 2.5 m/s^2 제한, 조향 저역통과(steer_smooth 0.3), 회피 중 lookahead 0.3+0.3v
- 회피 중에는 옆으로 지나가는 장애물 때문에 감속하지 않음(통로 폭 축소)

## v8: 직진 최고속 + 장애물 감속 + 날카로운 조향
- v_max 1.0 (LIMO 최고속). 진행 방향(범퍼 앞, 차폭+12 cm 통로)에 지도에 없는 장애물/상대 차가
  1.6 m 안에 들어오면 선형 감속 -> 0.15 m 이내 0.35 m/s  (obs_slow_dist, obs_near_speed, obs_stop_dist)
- 코너: 곡률 기반 감속(a_lat_max 1.5)은 그대로
- 조향: steer_gain 1.6, lookahead 0.3 m, 회피 전환 길이 0.5 m 후보 추가 (더 급하게 피함)

## 실물 튜닝 (v7, 2026-12-14 LIMO Pro)
- 속도 v_max 0.5, a_lat_max 1.5, v_tight 0.3 / 조향 max_steer 0.48, steer_gain 1.3 / lookahead 0.35
- 앞 범퍼 7 cm (차 폭과 동일): 충돌 판정 사각형 = 앞 0.24 m, 뒤 0.17 m, 반폭 0.155 m
  LiDAR가 범퍼/차체에 맞은 점은 장애물에서 제외 (self filter)
- 바꾸기: bash exam.sh map.yaml 0.5 steer_gain:=1.5 bumper:=0.07

## 시험 (Wi-Fi 끈 상태, LIMO 화면 터미널 하나)
```
sudo docker exec -it limo_humble bash
bash /home/agilex/Documents/erin_ws/exam.sh <제공된 map.yaml> 0.3
```
맵 복사 -> raceline -> 차체/LiDAR -> AMCL -> RViz 자동. RViz 2D Pose Estimate -> READY -> 출발 구호에 ENTER.
s + ENTER = 정지, ENTER = 재출발, Ctrl+C = 전부 종료. 로그: erin_ws/logs/

## 실물 자동 복구 (v4)
- 출발 전(READY 전): 로봇이 raceline 반대 방향을 보고 있으면 raceline 방향을 자동으로 뒤집음
- 벽에 박혀 안 움직임(명령 > 0, 속도 ~0, 1.5 s): 후진 후 재계획 (GLOBAL/AVOID/LIDAR 모든 모드)
- AMCL 위치가 트랙 밖으로 튀거나 TF 끊김 1 s 이상: 마지막으로 믿을 수 있던 위치 + 그 뒤 LiDAR odom 이동량으로
  /initialpose 를 자동 발행해 AMCL 재설정 (4 s 간격, 예측 위치도 트랙 밖이면 하지 않음)
- 위치가 회복되면 LIDAR 보조 주행 -> GLOBAL 자동 복귀

## racer 옵션
`ros2 run limo_racing racer --ros-args -p v_max:=0.8` (기본 0.8), `-p raceline_csv:=...`

## 주행 기록
매 주행 `racer_debug.jsonl` (workspace 폴더) 에 플래너 상태가 저장됨 (문제 분석용)
