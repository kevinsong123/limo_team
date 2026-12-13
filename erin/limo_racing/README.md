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

## racer 옵션
`ros2 run limo_racing racer --ros-args -p v_max:=0.8` (기본 0.8), `-p raceline_csv:=...`

## 주행 기록
매 주행 `racer_debug.jsonl` (workspace 폴더) 에 플래너 상태가 저장됨 (문제 분석용)
