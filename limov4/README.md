# limov4 — LIMO 자율주행 (Q1 경로 추종 / Q2 장애물 회피)

업로드된 [LIMO-main 원본](https://github.com/ryansuhong/LIMO)의 주행 코드를 바탕으로, LIMO Pro용 `limov3`의 네 명령에 지도별 경로 검증, 코너 감속, LiDAR 제동을 추가했습니다.

Gazebo 시뮬레이션, LIMO Pro(WeGo, ROS2), agilex LIMO(ROS1) 세 환경에서 쓰는 코드입니다.
알고리즘(경로 추종, 장애물 회피, 경로 발행)은 공통 파일 하나를 같이 쓰고,
로봇마다 다른 부분만 이름 끝에 `_limopro`, `_agilex`가 붙은 파일에 있습니다.
파일들이 서로 같은 폴더에 있다고 보고 불러오므로, 폴더 구조를 바꾸지 마세요.

- Q1(장애물 없음): 경로 추종(`pure_pursuit`)만 실행
- Q2(장애물 있음): 장애물 회피(`local_path_planner`)와 경로 추종을 함께 실행
- LIMO Pro의 `racestart.py`는 기존 로컬 플래너를 실행하고 별도의 LiDAR 제동 검사도 적용합니다.

## 받기

```bash
git clone https://github.com/kevinsong123/limo_team.git ~/Documents/limo_team
cd ~/Documents/limo_team/limov4
```

## Gazebo (노트북, ROS2 Humble Docker 컨테이너)

터미널마다 먼저 `source /opt/ros/humble/setup.bash`

| 단계 | 명령 |
|---|---|
| Gazebo | `ros2 launch limo_car roboracer_sim.launch.py world:=<월드파일 경로>` |
| 매핑만 | `python3 mapping.py` |
| 매핑 + 키보드 조종 | `python3 mapping_teleop.py` |
| 지도 저장 | `python3 map_save.py 맵이름` |
| localization만 | `ros2 launch localization.py map_name:=맵이름` |
| localization + global path | `python3 localglobal.py 맵이름` |
| global path만 | `python3 global_path_maker.py 맵이름 && python3 global_path_publisher.py` |
| 장애물 회피 (Q2) | `python3 local_path_planner.py` |
| 주행 | `python3 pure_pursuit.py` |

`global_path_maker.py`는 Raceline-Optimization이 있는 환경(노트북 컨테이너)에서만 동작합니다.

## LIMO Pro (WeGo, ROS2 Humble, 애커만 조향)

### 본체에서 네 단계로 실행

`cd ~/Documents/limo_team/limov4`를 각 터미널 탭에서 실행한 뒤, 아래 명령을 순서대로 실행합니다. 각 단계는 별도 탭에서 켜 둡니다.

| 탭 | 명령 | 하는 일 |
|---|---|---|
| 1 | `python3 limostartup.py` | 경로 생성 도구와 조향·정지 패치 준비 후 차체·LiDAR 실행 |
| 2 | `python3 rviz.py` | RViz 실행 |
| 3 | `python3 path.py` | 팀 저장소의 `maps/limo_track.yaml`에 맞는 경로를 검사한 뒤 AMCL과 글로벌 경로 실행 |
| 4 | `python3 racestart.py` | 반시계 방향 주행, 기본 순항 목표 1.0 m/s |

다른 지도를 쓰려면 YAML과 YAML에서 참조하는 PGM 또는 PNG를 같은 폴더에 넣고 `python3 path.py ../maps/새지도.yaml`를 실행합니다. ROS의 trinary 점유 지도와 지도 원점 회전 0을 지원합니다. 알고리즘은 차체 폭과 조향 범위 안에서 한 바퀴 연결된 트랙을 찾습니다. 여러 루프가 있으면 원하는 주행선을 `--route`로 지정할 수 있습니다. 주행선 CSV는 지도 좌표계의 미터 단위 `x,y` 열을 사용합니다. `--check-only`를 붙이면 ROS를 시작하기 전에 경로 생성과 검증만 실행합니다.

3번을 실행해 지도가 보이면 RViz에서 **2D Pose Estimate**를 누르고 실제 로봇 위치에서 정면 방향으로 드래그합니다. 파란 글로벌 경로, 추정 위치, LiDAR와 지도 벽이 맞으면 4번을 실행합니다. 시계 방향으로 돌려면 `python3 racestart.py --direction -1`을 사용합니다. `--speed 0.50`처럼 0.50~1.00 m/s 범위에서 순항 상한을 지정할 수 있습니다.

전방의 주행선 위 장애물이 차체 기준 1.0 m 안이면 0.8 m/s를 상한으로 적용하고, 0.5 m 안이면 로컬 회피로 전환합니다. 좁은 통로에서는 0.5 m/s로 제한합니다. 이 거리들은 제동에 필요한 여유와 별도로 적용합니다. 안전 검사가 0.5 m/s 이상을 허용할 때 전진하고, 충돌 위험이나 유효 경로·센서·위치 정보 부족으로 0.5 m/s 미만만 허용될 때는 정지합니다. 코너마다 곡률에 따른 속도 제한이 적용됩니다. 주행 프로그램을 끄려면 4번 탭에서 Ctrl+C를 누릅니다.

> LIMO 안에서는 `mapping.py`, `mapping_teleop.py`, `map_save.py`, `localglobal.py`, `pure_pursuit.py`, `rviz.py` 가 agilex / LIMO Pro 를 알아서 구분해 각 로봇용 파일(`_agilex`, `_limopro`)을 실행합니다. 노트북에서 치면 원래 Gazebo 버전 그대로입니다. 예전 이름(`pure_pursuit_limopro.py` 등)도 그대로 동작.
> `git clone` 만 해도 `maps/` 의 지도와 경로로 바로 실행됩니다: `python3 localglobal.py q2_map`
> 새로 매핑한 지도도 LIMO 안에서 경로를 만들 수 있습니다 (처음 한 번 `python3 install_raceline.py`, 아래 '실제 로봇에서 global path' 참고).

| 단계 | 명령 |
|---|---|
| 로봇 켜기 (항상 먼저) | `ros2 launch wego teleop_launch.py` |
| 매핑 (조종기 운전) | `python3 mapping.py` |
| 매핑 + 키보드 조종 | `python3 mapping_teleop.py` |
| 지도 저장 | `python3 map_save.py 맵이름` |
| localization + global path | `python3 localglobal.py 맵이름` |
| 주행 + 장애물 회피 (Q2) | `python3 pure_pursuit.py` (회피도 같이 켜짐) |
| 주행만 (Q1) | `python3 pure_pursuit.py q1` |
| (필요할 때) 명령 변환만 | `python3 cmd_to_ack_limopro.py` |

- 속도: `python3 pure_pursuit.py --ros-args -p v_max:=0.4` (기본 0.6, 같이 켜지는 회피에도 같은 값이 들어감. 0.4보다 빠르면 회피를 더 일찍 시작: 0.6에서 약 1.9 m 앞)
- 주행 노드는 로봇 드라이버가 듣는 토픽(`/limo/ack_cmd` 또는 `/cmd_vel`)을 자동으로 골라 보냅니다. 주행 중에는 키보드 조종을 꺼 두세요.

## LIMO Pro: 터미널별 명령 정리

- **hongsumin**: 노트북 터미널 (ssh 안 함)
- **wego**: 노트북에서 `ssh wego@<LIMO Pro IP>` 로 들어간 창, 들어가면 먼저 `cd ~/LIMO`
- **-X wego**: 노트북에서 `ssh -X wego@<LIMO Pro IP>` 로 들어간 창 (RViz 용)

| 단계 | 창 | 명령 |
|---|---|---|
| 로봇 켜기 (계속 켜 둠) | wego | `ros2 launch wego teleop_launch.py` |
| 매핑 + 키보드 조종 | wego | `python3 mapping_teleop.py` (조종기면 `python3 mapping.py`) |
| 매핑 화면 | -X wego | 매핑을 `-X` 창에서 켜면 RViz 가 자동으로 뜸 (안 띄우려면 뒤에 `norviz`, 따로 켜기: `python3 rviz.py mapping`) |
| 지도 저장 | wego (새 창) | `python3 map_save.py q2_map` -> 저장 후 매핑 창과 RViz 종료 |
| localization + global path | **hongsumin** | `cd ~/ws_limo_humble && python3 localglobal_limopro.py q2_map` |
| 주행 화면 | -X wego | `python3 rviz.py` (global path, local path, 2D Pose Estimate 포함) |
| 주행 + 장애물 회피 (Q2) | wego | `python3 pure_pursuit.py` (회피도 같이 켜짐, Q1 은 뒤에 `q1`) |

- LIMO Pro 에는 Raceline-Optimization 이 없어서 `localglobal_limopro.py` 를 LIMO 에서 바로 치면 `global_path.csv` 가 없다고 멈춥니다.
  노트북에서 같은 `localglobal_limopro.py` 를 치면 지도를 노트북으로 가져와 경로를 만들고, LIMO 로 보낸 뒤 LIMO 에서 localization + 경로 발행을 켭니다.
  IP 가 다르면 `--host wego@172.20.10.x`, 같은 지도로 다시 켤 때는 `--skip-path`.
- 단축 명령: LIMO Pro 에서 한 번 `bash ~/LIMO/install_limopro_shortcuts.sh` -> `rviz-limo`, `rviz-limo mapping`

## agilex LIMO (ROS1 Melodic)

로봇 켜는 터미널(`roslaunch`)에서만 먼저 `source ~/limo_ws/devel/setup.bash`. 아래 `python3 ...` 명령은 ROS 환경을 알아서 불러오므로 새 터미널에서 바로 쳐도 됨.

| 단계 | 명령 |
|---|---|
| 로봇 켜기 (항상 먼저) | `roslaunch limo_bringup limo_start.launch` |
| 매핑 (조종기 운전) | `python3 mapping.py` (cartographer: `python3 mapping.py cartographer`) |
| 매핑 + 키보드 조종 | `python3 mapping_teleop.py` |
| 지도 저장 | `python3 map_save.py 맵이름` |
| localization + global path | `python3 localglobal.py 맵이름` |
| 주행 + 장애물 회피 (Q2) | `python3 pure_pursuit.py` (회피도 같이 켜짐) |
| 주행만 (Q1) | `python3 pure_pursuit.py q1` |

- 매핑을 `ssh -X`로 들어온 창에서 켜면 RViz(지도, 라이다, global path, 회피 경로, AMCL)도 자동으로 뜹니다 (안 띄우려면 뒤에 `norviz`). 따로 켜기: `python3 rviz.py mapping` / 주행 화면 `python3 rviz.py`
- 앞 범퍼(앞으로 7 cm)를 차체에 포함해서 회피/비상정지를 판단합니다. 범퍼를 떼면 `_bumper:=0`
- 속도: `python3 pure_pursuit.py _v_max:=0.4` (기본 0.6, 같이 켜지는 회피에도 같은 값이 들어감. 0.4보다 빠르면 회피를 더 일찍 시작: 0.6에서 약 1.9 m 앞)
- 애커만/차동 모드는 `/limo_status`의 `motion_mode`로 자동 판단합니다 (직접 지정: `_ackermann:=true`).
  애커만이면 회피 경로를 최소 회전 반경(약 0.38 m) 안에서 만들고, 제자리 회전은 후진하며 회전으로 바꿉니다.
- `limo_start.launch`는 기본으로 `odom → base_link` TF를 내보내지 않습니다.
  `localglobal_agilex.py`와 cartographer 매핑은 필요하면 `robot_pose_ekf`를 자동으로 켭니다 (gmapping launch에는 원래 들어 있음).
- 로봇 위치는 TF(`map → base_link`)로 계산합니다.
- `ros1_compat.py`가 ROS2용 공통 코드를 ROS1(rospy)에서 돌게 연결합니다.

## agilex LIMO: 접속과 RViz 단축 명령

- 노트북: `bash limo_setup.sh <LIMO IP>` (`limo-setup`) - 초기화된 LIMO 준비: 키 등록, 코드 받기, 단축 명령 설치를 한 번에
- 노트북: `bash limo_ssh.sh` (노트북 `~/.bashrc`에 `limo-ssh`로 등록) - 같은 핫스팟의 LIMO를 IP 몰라도 찾아서 `ssh -X`로 접속
- LIMO 안 (`ssh -X` 창, `cd ~/LIMO`): `python3 rviz.py mapping` (매핑 화면), `python3 rviz.py` (주행 화면)
- LIMO 안 (처음 한 번 `bash ~/LIMO/install_agilex_shortcuts.sh` 후): `rviz-limo` (주행 화면), `rviz-limo mapping` (매핑 화면)
  - RViz 화면을 노트북에 띄우려면 `ssh -X`(또는 `limo-ssh`)로 접속한 창에서 실행

## agilex LIMO: 노트북에서 한 줄로 localization + global path

`localglobal_agilex.py` / `localglobal_limopro.py` 는 노트북(Docker 컨테이너 `limo_gazebo_humble` 이 있는 PC)에서 치면 아래 원격 동작을 하고, 로봇에서 치면 로봇 안에서 바로 실행합니다 (예전 이름 `*_remote.py` 도 그대로 동작).

노트북(Docker 컨테이너가 있는 PC)에서 실행합니다. LIMO의 `~/LIMO`에 지도가 저장돼 있어야 합니다.

```bash
python3 localglobal_agilex.py q2_map                 # 지도 가져오기 -> 노트북에서 경로 생성 -> LIMO로 전송 -> LIMO에서 localization + 경로 발행
python3 localglobal_agilex.py q2_map --skip-path     # 이미 보낸 경로 그대로
python3 localglobal_agilex.py q2_map --max-half-width 0.8   # 폭 직접 지정 (안 주면 1.0 -> 0.8 -> 0.7 -> 0.6 -> 0.5 자동 시도)
python3 localglobal_agilex.py q2_map --host agilex@172.20.10.9   # IP 가 .7 이 아닐 때
```
실제 코스처럼 방이 넓으면 경로 계산에 쓰는 폭을 중심선 양쪽 1.0 m로 제한합니다 (`LIMO_MAX_HALF_WIDTH`).

## 자동 위치 재추정 (차를 중간에 옮겨도 위치 다시 찾기)

`relocalizer.py` (agilex: `relocalizer_agilex.py`) - `localglobal_agilex.py` / `localglobal_limopro.py` 가 자동으로 같이 켭니다.

- 0.25초마다 라이다가 지도와 얼마나 맞는지 점수를 매기고, 크게 떨어지면 '위치를 잃음'
  -> 주행 정지 (`/localization_ok` = false) -> 지도 전체(경로 주변)에서 라이다가 가장 잘 맞는 위치/방향을 찾아 AMCL 을 다시 시작 -> 주행 재개
- 빔이 지나간 빈 공간이 지도에서도 비어 있는지까지 확인해서, 모양이 비슷한 엉뚱한 곳을 걸러냅니다 (지도에 없는 장애물은 감점 안 됨)
- 정상일 때도 가끔(LIMO Pro 8초, agilex 15초) 지도 전체를 확인해서 틀린 자리에 굳지 않게 합니다
- 시작 위치가 틀려도 같은 방식으로 바로잡습니다
- 주행 노드(`pure_pursuit_agilex.py`, `pure_pursuit_limopro.py`)는 `/localization_ok` 가 false 면 멈춥니다 (relocalizer 가 없으면 영향 없음)
- Gazebo: `python3 relocalizer.py --ros-args -p use_sim_time:=true` (Gazebo 용 `pure_pursuit.py` 는 멈추지 않고 위치만 바로잡힘)

## 실제 로봇에서 global path (LIMO 안에서 만들기)

Raceline-Optimization 코드가 이 저장소(`Raceline-Optimization/`)에 들어 있어서, 패키지만 설치하면 LIMO 안에서 경로를 만듭니다.

```
python3 install_raceline.py       # 처음 한 번 (인터넷 필요, 몇 분)
python3 localglobal.py 새지도이름   # localization + LIMO 안에서 경로 생성 + 발행
```

- 경로 계산은 10초~1분 정도. 방이 넓으면 폭을 1.0 -> 0.8 -> 0.7 -> 0.6 -> 0.5 m 로 줄여 가며 자동 재시도
- `maps/<로봇>/` 에 있는 지도(예: `q2_map`)는 같이 저장된 경로를 바로 사용 (계산 안 함)
- 패키지가 없으면 예전처럼 이 폴더의 `global_path.csv` 를 사용 (노트북에서 `python3 localglobal_limopro.py 지도` 로 만들어 보내기도 그대로 가능)
- 설치 내용: numpy<2, scipy<1.16, matplotlib, scikit-image, networkx, PyYAML, Pillow, quadprog, trajectory-planning-helpers 0.79 (사용자 폴더 `~/.local` 에 설치)

## 올리지 않는 것

지도(`*.pgm`, 지도 `.yaml`), `global_path.csv`, 로그, 빌드 결과물은 환경마다 새로 만들기 때문에 저장소에 넣지 않습니다.

## 저장된 지도 (maps/)
- `maps/agilex/` : agilex LIMO에서 매핑한 q2_map + global_path.csv
- `maps/limopro/` : LIMO Pro에서 매핑한 q2_map + global_path.csv (폭 0.8로 생성)
- 지도를 더 올릴 때: `maps/<로봇>/<지도이름>.pgm`, `<지도이름>.yaml`, `<지도이름>_global_path.csv` (q2_map 만 예전 이름 `global_path.csv`)
- `maps/gazebo/` : Gazebo 지도 limo_ackermann_map
- clone/pull만 하면 바로 사용: `python3 localglobal.py q2_map` (홈 폴더에 같은 이름 지도가 있으면 그게 먼저 쓰임)
