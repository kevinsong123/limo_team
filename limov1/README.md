# limov1 — LIMO Pro 수동 위치 지정 주행

Gazebo 시뮬레이션, LIMO Pro(WeGo, ROS2), agilex LIMO(ROS1) 세 환경에서 쓰는 코드입니다.
알고리즘(경로 추종, 장애물 회피, 경로 발행)은 공통 파일 하나를 같이 쓰고,
로봇마다 다른 부분만 이름 끝에 `_limopro`, `_agilex`가 붙은 파일에 있습니다.
파일들이 서로 같은 폴더에 있다고 보고 불러오므로, 폴더 구조를 바꾸지 마세요.

- Q1(장애물 없음): 경로 추종(`pure_pursuit`)만 실행
- Q2(장애물 있음): 장애물 회피(`local_path_planner`)와 경로 추종을 함께 실행
- 장애물 감지 코드는 `local_path_planner`에만 있고, `pure_pursuit`에는 없음

## LIMO Pro 수동 위치 지정 주행

### Git으로 내려받기

팀 저장소에 `limov1/` 폴더를 올렸다면 LIMO Pro 본체 바탕화면의 터미널에서 실행합니다.

```bash
git clone https://github.com/kevinsong123/limo_team.git ~/Documents/limo_team
cd ~/Documents/limo_team
```

이미 내려받은 저장소는 `git -C ~/Documents/limo_team pull --ff-only origin main`로 업데이트합니다. 이 실행기는 본체의 ROS 2 Humble과 `~/wego_ws/install/setup.bash`를 사용합니다. 워크스페이스가 다른 경로라면 `LIMO_DRIVER_SETUP`에 설치된 `setup.bash`의 절대 경로를 지정합니다.

### 처음 한 번 준비

- 차체는 원본 주행 코드와 같은 **아커만 모드**를 사용합니다. 원본과 동일한 42도 조향 패치가 필요한 교내 기체는 `python3 limov1/install_driver_patch.py --check`로 설정을 확인한 뒤 원본처럼 `python3 limov1/install_driver_patch.py`를 한 번 실행합니다.
- 실행기가 알려진 `/cmd_vel` 드라이버의 속도 0 문제를 감지하면, 주행 세션을 닫고 `python3 limov1/install_driver_patch.py --fix-stop`을 한 번 실행합니다. 이 명령은 같은 조향 패치에 속도 0 처리도 추가하고 `limo_base`를 빌드합니다. 빌드 후 기존 차체 런치를 껐다 켜야 새 드라이버가 로드됩니다.
- PGM과 YAML만으로 새 경로를 만들 경우 `python3 limov1/install_raceline.py`로 원본 최적화기의 의존성을 처음 한 번 설치합니다. 제공된 CSV가 있으면 최적화기 설치를 생략할 수 있습니다. 실행 중 지도와 CSV 검증에는 NumPy, Pillow, PyYAML이 필요합니다.

### 실행 순서

1. 저장 지도 YAML과 해당 PGM을 팀 저장소의 `maps/` 또는 원하는 경로에 둡니다. YAML의 `image`는 PGM 파일을 가리켜야 합니다. 예를 들어 `maps/limo_track.yaml`과 `maps/limo_track.pgm`을 사용합니다.
2. 기존 매핑, 위치 추정, 키보드 조종을 종료하고 `bash limov1/run.sh maps/limo_track.yaml`을 입력합니다. 차체·LiDAR와 RViz가 켜지고, 지도 서버와 AMCL이 시작됩니다. `limo_track_global_path.csv`가 없으면 원본 최적화기로 만들어 지도 옆에 저장합니다. 생성에 시간이 걸려도 차는 정지해 있습니다. 경로 파일 이름이 다르면 `--route 경로.csv`를 붙입니다.
3. RViz에서 **2D Pose Estimate**를 선택하고 로봇의 실제 위치에서 정면으로 드래그합니다. AMCL이 그 위치를 반영하고 지도·경로·센서가 준비되면 `READY`가 표시됩니다.
4. `r` + Enter로 **시계 방향**, `l` + Enter로 **반시계 방향** 주행을 요청합니다. 회피 노드 준비 후 출발합니다. 기본 속도 상한은 0.20 m/s입니다. 방향을 바꾸려면 `s`로 정지하고 로봇을 새 진행 방향에 맞춰 배치한 뒤 RViz에서 위치를 다시 지정합니다.
5. `s`는 정지, `q`는 정지 후 이 명령이 시작한 프로세스를 종료합니다. Ctrl+C로도 종료할 수 있습니다. 시험이 끝나고 로봇을 반납할 때는 지도와 기록을 먼저 복사하고, 원복과 파일 삭제가 필요한 경우에만 `python3 limov1/cleanup.py`를 별도로 실행합니다.

로봇을 켜기 전에 새 트랙의 경로를 계산해 두려면 `bash limov1/run.sh maps/limo_track.yaml --prepare-map`을 실행합니다. CSV가 이미 있는 경우 `--check-map`으로 지도와 경로만 확인할 수 있습니다. 닫힌 통로가 없는 지도에서 원본 최적화기가 실패하면, 저장 지도에서 트랙이 한 바퀴 연결돼 있는지 확인하세요.

동봉 트랙으로 명령 형식을 확인할 때는 `bash limov1/run.sh limov1/maps/limopro/q2_map.yaml --check-map`을 사용합니다. 실차에서는 로봇이 놓인 트랙의 지도를 지정하세요.

## 받기

```bash
git clone https://github.com/ryansuhong/LIMO.git
cd LIMO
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
