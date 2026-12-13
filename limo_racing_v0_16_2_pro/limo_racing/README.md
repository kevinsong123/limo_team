# LIMO Racing — ROS 2 Humble (v0.16.2)

## LIMO Pro 본체 터미널 한 개로 실행

Pro 본체의 ROS 2 Humble과 설치된 Pro 차체·LiDAR 드라이버를 사용합니다.
이전에 켜 둔 차체·LiDAR, SLAM, 텔레옵 및 주행 코드를 종료하고 본체 바탕화면
터미널에서 실행합니다.

```bash
bash ~/Documents/limo_team/limo_racing/run_limo_pro.sh ~/Documents/maps/limo_track.yaml
```

기본 Pro 시작 파일은 `limo_bringup/limo_start.launch.py`입니다. 설치된 후보
`limo_base/start_limo.launch.py`도 찾습니다. 학교에서 다른 launch를 제공했다면
실행 명령에 `--pro-launch 패키지명 파일명`을 붙입니다. 드라이버 작업공간이
기본 경로와 다르면 명령 앞에 `LIMO_DRIVER_SETUP=/경로/install/setup.bash`를
붙입니다. `~/limo_ros2_ws`, `~/agilex_ws`, `~/wego_ws`를 차례로 확인합니다.

차체와 LiDAR를 시작한 뒤 `/scan`, `/odom` 또는 `/wheel/odom`, TF를 기다립니다.
차체가 구독하는 명령에 맞춰 `/cmd_vel` 또는 `/limo/ack_cmd` 출력을 고릅니다.
`/cmd_vel`을 받는 차체에서 실제 주행하려면 아래의 정지 처리를 먼저 준비합니다.
Pro 작업공간으로 `LIMO_DRIVER_SETUP`을 지정하여 수정기를 실행하고, 그
작업공간에서 `limo_base`를 다시 빌드합니다.

본체 RViz에서 **2D Pose Estimate → READY → g + Enter**로 출발합니다.
`--preview`를 붙여 지도와 경로를 먼저 확인할 수 있습니다. `q`로 종료하면
주행 콘솔을 먼저 정리한 뒤, 이 명령이 시작한 차체·LiDAR launch를 종료합니다.
시작에 실패하면 콘솔에 출력된 `pro_driver_*.log`를 확인합니다.

## `/cmd_vel`을 구독하는 LIMO 차체

`/limo/limo_base`가 `geometry_msgs/msg/Twist`로 `/cmd_vel`을 구독하는 장비에서는
`run_real_race.sh` 명령의 지도 경로 뒤에 `--limo-twist`를 붙입니다. 이 구성은
`ackermann_msgs` 설치 없이 실행됩니다. `--preview`를 붙이면 확인용 토픽에만
명령을 보냅니다. 실제 주행에서는 기존 위치·경로 조건에 더해 `/limo_status`의
최신 `motion_mode: 1`, `error_code: 0`과 차체 구독을 확인합니다.

일부 `limo_base` 버전은 아커만 모드에서 정지 명령 `(0, 0)`을 나눗셈에 사용합니다.
이 드라이버에서는 차를 정지시킨 상태에서 기존 주행 콘솔과 차체 launch를 종료하고,
소프트웨어 변경 권한이 있는 경우 아래를 **`limo_humble` Docker 안에서** 실행합니다.
수정기는 확인된 콜백만 수정하고 같은 디렉터리에 원본을 백업합니다.

```bash
source /opt/ros/humble/setup.bash
python3 /home/agilex/Documents/limo_team/limo_racing/limo_racing/limo_driver_stop.py --apply
cd /home/agilex/Documents/limo_basic_ws
colcon build --packages-select limo_base --symlink-install
source install/setup.bash
```

드라이버 빌드가 끝나면 사용하던 차체·LiDAR launch를 다시 시작합니다. 실제 모드의
실행 예시는 다음과 같습니다. 지도는 본체에서 만든 YAML과 PGM을 함께 사용합니다.

```bash
sudo docker exec -it limo_humble bash "$HOME/Documents/limo_team/limo_racing/run_real_race.sh" \
  "$HOME/Documents/maps/limo_track.yaml" --limo-twist
```

기존 `/limo/ack_cmd` 차체는 아래의 기본 실행 방식을 사용합니다.

## 실차 아커만 레이스 한 명령 실행

압축을 풀면 나오는 `limo_racing/` 폴더를 팀 Git 저장소의 하위 폴더로 올립니다.
학교 장비에 이미 설치된 아커만·LiDAR 드라이버는 띄워 둡니다.
이 구성에서 `/odom`, `/scan`, `odom → base_link → laser_link`가 들어와야 합니다.
`ros2 topic info /limo/ack_cmd -v`로 아커만 드라이버의 구독을 확인할 수 있습니다.
매핑용 SLAM과 기존 AMCL은 각 실행 창에서 종료합니다.

`agilex@agilex` 본체 터미널에서 처음에 한 번만 클론합니다.

```bash
git clone https://github.com/kevinsong123/limo_team.git /home/agilex/Documents/limo_team
```

`Documents`가 같은 경로로 마운트된 `limo_humble` 컨테이너를 사용합니다.
지도와 코드가 들어 있으면 본체 터미널에서 이 한 줄로 실행합니다.

```bash
sudo docker exec -it limo_humble bash /home/agilex/Documents/limo_team/limo_racing/run_real_race.sh /home/agilex/Documents/maps/limo_track_20261202_105237.yaml
```

YAML의 `image:`에 지정된 PGM도 함께 둡니다. 파일이 다른 이름이면 지도 경로를 바꿉니다.
이미 클론한 경우에는 `git -C /home/agilex/Documents/limo_team pull --ff-only`로 업데이트합니다.
실행 스크립트는 Git으로 업데이트한 코드도 다시 빌드합니다.
실행 스크립트는 기본적으로 `limo_basic_ws`, 도메인 30, Cyclone DDS를 불러옵니다.
도커마다 드라이버 작업공간이 다르면 `LIMO_DRIVER_SETUP`에 해당 setup.bash 경로를
지정합니다. `--preview`를 붙이면 실제 구동 토픽 대신 미리보기 토픽으로 보냅니다.

한 번의 명령으로 Map Server, AMCL, 글로벌 경로 계획기, 로컬 경로 계획기,
LiDAR 안전 격자, 조향 제어기, 명령 감시기를 실행합니다. 노트북 RViz의
Fixed Frame을 `map`으로 두고, 매 실행마다 **2D Pose Estimate**에서 실제 출발 위치와
방향을 지정합니다. 콘솔이 `READY`를 표시하면 **`g` + Enter**로 출발합니다.
**`s` + Enter**는 정지, **`q` + Enter**는 종료입니다. `status`와 `logs`로
준비가 늦어지는 원인을 확인합니다. 노트북 RViz에서는 `/map`, `/live/global_path`,
`/live/local_path`를 표시할 수 있습니다.

- 평소에는 지도에서 계산한 폐곡선 글로벌 경로를 따라갑니다. LiDAR로 보이는
  장애물이나 다른 차량 앞에서는 현재 안전 격자를 검사한 로컬 경로로 우회합니다.
- 경로에서 밀려나거나 차체 방향이 크게 어긋나면 로컬 복귀 경로를 우선합니다.
  다시 글로벌 선에 접근하고 연속 `FOLLOW` 계획을 받으면 글로벌 추종으로 돌아옵니다.
- 전방 차단이 지속되거나 전진 명령대로 움직이지 않으면 정지한 뒤, 최근 전진
  궤적을 따라 최대 0.35 m, 최대 0.12 m/s로 후진합니다. 이어서 로컬 경로를
  다시 계산해 글로벌 경로에 합류합니다. 후진할 궤적이 부족하면 정지 상태에서
  로컬 경로를 찾습니다. 지도, 유효한 센서 입력과 현재 격자에 근거해 움직입니다.
- 전방 180° LiDAR는 사각지대에 새로 들어온 후방 장애물을 볼 수 없습니다.
  기본 전진 상한은 0.20 m/s입니다. 빈 코스에서 제동과 후진부터 실차로
  확인하고, 차량 옆에 즉시 정지시킬 수 있는 담당자를 둡니다.

아래는 기존 구성의 개별 실행 방법입니다.

원본 `limo_racing_original`, `limo_racing_split`, `limo_live_race`를 살펴보고
**현재 사용하는 AMCL 로컬라이제이션 + v0.12 Live Race**에 필요한 코드로 통합한 소스입니다.

## 기존 v0.15 구성에서 개별 실행

실차에서는 본체의 ROS 2 Humble과 WeGo 드라이버를 사용합니다.
다운로드한 ZIP을 본체 홈 디렉터리에 복사한 뒤, 본체 SSH 터미널에서
별도 작업공간에 설치합니다. 이미 같은 경로에 다른 소스가 있다면 먼저
그 폴더를 백업하거나 다른 작업공간 이름을 사용합니다.

```bash
source /opt/ros/humble/setup.bash
source ~/wego_ws/install/setup.bash
export ROS_DOMAIN_ID=30
mkdir -p ~/limo_real_ws/src
python3 -m zipfile -e ~/limo_racing_v0_15_real_limo.zip ~/limo_real_ws/src
cd ~/limo_real_ws
colcon build --packages-select limo_racing --symlink-install
source install/setup.bash
```

새 SSH 터미널에서는 위 환경 파일 세 개(ROS, WeGo, 레이스의 setup.bash)를
순서대로 source하고 실습 조의 `ROS_DOMAIN_ID=30`을 설정합니다.

### 지도와 로컬라이제이션

1. 기존 차체 드라이버와 LiDAR에서 `/odom`, `/scan`이 계속 들어오는지
   확인합니다. LiDAR가 꺼져 있으면 본체에서
   `ros2 launch ydlidar_ros2_driver ydlidar.launch.py`로 실행합니다.
   `ros2 topic info /limo/ack_cmd -v`에서 아커만 차체 드라이버의
   `ackermann_msgs/msg/AckermannDrive` 구독을 확인합니다.
2. 지도가 없다면 이전처럼 `base_frame: base_link`로 설정한 실차 SLAM
   Toolbox를 `use_sim_time:=false`로 실행해서 매핑합니다.
   `ros2 run nav2_map_server map_saver_cli -f "$HOME/maps/limo_track"`로
   지도 이미지와 YAML을 함께 저장합니다.
3. SLAM을 종료하고, 저장한 지도 경로로 AMCL을 실행합니다.
   `--no-rviz`는 SSH에서 실행할 때 사용합니다. 노트북의 RViz2는
   `ROS_DOMAIN_ID=30`, Fixed Frame `map`으로 열고 **2D Pose Estimate**로
   현재 위치와 차량이 향하는 방향을 지정합니다.

   ```bash
   ros2 run limo_racing localization --real --map "$HOME/maps/limo_track.yaml" --no-rviz
   ```

### 정지 상태에서 경로 확인 후 주행

미리보기는 `/live/ackermann_preview`에만 명령을 보냅니다. `READY` 상태와
RViz의 글로벌 경로를 확인하고, 필요하면 미리보기에서 `g`를 눌러 명령의
속도와 조향 부호를 살펴볼 수 있습니다.

```bash
ros2 run limo_racing live_console --real --prepare race
```

미리보기 콘솔을 `q`로 종료한 뒤, 통제된 빈 구간에서 실제 출력 모드를
시작합니다. 다른 텔레옵이나 자율주행 명령 발행기는 종료합니다.

```bash
ros2 run limo_racing live_console --real --enable-motion --prepare race
```

`READY → g`로 출발하고 `s`로 정지합니다. 기본 속도 상한은 **0.20 m/s**이고
자동 후진은 꺼져 있습니다. 차량의 휠베이스와 조향 한계를 확인했다면
`--wheelbase`, `--max-steer`로 조정할 수 있습니다. 기본값은
**0.20 m**와 **0.42 rad**입니다. 센서나 TF가 끊기면 주행에 필요한
조건을 만족하지 못하고, 제어 명령이나 하트비트가 오래되면 가드가 속도 0을
출력합니다. 출력 가드 자체가 종료되거나 차체 통신이 끊긴 경우의 정지는
차체 드라이버 및 하드웨어에 달려 있으므로, 첫 시험에는 차량 옆에서 즉시
멈출 수 있는 담당자를 둡니다.

`status`로 준비 상태, `logs`로 경로 계획 로그를 확인합니다.
실차 코스의 랩타임과 제동 성능은 주행 환경에서 확인해야 합니다.


## v0.14 실행 순서

1. Gazebo를 실행합니다. 이미 코스 지도가 있다면 2단계부터 진행합니다.
   새 지도를 만들 때는 SLAM Toolbox로 장애물이 없는 코스를 한 바퀴 매핑하고
   아래처럼 저장한 뒤 SLAM을 종료합니다. 매핑 설정의 `base_frame`은
   실제 TF의 차체 프레임과 일치해야 하며, Gazebo에서는 `use_sim_time:=true`를
   사용합니다.

   ```bash
   mkdir -p maps
   ros2 run nav2_map_server map_saver_cli -f "$PWD/maps/limo_track"
   ```

2. 워크스페이스 루트에서 아래 명령으로 저장한 지도를 로드합니다.
   RViz에서 **2D Pose Estimate**로 시작 위치와 주행 방향을 지정합니다.

   ```bash
   ros2 run limo_racing localization --map "$PWD/maps/limo_track.yaml"
   ```

3. setup 파일을 source한 다른 터미널에서 레이스를 준비합니다.

   ```bash
   ros2 run limo_racing live_console --prepare race
   ```

   Nav2가 발행한 `/map`을 사용합니다. 초기 위치와 TF가 준비되면 글로벌 경로와
   예상 랩타임을 계산합니다. 최적화 시간은 지도 크기와 장비 성능에 따라 다르며,
   처음에 대기 안내가 나오면 `status`와 `logs`로 진행 상태를 확인하세요.
   `READY`가 되면 콘솔에서 `g`로 출발하고 `s`로 정지합니다.
   기존처럼 `--prepare` 없이 콘솔을 열고 `race`를 입력해도 됩니다.

4. RViz에서 파란 글로벌 경로와 빨간 로컬 경로를 확인합니다.
   `ros2 topic echo /live/drive_mode`로 `GLOBAL`과 `LOCAL` 전환을 볼 수 있고,
   `ros2 topic echo /live/status`에는 완료 랩의 Gazebo 기준 기록이 나옵니다.
   `--map /path/to/map.yaml`을 콘솔에 주면 파일을 직접 읽을 수 있습니다.
   이 경우 AMCL에서 사용 중인 지도와 같은 파일을 지정하세요.

글로벌 경로는 지도상의 차량 위치를 시작 참조로 사용하고, 차체 폭과 조향 및
최소 벽 간격을 검사한 후보 중 예상 랩타임이 가장 짧은 경로를 선택합니다.
LiDAR 장애물은 스캔 시각의 TF로 지도에 옮깁니다. 로컬 경로는 회피 후
같은 진행 구간까지의 예상 시간을 비교해 선택합니다. 주행 조건을 충족하는
폐곡선을 찾을 수 없으면 `READY`가 되지 않습니다.

지도는 레이스 모드를 열 때 받아 고정합니다. 지도 교체나 재매핑 후에는
기존 레이스 모드를 종료하고 새 지도에서 다시 준비하세요. 위 Gazebo 명령의
구동 인터페이스는 `/cmd_vel`입니다.


## 남긴 코드

- `limo_racing/world_parser.py`, `limo_racing/planner_core.py` — v0.12 글로벌/로컬 경로가 참조하는 지도·경로 알고리즘
- `limo_racing/{global_node,local_node,controller_node,safety_node,cmd_guard,live_console}.py` 및 이들이 사용하는 공통/복구/정책 모듈 — v0.12 주행
- `launch/localization.launch.py` — AMCL, map_server, lifecycle_manager 및 기존 map→world 정적 TF 설정
- `limo_racing/localization.py` — 간단한 `ros2 run limo_racing localization` 실행 명령
- `launch/live_race.launch.py`, `launch/live_controller.launch.py` — 레이스 실행

## 제거한 코드

- v7.6.1 레거시 `race_planner`, `race_controller`, `race_start`, `race_runner` — 현재 Live Race에 미사용
- 과거 `split_global`, `split_local`, `split_controller`, `split_start` — 현재 AMCL 런치에 미사용
- `live_start` — `live_console`에서 시작/정지 서비스를 직접 처리
- 구형 RViz 표시 전용 설정 및 중복 개별 노드 런치 (최소화)

**전제:** 별도 `limo_ros2` 내의 `limo_car`/시뮬레이터 패키지와
`/home/lcb/LIMO_GAZEBO/ws_limo_humble/maps/completemap.yaml` 지도 파일은 유지해야 합니다.

## 설치

Gazebo, AMCL, 레이스 노드를 모두 종료하세요. 이 패키지를
`ws_limo_humble/src/limo_racing/`에 놓으세요. 기존 3개 폴더는 `src` 밖에 백업합니다.

```bash
cd /home/lcb/LIMO_GAZEBO/ws_limo_humble
source /opt/ros/humble/setup.bash
colcon list
colcon build --packages-select limo_racing --symlink-install
source install/setup.bash
```

`colcon list`에는 ROS 패키지 `limo_racing`이 1번만 보여야 합니다.
`limo_car`, `limo_base`, `limo_description`, `limo_msgs`는 별도 유지됩니다.

## 주행 순서

각 Docker 터미널에서 ROS 2 및 작업공간 setup.bash를 source하세요.

1. Gazebo: `ros2 launch limo_car roboracer_sim.launch.py`
2. AMCL + 지도 RViz 자동 표시: `ros2 run limo_racing localization`
   - 지도 변경: `ros2 run limo_racing localization --map /path/to/map.yaml`
   - RViz를 이미 실행했다면: `ros2 run limo_racing localization --no-rviz`
   - 지도는 RViz `Fixed Frame=map`, `Map` 디스플레이의 `/map` (Transient Local QoS)에서 표시
   - 직접 launch: `ros2 launch limo_racing localization.launch.py map:=/path/to/map.yaml rviz:=false`
3. RViz의 **2D Pose Estimate**로 초기 자세 설정
4. 레이스 콘솔: `ros2 run limo_racing live_console`
5. 콘솔에서 `global` 또는 `race` → `READY` 확인 → `g` Enter로 출발
   - `s` 정지 / `status` 준비상태 / `logs` 최근 로그 / `q` 종료

주행 전후진 목표 상한은 각각 1.0m/s이고 글로벌 경로 후진 복구 거리는 0.5m입니다.
장애물이 실제로 위험하거나 후진 공간을 검증할 수 없으면 안전을 위해 정지합니다.

## 검증 범위 및 주의

기존 v0.12 Python 단위 테스트를 새 패키지 import 경로로 옮겼습니다.
실제 ROS2 Humble/Gazebo는 이 작업 환경에서 실행되지 않으므로,
시뮬레이터 통합·후진·충돌 안전성은 **직접 확인해야 합니다**.

`localization.launch.py`에는 기존 `split_localization.launch.py`의
`static_world:=true` 기본값을 보존했습니다. AMCL의 `map->odom`과
겹치는 TF 퍼블리셔가 없는지 확인하세요. `map`과 `world` 좌표계가 이미
연결되어 있으면 `--no-static-world`로 꺼야 할 수 있습니다.

다른 프로젝트가 구형 `limo_racing_split` 또는 `limo_live_race` 패키지
이름을 직접 참조한다면 해당 런치/스크립트도 `limo_racing`으로 바꿔야 합니다.

## 지도 표시 수정 (v0.12.2)

로컬라이제이션 기본값을 RViz 켜짐으로 변경하고 `/map` 토픽의
Transient Local 메시지를 받을 수 있는 RViz 구성을 패키지에 포함했습니다.
기본 지도는 `/home/lcb/LIMO_GAZEBO/ws_limo_humble/maps/completemap.yaml`입니다.
지도가 계속 보이지 않으면 `ls -l`로 YAML 및 image 파일 존재를 확인하고,
`ros2 lifecycle get /map_server`로 map_server 활성화 여부를 확인하세요.


## v0.13.0 — 불필요한 정지·멈칫거림 완화

- **global**: 평상시 글로벌 경로만 추종하고 RViz 로컬 경로 미표시.
  정지·복구 단계에만 LOCAL 경로를 사용/표시할 수 있음.
- **race**: LOCAL DETOUR를 우선하며, 유효한 LOCAL 경로가 갑자기 끊기거나
  선택한 경로의 안전 주행 명령을 만들지 못하면 GLOBAL 경로로 바로 전환을 시도.
- **LOCAL 짧은 계산 지연**: 직전에 검증됐던 로컬 경로를 최대 0.85초까지
  임시 후보로 사용하되, 실제 움직이기 전 **항상 최신 LiDAR 안전 격자와
  새 Ackermann rollout으로 재검증**. 이 경우 속도 상한은 0.35m/s.
- **AMCL TF 조회 한 번 실패**: 마지막 유효한 map→odom 변환을 최대
  0.15초까지만 새 odometry에 재사용. 길게 끊기면 반드시 정지.
- 전방 충돌 위험, 무효/오래된 scan 및 안전 격자, 경로 후보 전부 위험,
  제어 명령/heartbeat 손실 시 **정지 유지**. 장애물이 있더라도
  안전 검증 없이 앞으로 밀거나 무조건 후진하지 않음.
- 전진·후진 목표 상한 1.0m/s, GLOBAL 기반 0.5m 복구 및 단계적 재탐색 유지.

안전 확인: `ros2 topic echo /live/drive_mode` 와
`ros2 topic echo /live/speed_status`; LOCAL 플래너 지연 시
`LOCAL_GRACE` 또는 GLOBAL 폴백이 표시됨.

**검증 범위:** ROS가 필요 없는 단위 테스트 90개 통과, 문법 검증.
ROS 2 Humble 실제 빌드/시뮬레이터 실주행 및 사고 방지는 검증하지 않음.
시뮬레이션에서 먼저 비교할 것.
