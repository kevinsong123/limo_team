# v2

LIMO 1의 `limo_humble` 컨테이너와 LIMO Pro 본체의 ROS 2 Humble 환경에서
저장한 YAML·PGM 지도로 위치를 잡고 아커만 모드에서 주행합니다.

팀 저장소의 `erin/limo_racing`에 있는 벽 틈 보정·거리 기반 중앙선과
좌우 오프셋 회피 방식이 통합되어 있습니다. 자동 초기 위치 추정, 주행 출발 확인,
실시간 LiDAR 안전 검사와 차체 명령 감시는 `v2`에서 함께 실행합니다.
압축을 풀어 나온 `v2` 폴더를 팀 저장소 최상단에
올리고, YAML과 그 YAML의 `image`가 참조하는 PGM은 `maps`에 함께 둡니다.

## 실차 주행

리모를 트랙 위에 정지시키고, 이전 주행 콘솔은 `q`로 종료합니다. 매핑용 SLAM과
별도로 켜둔 차체·LiDAR launch도 종료합니다.

### LIMO 1

리모 본체 터미널에서 한 줄씩 실행합니다. 학교 이미지의 `wego teleop_launch.py`를 사용합니다.

```bash
git -C ~/Documents/limo_team pull --ff-only origin main
sudo docker exec -it limo_humble bash
cd /home/agilex/Documents/limo_team
bash v2/run.sh maps/limo_track.yaml --limo1
```

### LIMO Pro

ROS 2 Humble이 설치된 Pro 본체 터미널에서 한 줄씩 실행합니다.

```bash
git -C ~/Documents/limo_team pull --ff-only origin main
cd ~/Documents/limo_team
bash v2/run.sh maps/limo_track.yaml --limo-pro
```

Pro에서는 설치된 차체 드라이버 작업공간을 찾고 `limo_bringup/limo_start.launch.py`,
`limo_base/start_limo.launch.py`, `wego/teleop_launch.py` 중 앞에서부터 있는 파일을 사용합니다.
작업공간이 다른 곳이면 실행 줄 앞에 `LIMO_DRIVER_SETUP=/실제/작업공간/install/setup.bash`를
붙입니다. 학교에서 별도 통합 런치를 제공했다면 실행 줄 뒤에 `--pro-launch 패키지 파일명`을
붙입니다. 실제 차체 구독에 맞춰 `/cmd_vel` 또는 `/limo/ack_cmd`를 선택합니다.
차체와 LiDAR가 `/scan`, `/odom` 또는 `/wheel/odom` 및 `odom → base_link → LiDAR` TF를
제공해야 합니다. 기본 조향 치수가 장비와 다르면 `--wheelbase`와 `--max-steer`를 지정합니다.

### 출발과 정지

`위치 추정 완료` 뒤에 글로벌·로컬 경로와 LiDAR 안전 격자를 준비합니다.
`READY`가 나오면 `g` + Enter로 출발합니다. `s` + Enter는 정지, `q` + Enter는
종료입니다. `status`는 준비를 막고 있는 조건을 표시합니다. 실차 명령의 기본
전진 상한은 0.20 m/s입니다.

지도에서 바깥 경계와 안쪽 경계 사이 통로가 한 바퀴 이어져야 주행 경로를 만들 수 있습니다.
작은 벽 틈은 연결 형태를 확인할 때만 보정합니다. 경로에는 원본 지도에서 관측된 자유 공간을
사용하고, 경로 중심이 벽이나 미관측 영역에서 0.34 m 이상 떨어진 고리가 있는지 먼저 확인합니다.
정지 상태의 LiDAR로 위치와 방향을 충분히 구분하지 못하면 주행 준비를 보류합니다.
`verified zero-speed handling`이 나오면 필요한 `limo_base` 정지 수정과 재빌드가 남아
있습니다. 수정 도구는 `v2/limo_racing/limo_driver_stop.py`에 있습니다.

## RViz 또는 위치 추정만 실행하기

LIMO Pro 본체에서는 실행 줄 끝에 `--rviz`를 붙입니다.
LIMO 1에서는 호스트 바탕화면 터미널에서 권한을 주고 화면 주소를 도커에 전달합니다.

```bash
xhost +SI:localuser:root
sudo docker exec -it -e DISPLAY="$DISPLAY" limo_humble bash
cd /home/agilex/Documents/limo_team
bash v2/run.sh maps/limo_track.yaml --limo1 --rviz
```

RViz가 열린 실행에서는 자동 추정이 불확실할 때 **2D Pose Estimate**로 실제 위치와
방향을 지정할 수 있습니다. 정지 상태에서 위치만 확인하려면 다음 명령을 사용합니다.

```bash
bash v2/run.sh maps/limo_track.yaml --limo1 --localize-only --rviz
```

Pro에서 위치만 확인하려면 위 명령의 `--limo1` 자리에 `--limo-pro`를 사용합니다.
노트북에서 RViz를 따로 실행하는 경우 실차 명령 끝에 `--wait-for-pose`를 붙이면,
리모 본체에 RViz를 띄우지 않고도 노트북의 수동 초기 위치 입력을 기다립니다.

## 처리량 절감

- 기본 실행은 RViz를 띄우지 않습니다. 자동 위치 추정이 끝나면 같은 AMCL을 이어 쓰고
  그때 주행 노드를 시작합니다.
- 콘솔이 하나의 ROS 서비스 클라이언트를 재사용합니다. 소스가 같으면 설치된 빌드를
  재사용하고, OpenCV와 수치 연산 라이브러리의 내부 스레드 수를 제한합니다.
- 물리 제약과 벽 여유 조건을 통과한 글로벌 경로가 나오면 일반 후보 탐색을 끝냅니다.
  로컬 경로 생성 간격의 하한은 0.30초입니다. LiDAR 안전 격자·제어·명령 감시 주기는
  기존 값을 사용합니다.
