# 시험 때 명령어 (LIMO Pro, 리모 화면 터미널)

## ① 와이파이 켠 상태: 코드 받기 + 빌드

```bash
cd ~/Documents
git clone https://github.com/kevinsong123/limo_team.git || git -C ~/Documents/limo_team pull --ff-only
mkdir -p ~/Documents/erin_ws/src ~/Documents/erin_ws/maps
cp -r ~/Documents/limo_team/erin/limo_racing ~/Documents/erin_ws/src/
cp ~/Documents/limo_team/erin/exam.sh ~/Documents/limo_team/erin/*.yaml ~/Documents/erin_ws/
python3 -c "import scipy, PIL, yaml, matplotlib; print('ok')"
cd ~/Documents/erin_ws
source /opt/ros/humble/setup.bash
source ~/wego_ws/install/setup.bash
colcon build --packages-select limo_racing --symlink-install
```

- 로그인: Username `kevinsong123`, Password는 토큰
- `ok`가 안 나오면 와이파이를 끄기 **전에** 설치: `sudo apt install -y python3-scipy python3-matplotlib python3-pil`
- 빌드 끝에 `Summary: 1 package finished`가 나와야 함

## ② 와이파이 끄기 → 리모컨 모드 확인

> 규칙: 코드 다운로드 후 Wi-Fi 끄기 (Wi-Fi 사용 적발 시 즉시 탈락). 반드시 끈 다음에 ③ 실행.

```bash
export ROS_DOMAIN_ID=30
ros2 topic echo /limo_status --once
```

→ `control_mode: 1`, `error_code: 0` 이어야 함 (3이면 리모컨 모드 스위치를 바꿈)

## ③ 실행

```bash
bash ~/Documents/erin_ws/exam.sh <제공된 맵 경로>.yaml 1.0
```

- 파라미터는 코드 기본값 그대로 (뒤에 아무것도 붙이지 않음), 최고 속도 1.0 m/s
- 맵 `.yaml`과 같은 폴더에 `.pgm`이 있어야 함
- 예: `bash ~/Documents/erin_ws/exam.sh ~/Downloads/race_map.yaml 1.0`

## ④ 출발 준비 → 출발

RViz에서 **2D Pose Estimate** (로봇 위치 + 방향) → 터미널에 `READY` → "출발" 구호에 맞춰 **Enter**

| 동작 | 입력 |
|---|---|
| 정지 | `s` + Enter |
| 재출발 | Enter |
| 종료 | Ctrl+C |

## ⑤ 경기 후 코드 제거

```bash
rm -rf ~/Documents/erin_ws ~/Documents/limo_team
```

## 막힐 때만

```bash
pkill -f -9 'amcl|map_server|lifecycle_manager|limo_base|ydlidar|racer|rviz2|teleop|robot_state_publisher|component_container|ros2 launch|ros2 run'
ros2 daemon stop
```

→ 이걸 친 다음 ③부터 다시
