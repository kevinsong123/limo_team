#!/bin/bash
# [노트북에서 실행] 초기화된 agilex LIMO 를 한 번에 준비
#   limo-setup <LIMO IP>            예) limo-setup 172.20.10.7
#   limo-setup <LIMO IP> <사용자>    (기본 사용자 agilex)
#
# 하는 일:
#   1) 노트북 SSH 키 등록 (처음이면 LIMO 비밀번호를 한 번 물어봄)
#   2) LIMO 에 코드 받기: ~/LIMO 가 있으면 git pull, 없으면 git clone
#      (LIMO 가 인터넷이 안 되면 노트북의 ~/LIMO 를 그대로 복사)
#   3) LIMO 에 단축 명령 설치 (rviz-limo)
#   4) 확인: ROS1, 코드 파일, python3 에서 ROS 메시지 불러오기
REPO_URL="https://github.com/ryansuhong/LIMO.git"
LAPTOP_REPO="$HOME/LIMO"

IP="$1"; USER_NAME="${2:-agilex}"
if [ -z "$IP" ]; then
    echo "사용법: limo-setup <LIMO IP> [사용자]   (IP 는 LIMO 에서 hostname -I 로 확인)"
    exit 1
fi
HOST="$USER_NAME@$IP"
SSH="ssh -o BatchMode=yes -o ConnectTimeout=8 -o StrictHostKeyChecking=accept-new"
say() { echo; echo "[limo-setup] $*"; }

say "1/4 접속 확인: $HOST"
if ! timeout 6 bash -c "</dev/tcp/$IP/22" 2>/dev/null; then
    echo "  $IP 에 접속할 수 없습니다. LIMO 와 노트북이 같은 핫스팟인지, IP 가 맞는지 확인하세요."
    exit 1
fi
if $SSH "$HOST" true 2>/dev/null; then
    echo "  키가 이미 등록돼 있습니다."
else
    echo "  노트북 키를 등록합니다. LIMO 비밀번호를 입력하세요."
    ssh-copy-id -o StrictHostKeyChecking=accept-new "$HOST" || { echo "  키 등록 실패"; exit 1; }
    $SSH "$HOST" true || { echo "  키 등록 후에도 접속이 안 됩니다."; exit 1; }
fi

say "2/4 코드 받기 (~/LIMO)"
if $SSH "$HOST" 'test -d ~/LIMO/.git'; then
    $SSH "$HOST" 'cd ~/LIMO && git pull --ff-only' && OK=1
elif $SSH "$HOST" "git clone -q $REPO_URL ~/LIMO"; then
    OK=1
fi
if [ -z "$OK" ]; then
    if [ -d "$LAPTOP_REPO/.git" ]; then
        echo "  LIMO 에서 GitHub 접속이 안 돼서, 노트북의 $LAPTOP_REPO 를 복사합니다."
        tar czf - -C "$LAPTOP_REPO" . | $SSH "$HOST" 'mkdir -p ~/LIMO && tar xzf - -C ~/LIMO' || { echo "  복사 실패"; exit 1; }
    else
        echo "  코드를 받지 못했습니다 (LIMO 인터넷 확인)."; exit 1
    fi
fi
$SSH "$HOST" 'cd ~/LIMO && git log --oneline -1 2>/dev/null | sed "s/^/  코드 버전: /"'

say "3/4 단축 명령 설치 (rviz-limo)"
$SSH "$HOST" 'bash ~/LIMO/install_agilex_shortcuts.sh' | sed 's/^/  /'

say "4/4 확인"
$SSH "$HOST" 'source /opt/ros/melodic/setup.bash 2>/dev/null && echo "  ROS: $ROS_DISTRO"; source ~/limo_ws/devel/setup.bash 2>/dev/null;
  for f in localglobal_agilex.py pure_pursuit_agilex.py local_path_planner_agilex.py mapping_agilex.py map_save_agilex.py rviz_limo.sh; do
    test -f ~/LIMO/$f || echo "  없음: $f"; done;
  python3 -c "import rospy, numpy, scipy; from nav_msgs.msg import Odometry; from tf2_msgs.msg import TFMessage; from limo_base.msg import LimoStatus; print(\"  python3 ROS1 메시지/라이브러리 OK\")" 2>&1 | tail -1'

say "준비 완료. 다음 순서:"
echo "  노트북: ssh -X $HOST   (또는 limo-ssh)"
echo "  LIMO  : roslaunch limo_bringup limo_start.launch   -> cd ~/LIMO && python3 mapping_agilex.py"
echo "  LIMO  : python3 map_save_agilex.py 맵이름          -> 노트북: python3 localglobal_agilex_remote.py 맵이름 --host $HOST"
