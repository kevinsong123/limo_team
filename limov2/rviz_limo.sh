#!/bin/bash
# [agilex LIMO 안에서 실행] RViz 를 바로 켜기 (노트북에서 ssh -X 로 접속한 창에서 쓰면 노트북 화면에 뜸)
#   rviz-limo            # 주행/localization 화면 (지도, 라이다, global path, 회피 경로, AMCL)
#   rviz-limo mapping    # 매핑 화면 (AgileX gmapping.rviz)
# rviz-limo 단축 명령은 install_agilex_shortcuts.sh 로 한 번 설치

if [ -z "$DISPLAY" ]; then
    echo "[rviz-limo] 화면 전달이 없는 접속입니다."
    echo "  노트북에서 -X 를 붙여 다시 접속하세요: ssh -X agilex@<LIMO IP>"
    exit 1
fi

source /opt/ros/melodic/setup.bash
source ~/limo_ws/devel/setup.bash
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [ "$1" = "mapping" ]; then
    CFG="$(rospack find limo_bringup)/rviz/gmapping.rviz"
else
    CFG="$DIR/limo_agilex.rviz"
fi

echo "[rviz-limo] RViz 시작: $CFG (창이 뜨기까지 몇 초 걸림, 끄려면 창 닫기 또는 Ctrl+C)"
exec rviz -d "$CFG"
