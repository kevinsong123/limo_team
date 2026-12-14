#!/bin/bash
# [LIMO Pro 안에서 실행] RViz2 를 바로 켜기 (노트북에서 ssh -X 로 접속한 창에서 쓰면 노트북 화면에 뜸)
#   bash ~/LIMO/rviz_limopro.sh            # 주행/localization 화면 (지도, 라이다, global path, 회피 경로, AMCL 위치)
#   bash ~/LIMO/rviz_limopro.sh mapping    # 매핑 화면 (WeGo cartographer.rviz)
# 단축 명령(rviz-limo)은 install_limopro_shortcuts.sh 로 한 번 설치

if [ -z "$DISPLAY" ]; then
    echo "[rviz-limo] 화면 전달이 없는 접속입니다."
    echo "  노트북에서 -X 를 붙여 다시 접속하세요: ssh -X wego@<LIMO Pro IP>"
    exit 1
fi

source /opt/ros/humble/setup.bash
[ -f ~/wego_ws/install/setup.bash ] && source ~/wego_ws/install/setup.bash
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

CFG="$DIR/limo_limopro.rviz"
if [ "$1" = "mapping" ]; then
    for c in ~/wego_ws/src/wego/rviz/cartographer.rviz "$(ros2 pkg prefix wego 2>/dev/null)/share/wego/rviz/cartographer.rviz"; do
        if [ -f "$c" ]; then CFG="$c"; break; fi
    done
fi

echo "[rviz-limo] RViz2 시작: $CFG (창이 뜨기까지 몇 초 걸림, 끄려면 창 닫기 또는 Ctrl+C)"
exec rviz2 -d "$CFG"
