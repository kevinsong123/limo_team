#!/bin/bash
# [LIMO Pro 안에서 한 번만 실행] 단축 명령 설치:  bash ~/LIMO/install_limopro_shortcuts.sh
# 설치 후 새 터미널(또는 source ~/.bashrc)부터:
#   rviz-limo / rviz-limo mapping
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LINE="alias rviz-limo=\"bash $DIR/rviz_limopro.sh\""
if grep -q "alias rviz-limo=" ~/.bashrc; then
    echo "이미 설치돼 있습니다: $(grep 'alias rviz-limo=' ~/.bashrc)"
else
    printf '\n# LIMO 저장소 단축 명령 (install_limopro_shortcuts.sh)\n%s\n' "$LINE" >> ~/.bashrc
    echo "설치 완료: $LINE"
fi
echo "지금 창에서 바로 쓰려면: source ~/.bashrc"
