#!/bin/bash
# [노트북에서 실행] 같은 핫스팟에 있는 agilex LIMO 를 IP 몰라도 찾아서 접속 (화면 전달 -X 포함)
#   limo-ssh              # 찾아서 ssh -X agilex@<IP>
#   limo-ssh --ip         # IP 만 출력
# 노트북 -> LIMO SSH 키가 등록돼 있어야 함 (ssh-copy-id agilex@<IP> 한 번)
USER_NAME=${LIMO_USER:-agilex}
SUBNET=$(ip -4 route | awk '/proto kernel/ && /wl/ {print $1; exit}')
[ -z "$SUBNET" ] && SUBNET=$(ip -4 route | awk '/proto kernel/ && !/docker|br-|172\.17\./ {print $1; exit}')
if [ -z "$SUBNET" ]; then echo "[limo-ssh] 와이파이 네트워크를 찾을 수 없습니다. 핫스팟에 연결돼 있는지 확인하세요."; exit 1; fi
BASE=${SUBNET%.*}; MYIP=$(ip -4 addr | grep -oE "inet $BASE\.[0-9]+" | awk '{print $2}' | head -1)
echo "[limo-ssh] $SUBNET 에서 LIMO($USER_NAME) 찾는 중..." >&2
FOUND=$(for i in $(seq 1 254); do
    ip="$BASE.$i"; [ "$ip" = "$MYIP" ] && continue
    ( timeout 3 ssh -o BatchMode=yes -o ConnectTimeout=2 -o StrictHostKeyChecking=accept-new "$USER_NAME@$ip" true 2>/dev/null && echo "$ip" ) &
    [ $((i % 64)) -eq 0 ] && wait
done; wait)
IP=$(echo "$FOUND" | grep -m1 .)
if [ -z "$IP" ]; then echo "[limo-ssh] 찾지 못했습니다. LIMO 가 같은 핫스팟에 연결돼 있는지, 키 등록(ssh-copy-id)이 됐는지 확인하세요."; exit 1; fi
echo "[limo-ssh] LIMO 찾음: $IP" >&2
if [ "$1" = "--ip" ]; then echo "$IP"; exit 0; fi
exec ssh -X "$USER_NAME@$IP"
