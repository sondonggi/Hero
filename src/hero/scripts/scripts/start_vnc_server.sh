#!/bin/bash

# VNC 서버 시작 스크립트 (로봇 PC에서 실행)
# 사용법: ./start_vnc_server.sh [display_number] [resolution]
# 예시: ./start_vnc_server.sh 1 1920x1080

DISPLAY_NUM=${1:-1}
RESOLUTION=${2:-"1920x1080"}
VNC_PORT=$((5900 + DISPLAY_NUM))

echo "=== VNC 서버 시작 ==="
echo "Display: :$DISPLAY_NUM"
echo "Port: $VNC_PORT"
echo "Resolution: $RESOLUTION"
echo ""

# VNC 서버 설치 확인
if ! command -v vncserver &> /dev/null; then
    echo "VNC 서버 설치 중..."
    sudo apt-get update
    sudo apt-get install -y tigervnc-standalone-server tigervnc-common
fi

# 기존 VNC 서버 종료
echo "기존 VNC 서버 종료 중..."
vncserver -kill :$DISPLAY_NUM 2>/dev/null || true
pkill -9 Xvnc 2>/dev/null || true
sleep 2

# 방화벽 포트 열기
echo "방화벽 포트 열기..."
sudo ufw allow $VNC_PORT/tcp 2>/dev/null || echo "방화벽 설정 건너뜀"

# VNC 서버 시작
echo "VNC 서버 시작 중..."
export USER=$USER
cd ~

# -localhost no 옵션으로 외부 접속 허용
vncserver :$DISPLAY_NUM -geometry $RESOLUTION -depth 24 -localhost no

sleep 2

# 상태 확인
echo ""
echo "VNC 서버 상태:"
vncserver -list

echo ""
echo "✓ VNC 서버가 시작되었습니다!"
echo ""
echo "연결 정보:"
echo "  IP: $(hostname -I | awk '{print $1}')"
echo "  Port: $VNC_PORT"
echo "  Display: :$DISPLAY_NUM"
echo ""
echo "연결 방법:"
echo "  vncviewer $(hostname -I | awk '{print $1}'):$VNC_PORT"
echo "  또는: vncviewer $(hostname -I | awk '{print $1}'):$DISPLAY_NUM"
echo ""
echo "비밀번호 설정 (처음 실행 시):"
echo "  vncpasswd"
echo ""
echo "VNC 서버 중지:"
echo "  vncserver -kill :$DISPLAY_NUM"

