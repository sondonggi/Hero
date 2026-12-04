#!/bin/bash
# navi.py 로그를 실시간으로 확인하는 스크립트

LOG_FILE="$(dirname "$0")/logs/navi.log"

if [ ! -f "$LOG_FILE" ]; then
    echo "로그 파일을 찾을 수 없습니다: $LOG_FILE"
    echo "navi.py가 실행 중인지 확인하세요."
    exit 1
fi

echo "=== navi.py 로그 실시간 확인 ==="
echo "로그 파일: $LOG_FILE"
echo "종료하려면 Ctrl+C를 누르세요"
echo "================================"
echo ""

# tail -f로 실시간 로그 확인
tail -f "$LOG_FILE"

