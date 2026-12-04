#!/usr/bin/env bash
# 바탕화면 아이콘에서 호출되는 런처. run_amr.sh 를 터미널 창에서 실행해
# 로그를 보이게 한다. 프로그램이 종료되면 Enter 입력 없이 터미널 창도 자동으로
# 닫힌다(창을 붙잡지 않음).
set -u

WORKSPACE_DIR="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/.." && pwd)"
cd "$WORKSPACE_DIR" || exit 1

RUN_CMD='./run_amr.sh'

if command -v gnome-terminal >/dev/null 2>&1; then
  exec gnome-terminal --title="AMR" -- bash -lc "$RUN_CMD"
elif command -v xterm >/dev/null 2>&1; then
  exec xterm -T "AMR" -e bash -lc "$RUN_CMD"
else
  # 터미널 에뮬레이터가 없으면 그대로 실행
  exec ./run_amr.sh
fi
