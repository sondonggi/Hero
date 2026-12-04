#!/usr/bin/env bash
# =============================================================================
# map.sh — 현장 매핑 / 맵 적용 (GLIM 오프라인, 사전 설치: ./setup_mapping.sh)
#
#   ./map.sh record [이름]      운영 스택 종료 → 모터 + 라이다 + bag 녹화 시작
#                               (다른 터미널에서 'tele' 로 조종, 끝나면 Ctrl+C)
#   ./map.sh build [bag]        GLIM 으로 맵 생성 → src/hero/maps/map_new/
#                               (bag 생략 시 가장 최근 녹화, 운영 맵은 안 건드림)
#   ./map.sh apply [--new-site] map_new → map 적용 (기존 맵 자동 백업)
#                               --new-site: local_graph.json 백업 후 목적지 초기화
#   ./map.sh revert [백업]      백업 맵으로 되돌리기 (생략 시 가장 최근 백업)
#   ./map.sh fastlio            (GLIM 없을 때) FAST-LIO 직접 매핑 → map_new/
#   ./map.sh status             현재 맵 / map_new / 백업 / 최근 bag 상태
#
# 적용/되돌리기 후에는 ./run_amr.sh 를 다시 실행하세요(맵은 시작 시 1회 로드).
# =============================================================================
set -eo pipefail

WS="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
SCRIPTS="$WS/src/hero/scripts"
MAPS="$WS/src/hero/maps"
MAP_DIR="$MAPS/map"
NEW_DIR="$MAPS/map_new"
GRAPH="$WS/src/hero/config/local_graph.json"
BAG_ROOT="${MAP_BAG_ROOT:-$HOME/map_bags}"
LAST_POSE="$HOME/.hero/last_pose.txt"
MAP_FILES=(scans.pcd my_map.pgm my_map.yaml)
MD_LOG="/tmp/map_sh_md.log"

usage() { awk 'NR>2 && /^# =====/ {exit} NR>2' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; }
log()  { echo -e "\n\033[1;34m==> $*\033[0m"; }
warn() { echo -e "\033[1;33m[WARN]\033[0m $*"; }
die()  { echo -e "\033[1;31m[ERR]\033[0m $*" >&2; exit 1; }

ros_source() {
  set +u
  source /opt/ros/humble/setup.bash
  source "$WS/install/setup.bash"
}

confirm() {
  local reply
  [[ -t 0 ]] || return 1
  read -r -p "$1 [y/N] " reply
  [[ "$reply" =~ ^[Yy]$ ]]
}

stop_operation_stack() {
  local patterns=(
    "ros2 launch amr_hmi" "ros2 launch hero amr_bringup" "ros2 launch hero hrs_robot"
    "ros2 launch hero mapping" "$WS/install/amr_hmi/lib/amr_hmi/amr_hmi"
    "md_robot_node" "odom_publisher" "livox_ros_driver2_node" "fastlio_mapping"
    "pcd_relocalization_node" "pointcloud_to_laserscan_node" "robot_state_publisher"
    "nav2_" "controller_server" "planner_server" "bt_navigator" "navi.py"
    "bell_driver" "call_manager"
  )
  local p running=0
  for p in "${patterns[@]}"; do pgrep -f "$p" >/dev/null 2>&1 && running=1; done
  [[ "$running" -eq 1 ]] || return 0
  log "실행 중인 운영 스택(run_amr.sh) 종료"
  for p in "${patterns[@]}"; do pkill -INT -f "$p" 2>/dev/null || true; done
  sleep 3
  for p in "${patterns[@]}"; do pkill -KILL -f "$p" 2>/dev/null || true; done
  sleep 1
}

MD_PID=""
start_motor() {
  log "모터 드라이버 시작 (로그: $MD_LOG)"
  [[ -e /dev/ttymotor ]] || warn "/dev/ttymotor 가 없습니다 — 모터가 동작하지 않을 수 있습니다."
  ros2 launch md md_robot_node.launch.xml >"$MD_LOG" 2>&1 &
  MD_PID=$!
}
stop_motor() {
  [[ -n "$MD_PID" ]] || return 0
  kill -INT "$MD_PID" 2>/dev/null || true
  sleep 2
  kill -KILL "$MD_PID" 2>/dev/null || true
  pkill -KILL -f md_robot_node 2>/dev/null || true
  MD_PID=""
}

print_drive_tips() {
  cat <<'EOF'

  ┌───────────────────────────────────────────────────────────────┐
  │ 다른 터미널에서 'tele' 로 조종하세요.                         │
  │  - 출발 위치/방향을 바닥에 표시 (맵 원점 = 이후 시작 위치)    │
  │  - 0.1~0.15 m/s 로 천천히, 제자리 급회전 금지                 │
  │  - 전 구역을 빠짐없이, 마지막엔 출발 위치로 복귀              │
  │  - 끝나면 이 창에서 Ctrl+C                                    │
  └───────────────────────────────────────────────────────────────┘
EOF
}

pcd_points() {
  python3 - "$1" <<'PY'
import sys
with open(sys.argv[1], 'rb') as f:
    for line in f:
        if line.startswith(b'POINTS'):
            print(int(line.split()[1])); break
PY
}

show_new_map() {
  log "생성된 맵: $NEW_DIR"
  local f
  for f in "${MAP_FILES[@]}"; do
    [[ -f "$NEW_DIR/$f" ]] || die "$NEW_DIR/$f 가 없습니다."
    ls -lh "$NEW_DIR/$f" | awk '{print "  " $5 "\t" $9}'
  done
  echo "  3D 점 수: $(pcd_points "$NEW_DIR/scans.pcd")"
  echo
  echo "  2D 맵 이미지 확인: $NEW_DIR/my_map.pgm  (벽이 검은 선으로 선명한지)"
  echo "  괜찮으면: ./map.sh apply            (새 사이트면 ./map.sh apply --new-site)"
}

backup_current_map() {
  local dest="$MAPS/map_backup_$(date +%Y%m%d_%H%M%S)"
  cp -r "$MAP_DIR" "$dest"
  echo "  기존 맵 백업: $dest"
}

reset_graph_for_new_site() {
  local backup="${GRAPH%.json}_backup_$(date +%Y%m%d_%H%M%S).json"
  cp "$GRAPH" "$backup"
  python3 - "$GRAPH" <<'PY'
import json, sys
p = sys.argv[1]
g = json.load(open(p))
home = next((n for n in g.get("nodes", []) if n.get("name") == "home"), None)
if home is None:
    home = {"id": 1, "name": "home", "type": "station", "max_vel": 0.5,
            "robot_work": False, "stop_turn": False, "narrow_zone": "off"}
home.update({"x": 0.0, "y": 0.0, "yaw": 0.0})
g["nodes"] = [home]
g["edges"] = []
g["sequences"] = {}
json.dump(g, open(p, "w"), indent=2, ensure_ascii=False)
PY
  echo "  목적지 그래프 백업: $backup"
  echo "  목적지 초기화: home(0,0,0) 만 남김 → HMI '관리' 탭에서 새로 등록하세요."
}

# -----------------------------------------------------------------------------
cmd_record() {
  ros_source
  command -v ros2 >/dev/null || die "ros2 를 찾을 수 없습니다."
  local out="$BAG_ROOT/${1:-map_$(date +%Y%m%d_%H%M%S)}"
  [[ -e "$out" ]] && die "이미 존재: $out"
  # 운영 스택이 위치를 잡고 있었다면(1초마다 갱신) 그 자세를 출발 자세로 남긴다 → map_add.sh 가 사용
  local start_pose="" age=999
  [[ -f "$LAST_POSE" ]] && age=$(( $(date +%s) - $(stat -c %Y "$LAST_POSE") ))
  # 시계가 초기화되면(1970년) 예전 파일이 미래 시각이 되어 age 가 음수가 된다
  if (( age >= 0 && age <= 30 )); then
    start_pose="$(cat "$LAST_POSE")"
    log "출발 자세 저장(기존 맵 좌표): $(tail -1 "$LAST_POSE" | awk '{printf "x %.2f y %.2f", $1, $2}')"
    echo "  녹화가 시작되면 로봇을 손으로 옮기지 말고 그 자리에서 바로 출발하세요."
  else
    warn "위치가 잡힌 운영 스택이 없어 출발 자세를 저장하지 않습니다 (기존 맵 원점 출발로 간주)."
    echo "  다른 곳에서 출발한다면 나중에 ./map_add.sh build <bag> --start 노드이름"
  fi
  stop_operation_stack
  start_motor
  trap 'stop_motor' EXIT
  trap 'true' INT
  print_drive_tips
  bash "$SCRIPTS/record_map_bag.sh" "$out" || true
  stop_motor
  [[ -d "$out" ]] || die "bag 이 생성되지 않았습니다: $out"
  [[ -n "$start_pose" ]] && echo "$start_pose" > "$out/start_pose.txt"
  log "녹화 완료: $out ($(du -sh "$out" | cut -f1))"
  echo "  다음: ./map.sh build"
}

cmd_build() {
  ros_source
  ros2 pkg prefix glim_ros >/dev/null 2>&1 || die "GLIM 이 설치되지 않았습니다. 먼저 ./setup_mapping.sh 를 실행하세요."
  local bag="${1:-}"
  if [[ -z "$bag" ]]; then
    bag="$(ls -dt "$BAG_ROOT"/*/ 2>/dev/null | head -1)"
    [[ -n "$bag" ]] || die "$BAG_ROOT 에 녹화된 bag 이 없습니다. 먼저 ./map.sh record"
  fi
  bag="${bag%/}"
  [[ -f "$bag/metadata.yaml" ]] || die "bag 이 아닙니다(또는 녹화가 비정상 종료): $bag"
  log "사용할 bag: $bag  ($(stat -c %y "$bag/metadata.yaml" | cut -d. -f1))"
  if [[ -t 0 ]] && ! confirm "이 bag 으로 맵을 생성할까요?"; then exit 1; fi

  rm -rf "$NEW_DIR"
  mkdir -p "$NEW_DIR"
  echo "  (완료까지 수 분~수십 분 걸립니다. 중간에 Ctrl+C 하지 마세요.)"
  bash "$SCRIPTS/glim_offline_map.sh" "$bag" "$NEW_DIR/scans.pcd"
  echo "$bag" > "$NEW_DIR/SOURCE_BAG"
  show_new_map
}

cmd_fastlio() {
  ros_source
  stop_operation_stack
  local pcd="$WS/src/FAST_LIO/PCD/scans.pcd"
  local marker
  marker="$(mktemp)"
  start_motor
  trap 'stop_motor; rm -f "$marker"' EXIT
  trap 'true' INT
  print_drive_tips
  ros2 launch hero mapping.launch.py rviz:="${RVIZ:-false}" || true
  pkill -KILL -f livox_ros_driver2_node 2>/dev/null || true
  stop_motor
  [[ -f "$pcd" && "$pcd" -nt "$marker" ]] || die "FAST-LIO 가 새 PCD 를 저장하지 않았습니다($pcd)."
  rm -rf "$NEW_DIR"
  mkdir -p "$NEW_DIR"
  cp "$pcd" "$NEW_DIR/scans.pcd"
  python3 "$SCRIPTS/pcd_to_2dmap.py" "$NEW_DIR/scans.pcd" "$NEW_DIR"
  echo "fastlio" > "$NEW_DIR/SOURCE_BAG"
  show_new_map
}

cmd_apply() {
  local new_site=0
  [[ "${1:-}" == "--new-site" ]] && new_site=1
  local f
  for f in "${MAP_FILES[@]}"; do
    [[ -f "$NEW_DIR/$f" ]] || die "$NEW_DIR/$f 가 없습니다. 먼저 ./map.sh build"
  done
  log "새 맵 적용: map_new → map"
  backup_current_map
  for f in "${MAP_FILES[@]}"; do
    cp -f "$NEW_DIR/$f" "$MAP_DIR/$f"
  done
  rm -f "$LAST_POSE"
  echo "  적용 완료, 위치 시드($LAST_POSE) 초기화"
  if [[ "$new_site" -eq 0 ]] && confirm "새 사이트입니까? (목적지 그래프를 백업 후 초기화)"; then
    new_site=1
  fi
  [[ "$new_site" -eq 1 ]] && reset_graph_for_new_site
  cat <<'EOF'

  다음:
   1) 로봇을 매핑 출발 위치/방향에 놓고 ./run_amr.sh
   2) HMI '시작 위치 설정'(또는 RViz 2D Pose Estimate)
   3) ros2 topic echo /ndt_match_score   → 0.5 미만이면 양호
   4) (새 사이트) HMI '관리' 탭에서 목적지/연결 등록
EOF
}

cmd_revert() {
  local src="${1:-}"
  if [[ -z "$src" ]]; then
    echo "백업 목록:"
    ls -dt "$MAPS"/map_backup_* 2>/dev/null | sed 's#.*/#  #' || true
    src="$(ls -dt "$MAPS"/map_backup_* 2>/dev/null | head -1)"
    [[ -n "$src" ]] || die "백업이 없습니다."
    confirm "가장 최근 백업($(basename "$src"))으로 되돌릴까요?" || exit 1
  fi
  [[ -d "$src" ]] || src="$MAPS/$src"
  local f
  for f in "${MAP_FILES[@]}"; do [[ -f "$src/$f" ]] || die "$src/$f 가 없습니다."; done
  log "되돌리기: $(basename "$src") → map"
  backup_current_map
  for f in "${MAP_FILES[@]}"; do
    cp -f "$src/$f" "$MAP_DIR/$f"
  done
  rm -f "$LAST_POSE"
  echo "  완료. ./run_amr.sh 를 다시 실행하세요."
  echo "  (목적지 그래프 백업: $(ls -t "${GRAPH%.json}"_backup_*.json 2>/dev/null | head -1 || echo 없음))"
}

cmd_status() {
  local d
  for d in "$MAP_DIR" "$NEW_DIR"; do
    echo "[$(basename "$d")]"
    if [[ -f "$d/scans.pcd" ]]; then
      echo "  scans.pcd $(pcd_points "$d/scans.pcd") pts, $(stat -c %y "$d/scans.pcd" | cut -d. -f1)"
      [[ -f "$d/SOURCE_BAG" ]] && echo "  source: $(cat "$d/SOURCE_BAG")"
    else
      echo "  (없음)"
    fi
  done
  echo "[백업]"
  ls -dt "$MAPS"/map_backup_* 2>/dev/null | head -5 | sed 's#.*/#  #' || true
  echo "[최근 bag]"
  ls -dt "$BAG_ROOT"/*/ 2>/dev/null | head -3 | sed 's#^#  #' || echo "  (없음)"
  echo "[GLIM]"
  if (ros_source; ros2 pkg prefix glim_ros) >/dev/null 2>&1; then echo "  설치됨"; else echo "  미설치 (./setup_mapping.sh)"; fi
}

case "${1:-}" in
  record)  shift; cmd_record "$@" ;;
  build)   shift; cmd_build "$@" ;;
  apply)   shift; cmd_apply "$@" ;;
  revert)  shift; cmd_revert "$@" ;;
  fastlio) shift; cmd_fastlio "$@" ;;
  status)  shift; cmd_status "$@" ;;
  -h|--help|"") usage ;;
  *) usage; exit 1 ;;
esac
