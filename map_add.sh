#!/usr/bin/env bash
# =============================================================================
# map_add.sh — 새로 녹화한 구역을 기존 맵에 합치고, 검증하고, 적용/되돌리기
#
#   ./map_add.sh build <bag> [--start 위치] [--work 폴더] [--from 단계] [--fov 각도]
#        bag 점검(손상 시 복구) → 구조물 제거 설정 → GLIM → 기존 맵에 정렬
#        → 넓은 범위 기준점 → 궤적 최적화 → 점군(정면 --fov°) → 합치기 + 2D
#        → 검증 → 판정 보고서
#        운영 맵은 읽기만 한다. 끊겨도 다시 실행하면 끝난 단계는 건너뛴다.
#        단계: bag crop glim align anchor graph densify merge validate report
#        --from 단계 : 그 단계부터 다시 만든다 (예: --from densify --fov 160)
#        --start 위치: 기존 맵 원점이 아닌 곳에서 녹화를 시작했을 때 출발 자세
#                      (노드 이름 예: M3-A9-13, 또는 "x,y,yaw[rad]")
#                      생략 시 map.sh record 가 bag 에 저장한 start_pose.txt, 없으면 원점
#   ./map_add.sh report [--work 폴더]      판정 보고서만 다시 출력
#   ./map_add.sh apply  [--work 폴더] [--accept-warn]
#        판정 PASS(또는 --accept-warn 이면 WARN)일 때만 운영 맵에 적용.
#        적용 직전 맵은 자동 백업. 적용 후 ./run_amr.sh 를 다시 켠다.
#   ./map_add.sh check  [--sec 초]         새 맵으로 주행하며 현장 판정(Ctrl+C 로 종료)
#   ./map_add.sh revert                    마지막 apply 직전 맵으로 되돌리기
#   ./map_add.sh status                    마지막 작업/적용 상태
#
# 자세한 설명: map_add.md
# =============================================================================
set -eo pipefail

WS="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
SCRIPTS="$WS/src/hero/scripts"
MAPS="${MAP_ADD_MAPS:-$WS/src/hero/maps}"
MAP_DIR="$MAPS/map"
GRAPH="$WS/src/hero/config/local_graph.json"
CROP_CFG="$WS/src/hero/config/glim/mapping/config_preprocess.json"
WORK_ROOT="${MAP_ADD_WORK_ROOT:-$HOME/map_add_work}"
STATE="${MAP_ADD_STATE:-$HOME/.hero/map_add_state}"
MAP_FILES=(scans.pcd my_map.pgm my_map.yaml)
STEPS=(bag crop glim align anchor graph densify merge validate report)

usage() { awk 'NR>2 && /^# =====/ {exit} NR>2' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; }
log()  { echo -e "\n\033[1;34m==> $*\033[0m"; }
ok()   { echo -e "\033[1;32m[ OK ]\033[0m $*"; }
warn() { echo -e "\033[1;33m[WARN]\033[0m $*"; }
die()  { echo -e "\033[1;31m[ERR]\033[0m $*" >&2; exit 1; }

ros_source() {
  set +u
  source /opt/ros/humble/setup.bash
  source "$WS/install/setup.bash" 2>/dev/null
}

confirm() {
  local reply
  [[ "${MAP_ADD_YES:-0}" == 1 ]] && return 0
  [[ -t 0 ]] || return 1
  read -r -p "$1 [y/N] " reply
  [[ "$reply" =~ ^[Yy]$ ]]
}

state_get() { [[ -f "$STATE" ]] && grep -E "^$1=" "$STATE" | tail -1 | cut -d= -f2- || true; }
state_set() {
  mkdir -p "$(dirname "$STATE")"
  touch "$STATE"
  grep -vE "^$1=" "$STATE" > "$STATE.tmp" || true
  echo "$1=$2" >> "$STATE.tmp"
  mv "$STATE.tmp" "$STATE"
}

pcd_points() { awk '/^POINTS/ {print $2; exit}' "$1"; }
map_md5() { md5sum "$MAP_DIR/scans.pcd" | cut -d' ' -f1; }
stack_running() { pgrep -f "ros2 launch hero" >/dev/null 2>&1; }

run_logged() {  # run_logged <단계> <명령...>
  local step="$1"; shift
  mkdir -p "$WORK/logs"
  "$@" 2>&1 | tee "$WORK/logs/$step.log"
}

step_index() {
  local i
  for i in "${!STEPS[@]}"; do [[ "${STEPS[$i]}" == "$1" ]] && { echo "$i"; return; }; done
  die "알 수 없는 단계: $1 (${STEPS[*]})"
}

resolve_work() {  # --work 가 없으면 마지막 build 폴더
  [[ -n "$WORK" ]] || WORK="$(state_get LAST_WORK)"
  [[ -n "$WORK" && -d "$WORK" ]] || die "작업 폴더가 없습니다. 먼저 ./map_add.sh build <bag>"
}

# ----------------------------------------------------------------------------- build steps
clear_from() {  # 지정 단계와 그 뒤 결과물 삭제
  local from; from="$(step_index "$1")"
  local i
  for i in "${!STEPS[@]}"; do
    (( i >= from )) || continue
    case "${STEPS[$i]}" in
      glim)     rm -rf "$WORK/glim" ;;
      align)    rm -rf "$WORK/align" ;;
      anchor)   rm -f "$WORK/align/anchors.txt" ;;
      graph)    rm -f "$WORK/align/traj_opt.txt" ;;
      densify)  rm -f "$WORK/align/new_aligned.pcd" ;;
      merge)    rm -rf "$WORK/merged" "$WORK"/view_*.ply ;;
      validate) rm -f "$WORK/validate.csv" ;;
      report)   rm -f "$WORK/report.txt" "$WORK/verdict" ;;
    esac
  done
}

step_bag() {
  log "[1/10] bag 점검: $BAG"
  if [[ -s "$BAG/metadata.yaml" ]] && ros2 bag info "$BAG" >/dev/null 2>&1; then
    ok "bag 정상"
    return
  fi
  local rec="${BAG%/}_recovered"
  if [[ -s "$rec/metadata.yaml" ]] && ros2 bag info "$rec" >/dev/null 2>&1; then
    warn "bag 손상 - 이미 만든 복구본 사용: $rec"
  else
    warn "bag 손상(녹화가 Ctrl+C 없이 끊김) - 읽히는 메시지만 복구본으로 옮깁니다 (15 GB 기준 약 20분)"
    run_logged bag python3 "$SCRIPTS/bag_recover.py" "$BAG"
  fi
  BAG="$rec"
  state_set LAST_BAG "$BAG"
  ok "복구본 사용: $BAG"
}

step_crop() {
  log "[2/10] 구조물 제거 설정 (라이다 뒤쪽 180° 제거)"
  python3 - "$CROP_CFG" <<'PY'
import json, sys
f = sys.argv[1]
d = json.load(open(f)); p = d['preprocess']
want = {'enable_cropbox_filter': True, 'crop_bbox_frame': 'lidar',
        'crop_bbox_min': [-100.0, -100.0, -100.0], 'crop_bbox_max': [0.0, 100.0, 100.0]}
if all(p.get(k) == v for k, v in want.items()):
    print('  이미 설정됨')
else:
    p.update(want)
    json.dump(d, open(f, 'w'), indent=2)
    print(f'  설정 변경: {f}')
PY
}

step_glim() {
  local traj="$WORK/glim/glim_dump/traj_lidar.txt"
  if [[ -s "$traj" ]]; then ok "[3/10] GLIM 궤적 있음 - 건너뜀"; return; fi
  log "[3/10] GLIM 오프라인 처리 (48분 녹화 기준 약 30분)"
  run_logged glim bash "$SCRIPTS/glim_offline_map.sh" "$BAG" "$WORK/glim/scans.pcd"
  [[ -s "$traj" ]] || die "GLIM 궤적이 만들어지지 않았습니다: $WORK/logs/glim.log"
}

# 출발 자세(start_pose.txt)가 있으면 GLIM 궤적을 그 자세에서 시작하도록 옮긴 궤적, 없으면 원본
start_traj() {
  local raw="$WORK/glim/glim_dump/traj_lidar.txt"
  if [[ -s "$WORK/start_pose.txt" ]]; then
    local out="$WORK/glim/traj_start.txt"
    if [[ ! -s "$out" || "$WORK/start_pose.txt" -nt "$out" ]]; then
      # shellcheck disable=SC2046
      python3 "$SCRIPTS/map_start_pose.py" "$raw" "$out" $(sed 's/^\(base\|lidar\)/--\1/' "$WORK/start_pose.txt") >&2
    fi
    echo "$out"
  else
    echo "$raw"
  fi
}

# --start 지정 > bag 폴더의 start_pose.txt(map.sh record 가 저장) > 기존 맵 원점
setup_start() {
  local spec="$1" line="" src_bag="${BAG%_recovered}"
  if [[ -n "$spec" ]]; then
    line="$(python3 "$SCRIPTS/map_start_pose.py" --resolve "$GRAPH" "$spec")" || die "출발 자세 오류: $spec"
  elif [[ ! -s "$WORK/start_pose.txt" && -s "$src_bag/start_pose.txt" ]]; then
    line="$(python3 "$SCRIPTS/map_start_pose.py" --resolve "$GRAPH" "$src_bag/start_pose.txt")"
  fi
  if [[ -n "$line" && "$line" != "$(cat "$WORK/start_pose.txt" 2>/dev/null)" ]]; then
    [[ -s "$WORK/align/traj_lidar.txt" ]] && { warn "출발 자세가 바뀌어 정렬부터 다시 만듭니다"; clear_from align; }
    echo "$line" > "$WORK/start_pose.txt"
  fi
  if [[ -s "$WORK/start_pose.txt" ]]; then
    echo "출발: $(cat "$WORK/start_pose.txt")  (${spec:-저장된 출발 자세})"
  else
    echo "출발: 기존 맵 원점 (다른 곳에서 출발했다면 --start 노드이름)"
  fi
}

step_align() {
  if [[ -s "$WORK/align/traj_lidar.txt" && -s "$WORK/align/keyframe_scans.npz" ]]; then
    ok "[4/10] 정렬 결과 있음 - 건너뜀"; return
  fi
  log "[4/10] 새 궤적을 기존 맵 좌표에 정렬 (약 30분)"
  run_logged align python3 "$SCRIPTS/map_align_bag.py" "$BAG" \
    "$(start_traj)" "$MAP_DIR/scans.pcd" "$WORK/align"
}

step_anchor() {
  if [[ -s "$WORK/align/anchors.txt" ]]; then ok "[5/10] 기준점 있음 - 건너뜀"; return; fi
  log "[5/10] 넓은 범위(±4 m) 기준점 탐색: 출발 위치 차이/반복 구조 대비 (약 5분)"
  run_logged anchor python3 "$SCRIPTS/map_anchor_search.py" "$WORK/align" \
    "$(start_traj)" "$MAP_DIR/scans.pcd" "$WORK/align/anchors.txt"
}

step_graph() {
  if [[ -s "$WORK/align/traj_opt.txt" ]]; then ok "[6/10] 최적화 궤적 있음 - 건너뜀"; return; fi
  log "[6/10] 궤적 최적화: GLIM 상대 이동 + 기준점 + 기존 맵 정합 + 재방문 정합 (약 20분)"
  local anchors=()
  if [[ "$(awk '!/^#/ && $11 > 0.5' "$WORK/align/anchors.txt" 2>/dev/null | wc -l)" -ge 10 ]]; then
    anchors=(--anchors "$WORK/align/anchors.txt")
  else
    warn "기준점이 10개 미만 - 기존 맵 정합만으로 최적화"
  fi
  run_logged graph python3 "$SCRIPTS/map_posegraph.py" "$WORK/align" \
    "$(start_traj)" "$WORK/align/traj_opt.txt" --rounds 3 --loop-every 3 \
    "${anchors[@]}"
}

step_densify() {
  if [[ -s "$WORK/align/new_aligned.pcd" ]]; then ok "[7/10] 정렬된 점군 있음 - 건너뜀"; return; fi
  log "[7/10] 최적화 궤적으로 점군 생성 (정면 ${FOV}°)"
  run_logged densify python3 "$SCRIPTS/glim_traj_densify.py" "$BAG" "$WORK/align" \
    "$WORK/align/new_aligned.pcd" --voxel 0.05 --fov-deg "$FOV" --traj traj_opt.txt
  echo "$FOV" > "$WORK/align/fov_deg.txt"
}

step_merge() {
  if [[ -s "$WORK/merged/scans.pcd" && -s "$WORK/merged/my_map.yaml" ]]; then
    ok "[8/10] 합본 있음 - 건너뜀"; return
  fi
  log "[8/10] 기존 맵에 합치기 + 2D 맵"
  mkdir -p "$WORK/merged"
  map_md5 > "$WORK/merged/base_map.md5"
  pcd_points "$MAP_DIR/scans.pcd" > "$WORK/merged/old_points.txt"
  run_logged merge python3 "$SCRIPTS/map_merge_aligned.py" "$MAP_DIR/scans.pcd" \
    "$WORK/align/new_aligned.pcd" "$WORK/align/traj_opt.txt" "$WORK/merged/scans.pcd" \
    --graph "$GRAPH" --keep-route-dist "${MAP_ADD_KEEP_ROUTE_DIST:-6.0}"
  run_logged map2d python3 "$SCRIPTS/pcd_to_2dmap.py" "$WORK/merged/scans.pcd" "$WORK/merged"
  log "눈 확인용 PLY 생성"
  python3 "$SCRIPTS/pcd_ply_convert.py" "$MAP_DIR/scans.pcd" "$WORK/view_old.ply" \
    --zmin -0.2 --zmax 2.0 --voxel 0.1 >/dev/null
  python3 "$SCRIPTS/pcd_ply_convert.py" "$WORK/merged/scans_added.pcd" "$WORK/view_added.ply" \
    --zmin -0.2 --zmax 2.0 --voxel 0.1 >/dev/null
  python3 "$SCRIPTS/pcd_ply_convert.py" "$WORK/merged/scans.pcd" "$WORK/view_merged.ply" \
    --zmin -0.2 --zmax 2.0 --voxel 0.1 >/dev/null
  if [[ "$(pcd_points "$WORK/merged/scans_removed.pcd")" -gt 0 ]]; then
    python3 "$SCRIPTS/pcd_ply_convert.py" "$WORK/merged/scans_removed.pcd" "$WORK/view_removed.ply" \
      --zmin -0.2 --zmax 2.0 --voxel 0.1 >/dev/null
  fi
}

step_validate() {
  if [[ -s "$WORK/validate.csv" ]]; then ok "[9/10] 검증 결과 있음 - 건너뜀"; return; fi
  log "[9/10] 기존 맵 vs 합친 맵 위치 매칭 비교"
  run_logged validate python3 "$SCRIPTS/map_validate.py" \
    "$WORK/align/keyframe_scans.npz" "$WORK/align/traj_opt.txt" "$GRAPH" \
    --map "old=$MAP_DIR/scans.pcd=$MAP_DIR/my_map.yaml" \
    --map "merged=$WORK/merged/scans.pcd=$WORK/merged/my_map.yaml" \
    --out "$WORK/validate.csv"
}

step_report() {
  log "[10/10] 판정"
  python3 "$SCRIPTS/map_add_report.py" "$WORK" "$MAP_DIR" "$GRAPH" || true
  print_next_after_report
}

print_next_after_report() {
  local verdict; verdict="$(cat "$WORK/verdict" 2>/dev/null || echo '?')"
  cat <<EOF

  ┌ 눈 확인 (적용 전 꼭) ───────────────────────────────────────────────────
  │ CloudCompare $WORK/view_merged.ply          ← 합친 결과만 (벽 두 겹 확인)
  │ CloudCompare $WORK/view_old.ply $WORK/view_added.ply $WORK/view_removed.ply
  │   (PLY: Apply, Global shift: No, 저장하지 않음)
  │   - added: 새로 넣은 점 / removed: 새 구역에서 지운 기존 점
  │   - 벽이 두 겹이 아닌지, 경로를 따라 띠 모양 잔상이 없는지
  │ eog $WORK/merged/my_map.pgm
  └──────────────────────────────────────────────────────────────────────────
EOF
  case "$verdict" in
    PASS) echo "  판정 PASS → 눈 확인 후: ./map_add.sh apply" ;;
    WARN) echo "  판정 WARN → WARN 항목 눈 확인 후: ./map_add.sh apply --accept-warn" ;;
    FAIL) echo "  판정 FAIL → 적용 금지. 보고서: $WORK/report.txt" ;;
  esac
}

cmd_build() {
  local bag="" from="" start=""
  FOV=180
  while [[ $# -gt 0 ]]; do
    case "$1" in
      --work) WORK="$2"; shift 2 ;;
      --from) from="$2"; shift 2 ;;
      --start) start="$2"; shift 2 ;;
      --fov)  FOV="$2"; shift 2 ;;
      -*)     die "알 수 없는 옵션: $1" ;;
      *)      bag="$1"; shift ;;
    esac
  done
  [[ -n "$bag" ]] || bag="$(state_get LAST_BAG)"
  [[ -n "$bag" ]] || die "bag 경로를 주세요: ./map_add.sh build ~/map_bags/map_날짜_시간"
  BAG="$(readlink -f "${bag/#\~/$HOME}")"
  [[ -d "$BAG" ]] || die "bag 폴더가 없습니다: $BAG"
  WORK="${WORK:-$WORK_ROOT/$(basename "${BAG%_recovered}")}"
  WORK="$(readlink -m "${WORK/#\~/$HOME}")"
  mkdir -p "$WORK"
  state_set LAST_WORK "$WORK"
  state_set LAST_BAG "$BAG"

  ros_source
  echo "bag : $BAG"
  echo "작업: $WORK"
  [[ -n "$from" ]] && { step_index "$from" >/dev/null; clear_from "$from"; warn "$from 단계부터 다시 만듭니다"; }
  setup_start "$start"
  if [[ -f "$WORK/align/fov_deg.txt" && "$(cat "$WORK/align/fov_deg.txt")" != "$FOV" ]]; then
    warn "이전 점군은 정면 $(cat "$WORK/align/fov_deg.txt")° 로 만들었습니다. --fov $FOV 로 다시 만들려면 --from densify"
  fi
  if [[ -s "$WORK/merged/base_map.md5" && "$(cat "$WORK/merged/base_map.md5")" != "$(map_md5)" ]]; then
    warn "합본을 만든 뒤 운영 맵이 바뀌었습니다 - 합치기부터 다시 만듭니다"
    clear_from merge
  fi

  step_bag
  step_crop
  step_glim
  step_align
  step_anchor
  step_graph
  step_densify
  step_merge
  step_validate
  step_report
}

cmd_report() {
  while [[ $# -gt 0 ]]; do
    case "$1" in --work) WORK="$2"; shift 2 ;; *) die "알 수 없는 옵션: $1" ;; esac
  done
  resolve_work
  ros_source
  step_report
}

# ----------------------------------------------------------------------------- apply / revert
cmd_apply() {
  local accept_warn=0
  while [[ $# -gt 0 ]]; do
    case "$1" in
      --work) WORK="$2"; shift 2 ;;
      --accept-warn) accept_warn=1; shift ;;
      *) die "알 수 없는 옵션: $1" ;;
    esac
  done
  resolve_work
  local verdict; verdict="$(cat "$WORK/verdict" 2>/dev/null || true)"
  case "$verdict" in
    PASS) ok "판정 PASS" ;;
    WARN) [[ "$accept_warn" -eq 1 ]] || die "판정 WARN - 눈 확인 후 ./map_add.sh apply --accept-warn" ;;
    FAIL) die "판정 FAIL - 적용할 수 없습니다 ($WORK/report.txt)" ;;
    *)    die "판정이 없습니다. 먼저 ./map_add.sh build" ;;
  esac
  local f
  for f in "${MAP_FILES[@]}"; do [[ -s "$WORK/merged/$f" ]] || die "$WORK/merged/$f 가 없습니다"; done
  [[ "$(cat "$WORK/merged/base_map.md5")" == "$(map_md5)" ]] \
    || die "합본을 만든 뒤 운영 맵이 바뀌었습니다. ./map_add.sh build 로 다시 합치세요"

  echo "적용: $WORK/merged → $MAP_DIR"
  echo "  점 수 $(pcd_points "$MAP_DIR/scans.pcd") → $(pcd_points "$WORK/merged/scans.pcd")"
  confirm "운영 맵에 적용할까요?" || die "취소"

  local backup="$MAPS/map_backup_$(date +%Y%m%d_%H%M%S)"
  mkdir -p "$backup"
  for f in "${MAP_FILES[@]}"; do cp -a "$MAP_DIR/$f" "$backup/$f"; done
  for f in "${MAP_FILES[@]}"; do cp -f "$WORK/merged/$f" "$MAP_DIR/$f"; done
  state_set APPLIED_BACKUP "$backup"
  state_set APPLIED_WORK "$WORK"
  state_set APPLIED_AT "$(date '+%F %T')"
  ok "적용 완료. 직전 맵 백업: $backup"
  echo "  기존 맵 좌표가 그대로라 위치 시드(~/.hero/last_pose.txt)와 목적지 그래프는 그대로 둡니다."
  if stack_running; then
    warn "운영 스택이 실행 중입니다. 맵은 시작할 때만 읽으므로 run_amr.sh 를 다시 켜야 적용됩니다."
  fi
  cat <<EOF

  다음:
    1) ./run_amr.sh 다시 실행 (로그의 'Raw map points' 가 $(pcd_points "$MAP_DIR/scans.pcd") 인지 확인)
    2) 다른 터미널: ./map_add.sh check   → 기존 경로 + 새 구역 주행 후 Ctrl+C
    3) 이상하면:    ./map_add.sh revert  → run_amr.sh 다시 실행
EOF
}

cmd_revert() {
  local backup; backup="$(state_get APPLIED_BACKUP)"
  [[ -n "$backup" && -d "$backup" ]] || die "되돌릴 apply 기록이 없습니다 (이전 백업은 ./map.sh revert 사용)"
  local f
  for f in "${MAP_FILES[@]}"; do [[ -s "$backup/$f" ]] || die "$backup/$f 가 없습니다"; done
  echo "되돌리기: $(basename "$backup") → $MAP_DIR  (적용: $(state_get APPLIED_AT))"
  confirm "되돌릴까요?" || die "취소"
  local keep="$MAPS/map_backup_$(date +%Y%m%d_%H%M%S)_reverted"
  mkdir -p "$keep"
  for f in "${MAP_FILES[@]}"; do cp -a "$MAP_DIR/$f" "$keep/$f"; done
  for f in "${MAP_FILES[@]}"; do cp -f "$backup/$f" "$MAP_DIR/$f"; done
  state_set APPLIED_BACKUP ""
  state_set REVERTED_AT "$(date '+%F %T')"
  ok "되돌림 완료 (되돌리기 전 맵 보관: $keep)"
  stack_running && warn "run_amr.sh 를 다시 켜야 되돌린 맵이 적용됩니다." || true
}

cmd_check() {
  local sec=0
  while [[ $# -gt 0 ]]; do
    case "$1" in --sec) sec="$2"; shift 2 ;; *) die "알 수 없는 옵션: $1" ;; esac
  done
  ros_source
  stack_running || warn "운영 스택이 보이지 않습니다. ./run_amr.sh 를 먼저 실행하세요."
  local work; work="$(state_get APPLIED_WORK)"
  local out="${work:-$WORK_ROOT}/field_check_$(date +%Y%m%d_%H%M%S).txt"
  local rc=0
  python3 "$SCRIPTS/map_add_check.py" --sec "$sec" --out "$out" || rc=$?
  echo "결과 저장: $out"
  if [[ "$rc" -eq 2 && -n "$(state_get APPLIED_BACKUP)" ]]; then
    warn "현장 판정 FAIL"
    if confirm "적용 전 맵으로 되돌릴까요?"; then cmd_revert; fi
  fi
}

cmd_status() {
  echo "운영 맵        : $MAP_DIR ($(pcd_points "$MAP_DIR/scans.pcd")점)"
  echo "마지막 bag     : $(state_get LAST_BAG)"
  local w; w="$(state_get LAST_WORK)"
  echo "마지막 작업    : ${w:-없음}"
  [[ -n "$w" ]] && echo "  판정         : $(cat "$w/verdict" 2>/dev/null || echo '아직 없음')"
  echo "마지막 적용    : $(state_get APPLIED_AT) $(state_get APPLIED_WORK)"
  echo "되돌리기 백업  : $(state_get APPLIED_BACKUP)"
}

WORK=""
case "${1:-}" in
  build)  shift; cmd_build "$@" ;;
  report) shift; cmd_report "$@" ;;
  apply)  shift; cmd_apply "$@" ;;
  check)  shift; cmd_check "$@" ;;
  revert) shift; cmd_revert "$@" ;;
  status) shift; cmd_status "$@" ;;
  *) usage; exit 1 ;;
esac
