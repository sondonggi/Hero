#!/usr/bin/env bash
# rosbag -> GLIM 오프라인 처리 -> QA -> scans.pcd / 2D맵 변환 (원커맨드).
#
# glim_rosbag 은 odometry 가 밀리면 자동으로 throttle/대기하므로 CPU 가
# 느려도 "프레임을 드롭하지 않습니다". 따라서 실시간 GLIM 과 달리 복잡한
# 맵도 모든 프레임을 통합해 조밀/완전하게 만듭니다.
#
# 사용:
#   bash src/hero/scripts/glim_offline_map.sh <bag_경로> [출력_pcd]
#   기본 출력: src/hero/maps/map/scans.pcd
#
# 환경변수(선택):
#   GLIM_CONFIG (기본 ~/glim_config), GLIM_DUMP(기본 출력 PCD 옆 glim_dump)
#   MIN_SUBMAPS / MIN_PATH / MIN_POINTS : QA 합격 기준(공간 크기에 맞게)
set -euo pipefail

BAG="${1:?사용: glim_offline_map.sh <bag_경로> [출력_pcd]}"
WS="$(cd "$(dirname "$(readlink -f "$0")")/../../.." && pwd)"
OUT_PCD="${2:-$WS/src/hero/maps/map/scans.pcd}"
CONFIG="${GLIM_CONFIG:-$HOME/glim_config}"
# 궤적(traj_lidar.txt)은 경로 위 점 삭제에 필요하므로, 출력 PCD 옆에 남긴다.
# /tmp 에만 두면 재부팅 후 map_clear_path 가 실패한다.
OUT_DIR="$(dirname "$OUT_PCD")"
DUMP="${GLIM_DUMP:-$OUT_DIR/glim_dump}"
VOXEL="${VOXEL:-0.05}"
# 최종 맵은 GLIM 서브맵 덤프가 아니라 'GLIM 최적궤적 + bag 원본스캔 누적(densify)'
# 으로 만든다(아래 [4/5]). 따라서 QA 의 점수 기준은 서브맵이 아니라 '궤적 품질'
# (경로 길이/포즈 수/프레임율)을 본다. 서브맵 점수는 의미 없으므로 낮게 둔다.
MIN_SUBMAPS="${MIN_SUBMAPS:-1}"
MIN_PATH="${MIN_PATH:-10}"
MIN_POINTS="${MIN_POINTS:-1000}"
# densify 결과(최종 맵)가 이 점수 미만이면 실패 처리(희박맵 차단).
MIN_MAP_POINTS="${MIN_MAP_POINTS:-100000}"

SCRIPTS="$WS/src/hero/scripts"

echo "==> [1/5] 고밀도 매핑 config 준비 (실시간 경량 프리셋 -> 매핑용 고밀도)"
# ~/glim_config 는 odometry 속도용 경량값(downsample 1.0m 등)이라 맵이 텅 빔.
# GLIM 은 우리 시스템에서 '매핑 전용'이므로 오프라인은 고밀도로 덮어쓴다.
# root 소유 ~/glim_config 를 건드리지 않으려고 /tmp 에 사본을 만들어 override.
MAP_CFG="/tmp/glim_map_config_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$MAP_CFG"
cp -rf "$CONFIG/." "$MAP_CFG/"
OVR="$WS/src/hero/config/glim/mapping"
if [ -d "$OVR" ]; then
  cp -f "$OVR/"config_*.json "$MAP_CFG/"
  echo "    고밀도 override 적용: $OVR -> $MAP_CFG"
else
  echo "    [경고] 고밀도 override 디렉토리 없음($OVR) — 경량 기본값으로 진행(맵 희박할 수 있음)"
fi

# 확장모듈 비활성화(오프라인): librviz_viewer(헤드리스 불필요) +
# libscan_context_loop_detector(복잡/긴 데이터에서 최종 최적화 중 SEGFAULT 유발 확인됨).
# 루프클로징은 global_mapping 의 기하학적 implicit closure(겹치는 서브맵 factor)로 유지됨.
python3 - "$MAP_CFG/config_ros.json" <<'PY'
import re, sys
p = sys.argv[1]
s = open(p).read()
s = re.sub(r'"extension_modules"\s*:\s*\[[^\]]*\]', '"extension_modules": []', s)
open(p, 'w').write(s)
PY
echo "    확장모듈 비활성화(scan_context 세그폴트 회피, implicit loop closure 사용)"

# Livox 점별 시각은 FLOAT64 절대 나노초. GLIM 자동 판별은 값이 1e16 보다 클 때만 나노초로 보므로,
# 시계가 1970년으로 초기화된 채 녹화한 bag(값 ~1e11)은 초로 읽혀 'waiting for IMU data' 에 멈춘다.
python3 - "$MAP_CFG/config_sensors.json" <<'PY'
import json, sys
p = sys.argv[1]
d = json.load(open(p))
d['sensors'].update({'autoconf_perpoint_times': False, 'perpoint_relative_time': False,
                     'perpoint_time_scale': 1e-9})
json.dump(d, open(p, 'w'), indent=2, ensure_ascii=False)
PY
echo "    점별 시각: Livox 절대 나노초로 고정"

echo "==> [2/5] GLIM 오프라인 처리 (프레임 무손실)"
echo "    bag=$BAG  config=$MAP_CFG  dump=$DUMP"
mkdir -p "$DUMP"
ros2 run glim_ros glim_rosbag "$BAG" --ros-args \
  -p config_path:="$MAP_CFG" \
  -p dump_path:="$DUMP" \
  -p auto_quit:=true
cp -f "$DUMP/traj_lidar.txt" "$OUT_DIR/traj_lidar.txt"
echo "    궤적 저장: $OUT_DIR/traj_lidar.txt"

echo "==> [3/5] QA 검사 (궤적 품질 — 경로/포즈/프레임율)"
if ! python3 "$SCRIPTS/check_glim_map.py" "$DUMP" \
      --min-submaps "$MIN_SUBMAPS" --min-path "$MIN_PATH" --min-points "$MIN_POINTS"; then
  echo "[STOP] QA 불합격 — 궤적이 불량합니다. 재녹화/재처리 하세요."
  echo "       (덤프는 $DUMP 에 남겨둠, 탑다운 PNG로 원인 확인 가능)"
  exit 1
fi

echo "==> [4/5] 고밀도 맵 생성 (GLIM 최적궤적 + bag 원본스캔 deskew 누적) -> $OUT_PCD"
# GLIM 서브맵 덤프는 좁은 실내에서 너무 희박(서브맵 1개·수천점)하므로,
# 정확한 GLIM 궤적에 bag 의 원본 조밀스캔(~2만점/프레임)을 다시 누적한다.
python3 "$SCRIPTS/glim_traj_densify.py" "$BAG" "$DUMP" "$OUT_PCD" --voxel "$VOXEL"

# 최종 맵 밀도 검증
MAP_PTS=$(python3 - "$OUT_PCD" <<'PY'
import sys
with open(sys.argv[1],'rb') as f:
    for line in f:
        if line.startswith(b'POINTS'):
            print(int(line.split()[1])); break
PY
)
echo "    최종 맵 점 수: ${MAP_PTS}"
if [ "${MAP_PTS:-0}" -lt "$MIN_MAP_POINTS" ]; then
  echo "[STOP] 최종 맵이 너무 희박(${MAP_PTS} < ${MIN_MAP_POINTS}). 채택하지 않습니다."
  exit 1
fi

echo "==> [5/5] 2D 맵(Nav2) 재생성"
python3 "$SCRIPTS/pcd_to_2dmap.py" "$OUT_PCD" "$(dirname "$OUT_PCD")"

echo "==> 완료. 시스템 재시작 후 초기위치 지정하고 검증하세요."
