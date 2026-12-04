#!/usr/bin/env bash
#
# GLIM 실행용 설정 디렉토리(~/glim_config) 생성 스크립트.
#
#   GLIM은 config_path 디렉토리에 모든 설정 파일(config.json, config_odometry*.json,
#   config_global_mapping*.json 등)이 있어야 동작합니다. 이 스크립트는
#     1) GLIM 설치본의 기본 설정 전체를 ~/glim_config 로 복사하고
#     2) hero 패키지의 MID-360 오버라이드(config_ros.json, config_sensors.json)를 덮어씁니다.
#
# 사용법:
#   bash src/hero/scripts/setup_glim_config.sh
set -euo pipefail

DEST="${GLIM_CONFIG_DIR:-$HOME/glim_config}"

# hero 패키지의 오버라이드 위치(소스 우선, 없으면 설치 share)
HERO_OVERRIDE=""
for cand in \
  "$(dirname "$(readlink -f "$0")")/../config/glim" \
  "$(ros2 pkg prefix hero 2>/dev/null)/share/hero/config/glim"; do
  if [ -d "$cand" ]; then HERO_OVERRIDE="$cand"; break; fi
done
if [ -z "$HERO_OVERRIDE" ]; then
  echo "ERROR: hero/config/glim 오버라이드 디렉토리를 찾을 수 없습니다." >&2
  exit 1
fi

# GLIM 기본 설정 디렉토리 탐색
GLIM_DEFAULT=""
for cand in \
  "$(ros2 pkg prefix glim 2>/dev/null)/share/glim/config" \
  "/opt/ros/humble/share/glim/config" \
  "/usr/share/glim/config" \
  "/usr/local/share/glim/config"; do
  if [ -d "$cand" ]; then GLIM_DEFAULT="$cand"; break; fi
done
if [ -z "$GLIM_DEFAULT" ]; then
  echo "ERROR: GLIM 기본 설정 디렉토리를 찾을 수 없습니다. GLIM이 설치되었나요?" >&2
  echo "       먼저 'bash src/hero/scripts/install_glim.sh' 를 실행하세요." >&2
  exit 1
fi

echo "==> GLIM 기본 설정 복사: $GLIM_DEFAULT -> $DEST"
mkdir -p "$DEST"
cp -rf "$GLIM_DEFAULT/." "$DEST/"

echo "==> HERO MID-360 오버라이드 적용: $HERO_OVERRIDE"
cp -f "$HERO_OVERRIDE/config_ros.json" "$DEST/config_ros.json"
cp -f "$HERO_OVERRIDE/config_sensors.json" "$DEST/config_sensors.json"

# Jetson(Tegra) 통합 GPU 는 gtsam_points 의 unified-memory prefetch(cudaMemPrefetchAsync)를
# 지원하지 않아 GPU 경로가 "cudaErrorNotSupported → GPU points/covs not allocated" 로 abort 됨.
# → odometry/sub_mapping/global_mapping 을 CPU 변형으로 강제 선택.
echo "==> Jetson 호환: GLIM 모듈을 CPU 경로로 전환 (config.json)"
sed -i \
  -e 's/"config_odometry_gpu.json"/"config_odometry_cpu.json"/' \
  -e 's/"config_sub_mapping_gpu.json"/"config_sub_mapping_cpu.json"/' \
  -e 's/"config_global_mapping_gpu.json"/"config_global_mapping_cpu.json"/' \
  "$DEST/config.json"

# 프레임드롭 완화: CPU 경로(VGICP)는 스레드 수에 민감. 이 보드는 6코어이므로
# 전처리/오도메트리 스레드를 2 -> 4 로 올려 10Hz 스캔을 놓치지 않게 함.
# (이전 매핑에서 ~3.4Hz 로 프레임이 드롭되어 맵 품질이 저하된 이력)
echo "==> 프레임드롭 완화: num_threads 2 -> 4 (preprocess/odometry)"
for f in config_preprocess.json config_odometry_cpu.json; do
  if [ -f "$DEST/$f" ]; then
    sed -i 's/"num_threads": 2/"num_threads": 4/' "$DEST/$f"
  fi
done

echo ""
echo "완료. GLIM 설정: $DEST"
echo "매핑 실행: ros2 launch hero mapping_glim.launch.py"
