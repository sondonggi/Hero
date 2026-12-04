#!/usr/bin/env bash
# =============================================================================
# setup_mapping.sh — GLIM 매핑 환경 설치 (호기당 1회, setup_robot.sh 이후)
#
#   1. CUDA 12.6 toolkit (Jetson apt 저장소) + PATH 등록(~/.bashrc)
#   2. koide3 PPA 등록 (gtsam / gtsam_points / iridescence)
#   3. GLIM 소스 빌드 (src/hero/scripts/install_glim_from_source.sh)
#   4. ~/glim_config 생성 (src/hero/scripts/setup_glim_config.sh)
#   5. 검증
#
# 사용:
#   ./setup_mapping.sh             # 이미 된 단계는 건너뜀
#   ./setup_mapping.sh --rebuild   # GLIM 소스 빌드를 강제로 다시 수행
#
# sudo 비밀번호와 인터넷이 필요합니다. GLIM 빌드는 수십 분 걸립니다.
# 설치 후 매핑은 ./map.sh 를 사용하세요.
# =============================================================================
set -eo pipefail

WS="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
SCRIPTS="$WS/src/hero/scripts"
CUDA_VER="12.6"
CUDA_PKG="cuda-toolkit-${CUDA_VER//./-}"
CUDA_HOME_DIR="/usr/local/cuda-${CUDA_VER}"
GLIM_CONFIG_DIR="${GLIM_CONFIG_DIR:-$HOME/glim_config}"
REBUILD=0

usage() { awk 'NR>2 && /^# =====/ {exit} NR>2' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; }

while [[ $# -gt 0 ]]; do
  case "$1" in
    --rebuild) REBUILD=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "알 수 없는 옵션: $1" >&2; usage; exit 1 ;;
  esac
done

if [[ "$EUID" -eq 0 ]]; then
  echo "root 로 실행하지 마세요(일반 사용자로 실행, 필요한 곳만 sudo 사용)." >&2
  exit 1
fi

log()  { echo -e "\n\033[1;34m==> $*\033[0m"; }
ok()   { echo -e "  \033[1;32m[OK]\033[0m $*"; }
warn() { echo -e "  \033[1;33m[WARN]\033[0m $*"; }
fail() { echo -e "  \033[1;31m[FAIL]\033[0m $*"; }

ros_source() {
  set +u
  source /opt/ros/humble/setup.bash
  [[ -f "$WS/install/setup.bash" ]] && source "$WS/install/setup.bash"
}

glim_built() {
  [[ -f "$WS/install/glim_ros/lib/glim_ros/glim_rosbag" ]] || return 1
  local lib="$WS/install/glim/lib/libglim.so"
  [[ -f "$lib" ]] || return 1
  # apt(구 GTSAM) 바이너리와 섞이면 이 심볼이 undefined 로 남는다.
  ! nm -D "$lib" 2>/dev/null | grep -q 'U _ZTVN5gtsam28PreintegratedImuMeasurementsE'
}

[[ -f /opt/ros/humble/setup.bash ]] || { echo "ROS 2 Humble 이 없습니다. 먼저 ./setup_robot.sh 를 실행하세요." >&2; exit 1; }
for f in install_glim_from_source.sh setup_glim_config.sh glim_offline_map.sh record_map_bag.sh; do
  [[ -f "$SCRIPTS/$f" ]] || { echo "누락: $SCRIPTS/$f" >&2; exit 1; }
done

sudo -v

# -----------------------------------------------------------------------------
log "[1/5] CUDA ${CUDA_VER}"
if [[ -x "$CUDA_HOME_DIR/bin/nvcc" ]]; then
  ok "이미 설치됨: $("$CUDA_HOME_DIR/bin/nvcc" --version | tail -1)"
else
  sudo apt-get update || warn "apt update 경고(계속 진행)"
  sudo apt-get install -y "$CUDA_PKG"
fi
if ! grep -q '# ===== CUDA =====' "$HOME/.bashrc" 2>/dev/null; then
  cat >> "$HOME/.bashrc" <<'EOF'

# ===== CUDA =====
export PATH=/usr/local/cuda/bin${PATH:+:$PATH}
export LD_LIBRARY_PATH=/usr/local/cuda/lib64${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}
EOF
  ok "~/.bashrc 에 CUDA PATH 추가"
fi
export PATH="/usr/local/cuda/bin:$PATH"
export LD_LIBRARY_PATH="/usr/local/cuda/lib64${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export CUDACXX="$CUDA_HOME_DIR/bin/nvcc"

# -----------------------------------------------------------------------------
log "[2/5] koide3 PPA (gtsam / gtsam_points / iridescence)"
if ls /etc/apt/sources.list.d/ 2>/dev/null | grep -qi koide3; then
  ok "이미 등록됨"
else
  sudo apt-get install -y curl gpg
  curl -fsSL https://koide3.github.io/ppa/setup_ppa.sh | sudo bash
fi
sudo apt-get install -y python3-pil

# -----------------------------------------------------------------------------
log "[3/5] GLIM 소스 빌드"
if [[ "$REBUILD" -eq 0 ]] && glim_built; then
  ok "이미 빌드됨 (다시 빌드하려면 --rebuild)"
else
  (ros_source; export PATH CUDACXX LD_LIBRARY_PATH; bash "$SCRIPTS/install_glim_from_source.sh")
fi

# -----------------------------------------------------------------------------
log "[4/5] GLIM 설정 ($GLIM_CONFIG_DIR)"
if [[ -e "$GLIM_CONFIG_DIR" && ! -w "$GLIM_CONFIG_DIR" ]]; then
  sudo chown -R "$USER:$USER" "$GLIM_CONFIG_DIR"
fi
(ros_source; GLIM_CONFIG_DIR="$GLIM_CONFIG_DIR" bash "$SCRIPTS/setup_glim_config.sh")

# -----------------------------------------------------------------------------
log "[5/5] 검증"
errors=0
check() { local d="$1"; shift; if "$@" >/dev/null 2>&1; then ok "$d"; else fail "$d"; errors=$((errors+1)); fi; }
check "CUDA ${CUDA_VER} (nvcc)"           test -x "$CUDA_HOME_DIR/bin/nvcc"
check "GLIM 빌드 (glim_rosbag, ABI OK)"   glim_built
check "glim_ros 패키지 인식"              bash -c "set +u; source /opt/ros/humble/setup.bash; source '$WS/install/setup.bash'; ros2 pkg prefix glim_ros"
check "GLIM 설정 config.json"             test -f "$GLIM_CONFIG_DIR/config.json"
check "Jetson CPU 경로 설정"              grep -q config_odometry_cpu.json "$GLIM_CONFIG_DIR/config.json"
check "Python PIL / rosbag2_py"           bash -c "set +u; source /opt/ros/humble/setup.bash; python3 -c 'import PIL, rosbag2_py'"

echo
if [[ "$errors" -eq 0 ]]; then
  echo -e "\033[1;32m매핑 환경 준비 완료.\033[0m 새 터미널을 열거나 'source ~/.bashrc' 후:"
  echo "  ./map.sh record   → ./map.sh build   → ./map.sh apply"
else
  echo -e "\033[1;31m${errors}개 항목 실패.\033[0m 위 로그를 확인하세요."
  exit 1
fi
