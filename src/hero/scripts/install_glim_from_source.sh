#!/usr/bin/env bash
#
# GLIM 소스 빌드 스크립트 (PPA 버전 스큐 우회).
#
#   문제: koide3 PPA의 glim 바이너리는 옛 GTSAM(4.2a9, 비템플릿)으로 빌드돼 있는데,
#         설치된 gtsam은 4.3a1(신, 템플릿)이라 런타임 심볼 충돌:
#           libglim.so: undefined symbol: _ZTVN5gtsam28PreintegratedImuMeasurementsE
#
#   해결: apt 의 gtsam(4.3a1) + gtsam_points(1.2.1) 는 그대로 두고,
#         glim / glim_ros / glim_ext 만 "현재 헤더"로 소스 빌드해 ABI를 맞춘다.
#         소스 빌드본은 amr_ws/install 오버레이로 apt glim(/opt/ros)을 가린다.
#
#   버전 조합:
#     - glim v1.2.1 태그 : 옛 gtsam(비템플릿 ImuFactor)용 → gtsam 4.3a1 과 빌드 불가.
#     - glim master      : gtsam 4.3a1(템플릿 ImuFactor)과 호환. apt gtsam_points 1.2.2 와
#                          어긋나는 두 곳만 아래에서 소스 패치한다.
#                          1) sub_mapping.cpp 의 4-인자 merge_frames()
#                             → 3-인자 + random_sampling (1.2.1 호환, 1.2.2 에도 안전)
#                          2) odometry_estimation_gpu.cpp 의 frames.has_index()
#                             → size()/inner_size() 범위 검사 (has_index 는 1.2.2 이후 API)
#     => master 사용 + 최소 패치가 가장 가볍고 확실(gtsam_points 소스 빌드 불필요).
#
# 사용법:
#   bash src/hero/scripts/install_glim_from_source.sh
#
# 주의: Jetson Orin Nano + CUDA 빌드라 수십 분 걸릴 수 있습니다.
#
# set -u(nounset)는 쓰지 않습니다: ROS setup.bash 가 미설정 변수
# (AMENT_TRACE_SETUP_FILES 등)를 참조해 set -u 면 거기서 죽습니다.
set -eo pipefail

WS="$(cd "$(dirname "$(readlink -f "$0")")/../../.." && pwd)"

echo "==> [1/5] 소스 빌드 의존성 설치 (sudo)"
sudo apt-get update
sudo apt-get install -y \
  libomp-dev libboost-all-dev libmetis-dev \
  libfmt-dev libspdlog-dev libglm-dev libglfw3-dev libpng-dev libjpeg-dev \
  libiridescence-dev libgtsam-notbb-dev libgtsam-points-cuda12.6-dev

echo "==> [2/5] glim / glim_ros2 / glim_ext 소스 준비 (master)"
cd "$WS/src"
[ -d glim ]      || git clone https://github.com/koide3/glim
[ -d glim_ros2 ] || git clone https://github.com/koide3/glim_ros2
[ -d glim_ext ]  || git clone https://github.com/koide3/glim_ext
# gtsam 4.3a1(템플릿 ImuFactor)과 호환되는 master 사용.
git -C glim      checkout -q master || true
git -C glim_ros2 checkout -q master || true

# MID-360 매핑은 카메라를 쓰지 않는다. ament_auto_find_build_dependencies()는
# BUILD_WITH_CV_BRIDGE=OFF보다 먼저 package.xml의 cv_bridge/image_transport를
# 찾아 JetPack OpenCV(개발 파일만 있고 런타임 .so 누락)에서 실패하므로 제거한다.
GLIM_ROS_PACKAGE="$WS/src/glim_ros2/package.xml"
python3 - "$GLIM_ROS_PACKAGE" <<'PYEOF'
import re
import sys

p = sys.argv[1]
s = open(p).read()
s = re.sub(r'\s*<depend>(cv_bridge|image_transport)</depend>', '', s)
open(p, 'w').write(s)
PYEOF

# --- 패치: 4-인자 merge_frames() → 3-인자 + random_sampling (apt gtsam_points 1.2.1 호환) ---
SUBMAP="$WS/src/glim/src/glim/mapping/sub_mapping.cpp"
if grep -q 'merge_frames(poses_to_merge, keyframes_to_merge, params.submap_downsample_resolution, params.submap_target_num_points)' "$SUBMAP"; then
  echo "    - sub_mapping.cpp merge_frames 패치 적용"
  # <random> 헤더 보강(없으면 추가)
  grep -q '#include <random>' "$SUBMAP" || \
    sed -i '0,/#include <gtsam_points\/config.hpp>/s//#include <random>\n\n#include <gtsam_points\/config.hpp>/' "$SUBMAP"
  python3 - "$SUBMAP" <<'PYEOF'
import sys
p = sys.argv[1]
s = open(p).read()
old = "    submap->frame = gtsam_points::merge_frames(poses_to_merge, keyframes_to_merge, params.submap_downsample_resolution, params.submap_target_num_points);"
new = ("    submap->frame = gtsam_points::merge_frames(poses_to_merge, keyframes_to_merge, params.submap_downsample_resolution);\n"
       "    if (params.submap_target_num_points > 0 && submap->frame->size() > static_cast<size_t>(params.submap_target_num_points)) {\n"
       "      std::mt19937 mt(submap->frame->size() * 4312 + 643145);\n"
       "      submap->frame = gtsam_points::random_sampling(submap->frame, static_cast<double>(params.submap_target_num_points) / submap->frame->size(), mt);\n"
       "    }")
assert old in s, "merge_frames 패치 대상 라인을 찾지 못함"
open(p, "w").write(s.replace(old, new))
PYEOF
else
  echo "    - sub_mapping.cpp 이미 패치됨(또는 대상 없음) → 건너뜀"
fi

# --- 패치: has_index() → 1.2.2 public API (size / inner_size) ---
# upstream has_index(index): index 가 [total_size - data.size(), total_size) 안에 있는지.
# 설치된 헤더에는 메서드가 없고, size()==total_size, inner_size()==data.size() 는 있다.
ODOM_GPU="$WS/src/glim/src/glim/odometry/odometry_estimation_gpu.cpp"
if grep -q 'frames.has_index(target)' "$ODOM_GPU"; then
  echo "    - odometry_estimation_gpu.cpp has_index 패치 적용"
  python3 - "$ODOM_GPU" <<'PYEOF'
import sys
p = sys.argv[1]
s = open(p).read()
old = "    if (target < 0 || !frames.has_index(target)) {"
new = ("    // gtsam_points<=1.2.2 IndexedSlidingWindow has no has_index.\n"
       "    if (target < 0 || static_cast<size_t>(target) < frames.size() - frames.inner_size() || static_cast<size_t>(target) >= frames.size()) {")
assert old in s, "has_index 패치 대상 라인을 찾지 못함"
open(p, "w").write(s.replace(old, new, 1))
PYEOF
else
  echo "    - odometry_estimation_gpu.cpp 이미 패치됨(또는 대상 없음) → 건너뜀"
fi

# glim_ext: 자동 루프 클로저(ScanContext)용 thirdparty 서브모듈 초기화.
# 전체 --recursive 는 일부 모듈(FAST_LIO 등)이 SSH URL 이라 실패하므로 scancontext 만 받음.
echo "    - glim_ext ScanContext 서브모듈 초기화"
git -C glim_ext submodule update --init --force \
  modules/mapping/scan_context_loop_detector/thirdparty/scancontext 2>/dev/null || \
  echo "      (서브모듈 초기화 실패 → glim_ext 의 ScanContext 는 비활성, global_mapping 자체 루프만 사용)"

echo "==> [3/5] 충돌 방지: apt glim 바이너리 제거 (gtsam/gtsam_points 는 유지)"
# /opt/ros 의 apt glim 을 지워 소스 빌드본만 남도록.
sudo apt-get remove -y ros-humble-glim-ros-cuda12.6 ros-humble-glim-ros 2>/dev/null || true

echo "==> [4/5] colcon 빌드 (glim, glim_ros) — 핵심"
cd "$WS"
source /opt/ros/humble/setup.bash
colcon build --packages-select glim glim_ros \
  --cmake-args -DBUILD_WITH_CUDA=ON -DBUILD_WITH_VIEWER=ON -DBUILD_WITH_MARCH_NATIVE=OFF \
               -DBUILD_WITH_OPENCV=OFF -DBUILD_WITH_CV_BRIDGE=OFF
# OpenCV OFF: 카메라 미사용. JetPack libopencv-dev(4.8) 는 런타임 없이 설치돼
# CMake 설정이 깨져 있고, ROS cv_bridge(4.5) 와 섞이는 것도 피한다.

echo "==> [4b/5] glim_ext 건너뜀"
# 오프라인 매핑은 config_ros.json에서 extension_modules를 비우고 GLIM 자체의
# implicit loop closure를 사용한다. glim_ext 예제는 OpenCV를 강제 요구해
# JetPack OpenCV와 충돌하므로 설치하지 않는다.

echo "==> [5/5] 라이브러리 캐시 갱신"
sudo ldconfig

echo ""
echo "소스 빌드 완료. 새 터미널(또는 source ~/.bashrc) 후 검증:"
echo "  nm -D \$(ros2 pkg prefix glim)/lib/libglim.so | grep -c 'U _ZTVN5gtsam28PreintegratedImuMeasurementsE'"
echo "  # 0 이면 OK"
echo "  ros2 launch hero mapping_glim.launch.py"
