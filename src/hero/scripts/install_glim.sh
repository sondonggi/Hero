#!/usr/bin/env bash
#
# GLIM (GPU LiDAR-IMU SLAM, koide3) 설치 스크립트
#   대상: Jetson Orin Nano Super / Ubuntu 22.04 / ROS2 Humble / CUDA 12.6
#
#   FAST-LIO2는 루프 클로저가 없어 대형 공간에서 드리프트가 누적됩니다.
#   GLIM은 GPU 가속 루프 클로저 SLAM으로, 더 일관된 글로벌 맵을 만듭니다.
#
# 사용법:
#   bash src/hero/scripts/install_glim.sh
#
# 주의:
#   - sudo 권한과 인터넷 연결이 필요합니다(로봇 온보드에서 실행).
#   - CUDA 버전이 12.6이 아니면 아래 GTSAM_PTS_PKG / GLIM_PKG 변수를 맞게 바꾸세요.
set -euo pipefail

CUDA_TAG="cuda12.6"                       # CUDA 12.2면 cuda12.2, 13.1이면 cuda13.1
GTSAM_PTS_PKG="libgtsam-points-${CUDA_TAG}-dev"
GLIM_PKG="ros-humble-glim-ros-${CUDA_TAG}"

echo "==> [1/4] PPA 등록 (koide3)"
sudo apt-get install -y curl gpg
curl -s https://koide3.github.io/ppa/setup_ppa.sh | sudo bash
sudo apt-get update

echo "==> [2/4] 공통 의존성 설치"
sudo apt-get install -y \
  libiridescence-dev \
  libboost-all-dev \
  libglfw3-dev \
  libmetis-dev

echo "==> [3/4] gtsam_points(CUDA) + GLIM(ROS2 Humble) 설치"
echo "    gtsam_points : ${GTSAM_PTS_PKG}"
echo "    glim_ros     : ${GLIM_PKG}"
sudo apt-get install -y "${GTSAM_PTS_PKG}"
sudo apt-get install -y "${GLIM_PKG}"

echo "==> [4/4] 공유 라이브러리 캐시 갱신"
sudo ldconfig

echo ""
echo "GLIM 설치 완료."
echo "다음 단계:"
echo "  1) 자동 루프 클로저(ScanContext)를 쓰려면 glim_ext를 빌드하세요:"
echo "       cd ~/amr_ws/src && git clone https://github.com/koide3/glim_ext"
echo "       cd ~/amr_ws && colcon build --packages-select glim_ext"
echo "  2) GLIM 설정 디렉토리 생성:"
echo "       bash src/hero/scripts/setup_glim_config.sh"
echo "  3) 매핑 실행:"
echo "       ros2 launch hero mapping_glim.launch.py"
