#!/usr/bin/env bash
# GLIM 오프라인 매핑용 rosbag 녹화.
#
# 왜? GLIM CPU(VGICP)는 Jetson에서 실시간 10Hz를 못 따라가 LiDAR 프레임을
# 드롭 -> 희박/퇴화 맵이 됩니다. 그래서 "주행은 그냥 녹화만" 하고, 무거운
# GLIM 처리는 나중에 오프라인(glim_offline_map.sh)으로 돌립니다. 녹화는
# 가벼워 10Hz 전 프레임이 그대로 저장됩니다.
#
# 사용:
#   bash src/hero/scripts/record_map_bag.sh [출력_bag_이름]
#   (기본 이름: ~/map_bags/map_YYYYmmdd_HHMMSS)
#   주행 끝나면 Ctrl+C -> 드라이버/녹화 함께 종료.
set -euo pipefail

OUT="${1:-$HOME/map_bags/map_$(date +%Y%m%d_%H%M%S)}"
mkdir -p "$(dirname "$OUT")"

# Livox MID360 설정 파일 경로(설치된 share에서 해결)
LIVOX_PREFIX="$(ros2 pkg prefix livox_ros_driver2 2>/dev/null || true)"
LIVOX_CFG="${LIVOX_PREFIX}/share/livox_ros_driver2/config/MID360_config.json"
if [ ! -f "$LIVOX_CFG" ]; then
  echo "[ERR] MID360_config.json 을 못 찾음: $LIVOX_CFG"
  echo "      amr_ws/install/setup.bash 를 source 했는지 확인하세요."
  exit 1
fi

echo "==> Livox 드라이버(PointCloud2, xfer_format=0) 시작"
# 주의: 빈 문자열 파라미터(-p lvx_file_path:=)는 rcl CLI 파서가 거부하므로
# 넘기지 않습니다. data_src=0(라이브 라이다)에선 lvx_file_path 가 미사용입니다.
ros2 run livox_ros_driver2 livox_ros_driver2_node --ros-args \
  -r __node:=livox_lidar_publisher \
  -p xfer_format:=0 -p multi_topic:=0 -p data_src:=0 -p publish_freq:=10.0 \
  -p output_data_type:=0 -p frame_id:=mid360_link \
  -p user_config_path:="$LIVOX_CFG" \
  -p cmdline_input_bd_code:=livox0000000001 &
DRIVER_PID=$!

cleanup() {
  echo; echo "==> 종료: 드라이버 정리"
  kill "$DRIVER_PID" 2>/dev/null || true
  # livox_ros_driver2_node 는 SIGINT/SIGTERM 으로 종료되지 않을 때가 있다.
  for _ in 1 2 3 4 5 6; do
    kill -0 "$DRIVER_PID" 2>/dev/null || break
    sleep 0.5
  done
  kill -KILL "$DRIVER_PID" 2>/dev/null || true
  pkill -KILL -f livox_ros_driver2_node 2>/dev/null || true
  wait "$DRIVER_PID" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

echo "==> 토픽 대기(/livox/lidar, /livox/imu)..."
for i in $(seq 1 30); do
  if ros2 topic list 2>/dev/null | grep -q "/livox/lidar"; then break; fi
  sleep 0.5
done

echo "==> 녹화 시작: $OUT"
echo "    (주행 시작하세요. 끝나면 Ctrl+C)"
ros2 bag record -o "$OUT" /livox/lidar /livox/imu

echo "==> 녹화 완료: $OUT"
echo "    다음: bash src/hero/scripts/glim_offline_map.sh \"$OUT\""
