#!/usr/bin/env bash
set -euo pipefail

WORKSPACE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

source_if_exists() {
  local setup_file="$1"
  if [[ -f "$setup_file" ]]; then
    set +u
    source "$setup_file"
    set -u
  fi
}

source_if_exists /opt/ros/humble/setup.bash
source_if_exists "$WORKSPACE_DIR/install/setup.bash"

cleanup_stale_amr_processes() {
  if [[ "${HERO_SKIP_STALE_CLEANUP:-}" =~ ^(1|true|yes|on)$ ]]; then
    return
  fi

  local patterns=(
    "ros2 launch hero amr_bringup"
    "ros2 launch hero mapping.launch"
    "ros2 launch amr_hmi"
    "$WORKSPACE_DIR/install/amr_hmi/lib/amr_hmi/amr_hmi"
    "robot_state_publisher"
    "joint_state_publisher"
    "md_robot_node"
    "odom_publisher"
    "livox_ros_driver2_node"
    "fastlio_mapping"
    "pcd_relocalization_node"
    "pointcloud_to_laserscan_node"
    "front_obstacle_stop.py"
    "map_server"
    "lifecycle_manager"
    "controller_server"
    "smoother_server"
    "planner_server"
    "behavior_server"
    "bt_navigator"
    "waypoint_follower"
    "velocity_smoother"
    "navi.py"
    "vision_robot_bridge.py"
    "equipment_tcp_server.py"
    "apriltag_detect_v7_amr.py"
    "arm_io_node.py"
    "bell_call"
    "bell_driver"
    "call_manager"
    "$WORKSPACE_DIR/install/amr_io/lib/amr_io/status_light"
    "$WORKSPACE_DIR/install/amr_io/lib/amr_io/estop"
  )

  # pkill -f 는 실행 인자도 검색한다. 예를 들어
  #   ./run_amr.sh launch_status_light:=false
  # 에서 "status_light" 패턴으로 호출 스크립트 자신까지 종료할 수 있다.
  # 현재 셸과 모든 부모 PID는 보호하고 실제 노드 PID만 종료한다.
  local protected=" " pid pattern
  pid="$$"
  while [[ "$pid" =~ ^[0-9]+$ && "$pid" -gt 1 ]]; do
    protected+="$pid "
    pid="$(ps -o ppid= -p "$pid" 2>/dev/null | tr -d ' ' || true)"
  done

  kill_matches() {
    local signal="$1" match="$2" target
    while read -r target; do
      [[ "$target" =~ ^[0-9]+$ ]] || continue
      [[ "$protected" == *" $target "* ]] && continue
      kill "-$signal" "$target" 2>/dev/null || true
    done < <(pgrep -f -- "$match" 2>/dev/null || true)
  }

  for pattern in "${patterns[@]}"; do
    kill_matches TERM "$pattern"
  done
  sleep 1
  for pattern in "${patterns[@]}"; do
    kill_matches KILL "$pattern"
  done
}

configure_hmi_display() {
  if [[ -n "${DISPLAY:-}" || -n "${QT_QPA_PLATFORM:-}" ]]; then
    return
  fi

  local display_num="${HERO_VNC_DISPLAY:-2}"
  local geometry="${HERO_VNC_GEOMETRY:-1280x720}"
  local vnc_port=$((5900 + display_num))
  local robot_ip
  # 192.168.1.x is the lidar/IO LAN, unreachable for VNC clients; prefer Wi-Fi.
  robot_ip="$(hostname -I 2>/dev/null | tr ' ' '\n' | grep -E '^[0-9.]+$' | grep -v '^192\.168\.1\.' | head -1 || true)"
  robot_ip="${robot_ip:-$(hostname -I 2>/dev/null | awk '{print $1}')}"
  robot_ip="${robot_ip:-<robot-ip>}"

  if command -v vncserver >/dev/null 2>&1; then
    if ! vncserver -list 2>/dev/null | grep -q ":${display_num}"; then
      echo "DISPLAY is not set; starting VNC desktop :${display_num} for AMR HMI."
      echo "If this is the first VNC run, set a VNC password when prompted."
      if ! vncserver ":${display_num}" -geometry "${geometry}" -depth 24 -localhost no -xstartup /usr/bin/xterm; then
        echo "VNC desktop failed to start; falling back to Qt VNC on port 5900."
        export QT_QPA_PLATFORM="vnc:size=800x480"
        echo "Connect with a VNC client to ${robot_ip}:5900"
        return
      fi
    fi

    export DISPLAY=":${display_num}"
    echo "AMR HMI will open in VNC display ${DISPLAY}."
    echo "Connect with a VNC client to ${robot_ip}:${vnc_port}"
    return
  fi

  export QT_QPA_PLATFORM="vnc:size=800x480"
  echo "DISPLAY is not set and vncserver is not installed; using Qt VNC."
  echo "Connect with a VNC client to ${robot_ip}:5900"
}

apply_jetson_performance() {
  if [[ ! "${HERO_JETSON_PERF:-}" =~ ^(1|true|yes|on)$ ]]; then
    return
  fi
  local perf_script="$WORKSPACE_DIR/scripts/jetson_performance.sh"
  if [[ -x "$perf_script" ]]; then
    echo "Applying Jetson performance profile (HERO_JETSON_PERF=1)..."
    sudo -n "$perf_script" || echo "Could not apply Jetson performance profile (sudo failed); continuing."
  fi
}

# 부팅 직후 시계는 지난 종료 시각에서 시작하고, NTP 첫 동기화 때 몇 시간씩
# 한 번에 점프한다. 주행 스택이 뜬 뒤 점프하면 Livox 드라이버가 패킷(96점)
# 단위로 쪼개 보내고 FAST-LIO 가 발산해 위치 상실이 된다.
# 그래서 시계는 ROS 를 띄우기 전에만 맞추고, 운행 중에는 NTP 를 꺼 둔다.
# (sudo 없이 set-ntp 만 허용: /etc/sudoers.d/hero-timesync)
wait_for_time_sync() {
  local timeout="${HERO_TIME_SYNC_TIMEOUT:-30}"
  if [[ "$timeout" == "0" ]] || ! command -v timedatectl >/dev/null 2>&1; then
    return
  fi

  local can_toggle=0
  if sudo -n timedatectl set-ntp true 2>/dev/null; then
    can_toggle=1
  fi

  if [[ "$(timedatectl show -p NTPSynchronized --value 2>/dev/null)" != "yes" ]]; then
    echo "시스템 시계 동기화(NTP) 대기 중... (최대 ${timeout}초, 현재 $(date '+%F %T'))"
    local waited=0
    while (( waited < timeout )); do
      if [[ "$(timedatectl show -p NTPSynchronized --value 2>/dev/null)" == "yes" ]]; then
        echo "시계 동기화 완료: $(date '+%F %T') (${waited}초 대기)"
        break
      fi
      sleep 2
      waited=$((waited + 2))
    done
    if (( waited >= timeout )); then
      echo "WARNING: ${timeout}초 안에 시계 동기화가 안 됐습니다(인터넷 없음). 현재 시계로 시작합니다."
    fi
  fi

  if (( can_toggle )) && sudo -n timedatectl set-ntp false 2>/dev/null; then
    echo "운행 중 시계 점프 방지: NTP 자동 동기화 정지 (다음 run_amr.sh 실행 때 다시 맞춥니다)"
  else
    echo "WARNING: NTP 를 끌 수 없습니다(sudo 규칙 없음). 운행 중 시계가 점프하면 HMI 워치독이 스택을 재시작합니다."
  fi
}

# FastDDS 공유 메모리 전송에서 controller_server 의 /tf 구독만 멈춰 Nav2 가
# 출발하지 못한 사례가 있어 UDP 전용으로 띄운다. HERO_DDS_SHM=1 이면 기본값.
configure_dds_transport() {
  if command -v fastdds >/dev/null 2>&1; then
    fastdds shm clean >/dev/null 2>&1 || true
  fi
  if [[ "${HERO_DDS_SHM:-}" =~ ^(1|true|yes|on)$ ]]; then
    return
  fi
  local profile="$WORKSPACE_DIR/scripts/fastdds_udp.xml"
  if [[ -f "$profile" ]]; then
    export FASTRTPS_DEFAULT_PROFILES_FILE="$profile"
    if (( $(sysctl -n net.core.rmem_max 2>/dev/null || echo 0) < 8388608 )); then
      echo "WARNING: net.core.rmem_max 가 작아 라이다 점군이 UDP 에서 잘릴 수 있습니다 (/etc/sysctl.d/60-hero-dds.conf 확인)."
    fi
  fi
}

configure_hmi_display
apply_jetson_performance
wait_for_time_sync
cleanup_stale_amr_processes
configure_dds_transport

export AMR_WS="$WORKSPACE_DIR"
export HERO_HMI_AUTOSTART_NAV=1
export HERO_NAV_LAUNCH_ARGS="$*"

exec ros2 launch amr_hmi amr_hmi.launch.py
