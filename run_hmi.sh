#!/usr/bin/env bash
set -euo pipefail

WORKSPACE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

source_if_exists() {
  local setup_file="$1"
  if [[ -f "$setup_file" ]]; then
    set +u
    # shellcheck disable=SC1090
    source "$setup_file"
    set -u
  fi
}

source_if_exists /opt/ros/humble/setup.bash
source_if_exists "$WORKSPACE_DIR/install/setup.bash"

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

configure_hmi_display

export AMR_WS="$WORKSPACE_DIR"

exec ros2 launch amr_hmi amr_hmi.launch.py "$@"
