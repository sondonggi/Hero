#!/usr/bin/env bash
# =============================================================================
# AMR robot bootstrap: take a freshly-copied amr_ws on a new robot (Jetson,
# Ubuntu 22.04) from "source folder" to "./run_amr.sh works" in one run.
#
# Steps:
#   0. Preflight   : workspace files intact (not zero-filled by a bad copy)
#   1. ROS 2       : install ROS 2 Humble if missing; ROS + workspace + aliases
#                    (md, tele, amr, cw, cb) in ~/.bashrc
#   2. Deps        : apt + rosdep dependencies (dead apt repos are disabled)
#   3. Livox-SDK2  : pinned version with Mid-360S support, to /usr/local
#   4. Serial      : /dev/ttymotor udev rule + dialout group, remove brltty
#   5. Network     : host NIC 192.168.1.5/24; lidar found by Livox discovery
#                    (IP + model), IP written to MID360_config.json
#   6. Build       : wipe build/install copied from another robot, colcon build
#   7. Launcher    : desktop icon for run_amr.sh
#   8. Verify      : PASS/WARN/FAIL checklist, then motor-direction test steps
#
# Needs internet and the robot hardware connected (motor controller USB,
# lidar LAN + power). Reboot once afterwards so the dialout group applies.
#
# Usage:
#   ./setup_robot.sh [options]
#
# Options:
#   --motor-serial <SERIAL>  USB serial of the motor controller's FTDI adapter
#                            (for the /dev/ttymotor udev rule). Auto-detected
#                            when exactly one FTDI 0403:6001 device is present.
#   --lidar-ip <IP>          Lidar IP (default: Livox discovery, then ping scan
#                            of 192.168.1.100-199). Factory IP is 192.168.1.1XX,
#                            XX = last 2 digits of the lidar S/N.
#   --lidar-iface <IFACE>    Wired NIC connected to the lidar (default: auto).
#   --with-glim              Also run ./setup_mapping.sh (CUDA 12.6 + GLIM
#                            for ./map.sh mapping; ~1 h, off by default).
#   --skip-ros               Skip ROS 2 Humble installation.
#   --skip-deps              Skip apt + rosdep dependency installation.
#   --skip-sdk               Skip Livox-SDK2 clone/build/install.
#   --skip-udev              Skip udev rule + dialout group.
#   --skip-net               Skip host NIC / lidar IP configuration.
#   --skip-build             Skip the final colcon build.
#   --clean                  Always wipe build/ install/ log/ before building.
#   -h, --help               Show this help.
#
# Safe to re-run: every step is idempotent.
# =============================================================================
set -eo pipefail

WORKSPACE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROS_DISTRO="${ROS_DISTRO:-humble}"
LIVOX_SDK_REPO="https://github.com/Livox-SDK/Livox-SDK2.git"
LIVOX_SDK_DIR="${LIVOX_SDK_DIR:-$HOME/Livox-SDK2}"
# v1.3.1+ is required for Mid-360S (device type 35); MID360_config.json carries
# both "MID360" and "Mid360s" sections so either lidar model works.
LIVOX_SDK_REF="${LIVOX_SDK_REF:-v1.3.1}"
LIVOX_CONFIG="$WORKSPACE_DIR/src/livox_ros_driver2/config/MID360_config.json"
HOST_IP="192.168.1.5"
STATUS_LIGHT_IP="192.168.1.31"

MOTOR_SERIAL=""
LIDAR_IP=""
LIDAR_IFACE=""
WITH_GLIM=0
SKIP_ROS=0
SKIP_DEPS=0
SKIP_SDK=0
SKIP_UDEV=0
SKIP_NET=0
SKIP_BUILD=0
FORCE_CLEAN=0

log()  { printf '\033[1;32m[setup]\033[0m %s\n' "$*"; }
warn() { printf '\033[1;33m[warn]\033[0m %s\n' "$*"; }
err()  { printf '\033[1;31m[error]\033[0m %s\n' "$*" >&2; }

usage() { awk 'NR>2 && /^# =====/ {exit} NR>2' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; }

# apt-get update fails hard on a single dead repo (e.g. JetPack r36.x ships a
# jetson/fpeg entry that 404s). Comment such repos out and retry.
apt_update() {
  local out
  if out="$(sudo apt-get update 2>&1)"; then
    printf '%s\n' "$out"; return 0
  fi
  printf '%s\n' "$out"
  local url
  while read -r url; do
    [[ -n "$url" ]] || continue
    warn "Disabling apt repository without a Release file: $url"
    sudo sed -i "\|^deb .*${url}|s|^|# disabled by setup_robot.sh: |" \
      /etc/apt/sources.list /etc/apt/sources.list.d/*.list
  done < <(sed -nE "s/.*The repository '([^ ]+) .*' does not have a Release file.*/\1/p" <<<"$out" | sort -u)
  sudo apt-get update || warn "apt-get update still reports errors; continuing."
}

# Livox-SDK2 reads one config section per device type (parse_cfg_file.cpp).
lidar_config_has_section() {  # lidar_config_has_section <dev_type>
  python3 - "$LIVOX_CONFIG" "$1" <<'PY'
import json, sys
sections = {9: "MID360", 10: "HAP", 35: "Mid360s", 40: "Avia2", 41: "Mid360l"}
cfg = json.load(open(sys.argv[1]))
sys.exit(0 if sections.get(int(sys.argv[2])) in cfg else 1)
PY
}

# ROS setup files reference unset variables, so never source them under set -u.
source_ros() {
  # shellcheck disable=SC1090
  source "/opt/ros/${ROS_DISTRO}/setup.bash"
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --motor-serial) MOTOR_SERIAL="${2:-}"; shift 2 ;;
    --lidar-ip)     LIDAR_IP="${2:-}"; shift 2 ;;
    --lidar-iface)  LIDAR_IFACE="${2:-}"; shift 2 ;;
    --with-glim)    WITH_GLIM=1; shift ;;
    --skip-ros)     SKIP_ROS=1; shift ;;
    --skip-deps)    SKIP_DEPS=1; shift ;;
    --skip-sdk)     SKIP_SDK=1; shift ;;
    --skip-udev)    SKIP_UDEV=1; shift ;;
    --skip-net)     SKIP_NET=1; shift ;;
    --skip-build)   SKIP_BUILD=1; shift ;;
    --clean)        FORCE_CLEAN=1; shift ;;
    -h|--help)      usage; exit 0 ;;
    *) err "Unknown option: $1"; usage; exit 1 ;;
  esac
done

if [[ "$(id -u)" -eq 0 ]]; then
  err "Run as the robot user (not root / not with sudo); the script calls sudo itself."
  exit 1
fi

# ---------------------------------------------------------------------------
# 0. Preflight: a bad USB copy leaves files with the right size but all-zero
#    contents. Catch that before spending an hour installing.
# ---------------------------------------------------------------------------
log "Checking workspace files ..."
required_files=(
  run_amr.sh
  run_hmi.sh
  scripts/99-amr-tty.rules
  scripts/livox_discover.py
  src/hero/package.xml
  src/hero/launch/hrs_robot.launch.py
  src/hero/maps/map/scans.pcd
  src/hero/maps/map/my_map.yaml
  src/amr_hmi/amr_hmi/main.py
  "$LIVOX_CONFIG"
)
preflight_fail=0
for f in "${required_files[@]}"; do
  p="$f"; [[ "$p" = /* ]] || p="$WORKSPACE_DIR/$f"
  if [[ ! -s "$p" ]]; then
    err "Missing or empty: $p"; preflight_fail=1
  elif ! head -c 4096 "$p" | tr -d '\0' | grep -q .; then
    err "Corrupted (all zero bytes): $p"; preflight_fail=1
  fi
done
if [[ "$preflight_fail" -ne 0 ]]; then
  err "Re-copy the workspace from a working robot, then re-run."
  exit 1
fi
chmod +x "$WORKSPACE_DIR"/run_amr.sh "$WORKSPACE_DIR"/run_hmi.sh \
  "$WORKSPACE_DIR"/map.sh "$WORKSPACE_DIR"/setup_mapping.sh \
  "$WORKSPACE_DIR"/scripts/*.sh "$WORKSPACE_DIR"/scripts/*.py 2>/dev/null || true

# ---------------------------------------------------------------------------
# 1. ROS 2 Humble.
# ---------------------------------------------------------------------------
if [[ ! -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]]; then
  if [[ "$SKIP_ROS" -eq 1 ]]; then
    err "ROS 2 '${ROS_DISTRO}' not found and --skip-ros given."
    exit 1
  fi
  log "Installing ROS 2 ${ROS_DISTRO} ..."
  apt_update
  sudo apt-get install -y software-properties-common curl gnupg lsb-release locales
  sudo locale-gen en_US en_US.UTF-8
  sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
  sudo add-apt-repository -y universe
  sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
    -o /usr/share/keyrings/ros-archive-keyring.gpg
  echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo "$UBUNTU_CODENAME") main" \
    | sudo tee /etc/apt/sources.list.d/ros2.list >/dev/null
  apt_update
  sudo apt-get install -y "ros-${ROS_DISTRO}-desktop"
  log "ROS 2 ${ROS_DISTRO} installed."
else
  log "ROS 2 ${ROS_DISTRO} already installed."
fi
source_ros

if ! grep -q "/opt/ros/${ROS_DISTRO}/setup.bash" "$HOME/.bashrc" 2>/dev/null; then
  echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> "$HOME/.bashrc"
  log "Added ROS setup to ~/.bashrc."
fi

if ! grep -q "^# ===== AMR (amr_ws) =====" "$HOME/.bashrc" 2>/dev/null; then
  cat >> "$HOME/.bashrc" <<EOF

# ===== AMR (amr_ws) =====
[ -f $WORKSPACE_DIR/install/setup.bash ] && source $WORKSPACE_DIR/install/setup.bash
export AMR_WS=$WORKSPACE_DIR
export TURTLEBOT3_MODEL=burger   # tele 선속도 상한은 scripts/teleop_keyboard.py 에서 1.0 m/s

alias md='ros2 launch md md_robot_node.launch.xml'           # 모터 드라이버만 실행 (/cmd_vel 수신)
alias tele='python3 ~/amr_ws/src/hero/scripts/teleop_keyboard.py'  # 키보드 조종, 선속도 최대 1.0 m/s
alias amr='cd $WORKSPACE_DIR && ./run_amr.sh'
alias cw='cd $WORKSPACE_DIR'
alias cb='cd $WORKSPACE_DIR && colcon build --symlink-install --packages-skip glim glim_ext glim_ros && source install/setup.bash'
EOF
  log "Added AMR workspace setup + aliases (md, tele, amr, cw, cb) to ~/.bashrc."
fi

# ---------------------------------------------------------------------------
# 2. System + ROS package dependencies.
# ---------------------------------------------------------------------------
if [[ "$SKIP_DEPS" -eq 0 ]]; then
  log "Installing build tooling + dependencies ..."
  apt_update
  sudo apt-get install -y \
    git cmake build-essential python3-dev \
    python3-rosdep python3-colcon-common-extensions \
    libpcl-dev libapr1-dev libeigen3-dev \
    python3-pyqt5 python3-yaml python3-numpy python3-matplotlib \
    xterm

  # Runtime packages used by the launch files; listed explicitly so the stack
  # still comes up if rosdep can't resolve some key.
  sudo apt-get install -y \
    "ros-${ROS_DISTRO}-navigation2" \
    "ros-${ROS_DISTRO}-nav2-bringup" \
    "ros-${ROS_DISTRO}-xacro" \
    "ros-${ROS_DISTRO}-robot-state-publisher" \
    "ros-${ROS_DISTRO}-joint-state-publisher" \
    "ros-${ROS_DISTRO}-pcl-conversions" \
    "ros-${ROS_DISTRO}-laser-geometry" \
    "ros-${ROS_DISTRO}-tf2-sensor-msgs" \
    "ros-${ROS_DISTRO}-teleop-twist-keyboard" \
    "ros-${ROS_DISTRO}-turtlebot3-teleop" \
    || warn "Some ROS runtime packages failed to install; review the output above."

  if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
    sudo rosdep init || true
  fi
  rosdep update || warn "rosdep update failed (offline?); continuing."

  skip_keys=(--skip-keys apr --skip-keys glim --skip-keys glim_ext --skip-keys glim_ros)
  rosdep install --from-paths "$WORKSPACE_DIR/src" --ignore-src -y -r \
    --rosdistro "$ROS_DISTRO" "${skip_keys[@]}" \
    || warn "Some rosdep keys could not be resolved; review the output above."
else
  log "Skipping dependency installation (--skip-deps)."
fi

# ---------------------------------------------------------------------------
# 3. Livox-SDK2 (required by livox_ros_driver2; lives in /usr/local, not apt).
# ---------------------------------------------------------------------------
if [[ "$SKIP_SDK" -eq 0 ]]; then
  if [[ -f /usr/local/lib/liblivox_lidar_sdk_shared.so ]] \
     && grep -q kLivoxLidarTypeMid360s /usr/local/include/livox_lidar_def.h 2>/dev/null; then
    log "Livox-SDK2 already installed with Mid-360S support. Skipping."
  else
    if [[ -f /usr/local/lib/liblivox_lidar_sdk_shared.so ]]; then
      warn "Installed Livox-SDK2 predates Mid-360S support; reinstalling ${LIVOX_SDK_REF}."
      rm -rf "$LIVOX_SDK_DIR/build"
    fi
    log "Building + installing Livox-SDK2 (${LIVOX_SDK_REF}) ..."
    if [[ ! -d "$LIVOX_SDK_DIR/.git" ]]; then
      git clone "$LIVOX_SDK_REPO" "$LIVOX_SDK_DIR"
    fi
    git -C "$LIVOX_SDK_DIR" fetch --tags || true
    git -C "$LIVOX_SDK_DIR" checkout "$LIVOX_SDK_REF"
    mkdir -p "$LIVOX_SDK_DIR/build"
    ( cd "$LIVOX_SDK_DIR/build" && cmake .. && make -j"$(nproc)" && sudo make install )
    sudo ldconfig
    log "Livox-SDK2 installed."
  fi
else
  log "Skipping Livox-SDK2 install (--skip-sdk)."
fi

# ---------------------------------------------------------------------------
# 4. Serial: /dev/ttymotor udev rule + dialout group.
# ---------------------------------------------------------------------------
if [[ "$SKIP_UDEV" -eq 0 ]]; then
  template="$WORKSPACE_DIR/scripts/99-amr-tty.rules"
  if [[ -z "$MOTOR_SERIAL" ]]; then
    mapfile -t serials < <(
      for dev in /dev/ttyUSB* /dev/ttyACM*; do
        [[ -e "$dev" ]] || continue
        props="$(udevadm info -q property -n "$dev" 2>/dev/null)"
        vid=$(sed -n 's/^ID_VENDOR_ID=//p'    <<<"$props")
        pid=$(sed -n 's/^ID_MODEL_ID=//p'     <<<"$props")
        ser=$(sed -n 's/^ID_SERIAL_SHORT=//p' <<<"$props")
        if [[ "$vid" == "0403" && "$pid" == "6001" && -n "$ser" ]]; then
          echo "$ser"
        fi
      done | sort -u
    )
    if [[ "${#serials[@]}" -eq 1 ]]; then
      MOTOR_SERIAL="${serials[0]}"
      log "Auto-detected motor adapter serial: $MOTOR_SERIAL"
    elif [[ "${#serials[@]}" -gt 1 ]]; then
      warn "Multiple FTDI 0403:6001 adapters found: ${serials[*]}"
      warn "Re-run with --motor-serial <SERIAL> to pick the motor controller."
    else
      warn "No FTDI 0403:6001 adapter detected. Plug in the motor controller"
      warn "and re-run, or pass --motor-serial <SERIAL> manually."
    fi
  fi

  if [[ -n "$MOTOR_SERIAL" ]]; then
    tmp_rules="$(mktemp)"
    sed "s/@MOTOR_SERIAL@/${MOTOR_SERIAL}/g" "$template" > "$tmp_rules"
    sudo install -m 0644 "$tmp_rules" /etc/udev/rules.d/99-amr-tty.rules
    rm -f "$tmp_rules"
    sudo udevadm control --reload-rules
    sudo udevadm trigger --subsystem-match=tty
    log "Installed /etc/udev/rules.d/99-amr-tty.rules (ttymotor -> serial $MOTOR_SERIAL)."
  else
    warn "ttymotor udev rule NOT installed (no serial). Motor driver will fail"
    warn "until /dev/ttymotor exists."
  fi

  if id -nG "$USER" | tr ' ' '\n' | grep -qx dialout; then
    log "$USER is already in the dialout group."
  else
    sudo usermod -aG dialout "$USER"
    NEED_RELOGIN=1
    log "Added $USER to the dialout group (takes effect after re-login/reboot)."
  fi

  # brltty (braille display daemon) grabs USB-serial adapters on Ubuntu 22.04.
  if dpkg -s brltty >/dev/null 2>&1; then
    sudo apt-get remove -y brltty || warn "Could not remove brltty."
  fi
else
  log "Skipping udev rules (--skip-udev)."
fi

# ---------------------------------------------------------------------------
# 5. Network: host NIC must be 192.168.1.5 (MID360_config.json host_net_info),
#    and the lidar IP in MID360_config.json must match this robot's lidar.
# ---------------------------------------------------------------------------
if [[ "$SKIP_NET" -eq 0 ]]; then
  if ip -4 -o addr show | grep -q " ${HOST_IP}/"; then
    log "Host IP ${HOST_IP} already configured."
  else
    if [[ -z "$LIDAR_IFACE" ]]; then
      mapfile -t eth_ifaces < <(
        nmcli -t -f DEVICE,TYPE,STATE device 2>/dev/null \
          | awk -F: '$2=="ethernet" && $3!="unmanaged" && $1!~/^usb/ {print $1}'
      )
      if [[ "${#eth_ifaces[@]}" -eq 1 ]]; then
        LIDAR_IFACE="${eth_ifaces[0]}"
      else
        warn "Could not pick the lidar NIC automatically (found: ${eth_ifaces[*]:-none})."
        warn "Re-run with --lidar-iface <IFACE>."
      fi
    fi
    if [[ -n "$LIDAR_IFACE" ]]; then
      log "Configuring ${LIDAR_IFACE} as ${HOST_IP}/24 (connection 'amr-lidar') ..."
      if nmcli -t -f NAME con show | grep -qx amr-lidar; then
        sudo nmcli con mod amr-lidar ifname "$LIDAR_IFACE" \
          ipv4.method manual ipv4.addresses "${HOST_IP}/24" ipv4.gateway "" ipv6.method ignore
      else
        sudo nmcli con add type ethernet con-name amr-lidar ifname "$LIDAR_IFACE" \
          ipv4.method manual ipv4.addresses "${HOST_IP}/24" ipv6.method ignore \
          connection.autoconnect yes connection.autoconnect-priority 100
      fi
      sudo nmcli con up amr-lidar || warn "Could not bring up amr-lidar (cable unplugged?)."
      sleep 2
    fi
  fi

  discovered=()
  if [[ -z "$LIDAR_IP" ]]; then
    log "Discovering Livox lidar (broadcast) ..."
    mapfile -t discovered < <("$WORKSPACE_DIR/scripts/livox_discover.py" --host-ip "$HOST_IP" --plain 2>/dev/null || true)
    if [[ "${#discovered[@]}" -eq 1 ]]; then
      read -r LIDAR_IP lidar_type lidar_model lidar_sn <<<"${discovered[0]}"
      log "Found ${lidar_model} (type ${lidar_type}, S/N ${lidar_sn}) at ${LIDAR_IP}."
    elif [[ "${#discovered[@]}" -gt 1 ]]; then
      warn "Several Livox lidars answered:"; printf '    %s\n' "${discovered[@]}"
      warn "Re-run with --lidar-ip <IP>."
    fi
  fi

  if [[ -z "$LIDAR_IP" && "${#discovered[@]}" -eq 0 ]]; then
    log "Discovery got no answer; ping-scanning 192.168.1.100-199 ..."
    mapfile -t found < <(
      for i in $(seq 100 199); do
        ( ping -c1 -W1 "192.168.1.$i" >/dev/null 2>&1 && echo "192.168.1.$i" ) &
      done; wait
    )
    mapfile -t found < <(printf '%s\n' "${found[@]}" | grep -vx -e "$HOST_IP" -e "$STATUS_LIGHT_IP" -e '' | sort -t. -k4 -n)
    if [[ "${#found[@]}" -eq 1 ]]; then
      LIDAR_IP="${found[0]}"
      log "Found lidar at ${LIDAR_IP}."
    elif [[ "${#found[@]}" -gt 1 ]]; then
      warn "Several devices answered: ${found[*]}. Re-run with --lidar-ip <IP>."
    else
      warn "No lidar answered on 192.168.1.100-199 (powered? cable?)."
      warn "Re-run with --lidar-ip 192.168.1.1XX (XX = last 2 digits of lidar S/N)."
    fi
  fi

  if [[ -n "$LIDAR_IP" ]]; then
    current_ip="$(grep -oE '"ip"[[:space:]]*:[[:space:]]*"[0-9.]+"' "$LIVOX_CONFIG" | grep -oE '[0-9.]{7,}')"
    if [[ "$current_ip" == "$LIDAR_IP" ]]; then
      log "MID360_config.json already points at ${LIDAR_IP}."
    else
      sed -i -E "s/(\"ip\"[[:space:]]*:[[:space:]]*\")[0-9.]+(\")/\1${LIDAR_IP}\2/" "$LIVOX_CONFIG"
      log "MID360_config.json lidar IP: ${current_ip} -> ${LIDAR_IP}"
    fi
  fi

  # The SDK only talks to models that have a section in the config file.
  if [[ -n "${lidar_type:-}" ]]; then
    if ! lidar_config_has_section "$lidar_type"; then
      warn "MID360_config.json has no section for ${lidar_model} (type ${lidar_type});"
      warn "the driver will find the lidar but never receive data. Add a section"
      warn "(copy \"MID360\", rename per Livox-SDK2 parse_cfg_file.cpp) and a matching"
      warn "dev_type case in livox_ros_driver2 src/comm/pub_handler.cpp."
    fi
  fi
else
  log "Skipping network configuration (--skip-net)."
fi

# ---------------------------------------------------------------------------
# 6. Build. build/ and install/ copied from another robot hold absolute paths
#    to that robot's workspace (CMake cache, symlinks) and break colcon.
# ---------------------------------------------------------------------------
if [[ "$SKIP_BUILD" -eq 0 ]]; then
  cd "$WORKSPACE_DIR"
  stale=0
  if [[ "$FORCE_CLEAN" -eq 1 ]]; then
    stale=1
  elif [[ -f install/local_setup.sh ]] \
       && ! grep -q "COLCON_CURRENT_PREFIX=\"$WORKSPACE_DIR/install\"" install/local_setup.sh; then
    stale=1
  elif compgen -G "build/*/CMakeCache.txt" >/dev/null \
       && grep -h '^CMAKE_HOME_DIRECTORY' build/*/CMakeCache.txt | grep -qv "=$WORKSPACE_DIR/"; then
    stale=1
  fi
  if [[ "$stale" -eq 1 ]]; then
    log "Removing build/ install/ log/ (from another workspace path or --clean) ..."
    rm -rf build install log
  fi

  # Livox ships package_ROS2.xml only; package.xml is gitignored and created
  # by their build.sh. colcon reads package.xml directly.
  if [[ ! -f src/livox_ros_driver2/package.xml ]]; then
    log "Creating livox_ros_driver2/package.xml from package_ROS2.xml ..."
    cp -f src/livox_ros_driver2/package_ROS2.xml src/livox_ros_driver2/package.xml
  fi

  log "Building workspace (colcon) ..."
  # glim* needs CUDA and a non-symlink build: built by setup_mapping.sh.
  colcon build --symlink-install --packages-skip glim glim_ext glim_ros \
    --cmake-args -DCMAKE_BUILD_TYPE=Release
  log "Build complete."
else
  log "Skipping build (--skip-build)."
fi

if [[ "$WITH_GLIM" -eq 1 ]]; then
  log "Installing mapping environment (setup_mapping.sh) ..."
  bash "$WORKSPACE_DIR/setup_mapping.sh" || warn "setup_mapping.sh failed; re-run it later."
fi

# ---------------------------------------------------------------------------
# 7. Desktop launcher for run_amr.sh.
# ---------------------------------------------------------------------------
desktop_dir="$(xdg-user-dir DESKTOP 2>/dev/null || echo "$HOME/Desktop")"
if [[ -d "$desktop_dir" && -f "$WORKSPACE_DIR/scripts/run_amr.desktop" ]]; then
  sed -e "s|^Exec=.*|Exec=$WORKSPACE_DIR/scripts/run_amr_desktop.sh|" \
      -e "s|^Path=.*|Path=$WORKSPACE_DIR|" \
      "$WORKSPACE_DIR/scripts/run_amr.desktop" > "$desktop_dir/run_amr.desktop"
  chmod +x "$desktop_dir/run_amr.desktop"
  gio set "$desktop_dir/run_amr.desktop" metadata::trusted true 2>/dev/null || true
  log "Desktop launcher installed: $desktop_dir/run_amr.desktop"
fi

# ---------------------------------------------------------------------------
# 8. Verify.
# ---------------------------------------------------------------------------
echo
log "Verification"
fails=0
check() {  # check <label> <command...>
  local label="$1"; shift
  if "$@" >/dev/null 2>&1; then
    printf '  \033[1;32mPASS\033[0m %s\n' "$label"
  else
    printf '  \033[1;31mFAIL\033[0m %s\n' "$label"; fails=$((fails + 1))
  fi
}
check_warn() {  # like check, but optional hardware: WARN instead of FAIL
  local label="$1"; shift
  if "$@" >/dev/null 2>&1; then
    printf '  \033[1;32mPASS\033[0m %s\n' "$label"
  else
    printf '  \033[1;33mWARN\033[0m %s\n' "$label"
  fi
}

if [[ -f "$WORKSPACE_DIR/install/setup.bash" ]]; then
  # shellcheck disable=SC1091
  source "$WORKSPACE_DIR/install/setup.bash"
fi
check "workspace built (install/setup.bash)" test -f "$WORKSPACE_DIR/install/setup.bash"
for pkg in hero amr_hmi amr_io bell_call md livox_ros_driver2 fast_lio pointcloud_to_laserscan; do
  check "package $pkg" ros2 pkg prefix "$pkg"
done
for pkg in nav2_map_server nav2_controller nav2_lifecycle_manager robot_state_publisher xacro turtlebot3_teleop; do
  check "package $pkg" ros2 pkg prefix "$pkg"
done
check "PyQt5 importable" python3 -c "import PyQt5.QtWidgets"
check "Livox-SDK2 installed" test -f /usr/local/lib/liblivox_lidar_sdk_shared.so
check "/dev/ttymotor exists" test -e /dev/ttymotor
check "$USER in dialout group" sh -c "id -nG $USER | tr ' ' '\n' | grep -qx dialout"
check "host IP ${HOST_IP}" sh -c "ip -4 -o addr show | grep -q ' ${HOST_IP}/'"
check "Livox-SDK2 supports Mid-360S" grep -q kLivoxLidarTypeMid360s /usr/local/include/livox_lidar_def.h
lidar_cfg_ip="$(grep -oE '"ip"[[:space:]]*:[[:space:]]*"[0-9.]+"' "$LIVOX_CONFIG" | grep -oE '[0-9.]{7,}')"
lidar_line="$("$WORKSPACE_DIR/scripts/livox_discover.py" --host-ip "$HOST_IP" --plain 2>/dev/null | awk -v ip="$lidar_cfg_ip" '$1==ip' || true)"
if [[ -n "$lidar_line" ]]; then
  read -r _ v_type v_model v_sn <<<"$lidar_line"
  check "lidar ${lidar_cfg_ip} answers discovery (${v_model}, S/N ${v_sn})" true
  check "MID360_config.json has a section for ${v_model}" lidar_config_has_section "$v_type"
else
  check "lidar ${lidar_cfg_ip} answers discovery" false
fi
check_warn "bell receiver (CP2102N) plugged in" sh -c 'ls /dev/serial/by-id/ | grep -q CP2102N'

echo
if [[ "$fails" -eq 0 ]]; then
  log "All checks passed."
else
  warn "${fails} check(s) failed; fix them before ./run_amr.sh (re-running this script is safe)."
fi
if [[ "${NEED_RELOGIN:-0}" -eq 1 ]]; then
  warn "Log out and back in (or reboot) once so the dialout group applies."
fi
cat <<EOF

Before the first ./run_amr.sh, check motor direction with the wheels off the ground:
  terminal 1: md      terminal 2: tele      (aliases in ~/.bashrc; open a new terminal)
  - forward/back and left/right must all match the keys, and
  - 'ros2 topic echo /wheel/odom' x must increase when driving forward.
  If forward/back is reversed but turning is right, the motor wiring is mirrored
  (fix the wiring; reverse_direction alone also flips turning).

Next: cd $WORKSPACE_DIR && ./run_amr.sh
EOF
