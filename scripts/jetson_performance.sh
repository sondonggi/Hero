#!/usr/bin/env bash
# Lock the Jetson Orin Nano into max performance + fixed clocks.
#
# Why: periodic TF/odometry dropouts that trip the HMI watchdog are most often
# caused by DVFS/low-power throttling (the board drops clocks under a low
# nvpmodel profile or never pins them), which injects scheduling jitter into
# FAST-LIO and pcd_relocalization_node. Pinning MAXN + jetson_clocks removes
# that jitter and is the single biggest, lowest-effort win.
#
# Usage:
#   sudo ./scripts/jetson_performance.sh          # apply MAXN + jetson_clocks
#   sudo ./scripts/jetson_performance.sh --status # show current state only
#
# Make it persistent across reboots by installing the systemd unit printed at
# the end (or call this from run_amr.sh; see HERO_JETSON_PERF below).

set -euo pipefail

# NOTE: power-mode IDs are board/conf specific. On the Orin Nano *Super*
# (nvpmodel_p3767_0003_super.conf) the modes are: 0=15W, 1=25W, 2=MAXN_SUPER,
# 3=7W -- so MAXN is mode 2, NOT mode 0. Always pass -f so a corrupted
# /var/lib/nvpmodel/conf_file_path can't make nvpmodel silently no-op.
NVPMODEL_CONF="${HERO_NVPMODEL_CONF:-/etc/nvpmodel.conf}"
POWER_MODE="${HERO_NVPMODEL:-2}"  # 2 = MAXN_SUPER on Orin Nano Super

show_status() {
  echo "=== Jetson power/thermal status ==="
  if command -v nvpmodel >/dev/null 2>&1; then
    nvpmodel -q 2>/dev/null || true
  else
    echo "nvpmodel not found (not a Jetson, or L4T tools missing)"
  fi
  if command -v tegrastats >/dev/null 2>&1; then
    echo "--- tegrastats (1 sample) ---"
    timeout 2 tegrastats --interval 1000 2>/dev/null | head -n 1 || true
  fi
}

if [[ "${1:-}" == "--status" ]]; then
  show_status
  exit 0
fi

if [[ "$(id -u)" -ne 0 ]]; then
  echo "This script needs root (clock/power changes). Re-run with sudo." >&2
  exit 1
fi

if ! command -v nvpmodel >/dev/null 2>&1; then
  echo "nvpmodel not found; this does not look like a Jetson. Nothing to do." >&2
  exit 1
fi

echo "Setting nvpmodel to mode ${POWER_MODE} (MAXN_SUPER) using ${NVPMODEL_CONF}..."
nvpmodel -f "${NVPMODEL_CONF}" -m "${POWER_MODE}"

if command -v jetson_clocks >/dev/null 2>&1; then
  echo "Pinning clocks with jetson_clocks..."
  jetson_clocks
else
  echo "jetson_clocks not found; skipping clock pinning." >&2
fi

echo
show_status

cat <<'EOF'

To make this persistent across reboots, install a systemd unit:

  sudo tee /etc/systemd/system/jetson-performance.service >/dev/null <<UNIT
  [Unit]
  Description=Pin Jetson to MAXN + jetson_clocks for AMR
  After=multi-user.target

  [Service]
  Type=oneshot
  ExecStart=/usr/sbin/nvpmodel -f /etc/nvpmodel.conf -m 2
  ExecStartPost=/usr/bin/jetson_clocks
  RemainAfterExit=yes

  [Install]
  WantedBy=multi-user.target
  UNIT
  sudo systemctl enable --now jetson-performance.service
EOF
