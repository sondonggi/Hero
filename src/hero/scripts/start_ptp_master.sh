#!/bin/bash
# Software PTP master for Livox MID-360 time synchronization
# Usage: sudo ./start_ptp_master.sh [interface]
# MID-360 will auto-detect PTP packets and sync its timestamps

IFACE="${1:-eno1}"

if ! command -v ptp4l &>/dev/null; then
    echo "ERROR: ptp4l not found. Install with: sudo apt install linuxptp"
    exit 1
fi

echo "Starting software PTP master on $IFACE ..."
echo "  MID-360 should auto-sync within ~10 seconds."
echo "  Press Ctrl+C to stop."
echo ""

exec ptp4l -i "$IFACE" -m -S -l 6
