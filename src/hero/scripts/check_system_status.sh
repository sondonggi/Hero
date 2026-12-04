#!/bin/bash
# System status checker for FAST-LIO2 + NDT localization
# Checks: Odometry Hz, PTP sync status, NDT score

echo "=== FAST-LIO2 + NDT System Status Check ==="
echo ""

echo "--- /Odometry publish rate ---"
timeout 5 ros2 topic hz /Odometry 2>&1 | head -5
echo ""

echo "--- /odom publish rate ---"
timeout 5 ros2 topic hz /odom 2>&1 | head -5
echo ""

echo "--- Active TF frames ---"
ros2 run tf2_ros tf2_echo map base_link 2>&1 | head -3 &
TF_PID=$!
sleep 3
kill $TF_PID 2>/dev/null
echo ""

echo "--- PTP sync check (look for 'PTP/gPTP sync ACTIVE' in driver output) ---"
echo "If you see 'PTP sync LOST' or no PTP message, run:"
echo "  sudo ptp4l -i eno1 -m -S -l 6"
echo ""

echo "--- Latest NDT scores (from pcd_relocalization_node) ---"
echo "Watch with: ros2 topic echo /rosout | grep NDT"
echo ""
echo "=== Done ==="
