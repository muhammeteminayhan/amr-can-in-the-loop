#!/usr/bin/env bash
# Bring up vcan0 (host / ros2_control side) and vcan1 (ECU side). Needs root:
#   sudo bash scripts/vcan_up.sh
set -euo pipefail
modprobe vcan
for i in vcan0 vcan1; do
  ip link show "$i" >/dev/null 2>&1 || ip link add dev "$i" type vcan
  ip link set up "$i"
done
ip -brief link show type vcan
