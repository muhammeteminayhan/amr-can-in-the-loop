#!/usr/bin/env bash
# Host steps that need root. Run them yourself, in a separate terminal:
#   sudo bash scripts/setup_host_sudo.sh
# Nothing else on the host is changed by this project.
set -euo pipefail

TARGET_USER="${SUDO_USER:-$USER}"

echo "==> 1/3 apt packages (packages.ros.org + Ubuntu jammy archives already configured)"
apt-get update
# No -y on purpose: review the change list before confirming.
apt-get install --no-install-recommends \
  ignition-fortress \
  ros-humble-ros-gz ros-humble-gz-ros2-control \
  ros-humble-twist-mux ros-humble-robot-localization ros-humble-diagnostic-aggregator \
  can-utils stress-ng rt-tests clang-format clang-tidy \
  python3-pip ffmpeg gh

echo "==> 2/3 virtual CAN interfaces vcan0 + vcan1 (not persistent; after a reboot run: sudo bash scripts/vcan_up.sh)"
modprobe vcan
for i in vcan0 vcan1; do
  ip link show "$i" >/dev/null 2>&1 || ip link add dev "$i" type vcan
  ip link set up "$i"
done

echo "==> 3/3 real-time priority limit for user '${TARGET_USER}' (takes effect after logout/login)"
cat > /etc/security/limits.d/90-amr-realtime.conf <<EOF
# amr-can-in-the-loop: allow SCHED_FIFO for jitter measurements (M4)
${TARGET_USER}  -  rtprio  90
EOF
cat /etc/security/limits.d/90-amr-realtime.conf

echo "Done. Log out and back in later for the rtprio limit to apply (check: ulimit -r -> 90)."
