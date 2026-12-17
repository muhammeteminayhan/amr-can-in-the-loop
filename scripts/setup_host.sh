#!/usr/bin/env bash
# Host setup for amr-can-in-the-loop on Ubuntu 22.04 + ROS 2 Humble.
#
#   scripts/setup_host.sh check   # report what is missing (default, no changes)
#   scripts/setup_host.sh user    # user-level steps only: pip --user, rosdep update
#
# Steps that need root live in scripts/setup_host_sudo.sh and are run by a human:
#   sudo bash scripts/setup_host_sudo.sh
set -uo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
mode="${1:-check}"

APT_PKGS=(ignition-fortress ros-humble-ros-gz ros-humble-gz-ros2-control ros-humble-twist-mux
          ros-humble-robot-localization ros-humble-diagnostic-aggregator ros-humble-ros2-control
          ros-humble-ros2-controllers ros-humble-navigation2 ros-humble-nav2-bringup
          ros-humble-slam-toolbox ros-humble-xacro ros-humble-teleop-twist-keyboard
          ros-humble-launch-testing-ament-cmake ros-humble-tf2-tools
          can-utils stress-ng rt-tests clang-format clang-tidy python3-pip ffmpeg gh)
PY_MODS=(cantools can ruff)

missing=0
check() {
  "$REPO/scripts/check_ascii_path.sh" "$REPO" || missing=1
  [[ -d /opt/ros/humble ]] || { echo "MISSING /opt/ros/humble"; missing=1; }
  for p in "${APT_PKGS[@]}"; do
    dpkg -s "$p" >/dev/null 2>&1 || { echo "MISSING apt: $p"; missing=1; }
  done
  for m in "${PY_MODS[@]}"; do
    if [[ "$m" == ruff ]]; then command -v ruff >/dev/null || { echo "MISSING ruff"; missing=1; }
    else python3 -c "import $m" 2>/dev/null || { echo "MISSING python: $m"; missing=1; }; fi
  done
  for i in vcan0 vcan1; do
    ip link show "$i" >/dev/null 2>&1 || { echo "MISSING $i (sudo bash scripts/vcan_up.sh)"; missing=1; }
  done
  local rt; rt="$(ulimit -r)"
  if [[ "$rt" == 0 ]]; then echo "NOTE rtprio limit is 0: SCHED_FIFO runs (M4) need limits.d + re-login"; fi
  if command -v nvidia-smi >/dev/null && nvidia-smi >/dev/null 2>&1; then echo "gpu: nvidia driver ok"
  else echo "NOTE no working NVIDIA driver: Gazebo will use software rendering"; fi
  ((missing)) && echo "-> missing items above; root steps: sudo bash scripts/setup_host_sudo.sh" || echo "host ok"
  return "$missing"
}

case "$mode" in
  check) check ;;
  user)
    python3 -m pip install --user -r "$REPO/requirements-dev.txt"
    rosdep update --rosdistro humble
    check
    ;;
  *) echo "usage: $0 check|user" >&2; exit 2 ;;
esac
