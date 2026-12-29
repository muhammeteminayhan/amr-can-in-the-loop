# shellcheck shell=bash
# Environment for this repository. Sourced by scripts/ws_exec.sh inside a clean
# shell, so nothing from ~/.bashrc (other overlays, other ROS_DOMAIN_IDs) leaks in.
: "${AMR_REPO:?AMR_REPO must point at the repository root}"

# Keep this project's DDS traffic apart from other projects on the same machine.
export ROS_DOMAIN_ID="${AMR_ROS_DOMAIN_ID:-42}"
export ROS_LOCALHOST_ONLY="${AMR_ROS_LOCALHOST_ONLY:-1}"
# Optional Fast DDS XML profile (experiments, e.g. transport choice). With ROS_LOCALHOST_ONLY=1
# rmw_fastrtps adds its own transports, so a transport profile needs AMR_ROS_LOCALHOST_ONLY=0.
if [[ -n "${AMR_FASTDDS_PROFILE:-}" ]]; then
  export FASTRTPS_DEFAULT_PROFILES_FILE="$AMR_FASTDDS_PROFILE"
fi
export RCUTILS_COLORIZED_OUTPUT="${RCUTILS_COLORIZED_OUTPUT:-1}"
export PYTHONDONTWRITEBYTECODE=1

# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash

# Overlay the workspace unless we are about to build it.
if [[ "${AMR_NO_OVERLAY:-0}" != "1" && -f "$AMR_REPO/ros2_ws/install/setup.bash" ]]; then
  # shellcheck disable=SC1091
  source "$AMR_REPO/ros2_ws/install/setup.bash"
fi
