#!/usr/bin/env bash
# Run a command in a clean ROS 2 Humble environment for this repository:
#   scripts/ws_exec.sh ros2 topic list
# The parent environment is dropped on purpose (env -i). Only a short allow-list
# and AMR_* / CI variables are passed through.
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

keep=(HOME USER LANG LC_ALL TERM DISPLAY WAYLAND_DISPLAY XAUTHORITY XDG_RUNTIME_DIR
      CI GITHUB_ACTIONS GITHUB_WORKSPACE MAKEFLAGS
      __NV_PRIME_RENDER_OFFLOAD __GLX_VENDOR_LIBRARY_NAME LIBGL_ALWAYS_SOFTWARE)
envs=("PATH=$HOME/.local/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
      "AMR_REPO=$REPO")
for v in "${keep[@]}"; do
  if [[ -n "${!v:-}" ]]; then envs+=("$v=${!v}"); fi
done
while IFS='=' read -r name _; do
  [[ "$name" == AMR_* && "$name" != AMR_REPO ]] && envs+=("$name=${!name}")
done < <(env)

exec env -i "${envs[@]}" bash --noprofile --norc -c \
  'source "$AMR_REPO/scripts/env.sh" && exec "$@"' ws_exec "$@"
