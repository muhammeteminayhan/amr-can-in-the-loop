#!/usr/bin/env bash
# rosidl truncates a path at its first non-ASCII byte and then fails with a
# confusing "Target dependency ... does not exist" (e.g. under ~/Masaüstü).
# Same guard as in autonomous-robot-brain's CI: fail early with a clear message.
set -euo pipefail
dir="${1:-$PWD}"
if printf '%s' "$dir" | LC_ALL=C grep -q '[^ -~]'; then
  echo "error: workspace path contains non-ASCII characters: $dir" >&2
  echo "       move the repository to an ASCII-only path, e.g. ~/robotics/amr-can-in-the-loop" >&2
  exit 1
fi
echo "ascii path ok: $dir"
