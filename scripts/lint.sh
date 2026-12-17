#!/usr/bin/env bash
# Code quality gate: clang-format, clang-tidy, ruff.
#   scripts/lint.sh check   # format + ruff (fast, CI gate)
#   scripts/lint.sh fix     # apply clang-format and ruff format/fixes
#   scripts/lint.sh tidy    # clang-tidy against the colcon build's compile_commands.json
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO"
mode="${1:-check}"

cpp_files() {
  find ros2_ws/src -type f \( -name '*.cpp' -o -name '*.hpp' -o -name '*.h' -o -name '*.c' \) \
    -not -path '*/generated/*' | sort
}
py_paths=(ros2_ws/src scripts)

need() { command -v "$1" >/dev/null || { echo "missing tool: $1 ($2)" >&2; exit 2; }; }

case "$mode" in
  check)
    need clang-format "apt: clang-format"; need ruff "pip install --user -r requirements-dev.txt"
    mapfile -t files < <(cpp_files)
    if ((${#files[@]})); then clang-format --dry-run --Werror "${files[@]}"; fi
    ruff check "${py_paths[@]}"
    ruff format --check "${py_paths[@]}"
    echo "lint ok"
    ;;
  fix)
    need clang-format "apt: clang-format"; need ruff "pip install --user -r requirements-dev.txt"
    mapfile -t files < <(cpp_files)
    if ((${#files[@]})); then clang-format -i "${files[@]}"; fi
    ruff check --fix "${py_paths[@]}" || true
    ruff format "${py_paths[@]}"
    ;;
  tidy)
    need clang-tidy "apt: clang-tidy"
    status=0
    for db in ros2_ws/build/*/compile_commands.json; do
      [[ -f "$db" ]] || continue
      bdir="$(dirname "$db")"
      pkg="$(basename "$bdir")"
      # Only first-party, non-test, non-generated translation units.
      mapfile -t tus < <(python3 - "$db" <<'PY'
import json, sys
seen = set()
for e in json.load(open(sys.argv[1])):
    f = e["file"]
    if "/ros2_ws/src/amr_" not in f or "/test/" in f or "/generated/" in f or f in seen:
        continue
    seen.add(f)
    print(f)
PY
)
      ((${#tus[@]})) || continue
      echo "clang-tidy: $pkg (${#tus[@]} files)"
      clang-tidy -p "$bdir" --quiet "${tus[@]}" || status=1
    done
    exit "$status"
    ;;
  *) echo "usage: $0 check|fix|tidy" >&2; exit 2 ;;
esac
