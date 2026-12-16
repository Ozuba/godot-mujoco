#!/usr/bin/env bash
# Builds both GDExtension libraries into addons/godot_mujoco/bin/: template_debug (editor and debug
# exports, build/) and template_release (release exports, build-release/). Run thirdparty/fetch.sh first.
#   tools/build.sh [debug|release|all] [jobs]
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WHICH="${1:-all}"
JOBS="${2:-$(getconf _NPROCESSORS_ONLN 2>/dev/null || echo 4)}"
build() {
  local gen=()
  # Ninja when available (on Windows it's what keeps MSVC builds single-config); existing trees keep theirs.
  if command -v ninja >/dev/null && [ ! -f "$ROOT/$2/CMakeCache.txt" ]; then gen=(-G Ninja); fi
  cmake -S "$ROOT" -B "$ROOT/$2" ${gen[@]+"${gen[@]}"} -DGODOTCPP_TARGET="$1" -DCMAKE_BUILD_TYPE=Release ${GM_CMAKE_ARGS:-} >/dev/null
  cmake --build "$ROOT/$2" --config Release --target godot_mujoco -j"$JOBS"
}
case "$WHICH" in
  debug) build template_debug build ;;
  release) build template_release build-release ;;
  all) build template_debug build; build template_release build-release ;;
  *) echo "usage: $0 [debug|release|all] [jobs]" >&2; exit 2 ;;
esac
