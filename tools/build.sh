#!/usr/bin/env bash
# Builds both GDExtension libraries into addons/godot_mujoco/bin/: template_debug (editor and debug
# exports, build/) and template_release (release exports, build-release/). Run thirdparty/fetch.sh first.
#   tools/build.sh [debug|release|all] [jobs]
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WHICH="${1:-all}"
JOBS="${2:-$(nproc)}"
build() {
  cmake -S "$ROOT" -B "$ROOT/$2" -DGODOTCPP_TARGET="$1" -DCMAKE_BUILD_TYPE=Release >/dev/null
  cmake --build "$ROOT/$2" --target godot_mujoco -j"$JOBS"
}
case "$WHICH" in
  debug) build template_debug build ;;
  release) build template_release build-release ;;
  all) build template_debug build; build template_release build-release ;;
  *) echo "usage: $0 [debug|release|all] [jobs]" >&2; exit 2 ;;
esac
