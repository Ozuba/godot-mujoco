#!/usr/bin/env bash
# Continuous integration: fetch pinned dependencies, build both libraries, set up the reference
# venv and run the whole test suite. Used by .github/workflows/ci.yml; runs locally the same way.
#   GODOT=/path/to/Godot_v4.7.1-stable_linux.x86_64 tools/ci.sh [--skip-render]
# Without GODOT, the pinned editor binary is downloaded into .ci/. Without a display, the render
# check runs under xvfb-run if it's installed, and is skipped otherwise.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
GODOT_VERSION="4.7.1-stable"
thirdparty/fetch.sh
python3 tools/check_docs.py
tools/build.sh all
if [ -z "${GODOT:-}" ]; then
  mkdir -p .ci
  GODOT="$ROOT/.ci/Godot_v${GODOT_VERSION}_linux.x86_64"
  if [ ! -x "$GODOT" ]; then
    curl -sSfL -o .ci/godot.zip "https://github.com/godotengine/godot/releases/download/${GODOT_VERSION}/Godot_v${GODOT_VERSION}_linux.x86_64.zip"
    unzip -q -o .ci/godot.zip -d .ci && rm .ci/godot.zip
  fi
fi
export GODOT
if [ ! -x .venv/bin/python ]; then
  python3 -m venv .venv
  .venv/bin/python -m pip install -q numpy mujoco-core==4.0.1
fi
args=("$@")
if [ -z "${DISPLAY:-}" ]; then
  if command -v xvfb-run >/dev/null; then
    exec xvfb-run -a -s "-screen 0 1280x720x24" python3 tests/run_all.py "${args[@]}"
  fi
  args+=(--skip-render)
fi
exec python3 tests/run_all.py "${args[@]}"
