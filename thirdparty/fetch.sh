#!/usr/bin/env bash
# Fetches pinned third-party dependencies into thirdparty/. Idempotent.
#   godot-cpp   10.0.0-stable (bindings generated from Godot 4.7.1's extension_api.json)
#   MuJoCo      4.0.1 official release for this platform (Linux x86_64/aarch64, Windows x86_64, macOS universal2)
#   Menagerie   pinned commit, only the Franka Panda and Unitree Go2 directories (tests; FETCH_TEST_MODELS=0 skips)
# MUJOCO_PLATFORM overrides the detected platform (linux-x86_64, linux-aarch64, windows-x86_64, macos-universal2).
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$HERE"

GODOT_CPP_TAG="10.0.0-stable"
GODOT_CPP_COMMIT="507ed9d840c01a3c5b2a39af8bb4000bfac30bf5"
MUJOCO_VERSION="4.0.1"
MENAGERIE_COMMIT="eea4c7431b63da8278b0ff31638e0b0e941cec0e"

# --- godot-cpp ---------------------------------------------------------------
if [ ! -f godot-cpp/.fetched-$GODOT_CPP_COMMIT ]; then
  rm -rf godot-cpp
  git -c advice.detachedHead=false clone -q --depth 1 --branch "$GODOT_CPP_TAG" https://github.com/godotengine/godot-cpp godot-cpp
  test "$(git -C godot-cpp rev-parse HEAD)" = "$GODOT_CPP_COMMIT" || { echo "godot-cpp commit mismatch"; exit 1; }
  rm -rf godot-cpp/.git godot-cpp/test
  touch godot-cpp/.fetched-$GODOT_CPP_COMMIT
fi

# --- MuJoCo --------------------------------------------------------------------
if [ -z "${MUJOCO_PLATFORM:-}" ]; then
  case "$(uname -s)" in
    Linux) case "$(uname -m)" in aarch64|arm64) MUJOCO_PLATFORM=linux-aarch64 ;; *) MUJOCO_PLATFORM=linux-x86_64 ;; esac ;;
    Darwin) MUJOCO_PLATFORM=macos-universal2 ;;
    MINGW*|MSYS*|CYGWIN*) MUJOCO_PLATFORM=windows-x86_64 ;;
    *) echo "unsupported platform $(uname -s)"; exit 1 ;;
  esac
fi
sha256() { if command -v sha256sum >/dev/null; then sha256sum "$1"; else shasum -a 256 "$1"; fi | awk '{print $1}'; }
if [ ! -f mujoco/.fetched-$MUJOCO_VERSION-$MUJOCO_PLATFORM ]; then
  case "$MUJOCO_PLATFORM" in
    linux-*) ext=tar.gz ;;
    windows-*) ext=zip ;;
    macos-*) ext=dmg ;;
  esac
  archive="mujoco-$MUJOCO_VERSION-$MUJOCO_PLATFORM.$ext"
  rm -rf mujoco "$archive"
  base="https://github.com/google-deepmind/mujoco/releases/download/$MUJOCO_VERSION"
  curl -sSfL -o "$archive" "$base/$archive"
  expected="$(curl -sSfL "$base/$archive.sha256" | awk '{print $1}')"
  test "$(sha256 "$archive")" = "$expected" || { echo "$archive: checksum mismatch"; exit 1; }
  mkdir -p mujoco
  case "$MUJOCO_PLATFORM" in
    linux-*)
      tar -xzf "$archive" -C mujoco --strip-components=1
      # Keep headers, libraries and licences only.
      rm -rf mujoco/bin mujoco/sample mujoco/model mujoco/simulate mujoco/wasm
      ;;
    windows-*)
      (cd mujoco && cmake -E tar xf "../$archive")
      # Keep headers, mujoco.lib, mujoco.dll and licences only.
      find mujoco/bin -mindepth 1 ! -name mujoco.dll -exec rm -rf {} + 2>/dev/null || true
      rm -rf mujoco/sample mujoco/model mujoco/simulate mujoco/wasm
      [ -f mujoco/THIRD_PARTY_NOTICES.txt ] && mv mujoco/THIRD_PARTY_NOTICES.txt mujoco/THIRD_PARTY_NOTICES
      ;;
    macos-*)
      mnt="$HERE/.mujoco-dmg"
      mkdir -p "$mnt"
      hdiutil attach -nobrowse -readonly -mountpoint "$mnt" "$archive" >/dev/null
      fw="$(find "$mnt" -maxdepth 2 -name mujoco.framework -type d | head -1)"
      cp -R "$fw" mujoco/mujoco.framework
      # Licence and notices: wherever the image keeps them.
      for f in LICENSE THIRD_PARTY_NOTICES; do
        src="$(find "$mnt" mujoco/mujoco.framework -maxdepth 4 -name "$f*" -type f 2>/dev/null | head -1)"
        if [ -n "$src" ]; then cp "$src" "mujoco/$f"; fi
      done
      hdiutil detach "$mnt" >/dev/null
      rmdir "$mnt"
      [ -f mujoco/LICENSE ] || curl -sSfL -o mujoco/LICENSE "https://raw.githubusercontent.com/google-deepmind/mujoco/$MUJOCO_VERSION/LICENSE"
      [ -f mujoco/THIRD_PARTY_NOTICES ] || echo "See https://github.com/google-deepmind/mujoco/releases/tag/$MUJOCO_VERSION" > mujoco/THIRD_PARTY_NOTICES
      # Headers where the other platforms have them (<mujoco/mujoco.h>).
      mkdir -p mujoco/include
      cp -RL mujoco/mujoco.framework/Versions/A/Headers mujoco/include/mujoco
      ;;
  esac
  rm -f "$archive"
  test -f mujoco/include/mujoco/mujoco.h || { echo "MuJoCo headers missing after unpacking $archive"; exit 1; }
  touch mujoco/.fetched-$MUJOCO_VERSION-$MUJOCO_PLATFORM
fi

if [ "${FETCH_TEST_MODELS:-1}" = "0" ]; then
  echo "thirdparty: godot-cpp $GODOT_CPP_TAG, MuJoCo $MUJOCO_VERSION ($MUJOCO_PLATFORM)"
  exit 0
fi

# --- MuJoCo Menagerie (test models) -----------------------------------------
if [ ! -f menagerie/.fetched-$MENAGERIE_COMMIT ]; then
  rm -rf menagerie
  git init -q menagerie
  git -C menagerie remote add origin https://github.com/google-deepmind/mujoco_menagerie
  git -C menagerie sparse-checkout set franka_emika_panda unitree_go2
  git -C menagerie fetch -q --depth 1 --filter=blob:none origin "$MENAGERIE_COMMIT"
  git -C menagerie checkout -q FETCH_HEAD
  rm -rf menagerie/.git
  touch menagerie/.fetched-$MENAGERIE_COMMIT
fi

# --- MuJoCo's humanoid (performance test model, primitives only) ------------
if [ ! -f models/humanoid.xml ]; then
  mkdir -p models
  curl -sSfL -o models/humanoid.xml "https://raw.githubusercontent.com/google-deepmind/mujoco/$MUJOCO_VERSION/model/humanoid/humanoid.xml"
fi

echo "thirdparty: godot-cpp $GODOT_CPP_TAG, MuJoCo $MUJOCO_VERSION ($MUJOCO_PLATFORM), Menagerie ${MENAGERIE_COMMIT:0:10}"
