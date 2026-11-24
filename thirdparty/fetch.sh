#!/usr/bin/env bash
# Fetches pinned third-party dependencies into thirdparty/. Idempotent.
#   godot-cpp   10.0.0-stable (bindings generated from Godot 4.7.1's extension_api.json)
#   MuJoCo      4.0.1 official Linux x86_64 release
#   Menagerie   pinned commit, only the Franka Panda and Unitree Go2 directories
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
if [ ! -f mujoco/.fetched-$MUJOCO_VERSION ]; then
  rm -rf mujoco mujoco.tar.gz
  base="https://github.com/google-deepmind/mujoco/releases/download/$MUJOCO_VERSION"
  curl -sSfL -o mujoco.tar.gz "$base/mujoco-$MUJOCO_VERSION-linux-x86_64.tar.gz"
  curl -sSfL -o mujoco.tar.gz.sha256 "$base/mujoco-$MUJOCO_VERSION-linux-x86_64.tar.gz.sha256"
  echo "$(awk '{print $1}' mujoco.tar.gz.sha256)  mujoco.tar.gz" | sha256sum -c --quiet
  mkdir -p mujoco
  tar -xzf mujoco.tar.gz -C mujoco --strip-components=1
  rm -f mujoco.tar.gz mujoco.tar.gz.sha256
  # Keep headers, libraries and licences only.
  rm -rf mujoco/bin mujoco/sample mujoco/model mujoco/simulate mujoco/wasm
  touch mujoco/.fetched-$MUJOCO_VERSION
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

echo "thirdparty: godot-cpp $GODOT_CPP_TAG, MuJoCo $MUJOCO_VERSION, Menagerie ${MENAGERIE_COMMIT:0:10}"
