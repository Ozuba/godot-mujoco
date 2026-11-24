#!/usr/bin/env bash
# Links the fetched Menagerie models into a Godot project (default: tests/project).
# Each model gets copies of its XML files, scene.mjcf (the import entry point; .xml files are
# only imported with physics/mujoco/import_xml on), and a symlink to its assets. The assets get
# a .gdignore: Godot doesn't need to import them, the MuJoCo importer reads them directly.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PROJECT="${1:-$ROOT/tests/project}"
for model in franka_emika_panda unitree_go2; do
  src="$ROOT/thirdparty/menagerie/$model"
  dst="$PROJECT/models/menagerie/$model"
  mkdir -p "$dst"
  touch "$src/assets/.gdignore"
  ln -sfn "$src/assets" "$dst/assets"
  cp "$src"/*.xml "$dst/"
  cp "$src/scene.xml" "$dst/scene.mjcf"
  cp "$src/LICENSE" "$dst/LICENSE"
done
echo "models linked into $PROJECT/models/menagerie"
