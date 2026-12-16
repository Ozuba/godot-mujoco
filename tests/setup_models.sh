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
  # Composition test (M2): the arm without hand, the hand alone, and the hand-merged arm; the Go2
  # without its floor (interaction demo).
  for f in panda_nohand hand panda go2; do
    [ -f "$src/$f.xml" ] && cp "$src/$f.xml" "$dst/$f.mjcf"
  done
  cp "$src/LICENSE" "$dst/LICENSE"
done
# Scene import (M6): the panda again, imported as an editable scene instead of a model resource.
panda="$PROJECT/models/menagerie/franka_emika_panda"
cp "$panda/panda.mjcf" "$panda/panda_scene.mjcf"
[ -f "$panda/panda_scene.mjcf.import" ] || printf '[remap]\n\nimporter="godot_mujoco.mjcf_scene"\ntype="PackedScene"\n' > "$panda/panda_scene.mjcf.import"
# MuJoCo's humanoid (performance test).
mkdir -p "$PROJECT/models/humanoid"
cp "$ROOT/thirdparty/models/humanoid.xml" "$PROJECT/models/humanoid/humanoid.mjcf"
echo "models linked into $PROJECT/models/menagerie"
# The demo's scenes reference these models by UID, but the models aren't in git: a fresh checkout would import
# them under new random UIDs, and exports (which follow UIDs) would leave them out. Seed their .import files
# with the UIDs the scenes use; Godot keeps a UID it finds there.
pin_uid() {
  local f="$PROJECT/$1.import"
  [ -f "$PROJECT/$1" ] && [ ! -f "$f" ] && printf '[remap]\n\nimporter="godot_mujoco.mjcf"\ntype="MujocoModel"\nuid="%s"\n' "$2" > "$f"
  return 0
}
pin_uid models/menagerie/franka_emika_panda/scene.mjcf uid://cg8v6sh3h7ov0
pin_uid models/menagerie/unitree_go2/scene.mjcf uid://bkq3kcj0ew3ha
pin_uid models/menagerie/franka_emika_panda/panda.mjcf uid://c3xrdsb316w12
pin_uid models/menagerie/unitree_go2/go2.mjcf uid://ucchlc7nlgag
pin_uid models/humanoid/humanoid.mjcf uid://ckcvrd1cgd655
