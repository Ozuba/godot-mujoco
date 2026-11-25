#!/usr/bin/env python3
# Fails if any class, method, member, signal or constant in doc_classes/ has no description.
# Regenerate the skeletons after API changes (keeps existing text):
#   cd tests/project && $GODOT --headless --path . --doctool ../.. --gdextension-docs
import glob, os, sys
import xml.etree.ElementTree as ET

root = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "doc_classes")
empty = []
for f in sorted(glob.glob(os.path.join(root, "*.xml"))):
    r = ET.parse(f).getroot()
    n = r.get("name")
    for tag in ("brief_description", "description"):
        if not (r.findtext(tag) or "").strip():
            empty.append(f"{n} ({tag})")
    for tag in ("method", "signal"):
        for el in r.iter(tag):
            if not (el.findtext("description") or "").strip():
                empty.append(f"{n}.{el.get('name')} ({tag})")
    for tag in ("member", "constant"):
        for el in r.iter(tag):
            if not (el.text or "").strip():
                empty.append(f"{n}.{el.get('name')} ({tag})")
print(f"{len(glob.glob(os.path.join(root, '*.xml')))} classes, {len(empty)} undocumented")
for e in empty:
    print("  " + e)
sys.exit(1 if empty else 0)
