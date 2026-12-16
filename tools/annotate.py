#!/usr/bin/env python3
"""CI helper: turns the interesting part of a log into one GitHub annotation (the public API shows
annotations; logs need a login). Lines matching the pattern plus the indented lines after them.
  tools/annotate.py LOG [--pattern REGEX] [--exclude REGEX] [--title TITLE] [--max N]"""
import argparse, re

ap = argparse.ArgumentParser()
ap.add_argument("log")
ap.add_argument("--pattern", default=r"FAIL|crashed|died from signal|ERROR|error:|Traceback")
ap.add_argument("--exclude", default=r"Cannot find instance binding callbacks")
ap.add_argument("--title", default="log")
ap.add_argument("--max", type=int, default=80)
a = ap.parse_args()
with open(a.log, errors="replace") as f:
    lines = [l.rstrip("\n") for l in f]
out, keep, skip_at = [], 0, False
for l in lines:
    if a.exclude and re.search(a.exclude, l):
        skip_at = True  # and its "at:" line
        continue
    if skip_at and l.strip().startswith("at:"):
        skip_at = False
        continue
    skip_at = False
    if re.search(a.pattern, l):
        out.append(l)
        keep = 25
    elif keep and (l.startswith((" ", "\t")) or not l.strip()):
        out.append(l)
        keep -= 1
    else:
        keep = 0
out = out[:a.max] or ["(no matching lines)"]
msg = "%0A".join(l.replace("%", "%25").replace("\r", "") for l in out)
print("::error title=%s::%s" % (a.title, msg))
