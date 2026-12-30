#!/usr/bin/env bash
# Collect the browser demo in one folder:  scripts/build_web.sh OUTPUT_DIR
# (no __init__.py: GitHub Pages drops files that start with an underscore)
set -euo pipefail
mkdir -p "$1/fleet"
out="$(cd "$1" && pwd)"
cd "$(dirname "$0")/.."
cp web/index.html "$out/"
for f in bus layout master vda5050 vehicle web; do cp "fleet/$f.py" "$out/fleet/"; done
