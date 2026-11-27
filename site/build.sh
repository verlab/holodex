#!/usr/bin/env bash
# Assemble the GitHub Pages site into _site/ (used by .github/workflows/pages.yml).
# Preview locally:  bash site/build.sh && python3 -m http.server -d _site 8000
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
OUT="${1:-$ROOT/_site}"
rm -rf "$OUT"
mkdir -p "$OUT/docs" "$OUT/hardware/upgrade-2026-11"
cp -r "$ROOT/site/." "$OUT/"
rm -f "$OUT/build.sh"
cp "$ROOT"/docs/*.md "$OUT/docs/"
cp -r "$ROOT/docs/media" "$OUT/docs/"
cp "$ROOT/hardware/upgrade-2026-11/README.md" "$OUT/hardware/upgrade-2026-11/"
touch "$OUT/.nojekyll"
echo "site in $OUT"
