#!/usr/bin/env bash
# Regenerate exports/*.png from every diagram SVG in the project.
#
#   ./update_pngs.sh            convert SVGs that are newer than their PNG
#   ./update_pngs.sh --all      reconvert everything
#   ./update_pngs.sh --watch    keep running; reconvert whenever an SVG changes
#   ./update_pngs.sh --build    also run tools/diagram_gen (regenerate .drawio/.svg) first
#
# tools/diagram_gen/export_pdf.py writes the vector PDFs
# (exports/*.pdf, page sized so labels print at >= 9 pt); the PNGs are previews only.
#
# Sources:  high_level/*.svg, components/*/*.svg
# Output:   exports/<svg basename>.png
# Converter: rsvg-convert > inkscape > headless Chrome/Chromium (first one found).
# SCALE (default 2) sets the pixel density of the PNGs.

set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT="$ROOT/exports"
SCALE="${SCALE:-2}"
INTERVAL="${INTERVAL:-2}"
mkdir -p "$OUT"

FORCE=0; WATCH=0; BUILD=0
for a in "$@"; do
  case "$a" in
    --all) FORCE=1 ;;
    --watch) WATCH=1 ;;
    --build) BUILD=1 ;;
    -h|--help) sed -n 2,13p "$0"; exit 0 ;;
    *) echo "unknown option: $a" >&2; exit 2 ;;
  esac
done

CHROME=""
for c in google-chrome chromium chromium-browser google-chrome-stable; do
  command -v "$c" >/dev/null 2>&1 && { CHROME="$c"; break; }
done

list_svgs() {
  shopt -s nullglob
  local f
  for f in "$ROOT/high_level/"*.svg "$ROOT/components/"*/*.svg; do
    printf '%s\n' "$f"
  done
}

svg_dim() {  # $1 file, $2 width|height  -> integer
  grep -o -m1 "<svg[^>]*" "$1" | grep -o "$2=\"[0-9.]*" | head -1 | sed 's/.*"//; s/\..*//'
}

convert_one() {
  local svg="$1" png="$2" w h tmp SCALE="$SCALE"
  w=$(svg_dim "$svg" width); h=$(svg_dim "$svg" height)
  # very large sheets (e.g. the combined low-level diagram) render at 1x to keep PNGs manageable
  if [ -n "$w" ] && [ "$w" -gt 4000 ] && [ "$SCALE" -gt 1 ]; then SCALE=1; fi
  if command -v rsvg-convert >/dev/null 2>&1; then
    rsvg-convert --zoom="$SCALE" --background-color=white -o "$png" "$svg"
  elif command -v inkscape >/dev/null 2>&1; then
    inkscape "$svg" --export-type=png --export-filename="$png" \
      --export-dpi=$((96 * SCALE)) --export-background=white >/dev/null 2>&1
  elif [ -n "$CHROME" ]; then
    [ -n "$w" ] && [ -n "$h" ] || { echo "  ! no width/height in $svg" >&2; return 1; }
    tmp="$(mktemp -d)"
    "$CHROME" --headless=new --disable-gpu --hide-scrollbars --no-first-run \
      --user-data-dir="$tmp" --force-device-scale-factor="$SCALE" \
      --window-size="$w,$h" --screenshot="$png" "file://$svg" >/dev/null 2>&1
    rm -rf "$tmp"
  else
    echo "No SVG converter found (install librsvg2-bin, inkscape or Chrome)." >&2
    exit 1
  fi
}

sync_once() {
  local n=0 svg png
  while IFS= read -r svg; do
    png="$OUT/$(basename "${svg%.svg}").png"
    if [ "$FORCE" = 1 ] || [ ! -f "$png" ] || [ "$svg" -nt "$png" ]; then
      echo "  $(realpath --relative-to="$ROOT" "$svg") -> exports/$(basename "$png")"
      convert_one "$svg" "$png" && n=$((n + 1))
    fi
  done < <(list_svgs)
  [ "$n" -gt 0 ] && echo "updated $n PNG(s)" || true
}

run_build() {
  if [ "$BUILD" = 1 ]; then
    python3 "$ROOT/tools/diagram_gen/build.py" | grep -E "ERR|ALL OK|ERRORS" || true
    python3 "$ROOT/tools/diagram_gen/datadict.py" || true
  fi
  if [ -n "$CHROME" ]; then
    python3 "$ROOT/tools/diagram_gen/export_pdf.py" | tail -1 || true
  fi
}

run_build
sync_once
if [ "$WATCH" = 1 ]; then
  FORCE=0
  echo "watching for SVG changes every ${INTERVAL}s (Ctrl-C to stop)"
  while sleep "$INTERVAL"; do sync_once; done
fi
