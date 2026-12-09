#!/usr/bin/env bash
# Build wspr_fading_oracle (scripts/wsprd/wspr_fading_oracle.c) against a clean export of a WSJT-X tag: lib/wsprd/wspr_noncoherent.c and wspr_demodulation.c,
# compiled from `git archive`, so local edits under ../WSJT-X cannot leak in. Same shape as build_oracle.sh.
#
#   scripts/wsprd/build_fading_oracle.sh [WSJT-X-dir] [out-dir]     (WSPRD_TAG defaults to v3.3.0-beta13)
# Output: <out-dir>/wspr_fading_oracle (+ exported-commit). Run: wspr_fading_oracle in.bin out.bin (formats in the .c file).
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
REPO_ROOT="$(cd "$HERE/../.." && pwd)"
TAG="${WSPRD_TAG:-v3.3.0-beta13}"
WSJTX_DIR="${1:-$REPO_ROOT/../WSJT-X}"
# `realpath -m` is GNU-only: make the directory first, then resolve it
OUT_DIR="${2:-$REPO_ROOT/target/wspr-fading-oracle}"; mkdir -p "$OUT_DIR"; OUT_DIR="$(cd "$OUT_DIR" && pwd)"
git -C "$WSJTX_DIR" rev-parse --verify --quiet "$TAG^{commit}" >/dev/null \
  || { echo "tag $TAG not found in $WSJTX_DIR" >&2; exit 1; }
SRC="$OUT_DIR/src"
mkdir -p "$OUT_DIR"
[ -d "$SRC" ] && find "$SRC" -mindepth 1 -delete
mkdir -p "$SRC"
git -C "$WSJTX_DIR" archive "$TAG" lib | tar -x -C "$SRC"
git -C "$WSJTX_DIR" rev-parse "$TAG^{commit}" > "$OUT_DIR/exported-commit"
LIB="$SRC/lib"
gcc -O2 -fno-fast-math -ffp-contract=off -w -I"$LIB/wsprd" "$HERE/wspr_fading_oracle.c" "$LIB/wsprd/wspr_noncoherent.c" -lm -o "$OUT_DIR/wspr_fading_oracle"
echo "built $OUT_DIR/wspr_fading_oracle ($TAG $(cat "$OUT_DIR/exported-commit"))"
