#!/usr/bin/env bash
# Build wspr_pack_c_oracle (scripts/wspr/wspr_pack_c_oracle.c) against a clean export of a WSJT-X tag: lib/wsprd/wspr_pack.c and nhash.c / lookup3.c, compiled from `git archive`, so
# local edits under ../WSJT-X cannot leak in. The tag must have wspr_pack.c (v3.3.0-beta11 and later; `f28bd7b43`).
#
#   scripts/wspr/build_pack_c_oracle.sh [WSJT-X-dir] [out-dir]     (WSPR_TAG defaults to v3.3.0-beta13)
# Output: <out-dir>/wspr_pack_c_oracle (+ exported-commit). Default out-dir: target/wspr-pack-c-oracle.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
REPO_ROOT="$(cd "$HERE/../.." && pwd)"
TAG="${WSPR_TAG:-v3.3.0-beta13}"
WSJTX_DIR="${1:-$REPO_ROOT/../WSJT-X}"
# `realpath -m` is GNU-only: make the directory first, then resolve it
OUT_DIR="${2:-$REPO_ROOT/target/wspr-pack-c-oracle}"; mkdir -p "$OUT_DIR"; OUT_DIR="$(cd "$OUT_DIR" && pwd)"
git -C "$WSJTX_DIR" rev-parse --verify --quiet "$TAG^{commit}" >/dev/null \
  || { echo "tag $TAG not found in $WSJTX_DIR" >&2; exit 1; }
SRC="$OUT_DIR/src"
mkdir -p "$OUT_DIR"
[ -d "$SRC" ] && find "$SRC" -mindepth 1 -delete
mkdir -p "$SRC"
git -C "$WSJTX_DIR" archive "$TAG" lib | tar -x -C "$SRC"
git -C "$WSJTX_DIR" rev-parse "$TAG^{commit}" > "$OUT_DIR/exported-commit"
LIB="$SRC/lib"
gcc -O0 -w -I"$LIB/wsprd" "$HERE/wspr_pack_c_oracle.c" "$LIB/wsprd/wspr_pack.c" "$LIB/wsprd/nhash.c" "$LIB/lookup3.c" -o "$OUT_DIR/wspr_pack_c_oracle"
echo "built $OUT_DIR/wspr_pack_c_oracle ($TAG $(cat "$OUT_DIR/exported-commit"))"
