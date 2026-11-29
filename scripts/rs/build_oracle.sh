#!/usr/bin/env bash
# Build rs_erasure_oracle (scripts/rs/rs_erasure_oracle.c) against a clean export of a WSJT-X tag: lib/ftrsd/{decode_rs,encode_rs,init_rs}.c compiled from
# `git archive` (BIGSYM: the int build, `int.h`), so local edits under ../WSJT-X cannot leak in. Same shape as scripts/wsprd/build_fading_oracle.sh.
#
#   scripts/rs/build_oracle.sh [WSJT-X-dir] [out-dir]     (RS_TAG defaults to v3.3.0-beta11)
# Output: <out-dir>/rs_erasure_oracle (+ exported-commit). Run: rs_erasure_oracle in.bin out.bin (formats in the .c file).
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
REPO_ROOT="$(cd "$HERE/../.." && pwd)"
TAG="${RS_TAG:-v3.3.0-beta11}"
WSJTX_DIR="${1:-$REPO_ROOT/../WSJT-X}"
OUT_DIR="$(realpath -m "${2:-$REPO_ROOT/target/rs-erasure-oracle-$TAG}")"
git -C "$WSJTX_DIR" rev-parse --verify --quiet "$TAG^{commit}" >/dev/null \
  || { echo "tag $TAG not found in $WSJTX_DIR" >&2; exit 1; }
SRC="$OUT_DIR/src"
mkdir -p "$OUT_DIR"
[ -d "$SRC" ] && find "$SRC" -mindepth 1 -delete
mkdir -p "$SRC"
git -C "$WSJTX_DIR" archive "$TAG" lib/ftrsd | tar -x -C "$SRC"
git -C "$WSJTX_DIR" rev-parse "$TAG^{commit}" > "$OUT_DIR/exported-commit"
F="$SRC/lib/ftrsd"
gcc -O2 -w -DBIGSYM -I"$F" "$HERE/rs_erasure_oracle.c" "$F/decode_rs.c" "$F/encode_rs.c" "$F/init_rs.c" -o "$OUT_DIR/rs_erasure_oracle"
echo "built $OUT_DIR/rs_erasure_oracle ($TAG $(cat "$OUT_DIR/exported-commit"))"
