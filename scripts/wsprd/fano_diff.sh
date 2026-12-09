#!/usr/bin/env bash
# Is WSJT-X's fano.c of one tag the same function as another's? Builds scripts/wsprd/fano_diff.c against each tag's lib/wsprd/{fano.c,tab.c} (from `git archive`), runs both and compares
# their outputs byte for byte. Used for #786 (beta11 -> beta13: "bit-exact"). Exit 0 when identical.
#
#   scripts/wsprd/fano_diff.sh [tag-a] [tag-b] [WSJT-X-dir]       (v3.3.0-beta11 v3.3.0-beta13 ../WSJT-X)
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
A="${1:-v3.3.0-beta11}"; B="${2:-v3.3.0-beta13}"; W="${3:-$HERE/../../../WSJT-X}"
TMP="$(mktemp -d)"; trap 'rm -rf "$TMP"' EXIT
for t in "$A" "$B"; do
  mkdir -p "$TMP/$t"
  git -C "$W" archive "$t" lib/wsprd | tar -x -C "$TMP/$t"
  gcc -O2 -w -I"$TMP/$t/lib/wsprd" "$HERE/fano_diff.c" "$TMP/$t/lib/wsprd/fano.c" "$TMP/$t/lib/wsprd/tab.c" -o "$TMP/$t.bin"
  "$TMP/$t.bin" > "$TMP/$t.out"
  echo "$t: $(wc -l < "$TMP/$t.out") inputs, $(grep -c '^0 ' "$TMP/$t.out") decoded, sha $(shasum "$TMP/$t.out" | cut -c1-12)"
done
cmp "$TMP/$A.out" "$TMP/$B.out" && echo "fano.c of $A and $B: identical on every input"
