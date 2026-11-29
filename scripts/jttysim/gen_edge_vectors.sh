#!/usr/bin/env bash
# The six recordings of embedded-poc/assets/golden/jtty/edge/ and their EDGE.tsv: sjtty (beta11's, deterministic) `CQ K1ABC CQ` at -16 dB, ten noise realisations per carrier
# (the recordings of scripts/jttysim/boundary_sweep.sh), of which these six: four that beta11's rjtty decodes and beta6's does not (carriers 1100, 1190, 1802, 1900 Hz, away from
# the two channels beta6 had), one both decode (1498) and one neither does (1100). `rjtty 4.6 0 384 1500 50` of both tags says which; EDGE.tsv records both answers.
#
#   scripts/jttysim/gen_edge_vectors.sh <beta6-tree> <beta11-tree>      (trees: see boundary_sweep.sh)
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
OUT="$(cd "$HERE/../.." && pwd)/embedded-poc/assets/golden/jtty/edge"
B6="$1/build/rjtty"; B11="$2/build/rjtty"; SJTTY="$2/build/sjtty"
COMMIT11="$(cat "$2/exported-commit")"; COMMIT6="$(cat "$1/exported-commit")"
WORK="$(mktemp -d)"; trap 'find "$WORK" -mindepth 1 -delete; rmdir "$WORK"' EXIT
mkdir -p "$OUT"
# carrier | index of the realisation
PICKS=("1100 4" "1190 1" "1802 5" "1900 1" "1498 2" "1100 1")
{
  printf '# rjtty 4.6 0 384 1500 50 of WSJT-X v3.3.0-beta6 (%s) and v3.3.0-beta11 (%s) on sjtty (beta11) "CQ K1ABC CQ" recordings, -16 dB, dt 0.3, nsps 384\n' "$COMMIT6" "$COMMIT11"
  printf '# file\tcarrier_hz\tbeta6_decodes\tbeta11_decodes\tbeta11_f1\n'
  for p in "${PICKS[@]}"; do
    read -r f0 idx <<<"$p"
    d="$WORK/f$f0"; mkdir -p "$d"
    (cd "$d" && "$SJTTY" "CQ K1ABC CQ" "$f0" 0.3 AW 0 384 10 -16 >/dev/null 2>&1)
    src="$d/$(printf '000000_%06d.wav' "$idx")"
    name="f${f0}_$(printf '%02d' "$idx").wav"
    cp "$src" "$OUT/$name"
    a="$(cd "$OUT" && "$B6" 4.6 1 384 1500 50 "$name" 2>&1 | grep -ac 'CQ K1ABC CQ' || true)"
    b="$(cd "$OUT" && "$B11" 4.6 1 384 1500 50 "$name" 2>&1 | { grep -a 'CQ K1ABC CQ' || true; } | awk '{print $9}' | head -1)"
    printf '%s\t%s\t%s\t%s\t%s\n' "$name" "$f0" "$((a > 0))" "$([ -n "$b" ] && echo 1 || echo 0)" "${b:--}"
  done
} > "$OUT/EDGE.tsv"
cat "$OUT/EDGE.tsv"
