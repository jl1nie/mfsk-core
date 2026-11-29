#!/usr/bin/env bash
# How many of N noisy one-frame signals each WSJT-X JTTY tag's rjtty decodes, per carrier frequency, at the receiver's sensitivity edge (-16 dB):
# the measurement of WSJT-X v3.3.0-beta11's fixed search channels (#767 A3 step 0), beta6 against beta11.
#
#   scripts/jttysim/boundary_sweep.sh <dir-of-built-tag> [<dir-of-built-tag> ...]      each one made by
#       JTTY_TARGETS="sjtty rjtty" JTTY_TAG=<tag> scripts/build_jttysim.sh ../WSJT-X <dir>
# The recordings are made with the FIRST tree's sjtty (deterministic), then every tree's rjtty decodes them: `rjtty 4.6 0 384 1500 <ftol>` with ftol 50 and 1000.
set -euo pipefail
WORK="$(mktemp -d)"; trap 'find "$WORK" -mindepth 1 -delete; rmdir "$WORK"' EXIT
SJTTY="$1/build/sjtty"
FREQS="1100 1190 1198 1202 1210 1290 1490 1498 1502 1510 1590 1790 1798 1802 1810 1900 1500"
N=10
for f0 in $FREQS; do
  mkdir "$WORK/f$f0"
  (cd "$WORK/f$f0" && "$SJTTY" "CQ K1ABC CQ" "$f0" 0.3 AW 0 384 "$N" -16 >/dev/null 2>&1)
done
for ft in 50 1000; do
  for t in "$@"; do
    tot=0; line=""
    for f0 in $FREQS; do
      n=$(cd "$WORK/f$f0" && for w in *.wav; do "$t/build/rjtty" 4.6 0 384 1500 "$ft" "$w" 2>&1 | grep -c "CQ K1ABC CQ" || true; done | awk '{s+=$1} END{print s}')
      line="$line $f0:$n"; tot=$((tot + n))
    done
    echo "ftol=$ft $(basename "$t") total=$tot/$((N * $(wc -w <<<"$FREQS"))) |$line"
  done
done
