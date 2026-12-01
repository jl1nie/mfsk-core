#!/usr/bin/env bash
# Needs the upstream jt9 of the reference: scripts/build_jt9_upstream.sh ../WSJT-X v3.3.0-beta6 (target/upstream/build-v3.3.0-beta6/jt9). Checked 2026-12-01: on the 22 vendored slots this reproduces tests/fixtures/ft8_lib_jt9_beta6.tsv exactly (402 of 402, 22 of 22 slots); a jt9 built from the local WSJT-X checkout (2.7.0) does not (7 of 22).
# genref.sh <jt9> <out.tsv> <wav>...   file<TAB>freq<TAB>dt<TAB>snr<TAB>message  (jt9 -8 -d 3 -L 200 -H 3000, a scratch dir per slot)
J=$1; O=$2; shift 2; : > "$O"
for w in "$@"; do
  n=$(basename "$w" .wav); d=$(mktemp -d -p "$CLAUDE_JOB_DIR/tmp/jt9run")
  ( cd "$d" && "$J" -8 -d 3 -L 200 -H 3000 -a . -t . "$w" 2>/dev/null ) | grep -E '^[0-9]{6}\s+-?[0-9]+\s+-?[0-9.]+\s+[0-9]+\s+~' | \
    awk -v n="$n" '{snr=$2; dt=$3; f=$4; $1=$2=$3=$4=$5=""; sub(/^ +/,""); sub(/ +$/,""); sub(/ +\?$/,""); sub(/ +[aA][0-9]$/,""); sub(/ +\?$/,""); printf "%s\t%s\t%s\t%s\t%s\n", n, f, dt, snr, $0}' >> "$O"
  rm -rf "$d"
done
