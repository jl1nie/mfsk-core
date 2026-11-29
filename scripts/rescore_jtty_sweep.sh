#!/usr/bin/env bash
# Score another WSJT-X tag's rjtty on the EXISTING jtty_sweep corpus and write UPSTREAM_RECALL.tsv from it. The recordings stay what scripts/gen_jtty_sweep_wavs.sh made
# (rc1's sjtty, deterministic); only the reference decoder changes. Used for #767 A3: beta11's fixed search channels change what rjtty hears at the sensitivity edge.
#
#   scripts/rescore_jtty_sweep.sh <built-tree> [out-dir]
# <built-tree> is the out-dir of `JTTY_TARGETS="sjtty rjtty" JTTY_TAG=<tag> scripts/build_jttysim.sh ../WSJT-X <built-tree>` (it holds build/rjtty and exported-commit).
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
TREE="$(cd "$1" && pwd)"
OUT_DIR="$(cd "${2:-$REPO_ROOT/embedded-poc/assets/jtty_sweep}" && pwd)"
JOBS="${JOBS:-$(nproc 2>/dev/null || echo 1)}"
TOOLS="$TREE/build"
COMMIT="$(cat "$TREE/exported-commit")"
TAG="$(git -C "$REPO_ROOT/../WSJT-X" describe --tags --exact-match "$COMMIT" 2>/dev/null || echo "$COMMIT")"
MSG="CQ K1ABC CQ"
TRIALS="$(ls "$OUT_DIR"/jtty_awgn_m12_*.wav | wc -l)"

score_one() {
  local f=$1 lines
  lines="$(cd "$OUT_DIR" && "$TOOLS/rjtty" 4.6 0 384 1500 50 "$f" | sed 's/^ *[0-9]* *//' | sed '/^$/d')"
  local ok=0 extra=0 l
  while IFS= read -r l; do
    [[ -z "$l" ]] && continue
    if [[ "$l" == "$MSG" ]]; then ok=1; else extra=$((extra+1)); fi
  done <<<"$lines"
  printf '%s\t%s\t%s\n' "$f" "$ok" "$extra"
}
export -f score_one
export TOOLS OUT_DIR MSG
TSV="$OUT_DIR/UPSTREAM_RECALL.tsv"
{
  printf '# rjtty of WSJT-X %s (%s): rjtty 4.6 0 384 1500 50 over the sjtty corpus (message "%s", f0=1500, dt=0.3, TRIALS=%s; the recordings are rc1 sjtty'"'"'s)\n' "$TAG" "$COMMIT" "$MSG" "$TRIALS"
  printf '# channel\tsnr_db\ttrials\tcorrect\tunexpected_decodes\n'
  ( cd "$OUT_DIR" && ls jtty_*.wav ) | xargs -P "$JOBS" -I{} bash -c 'score_one {}' | sort \
    | awk -F'\t' '{ n=split($1,q,"_");
                    chan=$1; sub(/^jtty_/,"",chan); sub(/_[mp][0-9][0-9]_[0-9][0-9]\.wav$/,"",chan);
                    tag=q[n-1]; snr=substr(tag,2)+0; if (substr(tag,1,1)=="m") snr=-snr;
                    key=chan"\t"snr; tr[key]++; ok[key]+=$2; ex[key]+=$3 }
               END { for (k in tr) print k "\t" tr[k] "\t" ok[k] "\t" ex[k] }' | sort -t$'\t' -k1,1 -k2,2n
} > "$TSV"
echo "Wrote $TSV"
