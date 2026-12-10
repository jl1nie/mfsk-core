#!/usr/bin/env bash
# Q65 averaging corpus (#796, task q65/u4): SEQUENCES of 5 periods of the same QSO message, each period with its own noise,
# a few dB BELOW the single-period threshold, so that a decode needs the periods added up.
#
#   scripts/gen_q65_averaging_wavs.sh [q65sim-path] [out-dir]
#
# File name:  q65_u4_<submode>_<awgn|f<spread Hz>>_<snr tag>_s<sequence 01..09>_p<period 1..5>.wav
#   A sequence is the 5 files with the same `s`; `p1` .. `p5` are consecutive periods. 9 sequences per cell: 1-3 at 1500-13 Hz,
#   4-6 at 1500 Hz, 7-9 at 1500+7 Hz (the same offsets as gen_q65_usecase_wavs.sh; independent noise per offset).
#   `jt9` wants the files of one sequence under `<yymmdd>_<hhmm>.wav` names two slots apart (`q65sim`'s own naming: the
#   averaging only joins periods of the same parity); scripts/upstream-baseline.py makes them, the corpus does not carry them.
#   SNR grid: SNRS (dB, absolute) per submode below, from the single-period threshold down to 12 dB under it.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
# shellcheck source=lib/corpus-stamp.sh
source "$SCRIPT_DIR/lib/corpus-stamp.sh"

Q65SIM="${1:-$REPO_ROOT/target/upstream/build-v3.3.0-beta13/q65sim}"
OUT_DIR="${2:-$REPO_ROOT/embedded-poc/assets/q65_u4_sweep}"
JOBS="${JOBS:-$(nproc 2>/dev/null || sysctl -n hw.ncpu 2>/dev/null || echo 1)}"
[[ -x "$Q65SIM" ]] || { echo "error: q65sim not found at $Q65SIM (scripts/build_jt9_upstream.sh)" >&2; exit 1; }
Q65SIM="$(cd "$(dirname "$Q65SIM")" && pwd)/$(basename "$Q65SIM")"
mkdir -p "$OUT_DIR"; OUT_DIR="$(cd "$OUT_DIR" && pwd)"
corpus_preflight "$OUT_DIR" "$Q65SIM" deterministic

MSG="K1ABC JA1ABC -15"
PERIODS=5          # periods per sequence
PER_DELTA=3        # sequences per offset
DELTAS=(-13 0 7)
# submode|period|letter|spread_Hz|SNRs (dB). Thresholds (single period, AWGN): 30 s -24, 60 s -27 -- the spread costs ~1-3 dB more.
CELLS=(
  "a30|30|A|0|-26 -28 -30 -32 -34 -36"
  "a60|60|A|0|-29 -31 -33 -35 -37 -39"
  "d60|60|D|0|-29 -31 -33 -35 -37 -39"
  "d60|60|D|4.0|-29 -31 -33 -35 -37 -39"
)

snr_tag() { local r; r="$(printf '%.0f' "$1")"; if (( r < 0 )); then printf 'm%02d' "$(( -r ))"; else printf 'p%02d' "$r"; fi; }

run_cell() {
  IFS='|' read -r sub period letter fdop _ <<<"$1"; local snr=$2 tag chan=awgn
  tag="$(snr_tag "$snr")"; [[ "$fdop" != 0 ]] && chan="f$fdop"
  local total=$(( PER_DELTA * 3 )) s missing=0
  for s in $(seq 1 "$total"); do
    for p in $(seq 1 "$PERIODS"); do
      [[ -f "$OUT_DIR/q65_u4_${sub}_${chan}_${tag}_s$(printf '%02d' "$s")_p${p}.wav" ]] || missing=1
    done
  done
  (( missing == 0 )) && return 0
  local tmpd; tmpd="$(mktemp -d)"
  ( cd "$tmpd"
    local per=$(( PER_DELTA * PERIODS )) j
    for j in 1 2 3; do
      mkdir "d$j"
      ( cd "d$j"; "$Q65SIM" "$MSG" "$letter" "$(( 1500 + DELTAS[j-1] ))" "$fdop" 0.0 0.0 0 "$period" 1 "$(( per * j ))" "$snr" >/dev/null )
      local files; mapfile -t files < <(ls "d$j"/*.wav | sort | tail -n "$per")
      local k=0 f
      for f in "${files[@]}"; do
        local seq=$(( (j-1) * PER_DELTA + k / PERIODS + 1 )) p=$(( k % PERIODS + 1 ))
        k=$(( k + 1 ))
        mv "$f" "$OUT_DIR/q65_u4_${sub}_${chan}_${tag}_s$(printf '%02d' "$seq")_p${p}.wav"
      done
    done )
  rm -rf "$tmpd"
}

jobs_list=()
for cell in "${CELLS[@]}"; do
  IFS='|' read -r _ _ _ _ snrs <<<"$cell"
  for snr in $snrs; do jobs_list+=("$cell"$'\t'"$snr"); done
done
echo "averaging: ${#jobs_list[@]} cells"
export -f run_cell snr_tag
export Q65SIM OUT_DIR MSG PERIODS PER_DELTA DELTAS_STR="${DELTAS[*]}"
printf '%s\n' "${jobs_list[@]}" | xargs -P "$JOBS" -d '\n' -I{} bash -c '
  DELTAS=($DELTAS_STR); IFS=$'"'"'\t'"'"' read -r cell snr <<<"$1"; run_cell "$cell" "$snr"' _ {}

printf '# q65sim-generated averaging sweep WAVs -- regenerate with scripts/gen_q65_averaging_wavs.sh\n*.wav\n' > "$OUT_DIR/.gitignore"
corpus_stamp "$OUT_DIR" "$Q65SIM" deterministic "$0"
echo "wrote $(ls "$OUT_DIR"/*.wav | wc -l) files in $OUT_DIR"
