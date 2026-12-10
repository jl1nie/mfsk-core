#!/usr/bin/env bash
# Q65 tier-C corpora by use case (#796). One call writes one task's cells:
#
#   scripts/gen_q65_usecase_wavs.sh <task> [q65sim-path] [out-dir]
#
#   task   u1  Rx frequency known, single period, AWGN, CQ message (what `jt9 -f 1500 -F 20` does by default)
#          u2  EME: a QSO message, DT 2.5 s, Doppler spread (a share of the tone spacing)
#          u3  ionoscatter / rainscatter: CQ, DT 0, larger spread, the sub-modes built for it
#          u5  a crowded band: 3-6 stations in one file (the skimmer, no Rx frequency)
#   (u4, the averaging sequences, and u6, drift, have their own generators: the sequences keep q65sim's file names.)
#
# WHAT IS DIFFERENT FROM gen_q65_sweep_wavs.sh (q65_sweep, 2026-09)
#   * the signal is not at the Rx frequency: trials 1-5 sit at 1500-13 Hz, 6-10 at 1500, 11-15 at 1500+7 Hz, so a
#     decoder that finds a signal only where it was told to look does not pass;
#   * the three offsets draw their noise independently: q65sim's noise runs on through the files of one call, so the
#     block j of 5 trials is the last 5 files of a call that wrote 5*j (the others are discarded);
#   * u2 puts the signal 2.5 s late (an EME echo), u2/u3 spread it, u5 puts several stations in the file.
#
# `q65sim` is the one built from the release the baseline is measured against (scripts/build_jt9_upstream.sh builds it with
# jt9); its waveforms equalled the older ~/wsjtx-build one's byte for byte on 2026-12-11 (AWGN, spread, drift, 3 signals, QSO).
#
# File name:  q65_<task>_<submode>_<awgn|f<spread Hz>>[_n<stations>]_<snr tag>_<trial 01..15>.wav
#   SNR grid: OFFSETS (dB re the analytical threshold of the period, as gen_q65_sweep_wavs.sh) -- the spread costs
#   sensitivity, so u2/u3 override it per submode below; TRIALS (default 15, 5 at 120 s and longer) must be a multiple of 3.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
# shellcheck source=lib/corpus-stamp.sh
source "$SCRIPT_DIR/lib/corpus-stamp.sh"

TASK="${1:?usage: gen_q65_usecase_wavs.sh <u1|u2|u3|u5> [q65sim] [out-dir]}"
Q65SIM="${2:-$REPO_ROOT/target/upstream/build-v3.3.0-beta13/q65sim}"
OUT_DIR="${3:-$REPO_ROOT/embedded-poc/assets/q65_${TASK}_sweep}"
JOBS="${JOBS:-$(nproc 2>/dev/null || sysctl -n hw.ncpu 2>/dev/null || echo 1)}"
TRIALS="${TRIALS:-15}"
SUBMODES="${SUBMODES:-}"

[[ -x "$Q65SIM" ]] || { echo "error: q65sim not found at $Q65SIM (scripts/build_jt9_upstream.sh)" >&2; exit 1; }
Q65SIM="$(cd "$(dirname "$Q65SIM")" && pwd)/$(basename "$Q65SIM")"
mkdir -p "$OUT_DIR"
OUT_DIR="$(cd "$OUT_DIR" && pwd)"
corpus_preflight "$OUT_DIR" "$Q65SIM" deterministic

# Cell table, one line per (submode, spread), `|`-separated:
#   submode|period|letter|spread_Hz|dt_s|message|stations|threshold_dB|offsets
# The spread is a share of the tone spacing (baud * 2^letter, baud = 12000/nsps): 0.3 and 1.0 of it; u1 has none.
# Threshold is the AWGN one of gen_q65_sweep_wavs.sh (-21 / -24 / -27 / -30 / -35 by period). Offsets are re it.
CQ="CQ JL1NIE PM95"
QSO="K1ABC JA1ABC -15"
GRID_AWGN="9 6 3 2 1 0 -1 -2 -3 -5 -7"
case "$TASK" in
  u1)
    CELLS=(
      "a15|15|A|0|0|$CQ|1|-21|$GRID_AWGN"   "a30|30|A|0|0|$CQ|1|-24|$GRID_AWGN"   "a60|60|A|0|0|$CQ|1|-27|$GRID_AWGN"
      "b60|60|B|0|0|$CQ|1|-27|$GRID_AWGN"   "c60|60|C|0|0|$CQ|1|-27|$GRID_AWGN"   "d60|60|D|0|0|$CQ|1|-27|$GRID_AWGN"
      "e60|60|E|0|0|$CQ|1|-27|$GRID_AWGN"   "d120|120|D|0|0|$CQ|1|-30|$GRID_AWGN" "e120|120|E|0|0|$CQ|1|-30|$GRID_AWGN"
      "a300|300|A|0|0|$CQ|1|-35|$GRID_AWGN"
    ) ;;
  u2)  # DT 2.5 s at 60 s; 0.5 s at 120 s. jt9 b13 cuts a 120 s slot's data short (about 116 s), so the end of a frame that starts late is
       # lost: E120 at -30 dB with the EME search on decodes 23/24 at DT 0, 21/24 at DT 1.0, 3/24 at DT 1.5 and none at 2.0 (2026-12-11,
       # 24 files each). The crate reads the whole slot and decodes them -- recorded in Q65_BENCHMARK.md -- so a later DT at 120 s
       # would measure that cut, not the receiver.
       # spread 0.3x and 1.0x the tone spacing: 60 s B 3.3 Hz, D 13.3, E 26.7; 120 s D 6.0, E 12.0 (baud 0.75 -> spacing 0.75*2^letter)
    CELLS=(
      "a60|60|A|0.5|2.5|$QSO|1|-27|6 4 2 0 -2 -4 -6 -8"      "a60|60|A|1.7|2.5|$QSO|1|-27|6 4 2 0 -2 -4 -6 -8"
      "b60|60|B|1.0|2.5|$QSO|1|-27|6 4 2 0 -2 -4 -6 -8"      "b60|60|B|3.3|2.5|$QSO|1|-27|6 4 2 0 -2 -4 -6 -8"
      "d60|60|D|4.0|2.5|$QSO|1|-27|6 4 2 0 -2 -4 -6 -8"      "d60|60|D|13.3|2.5|$QSO|1|-27|6 4 2 0 -2 -4 -6 -8"
      "e60|60|E|8.0|2.5|$QSO|1|-27|6 4 2 0 -2 -4 -6 -8"      "e60|60|E|26.7|2.5|$QSO|1|-27|6 4 2 0 -2 -4 -6 -8"
      "d120|120|D|1.8|0.5|$QSO|1|-30|6 4 2 0 -2 -4 -6 -8"    "d120|120|D|6.0|0.5|$QSO|1|-30|6 4 2 0 -2 -4 -6 -8"
      "e120|120|E|3.6|0.5|$QSO|1|-30|6 4 2 0 -2 -4 -6 -8"    "e120|120|E|12.0|0.5|$QSO|1|-30|6 4 2 0 -2 -4 -6 -8"
    ) ;;
  u3)  # ionoscatter / rainscatter: CQ, DT 0; the sub-modes that exist for it
    CELLS=(
      "a30|30|A|1.0|0|$CQ|1|-24|6 4 2 0 -2 -4 -6 -8"         "a30|30|A|3.3|0|$CQ|1|-24|6 4 2 0 -2 -4 -6 -8"
      "c60|60|C|2.0|0|$CQ|1|-27|6 4 2 0 -2 -4 -6 -8"         "c60|60|C|6.7|0|$CQ|1|-27|6 4 2 0 -2 -4 -6 -8"
      "d60|60|D|4.0|0|$CQ|1|-27|6 4 2 0 -2 -4 -6 -8"         "d60|60|D|13.3|0|$CQ|1|-27|6 4 2 0 -2 -4 -6 -8"
    ) ;;
  u5)  # several stations: q65sim spaces them nfstep = 100*int(65*baud*2^letter/100 + 0.9999) Hz around 1500, which fits
       # 6 stations at A, 4 at B, 2 at D (1050 and 1950 Hz). A third D station would sit at 2400 Hz, where jt9 b13's wide-band search is blind
       # (a Q65 whose top tone is above ~3.1 kHz is decoded only at the Rx frequency, 2026-12-11: D60 at 2400 Hz decodes at -f 2400 and
       # never at -f 1500, at 0 dB too; -L/-H do not change it) and the crate is not -- recorded in Q65_BENCHMARK.md; the message differs per station (q65sim replaces two characters)
    CELLS=(
      "a60|60|A|0|0|$CQ|6|-27|$GRID_AWGN"   "b60|60|B|0|0|$CQ|4|-27|$GRID_AWGN"   "d60|60|D|0|0|$CQ|2|-27|$GRID_AWGN"
    ) ;;
  *) echo "error: task $TASK has no generator here" >&2; exit 2 ;;
esac

snr_tag() { local r; r="$(printf '%.0f' "$1")"; if (( r < 0 )); then printf 'm%02d' "$(( -r ))"; else printf 'p%02d' "$r"; fi; }
DELTAS=(-13 0 7)

run_cell() {
  IFS='|' read -r sub period letter fdop dt msg nsig thr offs <<<"$1"
  local snr=$2 trials=$TRIALS tag chan stn=""
  (( period >= 120 )) && trials=$(( TRIALS >= 6 ? 6 : 3 ))
  tag="$(snr_tag "$snr")"
  chan=awgn; [[ "$fdop" != 0 ]] && chan="f$fdop"
  (( nsig > 1 )) && stn="_n$nsig"
  local per=$(( trials / 3 )) missing=0 t
  for t in $(seq 1 "$trials"); do
    [[ -f "$OUT_DIR/q65_${TASK}_${sub}_${chan}${stn}_${tag}_$(printf '%02d' "$t").wav" ]] || missing=1
  done
  (( missing == 0 )) && return 0
  local tmpd; tmpd="$(mktemp -d)"
  ( cd "$tmpd"
    for j in 1 2 3; do
      mkdir "d$j"; ( cd "d$j"
        # q65sim names its files by minute: 000000_<istart/60>.wav (30-300 s) or 000000_<mmss>.wav (15 s), istart = 2*period*(i-1)
        "$Q65SIM" "$msg" "$letter" "$(( 1500 + DELTAS[j-1] ))" "$fdop" "$dt" 0.0 0 "$period" "$nsig" "$(( per * j ))" "$snr" >/dev/null )
      # the last `per` files of the call: noise independent of the other offsets
      local files; mapfile -t files < <(ls "d$j"/*.wav | sort | tail -n "$per")
      local k=0 f
      for f in "${files[@]}"; do
        k=$(( k + 1 ))
        mv "$f" "$OUT_DIR/q65_${TASK}_${sub}_${chan}${stn}_${tag}_$(printf '%02d' $(( (j-1)*per + k ))).wav"
      done
    done )
  rm -rf "$tmpd"
}

jobs_list=()
for cell in "${CELLS[@]}"; do
  IFS='|' read -r sub period letter fdop dt msg nsig thr offs <<<"$cell"
  if [[ -n "$SUBMODES" ]]; then case " $SUBMODES " in *" $sub "*) ;; *) continue ;; esac; fi
  for o in ${OFFSETS:-$offs}; do
    jobs_list+=("$cell"$'\t'"$(echo "$thr + $o" | bc)")
  done
done
echo "task $TASK: ${#jobs_list[@]} cells"
export -f run_cell snr_tag
export TASK Q65SIM OUT_DIR TRIALS
export DELTAS_STR="${DELTAS[*]}"
printf '%s\n' "${jobs_list[@]}" | xargs -P "$JOBS" -d '\n' -I{} bash -c '
  DELTAS=($DELTAS_STR); IFS=$'"'"'\t'"'"' read -r cell snr <<<"$1"; run_cell "$cell" "$snr"' _ {}

# The WAVs are regenerated, not tracked (like q65_sweep's): the directory carries its own .gitignore.
printf '# q65sim-generated use-case sweep WAVs -- regenerate with scripts/gen_q65_usecase_wavs.sh %s\n*.wav\n' "$TASK" > "$OUT_DIR/.gitignore"
corpus_stamp "$OUT_DIR" "$Q65SIM" deterministic "$0"
echo "wrote $(ls "$OUT_DIR"/*.wav | wc -l) files in $OUT_DIR"
