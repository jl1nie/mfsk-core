#!/usr/bin/env bash
# Generate q65sim WAV files for an AWGN SNR sweep across all ten
# sub-mode ZSTs this crate actually wires (Q65a15, Q65a30, Q65a60,
# Q65b60, Q65c60, Q65d60, Q65e60, Q65d120, Q65e120, Q65a300). WSJT-X's
# Q65 also supports other (period, sub-mode) combinations this crate
# doesn't implement (e.g. 15B/15C, 30B/30C/30D, most of 120/300's
# B/C/D/E letters), so this sweep intentionally covers only the ten
# that exist -- mirroring the scoping call made for the JT65/JT9
# sweeps (validate what's shipped, not a hypothetical superset).
#
# Usage:
#   scripts/gen_q65_sweep_wavs.sh [q65sim-path] [out-dir]
#
# q65sim has a real CMakeLists.txt target (unlike jt9sim), so build it
# via the full WSJT-X CMake build:
#   cmake --build ~/wsjtx-build --target q65sim -j"$(nproc)"
#
# A Doppler-spread (fading) corpus, for the sub-modes built for it: `FDOP=5 SUBMODES="d60 e60 d120 e120" scripts/gen_q65_sweep_wavs.sh
# <q65sim> embedded-poc/assets/q65_fading_sweep` (and again with FDOP=20). `FDOP` is q65sim's Doppler spread in Hz; the files are named
# `q65_<submode>_f<FDOP>_...` and the SNR grid is `OFFSETS`, which for a fading corpus should reach lower than the AWGN default (the spread costs
# sensitivity). One FDOP per call, into the same dir; `q65_fading_snr_sweep` reads it.
#
# File naming:  q65_<submode>_<awgn|f<FDOP>>_<snr_tag>_<trial>.wav
#   submode:  a15 | a30 | a60 | b60 | c60 | d60 | e60 | d120 | e120 | a300
#   snr_tag:  m27 = -27 dB, p05 = +5 dB
#   trial:    01..TRIALS
#
# Per-submode SNR grids are centred on q65params.f90's analytical
# threshold formula (`-27 + 10*log10(7200/nsps)`, which depends only
# on T/R period, not sub-mode letter -- under pure AWGN the wider tone
# spacing of B/C/D/E doesn't change matched-filter sensitivity, only
# Doppler/fading tolerance): -21 dB for the 15 s period (a15), -24 dB
# for the 30 s period (a30), -27 dB for all five 60 s sub-modes
# (a60/b60/c60/d60/e60), -30 dB for the 120 s period (d120/e120),
# -35 dB for the 300 s period (a300). Note: WSJT-X's own audio files
# get proportionally longer at longer periods (300 s = 3.6M samples),
# so this sweep's wall-clock cost grows accordingly.
#
# Existing files are skipped (safe to re-run after widening the grid).
# Jobs run in parallel (JOBS env var, default: nproc).
# Trials per cell: TRIALS env var, default 15. Raising it does not
# extend an existing corpus: a cell is skipped only when every trial is
# already there, so an incomplete one is regenerated whole (the
# simulator is invoked once for all TRIALS, drawing the whole cell in
# one sequence) so every trial index in it gets a different signal than
# before. Regenerating a cell at the *same* TRIALS is reproducible: this
# simulator never calls sgran() upstream, so it is already deterministic
# and MFSK_SIM_SEED does not reach it. Generate into a separate out-dir
# (2nd positional arg) rather than in place.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"

Q65SIM="${1:-$HOME/wsjtx-build/q65sim}"
OUT_DIR="${2:-$REPO_ROOT/embedded-poc/assets/q65_sweep}"
JOBS="${JOBS:-$(nproc 2>/dev/null || sysctl -n hw.ncpu 2>/dev/null || echo 1)}"

[[ -x "$Q65SIM" ]] && Q65SIM="$(cd "$(dirname "$Q65SIM")" && pwd)/$(basename "$Q65SIM")"
mkdir -p "$OUT_DIR"
OUT_DIR="$(cd "$OUT_DIR" && pwd)"

if [[ ! -x "$Q65SIM" ]]; then
  echo "error: q65sim not found at $Q65SIM" >&2
  echo "Build it with: cmake --build ~/wsjtx-build --target q65sim -j\$(nproc)" >&2
  exit 1
fi

FDOP="${FDOP:-0}"
CHAN="awgn"
[[ "$FDOP" != "0" ]] && CHAN="f$FDOP"
MSG="CQ JL1NIE PM95"
F0=1500
TRIALS="${TRIALS:-15}"

# submode:period:letter:threshold_dB
CONFIGS=(
  "a15:15:A:-21"
  "a30:30:A:-24"
  "a60:60:A:-27"
  "b60:60:B:-27"
  "c60:60:C:-27"
  "d60:60:D:-27"
  "e60:60:E:-27"
  "d120:120:D:-30"
  "e120:120:E:-30"
  "a300:300:A:-35"
)

# Only these sub-modes, if SUBMODES is set (space separated).
if [[ -n "${SUBMODES:-}" ]]; then
  KEEP=()
  for C in "${CONFIGS[@]}"; do
    for M in $SUBMODES; do [[ "${C%%:*}" == "$M" ]] && KEEP+=("$C"); done
  done
  CONFIGS=("${KEEP[@]}")
fi

# Offsets (dB) relative to each config's analytical threshold.
OFFSETS="${OFFSETS:-9 6 3 2 1 0 -1 -2 -3 -5 -7}"

snr_tag() {
  local snr=$1
  local rounded
  rounded="$(printf '%.0f' "$snr")"
  if (( rounded < 0 )); then
    printf "m%02d" "$(( -rounded ))"
  else
    printf "p%02d" "$rounded"
  fi
}

run_cell() {
  local submode=$1 period=$2 letter=$3 snr=$4
  local tag; tag="$(snr_tag "$snr")"

  # Longer T/R periods mean proportionally larger WAVs and (with the
  # fine-timing retry from issue #171) proportionally more decode
  # attempts per file, so use fewer trials at 120/300 s to keep the
  # sweep's wall-clock/disk cost from scaling with period length.
  local trials=$TRIALS
  if (( period >= 120 )); then
    trials=5
  fi

  local missing=0
  for T in $(seq 1 "$trials"); do
    local dest="$OUT_DIR/q65_${submode}_${CHAN}_${tag}_$(printf '%02d' "$T").wav"
    [[ -f "$dest" ]] || (( missing++ )) || true
  done
  if (( missing == 0 )); then
    return 0
  fi

  printf "  Q65-%-4s SNR=%4s dB  generating %d files ...\n" "$submode" "$snr" "$trials"

  local tmpd; tmpd="$(mktemp -d)"
  trap 'rm -rf "$tmpd"' EXIT

  (
    cd "$tmpd"
    # q65sim "msg" A-E freq fDop DT f1 Stp TRp Nsig Nfile SNR
    # fDop=0 DT=0 f1=0 Stp=0 -> clean AWGN, no Doppler/drift/tracking; FDOP>0 is a Doppler spread of that many Hz, still no drift or tracking.
    "$Q65SIM" "$MSG" "$letter" "$F0" "$FDOP" 0.0 0.0 0 "$period" 1 "$trials" "$snr" >/dev/null
    # q65sim's filename index increments by (period/30) per file, not
    # by 1 (q65sim.f90: istart=(ifile*period*2)-(period*2), fname
    # index = istart/60 = (ifile-1)*period/30) -- confirmed by direct
    # inspection since this isn't documented in the -h text. Below
    # period=30, q65sim uses a DIFFERENT filename format entirely
    # (000000_MMSS.wav, minutes+seconds, q65sim.f90's `ntrperiod.lt.30`
    # branch) instead of the 4-digit sequential index used at 30 s and
    # above -- period=15 (the only sub-30 period this crate wires) is
    # special-cased here.
    for T in $(seq 1 "$trials"); do
      local src dest istart imins isecs
      if (( period < 30 )); then
        istart=$(( 30 * (T - 1) ))
        imins=$(( istart / 60 ))
        isecs=$(( istart % 60 ))
        src="$(printf '000000_%04d%02d.wav' "$imins" "$isecs")"
      else
        local step=$(( period / 30 ))
        src="$(printf '000000_%04d.wav' "$(( (T - 1) * step ))")"
      fi
      dest="$OUT_DIR/q65_${submode}_${CHAN}_${tag}_$(printf '%02d' "$T").wav"
      [[ -f "$src" ]] && mv "$src" "$dest"
    done
  )
}

export -f run_cell snr_tag
export Q65SIM OUT_DIR TRIALS MSG F0 FDOP CHAN

TOTAL_CELLS=$(( ${#CONFIGS[@]} * $(echo $OFFSETS | wc -w) ))
# Refuse an unseeded simulator, and an out-dir whose WAVs came from another
# seed or binary: scripts/lib/corpus-stamp.sh.
source "$SCRIPT_DIR/lib/corpus-stamp.sh"
corpus_preflight "$OUT_DIR" "$Q65SIM" deterministic

echo "Generating Q65 AWGN sweep corpus: ${#CONFIGS[@]} sub-modes x $(echo $OFFSETS | wc -w) SNR points = $TOTAL_CELLS cells, TRIALS=$TRIALS, JOBS=$JOBS"
echo "Output: $OUT_DIR"
echo ""

active=0
pids=()
for CONFIG in "${CONFIGS[@]}"; do
  IFS=':' read -r submode period letter threshold <<< "$CONFIG"
  for OFFSET in $OFFSETS; do
    snr=$(( threshold + OFFSET ))
    run_cell "$submode" "$period" "$letter" "$snr" &
    pids+=($!)
    (( active++ )) || true
    if (( active >= JOBS )); then
      wait "${pids[0]}"
      pids=("${pids[@]:1}")
      (( active-- )) || true
    fi
  done
done
for pid in "${pids[@]}"; do
  wait "$pid"
done

corpus_stamp "$OUT_DIR" "$Q65SIM" deterministic "$0"
echo ""
echo "Done. Assets: $OUT_DIR"
echo "  $(ls "$OUT_DIR" | wc -l) files total"
echo ""
echo "Run the sweep test with:"
echo "  cargo test --test q65_sim_sweep --release --features q65,fft-rustfft,uvpacket \\"
echo "    -- --ignored --nocapture"
