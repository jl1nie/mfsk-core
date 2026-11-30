#!/usr/bin/env bash
# Per-slot cost of the FT8 pipelines on THIS machine: instructions retired (macOS `/usr/bin/time -l`, or Linux `perf stat`) and wall time,
# on the vendored busy slot `embedded-poc/assets/qso3_busy.wav`. Run it on an ARM machine (an Apple Silicon Mac) to see whether the cost RATIOS between
# the pipelines are the x86 ones (`docs/notes/P1_P2_DECODER_DESIGN.md` section 7, `docs/notes/BAND_BB_P1_PATH.md`).
#
#   scripts/arm-profile.sh [out.tsv]        (about 10 minutes; nothing is written outside `target/` and the out file)
#
# What it is and is not: instructions are comparable across the pipelines of one machine; **a time here is a direction, not a figure for a Pi 3B or a
# Cortex-A9** (an M-series core is wide and out of order; macOS cannot run a 32-bit ARM binary). Each row is
# (I(N+1 slots) - I(1 slot)) / N: the process start-up and the one-off FFT planning cancel; N = REPS (default 10).
set -euo pipefail
cd "$(dirname "$0")/.."
OUT="${1:-arm-profile.tsv}"; REPS="${REPS:-10}"
WAV="$PWD/embedded-poc/assets/qso3_busy.wav"
[ -f "$WAV" ] || { echo "missing $WAV" >&2; exit 1; }
TMP="$(mktemp -d)"; trap 'rm -rf "$TMP"' EXIT
cp "$WAV" "$TMP/slot.wav"; : > "$TMP/slot.ref"      # pi3_sweep reads the references beside the wav; none needed for a cost run

echo "building (release)..." >&2
cargo build --release -p mfsk-core --features full,cells-flow,internal-testing --example pi3_sweep >&2
cargo build --release -p embedded-host-hosttest --bin embedded-profile >&2
SW=target/release/examples/pi3_sweep; EP=target/release/embedded-profile

# measure <repeats> <cmd...>  ->  "<instructions> <seconds>"  (instructions "NA" where the platform gives none)
measure() {
  local n="$1"; shift; local args=("$@") log; log="$(mktemp)"
  case "$(uname -s)" in
    Darwin)
      /usr/bin/time -l "${args[@]}" >/dev/null 2>"$log" || true
      echo "$(awk '/instructions retired/{print $1}' "$log") $(awk '/ real /{print $1; exit}' "$log")" ;;
    *)
      if command -v perf >/dev/null; then
        perf stat -x, -e instructions "${args[@]}" >/dev/null 2>"$log" || true
        echo "$(awk -F, '/instructions/{print $1; exit}' "$log") $( { /usr/bin/env bash -c 'TIMEFORMAT=%R; time "$@" >/dev/null 2>&1' _ "${args[@]}"; } 2>&1 )"
      else
        echo "NA $( { /usr/bin/env bash -c 'TIMEFORMAT=%R; time "$@" >/dev/null 2>&1' _ "${args[@]}"; } 2>&1 )"
      fi ;;
  esac
  rm -f "$log"
}
# row <label> <cmd-with-slot-count-placeholder>: the command is built by `cmd1` (one slot) and `cmdN` (N+1 slots)
row() {
  local label="$1" one=("${!2}") many=("${!3}")
  read -r i1 t1 < <(measure 1 "${one[@]}"); read -r iN tN < <(measure "$REPS" "${many[@]}")
  python3 - "$label" "$i1" "$iN" "$t1" "$tN" "$REPS" <<'PY' | tee -a "$OUT"
import sys
label,i1,iN,t1,tN,n=sys.argv[1:]; n=int(n)
mi = "NA" if "NA" in (i1,iN) or not i1 or not iN else f"{(float(iN)-float(i1))/n/1e6:.0f}"
ms = f"{(float(tN)-float(t1))/n*1000:.0f}" if t1 and tN else "NA"
print(f"{label}\t{mi}\t{ms}")
PY
}
printf "config\tM_instr_per_slot\tms_per_slot\t# %s %s, %s repeats; %s\n" "$(uname -m)" "$(uname -s)" "$REPS" "$(date +%F)" | tee "$OUT"

sweep() {   # a pi3_sweep config on 1 and on REPS+1 copies of the slot
  local cfg="$1" label="$2"; one=("$SW" "$cfg" "$TMP/slot.wav"); many=("$SW" "$cfg")
  for _ in $(seq $((REPS + 1))); do many+=("$TMP/slot.wav"); done
  row "$label" one[@] many[@]
}
prof() {    # embedded-profile with --reps
  local label="$1"; shift; one=("$EP" "$@" --wav "$WAV" --reps 1); many=("$EP" "$@" --wav "$WAV" --reps $((REPS + 1)))
  row "$label" one[@] many[@]
}
sweep fast:off   "faithful Fast (host Decoder<Ft8>)"
sweep normal:off "faithful Normal"
sweep deep:off   "faithful Deep"
sweep cells:p0_window "cells p0_window (CoreS3 window path)"
sweep cells:p0_late   "cells p0_late"
sweep cells:sic3osd   "cells sic3osd (what a P1 / P2 may run)"
sweep hybrid2:10:0:2  "hybrid 10 faithful candidates"
sweep hybrid4:3:6:lpfonly:2 "sic3osd + subtract 6 + 2-pass cells"
prof "decode_block_low_mem, 8 kHz, 15 candidates" --rate 8000 --max-cand 15 --low-mem 4
prof "decode_block_low_mem, 8 kHz, 30 candidates" --rate 8000 --max-cand 30 --low-mem 4
prof "band_bb, 1 pass, 30 candidates"  --rate 8000 --max-cand 30 --band 4 --band-coarse
prof "band_bb, 3 passes, 15 candidates" --rate 8000 --max-cand 15 --band 4 --band-coarse --band-sic 3
prof "band_bb, 3 passes, 30 candidates" --rate 8000 --max-cand 30 --band 4 --band-coarse --band-sic 3
echo "wrote $OUT" >&2
