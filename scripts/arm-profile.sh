#!/usr/bin/env bash
# Per-slot cost of the FT8 pipelines on THIS machine: instructions retired (macOS `/usr/bin/time -l`; Linux `perf stat` where the machine has counters)
# and wall time, on the vendored busy slot `embedded-poc/assets/qso3_busy.wav`. Run it on an ARM machine (an Apple Silicon Mac) to see whether the
# cost RATIOS between the pipelines are the x86 ones (`docs/notes/P1_P2_DECODER_DESIGN.md` section 7, `docs/notes/BAND_BB_P1_PATH.md`).
#
#   scripts/arm-profile.sh [out.tsv]        (about 10 minutes; nothing is written outside `target/` and the out file; needs python3)
#   REPS=10 (default): each row is (cost of REPS+1 slots - cost of 1 slot) / REPS, so the process start-up and the one-off FFT planning cancel.
#
# What it is and is not: instructions are comparable across the pipelines of one machine; **a time here is a direction, not a figure for a Pi 3B or a
# Cortex-A9** (an M-series core is wide and out of order; macOS cannot run a 32-bit ARM binary). Close other work first: the time swings with the
# machine's power state (take the instruction column as the figure).
set -euo pipefail
cd "$(dirname "$0")/.."
OUT="${1:-arm-profile.tsv}"; REPS="${REPS:-10}"
WAV="$PWD/embedded-poc/assets/qso3_busy.wav"
[ -f "$WAV" ] || { echo "missing $WAV" >&2; exit 1; }
command -v python3 >/dev/null || { echo "python3 is needed" >&2; exit 1; }
TMP="$(mktemp -d)"; trap 'rm -rf "$TMP"' EXIT
cp "$WAV" "$TMP/slot.wav"; : > "$TMP/slot.ref"      # pi3_sweep reads the references beside the wav; none needed for a cost run

echo "building (release)..." >&2
cargo build --release -p mfsk-core --features full,cells-flow,internal-testing --example pi3_sweep >&2
cargo build --release -p embedded-host-hosttest --bin embedded-profile >&2

SW="$PWD/target/release/examples/pi3_sweep" EP="$PWD/target/release/embedded-profile" SLOT="$TMP/slot.wav" WAV="$WAV" REPS="$REPS" OUT="$OUT" \
python3 - <<'PY'
import os, platform, re, shutil, subprocess, sys, time, datetime

SW, EP, SLOT, WAV, REPS, OUT = (os.environ[k] for k in ("SW", "EP", "SLOT", "WAV", "REPS", "OUT"))
REPS = int(REPS)
DARWIN = platform.system() == "Darwin"
PERF = None if DARWIN else shutil.which("perf")

def run(cmd):
    """-> (instructions or None, stdout). The time is the tool's own (below), not a wall clock around a start-up."""
    if DARWIN:
        p = subprocess.run(["/usr/bin/time", "-l"] + cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        ins = re.search(r"(\d+)\s+instructions retired", p.stderr)
        return (int(ins.group(1)) if ins else None), p.stdout
    p = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
    ins = None
    if PERF:                                                                       # instructions: a second, counted run, if the machine has counters
        q = subprocess.run([PERF, "stat", "-x,", "-e", "instructions"] + cmd, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
        m = re.search(r"^(\d+),,instructions", q.stderr, re.M)
        ins = int(m.group(1)) if m and int(m.group(1)) > 0 else None
    return ins, p.stdout

def tool_ms(out, many):
    """ms a slot from what the tool itself prints: pi3_sweep's `T <decodes> <hits> <extras> <ms>` is the total of its slots; embedded-profile's
    `(... , <ms> ms of which subtraction ...)` is the last of its repeats."""
    m = re.search(r"^T \d+ \d+ \d+ ([\d.]+)", out, re.M)
    if m:
        return float(m.group(1)) / (REPS + 1)
    m = re.findall(r"(\d+) ms of which subtraction", out)
    return float(m[-1]) if m else None

def per_slot(one, many):
    i1, _ = run(one)
    iN, out = run(many)
    mi = f"{(iN - i1) / REPS / 1e6:.0f}" if i1 is not None and iN is not None else "NA"
    t = tool_ms(out, many)
    return mi, (f"{t:.0f}" if t is not None else "NA")

rows = []
def sweep(cfg, label):
    rows.append((label, [SW, cfg, SLOT], [SW, cfg] + [SLOT] * (REPS + 1)))
def prof(label, *flags):
    rows.append((label, [EP, *flags, "--wav", WAV, "--reps", "1"], [EP, *flags, "--wav", WAV, "--reps", str(REPS + 1)]))

sweep("fast:off", "faithful Fast (host Decoder<Ft8>)")
sweep("normal:off", "faithful Normal")
sweep("deep:off", "faithful Deep")
sweep("cells:p0_window", "cells p0_window (CoreS3 window path)")
sweep("cells:p0_late", "cells p0_late")
sweep("cells:sic3osd", "cells sic3osd (what a P1 / P2 may run)")
sweep("hybrid2:10:0:2", "hybrid 10 faithful candidates")
prof("decode_block_low_mem (8 kHz as it is), 15 candidates", "--native", "--max-cand", "15", "--low-mem", "4")
prof("decode_block_low_mem (8 kHz as it is), 30 candidates", "--native", "--max-cand", "30", "--low-mem", "4")
prof("band_bb, 1 pass, 30 candidates", "--rate", "8000", "--max-cand", "30", "--band", "4", "--band-coarse", "--band-sic", "1")
prof("band_bb, 3 passes, 15 candidates", "--rate", "8000", "--max-cand", "15", "--band", "4", "--band-coarse", "--band-sic", "3")
prof("band_bb, 3 passes, 30 candidates", "--rate", "8000", "--max-cand", "30", "--band", "4", "--band-coarse", "--band-sic", "3")

header = f"config\tM_instr_per_slot\tms_per_slot\t# {platform.machine()} {platform.system()}, {REPS} repeats, {datetime.date.today()}" + \
         ("" if DARWIN or PERF else "; no instruction counter on this machine")
lines = [header]
print(header, flush=True)
for label, one, many in rows:
    mi, ms = per_slot(one, many)
    line = f"{label}\t{mi}\t{ms}"
    lines.append(line); print(line, flush=True)
open(OUT, "w").write("\n".join(lines) + "\n")
print("wrote", OUT, file=sys.stderr)
PY
