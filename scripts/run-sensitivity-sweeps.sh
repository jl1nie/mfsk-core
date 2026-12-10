#!/usr/bin/env bash
# Tier C — sensitivity sweeps. Run this before cutting a release.
#
# WHY THIS IS A SCRIPT AND NOT A CI JOB
#
# These sweeps need the generated corpora under
# `embedded-poc/assets/*_sweep/` — ~17 GB locally, gitignored, and
# produced by WSJT-X's own Fortran simulators (`jt65sim`, `fst4sim`,
# `ft4sim`, …) which have to be built first. CI cannot hold or
# rebuild that, which is why every one of these tests silently skips
# there.
#
# How to build those simulators and generate the corpora is
# docs/notes/TIER_C_MANUAL.md §3 -- including
# the two (jt65sim, q65sim) that need WSJT-X's full CMake build, and why
# a baseline measured on another machine's corpus is not comparable.
#
# A nightly workflow was considered and rejected: on a solo, bursty
# repo most nights would re-measure unchanged code, and this project
# has already deleted one scheduled tier for exactly that reason —
# see ci.yml's note that it "only ever cost wall-clock for output
# nobody was routinely reading". Releases are throttled to roughly
# biweekly, which is a real interval with a real decision attached:
# shipping a sensitivity regression to crates.io is the outcome worth
# spending minutes to avoid.
#
# WHAT IT DOES NOT DO
#
# It does not assert. These tests print tables; sensitivity is a
# curve, and a threshold that moved 0.3 dB is a judgement call, not a
# boolean. Read the output against `docs/notes/*BENCHMARK.md` and
# against the previous release's numbers.
#
# Usage:
#   scripts/run-sensitivity-sweeps.sh              # everything present
#   scripts/run-sensitivity-sweeps.sh ft4 fst4     # only these
#   MFSK_SWEEP_LOG=out.txt scripts/run-sensitivity-sweeps.sh
set -uo pipefail

REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$REPO_ROOT"

LOG="${MFSK_SWEEP_LOG:-}"
# Overridable so a suite can be run through a different numeric path than
# the host default, e.g. `MFSK_SWEEP_FEATURES=full,internal-testing,
# old-s3-flow` (the boards' old flow; `fixed-point` alone is the cells flows
# since 2026-12-01 and, being additive, changes none of what these sweeps run).
# Note what that does and does not cover: `old-s3-flow` is gated into
# `ft8/decode_block` and `engine::fft`'s i16 planner **only** (`grep -rl
# 'feature = "old-s3-flow"' mfsk-core/src`), so it changes FT8 and leaves every
# protocol on the generic `engine::pipeline` — FT4, FST4 — bit-identical.
# An FT4 sweep run this way reproduces the f32 crossings exactly, which
# is a fact about the feature rather than a measurement.
#
# The CSVs land in the same place, so `sweep-regression-check.py` will
# compare such a run against the stored baseline — useful, but never
# `--update-baseline` from one.
FEATURES="${MFSK_SWEEP_FEATURES:-full,internal-testing}"

# Tier-C binaries, grouped so a caller can ask for one protocol.
#
# Entries as "bin" run every #[ignore]d fn in that file. Entries as
# "bin:fn" run only that one fn (cargo test's positional name filter).
# The `:fn` form exists because ft8_sweep.rs / ft4_sweep.rs /
# fst4_sweep.rs each accumulate one-off #[ignore]d diagnostic probes
# from past closed investigations (issue #146/#148/#244/#245/#306/#308/
# #310/#311/#312 for fst4 alone — 47 of them as of 2026-08-19, growing
# with every new investigation) alongside the one fn that's an actual
# recall-vs-SNR regression gate. Without the filter this script
# re-runs all of that dead-investigation code on every release sweep
# — fst4_sweep.rs's ignored-fn pile (1 real sweep + N diagnostics) was
# most of why a full fst4 sweep took ~40 minutes on 2026-08-14, and
# will keep growing as more diagnostics land — this filter is meant to
# stay correct without hand-updating a count. The diagnostic fns
# aren't deleted — still runnable by name for whoever revisits that
# issue — just not part of the automated release gate.
declare -A SUITES=(
  [ft8]="ft8_sweep:ft8_snr_sweep ft8_no_nsym3_sweep"
  # ft8_itu: the same sweep over the ITU fast-fading corpus (ft8_itu_sweep/,
  # made with a WSJT-X >= 3.0 ft8sim by `FT8_CHANNEL_SET=itu
  # scripts/gen_ft8_sweep_wavs.sh`). Its own CSV, `ft8_itu.csv`; groups are
  # `ft8_itu/itu_<lat><cond>` and are deliberately not `ccir_*`: see the
  # comment in gen_ft8_sweep_wavs.sh for why the two sets are not the same
  # channel. Override the directory with MFSK_FT8_ITU_SWEEP_DIR.
  [ft8_itu]="ft8_sweep:ft8_snr_sweep"
  # ft8_itu_ap: the same corpus with ApMode::Full (MFSK_FT8_SWEEP_AP=full), CSV
  # `ft8_itu_ap.csv`, groups `ft8_itu_ap/itu_<lat><cond>`. ft8_itu is AP off,
  # the sweep's own configuration; this one tracks what the blind-CQ rung is
  # worth and whether it lets phantoms through, which ft8_itu cannot see (#665).
  [ft8_itu_ap]="ft8_sweep:ft8_snr_sweep"
  # ft8_busy: several signals per file, DT scattered, plus noise-only files
  # (busy_sweep corpus, `scripts/gen_ft8_busy_wavs.py`). It has no SNR ladder to
  # interpolate, so it writes the aggregate CSV shape (`...,trial,truth,hits,extra`):
  # sweep-regression-check.py compares total recall and total unexpected
  # decodes per (set, strategy). Both `single` and `sic_early` run inside the test.
  [ft8_busy]="ft8_busy_sweep:ft8_busy_sweep"
  [ft4]="ft4_sweep:ft4_snr_sweep ft4_snr_sweep ft4_diag_low_snr ft4_timing_budget"
  [fst4]="fst4_sweep:fst4_snr_sweep fst4_sim_roundtrip"
  # fst4w: FST4W-120 and -300 over the `fst4w_sweep` corpus (gen_fst4w_sweep_wavs.sh,
  # fst4sim's W=T). Groups `fst4w/<period>/<channel>`. 900 and 1800 s have no corpus
  # (tens of GB), and no narrowing: the grid is short.
  [fst4w]="fst4w_sweep:fst4w_snr_sweep"
  [wspr]="wspr_sweep"
  [jt65]="jt65_sweep"
  [jt9]="jt9_sweep"
  [q65]="q65_sim_sweep q65_snr_sweep q65_ap_sweep"
  [msk144]="msk144_snr_sweep"
  # jtty: the JTTY receiver on the generated corpus, groups `jtty/<channel>`
  # (recall crossing + unexpected decodes per cell; `scripts/gen_jtty_sweep_wavs.sh`).
  [jtty]="jtty_sweep:jtty_snr_sweep"
  [uvpacket]="uvpacket_per_modes_sweep uvpacket_snr_calibration"
  [fec]="ldpc_min_sum"
  [bench]="bench_qso3_busy_timing"
)

want=("$@")
[ ${#want[@]} -eq 0 ] && want=("${!SUITES[@]}")

# Corpora these need, so a missing one is reported up front rather
# than as a wall of silent skips.
declare -A CORPUS=(
  [ft8]=ft8_sweep [ft8_itu]=ft8_itu_sweep [ft8_itu_ap]=ft8_itu_sweep [ft8_busy]=ft8_busy_sweep [ft4]=ft4_sweep [fst4]=fst4_sweep [fst4w]=fst4w_sweep [wspr]=wspr_sweep
  [jt65]=jt65_sweep [jt9]=jt9_sweep [jtty]=jtty_sweep [q65]=q65_sweep [bench]=fst4_sweep
)

echo "== tier C sensitivity sweeps =="
missing=()
for k in "${want[@]}"; do
  c="${CORPUS[$k]:-}"
  [ -z "$c" ] && continue
  cdir="embedded-poc/assets/$c"
  { [ "$k" = ft8_itu ] || [ "$k" = ft8_itu_ap ]; } && cdir="${MFSK_FT8_ITU_SWEEP_DIR:-$cdir}"
  [ "$k" = ft8_busy ] && cdir="${MFSK_FT8_BUSY_DIR:-$cdir}"
  if ! compgen -G "$cdir/*.wav" >/dev/null 2>&1; then
    missing+=("$k (embedded-poc/assets/$c — scripts/gen_${c%_sweep}_sweep_wavs.sh)")
  fi
done
if [ ${#missing[@]} -gt 0 ]; then
  echo "corpora absent — these groups will report nothing:"
  printf '  - %s\n' "${missing[@]}"
  echo "generate with scripts/gen_*_sweep_wavs.sh (build the simulators first:"
  echo "scripts/build_*sim.sh), or pass only the groups you have."
  echo "full procedure, including jt65sim/q65sim which need WSJT-X's own"
  echo "CMake build: docs/notes/TIER_C_MANUAL.md, section 3."
  echo
fi

# A corpus is only comparable with sweep-baseline.json when it is the one
# the generators write at MFSK_SIM_SEED=1. On 2026-09-30 a local jt65
# corpus drawn from /dev/urandom before the seeded stub existed showed as
# a +0.68 dB regression in unchanged code. The generators now leave a
# .corpus-stamp (scripts/lib/corpus-stamp.sh); a corpus without one, or
# with another seed, stops the run here rather than producing numbers
# that read as a regression. MFSK_SWEEP_ALLOW_UNSTAMPED=1 runs anyway --
# then do not --update-baseline from it.
# shellcheck source=lib/corpus-stamp.sh
source "$REPO_ROOT/scripts/lib/corpus-stamp.sh"
declare -A CORPUS_RNG=(
  [ft8_sweep]=seeded [ft8_itu_sweep]=seeded [ft8_busy_sweep]=seeded [ft4_sweep]=seeded
  [wspr_sweep]=seeded [jt65_sweep]=seeded [jt9_sweep]=seeded
  [fst4_sweep]=deterministic [fst4w_sweep]=deterministic [q65_sweep]=deterministic [jtty_sweep]=deterministic
)
stale=()
declare -A seen_corpus=()
for k in "${want[@]}"; do
  c="${CORPUS[$k]:-}"
  [ -z "$c" ] && continue
  cdir="embedded-poc/assets/$c"
  { [ "$k" = ft8_itu ] || [ "$k" = ft8_itu_ap ]; } && cdir="${MFSK_FT8_ITU_SWEEP_DIR:-$cdir}"
  [ "$k" = ft8_busy ] && cdir="${MFSK_FT8_BUSY_DIR:-$cdir}"
  [ -n "${seen_corpus[$cdir]:-}" ] && continue
  seen_corpus[$cdir]=1
  compgen -G "$cdir/*.wav" >/dev/null 2>&1 || continue
  if msg="$(corpus_check "$cdir" "${CORPUS_RNG[$c]:-seeded}" "$REPO_ROOT")"; then
    [ -n "$msg" ] && echo "note: $cdir: ${msg#warn: }"
  else
    stale+=("$k ($cdir): $msg")
  fi
done
if [ ${#stale[@]} -gt 0 ]; then
  echo "corpora of unknown or wrong provenance -- not comparable with the baseline:"
  printf '  - %s\n' "${stale[@]}"
  echo "move each aside and regenerate into an empty directory with its"
  echo "scripts/gen_*_sweep_wavs.sh (seed ${MFSK_SIM_SEED:-1}), which stamps it."
  if [ -z "${MFSK_SWEEP_ALLOW_UNSTAMPED:-}" ]; then
    echo "(MFSK_SWEEP_ALLOW_UNSTAMPED=1 runs anyway; never --update-baseline from that.)"
    exit 1
  fi
  echo "MFSK_SWEEP_ALLOW_UNSTAMPED is set: running anyway."
  echo
fi

run() {
  if [ -n "$LOG" ]; then "$@" 2>&1 | tee -a "$LOG"; else "$@"; fi
}

# Every recall-vs-SNR sweep this script runs can also dump a per-trial
# CSV (`MFSK_*_SWEEP_CSV` for the ft8/ft4/fst4 sweeps that already had
# it for bootstrap-CI purposes, `MFSK_*_SWEEP_SUMMARY_CSV` added
# alongside for the rest). Point them all at $CSV_DIR so
# sweep-regression-check.py can diff this run against the last
# baseline afterward — replaces manually eyeballing the printed tables
# against docs/notes/*BENCHMARK.md.
CSV_DIR="$REPO_ROOT/target/sweep-csv"
rm -rf "$CSV_DIR"
mkdir -p "$CSV_DIR"

# Narrow re-run: once docs/notes/sweep-baseline.json has a crossing
# for a group, there's no need to re-sweep its already-known 0%/100%
# plateaus every release — scripts/sweep-narrow-plan.py turns the
# baseline into per-mode SNR windows (±3 dB by default) for FST4/FT8/
# FT4. This is the automated version of the manual "re-verifying a
# fix" narrowing docs/notes/FST4_BENCHMARK.md section 7 already
# recommends — FST4-300 alone is why this matters (it's the slowest
# sub-mode by far, and until now every full sweep re-swept it end to
# end regardless of how little the last several releases moved).
# A mode absent from the baseline (new sub-mode, first-ever run) gets
# no line here, so its cargo test invocation below falls through to
# the full generated grid — narrowing never silently drops coverage,
# only redundant SNR points once a baseline exists.
# Set MFSK_SWEEP_FULL=1 to always use the full grid regardless.
# Only FST4 is narrowed (see the note where the FT8/FT4 branch used to be).
NARROW_PLAN=""
if [ -z "${MFSK_SWEEP_FULL:-}" ] && [ -f "$REPO_ROOT/docs/notes/sweep-baseline.json" ] \
   && command -v python3 >/dev/null 2>&1; then
  NARROW_PLAN="$(python3 "$REPO_ROOT/scripts/sweep-narrow-plan.py" 2>/dev/null || true)"
fi

narrow_window() {
  # $1 = proto (fst4|ft8|ft4), $2 = mode (fst4 only, else empty)
  # prints "lo\thi" on stdout, nothing (and returns 1) if no plan line.
  [ -z "$NARROW_PLAN" ] && return 1
  printf '%s\n' "$NARROW_PLAN" | awk -F'\t' -v p="$1" -v m="$2" \
    '$1==p && $2==m {print $3"\t"$4; found=1} END{exit !found}'
}

ORIG_FT8_DIR="${MFSK_FT8_SWEEP_DIR-__unset__}"
[ -n "$LOG" ] && : > "$LOG"
fail=0
for k in "${want[@]}"; do
  entries="${SUITES[$k]:-}"
  if [ -z "$entries" ]; then echo "unknown group: $k" >&2; fail=1; continue; fi
  for entry in $entries; do
    b="${entry%%:*}"
    filt=""
    [ "$entry" != "$b" ] && filt="${entry#*:}"
    [ -f "mfsk-core/tests/$b.rs" ] || continue
    # `ft8_itu` re-points MFSK_FT8_SWEEP_DIR at its own corpus below; put the
    # caller's value back first so it never leaks into the next entry.
    if [ "$ORIG_FT8_DIR" = "__unset__" ]; then unset MFSK_FT8_SWEEP_DIR
    else export MFSK_FT8_SWEEP_DIR="$ORIG_FT8_DIR"; fi

    unset MFSK_FT8_SWEEP_TASK MFSK_FT4_SWEEP_TASK MFSK_FST4_SWEEP_TASK \
          MFSK_FT8_SWEEP_STRATEGY MFSK_FT8_SWEEP_STRICTNESS MFSK_FT8_SWEEP_AP MFSK_FT8_BUSY_CSV \
          MFSK_FT8_SWEEP_CSV MFSK_FT4_SWEEP_CSV MFSK_FST4_SWEEP_CSV MFSK_FST4W_SWEEP_CSV \
          MFSK_WSPR_SWEEP_SUMMARY_CSV MFSK_JT65_SWEEP_SUMMARY_CSV \
          MFSK_JT65_CHASE_SWEEP_SUMMARY_CSV MFSK_JT9_SWEEP_SUMMARY_CSV \
          MFSK_Q65_SWEEP_SUMMARY_CSV MFSK_MSK144_SWEEP_SUMMARY_CSV MFSK_JTTY_SWEEP_CSV
    # FT8, FT4 and FST4 sweep as their upstream-baseline task T1
    # (scripts/upstream_tasks.json), so one sweep serves both checks below:
    # against this crate's past and against upstream. ft8_itu and ft8_busy
    # keep the library's default request, which keeps `decode()`'s
    # single-pass path under a baseline.
    case "$b:$filt" in
      ft8_sweep:ft8_snr_sweep)
        export MFSK_FT8_SWEEP_CSV="$CSV_DIR/ft8.csv"
        [ "$k" = ft8 ] && export MFSK_FT8_SWEEP_TASK=t1
        ;;
      ft4_sweep:ft4_snr_sweep) export MFSK_FT4_SWEEP_CSV="$CSV_DIR/ft4.csv" MFSK_FT4_SWEEP_TASK=t1 ;;
      fst4_sweep:fst4_snr_sweep) export MFSK_FST4_SWEEP_CSV="$CSV_DIR/fst4.csv" MFSK_FST4_SWEEP_TASK=t1 ;;
      fst4w_sweep:fst4w_snr_sweep) export MFSK_FST4W_SWEEP_CSV="$CSV_DIR/fst4w.csv" ;;
      wspr_sweep:) export MFSK_WSPR_SWEEP_SUMMARY_CSV="$CSV_DIR/wspr.csv" ;;
      jt65_sweep:)
        export MFSK_JT65_SWEEP_SUMMARY_CSV="$CSV_DIR/jt65.csv"
        export MFSK_JT65_CHASE_SWEEP_SUMMARY_CSV="$CSV_DIR/jt65_chase.csv"
        ;;
      jt9_sweep:) export MFSK_JT9_SWEEP_SUMMARY_CSV="$CSV_DIR/jt9.csv" ;;
      q65_sim_sweep:)
        # The Rx frequency `jt9 -f 1500 -F 20` is given (tasks q65/t1, q65/t2; `sweep-baseline.json` is this run's).
        export MFSK_Q65_SWEEP_RX="${MFSK_Q65_SWEEP_RX:-1500}"
        export MFSK_Q65_SWEEP_SUMMARY_CSV="$CSV_DIR/q65.csv"
        export MFSK_Q65_FADING_SUMMARY_CSV="$CSV_DIR/q65_fading.csv"
        ;;
      msk144_snr_sweep:) export MFSK_MSK144_SWEEP_SUMMARY_CSV="$CSV_DIR/msk144.csv" ;;
      jtty_sweep:jtty_snr_sweep) export MFSK_JTTY_SWEEP_CSV="$CSV_DIR/jtty.csv" ;;
      ft8_busy_sweep:ft8_busy_sweep) export MFSK_FT8_BUSY_CSV="$CSV_DIR/ft8_busy.csv" ;;
    esac
    if [ "$k" = ft8_itu ] || [ "$k" = ft8_itu_ap ]; then
      export MFSK_FT8_SWEEP_DIR="${MFSK_FT8_ITU_SWEEP_DIR:-$REPO_ROOT/embedded-poc/assets/ft8_itu_sweep}"
      export MFSK_FT8_SWEEP_CSV="$CSV_DIR/$k.csv"
      [ "$k" = ft8_itu_ap ] && export MFSK_FT8_SWEEP_AP=full
    fi

    echo

    # fst4_sweep: one narrowed invocation per mode present in the
    # baseline, falling back to the full grid for any mode that isn't.
    if [ "$b:$filt" = "fst4_sweep:fst4_snr_sweep" ] && [ -n "$NARROW_PLAN" ]; then
      any_narrowed=0
      for mode in 15 30 60 120 300; do
        win="$(narrow_window fst4 "$mode")" || continue
        any_narrowed=1
        lo="${win%%$'\t'*}"; hi="${win#*$'\t'}"
        echo "───── $k / $b (mode=$mode, narrowed ${lo}..${hi} dB) ─────"
        MFSK_FST4_SWEEP_MODES="$mode" MFSK_FST4_SWEEP_SNR_MIN="$lo" MFSK_FST4_SWEEP_SNR_MAX="$hi" \
          run cargo test --release -p mfsk-core --features "$FEATURES" \
              --test "$b" "$filt" -- --ignored --nocapture || fail=1
      done
      # Any mode the baseline doesn't know yet still needs a full pass.
      known_modes="$(printf '%s\n' "$NARROW_PLAN" | awk -F'\t' '$1=="fst4"{print $2}')"
      for mode in 15 30 60 120 300; do
        echo "$known_modes" | grep -qx "$mode" && continue
        echo "───── $k / $b (mode=$mode, no baseline yet — full grid) ─────"
        MFSK_FST4_SWEEP_MODES="$mode" \
          run cargo test --release -p mfsk-core --features "$FEATURES" \
              --test "$b" "$filt" -- --ignored --nocapture || fail=1
      done
      continue
    fi
    # FT8 and FT4 are deliberately NOT narrowed any more. The sweeps take
    # seconds, and the narrowing was a recall optimisation: the precision
    # column (`extra`, unexpected decodes) has its hits in cells the
    # crossing window excludes — deep noise below it, and strong signals
    # above it, where an over-eager acceptance gate still admits a
    # CRC-valid payload out of noise (2026-09: FT8 at -10 and -15 dB).
    # FST4 keeps its narrowing, so its precision is compared over the
    # narrowed cells only; `sweep-regression-check.py` compares just the
    # SNR cells present in both the run and the baseline.

    if [ -n "$filt" ]; then
      echo "───── $k / $b ─────"
      # `--ignored` because every tier-C test is #[ignore]d by design.
      # Positional filter skips this binary's other #[ignore]d fns —
      # see the SUITES comment above for why.
      run cargo test --release -p mfsk-core --features "$FEATURES" \
          --test "$b" "$filt" -- --ignored --nocapture || fail=1
    else
      echo "───── $k / $b ─────"
      run cargo test --release -p mfsk-core --features "$FEATURES" \
          --test "$b" -- --ignored --nocapture || fail=1
    fi
    # The wide-band path, which is what runs without an Rx frequency: task q65/t3 (`jt9 -f 2400`, the signal away from
    # `nfqso`). The sweep above gives the Rx frequency and so exercises `q65_dec0`'s `nfqso` stage on every file.
    if [ "$b" = q65_sim_sweep ]; then
      echo "───── $k / $b (no Rx frequency, q65/t3) ─────"
      run env -u MFSK_Q65_SWEEP_RX MFSK_Q65_SWEEP_SUMMARY_CSV="$CSV_DIR/q65_norx.csv" \
          MFSK_Q65_FADING_SUMMARY_CSV="$CSV_DIR/q65_fading_norx.csv" \
          cargo test --release -p mfsk-core --features "$FEATURES" \
          --test "$b" q65_awgn_snr_sweep -- --ignored --nocapture || fail=1
      # The use cases (#796), each against `jt9` b13 under the same conditions (scripts/upstream_tasks.json q65/u1..u5):
      # u1 Rx frequency known and the signal off it, u2 EME (QSO, DT 2.5 s, spread), u3 ionoscatter / rainscatter,
      # u4 averaging sequences, u5 a crowded band with no Rx frequency. Corpora: scripts/gen_q65_usecase_wavs.sh <u>,
      # scripts/gen_q65_averaging_wavs.sh. A task whose corpus is not here is skipped by its test.
      for u in u1 u2 u3 u5; do
        echo "───── $k / q65_usecase_sweep ($u) ─────"
        run env MFSK_Q65_UC_SUMMARY_CSV="$CSV_DIR/q65_$u.csv" \
            cargo test --release -p mfsk-core --features "$FEATURES" \
            --test q65_usecase_sweep "q65_uc_$u" -- --ignored --nocapture || fail=1
      done
      echo "───── $k / q65_averaging_sweep (u4) ─────"
      run env MFSK_Q65_UC_SUMMARY_CSV="$CSV_DIR/q65_u4.csv" \
          cargo test --release -p mfsk-core --features "$FEATURES" \
          --test q65_averaging_sweep q65_uc_u4 -- --ignored --nocapture || fail=1
    fi
  done

  # There used to be a second FT8 pass here through `.sic_early()`, into
  # `ft8_sic_early.csv`, because the phantom-prone code lives in the
  # non-default strategies (CONTRIBUTING.md, "Decode strategies must each be
  # guarded"). FT8's T1 above *is* that path: `wsjtx_depth(D3)` runs
  # `.sic_early()`, with OSD and a CQ hint on top, so the pass is folded in.
done

echo
if [ "$fail" -ne 0 ]; then
  echo "one or more sweeps failed to run (see above)."
  exit 1
fi

shopt -s nullglob
csvs=("$CSV_DIR"/*.csv)
shopt -u nullglob
if [ "${#csvs[@]}" -gt 0 ] && command -v python3 >/dev/null 2>&1; then
  echo
  echo "== regression check vs docs/notes/sweep-baseline.json =="
  run python3 "$REPO_ROOT/scripts/sweep-regression-check.py" "${csvs[@]}"
fi

# Against upstream, not only against this crate's own past: every task in
# scripts/upstream_tasks.json for a protocol swept here, paired per trial
# with WSJT-X's committed outcome on the same files, plus a speed ratio.
# `sweep-baseline.json` cannot show a decoder that was behind upstream from
# the start, which is how Q65 ran 2.9-4.5x slower than jt9 unnoticed (#552).
# It reads the CSVs the sweeps above wrote -- each protocol with a task
# sweeps as that task -- so the only extra cost is the timing, a few files
# per group.
if command -v python3 >/dev/null 2>&1; then
  for k in "${want[@]}"; do
    for task in $(python3 -c "import json,sys; print(' '.join(t for t in json.load(open(sys.argv[1])) if t.split('/')[0]==sys.argv[2]))" \
                    "$REPO_ROOT/scripts/upstream_tasks.json" "$k"); do
      [ -f "$REPO_ROOT/docs/notes/upstream/${task//\//_}.csv" ] || continue
      csv="$(python3 -c "import json,sys; print(json.load(open(sys.argv[1]))[sys.argv[2]]['runner_csv'])" \
               "$REPO_ROOT/scripts/upstream_tasks.json" "$task")"
      [ -f "$CSV_DIR/$csv" ] || continue
      echo
      echo "== against upstream: $task =="
      run python3 "$REPO_ROOT/scripts/upstream-baseline.py" compare "$task" "$CSV_DIR/$csv" || true
      run python3 "$REPO_ROOT/scripts/upstream-baseline.py" time "$task" || true
    done
  done
fi

cat <<'MSG'

== done ==

These print tables and assert nothing. Before tagging:

  1. Read the regression-check tables above (or re-run it: `python3
     scripts/sweep-regression-check.py target/sweep-csv/*.csv`). In the
     crossing table a group flagged "!!" moved >=0.5 dB from the stored
     baseline; in the precision table it gained unexpected decodes
     (>=3 and >=1.5x). Both are worth explaining before shipping.
     Groups marked NEW have no baseline entry yet.
  2. Also sanity-check against docs/notes/*BENCHMARK.md prose and the
     previous release's numbers. The JSON baseline covers the
     50%-crossing SNR and, for ft8/ft4/fst4, the unexpected-decode
     count per SNR cell (`_meta.precision`); suites that write only
     `channel,snr_db,trial,pass` (wspr, jt65, jt9, q65, msk144) have
     no precision baseline, and WSPR's phantom count is still only in
     its printed table.
  3. Once you understand why the numbers are what they are, refresh
     the baseline: `python3 scripts/sweep-regression-check.py
     --update-baseline target/sweep-csv/*.csv`, and update
     docs/notes/BENCHMARKS.md if it moved for a reason you understand
     (new hardware counts as a reason — the table records the
     machine).
  4. Then follow the tag sequence in CLAUDE.md.
MSG
