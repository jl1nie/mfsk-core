#!/usr/bin/env bash
# Pre-push quality gate — mirrors what CI's rustfmt+clippy, rustdoc, and
# feature-matrix jobs check.
# Runs automatically as `.githooks/pre-push`; enable with
#   git config core.hooksPath .githooks
# (or `bash scripts/install-hooks.sh`, which sets exactly that).
# Also safe to run by hand at any time.
#
# The feature-matrix and rustdoc steps were added after PR #233 (2026-08)
# shipped code that only compiled clean under `--features full` and
# `--features full,internal-testing` — CI's per-protocol build matrix
# (`--no-default-features` plus each single protocol feature) caught a
# `dead_code` error and rustdoc caught broken intra-doc links that
# neither `cargo fmt` nor `cargo clippy --features full,internal-testing`
# ever exercised. `dead_code` in particular depends on which cfg'd items
# are reachable for a *given* feature set — passing under one or two
# combos says nothing about the rest of this crate's feature matrix.
set -euo pipefail

# Scope switches, set by `.githooks/pre-push` from the paths being pushed
# (both default to 1, so a by-hand run is always the full gate):
#   PREPUSH_MATRIX=0  skip the feature matrix and the fixed-point floors
#   PREPUSH_FFI=0     skip the mfsk-ffi test suites
PREPUSH_MATRIX="${PREPUSH_MATRIX:-1}"
PREPUSH_FFI="${PREPUSH_FFI:-1}"

# fmt, clippy (-D warnings -D clippy::perf) and rustdoc were already run by `.githooks/pre-commit` on every
# library commit, which stamps the tree it checked. If HEAD is clean and its tree carries that stamp, the
# result would be the same: skip them. PREPUSH_LINT=1 forces them (a commit made with --no-verify has no stamp).
if [ "${PREPUSH_LINT:-auto}" = auto ]; then
  if [ -z "$(git status --porcelain --untracked-files=no)" ] \
    && [ -f "target/verify/lint-ok-$(git rev-parse 'HEAD^{tree}')" ]; then
    PREPUSH_LINT=0
  else
    PREPUSH_LINT=1
  fi
fi
if [ "$PREPUSH_LINT" = 1 ]; then
echo "► cargo fmt --check"
cargo fmt --check

echo "► cargo clippy (full features, tests)"
cargo clippy --workspace --all-targets --features full,internal-testing --no-deps -- \
  -D warnings -D clippy::perf

echo "► cargo doc (full features)"
RUSTDOCFLAGS="-D warnings" cargo doc -p mfsk-core --no-deps --features full
else
  echo "► fmt, clippy, rustdoc: already passed on this tree at commit time (target/verify/lint-ok-*), skipped"
fi

if [ "$PREPUSH_MATRIX" = 1 ]; then
echo "► feature matrix (mirrors ci.yml's feature-matrix job)"
FEATURE_MATRIX=(
  ""
  "ft8"
  "ft4"
  "fst4"
  "fst4w"
  "wspr"
  "jt9"
  "jt65"
  "q65"
  "jtty"
  "uvpacket"
  "alloc ft8"
  "alloc jtty"
  "alloc jtty fft-extern"
  "alloc ft8 fft-extern"
  # `fixed-point` is the cells flows since 2026-12-01; the boards also name `old-s3-flow` (deprecated: the old S3 flow they still run)
  "alloc ft8 fft-extern fixed-point old-s3-flow"
  "alloc ft8 fft-extern old-s3-flow"
  "alloc ft4 fft-extern"
  "alloc ft4 fft-extern fixed-point"
  # S5 of `docs/notes/FIXED_POINT_DECOUPLING_PLAN.md`: `cells-flow` is additive (the faithful pipeline stays the host's) and builds without `old-s3-flow`.
  "alloc ft8 ft4 fft-extern cells-flow"
  "full cells-flow"
  # FST4 reaches embedded through its own DDC, never through `std`. This row
  # is what caught `fst4::ddc`'s bare `f32::ceil`, which built everywhere
  # except here (issue: none was filed; found while adding another row).
  "alloc fst4 fft-extern"
  "alloc fst4w fft-extern"
  # #390 removed jt9/jt65/q65's forced `fft-rustfft` (and with it
  # `std`). These three are what keeps that true: they are the only
  # build that fails if a `std::` path or a bare `f32` method comes
  # back into those modules.
  "alloc jt9 fft-extern"
  "alloc jt65 fft-extern"
  "alloc q65 fft-extern"
  # The shape all three boards actually build: `hash-table-small`
  # swaps `msg::hash_table`'s storage wholesale, so it has a `#[cfg]`
  # split in every method and its own tests. `full` does not include
  # it (host stays on upstream's three tables), which is exactly the
  # situation this matrix exists for.
  "alloc ft8 fft-extern fixed-point old-s3-flow hash-table-small"
  # 0.13: `AnyDecoder` and `Decoder<P>` under no_std for every mode that
  # builds there (WSPR is host-only), and the union of what the boards
  # enable (E8 of the 0.13 plan; `internal-testing` is what they call the
  # stage functions through).
  "alloc ft8 ft4 fst4 jt9 jt65 q65 fft-extern"
  # `internal-testing` adds `__internal` only and must build on its own (a no-FFT build once
  # failed on a diagnostic module whose only re-export needed an FFT backend, #693 review).
  "internal-testing"
  "alloc ft8 internal-testing fft-extern"
  # WSPR's decoder under no_std: its `osd` needed `std::sync::OnceLock`, and `decode` a bare
  # `String` and `f32::round`, so `alloc wspr fft-extern` did not build until these two rows.
  "alloc wspr fft-extern"
  "alloc ft8 ft4 fst4 jt9 jt65 q65 wspr fft-extern"
  "std fixed-point old-s3-flow internal-testing profile-coarse hash-table-small ft8 ft4 fft-extern"
  "full"
)
for features in "${FEATURE_MATRIX[@]}"; do
  echo "  · [${features:-<none>}]"
  if [ -z "$features" ]; then
    RUSTFLAGS="-D warnings" cargo build -p mfsk-core --no-default-features --release
  else
    RUSTFLAGS="-D warnings" cargo build -p mfsk-core --no-default-features --features "$features" --release
  fi
done

fi

if [ "$PREPUSH_FFI" = 1 ]; then
echo "► mfsk-ffi feature combinations"
# `desktop` is the default; `mobile` drops rayon and serde.
#
# **Tested, not merely built** — that distinction cost a red CI run on
# 2026-09-13. `mfsk_runtime_configure` correctly reports UNSUPPORTED on
# a build with no thread pool, and the test asserting it asserted only
# the `parallel` half; it compiled fine under `mobile` and failed at
# run time. CI runs this suite under both feature sets, so a local gate
# that only builds them is a gate that reports green on exactly the
# combinations it is there to cover.
for ffi_features in "desktop" "mobile"; do
  echo "  · [$ffi_features]"
  RUSTFLAGS="-D warnings" cargo test -p mfsk-ffi --release \
    --no-default-features --features "$ffi_features"
done

fi

if [ "$PREPUSH_MATRIX" = 1 ]; then
echo "► FT8 recall floors under the boards' build: fixed-point + old-s3-flow (issue #359)"
# `fixed-point` implies `nstep-half` and is the numeric path every
# embedded build ships, but nothing routine ran it: the merge gate is
# `full,internal-testing`, so this drifted silently for three weeks
# (#280's lag window) before anyone measured it. Scoped to the FT8
# recall-floor tests, not the whole crate — a few seconds, not another
# full `cargo test`.
#
# `-D warnings` here too, since 2026-09-21. It used to be left off
# because the no-std arm below emitted 32 `unused import:
# num_traits::Float` warnings: those imports are needed when nothing in
# the graph links std, and the dev-only `rustfft` does, which makes
# f32's own methods visible and the trait unused. Each site now says so
# with an `allow`.
RUSTFLAGS="-D warnings" MFSK_REQUIRE_CORPUS=1 cargo test -p mfsk-core --release --no-default-features \
  --features full,fixed-point,old-s3-flow,internal-testing \
  --test ft8_qso3_apoff_recall \
  --test ft8_qso3_apon_recall \
  --test ft8_decode_block_real_qso \
  --test ft8_rate_8k \
  --test cells_flow_host_reference \
  --test cells_flow_accuracy \
  --test cells_worker_reuse \
  --test cells_ap \
  --test cells_backend_parity \
  --test ft4_cells \
  --test ft4_cells_alloc
# S3 of `docs/notes/FIXED_POINT_DECOUPLING_PLAN.md`: the faithful pipeline has WSJT-X's xsnr2 SNR and gate under `fixed-point`. T1 (`ft8_real_recordings_vs_jt9`) still fails
# 12 of 24 there (the half-step search and class C: S5), so no whole-file gate exists yet; the 12 that pass are run by name, and nine of them failed before S3 (eight on
# the SNR tolerance, `websdr_test11` on a phantom the gate drops): put `not(feature = "fixed-point")` back on `decode.rs`'s xsnr2 sites and this fails. Whole-file at the end of S5.
RUSTFLAGS="-D warnings" MFSK_REQUIRE_CORPUS=1 cargo test -p mfsk-core --release --no-default-features \
  --features full,fixed-point,old-s3-flow,internal-testing --test ft8_real_recordings_vs_jt9 -- --exact \
  recording_191111_110130_matches_jt9 \
  recording_191111_110145_matches_jt9 \
  recording_191111_110200_matches_jt9 \
  recording_191111_110215_matches_jt9 \
  recording_191111_110615_matches_jt9 \
  recording_191111_110630_matches_jt9 \
  recording_websdr_test11_matches_jt9 \
  recording_websdr_test12_matches_jt9 \
  recording_websdr_test7_matches_jt9 \
  recording_websdr_test8_matches_jt9 \
  recording_websdr_test9_matches_jt9 \
  the_fixture_is_the_22_recordings
# `cells-flow` is additive (S5; a reviewer found, 2026-12-01, that a selected list let a public 8 kHz entry change under the feature): the WHOLE suite with it added.
# Every test that passes under `full` must pass beside the cells flows; T1 passes whole there (24 of 24: the faithful pipeline is the host's) and the cells
# flows' tests run on top. CI runs the same (`cells-flow is additive — the whole suite`).
RUSTFLAGS="-D warnings" MFSK_REQUIRE_CORPUS=1 cargo test -p mfsk-core --release --no-default-features \
  --features full,cells-flow,internal-testing --no-fail-fast
# The old S3 flow's *unit* tests (`--lib`: `coarse_lib`'s `carrier_scores_are_the_scores_at_every_position`, the cells flow's) exist only under `old-s3-flow`,
# which no CI job runs with `--lib`; this is where they run (the cells flows' unit tests run in the whole-suite line above).
RUSTFLAGS="-D warnings" MFSK_REQUIRE_CORPUS=1 cargo test -p mfsk-core --release --no-default-features \
  --features full,fixed-point,old-s3-flow,internal-testing --lib
# The `not(fft-rustfft)` sibling: the driver that actually ships
# (`decode_block_multipass` has two `#[cfg]`-gated bodies split on
# that flag — see `ft8_embedded_driver_recall.rs`'s module doc).
# `ft8_decode_block_streaming` stays out of this line: it has no
# `fixed-point` i16 FFT shim of its own and isn't fixed-point-specific
# (streaming-vs-batch consistency, unaffected by numeric path).
RUSTFLAGS="-D warnings" MFSK_REQUIRE_CORPUS=1 cargo test -p mfsk-core --release --no-default-features \
  --features alloc,ft8,fft-extern,fixed-point,old-s3-flow,internal-testing \
  --test ft8_embedded_driver_recall
# The embedded profile's host tests (`hosttest/embedded-host`): the low-memory decode, the band baseband and its
# subtraction, the hard-sync gate and OSD on the boards' own pieces, against the 22 recordings and `qso3_busy`,
# with the precision checks (a decode `jt9` lacks must be attested or pinned debt). Fixed-point here, the numeric
# path the boards ship; CI (`embedded-host-hosttest`) runs f32 as well. By package: `--workspace` would unify
# `fft-rustfft` into mfsk-core and the tests would refuse to run (they assert the extern planner was asked for).
echo "► cargo test -p embedded-host-hosttest (fixed-point)"
RUSTFLAGS="-D warnings" cargo test -p embedded-host-hosttest --release --features fixed-point
fi

echo "✓ pre-push checks passed"
