#!/usr/bin/env bash
# The library's tests under the boards' build: `fixed-point` + `old-s3-flow` (the numeric path every embedded build ships),
# the no-rustfft driver that ships, and `hash-table-small`'s table. Nothing in the merge gate (`full,internal-testing`) runs
# these: they drifted silently for three weeks once (#280's lag window, issue #359) before anyone measured them.
#
# Run by CI's `Test (the boards' build — fixed-point, old-s3-flow)` job on every push and on every PR that touches the library,
# and by `scripts/pre-push-check.sh` only with PREPUSH_FULL=1 (or `scripts/verify.sh --all`). It was a stage of the pre-push hook
# until 2026-12-07 (issue #782: the hook's length made pushes fail), and CI ran none of it: moved here so both read one list.
#
# `-D warnings` here too, since 2026-09-21. It used to be left off because the no-std arm emitted 32 `unused import:
# num_traits::Float` warnings: those imports are needed when nothing in the graph links std, and the dev-only `rustfft` does,
# which makes f32's own methods visible and the trait unused. Each site now says so with an `allow`.
set -euo pipefail

cd "$(git rev-parse --show-toplevel)"
export RUSTFLAGS="-D warnings" MFSK_REQUIRE_CORPUS=1

echo "► FT8 recall floors and the cells flows under the boards' build: fixed-point + old-s3-flow (issue #359)"
cargo test -p mfsk-core --release --no-default-features \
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
echo "► T1 under fixed-point + old-s3-flow: the 12 recordings that pass there"
cargo test -p mfsk-core --release --no-default-features \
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

# The old S3 flow's *unit* tests (`--lib`: `coarse_lib`'s `carrier_scores_are_the_scores_at_every_position`, the cells flow's) exist only under `old-s3-flow`.
echo "► unit tests under fixed-point + old-s3-flow (--lib)"
cargo test -p mfsk-core --release --no-default-features \
  --features full,fixed-point,old-s3-flow,internal-testing --lib

# `hash-table-small` (the boards' callsign table: one LRU of `CallsignHashTable::with_capacity22`'s size) is built by the feature matrix but its unit tests ran
# nowhere else (a reviewer, 2026-12-06): the table's tests under the feature, a second.
echo "► hash-table-small: the callsign table's unit tests"
cargo test -p mfsk-core --release --features full,hash-table-small,internal-testing --lib hash_table

# The `not(fft-rustfft)` sibling: the driver that actually ships (`decode_block_multipass` has two `#[cfg]`-gated bodies split on that flag — see
# `ft8_embedded_driver_recall.rs`'s module doc). `ft8_decode_block_streaming` stays out: it has no `fixed-point` i16 FFT shim of its own and isn't
# fixed-point-specific (streaming-vs-batch consistency, unaffected by numeric path).
echo "► the shipped driver (no rustfft): ft8_embedded_driver_recall"
cargo test -p mfsk-core --release --no-default-features \
  --features alloc,ft8,fft-extern,fixed-point,old-s3-flow,internal-testing \
  --test ft8_embedded_driver_recall

echo "✓ boards' build tests passed"
