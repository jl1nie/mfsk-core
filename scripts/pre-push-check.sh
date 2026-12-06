#!/usr/bin/env bash
# Pre-push gate. Runs automatically as `.githooks/pre-push` (enable with `git config core.hooksPath .githooks`, or
# `bash scripts/install-hooks.sh`, which sets exactly that); also safe to run by hand.
#
# Light by default (issue #782, 2026-12-07): what CI runs again after every push stays in CI. The hook used to build the
# whole feature matrix, run the whole suite under `full,cells-ap`, the fixed-point suites and the mfsk-ffi tests on top of
# the gate; it took long enough that `git push`'s SSH connection, opened before the hook runs, dropped while it ran, and the
# push failed after `✓ pre-push checks passed` (exit 141, the remote unmoved; twice on 2026-12-06), then reran it all.
#
#   always                     fmt, clippy -D warnings -D clippy::perf, rustdoc (skipped when pre-commit stamped this tree)
#   library paths changed      the merge gate: tiers A + B under `full,internal-testing`
#   PREPUSH_FULL=1             also what CI runs on every push: the feature matrix (scripts/feature-matrix.txt, ci.yml's
#                              `feature-matrix` job), the whole suite under `full,cells-ap` (`cells-flow is additive`), the
#                              boards' build (scripts/boards-build-tests.sh), the mfsk-ffi tests (desktop, mobile)
#
# A pass with the gate run stamps `target/verify/pushed-<HEAD sha>`, as `scripts/verify.sh` stamps `passed-<sha>`:
# `.githooks/pre-push` skips the gate for a stamped commit, so a push retried after a network failure does not rerun it.
#
# Switches (`.githooks/pre-push` sets the first two from the pushed paths, scripts/scope.sh; a by-hand run defaults to 1):
#   PREPUSH_LIB=0    no library path changed: no gate, no library stages
#   PREPUSH_FFI=0    no mfsk-ffi path changed: no mfsk-ffi tests (only run with PREPUSH_FULL=1 anyway)
#   PREPUSH_GATE=0   skip the gate (scripts/verify.sh runs it on a clean checkout of HEAD instead)
#   PREPUSH_LINT=1   force fmt / clippy / rustdoc even when the tree is stamped
#   PREPUSH_FULL=1   everything above, as before #782 (also `scripts/verify.sh --all`)
#
# Why the feature matrix exists at all (PR #233, 2026-08): code that compiled clean only under `full` reached main; `dead_code`
# depends on which cfg'd items a given feature set reaches, so one or two combos say nothing about the rest. CI's
# `feature-matrix` job builds every row on every push and PR that touches the library; pre-commit checks the four rows that
# have each broken a commit before.
set -euo pipefail

cd "$(git rev-parse --show-toplevel)"

PREPUSH_LIB="${PREPUSH_LIB:-${PREPUSH_MATRIX:-1}}" # PREPUSH_MATRIX: the name before #782
PREPUSH_FFI="${PREPUSH_FFI:-1}"
PREPUSH_GATE="${PREPUSH_GATE:-$PREPUSH_LIB}"
PREPUSH_FULL="${PREPUSH_FULL:-0}"
[ "$PREPUSH_LIB" = 1 ] || PREPUSH_GATE=0

# One line a stage and its time, so a slow push says where the time went.
started=$SECONDS
stage_name=""
stage_start=$SECONDS
stage() {
  if [ -n "$stage_name" ]; then echo "  ($stage_name: $((SECONDS - stage_start)) s)"; fi
  stage_name="$1"
  stage_start=$SECONDS
  [ -z "$1" ] || echo "► $1"
}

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
  stage "cargo fmt --check"
  cargo fmt --check

  stage "cargo clippy (full features, tests)"
  cargo clippy --workspace --all-targets --features full,internal-testing --no-deps -- \
    -D warnings -D clippy::perf

  stage "cargo doc (full features)"
  RUSTDOCFLAGS="-D warnings" cargo doc -p mfsk-core --no-deps --features full
else
  echo "► fmt, clippy, rustdoc: already passed on this tree at commit time (target/verify/lint-ok-*), skipped"
fi

if [ "$PREPUSH_GATE" = 1 ]; then
  stage "the merge gate: tiers A + B (full,internal-testing)"
  MFSK_REQUIRE_CORPUS=1 cargo test -p mfsk-core --features full,internal-testing --release
fi

if [ "$PREPUSH_FULL" = 1 ] && [ "$PREPUSH_LIB" = 1 ]; then
  stage "feature matrix (scripts/feature-matrix.txt, the list ci.yml's feature-matrix job builds too)"
  # Not `mapfile` (macOS ships bash 3.2); `""` is the row with no features.
  while IFS= read -r -u 3 features; do
    case "$features" in "" | "#"*) continue ;; esac
    [ "$features" = '""' ] && features=""
    echo "  · [${features:-<none>}]"
    if [ -z "$features" ]; then
      RUSTFLAGS="-D warnings" cargo build -p mfsk-core --no-default-features --release
    else
      RUSTFLAGS="-D warnings" cargo build -p mfsk-core --no-default-features --features "$features" --release
    fi
  done 3<scripts/feature-matrix.txt

  # `cells-flow` is additive: the WHOLE suite with it (and `cells-ap`, which implies it) added; CI's
  # `cells-flow is additive — the whole suite` job is the same line (a reviewer found, 2026-12-01, that a selected list
  # let a public 8 kHz entry change under the feature).
  stage "the whole suite beside the cells flows (full,cells-ap,internal-testing)"
  RUSTFLAGS="-D warnings" MFSK_REQUIRE_CORPUS=1 cargo test -p mfsk-core --release --no-default-features \
    --features full,cells-ap,internal-testing --no-fail-fast

  stage "the boards' build (scripts/boards-build-tests.sh)"
  bash scripts/boards-build-tests.sh
fi

if [ "$PREPUSH_FULL" = 1 ] && [ "$PREPUSH_FFI" = 1 ]; then
  # `desktop` is the default; `mobile` drops rayon and serde. **Tested, not merely built**: `mfsk_runtime_configure`
  # reports UNSUPPORTED on a build with no thread pool, and a test asserting only the `parallel` half compiled under
  # `mobile` and failed at run time (a red CI run, 2026-09-13). CI's `ffi` job and `release.yml` run both.
  stage "mfsk-ffi tests (desktop, mobile)"
  for ffi_features in "desktop" "mobile"; do
    echo "  · [$ffi_features]"
    RUSTFLAGS="-D warnings" cargo test -p mfsk-ffi --release \
      --no-default-features --features "$ffi_features"
  done
fi
stage ""

# The gate passed on HEAD's tree: stamp the commit (tracked changes the gate covers would void it, as in scripts/verify.sh).
if [ "$PREPUSH_GATE" = 1 ]; then
  dirty="$(git diff --name-only HEAD)"
  if [ -z "$dirty" ] || ! scripts/scope.sh <<<"$dirty" | grep -qv '=0$'; then
    mkdir -p target/verify
    : >"target/verify/pushed-$(git rev-parse HEAD)"
  fi
fi

echo "✓ pre-push checks passed ($((SECONDS - started)) s)"
