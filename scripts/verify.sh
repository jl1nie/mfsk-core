#!/usr/bin/env bash
# "Is it green?" in one command, with an answer that cannot be misread.
#
#   scripts/verify.sh                run every stage, stop at the first failure
#   scripts/verify.sh --keep-going   run every stage whatever fails
#   scripts/verify.sh --no-esp       skip the embedded crates' checks
#   scripts/verify.sh --embedded     only the embedded stage (the release procedure's step: a release PR changes no embedded path)
#   scripts/verify.sh --quick        only the pre-push gate (what a push would run), no stamp
#   scripts/verify.sh --tree         also run the merge gate on the working tree (uncommitted changes)
#   scripts/verify.sh --all          ignore the scope: every stage, and pre-push's PREPUSH_FULL=1 stages (what CI
#                                    runs on every push: feature matrix, `full,cells-ap` suite, boards' build, mfsk-ffi)
#
# Scope: the paths changed against origin/main (commits + working tree) decide which stages run
# (scripts/scope.sh, the same rules as `.githooks/pre-push`): docs-only -> nothing to build, `VERIFY PASS`.
#
# Stages, in order (each only when its scope says so):
#   pre-push   scripts/pre-push-check.sh, scoped: fmt, clippy -D clippy::perf, rustdoc (skipped on a tree pre-commit
#              stamped); its gate is left to `clean` below (with --quick it runs here); with --all its full stages
#   clean      the merge gate (MFSK_REQUIRE_CORPUS=1 cargo test -p mfsk-core --features full,internal-testing
#              --release, tiers A + B) on a clean checkout of HEAD (a throwaway `git worktree`, no untracked
#              or ignored files): what CI sees. COMMIT FIRST: it tests HEAD, not the working tree. It catches a
#              test that passes here only because a generated, git-ignored corpus is on this disk. A clean
#              HEAD is the stronger form of the same test, so there is no second run on the working tree;
#              `--tree` adds it for an uncommitted change.
#   skimmer    cargo test -p skimmer-core -p sdr-io (library or skimmer paths)
#   embedded   cargo check --release in each embedded-poc crate that builds on its own, **in parallel with the rest**
#              (own target dirs). The crates are found, not listed: one with a `rust-toolchain.toml` or a `[build] target` in
#              its `.cargo/config.toml` is checked; a library built through its dependents (`embedded-shared`,
#              `mfsk-app-shared`) and `armv7a-size` (a nightly measurement, run.sh) are not. A crate whose toolchain or
#              target is not installed here, or whose `verify-needs` file names a path that is absent (a generated or
#              downloaded input, with the command that makes it), is SKIPped and named in the output; a skip is not a pass.
#              Not CI's: the crates are not crates.io's, and a check only says they build (docs/notes/DEV_CHECKS.md).
#
# A full PASS stamps `target/verify/passed-<HEAD sha>`; `.githooks/pre-push` then does not repeat the gate
# for that commit. (`--quick` runs only pre-push and stamps nothing.)
#
# The LAST line of output is `VERIFY PASS` or `VERIFY FAIL: <stage>[, <stage>]`, and the exit
# status is 0 only for PASS. Read that line, and nothing else, to know the result: run this
# directly (`run_in_background` with no `; echo` around it) so a completion notification's exit
# code is this script's. Per-stage logs are kept in $VERIFY_DIR (default target/verify) and the
# tail of a failing one is printed.
#
# Why `clean` exists (2026-10-25): two new tests read `embedded-poc/assets/ft4_sweep/*.wav`, which is
# in `.gitignore`. They passed here, in the reviewer's run and in pre-push, and failed in CI
# ("MFSK_REQUIRE_CORPUS is set but ft4_sweep is absent"), turning `main` red.
#
# Why the rest exists (2026-10-25): a background `bash pre-push-check.sh > log; echo "exit $?" >> log`
# reported "completed (exit code 0)" for the *wrapper* while the script had exited 101; the
# result was only found by reading the log. This script makes the verdict one line and the exit
# status honest.
set -uo pipefail

cd "$(git rev-parse --show-toplevel)"

KEEP_GOING=0
RUN_ESP=1
ONLY_EMBEDDED=0
QUICK=0
TREE=0
ALL=0
for arg in "$@"; do
  case "$arg" in
    --keep-going) KEEP_GOING=1 ;;
    --no-esp) RUN_ESP=0 ;;
    --embedded) ONLY_EMBEDDED=1 ;;
    --quick) QUICK=1 ;;
    --tree) TREE=1 ;;
    --all) ALL=1 ;;
    -h | --help)
      sed -n '2,/^set -uo/p' "$0" | sed '$d' | sed 's/^# \{0,1\}//'
      exit 0
      ;;
    *)
      echo "verify.sh: unknown option '$arg'" >&2
      exit 2
      ;;
  esac
done

VERIFY_DIR="${VERIFY_DIR:-target/verify}"
mkdir -p "$VERIFY_DIR"

# What changed: this branch against origin/main, plus the working tree.
base="$(git merge-base HEAD origin/main 2>/dev/null || true)"
if [ "$ALL" = 1 ] || [ -z "$base" ]; then
  lib=1 ffi=1 ffitest=1 rust=1 skimmer=1 esp=1
  echo "SCOPE all ($([ "$ALL" = 1 ] && echo "--all" || echo "no origin/main to compare with"))"
else
  changed="$( { git diff --name-only "$base" HEAD; git diff --name-only; git ls-files --others --exclude-standard; } | sort -u)"
  eval "$(scripts/scope.sh <<< "$changed")"
  echo "SCOPE lib=$lib ffi=$ffi ffitest=$ffitest rust=$rust skimmer=$skimmer esp=$esp ($(echo "$changed" | grep -c .) changed paths)"
fi
if [ "$ONLY_EMBEDDED" = 1 ]; then
  lib=0 ffi=0 ffitest=0 rust=0 skimmer=0 esp=1
  echo "SCOPE --embedded: the embedded stage only"
fi
failed=()
n=0

# stage <name> <command...>: run it with its output in a log; print one verdict line.
stage() {
  local name="$1"
  shift
  n=$((n + 1))
  local log="$VERIFY_DIR/$(printf '%02d' "$n")-$name.log"
  local start=$SECONDS
  "$@" >"$log" 2>&1
  local status=$?
  local took=$((SECONDS - start))
  # cargo test prints one `test result:` line per binary; sum them.
  local counts
  counts=$(awk '/^test result:/ {p += $4; f += $6; b++} END {if (b) printf "%d passed, %d failed, %d binaries", p, f, b}' "$log")
  local failed_tests=0
  if [ -n "$counts" ] && echo "$counts" | grep -qv " 0 failed"; then
    failed_tests=1
  fi
  if [ "$status" -eq 0 ] && [ "$failed_tests" -eq 0 ]; then
    echo "PASS  $name (${took}s)${counts:+ — $counts}"
    return 0
  fi
  echo "FAIL  $name (${took}s, exit $status)${counts:+ — $counts}   log: $log"
  echo "  ---- last lines of $log ----"
  tail -n 15 "$log" | sed 's/^/  | /'
  failed+=("$name")
  return 1
}

# Stop at the first failure unless --keep-going.
run() {
  stage "$@" || { [ "$KEEP_GOING" = 1 ] || finish; }
}

finish() {
  if [ "${#failed[@]}" -eq 0 ]; then
    # A stamp says "the gate passed on HEAD". Uncommitted *tracked* changes void it, unless none of them is a path the gate covers
    # (scripts/scope.sh: docs, notes, embedded-only paths... all keys 0): editing a note while this ran must not cost the stamp.
    dirty="$(git diff --name-only HEAD)"
    if [ "$QUICK" = 0 ] && { [ -z "$dirty" ] || ! scripts/scope.sh <<<"$dirty" | grep -qv '=0$'; }; then
      : >"$VERIFY_DIR/passed-$(git rev-parse HEAD)"
    fi
    echo "VERIFY PASS"
    exit 0
  fi
  local IFS=,
  echo "VERIFY FAIL: ${failed[*]}" | sed 's/,/, /g'
  exit 1
}

# The merge gate on a clean checkout of HEAD, sharing this clone's target directory (third-party
# crates are not rebuilt; the library is, because its path differs).
clean_checkout() {
  local root dir
  root="$(pwd)"
  dir="$root/$VERIFY_DIR/clean"
  git worktree remove --force "$dir" >/dev/null 2>&1
  rm -rf "$dir"
  git worktree add --detach "$dir" HEAD >/dev/null || return 1
  (cd "$dir" && MFSK_REQUIRE_CORPUS=1 CARGO_TARGET_DIR="$root/target" \
    cargo test -p mfsk-core --features full,internal-testing --release)
  local status=$?
  git worktree remove --force "$dir" >/dev/null 2>&1
  return $status
}

# The embedded-poc crates that build on their own, found by their files (see the header). Skips go to $VERIFY_DIR/embedded.skips,
# which the end of the run prints: the stage's log is only shown when it fails, and a skip must not be silent.
embedded_check() {
  local ok=0 dir crate chan tgt miss line path hint
  : >"$VERIFY_DIR/embedded.skips"
  for dir in embedded-poc/*/; do
    dir="${dir%/}"
    crate="$(basename "$dir")"
    [ -f "$dir/Cargo.toml" ] || continue
    chan="$(sed -n 's/^channel *= *"\(.*\)".*/\1/p' "$dir/rust-toolchain.toml" 2>/dev/null | head -1)"
    tgt="$(sed -n 's/^target *= *"\(.*\)".*/\1/p' "$dir/.cargo/config.toml" 2>/dev/null | head -1)"
    if [ -z "$chan$tgt" ]; then
      echo "-- $crate: no toolchain or target of its own (a library built through its dependents, or a tool)"
      continue
    fi
    if [ -n "$chan" ]; then
      rustup toolchain list 2>/dev/null | grep -q "^$chan" ||
        { echo "SKIP  $crate: the '$chan' toolchain is not installed" | tee -a "$VERIFY_DIR/embedded.skips"; continue; }
    else
      (cd "$dir" && rustup target list --installed 2>/dev/null | grep -qx "$tgt") ||
        { echo "SKIP  $crate: the target $tgt is not installed for its toolchain (rustup target add $tgt)" | tee -a "$VERIFY_DIR/embedded.skips"; continue; }
    fi
    miss=""
    if [ -f "$dir/verify-needs" ]; then
      while IFS= read -r line; do
        case "$line" in "" | "#"*) continue ;; esac
        path="${line%% *}"
        hint="${line#"$path"}"
        hint="${hint#"${hint%%[![:space:]]*}"}"
        [ -e "$dir/$path" ] || miss="$miss $path ($hint)"
      done <"$dir/verify-needs"
    fi
    if [ -n "$miss" ]; then
      echo "SKIP  $crate: missing input:$miss" | tee -a "$VERIFY_DIR/embedded.skips"
      continue
    fi
    echo "== $crate"
    (cd "$dir" && cargo check --release) || ok=1
  done
  return $ok
}

if [ "$rust" = 0 ] && [ "$esp" = 0 ]; then
  echo "SKIP  everything: no Rust or embedded path changed (docs, bindings, GUI, ...)"
  finish
fi

# The embedded check has its own target directories and toolchain: start it now, collect it at the end.
esp_pid=""
if [ "$QUICK" = 0 ] && [ "$esp" = 1 ]; then
  if [ "$RUN_ESP" = 1 ]; then
    ( stage embedded embedded_check >"$VERIFY_DIR/esp.verdict" 2>&1 ) &
    esp_pid=$!
  else
    echo "SKIP  embedded (--no-esp: the embedded crates were not compiled)"
  fi
fi

if [ "$rust" = 1 ]; then
  # The gate runs once: in `clean` (a clean checkout of HEAD), or here with --quick.
  PREPUSH_LIB="$lib" PREPUSH_FFI="$ffitest" PREPUSH_GATE="$([ "$QUICK" = 1 ] && echo "$lib" || echo 0)" \
    PREPUSH_FULL="$ALL" run pre-push bash scripts/pre-push-check.sh
fi
if [ "$QUICK" = 0 ] && [ "$lib" = 1 ]; then
  if [ "$TREE" = 1 ]; then
    run tree env MFSK_REQUIRE_CORPUS=1 cargo test -p mfsk-core --features full,internal-testing --release
  elif [ -n "$(git status --porcelain --untracked-files=no)" ]; then
    echo "NOTE  clean: the working tree has uncommitted changes; this stage tests HEAD only (--tree tests the tree too)"
  fi
  run clean clean_checkout
fi
if [ "$QUICK" = 0 ] && [ "$skimmer" = 1 ]; then
  run skimmer cargo test -p skimmer-core -p sdr-io
fi
if [ -n "$esp_pid" ]; then
  wait "$esp_pid"
  cat "$VERIFY_DIR/esp.verdict"
  [ -s "$VERIFY_DIR/embedded.skips" ] && cat "$VERIFY_DIR/embedded.skips"
  grep -q '^FAIL' "$VERIFY_DIR/esp.verdict" && failed+=("embedded")
fi
finish
