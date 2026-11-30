#!/usr/bin/env bash
# The public Rust API of `mfsk-core` against the last release tag, by `cargo-semver-checks`.
# Part of the release procedure (docs/notes/RELEASE_PROCEDURE.md, "API check"): run it before a version is chosen.
#
#   scripts/semver-check.sh                 # HEAD against the newest vX.Y.Z tag, with the features the release publishes (`full`)
#   scripts/semver-check.sh v0.16.2         # against that tag
#   scripts/semver-check.sh v0.16.2 fixed-point   # more features, on both sides (comma-free: one name each, repeat the arg)
#
# A reported break is a MINOR bump while the crate is 0.x, and an `**API change**` mark on the CHANGELOG entry that caused it.
# It does not see: the C ABI (diff `include/mfsk.h`), a behaviour change that keeps a signature, the embedded crates.
# Install once: `cargo install cargo-semver-checks --locked` (about 10 minutes). The last line is `SEMVER OK` / `SEMVER BREAK` / `SEMVER ERROR`.
set -uo pipefail
cd "$(git rev-parse --show-toplevel)"

if ! cargo semver-checks --version >/dev/null 2>&1; then
  echo "cargo-semver-checks is not installed: cargo install cargo-semver-checks --locked"
  echo "SEMVER ERROR: tool missing"; exit 2
fi
base="${1:-$(git tag --list 'v[0-9]*' --sort=-version:refname | grep -E '^v[0-9]+\.[0-9]+\.[0-9]+$' | head -1)}"
[ $# -gt 0 ] && shift
[ -n "$base" ] || { echo "SEMVER ERROR: no vX.Y.Z tag"; exit 2; }
git rev-parse -q --verify "$base^{commit}" >/dev/null || { echo "SEMVER ERROR: no such revision: $base"; exit 2; }

features=(--features full)
for f in "$@"; do features+=(--features "$f"); done

echo "== mfsk-core at $(git rev-parse --short HEAD) against $base (features: full${*:+ $*})"
out="$(cargo semver-checks check-release -p mfsk-core --baseline-rev "$base" --default-features "${features[@]}" 2>&1)"; rc=$?
printf '%s\n' "$out" | tail -n 80
if [ $rc -eq 0 ]; then echo "SEMVER OK ($base .. HEAD)"; exit 0; fi
if printf '%s' "$out" | grep -q -E "^--- failure|semver requires new major version|requires new .* version"; then
  echo "SEMVER BREAK ($base .. HEAD): a minor bump while 0.x; mark the CHANGELOG entry **API change**"; exit 1
fi
echo "SEMVER ERROR: the tool failed (exit $rc), see above"; exit 2
