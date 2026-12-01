#!/usr/bin/env bash
# The root CHANGELOG.md is the source; mfsk-core/CHANGELOG.md is its copy, because `cargo package` takes only files inside the
# crate's directory (the README is the one exception, through `readme = "../README.md"`), so without the copy the crates.io
# package has no changelog (found 2026-12-02 on mfsk-core 0.17.0).
#
#   scripts/sync-changelog.sh          copy the root file over the crate's
#   scripts/sync-changelog.sh --check  exit 1, with the fix, if they differ (pre-commit, CI's publish-dry-run, release.yml)
set -euo pipefail
cd "$(git rev-parse --show-toplevel)"
if [ "${1:-}" = "--check" ]; then
  cmp -s CHANGELOG.md mfsk-core/CHANGELOG.md || {
    echo "mfsk-core/CHANGELOG.md is not CHANGELOG.md: run scripts/sync-changelog.sh and commit both" >&2
    exit 1
  }
else
  cp CHANGELOG.md mfsk-core/CHANGELOG.md
fi
