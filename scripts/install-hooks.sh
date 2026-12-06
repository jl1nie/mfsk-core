#!/usr/bin/env bash
# Point git at this repo's hooks.  Run once after cloning:
#   bash scripts/install-hooks.sh
#
# Both hooks live in `.githooks/` and are enabled by a single config
# setting, so this script is a convenience wrapper around one line:
#
#   git config core.hooksPath .githooks
#
# It used to *copy* a pre-push shim into `.git/hooks/` instead, which
# could never fire: `core.hooksPath` — set by this same repo's own
# setup instructions, in README.md and CONTRIBUTING.md — makes git read
# hooks from that directory *instead of* `$GIT_DIR/hooks`, never both.
# So following both instructions silently disabled the feature matrix,
# and nothing said so. Verified 2026-08-30; see `.githooks/pre-push`.
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$REPO_ROOT"

git config core.hooksPath .githooks
echo "core.hooksPath -> .githooks"
for h in .githooks/*; do
  [ -x "$h" ] && echo "  enabled $(basename "$h")"
done

# `git push` opens its SSH connection before the pre-push hook runs; a hook of some minutes left it idle until it
# dropped, and the push failed after the hook passed (exit 141, the remote unmoved; twice on 2026-12-06, issue #782).
# A keepalive holds it open. Only when nothing is configured: a user's own core.sshCommand is left alone.
if [ -z "$(git config --get core.sshCommand || true)" ]; then
  git config core.sshCommand "ssh -o ServerAliveInterval=30 -o ServerAliveCountMax=20"
  echo "core.sshCommand -> ssh with a 30 s keepalive (pushes outlive a long pre-push hook)"
else
  echo "core.sshCommand already set ($(git config --get core.sshCommand)), left as is"
fi

# A shim left behind by the old version of this script is now dead
# weight — git will not run it — but leaving it in place invites the
# next reader to believe the gate is installed twice.
if [ -e .git/hooks/pre-push ]; then
  echo
  echo "note: .git/hooks/pre-push exists and is now SHADOWED by core.hooksPath."
  echo "      It is a leftover from the previous install method and never runs."
  echo "      Remove it with:  rm .git/hooks/pre-push"
fi
