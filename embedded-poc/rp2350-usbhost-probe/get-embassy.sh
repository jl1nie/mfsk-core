#!/usr/bin/env bash
# Fetch embassy at the commit this probe was written against, into ./embassy (git-ignored). A path dependency, not a git one: the cyw43
# firmware blobs (`embassy/cyw43-firmware/`, "permissive binary license") are read by `include_bytes!` from the same checkout.
# USB host (`embassy-usb`'s `host`, `embassy-rp`'s `usb::host`) and the `embassy-net` this uses are *unreleased* at this commit (2026-12-07):
# they are not the versions `rp2350-wifi` builds against.
set -euo pipefail
cd "$(dirname "$0")"
REV=07b1da47035bd7cb7f1be3a77c769e02299aab2a
if [ ! -d embassy/.git ]; then git init -q embassy && git -C embassy remote add origin https://github.com/embassy-rs/embassy; fi
git -C embassy fetch -q --depth 1 origin "$REV"
git -C embassy checkout -q FETCH_HEAD
echo "embassy at $(git -C embassy rev-parse --short HEAD)"
