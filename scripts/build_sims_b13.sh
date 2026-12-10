#!/usr/bin/env bash
# The simulators of the per-use tier-C corpora (scripts/gen_usecase_wavs.py), built from WSJT-X v3.3.0-beta13:
#   target/upstream/build-v3.3.0-beta13/sims/{fst4sim,ft4sim,jt65sim}/  relinked from the tag's CMake tree with the seeded stub
#   (scripts/build_jt65sim.sh <cmake-dir> <out> <target>), wsprsim (Fortran, WAV output) and jt9sim (standalone) from its sources.
# Needs scripts/build_jt9_upstream.sh <WSJT-X clone> v3.3.0-beta13 first (the CMake tree and `git archive` source it leaves).
# Prints each simulator's sha256 (the corpus stamp records it).
set -euo pipefail
cd "$(dirname "$0")/.."
TAG=v3.3.0-beta13
B="$PWD/target/upstream/build-$TAG"
S="$PWD/target/upstream/wsjtx-$TAG"
O="$B/sims"
[ -d "$B" ] && [ -d "$S" ] || { echo "run scripts/build_jt9_upstream.sh ../WSJT-X $TAG first" >&2; exit 1; }
make -C "$B" -j"$(nproc)" fst4sim ft4sim jt65sim >/dev/null
for t in fst4sim ft4sim jt65sim; do scripts/build_jt65sim.sh "$B" "$O/$t" "$t" >/dev/null; done
scripts/build_wsprsim.sh "$S" "$O/wsprsim" >/dev/null
scripts/build_jt9sim.sh "$S" "$O/jt9sim-build" >/dev/null 2>&1 || true
cp "$O/jt9sim-build/jt9sim" "$O/jt9sim"
sha256sum "$O"/{fst4sim/fst4sim,ft4sim/ft4sim,jt65sim/jt65sim,wsprsim/wsprsim,jt9sim}
