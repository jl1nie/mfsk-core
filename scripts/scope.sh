#!/usr/bin/env bash
# Which checks do these changed paths need? Reads paths on stdin, prints `KEY=0|1` lines for `eval`:
#   lib      mfsk-core, Cargo.*, toolchain -> the merge gate (and everything above it)
#   ffi      mfsk-ffi*, or lib -> `cargo doc` of the FFI crates (their docs are cbindgen's source)
#   ffitest  mfsk-ffi* -> the mfsk-ffi test suites (not for a library change alone, 2026-12-02)
#   rust     any Rust workspace path (hosttest, skimmer core/cli too) -> fmt + clippy + doc
#   skimmer  lib, or apps/skimmer/{core,cli}, apps/sdr-io -> `cargo test -p skimmer-core -p sdr-io`
#   esp      lib's sources / Cargo.toml, or embedded-poc/** -> `cargo check` of the embedded crates
# Anything else (docs, bindings, the Tauri GUI, wasm benches) needs none of them. Nor do the gates' own scripts
# (2026-12-07, #782): they change no code or data the gate tests, so running it proves nothing about them; the hook
# runs `bash -n` on them and CI runs on the push. Used by
# `.githooks/pre-push` and `scripts/verify.sh`, so the two cannot disagree.
lib=0 ffi=0 ffitest=0 rust=0 skimmer=0 esp=0
while IFS= read -r f; do
  case "$f" in
    "") ;;
    mfsk-core/CHANGELOG.md) ;;  # the copy of the root changelog (scripts/sync-changelog.sh), not a source
    mfsk-core/*|Cargo.toml|Cargo.lock|rust-toolchain.toml|.cargo/*)
      lib=1; ffi=1; rust=1; skimmer=1
      case "$f" in mfsk-core/src/*|mfsk-core/Cargo.toml|Cargo.*|rust-toolchain.toml) esp=1 ;; esac ;;
    mfsk-ffi/*|mfsk-ffi-abi/*) ffi=1; ffitest=1; rust=1 ;;
    hosttest/*) rust=1 ;;
    apps/skimmer/core/*|apps/skimmer/cli/*|apps/sdr-io/*) rust=1; skimmer=1 ;;
    apps/portable/*) rust=1 ;;
    embedded-poc/*) esp=1 ;;
  esac
done
echo "lib=$lib ffi=$ffi ffitest=$ffitest rust=$rust skimmer=$skimmer esp=$esp" | tr ' ' '\n'
