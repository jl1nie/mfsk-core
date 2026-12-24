# Feature flags and local checks

Moved out of the repo-root `CLAUDE.md` (2026-10-12): the feature flags that bite, and the two git hooks.

## Feature flags — the ones that bite

`default = ["std", "ft8", "ft4", "parallel", "fft-rustfft"]`;
`full` is every protocol + `uvpacket` + `packet-bytes` + `serde` +
`parallel` + host FFT. The full table with rationale is in
`mfsk-core/Cargo.toml`, which is worth reading as documentation — each
flag carries the measurement that justified it. The traps:

- **`fixed-point` = `cells-flow` + `cells-ap`; `old-s3-flow` is deprecated (2026-12-01, decoupling plan S5).** `cells-ap` (2026-12-03) is the FT8 cells flow's QSO-context AP rung, split out so an image without AP (ICAP) leaves it out; the whole-suite run below uses `full,cells-ap` so its tests run, and the feature matrix's `cells-flow` rows build without it. `cells-flow` is **additive**: `full,cells-flow` passes every test `full` passes (the whole suite, in pre-push and as its own CI job), has the faithful pipeline as the host's (`ft8_real_recordings_vs_jt9` 24 of 24) and the cells flows beside it. `old-s3-flow` implies `nstep-half` (and must) and `cells-flow`, is **not** additive, and is what the boards (`fixed-point` + `old-s3-flow`) and `embedded-host`'s `fixed-point` build; a test of the old flow's numbers is keyed on it, a test of the cells flows on `cells-flow`, and `fixed-point` keys nothing.
- **A test built only without `fft-rustfft`**: `tests/ft4_cells_8k_builtin_fft.rs` (the FT4 cells flow at 8 kHz on `engine::fft::BuiltinPlanner*`) is empty under the gate's `full`; CI's cells-flow suite runs it, and locally: `MFSK_REQUIRE_CORPUS=1 cargo test -p mfsk-core --release --no-default-features --features std,ft4,ft8,cells-flow,fft-extern,internal-testing --test ft4_cells_8k_builtin_fft`. A local green (pre-push, `verify.sh`) does not cover it.
- **(Earlier text, still true of `old-s3-flow`:) `fixed-point` implies `nstep-half`, and must.** Decoupled, host
  fixed-point ran a different time grid (NSTEP=NSPS/4) from embedded
  (NSPS/2) and produced a completely different candidate ranking on the
  same WAV — 4 vs 7 decodes on `qso3_busy` single-pass. The point of host
  fixed-point is to simulate embedded faithfully.
- **`wspr-ddc` and `wspr-ddc-cascade` are mutually exclusive** —
  `compile_error!` in `decode_scan_inner`. They swap WSPR's channelizer
  from the reference whole-slot FFT to the streaming down-converter
  (single-stage / two-stage cascade). Host default stays on the exact
  reference.
- **`internal-testing` is not optional for whole-crate commands.**
  Without it, `cargo clippy --all-targets --features full` reports `E0603`
  private-item errors in `fst4_wsjtx_samples` and the other tests that call `__internal`. That's a missing flag, not a regression you
  introduced — use the hook's own invocation before concluding otherwise.
- **`jt9` / `jt65` / `q65` stopped being host-only in #390** — they no
  longer force `fft-rustfft` (and with it `std`). Their FFTs go through
  `engine::fft`, the modules carry `alloc::` imports and
  `num_traits::Float` instead of `std`, and JT9's `downsam9` normalises
  its inverse explicitly instead of assuming rustfft's unscaled
  convention. Each has an `alloc,<mode>,fft-extern` row in the
  pre-push/CI feature matrix, which is the only build that catches a
  `std::` path creeping back. Compiling is all that changed: no
  fixed-point path and no board app drives them. `fst4` got there first
  by a shorter route (issue #306) — it never referenced `rustfft` at
  all.
- **`jtty` and `msk144` are features with no ZST.** Neither is in
  `PROTOCOLS`. `jtty`'s wire level (source, CRC-12, tbcc, tx, pack) needs
  no FFT, while `jtty::rx` / `dsp` / `assemble` compile only with
  `fft-rustfft` or `fft-extern`; the matrix has `jtty`, `alloc jtty` and
  `alloc jtty fft-extern` rows for exactly that split. `msk144`'s
  burst-scan sync needs an FFT feature too.
- **`uvpacket` declares `std` explicitly** (it reaches for
  `std::f32::consts::PI` and std's prelude). Making it genuinely
  no_std-capable is separate, deliberate work.
- `fft-extern` / `dotprod-extern` are the embedded hooks: the final binary
  supplies `mfsk_core_make_default_fft_planner` / `mfsk_core_dotprod_f32`.
  See `engine::fft`'s docs and `EMBEDDED.md` "The FFT extern Rust
  contract".
- `wspr-pass2-topn` and `wspr-fano-cap-fast` are embedded speed/floor
  trades, off on host so host stays `wsprd`-faithful. `wspr-fano-cap-fast`
  is **not a free knob upward** — raising the cycle budget past the
  reference starts manufacturing phantom decodes (swept table in
  `wspr::decode`).

## What each layer checks, and why (2026-12-02)

Decided after counting 13 days of runs (CI and the canary on every push, installers on every skimmer PR) and timing the local stages on an
Apple M5 (tier A+B ~425 s there; the feature matrix 118 s as `build --release`, 29 s as `check`; hosttest ~90 s). The rule: **a check
sits where it can break, once**; things not on crates.io are checked only when their own paths change.

| layer | what | not here |
|---|---|---|
| `pre-commit` | fmt, clippy, rustdoc, four minimal feature checks; the changelog copy equals the root one | tests |
| `pre-push` | the pre-commit lint unless pre-commit stamped the tree; for a library change the merge gate (tiers A + B, `full,internal-testing`); stamps the commit (`target/verify/pushed-<sha>`) | what CI runs on every push (below; `PREPUSH_FULL=1` runs it locally) |
| `scripts/verify.sh` | the merge gate on a clean checkout of HEAD, skimmer tests, `cargo check` of every embedded-poc crate that builds on its own (found by its files; a missing toolchain, target or generated input is a named SKIP; `--embedded` runs only this, before a release tag, where a FAIL or SKIP is reported and does not block) (`--all`: also pre-push's full stages); **not routine**: a test newly reading a data file, an embedded path, or asked (`CLAUDE.md` §4) | every change (the hook and CI are the verdict) |
| CI, every push | everything below (a push runs every job: the release gate reads the push run) | |
| `main-red.yml` | when CI fails on a push to `main`, opens an issue labelled `main-red` mentioning the owner (or comments on the open one); closes it when CI next passes on `main` (#782: `main` was red unnoticed from 07a49dbb) | pull requests |
| `external-inbox.yml` | on every issue and comment event and every 3 hours (silent unless an item is new; no `pull_request_target`: its 4 runs all ended in `startup_failure`, no log): open issues and PRs by anyone but the owner that the owner has not answered get the label `awaiting-owner` (a PR also gets the owner as requested reviewer) and are listed in one issue labelled `external-inbox`, which @-mentions the owner when an item joins and, on the Friday run, for items waiting 3 days or more, and closes itself when empty (2026-12-20: outside issue #781 unanswered for 15 days) | the owner's own items, bots |
| CI, pull request | by path: library (`src`), apps (`apps`), ABI and bindings (`bindings`), hosttest | skimmer installers |
| `toolchain-canary.yml` | Monday (stable, beta), and when `rust-toolchain.toml` changes; by hand for vectoriser-sensitive code | every push (its 14 red push runs were the repo's own tier A+B failing, not a compiler) |
| `release.yml` | CI on the tag's tree (or the same tree's PR run), tag and changelog copy, `cargo test -p mfsk-ffi` (desktop, mobile), the FFI binaries on every platform, the publish, **then** the GitHub release, then crates.io / docs.rs confirmation | |
| `skimmer-release.yml` | the skimmer's installers (Windows, macOS), on its own tag or by hand | pull requests |

**The light pre-push (2026-12-07, issue #782).** The hook used to build the feature matrix, run the whole suite under `full,cells-ap`,
the fixed-point / `old-s3-flow` suites and (for `mfsk-ffi` changes) the FFI tests, all of which CI runs again on the push. `git push` opens
its SSH connection before the hook runs; the hook ran long enough that the connection dropped and the push failed after
`✓ pre-push checks passed` (exit 141, the remote unmoved; twice on 2026-12-06), and the retry reran everything (the hook stamped
nothing). Now: the hook runs the lint and the merge gate; those stages move to CI only (the boards' build, which CI never ran, is its
own CI suite, `Test (the boards' build — fixed-point, old-s3-flow)`, from `scripts/boards-build-tests.sh`); the hook stamps the commit it
passed; `install-hooks.sh` sets `core.sshCommand` with a 30 s keepalive. The cost accepted: a feature-row `dead_code` or a fixed-point
regression now shows on CI after the push, not before it (pre-commit still checks the four rows that have broken a commit). The old
hook's stages, timed once (`scripts/pre-push-check.sh` as of 07a49dbb, `PREPUSH_LINT=1`, a 4-core cloud container, third-party crates
already built; 2 916 tests passed):

| stage | s | after #782 |
|---|---:|---|
| fmt, clippy, rustdoc (12 s of it installing the pinned toolchain's rustfmt) | 60 | hook (skipped on a pre-commit-stamped tree) |
| feature matrix, 37 release builds | 386 | CI |
| mfsk-ffi tests, desktop + mobile | 134 | CI, `release.yml` |
| boards' build: FT8 floors, T1's 12, `--lib`, `hash-table-small`, the shipped driver | 209 | CI (`scripts/boards-build-tests.sh`) |
| the whole suite under `full,cells-ap` (compile 274 s) | 959 | CI |
| **total** | **1 748** | |

The light hook on the push of this change (same machine, the lint cached by pre-commit): **700 s**, of it the merge gate 696 s (1 610
tests). The gate is now the whole of the hook's time, so it runs only for a change to what it tests: since the same day (`scripts/scope.sh`)
a change to the gates' own scripts (`pre-push-check.sh`, `scope.sh`, `.githooks/*`, `boards-build-tests.sh`, `feature-matrix.txt`) gets
`bash -n` and nothing else locally; the first push of this change ran the whole gate for scripts alone. On its first run the light hook
also found what the old one could not: `examples/pico_ft4.rs` did not compile under the gate's `full,internal-testing` (the old hook's
suite was `full,cells-ap`), and CI's tier A+B had been red on `main` since 07a49dbb.

What is not checked where, and accepted: a library change that leaves the C ABI building but shifts its run-time behaviour shows at the
release (the ABI tests run there), not on a push. `mfsk-serve` follows `main`, so its tests run on every push.

## Local checks — two hooks, and they are different

There are two, and **one line enables both** — they live side by side in
`.githooks/`. Each catches things the other doesn't:

```sh
git config core.hooksPath .githooks     # pre-commit AND pre-push
```

(`bash scripts/install-hooks.sh` does exactly this and lists what it
enabled. It used to *copy* a pre-push shim into `.git/hooks/` instead,
which git never ran: `core.hooksPath` makes git read hooks from that
directory **instead of** `$GIT_DIR/hooks`, never both. Following the
old two-line instruction therefore left the feature matrix silently
disabled — for however long both were configured, pushes went through
with no matrix and nothing said so. Fixed 2026-08-30 by moving the
pre-push hook into `.githooks/` where the same config line picks it
up.)

- `.githooks/pre-commit` — `cargo fmt --all --check`, `cargo clippy
  --workspace --all-targets --features full,internal-testing --no-deps --
  -D warnings`, and `RUSTDOCFLAGS="-D warnings" cargo doc -p mfsk-core
  --features full --no-deps`. The rustdoc step is there because broken
  intra-doc links block CI's `docs` job and pollute docs.rs.
- `scripts/pre-push-check.sh` — the lint above when the tree is not
  stamped, and for a library change the merge gate. `PREPUSH_FULL=1` adds
  what CI runs on every push: the **feature matrix**
  (`scripts/feature-matrix.txt`, the list `ci.yml`'s `feature-matrix` job
  builds), the whole suite under `full,cells-ap`, the boards' build
  (`scripts/boards-build-tests.sh`) and `mfsk-ffi`'s tests under both its
  feature sets. The matrix exists because PR #233 shipped code that
  compiled only under `full` — `dead_code` reachability depends on which
  cfg'd items a given feature set exposes, so passing one or two combos
  proves nothing about the rest.

CI (`ci.yml`) then runs: `changes` (a path filter that decides which sweep
suites are relevant), `lint`, `test` (the tier matrix — see below),
`feature-matrix`, `ffi` (`mfsk-ffi` Rust tests under both its feature
sets, the C++ driver including its multi-thread stress, and
`mfsk-app-shared-hosttest`), `cross` (windows-gnu + android arm64,
asserting the DLL exports its symbols and the `.so` is 16 KB aligned),
`docs`, and `publish-dry-run`. `RUSTFLAGS: -D warnings` is set globally.

**The host toolchain is pinned** in the root `rust-toolchain.toml`
(1.100.0 as of 2026-11-17), and every `dtolnay/rust-toolchain@` in
`ci.yml` / `release.yml` names that version — the `lint` job fails if
one doesn't. It was `@stable` until rustc 1.99.0's aarch64
loop-vectorizer hang (rust-lang/rust#163626) held two jobs for six
hours. The `msrv` job overrides it with `RUSTUP_TOOLCHAIN` (a toolchain
file outranks rustup's default). Downstream crates never see the pin,
so `toolchain-canary.yml` builds and tests on the latest stable and beta
every Monday, and on the stable when the pin changes (not on every push:
109 + 32 runs of ~15 min in 13 days, 2026-12-02), outside the merge gate; raise the pin once that is green on the
newer version. The `esp` toolchains under `embedded-poc/` are separate
and unaffected.

`kotlin` (the JNI shim + a JVM test over `bindings/kotlin/`) runs
per-PR too. **None of these three cost wall clock**: measured at 120 s,
90-140 s and ~70 s against the `Test (tier A+B)` job's ~300 s, which
gates every run anyway. The Kotlin one was briefly moved to release time
on the belief that it was slow — the 72-minute first run turned out to
be a hang in the shim, not a cost, and the measurement put it back.

`swift` (the XCTest suite over `bindings/swift/`, plus the
`aarch64-apple-ios` cross-compile) runs per-PR too, and is **the one
macOS runner in this repo**. It earns the slot twice: XCTest ships with
Xcode rather than with the Command Line Tools, and the iOS SDK is
Xcode's as well — which is why the `cross` job stops at Windows and
Android rather than iOS being missing.

To run them yourself: `bindings/kotlin/build.sh` (needs `JAVA_HOME` and
`kotlinc` on PATH) and `bindings/swift/scripts/test.sh` (needs Xcode;
it will point `DEVELOPER_DIR` at it if `xcode-select` is on the CLT).


