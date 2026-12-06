# Contributing

Thanks for the interest. `mfsk-core` is a 1:1 Rust port of the WSJT-X
algorithms, so changes are easiest to review when they either (a) stay
close to the upstream Fortran source they mirror, or (b) clearly
explain any deliberate departure.

## Dev setup

After cloning:

```
git config core.hooksPath .githooks
```

That one line wires up both hooks in `.githooks/`, so your commits and
pushes match what CI will check:

- `pre-commit` — `cargo fmt --check` + `cargo clippy --workspace
  --all-targets -- -D warnings` + rustdoc.
- `pre-push` — the above (skipped when pre-commit already checked the
  tree) and, for a library change, the tier A+B merge gate
  (`scripts/pre-push-check.sh`, also runnable by hand). Skipped when
  the push is deletions only. The feature matrix, the `cells-ap` suite,
  the boards' build and the FFI tests run in CI on every push
  (`PREPUSH_FULL=1` runs them locally).

The push hook runs the merge gate for a library change; to run it
yourself while working:

```
MFSK_REQUIRE_CORPUS=1 cargo test -p mfsk-core --features full,internal-testing --release
```

Runs ~150 tests in under a minute, including end-to-end synth → decode
roundtrips for every protocol.

## Repository layout

```
mfsk-core/              — published library crate (crates.io)
  src/
    engine/             — protocol traits, DSP, sync, LLR, pipeline
    fec/                — LDPC, convolutional/Fano, Reed-Solomon, QRA
    msg/                — 77-bit / 72-bit / 50-bit codecs + DecodeRequest
    ft8/ ft4/ fst4/
    wspr/ jt9/ jt65/
    q65/ msk144/        — per-protocol modules (feature-gated)
    uvpacket/           — applied non-WSJT example
  tests/                — integration tests
mfsk-ffi/               — C ABI wrapper, not published to crates.io
  src/lib.rs            — mfsk_* functions
  include/mfsk.h        — cbindgen-generated, committed
  examples/cpp_smoke/   — runnable C++ driver (part of CI)
mfsk-ffi-abi/           — shared #[repr(C)] types the ABI re-emits
hosttest/               — host-runnable half of the embedded app crates
bindings/kotlin/        — JNI shim + Mfsk.kt (own CI job)
bindings/swift/         — SwiftPM package over the same ABI (own CI job)
.githooks/pre-commit    — local fmt + clippy fence
.github/workflows/
  ci.yml                — lint + test + feature matrix + FFI + docs
  release.yml           — tag-triggered crates.io publish
```

## Relationship to WSJT-X

Every algorithm file in `src/` cites the `lib/*.f90` / `lib/*.c` file
it ports, as `<file>:<line>` or `<file>:<line-range>`. When changing a
decoder internal, the expected workflow is:

1. Read the corresponding WSJT-X source.
2. Make the matching change in Rust.
3. Keep the comment pointers valid — if you restructure, update the
   `Ported from…` note so the next reader can cross-reference.

**Citations are against the `v3.2.0-rc1` tag of `WSJTX/wsjtx`** (issue
#467) — not `master`, which moves, and not this project's own earlier
reference commit `2b9d654`. Line numbers drift between trees on files
that see any edit at all: two citations landed off by one line, and one
by four, from checking a `master`/`develop` checkout instead of the
pinned tag (caught auditing #467 itself). A citation from an older tree
that hasn't been re-checked carries that tree instead
(`2b9d654:lib/foo.f90:42`), rather than silently implying `v3.2.0-rc1`.
`docs/notes/BENCHMARKS.md`'s "Which `jt9`" section has the worktree
recipe (`git worktree add <dir> v3.2.0-rc1`) — use the same tree for
reading source as for building any reference `jt9`/`ft8sim` binary you
compare against.

Algorithmic corrections that *diverge* from WSJT-X (e.g. we implement a
smarter refiner than upstream) are welcome, but call them out in a
comment so readers don't assume the Rust code is still a faithful port.

## Adding a new protocol

The payoff of the trait-based abstraction shows up here. To add, say,
a new LDPC-based mode:

1. Create `src/<mode>/mod.rs` and define a ZST (e.g. `pub struct MyMode;`).
2. `impl ModulationParams for MyMode` — tone count, symbol rate, Gray
   map, GFSK shaping constants.
3. `impl FrameLayout for MyMode` — N_SYMBOLS, N_DATA, N_SYNC, slot
   length, sync-block pattern.
4. `impl Protocol for MyMode` — bind `type Fec = …;` and
   `type Msg = …;` to existing codecs (or add a new FEC under `fec/`).
5. Optionally add `decode.rs` / `encode.rs` thin wrappers that call
   into `crate::engine::pipeline::decode_frame::<MyMode>` (crate-private; a test
   reaches it through `mfsk_core::__internal::pipeline`) and the synth helpers. The pipeline does not need to change.
6. Feature-gate: `#[cfg(feature = "<mode>")]` in `src/lib.rs` and
   `Cargo.toml`.
7. Add a trait-surface test (modulation / frame constants round-trip
   through the trait) and a synth → decode roundtrip test.

FST4-60A is the most recent example — it was added post-hoc without
modifying any shared pipeline code. Cross-reference its commit when
in doubt.

## Testing philosophy

Tests are organised by **the property they assert**, not by where the
file lives. The previous split (unit / integration / FFI) described
location only, and left the suite overwhelmingly weighted toward one
property — recall — with no vocabulary for the others.

That gap was measurable. In a single session (2026-08-11) seven
defects were found and shipped fixes for; **zero** were caught by the
existing suite. The clearest case: WSPR's recall test reported 8/8 on
the WSJT-X golden while the decoder simultaneously emitted 8 phantom
decodes on the same audio — a 50 % false-decode rate, green the whole
time, because recall only ever asks "did the expected messages come
out?" and never "did anything else?".

### The four tiers

| Tier | Property | When it runs | Corpus |
|---|---|---|---|
| **A — Invariants** | unit tests, `protocol_invariants`, encode→decode roundtrips, bit-exact parity (streaming == batch, no-alloc == `Vec`), TX waveform properties | every PR | none (synthetic) |
| **B — Golden fidelity** | **recall** (floor) + **precision** (phantom ceiling) + **SNR accuracy** vs a reference decoder, on real recordings | every PR | vendored in `embedded-poc/assets/golden/`; **missing = failure** in CI |
| **C — Sensitivity** | AWGN / fading threshold curves (**recall**), and the **unexpected decodes** per SNR cell (**precision**) | **before a release**, locally | generated, ~17 GB, gitignored |
| **D — none** | print-only probes and diagnostics | — | deleted; a test that cannot fail is not a test |

**Tier B is written through `tests/common/golden.rs::assert_golden`,
which takes recall and precision together.** There is deliberately no
recall-only entry point: adding a golden test for a protocol forces a
decision about its phantom budget. Target `max_extra: 0`; a non-zero
budget is a documented debt, not a default.

Tier B must not silently skip. `tests/common/corpus.rs` panics on a
missing asset when `MFSK_REQUIRE_CORPUS=1`, which CI sets. Before the
recordings were vendored, every WSJT-X-sample test resolved from a
sibling checkout CI does not have, so five protocols' golden tests
skipped and reported success.

Tier C is **not** run by CI — the corpora need WSJT-X's Fortran
simulators built and are far too large. Run it locally before cutting
a release, or when you have changed something that moves sensitivity.

**Tier C asserts precision too, for FT8, FT4 and FST4.** Every sweep WAV
holds one injected transmission plus noise, so any other decoded message
was not sent: the sweeps write it into the CSV's `extra` column, the
baseline (`sweep-baseline.json`, `_meta.precision`) stores it per SNR
cell, and `sweep-regression-check.py` flags a group that gains at least 3
and at least 1.5x the baseline. This is the part tier B cannot give: tier
B has three real FT8 recordings, tier C has hundreds of weak and strong
cells. Until 2026-09 tier C measured recall only. That was not decided
anywhere: #264 put precision in tier B after the WSPR case, and c757d32
then trimmed the release runner to "the real recall gate" for speed, which
dropped the one probe that counted false accepts (`ft8_strictness_probe`).
The first run with the column found FT8 emitting CRC-valid garbage next to
a strong signal (`hard_errors` 28-36, random call signs) at -10 and -15 dB,
where `jt9` decodes only the injected message.

### Decode strategies must each be guarded

A protocol's `DecodeRequest` exposes more than one decode strategy,
and **the phantom-prone code lives in the non-default ones**. Both
false-decode bugs this suite has actually shipped were in a
subtraction path, not the plain one: issue #243's was in
`__staged_sic`'s post-hoc `retain`, and #253's in `.sic_early()`.
Guarding only `decode()` therefore tests the path least likely to
break.

Current coverage — every cell must stay filled:

| protocol | default | `.sic_rounds(n)` | `.sic_early()` |
|---|---|---|---|
| FT8 | total-decode ceiling | exact-set golden | ceiling + named `7Y8CIH` guard |
| FT4 | precision budget 0 | precision budget 0 | *not implemented* |

FST4/Q65/WSPR/JT9/JT65/MSK144 have no SIC strategy to guard —
`SupportsSicRounds`/`SupportsSicEarly` are implemented for FT8/FT4
only, mirroring an upstream WSJT-X absence.

When adding a strategy, add its precision guard in the same PR.

### Which tests to run for a given change

| You changed | Run |
|---|---|
| `src/<proto>/decode*` — candidate selection, acceptance, dedup | that protocol's tier A + B, **especially precision** |
| `src/engine/**` — shared DSP/pipeline | tier A + B for **every** protocol on that path (FT4, FST4 and the generic pipeline all share it) |
| an SNR formula | that protocol's tier B SNR check, against real `jt9`/`wsprd` |
| `src/<proto>/tx.rs`, `engine::dsp::{gfsk,envelope}` | tier A TX waveform tests for **all** protocols |
| FEC / LLR / decoding algorithm | tier A + B, **plus tier C before the next release** — these move the threshold |
| a new protocol | fill every tier A and B cell, precision included |

FFI smoke tests (`mfsk-ffi/examples/cpp_smoke/`) exercise every
protocol through the C ABI, including multi-threaded stress, and run
in CI's `ffi` job.

Keeping tiers A and B green is the baseline expectation for a merge.

## Commit messages

Conventional-ish: a short imperative subject ("fix: FST4 sync pattern
off-by-one"), empty line, and a paragraph or two explaining the *why*
and any cross-references to WSJT-X source. Include the upstream
SHA / file:line if you pulled an algorithmic change from there.

## License

Contributions are GPL-3.0-only (GPL version 3), matching the crate and WSJT-X
upstream, which states "version 3" and not "or later" (#569).
