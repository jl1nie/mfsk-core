// SPDX-License-Identifier: GPL-3.0-only
//! Common test fixtures: channel models, RNG helpers, asset paths,
//! WAV loaders.

pub mod air_channel;
pub mod channel;
pub mod corpus;
pub mod corpus_truth;
#[allow(dead_code)]
pub mod iq;
// The CoreS3 FT4 receiver reproduced on the host. Gated the way it
// compiles: `ft4` for the protocol, and one FFT backend because
// `engine::sync2d` needs one.
#[allow(dead_code)]
#[cfg(all(feature = "ft4", any(feature = "fft-rustfft", feature = "fft-extern")))]
pub mod ft4_rx_mirror;
// FT8-specific (qso3_busy.wav golden reference shared across
// tests/ft8_qso3_*.rs) but lives alongside the other shared fixtures
// rather than duplicated per file — see its own module doc for why.
#[allow(dead_code)]
pub mod ft8_qso3;
// The WSJT-X FT4 sample's `jt9` reference, shared by the FT4 decoders' tests.
#[allow(dead_code)]
pub mod ft4_golden;
// uvpacket is an experimental example, not a feature of this crate —
// its Eb/N0 helpers are gated so the shared scaffolding stays usable
// without it.
pub mod golden;
#[allow(dead_code)]
pub mod pack77_fixture;
#[cfg(feature = "uvpacket")]
pub mod uvpacket_channel;

/// Minimal RIFF/WAVE loader — parses the standard `fmt ` + `data`
/// chunks (plus any `JUNK` / `LIST` / `bext` chunks ahead of `data`)
/// and returns mono i16 samples. Asserts 12 kHz / mono / 16-bit PCM.
/// Source-faithful port of the strictest pre-existing loader
/// (`tests/ft8_decode_block_real_qso.rs::load_wav_i16` before the
/// v0.6.0 consolidation in #49 cat A).
///
/// `dead_code`: each integration test is its own crate, so consumers
/// that don't load WAVs (e.g. uvpacket tests) see this fn as unused.
#[allow(dead_code)]
pub fn load_wav_i16(path: impl AsRef<std::path::Path>) -> Vec<i16> {
    let p = path.as_ref();
    load_wav_i16_opt(p).unwrap_or_else(|| {
        panic!(
            "load WAV failed (missing or non-conforming): {}",
            p.display()
        )
    })
}

/// f32-normalised version of [`load_wav_i16`]. Returns samples in
/// approximately `[-1.0, 1.0)` (i16 / 32_768).
#[allow(dead_code)]
pub fn load_wav_f32(path: impl AsRef<std::path::Path>) -> Vec<f32> {
    load_wav_i16(path)
        .into_iter()
        .map(|s| s as f32 / 32_768.0)
        .collect()
}

/// Soft variant of [`load_wav_i16`] — returns `None` if the file is
/// missing, not a RIFF/WAVE, or not 12 kHz / mono / 16-bit PCM. Used
/// by tests that skip cleanly when the WSJT-X reference tree is not
/// at the expected sibling path.
#[allow(dead_code)]
pub fn load_wav_i16_opt(path: impl AsRef<std::path::Path>) -> Option<Vec<i16>> {
    let bytes = std::fs::read(path).ok()?;
    if bytes.len() < 12 || &bytes[0..4] != b"RIFF" || &bytes[8..12] != b"WAVE" {
        return None;
    }
    let mut i = 12usize;
    let mut sample_rate = 0u32;
    let mut bits = 0u16;
    let mut channels = 0u16;
    let mut data_off = 0usize;
    let mut data_len = 0usize;
    while i + 8 <= bytes.len() {
        let id = &bytes[i..i + 4];
        let len = u32::from_le_bytes(bytes[i + 4..i + 8].try_into().ok()?) as usize;
        i += 8;
        if id == b"fmt " && i + 16 <= bytes.len() {
            channels = u16::from_le_bytes(bytes[i + 2..i + 4].try_into().ok()?);
            sample_rate = u32::from_le_bytes(bytes[i + 4..i + 8].try_into().ok()?);
            bits = u16::from_le_bytes(bytes[i + 14..i + 16].try_into().ok()?);
        } else if id == b"data" {
            data_off = i;
            data_len = len.min(bytes.len() - i);
        }
        i += len;
        if len % 2 == 1 {
            i += 1;
        }
    }
    if channels != 1 || sample_rate != 12_000 || bits != 16 || data_off == 0 {
        return None;
    }
    let samples = &bytes[data_off..data_off + data_len];
    Some(
        samples
            .as_chunks::<2>()
            .0
            .iter()
            .map(|b| i16::from_le_bytes(*b))
            .collect(),
    )
}

/// Soft f32 variant. See [`load_wav_i16_opt`].
#[allow(dead_code)]
pub fn load_wav_f32_opt(path: impl AsRef<std::path::Path>) -> Option<Vec<f32>> {
    Some(
        load_wav_i16_opt(path)?
            .into_iter()
            .map(|s| s as f32 / 32_768.0)
            .collect(),
    )
}

/// Opens (or reuses) a per-trial CSV for a sensitivity sweep test, for
/// `scripts/sweep-regression-check.py` to diff against
/// `docs/notes/sweep-baseline.json`. Returns `None` if `env_var` isn't
/// set (the common case — this is opt-in instrumentation, see e.g.
/// `fst4_sweep.rs`'s `MFSK_FST4_SWEEP_CSV` doc comment).
///
/// Append-mode, writing `header` only when the file doesn't already
/// exist: `scripts/run-sensitivity-sweeps.sh`'s narrow per-mode/
/// per-channel reruns (`scripts/sweep-narrow-plan.py`) invoke the same
/// sweep binary several times with different `MFSK_*_SWEEP_MODES` /
/// `_CHANNELS` filters, all pointed at the same output path — each
/// invocation should add rows, not truncate the previous one's.
#[allow(dead_code)]
pub fn sweep_csv_writer(env_var: &str, header: &str) -> Option<std::fs::File> {
    let path = std::env::var(env_var).ok()?;
    let existed = std::path::Path::new(&path).exists();
    let mut f = std::fs::OpenOptions::new()
        .create(true)
        .append(true)
        .open(&path)
        .unwrap_or_else(|e| panic!("{env_var}={path}: {e}"));
    if !existed {
        use std::io::Write;
        writeln!(f, "{header}").unwrap();
    }
    Some(f)
}

/// Maps `f` over `items`, parallel when the `parallel` feature is on
/// (`rayon`'s `par_iter`), sequential otherwise — the exact
/// `#[cfg(feature = "parallel")] ... #[cfg(not(...))] ...` fallback
/// every sweep test in this suite already hand-rolls at its own call
/// site (`ft8_sweep.rs`, `ft4_sweep.rs`, `fst4_sweep.rs`,
/// `wspr_sweep.rs`, `jt65_sweep.rs`, `jt9_sweep.rs`,
/// `q65_usecase_sweep.rs`). Pulled out so a *new* diagnostic doesn't have
/// to re-derive it — the reason to bother: the one-off diagnostic
/// probes accumulated in `fst4_sweep.rs` (#306-#312) mostly don't use
/// this pattern at all and pay for it. `fst4_60_diag_sniper_cap_near_threshold`
/// / `fst4_60_diag_sniper_cap_per_trial`'s trial loops were fully
/// sequential before adopting this helper — on a 24-thread machine
/// that meant single-core speed for a ~2000-trial grid, no different
/// from a laptop. Output order matches `items`' order regardless of
/// which thread finishes first (`par_iter().map()` preserves index
/// order on collect).
///
/// `f` must be `Sync` (safe to call from multiple threads at once);
/// each call must be independent of every other — no shared mutable
/// state — the same requirement `par_iter().map()` would impose
/// directly. Return a per-item summary (counts, a bool, a small
/// struct) and reduce *after* collecting, not by mutating a captured
/// counter from inside `f` — that would be a data race under
/// `parallel` and silently fine but misleading without it.
#[allow(dead_code)]
pub fn par_map<T, R, F>(items: &[T], f: F) -> Vec<R>
where
    T: Sync,
    R: Send,
    F: Fn(&T) -> R + Sync + Send,
{
    #[cfg(feature = "parallel")]
    {
        use rayon::prelude::*;
        items.par_iter().map(f).collect()
    }
    #[cfg(not(feature = "parallel"))]
    {
        items.iter().map(|x| f(x)).collect()
    }
}

/// Build a path to an asset under `embedded-poc/assets/` that resolves
/// regardless of where the crate is checked out (CI runners, contributor
/// dev boxes, the maintainer's `/home/ubuntu/...` tree). Equivalent to
/// `concat!(env!("CARGO_MANIFEST_DIR"), "/../embedded-poc/assets/", $asset)`.
#[macro_export]
macro_rules! asset_path {
    ($asset:literal) => {
        concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../embedded-poc/assets/",
            $asset
        )
    };
}

/// On-air FT8 recordings used by the `decode_block` performance and
/// recall sweeps. Two consecutive 15 s slots from `jl1nie/RustFT8` plus
/// the WSJT-X-distributed reference recording.
///
/// `qso3_busy.wav` is bit-identical to WSJT-X
/// `samples/FT8/210703_133430.wav` (verified via `cmp` 2026-05-04, see
/// the module doc on `ft8_reference_suite_recall.rs`).
//
// `dead_code`: each integration test is its own crate, so consumers
// that only need the channel helpers (e.g. uvpacket tests) see this
// const as unused.
#[allow(dead_code)]
pub const REAL_QSO_WAVS: &[&str] = &[
    asset_path!("191111_110130.wav"),
    asset_path!("191111_110200.wav"),
    asset_path!("qso3_busy.wav"),
];

/// Give up on a test for want of an input — but never silently when the
/// caller said the inputs must be there.
///
/// Call it, then `return`. It is a statement rather than a predicate so
/// it also reads correctly as the body of a `let ... else`, which is
/// where most of these sites live. Panics instead of printing when
/// `MFSK_REQUIRE_CORPUS` is set; `what` names the missing input, so a
/// failure says *which* one was absent rather than only that one was.
///
/// # Why this is centralised
///
/// `MFSK_REQUIRE_CORPUS` exists because five protocols' golden tests
/// skipped for weeks against a green suite. It covered the in-repo
/// corpus and nothing else, so ~70 other skip sites — most of them the
/// out-of-tree WSJT-X sample tree — kept reporting `ok` while measuring
/// nothing (issue #395).
///
/// That is not hypothetical. Timing the #394 refactor compared a git
/// worktree against the working tree; the sample tree resolves relative
/// to `CARGO_MANIFEST_DIR`, so it was absent in the worktree, six of
/// Q65's golden tests skipped there, and the arm doing less work looked
/// 25 % faster. Both arms printed `test result: ok`. Hours went into
/// hunting a regression that did not exist.
///
/// So: one funnel, and `MFSK_REQUIRE_CORPUS=1` — which CI and the merge
/// gate both set — means *every* input the suite wanted was present.
#[allow(dead_code)]
pub fn skip_or_fail(what: &str) {
    if std::env::var("MFSK_REQUIRE_CORPUS").is_ok() {
        panic!("MFSK_REQUIRE_CORPUS is set but {what} is absent — refusing to skip");
    }
    eprintln!("skipping: {what} not found");
}

/// How many *distinct* decoded messages are not the one signal a sweep
/// file was generated with.
///
/// Every tier-C sweep WAV holds exactly one injected transmission plus
/// noise, so any other message that comes out was not sent: it is a
/// CRC-valid payload from noise (or a subtraction residual). This is the
/// tier-C half of the precision property; tier B asserts it on real
/// recordings through `golden::assert_golden`. It counts by message text
/// only, as tier B does: the injected message decoded at the wrong
/// frequency or time is a recall miss, not an extra, and a message that
/// comes out twice counts once.
#[allow(dead_code)]
pub fn distinct_extras<S: AsRef<str>>(decoded: &[S], injected: &str) -> u32 {
    let mut seen: Vec<&str> = decoded
        .iter()
        .map(|m| m.as_ref())
        .filter(|m| *m != injected)
        .collect();
    seen.sort_unstable();
    seen.dedup();
    seen.len() as u32
}

/// Parses a corpus filename's SNR tag (`m05` → `-5`, `p03` → `3`) into
/// its signed dB value. Pulled out of the per-protocol sweep tests
/// (#421) — `ft8_sweep.rs`, `ft4_sweep.rs`, `fst4_sweep.rs`,
/// `wspr_sweep.rs`, `jt9_sweep.rs`, `jt65_sweep.rs`, `q65_usecase_sweep.rs`
/// and the FST4 DDC sniper probes each carried a byte-identical copy.
#[allow(dead_code)]
pub fn parse_snr_tag(tag: &str) -> Option<i32> {
    if let Some(rest) = tag.strip_prefix('m') {
        rest.parse::<i32>().ok().map(|v| -v)
    } else if let Some(rest) = tag.strip_prefix('p') {
        rest.parse::<i32>().ok()
    } else {
        None
    }
}

/// Resolves a tier-C sensitivity sweep's WAV corpus directory: an
/// `env_var` override (e.g. `MFSK_FST4_SWEEP_DIR`) if set, else
/// `embedded-poc/assets/<sub>` next to the crate. Pulled out of the
/// per-protocol sweep tests (#421), which each hardcoded their own
/// env var name and `<sub>` but were otherwise identical.
#[allow(dead_code)]
pub fn sweep_dir(env_var: &str, sub: &str) -> std::path::PathBuf {
    if let Ok(d) = std::env::var(env_var) {
        return std::path::PathBuf::from(d);
    }
    let manifest = std::env::var("CARGO_MANIFEST_DIR").unwrap_or_default();
    std::path::Path::new(&manifest)
        .join("../embedded-poc/assets")
        .join(sub)
        .to_path_buf()
}
