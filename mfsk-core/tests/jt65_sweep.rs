//! JT65A AWGN SNR sweep against `jt65sim`-generated signals.
//!
//! This test is `#[ignore]` — run it manually when investigating JT65
//! sensitivity. `jt65sim` is WSJT-X's canonical JT65 signal generator
//! (Fortran, `WSJT-X/lib/jt65sim.f90`); this crate has no from-source
//! build script for it (unlike `ft8sim`/`ft4sim`/`fst4sim` — `jt65sim`
//! links the full `wsjt_fort`/`wsjt_cxx` libraries per WSJT-X's
//! `CMakeLists.txt`, not a small standalone subset), so build it via
//! the full WSJT-X CMake build:
//!
//! ```sh
//! cmake --build ~/wsjtx-build --target jt65sim -j"$(nproc)"
//! ```
//!
//! Then:
//!
//! ```sh
//! # 1. Generate WAVs (once, or when widening the SNR grid):
//! scripts/gen_jt65_sweep_wavs.sh ~/wsjtx-build/jt65sim
//!
//! # 2. Run the sweep:
//! cargo test --test jt65_sweep --release --features jt65,fft-rustfft,parallel \
//!   -- --ignored --nocapture
//! ```
//!
//! (`MFSK_JT65_SWEEP_DIR` overrides the default corpus location
//! `../embedded-poc/assets/jt65_sweep`, relative to `CARGO_MANIFEST_DIR`.)
//!
//! ## Provenance (2026-07-19, issue #24)
//!
//! This sweep was built as the closing step of the JT65 decode-chain
//! bug hunt: `mfsk-core`'s JT65 `interleave`/`deinterleave` (the 7×9
//! transpose `interleave63.f90` implements) were swapped relative to
//! WSJT-X's TX/RX convention (`gen65.f90`/`jt65sim.f90` call
//! `interleave63(sent, idir=1)` at TX, `extract.f90` calls
//! `interleave63(mrsym, idir=-1)` at RX) — self-consistent (so
//! self-roundtrip tests passed 100%) but not matching the real channel
//! symbol order, so every `jt65sim`-generated signal failed to decode
//! regardless of SNR. Structurally identical to the JT9 encoder bug
//! (#19). Fixed by swapping the two functions' bodies.
//!
//! One false alarm during this investigation, worth recording: passing
//! `-s 0` to `jt65sim` does **not** mean 0 dB — `jt65sim.f90:167-170`
//! special-cases `snrdb.eq.0.0` and substitutes a built-in ~-19 to
//! -21 dB weak-signal default, while still echoing "0.0" in its own
//! console readout. A `0 dB` grid point that looked like a decode gap
//! was actually a `~-20 dB` signal. `scripts/gen_jt65_sweep_wavs.sh`
//! uses `0.01` instead of `0` for the near-0 dB grid point.
//!
//! Output is a recall table — no assertions, statistics only.

#![cfg(all(feature = "jt65", any(feature = "fft-rustfft", feature = "fft-extern")))]

use std::path::{Path, PathBuf};

#[allow(dead_code)]
mod common;
use common::{load_wav_f32_opt, parse_snr_tag};
use mfsk_core::__internal::jt65::DecodeRequest;
use mfsk_core::jt65::search::{SearchParams, default_search_params};
use mfsk_core::jt65::{ChaseParams, HintBank, HintSpec};

const GOLDEN_CALL1: &str = "CQ";
const GOLDEN_CALL2: &str = "JL1NIE";
const GOLDEN_GRID: &str = "PM95";
const GOLDEN_FREQ_HZ: f32 = 1500.0;
const FREQ_TOL_HZ: f32 = 5.0;

fn sweep_dir() -> PathBuf {
    common::sweep_dir("MFSK_JT65_SWEEP_DIR", "jt65_sweep")
}

/// Parse `jt65_awgn_<snr_tag>_<trial>.wav`. snr_tag: `m20` = -20, `p10` = +10.
fn is_golden(d: &mfsk_core::jt65::Jt65Result) -> bool {
    matches!(
        &d.message,
        mfsk_core::msg::Jt72Message::Standard { call1, call2, grid_or_report }
            if call1 == GOLDEN_CALL1 && call2 == GOLDEN_CALL2 && grid_or_report == GOLDEN_GRID
    ) && (d.freq_hz - GOLDEN_FREQ_HZ).abs() <= FREQ_TOL_HZ
}

fn decode_wav_jt65(audio: &[f32]) -> bool {
    DecodeRequest::new(audio, 12_000)
        .decode()
        .iter()
        .any(is_golden)
}

/// Like [`decode_wav_jt65`] but via the stochastic Chase decoder
/// (`DecodeRequest::chase`) — see `jt65_chase_awgn_snr_sweep`.
fn decode_wav_jt65_chase(audio: &[f32]) -> bool {
    DecodeRequest::new(audio, 12_000)
        .chase(ChaseParams::default())
        .decode()
        .iter()
        .any(is_golden)
}

/// A bank of `n` known calls, the golden station first (`with_golden`) and
/// otherwise synthetic ones like `AA0AAA`; the sweep's golden message is
/// `CQ JL1NIE PM95`, so a bank without it must never return that message.
fn hint_bank(n: usize, with_golden: bool) -> HintBank {
    let mut calls: Vec<(String, String)> = Vec::new();
    if with_golden {
        calls.push((GOLDEN_CALL2.into(), GOLDEN_GRID.into()));
    }
    let mut i = 0usize;
    while calls.len() < n {
        let (a, b, c) = (i / 676 % 10, i / 26 % 26, i % 26);
        let call = format!(
            "{}{}{}A{}{}",
            (b'A' + (i / 17576 % 26) as u8) as char,
            a,
            (b'0' + (i / 7 % 10) as u8) as char,
            (b'A' + b as u8) as char,
            (b'A' + c as u8) as char
        );
        let grid = format!(
            "{}{}{}{}",
            (b'A' + (i % 18) as u8) as char,
            (b'A' + (i / 18 % 18) as u8) as char,
            i % 10,
            i / 10 % 10
        );
        if call != GOLDEN_CALL2 {
            calls.push((call, grid));
        }
        i += 1;
    }
    let mut spec = HintSpec::default();
    spec.mycall = "JA1ZZZ".into();
    spec.calls = calls;
    HintBank::new(&spec)
}

fn decode_wav_jt65_hint(audio: &[f32], bank: &HintBank) -> bool {
    DecodeRequest::new(audio, 12_000)
        .chase(ChaseParams::default())
        .hint(bank)
        .decode()
        .iter()
        .any(is_golden)
}

struct Job {
    snr: i32,
    trial: u32,
    path: PathBuf,
}

fn collect_jobs(dir: &Path) -> Option<Vec<Job>> {
    let entries = std::fs::read_dir(dir).ok()?;
    let mut jobs = Vec::new();
    for entry in entries.flatten() {
        let path = entry.path();
        let Some(stem) = path.file_stem().and_then(|s| s.to_str()) else {
            continue;
        };
        let Some(rest) = stem.strip_prefix("jt65_awgn_") else {
            continue;
        };
        let Some((tag, trial)) = rest.split_once('_') else {
            continue;
        };
        let Some(snr) = parse_snr_tag(tag) else {
            continue;
        };
        let Ok(trial) = trial.parse::<u32>() else {
            continue;
        };
        jobs.push(Job { snr, trial, path });
    }
    Some(jobs)
}

/// Runs the AWGN corpus through `decode_wav` and prints a recall
/// table, `label`-tagged. Shared by [`jt65_awgn_snr_sweep`] (plain
/// zero-erasure hard decision, via `DecodeRequest`) and
/// [`jt65_chase_awgn_snr_sweep`] (stochastic Chase decoder, via
/// `DecodeRequest::chase`) so both run identical methodology
/// against the same corpus — the only difference is `decode_wav`.
/// `csv_env` names the env var (if set) to dump a
/// `channel,snr_db,trial,pass` summary CSV to — see the FT8/FT4/FST4
/// sweeps' `MFSK_*_SWEEP_CSV` and `scripts/sweep-regression-check.py`.
/// The two callers use different env vars since they're different
/// data (plain vs. Chase decoder), not two views of the same run.
fn run_sweep(label: &str, decode_wav: impl Fn(&[f32]) -> bool + Sync, csv_env: &str) {
    let dir = sweep_dir();
    let Some(jobs) = collect_jobs(&dir) else {
        eprintln!(
            "skipping {label}: corpus dir not found at {:?}\n\
             Run scripts/gen_jt65_sweep_wavs.sh ~/wsjtx-build/jt65sim",
            dir
        );
        return;
    };

    // Corpus is small enough that a sequential run finishes in
    // seconds, but the load+decode step parallelizes for free with
    // the same rayon pattern the larger sweeps use (`ft8_sweep.rs`,
    // `q65_usecase_sweep.rs`).
    #[cfg(feature = "parallel")]
    use rayon::prelude::*;

    #[cfg(feature = "parallel")]
    let results: Vec<(i32, u32, bool)> = jobs
        .par_iter()
        .filter_map(|job| {
            load_wav_f32_opt(&job.path).map(|audio| (job.snr, job.trial, decode_wav(&audio)))
        })
        .collect();

    #[cfg(not(feature = "parallel"))]
    let results: Vec<(i32, u32, bool)> = jobs
        .iter()
        .filter_map(|job| {
            load_wav_f32_opt(&job.path).map(|audio| (job.snr, job.trial, decode_wav(&audio)))
        })
        .collect();

    use std::io::Write;
    let mut csv = common::sweep_csv_writer(csv_env, "channel,snr_db,trial,pass");
    if let Some(f) = csv.as_mut() {
        for (snr, trial, hit) in &results {
            writeln!(f, "awgn,{snr},{trial},{}", *hit as u8).unwrap();
        }
    }

    // snr -> (hits, trials)
    let mut cells: std::collections::BTreeMap<i32, (u32, u32)> = std::collections::BTreeMap::new();
    for (snr, _trial, hit) in results {
        let cell = cells.entry(snr).or_insert((0, 0));
        cell.1 += 1;
        if hit {
            cell.0 += 1;
        }
    }

    if cells.is_empty() {
        eprintln!(
            "skipping {label}: no jt65_awgn_*.wav files found in {:?}",
            dir
        );
        return;
    }

    println!("{label} — {:?}", dir);
    println!("{:>6}  {:>10}  {:>6}", "SNR", "hits/trials", "pct");
    for (snr, (hits, trials)) in &cells {
        let pct = *hits as f32 / *trials as f32 * 100.0;
        println!(
            "{:>+5}dB  {:>10}  {:5.1}%",
            snr,
            format!("{hits}/{trials}"),
            pct
        );
    }
}

#[test]
#[ignore]
fn jt65_awgn_snr_sweep() {
    run_sweep(
        "JT65A AWGN SNR sweep (hard-decision RS)",
        decode_wav_jt65,
        "MFSK_JT65_SWEEP_SUMMARY_CSV",
    );
}

/// Same corpus, same methodology as [`jt65_awgn_snr_sweep`], but via
/// the stochastic Chase decoder (issue #169 port —
/// `mfsk_core::jt65::chase`). Run both and compare tables directly to
/// measure the real recall improvement (or lack thereof) — see that
/// module's doc comment for why this is an honest-measurement
/// deliverable, not an assumed one.
#[test]
#[ignore]
fn jt65_chase_awgn_snr_sweep() {
    run_sweep(
        "JT65A AWGN SNR sweep (Chase)",
        decode_wav_jt65_chase,
        "MFSK_JT65_CHASE_SWEEP_SUMMARY_CSV",
    );
}

/// The deep search (`ndepth & 32`, #648) on the same corpus, the golden
/// station among 10 000 known calls. Compare with
/// [`jt65_chase_awgn_snr_sweep`].
#[test]
#[ignore]
fn jt65_hint_awgn_snr_sweep() {
    let bank = hint_bank(10_000, true);
    run_sweep(
        "JT65A AWGN SNR sweep (Chase + deep search, 10 000 calls)",
        |a| decode_wav_jt65_hint(a, &bank),
        "MFSK_JT65_HINT_SWEEP_SUMMARY_CSV",
    );
}

/// Precision: with a 10 000-call bank that does **not** contain the golden
/// station, no trial at any SNR may return a message from the bank. Counts
/// every row the deep search adds over plain Chase.
#[test]
#[ignore]
fn jt65_hint_phantoms() {
    let dir = sweep_dir();
    let Some(jobs) = collect_jobs(&dir) else {
        return;
    };
    let bank = hint_bank(10_000, false);
    let (mut extra, mut n) = (0usize, 0usize);
    for j in jobs {
        let Some(audio) = load_wav_f32_opt(&j.path) else {
            continue;
        };
        let base = DecodeRequest::new(&audio, 12_000)
            .chase(ChaseParams::default())
            .decode();
        let with = DecodeRequest::new(&audio, 12_000)
            .chase(ChaseParams::default())
            .hint(&bank)
            .decode();
        n += 1;
        for r in &with {
            if !base.iter().any(|b| b.message == r.message) {
                extra += 1;
                println!(
                    "phantom at {:+} dB trial {}: {} @ {:.1} Hz",
                    j.snr, j.trial, r.message, r.freq_hz
                );
            }
        }
    }
    println!("hint phantoms: {extra} over {n} files");
}

struct NoiseRng(u64);
impl NoiseRng {
    fn f(&mut self) -> f32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 40) as f32 / (1u64 << 24) as f32
    }
    fn g(&mut self) -> f32 {
        let (a, b) = (self.f().max(1e-9), self.f());
        (-2.0 * a.ln()).sqrt() * (std::f32::consts::TAU * b).cos()
    }
}

/// Rows the deep search returns from `periods` periods of pure noise.
fn noise_rows(bank: &HintBank, periods: usize, aggressiveness_note: &str) -> usize {
    let mut rng = NoiseRng(0x9E3779B97F4A7C15);
    let mut rows = 0;
    for _ in 0..periods {
        let audio: Vec<f32> = (0..12_000 * 52).map(|_| 0.1 * rng.g()).collect();
        let r = DecodeRequest::new(&audio, 12_000)
            .chase(ChaseParams::default())
            .hint(bank)
            .decode();
        for x in &r {
            println!(
                "noise row ({aggressiveness_note}): {} @ {:.1} Hz snr {:.1}",
                x.message, x.freq_hz, x.snr_db
            );
        }
        rows += r.len();
    }
    rows
}

/// Pure noise against a 1 000-call bank that contains the golden station:
/// the deep search must not return a bank message from nothing. Needs no
/// corpus. Measured 2026-10-11, see `jt65_hint_noise_phantom_rate` for the
/// dependence on the bank's size.
#[test]
fn jt65_hint_noise_has_no_phantoms() {
    assert_eq!(noise_rows(&hint_bank(1_000, true), 40, "1000"), 0);
}

/// Phantom rows per 200 noise periods against banks of 100, 1 000, 10 000
/// calls. A measurement, not a check.
#[test]
#[ignore]
fn jt65_hint_noise_phantom_rate() {
    for n in [100, 1_000, 10_000] {
        let rows = noise_rows(&hint_bank(n, true), 200, &n.to_string());
        println!("bank {n}: {rows} phantom rows in 200 noise periods");
    }
}

/// Reported SNR must track the injected SNR the corpus was generated
/// at (issue #255).
///
/// Unlike the recall sweeps above this one **asserts**, because it is
/// guarding a number that was measured against real `jt9` and can
/// silently drift. Not `#[ignore]`d for the same reason — but it
/// skips cleanly when the (gitignored, regenerable) corpus is absent,
/// exactly like they do.
///
/// Provenance of the reference: `jt65sim`'s `-s` is an S/N in WSJT-X's
/// 2500 Hz reference bandwidth, and a real local `jt9 -6 -b A` build
/// reports within ~1 dB of it across this range (measured 2026-08-11:
/// injected -8/-12/-16/-20/-23 came back -9/-13/-17/-20/-24). So
/// asserting against the injected value is asserting against real
/// `jt9`, to within that ~1 dB.
///
/// **Restricted to -22…-10 dB on purpose.** Outside it the injected
/// value stops being a usable reference:
///
/// - Above ~-5 dB real `jt9` *saturates* — `jt65_decode.f90:254-255`
///   clamps its display to `-1`, and a +10 dB and a +5 dB signal both
///   come back `-1`. Nothing to track there.
/// - Below -22 dB decodes get too sparse for a stable per-cell mean.
///
/// That -22…-10 window is where JT65 actually operates, and where
/// `jt65::rx::demodulate_aligned`'s estimator
/// (a signal/noise power ratio with a `10·log10(2500/TONE_SPACING_HZ)`
/// bandwidth offset — *not* the generic `engine::llr::compute_snr_db`
/// heuristic issue #255 assumed) lands within ~0.7 dB of real `jt9`.
#[test]
fn jt65_reported_snr_tracks_injected() {
    /// Per-cell mean error budget. Measured spread is -0.35…-1.64 dB
    /// across the window, so this catches a real break (the JT9
    /// sibling bug was ~32 dB) with room for corpus-regeneration
    /// noise, without being loose enough to be meaningless.
    const MEAN_ERR_TOL_DB: f32 = 2.5;
    const MIN_DECODES_PER_CELL: usize = 5;

    let jobs = collect_jobs(&sweep_dir()).unwrap_or_default();
    if jobs.is_empty() {
        eprintln!(
            "skipping jt65_reported_snr_tracks_injected: no jt65_awgn_*.wav in {:?} \
             (regenerate with scripts/gen_jt65_sweep_wavs.sh)",
            sweep_dir()
        );
        return;
    }

    let params = SearchParams {
        freq_min_hz: GOLDEN_FREQ_HZ - 100.0,
        freq_max_hz: GOLDEN_FREQ_HZ + 100.0,
        ..default_search_params()
    };

    let mut cells: std::collections::BTreeMap<i32, Vec<f32>> = std::collections::BTreeMap::new();
    for job in &jobs {
        if !(-22..=-10).contains(&job.snr) {
            continue;
        }
        let Some(audio) = load_wav_f32_opt(&job.path) else {
            continue;
        };
        let decodes = DecodeRequest::new(&audio, 12_000).params(params).decode();
        if let Some(d) = decodes
            .iter()
            .find(|d| (d.freq_hz - GOLDEN_FREQ_HZ).abs() <= FREQ_TOL_HZ)
        {
            cells
                .entry(job.snr)
                .or_default()
                .push(d.snr_db - job.snr as f32);
        }
    }

    assert!(
        !cells.is_empty(),
        "corpus present but produced no JT65 decodes in -22..-10 dB — recall regressed, \
         so this test could not measure what it exists to measure"
    );

    let mut worst: Option<(i32, f32)> = None;
    for (snr, errs) in &cells {
        if errs.len() < MIN_DECODES_PER_CELL {
            continue;
        }
        let mean = errs.iter().sum::<f32>() / errs.len() as f32;
        eprintln!(
            "  injected {snr:>4} dB  n={:<3} mean err {mean:+.2} dB",
            errs.len()
        );
        if worst.is_none_or(|(_, w)| mean.abs() > w.abs()) {
            worst = Some((*snr, mean));
        }
    }

    let Some((snr, mean)) = worst else {
        panic!("no -22..-10 dB cell reached {MIN_DECODES_PER_CELL} decodes");
    };
    assert!(
        mean.abs() <= MEAN_ERR_TOL_DB,
        "JT65 reported SNR at injected {snr} dB is off by {mean:+.2} dB on average \
         (tolerance ±{MEAN_ERR_TOL_DB}) — check \
         `jt65::rx::demodulate_aligned`'s bandwidth offset \
         and the WSJT-X [-30,-1] display clamp (jt65_decode.f90:254-255)"
    );
}
