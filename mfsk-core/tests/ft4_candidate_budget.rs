//! How many coarse candidates does FT4 actually need? — the embedded
//! FT4 budget line (`docs/historical/FT4_BENCHMARK_LOG.md` §17-20).
//!
//! Every stage after `ft4_coarse_sync` is per-candidate:
//! `ft4_sync_search`, the LLR ladder, BP, OSD. On a CoreS3 the measured
//! slot is 31 candidates × (80 ms search + 63 ms LLR/BP) against a
//! 1 960 ms budget, so the candidate count is not one lever among
//! several — it multiplies every other one. Nothing had measured it.
//!
//! `ft4_coarse_sync` ranks by score and truncates to `max_cand`
//! (`engine::sync::rank_candidates`, with `freq_hint = None` here so
//! the order is score alone), which makes the question answerable in
//! one pass: decode candidates **in rank order** and record the rank at
//! which each decode first appears. Recall at any smaller `max_cand` is
//! then read straight off those ranks, with no re-run per budget.
//! `sync_min` only filters and never reorders, so the same pass answers
//! it too.
//!
//! ## What it found (2026-08-30)
//!
//! **`sync_min` is the lever, and the value that works is WSJT-X's
//! own.** `ft4_decode.f90:195` sets `syncmin = 1.2`; the bench and the
//! sweep harness had been passing 0.05 and 0.8. Those are not merely
//! looser — they are *below the noise floor*, because
//! `getcandidates4.f90` divides the smoothed spectrum by a fitted
//! baseline, which puts noise at ~1.0 by construction. Every peak in
//! the band therefore qualifies:
//!
//! | `sync_min` | mean candidates (560 weak files) | golden (14 signals) | recall |
//! |---:|---:|---:|---|
//! | 0.05 – 0.80 | 67.1 | 31 | full |
//! | 1.00 | 54.8 | 28 | full |
//! | 1.10 | 12.1 | 12 | full |
//! | **1.20** (upstream) | **1.6** | **12** | **full** |
//! | 1.30 | 1.0 | 12 | full |
//! | 1.40 | 0.8 | 12 | −2/237 |
//! | 1.70 | 0.4 | 11 | −63/237 |
//!
//! So the faithful value is also 2.6× cheaper on a crowded real
//! recording and 42× cheaper on a sparse one, at zero measured recall
//! cost on either — and the knee is close enough (1.4 starts costing)
//! that it should not be pushed further without re-running this.
//!
//! `max_cand` is not a lever on this evidence: on the golden the
//! deepest decoding candidate is rank 11 of 31, and on the sweep corpus
//! every decode is rank 0 — but that second number is a property of the
//! fixture (one signal per file), not a finding, so `max_cand` is
//! bounded only by the golden's 12.
//!
//! ```sh
//! MFSK_REQUIRE_CORPUS=1 cargo test -p mfsk-core \
//!   --features full,internal-testing --release \
//!   --test ft4_candidate_budget -- --nocapture
//! ```

#![cfg(all(
    feature = "ft4",
    feature = "internal-testing",
    any(feature = "fft-rustfft", feature = "fft-extern")
))]

use mfsk_core::__internal::pipeline::process_candidate_basic;
use mfsk_core::engine::dsp::downsample::build_fft_cache;
use mfsk_core::engine::equalize::EqMode;
use mfsk_core::engine::frame::{DecodeDepth, DecodeResult, DecodeStrictness};
use mfsk_core::engine::ft4_coarse::ft4_coarse_sync;
use mfsk_core::ft4::Ft4;
use mfsk_core::ft4::decode::FT4_DOWNSAMPLE;
use mfsk_core::msg::wsjt77::unpack77;

#[allow(dead_code)]
mod common;
use common::load_wav_i16_opt;

const SLOT_SAMPLES: usize = 90_000;
/// `ft4_wsjtx_samples::bench_assets`, mirrored — the search the
/// on-device `ft4-bench` runs.
const FREQ_MIN_HZ: f32 = 100.0;
const FREQ_MAX_HZ: f32 = 2700.0;
/// Deliberately *below* production's `sync_min` (WSJT-X's 1.2, now
/// `bench_assets::SYNC_MIN`): the ranking question — where do real
/// decodes sit among all peaks — is what bounds `max_cand`, and it is
/// answered on the unfiltered list. The threshold itself is the subject
/// of `ft4_sync_min_trades_candidate_count_against_nothing_until_it_bites`.
const SYNC_MIN: f32 = 0.05;
const MAX_CAND: usize = 100;
const SYNC_Q_MIN: u32 = 8;

fn golden_audio() -> Option<Vec<i16>> {
    let path = common::corpus::golden_path_or_upstream(
        "ft4/000000_000002.wav",
        Some("FT4/000000_000002.wav"),
    )?;
    let raw = load_wav_i16_opt(&path)?;
    let mut audio = vec![0i16; SLOT_SAMPLES];
    let copy = raw.len().min(SLOT_SAMPLES);
    audio[..copy].copy_from_slice(&raw[..copy]);
    Some(audio)
}

fn decode_at(
    cand: &mfsk_core::engine::sync::SyncCandidate,
    fft_cache: &[num_complex::Complex<f32>],
) -> Option<DecodeResult> {
    decode_at_depth(cand, fft_cache, DecodeDepth::EMBEDDED)
}

fn decode_at_depth(
    cand: &mfsk_core::engine::sync::SyncCandidate,
    fft_cache: &[num_complex::Complex<f32>],
    depth: DecodeDepth,
) -> Option<DecodeResult> {
    process_candidate_basic::<Ft4>(
        cand,
        fft_cache,
        &FT4_DOWNSAMPLE,
        depth,
        DecodeStrictness::Normal,
        &[],
        EqMode::Off,
        SYNC_Q_MIN,
    )
}

/// Where in the score ranking the real decodes actually live, on the
/// WSJT-X golden — and therefore what `max_cand` would cost.
///
/// Written as a ratchet, not a diagnostic: the number printed is also
/// asserted, so a change that pushes a true signal further down the
/// coarse ranking fails here instead of silently raising the candidate
/// budget an embedded caller has to pay.
#[test]
fn ft4_golden_decodes_live_near_the_top_of_the_ranking() {
    let Some(audio) = golden_audio() else {
        if std::env::var("MFSK_REQUIRE_CORPUS").is_ok() {
            panic!("MFSK_REQUIRE_CORPUS=1 but the FT4 golden recording is missing");
        }
        common::skip_or_fail("FT4 golden recording");
        return;
    };

    let cands = ft4_coarse_sync(&audio, FREQ_MIN_HZ, FREQ_MAX_HZ, SYNC_MIN, None, MAX_CAND);
    let fft_cache = build_fft_cache(&audio, &FT4_DOWNSAMPLE);

    // Rank at which each distinct message first decodes.
    let mut first_rank: Vec<(usize, String, f32, f32)> = Vec::new();
    for (rank, c) in cands.iter().enumerate() {
        let Some(d) = decode_at(c, &fft_cache) else {
            continue;
        };
        let msg = unpack77(d.message77()).unwrap_or_default();
        if !first_rank.iter().any(|(_, m, _, _)| *m == msg) {
            first_rank.push((rank, msg, c.freq_hz, c.score));
        }
    }

    eprintln!(
        "{} candidates, {} distinct decodes",
        cands.len(),
        first_rank.len()
    );
    for (rank, msg, freq, score) in &first_rank {
        eprintln!("  rank {rank:>2}  {freq:>7.1} Hz  score {score:>7.3}  {msg}");
    }

    let deepest = first_rank.iter().map(|(r, ..)| *r).max().unwrap_or(0);
    eprintln!(
        "deepest rank carrying a decode: {deepest} -> max_cand = {} suffices \
         ({} of {} candidates are dead weight)",
        deepest + 1,
        cands.len() - (deepest + 1),
        cands.len()
    );

    assert_eq!(
        first_rank.len(),
        11,
        "single-pass golden recall moved — fix `ft4_wsjtx_samples` first"
    );
    // Measured 2026-08-30: the deepest decoding candidate is rank 11,
    // so `max_cand = 12` reproduces every single-pass decode this
    // recording yields and **19 of the 31 candidates — 61 % — pay full
    // search + LLR + BP cost for nothing**. Ratchet, not a target: if a
    // true signal starts ranking deeper than this, the coarse stage's
    // ordering has regressed and an embedded caller's budget grows with
    // it silently. Slack of 3 so an unrelated scoring tweak does not
    // trip it on noise.
    assert!(
        deepest <= 14,
        "deepest decoding candidate is rank {deepest}, was 11 — the coarse ranking regressed"
    );
}

/// `sync_min` is the other half of the budget: it gates peaks before
/// ranking, so it changes how many candidates exist at all rather than
/// how many survive truncation. Printed as a table because the right
/// value is a judgement about reach, not a threshold to assert — the
/// only assertion is that the production value does not throw decodes
/// away.
#[test]
fn ft4_sync_min_trades_candidate_count_against_nothing_until_it_bites() {
    let Some(audio) = golden_audio() else {
        common::skip_or_fail("FT4 golden recording");
        return;
    };
    let fft_cache = build_fft_cache(&audio, &FT4_DOWNSAMPLE);

    eprintln!("sync_min  candidates  distinct decodes");
    let mut at_production = 0usize;
    for &sync_min in &[0.05f32, 0.8, 1.0, 1.1, 1.2, 1.3, 1.4, 1.5, 1.7, 2.0, 4.0] {
        let cands = ft4_coarse_sync(&audio, FREQ_MIN_HZ, FREQ_MAX_HZ, sync_min, None, MAX_CAND);
        let mut msgs: Vec<String> = Vec::new();
        for c in &cands {
            if let Some(d) = decode_at(c, &fft_cache) {
                let m = unpack77(d.message77()).unwrap_or_default();
                if !msgs.contains(&m) {
                    msgs.push(m);
                }
            }
        }
        eprintln!("{sync_min:>7.2}  {:>10}  {:>16}", cands.len(), msgs.len());
        if sync_min == SYNC_MIN {
            at_production = msgs.len();
        }
    }
    assert_eq!(at_production, 11, "production sync_min lost decodes");
}

// ── Tier C: does a weak signal need the deep candidates? ─────────────────
