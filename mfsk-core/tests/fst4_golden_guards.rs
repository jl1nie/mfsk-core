// SPDX-License-Identifier: GPL-3.0-only
//! Two guards on the real FST4-60 golden recording (vendored): `coarse_sync`'s de-duplication is final (#312), and the
//! rung-major and phase-split schedules decode exactly the same without a budget.
//!
//! Moved out of `fst4_sweep.rs` (removed 2026-12-11 with its corpus); they never read it.
#![cfg(all(feature = "fst4", any(feature = "fft-rustfft", feature = "fft-extern")))]

#[allow(dead_code)]
mod common;
use common::load_wav_i16_opt;

/// Regression: `coarse_sync`'s de-duplication decision must be final.
///
/// The dedup loop marks the losing near-duplicate (within 4 Hz / 40 ms)
/// with `score = 0.0`, but the `retain` that follows admits any candidate
/// satisfying `stage1_pass(fi)` *regardless of score* — and `stage1_norm`
/// is only populated for FST4. So on FST4 a candidate the dedup had just
/// rejected could come back, sort to the bottom of its group, and still
/// occupy a slot once `max_cand` truncated the list (issue #312, VK3NV).
///
/// Measured before the fix: 3 of the 50 slots at the production
/// `max_cand = 50` on the golden's K9KFR target, all three inside
/// `rank_candidates`' reserved near-`freq_hint` group; and across 80
/// near-threshold sweep trials, **not one of them ever decoded**
/// (`fst4_60_diag_dedup_zero_score_recall_effect`).
///
/// A `score` of exactly `0.0` in `coarse_sync`'s output can only come
/// from that dedup assignment — real scores are normalised sync ratios —
/// so this asserts the observable property directly.
#[test]
fn fst4_coarse_sync_output_has_no_deduped_candidates() {
    use mfsk_core::engine::sync::{AudioSource, RxGrid, coarse_sync};
    use mfsk_core::fst4::Fst4s60;

    let Some(path) = common::corpus::golden_path_or_upstream(
        "fst4/210115_0058.wav",
        Some("FST4+FST4W/210115_0058.wav"),
    ) else {
        common::skip_or_fail("skip: FST4-60 golden not vendored");
        return;
    };
    let audio = load_wav_i16_opt(&path).expect("golden WAV must load");

    // Both shapes: sniper (freq_hint set, where a zero could take a
    // reserved slot) and wideband (no hint, what `DecodeRequest` uses).
    for (name, lo, hi, hint) in [
        ("sniper/K9KFR", 1081.0, 1581.0, Some(1331.0)),
        ("wideband", 100.0, 3000.0, None),
    ] {
        for cap in [4usize, 16, 50, 200] {
            let out = coarse_sync::<Fst4s60>(
                AudioSource::Real(&audio),
                lo,
                hi,
                0.8,
                hint,
                cap,
                RxGrid::real(12_000.0),
            );
            let zeros = out.iter().filter(|c| c.score == 0.0).count();
            assert_eq!(
                zeros,
                0,
                "{name} @max_cand={cap}: {zeros} de-duplicated candidate(s) survived \
                 into the capped list of {} — coarse_sync's dedup decision must be \
                 final (issue #312)",
                out.len()
            );
        }
    }
}

/// The two schedules must return **exactly the same decodes**.
///
/// [`Schedule::RungMajor`] and [`Schedule::PhaseSplit`] visit the same
/// set of (candidate, offset, sub-stage) units and do the same total
/// work — they differ only in the order, and therefore only under a
/// budget. With no budget gate, any difference in the result is a bug in
/// the split, not a property of it.
///
/// This is the guard that makes the phase split safe to adopt: the
/// scheduling change is supposed to move *when* decodes appear, never
/// *whether* they do.
///
/// Checked on the real FST4-60 golden and across several offset
/// configurations, since the phase boundary (`offset_idx == 0 &&
/// substage == 0` is Phase A) is exactly where an off-by-one would hide.
#[test]
fn fst4_phase_split_matches_rung_major_without_a_budget() {
    use mfsk_core::__internal::fst4::rung_major::{
        RungMajorCandidate, decode_phase_split_timed, decode_rung_major_timed,
    };
    use mfsk_core::__internal::pipeline::refine_candidate_position;
    use mfsk_core::engine::dsp::downsample::build_fft_cache;
    use mfsk_core::engine::sync::{AudioSource, RxGrid, coarse_sync};
    use mfsk_core::fst4::Fst4s60;
    use mfsk_core::fst4::decode::FST4_60A_DOWNSAMPLE;

    let Some(path) = common::corpus::golden_path_or_upstream(
        "fst4/210115_0058.wav",
        Some("FST4+FST4W/210115_0058.wav"),
    ) else {
        common::skip_or_fail("skip: real FST4-60 golden WAV not vendored/found");
        return;
    };
    let audio = load_wav_i16_opt(&path).expect("golden WAV must load");
    let fft_cache = build_fft_cache(&audio, &FST4_60A_DOWNSAMPLE);
    let raw = coarse_sync::<Fst4s60>(
        AudioSource::Real(&audio),
        100.0,
        3000.0,
        1.2,
        None,
        50,
        RxGrid::real(12_000.0),
    );
    let cands: Vec<RungMajorCandidate> = raw
        .iter()
        .map(|c| {
            let (cd0, refined_freq_hz, i0, _score) =
                refine_candidate_position::<Fst4s60>(c, &fft_cache, &FST4_60A_DOWNSAMPLE);
            RungMajorCandidate {
                cand: c.clone(),
                cd0,
                refined_freq_hz,
                i0,
            }
        })
        .collect();
    assert!(!cands.is_empty(), "golden must produce candidates");

    for offsets in [&[0i32][..], &[0, -1][..], &[0, 1, -1][..]] {
        for skip_llrc in [false, true] {
            let (a, _) = decode_rung_major_timed::<Fst4s60>(
                &cands, skip_llrc, false, offsets, None, 12_000.0,
            );
            let (b, _) = decode_phase_split_timed::<Fst4s60>(
                &cands, skip_llrc, false, offsets, None, None, 12_000.0,
            );
            assert_eq!(
                a.len(),
                b.len(),
                "offsets={offsets:?} skip_llrc={skip_llrc}: result length differs"
            );
            for (i, (x, y)) in a.iter().zip(&b).enumerate() {
                match (x, y) {
                    (None, None) => {}
                    (Some(x), Some(y)) => assert_eq!(
                        x.info, y.info,
                        "offsets={offsets:?} skip_llrc={skip_llrc} cand {i}: \
                         different message decoded"
                    ),
                    _ => panic!(
                        "offsets={offsets:?} skip_llrc={skip_llrc} cand {i}: one schedule \
                         decoded and the other did not ({} vs {})",
                        x.is_some(),
                        y.is_some()
                    ),
                }
            }
        }
    }
}
