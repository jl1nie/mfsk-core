//! Per-candidate decode loop + facade entry functions.
//!
//! The engine room of FT8 decoding. Contains the multipass driver,
//! refine / fine_refine passes, the per-candidate processing loop
//! that drives LLR → BP → OSD → AP, and `process_one_candidate_inner`
//! (still home to the OSD dispatch block ε.6 lifts into
//! `osd_strategy.rs`).
//!
//! Public-facade entries (`decode_block`, `decode_block_tuned`,
//! `decode_block_with_ap[_tuned]`, `decode_block_into[_tuned]`) live
//! here too, since the file body owns the `decode_block_multipass`
//! they wrap. The parent module (`decode_block.rs`) re-exports them
//! at the same `mfsk_core::ft8::decode_block::*` paths external
//! callers (integration tests, `super::decode::*`) already use.
//!
//! ε.5 of the `docs/CLEANUP_2026_05.md` `decode_block` split.

// The old S3 flow and the low-memory decode still call the deprecated Goertzel family (`fill_symbol_spectra_goertzel*`).
#![allow(deprecated)]
use alloc::boxed::Box;
use alloc::vec::Vec;

#[cfg(not(feature = "std"))]
#[allow(unused_imports)]
// needed with no std in the graph; a dep linking std (the dev-only rustfft) makes f32's own methods shadow it
use num_traits::Float;

use super::super::decode::{ApHint, DecodeDepth, DecodeResult, DecodeStrictness, LlrEffort};
use super::super::llr::sync_quality;
use super::super::params::{COSTAS, DEFAULT_BP_MAX_ITER, LDPC_N, NSPS, NTONES};
use super::coarse_sync::coarse_sync;
use super::coarse_sync::{GatedSearch, coarse_sync_gated};
#[cfg(all(feature = "old-s3-flow", not(feature = "fft-rustfft")))]
use super::fill_symbol_spectra::fill_symbol_spectra_goertzel;
use super::fill_symbol_spectra::{SymMask, fill_symbol_spectra, symbol_spectra_direct};
use super::spectrogram::{Spectrogram, compute_spectrogram};
use super::types::{
    AudioSample, DEFAULT_Q_THRESH, Ft8Rate, LlrT, NFFT_SPEC, NMS_ALPHA, NSTEP, PassCtx,
    SAMPLE_RATE_HZ, TONE_SPACING_HZ, TX_START_OFFSET_S,
};
use crate::engine::frame::DecodeMethod;
use crate::engine::scalar::{Cmplx, ComplexSpec};
use crate::engine::sync::SyncCandidate;
use crate::fec::ldpc::bp::check_crc14;
#[cfg(feature = "fft-rustfft")]
use crate::fec::ldpc::osd_npre::{NDEEP2_174_91, osd174_91};
use crate::msg::decode_request::{DefaultPolicy, MessagePolicy};
use crate::msg::hash_table::CallsignHashTable;
use crate::msg::wsjt77::Wsjt77Fields;
use crate::msg::wsjt77::{Fields77Lite, unpack77_fields, unpack77_lite};
use num_complex::Complex;

/// Display floor for FT8's `xsnr2` SNR, and the threshold of the
/// `nsync <= 10 && xsnr < floor` false-decode bail-out (`ft8b.f90`,
/// the last lines before `return`). −24 dB through WSJT-X 2.7, −25 dB
/// from 3.0 (read at the `v2.7.0` / `v3.0.0` tags). The gate and the
/// clamp share one number upstream, so they share one constant here.
pub(super) const FT8_SNR_FLOOR_DB: f32 = -25.0;

// ── Stage-timing trace (host diagnostic only) ───────────────────────────────
//
// `MFSK_TRACE_STAGE_FT8` env var — same idiom as this file's own
// `MFSK_TRACE_PHANTOM` and `engine::pipeline`'s
// `MFSK_TRACE_STAGE_FT4`/`_FST4`: zero cost when unset, `eprintln!`s
// per-stage wall-clock + candidate counts. Covers *both* FT8 host
// engines — `ft8::decode::decode_frame_inner` (default/parallel
// strategy) and `decode_block_multipass` below (`.sic_rounds()`/
// `.sic_early()`) — since both funnel through `process_one_candidate_inner`
// for the OSD-attempt count. `pub(in crate::ft8)` so `ft8::decode`'s
// own nsync-gate call site can share the same counters. See
// `~/.claude/plans/moonlit-snuggling-puzzle.md`'s phase-wise benchmark
// plan.
#[cfg(feature = "std")]
pub(in crate::ft8) static TRACE_NSYNC_FAIL: core::sync::atomic::AtomicU32 =
    core::sync::atomic::AtomicU32::new(0);
#[cfg(feature = "std")]
pub(in crate::ft8) static TRACE_NSYNC_PASS: core::sync::atomic::AtomicU32 =
    core::sync::atomic::AtomicU32::new(0);
#[cfg(feature = "std")]
pub(in crate::ft8) static TRACE_OSD_ATTEMPT: core::sync::atomic::AtomicU32 =
    core::sync::atomic::AtomicU32::new(0);

#[cfg(feature = "std")]
pub(in crate::ft8) fn stage_trace_enabled() -> bool {
    std::env::var("MFSK_TRACE_STAGE_FT8").is_ok()
}

// Phase 1.7.7-Stick: both `refine_candidates_into` (pass-2) and the
// embedded branch of `process_candidates_into_with_cs_scratch_tuned`
// (stage-3) call `fill_symbol_spectra_goertzel` (zero scratch). The
// legacy BASIS per-symbol DFT path was removed in 0.8.0 (issue #162).

// ── Public entry ────────────────────────────────────────────────────────────

/// Embedded FT8 decode for one 15-s slot.
///
/// Runs the same algorithm shape as the host
/// [`Decoder`](crate::decoder::Decoder) single-pass
/// path but talks only to power-of-two FFTs (via the
/// [`crate::engine::fft::FftPlanner`] trait) and uses the min-sum LDPC
/// kernel to skip per-iteration `tanh` / `atanh`. No
/// `decode_sniper*` paths are involved; no wide-band 192 k FFT cache.
///
/// Sensitivity vs `decode_frame` is characterised on host AWGN
/// sweeps before any embedded port — see
/// `tests/ft8_decode_block_snr_sweep.rs`.
///
/// # Arguments
/// * `audio`     — 12 kHz i16 PCM, length up to NMAX = 180 000.
/// * `freq_min`  — lower edge of carrier search (Hz).
/// * `freq_max`  — upper edge of carrier search (Hz).
/// * `sync_min`  — minimum normalised Costas score (typical 1.0–2.0).
/// * `depth`     — `Bp` / `BpAll` / `BpAllOsd`.
/// * `max_cand`  — cap on Costas candidates evaluated.
pub fn decode_block<S: AudioSample>(
    audio: &[S],
    freq_min: f32,
    freq_max: f32,
    sync_min: f32,
    depth: DecodeDepth,
    max_cand: usize,
) -> Vec<DecodeResult> {
    decode_block_multipass(
        audio,
        freq_min,
        freq_max,
        sync_min,
        depth,
        max_cand,
        DEFAULT_BP_MAX_ITER,
        None,
        DecodeStrictness::Normal,
        None,
    )
}

/// [`decode_block`] with a per-candidate streaming callback — fires
/// `on_result` once per accepted candidate, in candidate-processing
/// order, immediately before that candidate's result is pushed into
/// the returned `Vec` (this path is always sequential — no
/// `parallel`/rayon on embedded — so every callback delivery is
/// guaranteed to also appear in the returned `Vec`, unlike the host
/// `DecodeRequest::on_result`'s single-pass/sniper strategies, which
/// are parallelized and can fire on a same-slot duplicate that's later
/// excluded — see that method's doc comment for the full contrast).
///
/// Embedded (`not(fft-rustfft)`) build — see [`decode_block_streaming`]
/// below for the host `fft-rustfft` sibling with the same signature and
/// contract, now that issue #243 made the multipass driver's SNR gate
/// atomic per-candidate.
#[cfg(not(feature = "fft-rustfft"))]
pub fn decode_block_streaming<S: AudioSample>(
    audio: &[S],
    freq_min: f32,
    freq_max: f32,
    sync_min: f32,
    depth: DecodeDepth,
    max_cand: usize,
    on_result: &mut dyn FnMut(&DecodeResult),
) -> Vec<DecodeResult> {
    let spec = compute_spectrogram(audio, freq_max);
    let pass1 = coarse_sync(
        &spec,
        freq_min,
        freq_max,
        sync_min,
        pass1_limit_for(max_cand),
    );
    drop(spec);
    let pass1 = fine_refine_pass1(audio, pass1);
    let pass2 = refine_candidates(audio, pass1, max_cand, None);
    process_candidates_tuned_streaming(
        audio,
        pass2,
        depth,
        DEFAULT_Q_THRESH,
        DEFAULT_BP_MAX_ITER,
        on_result,
    )
}

/// [`decode_block`] with a per-candidate streaming callback — host
/// `fft-rustfft` sibling of the embedded `decode_block_streaming`
/// above, same signature, same contract: `on_result` fires once per
/// accepted candidate, in processing order, immediately before that
/// candidate is pushed into the returned `Vec`.
///
/// Until issue #243 this driver's `xsnr2` SNR validity gate
/// (`ft8b.f90:483`) ran as a post-hoc batch *after* an entire pass (or,
/// in the very first cut of the fix, an entire multipass loop)
/// finished — a candidate could be streamed and then later dropped or
/// have its `snr_db` rewritten by that batch gate, with no
/// revise/retract event this callback could deliver. The gate now runs
/// inline, immediately per candidate — right after that candidate's
/// signal is subtracted from the working buffer and before it is
/// pushed into `all` — so a result reaching `on_result` here is exactly
/// as final as one reaching the returned `Vec`, matching WSJT-X's own
/// `ft8b.f90` one-candidate-per-call decode→gate→return atomicity.
///
/// Runs `depth`/`max_cand` with `ap_hint = None`, `strictness =
/// DecodeStrictness::Normal`, `bp_max_iter = DEFAULT_BP_MAX_ITER` —
/// mirrors plain [`decode_block`], not the AP-aware or tuned variants.
/// Use `decode_block_with_ap`/`decode_block_with_ap_tuned` (currently
/// non-streaming) if AP rescue or custom tuning is needed; those can
/// grow their own `_streaming` siblings the same way if a caller needs
/// it — ask before assuming this one covers it.
#[cfg(feature = "fft-rustfft")]
pub fn decode_block_streaming<S: AudioSample>(
    audio: &[S],
    freq_min: f32,
    freq_max: f32,
    sync_min: f32,
    depth: DecodeDepth,
    max_cand: usize,
    on_result: &mut dyn FnMut(&DecodeResult),
) -> Vec<DecodeResult> {
    decode_block_multipass(
        audio,
        freq_min,
        freq_max,
        sync_min,
        depth,
        max_cand,
        DEFAULT_BP_MAX_ITER,
        None,
        DecodeStrictness::Normal,
        Some(on_result),
    )
}

/// Variant of [`decode_block`] that accepts a runtime `bp_max_iter`
/// (= per-LLR-variant BP iteration cap, default
/// [`DEFAULT_BP_MAX_ITER`]). Useful on time-budgeted targets.
#[allow(clippy::too_many_arguments)]
pub fn decode_block_tuned<S: AudioSample>(
    audio: &[S],
    freq_min: f32,
    freq_max: f32,
    sync_min: f32,
    depth: DecodeDepth,
    max_cand: usize,
    bp_max_iter: u32,
) -> Vec<DecodeResult> {
    decode_block_multipass(
        audio,
        freq_min,
        freq_max,
        sync_min,
        depth,
        max_cand,
        bp_max_iter,
        None,
        DecodeStrictness::Normal,
        None,
    )
}

/// AP-aware variant of [`decode_block`]. Mirrors `decode_block`'s
/// behaviour exactly when `ap_hint = None`; with `Some(&ap)` runs
/// the full WSJT-X iaptype loop (5..12) per candidate after Steps 1-3
/// (BP staircase + OSD) all fail. Host `fft-rustfft` build only —
/// embedded fixed-point keeps its existing iaptype-1-only path.
///
/// Used by host `decode_frame_with_ap` after the v0.6.1 redirect, and
/// by mountain-top apps that want full AP rescue from a single entry
/// point. New in 0.6.1.
#[cfg(feature = "fft-rustfft")]
#[allow(clippy::too_many_arguments)]
pub fn decode_block_with_ap<S: AudioSample>(
    audio: &[S],
    freq_min: f32,
    freq_max: f32,
    sync_min: f32,
    depth: DecodeDepth,
    max_cand: usize,
    ap_hint: Option<&ApHint>,
) -> Vec<DecodeResult> {
    decode_block_multipass(
        audio,
        freq_min,
        freq_max,
        sync_min,
        depth,
        max_cand,
        DEFAULT_BP_MAX_ITER,
        ap_hint,
        DecodeStrictness::Normal,
        None,
    )
}

/// Variant of [`decode_block_with_ap`] that accepts runtime
/// `bp_max_iter` and `strictness`. New in 0.6.1.
#[cfg(feature = "fft-rustfft")]
#[allow(clippy::too_many_arguments)]
pub fn decode_block_with_ap_tuned<S: AudioSample>(
    audio: &[S],
    freq_min: f32,
    freq_max: f32,
    sync_min: f32,
    depth: DecodeDepth,
    max_cand: usize,
    bp_max_iter: u32,
    ap_hint: Option<&ApHint>,
    strictness: DecodeStrictness,
) -> Vec<DecodeResult> {
    decode_block_multipass(
        audio,
        freq_min,
        freq_max,
        sync_min,
        depth,
        max_cand,
        bp_max_iter,
        ap_hint,
        strictness,
        None,
    )
}

/// WSJT-X `ft8_decode.f90:172-236` 3-pass loop driver. Each pass:
/// coarse_sync on the (subtracted) audio, fine refine, decode, then
/// LPF-subtract every fresh CRC-passing decode for the next pass.
///
/// Pass termination matches WSJT-X 3.x (`ft8_decode.f90` v3.0.0; see
/// [`PassCtx::round_runs`]): passes 1 and 2 always run, pass 3 runs when
/// there is at least one decode. WSJT-X 2.x skipped pass 2 on zero decodes
/// and pass 3 on zero new ones; that rule is gone upstream.
///
/// On host (`fft-rustfft`) the audio is cloned to a working `Vec<i16>`
/// (subtract operates on i16 samples). Embedded targets compile through
/// the same path; the clone cost is dominated by the BP work it enables.
///
/// `on_result`, when `Some`, fires once per candidate immediately after
/// that candidate clears the xsnr2 validity gate below and right before
/// it is pushed into `all` — see [`decode_block_streaming`]'s doc
/// comment (issue #243) for why this is safe to expose as a streaming
/// callback.
#[cfg(feature = "fft-rustfft")]
#[allow(clippy::too_many_arguments)]
fn decode_block_multipass<S: AudioSample>(
    audio: &[S],
    freq_min: f32,
    freq_max: f32,
    sync_min: f32,
    depth: DecodeDepth,
    max_cand: usize,
    bp_max_iter: u32,
    ap_hint: Option<&ApHint>,
    strictness: DecodeStrictness,
    mut on_result: Option<&mut dyn FnMut(&DecodeResult)>,
) -> Vec<DecodeResult> {
    use alloc::vec::Vec as AllocVec;
    #[cfg(feature = "std")]
    let trace_stage = stage_trace_enabled();
    let mut work: AllocVec<i16> = audio.iter().map(|s| s.to_i16()).collect();
    let mut all: AllocVec<DecodeResult> = AllocVec::new();
    // Shared across every pass's per-candidate loop below (issue #199):
    // this driver calls the per-candidate decode entry once per
    // candidate (1-element `vec![cand]`), so without a caller-owned
    // scratch here it would otherwise be reallocated on every
    // iteration, defeating the reuse `process_candidates_with_ap`'s
    // scratch pool exists for.
    let mut bp_scratch =
        crate::fec::ldpc::bp::BpScratch::<crate::fec::ldpc::params::Ldpc174_91Params, LlrT>::new();
    for ipass in 0..3 {
        if !PassCtx::round_runs(ipass, all.len()) {
            continue;
        }

        let spec = compute_spectrogram(work.as_slice(), freq_max);
        // Capture *this pass's own* spectrogram + per-bin baseline for
        // WSJT-X-faithful xsnr2 SNR (issue #243). `ft8_decode.f90:217`
        // calls `sync8` (which produces `sbase`) *inside* the pass
        // loop, once per pass, against that pass's then-current audio
        // — already reflecting whatever subtraction the *prior*
        // pass(es) did. An earlier version of this port captured this
        // only once, at `ipass == 0`, and reused that stale
        // pre-subtraction snapshot for every later pass's candidates
        // too.
        //
        // `sbase` comes from `compute_baseline_spectrum`
        // (`get_spectrum_baseline.f90`-faithful: Nuttall window, 50%
        // overlap), *not* `avg_spectrum` over this pass's own `spec`
        // (rectangular window) — see that function's doc comment for
        // why reusing `spec` under-reports SNR on busy/crowded bands
        // (issue #253 follow-up, 2026-08-10, verified against real
        // `jt9` ground truth). `xsig` and `nsync` do not come from
        // `spec` either (see the per-candidate block below) — they read
        // the same WSJT-X `cd0`/per-symbol-FFT pipeline
        // `fill_symbol_spectra` already computes for LLR, per
        // `compute_baseline_spectrum`'s doc comment on why the two
        // must be paired.
        let sbase: AllocVec<f32> = {
            let avg = crate::ft8::baseline::compute_baseline_spectrum(work.as_slice());
            crate::ft8::baseline::fit_baseline_band(&avg, freq_min, freq_max)
        };
        #[cfg(feature = "std")]
        let __trace_t0 = trace_stage.then(std::time::Instant::now);
        let cands = coarse_sync(
            &spec,
            freq_min,
            freq_max,
            sync_min,
            pass1_limit_for(max_cand),
        );
        drop(spec);
        let cands = fine_refine_pass1(work.as_slice(), cands);
        #[cfg(feature = "std")]
        if let Some(t0) = __trace_t0 {
            eprintln!(
                "TRACE_STAGE_FT8_MP pass={} coarse_sync+fine_refine={:.1}ms n_candidates={}",
                ipass,
                t0.elapsed().as_secs_f64() * 1000.0,
                cands.len()
            );
        }
        // Wide-band 192k-FFT cache, shared across every `refine_candidates`
        // / `process_candidates_tuned_with_ap` call in this pass — valid
        // as long as `work` hasn't changed. Rebuilt lazily (only when the
        // next candidate is actually processed) rather than eagerly after
        // every subtract, since most candidates in a pass don't decode.
        let mut fft_cache: Option<alloc::vec::Vec<Complex<f32>>> =
            Some(crate::ft8::downsample::build_fft_cache(work.as_slice()));
        #[cfg(feature = "std")]
        let __trace_t1 = trace_stage.then(std::time::Instant::now);
        let pass2 = refine_candidates(work.as_slice(), cands, max_cand, fft_cache.as_deref());
        #[cfg(feature = "std")]
        if let Some(t1) = __trace_t1 {
            eprintln!(
                "TRACE_STAGE_FT8_MP pass={} refine_candidates={:.1}ms n_after={}",
                ipass,
                t1.elapsed().as_secs_f64() * 1000.0,
                pass2.len()
            );
        }
        #[cfg(feature = "std")]
        if trace_stage {
            TRACE_NSYNC_FAIL.store(0, core::sync::atomic::Ordering::Relaxed);
            TRACE_NSYNC_PASS.store(0, core::sync::atomic::Ordering::Relaxed);
            TRACE_OSD_ATTEMPT.store(0, core::sync::atomic::Ordering::Relaxed);
        }
        #[cfg(feature = "std")]
        let __trace_t2 = trace_stage.then(std::time::Instant::now);
        #[cfg(feature = "std")]
        let __trace_pass_start_len = all.len();

        // **WSJT-X ft8b.f90:432-437 sequential subtract**: each
        // accepted decode immediately subtracts from `work` so the
        // NEXT candidate in this same pass sees a cleaner residual.
        // Without this, all candidates in a pass see the same raw
        // audio — strong real signals at one freq leak Costas-aligned
        // energy into nearby phantom candidates' bins, allowing
        // CRC-pass garbage to decode there. The driver's outer pass
        // loop is for OSD/AP differences (ndepth-dependent), not for
        // the subtract cadence.
        #[cfg(feature = "std")]
        let trace = std::env::var("MFSK_TRACE_PHANTOM").is_ok();
        #[cfg(not(feature = "std"))]
        let trace = false;
        for cand in pass2 {
            if fft_cache.is_none() {
                fft_cache = Some(crate::ft8::downsample::build_fft_cache(work.as_slice()));
            }
            let single_results = process_candidates_tuned_with_ap_scratch(
                work.as_slice(),
                alloc::vec![cand],
                depth,
                DEFAULT_Q_THRESH,
                bp_max_iter,
                ap_hint,
                strictness,
                fft_cache.as_deref(),
                &mut bp_scratch,
                None,
                PassCtx::FIRST.round(ipass),
            );
            #[cfg_attr(feature = "old-s3-flow", allow(unused_mut))]
            for mut r in single_results {
                if crate::engine::pipeline::has_message77(&all, &r) {
                    // Subtracted before it is dropped: `ft8b.f90:463-467` subtracts every
                    // valid decode and `ft8_decode.f90` drops the duplicate afterwards
                    // (`ldupe`); same as `decode.rs`'s SIC loop (#721).
                    crate::ft8::subtract::subtract_signal_lpf(work.as_mut_slice(), &r);
                    continue;
                }
                if trace {
                    #[cfg(feature = "std")]
                    if let Some(text) = crate::msg::wsjt77::unpack77(r.message77()) {
                        eprintln!(
                            "  TRACE pass={} freq={:>7.2} dt={:+.4} e={:>2} '{}'",
                            ipass, r.freq_hz, r.dt_sec, r.hard_errors, text,
                        );
                    }
                }
                // `xsig` for the xsnr2 gate below (issue #253 follow-up,
                // 2026-08-10) — must run *before* the subtract: WSJT-X
                // fills `s8` early in `ft8b`, well before `subtractft8`
                // runs for this candidate, so it reflects audio with
                // every *earlier* candidate in this pass already
                // subtracted (sequential SIC) but not this one's own
                // signal yet. See `compute_xsig_wsjtx`'s doc comment for
                // why this needs the `cd0`/per-symbol-FFT pipeline rather
                // than `compute_spectrogram`'s rectangular one.
                let (xsig_wsjtx, nsync_wsjtx) =
                    compute_xsig_wsjtx(&r, work.as_slice(), fft_cache.as_deref());

                // WSJT-X `ft8b.f90:432-437` subtracts *before* its own
                // xsnr2 gate check (below) runs — matched here too, not
                // just for residual cleanliness: this crate's own
                // sequential-subtract design already relied on it. This
                // ordering only matters for computing `xsig_wsjtx` above
                // (which needs pre-subtract audio); `apply_wsjtx_xsnr2`
                // below consumes the already-captured value, so it's
                // order-independent relative to the subtract itself.
                crate::ft8::subtract::subtract_signal_lpf(work.as_mut_slice(), &r);
                fft_cache = None; // `work` changed — cache is stale.

                // WSJT-X xsnr2 validity gate (issue #243, ft8b.f90:483),
                // applied *immediately*, per candidate — not deferred to
                // a later batch pass. This is what makes `on_result`
                // streaming safe to wire for this driver (see
                // `decode_block_streaming`'s own doc comment): a result
                // is fully finalised, accepted or dropped, in this same
                // iteration, before the next candidate is even looked
                // at — matching `ft8b.f90`'s own one-candidate-per-call,
                // decode→gate→return atomicity exactly, not just
                // approximating it at pass granularity.
                //
                // Every build of this loop has `fft-rustfft` (the function is gated on it), `fixed-point` included: `sbase` comes from the audio
                // (`compute_baseline_spectrum`) and `xsig` from the per-symbol-FFT pipeline, both f32, neither from the `u16` spectrogram cells. An earlier
                // version of this comment said fixed-point cells put `sbase` near -250 dB and xsnr2 "explodes": that was the design that took `sbase`
                // from the spectrogram; the cfg that followed it (and left `fixed-point` on the adjacent-tone SNR) went in S3 of
                // `docs/notes/FIXED_POINT_DECOUPLING_PLAN.md`. The boards never compile this body (`fft-extern`, no `fft-rustfft`: the other one below).
                if !apply_wsjtx_xsnr2(&mut r, xsig_wsjtx, nsync_wsjtx, &sbase) {
                    continue;
                }

                if let Some(cb) = on_result.as_deref_mut() {
                    cb(&r);
                }
                all.push(r);
            }
        }
        #[cfg(feature = "std")]
        if let Some(t2) = __trace_t2 {
            eprintln!(
                "TRACE_STAGE_FT8_MP pass={} decode_loop={:.1}ms nsync_fail={} nsync_pass={} osd_attempt={} n_new={}",
                ipass,
                t2.elapsed().as_secs_f64() * 1000.0,
                TRACE_NSYNC_FAIL.load(core::sync::atomic::Ordering::Relaxed),
                TRACE_NSYNC_PASS.load(core::sync::atomic::Ordering::Relaxed),
                TRACE_OSD_ATTEMPT.load(core::sync::atomic::Ordering::Relaxed),
                all.len() - __trace_pass_start_len
            );
        }
    }
    all
}

/// Slot-baseline xsnr2 SNR for any [`Spectrogram`] — `std`-free
/// alternative to `recompute_snr_xsnr2` for callers that haven't
/// run `baseline::fit_baseline`'s polynomial smoother (= the
/// embedded path: `mfsk-core` is built `default-features = false`
/// + `alloc` only there, so the polynomial fit is unavailable).
///
/// Computes the per-frequency baseline as the mean across time over
/// a ±50-bin window centred on the decode's carrier — same idea as
/// `avg_spectrum` but localised so it works incrementally and stays
/// cheap on Xtensa LX6/LX7. Then evaluates WSJT-X `ft8b.f90:449-454`:
///
/// ```text
///   xbase = mean_over_time(spec[carrier_window]) * cell_scale
///   xsig  = sum_over_79_decoded_tones(spec[tone_bin, m]) * cell_scale
///   xsnr2 = xsig / xbase / 3e6 - 1
///   snr_db = 10·log10(xsnr2) - 27        (clamped at `FT8_SNR_FLOOR_DB` on degeneracy)
/// ```
///
/// `cell_scale = 1.0` for an `f32` spectrogram, `2^FP_SPEC_SHIFT`
/// (`= 4096.0` with the default fixed-point shift) for an embedded
/// u16 spectrogram so xsig and xbase land in the same WSJT-X
/// calibration regime.
///
/// Vs the per-Costas-block adjacent-tone SNR `compute_snr_db` returns
/// from `process_candidates*`: that ratio is preserved under the
/// `fill_symbol_spectra` per-block auto-gain so it's *internally*
/// consistent, but its absolute number drifts ~0–15 dB between
/// signals because each block's gain factor is signal-dependent.
/// This function reads `xsig`/`xbase` from the *single* sync8
/// spectrogram (uniform `FP_SPEC_SHIFT` auto-gain across the slot),
/// so the result is comparable across signals AND comparable to
/// WSJT-X / JTDX SNR reports.
pub fn xsnr2_db_simple(spec: &Spectrogram, result: &DecodeResult, cell_scale: f32) -> f32 {
    use crate::ft8::params::NN;

    let df = SAMPLE_RATE_HZ / NFFT_SPEC as f32;
    let tstep = NSTEP as f32 / SAMPLE_RATE_HZ;
    let nsps_steps = (NSPS / NSTEP) as f32;
    let tone_step = TONE_SPACING_HZ / df;

    if spec.n_freq == 0 || spec.n_time == 0 {
        return FT8_SNR_FLOOR_DB;
    }

    // Per-freq baseline — **median** (P50) of cell values inside a
    // local window around the decode's carrier. A plain mean is
    // dragged upward by the very signal we're trying to measure, so
    // xbase tracks xsig and the ratio collapses (verified
    // empirically: W1FC at 0 dB had xbase ≈ 4.8 M while N1JFU at
    // -14 dB had ≈ 0.15 M before this change). Median ignores the
    // signal-bin outliers and reads true noise floor.
    //
    // Window: ±50 freq bins (~156 Hz at NFFT=3840) × time-decimated
    // by `n_time / 50` so the sort touches ~2 500 samples. Sort cost
    // on f32 ~25 k comparisons ~100 µs at LX7 240 MHz — well inside
    // the post-SlotEnd budget.
    let carrier_bin = (result.freq_hz / df)
        .round()
        .clamp(0.0, (spec.n_freq - 1) as f32) as usize;
    let f_lo = carrier_bin.saturating_sub(50);
    let f_hi = (carrier_bin + 50).min(spec.n_freq - 1);
    let t_stride = spec.n_time.div_ceil(50).max(1);
    let mut samples: alloc::vec::Vec<f32> =
        alloc::vec::Vec::with_capacity((f_hi - f_lo + 1) * spec.n_time.div_ceil(t_stride) + 4);
    for f in f_lo..=f_hi {
        let mut t = 0usize;
        while t < spec.n_time {
            samples.push(spec.power_acc(f, t));
            t += t_stride;
        }
    }
    // Median via O(N) `select_nth_unstable_by` instead of a full
    // O(N log N) sort — only the middle element matters here, the
    // pivot ordering inside the partition is irrelevant. Gemini PR
    // #81 review.
    let median = if samples.is_empty() {
        0.0
    } else {
        let mid = samples.len() / 2;
        samples.select_nth_unstable_by(mid, |a, b| {
            a.partial_cmp(b).unwrap_or(core::cmp::Ordering::Equal)
        });
        samples[mid]
    };
    let xbase = median * cell_scale;
    if xbase <= 0.0 || !xbase.is_finite() {
        return FT8_SNR_FLOOR_DB;
    }

    // xsig at the 79 decoded-tone (freq, m) positions.
    let itone = crate::engine::tx::message_to_tones::<crate::ft8::Ft8>(result.message77());
    let carrier_bin_f = result.freq_hz / df;
    let t0 = (TX_START_OFFSET_S + result.dt_sec - crate::ft8::refine_fine::XDT_OFFSET_S) / tstep;
    let mut xsig: f32 = 0.0;
    for k in 0..NN {
        let t = itone[k] as f32;
        let f_bin = (carrier_bin_f + t * tone_step).round() as i32;
        let m_bin = (t0 + (k as f32) * nsps_steps).round() as i32;
        if f_bin < 0 || f_bin as usize >= spec.n_freq || m_bin < 0 || m_bin as usize >= spec.n_time
        {
            continue;
        }
        xsig += spec.power_acc(f_bin as usize, m_bin as usize);
    }
    xsig *= cell_scale;

    // Empirical calibration constant — pair-matched against the
    // JTDX qso3_busy reference on real M5StickS3 silicon
    // (2026-05-05). With the median-of-window noise floor above the
    // raw `xsig/xbase` ratio spans ~1100 (-14 dB SNR) → ~100 000
    // (0 dB SNR) on the embedded u16 spectrogram; the value below
    // collapses that to JTDX-comparable dB within ±3 dB across
    // weak / mid / strong signals.
    //
    // (WSJT-X's `ft8b.f90:451` value `3e6` is calibrated to their
    // f32 spectrogram amplitude scale and doesn't carry over here.)
    const XSNR2_CAL_DB: f32 = 46.0;

    let ratio = xsig / xbase;
    if ratio <= 1.0 {
        return FT8_SNR_FLOOR_DB;
    }
    let snr = 10.0 * ratio.log10() - XSNR2_CAL_DB;
    snr.max(FT8_SNR_FLOOR_DB)
}

/// WSJT-X `ft8b.f90:449-454` xsnr2 SNR formula:
///
/// ```text
///   xbase = 10^((sbase[round(f1/df)] - 40) / 10)
///   xsnr2 = xsig / xbase / 3e6 - 1
///   xsnr2_db = 10·log10(xsnr2) - 27
/// ```
///
/// `xsig` (the caller-supplied per-candidate signal power) and `sbase`
/// (from [`crate::ft8::baseline::compute_baseline_spectrum`]) must both
/// come from their WSJT-X-faithful source pipelines — the `cd0`/
/// per-symbol-FFT chain for `xsig`, the Nuttall-window
/// `get_spectrum_baseline.f90` chain for `sbase` — for the `/3e6 - 27`
/// calibration to map onto a WSJT-X-compatible dB number. Pairing
/// either with `compute_spectrogram`'s rectangular-window spectrum
/// instead measurably breaks this (verified 2026-08-10, issue #253
/// follow-up): the two pipelines' absolute gains don't match by
/// construction (different windows), so an inconsistent pairing adds a
/// spurious offset rather than cancelling one out.
///
/// Falls back to `FT8_SNR_FLOOR_DB` if the ratio degenerates.
///
/// `sbase` is the audio's own baseline (`compute_baseline_spectrum`), f32 whatever the build; the `u16` spectrogram of a `fixed-point`
/// build is not read here (`FIXED_POINT_DECOUPLING_PLAN.md` S3).
#[cfg(feature = "fft-rustfft")]
fn recompute_snr_xsnr2(freq_hz: f32, xsig: f32, sbase: &[f32], df: f32) -> f32 {
    let bin = (freq_hz / df).round() as i32;
    let bin = bin.clamp(0, sbase.len() as i32 - 1) as usize;
    let xbase = 10f32.powf(0.1 * (sbase[bin] - 40.0));
    let arg = xsig / xbase / 3.0e6 - 1.0;
    // WSJT-X `ft8b.f90:445-454`: `xsnr2 = max(0.001, xsig/xbase/3e6 - 1)`
    // then `xsnr2_db = 10·log10(xsnr2) - 27` → floors at -57 dB.
    // Caller (`retain_mut` in `decode_block_multipass`) applies the
    // `xsnr < FT8_SNR_FLOOR_DB` gate against this raw value BEFORE clamping it to
    // the display floor; the previous `snr.max(-24.0)` here (the floor was then -24)
    // pre-clamped and made the gate fire only for arithmetic
    // underflow, not for "degenerate signal" cases.
    //
    // The previous form `if arg > 0.1 { arg } else { 0.001 }` was an
    // mfsk-core-specific deviation: at `arg = 0.1` the result jumped
    // from ~-37 dB straight to -57 dB (Gemini PR #88 review). WSJT-X
    // is continuous from -57 dB upward via the simple `max`.
    let xsnr2 = arg.max(0.001);
    10.0 * xsnr2.log10() - 27.0
}

/// `xsig` (WSJT-X `ft8b.f90:155-162`'s `s8`) via the real `cd0`/
/// per-symbol-FFT pipeline (`fill_symbol_spectra`) — the same one this
/// codebase already uses for LLR, and the same one real WSJT-X's own
/// `xsig` comes from. **Not** `compute_spectrogram`'s rectangular
/// coarse-sync spectrum (the previous approach): see
/// [`crate::ft8::baseline::compute_baseline_spectrum`]'s doc comment
/// for why that doesn't calibrate against
/// [`recompute_snr_xsnr2`]/`sbase`.
///
/// `audio` must be the state *before* this candidate's own signal is
/// subtracted from it (matches WSJT-X: `s8` is filled early in `ft8b`,
/// well before `subtractft8` runs for the same candidate).
///
/// Shared by every FT8 entry point (`decode_block`, `.sic_rounds()`,
/// `.sic_early()`, the plain single-pass `.decode()`, `.sniper()`) so
/// they all report the same SNR for the same signal — before this
/// (issue #253 SNR-calibration follow-up, 2026-08-10) `decode_block`
/// and `DecodeRequest` used two different metrics entirely (this one
/// vs. the adjacent-tone `compute_snr_db` in `super::super::llr`),
/// confirmed by a real production consumer (WebFT8) seeing visibly
/// different SNR for the same signal depending on which entry point it
/// called.
#[cfg(feature = "fft-rustfft")]
pub(crate) fn compute_xsig_wsjtx<S: crate::engine::source::AudioSample>(
    result: &DecodeResult,
    audio: &[S],
    fft_cache: Option<&[Complex<f32>]>,
) -> (f32, u32) {
    let _stage = crate::ft8::stage_timing::scope(crate::ft8::stage_timing::Stage::Xsnr);
    let itone = crate::engine::tx::message_to_tones::<crate::ft8::Ft8>(result.message77());
    let mut cs: Box<[[Cmplx<f32>; 8]; 79]> = alloc::vec![[Cmplx::<f32>::default(); 8]; 79]
        .try_into()
        .unwrap();
    // The spectra are taken at `ibest`, one sample after the reported `xdt` (`ft8b.f90`).
    let dt_at_ibest = result.dt_sec - crate::ft8::refine_fine::XDT_OFFSET_S;
    fill_symbol_spectra(
        &mut cs,
        audio,
        result.freq_hz,
        dt_at_ibest,
        SymMask::SyncOnly,
        fft_cache,
    );
    // `ft8b.f90:164-177`: hard-decision Costas matches over the refined
    // symbol spectra, before any decoding.
    let nsync = crate::ft8::llr::sync_quality(&cs);
    fill_symbol_spectra(
        &mut cs,
        audio,
        result.freq_hz,
        dt_at_ibest,
        SymMask::DataOnly,
        fft_cache,
    );
    let mut xsig = 0.0f32;
    for (k, tones) in cs.iter().enumerate() {
        // Undo `fill_symbol_spectra`'s `CS_DIV = 1000`
        // (`ft8b.f90:159`'s `cs = csymb/1e3`) — `xsig` needs the raw,
        // unscaled `s8 = abs(csymb)`.
        let c = tones[itone[k] as usize];
        let re = c.re * 1000.0;
        let im = c.im * 1000.0;
        xsig += re * re + im * im;
    }
    (xsig, nsync)
}

/// Replaces `result.snr_db` with WSJT-X's `xsnr2` and applies its
/// validity gate — the shared finishing step every FT8 entry point
/// runs on an already-CRC-passed candidate. `xsig` must come from
/// [`compute_xsig_wsjtx`] called *before* the candidate's own
/// subtract, and `nsync` is that call's second value (`ft8b.f90:164-177`'s
/// Costas count over the refined symbol spectra); `sbase` is this pass's
/// already-captured baseline (a frozen snapshot, so order-independent
/// relative to the subtract).
///
/// Returns `false` if the candidate fails WSJT-X's `nsync <= 10 &&
/// xsnr < -25.0 dB` bail-out (`ft8b.f90:483`; -24.0 at :456 through 2.7) — caller should drop it.
/// `result.snr_db` is updated (clamped to the -25 dB floor) whenever this
/// returns `true`.
///
/// **WSJT-X post-decode validity gates (#63).** Mirrors
/// `ft8b.f90:422-459`'s `nsync <= 10 && xsnr < -25.0` bail-out (line
/// 483; 456 through 2.7) specifically — the msg-type `i3`/`n3` validity (lines
/// 425-428) and `unpack77` success (line 430) gates are intentionally
/// omitted here: every `result` this is called with already came
/// through `process_one_candidate_inner`, which already rejects via
/// `unpack77(&bp.message77)?`. `unpack77` returns `None` for all-zero
/// messages (i3=0 n3=0 → free text → empty string → None) and for
/// every invalid i3/n3 combination, so repeating those checks here
/// would just pay for a second `unpack77` call per result (Gemini PR
/// #88 review).
///
/// The gate runs on the RAW (un-clamped) `xsnr2` because both WSJT-X
/// (line 460) and an earlier version of this port clamp the value to
/// the -25 dB floor for display *after* the gate — clamping first would collapse
/// every "below floor" result to exactly the floor, dead-letter the `xsnr <
/// -25.0` test, and let exactly the phantoms the gate was designed to
/// catch slip through (the qso3_busy phantoms named in issue #63's
/// body).
#[cfg(feature = "fft-rustfft")]
pub(crate) fn apply_wsjtx_xsnr2(
    result: &mut DecodeResult,
    xsig: f32,
    nsync: u32,
    sbase: &[f32],
) -> bool {
    let _stage = crate::ft8::stage_timing::scope(crate::ft8::stage_timing::Stage::Xsnr);
    let df = SAMPLE_RATE_HZ / NFFT_SPEC as f32;

    let raw_snr = recompute_snr_xsnr2(result.freq_hz, xsig, sbase, df);
    if nsync <= 10 && raw_snr < FT8_SNR_FLOOR_DB {
        return false;
    }
    result.snr_db = raw_snr.max(FT8_SNR_FLOOR_DB);
    true
}

/// Embedded path: single-pass `decode_block` (matches the previous
/// production behaviour, no subtract). Host-only `fft-rustfft` adds
/// the multipass driver. `_ap_hint` and `_strictness` parameters are
/// accepted for signature parity with the host variant but ignored
/// here — embedded fixed-point keeps its existing iaptype-1-only
/// hardcoded plumbing (full AP deferred to 0.7.x).
#[cfg(not(feature = "fft-rustfft"))]
#[allow(clippy::too_many_arguments)]
fn decode_block_multipass<S: AudioSample>(
    audio: &[S],
    freq_min: f32,
    freq_max: f32,
    sync_min: f32,
    depth: DecodeDepth,
    max_cand: usize,
    bp_max_iter: u32,
    _ap_hint: Option<&ApHint>,
    _strictness: DecodeStrictness,
    _on_result: Option<&mut dyn FnMut(&DecodeResult)>,
) -> Vec<DecodeResult> {
    let pass1 = {
        let spec = compute_spectrogram(audio, freq_max);
        coarse_sync(
            &spec,
            freq_min,
            freq_max,
            sync_min,
            pass1_limit_for(max_cand),
        )
    };
    let pass1 = fine_refine_pass1(audio, pass1);
    let pass2 = refine_candidates(audio, pass1, max_cand, None);
    process_candidates_tuned(audio, pass2, depth, DEFAULT_Q_THRESH, bp_max_iter)
}

/// Per-candidate WSJT-X-style 3-stage fine refine. Builds the
/// 192k-FFT cache once and downsamples per candidate. Host-only;
/// embedded paths skip this for compute reasons (cache is 1.5 MB,
/// 192k FFT is not in our embedded planner).
#[cfg(feature = "fft-rustfft")]
pub(super) fn fine_refine_pass1<S: AudioSample>(
    audio: &[S],
    cands: alloc::vec::Vec<crate::engine::sync::SyncCandidate>,
) -> alloc::vec::Vec<crate::engine::sync::SyncCandidate> {
    if cands.is_empty() {
        return cands;
    }
    // Convert audio → Vec<i16> for the downsampler (no-op when S=i16).
    let audio_i16: alloc::vec::Vec<i16> = audio.iter().map(|s| s.to_i16()).collect();
    let fft_cache = crate::ft8::downsample::build_fft_cache(&audio_i16);
    cands
        .into_iter()
        .map(|c| {
            // Use `downsample_cached` directly so the FT8 wrapper's
            // `cache.to_vec()` clone (~1.5 MB) on the `Some(_)` branch is
            // bypassed — same pattern as `decode.rs::process_candidate_with_scratch`
            // (that fix's scope never covered this sibling call site).
            let cd0 = crate::engine::dsp::downsample::downsample_cached(
                &fft_cache,
                c.freq_hz,
                &crate::ft8::downsample::FT8_CFG,
            );
            let r = crate::ft8::refine_fine::fine_refine_3stage(&cd0, c.dt_sec);
            crate::engine::sync::SyncCandidate {
                freq_hz: c.freq_hz + r.delf_hz,
                dt_sec: r.dt_sec,
                score: c.score,
            }
        })
        .collect()
}

/// Embedded build path — preserve the original (no fine refine) shape.
///
/// Attempted in 0.6.3 via `fill_symbol_spectra` iteration at
/// 41 (freq, dt) probe points per candidate, but the per-symbol
/// DFT cost (~6900 DFTs/cand × 30 cand × 1920-sample DFT ≈ 200k
/// DFTs/slot) tripped the FreeRTOS task watchdog after ~5 s of
/// uninterrupted compute on S3 LX7 — fundamentally too heavy
/// without the host's 192k FFT shortcut. Reverted to NO-OP. A
/// proper embedded fine_refine needs cd0 built via FIR decimate
/// (3:1 → 4:1 → 5:1, integer ratios, ~30 ms total) followed by
/// `refine_fine_3stage` on the 200 Hz baseband — deferred to a
/// future patch (estimate: ~150 lines for the FIR decimator).
#[cfg(not(feature = "fft-rustfft"))]
pub(super) fn fine_refine_pass1<S: AudioSample>(
    _audio: &[S],
    cands: alloc::vec::Vec<crate::engine::sync::SyncCandidate>,
) -> alloc::vec::Vec<crate::engine::sync::SyncCandidate> {
    cands
}

/// Variant of [`decode_block`] used by embedded fixed-point callers.
/// Same recall / depth / staircase as `decode_block`; kept as a
/// distinct name for API stability with existing embedded callers
/// (`embedded-shared::dual_core`).
#[cfg(feature = "old-s3-flow")]
pub fn decode_block_into<S: AudioSample>(
    audio: &[S],
    freq_min: f32,
    freq_max: f32,
    sync_min: f32,
    depth: DecodeDepth,
    max_cand: usize,
) -> Vec<DecodeResult> {
    decode_block_into_tuned(
        audio,
        freq_min,
        freq_max,
        sync_min,
        depth,
        max_cand,
        DEFAULT_BP_MAX_ITER,
    )
}

/// Variant of [`decode_block_into`] that accepts a runtime
/// `bp_max_iter`. The recommended top-level entry point for embedded
/// LX6 / LX7 callers — `bp_max_iter` is the dominant time-scaling
/// knob in the post-SlotEnd budget.
#[cfg(feature = "old-s3-flow")]
pub fn decode_block_into_tuned<S: AudioSample>(
    audio: &[S],
    freq_min: f32,
    freq_max: f32,
    sync_min: f32,
    depth: DecodeDepth,
    max_cand: usize,
    bp_max_iter: u32,
) -> Vec<DecodeResult> {
    let spec = compute_spectrogram(audio, freq_max);
    let pass1 = coarse_sync(
        &spec,
        freq_min,
        freq_max,
        sync_min,
        pass1_limit_for(max_cand),
    );
    drop(spec);
    let pass2 = refine_candidates_into(audio, pass1, max_cand);
    process_candidates_into_tuned(audio, pass2, depth, DEFAULT_Q_THRESH, bp_max_iter)
}

/// Pass-1 candidate cap — coarse_sync emits at most this many
/// candidates regardless of `max_cand`. Pass 2 re-ranks by
/// `sync_quality` (the same metric stage 3 uses to gate decode
/// attempts — much sharper than the per-bin power ratio) and
/// truncates to caller's `max_cand` for stage 3.
///
/// Sweep on real-QSO WAVs (host fp i16, BpAll, with the regularised
/// coarse_sync ratio in `RATIO_EPS_DEFAULT`) showed:
/// - PASS1 ∈ {30, 50}: 14/22 truth (drops one weak qso1 signal)
/// - PASS1 ∈ {75, 100}: 15/22 truth (full recall ceiling)
/// - PASS1=200: same 15/22 (no further gain — qso3's remaining gap
///   is at coarse_sync rank 100+, beyond Pass 2's reach).
///
/// 75 is the smallest PASS1 that keeps the full recall ceiling.
/// 30 is the smallest PASS1 that keeps the qso3 (busy band) truth
/// ceiling — it loses one borderline -17 dB qso1 signal (OH3NIV).
/// Core2 ships with 30 (speed-priority — Pass 2 cost ≈ 0.4 s vs
/// 1.0 s at PASS1=75). Override per-call via `MFSK_PASS1_LIMIT`
/// when std is enabled.
const PASS1_LIMIT_DEFAULT: usize = 30;

/// Pass-1 cap for a caller that asked stage 3 for `max_cand`
/// candidates. Never supplies *fewer* coarse candidates than the
/// caller's own budget (issue #280).
///
/// Feeding coarse_sync a smaller cap than `max_cand` makes
/// [`refine_candidates`]' `sync_quality` re-rank the binding
/// truncation instead of an inert pass-through, and that re-rank is
/// lossy: measured on `qso3_busy.wav`, `PASS1_LIMIT=150` +
/// `max_cand=60` drops `K1BZM DK8NE -10` (and two more golden
/// entries, 8/8 → 6/8) that the *same* run keeps at
/// `PASS1_LIMIT=max_cand=150`. WSJT-X has no analog of the re-rank at
/// all — `ft8_decode.f90:217-228` calls `ft8b` on every one of
/// `sync8`'s (up to `MAXCAND=600`) candidates, in coarse-score order.
///
/// Embedded callers pass `max_cand` ≤ 15, so this is
/// [`PASS1_LIMIT_DEFAULT`] for them exactly as before; only host
/// research configs (`max_cand=60`) actually widen.
pub(super) fn pass1_limit_for(max_cand: usize) -> usize {
    pass1_limit().max(max_cand)
}

pub(super) fn pass1_limit() -> usize {
    #[cfg(feature = "std")]
    {
        if let Ok(s) = std::env::var("MFSK_PASS1_LIMIT")
            && let Ok(v) = s.parse::<usize>()
        {
            return v;
        }
    }
    PASS1_LIMIT_DEFAULT
}

/// One Pass-2 output: the original candidate, its 79×8 Costas-only
/// spectrum (filled in stage 3 with the data-symbol DFT), and its
/// `sync_quality` score for ranking.
pub type RefinedCandidate = (SyncCandidate, Box<[[Cmplx<f32>; 8]; 79]>, u32);

/// Per-candidate Costas-block-0 DFT + sync_quality_block0 re-rank.
/// Keeps the top `max_cand` by Pass-2 score; **the cs spectrum is
/// retained** (block 0 only at this point) and stage 3 fills the
/// remaining 72 symbols via [`SymMask::NotBlock0`].
///
/// Cost: 7 sync symbols × 8 tones = 56 DFT per candidate vs
/// `SyncOnly`'s 168 — 1/3 the work. On Core2 ~13 ms/cand with the
/// asm dot product. PASS1=75 → Pass 2 ≈ 1.0 s.
///
/// The retained `q` is the **block-0** score (range 0..=7, expected
/// ~6-7 for real signals, ~0.875 for noise). Stage 3 recomputes the
/// full 21-symbol `sync_quality` after filling blocks 1, 2 and uses
/// that for its `q > 6` gate; the per-cand sort here is just for
/// truncating to `max_cand`.
pub(super) fn refine_candidates<S: AudioSample>(
    audio: &[S],
    cands: Vec<SyncCandidate>,
    max_cand: usize,
    fft_cache: Option<&[Complex<f32>]>,
) -> Vec<RefinedCandidate> {
    refine_candidates_with(cands, max_cand, |c| {
        symbol_spectra_direct(audio, c.freq_hz, c.dt_sec, SymMask::SyncBlock0, fft_cache)
    })
}

/// Variant of [`refine_candidates`] that builds its per-candidate cs
/// via [`fill_symbol_spectra_goertzel`] (zero scratch) instead of the
/// dispatcher `symbol_spectra_direct` uses.
///
/// Public as of v0.6 (#49 cat C): used by the embedded
/// `embedded-shared::dual_core` worker.
#[cfg(feature = "old-s3-flow")]
pub fn refine_candidates_into<S: AudioSample>(
    audio: &[S],
    cands: Vec<SyncCandidate>,
    max_cand: usize,
) -> Vec<RefinedCandidate> {
    refine_candidates_into_at(audio, Ft8Rate::Hz12000, cands, max_cand)
}

/// [`refine_candidates_into`] on audio at `rate` ([`Ft8Rate`]).
#[cfg(feature = "old-s3-flow")]
pub fn refine_candidates_into_at<S: AudioSample>(
    audio: &[S],
    rate: Ft8Rate,
    cands: Vec<SyncCandidate>,
    max_cand: usize,
) -> Vec<RefinedCandidate> {
    use super::super::params::NN;
    use super::fill_symbol_spectra::fill_symbol_spectra_goertzel_at;
    // NB (Gemini PR #103 MEDIUM): one cs Box per cand-iter = one 5 KB
    // heap alloc per pass1 candidate (up to 30/slot on embedded).
    // Total transient PSRAM use is ~150 KB, not catastrophic, but the
    // alloc churn fragments the TLSF allocator in long-running
    // sessions. Reusing a single Box across the closure invocations
    // needs `refine_candidates_with` to expose a scratch parameter —
    // the heap is no longer the bottleneck so the win is marginal vs
    // the API churn.
    refine_candidates_with(cands, max_cand, |c| {
        let mut cs: alloc::boxed::Box<[[Cmplx<f32>; 8]; NN]> =
            alloc::vec![[Cmplx::<f32>::default(); 8]; NN]
                .try_into()
                .unwrap();
        fill_symbol_spectra_goertzel_at(
            &mut cs,
            audio,
            rate,
            c.freq_hz,
            c.dt_sec,
            SymMask::SyncBlock0,
        );
        cs
    })
}

fn refine_candidates_with<F>(
    cands: Vec<SyncCandidate>,
    max_cand: usize,
    mut cs_for: F,
) -> Vec<RefinedCandidate>
where
    F: FnMut(&SyncCandidate) -> Box<[[Cmplx<f32>; 8]; 79]>,
{
    select_top_by_q(cands, max_cand, |c| {
        let cs = cs_for(c);
        let q = sync_quality_block0(&cs);
        (cs, q)
    })
}

/// The `max_cand` candidates of highest block-0 `q`, each with the payload `payload_for` made for it, best
/// first. Common body of [`refine_candidates_with`] (payload: the spectrum) and `refine_candidates_lean`
/// (payload: nothing).
fn select_top_by_q<T, F>(
    cands: Vec<SyncCandidate>,
    max_cand: usize,
    mut payload_for: F,
) -> Vec<(SyncCandidate, T, u32)>
where
    F: FnMut(&SyncCandidate) -> (T, u32),
{
    use alloc::collections::BinaryHeap;
    use core::cmp::{Ordering, Reverse};

    // Min-heap on q so the smallest survivor is at the top — replace
    // it whenever a stronger candidate arrives. Bounds the live heap
    // footprint at `max_cand` payloads regardless of PASS1_LIMIT,
    // which is the heap-fragmentation fix Task #2 was opened for.
    //
    // The heap stores (q, cand_idx, payload); cand_idx breaks ties
    // deterministically (insertion order) so the truncation result is
    // reproducible across runs. The heap's layout, and so the order in
    // which equal-`q` survivors come out, depends on `Slot`'s `Ord`
    // (q, idx) and on the push/pop sequence only: not on the payload.
    struct Slot<T> {
        q: u32,
        idx: u32,
        cand: SyncCandidate,
        payload: T,
    }
    impl<T> PartialEq for Slot<T> {
        fn eq(&self, other: &Self) -> bool {
            self.q == other.q && self.idx == other.idx
        }
    }
    impl<T> Eq for Slot<T> {}
    impl<T> Ord for Slot<T> {
        fn cmp(&self, other: &Self) -> Ordering {
            self.q.cmp(&other.q).then_with(|| self.idx.cmp(&other.idx))
        }
    }
    impl<T> PartialOrd for Slot<T> {
        fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
            Some(self.cmp(other))
        }
    }

    let mut heap: BinaryHeap<Reverse<Slot<T>>> = BinaryHeap::with_capacity(max_cand + 1);
    for (idx, c) in cands.into_iter().enumerate() {
        let (payload, q) = payload_for(&c);
        let slot = Slot {
            q,
            idx: idx as u32,
            cand: c,
            payload,
        };
        if heap.len() < max_cand {
            heap.push(Reverse(slot));
        } else if let Some(Reverse(top)) = heap.peek()
            && slot.q > top.q
        {
            heap.pop();
            heap.push(Reverse(slot));
            // else branch: drop the payload immediately when the slot leaves scope
        }
    }
    let mut out: Vec<(SyncCandidate, T, u32)> = heap
        .into_iter()
        .map(|r| {
            let s = r.0;
            (s.cand, s.payload, s.q)
        })
        .collect();
    out.sort_by_key(|r| core::cmp::Reverse(r.2));
    out
}

/// Hard-decision sync quality on Costas **block 0 only** (symbols
/// 0..7). Cheaper variant of [`sync_quality`] for Pass 2 — checks
/// only one of the three Costas blocks. Range 0..=7.
///
/// Pub-but-doc-hidden so embedded callers (e.g. the m5stack-core2
/// PoC's manual Pass 2) can re-rank coarse_sync candidates by this
/// metric without pulling in the full `decode_block` D-pattern.
#[doc(hidden)]
pub fn sync_quality_block0<S: crate::engine::scalar::SpecScalar>(cs: &[[Cmplx<S>; 8]; 79]) -> u32
where
    S::Wide: PartialOrd,
{
    let mut count = 0u32;
    for (t, &expected) in COSTAS.iter().enumerate() {
        let sym = t; // block 0 starts at symbol 0
        let best = (0..NTONES)
            .max_by(|&a, &b| {
                let na = cs[sym][a].norm_sqr_wide();
                let nb = cs[sym][b].norm_sqr_wide();
                na.partial_cmp(&nb).unwrap_or(core::cmp::Ordering::Equal)
            })
            .unwrap_or(0);
        if best == expected {
            count += 1;
        }
    }
    count
}

// LlrT (the BP scalar type) moved to `super::types` (#420) — see its
// doc comment there for the type and its history.

/// One BP step of the staircase, with the BP its flow asked for ([`StaircaseBp`](super::types::StaircaseBp), in the
/// [`PassCtx`]): sum-product (`bpdecode174_91.f90`'s log-domain tanh-product, WSJT-X's, the faithful pipeline) or normalised
/// min-sum at [`NMS_ALPHA`] (the embedded flows). Until S1 of `docs/notes/FIXED_POINT_DECOUPLING_PLAN.md` the build chose it
/// (`fixed-point` meant min-sum for every caller).
///
/// With `std`, `MFSK_BP_KIND=nms` turns a sum-product request into min-sum, for A/B comparison only: min-sum "finds more"
/// only where its approximation lands on a CRC-passing word sum-product rejects.
///
/// Over `LlrT` rather than generic: the sum-product arm needs `f32`, and exists only where `LlrT` is `f32` (not
/// `fixed-point-llr`). That lets it use the `bp_scratch` it is handed instead of allocating its own per call (#417).
#[inline(always)]
fn bp_step_select(
    bp_scratch: &mut crate::fec::ldpc::bp::BpScratch<crate::fec::ldpc::Ldpc174_91Params, LlrT>,
    llr: &[LlrT; LDPC_N],
    max_iter: u32,
    verify: Option<fn(&[u8]) -> bool>,
    bp: super::types::StaircaseBp,
) -> Option<crate::fec::ldpc::bp::BpResult> {
    let _stage = crate::ft8::stage_timing::scope(crate::ft8::stage_timing::Stage::Bp);
    match bp {
        #[cfg(not(feature = "fixed-point-llr"))]
        super::types::StaircaseBp::SumProduct => {
            // `std::env::var` is a locked, allocating lookup: read once (up to 5 calls a candidate).
            #[cfg(feature = "std")]
            {
                static USE_NMS: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
                if *USE_NMS.get_or_init(|| std::env::var("MFSK_BP_KIND").as_deref() == Ok("nms")) {
                    return crate::fec::ldpc::bp::bp_decode_nms_with_scratch::<f32>(
                        bp_scratch, llr, None, max_iter, verify, NMS_ALPHA,
                    );
                }
            }
            crate::fec::ldpc::bp::bp_decode_generic_kind_with_scratch::<
                crate::fec::ldpc::Ldpc174_91Params,
            >(
                bp_scratch,
                llr,
                None,
                max_iter,
                verify,
                crate::fec::ldpc::bp::BpKind::SumProduct,
            )
        }
        super::types::StaircaseBp::MinSum => {
            crate::fec::ldpc::bp::bp_decode_nms_with_scratch::<LlrT>(
                bp_scratch, llr, None, max_iter, verify, NMS_ALPHA,
            )
        }
    }
}

/// Stage 3: take Pass-2 refined candidates (cand + Costas-only cs +
/// sync_quality), fill in the data-symbol spectra, run LLR + BP/OSD
/// staircase. The Costas DFT was already done in Pass 2 — we only
/// add the data-symbol DFT here.
///
/// `q_thresh` is the post-fill `sync_quality` early-reject threshold
/// (see [`DEFAULT_Q_THRESH`]).
///
/// **Pub for benchmarking only — do not depend on it.**
#[doc(hidden)]
pub fn process_candidates<S: AudioSample>(
    audio: &[S],
    cands: Vec<RefinedCandidate>,
    depth: DecodeDepth,
    q_thresh: u32,
) -> Vec<DecodeResult> {
    process_candidates_tuned(audio, cands, depth, q_thresh, DEFAULT_BP_MAX_ITER)
}

/// Variant of [`process_candidates`] that accepts a runtime
/// `bp_max_iter` (= per-LLR-variant BP iteration cap). Embedded
/// LX6 / LX7 callers tune this to trade weak-signal recall for
/// post-SlotEnd time budget.
#[doc(hidden)]
pub fn process_candidates_tuned<S: AudioSample>(
    audio: &[S],
    cands: Vec<RefinedCandidate>,
    depth: DecodeDepth,
    q_thresh: u32,
    bp_max_iter: u32,
) -> Vec<DecodeResult> {
    process_candidates_tuned_with_ap(
        audio,
        cands,
        depth,
        q_thresh,
        bp_max_iter,
        None,
        DecodeStrictness::Normal,
        None,
        None,
    )
}

/// [`process_candidates_tuned`] with a per-candidate streaming
/// callback — fires `on_result` once per accepted candidate, in
/// candidate-processing order (this loop is always sequential, no
/// `parallel`/rayon involved on the embedded path), immediately after
/// the existing `results.push(r)` site inside
/// [`process_candidates_with_ap`] — so, unlike the host's parallel
/// `par_iter()` sites, every callback delivery here is guaranteed to
/// also appear in the returned `Vec`, in the same order.
///
/// `#[cfg(not(feature = "fft-rustfft"))]`: this exists solely to back
/// [`decode_block_streaming`], which is gated the same way — see that
/// function's doc comment for why.
#[cfg(not(feature = "fft-rustfft"))]
pub(crate) fn process_candidates_tuned_streaming<S: AudioSample>(
    audio: &[S],
    cands: Vec<RefinedCandidate>,
    depth: DecodeDepth,
    q_thresh: u32,
    bp_max_iter: u32,
    on_result: &mut dyn FnMut(&DecodeResult),
) -> Vec<DecodeResult> {
    process_candidates_tuned_with_ap(
        audio,
        cands,
        depth,
        q_thresh,
        bp_max_iter,
        None,
        DecodeStrictness::Normal,
        None,
        Some(on_result),
    )
}

/// AP-aware variant of [`process_candidates_tuned`]. When
/// `ap_hint = None` and `strictness = Normal`, behaviour is bit-
/// identical to `process_candidates_tuned`. Internal helper for the
/// `decode_block_with_ap` driver and host's redirected
/// `process_candidate`.
///
/// Owns a fresh [`BpScratch`](crate::fec::ldpc::bp::BpScratch) for
/// this call. Callers that invoke this once per candidate in a loop
/// (e.g. `decode_block_multipass`) should use
/// [`process_candidates_tuned_with_ap_scratch`] instead so the
/// scratch pool is reused across iterations (issue #199).
#[allow(clippy::too_many_arguments)]
pub(super) fn process_candidates_tuned_with_ap<S: AudioSample>(
    audio: &[S],
    cands: Vec<RefinedCandidate>,
    depth: DecodeDepth,
    q_thresh: u32,
    bp_max_iter: u32,
    ap_hint: Option<&ApHint>,
    strictness: DecodeStrictness,
    fft_cache: Option<&[Complex<f32>]>,
    on_result: Option<&mut dyn FnMut(&DecodeResult)>,
) -> Vec<DecodeResult> {
    let mut bp_scratch =
        crate::fec::ldpc::bp::BpScratch::<crate::fec::ldpc::params::Ldpc174_91Params, LlrT>::new();
    process_candidates_tuned_with_ap_scratch(
        audio,
        cands,
        depth,
        q_thresh,
        bp_max_iter,
        ap_hint,
        strictness,
        fft_cache,
        &mut bp_scratch,
        on_result,
        PassCtx::FIRST,
    )
}

/// [`process_candidates_tuned_with_ap`] with a caller-owned
/// [`BpScratch`](crate::fec::ldpc::bp::BpScratch) — lets a per-candidate
/// outer loop (`decode_block_multipass`) reuse the scratch pool across
/// calls instead of paying its allocation cost on every candidate
/// (issue #199).
#[allow(clippy::too_many_arguments)]
pub(super) fn process_candidates_tuned_with_ap_scratch<S: AudioSample>(
    audio: &[S],
    cands: Vec<RefinedCandidate>,
    depth: DecodeDepth,
    q_thresh: u32,
    bp_max_iter: u32,
    ap_hint: Option<&ApHint>,
    strictness: DecodeStrictness,
    fft_cache: Option<&[Complex<f32>]>,
    bp_scratch: &mut crate::fec::ldpc::bp::BpScratch<
        crate::fec::ldpc::params::Ldpc174_91Params,
        LlrT,
    >,
    on_result: Option<&mut dyn FnMut(&DecodeResult)>,
    pass: PassCtx,
) -> Vec<DecodeResult> {
    let mut cs_scratch: alloc::boxed::Box<[[Cmplx<f32>; 8]; 79]> =
        alloc::vec![[Cmplx::<f32>::default(); 8]; 79]
            .try_into()
            .unwrap();
    process_candidates_with_ap(
        audio,
        cands.iter().map(|(c, cs, _)| (c, Some(&**cs))),
        depth,
        q_thresh,
        bp_max_iter,
        &mut cs_scratch,
        bp_scratch,
        |cs, cand, mask| {
            fill_symbol_spectra(cs, audio, cand.freq_hz, cand.dt_sec, mask, fft_cache);
        },
        ap_hint,
        strictness,
        on_result,
        pass,
    )
}

/// How the low-memory profile trades memory, SD reads and time (see [`decode_block_low_mem`]). Internal (`__internal::ft8_low_mem`) since 2026-12-01.
#[cfg_attr(not(feature = "internal-testing"), allow(dead_code))]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub struct LowMem {
    /// Bands the coarse search's spectrogram is built in: one read of the audio each.
    pub coarse_bands: usize,
    /// Candidates whose 200 Hz basebands (25.6 KB each) are built from one read of the audio and held
    /// together: the heap of stage 3 is this many times 25.6 KB, and the audio is read
    /// `ceil(max_cand / group)` times.
    pub group: usize,
    /// The fine sync's form: the boards' ([`FineMode::Plain`], the default) or the experiment's two steps toward `ft8b.f90` (#780).
    pub fine: FineMode,
}

/// The fine sync of the low-memory candidate loop: what [`decode_block_low_mem`] does between the coarse search and the LLRs. An experiment
/// (#780, `docs/notes/FT8_REPLY_TIMELINE.md` section 7.4): `ft8b.f90`'s `NP2=2812` and its stage 3 were ported on the host faithful path; whether they move the boards'
/// `decode_block_low_mem` (`old-s3-flow`, deprecated) is measured with this, the default being what the boards ship.
#[cfg_attr(not(feature = "internal-testing"), allow(dead_code))]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[non_exhaustive]
pub enum FineMode {
    /// `fine_refine_3stage` (`NP2` = the buffer's 3200, stage 3 on the old baseband with a tweaked reference) and the symbol fill without a bound.
    #[default]
    Plain,
    /// `NP2=2812` in the fine sync and in the symbol fill (a window reaching sample 2812 is zero); stage 3 as `Plain`.
    Np2,
    /// `Np2`, and stage 3 on the baseband built again at the refined frequency (a second read of the audio per refined candidate): `ft8b.f90`.
    Np2Redown,
}

#[cfg_attr(not(feature = "internal-testing"), allow(dead_code))]
impl LowMem {
    /// `coarse_bands` bands of coarse spectrogram, and basebands held `group` candidates at a time.
    pub const fn new(coarse_bands: usize, group: usize) -> Self {
        Self {
            coarse_bands,
            group,
            fine: FineMode::Plain,
        }
    }

    /// The same with the fine sync's form `fine`.
    pub const fn with_fine(mut self, fine: FineMode) -> Self {
        self.fine = fine;
        self
    }
}

impl Default for LowMem {
    fn default() -> Self {
        Self {
            coarse_bands: 4,
            group: 4,
            fine: FineMode::Plain,
        }
    }
}

/// The embedded FT8 decode for a small heap and a real QSO: [`decode_block`]'s stages with the candidate
/// path rebuilt around what a short list of candidates needs. **Not the same decodes as [`decode_block`]**,
/// and the same in every build **except** that at `Ft8Rate::Hz8000` with `fixed-point` the candidate search is `ft8_lib`'s (`Ft8Rate::coarse_ft8lib`; `sync_min` is not read there and `sync_score` is that search's integer score, 8..127 in 0.5 dB units).
///
/// - **Candidates by hard sync** ([`super::coarse_sync_gated`]): the coarse list of [`super::HARD_SYNC_POOL`]
///   is reordered by how many of the 21 Costas symbols read right in the spectrogram, and `max_cand` of
///   them go on. The coarse score alone ranks the ghosts of a strong signal above weaker real ones, so a
///   short list by score misses real signals (`qso3_busy.wav`: first 30 by score, 9 real; by hard sync, 21).
///   A deliberate divergence from WSJT-X (`spec_hard_sync` in `coarse_sync.rs`).
/// - **Each candidate's 200 Hz baseband** (`cd0_fir`): the candidate is mixed to DC and decimated by a 3:1,
///   4:1, 5:1 FIR cascade (the slot's `ft8_downsample.f90` baseband, without its 192 000-point FFT), built
///   sample by sample from the audio as it is read. Everything after runs on it, and not on the audio:
///   - **frequency and DT refined**, `ft8b.f90`'s stages A-C ([`crate::ft8::refine_fine::fine_refine_3stage`]),
///     and the baseband moved to the refined frequency, before the BP stage reads the symbols
///     (`decode_block` decodes from the coarse 3.125 Hz / 80 ms grid);
///   - **the tone spectra**, one 32-point DFT per symbol, in place of `decode_block`'s 632 Goertzel DFTs of
///     1920 samples per candidate (2.3x faster at better recall: 30 candidates, with OSD, host, `qso3_busy`
///     92 ms against 211 ms; the 22 recordings 282 of 402 against 270), band-limited as `ft8b`'s `cd0` is.
/// - **The spectrogram a band at a time** (`coarse_bands` bands, [`super::coarse_sync_banded`]'s scheme):
///   built for one band and dropped before the next, so its memory is `1 / coarse_bands` of the carrier
///   range's (plus 14 bins) at the price of the frame FFTs running once per band.
/// - **No spectrum kept per candidate**, and the basebands held a group at a time (`LowMem::group`): the
///   heap of stage 3 is the group's basebands, whatever `max_cand` is (`decode_block` holds
///   `5 056 B x max_cand` from Pass 2 to stage 3).
///
/// The audio comes from a [`PcmSource`](crate::engine::source::PcmSource) (a slot in memory is
/// [`SliceSource`](crate::engine::source::SliceSource)): the form the radio needs, where the slot is on the SD card
/// and is never held. The reads are all forward sweeps of the source: one for the `old-s3-flow` build's gain,
/// one per coarse band, one per group of candidates (`LowMem::group`); nothing else touches the audio, because
/// the candidates are refined (`ft8b.f90`'s stages A-C, [`fine_refine_3stage`]) and decoded from their 200 Hz
/// basebands (`hosttest/embedded-host/tests/embedded_budget.rs` pins the count and the bytes).
///
/// `search` is what is looked for (`GatedSearch::new(freq_min, freq_max, sync_min, max_cand)`: `keep` is the number of
/// candidates decoded), `mem` how it is held (`LowMem`): the first changes what is found, the second only memory, SD reads
/// and time. **Only `search`'s band, `sync_min` (not at `Hz8000` with `fixed-point`) and `keep` are read**: `lag_s` and `fill` are for a spectrogram you
/// already hold ([`coarse_sync_gated_spec`](super::coarse_sync_gated_spec)); set here they are ignored.
///
/// `LowMem::coarse_bands` changes memory and time only: the decodes are the same for any number of bands.
///
/// `rate` is the audio's ([`Ft8Rate`]): `Hz8000` reads a radio's 8 kHz as it is, with no resample to 12 kHz in front
/// (a divergence from WSJT-X, which is 12 kHz only; in the `old-s3-flow` build it runs on the 2560-point 16-bit plan, with the Hann coarse frame of `Ft8Rate::coarse_hann_2t`).
///
/// [`fine_refine_3stage`]: crate::ft8::refine_fine::fine_refine_3stage
#[cfg_attr(not(feature = "internal-testing"), allow(dead_code))]
pub fn decode_block_low_mem<A: crate::engine::source::PcmSource>(
    src: &mut A,
    rate: Ft8Rate,
    search: &GatedSearch,
    depth: DecodeDepth,
    mem: LowMem,
) -> Vec<DecodeResult> {
    use super::cd0_fir::{Cd0Filters, build_group};

    let gated = coarse_sync_gated(src, rate, search, mem.coarse_bands);
    let filters = Cd0Filters::new(rate);
    decode_from_basebands(
        &gated,
        &filters,
        mem.group,
        depth,
        DEFAULT_BP_MAX_ITER,
        mem.fine,
        |freqs| build_group(&filters, src, freqs),
    )
}

/// The candidate loop of the low-memory decoders: `gated`'s candidates in groups of `group`, each group's
/// 200 Hz basebands from `build` (given the tone-0 frequencies), refined (`ft8b.f90`'s stages A-C), then
/// decoded from the basebands. Where the basebands come from is the only thing that differs between the
/// audio-reading decoder ([`decode_block_low_mem`]) and the one that keeps the whole band as a baseband
/// (`band_bb`), so both are this loop.
pub(super) fn decode_from_basebands<B>(
    gated: &[(SyncCandidate, u8)],
    filters: &super::cd0_fir::Cd0Filters,
    group: usize,
    depth: DecodeDepth,
    bp_max_iter: u32,
    fine: FineMode,
    mut build: B,
) -> Vec<DecodeResult>
where
    B: FnMut(&[f32]) -> Vec<super::cd0_fir::Cd0>,
{
    use super::cd0_fir::fill_from_cd0;
    use crate::ft8::refine_fine::{
        NP2_WSJTX, fine_refine_3stage, fine_refine_3stage_np2, fine_refine_3stage_redownsample,
    };

    let mut bp_scratch =
        crate::fec::ldpc::bp::BpScratch::<crate::fec::ldpc::params::Ldpc174_91Params, LlrT>::new();
    let mut cs_scratch: alloc::boxed::Box<[[Cmplx<f32>; 8]; 79]> =
        alloc::vec![[Cmplx::<f32>::default(); 8]; 79]
            .try_into()
            .unwrap();
    let mut out: Vec<DecodeResult> = Vec::new();
    for group in gated.chunks(group.max(1)) {
        let freqs: Vec<f32> = group.iter().map(|c| c.0.freq_hz).collect();
        let mut basebands = build(&freqs);
        // ft8b's stages A-C on each baseband: dt to the 200 Hz sample, frequency to 0.5 Hz; the baseband is
        // then moved to the refined frequency, as a mixer there would have made it
        let mut refined: Vec<SyncCandidate> = Vec::with_capacity(group.len());
        for ((cand, _), cd0) in group.iter().zip(basebands.iter_mut()) {
            let r = match fine {
                FineMode::Plain => fine_refine_3stage(&cd0.cd0, cand.dt_sec),
                FineMode::Np2 => fine_refine_3stage_np2(&cd0.cd0, cand.dt_sec),
                FineMode::Np2Redown => {
                    // stage 3 on the baseband built again at the refined frequency, which then is the one decoded from
                    let mut rebuilt: Option<super::cd0_fir::Cd0> = None;
                    let r = fine_refine_3stage_redownsample(&cd0.cd0, cand.dt_sec, |delf| {
                        let b = build(&[cand.freq_hz + delf])
                            .into_iter()
                            .next()
                            .expect("one baseband");
                        let v = b.cd0.clone();
                        rebuilt = Some(b);
                        v
                    });
                    if let Some(b) = rebuilt {
                        *cd0 = b;
                        refined.push(SyncCandidate {
                            freq_hz: cand.freq_hz + r.delf_hz,
                            dt_sec: r.dt_sec,
                            score: cand.score,
                        });
                        continue;
                    }
                    r
                }
            };
            cd0.shift_freq(r.delf_hz);
            refined.push(SyncCandidate {
                freq_hz: cand.freq_hz + r.delf_hz,
                dt_sec: r.dt_sec,
                score: cand.score,
            });
        }
        let found = process_candidates_with_ap(
            &[0i16; 0][..],
            refined.iter().map(|c| (c, None)),
            depth,
            DEFAULT_Q_THRESH,
            bp_max_iter,
            &mut cs_scratch,
            &mut bp_scratch,
            |cs, cand, mask| {
                // the baseband of this candidate: the group is small, so look it up
                if let Some(i) = refined
                    .iter()
                    .position(|c| c.freq_hz == cand.freq_hz && c.dt_sec == cand.dt_sec)
                {
                    fill_from_cd0(
                        filters,
                        cs,
                        &basebands[i],
                        cand.dt_sec,
                        mask,
                        (fine != FineMode::Plain).then_some(i64::from(NP2_WSJTX)),
                    );
                }
            },
            None,
            DecodeStrictness::Normal,
            None,
            PassCtx::FIRST,
        );
        // one row per message across the groups, the first found
        for r in found {
            if !out.iter().any(|o| o.message77() == r.message77()) {
                out.push(r);
            }
        }
    }
    out
}

/// Variant of [`process_candidates`] used by embedded fixed-point
/// callers.
///
/// **Pub for benchmarking + manually-staged callers** (e.g.
/// m5stack-core2 main.rs which logs per-stage wall-clock).
#[cfg(feature = "old-s3-flow")]
#[doc(hidden)]
pub fn process_candidates_into<S: AudioSample>(
    audio: &[S],
    cands: Vec<RefinedCandidate>,
    depth: DecodeDepth,
    q_thresh: u32,
) -> Vec<DecodeResult> {
    process_candidates_into_tuned(audio, cands, depth, q_thresh, DEFAULT_BP_MAX_ITER)
}

/// Variant of [`process_candidates_into`] that accepts a runtime
/// `bp_max_iter`. Same role as [`process_candidates_tuned`] but for
/// the embedded fixed-point path.
#[cfg(feature = "old-s3-flow")]
#[doc(hidden)]
pub fn process_candidates_into_tuned<S: AudioSample>(
    audio: &[S],
    cands: Vec<RefinedCandidate>,
    depth: DecodeDepth,
    q_thresh: u32,
    bp_max_iter: u32,
) -> Vec<DecodeResult> {
    let mut cs_scratch: alloc::boxed::Box<[[Cmplx<f32>; 8]; 79]> =
        alloc::vec![[Cmplx::<f32>::default(); 8]; 79]
            .try_into()
            .unwrap();
    process_candidates_into_with_cs_scratch_tuned(
        audio,
        cands,
        depth,
        q_thresh,
        bp_max_iter,
        &mut cs_scratch,
    )
}

/// Variant of [`process_candidates_into`] that also accepts a
/// caller-provided per-symbol-spectra scratch (`cs_scratch`, 5 KB =
/// `[[Cmplx<f32>; 8]; 79]`). Each candidate's PSRAM-resident `cs Box`
/// is copied into this scratch before LLR / BP run on it, then
/// dropped — letting the BP / LLR hot loops read `cs` from internal
/// DRAM (~5–10× faster than PSRAM on Xtensa LX6/LX7). Provide a
/// `static mut` array in `.bss` for max win.
///
/// Public as of v0.6 (#49 cat C): used by the embedded
/// `embedded-shared::dual_core::stage3_split` worker.
///
/// `#[doc(hidden)]`: embedded-internal scratch-reuse API, not part of
/// the supported host decode surface (issue #203) — stays `pub`
/// rather than `pub(crate)` because `embedded-poc` depends on this
/// crate as an external path dependency, not a workspace member.
#[doc(hidden)]
#[cfg(feature = "old-s3-flow")]
pub fn process_candidates_into_with_cs_scratch<S: AudioSample>(
    audio: &[S],
    cands: Vec<RefinedCandidate>,
    depth: DecodeDepth,
    q_thresh: u32,
    cs_scratch: &mut [[Cmplx<f32>; 8]; 79],
) -> Vec<DecodeResult> {
    process_candidates_into_with_cs_scratch_tuned(
        audio,
        cands,
        depth,
        q_thresh,
        DEFAULT_BP_MAX_ITER,
        cs_scratch,
    )
}

/// Variant of [`process_candidates_into_with_cs_scratch`] that accepts
/// a runtime `bp_max_iter`. This is the entry point used by the
/// embedded `dual_core::stage3_split` worker so LX6 / LX7 binaries
/// can dial the BP cap without rebuilding `mfsk-core`.
///
/// Public as of v0.6 (#49 cat C).
///
/// `#[doc(hidden)]`: see [`process_candidates_into_with_cs_scratch`]
/// (issue #203) — stays `pub` since `embedded-shared::dual_core` (an
/// external path dependency) calls this directly.
#[doc(hidden)]
#[cfg(feature = "old-s3-flow")]
pub fn process_candidates_into_with_cs_scratch_tuned<S: AudioSample>(
    audio: &[S],
    cands: Vec<RefinedCandidate>,
    depth: DecodeDepth,
    q_thresh: u32,
    bp_max_iter: u32,
    cs_scratch: &mut [[Cmplx<f32>; 8]; 79],
) -> Vec<DecodeResult> {
    let mut bp_scratch =
        crate::fec::ldpc::bp::BpScratch::<crate::fec::ldpc::params::Ldpc174_91Params, LlrT>::new();
    process_candidates_with_ap(
        audio,
        cands.iter().map(|(c, cs, _)| (c, Some(&**cs))),
        depth,
        q_thresh,
        bp_max_iter,
        cs_scratch,
        &mut bp_scratch,
        |cs, cand, mask| {
            // Host fft-rustfft: cd0-based 32-pt FFT cs builder (=
            // ft8b.f90:155-162). WSJT-X-faithful; out-of-band signals
            // suppressed by the downsample's edge-tapered filter.
            #[cfg(feature = "fft-rustfft")]
            {
                // fft_cache=None here because process_candidates_into_tuned
                // is the embedded entry, not the slot-cache pipeline.
                fill_symbol_spectra(cs, audio, cand.freq_hz, cand.dt_sec, mask, None);
            }
            // Embedded (no fft-rustfft): f32 Goertzel recursion with
            // sample-outer / tone-inner loop ordering so the 8 per-tone
            // dependent chains run independently through the Xtensa
            // FPU pipeline (see `fill_symbol_spectra_goertzel` doc).
            // Zero scratch needed.
            #[cfg(not(feature = "fft-rustfft"))]
            fill_symbol_spectra_goertzel(cs, audio, cand.freq_hz, cand.dt_sec, mask);
        },
        None,
        DecodeStrictness::Normal,
        None,
        PassCtx::FIRST,
    )
}

/// Caller-provided **fill closure** variant of
/// `process_candidates_into_with_cs_scratch_tuned`. The closure
/// builds the per-candidate per-mask `cs_scratch` entries instead of
/// the default `fill_symbol_spectra` path. Used by host research /
/// regression tests to compare alternative pass-2 fill algorithms.
///
/// The closure signature is
/// `FnMut(&mut [[Cmplx<f32>; 8]; 79], &SyncCandidate, SymMask)` —
/// fill only the cells matching `mask` (block-0 sync, block-1/2 sync,
/// data symbols) using the caller's preferred algorithm.
///
/// `#[doc(hidden)]`: see [`process_candidates_into_with_cs_scratch`]
/// (issue #203).
#[doc(hidden)]
#[allow(clippy::too_many_arguments)]
pub fn process_candidates_into_with_cs_scratch_tuned_with_fill<S, F>(
    audio: &[S],
    cands: Vec<RefinedCandidate>,
    depth: DecodeDepth,
    q_thresh: u32,
    bp_max_iter: u32,
    cs_scratch: &mut [[Cmplx<f32>; 8]; 79],
    fill: F,
) -> Vec<DecodeResult>
where
    S: AudioSample,
    F: FnMut(&mut [[Cmplx<f32>; 8]; 79], &SyncCandidate, SymMask),
{
    let mut bp_scratch =
        crate::fec::ldpc::bp::BpScratch::<crate::fec::ldpc::params::Ldpc174_91Params, LlrT>::new();
    process_candidates_with_ap(
        audio,
        cands.iter().map(|(c, cs, _)| (c, Some(&**cs))),
        depth,
        q_thresh,
        bp_max_iter,
        cs_scratch,
        &mut bp_scratch,
        fill,
        None,
        DecodeStrictness::Normal,
        None,
        PassCtx::FIRST,
    )
}

/// The belief-propagation scratch of FT8's staircase at this build's LLR scalar (`Q11i16` with `fixed-point`, `f32` otherwise): what a caller that owns its scratch
/// hands to [`process_candidate_with_scratch`]. About 12 KB; one per worker, made once.
#[doc(hidden)]
pub type Ft8BpScratch =
    crate::fec::ldpc::bp::BpScratch<crate::fec::ldpc::params::Ldpc174_91Params, LlrT>;

/// One candidate through the staircase over **the caller's memory**: `cs_scratch` is the staging block of 79 x 8 spectra (internal DRAM on the boards), `bp_scratch` the
/// BP scratch, and `fill` makes the block's symbols by [`SymMask`] (`SyncBlock0`, then `SyncBlocks12`, then `DataOnly`, as `process_candidates_into_with_cs_scratch_tuned_with_fill`
/// calls it). The staging block and the BP scratch are the caller's and are not remade. **It is not allocation-free** (measured 2026-11-27, host, 30 candidates, noise only): the LLR step makes
/// three small buffers per attempt (696, 64 and 32 bytes, `compute_llr_generic_metric` / `fill_bmet_for_nsym`: under the board's 2 KB internal-DRAM threshold, freed at once), and in a build
/// with `fft-rustfft` (the host) a candidate that does not decode also runs the blind-CQ AP pass (`PassCtx::FIRST` has `ap: true`), which makes a BP scratch of its own; the board's build has no
/// such pass. With OSD on, the OSD fallback makes a scratch of its own as well. `known` are decodes to reject duplicates of.
/// Defaults of the board's driver: `DecodeStrictness::Normal`, no AP, the first pass.
#[doc(hidden)]
#[allow(clippy::too_many_arguments)]
pub fn process_candidate_with_scratch<F>(
    cs_scratch: &mut [[Cmplx<f32>; 8]; 79],
    bp_scratch: &mut Ft8BpScratch,
    cand: &SyncCandidate,
    fill: F,
    depth: DecodeDepth,
    q_thresh: u32,
    bp_max_iter: u32,
    known: &[DecodeResult],
) -> Option<DecodeResult>
where
    F: FnMut(&mut [[Cmplx<f32>; 8]; 79], &SyncCandidate, SymMask),
{
    process_candidate_with_scratch_ctx(
        cs_scratch,
        bp_scratch,
        cand,
        fill,
        depth,
        q_thresh,
        bp_max_iter,
        known,
        PassCtx::FIRST,
    )
}

/// [`process_candidate_with_scratch`] with the pass context the caller chooses (the cells flow: `skip_d` under its score floor).
#[allow(clippy::too_many_arguments)]
pub(in crate::ft8) fn process_candidate_with_scratch_ctx<F>(
    cs_scratch: &mut [[Cmplx<f32>; 8]; 79],
    bp_scratch: &mut Ft8BpScratch,
    cand: &SyncCandidate,
    mut fill: F,
    depth: DecodeDepth,
    q_thresh: u32,
    bp_max_iter: u32,
    known: &[DecodeResult],
    pass: PassCtx,
) -> Option<DecodeResult>
where
    F: FnMut(&mut [[Cmplx<f32>; 8]; 79], &SyncCandidate, SymMask),
{
    process_candidate_staged(
        cs_scratch,
        bp_scratch,
        cand,
        None,
        &mut fill,
        depth,
        q_thresh,
        bp_max_iter,
        known,
        None,
        DecodeStrictness::Normal,
        pass,
    )
}

/// One candidate of [`process_candidates_with_ap`]: stage its block into `cs_scratch` (the caller's memory: internal DRAM on the boards), the
/// sync-quality gate on the sync symbols, the data symbols for the survivors, then the staircase. `block0` is the block-0 spectrum kept by the refine
/// (`None`: the low-pass profile, block 0 is made again by `fill`). The loop body of `process_candidates_with_ap`, moved here unchanged so that a
/// caller that owns its scratch (`process_candidate_with_scratch`, the cells flow) can run one candidate without a `Vec` of candidates or a scratch of its own
/// allocated per call.
#[allow(clippy::too_many_arguments)]
fn process_candidate_staged<F>(
    cs_scratch: &mut [[Cmplx<f32>; 8]; 79],
    bp_scratch: &mut crate::fec::ldpc::bp::BpScratch<
        crate::fec::ldpc::params::Ldpc174_91Params,
        LlrT,
    >,
    cand: &SyncCandidate,
    block0: Option<&[[Cmplx<f32>; 8]; 79]>,
    fill: &mut F,
    depth: DecodeDepth,
    q_thresh: u32,
    bp_max_iter: u32,
    known: &[DecodeResult],
    ap_hint: Option<&ApHint>,
    strictness: DecodeStrictness,
    pass: PassCtx,
) -> Option<DecodeResult>
where
    F: FnMut(&mut [[Cmplx<f32>; 8]; 79], &SyncCandidate, SymMask),
{
    // Stage cs into the caller's scratch (typically internal DRAM
    // on Xtensa) so the LLR / BP / sync_quality hot loops below
    // read from fast memory. Cost: ~60 µs (5 KB at ~80 MB/s OCT
    // PSRAM read on S3) vs many-hundred-µs gains in BP iter loop.
    // Slice-borrow form (PR #118 round-2): caller keeps ownership
    // of `cs_box`, enabling auto-AP to reuse the same refined
    // candidates across multiple callsigns without per-candidate
    // Box reallocation.
    match block0 {
        Some(cs) => *cs_scratch = *cs,
        // Pass 2 kept only the candidate (the low-memory profile): block 0 is computed again, by
        // the same fill it was computed with, so the spectrum below is the same to the bit. The
        // other 72 symbols are filled by the two calls that follow, so nothing of the previous
        // candidate survives in the scratch.
        None => fill(cs_scratch, cand, SymMask::SyncBlock0),
    }
    // Two-step fill: sync blocks first, gate by full sync_quality,
    // then fill data symbols only for survivors. Saves the 58 ×
    // 8 = 464 data-symbol DFTs on every candidate that fails the
    // q gate (typically half of `max_cand`). `SyncBlocks12`
    // (instead of `SyncOnly`) skips re-filling block 0 — Pass 2
    // already populated it on `SyncBlock0`, and that data
    // survives in `cs_scratch` here. Saves an additional
    // 56 DFTs / candidate.
    fill(cs_scratch, cand, SymMask::SyncBlocks12);
    let q = sync_quality(cs_scratch);
    if q <= q_thresh.max(pass.nsync_floor()) {
        #[cfg(feature = "std")]
        TRACE_NSYNC_FAIL.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
        return None;
    }
    #[cfg(feature = "std")]
    TRACE_NSYNC_PASS.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
    fill(cs_scratch, cand, SymMask::DataOnly);
    process_one_candidate_inner(
        cs_scratch,
        cand,
        cand.dt_sec,
        q,
        depth,
        bp_max_iter,
        bp_scratch,
        known,
        ap_hint,
        strictness,
        0.0,
        &DefaultPolicy,
        pass,
        crate::engine::pipeline::QsoFreq::Unknown,
    )
}

/// Common body of `process_candidates` / `process_candidates_into`
/// / `process_candidates_into_with_cs_scratch` — the BP staircase
/// logic is identical between them; only the per-candidate
/// `fill_symbol_spectra(_into)` call differs (heap-allocated basis vs
/// caller-provided). `cs_scratch` is the per-symbol-spectra working
/// buffer that hot loops (BP / LLR / sync_quality) read from — see
/// [`process_candidates_into_with_cs_scratch`] for the rationale.
/// Per-candidate driver — dt is already parabolically refined by
/// coarse_sync. AP-aware: pass `ap_hint = None` for the legacy
/// non-AP behaviour (bit-identical to the pre-0.6.1 shape).
#[allow(clippy::too_many_arguments)]
fn process_candidates_with_ap<'a, S: AudioSample, F>(
    _audio: &[S],
    cands: impl IntoIterator<Item = (&'a SyncCandidate, Option<&'a [[Cmplx<f32>; 8]; 79]>)>,
    depth: DecodeDepth,
    q_thresh: u32,
    bp_max_iter: u32,
    cs_scratch: &mut [[Cmplx<f32>; 8]; 79],
    bp_scratch: &mut crate::fec::ldpc::bp::BpScratch<
        crate::fec::ldpc::params::Ldpc174_91Params,
        LlrT,
    >,
    mut fill: F,
    ap_hint: Option<&ApHint>,
    strictness: DecodeStrictness,
    mut on_result: Option<&mut dyn FnMut(&DecodeResult)>,
    pass: PassCtx,
) -> Vec<DecodeResult>
where
    F: FnMut(&mut [[Cmplx<f32>; 8]; 79], &SyncCandidate, SymMask),
{
    // dt is already parabolically refined by coarse_sync; no grid here.

    let mut results: Vec<DecodeResult> = Vec::new();
    // BP scratch pool — caller-owned (issue #199) so it can be reused
    // not just across this call's `cands` × all 5 BP calls per
    // candidate, but also across an outer per-candidate loop like
    // `decode_block_multipass`'s (which calls
    // `process_candidates_tuned_with_ap_scratch` once per candidate
    // with a 1-element cand list — see that function's caller for the
    // scratch's actual lifetime). Eliminates the ~12 KB-per-BP-call
    // `tlsf_malloc` traffic that dominated stage-3 non-DFT cost on
    // Core2 (~50–100 ms / qso). See `mfsk_core::fec::ldpc::bp::BpScratch`.
    for (cand, block0) in cands {
        if let Some(r) = process_candidate_staged(
            cs_scratch,
            bp_scratch,
            cand,
            block0,
            &mut fill,
            depth,
            q_thresh,
            bp_max_iter,
            &results,
            ap_hint,
            strictness,
            pass,
        ) {
            if let Some(cb) = on_result.as_mut() {
                cb(&r);
            }
            results.push(r);
        }
    }

    results
}

// WSJT-X-faithful nharderrors gate (ft8b.f90:422), formerly a flat
// `WSJTX_NHARDERRORS_MAX = 36` constant — now
// `DecodeStrictness::ft8_nharderrors_max` (issue #221, strictness-wiring
// follow-up to #220), consumed directly at each of the four BP-acceptance
// call sites below and at `osd_strategy::try_fallback`'s OSD gate.
// `Normal` still returns the same 36.

// The blind-CQ AP pass (Step 4 "Pass 12", issue #190) runs on every
// candidate that reached the ladder, as `ft8b.f90` runs iaptype 1 on every
// candidate past its own `nsync > syncmin` bail-out. Until #721 it also
// needed `nsync >= 12` (`BLIND_CQ_MIN_NSYNC`), a cost gate measured on
// `qso3_busy.wav` (188 -> 34 candidates through the pass) at a time when
// the AP OSD was a raw order-2 search that passed the CRC on 22 % of noise
// draws (#456). That gate has no upstream counterpart and cost real
// decodes: `jt9` makes `CQ DO6AZ JO50` (websdr_test5, nsync 9, OSD at 26
// hard errors) and `CQ IZ8IQO JM89` (websdr_test2, nsync 14 there, 11 here
// before the lag-grid fix) by exactly this pass. Without it, on ft8_lib's
// 22 recordings: +1 of `jt9`'s decodes, ~+10 % decode time; the labelled
// busy and dense corpora (7000 signals, 200 noise-only files): no new
// false decode.
//
// **FT4/FST4 analog**: they push the same `ApHint::new().with_call1("CQ")`
// hypothesis onto their own AP list unconditionally, gated on
// `osd_escalation_gates`' attempt threshold. `msg::pipeline_ap::ap_passes`'
// `pass 7` (CQ + DX call) is *not* the analog: it needs the correspondent's
// callsign, which makes it upstream's iaptype 2/3; nothing else corresponds
// to iaptype 1, so a blind FT4/FST4 decode ran no AP at all, which was worth
// 1.1 dB of AWGN sensitivity on FT4 (`docs/historical/FT4_BENCHMARK_LOG.md`
// §48). Review all three when adjusting any (issue #285, split from #192).

/// FT8 applies its codec verdict by default — see
/// `FrameDecodable::MESSAGE_FILTER_DEFAULT` for the measurement that
/// says so. Named rather than repeated as a literal at both sites.
const FT8_FILTERS: bool =
    <crate::ft8::Ft8 as crate::msg::decode_request::FrameDecodable>::MESSAGE_FILTER_DEFAULT;

/// FT8's message codec verdict, named through the trait rather than
/// called directly so that a protocol swapping its codec cannot leave
/// this pointing at the old one.
fn codec_is_plausible(message: &Wsjt77Fields) -> bool {
    use crate::engine::protocol::{MessageCodec, Protocol};
    <<crate::ft8::Ft8 as Protocol>::Msg as MessageCodec>::is_plausible(message)
}

/// The caller's acceptance policy applied to `message` together with
/// FT8's codec verdict — the one place the two are joined (#423: the
/// same call was written at the AP validator and the final accept).
///
/// Before either, `ft8b.f90`'s own post-CRC message filter
/// ([`wsjtx_quirky`]) — the reference drops the pass's result there, and
/// so does this, whatever the policy: a policy widens what the *codec*
/// finds plausible, it does not reinstate what the decoder itself never
/// reports.
fn policy_accepts<Pol: MessagePolicy>(policy: &Pol, message: &Wsjt77Fields, pass: PassCtx) -> bool {
    (pass.contest || !wsjtx_quirky(message))
        && policy.accepts(codec_is_plausible(message), FT8_FILTERS, message)
}

/// The message of `msg77` if [`policy_accepts`] takes it, for a policy that cannot reject ([`MessagePolicy::CAN_REJECT`]
/// `false`: [`DefaultPolicy`], the codec's verdict as `FT8_FILTERS` says, the cells flows'): the same verdict read from the
/// stack-only [`Fields77Lite`], so nothing renders text (`docs/notes/ICAP_FIT.md`). `None` where [`unpack77_fields`] is
/// `None` or the verdict refuses. The lite form's calls, pieces and verdict are the fields' (`msg::wsjt77`'s
/// `lite_is_unpack77_fields`), and the codec's verdict is `Wsjt77Fields::is_plausible` (`Wsjt77Message`'s
/// `MessageCodec::is_plausible`).
fn lite_accepted(msg77: &[u8], pass: PassCtx) -> Option<Fields77Lite> {
    let m = unpack77_lite(msg77)?;
    ((pass.contest || !quirky_pieces(m.standard_pieces())) && (!FT8_FILTERS || m.is_plausible()))
        .then_some(m)
}

/// Whether the hypothesis' locked callsigns come back out of the callsign fields (the AP validator).
#[cfg(feature = "fft-rustfft")]
fn holds_calls<'a, I: Iterator<Item = &'a str>>(
    calls: impl Fn() -> I,
    ap_cfg: &crate::msg::ap::ApHint,
) -> bool {
    // A hashed or `/R` call is locked by its bits and does not read back as typed (`<...>`), so it is not checked here
    // (a caller's `<CALL>` is checked by its bits, `ApHint::hashed_calls_hold`).
    let holds = |slot: usize, want: &Option<alloc::string::String>| match want {
        Some(w) if ap_cfg.packed[slot].is_none() && !w.trim_start().starts_with('<') => {
            calls().any(|c| c.eq_ignore_ascii_case(w))
        }
        _ => true,
    };
    holds(0, &ap_cfg.call1) && holds(1, &ap_cfg.call2)
}

/// `ft8b.f90` v3.0.0, right after `unpack77`:
///
/// ```fortran
/// if(.not.unpk77_success .or. index(msg37,'/R').gt.0 .or.  &
///      msg37(1:4).eq.'TU; ') then
///    if(i3.ge.1 .and. i3.le.3 .and. ncontest.eq.0) cycle
/// endif
/// ```
///
/// i.e. with no contest active, a standard (`i3` 1/2) or RTTY Roundup
/// (`i3` 3) message carrying `/R` or starting `TU; ` is dropped and the
/// pass moves on. The two range checks that precede it upstream
/// (`i3 > 5`, `i3=0 & n3 > 6`, `i3=0 & n3=2`) are already what
/// [`unpack77_fields`] refuses; an unpack failure is refused there too.
/// Judged on the text, as upstream does, because `/R` can sit on either
/// callsign: read from the pieces `Display` writes
/// ([`Wsjt77Fields::standard_pieces`]), byte by byte, without rendering it.
pub(crate) fn wsjtx_quirky(message: &Wsjt77Fields) -> bool {
    quirky_pieces(message.standard_pieces())
}

/// [`wsjtx_quirky`] on the pieces, whoever made them.
fn quirky_pieces(pieces: Option<[&str; 9]>) -> bool {
    let Some(pieces) = pieces else {
        return false;
    };
    let (mut prev, mut head, mut n, mut slash_r) = (0u8, [0u8; 4], 0usize, false);
    for b in pieces.iter().flat_map(|p| p.bytes()) {
        if n < 4 {
            head[n] = b;
        }
        n += 1;
        slash_r |= prev == b'/' && b == b'R';
        prev = b;
    }
    slash_r || (n >= 4 && head == *b"TU; ")
}

/// The f32 LLRs the OSD fallback reads (`try_fallback`): Step 1's own arrays, borrowed, or a set made for it. The made set is boxed and made in a function of its own
/// ([`prefetch_full`], [`prefetch_ad_f32`]): kept as a value in `process_one_candidate_inner` it, and the temporaries that build it, are 2.8 kB each of that function's
/// frame, a frame that is 13.3 kB on the CoreS3 (`.stack_sizes`, 2026-11-29) and sits under `try_fallback`'s on every candidate's deepest call.
#[cfg(any(feature = "fft-rustfft", feature = "osd"))]
enum Prefetched<'a> {
    #[cfg(not(feature = "fixed-point-llr"))]
    Borrowed(&'a super::super::llr::LlrSet<f32>),
    /// Never made: it holds `'a` in the build (`fixed-point-llr`) that borrows nothing.
    #[cfg(feature = "fixed-point-llr")]
    #[allow(dead_code)]
    Unused(core::marker::PhantomData<&'a ()>, core::convert::Infallible),
    // made (and boxed) for the host build's AP loop to reuse; the `fixed-point-llr` build (Core2) makes its f32 set the same way
    #[cfg(any(feature = "fft-rustfft", feature = "fixed-point-llr"))]
    Owned(alloc::boxed::Box<super::super::llr::LlrSet<f32>>),
    /// A build without `fft-rustfft` (the radios', and the host profile that measures them): the set is made, and used, inside [`osd_with_full_set`]'s own frame, **not boxed**: the heap
    /// is the radio's budget (`hosttest/embedded-host`'s method C ceiling), and the stack is only deep there for the length of that call.
    #[cfg(not(feature = "fft-rustfft"))]
    Full,
}

#[cfg(any(feature = "fft-rustfft", feature = "osd"))]
impl Prefetched<'_> {
    fn get(&self) -> &super::super::llr::LlrSet<f32> {
        match self {
            #[cfg(not(feature = "fixed-point-llr"))]
            Self::Borrowed(r) => r,
            #[cfg(feature = "fixed-point-llr")]
            Self::Unused(_, never) => match *never {},
            #[cfg(any(feature = "fft-rustfft", feature = "fixed-point-llr"))]
            Self::Owned(b) => b,
            #[cfg(not(feature = "fft-rustfft"))]
            Self::Full => unreachable!("`Full` is made inside `osd_with_full_set`"),
        }
    }
}

/// The full four-variant f32 set for the OSD when its seeds are not just `a` and `d`: Steps 1-2's arrays when they are f32 (a build without `fixed-point`), a fresh `compute_llr_metric` otherwise.
#[cfg(any(feature = "fft-rustfft", feature = "osd"))]
#[inline(always)]
#[allow(unused_variables)]
fn full_set(
    cs_scratch: &[[Cmplx<f32>; 8]; 79],
    pass: super::PassCtx,
    a: &super::super::llr::LlrSet<LlrT>,
    llrb: Option<[LlrT; LDPC_N]>,
    llrc: Option<[LlrT; LDPC_N]>,
) -> super::super::llr::LlrSet<f32> {
    #[cfg(not(feature = "old-s3-flow"))]
    {
        match (llrb, llrc) {
            (Some(llrb), Some(llrc)) => super::super::llr::LlrSet {
                llra: a.llra,
                llrb,
                llrc,
                llrd: a.llrd,
            },
            // Defensive fallback — shouldn't happen when `depth.osd`, but a fresh compute is still correct if it ever does.
            _ => super::super::llr::compute_llr_metric(cs_scratch, pass.squared()),
        }
    }
    #[cfg(feature = "old-s3-flow")]
    {
        // The `llrb` / `llrc` of Steps 1-2 are not the f32 `LlrSet` the OSD needs here: recompute.
        super::super::llr::compute_llr_metric(cs_scratch, pass.squared())
    }
}

/// [`full_set`], boxed and made out of line, for the host build (`fft-rustfft`), whose AP loop reuses it after the OSD.
#[cfg(feature = "fft-rustfft")]
#[inline(never)]
fn prefetch_full(
    cs_scratch: &[[Cmplx<f32>; 8]; 79],
    pass: super::PassCtx,
    a: &super::super::llr::LlrSet<LlrT>,
    llrb: Option<[LlrT; LDPC_N]>,
    llrc: Option<[LlrT; LDPC_N]>,
) -> alloc::boxed::Box<super::super::llr::LlrSet<f32>> {
    alloc::boxed::Box::new(full_set(cs_scratch, pass, a, llrb, llrc))
}

/// The OSD fallback over the full set, made and used in this function's own frame (a build without `fft-rustfft`). The set (2.8 kB) is on this frame only for the length of the
/// call, not in `process_one_candidate_inner`'s for the whole candidate, and not on the heap.
#[cfg(all(feature = "osd", not(feature = "fft-rustfft")))]
#[inline(never)]
#[allow(clippy::too_many_arguments)]
fn osd_with_full_set(
    cs_scratch: &[[Cmplx<f32>; 8]; 79],
    pass: super::PassCtx,
    a: &super::super::llr::LlrSet<LlrT>,
    llrb: Option<[LlrT; LDPC_N]>,
    llrc: Option<[LlrT; LDPC_N]>,
    depth: DecodeDepth,
    q: u32,
    strictness: DecodeStrictness,
    llre: Option<&[f32; LDPC_N]>,
    work: &mut crate::fec::ldpc::osd_emb::OsdWork,
) -> Option<(crate::fec::ldpc::bp::BpResult, u8)> {
    let full = full_set(cs_scratch, pass, a, llrb, llrc);
    super::osd_strategy::try_fallback(
        cs_scratch,
        Some(&full),
        depth,
        q,
        strictness,
        pass,
        llre,
        work,
    )
}

/// The one-symbol f32 set, for a build whose BP scalar is not f32 (`fixed-point-llr`).
#[cfg(all(
    any(feature = "fft-rustfft", feature = "osd"),
    feature = "fixed-point-llr"
))]
#[inline(never)]
fn prefetch_ad_f32(
    cs_scratch: &[[Cmplx<f32>; 8]; 79],
    pass: super::PassCtx,
) -> alloc::boxed::Box<super::super::llr::LlrSet<f32>> {
    alloc::boxed::Box::new(super::super::llr::compute_llr_fast_metric::<f32>(
        cs_scratch,
        pass.squared(),
    ))
}

/// Per-candidate decode core — runs the LLR-staircase, OSD fallback,
/// and AP iaptype loop on a *fully-filled* `cs_scratch`. Shared
/// between the embedded `process_candidates_with` driver (above) and
/// the host `process_candidate` redirect (decode.rs, post-0.6.1).
/// Returns `Some(DecodeResult)` on first success (Step 1, 2, 3, or 4
/// in order), `None` on full failure.
///
/// Caller responsibilities:
/// - `cs_scratch` filled with all 79 symbols × 8 tones (data + sync).
/// - `q = sync_quality(cs_scratch)` already computed and gated.
/// - `refined_dt` carries the parabolically-refined `dt_sec`.
/// - `known` is the dedup list (in-progress + prior-pass results).
/// - `ap_hint` is `None` for AP-off (embedded default); `Some(_)` to
///   activate Step 4 AP iaptype loop. `#[cfg(feature = "fft-rustfft")]`
///   only — embedded fixed-point builds always pass `None`.
/// - `strictness` controls the BP-staircase/OSD `nharderrors` ceiling
///   ([`DecodeStrictness::ft8_nharderrors_max`], Steps 1-3, always
///   live) and the per-iaptype AP cap ([`DecodeStrictness::ap_max_errors`],
///   Step 4, live only when `ap_hint` is `Some(_)`).
/// - `sync_cv` is the Costas-array power CV (host computes it for QSB
///   gain attenuation; embedded passes 0.0).
#[allow(clippy::too_many_arguments)]
#[allow(unused_variables)] // ap_hint only used under #[cfg(feature = "fft-rustfft")]
#[allow(unused_assignments)] // llrb_arr/llrc_arr only read back under #[cfg(feature = "fft-rustfft")]
pub(in crate::ft8) fn process_one_candidate_inner<Pol: MessagePolicy>(
    cs_scratch: &[[Cmplx<f32>; 8]; 79],
    cand: &SyncCandidate,
    refined_dt: f32,
    q: u32,
    depth: DecodeDepth,
    bp_max_iter: u32,
    bp_scratch: &mut crate::fec::ldpc::bp::BpScratch<
        crate::fec::ldpc::params::Ldpc174_91Params,
        LlrT,
    >,
    known: &[DecodeResult],
    ap_hint: Option<&ApHint>,
    strictness: DecodeStrictness,
    sync_cv: f32,
    // Whether a decoded message's *text* is acceptable. `&DefaultPolicy`
    // for every caller that has no opinion — it is zero-sized and
    // inlines to `codec_is_plausible` alone, which is what this
    // function did unconditionally before the hook existed.
    policy: &Pol,
    // Which WSJT-X decode pass this is: `imetric` picks the LLR metric.
    pass: PassCtx,
    // Where the candidate is relative to the request's `freq_hint`
    // ([`crate::engine::pipeline::QsoFreq`]): the heavy AP hypotheses run only when
    // it is `Near` (`ft8b.f90`: `iaptype.ge.3 .and. abs(f1-nfqso).gt.napwid`), so a
    // caller with no hint (`Unknown`) gets none.
    qso: crate::engine::pipeline::QsoFreq,
) -> Option<DecodeResult> {
    debug_assert!(matches!(pass.imetric, 1 | 2));
    // ── Staircase: cheap → deeper → OSD ─────────────────────────
    //
    // 1) Bp(llra) on the fast nsym=1 LLR. Most candidates that
    //    decode at all decode here; the rest fall through.
    // 2) Full compute_llr (nsym=1+2+3) → Bp on all 4 variants
    //    (a/b/c/d).
    // 3) OSD-1 / OSD-3 fallback gated on sync_quality.
    //
    // `BpAll` and `BpAllOsd` enable the deeper stages; plain
    // `Bp` stops after step 1.
    let mut accepted: Option<(crate::fec::ldpc::bp::BpResult, u8)> = None;

    // Step 1: fast llra. The LLR / BP scalar is selected at compile
    // time via `fixed-point` (Q11i16) or default (f32) — see the
    // `LlrT` definition above. Both go through the *same* generic
    // NMS implementation, bit-identical AWGN behaviour by design.
    let llr_a_fast: super::super::llr::LlrSet<LlrT> =
        super::super::llr::compute_llr_fast_metric(cs_scratch, pass.squared());
    // The cells flow's gate before BP (`BpGate`): a candidate the model gives no chance is not decoded, nor tried by OSD. The caller sets the gate that was fitted for its depth
    // (`CELLS_GATE` without OSD: OSD rescues candidates BP fails on, which that fit never saw).
    #[cfg(feature = "cells-flow")]
    if let Some(g) = pass.gate
        && !g.gate.passes(&llr_a_fast.llra, cand.score, g.hs)
    {
        return None;
    }
    let bp_step1 = bp_step_select(
        bp_scratch,
        &llr_a_fast.llra,
        bp_max_iter,
        Some(check_crc14),
        pass.bp,
    );
    if let Some(bp) = bp_step1
        && bp.hard_errors <= strictness.ft8_nharderrors_max()
    {
        accepted = Some((bp, 0));
    }

    // Step 2: deeper-LLR variants. Lazy + LLR-shared with Step 1.
    //
    // **Variant a is skipped** — Step 1 already ran BP on the
    // identical input (`compute_llr_fast` and `compute_llr`
    // produce bit-identical `llra`, since nsym=1 work doesn't
    // depend on `max_nsym`). Re-running it would be guaranteed
    // failure.
    //
    // **Variant d reuses** Step 1's `llr_a_fast.llrd` — same
    // nsym=1 derivation, costs zero LLR work.
    //
    // **Variants b / c are lazy-computed**: only pay the nsym=2
    // work if d failed, and only pay the heavy nsym=3 work
    // (~80 % of `compute_llr`) if both d and b also failed.
    // Order chosen by ascending compute cost — same number of BP
    // calls as the old variant loop in the worst case, far fewer
    // in the typical case where any earlier variant decodes.
    // Per-variant gates. `d` is cheap (Step-1 LLR re-use, BP only) and
    // unconditional — every `LlrEffort` tier ran it even before this
    // struct existed, so there was never a real third state here.
    // `b`/`c` add nsym=2 / nsym=3 LLR work on top of the BP.
    // the cells flow skips `d` under its score floor (`PassCtx::skip_d`); every other caller runs it
    let run_d = !pass.skip_d;
    let (run_b, run_c) = match depth.llr_effort {
        LlrEffort::Minimal => (false, false),
        LlrEffort::Full => (true, true),
    };

    if accepted.is_none() && run_d {
        // Variant d: free reuse of Step 1's llrd.
        let bp_d = bp_step_select(
            bp_scratch,
            &llr_a_fast.llrd,
            bp_max_iter,
            Some(check_crc14),
            pass.bp,
        );
        if let Some(bp) = bp_d
            && bp.hard_errors <= strictness.ft8_nharderrors_max()
        {
            accepted = Some((bp, 3));
        }
    }
    // Variant b: lazy nsym=2 only. Kept outside the `if` (as
    // `Option`) so a `BpAllOsd` candidate that falls through to Step 3
    // can reuse it — see the `prefetched_llr` assembly below. Only
    // read back under `fft-rustfft` (that assembly is gated on it);
    // `fft-extern`/no_std builds compute and discard it — see the
    // function's own `#[allow(unused_assignments)]`.
    // Only the build without `fixed-point` reads `llrb_arr` / `llrc_arr` back (`prefetch_full`); with it the OSD's LLRs are made again, so the array stays in its block and the
    // function's frame has no slot for it (0.7 kB each of the 11 kB on the CoreS3).
    #[cfg(not(feature = "old-s3-flow"))]
    let mut llrb_arr: Option<[LlrT; LDPC_N]> = None;
    #[cfg(feature = "old-s3-flow")]
    let llrb_arr: Option<[LlrT; LDPC_N]> = None;
    if accepted.is_none() && run_b {
        let arr: [LlrT; LDPC_N] =
            super::super::llr::compute_llr_partial_metric::<LlrT>(cs_scratch, 2, pass.squared());
        let bp_b = bp_step_select(bp_scratch, &arr, bp_max_iter, Some(check_crc14), pass.bp);
        if let Some(bp) = bp_b
            && bp.hard_errors <= strictness.ft8_nharderrors_max()
        {
            accepted = Some((bp, 1));
        }
        #[cfg(not(feature = "old-s3-flow"))]
        {
            llrb_arr = Some(arr);
        }
    }
    // Variant c: lazy nsym=3 (the expensive one). Gated to
    // `LlrEffort::Full` — `LlrEffort::Minimal` skips it as the
    // embedded post-SlotEnd dominant cost (~5× variant `b`) on
    // busy-band reference WAVs (see `LlrEffort`'s doc comment). Same
    // `Option`-hoist (and `fft-rustfft`-only readback) as `llrb_arr`
    // above, for the same reason.
    #[cfg(not(feature = "old-s3-flow"))]
    let mut llrc_arr: Option<[LlrT; LDPC_N]> = None;
    #[cfg(feature = "old-s3-flow")]
    let llrc_arr: Option<[LlrT; LDPC_N]> = None;
    if accepted.is_none() && run_c {
        let arr: [LlrT; LDPC_N] =
            super::super::llr::compute_llr_partial_metric::<LlrT>(cs_scratch, 3, pass.squared());
        let bp_c = bp_step_select(bp_scratch, &arr, bp_max_iter, Some(check_crc14), pass.bp);
        if let Some(bp) = bp_c
            && bp.hard_errors <= strictness.ft8_nharderrors_max()
        {
            accepted = Some((bp, 2));
        }
        #[cfg(not(feature = "old-s3-flow"))]
        {
            llrc_arr = Some(arr);
        }
    }
    // Variant e (`ft8b.f90` pass 5): per bit, the raw nsym 1/2/3 metric of
    // largest magnitude. Same gate as variant c — it is only worth its
    // cost when the deeper variants are. Pass id 4 (BP variants are 0..3,
    // the AP passes start at 5).
    #[cfg(any(feature = "fft-rustfft", feature = "osd"))]
    let mut llre_f32: Option<[f32; LDPC_N]> = None;
    if accepted.is_none() && run_c {
        let arr: [LlrT; LDPC_N] =
            super::super::llr::compute_llre_metric::<LlrT>(cs_scratch, pass.squared());
        let bp_e = bp_step_select(bp_scratch, &arr, bp_max_iter, Some(check_crc14), pass.bp);
        if let Some(bp) = bp_e
            && bp.hard_errors <= strictness.ft8_nharderrors_max()
        {
            accepted = Some((bp, 4));
        }
        #[cfg(any(feature = "fft-rustfft", feature = "osd"))]
        {
            let mut e = [0f32; LDPC_N];
            for (o, v) in e.iter_mut().zip(arr.iter()) {
                *o = crate::engine::scalar::LlrScalar::to_f32(*v);
            }
            llre_f32 = Some(e);
        }
    }

    // Pre-compute the f32 `LlrSet` OSD needs, reusing Steps 1-2's own
    // llra/llrd/llrb/llrc instead of a fresh `compute_llr(cs_scratch)`
    // call whenever possible (issue #182 follow-up). For `BpAllOsd`
    // depth, `run_b`/`run_c` are unconditionally `true`, so if we've
    // reached this point with `accepted.is_none()` then *both*
    // `llrb_arr` and `llrc_arr` above were computed — nothing here was
    // ever skipped by an earlier success (that would have short-
    // circuited `accepted` to `Some` already). On the non-`fixed-point`
    // host build `LlrT = f32`, so `llr_a_fast`/`llrb_arr`/`llrc_arr`
    // are *already* the exact `f32` values OSD needs — no recompute.
    //
    // Previously this only ever fired `if ap_hint.is_some()` (Gemini PR
    // #81 review — avoiding a *second* `compute_llr` when both OSD and
    // the AP loop would otherwise each compute their own), which meant
    // blind decode (`ap_hint = None`, the common case) always paid for
    // a full redundant `compute_llr(cs_scratch)` recompute inside
    // `try_fallback` itself — nsym=3 alone is ~80% of that call's cost,
    // paid twice (once here piecewise, once again wholesale) for every
    // single candidate that reached OSD. Measured on `qso3_busy.wav`
    // blind decode: this was a large fraction of OSD's real-world cost
    // that a synthetic-LLR microbenchmark (which calls `osd_setup`/
    // `osd_npre1_pass` directly, bypassing this recompute entirely)
    // couldn't see.
    #[cfg(any(feature = "fft-rustfft", feature = "osd"))]
    let prefetched_llr: Option<Prefetched<'_>> = if pass.osd_mode == super::types::OsdMode::Defer {
        // queued, not run: the OSD's inputs are made when the attempt is run again (`OsdMode::Only`)
        None
    } else if accepted.is_none()
        && depth.osd
        && q > 6
        && pass.osd_seeds == super::types::OsdSeeds::AD
    {
        // Only variants a and d are tried: the one-symbol LLRs Step 1 made (`llr_a_fast`), which are `compute_llr_metric`'s `llra` and `llrd`
        // (test `the_ad_llrs_are_the_full_ones`), so nothing is recomputed. `llrb` / `llrc` of this set are zero and not read.
        // **Borrowed, not copied**: the copy was a second `LlrSet<f32>` (2.8 kB) in this function's frame (13.3 kB on the CoreS3, `.stack_sizes`).
        #[cfg(not(feature = "fixed-point-llr"))]
        {
            Some(Prefetched::Borrowed(&llr_a_fast))
        }
        #[cfg(feature = "fixed-point-llr")]
        {
            Some(Prefetched::Owned(prefetch_ad_f32(cs_scratch, pass)))
        }
    } else if accepted.is_none() && depth.osd && q > 6 {
        #[cfg(feature = "fft-rustfft")]
        {
            Some(Prefetched::Owned(prefetch_full(
                cs_scratch,
                pass,
                &llr_a_fast,
                llrb_arr,
                llrc_arr,
            )))
        }
        #[cfg(not(feature = "fft-rustfft"))]
        {
            Some(Prefetched::Full)
        }
    } else {
        None
    };
    #[cfg(not(any(feature = "fft-rustfft", feature = "osd")))]
    let prefetched_llr: Option<super::super::llr::LlrSet<f32>> = None;

    // Step 3: OSD fallback (sync_quality gated; only when `depth.osd`).
    // The actual dispatch — including the WSJT-X-faithfulness
    // deviation #63 tracks restoring — lives in `super::osd_strategy`
    // so #63 can patch it without touching the rest of this function.
    // Host-only: `osd_strategy` itself is `#[cfg(feature =
    // "fft-rustfft")]`-gated (`DecodeDepth::osd` is a no-op on
    // embedded — see its doc comment in `ft8::decode`), so the call
    // is gated the same way here rather than relying on `depth.osd`
    // alone to keep it unreachable.
    #[cfg(any(feature = "fft-rustfft", feature = "osd"))]
    if accepted.is_none() && pass.osd_mode == super::types::OsdMode::Defer {
        if depth.osd && q > 6 {
            // (`OsdMode::Defer` exists in the fixed-point build only: the cells flow)
            #[cfg(feature = "cells-flow")]
            {
                let logit = super::pre_bp_gate::CELLS_OSD_RANK.logit::<LlrT>(
                    &llr_a_fast.llra,
                    q,
                    cand.score,
                    pass.hs,
                );
                bp_scratch.osd_work().deferred = Some(logit);
            }
        }
    } else if accepted.is_none() {
        #[cfg(feature = "std")]
        if depth.osd && q > 6 {
            TRACE_OSD_ATTEMPT.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
        }
        if depth.osd && q > 6 {
            bp_scratch.note_osd_run();
        }
        accepted = match prefetched_llr.as_ref() {
            #[cfg(not(feature = "fft-rustfft"))]
            Some(Prefetched::Full) => osd_with_full_set(
                cs_scratch,
                pass,
                &llr_a_fast,
                llrb_arr,
                llrc_arr,
                depth,
                q,
                strictness,
                llre_f32.as_ref(),
                bp_scratch.osd_work(),
            ),
            other => super::osd_strategy::try_fallback(
                cs_scratch,
                other.map(Prefetched::get),
                depth,
                q,
                strictness,
                pass,
                llre_f32.as_ref(),
                bp_scratch.osd_work(),
            ),
        };
    }

    // Step 4: AP iaptype loop (host f32 only; gated on fft-rustfft).
    // Mirrors WSJT-X ft8b.f90 ipass 5..12 — runs only if Steps 1-3 all
    // failed. Embedded fixed-point builds always pass `ap_hint = None`
    // and never reach here (no `fft-rustfft`), so this block is a
    // host-only cost.
    //
    // Pass 12 (blind CQ, WSJT-X iaptype 1) always runs, independent of
    // `ap_hint` — this is a faithful port, not an mfsk-core extension:
    // `ft8b.f90`'s `naptypes(0,1:4)=(1,2,0,0)` tries iaptype=1 for
    // *every* idle-state (`nQSOProgress=0`) candidate, using the fixed
    // 29-bit "CQ" callsign pattern (`mcq`) as its AP prior — no
    // operator-supplied mycall/hiscall needed, unlike iaptype≥2. Real
    // `jt9 -8 -d3` (`lib/jt9.f90:302`, `lft8apon=.true.` hardcoded in
    // the CLI tool) always includes this pass; prior to this fix,
    // mfsk-core's equivalent only fired when the *caller* supplied an
    // `ap_hint`, so a plain blind `decode_frame` call (`ap_hint: None`,
    // e.g. `tests/ft8_sweep.rs`'s SNR-crossing measurement) never
    // attempted it. Traced directly against a real jt9 build on the 3
    // `ccir_moderate_m19_{01,05,14}.wav` trials from issue #190: nsync
    // matches jt9 almost exactly (14/16/18 vs jt9's own 14/16/18) and
    // ipass 1-4 (blind BP/OSD) fail identically on both sides — the
    // decode only succeeds via jt9's ipass 5 (iaptype=1, nharderrors
    // 27-35, well above the blind BP/OSD ceiling but within
    // `decode174_91`'s `nharderrors.le.36` AP acceptance). The
    // CCIR-moderate/poor sensitivity gap issue #190 measured is this
    // missing pass, not a numerical LLR/sync precision deficiency —
    // AWGN/CCIR-good were unaffected because blind decode alone already
    // clears those (higher-SNR) thresholds.
    //
    // Iaptype priority (deepest-first, mirroring decode.rs:634-684):
    //   9/10/11 (call1+call2+RRR/RR73/73 → full 77-bit lock)
    //   13 (as 10 with RR73 as the grid 32373, `grid_rr73` only; right after 10)
    //   7 (CQ + call2)
    //   8 (call1+call2 → ~61 bits)
    //   6 (ap as-supplied → ~33 bits)
    //   5 (mycall only → ~32 bits, WSJT-X iaptype 2)
    //   12 (blind CQ → always tried last, WSJT-X iaptype 1)
    #[cfg(feature = "fft-rustfft")]
    if accepted.is_none() && pass.ap && pass.ladder_ap {
        // Reuse the pre-computed LLR from above if it ran; otherwise
        // compute fresh. The unwrap_or_else only fires when the
        // pre-compute gate was `false` (BpAll with no OSD) but AP
        // still ran somehow — defensive, but not the dominant path.
        let owned_full_llr;
        let llr_full_f32: &super::super::llr::LlrSet<f32> = match prefetched_llr.as_ref() {
            Some(p) => p.get(),
            None => {
                owned_full_llr = super::super::llr::compute_llr_metric(cs_scratch, pass.squared());
                &owned_full_llr
            }
        };
        let llr_variants: [&[f32; LDPC_N]; 4] = [
            &llr_full_f32.llra,
            &llr_full_f32.llrb,
            &llr_full_f32.llrc,
            &llr_full_f32.llrd,
        ];

        // Passes 6..11 (and 13, `grid_rr73` only) are `msg::pipeline_ap::ap_passes`'
        // list, in its order; FT8 adds pass 5 (call1 alone) after it, and pass 12
        // below (#423: the list was a line-for-line copy).
        let mut ap_passes: alloc::vec::Vec<(ApHint, u8)> = alloc::vec::Vec::new();
        if let Some(ap) = ap_hint
            && ap.has_info()
        {
            ap_passes = crate::msg::pipeline_ap::ap_passes(ap);
            if let Some(first) = ap.first_call_only()
                && ap.allow.allows(5)
            {
                ap_passes.push((first, 5));
            }
        }
        // Pass 12: blind-CQ (WSJT-X iaptype 1) — tried regardless of
        // `ap_hint` (see the module comment above), on every candidate
        // that reached the ladder, as upstream does (#721).
        if let Some(cq) = ApHint::blind_cq(ap_hint) {
            ap_passes.push((cq, 12));
        }

        // `decode174_91`'s OSD input for the AP passes too: the BP sum after 1 and
        // after 2 iterations with the locked bits held, never the raw LLR.
        let mut zsum_scratch = crate::fec::ldpc::bp::BpScratch::<
            crate::fec::ldpc::params::Ldpc174_91Params,
            f32,
        >::new();

        'ap_outer: for (ap_cfg, pass_id) in &ap_passes {
            // `ApHint::build_bits` (canonical, `crate::msg::ap`) returns
            // dynamically-sized `Vec<u8>` mask/value bits rather than the
            // old FT8-local `build_ap`'s `[bool; LDPC_N]`/`[f32; LDPC_N]`
            // arrays with the ±apmag magnitude already baked in — apply
            // that mapping here instead. Same underlying `pack28`/
            // `pack_grid4` and bit layout, so this is behavior-preserving.
            let (ap_mask_bits, ap_values) = ap_cfg.build_bits(LDPC_N);
            let mut ap_mask = [false; LDPC_N];
            for (dst, &src) in ap_mask.iter_mut().zip(ap_mask_bits.iter()) {
                *dst = src != 0;
            }
            let locked_bits = ap_mask.iter().filter(|&&m| m).count();
            if locked_bits == 0 {
                continue; // nothing locked (a call with no 28-bit form): not an AP pass
            }
            // `ft8b.f90`: `if(ncontest.le.5 .and. iaptype.ge.3 .and. abs(f1-nfqso).gt.napwid
            // .and. abs(f1-nftx).gt.napwid) cycle` -- MyCall and DxCall locked (58 bits or
            // all 77) is tried near the QSO frequency only; with no `freq_hint` there is
            // no QSO frequency, so never (#456, `ap_hypothesis_allowed`). This crate has no
            // TX frequency (`nftx`) to add.
            if !crate::engine::pipeline::ap_hypothesis_allowed(locked_bits, qso) {
                continue;
            }
            let max_errors: u32 = strictness.ap_max_errors(locked_bits);

            for &base_llr in &llr_variants {
                // `ft8b.f90`: `apmag=maxval(abs(llrz))*1.1` with `llrz` the
                // variant the pass starts from (llra or llrc there), not
                // a fixed llra.
                let apmag = base_llr.iter().map(|v| v.abs()).fold(0.0f32, f32::max)
                    * <crate::ft8::Ft8 as crate::engine::Protocol>::AP_MAG_SCALE;
                let mut llr_ap = *base_llr;
                // Iterator form (issue #208-style — same shape as
                // `fill_bmet_for_nsym`'s max-reduction fix) instead of
                // three separate bounds-checked `[i]` indexes; run up
                // to ~28x per Step-4 candidate (4 LLR variants × up to
                // ~7 AP passes).
                for ((dst, &locked), &val) in
                    llr_ap.iter_mut().zip(ap_mask.iter()).zip(ap_values.iter())
                {
                    if locked {
                        *dst = if val == 1 { apmag } else { -apmag };
                    }
                }
                // Inline AP-result validator: hard-error gate, decode,
                // the acceptance policy, then the locked-call check.
                let validate = |msg77: [u8; 77], hard_errors: u32| -> bool {
                    if hard_errors >= max_errors {
                        return false;
                    }
                    if !Pol::CAN_REJECT {
                        return lite_accepted(&msg77, pass).is_some_and(|m| {
                            holds_calls(|| m.callsigns(), ap_cfg)
                                && ap_cfg.hashed_calls_hold(&msg77)
                        });
                    }
                    let Some(message) = unpack77_fields(&msg77, &CallsignHashTable::new()) else {
                        return false;
                    };
                    if !policy_accepts(policy, &message, pass) {
                        return false;
                    }
                    // The hypothesis locked these callsigns into the
                    // codeword, so they have to come back out of the
                    // *callsign fields*. This used to be a substring
                    // test over the whole rendered message, which a
                    // grid or an exchange could satisfy by accident.
                    holds_calls(|| message.callsigns(), ap_cfg) && ap_cfg.hashed_calls_hold(&msg77)
                };

                // AP + BP
                if let Some(bp) = crate::fec::ldpc::bp::bp_decode(
                    &llr_ap,
                    Some(&ap_mask),
                    bp_max_iter,
                    Some(check_crc14),
                ) && validate(bp.message77, bp.hard_errors)
                {
                    accepted = Some((bp, *pass_id));
                    break 'ap_outer;
                }
                // AP + OSD fallback (`depth.osd` only), as `ft8b.f90` runs it: the
                // same `decode174_91` call as the blind passes, with `apmask`. OSD
                // takes `zsave(:,1)` then `zsave(:,2)`, a test pattern that flips a
                // locked bit is skipped, and the CRC is checked on the winner.
                //
                // This used to be `osd_decode_deep(&llr_ap, 2, Some(check_crc14))`:
                // the raw LLR, an order-2 search over every bit, the CRC on every
                // candidate. On iid Gaussian LLRs with the CQ lock that passed the
                // CRC in 22 % of candidates (6676 of 30 000) against `decode174_91`'s
                // 9.3e-5 (`tests/ft8_ap_osd_false_accept.rs`), and `validate` below,
                // with `ap_max_errors`, was what kept those out (#456).
                if depth.osd {
                    let mut found = None;
                    for n_iter in [1u32, 2] {
                        let zsum = crate::fec::ldpc::bp::bp_llr_zsum_ap_with_scratch::<
                            crate::fec::ldpc::params::Ldpc174_91Params,
                        >(
                            &mut zsum_scratch, &llr_ap, Some(&ap_mask), n_iter
                        );
                        let mut z = [0f32; LDPC_N];
                        z.copy_from_slice(zsum);
                        if let Some(osd) = osd174_91(&z, NDEEP2_174_91, Some(&ap_mask))
                            && validate(osd.message77, osd.hard_errors)
                        {
                            found = Some(osd);
                            break;
                        }
                    }
                    if let Some(osd) = found {
                        // Reuse `osd.codeword` — `OsdResult` already
                        // carries the decoded bits.
                        let bp = crate::fec::ldpc::bp::BpResult {
                            message77: osd.message77,
                            info: osd.info,
                            codeword: osd.codeword,
                            hard_errors: osd.hard_errors,
                            iterations: 0,
                        };
                        accepted = Some((bp, *pass_id));
                        break 'ap_outer;
                    }
                }
            }
        }
    }

    // The cells flow's AP rung: the operator's QSO (`PassCtx::ap_ctx`, set by the application) locks the bits of the message the partner is expected to send, on the candidates near the
    // partner's frequency. Not on the OSD-only re-run of a queued attempt (the first attempt has run it), not unless a context was set: the cells flow without one decodes exactly as before.
    #[cfg(feature = "cells-ap")]
    if accepted.is_none()
        && pass.ap
        && pass.osd_mode != super::types::OsdMode::Only
        && let Some(ctx) = pass.ap_ctx
        && ctx.is_near(cand.freq_hz, refined_dt)
    {
        accepted = ap_rung_cells(
            ctx.passes()
                .iter()
                .filter_map(|&id| ctx.lock(id).map(|l| (id, l))),
            [&llr_a_fast.llra, &llr_a_fast.llrd],
            bp_scratch,
            bp_max_iter,
            depth.osd,
            strictness,
            policy,
            pass,
        );
        // an AP decode is a decode: the blind OSD attempt this candidate queued (`OsdMode::Defer`, above) must not take one of the slot's `k` places
        #[cfg(any(feature = "fft-rustfft", feature = "osd"))]
        if accepted.is_some() && depth.osd && pass.osd_mode == super::types::OsdMode::Defer {
            bp_scratch.osd_work().deferred = None;
        }
    }

    // The cells flow's blind-CQ rung (`ft8b.f90` `iaptype 1`, pass 12; the faithful ladder's last AP pass): `CQ` locked on every candidate the staircase (and the QSO's rung) failed,
    // anywhere in the band, in the QSO stages upstream tries it in (`naptypes`, `ft8b.f90:77-82`: no QSO, or the operator calling CQ, or the QSO closing; never with a context of
    // `Replying` or `Rogers`). Off unless the worker asks (`CellsWorker::with_blind_cq`); not where the faithful ladder's step 4 runs (`ladder_ap` in an `fft-rustfft` build: it
    // has its own pass 12, gated by the hint's `ApPassMask`).
    #[cfg(feature = "cells-ap")]
    if accepted.is_none()
        && pass.ap
        && pass.blind_cq
        && pass.ap_ctx.is_none_or(|c| c.allows_blind_cq())
        && !(cfg!(feature = "fft-rustfft") && pass.ladder_ap)
        && pass.osd_mode != super::types::OsdMode::Only
    {
        accepted = ap_rung_cells(
            core::iter::once((12u8, super::ap_context::ApLock::blind_cq())),
            [&llr_a_fast.llra, &llr_a_fast.llrd],
            bp_scratch,
            bp_max_iter,
            depth.osd,
            strictness,
            policy,
            pass,
        );
        #[cfg(any(feature = "fft-rustfft", feature = "osd"))]
        if accepted.is_some() && depth.osd && pass.osd_mode == super::types::OsdMode::Defer {
            bp_scratch.osd_work().deferred = None;
        }
    }

    let (info, hard_errors, pass_id, method) = if let Some((bp, id)) = accepted {
        (bp.info, bp.hard_errors, id, method_of_pass(id))
    } else {
        use crate::engine::FecOpts;
        let round = pass.soft?;
        #[cfg(feature = "fixed-point-llr")]
        let llr = &llr_a_fast
            .llra
            .map(crate::engine::scalar::LlrScalar::to_f32);
        #[cfg(not(feature = "fixed-point-llr"))]
        let llr = &llr_a_fast.llra;
        let opts = FecOpts {
            bp_max_iter,
            osd_depth: if depth.osd && q > 6 { 2 } else { 0 },
            verify_info: Some(check_crc14),
            ..FecOpts::default()
        };
        let (r, periods) = round
            .candidate(
                cand.freq_hz,
                refined_dt + crate::ft8::refine_fine::XDT_OFFSET_S,
                cand.score,
            )
            .retry_fec::<crate::fec::Ldpc174_91>(llr, &opts)?;
        if r.hard_errors > strictness.ft8_nharderrors_max() {
            return None;
        }
        (
            r.info,
            r.hard_errors,
            crate::engine::combining::PASS,
            Some(DecodeMethod::SoftCombined { periods }),
        )
    };
    let message77: &[u8; 77] = info[..77].try_into().ok()?;
    // One decode, then the acceptance policy. Rejecting a
    // CRC-passing-but-garbage message matters here beyond the decode
    // list: `.sic_rounds()` and `.sic_early()` subtract what they
    // accept, so a wrong one removes its waveform from the residual
    // and takes the real signal underneath with it — see
    // `FrameDecodable::MESSAGE_FILTER_DEFAULT`.
    if Pol::CAN_REJECT {
        let message = unpack77_fields(message77, &CallsignHashTable::new())?;
        if !policy_accepts(policy, &message, pass) {
            return None;
        }
    } else {
        lite_accepted(message77, pass)?;
    }
    if known.iter().any(|r| r.message77() == message77) {
        return None;
    }
    let itone: [u8; 79] = crate::engine::tx::message_to_tones::<crate::ft8::Ft8>(message77)
        .try_into()
        .expect("FT8 has 79 symbols");
    let snr_db = super::super::llr::compute_snr_db(cs_scratch, &itone);
    Some(DecodeResult {
        info: info.into_boxed_slice(),
        freq_hz: cand.freq_hz,
        // ft8b.f90 `xdt=(ibest-1)*dt2`: what is reported, and where the signal is subtracted from.
        // `refined_dt` is in `ibest` convention where a fine sync ran (the host path:
        // `fine_refine_3stage`). Without one (the embedded driver, whose
        // `fine_refine_pass1` is a no-op) it is the coarse grid DT, and the -5 ms is applied to it
        // as well: a deliberate simplification, 5 ms against a 40 ms grid, kept so that every
        // reader of `dt_sec` (`xsnr2_db_simple`, `compute_xsig_wsjtx`) compensates the same way.
        // Not checked on the CoreS3 (`time_sync::record_decode_dt`); #722.
        dt_sec: refined_dt + crate::ft8::refine_fine::XDT_OFFSET_S,
        hard_errors,
        sync_score: cand.score,
        pass: pass_id,
        method,
        sync_cv,
        snr_db,
    })
}

/// The cells flow's AP rung (`ft8b.f90` `ipass` 5..12: the passes that need a known partner, `passes` the QSO stage's, and the blind-CQ pass 12): for each pass, its bits locked to `+-apmag` in the one-symbol
/// LLRs `a` and `d` (`apmag = 1.1 * max |llr|`; **a divergence**: `ft8b.f90` starts a pass from `llra` and `llrc`, and `c` is the nsym = 3 metric `LlrEffort::Minimal` does not make), then
/// the masked NMS BP, and with `osd` the masked OSD of the BP sum after one and two iterations (`decode174_91`'s order). An accept needs the hard errors under
/// [`DecodeStrictness::ap_max_errors`], every locked bit to come out as locked, a message that unpacks and the acceptance policy. **The ceiling does not separate the false accepts of a
/// full lock from the true decodes** (measured, section 24: true replies up to 35 errors at -22 dB, a false `RR73` at 24), so a tighter one for the 77-bit locks was tried and dropped
/// (it lost 8 % of the true decodes at -22 dB for no measured gain): what keeps the false accepts down is the window the rung may run in ([`ApContext::is_near`]). The AP decodes
/// that the rung's candidate already queued for the deferred OSD are dequeued by the caller. Memory: the locked LLRs on the stack (`#[inline(never)]`, so that the AP-less frame
/// of the candidate path does not carry them), the scratch and the OSD's work are the candidate's own (`BpScratch::osd_work`): nothing is allocated per call but a decode's `Vec`s.
#[cfg(feature = "cells-ap")]
#[allow(clippy::too_many_arguments)]
#[inline(never)]
fn ap_rung_cells<Pol: MessagePolicy>(
    passes: impl Iterator<Item = (u8, super::ap_context::ApLock)>,
    llrs: [&[LlrT; LDPC_N]; 2],
    bp_scratch: &mut crate::fec::ldpc::bp::BpScratch<
        crate::fec::ldpc::params::Ldpc174_91Params,
        LlrT,
    >,
    bp_max_iter: u32,
    osd: bool,
    strictness: DecodeStrictness,
    policy: &Pol,
    pass: PassCtx,
) -> Option<(crate::fec::ldpc::bp::BpResult, u8)> {
    use crate::engine::scalar::LlrScalar;
    for (pass_id, lock) in passes {
        let max_errors = strictness.ap_max_errors(lock.locked);
        let validate = |msg77: &[u8; 77], hard_errors: u32| -> bool {
            if hard_errors >= max_errors {
                return false;
            }
            // the hypothesis is the *form* of the message: every locked bit has to come out as locked
            if !lock.mask[..77]
                .iter()
                .zip(lock.value[..77].iter())
                .zip(msg77.iter())
                .all(|((&m, &v), &b)| !m || (b == 1) == v)
            {
                return false;
            }
            if !Pol::CAN_REJECT {
                return lite_accepted(msg77, pass).is_some();
            }
            let Some(message) = unpack77_fields(msg77, &CallsignHashTable::new()) else {
                return false;
            };
            policy_accepts(policy, &message, pass)
        };
        for base in llrs {
            let apmag = base
                .iter()
                .map(|v| LlrScalar::to_f32(*v).abs())
                .fold(0.0f32, f32::max)
                * <crate::ft8::Ft8 as crate::engine::Protocol>::AP_MAG_SCALE;
            let mut llr_ap = *base;
            for ((dst, &locked), &val) in llr_ap
                .iter_mut()
                .zip(lock.mask.iter())
                .zip(lock.value.iter())
            {
                if locked {
                    *dst = <LlrT as LlrScalar>::from_f32(if val { apmag } else { -apmag });
                }
            }
            if let Some(bp) = crate::fec::ldpc::bp::bp_decode_nms_with_scratch::<LlrT>(
                bp_scratch,
                &llr_ap,
                Some(&lock.mask),
                bp_max_iter,
                Some(check_crc14),
                NMS_ALPHA,
            ) && validate(&bp.message77, bp.hard_errors)
            {
                return Some((bp, pass_id));
            }
            #[cfg(any(feature = "fft-rustfft", feature = "osd"))]
            if osd {
                let mut llr_f32 = [0f32; LDPC_N];
                for (o, v) in llr_f32.iter_mut().zip(llr_ap.iter()) {
                    *o = LlrScalar::to_f32(*v);
                }
                for n_iter in [1u32, 2] {
                    let work = bp_scratch.osd_work();
                    let zsum = crate::fec::ldpc::bp::bp_llr_zsum_ap_with_scratch::<
                        crate::fec::ldpc::params::Ldpc174_91Params,
                    >(
                        &mut work.zsum, &llr_f32, Some(&lock.mask), n_iter
                    );
                    let mut z = [0f32; LDPC_N];
                    z.copy_from_slice(zsum);
                    if let Some(hit) = crate::fec::ldpc::osd_emb::osd174_91_into(
                        &mut work.osd,
                        &z,
                        Some(&lock.mask),
                    ) && validate(&hit.message77, hit.hard_errors)
                    {
                        let cw = work.osd.codeword();
                        return Some((
                            crate::fec::ldpc::bp::BpResult {
                                message77: hit.message77,
                                info: cw[..91].to_vec(),
                                codeword: cw.to_vec(),
                                hard_errors: hit.hard_errors,
                                iterations: 0,
                            },
                            pass_id,
                        ));
                    }
                }
            }
            #[cfg(not(any(feature = "fft-rustfft", feature = "osd")))]
            let _ = osd;
        }
    }
    None
}

/// How an FT8 ladder row with this pass id was decoded: the ids the ladder above assigns, which
/// do not collide inside FT8 (FT4 and FST4 reuse some for other things and set their own method).
/// 0..=4 are BP on `llra`, `llrd`, `llrb`, `llrc` and `llre`; 5..=13 the a-priori passes (5 is
/// the call alone, 6..=11 and 13 `msg::pipeline_ap::ap_passes`, 12 the blind CQ); 14..=23 the OSD
/// staircase (`osd_strategy::PASS_ID_OSD_ZSAVE1_A` + variant, `..ZSAVE2_A` + variant). The list
/// decoders (30, 31) build their rows in `list_decode`. Anything else is `None`.
fn method_of_pass(pass: u8) -> Option<DecodeMethod> {
    match pass {
        0..=4 => Some(DecodeMethod::Bp),
        5..=13 => Some(DecodeMethod::ap_from_pass(pass)),
        14..=23 => Some(DecodeMethod::Osd),
        _ => None,
    }
}

#[cfg(test)]
mod quirky_tests {
    use super::*;
    use alloc::string::ToString;

    /// Fails if the pieces-based check disagrees with the rendered-text one (`ft8b.f90`: `index(msg37,'/R')`, `msg37(1:4).eq.'TU; '`)
    /// on any of 300 000 random 77-bit payloads of `i3` 1, 2 and 3 that unpack, or if those payloads never exercise both drops (so
    /// the comparison could not have failed).
    #[test]
    fn quirky_from_pieces_is_quirky_from_text() {
        let (mut s, mut slash_r, mut tu, mut n) = (0x9e37_79b9u32, 0usize, 0usize, 0usize);
        for i in 0..300_000u32 {
            let mut msg = [0u8; 77];
            for b in msg.iter_mut() {
                s = s.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                *b = (s >> 31) as u8;
            }
            let i3 = 1 + i % 3;
            for k in 0..3 {
                msg[74 + k] = ((i3 >> (2 - k)) & 1) as u8;
            }
            let Some(m) = unpack77_fields(&msg, &CallsignHashTable::new()) else {
                continue;
            };
            n += 1;
            let text = m.to_string();
            let old = text.contains("/R") || text.starts_with("TU; ");
            slash_r += text.contains("/R") as usize;
            tu += text.starts_with("TU; ") as usize;
            assert_eq!(wsjtx_quirky(&m), old, "{text}");
        }
        assert!(
            n > 100_000 && slash_r > 100 && tu > 100,
            "unpacked {n}, /R {slash_r}, TU; {tu}"
        );
    }
}
