// SPDX-License-Identifier: GPL-3.0-only
//! The single-period scan as WSJT-X runs it: `q65_dec0` at the Rx frequency, then the candidate list. Ported from
//! `lib/qra/q65/q65.f90` (v3.3.0-beta13) `q65_dec0` and `lib/q65_decode.f90` `decode` (the `iavg = 0` call at 471, the `ipass` loop at 485, the candidate loop at 621).
//!
//! 1. `q65_symspec`: the smoothed `s1` (`raw_prepared` for C, D, E too), once ([`super::symspec`]).
//! 2. `q65_ccf_22` on `s1` ([`super::sync`]): the best point within `nfqso ± ntol`, and the candidate list.
//! 3. At that best point, `q65_s1_to_s3` (from `raw_prepared` for C, D, E, else from `s1`) and `q65_dec_q012`: a
//!    full, unpruned `ibwa..=ibwb` sweep of the AP passes on the cut spectra (`q65.f90:508-536`).
//! 4. If that fails, `q65_loops` at the same `(f0, xdt)` (`q65_decode.f90:485-516`, from the `ipass` loop at 485).
//! 5. Each other candidate gets `q65_loops` only (`q65_decode.f90:621-734`), skipped when it lies inside a decode
//!    already made.
//!
//! The q3 list decode runs before this (`q65_dec0`'s `ncw > 0` branch; see [`super::q3`]).
//!
//! Deliberate differences, each marked where it happens: no `nfqso` means no step 3-4 (upstream goes on with a
//! meaningless `f0 ~ 0`); the lag window's early edge follows `SearchParams` instead of upstream's fixed -1 s; the
//! crate's own additions, off here, are [`ScanOptions`].

use alloc::vec::Vec;
#[cfg(not(feature = "std"))]
#[allow(unused_imports)]
// needed with no std in the graph; a dep linking std makes f32's own methods shadow it
use num_traits::Float;

use crate::engine::pipeline::{BudgetGate, push_unique};
use crate::engine::search::SyncCandidate;
use crate::engine::{FrameLayout, ModulationParams};

use super::rx::{Q65Result, dedup_freq_tol_hz, submode_index_from_params};
use super::search::SearchParams;
use super::symspec::{NSTEP, S1, s1_to_s3, symspec};
use super::sync::{Ccf22Params, SyncCandidate as Sync22, Timing, ccf_22};

/// `nfqso` and `ntol`, Hz: where `q65_dec0` looks first.
#[derive(Clone, Copy, Debug)]
pub(crate) struct RxWindow {
    pub(crate) nfqso: f32,
    pub(crate) ntol: f32,
}

/// What the crate adds to upstream's scan. All off is `q65_dec0`'s flow.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct ScanOptions<'a> {
    /// The Rx frequency, for step 3-4 (`rx_freq_hz`, `tol_hz`).
    pub(crate) rx: Option<RxWindow>,
    /// DIVERGENCE (#551): a first sync on the unsmoothed spectrogram, before upstream's smoothed one.
    pub(crate) unsmoothed_sync: bool,
    /// DIVERGENCE (#552): the sync curve's highest point is a candidate even below SNR 6.
    pub(crate) admit_sync_peak: bool,
    /// Skip step 3-4, `q65_dec0` at the Rx frequency (already done, by q3 or on this period's own `s1`).
    pub(crate) skip_rx_stage: bool,
    /// Step 3 without 4: `iavg=2` runs `q65_dec_q012` only (`q65.f90:535-537`), no `q65_loops` at `nfqso`.
    pub(crate) skip_rx_loops: bool,
    /// Skip step 5, the candidate list.
    pub(crate) skip_candidates: bool,
    /// Frequencies of decodes made earlier in the period: the candidate loop skips what lies inside their band
    /// (`q65_decode.f90:629-630`).
    pub(crate) decoded_freqs: &'a [f32],
}

/// `q65_dec0` and the candidate loop. `q012` decodes the cut spectra (`s3`, the frame at `start_sample`, `f0`);
/// `loops` is `q65_loops` at a candidate and the drift (Hz across the frame) that `q65_ccf_22` found for it.
#[allow(clippy::too_many_arguments)]
pub(super) fn scan_literal<P: ModulationParams + FrameLayout>(
    audio: &[f32],
    sample_rate: u32,
    nominal_start_sample: usize,
    params: &SearchParams,
    max_drift: u32,
    opts: &ScanOptions,
    on_result: Option<&(dyn Fn(&Q65Result) + Sync)>,
    gate: &BudgetGate<'_>,
    pre: &[(SyncCandidate, f32)],
    avg: Option<&S1>,
    mut q012: impl FnMut(&[f32], usize, f32) -> Option<Q65Result>,
    mut loops: impl FnMut(&SyncCandidate, f32) -> Option<Q65Result>,
) -> Vec<Q65Result> {
    let nsps = (sample_rate as f32 * P::SYMBOL_DT).round() as usize;
    let submode = submode_index_from_params::<P>();
    let mode_q65 = 1i64 << submode;
    let baud = 1.0 / P::SYMBOL_DT;
    let timing = Timing::with_early(
        nsps,
        sample_rate,
        params.time_tolerance_early_sec,
        params.time_tolerance_late_sec,
    );
    let slot_start =
        nominal_start_sample as i64 - (P::TX_START_OFFSET_S * sample_rate as f32) as i64;
    // `iavg=2` (`q65_decode.f90:518-560`) syncs and cuts `s3` from the running average `s1a` instead of this period.
    let own;
    // (`raw_prepared` is not averaged upstream and its branch needs `iavg == 0`, `q65.f90:508-513`: `s3` comes from `s1a`.)
    let (s1, raw): (&S1, Option<&S1>) = match avg {
        Some(s1a) => (s1a, None),
        None => {
            own = symspec::<P>(audio, sample_rate, slot_start);
            (&own.0, own.1.as_ref())
        }
    };

    // `nfqso` as `q65_ccf_22` takes it; without an Rx frequency the band's centre and half width, which is the
    // whole band (and, with a drift search, the window upstream narrows to around `nfqso`).
    let (nfqso, ntol) = match opts.rx {
        Some(rx) => (rx.nfqso, rx.ntol),
        None => (
            0.5 * (params.freq_min_hz + params.freq_max_hz),
            0.5 * (params.freq_max_hz - params.freq_min_hz),
        ),
    };
    let sync = ccf_22(
        s1,
        &Ccf22Params {
            timing,
            nfa: params.freq_min_hz,
            nfb: params.freq_max_hz,
            nfqso,
            ntol,
            max_drift: i64::from(max_drift),
            mode_q65,
            nsps,
            maxcand: params.max_candidates,
        },
    );
    // `ncand` of `q65_decode.f90`: the list after the SNR rule, before the budget or any decode (#697).
    gate.note_candidates(sync.candidates.len());

    let istep = (nsps / NSTEP) as i64;
    let start_of = |lag: i64| (nominal_start_sample as i64 + lag * istep).max(0) as usize;
    let mut seen: Vec<Q65Result> = Vec::new();
    let tol = dedup_freq_tol_hz::<P>();
    let inside_decoded = |seen: &[Q65Result], f: f32| {
        // `q65_decode.f90:629-630`: `-baud*mode_q65 < f0 - f0dec < 65*baud*mode_q65` (#555).
        let inside = |fd: f32| {
            let d = f - fd;
            d > -baud * mode_q65 as f32 && d < 65.0 * baud * mode_q65 as f32
        };
        seen.iter().any(|r| inside(r.freq_hz)) || opts.decoded_freqs.iter().any(|&fd| inside(fd))
    };

    // Step 3-4: `q65_dec0` at the best point near `nfqso`.
    if let (Some(rx), true, false) = (opts.rx, sync.found, opts.skip_rx_stage) {
        let i0 = (rx.nfqso / timing.df).round() as i64;
        // `q65.f90:508-516`: `raw_prepared` for C, D, E (`nsmo >= 8`), else `s1`.
        let src = raw.unwrap_or(s1);
        let s3 = s1_to_s3(src, i0, sync.ipk, sync.jpk, timing.j0, mode_q65);
        let start = start_of(sync.jpk);
        if gate.proceed() {
            let got = q012(&s3, start, sync.f0).or_else(|| {
                let c = SyncCandidate {
                    start_sample: start,
                    freq_hz: sync.f0,
                    score: 0.0,
                };
                if opts.skip_rx_loops {
                    None
                } else {
                    loops(&c, sync.drift)
                }
            });
            if let Some(d) = got {
                push_unique(&mut seen, d, tol, nsps as i64, on_result);
            }
        }
    }

    if opts.skip_candidates {
        return seen;
    }
    // Step 5: the candidate list. DIVERGENCE (#552), when asked: the curve's highest point joins it.
    let mut cands: Vec<Sync22> = sync.candidates.clone();
    if opts.admit_sync_peak
        && let Some((i, &v)) = sync
            .ccf2
            .iter()
            .enumerate()
            .max_by(|a, b| a.1.partial_cmp(b.1).unwrap_or(core::cmp::Ordering::Equal))
        && v > 0.0
    {
        let f = (i + 1) as f32 * timing.df;
        if !cands
            .iter()
            .any(|c| (c.freq_hz - f).abs() < 0.5 * timing.df)
        {
            // Its lag is not kept in the list; take the one `ccf_22` found for the point.
            cands.push(Sync22 {
                snr: 0.0,
                lag: sync.lags[i],
                xdt: sync.lags[i] as f32 * timing.dtstep,
                freq_hz: f,
            });
        }
    }
    // DIVERGENCE (#551), when asked: the candidates of a sync on the unsmoothed spectrogram, tried first.
    for &(c, drift_hz) in pre {
        if !gate.proceed() {
            return seen;
        }
        if inside_decoded(&seen, c.freq_hz) {
            continue;
        }
        if let Some(d) = loops(&c, drift_hz) {
            push_unique(&mut seen, d, tol, nsps as i64, on_result);
        }
    }
    for c in cands {
        if !gate.proceed() {
            return seen;
        }
        if inside_decoded(&seen, c.freq_hz) {
            continue;
        }
        let cand = SyncCandidate {
            start_sample: start_of(c.lag),
            freq_hz: c.freq_hz,
            score: c.snr,
        };
        if pre
            .iter()
            .any(|(r, _)| r.start_sample == cand.start_sample && r.freq_hz == cand.freq_hz)
        {
            continue;
        }
        // Upstream's candidate list carries no drift: `q65_loops` takes the module's `drift`, the one `q65_ccf_22` set
        // for the best point near `nfqso` (`drift = df * idrift_best`, `q65.f90:946`), for every candidate. Kept; it is what Max Drift's narrow
        // `nfqso +- ntol` window assumes (one signal).
        if let Some(d) = loops(&cand, sync.drift) {
            push_unique(&mut seen, d, tol, nsps as i64, on_result);
        }
    }
    seen
}
