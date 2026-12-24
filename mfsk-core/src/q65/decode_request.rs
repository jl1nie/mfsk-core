//! `DecodeRequest`/`SniperRequest`-style builder for Q65 (issue #204).
//!
//! Mirrors the shape and philosophy of `crate::msg::decode_request`
//! (issue #191) — a single builder per search shape instead of the
//! pre-#191-style `_with_ap`/`_for`/`_with_ap_list_for` suffix
//! explosion `q65::rx` used to expose as 15 separate public functions.
//!
//! Q65 can't just implement `FrameDecodable` and reuse
//! `msg::decode_request::{DecodeRequest, SniperRequest}` directly: those
//! types hardcode `audio: &'a [i16]`, but every Q65 rx function (and the
//! FFI layer wrapping it) operates on `&[f32]` PCM — WSJT-X's own Q65
//! decoder works in float throughout, unlike the WSJT77-family modes'
//! integer path. Q65 also has a `decode_multi_period_for` shape
//! ([`MultiPeriodRequest`]) that takes *multiple* audio buffers
//! (`&[&[f32]]`, one per T/R slot), not a single one — a fundamentally
//! different input shape than either `DecodeRequest` or `SniperRequest`.
//! Hence dedicated builder types here rather than a generic
//! `DecodeRequest<P>` extension.
//!
//! Three builders, matching the three input shapes `q65::rx` used to
//! expose per-function:
//! - [`DecodeRequest`] — wide-band scan (`decode_scan*` family).
//! - [`SniperRequest`] — single known `(start_sample, base_freq_hz)`
//!   (`decode_at*` family). Built via [`DecodeRequest::sniper`], same
//!   convention as `msg::decode_request::DecodeRequest::sniper`.
//! - [`MultiPeriodRequest`] — averaged multi-slot decode
//!   (`decode_multi_period*` family).
//!
//! Capabilities (`.ap_hint()` / `.ap_list()` / `.fading()`) are plain
//! inherent methods, not capability-gated marker traits like
//! `SupportsWideBandAp`: every Q65 sub-mode supports every capability
//! uniformly (unlike FT8/FT4/FST4, whose capability set genuinely
//! differs per protocol), so there is no invalid combination to guard
//! against at the type level. `.ap_list()` and `.fading()` are mutually
//! exclusive in the underlying engine (no `q65::rx` function ever
//! combined AP-list template matching with the fast-fading metric);
//! `.decode()` resolves precedence as ap_list > fading > ap_hint > plain,
//! documented on each builder's `decode()`.

// Since 0.13 the wide-band request is the engine's: `crate::decoder::Decoder` is
// the decode API and this is reached only through `internal-testing`, so
// its builders are dead in a build without it.
#![cfg_attr(not(any(test, feature = "internal-testing")), allow(dead_code))]
// `SniperRequest` is deprecated (its decode is `decode_candidate`); this module is where it and its constructors live.
#![allow(deprecated)]

#[cfg(not(feature = "std"))]
#[allow(unused_imports)]
// needed with no std in the graph; a dep linking std (the dev-only rustfft) makes f32's own methods shadow it
use num_traits::Float;

use alloc::sync::Arc;
use alloc::vec::Vec;
use core::marker::PhantomData;

use crate::engine::Protocol;
use crate::engine::protocol::DecodeContext;
use crate::fec::qra::FadingModel;
use crate::msg::ApHint;
use crate::msg::hash_table::CallsignHashTable;

use super::Q65Result;
use super::rx::{MaxDrift, Q65Ap, Q65Passes};
use super::search::SearchParams;
use crate::engine::alignment::Alignment;

/// The q3 decode's F Tol when none is given: the `jt9` CLI's fixed Q65
/// `ntol` (`jt9_params_init.f90`, `params%ntol = 10 ! Q65 hard`).
pub const DEFAULT_FTOL_HZ: f32 = 10.0;
use crate::engine::{FrameLayout, ModulationParams};

/// Build a [`DecodeContext`] from an optional caller-supplied hash
/// table, without cloning the table's contents — `Arc::clone` is a
/// refcount bump regardless of how many entries the table holds, so
/// this is cheap to call once per `decode()` even for a session-long
/// table that's grown to hundreds of entries.
pub(crate) fn ctx_from_hash_table(hash_table: Option<&Arc<CallsignHashTable>>) -> DecodeContext {
    DecodeContext {
        callsign_hash_table: hash_table
            .map(|ht| Arc::clone(ht) as Arc<dyn core::any::Any + Send + Sync>),
    }
}

/// Protocols usable with the Q65 builders — sealed to the Q65 sub-mode
/// ZSTs (`Q65a15`, `Q65a30`, …). Every one of `q65::rx`'s functions
/// this module wraps assumes Q65's specific 65-tone / GF(64) / 22-sync
/// frame shape; a marker (rather than bounding directly on
/// `ModulationParams`) stops a non-Q65 `Protocol` impl from compiling
/// against these builders and silently producing garbage.
pub trait Q65SubMode: Protocol + crate::engine::tx::FskWaveform {}

impl Q65SubMode for super::Q65a15 {}
impl Q65SubMode for super::Q65a30 {}
impl Q65SubMode for super::Q65a60 {}
impl Q65SubMode for super::Q65b60 {}
impl Q65SubMode for super::Q65c60 {}
impl Q65SubMode for super::Q65d60 {}
impl Q65SubMode for super::Q65e60 {}
impl Q65SubMode for super::Q65d120 {}
impl Q65SubMode for super::Q65e120 {}
impl Q65SubMode for super::Q65a300 {}

/// Wide-band Q65 decode request: search `nominal_start_sample` ±
/// `params.time_tolerance_early_sec`/`_late_sec` across `params.freq_min_hz
/// ..params.freq_max_hz` for every candidate signal. Construct with
/// [`DecodeRequest::new`], chain builder methods, call
/// [`DecodeRequest::decode`].
///
/// Replaces `q65::rx`'s `decode_scan`/`decode_scan_default`/
/// `decode_scan_with_passes_for`/`decode_scan_with_ap`/`decode_scan_with_ap_for`/
/// `decode_scan_fading_for`/`decode_scan_with_ap_list_for` (issue #204).
pub struct DecodeRequest<'a, P: Q65SubMode> {
    audio: &'a [f32],
    sample_rate: u32,
    nominal_start_sample: usize,
    params: SearchParams,
    /// Set via [`DecodeRequest::eme_delay`].
    eme_delay: bool,
    /// Set via [`DecodeRequest::rx_freq`].
    rx_freq: Option<f32>,
    /// Set via [`DecodeRequest::ftol`].
    ftol: f32,
    passes: Q65Passes<'a>,
    ap_hint: Option<&'a ApHint>,
    /// Set via [`DecodeRequest::depth`].
    depth: super::rx::GridDepth,
    /// Set via [`DecodeRequest::pileup`].
    pileup: bool,
    /// Set via [`DecodeRequest::max_drift`]; 0 is off.
    max_drift: u32,
    /// Set via [`DecodeRequest::unsmoothed_sync`].
    unsmoothed_sync: bool,
    /// Set via [`DecodeRequest::admit_sync_peak`].
    admit_sync_peak: bool,
    ap_list: Option<&'a [[i32; 63]]>,
    fading: Option<(FadingModel, f32)>,
    /// Set via [`DecodeRequest::on_result`] — see that method's doc
    /// comment for the delivery-order/dedup contract.
    on_result: Option<&'a (dyn Fn(&Q65Result) + Sync)>,
    /// Set via [`DecodeRequest::hash_table`] — resolves `<...>`
    /// hashed-callsign placeholders (WSJT-X Type 4). `None` by
    /// default: `<...>` stays unresolved, matching every `q65::rx`
    /// entry point's pre-existing behavior.
    hash_table: Option<Arc<CallsignHashTable>>,
    /// Set via [`DecodeRequest::budget`].
    budget: Option<crate::engine::frame::BudgetCheck<'a>>,
    _marker: PhantomData<P>,
}

impl<'a, P: Q65SubMode> DecodeRequest<'a, P> {
    pub fn new(
        audio: &'a [f32],
        sample_rate: u32,
        nominal_start_sample: usize,
        params: SearchParams,
    ) -> Self {
        Self {
            audio,
            sample_rate,
            nominal_start_sample,
            params,
            eme_delay: false,
            rx_freq: None,
            ftol: DEFAULT_FTOL_HZ,
            passes: Q65Passes::default(),
            ap_hint: None,
            depth: super::rx::GridDepth::Fast,
            pileup: false,
            max_drift: 0,
            unsmoothed_sync: false,
            admit_sync_peak: false,
            ap_list: None,
            fading: None,
            on_result: None,
            hash_table: None,
            budget: None,
            _marker: PhantomData,
        }
    }

    /// Single-target narrow-band request at a known alignment. Same
    /// convention as `crate::msg::decode_request::DecodeRequest::sniper`.
    pub fn sniper(
        audio: &'a [f32],
        sample_rate: u32,
        start_sample: usize,
        base_freq_hz: f32,
    ) -> SniperRequest<'a, P> {
        SniperRequest::new(audio, sample_rate, start_sample, base_freq_hz)
    }

    /// A-priori callsign/grid/report hint applied to every candidate.
    /// Empirically gains 2-4 dB at threshold; see `decode_at_with_ap_for`'s
    /// former docs.
    pub fn ap_hint(mut self, hint: &'a ApHint) -> Self {
        self.ap_hint = Some(hint);
        self
    }

    /// WSJT-X 3.2's **Q65 Pileup** mode (`q65PileupDecodeFlag`,
    /// `lq65pileup`): an [`Self::ap_hint`] naming both callsigns and
    /// nothing after them leaves the spare 78th bit free, so a reply
    /// carrying the "copied last Tx" flag
    /// ([`Q65Result::copied_last_tx`]) still matches it (`q65_ap.f90`,
    /// iaptype 3). Off by default, as outside that mode.
    /// WSJT-X's `ndepth & 3` for the `(Δf, Δt, b90)` grid search
    /// (`q65_decode.f90:183-188`, `q65_loops.f90:27-40`). Default `Fast`,
    /// the `jt9 -d 1` the 0.12 request always ran.
    pub fn depth(mut self, depth: super::rx::GridDepth) -> Self {
        self.depth = depth;
        self
    }

    pub fn pileup(mut self, on: bool) -> Self {
        self.pileup = on;
        self
    }

    fn ap(&self) -> Option<Q65Ap<'a>> {
        self.ap_hint.map(|hint| Q65Ap {
            hint,
            pileup: self.pileup,
            blank_free: false,
        })
    }

    /// Upstream's own AP pass lists (`Decoder<Q65*>` builds them from the station and QSO). [`Self::ap_hint`], when set,
    /// replaces them.
    pub(crate) fn ap_passes(mut self, passes: Q65Passes<'a>) -> Self {
        self.passes = passes;
        self
    }

    /// WSJT-X's **Max Drift** (`sbMaxDrift`, 0..50 in steps of 5; off by
    /// default, as upstream's is): search a linear tone drift of up to
    /// `bins` spectrum bins (one bin = one baud) across the frame at
    /// every sync candidate (`q65_ccf_22`), then take the drift found out
    /// of the grid decode (`q65_loops`' `twkfreq`, `a(2)=-0.5*drift`) —
    /// for the microwave and EME paths where Doppler and oscillator
    /// drift smear the tones across the period.
    ///
    /// The search costs `2*bins+1` times the plain one per bin; upstream
    /// narrows its window to `nfqso ± ntol` when this is on, so narrow
    /// [`SearchParams`]' frequency window to match. Applies to the plain
    /// and [`Self::ap_hint`] scans; `.ap_list()` and `.fading()` ignore it.
    ///
    /// **Deliberate divergence from WSJT-X v3.3.0-beta13 (Issue #797):** there `q65_decode.f90:377` sets a local
    /// variable, so `state%max_drift` stays 0 and `jt9`'s Max Drift does nothing; this search runs as the lines intend
    /// (about 2 dB ahead on A60 at 4 Hz/min or more, `q65/u6`).
    pub fn max_drift(mut self, bins: u32) -> Self {
        self.max_drift = bins;
        self
    }

    /// WSJT-X's **EME delay** ("Decode at 52 s", `emedelay=2.5`): the
    /// search reaches +5.5 s past the nominal start, or +4.0 s on Q65-15
    /// ([`super::search::eme_delay_late_sec`], `q65.f90:129-130`), instead
    /// of the default +1.0 s — for the ~2.5 s Earth-Moon-Earth round
    /// trip. Off by default, as in WSJT-X's GUI. Widens the caller's
    /// `SearchParams` late edge, never narrows it.
    pub fn eme_delay(mut self, on: bool) -> Self {
        self.eme_delay = on;
        self
    }

    /// `params` with [`Self::eme_delay`] applied.
    fn search_params(&self) -> SearchParams {
        let mut p = self.params;
        if self.eme_delay {
            p.time_tolerance_late_sec = p
                .time_tolerance_late_sec
                .max(super::search::eme_delay_late_sec::<P>());
        }
        p
    }

    /// Full-AP list decoding against a pre-encoded candidate set (e.g.
    /// [`super::standard_qso_codewords`]).
    ///
    /// With [`Self::rx_freq`] this is WSJT-X's **q3** decode
    /// (`q65_dec0`'s list branch): the 85-symbol sync of every candidate
    /// against the symbol spectra within [`Self::ftol`] of the Rx
    /// frequency (`q65_ccf_85`), then list decoding with the fast-fading
    /// metric at the best one (`q65_dec_q3`). It runs first, and the scan
    /// (plain, [`Self::ap_hint`] or [`Self::fading`]) runs after it for
    /// the rest of the band, as upstream's candidate loop does.
    ///
    /// Without [`Self::rx_freq`] it is this crate's own scan: template
    /// matching (AWGN metric) at every coarse candidate, instead of the
    /// scan's decode — kept for callers with no Rx frequency. **This
    /// branch is a crate-native extension, not present upstream**:
    /// upstream's list decode only ever runs as q3, gated on knowing
    /// the Rx frequency (issue #522). It is not a defect — the two
    /// branches simply serve different callers — but a reader auditing
    /// this method against `q65_dec0` should not expect a 1:1 match
    /// when `.rx_freq()` is unset.
    pub fn ap_list(mut self, candidates: &'a [[i32; 63]]) -> Self {
        self.ap_list = Some(candidates);
        self
    }

    /// DIVERGENCE from WSJT-X (#551), off by default: also sync on the unsmoothed spectrogram first, before the
    /// smoothed one `q65_ccf_22` uses. Gains up to 3.5 dB on `q65sim` AWGN D/E; no gain on real recordings (#794).
    pub fn unsmoothed_sync(mut self, on: bool) -> Self {
        self.unsmoothed_sync = on;
        self
    }

    /// DIVERGENCE from WSJT-X (#552), off by default: the sync curve's highest point is a candidate even when it is
    /// below `q65_ccf_22`'s SNR 6.
    pub fn admit_sync_peak(mut self, on: bool) -> Self {
        self.admit_sync_peak = on;
        self
    }

    /// `q3_hit`: the frequency of a q3 decode made first. Upstream then skips `q65_dec0`'s `q012` and `q65_loops` at
    /// `nfqso` (`idec >= 0`, `go to 100`) and the candidates inside that decode's band.
    fn scan_options<'h>(&self, q3_hit: &'h [f32]) -> super::dec0::ScanOptions<'h> {
        super::dec0::ScanOptions {
            rx: self.rx_freq.map(|nfqso| super::dec0::RxWindow {
                nfqso,
                ntol: self.ftol,
            }),
            unsmoothed_sync: self.unsmoothed_sync,
            admit_sync_peak: self.admit_sync_peak,
            skip_rx_stage: !q3_hit.is_empty(),
            decoded_freqs: q3_hit,
            ..Default::default()
        }
    }

    /// The Rx frequency (tone 0), WSJT-X's `nfqso`: where [`Self::ap_list`]'s q3 decode looks and where `q65_dec0`
    /// first decodes: `q65_dec_q012`, then `q65_loops`, at the best `q65_ccf_22` point within [`Self::ftol`] of it,
    /// before the candidate list (about 1-1.8 dB on C/D/E against no Rx frequency). Not setting it is the wide-band scan.
    pub fn rx_freq(mut self, hz: f32) -> Self {
        self.rx_freq = Some(hz);
        self
    }

    /// WSJT-X's F Tol (`ntol`) around [`Self::rx_freq`]. Default
    /// [`DEFAULT_FTOL_HZ`].
    pub fn ftol(mut self, hz: f32) -> Self {
        self.ftol = hz;
        self
    }

    /// Fast-fading metric for Doppler-spread channels (microwave EME,
    /// fast scatter). `b90_ts` is spread-bandwidth × symbol period;
    /// `model` selects Gaussian (libration-limited EME, default in
    /// WSJT-X) or Lorentzian (heavier-tail scattering) calibration.
    pub fn fading(mut self, model: FadingModel, b90_ts: f32) -> Self {
        self.fading = Some((model, b90_ts));
        self
    }

    /// Fire `cb` once per candidate as it's accepted, *in addition to*
    /// (not instead of) `decode()`'s own returned `Vec` — purely
    /// additive streaming delivery alongside the existing batch
    /// result, same shape as
    /// `crate::msg::decode_request::DecodeRequest::on_result` (see
    /// that method's doc comment and `docs/reference/LIBRARY.md`'s
    /// "public decode entry point" section for the full portability
    /// rationale — synchronous callback, not async/channel, so
    /// `mfsk-core`'s engine layers stay usable on `no_std` targets).
    ///
    /// **Delivery order/dedup contract**: `q65::rx`'s scan loops
    /// (`decode_scan_with_passes_for`/`decode_scan_with_ap_for`/
    /// `decode_scan_fading_for`/`decode_scan_with_ap_list_for`) are
    /// sequential and dedup-then-push, with no early exit — `cb`
    /// fires exactly once per result that ends up in the returned
    /// `Vec`, in the same order. No divergence mechanism exists here
    /// (unlike FT8's parallel single-pass strategy).
    pub fn on_result(mut self, cb: &'a (dyn Fn(&Q65Result) + Sync)) -> Self {
        self.on_result = Some(cb);
        self
    }

    /// Session [`CallsignHashTable`] to resolve `<...>` hashed-callsign
    /// (WSJT-X Type 4) placeholders. `None` by default — matches every
    /// `q65::rx` entry point's pre-existing behavior of leaving them
    /// unresolved. `Arc`-shared so passing the same table into repeated
    /// `decode()` calls across a session is a cheap refcount bump, not
    /// a table clone; the caller owns the table's lifecycle and grows
    /// it across the session as standard-format calls are heard.
    pub fn hash_table(mut self, ht: Arc<CallsignHashTable>) -> Self {
        self.hash_table = Some(ht);
        self
    }

    /// Resolves to `decode_scan_with_ap_list_for` if [`Self::ap_list`]
    /// was set, else `decode_scan_fading_for` if [`Self::fading`] was
    /// set (carrying any `.ap_hint()` along), else
    /// `decode_scan_with_ap_for`/`decode_scan_with_passes_for` depending on
    /// [`Self::ap_hint`].
    pub fn decode(&self) -> Vec<Q65Result> {
        self.decode_reported().0
    }

    /// Stop the scan when `check` returns `false`: polled once per candidate
    /// before it is tried, in either sync's candidate list. A candidate already
    /// running finishes, and the coarse search is not cut (#593).
    pub fn budget(mut self, check: crate::engine::frame::BudgetCheck<'a>) -> Self {
        self.budget = Some(check);
        self
    }

    /// [`Self::decode`], whether the budget ([`Self::budget`]) said stop at least
    /// once (`false` without a budget), and how many candidates the first coarse
    /// search kept (`SlotResult::candidates`, #697).
    pub fn decode_reported(&self) -> (Vec<Q65Result>, bool, Option<u32>) {
        let gate = crate::engine::pipeline::BudgetGate::new(self.budget);
        let ctx = ctx_from_hash_table(self.hash_table.as_ref());

        // Front-pad with silence so a frame starting up to
        // `time_tolerance_early_sec` *before* `nominal_start_sample` still
        // has a non-negative index (issue #283). Without it the coarse
        // search clamps `row_min` at 0 and never scores such a frame,
        // while real `jt9` decodes it from the part that landed inside
        // the slot: measured on a `q65sim` Δt sweep, `jt9 -3 -p 15 -b A`
        // decoded Δt = −1.0 s where this crate's low edge sat at
        // exactly `−nominal`, the clamp's signature.
        //
        // Padding rather than signed start indices throughout: the
        // leading silence *is* the erasure, so every
        // `extract_*_energies` keeps its unsigned arithmetic and
        // full-frame bounds check untouched. WSJT-X gets there
        // differently — it scores the hypothesis and skips
        // out-of-buffer terms inline (`xcor.f90:49-50`) — but the
        // numerics come out the same.
        //
        // Done here rather than in `q65::rx`'s four scan entries
        // because this is the only public path into them, and the
        // `on_result` callback has to see translated coordinates too.
        let pad = {
            let want = (self.params.time_tolerance_early_sec.max(0.0) * self.sample_rate as f32)
                .round() as usize;
            want.saturating_sub(self.nominal_start_sample)
        };
        let padded: Option<Vec<f32>> = (pad > 0).then(|| {
            let mut v = alloc::vec![0.0f32; pad];
            v.extend_from_slice(self.audio);
            v
        });
        let audio: &[f32] = padded.as_deref().unwrap_or(self.audio);
        let nominal = self.nominal_start_sample + pad;

        // Translate a result from padded coordinates back to the
        // caller's. `start_sample` is a `usize` and has nowhere to put
        // a negative, so it saturates at 0 and `dt_sec` is the field
        // that keeps the sign for a signal starting before nominal.
        //
        // dt is measured *from the nominal start*, which is what every
        // consumer means by it. This used to read
        // `(start_sample - pad) / sample_rate`, leaving
        // `nominal_start_sample` out — correct only when `pad` happened
        // to equal it, i.e. when `nominal_start_sample` was 0. With a
        // nominal of 0.5 s and a 1.0 s early tolerance the reported dt
        // came back 0.5 s high, and an early signal read as +0.0 rather
        // than -0.5 (#397).
        let sample_rate = self.sample_rate;
        let untranslate = move |r: &mut Q65Result| {
            // Both terms are in padded coordinates (`nominal` is
            // `nominal_start_sample + pad`), so the padding cancels.
            r.dt_sec = (r.start_sample as f32 - nominal as f32) / sample_rate as f32;
            r.start_sample = r.start_sample.saturating_sub(pad);
        };
        let wrapped;
        let on_result: Option<&(dyn Fn(&Q65Result) + Sync)> = match self.on_result {
            // Every result goes through `untranslate`, padded or not: it is
            // also what makes `dt_sec` relative to the nominal start. Gated
            // on `pad > 0` until 0.12.0, which left `dt_sec` measured from
            // the buffer's start whenever the nominal start was at least
            // the early tolerance in — Q65-60A at 1.0 s reported +1.95
            // for a frame 1.0 s late.
            Some(cb) => {
                wrapped = move |r: &Q65Result| {
                    let mut t = r.clone();
                    untranslate(&mut t);
                    cb(&t);
                };
                Some(&wrapped)
            }
            None => None,
        };

        let mut out = self.decode_dispatch(audio, nominal, on_result, &ctx, &gate);
        for r in &mut out {
            untranslate(r);
        }
        (out, gate.exhausted(), gate.candidates())
    }

    fn decode_dispatch(
        &self,
        audio: &[f32],
        nominal_start_sample: usize,
        on_result: Option<&(dyn Fn(&Q65Result) + Sync)>,
        ctx: &DecodeContext,
        gate: &crate::engine::pipeline::BudgetGate<'_>,
    ) -> Vec<Q65Result> {
        // The T/R period `twkfreq` normalises the drift over
        // (`npts=ntrperiod*12000`, centred at `x0=0.5*(npts+1)`), placed
        // by the nominal frame start's offset into it.
        let drift = (self.max_drift > 0).then(|| {
            let sr = self.sample_rate as f32;
            let len = <P as FrameLayout>::T_SLOT_S * sr;
            let start = nominal_start_sample as f32 - <P as FrameLayout>::TX_START_OFFSET_S * sr;
            MaxDrift {
                max_bins: self.max_drift,
                period_centre: start + 0.5 * (len - 1.0),
                period_len: len,
            }
        });
        if let (Some(codewords), Some(rx)) = (self.ap_list, self.rx_freq) {
            // q3 first, at the Rx frequency; then the scan for everything
            // else (`q65_decode.f90`: `q65_dec0` before the `icand` loop).
            let sr = self.sample_rate as f32;
            let q3 = super::q3::decode_q3_for::<P>(
                audio,
                self.sample_rate,
                super::q3::Q3Params {
                    rx_freq_hz: rx,
                    ftol_hz: self.ftol,
                    slot_start: nominal_start_sample as i64
                        - (<P as FrameLayout>::TX_START_OFFSET_S * sr) as i64,
                    late_sec: self.search_params().time_tolerance_late_sec,
                    drift_hz: 0.0,
                },
                codewords,
                ctx,
            );
            if let (Some(r), Some(cb)) = (&q3, on_result) {
                cb(r);
            }
            let hit: Vec<f32> = q3.iter().map(|r| r.freq_hz).collect();
            let rest = self.scan(
                audio,
                nominal_start_sample,
                drift,
                &hit,
                on_result,
                ctx,
                gate,
            );
            // The "w3sz" stage 5 (`q65_decode.f90:296-307`, `q65.f90:211-250`):
            // at Max Drift 50, when nothing decoded at the Rx frequency, the
            // q3 decode again on spectra with the drift `q65_ccf_22` found
            // there taken out. `q65_ccf_22` searches `nfqso ± ntol` alone
            // while the drift search is on (`q65.f90:486-489`).
            let near_rx = |r: &Q65Result| (r.freq_hz - rx).abs() <= self.ftol;
            let q3 = if q3.is_none() && self.max_drift == 50 && !rest.iter().any(near_rx) {
                let mut p = self.search_params();
                p.freq_min_hz = rx - self.ftol;
                p.freq_max_hz = rx + self.ftol;
                let nsps = (self.sample_rate as f32 * <P as ModulationParams>::SYMBOL_DT).round();
                let df = sr / nsps;
                let idrift = super::search::coarse_search_drift_for::<P>(
                    audio,
                    self.sample_rate,
                    nominal_start_sample,
                    &p,
                    self.max_drift,
                )
                .into_iter()
                .find(|(c, _)| (c.freq_hz - rx).abs() <= self.ftol)
                .map_or(0, |(_, d)| d);
                let r = (idrift != 0)
                    .then(|| {
                        super::q3::decode_q3_for::<P>(
                            audio,
                            self.sample_rate,
                            super::q3::Q3Params {
                                rx_freq_hz: rx,
                                ftol_hz: self.ftol,
                                slot_start: nominal_start_sample as i64
                                    - (<P as FrameLayout>::TX_START_OFFSET_S * sr) as i64,
                                late_sec: self.search_params().time_tolerance_late_sec,
                                drift_hz: df * idrift as f32,
                            },
                            codewords,
                            ctx,
                        )
                    })
                    .flatten();
                if let (Some(r), Some(cb)) = (&r, on_result) {
                    cb(r);
                }
                r
            } else {
                q3
            };
            let mut out: Vec<Q65Result> = q3.into_iter().collect();
            for r in rest {
                if !out.iter().any(|o| o.message == r.message) {
                    out.push(r);
                }
            }
            return out;
        }
        if let Some(candidates) = self.ap_list {
            return super::rx::decode_scan_with_ap_list_for::<P>(
                audio,
                self.sample_rate,
                nominal_start_sample,
                &self.search_params(),
                candidates,
                on_result,
                ctx,
                gate,
            );
        }
        self.scan(
            audio,
            nominal_start_sample,
            drift,
            &[],
            on_result,
            ctx,
            gate,
        )
    }

    /// The per-candidate scan: fading, AP hint or plain.
    fn scan(
        &self,
        audio: &[f32],
        nominal_start_sample: usize,
        drift: Option<MaxDrift>,
        q3_hit: &[f32],
        on_result: Option<&(dyn Fn(&Q65Result) + Sync)>,
        ctx: &DecodeContext,
        gate: &crate::engine::pipeline::BudgetGate<'_>,
    ) -> Vec<Q65Result> {
        if let Some((model, b90_ts)) = self.fading {
            return super::rx::decode_scan_fading_for::<P>(
                audio,
                self.sample_rate,
                nominal_start_sample,
                &self.search_params(),
                b90_ts,
                model,
                self.ap(),
                on_result,
                ctx,
                gate,
            );
        }
        match self.ap() {
            Some(hint) => super::rx::decode_scan_with_ap_for::<P>(
                audio,
                self.sample_rate,
                nominal_start_sample,
                &self.search_params(),
                self.depth,
                &self.scan_options(q3_hit),
                hint,
                drift,
                on_result,
                ctx,
                gate,
            ),
            // Empty lists (the default) are a scan with no AP.
            None => super::rx::decode_scan_with_passes_for::<P>(
                audio,
                self.sample_rate,
                nominal_start_sample,
                &self.search_params(),
                self.depth,
                &self.scan_options(q3_hit),
                self.passes,
                drift,
                on_result,
                ctx,
                gate,
            ),
        }
    }
}

/// Single-target Q65 decode request at a known `(start_sample,
/// base_freq_hz)` alignment. Construct with `DecodeRequest::sniper`
/// or [`SniperRequest::new`].
///
/// Replaces `q65::rx`'s `decode_at`/`decode_at_for`/
/// `decode_at_with_ap`/`decode_at_with_ap_for`/`decode_at_fading_for`/
/// `decode_at_with_ap_list_for` (issue #204).
#[deprecated(
    since = "0.17.0",
    note = "use `q65::decode_candidate::<P>(audio, sample_rate, &Q65Candidate::new(Alignment::new(start_sample, freq_hz)))`"
)]
pub struct SniperRequest<'a, P: Q65SubMode> {
    audio: &'a [f32],
    sample_rate: u32,
    start_sample: usize,
    base_freq_hz: f32,
    ap_hint: Option<&'a ApHint>,
    /// Set via [`DecodeRequest::pileup`].
    pileup: bool,
    ap_list: Option<&'a [[i32; 63]]>,
    fading: Option<(FadingModel, f32)>,
    /// Set via [`SniperRequest::on_result`] — see
    /// [`DecodeRequest::on_result`]'s doc comment for the delivery-
    /// order/dedup contract (this request always yields at most one
    /// result, so `cb` fires 0 or 1 times, simultaneously with
    /// `decode()`'s own return — kept for API consistency with
    /// [`DecodeRequest`]/[`MultiPeriodRequest`], not because it buys
    /// a timing head start here).
    on_result: Option<&'a (dyn Fn(&Q65Result) + Sync)>,
    /// See [`DecodeRequest::hash_table`].
    hash_table: Option<Arc<CallsignHashTable>>,
    _marker: PhantomData<P>,
}

impl<'a, P: Q65SubMode> core::fmt::Debug for SniperRequest<'a, P> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("SniperRequest")
            .field("audio_len", &self.audio.len())
            .field("sample_rate", &self.sample_rate)
            .field("start_sample", &self.start_sample)
            .field("base_freq_hz", &self.base_freq_hz)
            .field("pileup", &self.pileup)
            .finish_non_exhaustive()
    }
}

impl<'a, P: Q65SubMode> SniperRequest<'a, P> {
    pub fn new(audio: &'a [f32], sample_rate: u32, start_sample: usize, base_freq_hz: f32) -> Self {
        Self {
            audio,
            sample_rate,
            start_sample,
            base_freq_hz,
            ap_hint: None,
            pileup: false,
            ap_list: None,
            fading: None,
            on_result: None,
            hash_table: None,
            _marker: PhantomData,
        }
    }

    /// See `DecodeRequest::ap_hint`.
    pub fn ap_hint(mut self, hint: &'a ApHint) -> Self {
        self.ap_hint = Some(hint);
        self
    }

    /// See `DecodeRequest::pileup`.
    pub fn pileup(mut self, on: bool) -> Self {
        self.pileup = on;
        self
    }

    /// Full-AP list decoding against a pre-encoded candidate set, at the
    /// known target carrier (`Self::new`'s `target_freq`).
    ///
    /// **A crate-native extension, not a 1:1 port** (issue #522):
    /// upstream has no sniper mode at all, so there is no `q65_ccf_85`/q3
    /// counterpart to run here — unlike `DecodeRequest::ap_list`, which
    /// *can* reach the real q3 decode via `DecodeRequest::rx_freq`, this
    /// method always runs the crate's own template matching (AWGN metric)
    /// at the target carrier. See that method's doc comment for the
    /// upstream/crate-native split it documents.
    pub fn ap_list(mut self, candidates: &'a [[i32; 63]]) -> Self {
        self.ap_list = Some(candidates);
        self
    }

    /// See `DecodeRequest::fading`.
    pub fn fading(mut self, model: FadingModel, b90_ts: f32) -> Self {
        self.fading = Some((model, b90_ts));
        self
    }

    /// See `DecodeRequest::on_result` and this struct's `on_result`
    /// field doc comment for why this fires at most once here.
    pub fn on_result(mut self, cb: &'a (dyn Fn(&Q65Result) + Sync)) -> Self {
        self.on_result = Some(cb);
        self
    }

    /// See `DecodeRequest::hash_table`.
    pub fn hash_table(mut self, ht: Arc<CallsignHashTable>) -> Self {
        self.hash_table = Some(ht);
        self
    }

    /// Precedence: ap_list > fading (+ ap_hint) > ap_hint > plain — see
    /// `DecodeRequest::decode`.
    ///
    /// The one decode lives in [`super::decode_candidate`]: this builds its arguments.
    pub fn decode(&self) -> Option<Q65Result> {
        let mut cand =
            super::Q65Candidate::new(Alignment::new(self.start_sample, self.base_freq_hz))
                .pileup(self.pileup);
        cand.ap_hint = self.ap_hint;
        cand.ap_list = self.ap_list;
        cand.fading = self.fading;
        cand.hash_table = self.hash_table.clone();
        let result = super::decode_candidate::<P>(self.audio, self.sample_rate, &cand);
        if let (Some(cb), Some(r)) = (self.on_result, &result) {
            cb(r);
        }
        result
    }
}

/// Multi-period averaging Q65 decode request: maintains an EMA
/// spectrogram across `audio_slots` (one buffer per T/R period) and
/// decodes against energies averaged over all slots seen so far at
/// each surviving candidate — the strategy that lets ionoscatter and
/// weak EME signals decode when single-period BP/fading cannot.
///
/// Replaces `q65::rx`'s `decode_multi_period`/`decode_multi_period_for`
/// (issue #204). Unlike [`DecodeRequest`]/[`SniperRequest`], only
/// `.ap_list()` is meaningful here — multi-period decode always tries
/// the fading + plain ladder internally regardless (see
/// `decode_multi_period_for`'s former docs), so there is no
/// `.fading()`/`.ap_hint()` to set.
pub struct MultiPeriodRequest<'a, P: Q65SubMode> {
    audio_slots: &'a [&'a [f32]],
    sample_rate: u32,
    nominal_start_sample: usize,
    params: SearchParams,
    /// Set via [`MultiPeriodRequest::eme_delay`].
    eme_delay: bool,
    ap_list: Option<&'a [[i32; 63]]>,
    /// Set via [`MultiPeriodRequest::rx_freq`].
    rx_freq: Option<f32>,
    /// Set via [`MultiPeriodRequest::ftol`].
    ftol: f32,
    /// Set via [`MultiPeriodRequest::on_result`] — see
    /// [`DecodeRequest::on_result`]'s doc comment for the general
    /// contract. Here, `cb` fires once per *slot* that yields an
    /// accepted (non-duplicate) decode — a natural streaming unit for
    /// multi-period EME/ionoscatter decode, where each T/R period's
    /// own result (if any) is worth surfacing as soon as that period
    /// finishes, rather than waiting for every slot in `audio_slots`.
    on_result: Option<&'a (dyn Fn(&Q65Result) + Sync)>,
    /// See [`DecodeRequest::hash_table`].
    hash_table: Option<Arc<CallsignHashTable>>,
    /// See [`MultiPeriodRequest::averaged_ap_list`].
    averaged_ap_list: bool,
    /// See [`MultiPeriodRequest::averaging_ladder`].
    averaging_ladder: bool,
    /// See [`DecodeRequest::unsmoothed_sync`].
    unsmoothed_sync: bool,
    /// See [`DecodeRequest::admit_sync_peak`].
    admit_sync_peak: bool,
    _marker: PhantomData<P>,
}

impl<'a, P: Q65SubMode> MultiPeriodRequest<'a, P> {
    pub fn new(
        audio_slots: &'a [&'a [f32]],
        sample_rate: u32,
        nominal_start_sample: usize,
        params: SearchParams,
    ) -> Self {
        Self {
            audio_slots,
            sample_rate,
            nominal_start_sample,
            params,
            eme_delay: false,
            ap_list: None,
            rx_freq: None,
            ftol: DEFAULT_FTOL_HZ,
            on_result: None,
            hash_table: None,
            averaged_ap_list: false,
            averaging_ladder: false,
            unsmoothed_sync: false,
            admit_sync_peak: false,
            _marker: PhantomData,
        }
    }

    /// DIVERGENCE from WSJT-X (not in `q65_decode.f90`): with [`Self::ap_list`], the AP-list decode on narrow
    /// energies averaged over the periods, at each candidate of the averaged sync. Off by default.
    pub fn averaged_ap_list(mut self, on: bool) -> Self {
        self.averaged_ap_list = on;
        self
    }

    /// DIVERGENCE from WSJT-X (not in `q65_decode.f90`): fast-fading {3, 8, 15} x {Gaussian, Lorentzian} and plain
    /// BP over narrow energies averaged over the periods, at each candidate of the averaged sync. Off by default.
    pub fn averaging_ladder(mut self, on: bool) -> Self {
        self.averaging_ladder = on;
        self
    }

    /// See [`DecodeRequest::unsmoothed_sync`].
    pub fn unsmoothed_sync(mut self, on: bool) -> Self {
        self.unsmoothed_sync = on;
        self
    }

    /// See [`DecodeRequest::admit_sync_peak`].
    pub fn admit_sync_peak(mut self, on: bool) -> Self {
        self.admit_sync_peak = on;
        self
    }

    /// WSJT-X's **EME delay** ("Decode at 52 s", `emedelay=2.5`): the
    /// search reaches +5.5 s past the nominal start, or +4.0 s on Q65-15
    /// ([`super::search::eme_delay_late_sec`], `q65.f90:129-130`), instead
    /// of the default +1.0 s — for the ~2.5 s Earth-Moon-Earth round
    /// trip. Off by default, as in WSJT-X's GUI. Widens the caller's
    /// `SearchParams` late edge, never narrows it.
    pub fn eme_delay(mut self, on: bool) -> Self {
        self.eme_delay = on;
        self
    }

    /// `params` with [`Self::eme_delay`] applied.
    fn search_params(&self) -> SearchParams {
        let mut p = self.params;
        if self.eme_delay {
            p.time_tolerance_late_sec = p
                .time_tolerance_late_sec
                .max(super::search::eme_delay_late_sec::<P>());
        }
        p
    }

    /// See [`DecodeRequest::ap_list`]. Tried first (WSJT-X's `iavg=1`
    /// q3 path) at every slot before falling back to the fading/plain
    /// ladder.
    pub fn ap_list(mut self, candidates: &'a [[i32; 63]]) -> Self {
        self.ap_list = Some(candidates);
        self
    }

    /// The Rx frequency (tone 0), WSJT-X's `nfqso`. With
    /// [`Self::ap_list`] it turns on WSJT-X's **`iavg=1` q3 decode**
    /// (`q65_decode.f90:520-533`): from the second slot on, the 85-symbol
    /// sync of every candidate message against the running average of the
    /// slots' symbol spectra (`s1a`, weight `1/min(navg, 4)`) within
    /// [`Self::ftol`] of this frequency (`q65_ccf_85`), then list decoding
    /// at the best one — tried before the fading/plain ladder, and at most
    /// one result a slot as everywhere in this request. Without it,
    /// `.ap_list()` keeps the crate's own template matching.
    pub fn rx_freq(mut self, hz: f32) -> Self {
        self.rx_freq = Some(hz);
        self
    }

    /// WSJT-X's F Tol (`ntol`) around [`Self::rx_freq`]. Default
    /// [`DEFAULT_FTOL_HZ`].
    pub fn ftol(mut self, hz: f32) -> Self {
        self.ftol = hz;
        self
    }

    /// See this struct's `on_result` field doc comment for the
    /// per-slot delivery unit this type uses.
    pub fn on_result(mut self, cb: &'a (dyn Fn(&Q65Result) + Sync)) -> Self {
        self.on_result = Some(cb);
        self
    }

    /// See [`DecodeRequest::hash_table`].
    pub fn hash_table(mut self, ht: Arc<CallsignHashTable>) -> Self {
        self.hash_table = Some(ht);
        self
    }

    pub fn decode(&self) -> Vec<Q65Result> {
        let ctx = ctx_from_hash_table(self.hash_table.as_ref());
        // `dt_sec` from the nominal start, as [`DecodeRequest::decode`]
        // reports it (#397); this path returned it from the buffer's start.
        let (nominal, sr) = (self.nominal_start_sample, self.sample_rate);
        let relative = move |r: &mut Q65Result| {
            r.dt_sec = (r.start_sample as f32 - nominal as f32) / sr as f32;
        };
        let wrapped;
        let on_result: Option<&(dyn Fn(&Q65Result) + Sync)> = match self.on_result {
            Some(cb) => {
                wrapped = move |r: &Q65Result| {
                    let mut t = r.clone();
                    relative(&mut t);
                    cb(&t);
                };
                Some(&wrapped)
            }
            None => None,
        };
        let mut out = super::rx::decode_multi_period_for::<P>(
            self.audio_slots,
            self.sample_rate,
            self.nominal_start_sample,
            &self.search_params(),
            self.ap_list,
            self.ap_list
                .and(self.rx_freq)
                .map(|rx| super::q3::Q3Params {
                    rx_freq_hz: rx,
                    ftol_hz: self.ftol,
                    slot_start: self.nominal_start_sample as i64
                        - (<P as FrameLayout>::TX_START_OFFSET_S * self.sample_rate as f32) as i64,
                    late_sec: self.search_params().time_tolerance_late_sec,
                    drift_hz: 0.0,
                }),
            &super::rx::AvgOptions {
                scan: super::dec0::ScanOptions {
                    rx: self.rx_freq.map(|nfqso| super::dec0::RxWindow {
                        nfqso,
                        ntol: self.ftol,
                    }),
                    unsmoothed_sync: self.unsmoothed_sync,
                    admit_sync_peak: self.admit_sync_peak,
                    ..Default::default()
                },
                averaged_ap_list: self.averaged_ap_list,
                averaging_ladder: self.averaging_ladder,
                ..Default::default()
            },
            on_result,
            &ctx,
        );
        for r in &mut out {
            relative(r);
        }
        out
    }
}
