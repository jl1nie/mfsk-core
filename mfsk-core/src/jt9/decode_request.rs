//! `DecodeRequest`/`SniperRequest` builder for JT9 (issue #403).
//!
//! Replaces the six `jt9::decode_*` free functions — `decode_scan`,
//! `decode_scan_default`, `decode_scan_with_depth`,
//! `decode_scan_streaming`, `decode_scan_streaming_with_depth` and
//! `decode_at` — whose names multiplied with every axis: adding
//! [`Jt9Depth`] alone had to add both `_with_depth` and
//! `_streaming_with_depth`. Same shape as
//! [`crate::q65::decode_request`], and for the same reason it is a
//! per-mode type rather than `crate::msg::decode_request`: JT9 decodes
//! `&[f32]` PCM, where the generic builder is fixed to `&[i16]`.

// Since 0.13 the wide-band request is the engine's: `crate::decoder::Decoder` is
// the decode API and this is reached only through `internal-testing`, so
// its builders are dead in a build without it.
#![cfg_attr(not(any(test, feature = "internal-testing")), allow(dead_code))]
// `SniperRequest` is deprecated (its decode is `decode_candidate`); this module is where it and its constructors live.
#![allow(deprecated)]

use alloc::vec::Vec;

use crate::msg::Jt72Message;

use super::Jt9Result;
use super::decode::Jt9Depth;
use super::search::{SearchParams, default_search_params};

/// Wide-band JT9 decode request, as `jt9_decode.f90` runs it: `sync9` scores every 0.732 Hz bin of
/// `params`' band, then the bins that pass its gates are tried upwards (the Rx window first, with
/// [`Self::narrow`]) through `softsym` (`downsam9` + `peakdt9` + `symspec2`) and Fano; a decode marks
/// the next 22 bins done. Of `params` only the band is read (#726).
///
/// ```no_run
/// # #[cfg(feature = "internal-testing")] {
/// use mfsk_core::__internal::jt9::DecodeRequest;
///
/// # let audio: Vec<f32> = vec![];
/// // `audio` is 720_000 f32 samples at 12 kHz (60 s slot).
/// for r in DecodeRequest::new(&audio, 12_000).decode() {
///     println!("{:+7.1} Hz  dt={:+.1}  {}", r.freq_hz, r.dt_sec, r.message);
/// }
/// # }
/// ```
pub struct DecodeRequest<'a> {
    audio: &'a [f32],
    sample_rate: u32,
    nominal_start_sample: usize,
    params: SearchParams,
    depth: Jt9Depth,
    narrow: Option<(f32, f32)>,
    low_sidelobes: bool,
    on_result: Option<&'a (dyn Fn(&Jt9Result) + Sync)>,
    budget: Option<crate::engine::frame::BudgetCheck<'a>>,
}

impl<'a> DecodeRequest<'a> {
    /// Scan the whole buffer with [`default_search_params`], nominal
    /// start at sample 0, [`Jt9Depth::default`].
    pub fn new(audio: &'a [f32], sample_rate: u32) -> Self {
        Self {
            audio,
            sample_rate,
            nominal_start_sample: 0,
            params: default_search_params(),
            depth: Jt9Depth::default(),
            narrow: None,
            low_sidelobes: false,
            on_result: None,
            budget: None,
        }
    }

    /// Single-target request at a known alignment. Same convention as
    /// [`crate::q65::DecodeRequest::sniper`].
    pub fn sniper(
        audio: &'a [f32],
        sample_rate: u32,
        start_sample: usize,
        base_freq_hz: f32,
    ) -> SniperRequest<'a> {
        SniperRequest::new(audio, sample_rate, start_sample, base_freq_hz)
    }

    /// Sample index where the slot nominally starts. [`Jt9Result::dt_sec`]
    /// is measured from here (#397). Default 0.
    pub fn nominal_start(mut self, sample: usize) -> Self {
        self.nominal_start_sample = sample;
        self
    }

    /// Search window and candidate cap. Default [`default_search_params`].
    pub fn params(mut self, params: SearchParams) -> Self {
        self.params = params;
        self
    }

    /// Fano cycle budget per candidate — WSJT-X's `-d` / "Decode Again"
    /// tiers. See [`Jt9Depth`] for the measured tradeoff; the default
    /// is `Fast`.
    pub fn depth(mut self, depth: Jt9Depth) -> Self {
        self.depth = depth;
        self
    }

    /// Fire `cb` once per candidate as it's accepted, *in addition to*
    /// (not instead of) `decode()`'s returned `Vec` — same shape as
    /// `crate::msg::decode_request::DecodeRequest::on_result`.
    ///
    /// **Delivery order/dedup contract**: the candidate loop is
    /// sequential with no early exit and no parallelism — `cb` fires
    /// exactly once per result that ends up in the returned `Vec`, in
    /// the same order. Candidates are tried in coarse-score-descending
    /// order, so `cb` tends to see stronger signals first; that is a
    /// correlation, not a guarantee.
    /// WSJT-X's Rx frequency and tolerance (`nfqso`, `ntol`): candidates
    /// within `tol_hz` of `rx_hz` that the wide scan's sync gates reject are
    /// tried again with the looser ones and the deepest Fano limit, as
    /// `jt9_decode.f90`'s `nqd = 1` pass does. Off by default.
    pub fn narrow(mut self, rx_hz: f32, tol_hz: f32) -> Self {
        self.narrow = Some((rx_hz, tol_hz));
        self
    }

    /// The Nuttall window on the spectra rows `sync9` scores (WSJT-X v3.3.0-beta11's Low sidelobes, `jt9 -l`, `ndepth` bit 256). Off by default, as in `jt9`.
    pub fn low_sidelobes(mut self, on: bool) -> Self {
        self.low_sidelobes = on;
        self
    }

    pub fn on_result(mut self, cb: &'a (dyn Fn(&Jt9Result) + Sync)) -> Self {
        self.on_result = Some(cb);
        self
    }

    /// Stop the scan when `check` returns `false`: polled once per candidate
    /// before it is tried. A candidate already running finishes, and the
    /// coarse search is not cut.
    pub fn budget(mut self, check: crate::engine::frame::BudgetCheck<'a>) -> Self {
        self.budget = Some(check);
        self
    }

    pub fn decode(&self) -> Vec<Jt9Result> {
        self.decode_reported().0
    }

    /// [`Self::decode`], whether the budget ([`Self::budget`]) said stop at least
    /// once (`false` without a budget), and how many bins the band pass may try (`ccfok`, taken
    /// before that pass, so it includes bins an Rx-window decode marked done; `None` if the budget
    /// stopped the scan in the Rx-window pass; `SlotResult::candidates`, #697).
    pub fn decode_reported(&self) -> (Vec<Jt9Result>, bool, Option<u32>) {
        self.decode_with_history(None)
    }

    pub(crate) fn decode_with_history(
        &self,
        soft: Option<&crate::engine::combining::Round>,
    ) -> (Vec<Jt9Result>, bool, Option<u32>) {
        let gate = crate::engine::pipeline::BudgetGate::new(self.budget);
        let rows = super::decode_scan_inner(
            self.audio,
            self.sample_rate,
            self.nominal_start_sample,
            &self.params,
            self.depth,
            self.narrow,
            self.low_sidelobes,
            self.on_result,
            &gate,
            soft,
        );
        (rows, gate.exhausted(), gate.candidates())
    }
}

/// Single-target JT9 decode at a known `(start_sample, base_freq_hz)`.
/// Construct with `DecodeRequest::sniper` or [`SniperRequest::new`].
///
/// This is the plain aligned demodulator plus Fano at the default cycle
/// budget, with no sync search, AFC or SNR estimate — which is why it
/// returns the message alone rather than a [`Jt9Result`].
#[deprecated(
    since = "0.17.0",
    note = "use `jt9::decode_candidate(audio, sample_rate, Alignment::new(start_sample, freq_hz))`"
)]
pub struct SniperRequest<'a> {
    audio: &'a [f32],
    sample_rate: u32,
    start_sample: usize,
    base_freq_hz: f32,
}

impl<'a> core::fmt::Debug for SniperRequest<'a> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("SniperRequest")
            .field("audio_len", &self.audio.len())
            .field("sample_rate", &self.sample_rate)
            .field("start_sample", &self.start_sample)
            .field("base_freq_hz", &self.base_freq_hz)
            .finish_non_exhaustive()
    }
}

impl<'a> SniperRequest<'a> {
    pub fn new(audio: &'a [f32], sample_rate: u32, start_sample: usize, base_freq_hz: f32) -> Self {
        Self {
            audio,
            sample_rate,
            start_sample,
            base_freq_hz,
        }
    }

    /// `None` when Fano does not converge or the payload does not unpack.
    ///
    /// The one decode lives in [`super::decode_candidate`].
    pub fn decode(&self) -> Option<Jt72Message> {
        super::decode_candidate(
            self.audio,
            self.sample_rate,
            &super::Jt9Candidate::new(crate::engine::alignment::Alignment::new(
                self.start_sample,
                self.base_freq_hz,
            )),
        )
    }
}
