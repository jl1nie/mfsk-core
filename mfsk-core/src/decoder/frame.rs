// SPDX-License-Identifier: GPL-3.0-only
//! [`Decodable`] for the 77-bit frame family: FT8, FT4 and the seven FST4
//! T/R periods.
//!
//! [`Depth`] is mapped to search settings per mode after WSJT-X v3.2.0-rc1:
//!
//! | mode | Fast (1) | Normal (2) | Deep (3) | upstream |
//! |---|---|---|---|---|
//! | FT8 syncmin | 2.1 | 2.1 | 1.3 | `ft8_decode.f90:180-181` |
//! | FT8 maxcand | 1000 | 1000 | 1000 | `ft8_decode.f90:46,198` |
//! | FT8 passes | 2 | 3, with the 41/47 checkpoints | same | `ft8_decode.f90:101-107,175-177` |
//! | FT8 OSD | off (`maxosd = -1`) | on | on | `ft8b.f90:430-437` |
//! | FT8 nsync floor | 8 | 8 | 6 / 7 | `ft8b.f90:178-180` |
//! | FT4 syncmin / MAXCAND | 1.18 / 200 | same | same | `ft4_decode.f90:31,192` |
//! | FT4 subtraction passes | 1 | 3 | 3 | `ft4_decode.f90:193-203` |
//! | FT4 OSD | off | off | on | `ft4_decode.f90:196-202` |
//! | FST4 minsync / candidates | 1.20 (1.15 at 15 s) / 200 | same | same | `fst4_decode.f90:53,308-309` |
//!
//! The library's own settings ([`Tuning`]) override these only when set.
//!
//! Measured against real `jt9 -8 -dN` on `qso3_busy.wav` (when this mapping
//! was the `wsjtx_depth` constructor): 19 / 22 decodes for jt9 `-d2` / `-d3`
//! against 22 / 22 here. On the busy-band corpus a sync of 1.3 keeps
//! `SicEarly`'s recall while cutting its unexpected decodes from 22 (at 0.8)
//! to 6; 2.1 costs 3-4 points of recall and gains nothing more
//! (`docs/notes/BENCHMARKS.md`, "The busy-band corpus"). The crate's OSD is
//! upstream's `maxosd > 0` branch at every depth that has OSD.

use alloc::vec::Vec;

#[cfg(not(feature = "std"))]
#[allow(unused_imports)]
use num_traits::Float;

#[cfg(feature = "ft8")]
use super::SlotInput;
use super::{
    Audio, Decodable, DecodeInput, DecodeParams, Depth, F32_TO_I16_RMS, OnRow, Row, RowDetail,
    SlotResult,
};
use crate::engine::equalize::EqMode;
use crate::engine::frame::{DecodeResult, DecodeStrictness};
use crate::engine::protocol::Protocol;
use crate::msg::decode_request::{
    DecodeOutcome, DecodeRequest, FrameDecodable, SupportsMessageFilter,
};
use crate::msg::decoded::Decoded;
use crate::msg::hash_table::CallsignHashTable;
use crate::msg::wsjt77::{Wsjt77Fields, unpack77_learn, unpack77_with_hash};
use crate::msg::{ApHint, ApPassMask};

/// Which messages a decode delivers beyond (or instead of) the codec's own
/// verdict. `fn` pointers, so the extras stay `Clone` and `'static`; each
/// variant runs its own monomorphised copy of the engine, and `Default`
/// costs nothing.
#[derive(Clone, Copy, Debug, Default)]
#[non_exhaustive]
pub enum MessageFilter {
    /// The codec's verdict, with the protocol's own default filter.
    #[default]
    Default,
    /// The codec's verdict alone.
    Codec,
    /// The codec's verdict, plus anything `f` accepts.
    AlsoAccept(fn(&Wsjt77Fields) -> bool),
    /// Only what `f` accepts.
    Only(fn(&Wsjt77Fields) -> bool),
}

/// The library's search settings, overriding what [`Depth`] sets. `None`
/// keeps the depth's value. Used where WSJT-X's depths do not fit: an
/// embedded budget (few candidates, one pass), or a measurement that pins
/// one knob.
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub struct Tuning<S> {
    pub sync_min: Option<f32>,
    pub max_cand: Option<usize>,
    pub osd: Option<bool>,
    pub strictness: Option<DecodeStrictness>,
    pub strategy: Option<S>,
}

impl<S> Default for Tuning<S> {
    fn default() -> Self {
        Self {
            sync_min: None,
            max_cand: None,
            osd: None,
            strictness: None,
            strategy: None,
        }
    }
}

/// FT8's search strategies.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum Ft8Strategy {
    /// One pass, no subtraction.
    SinglePass,
    /// `n` flat passes, subtracting each pass's decodes (`jt9 -d1` is 2).
    SicRounds(usize),
    /// WSJT-X's checkpointed passes at 41/47/50 symbols, run on the whole
    /// period (`jt9 -d2/-d3`).
    SicEarly,
}

/// FT4's search strategies.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum Ft4Strategy {
    SinglePass,
    /// `n` passes, subtracting each pass's decodes (`nsp`).
    SicRounds(usize),
}

/// FST4 has one strategy; `fst4_decode.f90` has no subtraction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum Fst4Strategy {
    SinglePass,
}

/// FT8's roofing-filter mode: the audio is already narrowed by the radio's
/// analogue filter around [`DecodeParams::rx_freq_hz`], and the search is
/// confined to `± search_hz` of it.
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub struct Sniper {
    pub search_hz: f32,
}

impl Sniper {
    /// A roofing-filter search `± search_hz` of
    /// [`DecodeParams::rx_freq_hz`](crate::decoder::DecodeParams::rx_freq_hz).
    ///
    /// `Sniper` is `#[non_exhaustive]` (issue #573), so this — or
    /// [`Default`] plus field assignment — is how a caller outside the
    /// crate builds one.
    pub fn new(search_hz: f32) -> Self {
        Self { search_hz }
    }
}

impl Default for Sniper {
    fn default() -> Self {
        Self::new(250.0)
    }
}

/// A candidate for [`Decoder::<Ft8>::decode_candidates`](super::Decoder::decode_candidates): where a signal may be, from a search of the caller's own.
///
/// The decode refines it (`fine_refine_3stage`: +-2.5 Hz in 0.5 Hz steps, +-10 samples of 200 Hz in time) and keeps what decodes, so `freq_hz` is the frequency of tone 0 to within about
/// 2.5 Hz and `dt_sec` the DT (WSJT-X's `xdt`, relative to the nominal 0.5 s start) to within about 50 ms (the refinement's second stage reaches 70 ms at its edge): a candidate farther off decodes
/// nothing. `score` is only reported (`BudgetReport::cut_at_score`): under a time budget the decode orders by its own hard-sync count, the given order breaking ties.
#[cfg(feature = "ft8")]
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub struct Ft8Candidate {
    /// Frequency of tone 0, Hz.
    pub freq_hz: f32,
    /// DT, s (positive = late).
    pub dt_sec: f32,
    /// Larger = more likely a signal; 0 when the caller has none.
    pub score: f32,
}

#[cfg(feature = "ft8")]
impl Ft8Candidate {
    /// A candidate at `freq_hz` (tone 0) and `dt_sec`, with score 0.
    pub const fn new(freq_hz: f32, dt_sec: f32) -> Self {
        Self {
            freq_hz,
            dt_sec,
            score: 0.0,
        }
    }

    /// This candidate with `score`.
    pub const fn score(mut self, score: f32) -> Self {
        self.score = score;
        self
    }
}

/// Why [`Decoder::<Ft8>::decode_candidates`](super::Decoder::decode_candidates) did not decode.
#[cfg(feature = "ft8")]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum CandidatesError {
    /// The decoder's strategy has its own search at each checkpoint (`Ft8Strategy::SicEarly`, the default at `Depth::Normal` and `Deep`) or the call is a sniper's: set
    /// `Ft8Extras::tuning.strategy` to `SinglePass` or `SicRounds(n)`.
    UnsupportedStrategy,
}

#[cfg(feature = "ft8")]
impl core::fmt::Display for CandidatesError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::UnsupportedStrategy => f.write_str(
                "decode_candidates needs Ft8Strategy::SinglePass or SicRounds (and no sniper)",
            ),
        }
    }
}

#[cfg(all(feature = "ft8", feature = "std"))]
impl std::error::Error for CandidatesError {}

#[cfg(feature = "ft8")]
impl super::Decoder<crate::Ft8> {
    /// Decode one period at the **candidates the caller gives** instead of the ones the decoder's own coarse search finds.
    ///
    /// Only the search is replaced: every candidate goes through the same triage (fine sync, the 200 Hz baseband, the hard-sync gate), the same ladder (the LLR variants, BP, OSD, AP), the
    /// same sequential subtraction, the same dedupe and SNR as [`Decoder::decode`](super::Decoder::decode), and with the same candidates as the search found the rows are the same. A `SicRounds(n)` strategy
    /// decodes the list in round 0 and in each later round the candidates no decode already sits on (4 Hz, 40 ms), on the residual; `SinglePass` decodes it once.
    ///
    /// The caller de-duplicates: a list is not put through the search's 4 Hz / 40 ms suppression (a duplicate costs time, its rows are removed as repeats). A candidate outside the band
    /// or the period is dropped; at most `Tuning::max_cand` of the list, in the order given (the ones nearest `rx_freq_hz` first), are tried in all rounds together. The a7 / a8 list decoders
    /// still run on the previous periods' decodes (so a row may come from them, not from a given candidate), the hash table learns as in `decode()`, and the period's a7 list is **not**
    /// replaced (`remember` is not called: a caller that uses only this entry has no a7 list). `SlotResult::candidates` is the given list after the band / period filter.
    ///
    /// # Errors
    /// [`CandidatesError::UnsupportedStrategy`] for `SicEarly` and for a sniper.
    pub fn decode_candidates(
        &mut self,
        slot: &SlotInput<'_>,
        candidates: &[Ft8Candidate],
    ) -> Result<SlotResult<DecodeResult>, CandidatesError> {
        self.decode_candidates_after(slot, candidates, &[])
    }

    /// [`decode_candidates`](Self::decode_candidates) for a period of which **another decoder has already decoded `known`** (a cheaper one, such as the cells flow): the signals of `known`
    /// are subtracted from the audio at the full sample rate, with the refined place, before round 0 (as `DecodeRequest::known` does), the candidates are decoded on that residual, and a
    /// message of `known` is not returned again. The subtraction happens for `SicRounds(n)` only; a `SinglePass` decode only skips what `known` holds.
    ///
    /// # Errors
    /// [`CandidatesError::UnsupportedStrategy`] for `SicEarly` and for a sniper.
    pub fn decode_candidates_after(
        &mut self,
        slot: &SlotInput<'_>,
        candidates: &[Ft8Candidate],
        known: &[DecodeResult],
    ) -> Result<SlotResult<DecodeResult>, CandidatesError> {
        let params = self.params.normalised();
        let search = ft8_search(params.depth).tuned(&self.extras.tuning);
        if matches!(search.0.strategy, Ft8Strategy::SicEarly)
            || self.extras.sniper.zip(params.rx_freq_hz).is_some()
        {
            return Err(CandidatesError::UnsupportedStrategy);
        }
        let (lo, hi) = params.band_hz;
        let list: Vec<crate::engine::sync::SyncCandidate> = candidates
            .iter()
            .filter(|c| {
                c.freq_hz.is_finite()
                    && c.dt_sec.is_finite()
                    && c.freq_hz >= lo
                    && c.freq_hz <= hi
                    && (-2.5..=3.0).contains(&c.dt_sec)
            })
            .map(|c| crate::engine::sync::SyncCandidate {
                freq_hz: c.freq_hz,
                dt_sec: c.dt_sec,
                score: c.score,
            })
            .collect();
        let _call = crate::ft8::stage_timing::Call::begin();
        Ok(super::with_combining(
            &mut self.history,
            crate::Mode::Ft8,
            &params,
            slot,
            true,
            |slot| {
                ft8_decode(
                    &params,
                    &self.extras,
                    search,
                    None,
                    None,
                    &mut self.state,
                    slot,
                    None,
                    None,
                    Some((&list, known)),
                )
            },
        ))
    }
}

/// FT8's library options.
#[derive(Clone, Debug, Default)]
#[non_exhaustive]
pub struct Ft8Extras {
    pub tuning: Tuning<Ft8Strategy>,
    /// A free-form AP hint beside upstream's QSO-context AP.
    pub ap_hint: Option<ApHint>,
    pub eq: EqMode,
    pub filter: MessageFilter,
    /// Roofing-filter mode; needs `rx_freq_hz`.
    pub sniper: Option<Sniper>,
    /// WSJT-X's a7 list decoder (`ft8_a7.f90`), fed by the decoder's own
    /// decodes of period `n - 2`.
    pub a7: bool,
    /// Also expect the `RR73` of a standard message as WSJT-X up to 3.2 sends it, the grid
    /// square RR73 (32373), beside the acknowledgment 32403 of WSJT-X 3.3: one more
    /// message in the a7 and a8 lists (`DecodeRequest::<Ft8>::grid_rr73`) and one more
    /// a-priori hypothesis where `iaptype` 6 runs ([`ApHint::grid_rr73`]). Off by default.
    pub grid_rr73: bool,
}

/// FT4's library options.
#[derive(Clone, Debug, Default)]
#[non_exhaustive]
pub struct Ft4Extras {
    pub tuning: Tuning<Ft4Strategy>,
    pub ap_hint: Option<ApHint>,
    pub eq: EqMode,
    pub filter: MessageFilter,
    /// Also expect the `RR73` of a standard message as WSJT-X up to 3.2 sends it, the grid
    /// square RR73 (32373): one more a-priori hypothesis where `iaptype` 6 runs
    /// ([`ApHint::grid_rr73`]). Off by default.
    pub grid_rr73: bool,
}

/// FST4's library options.
#[derive(Clone, Debug, Default)]
#[non_exhaustive]
pub struct Fst4Extras {
    pub tuning: Tuning<Fst4Strategy>,
    pub ap_hint: Option<ApHint>,
    pub eq: EqMode,
    pub filter: MessageFilter,
    /// WSJT-X's NB setting for FST4 (`nexp_decode / 256 - 3`).
    pub noise_blanker: Option<crate::msg::decode_request::NoiseBlanker>,
    /// Also expect the `RR73` of a standard message as WSJT-X up to 3.2 sends it, the grid
    /// square RR73 (32373): one more a-priori hypothesis where `iaptype` 6 runs
    /// ([`ApHint::grid_rr73`]). Off by default.
    pub grid_rr73: bool,
}

/// What a frame-family decoder keeps across periods: the callsign hash
/// table (`packjt77`), and for FT8 with a7 on, the decodes of the last two
/// periods.
#[derive(Default)]
pub struct FrameState {
    table: CallsignHashTable,
    recent: Vec<(i64, Vec<DecodeResult>)>,
    /// The period an FT8 prefix sequence is in (#572), until its final call.
    #[cfg(feature = "ft8")]
    prefix: Option<Ft8Prefix>,
}

impl core::fmt::Debug for FrameState {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("FrameState")
            .field("recent_len", &self.recent.len())
            .finish_non_exhaustive()
    }
}

/// What an FT8 prefix sequence pins at the period's first call and keeps
/// until its last: the period, the search and strictness, the `f32` gain
/// (trap 1 of `EARLY_DECODE_DESIGN.md`: the RMS moves from one prefix to
/// the next), and the checkpoints' state.
#[cfg(feature = "ft8")]
struct Ft8Prefix {
    period: i64,
    search: (Search<Ft8Strategy>, DecodeStrictness),
    gain: Option<f32>,
    /// The sniper and its target as the first call found them: they choose
    /// between the staged sequence and one sniper decode at the end (#628).
    sniper: Option<(Sniper, f32)>,
    staged: crate::ft8::decode::Staged,
}

impl FrameState {
    pub fn hash_table(&self) -> &CallsignHashTable {
        &self.table
    }
}

/// The search a depth sets, before [`Tuning`].
#[derive(Clone, Copy)]
struct Search<S> {
    sync_min: f32,
    max_cand: usize,
    osd: bool,
    strategy: S,
    /// FT8's `ndepth <= 2` nsync floor.
    #[cfg_attr(not(feature = "ft8"), allow(dead_code))]
    low_depth: bool,
}

impl<S: Copy> Search<S> {
    fn tuned(mut self, t: &Tuning<S>) -> (Self, DecodeStrictness) {
        if let Some(v) = t.sync_min {
            self.sync_min = v;
        }
        if let Some(v) = t.max_cand {
            self.max_cand = v;
        }
        if let Some(v) = t.osd {
            self.osd = v;
        }
        if let Some(v) = t.strategy {
            self.strategy = v;
        }
        (self, t.strictness.unwrap_or_default())
    }
}

/// The 16-bit audio the frame engines take. `F32` is scaled to
/// [`F32_TO_I16_RMS`]; silence or NaN gives `None`.
pub(super) fn pcm<'a>(
    audio: Audio<'a>,
    owned: &'a mut Vec<i16>,
    gain: Option<f32>,
) -> Option<&'a [i16]> {
    match audio {
        Audio::I16(a) => Some(a),
        Audio::F32(a) => {
            let g = match gain {
                Some(g) => g,
                None => f32_gain(a)?,
            };
            // Two steps, as the IQ path has always scaled: to the `f32`
            // level the other engines take, then to 16 bits.
            owned.clear();
            owned.extend(
                a.iter()
                    .map(|&v| ((v * g) * 32_768.0).round().clamp(-32_768.0, 32_767.0) as i16),
            );
            Some(owned)
        }
    }
}

/// The gain taking `a` to an RMS of `F32_TO_I16_RMS / 32768`, or `None`
/// for silence or NaN.
pub(crate) fn f32_gain(a: &[f32]) -> Option<f32> {
    let n = a.len() as f32;
    let rms = (a.iter().map(|v| v * v).sum::<f32>() / n).sqrt();
    if rms.is_nan() || rms <= 0.0 {
        return None;
    }
    let g = F32_TO_I16_RMS / 32_768.0 / rms;
    // Audio already at the level (the IQ receiver hands slots over scaled to
    // it) is converted as it is, not regained by a rounding error that would
    // move an `i16` sample by one now and then.
    Some(if (g - 1.0).abs() < 1e-3 { 1.0 } else { g })
}

/// Which a-priori tables a mode follows. FT8's differs from FT4's and
/// FST4's at `nQSOProgress` 3 and 4, where it also tries `RRR` and `73`.
// Each variant is built by only some of the protocol features.
#[derive(Clone, Copy)]
#[allow(dead_code)]
enum ApTable {
    Ft8,
    Ft4Fst4,
}

/// `naptypes(nQSOProgress, 1:4)` (`ft8b.f90:55-70`, `ft4_decode.f90:132-137`,
/// `fst4_decode.f90:133-138`), the `iaptype`s tried in a period:
/// 1 `CQ ??? ???`, 2 `MyCall ??? ???`, 3 `MyCall DxCall ???`, and
/// 4 / 5 / 6 with `RRR` / `73` / `RR73`.
fn iaptypes(table: ApTable, progress: super::QsoProgress) -> &'static [u8] {
    use super::QsoProgress::*;
    match (table, progress) {
        (_, Calling) => &[1, 2],
        (_, Replying | Report) => &[2, 3],
        (ApTable::Ft8, RogerReport | Rogers) => &[3, 4, 5, 6],
        (ApTable::Ft4Fst4, RogerReport | Rogers) => &[3, 6],
        (_, Signoff) => &[3, 1, 2],
    }
}

/// The pass id each `iaptype` carries in a [`ApHint`] (see [`ApPassMask`]).
fn pass_of(iaptype: u8) -> u8 {
    match iaptype {
        1 => 12,
        2 => 5,
        3 => 8,
        4 => 9,
        5 => 11,
        _ => 10, // 6, RR73
    }
}

/// `DecodeParams` as the hint the engines take: upstream's QSO-context AP.
///
/// `MyCall` and `DxCall` become the hint's two calls (on FT8 a `/P` call too,
/// [`slash_p_calls`], a divergence); `ap` and
/// `nQSOProgress` decide which `iaptype`s may run; a call that is not a
/// standard one (`apbits(1) > 1`) rules out the types that need it. The
/// engines' own rules complete it: types 3 and above only within 50 Hz of
/// the Rx or Tx frequency (`ncontest <= 5 .and. iaptype >= 3 ...`).
///
/// `enabled` is the depth rule (FT4 and FST4 run no AP at `ndepth` 1); a
/// Fox (`ncontest = 6`) never runs it. Hound's "below 950 Hz only" is not
/// applied.
fn qso_hint(params: &DecodeParams, table: ApTable, enabled: bool) -> ApHint {
    use super::{ApMode, Contest};
    use crate::msg::ap::{ApSet, ap_calls};

    if !enabled || params.ap == ApMode::Off || params.contest == Contest::Fox {
        return ApHint::off();
    }
    let cq = match params.contest {
        Contest::GridExchange | Contest::EuVhf => Some("CQ TEST"),
        Contest::FieldDay => Some("CQ FD"),
        Contest::RttyRoundup => Some("CQ RU"),
        _ => None,
    };
    let (mycall, hiscall) = (&params.station.call, &params.qso.his_call);
    let set = match table {
        ApTable::Ft8 => ApSet::Ft8apset,
        ApTable::Ft4Fst4 => ApSet::Ft4Fst4,
    };
    // **A divergence from WSJT-X** (FT8 only): `ft8apset.f90` gives the AP up for a `/P` call
    // (`i3 = 2`), the usual call on a SOTA / POTA summit. Lock the pair as the cells flow's
    // `ApContext` does; `ApHint::build_bits` sets the flag and `i3 = 010`.
    let slash_p = matches!(table, ApTable::Ft8)
        .then(|| slash_p_calls(mycall, hiscall))
        .flatten();
    let calls = match slash_p {
        Some(_) => None,
        None => ap_calls(mycall, hiscall, set),
    };
    let has_my = slash_p.is_some() || calls.is_some();
    let has_his = slash_p.unwrap_or_else(|| calls.is_some_and(|(_, his)| his.is_some()));
    let types: &[u8] = if params.ap == ApMode::CqOnly {
        &[1]
    } else {
        iaptypes(table, params.qso.progress)
    };
    let ids: alloc::vec::Vec<u8> = types
        .iter()
        .copied()
        .filter(|&t| t < 2 || has_my)
        .filter(|&t| t < 3 || has_his)
        .map(pass_of)
        .collect();
    let mut hint = ApHint::new().with_allow(ApPassMask::only(&ids));
    if let Some(cq) = cq {
        hint = hint.with_cq(cq);
    }
    if let Some((my, his)) = calls {
        hint = hint.with_packed_call(0, mycall, my);
        if let Some(his) = his {
            hint = hint.with_packed_call(1, hiscall, his);
        }
    }
    if slash_p.is_some() {
        hint = hint.with_call1(mycall);
        if has_his {
            hint = hint.with_call2(hiscall);
        }
    }
    if !params.qso.his_grid.is_empty() {
        hint = hint.with_his_grid(&params.qso.his_grid);
    }
    hint
}

/// Whether the QSO's calls make a type 2 (`/P`) message, both of them standard calls: `Some(true)`
/// with the partner, `Some(false)` with MyCall alone (no DxCall), `None` where no `/P` is involved or
/// the two cannot share a message (`/R`, a hashed or compound call).
fn slash_p_calls(my: &str, his: &str) -> Option<bool> {
    use crate::msg::ap::ApCall;

    // `pack28` also takes `CQ` / `DE` / `QRZ`, which are no station's call.
    let station = |c: &str| {
        ApCall::parse(&c.to_ascii_uppercase()).filter(|a| a.n28() >= crate::msg::wsjt77::NTOKENS)
    };
    let (my, his) = (my.trim(), his.trim());
    let mine = station(my)?;
    let theirs = if his.len() < 3 {
        None
    } else {
        Some(station(his)?)
    };
    (ApCall::message_type(Some(mine), theirs) == Some(2)).then_some(theirs.is_some())
}

/// Upstream saves both calls when it packs the AP message (`ft8apset`), so a decode naming a nonstandard one prints it
/// rather than `<...>`.
pub(super) fn learn_ap_calls(params: &DecodeParams, table: &mut CallsignHashTable) {
    if params.ap == super::ApMode::Off {
        return;
    }
    for call in [&params.station.call, &params.qso.his_call] {
        if call.len() >= 3 && crate::msg::wsjt77::pack28(call).is_none() {
            table.insert(call);
        }
    }
}

/// The hint a decode uses: the library's free-form one when given
/// (`extras.ap_hint`, hunting a DX), else the QSO-context one. With `grid_rr73` (the
/// extras' switch) either also tries RR73 as a grid square ([`ApHint::grid_rr73`]).
fn ap_for(
    params: &DecodeParams,
    extras_hint: &Option<ApHint>,
    table: ApTable,
    enabled: bool,
    grid_rr73: bool,
) -> ApHint {
    let hint = extras_hint
        .clone()
        .unwrap_or_else(|| qso_hint(params, table, enabled));
    let grid_rr73 = grid_rr73 || hint.grid_rr73;
    hint.with_grid_rr73(grid_rr73)
}

fn run<P: SupportsMessageFilter>(
    req: DecodeRequest<'_, P>,
    filter: MessageFilter,
) -> DecodeOutcome<P> {
    match filter {
        MessageFilter::Default => req.decode(),
        MessageFilter::Codec => req.codec_filter().decode(),
        MessageFilter::AlsoAccept(f) => req.also_accept(f).decode(),
        MessageFilter::Only(f) => req.message_filter(f).decode(),
    }
}

/// The wide-band request every frame mode starts from.
fn base_request<'a, P>(
    pcm: &'a [i16],
    params: &DecodeParams,
    sync_min: f32,
    max_cand: usize,
    osd: bool,
    strictness: DecodeStrictness,
    eq: EqMode,
    slot: &DecodeInput<'a>,
    on_result: Option<&'a (dyn Fn(&DecodeResult) + Sync)>,
) -> DecodeRequest<'a, P>
where
    P: FrameDecodable<DecodeResult = DecodeResult>,
{
    let mut req =
        DecodeRequest::<P>::new(pcm, params.band_hz.0, params.band_hz.1, sync_min, max_cand)
            .osd(osd)
            .strictness(strictness)
            .eq_mode(eq);
    req.soft = slot.soft;
    if let Some(f) = params.rx_freq_hz {
        req = req.freq_hint(f);
    }
    if let Some(f) = params.tx_freq_hz {
        req = req.tx_freq(f);
    }
    if let Some(cb) = on_result {
        req = req.on_result(cb);
    }
    if let Some(b) = slot.budget {
        req = req.budget(b);
    }
    req
}

/// An a-priori method without its `iaptype` when the hypotheses were a free-form hint's: the
/// engine numbers a hypothesis by its pass id, which means `iaptype` only for the QSO context's.
fn unnumbered(
    method: Option<crate::engine::frame::DecodeMethod>,
    free_hint: bool,
) -> Option<crate::engine::frame::DecodeMethod> {
    use crate::engine::frame::DecodeMethod::Ap;
    match method {
        Some(Ap { .. }) if free_hint => Some(Ap { iaptype: None }),
        m => m,
    }
}

/// The row detail of a frame-family result; `resolved` is whether its text
/// needed the hash table.
fn detail_of(r: &DecodeResult, resolved: bool) -> RowDetail {
    // FT8's a7 and a8 list decodes carry a placeholder sync score and `sync_cv`
    // (`ft8::list_decode::result_of` writes 0.0): they come from no sync search.
    #[cfg(feature = "ft8")]
    let searched = !matches!(
        r.pass,
        crate::ft8::list_decode::PASS_ID_A7 | crate::ft8::list_decode::PASS_ID_A8
    );
    #[cfg(not(feature = "ft8"))]
    let searched = true;
    RowDetail {
        sync_score: searched.then_some(r.sync_score),
        sync_cv: searched.then_some(r.sync_cv),
        hard_errors: Some(r.hard_errors),
        pass: r.pass,
        method: r.method,
        info: r.info.to_vec(),
        hash_resolved: resolved,
        copied_last_tx: false,
        delivery: None,
        stage: None,
    }
}

/// Turn the engine's results into rows: resolve each against the table,
/// then learn from it, in decode order (`unpack77_learn`).
fn rows<P: Protocol>(
    results: Vec<DecodeResult>,
    table: &mut CallsignHashTable,
) -> Vec<Row<DecodeResult>> {
    results
        .into_iter()
        .filter_map(|r| {
            // Resolve before learning: a message must not resolve its own hash
            // against a call it introduces (`unpack77_learn`). The plain text
            // is what it would read with no table, so a difference means the
            // table resolved a `<...>`.
            let plain = crate::msg::wsjt77::unpack77(r.message77());
            let text = unpack77_learn(r.message77(), table)?;
            let resolved = plain.as_deref() != Some(text.as_str());
            Some(Row {
                decoded: Decoded {
                    text,
                    freq_hz: r.freq_hz,
                    dt_sec: r.dt_sec,
                    snr_db: r.snr_db,
                    protocol: P::ID,
                    hash22: None,
                },
                detail: detail_of(&r, resolved),
                native: r,
            })
        })
        .collect()
}

/// Run one frame-family decode: convert the audio, wrap `on_row` so it
/// sees resolved rows, call `go`, then turn the results into rows.
///
/// `gain` replaces the `f32` audio's own (a prefix sequence pins it), and
/// `learn: false` resolves the rows against a copy of the table, so a prefix
/// call before the end leaves the table as the period found it: the final
/// call then resolves the whole set in decode order, as `decode` does.
///
/// `free_hint` is whether the AP hypotheses came from `extras.ap_hint` and not from the QSO
/// context (`ap_for` picks one of the two): only the QSO context's carry WSJT-X's `iaptype`, so a
/// free-form hint's rows are `Ap { iaptype: None }` whatever bits it locked.
fn frame_decode<P, F>(
    state: &mut FrameState,
    slot: &DecodeInput<'_>,
    on_row: Option<OnRow<'_, DecodeResult>>,
    gain: Option<f32>,
    learn: bool,
    free_hint: bool,
    go: F,
) -> (SlotResult<DecodeResult>, Vec<DecodeResult>)
where
    P: Protocol,
    F: for<'b> FnOnce(
        &'b [i16],
        Option<&'b (dyn Fn(&DecodeResult) + Sync)>,
        &'b [DecodeResult],
    ) -> DecodeOutcome<P>,
    P: FrameDecodable<DecodeResult = DecodeResult>,
{
    let mut owned = Vec::new();
    let Some(audio) = pcm(slot.audio, &mut owned, gain) else {
        return (
            SlotResult {
                rows: Vec::new(),
                budget: Default::default(),
                candidates: None,
            },
            Vec::new(),
        );
    };
    let previous: &[DecodeResult] = match slot.period {
        Some(n) => state
            .recent
            .iter()
            .find(|(p, _)| Some(*p) == n.checked_sub(2))
            .map(|(_, r)| r.as_slice())
            .unwrap_or(&[]),
        None => &[],
    };
    let table = &state.table;
    let wrapped = on_row.map(|cb| {
        move |r: &DecodeResult| {
            if let Some(text) = unpack77_with_hash(r.message77(), table) {
                let resolved =
                    crate::msg::wsjt77::unpack77(r.message77()).as_deref() != Some(text.as_str());
                let mut detail = detail_of(r, resolved);
                detail.method = unnumbered(detail.method, free_hint);
                cb(&Row {
                    decoded: Decoded {
                        text,
                        freq_hz: r.freq_hz,
                        dt_sec: r.dt_sec,
                        snr_db: r.snr_db,
                        protocol: P::ID,
                        hash22: None,
                    },
                    detail,
                    native: r.clone(),
                });
            }
        }
    });
    let mut out = go(
        audio,
        wrapped
            .as_ref()
            .map(|f| f as &(dyn Fn(&DecodeResult) + Sync)),
        previous,
    );
    for r in &mut out.results {
        r.method = unnumbered(r.method, free_hint);
    }
    let results = out.results.clone();
    let rows = if learn {
        rows::<P>(out.results, &mut state.table)
    } else {
        rows::<P>(out.results, &mut state.table.clone())
    };
    (
        SlotResult {
            rows,
            budget: out.budget,
            candidates: out.candidates,
        },
        results,
    )
}

/// Keep `results` as period `n`'s, holding only the two latest periods.
#[cfg(feature = "ft8")]
fn remember(state: &mut FrameState, period: Option<i64>, results: Vec<DecodeResult>) {
    let Some(n) = period else { return };
    state
        .recent
        .retain(|(p, _)| n.checked_sub(2).is_none_or(|min| *p > min) && *p != n);
    state.recent.push((n, results));
}

#[cfg(feature = "ft8")]
fn ft8_search(depth: Depth) -> Search<Ft8Strategy> {
    // `ft8_decode.f90:175-181`, `ft8b.f90:178-180,430-437`.
    match depth {
        Depth::Fast => Search {
            sync_min: 2.1,
            max_cand: 1000,
            osd: false,
            strategy: Ft8Strategy::SicRounds(2),
            low_depth: true,
        },
        Depth::Normal => Search {
            sync_min: 2.1,
            max_cand: 1000,
            osd: true,
            strategy: Ft8Strategy::SicEarly,
            low_depth: true,
        },
        Depth::Deep => Search {
            sync_min: 1.3,
            max_cand: 1000,
            osd: true,
            strategy: Ft8Strategy::SicEarly,
            low_depth: false,
        },
    }
}

#[cfg(feature = "ft8")]
impl Decodable for crate::Ft8 {
    const MODE: crate::Mode = crate::Mode::Ft8;
    type State = FrameState;
    type Extras = Ft8Extras;
    type Row = DecodeResult;

    fn __learn(state: &mut FrameState, call: &str) -> bool {
        state.table.insert(call);
        true
    }

    fn __unpack77(state: &FrameState, msg77: &[u8]) -> Option<alloc::string::String> {
        unpack77_with_hash(msg77, &state.table)
    }

    fn __delivery_is_exact(params: &DecodeParams, extras: &Ft8Extras) -> bool {
        // The sniper path runs when it is asked for and has a target, as in
        // `__decode`; it is the parallel contract.
        let sniping = extras.sniper.is_some() && params.rx_freq_hz.is_some();
        let (s, _) = ft8_search(params.depth).tuned(&extras.tuning);
        !sniping && !matches!(s.strategy, Ft8Strategy::SinglePass)
    }

    fn __prefix_points(params: &DecodeParams, extras: &Ft8Extras) -> &'static [usize] {
        // As `__decode_prefix` decides `staged`: `SicEarly` with no sniper
        // target, under the search the period's first call would pin.
        let sniping = extras.sniper.is_some() && params.rx_freq_hz.is_some();
        let (s, _) = ft8_search(params.depth).tuned(&extras.tuning);
        if matches!(s.strategy, Ft8Strategy::SicEarly) && !sniping {
            crate::ft8::decode::staged_checkpoint::PREFIX_POINTS
        } else {
            &[]
        }
    }

    fn __decode(
        params: &DecodeParams,
        extras: &Ft8Extras,
        state: &mut FrameState,
        slot: &DecodeInput<'_>,
        on_row: Option<OnRow<'_, DecodeResult>>,
    ) -> SlotResult<DecodeResult> {
        let _call = crate::ft8::stage_timing::Call::begin();
        let search = ft8_search(params.depth).tuned(&extras.tuning);
        let sniper = extras.sniper.zip(params.rx_freq_hz);
        ft8_decode(
            params, extras, search, sniper, None, state, slot, on_row, None, None,
        )
    }

    /// The prefix sequence (#572): checkpoint A at 141 696 samples, B at
    /// 162 432, the rest at the full period, over the state the period's
    /// first call pinned. A strategy other than `SicEarly`, and the sniper,
    /// have no checkpoints: nothing before the end, as upstream's
    /// `ndepth == 1` runs nothing before `nzhsym == 50`.
    fn __decode_prefix(
        params: &DecodeParams,
        extras: &Ft8Extras,
        state: &mut FrameState,
        slot: &DecodeInput<'_>,
        on_row: Option<OnRow<'_, DecodeResult>>,
        full: bool,
    ) -> SlotResult<DecodeResult> {
        let _call = crate::ft8::stage_timing::Call::begin();
        use crate::ft8::decode::{Staged, StagedStep, staged_step_for};
        let period = slot.period.expect("Decoder::decode_prefix passes a period");
        if state.prefix.as_ref().map(|p| p.period) != Some(period) {
            state.prefix = Some(Ft8Prefix {
                period,
                search: ft8_search(params.depth).tuned(&extras.tuning),
                gain: match slot.audio {
                    Audio::F32(a) => f32_gain(a),
                    Audio::I16(_) => None,
                },
                sniper: extras.sniper.zip(params.rx_freq_hz),
                staged: Staged::default(),
            });
        }
        let mut pre = state.prefix.take().expect("set above");
        let nothing = || SlotResult {
            rows: Vec::new(),
            budget: Default::default(),
            candidates: None,
        };
        let len = match slot.audio {
            Audio::I16(a) => a.len(),
            Audio::F32(a) => a.len(),
        };
        let staged = matches!(pre.search.0.strategy, Ft8Strategy::SicEarly) && pre.sniper.is_none();
        let step = if staged {
            staged_step_for(len, full)
        } else {
            full.then_some(StagedStep::Final)
        };
        let Some(step) = step else {
            state.prefix = Some(pre);
            return nothing();
        };
        if !staged {
            // The whole period, under the pinned search.
            return ft8_decode(
                params, extras, pre.search, pre.sniper, pre.gain, state, slot, on_row, None, None,
            );
        }
        let early_before = pre.staged.early().to_vec();
        let mut out = ft8_decode(
            params,
            extras,
            pre.search,
            None,
            pre.gain,
            state,
            slot,
            on_row,
            Some((&mut pre.staged, step)),
            None,
        );
        if step == StagedStep::Final {
            // Checkpoint A's rows that an earlier call already returned keep
            // their stage in the complete set.
            for row in &mut out.rows {
                let n = &row.native;
                if early_before.iter().any(|e| {
                    e.message77() == n.message77()
                        && e.freq_hz.to_bits() == n.freq_hz.to_bits()
                        && e.dt_sec.to_bits() == n.dt_sec.to_bits()
                }) {
                    row.detail.stage = Some(super::Stage::Early);
                }
            }
        } else {
            state.prefix = Some(pre);
        }
        out
    }
}

/// One FT8 decode under `search`; `sniper` (the sniper and its target) picks
/// the roofing-filter path, and is passed in rather than read from `extras`
/// so a prefix sequence can pin it (#628). `staged` runs the `SicEarly` checkpoints
/// over a prefix sequence's state as far as its step; before the final
/// step the audio is padded to the full period (trap 2: a frame found near
/// the edge needs room to be subtracted), the table is not taught, and no
/// a7 state is kept.
#[cfg(feature = "ft8")]
#[allow(clippy::too_many_arguments)]
fn ft8_decode(
    params: &DecodeParams,
    extras: &Ft8Extras,
    (s, strictness): (Search<Ft8Strategy>, DecodeStrictness),
    sniper: Option<(Sniper, f32)>,
    gain: Option<f32>,
    state: &mut FrameState,
    slot: &DecodeInput<'_>,
    on_row: Option<OnRow<'_, DecodeResult>>,
    staged: Option<(
        &mut crate::ft8::decode::Staged,
        crate::ft8::decode::StagedStep,
    )>,
    // The caller's candidates (`Decoder::<Ft8>::decode_candidates`) in place of the search's.
    given: Option<(&[crate::engine::sync::SyncCandidate], &[DecodeResult])>,
) -> SlotResult<DecodeResult> {
    use crate::ft8::decode::StagedStep;
    let last = staged
        .as_ref()
        .is_none_or(|(_, step)| *step == StagedStep::Final);
    let staged = core::cell::RefCell::new(staged);
    learn_ap_calls(params, &mut state.table);
    let ap = ap_for(
        params,
        &extras.ap_hint,
        ApTable::Ft8,
        true,
        extras.grid_rr73,
    );
    let (out, results) = frame_decode::<crate::Ft8, _>(
        state,
        slot,
        on_row,
        gain,
        last,
        extras.ap_hint.is_some(),
        |pcm, cb, previous| {
            if let Some((sn, target)) = sniper {
                let mut req = DecodeRequest::<crate::Ft8>::sniper(pcm, target, s.max_cand)
                    .search_hz(sn.search_hz)
                    .sync_min(s.sync_min)
                    .osd(s.osd)
                    .strictness(strictness)
                    .eq_mode(extras.eq);
                req.soft = slot.soft;
                req = req.ap_hint(&ap);
                if let Some(cb) = cb {
                    req = req.on_result(cb);
                }
                if let Some(b) = slot.budget {
                    req = req.budget(b);
                }
                return match extras.filter {
                    MessageFilter::Default => req.decode(),
                    MessageFilter::Codec => req.codec_filter().decode(),
                    MessageFilter::AlsoAccept(f) => req.also_accept(f).decode(),
                    MessageFilter::Only(f) => req.message_filter(f).decode(),
                };
            }
            let padded: Vec<i16>;
            let full_len = super::period_samples(crate::Mode::Ft8);
            let pcm = if !last && pcm.len() < full_len {
                let mut v = alloc::vec![0i16; full_len];
                v[..pcm.len()].copy_from_slice(pcm);
                padded = v;
                &padded[..]
            } else {
                pcm
            };
            let mut req = base_request::<crate::Ft8>(
                pcm, params, s.sync_min, s.max_cand, s.osd, strictness, extras.eq, slot, cb,
            )
            .contest(params.contest != super::Contest::None)
            .eme_delay(params.eme_delay)
            .grid_rr73(extras.grid_rr73);
            req.wsjtx_low_depth = s.low_depth;
            req.given_candidates = given.map(|g| g.0);
            if let Some(g) = given {
                req.known = g.1;
            }
            req = match s.strategy {
                Ft8Strategy::SinglePass => req.single_pass(),
                Ft8Strategy::SicRounds(n) => req.sic_rounds(n),
                Ft8Strategy::SicEarly => req.sic_early(),
            };
            req = req.ap_hint(&ap);
            // a7 and a8 run at `nzhsym == 50` only, so only the last call
            // reads the earlier periods.
            if extras.a7 && last {
                req = req.previous_cycle(previous);
            }
            match staged.borrow_mut().as_mut() {
                Some((st, step)) => run_staged(req, extras.filter, st, *step),
                None => run(req, extras.filter),
            }
        },
    );
    // A period that never reaches its last call remembers nothing; a call on the caller's candidates does not replace what the period's own decode left (the a7 list).
    if extras.a7 && last && given.is_none() {
        remember(state, slot.period, results);
    }
    out
}

#[cfg(feature = "ft8")]
/// [`run`] for one step of a prefix sequence.
fn run_staged(
    req: DecodeRequest<'_, crate::Ft8>,
    filter: MessageFilter,
    st: &mut crate::ft8::decode::Staged,
    step: crate::ft8::decode::StagedStep,
) -> DecodeOutcome<crate::Ft8> {
    match filter {
        MessageFilter::Default => req.decode_staged(st, step),
        MessageFilter::Codec => req.codec_filter().decode_staged(st, step),
        MessageFilter::AlsoAccept(f) => req.also_accept(f).decode_staged(st, step),
        MessageFilter::Only(f) => req.message_filter(f).decode_staged(st, step),
    }
}

#[cfg(feature = "ft4")]
fn ft4_search(depth: Depth) -> Search<Ft4Strategy> {
    // `ft4_decode.f90:31,192-203`.
    let (strategy, osd) = match depth {
        Depth::Fast => (Ft4Strategy::SinglePass, false),
        Depth::Normal => (Ft4Strategy::SicRounds(3), false),
        Depth::Deep => (Ft4Strategy::SicRounds(3), true),
    };
    Search {
        sync_min: 1.18,
        max_cand: 200,
        osd,
        strategy,
        low_depth: false,
    }
}

#[cfg(feature = "ft4")]
impl Decodable for crate::Ft4 {
    const MODE: crate::Mode = crate::Mode::Ft4;
    type State = FrameState;
    type Extras = Ft4Extras;
    type Row = DecodeResult;

    fn __learn(state: &mut FrameState, call: &str) -> bool {
        state.table.insert(call);
        true
    }

    fn __unpack77(state: &FrameState, msg77: &[u8]) -> Option<alloc::string::String> {
        unpack77_with_hash(msg77, &state.table)
    }

    fn __delivery_is_exact(params: &DecodeParams, extras: &Ft4Extras) -> bool {
        let (s, _) = ft4_search(params.depth).tuned(&extras.tuning);
        !matches!(s.strategy, Ft4Strategy::SinglePass)
    }

    fn __decode(
        params: &DecodeParams,
        extras: &Ft4Extras,
        state: &mut FrameState,
        slot: &DecodeInput<'_>,
        on_row: Option<OnRow<'_, DecodeResult>>,
    ) -> SlotResult<DecodeResult> {
        let (s, strictness) = ft4_search(params.depth).tuned(&extras.tuning);
        // `ft4_decode.f90:321-324`: no AP at depth 1.
        // `ft4_decode.f90:323-324`: no AP at `ndepth` 1, and none for Fox or
        // Hound (`ncontest >= 6`).
        learn_ap_calls(params, &mut state.table);
        let ap = ap_for(
            params,
            &extras.ap_hint,
            ApTable::Ft4Fst4,
            params.depth != Depth::Fast && params.contest.ncontest() < 6,
            extras.grid_rr73,
        );
        frame_decode::<crate::Ft4, _>(
            state,
            slot,
            on_row,
            None,
            true,
            extras.ap_hint.is_some(),
            |pcm, cb, _| {
                let mut req = base_request::<crate::Ft4>(
                    pcm, params, s.sync_min, s.max_cand, s.osd, strictness, extras.eq, slot, cb,
                );
                req = match s.strategy {
                    Ft4Strategy::SinglePass => req.single_pass(),
                    Ft4Strategy::SicRounds(n) => req.sic_rounds(n),
                };
                req = req.ap_hint(&ap);
                run(req, extras.filter)
            },
        )
        .0
    }
}

#[cfg(feature = "fst4")]
macro_rules! fst4_decodable {
    ($ty:ty, $mode:ident, $minsync:expr) => {
        impl Decodable for $ty {
            const MODE: crate::Mode = crate::Mode::$mode;
            type State = FrameState;
            type Extras = Fst4Extras;
            type Row = DecodeResult;

            fn __learn(state: &mut FrameState, call: &str) -> bool {
                state.table.insert(call);
                true
            }

            fn __unpack77(state: &FrameState, msg77: &[u8]) -> Option<alloc::string::String> {
                unpack77_with_hash(msg77, &state.table)
            }

            /// FST4 has the one strategy, `SinglePass`: the parallel contract.
            fn __delivery_is_exact(_params: &DecodeParams, _extras: &Fst4Extras) -> bool {
                false
            }

            fn __decode(
                params: &DecodeParams,
                extras: &Fst4Extras,
                state: &mut FrameState,
                slot: &DecodeInput<'_>,
                on_row: Option<OnRow<'_, DecodeResult>>,
            ) -> SlotResult<DecodeResult> {
                // `fst4_decode.f90:53,234-248,308-309,421-423`: OSD at every
                // depth, the `i0 ± 1` timing retry (`jittermax`) from Normal.
                let search = Search {
                    sync_min: $minsync,
                    max_cand: 200,
                    osd: true,
                    strategy: Fst4Strategy::SinglePass,
                    low_depth: false,
                };
                let (s, strictness) = search.tuned(&extras.tuning);
                learn_ap_calls(params, &mut state.table);
                // `my_fst4%decode` takes no `ncontest` (`decoder_engine.f90`): its CQ pass is
                // always `mcq` and a Fox or Hound setting changes nothing.
                let mut ap_params = params.clone();
                ap_params.contest = super::Contest::None;
                let ap = ap_for(
                    &ap_params,
                    &extras.ap_hint,
                    ApTable::Ft4Fst4,
                    params.depth != Depth::Fast,
                    extras.grid_rr73,
                );
                frame_decode::<$ty, _>(
                    state,
                    slot,
                    on_row,
                    None,
                    true,
                    extras.ap_hint.is_some(),
                    |pcm, cb, _| {
                        let mut req = base_request::<$ty>(
                            pcm, params, s.sync_min, s.max_cand, s.osd, strictness, extras.eq,
                            slot, cb,
                        );
                        req = req.jitter(params.depth != Depth::Fast && s.osd);
                        // `fst4_sync_search` searches around `emedelay` (`fst4_decode.f90:1178`).
                        req.eme_delay = params.eme_delay;
                        if let Some(nb) = extras.noise_blanker {
                            req = req.noise_blanker(nb);
                        }
                        req = req.ap_hint(&ap);
                        run(req, extras.filter)
                    },
                )
                .0
            }
        }
    };
}

#[cfg(feature = "fst4")]
fst4_decodable!(crate::fst4::Fst4s15, Fst4S15, 1.15);
#[cfg(feature = "fst4")]
fst4_decodable!(crate::fst4::Fst4s30, Fst4S30, 1.20);
#[cfg(feature = "fst4")]
fst4_decodable!(crate::fst4::Fst4s60, Fst4S60, 1.20);
#[cfg(feature = "fst4")]
fst4_decodable!(crate::fst4::Fst4s120, Fst4S120, 1.20);
#[cfg(feature = "fst4")]
fst4_decodable!(crate::fst4::Fst4s300, Fst4S300, 1.20);
#[cfg(feature = "fst4")]
fst4_decodable!(crate::fst4::Fst4s900, Fst4S900, 1.20);
#[cfg(feature = "fst4")]
fst4_decodable!(crate::fst4::Fst4s1800, Fst4S1800, 1.20);

macro_rules! has_ap_hint {
    ($($t:ty),*) => {$(
        impl super::HasApHint for $t {
            fn ap_hint_mut(&mut self) -> &mut Option<ApHint> {
                &mut self.ap_hint
            }
        }
    )*};
}
has_ap_hint!(Ft8Extras, Ft4Extras, Fst4Extras);

#[cfg(test)]
mod ap_tests {
    use super::*;
    use crate::decoder::{ApMode, Contest, QsoProgress};

    fn block(progress: QsoProgress) -> DecodeParams {
        DecodeParams::for_band((200.0, 4000.0))
            .station("K1JT", "FN20")
            .qso("HA0DU", "KN07", progress)
            .ap(ApMode::Full)
    }

    fn passes(h: &ApHint) -> alloc::vec::Vec<u8> {
        (0u8..16).filter(|&i| h.allow.allows(i)).collect()
    }

    /// FT8 locks a `/P` partner and a `/P` MyCall (a divergence); FT4 / FST4 keep upstream's rule;
    /// calls no one message carries leave MyCall's pass, or none.
    #[test]
    fn a_slash_p_qso_runs_ft8s_ap_passes() {
        let replying = QsoProgress::Replying;
        let ft8 = |my: &str, his: &str| {
            let p = block(replying).station(my, "").qso(his, "", replying);
            qso_hint(&p, ApTable::Ft8, true)
        };
        for (my, his) in [
            ("K1JT", "HA0DU/P"),
            ("K1JT/P", "HA0DU"),
            ("K1JT/P", "HA0DU/P"),
        ] {
            let h = ft8(my, his);
            assert_eq!(passes(&h), [5, 8], "{my} {his}");
            assert_eq!(
                (h.call1.as_deref(), h.call2.as_deref()),
                (Some(my), Some(his))
            );
        }
        assert_eq!(passes(&ft8("K1JT/P", "")), [5]);
        assert_eq!(passes(&ft8("k1jt/p", "ha0du")), [5, 8]);
        // `/R` beside `/P`: nothing to lock together.
        assert_eq!(passes(&ft8("K1JT/R", "HA0DU/P")), [] as [u8; 0]);
        // FT4 / FST4: no AP for a `/P`.
        let p = block(replying)
            .station("K1JT/P", "")
            .qso("HA0DU", "", replying);
        assert_eq!(passes(&qso_hint(&p, ApTable::Ft4Fst4, true)), [] as [u8; 0]);
    }

    /// `naptypes(nQSOProgress, ·)`: 1 CQ, 2 MyCall, 3 MyCall DxCall, 4/5/6
    /// with RRR / 73 / RR73, as the pass ids 12, 5, 8, 9, 11, 10.
    #[test]
    fn progress_chooses_the_hypotheses_as_upstream() {
        let h = |t, p| passes(&qso_hint(&block(p), t, true));
        assert_eq!(h(ApTable::Ft8, QsoProgress::Calling), [5, 12]);
        assert_eq!(h(ApTable::Ft8, QsoProgress::Replying), [5, 8]);
        assert_eq!(h(ApTable::Ft8, QsoProgress::Report), [5, 8]);
        assert_eq!(h(ApTable::Ft8, QsoProgress::RogerReport), [8, 9, 10, 11]);
        assert_eq!(h(ApTable::Ft8, QsoProgress::Rogers), [8, 9, 10, 11]);
        assert_eq!(h(ApTable::Ft8, QsoProgress::Signoff), [5, 8, 12]);
        // FT4 and FST4 try RR73 only once the report is acknowledged.
        assert_eq!(h(ApTable::Ft4Fst4, QsoProgress::RogerReport), [8, 10]);
        assert_eq!(h(ApTable::Ft4Fst4, QsoProgress::Signoff), [5, 8, 12]);
        // The calls are the station's and the partner's.
        let hint = qso_hint(&block(QsoProgress::Replying), ApTable::Ft8, true);
        assert_eq!(hint.call1.as_deref(), Some("K1JT"));
        assert_eq!(hint.call2.as_deref(), Some("HA0DU"));
        assert_eq!(hint.his_grid.as_deref(), Some("KN07"));
    }

    #[test]
    fn what_cannot_run_is_not_offered() {
        // No station call: nothing but the blind CQ.
        let p = DecodeParams::for_band((200.0, 4000.0)).ap(ApMode::Full);
        let h = qso_hint(&p, ApTable::Ft8, true);
        assert_eq!(passes(&h), [12]);
        assert!(h.call1.is_none());
        // A station call but no partner: MyCall ??? and CQ, never type 3+.
        let p = DecodeParams::for_band((200.0, 4000.0))
            .station("K1JT", "")
            .qso("", "", QsoProgress::RogerReport)
            .ap(ApMode::Full);
        assert_eq!(passes(&qso_hint(&p, ApTable::Ft8, true)), [] as [u8; 0]);
        // A compound partner call does not pack beside MyCall as type 1, so upstream has no MyCall symbols either; a
        // `/R` one does.
        for table in [ApTable::Ft8, ApTable::Ft4Fst4] {
            let p = block(QsoProgress::Replying).qso("PJ4/K1ABC", "", QsoProgress::Replying);
            assert_eq!(passes(&qso_hint(&p, table, true)), [] as [u8; 0]);
            let p = block(QsoProgress::Replying).qso("W9XYZ/R", "", QsoProgress::Replying);
            assert_eq!(passes(&qso_hint(&p, table, true)), [5, 8]);
        }
        // A nonstandard MyCall is hashed by `ft8apset` (FT8), not by FT4 / FST4.
        let p = DecodeParams::for_band((200.0, 4000.0)).station("PJ4/K1ABC", "");
        assert_eq!(passes(&qso_hint(&p, ApTable::Ft8, true)), [5, 12]);
        assert_eq!(passes(&qso_hint(&p, ApTable::Ft4Fst4, true)), [12]);
        // Off, Fox, and a depth that runs no AP.
        let off = block(QsoProgress::Calling).ap(ApMode::Off);
        assert_eq!(passes(&qso_hint(&off, ApTable::Ft8, true)), [] as [u8; 0]);
        let fox = block(QsoProgress::Calling).contest(Contest::Fox);
        assert_eq!(passes(&qso_hint(&fox, ApTable::Ft8, true)), [] as [u8; 0]);
        assert_eq!(
            passes(&qso_hint(
                &block(QsoProgress::Calling),
                ApTable::Ft4Fst4,
                false
            )),
            [] as [u8; 0]
        );
        // CQ only (`lapcqonly`): the blind CQ, with the contest's token.
        let cq = block(QsoProgress::Rogers)
            .ap(ApMode::CqOnly)
            .contest(Contest::RttyRoundup);
        let h = qso_hint(&cq, ApTable::Ft8, true);
        assert_eq!(passes(&h), [12]);
        assert_eq!(h.cq.as_deref(), Some("CQ RU"));
    }
}

#[cfg(all(test, feature = "ft8"))]
mod detail_tests {
    use super::*;
    use crate::ft8::list_decode::{PASS_ID_A7, PASS_ID_A8};

    fn result(pass: u8) -> DecodeResult {
        DecodeResult {
            info: alloc::vec![0u8; 91].into_boxed_slice(),
            freq_hz: 1_500.0,
            dt_sec: 0.1,
            hard_errors: 4,
            sync_score: 0.0,
            pass,
            method: None,
            sync_cv: 0.0,
            snr_db: -10.0,
        }
    }

    /// FT8's a7 and a8 list decodes come from no sync search, so the 0.0 they
    /// carry is a placeholder: no sync score, but the error count is real (#594).
    #[test]
    fn a_list_decode_has_no_sync_score_but_has_its_error_count() {
        for pass in [PASS_ID_A7, PASS_ID_A8] {
            let d = detail_of(&result(pass), false);
            assert_eq!((d.sync_score, d.sync_cv), (None, None), "pass {pass}");
            assert_eq!(d.hard_errors, Some(4));
        }
        // A searched decode keeps its numbers, a score of 0.0 included.
        let d = detail_of(&result(0), false);
        assert_eq!(
            (d.sync_score, d.sync_cv, d.hard_errors),
            (Some(0.0), Some(0.0), Some(4))
        );
    }
}
