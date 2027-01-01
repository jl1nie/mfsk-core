// SPDX-License-Identifier: GPL-3.0-only
//! [`Decodable`] for the ten Q65 sub-modes.
//!
//! Across periods a Q65 decoder keeps what `q65_decode.f90` keeps: the
//! running average of the symbol spectra (`s1a`, `navg`; turned on by
//! [`DecodeParams::averaging`], WSJT-X's `ndepth & 16`), and the callsign
//! hash table. Averaging needs consecutive periods: a gap in
//! [`SlotInput::period`], or a period of `None`, restarts it.

use alloc::sync::Arc;
use alloc::vec::Vec;

use super::{
    Audio, Decodable, DecodeParams, OnRow, Row, RowDetail, SearchTuning, SlotInput, SlotResult,
};
use crate::fec::qra::FadingModel;
use crate::msg::ApHint;
use crate::msg::hash_table::CallsignHashTable;
use crate::q65::decode_request::DEFAULT_FTOL_HZ;
use crate::q65::rx::MultiPeriod;
use crate::q65::{DecodeRequest, Q65Result, Q65SubMode};

/// The periods whose audio an averaging decoder keeps. The spectra average
/// saturates at `min(navg, 4)` (`q65.f90:669-674`), so a period older than
/// this has a weight of `0.75^8` (10 %) or less in it.
pub const MAX_AVERAGED_PERIODS: usize = 8;

impl super::HasApHint for Q65Extras {
    fn ap_hint_mut(&mut self) -> &mut Option<ApHint> {
        &mut self.ap_hint
    }
}

/// Q65's library options.
#[derive(Clone, Debug, Default)]
#[non_exhaustive]
pub struct Q65Extras {
    pub search: SearchTuning,
    /// A free-form AP hint in place of upstream's QSO-context AP passes, which the decoder otherwise builds from
    /// [`DecodeParams`] (`ap`, `station.call`, `qso`, `contest`).
    pub ap_hint: Option<ApHint>,
    /// Candidate messages for the AP-list decode (`q65_ap`), 63 symbols each,
    /// in place of the list the decoder builds from the station and QSO
    /// (`q65_decode.f90:195-210`). It is decoded at the Rx frequency; with no `rx_freq_hz` it is the only thing
    /// decoded (a list-only scan).
    pub ap_list: Vec<[i32; 63]>,
    /// The contest callers heard (`q65_hist2`): with `Contest::GridExchange`
    /// they join the list (`ncontest = 1`).
    pub callers: Option<crate::q65::Q65Callers>,
    /// Q65 pileup mode (`nexp_decode` bit 128).
    pub pileup: bool,
    /// Frequency drift search, in bins (`max_drift`).
    pub max_drift: u32,
    /// DIVERGENCE from WSJT-X (#551): a first sync on the unsmoothed spectrogram, before `q65_ccf_22`'s smoothed one.
    /// Finds weak D/E signals a smoothed sync misses on a clean channel (0.8-3.6 dB on AWGN); no gain under spread.
    /// Plain and AP-hint scans only: the fading and AP-list scans always run their own two-stage sync.
    pub unsmoothed_sync: bool,
    /// DIVERGENCE from WSJT-X (#552): the sync curve's highest point is a candidate even below `q65_ccf_22`'s SNR 6.
    pub admit_sync_peak: bool,
    /// DIVERGENCE from WSJT-X: with averaging, the AP-list decode on averaged narrow energies (not in `q65_decode.f90`).
    pub averaged_ap_list: bool,
    /// DIVERGENCE from WSJT-X: with averaging, fast-fading {3, 8, 15} x {Gaussian, Lorentzian} and plain BP over
    /// averaged narrow energies (not in `q65_decode.f90`).
    pub averaging_ladder: bool,
    /// The fast-fading metric: model and `b90 x Ts` (the spread bandwidth times the symbol period, dimensionless; a value
    /// that is not finite and positive decodes nothing). Not Hz, as this doc said until beta13's port.
    pub fading: Option<(FadingModel, f32)>,
}

fn ap_list_of(list: &[(ApHint, bool)], pileup: bool) -> Vec<crate::q65::rx::Q65Ap<'_>> {
    list.iter()
        .map(|(hint, blank_free)| crate::q65::rx::Q65Ap {
            hint,
            pileup,
            blank_free: *blank_free,
        })
        .collect()
}

/// The hints of upstream's AP passes, and whether each leaves the blank / RRR / RR73 / 73 bits free.
#[derive(Default)]
struct AutoPasses {
    /// `q65_dec_q012` at the Rx frequency: `nQSOProgress = 0` whatever the QSO's (`q65.f90`).
    q012: Vec<(ApHint, bool)>,
    /// The same stage on the averaged spectra: `lapcqonly` has reached `npasses` by then.
    q012_averaged: Vec<(ApHint, bool)>,
    /// `q65_loops`: the QSO's own `nQSOProgress` and `lapcqonly`.
    loops: Vec<(ApHint, bool)>,
}

/// `q65_ap.f90` as `q65_decode.f90` drives it (WSJT-X v3.3.0-beta14).
///
/// - `q65_loops`: `naptypes(nQSOProgress, 1:npasses)`, `npasses` 2 (3 at Signoff, 1 = CQ with `lapcqonly`). Nothing
///   for Fox and Hound (`ncontest >= 6`).
/// - `q65_dec_q012` sets `nQSOProgress = 0`, `ncontest = 0` and `lapcqonly = .false.` itself: CQ then MyCall in any
///   contest. `lapcqonly` reaches it only through `npasses`, set after the single-period call (the averaged one is CQ
///   only). At Signoff upstream's third pass (`naptypes(0,3) = 0`) repeats a stale mask and is not ported.
/// - `ft8apset` ([`crate::msg::ap::ap_calls`]): no MyCall, or a DxCall that does not pack as a type 1 message, turns off
///   `iaptype` 2 and up; a nonstandard MyCall is locked as its hash.
///
/// Not ported (#704): the EU VHF, Field Day and RTTY Roundup layouts of `iaptype` 2 and up, so those contests get the CQ pass
/// only in `q65_loops`.
fn auto_passes(params: &DecodeParams) -> AutoPasses {
    use super::{ApMode, Contest, QsoProgress};
    use crate::msg::ap::{ApSet, ap_calls};

    if params.ap == ApMode::Off {
        return AutoPasses::default();
    }
    let cq = match params.contest {
        Contest::GridExchange | Contest::EuVhf => "CQ TEST",
        Contest::FieldDay => "CQ FD",
        Contest::RttyRoundup => "CQ RU",
        _ => "CQ",
    };
    let (me, him) = (params.station.call.as_str(), params.qso.his_call.as_str());
    let calls = ap_calls(me, him, ApSet::Ft8apset);
    let mine = |(my, _): (u32, Option<u32>)| (ApHint::new().with_packed_call(0, me, my), false);
    let own_layout = !matches!(
        params.contest,
        Contest::EuVhf | Contest::FieldDay | Contest::RttyRoundup
    );
    let pass = |iaptype: u8| -> Option<(ApHint, bool)> {
        if iaptype == 1 {
            return Some((ApHint::new().with_call1(cq), false));
        }
        let (my, his) = calls.filter(|_| own_layout)?;
        let hint = ApHint::new().with_packed_call(0, me, my);
        if iaptype == 2 {
            return Some((hint, false));
        }
        let hint = hint.with_packed_call(1, him, his?);
        Some(match iaptype {
            3 => (hint, false),
            // 4, 5 and 6 differ only in the bits left free.
            _ => (hint.with_report("RRR"), true),
        })
    };
    let cq_only = params.ap == ApMode::CqOnly;
    let mut q012 = alloc::vec![(ApHint::new().with_call1("CQ"), false)];
    let mut q012_averaged = q012.clone();
    if let Some(mine) = calls.map(mine) {
        q012.push(mine.clone());
        if !cq_only {
            q012_averaged.push(mine);
        }
    }
    let types: &[u8] = if matches!(params.contest, Contest::Fox | Contest::Hound) {
        &[]
    } else if cq_only {
        &[1]
    } else {
        match params.qso.progress {
            QsoProgress::Calling => &[1, 2],
            QsoProgress::Replying | QsoProgress::Report => &[2, 3],
            QsoProgress::RogerReport | QsoProgress::Rogers => &[3, 4],
            QsoProgress::Signoff => &[3, 1, 2],
        }
    };
    let loops = types.iter().copied().filter_map(pass).collect();
    AutoPasses {
        q012,
        q012_averaged,
        loops,
    }
}

/// What a Q65 decoder carries from period to period.
pub struct Q65State {
    table: Arc<CallsignHashTable>,
    avg: MultiPeriod,
    last_period: Option<i64>,
}

impl core::fmt::Debug for Q65State {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Q65State")
            .field("last_period", &self.last_period)
            .finish_non_exhaustive()
    }
}

impl Default for Q65State {
    fn default() -> Self {
        Self {
            table: Arc::new(CallsignHashTable::new()),
            avg: MultiPeriod::default(),
            last_period: None,
        }
    }
}

impl Q65State {
    pub fn hash_table(&self) -> &CallsignHashTable {
        &self.table
    }
}

/// `q65_decode.f90:183-188` and `q65_loops.f90:27-40`: `ndepth & 3` 1 / 2 / 3.
fn grid_depth(d: super::Depth) -> crate::q65::rx::GridDepth {
    use crate::q65::rx::GridDepth;
    match d {
        super::Depth::Fast => GridDepth::Fast,
        super::Depth::Normal => GridDepth::Normal,
        super::Depth::Deep => GridDepth::Deep,
    }
}

fn row(r: Q65Result) -> Row<Q65Result> {
    Row {
        decoded: r.to_decoded(),
        detail: RowDetail {
            copied_last_tx: r.copied_last_tx,
            info: r.bits77.to_vec(),
            ..RowDetail::default()
        },
        native: r,
    }
}

fn decode<P: Q65SubMode>(
    params: &DecodeParams,
    extras: &Q65Extras,
    state: &mut Q65State,
    slot: &SlotInput<'_>,
    on_row: Option<OnRow<'_, Q65Result>>,
) -> SlotResult<Q65Result> {
    use crate::engine::FrameLayout;

    let owned: Vec<f32>;
    let audio: &[f32] = match slot.audio {
        Audio::F32(a) => a,
        Audio::I16(a) => {
            owned = a.iter().map(|&v| f32::from(v) / 32_768.0).collect();
            &owned
        }
    };
    let nominal = (<P as FrameLayout>::TX_START_OFFSET_S * 12_000.0) as usize;
    let search = extras
        .search
        .apply(crate::q65::search::default_search_params(), params);
    let ftol = params.tol_hz.unwrap_or(DEFAULT_FTOL_HZ);
    let cb = on_row.map(|f| move |r: &Q65Result| f(&row(r.clone())));
    // The full-AP list: the caller's own, else upstream's from MyCall and
    // DxCall (`q65_decode.f90:195-210`, only where it is looked for: at the
    // Rx frequency, or in a contest whose callers are known).
    let built;
    let ap_list: Option<&[[i32; 63]]> = if !extras.ap_list.is_empty() {
        Some(extras.ap_list.as_slice())
    } else if params.ap != super::ApMode::Off
        && (params.rx_freq_hz.is_some() || params.contest == super::Contest::GridExchange)
        && !params.station.call.is_empty()
    {
        let (me, him, grid) = (
            params.station.call.as_str(),
            params.qso.his_call.as_str(),
            params.qso.his_grid.as_str(),
        );
        built = match (&extras.callers, params.contest) {
            (Some(c), super::Contest::GridExchange) => {
                crate::q65::contest_codewords(me, him, grid, c)
            }
            _ => crate::q65::standard_qso_codewords(me, him, grid),
        };
        (!built.is_empty()).then_some(built.as_slice())
    } else {
        None
    };

    if params.ap != super::ApMode::Off {
        for call in [&params.station.call, &params.qso.his_call] {
            if call.len() >= 3 && crate::msg::wsjt77::pack28(call).is_none() {
                Arc::make_mut(&mut state.table).insert(call);
            }
        }
    }
    // The caller's own hint replaces upstream's passes, as in the frame modes.
    let auto = match extras.ap_hint {
        Some(_) => AutoPasses::default(),
        None => auto_passes(params),
    };
    let own = extras.ap_hint.as_ref().map(|h| [(h.clone(), false)]);
    let q012 = ap_list_of(
        own.as_ref().map_or(&auto.q012[..], |h| &h[..]),
        extras.pileup,
    );
    let q012_averaged = ap_list_of(
        own.as_ref().map_or(&auto.q012_averaged[..], |h| &h[..]),
        extras.pileup,
    );
    let loops = ap_list_of(
        own.as_ref().map_or(&auto.loops[..], |h| &h[..]),
        extras.pileup,
    );
    let passes = crate::q65::rx::Q65Passes {
        q012: &q012,
        q012_averaged: &q012_averaged,
        loops: &loops,
    };
    let scan_options = crate::q65::dec0::ScanOptions {
        rx: params
            .rx_freq_hz
            .map(|nfqso| crate::q65::dec0::RxWindow { nfqso, ntol: ftol }),
        unsmoothed_sync: extras.unsmoothed_sync,
        admit_sync_peak: extras.admit_sync_peak,
        ..Default::default()
    };
    let (results, exhausted, candidates): (Vec<Q65Result>, bool, Option<u32>) =
        match (params.averaging, slot.period) {
            (true, Some(n)) => {
                // Consecutive periods only: anything else restarts the average.
                if state.last_period.is_none_or(|p| p + 1 != n) {
                    state.avg = MultiPeriod::default();
                }
                state.last_period = Some(n);
                let mut search = search;
                if params.eme_delay {
                    search.time_tolerance_late_sec = search
                        .time_tolerance_late_sec
                        .max(crate::q65::search::eme_delay_late_sec::<P>());
                }
                let q3 = ap_list
                    .and(params.rx_freq_hz)
                    .map(|rx| crate::q65::q3::Q3Params {
                        rx_freq_hz: rx,
                        ftol_hz: ftol,
                        slot_start: nominal as i64
                            - (<P as FrameLayout>::TX_START_OFFSET_S * 12_000.0) as i64,
                        late_sec: search.time_tolerance_late_sec,
                        drift_hz: 0.0,
                    });
                let ctx = crate::q65::decode_request::ctx_from_hash_table(Some(&state.table));
                let opts = crate::q65::rx::AvgOptions {
                    scan: scan_options,
                    depth: grid_depth(params.depth),
                    passes,
                    averaged_ap_list: extras.averaged_ap_list,
                    averaging_ladder: extras.averaging_ladder,
                };
                let mut d = state
                    .avg
                    .step::<P>(audio, 12_000, nominal, &search, ap_list, q3, &opts, &ctx);
                state.avg.forget_beyond(MAX_AVERAGED_PERIODS);
                for d in d.iter_mut() {
                    d.dt_sec = (d.start_sample as f32 - nominal as f32) / 12_000.0;
                    if let Some(cb) = cb.as_ref() {
                        cb(d);
                    }
                }
                // The decodes of a period, whose unit is a whole period: not cut by a budget.
                (d, false, state.avg.last_candidates)
            }
            _ => {
                state.avg = MultiPeriod::default();
                state.last_period = None;
                let mut req = DecodeRequest::<P>::new(audio, 12_000, nominal, search)
                    .eme_delay(params.eme_delay)
                    .ftol(ftol)
                    .depth(grid_depth(params.depth))
                    .pileup(extras.pileup)
                    .max_drift(extras.max_drift)
                    .unsmoothed_sync(extras.unsmoothed_sync)
                    .admit_sync_peak(extras.admit_sync_peak)
                    .hash_table(Arc::clone(&state.table));
                if let Some(f) = params.rx_freq_hz {
                    req = req.rx_freq(f);
                }
                if let Some(h) = extras.ap_hint.as_ref() {
                    // Also the one hint the fading and AP-list paths take.
                    req = req.ap_hint(h);
                }
                req = req.ap_passes(passes);
                // Upstream lists only in `q65_dec0`, at `nfqso`; its candidate loop runs the AP passes. Without an Rx
                // frequency `DecodeRequest::ap_list` is a list-only scan, so the list built here is not handed to it
                // (#818). A caller's own `ap_list` still is.
                let listed = params.rx_freq_hz.is_some() || !extras.ap_list.is_empty();
                if let Some(l) = ap_list.filter(|_| listed) {
                    req = req.ap_list(l);
                }
                if let Some((m, b90)) = extras.fading {
                    req = req.fading(m, b90);
                }
                if let Some(cb) = cb.as_ref() {
                    req = req.on_result(cb);
                }
                if let Some(b) = slot.budget {
                    req = req.budget(b);
                }
                req.decode_reported()
            }
        };
    let rows: Vec<Row<Q65Result>> = results.into_iter().map(row).collect();
    // Learn after the period, in decode order, as `unpack77_learn` does.
    for r in &rows {
        Arc::make_mut(&mut state.table).learn(&r.decoded.text);
    }
    SlotResult {
        rows,
        budget: crate::decoder::BudgetReport {
            exhausted,
            ..Default::default()
        },
        candidates,
    }
}

macro_rules! q65_decodable {
    ($($ty:ty => $mode:ident),* $(,)?) => {$(
        impl Decodable for $ty {
            const MODE: crate::Mode = crate::Mode::$mode;
            type State = Q65State;
            type Extras = Q65Extras;
            type Row = Q65Result;

            fn __learn(state: &mut Q65State, call: &str) -> bool {
                Arc::make_mut(&mut state.table).insert(call);
                true
            }

            fn __unpack77(state: &Q65State, msg77: &[u8]) -> Option<alloc::string::String> {
                crate::msg::wsjt77::unpack77_with_hash(msg77, &state.table)
            }

            fn __decode(
                params: &DecodeParams,
                extras: &Q65Extras,
                state: &mut Q65State,
                slot: &super::DecodeInput<'_>,
                on_row: Option<OnRow<'_, Q65Result>>,
            ) -> SlotResult<Q65Result> {
                decode::<$ty>(params, extras, state, slot, on_row)
            }
        }
    )*};
}

q65_decodable! {
    crate::q65::Q65a15 => Q65A15,
    crate::q65::Q65a30 => Q65A30,
    crate::q65::Q65a60 => Q65A60,
    crate::q65::Q65b60 => Q65B60,
    crate::q65::Q65c60 => Q65C60,
    crate::q65::Q65d60 => Q65D60,
    crate::q65::Q65e60 => Q65E60,
    crate::q65::Q65d120 => Q65D120,
    crate::q65::Q65e120 => Q65E120,
    crate::q65::Q65a300 => Q65A300,
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::decoder::{ApMode, Contest, QsoProgress};

    /// `(call1, call2, blank_free)` of each pass.
    fn shape(list: &[(ApHint, bool)]) -> Vec<(Option<&str>, Option<&str>, bool)> {
        list.iter()
            .map(|(h, b)| (h.call1.as_deref(), h.call2.as_deref(), *b))
            .collect()
    }

    fn params(progress: QsoProgress) -> DecodeParams {
        DecodeParams::for_band((200.0, 3000.0))
            .station("K1ABC", "FN42")
            .qso("JA1ABC", "PM95", progress)
    }

    #[test]
    fn passes_follow_naptypes() {
        let cq = (Some("CQ"), None, false);
        let me = (Some("K1ABC"), None, false);
        let pair = (Some("K1ABC"), Some("JA1ABC"), false);
        let ack = (Some("K1ABC"), Some("JA1ABC"), true);
        for (progress, want) in [
            (QsoProgress::Calling, vec![cq, me]),
            (QsoProgress::Replying, vec![me, pair]),
            (QsoProgress::Report, vec![me, pair]),
            (QsoProgress::RogerReport, vec![pair, ack]),
            (QsoProgress::Rogers, vec![pair, ack]),
            (QsoProgress::Signoff, vec![pair, cq, me]),
        ] {
            let auto = auto_passes(&params(progress));
            assert_eq!(shape(&auto.loops), want, "{progress:?}");
            // `q65_dec_q012` keeps `nQSOProgress = 0`.
            assert_eq!(shape(&auto.q012), [cq, me], "{progress:?}");
        }
        // `lapcqonly` leaves `q65_loops` the CQ pass; `q012` sets its own and loses MyCall only on the average.
        let auto = auto_passes(&params(QsoProgress::Rogers).ap(ApMode::CqOnly));
        assert_eq!(shape(&auto.loops), [cq]);
        assert_eq!(shape(&auto.q012), [cq, me]);
        assert_eq!(shape(&auto.q012_averaged), [cq]);
        let auto = auto_passes(&params(QsoProgress::Calling).ap(ApMode::Off));
        assert!(auto.q012.is_empty() && auto.q012_averaged.is_empty() && auto.loops.is_empty());
        for contest in [Contest::Fox, Contest::Hound] {
            let auto = auto_passes(&params(QsoProgress::Calling).contest(contest));
            assert_eq!(shape(&auto.q012), [cq, me], "{contest:?}");
            assert!(auto.loops.is_empty(), "{contest:?}");
        }
    }

    #[test]
    fn a_pass_needs_its_calls() {
        let auto = auto_passes(&DecodeParams::for_band((200.0, 3000.0)));
        assert_eq!(shape(&auto.loops), [(Some("CQ"), None, false)]);
        let fd = auto_passes(&params(QsoProgress::Calling).contest(Contest::FieldDay));
        assert_eq!(shape(&fd.loops), [(Some("CQ FD"), None, false)]);
        // `ft8apset` returns early for a DxCall that does not pack as a standard message.
        let p = params(QsoProgress::Calling).qso("PJ4/K1ABC", "", QsoProgress::Calling);
        let auto = auto_passes(&p);
        assert_eq!(shape(&auto.loops), [(Some("CQ"), None, false)]);
        assert_eq!(shape(&auto.q012), [(Some("CQ"), None, false)]);
    }
}
