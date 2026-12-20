// SPDX-License-Identifier: GPL-3.0-only
//! The cells flow **as it runs in a slot**: audio in 100 ms chunks, the early emit, the SIC (from the emit's decodes, or with no emit before it), the tail, and the reply's waveform as a stream.
//!
//! `mfsk-serve`'s `decode` takes a whole slot. A program that drives a receiver in real time (a Raspberry Pi Zero 2 W with an IC-705's USB audio) holds the slot's clock itself and calls
//! these steps when the clock says so, which is what `mfsk-core/examples/pi3_stream.rs` models in virtual time (`docs/notes/FT8_REPLY_TIMELINE.md` sections 6 and 8). The decoder's pieces borrow
//! each other (`CellsWorker` holds `&mut` scratch and `&` tables), so they live on **one worker thread**; the request handler sends it commands and waits for the answer.
//!
//! One slot at a time: `slot_open`, `slot_feed` (as often as the audio arrives), `slot_emit`, `slot_sic`, `slot_finish`. Audio is 8 kHz mono 16-bit (the cells flow's rate): the resampler of a 12 kHz
//! source is the caller's, or `resample`'s for a file.

use std::sync::mpsc::{Receiver, Sender, channel};
use std::thread::JoinHandle;
use std::time::Instant;

use mfsk_core::engine::frame::DecodeResult;
use mfsk_core::engine::source::SliceSource;
use mfsk_core::engine::sync::SyncCandidate;
use mfsk_core::ft4::cells::{
    Ft4CellsCand, Ft4CellsOptions, Ft4CellsProducer, Ft4CellsWorker, Ft4Rate, GfskPulse,
    ft4_gain_shift_for_peak, search as ft4_search, snr_profile_at, subtract_symbols_linear_refined,
};
use mfsk_core::ft8::decode_block::{
    ApContext, CellTables, CellsOptions, CellsPart, CellsProducer, CellsWorker, Found,
    Ft8BpScratch, Ft8Rate, GatedSearch, HalfDbCells, OsdOptions, RETRY_MIN_SHIFT, SicStorage,
    SnrBaseline, SnrBaselineAccum, candidate_ready, gain_shift_for_peak, merge_cells_parts,
    same_place, search_cells, search_cells_after, sic_passes_with_known, sic_signal_capacity,
};
use mfsk_core::msg::CallsignHashTable;
use mfsk_core::msg::wsjt77::unpack77_learn;

thread_local! {
    /// The worker's callsign hash table: what resolves a `<CALL>` in a decoded message (`<JL1NIE/1> W1AW -10` reads `<...> W1AW -10` without the call). Seeded by
    /// [`Stream::learn`] with the operator's own call, and it learns every call a decode names in full. Only the worker thread decodes, so it is the worker's.
    static HASHES: std::cell::RefCell<CallsignHashTable> = std::cell::RefCell::new(CallsignHashTable::new());
}

/// The message text of `msg77`, hashes resolved from what this worker has learned and the calls it names learned for the next one.
fn unpack_text(msg77: &[u8]) -> Option<String> {
    HASHES.with(|h| unpack77_learn(msg77, &mut h.borrow_mut()))
}

/// The row at which the early emit runs: the library's ([`mfsk_core::ft8::decode_block::EMIT_ROWS`], the boards').
pub use mfsk_core::ft8::decode_block::EMIT_ROWS;

/// One decode, as the slot steps return it.
pub struct Row {
    pub text: String,
    pub freq_hz: f32,
    pub dt_sec: f32,
    pub snr_db: f32,
    /// `emit`, `sic` or `tail`.
    pub place: &'static str,
}

/// What a step did: the decodes it made (new ones: a message already returned is not returned again) and what it cost.
pub struct Step {
    pub rows: Vec<Row>,
    pub elapsed_ms: f64,
    pub filled_rows: usize,
    /// FT8 `slot_sic` / `slot_finish`: what the partner pass decoded, returned before or not (0 without a QSO); `None` for the other steps and FT4
    pub partner: Option<usize>,
}

enum Cmd {
    Open {
        peak: i32,
        ft4: bool,
        ap: bool,
        qso: Option<ApContext>,
    },
    Feed(Vec<i16>),
    /// Teach the worker's hash table a call (the operator's own).
    Learn(String),
    Emit,
    Sic {
        staged: bool,
    },
    Finish,
    Quit,
}

type Reply = Result<Step, String>;

/// The worker thread and its channels.
pub struct Stream {
    tx: Sender<Cmd>,
    rx: Receiver<Reply>,
    join: Option<JoinHandle<()>>,
}

impl Stream {
    /// Start the worker (the decoder's scratch is allocated on its first `Open`).
    pub fn spawn() -> Self {
        let (tx, cmd_rx) = channel();
        let (reply_tx, rx) = channel();
        let join = std::thread::Builder::new()
            .name("mfsk-stream".into())
            .stack_size(8 << 20)
            .spawn(move || worker(cmd_rx, reply_tx))
            .expect("spawn the stream worker");
        Self {
            tx,
            rx,
            join: Some(join),
        }
    }

    fn call(&mut self, c: Cmd) -> Reply {
        self.tx
            .send(c)
            .map_err(|_| "the stream worker is gone".to_string())?;
        self.rx
            .recv()
            .map_err(|_| "the stream worker is gone".to_string())?
    }

    /// Begin a slot. `peak` is the audio's peak (the gain shift of the cells; a live caller passes the previous slot's, or a fixed level).
    /// Begin a slot; `ap`: the blind CQ AP step on a candidate the staircase fails (`CellsWorker::with_ladder_ap`); `qso`: the operator's QSO, for the AP of
    /// the partner's reply (FT8: `CellsWorker::set_ap_context` for the slot's rounds, and `decode_partner` after `slot_sic` and `slot_finish`).
    pub fn open(&mut self, peak: i32, ft4: bool, ap: bool, qso: Option<ApContext>) -> Reply {
        self.call(Cmd::Open { peak, ft4, ap, qso })
    }

    /// Teach the decoder a callsign so a `<CALL>` hash that names it resolves in the decodes: the operator's own call, when it is one a message carries as a hash (`/digit`, compound).
    pub fn learn(&mut self, call: &str) -> Reply {
        self.call(Cmd::Learn(call.to_string()))
    }

    /// The next chunk of 8 kHz audio.
    pub fn feed(&mut self, samples: Vec<i16>) -> Reply {
        self.call(Cmd::Feed(samples))
    }

    /// The early emit: the candidates whose rows are all in, decoded now. Fails until the store has [`EMIT_ROWS`] rows.
    pub fn emit(&mut self) -> Reply {
        self.call(Cmd::Emit)
    }

    /// The SIC on a copy of the store as it is, with the audio so far; `staged` starts it from the emit's decodes.
    pub fn sic(&mut self, staged: bool) -> Reply {
        self.call(Cmd::Sic { staged })
    }

    /// The slot's end: the tail (the search made from the SIC's, the candidates not yet tried, the OSD pass).
    pub fn finish(&mut self) -> Reply {
        self.call(Cmd::Finish)
    }
}

impl Drop for Stream {
    fn drop(&mut self) {
        let _ = self.tx.send(Cmd::Quit);
        if let Some(j) = self.join.take() {
            let _ = j.join();
        }
    }
}

/// `CellsWorker::decode_partner` on `store` with the worker's QSO context (nothing without one): the partner's candidates within +-25 Hz of where it was heard,
/// with the AP rung, the SNR from the store; a message not yet returned becomes a row `"ap"`. Measured 2026-12-05 (`ap_busy_cells`, the 60 real slots, this
/// SIC): the reply `RR73` 53 -> 79 % at -22 dB, `-15` 48 -> 69 %, no false accept in 180 slots a stage; the pass costs 0.1 % of the SIC at the median
/// (`docs/notes/FT8_REPLY_TIMELINE.md` section 8.10).
fn partner_pass(
    cw: &mut CellsWorker<'_>,
    store: &HalfDbCells,
    tables: &CellTables,
    depth: mfsk_core::ft8::decode::DecodeDepth,
    told: &mut std::collections::HashSet<String>,
    rows: &mut Vec<Row>,
) -> usize {
    let mut got = Vec::new();
    if cw.decode_partner(store, depth, RETRY_MIN_SHIFT, &mut got) == 0 {
        return 0;
    }
    // the baseline over the rows that are in (at `slot_sic` the store is not complete yet: the SIC's own decodes are measured the same way)
    let base = {
        let mut acc = SnrBaselineAccum::new(store);
        acc.add_rows(store, tables, store.filled_rows());
        acc.finish()
    };
    for f in got.iter_mut() {
        base.apply(store, tables, f);
        if told.insert(text(f)) {
            rows.push(row(f, "ap"));
        }
    }
    got.len()
}

fn text(f: &Found) -> String {
    unpack_text(f.res.message77())
        .map(|m| m.split_whitespace().collect::<Vec<_>>().join(" "))
        .unwrap_or_default()
}

fn row(f: &Found, place: &'static str) -> Row {
    Row {
        text: text(f),
        freq_hz: f.res.freq_hz,
        dt_sec: f.res.dt_sec,
        snr_db: f.res.snr_db,
        place,
    }
}

/// Everything a slot holds between its steps.
struct Slot {
    producer: CellsProducer,
    /// the 8 kHz audio of the slot so far
    audio: Vec<i16>,
    /// the window the producer reads, and the sample the window starts at
    win: Vec<i16>,
    first: usize,
    found: Vec<Found>,
    /// the candidates the emit tried; replaced by the SIC's list
    early_cands: Vec<SyncCandidate>,
    sic_part: Option<(CellsPart, usize)>,
    emitted: bool,
    /// the messages returned so far
    told: std::collections::HashSet<String>,
}

fn worker(cmd_rx: Receiver<Cmd>, reply_tx: Sender<Reply>) {
    let rate = Ft8Rate::Hz8000;
    // the best configuration measured: the SIC with the OSD at once, 100 candidates searched, 30 decoded; 3 passes, the third at most 8 candidates (a Pi
    // Zero 2 W, the 60 real slots, `jt9`'s 1 458: 2 passes at 14.0 s 1 250, 3 passes 1 281; 3 passes at 13.6 s 1 284, done at worst at 14.45 s;
    // `FT8_REPLY_TIMELINE.md` 8.9; the drivers call it at 13.4 s since: 1 279, done at 14.30 s at worst on live IQ, 8.10)
    let options = CellsOptions::p2_late();
    let depth = options.depth();
    let passes = options.sic.map_or(1, |s| s.passes);
    let search = options.search();
    let tables = CellTables::new();
    let mut cs: Box<[[mfsk_core::engine::scalar::Cmplx<f32>; 8]; 79]> =
        vec![[mfsk_core::engine::scalar::Cmplx::<f32>::default(); 8]; 79]
            .try_into()
            .expect("79 x 8");
    let mut bp = Box::new(Ft8BpScratch::new());
    let mut cw = CellsWorker::new(&mut cs, &mut bp, &tables).with_options(&options);
    cw.reserve_osd_work();
    let mut slot: Option<Slot> = None;
    let mut slot4: Option<Ft4Slot> = None;
    let mut store_after: Option<HalfDbCells> = None;
    let _ = &mut store_after;

    while let Ok(cmd) = cmd_rx.recv() {
        let t = Instant::now();
        let reply: Reply = match cmd {
            Cmd::Quit => break,
            Cmd::Learn(call) => {
                HASHES.with(|h| h.borrow_mut().insert(&call));
                Ok(Step {
                    rows: Vec::new(),
                    elapsed_ms: 0.0,
                    filled_rows: 0,
                    partner: None,
                })
            }
            Cmd::Open {
                peak, ft4: true, ..
            } => {
                slot = None;
                slot4 = Some(Ft4Slot::new(peak));
                Ok(Step {
                    rows: Vec::new(),
                    elapsed_ms: 0.0,
                    filled_rows: 0,
                    partner: None,
                })
            }
            Cmd::Open {
                peak,
                ft4: false,
                ap,
                qso,
            } => {
                slot4 = None;
                cw = cw.with_ladder_ap(ap);
                cw.set_ap_context(qso);
                match CellsProducer::new(rate, &search, gain_shift_for_peak(peak)) {
                    Some(producer) => {
                        slot = Some(Slot {
                            producer,
                            audio: Vec::with_capacity(120_000),
                            win: Vec::with_capacity(3_200 + 2_560 + 800),
                            first: 0,
                            found: Vec::new(),
                            early_cands: Vec::new(),
                            sic_part: None,
                            emitted: false,
                            told: Default::default(),
                        });
                        Ok(Step {
                            rows: Vec::new(),
                            elapsed_ms: 0.0,
                            filled_rows: 0,
                            partner: None,
                        })
                    }
                    None => Err("the cells flow is not available at 8 kHz in this build".into()),
                }
            }
            _ if slot4.is_some() => step4(slot4.as_mut().expect("checked"), cmd),
            _ => match slot.as_mut() {
                None => Err("no slot is open: send slot_open first".into()),
                Some(s) => step(s, cmd, &mut cw, &options, &search, &tables, depth, passes),
            },
        };
        let reply = reply.map(|mut st| {
            st.elapsed_ms = t.elapsed().as_secs_f64() * 1e3;
            st
        });
        if reply_tx.send(reply).is_err() {
            break;
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn step(
    s: &mut Slot,
    cmd: Cmd,
    cw: &mut CellsWorker<'_>,
    options: &CellsOptions,
    search: &GatedSearch,
    tables: &CellTables,
    depth: mfsk_core::ft8::decode::DecodeDepth,
    passes: usize,
) -> Reply {
    let rate = Ft8Rate::Hz8000;
    let mut rows: Vec<Row> = Vec::new();
    // what the partner pass decoded (`slot_sic`, `slot_finish`)
    let mut partner = None;
    match cmd {
        Cmd::Feed(chunk) => {
            s.audio.extend_from_slice(&chunk);
            s.win.extend_from_slice(&chunk);
            s.producer.advance_window(&s.win, s.first);
            let arrived = s.audio.len();
            let keep = s.producer.first_needed().clamp(s.first, arrived);
            if keep - s.first >= 2_560 {
                s.win.drain(..keep - s.first);
                s.first = keep;
            }
        }
        Cmd::Emit => {
            if s.producer.store().filled_rows() < EMIT_ROWS {
                return Err(format!(
                    "not ready: {} of {EMIT_ROWS} rows",
                    s.producer.store().filled_rows()
                ));
            }
            let store = s.producer.store();
            let part = search_cells(store, search, store.carrier_bins());
            let list = merge_cells_parts(&[part], search, rate);
            for (c, hs) in list.iter().take(options.max_cand) {
                if candidate_ready(store, c) {
                    s.early_cands.push(c.clone());
                    if let Some(f) = cw.decode_candidate_hs(store, c, *hs, depth, RETRY_MIN_SHIFT) {
                        if s.told.insert(text(&f)) {
                            rows.push(row(&f, "emit"));
                        }
                        s.found.push(f);
                    }
                }
            }
            s.emitted = true;
        }
        Cmd::Sic { staged } => {
            let staged = staged && s.emitted;
            let now = s.producer.store();
            let part = search_cells(now, search, now.carrier_bins());
            let list = merge_cells_parts(std::slice::from_ref(&part), search, rate);
            let emit_cands = std::mem::take(&mut s.early_cands);
            s.early_cands = list
                .iter()
                .take(options.max_cand)
                .map(|(c, _)| c.clone())
                .collect();
            s.sic_part = Some((part, now.filled_rows()));
            let known0: Vec<Found> = if staged {
                std::mem::take(&mut s.found)
            } else {
                Vec::new()
            };
            let mut list_round: Vec<(SyncCandidate, u8)> = if staged {
                list.iter()
                    .filter(|(c, _)| {
                        !emit_cands
                            .iter()
                            .any(|e| same_place(e.freq_hz, e.dt_sec, c.freq_hz, c.dt_sec))
                    })
                    .cloned()
                    .collect()
            } else {
                list.clone()
            };
            if staged {
                list_round.truncate(options.max_cand.saturating_sub(emit_cands.len()));
            }
            let mut copy = HalfDbCells::new(rate, now.first_bin(), now.n_freq(), now.n_time());
            copy.copy_from(now);
            let mut audio = s.audio.clone();
            audio.resize(180_000 * 8_000 / 12_000, 0);
            let mut storage = SicStorage::new(
                rate,
                sic_signal_capacity(options.max_cand, passes) + known0.len(),
            );
            let results = sic_passes_with_known(
                &mut SliceSource(&audio),
                rate,
                search,
                options.max_cand,
                passes,
                &list_round,
                &mut copy,
                tables,
                // the slot is in memory here: the subtraction over the whole slot, signals fitted in turn where they overlap, the start of a decode at +10 dB or
                // more refined (`SicScratch::whole_slot`; a Pi Zero 2 W, the 60 real slots, 2 passes: 1 253 -> 1 275 decodes, the SIC +48 ms, `FT8_REPLY_TIMELINE.md` 8.8), the
                // third pass at most 8 candidates: `CellsOptions::p2_late`'s
                &mut options
                    .sic
                    .expect("p2_late has a SIC")
                    .scratch(&mut storage),
                known0,
                |cells, cands, max_cand, known| {
                    let _ = cw.decode_round(cells, cands, max_cand, depth, RETRY_MIN_SHIFT, known);
                },
            );
            for r in &results {
                let msg = unpack_text(r.message77())
                    .map(|m| m.split_whitespace().collect::<Vec<_>>().join(" "))
                    .unwrap_or_default();
                if s.told.insert(msg.clone()) {
                    rows.push(Row {
                        text: msg,
                        freq_hz: r.freq_hz,
                        dt_sec: r.dt_sec,
                        snr_db: r.snr_db,
                        place: "sic",
                    });
                }
            }
            // with a QSO set: the partner's own candidates with the AP, on the store as it is (no-op without one)
            partner = Some(partner_pass(
                cw,
                s.producer.store(),
                tables,
                depth,
                &mut s.told,
                &mut rows,
            ));
        }
        Cmd::Finish => {
            // the slot is over: the window path's tail on the complete store, its search made from the SIC's if there was one
            let mut producer = std::mem::replace(
                &mut s.producer,
                CellsProducer::new(rate, search, 0).ok_or("8 kHz")?,
            );
            producer.finish_window(&s.win, s.first);
            let store = producer.into_store();
            let part = match &s.sic_part {
                Some((p, f)) => search_cells_after(&store, search, store.carrier_bins(), p, *f),
                None => search_cells(&store, search, store.carrier_bins()),
            };
            let list = merge_cells_parts(&[part], search, rate);
            let before = s.found.len();
            for (c, hs) in list.iter().take(options.max_cand) {
                let has = s
                    .early_cands
                    .iter()
                    .any(|e| same_place(e.freq_hz, e.dt_sec, c.freq_hz, c.dt_sec));
                if !has
                    && let Some(f) = cw.decode_candidate_hs(&store, c, *hs, depth, RETRY_MIN_SHIFT)
                {
                    s.found.push(f);
                }
            }
            let osd_k = match options.osd {
                OsdOptions::Capped { k, .. } => k,
                _ => 0,
            };
            cw.osd_pass(&store, osd_k, depth, &mut s.found);
            let _ = cw.take_bp_stats();
            let base = SnrBaseline::new(&store, tables);
            for f in s.found[before..].iter_mut() {
                base.apply(&store, tables, f);
            }
            for f in &s.found[before..] {
                if s.told.insert(text(f)) {
                    rows.push(row(f, "tail"));
                }
            }
            // and once more on the complete store: a partner with a late DT was not all in at `slot_sic`
            partner = Some(partner_pass(
                cw,
                &store,
                tables,
                depth,
                &mut s.told,
                &mut rows,
            ));
            // a fresh producer is left behind: the next slot is opened anew
        }
        Cmd::Open { .. } | Cmd::Quit | Cmd::Learn(_) => unreachable!("handled by the caller"),
    }
    Ok(Step {
        rows,
        elapsed_ms: 0.0,
        filled_rows: s.producer.store().filled_rows(),
        partner,
    })
}

/// FT4's slot: 7.5 s at 8 kHz, the cells flow of `ft4::cells`. Its preset has no SIC; the steps here add the one measured in
/// `FT4_CELLS_DESIGN.md` section 23: what is decoded so far is subtracted from the audio (one amplitude a symbol, linear between the
/// symbols' centres, the frame's start refined for a decode at +10 dB or more: `subtract_symbols_linear_refined`, section 24) and the
/// residual is searched again, at `slot_sic` and once more at `slot_finish`.
struct Ft4Slot {
    producer: Ft4CellsProducer,
    audio: Vec<i16>,
    worker: Ft4CellsWorker,
    opts: Ft4CellsOptions,
    /// the candidates the emit tried
    tried: Vec<Ft4CellsCand>,
    told: std::collections::HashSet<String>,
    /// every decode so far, and how many of them `resid` has had subtracted
    known: Vec<DecodeResult>,
    subtracted: usize,
    /// the slot's audio (zero-padded) with the subtractions made; `None` until a SIC step
    resid: Option<Vec<i16>>,
    pulse: GfskPulse,
}

/// Samples of an FT4 slot (7.5 s) at 8 kHz.
const FT4_SLOT_SAMPLES: usize = 60_000;

impl Ft4Slot {
    fn new(peak: i32) -> Self {
        let rate = Ft4Rate::Hz8000;
        let opts = Ft4CellsOptions::p0_for(rate);
        Self {
            producer: Ft4CellsProducer::new_at(
                rate,
                FT4_SLOT_SAMPLES,
                ft4_gain_shift_for_peak(peak),
            ),
            audio: Vec::with_capacity(FT4_SLOT_SAMPLES),
            worker: Ft4CellsWorker::new(&opts),
            opts,
            tried: Vec::new(),
            told: Default::default(),
            known: Vec::new(),
            subtracted: 0,
            resid: None,
            pulse: GfskPulse::at(rate),
        }
    }

    /// The slot's audio, zero-padded to its length.
    fn padded(&self) -> Vec<i16> {
        let mut a = self.audio.clone();
        a.resize(FT4_SLOT_SAMPLES, 0);
        a
    }

    /// Decode `cands` on `a` (skipping a message already returned) into rows.
    fn decode_on(
        &mut self,
        a: &[i16],
        cands: &[Ft4CellsCand],
        place: &'static str,
        rows: &mut Vec<Row>,
    ) {
        let snr = snr_profile_at(a, Ft4Rate::Hz8000);
        for c in cands {
            if let Some(r) = self.worker.decode_candidate(a, c, snr.as_ref()) {
                let msg = unpack_text(r.message77())
                    .map(|m| m.split_whitespace().collect::<Vec<_>>().join(" "))
                    .unwrap_or_default();
                if self.told.insert(msg.clone()) {
                    rows.push(Row {
                        text: msg,
                        freq_hz: r.freq_hz,
                        dt_sec: r.dt_sec,
                        snr_db: r.snr_db,
                        place,
                    });
                    self.known.push(r);
                }
            }
        }
    }

    /// Decode `cands` on the slot's audio.
    fn decode(&mut self, cands: &[Ft4CellsCand], place: &'static str, rows: &mut Vec<Row>) {
        let a = self.padded();
        self.decode_on(&a, cands, place, rows);
    }

    /// One SIC pass: subtract the decodes the residual has not had subtracted, search it again (a fresh cells store over it) and decode
    /// the candidates whose audio has arrived (`rows_in`: the slot's own store's filled rows).
    fn sic_pass(&mut self, place: &'static str, rows: &mut Vec<Row>) {
        let rows_in = self.producer.store().filled_rows();
        let mut resid = self.resid.take().unwrap_or_else(|| self.padded());
        for r in &self.known[self.subtracted..] {
            subtract_symbols_linear_refined(&mut resid, r, &mut self.pulse, 10.0);
        }
        self.subtracted = self.known.len();
        let peak = resid.iter().map(|&v| i32::from(v).abs()).max().unwrap_or(1);
        let mut p = Ft4CellsProducer::new_at(
            Ft4Rate::Hz8000,
            FT4_SLOT_SAMPLES,
            ft4_gain_shift_for_peak(peak),
        );
        p.finish(&resid);
        let cands: Vec<Ft4CellsCand> = ft4_search(p.store(), self.opts.max_cand)
            .into_iter()
            .filter(|c| c.ready(rows_in))
            .collect();
        self.decode_on(&resid, &cands, place, rows);
        self.resid = Some(resid);
    }
}

fn step4(s: &mut Ft4Slot, cmd: Cmd) -> Reply {
    let mut rows = Vec::new();
    match cmd {
        Cmd::Feed(chunk) => {
            s.audio.extend_from_slice(&chunk);
            let n = s.audio.len();
            s.producer.advance(&s.audio, n);
        }
        Cmd::Emit => {
            // the candidates whose rows are all in, decoded now (the audio their symbols are in has arrived)
            let cands: Vec<Ft4CellsCand> = ft4_search(s.producer.store(), s.opts.max_cand)
                .into_iter()
                .filter(|c| c.ready(s.producer.store().filled_rows()))
                .collect();
            s.decode(&cands, "emit", &mut rows);
            s.tried = cands;
        }
        // `staged` has no meaning here: the pass is always from the decodes so far
        Cmd::Sic { .. } => s.sic_pass("sic", &mut rows),
        Cmd::Finish => {
            let mut a = s.audio.clone();
            a.resize(FT4_SLOT_SAMPLES, 0);
            s.producer.finish(&a);
            let tried = std::mem::take(&mut s.tried);
            let cands: Vec<Ft4CellsCand> = ft4_search(s.producer.store(), s.opts.max_cand)
                .into_iter()
                .filter(|c| {
                    !tried
                        .iter()
                        .any(|t| t.carrier_bin == c.carrier_bin && (t.row0 - c.row0).abs() <= 2)
                })
                .collect();
            s.decode(&cands, "tail", &mut rows);
            // the last pass, after a `slot_sic`: what the SIC and the tail found is subtracted too
            if s.resid.is_some() {
                s.sic_pass("tail", &mut rows);
            }
        }
        Cmd::Open { .. } | Cmd::Quit | Cmd::Learn(_) => unreachable!("handled by the caller"),
    }
    Ok(Step {
        rows,
        elapsed_ms: 0.0,
        filled_rows: s.producer.store().filled_rows(),
        partner: None,
    })
}
