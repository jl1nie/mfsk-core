// SPDX-License-Identifier: GPL-3.0-only
//! The cells flow's **window path in time**: the audio arrives in 100 ms chunks, the producer builds the store as it does on the board, the search starts at the emit, the
//! tail runs after the slot's end; per decode, when it is done against the signal's last symbol. For the P2 class (`docs/notes/PROFILES.md`) and the reply budget of
//! `docs/notes/FT8_REPLY_TIMELINE.md`: `pi3_sweep` decodes a whole slot at once, and its milliseconds are an upper bound on the work, not the time after the end.
//!
//! ```text
//! cargo run --release -p mfsk-core --features full,cells-ap,internal-testing --example pi3_stream -- [emit_rows] slot.wav...
//! ```
//!
//! `emit_rows` (default 174, the row pair 87 of the board's emit; the store has 2 rows per 0.16 s pair, so row r is filled at about r x 0.08 s) is the first argument when it is a number.
//!
//! **A virtual-time, one-core model driven by measured costs.** Audio time is exact (chunk `i` is complete at `i x 0.1 s`); every piece of work is *run* and its wall cost measured
//! with `Instant`; the core is a serial server: a piece of work starts when its input has arrived **and** the core is free (`start = max(arrival, core_free)`), so a slow emit
//! delays the chunks that arrive during it, as on the board's core 0. Nothing sleeps: a slot takes its compute time, not 15 s, and the result does not depend on the machine's
//! other work except through the costs themselves. Run it with `taskset -c 0` on the Pi (one core, as the model says).
//!
//! **The window path** (`S`, `D` lines): the producer, the emit's search and the decodes of the candidates whose rows have all arrived (`candidate_ready`), then, after the last chunk,
//! the store's completion, the full search, the candidates with no early counterpart, and the capped OSD pass: `embedded-early`'s flow in time.
//!
//! **The QSO-context AP pass** (`CellsWorker::decode_partner`, `docs/notes/PI3_JT9_GAP.md` sections 22-24), two measurements:
//! - `P`: one *partner* per slot, the decoded station of the form `TO FROM x` (standard calls) with the **latest DT**, i.e. the one whose last symbol arrives last and the hardest for
//!   the budget; `TO` plays the operator, `FROM` the partner, at the frequency and DT it was decoded at (a partner's place does not move between two periods). The pass runs **in the
//!   stream**, on the same core, as soon as every row it reads is written (`DT + 0.4 s`, the context's window, plus the 157 rows of a decode), or in the tail if that never happens in
//!   the slot. The partner's own regular decode is *not* withheld: `added` counts what the pass added beyond the decodes already in hand at that moment.
//! - `Q`: every such station of the slot as a partner on the **complete store with nothing known**: the pass's cost, and whether it recovers the station's message by itself.
//!
//! **`osd=inline`** / **`osd=inline-ad`** (right after `sic=T`): the OSD at once for every attempt the BP staircase fails (`ft8b.f90`'s ten runs, or the four of seeds `a` and `d`), the OSD cap of the board's
//! `p1_late` off: what a Pi has the time for.
//!
//! **`ctx`** (after `sic=T` / `osd=`): in the `P` runs the QSO context is set on the worker for the whole slot (the SIC's rounds and the tail run the AP rung on the candidates near the partner), not only for the
//! separate `decode_partner` pass; the `P` line's last column is the early SIC's cost in that run.
//!
//! **`sic=T`** (first argument): no emit; at `T` seconds into the slot the late path's flow (`CellsOptions::p1_late`: 30 candidates, SIC 2 passes, the OSD capped at 6 a round) runs once on a **copy** of the
//! store as it is then and the audio so far (zero beyond), as the board's late path is handed a copy of the cells and the audio; the tail after the slot's end completes it. `E <slot> <start_ms> <cost_ms> <decodes>`
//! is added per slot; `P` (the AP pass in the stream, for two partners) runs in this mode too, with the SIC at `T` in the stream; `Q` is the window path's mode only.
//!
//! The stage is `Rogers` (passes 9, 10, 11, 8) for a message ending `RRR`, `RR73` or `73`, otherwise `Replying` (passes 8, 5).
//!
//! **Not modelled**: the board's `Finalize` (the SNR baseline, the QSO hand-off, the UI), the late path (`sic_passes_osd`, a second core on the board), the resampler (the 8 kHz audio is
//! made before the clock starts), a second core. The gain shift is the slot's own peak (as `rp2350-qemu`); a live capture would use the previous slot's.
//!
//! stdout: `S <slot> <decodes> <emit_ms_start> <emit_cost_ms> <emit_decodes> <backlog_max_ms> <chunk_max_ms> <tail_cost_ms> <post_slotend_ms>` per slot,
//! `D <slot> <message> <dt> <freq> <done_after_slot_end_ms> <done_after_last_symbol_ms> <where>` per decode (`where` = `emit`, `tail` or `osd`),
//! `P <slot> <latest|typical> <partner> <stage> <dt> <freq> <ready_after_last_symbol_ms> <done_after_last_symbol_ms> <done_after_slot_end_ms> <ap_cost_ms> <added> <post_slotend_with_ap_ms>`,
//! `Q <slot> <partner> <stage> <cost_ms> <recovered 0|1>`, `T <decodes> <median post_slotend> <max post_slotend>` at the end. A negative `..after_slot_end` means done before the end.
use std::collections::HashSet;
use std::time::Instant;

use mfsk_core::engine::dsp::resample::resample_to_8k;
use mfsk_core::engine::scalar::Cmplx;
use mfsk_core::engine::source::SliceSource;
use mfsk_core::engine::sync::SyncCandidate;
use mfsk_core::ft8::decode::DecodeDepth;
use mfsk_core::ft8::decode_block::{
    ApContext, ApStage, CellTables, CellsOptions, CellsPart, CellsProducer, CellsWorker, Found,
    Ft8BpScratch, Ft8Rate, GatedSearch, HalfDbCells, OsdOptions, OsdSeeds, SicStorage, SnrBaseline,
    candidate_ready, gain_shift_for_peak, merge_cells_parts, search_cells, search_cells_after,
    sic_passes_with_known, sic_signal_capacity,
};
use mfsk_core::msg::wsjt77::unpack77;

const SLOT_S: f64 = 15.0;
/// The partner's last symbol: 0.5 s + 79 x 0.16 s (`TX_START_OFFSET_S` + the signal), plus its DT.
const LAST_SYMBOL_S: f64 = 0.5 + 12.64;
const CHUNK: usize = 800; // 100 ms at 8 kHz, a CoreS3 chunk
/// Rows the decode of a candidate reads past the row of its first symbol (`coarse_lib.rs`, `ROWS_READ`), and a row's step at 8 kHz (640 samples).
const ROWS_READ: i32 = 157;
const TSTEP_S: f32 = 0.08;

fn load(path: &str) -> Vec<i16> {
    let w = std::fs::read(path).unwrap_or_else(|e| panic!("{path}: {e}"));
    assert!(w.len() > 44 && &w[..4] == b"RIFF", "{path}: not a WAV");
    // a slot is exactly 15.0 s (`qso3_busy.wav` has 67 samples more: they would arrive after the slot's end)
    w[44..]
        .as_chunks::<2>()
        .0
        .iter()
        .take(180_000)
        .map(|b| i16::from_le_bytes(*b))
        .collect()
}

fn message(f: &Found) -> String {
    unpack77(f.res.message77())
        .map(|m| m.split_whitespace().collect::<Vec<_>>().join(" "))
        .unwrap_or_default()
}

struct Stamped {
    msg: String,
    dt: f32,
    freq: f32,
    /// seconds from the slot's start, in the model's clock
    done_s: f64,
    place: &'static str,
}

/// A station of the slot played as the QSO partner.
struct Partner {
    ctx: ApContext,
    msg: String,
    stage: &'static str,
    dt: f32,
    freq: f32,
}

/// `TO FROM x` with two standard calls: `TO` is the operator, `FROM` the partner.
fn partner_of(msg: &str, freq: f32, dt: f32) -> Option<Partner> {
    let t: Vec<&str> = msg.split_whitespace().collect();
    if t.len() != 3 {
        return None;
    }
    let (stage, name) = if matches!(t[2], "RRR" | "RR73" | "73") {
        (ApStage::Rogers, "rogers")
    } else {
        (ApStage::Replying, "replying")
    };
    Some(Partner {
        ctx: ApContext::new(t[0], t[1], stage, freq, dt)?,
        msg: msg.to_string(),
        stage: name,
        dt,
        freq,
    })
}

struct PartnerRun {
    ready_s: f64,
    done_s: f64,
    cost_s: f64,
    added: usize,
}

/// The partner pass on `store`, started at `start_s` of the model's clock.
#[allow(clippy::too_many_arguments)]
fn run_partner(
    worker: &mut CellsWorker<'_>,
    store: &HalfDbCells,
    depth: DecodeDepth,
    found: &mut Vec<Found>,
    stamped: &mut Vec<Stamped>,
    p: &Partner,
    ready_s: f64,
    start_s: f64,
    keep_ctx: bool,
) -> PartnerRun {
    worker.set_ap_context(Some(p.ctx));
    let before = found.len();
    let t = Instant::now();
    let added = worker.decode_partner(store, depth, 0.25, found);
    let cost = t.elapsed().as_secs_f64();
    worker.set_ap_context(keep_ctx.then_some(p.ctx));
    let done_s = start_s + cost;
    for f in &found[before..] {
        stamped.push(Stamped {
            msg: message(f),
            dt: f.res.dt_sec,
            freq: f.res.freq_hz,
            done_s,
            place: "ap",
        });
    }
    PartnerRun {
        ready_s,
        done_s,
        cost_s: cost,
        added,
    }
}

struct Run {
    stamped: Vec<Stamped>,
    emit_start: f64,
    emit_cost: f64,
    emit_found: usize,
    backlog_max: f64,
    chunk_max: f64,
    tail_cost: f64,
    /// the tail taken apart (s): `finish_window` + `into_store`, the search + merge, the candidates' decodes, the OSD pass
    tail_parts: [f64; 4],
    /// the library's part of the board's `Finalize` (s): the SNR baseline of the complete store (`SnrBaseline::new`), and `apply` over every decode
    finalize_parts: [f64; 2],
    /// the early SIC (`sic=T`): when it started on the model's clock, what it cost, what it decoded
    sic_start: f64,
    sic_cost: f64,
    sic_found: usize,
    /// the model's clock when the window path (and the partner pass, if any) is done
    end: f64,
    partner: Option<PartnerRun>,
    store: HalfDbCells,
}

#[allow(clippy::too_many_arguments)]
fn run_slot(
    a: &[i16],
    emit_rows: usize,
    options: &CellsOptions,
    search: &GatedSearch,
    tables: &CellTables,
    worker: &mut CellsWorker<'_>,
    partner: Option<&Partner>,
    early_sic: Option<f64>,
    ctx_rounds: bool,
) -> Run {
    let rate = Ft8Rate::Hz8000;
    // `ctx` (the QSO context set on the worker for the whole slot, so the SIC's rounds and the tail run the AP rung on the candidates near the partner)
    worker.set_ap_context(partner.filter(|_| ctx_rounds).map(|p| p.ctx));
    let depth = options.depth();
    let osd_k = match options.osd {
        OsdOptions::Capped { k, .. } => k,
        _ => 0,
    };
    let peak = a.iter().map(|&s| (s as i32).abs()).max().unwrap_or(0);
    let mut producer = CellsProducer::new(rate, search, gain_shift_for_peak(peak)).expect("8 kHz");
    let mut found: Vec<Found> = Vec::new();
    let mut stamped: Vec<Stamped> = Vec::new();
    let mut early_cands = Vec::new();
    let mut sic_part: Option<(CellsPart, usize)> = None;
    // `PI3_STAGED=1` (with `sic=T`): the window path's early emit runs as well, and the SIC starts from what it decoded (`sic_passes_with_known`): the emit's candidates are not decoded again in the first round
    let staged = early_sic.is_some() && std::env::var_os("PI3_STAGED").is_some();
    let (mut core_free, mut backlog_max, mut chunk_max) = (0.0f64, 0.0f64, 0.0f64);
    let (mut emit_start, mut emit_cost, mut emit_found) = (f64::NAN, 0.0f64, 0usize);
    let mut emitted = false;
    let (mut sic_start, mut sic_cost, mut sic_found) = (f64::NAN, 0.0f64, 0usize);
    let mut sic_done = false;
    // `PI3_PASSES=<n>`: the SIC's passes in all (the preset's otherwise)
    let passes = std::env::var("PI3_PASSES")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(options.sic.map_or(1, |s| s.passes));
    let mut win: Vec<i16> = Vec::with_capacity(3_200 + 2_560 + CHUNK);
    let (mut first, mut arrived) = (0usize, 0usize);
    // the rows the partner pass reads: the candidates within the context's DT window, each a decode's span
    let partner_rows = partner
        .map(|p| ((p.dt + ApContext::WINDOW_DT_S + 0.5) / TSTEP_S).round() as i32 + ROWS_READ);
    let mut partner_run: Option<PartnerRun> = None;

    while arrived < a.len() {
        let n = CHUNK.min(a.len() - arrived);
        win.extend_from_slice(&a[arrived..arrived + n]);
        arrived += n;
        let t_arr = arrived as f64 / 8000.0;
        let start = t_arr.max(core_free);
        backlog_max = backlog_max.max(start - t_arr);
        let t0 = Instant::now();
        producer.advance_window(&win, first);
        let keep = producer.first_needed().clamp(first, arrived);
        if keep - first >= 2_560 {
            win.drain(..keep - first);
            first = keep;
        }
        let cost = t0.elapsed().as_secs_f64();
        chunk_max = chunk_max.max(cost);
        core_free = start + cost;

        if (early_sic.is_none() || staged)
            && !emitted
            && producer.store().filled_rows() >= emit_rows
        {
            emitted = true;
            emit_start = core_free;
            let t1 = Instant::now();
            let store = producer.store();
            let part = search_cells(store, search, store.carrier_bins());
            let list = merge_cells_parts(&[part], search, rate);
            for (c, hs) in list.iter().take(options.max_cand) {
                if candidate_ready(store, c) {
                    early_cands.push(c.clone());
                    if let Some(f) = worker.decode_candidate_hs(store, c, *hs, depth, 0.25) {
                        stamped.push(Stamped {
                            msg: message(&f),
                            dt: f.res.dt_sec,
                            freq: f.res.freq_hz,
                            done_s: emit_start + t1.elapsed().as_secs_f64(),
                            place: "emit",
                        });
                        found.push(f);
                    }
                }
            }
            emit_cost = t1.elapsed().as_secs_f64();
            emit_found = found.len();
            core_free = emit_start + emit_cost;
        }

        // The early SIC (`sic=T`): the late path's flow (`CellsOptions::p1_late`) on a **copy** of the store as it is at T and the audio so far (zero beyond),
        // as the board's late path gets a copy of the cells and the audio; everything it costs is on this core.
        if let Some(t_sic) = early_sic
            && !sic_done
            && t_arr + 1e-9 >= t_sic
        {
            sic_done = true;
            sic_start = core_free;
            let known0: Vec<Found> = if staged {
                std::mem::take(&mut found)
            } else {
                Vec::new()
            };
            let emit_cands = if staged {
                std::mem::take(&mut early_cands)
            } else {
                Vec::new()
            };
            let mut storage = SicStorage::new(
                rate,
                sic_signal_capacity(options.max_cand, passes) + known0.len(),
            );
            let t1 = Instant::now();
            let now = producer.store();
            let part = search_cells(now, search, now.carrier_bins());
            let list = merge_cells_parts(std::slice::from_ref(&part), search, rate);
            sic_part = Some((part, now.filled_rows()));
            early_cands = list
                .iter()
                .take(options.max_cand)
                .map(|(c, _)| c.clone())
                .collect();
            let mut copy = HalfDbCells::new(rate, now.first_bin(), now.n_freq(), now.n_time());
            copy.copy_from(now);
            let mut audio = a[..arrived].to_vec();
            audio.resize(a.len(), 0);
            // staged: the candidates the emit tried (decoded or not: the same cells give the same answer) are not the first round's
            let mut list_round: Vec<(SyncCandidate, u8)> = list
                .iter()
                .filter(|(c, _)| {
                    !emit_cands.iter().any(|e| {
                        (e.freq_hz - c.freq_hz).abs() <= 3.2 && (e.dt_sec - c.dt_sec).abs() <= 0.12
                    })
                })
                .cloned()
                .collect();
            // `PI3_STAGED=eq`: the same candidate budget as the unstaged SIC (the emit's attempts count against it); any other value: the emit's candidates are extra
            if std::env::var("PI3_STAGED").as_deref() == Ok("eq") {
                list_round.truncate(options.max_cand.saturating_sub(emit_cands.len()));
            }
            let results = sic_passes_with_known(
                &mut SliceSource(&audio),
                rate,
                search,
                options.max_cand,
                passes,
                if staged { &list_round } else { &list },
                &mut copy,
                tables,
                &mut {
                    let scratch = match std::env::var("PI3_WHOLE") {
                        // `PI3_WHOLE=<dB>` / `PI3_WHOLE=none`: the subtraction over the whole slot a signal at a time, the frame start of a decode at that SNR or
                        // more refined (`SicScratch::whole_slot`)
                        Ok(v) => storage.scratch().whole_slot(v.parse().ok()),
                        Err(_) => storage.scratch(),
                    };
                    // `PI3_LATER_CAP=<n>`: a pass after the second decodes at most n candidates (`SicScratch::later_cap`)
                    match std::env::var("PI3_LATER_CAP")
                        .ok()
                        .and_then(|v| v.parse().ok())
                    {
                        Some(n) => scratch.later_cap(n),
                        None => scratch,
                    }
                },
                known0,
                |cells, cands, max_cand, known| {
                    if matches!(options.osd, OsdOptions::Inline { .. }) {
                        // the OSD at once, inside the staircase (`sic_passes`' round)
                        let _ = worker.decode_round(cells, cands, max_cand, depth, 0.25, known);
                    } else {
                        worker.decode_round_osd(cells, cands, max_cand, depth, 0.25, known, osd_k);
                    }
                },
            );
            sic_cost = t1.elapsed().as_secs_f64();
            core_free = sic_start + sic_cost;
            for r in &results {
                stamped.push(Stamped {
                    msg: unpack77(r.message77())
                        .map(|m| m.split_whitespace().collect::<Vec<_>>().join(" "))
                        .unwrap_or_default(),
                    dt: r.dt_sec,
                    freq: r.freq_hz,
                    done_s: core_free,
                    place: "sic",
                });
            }
            sic_found = results.len();
        }

        if let (Some(p), Some(rows)) = (partner, partner_rows)
            && partner_run.is_none()
            && producer.store().filled_rows() as i32 > rows
        {
            let r = run_partner(
                worker,
                producer.store(),
                depth,
                &mut found,
                &mut stamped,
                p,
                t_arr,
                core_free,
                ctx_rounds,
            );
            core_free = r.done_s;
            partner_run = Some(r);
        }
    }

    // the slot has ended: the last chunk is complete at SLOT_S; the tail starts when the core is free
    let tail_start = core_free.max(SLOT_S);
    let t2 = Instant::now();
    producer.finish_window(&win, first);
    let store = producer.into_store();
    let t_finish = t2.elapsed().as_secs_f64();
    // `PI3_INC=1`: the tail's search made from the early SIC's (`search_cells_after`: only the positions that read a row written since); `PI3_INC=check` also compares its list with the whole search's, outside the timing
    let inc = std::env::var("PI3_INC").ok();
    let part = match (&inc, &sic_part) {
        (Some(_), Some((p, f))) => search_cells_after(&store, search, store.carrier_bins(), p, *f),
        _ => search_cells(&store, search, store.carrier_bins()),
    };
    let list = merge_cells_parts(&[part], search, rate);
    let t_search = t2.elapsed().as_secs_f64() - t_finish;
    for (c, hs) in list.iter().take(options.max_cand) {
        let has = early_cands
            .iter()
            .any(|e| (e.freq_hz - c.freq_hz).abs() <= 3.2 && (e.dt_sec - c.dt_sec).abs() <= 0.12);
        if !has && let Some(f) = worker.decode_candidate_hs(&store, c, *hs, depth, 0.25) {
            stamped.push(Stamped {
                msg: message(&f),
                dt: f.res.dt_sec,
                freq: f.res.freq_hz,
                done_s: tail_start + t2.elapsed().as_secs_f64(),
                place: "tail",
            });
            found.push(f);
        }
    }
    let t_decode = t2.elapsed().as_secs_f64() - t_finish - t_search;
    if inc.as_deref() == Some("check") {
        let whole = merge_cells_parts(
            &[search_cells(&store, search, store.carrier_bins())],
            search,
            rate,
        );
        let key = |v: &[(SyncCandidate, u8)]| {
            v.iter()
                .map(|(c, h)| {
                    (
                        c.freq_hz.to_bits(),
                        c.dt_sec.to_bits(),
                        c.score.to_bits(),
                        *h,
                    )
                })
                .collect::<Vec<_>>()
        };
        println!(
            "C {}",
            if key(&whole) == key(&list) {
                "same"
            } else {
                "DIFFERENT"
            }
        );
    }
    let before = found.len();
    let t_o = Instant::now();
    worker.osd_pass(&store, osd_k, depth, &mut found);
    let _ = worker.take_bp_stats();
    let t_osd = t_o.elapsed().as_secs_f64();
    let tail_cost = t2.elapsed().as_secs_f64();
    let end_window = tail_start + tail_cost;
    for f in &found[before..] {
        stamped.push(Stamped {
            msg: message(f),
            dt: f.res.dt_sec,
            freq: f.res.freq_hz,
            done_s: end_window,
            place: "osd",
        });
    }
    // the library's part of `Finalize`: not charged to the model's clock (the board's other parts are not modelled), measured on its own
    let t_f = Instant::now();
    let base = SnrBaseline::new(&store, tables);
    let t_base = t_f.elapsed().as_secs_f64();
    let t_f = Instant::now();
    for f in found.iter_mut() {
        base.apply(&store, tables, f);
    }
    let t_apply = t_f.elapsed().as_secs_f64();
    let mut end = end_window;
    if let (Some(p), None) = (partner, &partner_run) {
        // its rows were not all in before the slot's end: the pass runs after the tail
        let r = run_partner(
            worker,
            &store,
            depth,
            &mut found,
            &mut stamped,
            p,
            SLOT_S,
            end_window,
            ctx_rounds,
        );
        end = r.done_s;
        partner_run = Some(r);
    }
    worker.set_ap_context(None);
    Run {
        stamped,
        emit_start,
        emit_cost,
        emit_found,
        backlog_max,
        chunk_max,
        tail_cost,
        tail_parts: [t_finish, t_search, t_decode, t_osd],
        finalize_parts: [t_base, t_apply],
        sic_start,
        sic_cost,
        sic_found,
        end,
        partner: partner_run,
        store,
    }
}

/// The decoded stations of a run, once each, that can play a partner.
fn stations(run: &Run) -> Vec<Partner> {
    let mut seen = HashSet::new();
    run.stamped
        .iter()
        .filter(|s| seen.insert(s.msg.clone()))
        .filter_map(|s| partner_of(&s.msg, s.freq, s.dt))
        .collect()
}

fn main() {
    let mut args: Vec<String> = std::env::args().skip(1).collect();
    // `sic=T`: no emit; the late path's flow runs once at T seconds into the slot, on the store and the audio so far
    let early_sic: Option<f64> = match args
        .first()
        .and_then(|a| a.strip_prefix("sic="))
        .and_then(|t| t.parse().ok())
    {
        Some(t) => {
            args.remove(0);
            Some(t)
        }
        None => None,
    };
    // `osd=inline` / `osd=inline-ad`: the OSD at once for every attempt the staircase fails (`ft8b.f90`'s ten runs / the four of seeds `a`, `d`), instead of the board's capped one
    let osd_inline: Option<OsdSeeds> = match args.first().map(String::as_str) {
        Some("osd=inline") => Some(OsdSeeds::Faithful),
        Some("osd=inline-ad") => Some(OsdSeeds::AD),
        _ => None,
    };
    if osd_inline.is_some() {
        args.remove(0);
    }
    // `ctx`: the QSO context is set on the worker for the whole slot in the `P` runs, so the SIC's rounds run the AP rung on the candidates near the partner (what `ap_busy_cells` shows is needed for a reply
    // that a strong neighbour overlaps), not only the separate `decode_partner` pass
    let ctx_rounds = args.first().is_some_and(|a| a == "ctx");
    if ctx_rounds {
        args.remove(0);
    }
    let emit_rows: usize = match args.first().and_then(|a| a.parse().ok()) {
        Some(n) => {
            args.remove(0);
            n
        }
        None => 174,
    };
    let mut options = if early_sic.is_some() {
        CellsOptions::p1_late()
    } else {
        CellsOptions::p0_window()
    };
    if let Some(seeds) = osd_inline {
        options = options.with_osd(OsdOptions::Inline { seeds });
    }
    let depth = options.depth();
    let pool = if early_sic.is_some() {
        100
    } else {
        30usize.max(options.max_cand)
    };
    let search = GatedSearch::new(200.0, 3000.0, 1.3, pool);
    let tables = CellTables::new();
    let mut cs: Box<[[Cmplx<f32>; 8]; 79]> = vec![[Cmplx::<f32>::default(); 8]; 79]
        .try_into()
        .expect("79 x 8");
    let mut bp = Box::new(Ft8BpScratch::new());
    let mut worker = CellsWorker::new(&mut cs, &mut bp, &tables).with_options(&options);
    worker.reserve_osd_work();

    let (mut total, mut posts) = (0usize, Vec::<f64>::new());
    for path in &args {
        let slot = std::path::Path::new(path)
            .file_stem()
            .unwrap()
            .to_string_lossy()
            .to_string();
        let a = resample_to_8k(&load(path), 12_000);
        let run = run_slot(
            &a,
            emit_rows,
            &options,
            &search,
            &tables,
            &mut worker,
            None,
            early_sic,
            false,
        );
        let uniq: HashSet<&String> = run.stamped.iter().map(|s| &s.msg).collect();
        let post = (run.end - SLOT_S) * 1e3;
        println!(
            "S {slot} {} {:.0} {:.1} {} {:.1} {:.1} {:.1} {:.1}",
            uniq.len(),
            run.emit_start * 1e3,
            run.emit_cost * 1e3,
            run.emit_found,
            run.backlog_max * 1e3,
            run.chunk_max * 1e3,
            run.tail_cost * 1e3,
            post
        );
        println!(
            "B {slot} {:.1} {:.1} {:.1} {:.1} {:.1} {:.1}",
            run.tail_parts[0] * 1e3,
            run.tail_parts[1] * 1e3,
            run.tail_parts[2] * 1e3,
            run.tail_parts[3] * 1e3,
            run.finalize_parts[0] * 1e3,
            run.finalize_parts[1] * 1e3
        );
        if early_sic.is_some() {
            println!(
                "E {slot} {:.0} {:.1} {}",
                run.sic_start * 1e3,
                run.sic_cost * 1e3,
                run.sic_found
            );
        }
        let mut seen = HashSet::new();
        for s in &run.stamped {
            if seen.insert(&s.msg) {
                println!(
                    "D {slot} {} {:.2} {:.1} {:.0} {:.0} {}",
                    s.msg,
                    s.dt,
                    s.freq,
                    (s.done_s - SLOT_S) * 1e3,
                    (s.done_s - (LAST_SYMBOL_S + s.dt as f64)) * 1e3,
                    s.place
                );
            }
        }
        total += uniq.len();
        posts.push(post);

        let all = stations(&run);
        // Q: every station as a partner, on the complete store, nothing known (the window path's mode only)
        if early_sic.is_none() {
            for p in &all {
                worker.set_ap_context(Some(p.ctx));
                let mut known: Vec<Found> = Vec::new();
                let t = Instant::now();
                worker.decode_partner(&run.store, depth, 0.25, &mut known);
                let cost = t.elapsed().as_secs_f64();
                worker.set_ap_context(None);
                let rec = known.iter().any(|f| message(f) == p.msg);
                println!(
                    "Q {slot} {} {} {:.1} {}",
                    p.msg.replace(' ', "_"),
                    p.stage,
                    cost * 1e3,
                    u8::from(rec)
                );
            }
        }

        // P: two stations as the partner, the pass in the stream: the one with the **latest DT** (its rows are written last: the hardest case) and the one with the DT
        // nearest 0.2 s (an ordinary partner)
        let by_dt = |x: &&Partner, y: &&Partner| {
            x.dt.partial_cmp(&y.dt).unwrap_or(std::cmp::Ordering::Equal)
        };
        let near = |x: &&Partner, y: &&Partner| {
            (x.dt - 0.2)
                .abs()
                .partial_cmp(&(y.dt - 0.2).abs())
                .unwrap_or(std::cmp::Ordering::Equal)
        };
        let mut picks: Vec<(&str, &Partner)> = Vec::new();
        if let Some(p) = all.iter().max_by(by_dt) {
            picks.push(("latest", p));
        }
        if let Some(p) = all.iter().min_by(near)
            && !picks.iter().any(|(_, q)| q.msg == p.msg)
        {
            picks.push(("typical", p));
        }
        // `PI3_PARTNERS=n`: at most n partner runs a slot (both by default)
        let n_partners = std::env::var("PI3_PARTNERS")
            .ok()
            .and_then(|v| v.parse().ok())
            .unwrap_or(2usize);
        for (kind, p) in picks.into_iter().take(n_partners) {
            let with = run_slot(
                &a,
                emit_rows,
                &options,
                &search,
                &tables,
                &mut worker,
                Some(p),
                early_sic,
                ctx_rounds,
            );
            if let Some(r) = &with.partner {
                let last = LAST_SYMBOL_S + p.dt as f64;
                println!(
                    "P {slot} {kind} {} {} {:.2} {:.1} {:.0} {:.0} {:.0} {:.1} {} {:.1} {:.1}",
                    p.msg.replace(' ', "_"),
                    p.stage,
                    p.dt,
                    p.freq,
                    (r.ready_s - last) * 1e3,
                    (r.done_s - last) * 1e3,
                    (r.done_s - SLOT_S) * 1e3,
                    r.cost_s * 1e3,
                    r.added,
                    (with.end - SLOT_S) * 1e3,
                    with.sic_cost * 1e3
                );
            }
        }
    }
    posts.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let med = posts.get(posts.len() / 2).copied().unwrap_or(f64::NAN);
    let max = posts.last().copied().unwrap_or(f64::NAN);
    println!("T {total} {med:.1} {max:.1}");
}
