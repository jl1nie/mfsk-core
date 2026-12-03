// SPDX-License-Identifier: GPL-3.0-only
//! The cells flow's **window path in time**: the audio arrives in 100 ms chunks, the producer builds the store as it does on the board, the search starts at the emit, the
//! tail runs after the slot's end; per decode, when it is done against the signal's last symbol. For the P2 class (`docs/notes/PROFILES.md`) and the reply budget of
//! `docs/notes/FT8_REPLY_TIMELINE.md`: `pi3_sweep` decodes a whole slot at once, and its milliseconds are an upper bound on the work, not the time after the end.
//!
//! ```text
//! cargo run --release -p mfsk-core --features full,cells-flow,internal-testing --example pi3_stream -- [emit_rows] slot.wav...
//! ```
//!
//! `emit_rows` (default 174, the row pair 87 of the board's emit; the store has 2 rows per 0.16 s pair, so row r is filled at about r x 0.08 s) is the first argument when it is a number.
//!
//! **A virtual-time, one-core model driven by measured costs.** Audio time is exact (chunk `i` is complete at `i x 0.1 s`); every piece of work is *run* and its wall cost measured
//! with `Instant`; the core is a serial server: a piece of work starts when its input has arrived **and** the core is free (`start = max(arrival, core_free)`), so a slow emit
//! delays the chunks that arrive during it, as on the board's core 0. Nothing sleeps: a slot takes its compute time, not 15 s, and the result does not depend on the machine's
//! other work except through the costs themselves. Run it with `taskset -c 0` on the Pi (one core, as the model says).
//!
//! What it models and does not: the producer, the emit's search and the decodes of the candidates whose rows have all arrived (`candidate_ready`), then, after the last chunk, the
//! store's completion, the full search, the candidates with no early counterpart, and the capped OSD pass: `embedded-early`'s flow in time. **Not modelled**: the board's `Finalize`
//! (the SNR baseline, the QSO hand-off, the UI), the late path (`sic_passes_osd`, a second core on the board), the QSO-context AP pass (`CellsWorker::decode_partner`), the resampler
//! (the 8 kHz audio is made before the clock starts), a second core. The gain shift is the slot's own peak (as `rp2350-qemu`); a live capture would use the previous slot's.
//!
//! stdout: `S <slot> <decodes> <emit_ms_start> <emit_cost_ms> <emit_decodes> <backlog_max_ms> <chunk_max_ms> <tail_cost_ms> <post_slotend_ms>` per slot,
//! `D <slot> <message> <dt> <freq> <done_after_slot_end_ms> <done_after_last_symbol_ms> <where>` per decode (`where` = `emit`, `tail` or `osd`),
//! `T <decodes> <median post_slotend> <max post_slotend>` at the end. Negative `done_after_slot_end_ms` means done before the slot's end.
use std::collections::HashSet;
use std::time::Instant;

use mfsk_core::engine::dsp::resample::resample_to_8k;
use mfsk_core::engine::scalar::Cmplx;
use mfsk_core::ft8::decode_block::{
    CellTables, CellsOptions, CellsProducer, CellsWorker, Found, Ft8BpScratch, Ft8Rate,
    GatedSearch, OsdOptions, candidate_ready, gain_shift_for_peak, merge_cells_parts, search_cells,
};
use mfsk_core::msg::wsjt77::unpack77;

const SLOT_S: f64 = 15.0;
/// The partner's last symbol: 0.5 s + 79 x 0.16 s (`TX_START_OFFSET_S` + the signal), plus its DT.
const LAST_SYMBOL_S: f64 = 0.5 + 12.64;
const CHUNK: usize = 800; // 100 ms at 8 kHz, a CoreS3 chunk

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

fn main() {
    let mut args: Vec<String> = std::env::args().skip(1).collect();
    let emit_rows: usize = match args.first().and_then(|a| a.parse().ok()) {
        Some(n) => {
            args.remove(0);
            n
        }
        None => 174,
    };
    let options = CellsOptions::p0_window();
    let depth = options.depth();
    let osd_k = match options.osd {
        OsdOptions::Capped { k, .. } => k,
        _ => 0,
    };
    let search = GatedSearch::new(200.0, 3000.0, 1.3, 30usize.max(options.max_cand));
    let rate = Ft8Rate::Hz8000;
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
        let peak = a.iter().map(|&s| (s as i32).abs()).max().unwrap_or(0);
        let mut producer =
            CellsProducer::new(rate, &search, gain_shift_for_peak(peak)).expect("8 kHz");

        let mut found: Vec<Found> = Vec::new();
        let mut stamped: Vec<Stamped> = Vec::new();
        let mut early_cands = Vec::new();
        let (mut core_free, mut backlog_max, mut chunk_max) = (0.0f64, 0.0f64, 0.0f64);
        let (mut emit_start, mut emit_cost, mut emit_found) = (f64::NAN, 0.0f64, 0usize);
        let mut emitted = false;
        let mut win: Vec<i16> = Vec::with_capacity(3_200 + 2_560 + CHUNK);
        let (mut first, mut arrived) = (0usize, 0usize);

        let push = |found: &mut Vec<Found>,
                    stamped: &mut Vec<Stamped>,
                    f: Found,
                    done_s: f64,
                    place: &'static str| {
            stamped.push(Stamped {
                msg: message(&f),
                dt: f.res.dt_sec,
                freq: f.res.freq_hz,
                done_s,
                place,
            });
            found.push(f);
        };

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

            if !emitted && producer.store().filled_rows() >= emit_rows {
                emitted = true;
                emit_start = core_free;
                let t1 = Instant::now();
                let store = producer.store();
                let part = search_cells(store, &search, store.carrier_bins());
                let list = merge_cells_parts(&[part], &search, rate);
                for (c, hs) in list.iter().take(options.max_cand) {
                    if candidate_ready(store, c) {
                        early_cands.push(c.clone());
                        if let Some(f) = worker.decode_candidate_hs(store, c, *hs, depth, 0.25) {
                            let done = emit_start + t1.elapsed().as_secs_f64();
                            push(&mut found, &mut stamped, f, done, "emit");
                        }
                    }
                }
                emit_cost = t1.elapsed().as_secs_f64();
                emit_found = found.len();
                core_free = emit_start + emit_cost;
            }
        }

        // the slot has ended: the last chunk is complete at SLOT_S; the tail starts when the core is free
        let tail_start = core_free.max(SLOT_S);
        let t2 = Instant::now();
        producer.finish_window(&win, first);
        let store = producer.into_store();
        let part = search_cells(&store, &search, store.carrier_bins());
        let list = merge_cells_parts(&[part], &search, rate);
        for (c, hs) in list.iter().take(options.max_cand) {
            let has = early_cands.iter().any(|e| {
                (e.freq_hz - c.freq_hz).abs() <= 3.2 && (e.dt_sec - c.dt_sec).abs() <= 0.12
            });
            if !has && let Some(f) = worker.decode_candidate_hs(&store, c, *hs, depth, 0.25) {
                let done = tail_start + t2.elapsed().as_secs_f64();
                push(&mut found, &mut stamped, f, done, "tail");
            }
        }
        let before = found.len();
        worker.osd_pass(&store, osd_k, depth, &mut found);
        let _ = worker.take_bp_stats();
        let tail_cost = t2.elapsed().as_secs_f64();
        let end = tail_start + tail_cost;
        for f in &found[before..] {
            stamped.push(Stamped {
                msg: message(f),
                dt: f.res.dt_sec,
                freq: f.res.freq_hz,
                done_s: end,
                place: "osd",
            });
        }

        let uniq: HashSet<&String> = stamped.iter().map(|s| &s.msg).collect();
        let post = (end - SLOT_S) * 1e3;
        println!(
            "S {slot} {} {:.0} {:.1} {} {:.1} {:.1} {:.1} {:.1}",
            uniq.len(),
            emit_start * 1e3,
            emit_cost * 1e3,
            emit_found,
            backlog_max * 1e3,
            chunk_max * 1e3,
            tail_cost * 1e3,
            post
        );
        let mut seen = HashSet::new();
        for s in &stamped {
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
    }
    posts.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let med = posts.get(posts.len() / 2).copied().unwrap_or(f64::NAN);
    let max = posts.last().copied().unwrap_or(f64::NAN);
    println!("T {total} {med:.1} {max:.1}");
}
