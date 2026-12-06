// SPDX-License-Identifier: GPL-3.0-only
//! Where the cells flow's **SIC passes** spend their time, for the question "can a second core make the late path fit the reply budget" (`docs/notes/FT8_REPLY_TIMELINE.md`).
//!
//! ```text
//! cargo run --release -p mfsk-core --features full,cells-flow,internal-testing --example pi3_sic_split -- [passes] slot.wav...
//! ```
//!
//! One slot at a time, whole slot, the flow of `cells:sic<N>osd` (`CellsOptions::p1_late()`: 30 candidates, the OSD capped at 6 a round, `passes` default 2), taken apart with
//! [`sic_passes_with`], whose `round` closure is exactly what a two-core firmware shares between its workers (the library's own doc: "everything else (the subtraction, the searches,
//! the signals) stays on the calling core"). Timed:
//!
//! - `build`: `coarse_sync_gated_cells`: the cells of the whole slot **and** the first search. In the stream (`pi3_stream`) this happens during reception, not after the slot's end;
//! - `sic`: the whole call of `sic_passes_with` (every round, every subtraction, every later search);
//! - `round<i>`: the closure's time in round `i` (the candidates' BP staircase and the capped OSD: independent per candidate, the part a second core can take);
//! - `rest` = `sic` - sum of the rounds: the subtraction, the residual's search, the signal bookkeeping: **serial**.
//!
//! `osd=inline` / `osd=inline-ad` as the first argument: the OSD at once instead of the board's capped one.
//!
//! stdout per slot: `S <slot> <decodes> <build_ms> <sic_ms> <round_1_ms> <round_2_ms> ... <rest_ms>`. Nothing here changes a decode: the closure is `sic_passes_osd`'s.
use std::time::Instant;

use mfsk_core::engine::dsp::resample::resample_to_8k;
use mfsk_core::engine::scalar::Cmplx;
use mfsk_core::engine::source::SliceSource;
use mfsk_core::ft8::decode_block::{
    CellTables, CellsOptions, CellsWorker, Ft8BpScratch, Ft8Rate, GatedSearch, OsdOptions,
    OsdSeeds, SicStorage, coarse_sync_gated_cells, sic_passes_with, sic_signal_capacity,
};

/// `cells_flow::RETRY_MIN_SHIFT` (not exported): a quarter cell.
const RETRY_MIN_SHIFT: f32 = 0.25;

fn load(path: &str) -> Vec<i16> {
    let w = std::fs::read(path).unwrap_or_else(|e| panic!("{path}: {e}"));
    assert!(w.len() > 44 && &w[..4] == b"RIFF", "{path}: not a WAV");
    w[44..]
        .as_chunks::<2>()
        .0
        .iter()
        .take(180_000)
        .map(|b| i16::from_le_bytes(*b))
        .collect()
}

fn main() {
    let mut args: Vec<String> = std::env::args().skip(1).collect();
    // `osd=inline` / `osd=inline-ad`: the OSD at once (WSJT-X's order) instead of the board's capped one
    let osd_inline: Option<OsdSeeds> = match args.first().map(String::as_str) {
        Some("osd=inline") => Some(OsdSeeds::Faithful),
        Some("osd=inline-ad") => Some(OsdSeeds::AD),
        _ => None,
    };
    if osd_inline.is_some() {
        args.remove(0);
    }
    let passes: usize = match args.first().and_then(|a| a.parse().ok()) {
        Some(n) => {
            args.remove(0);
            n
        }
        None => 2,
    };
    let mut opts = CellsOptions::p1_late();
    if let Some(seeds) = osd_inline {
        opts = opts.with_osd(OsdOptions::Inline { seeds });
    }
    let inline = matches!(opts.osd, OsdOptions::Inline { .. });
    let depth = opts.depth();
    let osd_k = match opts.osd {
        OsdOptions::Capped { k, .. } => k,
        _ => 0,
    };
    let search = GatedSearch::new(200.0, 3000.0, 1.3, 100);
    let tables = CellTables::new();
    let mut cs: Box<[[Cmplx<f32>; 8]; 79]> = vec![[Cmplx::<f32>::default(); 8]; 79]
        .try_into()
        .expect("79 x 8");
    let mut bp = Box::new(Ft8BpScratch::new());
    let mut worker = CellsWorker::new(&mut cs, &mut bp, &tables).with_options(&opts);
    worker.reserve_osd_work();
    let mut storage = SicStorage::new(Ft8Rate::Hz8000, sic_signal_capacity(opts.max_cand, passes));

    for path in &args {
        let slot = std::path::Path::new(path)
            .file_stem()
            .unwrap()
            .to_string_lossy()
            .to_string();
        let a = resample_to_8k(&load(path), 12_000);
        let t0 = Instant::now();
        let (cands, mut cells) =
            coarse_sync_gated_cells(&mut SliceSource(&a), Ft8Rate::Hz8000, &search, 1)
                .expect("8 kHz");
        let build = t0.elapsed().as_secs_f64() * 1e3;
        let mut rounds: Vec<f64> = Vec::new();
        let t1 = Instant::now();
        let results = sic_passes_with(
            &mut SliceSource(&a),
            Ft8Rate::Hz8000,
            &search,
            opts.max_cand,
            passes,
            &cands,
            &mut cells,
            &tables,
            &mut storage.scratch(),
            |cells, cands, max_cand, known| {
                let t = Instant::now();
                if inline {
                    let _ =
                        worker.decode_round(cells, cands, max_cand, depth, RETRY_MIN_SHIFT, known);
                } else {
                    worker.decode_round_osd(
                        cells,
                        cands,
                        max_cand,
                        depth,
                        RETRY_MIN_SHIFT,
                        known,
                        osd_k,
                    );
                }
                rounds.push(t.elapsed().as_secs_f64() * 1e3);
            },
        );
        let sic = t1.elapsed().as_secs_f64() * 1e3;
        let rest = sic - rounds.iter().sum::<f64>();
        let mut line = format!("S {slot} {} {build:.1} {sic:.1}", results.len());
        for r in &rounds {
            line += &format!(" {r:.1}");
        }
        line += &format!(" {rest:.1}");
        println!("{line}");
        let _ = worker.take_bp_stats();
    }
}
