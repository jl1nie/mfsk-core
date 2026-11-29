//! What the CoreS3 window path's **low-ranked candidates** are worth: the cells flow (`CellsOptions::p0_window`, fixed-point, the board's numeric path) with `max_cand` 30 as shipped and cut to 24 / 20 / 16 / 12,
//! on real recordings, against what WSJT-X's `jt9` decodes from them. `#[ignore]`d, tier C. A question of `docs/notes/FT8_WINDOW_AND_COARSE_DESIGN.md` section 36c: on the board the work after the slot's end is
//! the emit's lowest-ranked candidates (hard-sync 13 down to 8) and the OSD attempts they queue; **none of those candidates decodes by BP, the new decodes come from the OSD**. A cap drops the candidates from both the
//! BP and the OSD queue, so this measures what that costs in decodes and what it saves in time.
//!
//! Corpora: the 22 recordings vendored in `embedded-poc/assets` with `tests/fixtures/ft8_lib_jt9_beta6.tsv`, and, when `FT8_LIB_BUSY_DIR` (`.../ft8_lib/test/wav/20m_busy`) and `FT8_LIB_BUSY_REF` (`file<TAB>freq<TAB>dt<TAB>snr<TAB>message`, one
//! line per `jt9 -8 -d 3 -L 200 -H 3000` decode) are set, ft8_lib's 38 busy 20 m slots.
//!
//! ```sh
//! FT8_LIB_BUSY_DIR=... FT8_LIB_BUSY_REF=... cargo test -p mfsk-core --release --features full,fixed-point,internal-testing --test cells_tail_ablation -- --ignored --nocapture
//! ```

#![cfg(all(feature = "fixed-point", feature = "internal-testing"))]

#[allow(dead_code)]
mod common;

use std::collections::{BTreeMap, BTreeSet};
use std::path::PathBuf;
use std::time::Instant;

use mfsk_core::engine::dsp::resample::resample_to_8k;
use mfsk_core::engine::scalar::Cmplx;
use mfsk_core::engine::source::SliceSource;
use mfsk_core::ft8::decode_block::{
    CellTables, CellsOptions, CellsWorker, Ft8BpScratch, Ft8Rate, GatedSearch,
    coarse_sync_gated_cells,
};
use mfsk_core::msg::wsjt77::unpack77;

const CAPS: &[usize] = &[30, 24, 20, 16, 12];

fn norm(s: &str) -> String {
    s.split_whitespace().collect::<Vec<_>>().join(" ")
}

/// `(slot name, 12 kHz audio, jt9's messages)` for every slot of both corpora that is present.
fn slots() -> Vec<(String, Vec<i16>, BTreeSet<String>)> {
    let mut out = Vec::new();
    let assets = PathBuf::from(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../embedded-poc/assets"
    ));
    let tsv = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/tests/fixtures/ft8_lib_jt9_beta6.tsv"
    ))
    .unwrap();
    let mut by_file: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
    for l in tsv.lines().filter(|l| !l.starts_with('#')) {
        let f: Vec<&str> = l.split('\t').collect();
        by_file
            .entry(f[0].to_string())
            .or_default()
            .insert(norm(f[4]));
    }
    for (name, msgs) in by_file {
        let p = assets.join(format!("{name}.wav"));
        if p.exists() {
            out.push((name, common::load_wav_i16(p), msgs));
        }
    }
    if let (Ok(dir), Ok(reference)) = (
        std::env::var("FT8_LIB_BUSY_DIR"),
        std::env::var("FT8_LIB_BUSY_REF"),
    ) {
        let mut by_file: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
        for l in std::fs::read_to_string(reference).unwrap().lines() {
            let f: Vec<&str> = l.split('\t').collect();
            by_file
                .entry(f[0].to_string())
                .or_default()
                .insert(norm(f[4]));
        }
        for (name, msgs) in by_file {
            let p = PathBuf::from(&dir).join(format!("{name}.wav"));
            if p.exists() {
                out.push((format!("busy/{name}"), common::load_wav_i16(p), msgs));
            }
        }
    }
    out
}

/// The window path's flow with `cap` candidates (`window()` of `cells_ap.rs`): the BP staircase over the candidates, the OSD deferred and capped at 6; the messages decoded.
fn window(audio: &[i16], cap: usize) -> Vec<String> {
    let a = resample_to_8k(audio, 12_000);
    let opts = CellsOptions::p0_window().with_max_cand(cap);
    let (cands, cells) = coarse_sync_gated_cells(
        &mut SliceSource(&a),
        Ft8Rate::Hz8000,
        &GatedSearch::new(200.0, 3000.0, 1.3, cap),
        1,
    )
    .expect("8 kHz");
    let tables = CellTables::new();
    let mut cs: Box<[[Cmplx<f32>; 8]; 79]> = vec![[Cmplx::<f32>::default(); 8]; 79]
        .try_into()
        .expect("79 x 8");
    let mut bp = Box::new(Ft8BpScratch::new());
    let mut w = CellsWorker::new(&mut cs, &mut bp, &tables).with_options(&opts);
    let mut known = Vec::new();
    w.decode_round_osd(
        &cells,
        &cands,
        opts.max_cand,
        opts.depth(),
        0.25,
        &mut known,
        6,
    );
    known
        .iter()
        .filter_map(|f| unpack77(f.res.message77()))
        .map(|m| norm(&m))
        .collect()
}

#[test]
#[ignore = "tier C: real recordings; run with --ignored --nocapture"]
fn cells_window_with_fewer_candidates() {
    let slots = slots();
    assert!(!slots.is_empty(), "no recordings found");
    eprintln!(
        "{} slots, jt9's decodes: {}",
        slots.len(),
        slots.iter().map(|s| s.2.len()).sum::<usize>()
    );
    eprintln!(
        "{:<8} {:>9} {:>10} {:>8} {:>9} {:>11}",
        "max_cand", "decodes", "in jt9's", "extras", "vs 30", "host ms/slot"
    );
    let mut base_hits = 0usize;
    for &cap in CAPS {
        let (mut total, mut hits, mut extras, mut ms) = (0usize, 0usize, 0usize, 0.0f64);
        for (_, audio, reference) in &slots {
            let t0 = Instant::now();
            let got: BTreeSet<String> = window(audio, cap).into_iter().collect();
            ms += t0.elapsed().as_secs_f64() * 1000.0;
            total += got.len();
            hits += got.intersection(reference).count();
            extras += got.difference(reference).count();
        }
        if cap == 30 {
            base_hits = hits;
        }
        eprintln!(
            "{cap:<8} {total:>9} {hits:>10} {extras:>8} {:>+9} {:>11.0}",
            hits as i64 - base_hits as i64,
            ms / slots.len() as f64
        );
    }
}

/// The late path (`p0_late`: 30 candidates, two SIC passes) over the same slot, 8 kHz as the board's.
fn late(audio: &[i16]) -> Vec<String> {
    use mfsk_core::ft8::decode_block::decode_block_cells_with;
    let a = resample_to_8k(audio, 12_000);
    decode_block_cells_with(
        &a,
        Ft8Rate::Hz8000,
        &GatedSearch::new(200.0, 3000.0, 1.3, 30),
        &CellsOptions::p0_late(),
    )
    .expect("8 kHz")
    .iter()
    .filter_map(|r| unpack77(r.message77()))
    .map(|m| norm(&m))
    .collect()
}

/// What the app ends up with for a slot: the window path's decodes (cut to `cap` candidates) **and** the late path's. Does a cut to the window path cost the final list anything?
#[test]
#[ignore = "tier C: real recordings; run with --ignored --nocapture"]
fn final_decodes_with_a_capped_window() {
    let slots = slots();
    assert!(!slots.is_empty(), "no recordings found");
    let late_sets: Vec<BTreeSet<String>> = slots
        .iter()
        .map(|s| late(&s.1).into_iter().collect())
        .collect();
    let refs: usize = slots.iter().map(|s| s.2.len()).sum();
    let late_hits: usize = slots
        .iter()
        .zip(&late_sets)
        .map(|(s, l)| l.intersection(&s.2).count())
        .sum();
    let late_total: usize = late_sets.iter().map(|l| l.len()).sum();
    eprintln!(
        "{} slots, jt9: {refs}; the late path alone (30 candidates, 2 SIC passes): {late_total} decodes, {late_hits} in jt9's",
        slots.len()
    );
    eprintln!(
        "{:<8} {:>14} {:>16} {:>18} {:>10}",
        "window", "window alone", "window + late", "against late alone", "extras"
    );
    for &cap in CAPS {
        let (mut w_hits, mut u_hits, mut u_extras) = (0usize, 0usize, 0usize);
        for ((_, audio, reference), l) in slots.iter().zip(&late_sets) {
            let w: BTreeSet<String> = window(audio, cap).into_iter().collect();
            w_hits += w.intersection(reference).count();
            let u: BTreeSet<String> = w.union(l).cloned().collect();
            u_hits += u.intersection(reference).count();
            u_extras += u.difference(reference).count();
        }
        eprintln!(
            "{cap:<8} {w_hits:>14} {u_hits:>16} {:>+18} {u_extras:>10}",
            u_hits as i64 - late_hits as i64
        );
    }
}
