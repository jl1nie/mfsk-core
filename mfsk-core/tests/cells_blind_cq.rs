//! The board's blind-CQ rung of the cells flow (`CellsWorker::with_blind_cq`, `CellsOptions::blind_cq`; `ft8b.f90`'s `iaptype 1`, pass 12, on the board's numeric path): tier A
//! (the switch reaches the rung, the presets leave it off) and tier B (its precision on noise and on ft8_lib's 22 real recordings against `jt9`'s list).
//!
//! **Fails if** the rung is not reached through the worker or the options, reports another pass, runs in a preset, decodes anything from noise, or decodes on the 22
//! recordings fewer of `jt9`'s messages or more that `jt9` did not print than measured (2026-12-06).
#![cfg(all(
    feature = "cells-flow",
    feature = "cells-ap",
    feature = "internal-testing"
))]
#[allow(dead_code)]
mod common;

use common::channel::AwgnChannel;
use mfsk_core::engine::dsp::resample::resample_to_8k;
use mfsk_core::engine::frame::DecodeResult;
use mfsk_core::engine::source::SliceSource;
use mfsk_core::engine::tx::{message_to_tones, synth_lead_samples, synthesize};
use mfsk_core::ft8::Ft8;
use mfsk_core::ft8::decode_block::{
    ApContext, ApStage, CellTables, CellsOptions, CellsWorker, Found, Ft8BpScratch, Ft8Rate,
    GatedSearch, OsdOptions, coarse_sync_gated_cells, decode_block_cells_with,
};
use mfsk_core::msg::wsjt77::{pack77, unpack77};

const RATE: u32 = 8_000;
const SLOT: usize = 120_000;

fn search() -> GatedSearch {
    GatedSearch::new(200.0, 3000.0, 1.3, 30)
}

fn decode(audio: &[i16], blind_cq: bool) -> Vec<DecodeResult> {
    decode_block_cells_with(
        audio,
        Ft8Rate::Hz8000,
        &search(),
        &CellsOptions::p0_window().with_blind_cq(blind_cq),
    )
    .expect("8 kHz")
}

/// The window path as `decode_block_cells_with` runs it, with the QSO context `ctx` set on the worker, and with `partner` the partner pass (`decode_partner`) after the round.
fn decode_ctx(
    audio: &[i16],
    blind_cq: bool,
    ctx: Option<ApContext>,
    partner: bool,
) -> Vec<DecodeResult> {
    let options = CellsOptions::p0_window().with_blind_cq(blind_cq);
    let (cands, cells) =
        coarse_sync_gated_cells(&mut SliceSource(audio), Ft8Rate::Hz8000, &search(), 1)
            .expect("8 kHz");
    let tables = CellTables::new();
    let mut cs: Box<[[mfsk_core::engine::scalar::Cmplx<f32>; 8]; 79]> =
        vec![[mfsk_core::engine::scalar::Cmplx::<f32>::default(); 8]; 79]
            .try_into()
            .expect("79 x 8");
    let mut bp = Box::new(Ft8BpScratch::new());
    let mut w = CellsWorker::new(&mut cs, &mut bp, &tables)
        .with_options(&options)
        .with_ap_context(ctx);
    let mut known: Vec<Found> = Vec::new();
    let OsdOptions::Capped { k, .. } = options.osd else {
        unreachable!("p0_window caps the OSD")
    };
    w.decode_round_osd(
        &cells,
        &cands,
        options.max_cand,
        options.depth(),
        0.25,
        &mut known,
        k,
    );
    if partner {
        w.decode_partner(&cells, options.depth(), 0.25, &mut known);
    }
    known.into_iter().map(|f| f.res).collect()
}

fn text(d: &DecodeResult) -> String {
    unpack77(d.message77())
        .map(|m| m.split_whitespace().collect::<Vec<_>>().join(" "))
        .unwrap_or_default()
}

/// One 8 kHz slot: `msg` at `f0` Hz, its first symbol at 0.5 s, at `snr_db` in 2500 Hz, AWGN of `seed` (or noise alone with `msg` `None`).
fn slot(msg: Option<(&str, &str, &str)>, f0: f32, snr_db: f32, seed: u64) -> Vec<i16> {
    let mut x = vec![0.0f32; SLOT];
    if let Some((a, b, c)) = msg {
        let bits = pack77(a, b, c).expect("pack77");
        let tones = message_to_tones::<Ft8>(&bits);
        let s = synthesize::<Ft8>(&tones, RATE, f0, 1.0);
        let start = RATE as usize / 2 - synth_lead_samples::<Ft8>(RATE);
        for (o, v) in x[start..].iter_mut().zip(&s) {
            *o += v;
        }
    }
    // a unit sine's power 0.5 over the noise in 2500 Hz of the 4000 Hz band
    let sigma = (0.5 / (10f32.powf(snr_db / 10.0) * 2500.0 / 4000.0)).sqrt();
    AwgnChannel::new(sigma, seed).apply(&mut x);
    let scale = 3_000.0 / sigma;
    x.iter()
        .map(|v| (v * scale).clamp(-32_768.0, 32_767.0) as i16)
        .collect()
}

/// A weak `CQ` the staircase fails: with the rung it decodes, as pass 12; without it, not. Across a fixed set of slots near the threshold the rung must add at least
/// one `CQ K1ABC FN42` and every decode must be that message. **Fails if** the worker's flag does not reach the rung (`with_blind_cq` ignored, the gate in
/// `process_candidates.rs` wrong), the rung reports another pass, or it decodes anything else.
#[test]
fn a_cq_below_the_staircase_decodes_only_with_blind_cq() {
    let (mut gained, mut tried) = (0, 0);
    for snr in [-20.0f32, -21.0, -22.0, -23.0] {
        for seed in 0..6u64 {
            let a = slot(Some(("CQ", "K1ABC", "FN42")), 1_210.0, snr, 1_000 + seed);
            let off = decode(&a, false);
            let on = decode(&a, true);
            tried += 1;
            for d in off.iter().chain(&on) {
                assert_eq!(
                    text(d),
                    "CQ K1ABC FN42",
                    "snr {snr} seed {seed}: a decode the slot does not hold"
                );
            }
            assert!(
                off.iter().all(|d| d.pass != 12),
                "the rung ran with the flag off"
            );
            if off.is_empty() && !on.is_empty() {
                assert_eq!(
                    on[0].pass, 12,
                    "snr {snr} seed {seed}: the gain is not the blind-CQ pass"
                );
                gained += 1;
            }
            // the rung only adds: what the staircase decodes stays
            assert!(
                off.len() <= on.len(),
                "snr {snr} seed {seed}: the rung lost a decode"
            );
        }
    }
    eprintln!("blind CQ: {gained} of {tried} slots decoded only with the rung");
    assert!(
        gained >= 1,
        "the rung never decoded a CQ the staircase failed"
    );
}

/// The rung runs only in the QSO stages upstream tries `iaptype 1` in (`ft8b.f90:77-82`): with a `Rogers` or `Replying` context set (the partner far from the `CQ`, so its own rung
/// does not reach it) no slot of the weak-`CQ` set gains pass 12; with `Signoff` the same slots gain what they gain with no context. **Fails if** the rung ignores the context's stage.
#[test]
fn blind_cq_runs_only_in_the_stages_upstream_tries_it_in() {
    let ctx = |st| ApContext::new("JA1ZZZ", "VK3YYY", st, 2_600.0, 0.0);
    let (mut none, mut signoff) = (0, 0);
    for snr in [-20.0f32, -21.0, -22.0, -23.0] {
        for seed in 0..6u64 {
            let a = slot(Some(("CQ", "K1ABC", "FN42")), 1_210.0, snr, 1_000 + seed);
            let p12 = |v: &[DecodeResult]| v.iter().any(|d| d.pass == 12);
            for st in [ApStage::Rogers, ApStage::Replying] {
                assert!(
                    !p12(&decode_ctx(&a, true, ctx(st), false)),
                    "snr {snr} seed {seed}: the rung ran in {st:?}"
                );
            }
            none += usize::from(p12(&decode_ctx(&a, true, None, false)));
            signoff += usize::from(p12(&decode_ctx(&a, true, ctx(ApStage::Signoff), false)));
        }
    }
    eprintln!("blind CQ by stage: no context {none}, Signoff {signoff}");
    assert!(
        none >= 1 && signoff == none,
        "no context {none}, Signoff {signoff}"
    );
}

/// The options carry the flag to the worker, and no preset has it on. **Fails if** `CellsWorker::with_options` drops `blind_cq`, or a preset turns it on.
#[test]
fn options_carry_blind_cq_to_the_worker() {
    assert!(
        !CellsOptions::PLAIN.blind_cq
            && !CellsOptions::p0_window().blind_cq
            && !CellsOptions::p1_late().blind_cq
    );
    // the first slot of the set above that only the rung decodes
    let found = [-21.0f32, -22.0, -23.0].iter().any(|&snr| {
        (0..6u64).any(|seed| {
            let a = slot(Some(("CQ", "K1ABC", "FN42")), 1_210.0, snr, 1_000 + seed);
            decode(&a, false).is_empty() && decode(&a, true).iter().any(|d| d.pass == 12)
        })
    });
    assert!(found, "with_blind_cq on the options never reached the rung");
}

/// Noise alone, 1 000 seeded slots (about 13 000 candidates through the staircase): the board's rung lets out exactly what the faithful ladder's pass 12 (`ladder_ap`,
/// `process_candidates.rs` step 4, the reference) lets out of the same slots, and no more than measured. Measured 2026-12-06: 1 false `CQ` here for both (on 10 000
/// slots 12 for both, the same 12; the plain flow 2, from the OSD). **Fails if** the rung's hypothesis or acceptance moves away from the faithful pass 12 (seen to fail
/// with the i3 lock dropped from `ApLock::blind_cq`); the hard-error ceiling is not what bounds these (the false accepts have at most 29 errors: loosening it by 6
/// changed nothing on 3 000 slots).
#[cfg(feature = "fft-rustfft")]
#[test]
fn blind_cq_lets_out_of_noise_what_the_faithful_pass_12_does() {
    use rayon::prelude::*;
    let run = |board: bool| -> Vec<String> {
        let mut v: Vec<String> = (0..1_000u64)
            .into_par_iter()
            .flat_map_iter(|seed| {
                let a = slot(None, 0.0, -10.0, 50_000 + seed);
                let o = CellsOptions::p0_window()
                    .with_blind_cq(board)
                    .with_ladder_ap(!board);
                decode_block_cells_with(&a, Ft8Rate::Hz8000, &search(), &o)
                    .expect("8 kHz")
                    .iter()
                    .map(|d| format!("{seed} {} pass {}", text(d), d.pass))
                    .collect::<Vec<_>>()
            })
            .collect();
        v.sort();
        v
    };
    let (board, faithful) = (run(true), run(false));
    eprintln!("noise, 1 000 slots: board rung {board:?}, faithful pass 12 {faithful:?}");
    assert_eq!(
        board, faithful,
        "the board's rung and the faithful pass 12 differ on noise"
    );
    assert!(
        board.len() <= 1,
        "false accepts from noise: {board:?} (measured 1)"
    );
}

/// ft8_lib's 22 real recordings against `jt9`'s list (`tests/fixtures/ft8_lib_jt9_beta6.tsv`, 402 messages): with the rung, the decodes of `jt9`'s and the ones `jt9` did
/// not print, against the window path without it. Measured 2026-12-06: see the constants. **Fails if** the rung loses a message of `jt9`'s, adds fewer than measured, or
/// adds more that `jt9` did not print.
#[test]
fn blind_cq_on_the_real_recordings_against_jt9() {
    const REFERENCE: &str = include_str!("fixtures/ft8_lib_jt9_beta6.tsv");
    let rows: Vec<(&str, String)> = REFERENCE
        .lines()
        .filter(|l| !l.starts_with('#') && !l.is_empty())
        .map(|l| {
            let c: Vec<&str> = l.split('\t').collect();
            (c[0], c[4].split_whitespace().collect::<Vec<_>>().join(" "))
        })
        .collect();
    let mut files: Vec<&str> = rows.iter().map(|r| r.0).collect();
    files.sort();
    files.dedup();
    let (mut hit, mut extra) = ([0usize; 2], [0usize; 2]);
    for f in files {
        let p = format!(
            "{}/../embedded-poc/assets/{f}.wav",
            env!("CARGO_MANIFEST_DIR")
        );
        let w = std::fs::read(&p).unwrap_or_else(|e| panic!("vendored wav {p}: {e}"));
        let s: Vec<i16> = w[44..]
            .as_chunks::<2>()
            .0
            .iter()
            .take(180_000)
            .map(|b| i16::from_le_bytes(*b))
            .collect();
        let a = resample_to_8k(&s, 12_000);
        let refs: Vec<&String> = rows.iter().filter(|r| r.0 == f).map(|r| &r.1).collect();
        for (i, on) in [false, true].into_iter().enumerate() {
            let mut got: Vec<String> = decode(&a, on).iter().map(text).collect();
            got.sort();
            got.dedup();
            hit[i] += got.iter().filter(|m| refs.contains(m)).count();
            extra[i] += got.iter().filter(|m| !refs.contains(m)).count();
        }
    }
    eprintln!(
        "22 recordings, 402 of jt9's: off {} (+{} not in jt9's), blind CQ {} (+{})",
        hit[0], extra[0], hit[1], extra[1]
    );
    assert!(hit[1] >= hit[0], "the rung lost decodes");
    assert!(
        hit[1] >= BLIND_CQ_HITS,
        "blind CQ: {} of jt9's, measured {BLIND_CQ_HITS}",
        hit[1]
    );
    assert!(
        extra[1] <= BLIND_CQ_MAX_EXTRA,
        "blind CQ: {} not in jt9's list, measured {BLIND_CQ_MAX_EXTRA}",
        extra[1]
    );
    // and none of its own: the rung adds no output `jt9` lacks beyond what the window path gives without it (an absolute ceiling alone would let a phantom of the
    // rung through if the window path's own extras ever fell)
    assert!(
        extra[1] <= extra[0],
        "the rung added outputs jt9 lacks: {} against {} without it",
        extra[1],
        extra[0]
    );
}

/// Measured 2026-12-06: 293 of `jt9`'s 402 with the rung (282 without), 3 not in `jt9`'s list either way.
const BLIND_CQ_HITS: usize = 293;
const BLIND_CQ_MAX_EXTRA: usize = 3;
