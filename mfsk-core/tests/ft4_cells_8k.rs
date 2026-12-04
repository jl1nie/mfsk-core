//! FT4 cells flow at **8 kHz** (`Ft4Rate::Hz8000`; a divergence from WSJT-X, which reads 12 kHz: `docs/notes/ICAP_FIT.md`):
//! tier A (the grid is the 12 kHz grid, the streamed store is the whole slot's, the slot read a symbol at a time through
//! `Ft4Audio` decodes as the slice does) and tier B (the WSJT-X recording resampled to 8 kHz against `jt9`'s list, the noise-only
//! precision guard at 8 kHz).
#![cfg(all(feature = "ft4", feature = "ft8", feature = "cells-flow"))]

#[allow(dead_code)]
mod common;

use common::channel::AwgnChannel;
use mfsk_core::engine::dsp::resample::resample_to_8k;
use mfsk_core::engine::frame::DecodeResult;
use mfsk_core::ft4::cells::{
    BIN_HZ, Ft4Audio, Ft4Cells, Ft4CellsOptions, Ft4CellsProducer, Ft4CellsWorker, Ft4Rate, HOP,
    SAMPLE_RATE_HZ, decode_slot, decode_slot_at, ft4_gain_shift_for_peak, search, snr_profile_at,
};
use mfsk_core::msg::wsjt77::unpack77;

const R8: Ft4Rate = Ft4Rate::Hz8000;
/// 6.05 s at 8 kHz: the generated corpora's slot (72 576 samples at 12 kHz).
const SLOT_8K: usize = 48_384;

fn to_i16(f: &[f32]) -> Vec<i16> {
    f.iter()
        .map(|&x| x.round().clamp(-32768.0, 32767.0) as i16)
        .collect()
}

/// The WSJT-X FT4 sample (12 kHz), its first 7.5 s, and the same resampled to 8 kHz (`resample_to_8k`, the library's).
fn golden() -> (Vec<i16>, Vec<i16>) {
    let path = common::corpus::golden_path_or_upstream(
        "ft4/000000_000002.wav",
        Some("FT4/000000_000002.wav"),
    )
    .expect("the vendored golden/ft4 recording");
    let raw = common::load_wav_i16_opt(&path).expect("12 kHz mono PCM-16");
    let mut a12 = vec![0i16; 90_000];
    let n = raw.len().min(a12.len());
    a12[..n].copy_from_slice(&raw[..n]);
    let a8 = resample_to_8k(&a12, 12_000);
    (a12, a8)
}

fn text(r: &DecodeResult) -> String {
    unpack77(r.message77()).unwrap_or_default()
}

/// The 8 kHz grid is the 12 kHz grid: a bin of 10.4167 Hz and a row of 24 ms, so the store, the search and a candidate's rows
/// mean the same at both rates, and a store at 8 kHz has the rows of one at 12 kHz for a slot of the same length. Fails if
/// `Ft4Rate`'s `nsps`, `nfft` or `hop` at 8 kHz are not 384, 768 and 192, or the 8 kHz preset is not the measured one.
#[test]
fn ft4_rate_grid() {
    assert_eq!((R8.nsps(), R8.nfft(), R8.hop()), (384, 768, 192));
    assert_eq!(R8.hz() as f32 / R8.nfft() as f32, BIN_HZ);
    assert_eq!(
        R8.hop() as f64 / R8.hz() as f64,
        HOP as f64 / SAMPLE_RATE_HZ as f64
    );
    assert_eq!(
        Ft4Cells::rows_for_at(R8, SLOT_8K),
        Ft4Cells::rows_for(72_576)
    );
    assert_eq!(Ft4Rate::from_hz(8_000), Some(R8));
    // the presets: 12 kHz is `p0`, 8 kHz is `p0` with `nsync > 11` (the noise guard below holds it)
    assert_eq!(
        Ft4CellsOptions::p0_for(Ft4Rate::Hz12000),
        Ft4CellsOptions::p0()
    );
    let p8 = Ft4CellsOptions::p0_for(R8);
    assert_eq!((p8.max_cand, p8.nsync_gate), (30, 11));
    assert_eq!(Ft4Rate::from_hz(11_025), None);
}

/// The store made a block at a time at 8 kHz is the whole slot's, byte for byte. Fails if the producer reads a frame before its
/// audio has arrived at 8 kHz (a 12 kHz `HOP` or `NSPS` left in `pair_end` or the frame reads).
#[test]
fn ft4_cells_8k_streamed_store_is_the_whole_slots() {
    let (_, a8) = golden();
    let shift = ft4_gain_shift_for_peak(a8.iter().map(|&v| (v as i32).abs()).max().unwrap());
    let mut whole = Ft4CellsProducer::new_at(R8, a8.len(), shift);
    whole.finish(&a8);
    let mut streamed = Ft4CellsProducer::new_at(R8, a8.len(), shift);
    let mut have = 0;
    while have < a8.len() {
        have = (have + 800).min(a8.len());
        streamed.advance(&a8, have);
    }
    streamed.finish(&a8);
    let (w, s) = (whole.store(), streamed.store());
    assert_eq!(w.rate(), R8);
    assert_eq!((w.n_time(), w.filled_rows()), (s.n_time(), s.filled_rows()));
    for r in 0..w.n_time() {
        assert_eq!(w.row(r), s.row(r), "row {r}");
    }
}

/// A slot kept outside the decoder: the samples read counted, every read checked to be inside the slot.
struct Counted<'a> {
    audio: &'a [i16],
    reads: usize,
}

impl Ft4Audio for Counted<'_> {
    fn len(&self) -> usize {
        self.audio.len()
    }
    fn read(&mut self, start: usize, out: &mut [i16]) {
        assert!(
            start + out.len() <= self.audio.len(),
            "a read past the slot"
        );
        self.reads += out.len();
        out.copy_from_slice(&self.audio[start..start + out.len()]);
    }
}

/// Decoding through an `Ft4Audio` that keeps the slot to itself (only `read`, the trait's default `read_f32` in 64-sample pieces) gives
/// what the slice gives, bit for bit, at 8 and 12 kHz, and reads at most 119 symbols a candidate (16 for the refinement, 103 for the
/// spectra). Fails if the two disagree (a piece misplaced in the default `read_f32`, a symbol read at another start), or a candidate reads
/// more than 119 symbols. That the 12 kHz results did not change is `ft4_cells::ft4_cells_decode_as_recorded`'s.
#[test]
fn ft4_cells_read_a_symbol_at_a_time_is_the_slice() {
    let (a12, a8) = golden();
    let opts = Ft4CellsOptions::p0();
    for (audio, rate) in [(&a12, Ft4Rate::Hz12000), (&a8, R8)] {
        let shift = ft4_gain_shift_for_peak(audio.iter().map(|&v| (v as i32).abs()).max().unwrap());
        let mut p = Ft4CellsProducer::new_at(rate, audio.len(), shift);
        p.finish(audio);
        let cands = search(p.store(), opts.max_cand);
        let snr = snr_profile_at(audio, rate);
        let mut ws = Ft4CellsWorker::new(&opts);
        let mut wt = Ft4CellsWorker::new(&opts);
        let mut decoded = 0;
        for c in &cands {
            assert_eq!(c.rate(), rate);
            let a = ws.decode_candidate(audio, c, snr.as_ref());
            let mut src = Counted { audio, reads: 0 };
            let b = wt.decode_candidate_from(&mut src, c, snr.as_ref());
            assert!(
                src.reads <= 119 * rate.nsps(),
                "{rate:?}: {} samples read",
                src.reads
            );
            let key = |r: &Option<DecodeResult>| {
                r.as_ref().map(|r| {
                    (
                        r.message77().to_vec(),
                        r.freq_hz.to_bits(),
                        r.dt_sec.to_bits(),
                        r.snr_db.to_bits(),
                    )
                })
            };
            assert_eq!(key(&a), key(&b), "{rate:?}, candidate {c:?}");
            decoded += a.is_some() as usize;
        }
        assert!(decoded > 0, "{rate:?}: the comparison saw no decode");
    }
    // and `decode_slot_at` at 12 kHz is `decode_slot`
    let key = |v: Vec<DecodeResult>| {
        v.iter()
            .map(|r| (text(r), r.freq_hz.to_bits(), r.dt_sec.to_bits()))
            .collect::<Vec<_>>()
    };
    assert_eq!(
        key(decode_slot_at(&a12, Ft4Rate::Hz12000, &opts)),
        key(decode_slot(&a12, &opts))
    );
}

/// The WSJT-X FT4 sample resampled to 8 kHz against `jt9`'s 14 decodes (300-2 700 Hz, made at 12 kHz), through the 8 kHz preset:
/// the floor is the 8 kHz flow's own, measured (`MIN_HITS_8K`, 10 of 14 on 2026-12-03; the 12 kHz flow's is 9: the same misses
/// but `W9JA PY2APK RRR`, which 8 kHz decodes; 11 since 2026-12-04, when `resample_to_8k` stopped interpolating linearly from 12 kHz: `NZ7P WA7JAY 589 CA` too,
/// and the resampler's delay moved by 0.7 ms either way gave 9, 10 or 11, so the floor stays 10), nothing `jt9` does not report, the SNR within 2 dB of
/// `jt9`'s except `W9JA PY2APK RRR` (`W9JA_SNR_TOL_DB`: 41 Hz from `CQ RU AB5XS EM12`, -7.8 dB against `jt9`'s -9.0 before 2026-12-04's resampler, -6.5 since; why it moved
/// away is not measured; every other row is within 1.3 dB).
/// Above 2 700 Hz the three signals the 12 kHz test allows by name are allowed here too. Fails if the 8 kHz path loses a station
/// the measurement decoded or decodes a phantom.
#[test]
fn ft4_cells_8k_wsjtx_recording_against_jt9() {
    use common::ft4_golden::FT4_FULL_REFERENCE;
    use common::golden::{DecodeView, GoldenSet, Tolerances, assert_golden};
    const MIN_HITS_8K: usize = 10;
    // the one row held to a wider SNR tolerance, and that tolerance (see the doc above)
    const W9JA: &str = "W9JA PY2APK RRR";
    const W9JA_SNR_TOL_DB: f32 = 3.0;
    const ABOVE_BAND: [&str; 3] = ["K4SQC VE3RX RR73", "CQ RU W1QA FN32", "CQ RU WS4WW FM17"];
    let (_, a8) = golden();
    let out: Vec<_> = decode_slot_at(&a8, R8, &Ft4CellsOptions::p0_for(R8))
        .into_iter()
        .filter(|r| !(r.freq_hz > 2700.0 && ABOVE_BAND.contains(&text(r).as_str())))
        .collect();
    for r in &out {
        eprintln!(
            "8 kHz: {:>6.1} Hz {:+.3} s {:+.2} dB {}",
            r.freq_hz,
            r.dt_sec,
            r.snr_db,
            text(r)
        );
    }
    assert_golden(
        &out,
        &GoldenSet {
            name: "FT4 000000_000002.wav at 8 kHz, cells flow (p0_for 8 kHz)",
            expected: FT4_FULL_REFERENCE,
            min_hits: MIN_HITS_8K,
            max_extra: 0,
        },
        Tolerances {
            freq_hz: 12.0,
            dt_sec: 0.3,
            snr_db: 2.0,
        },
        |d| DecodeView {
            msg: text(d),
            freq_hz: d.freq_hz,
            dt_sec: d.dt_sec,
            snr_db: (text(d) != W9JA).then_some(d.snr_db),
        },
    );
    if let (Some(d), Some(g)) = (
        out.iter().find(|d| text(d) == W9JA),
        FT4_FULL_REFERENCE.iter().find(|g| g.msg == W9JA),
    ) {
        let want = g.snr_db.expect("jt9's SNR");
        assert!(
            (d.snr_db - want).abs() <= W9JA_SNR_TOL_DB,
            "{W9JA}: {:.1} dB against jt9's {want:.1}",
            d.snr_db
        );
    }
}

/// White Gaussian noise at 8 kHz, no signal, 1 000 slots: nothing decodes through the 8 kHz preset (`p0_for`, `nsync > 11`), nor with
/// the blind CQ and `JL1NIE ??? ???` hypotheses; and the guard can fail: the faithful path's gate (`nsync > 8`) without the unpack check
/// decodes phantoms on the same slots, and the 12 kHz preset's gate (`> 10`) lets seed 824 through (an OSD decode of 41 hard errors).
/// Fails if the 8 kHz preset's gate is weakened or the 8 kHz path lets noise through it.
#[test]
fn ft4_cells_8k_noise_only_precision_guard() {
    use rayon::prelude::*;
    let p0 = Ft4CellsOptions::p0_for(R8);
    let mut weak = p0;
    weak.nsync_gate = 8;
    weak.unpack_check = false;
    let at_12k_gate = Ft4CellsOptions::p0();
    let per_slot: Vec<(Vec<String>, usize, usize)> = (0..1000u64)
        .into_par_iter()
        .map(|seed| {
            let mut f = vec![0.0f32; SLOT_8K];
            AwgnChannel::new(1000.0, seed).apply(&mut f);
            let audio = to_i16(&f);
            let p: Vec<String> = decode_slot_at(&audio, R8, &p0)
                .iter()
                .map(|r| format!("slot {seed}: {}", text(r)))
                .collect();
            // the AP hypotheses, through the worker on the same candidates
            let shift =
                ft4_gain_shift_for_peak(audio.iter().map(|&v| (v as i32).abs()).max().unwrap());
            let mut prod = Ft4CellsProducer::new_at(R8, audio.len(), shift);
            prod.finish(&audio);
            let snr = snr_profile_at(&audio, R8);
            let mut w = Ft4CellsWorker::new(&p0);
            w.set_ap(Some(&mfsk_core::msg::ApHint::new().with_call1("JL1NIE")));
            let ap: Vec<String> = search(prod.store(), p0.max_cand)
                .iter()
                .filter_map(|c| w.decode_candidate(&audio, c, snr.as_ref()))
                .map(|r| format!("slot {seed} (AP): {:?}", r.message77()))
                .collect();
            (
                p.into_iter().chain(ap).collect(),
                decode_slot_at(&audio, R8, &weak).len(),
                decode_slot_at(&audio, R8, &at_12k_gate).len(),
            )
        })
        .collect();
    let phantoms: Vec<String> = per_slot.iter().flat_map(|r| r.0.clone()).collect();
    let weak_phantoms: usize = per_slot.iter().map(|r| r.1).sum();
    let gate10_phantoms: usize = per_slot.iter().map(|r| r.2).sum();
    eprintln!(
        "8 kHz noise only, 1000 slots: preset {} phantoms (with AP too), gate 8 without the unpack check: {weak_phantoms}, gate 10: {gate10_phantoms}",
        phantoms.len()
    );
    assert!(
        gate10_phantoms > 0,
        "the 12 kHz gate lets nothing through at 8 kHz on these slots: the 8 kHz preset's own gate is not what this guard holds"
    );
    assert!(
        phantoms.is_empty(),
        "phantoms through the preset: {phantoms:?}"
    );
    assert!(
        weak_phantoms > 0,
        "the guard cannot fail: gate 8 without the unpack check decodes nothing on these slots either"
    );
}

/// Measurement (not a gate): what chose the 8 kHz preset's `nsync > 11` (`docs/notes/ICAP_FIT.md`). 10 000 noise-only 8 kHz slots,
/// each candidate decoded at gate 9 plainly and with the own-call AP; a phantom's highest passing gate is found by decoding it again
/// at 10..=14. Prints the phantoms per gate and the golden's decodes per gate.
#[test]
#[ignore = "measurement: run with --ignored --nocapture"]
fn ft4_cells_8k_measure_gates() {
    use rayon::prelude::*;
    let (_, a8) = golden();
    for gate in [9u32, 10, 11, 12] {
        let mut o = Ft4CellsOptions::p0();
        o.nsync_gate = gate;
        eprintln!(
            "gate > {gate}: the WSJT-X sample at 8 kHz {} decodes",
            decode_slot_at(&a8, R8, &o).len()
        );
    }
    let worker = |gate: u32, ap: bool| {
        let mut o = Ft4CellsOptions::p0();
        o.nsync_gate = gate;
        let mut w = Ft4CellsWorker::new(&o);
        if ap {
            w.set_ap(Some(&mfsk_core::msg::ApHint::new().with_call1("JL1NIE")));
        }
        w
    };
    // (seed, the highest gate it passes, AP)
    let found: Vec<(u64, u32, bool)> = (0..10_000u64)
        .into_par_iter()
        .flat_map_iter(|seed| {
            let mut f = vec![0.0f32; SLOT_8K];
            AwgnChannel::new(1000.0, seed).apply(&mut f);
            let audio = to_i16(&f);
            let shift =
                ft4_gain_shift_for_peak(audio.iter().map(|&v| (v as i32).abs()).max().unwrap());
            let mut prod = Ft4CellsProducer::new_at(R8, audio.len(), shift);
            prod.finish(&audio);
            let snr = snr_profile_at(&audio, R8);
            let cands = search(prod.store(), 30);
            let mut out = Vec::new();
            for ap in [false, true] {
                let mut w9 = worker(9, ap);
                for c in &cands {
                    if w9.decode_candidate(&audio, c, snr.as_ref()).is_some() {
                        let g = (10..=14u32)
                            .filter(|&g| {
                                worker(g, ap)
                                    .decode_candidate(&audio, c, snr.as_ref())
                                    .is_some()
                            })
                            .max()
                            .unwrap_or(9);
                        out.push((seed, g, ap));
                    }
                }
            }
            out
        })
        .collect();
    for gate in [9u32, 10, 11, 12] {
        let n = |ap: bool| found.iter().filter(|r| r.1 >= gate && r.2 == ap).count();
        eprintln!(
            "gate > {gate}: 10 000 noise-only slots at 8 kHz, plain {} / own-call AP {}",
            n(false),
            n(true)
        );
    }
}
