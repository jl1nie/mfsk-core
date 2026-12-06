//! A cheap SIC for the FT4 cells flow (a divergence for the MCU profiles, measured here before any board work; `FT4_CELLS_DESIGN.md` section 15): the
//! first pass's decodes subtracted from the audio (`ft4::subtract::subtract_signal`, and the cells flow's own float and fixed-point
//! subtractions, `FT4_SIC_CHEAP` / `FT4_SIC_FIXED`), then a second pass on the residual: A the first pass's failed candidates again, B those and the search's next 30, C the rows
//! and the search made again on the residual (the reference). Tool, `#[ignore]`d.
#![cfg(all(feature = "ft4", feature = "ft8", feature = "cells-flow"))]

#[allow(dead_code)]
mod common;

use std::collections::BTreeSet;
use std::time::Instant;

use mfsk_core::engine::frame::DecodeResult;
use mfsk_core::ft4::cells::{
    FixedTables, GfskPulse, subtract_cheap, subtract_cheap_blocks, subtract_fixed_blocks,
};
use mfsk_core::ft4::cells::{
    Ft4CellsCand, Ft4CellsOptions, Ft4CellsProducer, Ft4CellsWorker, ft4_gain_shift_for_peak,
    search, snr_profile,
};
use mfsk_core::ft4::subtract::subtract_signal;
use mfsk_core::msg::wsjt77::unpack77;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Pass2 {
    None,
    A,
    B,
    C,
}

#[derive(Default)]
struct Cost {
    subtract_us: u128,
    subtracted: usize,
    subtracted_near: usize,
    pass2_us: u128,
    pass2_cands: usize,
}

fn store_cands(audio: &[i16], n: usize) -> Vec<Ft4CellsCand> {
    let peak = audio.iter().map(|&v| (v as i32).abs()).max().unwrap_or(1);
    let mut p = Ft4CellsProducer::new(audio.len(), ft4_gain_shift_for_peak(peak));
    p.finish(audio);
    search(p.store(), n)
}

fn text(r: &DecodeResult) -> String {
    unpack77(r.message77()).unwrap_or_default()
}

/// One slot: pass 1 on the top 30, then the chosen pass 2; the messages, and what it cost.
fn decode(audio: &[i16], mode: Pass2, cost: &mut Cost) -> BTreeSet<String> {
    let opts = Ft4CellsOptions::p0();
    let snr = snr_profile(audio);
    let mut w = Ft4CellsWorker::new(&opts);
    let cands = store_cands(audio, 60);
    let first = &cands[..cands.len().min(30)];
    let mut got: Vec<DecodeResult> = Vec::new();
    let mut failed: Vec<Ft4CellsCand> = Vec::new();
    for c in first {
        match w.decode_candidate(audio, c, snr.as_ref()) {
            Some(r) if !got.iter().any(|g| g.message77() == r.message77()) => got.push(r),
            Some(_) => {}
            None => failed.push(*c),
        }
    }
    let mut out: BTreeSet<String> = got.iter().map(text).collect();
    if mode == Pass2::None || got.is_empty() {
        return out;
    }
    let mut resid = audio.to_vec();
    let cheap = std::env::var("FT4_SIC_CHEAP").is_ok_and(|v| v == "1");
    let mut pulse = GfskPulse::new();
    let mut fixed = FixedTables::new();
    let t0 = Instant::now();
    // FT4_SIC_NEAR=Hz: subtract only the decodes within that of a failed candidate (mode A)
    let near: Option<f32> = std::env::var("FT4_SIC_NEAR")
        .ok()
        .and_then(|v| v.parse().ok());
    // FT4_SIC_NEAREST=1: per failed candidate only its nearest decode (within FT4_SIC_NEAR); FT4_SIC_MAX=K: at most K, nearest first
    let nearest = std::env::var("FT4_SIC_NEAREST").is_ok_and(|v| v == "1");
    let kmax: usize = std::env::var("FT4_SIC_MAX")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(usize::MAX);
    let h = near.unwrap_or(f32::INFINITY);
    let mut picked: Vec<(f32, usize)> = Vec::new();
    if nearest {
        for c in &failed {
            if let Some((d, j)) = got
                .iter()
                .enumerate()
                .map(|(j, r)| ((c.freq_hz() - r.freq_hz).abs(), j))
                .filter(|(d, _)| *d <= h)
                .min_by(|a, b| a.0.total_cmp(&b.0))
            {
                if let Some(p) = picked.iter_mut().find(|p| p.1 == j) {
                    p.0 = p.0.min(d);
                } else {
                    picked.push((d, j));
                }
            }
        }
    } else {
        for (j, r) in got.iter().enumerate() {
            let d = failed
                .iter()
                .map(|c| (c.freq_hz() - r.freq_hz).abs())
                .fold(f32::INFINITY, f32::min);
            if d <= h {
                picked.push((d, j));
            }
        }
    }
    picked.sort_by(|a, b| a.0.total_cmp(&b.0));
    picked.truncate(kmax);
    let chosen: Vec<DecodeResult> = picked.iter().map(|p| got[p.1].clone()).collect();
    for r in &chosen {
        cost.subtracted_near += 1;
        if cheap {
            let block = std::env::var("FT4_SIC_BLOCK")
                .ok()
                .and_then(|v| v.parse().ok())
                .unwrap_or(usize::MAX);
            if std::env::var("FT4_SIC_FIXED").is_ok_and(|v| v == "1") {
                subtract_fixed_blocks(&mut resid, r, &mut fixed, block);
            } else {
                subtract_cheap_blocks(&mut resid, r, &mut pulse, block);
            }
        } else {
            subtract_signal(&mut resid, r);
        }
    }
    cost.subtract_us += t0.elapsed().as_micros();
    cost.subtracted += got.len();
    let second: Vec<Ft4CellsCand> = match mode {
        Pass2::A => failed,
        Pass2::B => failed
            .into_iter()
            .chain(cands.iter().skip(30).copied())
            .collect(),
        Pass2::C => store_cands(&resid, 30),
        Pass2::None => unreachable!(),
    };
    let t0 = Instant::now();
    for c in &second {
        if let Some(r) = w.decode_candidate(&resid, c, snr.as_ref()) {
            out.insert(text(&r));
        }
    }
    cost.pass2_us += t0.elapsed().as_micros();
    cost.pass2_cands += second.len();
    out
}

#[test]
#[ignore = "tool: run with --ignored --nocapture (needs the ft4_mult corpus for its second part)"]
fn ft4_cells_cheap_sic() {
    use common::ft4_golden::FT4_FULL_REFERENCE;
    let modes = [
        ("1 pass", Pass2::None),
        ("A failed again", Pass2::A),
        ("B + next 30", Pass2::B),
        ("C re-search", Pass2::C),
    ];
    // the WSJT-X sample against jt9's 14 (and the three above 2700 Hz that upstream's messages.txt holds)
    let path = common::corpus::golden_path_or_upstream(
        "ft4/000000_000002.wav",
        Some("FT4/000000_000002.wav"),
    )
    .unwrap();
    let raw = common::load_wav_i16_opt(&path).unwrap();
    let mut audio = vec![0i16; 81_300];
    let n = raw.len().min(audio.len());
    audio[..n].copy_from_slice(&raw[..n]);
    let truth: BTreeSet<&str> = FT4_FULL_REFERENCE
        .iter()
        .map(|g| g.msg)
        .chain(["K4SQC VE3RX RR73", "CQ RU W1QA FN32", "CQ RU WS4WW FM17"])
        .collect();
    for (name, m) in modes {
        let mut c = Cost::default();
        let got = decode(&audio, m, &mut c);
        let hit = got.iter().filter(|t| truth.contains(t.as_str())).count();
        let extra: Vec<&String> = got.iter().filter(|t| !truth.contains(t.as_str())).collect();
        eprintln!(
            "golden  {name:<15} {hit:>2} of 17 (jt9's 14 + 3 above band), extra {extra:?} | subtracted {} of {}, pass 2 {} cands {:.2} ms each",
            c.subtracted_near,
            c.subtracted,
            c.pass2_cands,
            c.pass2_us as f64 / 1e3 / c.pass2_cands.max(1) as f64
        );
    }
    // ft4_mult n20 / n30, 20 files each, against the manifest
    let dir = common::sweep_dir("MFSK_FT4_MULT_DIR", "ft4_mult");
    let man = std::fs::read_to_string(dir.join("manifest.tsv")).unwrap();
    let mut truth: std::collections::BTreeMap<String, BTreeSet<String>> = Default::default();
    for l in man.lines().skip(1) {
        let f: Vec<&str> = l.split('\t').collect();
        truth
            .entry(f[0].to_string())
            .or_default()
            .insert(f[4].to_string());
    }
    for nst in [10, 20, 30] {
        for (name, m) in modes {
            let (mut hit, mut extra, mut total) = (0, 0, 0);
            let mut c = Cost::default();
            for i in 1..=20 {
                let w = format!("ft4_mult_n{nst}_{i:03}.wav");
                let Some(a) = common::load_wav_i16_opt(dir.join(&w)) else {
                    continue;
                };
                let want = &truth[&w];
                let got = decode(&a, m, &mut c);
                total += want.len();
                hit += got.iter().filter(|t| want.contains(*t)).count();
                extra += got.iter().filter(|t| !want.contains(*t)).count();
            }
            eprintln!(
                "n{nst:<3}    {name:<15} {hit:>4} of {total} extra {extra} | subtracted {} of {} decodes, pass 2 {} cands {:.2} ms each",
                c.subtracted_near,
                c.subtracted,
                c.pass2_cands,
                c.pass2_us as f64 / 1e3 / c.pass2_cands.max(1) as f64
            );
        }
    }
}

/// The cheap subtraction against `subtract_signal` on the WSJT-X sample's first-pass decodes, one station at a time from the same
/// audio: the largest sample difference of the two residuals, each residual's power over the frame against the audio's, and the time.
#[test]
#[ignore = "tool: run with --ignored --nocapture"]
fn ft4_cells_cheap_subtract_matches() {
    let path = common::corpus::golden_path_or_upstream(
        "ft4/000000_000002.wav",
        Some("FT4/000000_000002.wav"),
    )
    .unwrap();
    let raw = common::load_wav_i16_opt(&path).unwrap();
    let mut audio = vec![0i16; 81_300];
    let n = raw.len().min(audio.len());
    audio[..n].copy_from_slice(&raw[..n]);
    let opts = Ft4CellsOptions::p0();
    let snr = snr_profile(&audio);
    let mut w = Ft4CellsWorker::new(&opts);
    let mut pulse = GfskPulse::new();
    let (mut t_ref, mut t_cheap) = (0u128, 0u128);
    for c in store_cands(&audio, 30) {
        let Some(r) = w.decode_candidate(&audio, &c, snr.as_ref()) else {
            continue;
        };
        let (mut a1, mut a2) = (audio.clone(), audio.clone());
        let t0 = Instant::now();
        subtract_signal(&mut a1, &r);
        t_ref += t0.elapsed().as_micros();
        let t0 = Instant::now();
        subtract_cheap(&mut a2, &r, &mut pulse);
        t_cheap += t0.elapsed().as_micros();
        let s0 = ((0.5 + r.dt_sec) * 12_000.0) as usize;
        let span = s0.saturating_sub(576)..(s0 + 105 * 576).min(audio.len());
        let pw = |a: &[i16]| -> f64 {
            a[span.clone()]
                .iter()
                .map(|&v| f64::from(v) * f64::from(v))
                .sum::<f64>()
        };
        let worst = a1
            .iter()
            .zip(&a2)
            .map(|(x, y)| (i32::from(*x) - i32::from(*y)).abs())
            .max()
            .unwrap();
        // the station's own tones: the power of its symbol spectra at the tones it sent, before and after
        let tones = mfsk_core::engine::tx::message_to_tones::<mfsk_core::ft4::Ft4>(r.message77());
        let s0i = ((0.5 + r.dt_sec) * 12_000.0).round() as i64;
        let on = |a: &[i16]| -> f64 {
            let cs = mfsk_core::ft4::cells::direct_cs(a, s0i, r.freq_hz);
            tones
                .iter()
                .enumerate()
                .map(|(k, &t)| f64::from(cs[k * 4 + t as usize].norm_sqr()))
                .sum()
        };
        let depth_db = 10.0 * (on(&a2) / on(&audio)).log10();
        eprintln!(
            "{:<26} residual / audio power: subtract_signal {:.4}, cheap {:.4}; worst sample difference {worst}; at its own tones {depth_db:+.1} dB",
            text(&r),
            pw(&a1) / pw(&audio),
            pw(&a2) / pw(&audio)
        );
    }
    eprintln!(
        "time: subtract_signal {:.2} ms, cheap {:.2} ms in all",
        t_ref as f64 / 1e3,
        t_cheap as f64 / 1e3
    );
}

/// Where the subtraction's reference sits against the signal: for the WSJT-X sample's first decode, the depth at its own tones over
/// DT offsets (samples) and carrier offsets (Hz) around the decode's.
#[test]
#[ignore = "tool: run with --ignored --nocapture"]
fn ft4_cells_subtract_alignment() {
    let path = common::corpus::golden_path_or_upstream(
        "ft4/000000_000002.wav",
        Some("FT4/000000_000002.wav"),
    )
    .unwrap();
    let raw = common::load_wav_i16_opt(&path).unwrap();
    let mut audio = vec![0i16; 81_300];
    let n = raw.len().min(audio.len());
    audio[..n].copy_from_slice(&raw[..n]);
    let opts = Ft4CellsOptions::p0();
    let mut w = Ft4CellsWorker::new(&opts);
    let mut pulse = GfskPulse::new();
    let cands = store_cands(&audio, 30);
    let r = w.decode_candidate(&audio, &cands[0], None).unwrap();
    let tones = mfsk_core::engine::tx::message_to_tones::<mfsk_core::ft4::Ft4>(r.message77());
    let s0i = ((0.5 + r.dt_sec) * 12_000.0).round() as i64;
    let on = |a: &[i16]| -> f64 {
        let cs = mfsk_core::ft4::cells::direct_cs(a, s0i, r.freq_hz);
        tones
            .iter()
            .enumerate()
            .map(|(k, &t)| f64::from(cs[k * 4 + t as usize].norm_sqr()))
            .sum()
    };
    let base = on(&audio);
    eprintln!("{} at {:.2} Hz DT {:+.3}", text(&r), r.freq_hz, r.dt_sec);
    for dts in [-1152i64, -576, -288, -72, 0, 72, 288, 576, 1152] {
        let mut line = String::new();
        for df in [-2.0f32, -0.5, 0.0, 0.5, 2.0] {
            let mut rr = r.clone();
            rr.dt_sec += dts as f32 / 12_000.0;
            rr.freq_hz += df;
            let mut a = audio.clone();
            subtract_cheap(&mut a, &rr, &mut pulse);
            line += &format!("{:>7.1}", 10.0 * (on(&a) / base).log10());
        }
        eprintln!("DT {dts:>+6} samples: depth dB at df -2 -0.5 0 +0.5 +2 Hz: {line}");
    }
}

/// The piecewise amplitude: depth at each first-pass decode's own tones on the WSJT-X sample for blocks of 1, 2, 4, 8 symbols and the
/// whole frame.
#[test]
#[ignore = "tool: run with --ignored --nocapture"]
fn ft4_cells_subtract_block_depth() {
    let path = common::corpus::golden_path_or_upstream(
        "ft4/000000_000002.wav",
        Some("FT4/000000_000002.wav"),
    )
    .unwrap();
    let raw = common::load_wav_i16_opt(&path).unwrap();
    let mut audio = vec![0i16; 81_300];
    let n = raw.len().min(audio.len());
    audio[..n].copy_from_slice(&raw[..n]);
    let opts = Ft4CellsOptions::p0();
    let mut w = Ft4CellsWorker::new(&opts);
    let mut pulse = GfskPulse::new();
    eprintln!("depth dB at the station's own tones, blocks of 1 / 2 / 4 / 8 symbols / the frame");
    for c in store_cands(&audio, 30) {
        let Some(r) = w.decode_candidate(&audio, &c, None) else {
            continue;
        };
        let tones = mfsk_core::engine::tx::message_to_tones::<mfsk_core::ft4::Ft4>(r.message77());
        let s0i = ((0.5 + r.dt_sec) * 12_000.0).round() as i64;
        let on = |a: &[i16]| -> f64 {
            let cs = mfsk_core::ft4::cells::direct_cs(a, s0i, r.freq_hz);
            tones
                .iter()
                .enumerate()
                .map(|(k, &t)| f64::from(cs[k * 4 + t as usize].norm_sqr()))
                .sum()
        };
        let base = on(&audio);
        let mut line = String::new();
        for b in [1usize, 2, 4, 8, usize::MAX] {
            let mut a = audio.clone();
            subtract_cheap_blocks(&mut a, &r, &mut pulse, b);
            line += &format!("{:>7.1}", 10.0 * (on(&a) / base).log10());
        }
        eprintln!("{:<26} {:+5.1} dB SNR: {line}", text(&r), r.snr_db);
    }
}

/// One slot through the first pass (top 30) with the worker's a-priori list set by `ap` (`None`: no AP; `Some(None)`: the blind CQ;
/// `Some(Some(call))`: the blind CQ and `call ??? ???`); the messages, the AP-carried ones, and the time.
fn decode_ap(audio: &[i16], ap: Option<Option<&str>>, us: &mut u128) -> (BTreeSet<String>, usize) {
    let opts = Ft4CellsOptions::p0();
    let snr = snr_profile(audio);
    let mut w = Ft4CellsWorker::new(&opts);
    match ap {
        None => w.clear_ap(),
        Some(None) => w.set_ap(None),
        Some(Some(c)) => w.set_ap(Some(&mfsk_core::msg::ApHint::new().with_call1(c))),
    }
    let cands = store_cands(audio, 30);
    let t0 = Instant::now();
    let mut out = BTreeSet::new();
    let mut by_ap = 0;
    for c in &cands {
        if let Some(r) = w.decode_candidate(audio, c, snr.as_ref())
            && out.insert(text(&r))
        {
            by_ap += usize::from(matches!(
                r.method,
                Some(mfsk_core::engine::frame::DecodeMethod::Ap { .. })
            ));
        }
    }
    *us += t0.elapsed().as_micros();
    (out, by_ap)
}

/// AP in the cells flow's first pass: none, the blind CQ (`iaptype` 1), and CQ + `MyCall ??? ???` (`iaptype` 2), on the WSJT-X
/// sample, the ft4_mult corpora and 1 000 noise-only slots (phantoms), with the time of the candidate loop.
#[test]
#[ignore = "tool: run with --ignored --nocapture (needs the ft4_mult corpus)"]
fn ft4_cells_ap() {
    use common::channel::AwgnChannel;
    use common::ft4_golden::FT4_FULL_REFERENCE;
    use rayon::prelude::*;
    let golden_call = std::env::var("FT4_AP_CALL").unwrap_or_else(|_| "K1JT".into());
    let configs: [(&str, Option<Option<&str>>); 3] = [
        ("no AP", None),
        ("CQ", Some(None)),
        ("CQ + MyCall", Some(Some(golden_call.as_str()))),
    ];
    let path = common::corpus::golden_path_or_upstream(
        "ft4/000000_000002.wav",
        Some("FT4/000000_000002.wav"),
    )
    .unwrap();
    let raw = common::load_wav_i16_opt(&path).unwrap();
    let mut audio = vec![0i16; 81_300];
    let n = raw.len().min(audio.len());
    audio[..n].copy_from_slice(&raw[..n]);
    let truth: BTreeSet<&str> = FT4_FULL_REFERENCE
        .iter()
        .map(|g| g.msg)
        .chain(["K4SQC VE3RX RR73", "CQ RU W1QA FN32", "CQ RU WS4WW FM17"])
        .collect();
    for (name, ap) in configs {
        let mut us = 0;
        let (got, by_ap) = decode_ap(&audio, ap, &mut us);
        let hit = got.iter().filter(|t| truth.contains(t.as_str())).count();
        let extra: Vec<&String> = got.iter().filter(|t| !truth.contains(t.as_str())).collect();
        eprintln!(
            "golden  {name:<12} {hit:>2} of 17, {by_ap} by AP, extra {extra:?} | loop {:.1} ms",
            us as f64 / 1e3
        );
    }
    let dir = common::sweep_dir("MFSK_FT4_MULT_DIR", "ft4_mult");
    let man = std::fs::read_to_string(dir.join("manifest.tsv")).unwrap();
    let mut truth: std::collections::BTreeMap<String, BTreeSet<String>> = Default::default();
    for l in man.lines().skip(1) {
        let f: Vec<&str> = l.split('\t').collect();
        truth
            .entry(f[0].to_string())
            .or_default()
            .insert(f[4].to_string());
    }
    for nst in [10, 20, 30] {
        for (name, ap) in configs {
            let (mut hit, mut extra, mut total, mut by, mut us) = (0, 0, 0, 0, 0u128);
            for i in 1..=20 {
                let w = format!("ft4_mult_n{nst}_{i:03}.wav");
                let Some(a) = common::load_wav_i16_opt(dir.join(&w)) else {
                    continue;
                };
                let want = &truth[&w];
                let (got, b) = decode_ap(&a, ap, &mut us);
                total += want.len();
                by += b;
                hit += got.iter().filter(|t| want.contains(*t)).count();
                extra += got.iter().filter(|t| !want.contains(*t)).count();
            }
            eprintln!(
                "n{nst:<3}    {name:<12} {hit:>4} of {total}, {by} by AP, extra {extra} | loop {:.1} ms a slot",
                us as f64 / 1e3 / 20.0
            );
        }
    }
    for (name, ap) in configs {
        let phantoms: Vec<String> = (0..1000u64)
            .into_par_iter()
            .flat_map(|seed| {
                let mut f = vec![0.0f32; 72_576];
                AwgnChannel::new(1000.0, seed).apply(&mut f);
                let a: Vec<i16> = f
                    .iter()
                    .map(|&x| x.round().clamp(-32768.0, 32767.0) as i16)
                    .collect();
                let mut us = 0;
                decode_ap(&a, ap, &mut us)
                    .0
                    .into_iter()
                    .map(move |t| format!("slot {seed}: {t}"))
                    .collect::<Vec<_>>()
            })
            .collect();
        eprintln!(
            "noise   {name:<12} 1000 slots: {} phantoms {:?}",
            phantoms.len(),
            &phantoms[..phantoms.len().min(5)]
        );
    }
}

/// AP's own case, synthesised: one station near the threshold, SNR -12..-20 dB, 60 trials a point (carrier 300-2700 Hz, start 0-0.2 s
/// late, noise all seeded), of three kinds: a CQ (`iaptype` 1's target), a call to MyCall = JL1NIE (`iaptype` 2's), and a QSO between
/// two others (no hypothesis fits: a decode of anything but its message is a phantom AP made). Recall and extras for no AP, CQ, CQ +
/// MyCall.
#[test]
#[ignore = "tool: run with --ignored --nocapture"]
fn ft4_cells_ap_threshold() {
    use common::channel::AwgnChannel;
    use mfsk_core::Mode;
    use mfsk_core::encoder::{TxAudio, encode};
    use rayon::prelude::*;
    const SLOT: usize = 72_576;
    let calls = [
        "K1ABC", "W9XYZ", "JA1QRZ", "VK3NV", "DL2AB", "G4XYZ", "N0ABC", "KB7RUQ", "VE3LON", "PY2AA",
    ];
    let grids = [
        "FN42", "EN61", "PM95", "QF22", "JO62", "IO91", "EM12", "DN31", "FN03", "GG66",
    ];
    let msg = |kind: usize, t: usize| -> String {
        let (a, b, g) = (calls[t % 10], calls[(t / 10 + 3) % 10], grids[(t * 7) % 10]);
        match kind {
            0 => format!("CQ {a} {g}"),
            1 => format!("JL1NIE {a} {g}"),
            _ => format!("{a} {b} R-1{}", t % 10),
        }
    };
    let configs: [(&str, Option<Option<&str>>); 3] = [
        ("no AP", None),
        ("CQ", Some(None)),
        ("CQ+MyCall", Some(Some("JL1NIE"))),
    ];
    let kinds = ["CQ", "to MyCall", "others"];
    const TRIALS: usize = 200;
    eprintln!("decoded of {TRIALS} (extras) by SNR -15 .. -19 dB, 0.5 dB steps");
    for (kind, kname) in kinds.iter().enumerate() {
        for (name, ap) in configs {
            let mut line = String::new();
            let mut us_all = 0u128;
            for snr in (30..=38).map(|s| -(s as f32) / 2.0) {
                let r: Vec<(usize, usize, u128)> = (0..TRIALS)
                    .into_par_iter()
                    .map(|t| {
                        let seed =
                            (kind * 10_000_000 + ((-snr * 2.0) as usize) * 10_000 + t) as u64;
                        let text = msg(kind, t);
                        let f0 = 300.0 + (seed.wrapping_mul(2654435761) % 2400) as f32;
                        let off = (seed.wrapping_mul(40503) % 2400) as usize;
                        let amp = 1000.0f32;
                        let sigma =
                            (amp * amp / 2.0 * 6000.0 / 2500.0 / 10f32.powf(snr / 10.0)).sqrt();
                        let mut f = vec![0.0f32; SLOT];
                        let tx = encode(Mode::Ft4, &text).unwrap();
                        let start = tx.tx_buffer_start(12_000) + off;
                        for (i, x) in tx
                            .synthesize(&TxAudio::new(12_000, f0).amplitude(amp))
                            .iter()
                            .enumerate()
                        {
                            if start + i < SLOT {
                                f[start + i] += x;
                            }
                        }
                        AwgnChannel::new(sigma, seed).apply(&mut f);
                        let a: Vec<i16> = f
                            .iter()
                            .map(|&x| x.round().clamp(-32768.0, 32767.0) as i16)
                            .collect();
                        let mut us = 0;
                        let (got, _) = decode_ap(&a, ap, &mut us);
                        let hit = usize::from(got.contains(&text));
                        (hit, got.len() - hit, us)
                    })
                    .collect();
                let (h, e): (usize, usize) = r.iter().fold((0, 0), |(h, e), x| (h + x.0, e + x.1));
                us_all += r.iter().map(|x| x.2).sum::<u128>();
                line += &format!(
                    "{h:>4}{}",
                    if e > 0 {
                        format!("({e})")
                    } else {
                        "   ".into()
                    }
                );
            }
            eprintln!(
                "{kname:<10} {name:<10}{line} | loop {:.2} ms a slot",
                us_all as f64 / 1e3 / (9 * TRIALS) as f64
            );
        }
    }
}

/// The noise-only phantom of `ft4_cells_ap` (slot 201, the blind CQ): its bits and what it unpacks to.
#[test]
#[ignore = "tool"]
fn ft4_cells_ap_phantom_201() {
    use common::channel::AwgnChannel;
    let mut f = vec![0.0f32; 72_576];
    AwgnChannel::new(1000.0, 201).apply(&mut f);
    let a: Vec<i16> = f
        .iter()
        .map(|&x| x.round().clamp(-32768.0, 32767.0) as i16)
        .collect();
    let mut w = Ft4CellsWorker::new(&Ft4CellsOptions::p0());
    w.set_ap(None);
    for c in store_cands(&a, 30) {
        if let Some(r) = w.decode_candidate(&a, &c, None) {
            let bits: String = r.message77().iter().map(|b| char::from(b'0' + b)).collect();
            eprintln!(
                "{:?} {:.1} Hz {:+.2} s, hard errors {}, method {:?}, bits {bits}",
                unpack77(r.message77()),
                r.freq_hz,
                r.dt_sec,
                r.hard_errors,
                r.method
            );
        }
    }
}

/// Which of the WSJT-X sample's decodes AP or the unpack check changes: each configuration's messages.
#[test]
#[ignore = "tool"]
fn ft4_cells_ap_golden_list() {
    let path = common::corpus::golden_path_or_upstream(
        "ft4/000000_000002.wav",
        Some("FT4/000000_000002.wav"),
    )
    .unwrap();
    let raw = common::load_wav_i16_opt(&path).unwrap();
    let mut audio = vec![0i16; 81_300];
    let n = raw.len().min(audio.len());
    audio[..n].copy_from_slice(&raw[..n]);
    for (name, ap, check) in [
        ("no AP, no check", false, false),
        ("no AP", false, true),
        ("AP K1JT", true, true),
        ("AP K1JT, no check", true, false),
    ] {
        let mut o = Ft4CellsOptions::p0();
        o.unpack_check = check;
        let mut w = Ft4CellsWorker::new(&o);
        if ap {
            w.set_ap(Some(&mfsk_core::msg::ApHint::new().with_call1("K1JT")));
        }
        let snr = snr_profile(&audio);
        let got: BTreeSet<String> = store_cands(&audio, 30)
            .iter()
            .filter_map(|c| w.decode_candidate(&audio, c, snr.as_ref()))
            .map(|r| format!("{} {:?}", text(&r), r.method))
            .collect();
        eprintln!("{name}: {}\n  {got:?}", got.len());
    }
}

/// The fixed-point subtraction against the float one (4-symbol blocks), station by station on the WSJT-X sample: the depth at the
/// station's own tones for each, and the largest sample difference of the two residuals.
#[test]
#[ignore = "tool: run with --ignored --nocapture"]
fn ft4_cells_fixed_subtract_matches() {
    let path = common::corpus::golden_path_or_upstream(
        "ft4/000000_000002.wav",
        Some("FT4/000000_000002.wav"),
    )
    .unwrap();
    let raw = common::load_wav_i16_opt(&path).unwrap();
    let mut audio = vec![0i16; 81_300];
    let n = raw.len().min(audio.len());
    audio[..n].copy_from_slice(&raw[..n]);
    let mut w = Ft4CellsWorker::new(&Ft4CellsOptions::p0());
    let (mut pulse, mut fixed) = (GfskPulse::new(), FixedTables::new());
    for c in store_cands(&audio, 30) {
        let Some(r) = w.decode_candidate(&audio, &c, None) else {
            continue;
        };
        let tones = mfsk_core::engine::tx::message_to_tones::<mfsk_core::ft4::Ft4>(r.message77());
        let s0i = ((0.5 + r.dt_sec) * 12_000.0).round() as i64;
        let on = |a: &[i16]| -> f64 {
            let cs = mfsk_core::ft4::cells::direct_cs(a, s0i, r.freq_hz);
            tones
                .iter()
                .enumerate()
                .map(|(k, &t)| f64::from(cs[k * 4 + t as usize].norm_sqr()))
                .sum()
        };
        let (mut a1, mut a2) = (audio.clone(), audio.clone());
        subtract_cheap_blocks(&mut a1, &r, &mut pulse, 4);
        subtract_fixed_blocks(&mut a2, &r, &mut fixed, 4);
        let worst = a1
            .iter()
            .zip(&a2)
            .map(|(x, y)| (i32::from(*x) - i32::from(*y)).abs())
            .max()
            .unwrap();
        eprintln!(
            "{:<26} depth float {:+6.1} dB, fixed {:+6.1} dB; worst sample difference {worst}",
            text(&r),
            10.0 * (on(&a1) / on(&audio)).log10(),
            10.0 * (on(&a2) / on(&audio)).log10()
        );
    }
}
