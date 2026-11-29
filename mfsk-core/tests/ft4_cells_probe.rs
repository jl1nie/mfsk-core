//! How much of FT4's first BP rung (`llra`, nsym=1) survives when the symbol magnitudes are read from half-dB **cells** (the FT8 CoreS3 flow's store, `HalfDbCells`) instead of from the
//! per-candidate baseband (`ft4_sync_search` -> `freq_shift_cd0` -> `symbol_spectra`)? `#[ignore]`d, tier C, needs the `ft4_sweep` corpus: a measurement for `docs/notes/FT4_CELLS_DESIGN.md`.
//!
//! Same 560 weak-signal files, same candidates (the golden carrier +-5 Hz, as `ft4_llr_ladder_ablation.rs`), same position and carrier as the starting point (`ft4_sync_search`'s `i0` and
//! frequency: the *optimistic* case, where the cells' own search would find the same place). What changes is only how `cs` is made: the power of a 1152-point FFT (576 samples, zero-padded:
//! 10.4167 Hz bins, a tone every second bin) of rows `hop` samples apart, the row nearest the symbol's start, read at the carrier's nearest bin, with the power rounded to 0.5 dB
//! (`quantised`) or not. Reported: decodes by BP alone (`a`) and with OSD (`a+OSD`, the ablation's gates), against the baseband path's own `a` / `a+OSD`.
//!
//! ```sh
//! cargo test -p mfsk-core --features full,internal-testing --release --test ft4_cells_probe -- --ignored --nocapture
//! ```

#![cfg(all(
    feature = "ft4",
    feature = "internal-testing",
    any(feature = "fft-rustfft", feature = "fft-extern")
))]

use mfsk_core::__internal::pipeline::osd_escalation_gates;
use mfsk_core::engine::dsp::downsample::{build_fft_cache, downsample_cached};
use mfsk_core::engine::frame::DecodeStrictness;
use mfsk_core::engine::ft4_coarse::ft4_coarse_sync;
use mfsk_core::engine::llr::{compute_llr_fast, descramble_info, symbol_spectra, sync_quality};
use mfsk_core::engine::sync2d::{freq_shift_cd0, ft4_sync_search};
use mfsk_core::engine::{FecCodec, FecOpts, MessageCodec, Protocol};
use mfsk_core::ft4::Ft4;
use mfsk_core::ft4::decode::FT4_DOWNSAMPLE;
use mfsk_core::msg::wsjt77::unpack77;
use num_complex::Complex;
use rayon::prelude::*;
use rustfft::FftPlanner;

#[allow(dead_code)]
mod common;
use common::load_wav_i16_opt;

const GOLDEN_MSG: &str = "CQ JL1NIE PM95";
const GOLDEN_FREQ_HZ: f32 = 1500.0;
const FREQ_TOL_HZ: f32 = 5.0;
const SYNC_MIN: f32 = 1.2;
const MAX_CAND: usize = 50;
const SYNC_Q_MIN: u32 = 8;
const BP_MAX_ITER: u32 = 40;
const CHANNELS: &[&str] = &["awgn", "ccir_good", "ccir_moderate", "ccir_poor"];
const TAGS: &[&str] = &["m14", "m15", "m16", "m17", "m18", "m19", "m20"];
const TRIALS: u32 = 20;
const NSPS: usize = 576;
const NFFT: usize = 1152;
const BIN_HZ: f32 = 12_000.0 / NFFT as f32;

/// `(hop in samples, quantised to 0.5 dB)`.
const VARIANTS: &[(usize, bool)] = &[
    (576, true),
    (288, true),
    (288, false),
    (144, true),
    (72, true),
    (36, true),
];

/// Power per bin (`0..=n_bins`) of every row: `rows[r]` is the FFT of `audio[r*hop .. r*hop + 576]`.
fn rows(audio: &[i16], hop: usize, n_bins: usize) -> Vec<Vec<f32>> {
    let fft = FftPlanner::<f32>::new().plan_fft_forward(NFFT);
    let mut out = Vec::new();
    let mut buf = vec![Complex::new(0.0f32, 0.0); NFFT];
    let mut start = 0;
    while start + NSPS <= audio.len() {
        for (i, b) in buf.iter_mut().enumerate() {
            *b = if i < NSPS {
                Complex::new(f32::from(audio[start + i]), 0.0)
            } else {
                Complex::new(0.0, 0.0)
            };
        }
        fft.process(&mut buf);
        out.push(buf[..=n_bins].iter().map(|z| z.norm_sqr()).collect());
        start += hop;
    }
    out
}

/// The cells' `cs`: for symbol `k` (576 samples each from sample `s0`), the row nearest its start and the four tone bins from the carrier's nearest bin.
fn cells_cs(
    rows: &[Vec<f32>],
    hop: usize,
    quantised: bool,
    s0: i64,
    freq_hz: f32,
) -> Vec<Complex<f32>> {
    let b0 = (freq_hz / BIN_HZ).round() as usize;
    let n_sym = <Ft4 as mfsk_core::FrameLayout>::N_SYMBOLS as usize;
    let mut cs = vec![Complex::new(0.0f32, 0.0); n_sym * 4];
    for k in 0..n_sym {
        let r = ((s0 + (k * NSPS) as i64) as f64 / hop as f64).round();
        if r < 0.0 || r as usize >= rows.len() {
            continue;
        }
        for t in 0..4 {
            let p = rows[r as usize][b0 + 2 * t].max(1e-3);
            let p = if quantised {
                10f32.powf((20.0 * p.log10()).round() / 20.0)
            } else {
                p
            };
            cs[k * 4 + t] = Complex::new(p.sqrt() / 1000.0, 0.0);
        }
    }
    cs
}

/// `cs` read straight from the audio, no baseband: the complex DFT of symbol `k` at the four tone frequencies, with the phase reference of the baseband path (see below), which the coherent nsym > 1 rungs
/// need. `s0` is the first symbol's first sample; `f` the carrier (tone 0).
fn direct_cs(audio: &[i16], s0: i64, f: f32) -> Vec<Complex<f32>> {
    let n_sym = <Ft4 as mfsk_core::FrameLayout>::N_SYMBOLS as usize;
    let df = 12_000.0f64 / NSPS as f64;
    let mut cs = vec![Complex::new(0.0f32, 0.0); n_sym * 4];
    // `FT4_DFT_TAPER=a`: a Tukey window over each symbol (cosine ramps over a/2 of the symbol at both ends; 0 = the rectangular window, the default)
    static WIN: std::sync::OnceLock<Vec<f64>> = std::sync::OnceLock::new();
    let win = WIN.get_or_init(|| {
        let a: f64 = std::env::var("FT4_DFT_TAPER")
            .ok()
            .and_then(|v| v.parse().ok())
            .unwrap_or(0.0);
        let r = (a * NSPS as f64 / 2.0).round() as usize;
        (0..NSPS)
            .map(|n| {
                if r == 0 {
                    1.0
                } else if n < r {
                    0.5 * (1.0 - (std::f64::consts::PI * (n as f64 + 0.5) / r as f64).cos())
                } else if n >= NSPS - r {
                    0.5 * (1.0
                        - (std::f64::consts::PI * ((NSPS - 1 - n) as f64 + 0.5) / r as f64).cos())
                } else {
                    1.0
                }
            })
            .collect()
    });
    for k in 0..n_sym {
        let start = s0 + (k * NSPS) as i64;
        if start < 0 || start as usize + NSPS > audio.len() {
            continue;
        }
        // what the baseband path does: the carrier is taken off against the global sample index (one phase per symbol, the same for all four tones), the tones against the index within the symbol
        let carrier = Complex::from_polar(
            1.0f64,
            -2.0 * std::f64::consts::PI * f64::from(f) * start as f64 / 12_000.0,
        );
        for t in 0..4 {
            let w = -2.0 * std::f64::consts::PI * (f64::from(f) + t as f64 * df) / 12_000.0;
            if dft_f32() {
                let z = carrier * dft_rec_f32(&audio[start as usize..], w, Some(win));
                cs[k * 4 + t] = Complex::new(z.re as f32, z.im as f32) / 1000.0;
                continue;
            }
            let (mut re, mut im) = (0.0f64, 0.0f64);
            for n in 0..NSPS {
                let x = f64::from(audio[start as usize + n]) * win[n];
                let ph = w * n as f64;
                re += x * ph.cos();
                im += x * ph.sin();
            }
            let z = carrier * Complex::new(re, im);
            cs[k * 4 + t] = Complex::new(z.re as f32, z.im as f32) / 1000.0;
        }
    }
    cs
}

/// The production ladder, rungs a, b, c with BP and then OSD on each (the ablation's `abc +OSD`, = FULL).
fn full_ladder(cs: &[Complex<f32>], nsync: u32) -> bool {
    use mfsk_core::engine::llr::compute_llr_partial;
    let fec = <Ft4 as Protocol>::Fec::default();
    let verify_info =
        Some(<<Ft4 as Protocol>::Msg as MessageCodec>::verify_info as fn(&[u8]) -> bool);
    let llrs = [
        compute_llr_fast::<Ft4, f32>(cs).llra,
        compute_llr_partial::<Ft4, f32, f32>(cs, 2),
        compute_llr_partial::<Ft4, f32, f32>(
            cs,
            <Ft4 as mfsk_core::ModulationParams>::LLR_NSYM_MAX as usize,
        ),
    ];
    let bp = FecOpts {
        bp_max_iter: BP_MAX_ITER,
        osd_depth: 0,
        ap_mask: None,
        verify_info,
        ..FecOpts::default()
    };
    for llr in &llrs {
        if fec.decode_soft(llr, &bp).is_some_and(|mut r| {
            descramble_info::<Ft4>(&mut r.info);
            golden(&r.info)
        }) {
            return true;
        }
    }
    let (attempt_min, depth3_min) = osd_escalation_gates::<Ft4>();
    if nsync >= attempt_min {
        let depth: u8 = if nsync >= depth3_min { 3 } else { 2 };
        let osd = FecOpts {
            bp_max_iter: BP_MAX_ITER,
            osd_depth: u32::from(depth),
            ap_mask: None,
            verify_info,
            ..FecOpts::default()
        };
        let max_err = DecodeStrictness::Normal.osd_max_errors(depth);
        for llr in &llrs {
            if let Some(mut r) = fec.decode_soft(llr, &osd)
                && r.hard_errors < max_err
            {
                descramble_info::<Ft4>(&mut r.info);
                if golden(&r.info) {
                    return true;
                }
            }
        }
    }
    false
}

fn golden(info: &[u8]) -> bool {
    let mut m77 = [0u8; 77];
    m77.copy_from_slice(&info[..77]);
    unpack77(&m77).as_deref() == Some(GOLDEN_MSG)
}

/// `(BP alone, BP then OSD)` on `llra` of `cs`.
fn rung_a(cs: &[Complex<f32>], nsync: u32) -> (bool, bool) {
    let fec = <Ft4 as Protocol>::Fec::default();
    let verify_info =
        Some(<<Ft4 as Protocol>::Msg as MessageCodec>::verify_info as fn(&[u8]) -> bool);
    let llr = compute_llr_fast::<Ft4, f32>(cs).llra;
    let bp = FecOpts {
        bp_max_iter: BP_MAX_ITER,
        osd_depth: 0,
        ap_mask: None,
        verify_info,
        ..FecOpts::default()
    };
    if fec.decode_soft(&llr, &bp).is_some_and(|mut r| {
        descramble_info::<Ft4>(&mut r.info);
        golden(&r.info)
    }) {
        return (true, true);
    }
    let (attempt_min, depth3_min) = osd_escalation_gates::<Ft4>();
    if nsync >= attempt_min {
        let depth: u8 = if nsync >= depth3_min { 3 } else { 2 };
        let osd = FecOpts {
            bp_max_iter: BP_MAX_ITER,
            osd_depth: u32::from(depth),
            ap_mask: None,
            verify_info,
            ..FecOpts::default()
        };
        let max_err = DecodeStrictness::Normal.osd_max_errors(depth);
        if let Some(mut r) = fec.decode_soft(&llr, &osd)
            && r.hard_errors < max_err
        {
            descramble_info::<Ft4>(&mut r.info);
            if golden(&r.info) {
                return (false, true);
            }
        }
    }
    (false, false)
}

#[test]
#[ignore = "tier C — needs the ft4_sweep corpus; run with --ignored --nocapture"]
fn ft4_cells_first_rung_against_the_baseband_path() {
    let dir = common::sweep_dir("MFSK_FT4_SWEEP_DIR", "ft4_sweep");
    let mut work = Vec::new();
    for ch in CHANNELS {
        for tag in TAGS {
            for trial in 1..=TRIALS {
                work.push((*ch, *tag, trial));
            }
        }
    }
    let n_var = VARIANTS.len() + 1;
    let n_extra = 3; // baseband full, direct a, direct full
    let per_file: Vec<Option<Vec<(bool, bool)>>> = work
        .par_iter()
        .map(|&(ch, tag, trial)| {
            let audio = load_wav_i16_opt(dir.join(format!("ft4_{ch}_{tag}_{trial:02}.wav")))?;
            let cands = ft4_coarse_sync(&audio, 100.0, 3000.0, SYNC_MIN, None, MAX_CAND);
            let cache = build_fft_cache(&audio, &FT4_DOWNSAMPLE);
            let ds_rate = 12_000.0 / <Ft4 as mfsk_core::SyncFrontEnd>::NDOWN as f32;
            let ndown = <Ft4 as mfsk_core::SyncFrontEnd>::NDOWN as i64;
            let cell_rows: Vec<Vec<Vec<f32>>> = {
                let mut hops: Vec<usize> = VARIANTS.iter().map(|v| v.0).collect();
                hops.sort_unstable();
                hops.dedup();
                hops.iter().map(|&h| rows(&audio, h, 300)).collect()
            };
            let mut hits = vec![(false, false); n_var + n_extra];
            for c in cands
                .iter()
                .filter(|c| (c.freq_hz - GOLDEN_FREQ_HZ).abs() <= FREQ_TOL_HZ)
            {
                let mut cd0 = downsample_cached(&cache, c.freq_hz, &FT4_DOWNSAMPLE);
                let sum2: f32 = cd0.iter().map(|z| z.norm_sqr()).sum::<f32>() / cd0.len() as f32;
                if sum2 > f32::EPSILON {
                    let inv = 1.0 / sum2.sqrt();
                    cd0.iter_mut().for_each(|z| *z *= inv);
                }
                let s2 = ft4_sync_search::<Ft4>(&cd0, c);
                let shifted = freq_shift_cd0(&cd0, s2.freq_hz - c.freq_hz, ds_rate);
                let cs = symbol_spectra::<Ft4>(&shifted, s2.i0);
                let nsync = sync_quality::<Ft4>(&cs);
                if nsync > SYNC_Q_MIN {
                    let (bp, osd) = rung_a(&cs, nsync);
                    hits[0].0 |= bp;
                    hits[0].1 |= osd;
                }
                if nsync > SYNC_Q_MIN {
                    hits[n_var].0 |= full_ladder(&cs, nsync);
                }
                let s0 = i64::from(s2.i0) * ndown;
                {
                    let dcs = direct_cs(&audio, s0, s2.freq_hz);
                    let dsync = sync_quality::<Ft4>(&dcs);
                    if dsync > SYNC_Q_MIN {
                        let (bp, osd) = rung_a(&dcs, dsync);
                        hits[n_var + 1].0 |= bp;
                        hits[n_var + 1].1 |= osd;
                        hits[n_var + 2].0 |= full_ladder(&dcs, dsync);
                    }
                }
                for (vi, &(hop, quantised)) in VARIANTS.iter().enumerate() {
                    let hi = {
                        let mut h: Vec<usize> = VARIANTS.iter().map(|v| v.0).collect();
                        h.sort_unstable();
                        h.dedup();
                        h.iter().position(|&x| x == hop).unwrap()
                    };
                    let cs = cells_cs(&cell_rows[hi], hop, quantised, s0, s2.freq_hz);
                    let nsync = sync_quality::<Ft4>(&cs);
                    if nsync > SYNC_Q_MIN {
                        let (bp, osd) = rung_a(&cs, nsync);
                        hits[vi + 1].0 |= bp;
                        hits[vi + 1].1 |= osd;
                    }
                }
            }
            Some(hits)
        })
        .collect();
    let present: Vec<&Vec<(bool, bool)>> = per_file.iter().flatten().collect();
    if present.is_empty() {
        common::skip_or_fail(&format!("the FT4 sweep corpus under {}", dir.display()));
        return;
    }
    eprintln!(
        "{} files: decodes of `llra` alone (nsym=1) from the baseband path and from cells made as stated\n",
        present.len()
    );
    eprintln!("{:<34} {:>8} {:>8}", "source of cs", "BP", "BP+OSD");
    for vi in 0..n_var {
        let name = if vi == 0 {
            "baseband (ft4_sync_search, DDC)".to_string()
        } else {
            let (hop, q) = VARIANTS[vi - 1];
            format!(
                "cells hop {hop} ({} rows/sym){}",
                NSPS / hop,
                if q { ", 0.5 dB" } else { ", float" }
            )
        };
        let bp = present.iter().filter(|h| h[vi].0).count();
        let osd = present.iter().filter(|h| h[vi].1).count();
        eprintln!("{name:<34} {bp:>8} {osd:>8}");
    }
    eprintln!(
        "\nthe whole ladder (a, b, c with BP then OSD; decodes of {}):",
        present.len()
    );
    eprintln!(
        "baseband path                       {:>8}",
        present.iter().filter(|h| h[n_var].0).count()
    );
    eprintln!(
        "direct DFT, rung a only (BP / +OSD) {:>8} {:>8}",
        present.iter().filter(|h| h[n_var + 1].0).count(),
        present.iter().filter(|h| h[n_var + 1].1).count()
    );
    eprintln!(
        "direct DFT, full ladder             {:>8}",
        present.iter().filter(|h| h[n_var + 2].0).count()
    );
}

/// Diagnostic: where the coarse candidate (`ft4_coarse_sync`: `dt_sec`, `freq_hz`) lies against the baseband path's refined position (`ft4_sync_search`'s `i0 * NDOWN`, `freq_hz`).
#[test]
#[ignore = "tier C — needs the ft4_sweep corpus; run with --ignored --nocapture"]
fn ft4_coarse_candidate_against_the_refined_position() {
    let dir = common::sweep_dir("MFSK_FT4_SWEEP_DIR", "ft4_sweep");
    let ndown = i64::from(<Ft4 as mfsk_core::SyncFrontEnd>::NDOWN);
    let ds_rate = 12_000.0 / ndown as f32;
    let mut ds = Vec::new();
    let mut dfs = Vec::new();
    for ch in ["awgn", "ccir_good"] {
        for tag in ["m14", "m16", "m18"] {
            for trial in 1..=10 {
                let Some(audio) =
                    load_wav_i16_opt(dir.join(format!("ft4_{ch}_{tag}_{trial:02}.wav")))
                else {
                    continue;
                };
                let cands = ft4_coarse_sync(&audio, 100.0, 3000.0, SYNC_MIN, None, MAX_CAND);
                let cache = build_fft_cache(&audio, &FT4_DOWNSAMPLE);
                for c in cands
                    .iter()
                    .filter(|c| (c.freq_hz - GOLDEN_FREQ_HZ).abs() <= FREQ_TOL_HZ)
                {
                    let mut cd0 = downsample_cached(&cache, c.freq_hz, &FT4_DOWNSAMPLE);
                    let sum2: f32 =
                        cd0.iter().map(|z| z.norm_sqr()).sum::<f32>() / cd0.len() as f32;
                    if sum2 > f32::EPSILON {
                        let inv = 1.0 / sum2.sqrt();
                        cd0.iter_mut().for_each(|z| *z *= inv);
                    }
                    let s2 = ft4_sync_search::<Ft4>(&cd0, c);
                    let s_c = ((0.5 + f64::from(c.dt_sec)) * 12_000.0).round() as i64;
                    ds.push(i64::from(s2.i0) * ndown - s_c);
                    dfs.push(s2.freq_hz - c.freq_hz);
                    let _ = ds_rate;
                }
            }
        }
    }
    ds.sort_unstable();
    dfs.sort_by(|a, b| a.total_cmp(b));
    let q = |v: usize, n: usize| v * n / 100;
    eprintln!(
        "{} candidates; refined start - coarse start (samples at 12 kHz): min {} p10 {} median {} p90 {} max {}",
        ds.len(),
        ds[0],
        ds[q(10, ds.len())],
        ds[ds.len() / 2],
        ds[q(90, ds.len())],
        ds[ds.len() - 1]
    );
    eprintln!(
        "refined freq - coarse freq (Hz): min {:.2} p10 {:.2} median {:.2} p90 {:.2} max {:.2}",
        dfs[0],
        dfs[q(10, dfs.len())],
        dfs[dfs.len() / 2],
        dfs[q(90, dfs.len())],
        dfs[dfs.len() - 1]
    );
}

/// The same diagnostic on `ft4_mult` (several stations per slot, random DTs): the candidates the coarse search returns, every one of them.
#[test]
#[ignore = "needs the ft4_mult corpus; run with --ignored --nocapture"]
fn ft4_coarse_candidate_against_the_refined_position_multi() {
    let dir = common::sweep_dir("MFSK_FT4_MULT_DIR", "ft4_mult");
    let ndown = i64::from(<Ft4 as mfsk_core::SyncFrontEnd>::NDOWN);
    let (mut ds, mut dfs) = (Vec::new(), Vec::new());
    for n in [5, 10] {
        for idx in 1..=20 {
            let Some(audio) = load_wav_i16_opt(dir.join(format!("ft4_mult_n{n}_{idx:03}.wav")))
            else {
                continue;
            };
            let cands = ft4_coarse_sync(&audio, 100.0, 3000.0, SYNC_MIN, None, MAX_CAND);
            let cache = build_fft_cache(&audio, &FT4_DOWNSAMPLE);
            for c in cands.iter().take(12) {
                let mut cd0 = downsample_cached(&cache, c.freq_hz, &FT4_DOWNSAMPLE);
                let sum2: f32 = cd0.iter().map(|z| z.norm_sqr()).sum::<f32>() / cd0.len() as f32;
                if sum2 > f32::EPSILON {
                    let inv = 1.0 / sum2.sqrt();
                    cd0.iter_mut().for_each(|z| *z *= inv);
                }
                let s2 = ft4_sync_search::<Ft4>(&cd0, c);
                let s_c = ((0.5 + f64::from(c.dt_sec)) * 12_000.0).round() as i64;
                ds.push(i64::from(s2.i0) * ndown - s_c);
                dfs.push(s2.freq_hz - c.freq_hz);
            }
        }
    }
    ds.sort_unstable();
    dfs.sort_by(|a, b| a.total_cmp(b));
    let q = |v: usize, n: usize| v * n / 100;
    eprintln!(
        "{} candidates; refined start - coarse start (samples at 12 kHz): min {} p10 {} p25 {} median {} p75 {} p90 {} max {}",
        ds.len(),
        ds[0],
        ds[q(10, ds.len())],
        ds[q(25, ds.len())],
        ds[ds.len() / 2],
        ds[q(75, ds.len())],
        ds[q(90, ds.len())],
        ds[ds.len() - 1]
    );
    eprintln!(
        "refined freq - coarse freq (Hz): min {:.2} p10 {:.2} median {:.2} p90 {:.2} max {:.2}",
        dfs[0],
        dfs[q(10, dfs.len())],
        dfs[dfs.len() / 2],
        dfs[q(90, dfs.len())],
        dfs[dfs.len() - 1]
    );
}

#[test]
#[ignore = "needs the ft4_mult corpus"]
fn ft4_truth_against_coarse_and_refined() {
    let dir = common::sweep_dir("MFSK_FT4_MULT_DIR", "ft4_mult");
    let man = std::fs::read_to_string(dir.join("manifest.tsv")).unwrap();
    let ndown = i64::from(<Ft4 as mfsk_core::SyncFrontEnd>::NDOWN);
    let mut shown = 0;
    for l in man.lines().skip(1) {
        let f: Vec<&str> = l.split('\t').collect();
        if !f[0].starts_with("ft4_mult_n5_00") || shown >= 10 {
            continue;
        }
        let (snr, dt, freq): (i32, f64, f32) = (
            f[1].parse().unwrap(),
            f[2].parse().unwrap(),
            f[3].parse().unwrap(),
        );
        if snr < -12 {
            continue;
        }
        let audio = load_wav_i16_opt(dir.join(f[0])).unwrap();
        let cands = ft4_coarse_sync(&audio, 100.0, 3000.0, SYNC_MIN, None, MAX_CAND);
        let Some(c) = cands
            .iter()
            .filter(|c| (c.freq_hz - freq).abs() < 8.0)
            .max_by(|a, b| a.score.total_cmp(&b.score))
        else {
            eprintln!(
                "{} {snr} dB f {freq} dt {dt}: no coarse candidate within 8 Hz",
                f[0]
            );
            continue;
        };
        let cache = build_fft_cache(&audio, &FT4_DOWNSAMPLE);
        let mut cd0 = downsample_cached(&cache, c.freq_hz, &FT4_DOWNSAMPLE);
        let sum2: f32 = cd0.iter().map(|z| z.norm_sqr()).sum::<f32>() / cd0.len() as f32;
        let inv = 1.0 / sum2.sqrt();
        cd0.iter_mut().for_each(|z| *z *= inv);
        let s2 = ft4_sync_search::<Ft4>(&cd0, c);
        eprintln!(
            "{} {snr:>3} dB truth f {freq} dt {dt:+.2} | coarse f {:.1} dt {:+.3} | refined f {:.1} i0*18 = {} samples = {:+.3} s",
            f[0],
            c.freq_hz,
            c.dt_sec,
            s2.freq_hz,
            i64::from(s2.i0) * ndown,
            i64::from(s2.i0) as f64 * ndown as f64 / 12_000.0
        );
        shown += 1;
    }
}

// ───────────────────────── end to end: cells search + direct DFT against the baseband path ─────────────────────────

const COSTAS: [(usize, [usize; 4]); 4] = [
    (0, [0, 1, 3, 2]),
    (33, [1, 0, 2, 3]),
    (66, [2, 3, 1, 0]),
    (99, [3, 2, 0, 1]),
];
/// Start rows searched: the symbol-0 window starts `r0 * hop` samples in; true starts lie in about 0.08..1.08 s, so samples -1152..20160.
fn r0_range(hop: usize) -> (i64, i64) {
    (-1152 / hop as i64, 20_160 / hop as i64)
}

/// The cells' 2-D search: for every carrier bin `b` (tone 0) and start row `r0`, the four Costas blocks' score on the dB rows: for each of the 16 sync symbols the sync tone's level minus the mean of the four.
/// Returns the best `n` positions `(b, r0, score)`, suppressing those within 3 bins and 8 rows of a better one.
fn cells_search(db: &[Vec<f32>], n: usize, hop: usize) -> Vec<(usize, i64, f32)> {
    let rps = NSPS / hop;
    let (r0_min, r0_max) = r0_range(hop);
    let n_bins = db[0].len();
    let mut all: Vec<(usize, i64, f32)> = Vec::new();
    for b in 8..n_bins - 7 {
        for r0 in r0_min..=r0_max {
            let mut s = 0.0f32;
            for (start, pat) in COSTAS {
                for (i, &tone) in pat.iter().enumerate() {
                    let r = r0 + (rps * (start + i)) as i64;
                    if r < 0 || r as usize >= db.len() {
                        continue;
                    }
                    let row = &db[r as usize];
                    let mean = (row[b] + row[b + 2] + row[b + 4] + row[b + 6]) * 0.25;
                    s += row[b + 2 * tone] - mean;
                }
            }
            all.push((b, r0, s));
        }
    }
    all.sort_by(|a, b| b.2.total_cmp(&a.2));
    let mut out: Vec<(usize, i64, f32)> = Vec::new();
    for c in all {
        if out
            .iter()
            .all(|o| (o.0 as i64 - c.0 as i64).abs() > 3 || (o.1 - c.1).abs() > 8)
        {
            out.push(c);
            if out.len() == n {
                break;
            }
        }
    }
    out
}

/// `FT4_CELLS_QUANT=1`: the row cells as the board's store holds them, half-dB bytes (0.5 dB units, 20 dB taken off for the board's gain, clamped to 0..255), read back as dB; otherwise f32 dB.
fn dbv(p: f32) -> f32 {
    static Q: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    let db = 10.0 * (p + 1e-3).log10();
    if *Q.get_or_init(|| std::env::var("FT4_CELLS_QUANT").is_ok_and(|v| v == "1")) {
        (2.0 * (db - 20.0)).round().clamp(0.0, 255.0) / 2.0
    } else {
        db
    }
}

/// `FT4_DFT_F32=1`: the direct DFTs in f32 with a phasor recurrence (what the board runs), not f64 sin / cos.
fn dft_f32() -> bool {
    static Q: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *Q.get_or_init(|| std::env::var("FT4_DFT_F32").is_ok_and(|v| v == "1"))
}

/// One symbol's DFT at angular step `w` (radians a sample) over `x[..NSPS]` times `win`, f32, the phasor advanced a sample at a time.
fn dft_rec_f32(x: &[i16], w: f64, win: Option<&[f64]>) -> Complex<f64> {
    let step = Complex::new((w as f32).cos(), (w as f32).sin());
    let mut ph = Complex::new(1.0f32, 0.0);
    let mut acc = Complex::new(0.0f32, 0.0);
    for n in 0..NSPS {
        let v = f32::from(x[n]) * win.map_or(1.0, |w| w[n] as f32);
        acc += ph * v;
        ph *= step;
    }
    Complex::new(f64::from(acc.re), f64::from(acc.im))
}

/// Direct DFT of one symbol at one tone, with the baseband path's phase reference.
fn dft_one(audio: &[i16], start: i64, f: f64, t: usize) -> Complex<f64> {
    if start < 0 || start as usize + NSPS > audio.len() {
        return Complex::new(0.0, 0.0);
    }
    let df = 12_000.0f64 / NSPS as f64;
    let w = -2.0 * std::f64::consts::PI * (f + t as f64 * df) / 12_000.0;
    if dft_f32() {
        return dft_rec_f32(&audio[start as usize..], w, None);
    }
    let (mut re, mut im) = (0.0f64, 0.0f64);
    for n in 0..NSPS {
        let ph = w * n as f64;
        let x = f64::from(audio[start as usize + n]);
        re += x * ph.cos();
        im += x * ph.sin();
    }
    Complex::new(re, im)
}

/// How much of the four tones' power the sync symbols' own tones hold, at start `s0` and carrier `f`: the refinement's score.
fn sync_energy(audio: &[i16], s0: i64, f: f64) -> f64 {
    let (mut on, mut all) = (0.0f64, 0.0f64);
    for (start, pat) in COSTAS {
        for (i, &tone) in pat.iter().enumerate() {
            let st = s0 + ((start + i) * NSPS) as i64;
            for t in 0..4 {
                let p = dft_one(audio, st, f, t).norm_sqr();
                all += p;
                if t == tone {
                    on += p;
                }
            }
        }
    }
    on / all.max(1e-9)
}

/// The cells' position refined by direct DFT: a grid of starts (`+-72` samples, `step`) and carriers (`+-5.2` Hz, 2.6 Hz) around it; the best by [`sync_energy`].
fn refine(audio: &[i16], b: usize, r0: i64, step: i64, hop: usize, nf: i32) -> (i64, f64) {
    if std::env::var("FT4_REFINE").is_ok_and(|v| v == "phase") {
        return refine_phase(audio, b, r0, hop);
    }
    let (sc, fc) = (r0 * hop as i64, b as f64 * f64::from(BIN_HZ));
    let half = hop as i64 / 2;
    let mut best = (f64::MIN, sc, fc);
    let mut ds = -half;
    while ds <= half {
        for k in -nf..=nf {
            let f = fc + 2.6 * f64::from(k);
            let e = sync_energy(audio, sc + ds, f);
            if e > best.0 {
                best = (e, sc + ds, f);
            }
        }
        ds += step;
    }
    (best.1, best.2)
}

/// The refinement from the phases of one DFT per sync symbol (`FT4_REFINE=phase`): FT4 keeps its phase across symbols and a symbol
/// is a whole number of cycles of any tone, so at the nominal start and carrier the sync symbol `k` (tone `t_k`) reads
/// `phi + w k - beta t_k`, `w = 2 pi df_off 576 / fs` for a carrier `df_off` off and `beta = 2 pi 20.833 tau / fs` for a start `tau`
/// samples late. The `(w, beta)` that make the 16 add up coherently are the offsets: a coarse grid over `+-1.6` rad each (the
/// cells' +-5.2 Hz and +-144 samples), then a finer one around the best.
fn refine_phase(audio: &[i16], b: usize, r0: i64, hop: usize) -> (i64, f64) {
    let (sc, fc) = (r0 * hop as i64, b as f64 * f64::from(BIN_HZ));
    let mut z: Vec<(f64, f64, Complex<f64>)> = Vec::with_capacity(16);
    for (start, pat) in COSTAS {
        for (i, &tone) in pat.iter().enumerate() {
            let k = start + i;
            let st = sc + (k * NSPS) as i64;
            let raw = dft_one(audio, st, fc, tone);
            let carrier = Complex::from_polar(
                1.0f64,
                -2.0 * std::f64::consts::PI * fc * st as f64 / 12_000.0,
            );
            z.push((k as f64, tone as f64, carrier * raw));
        }
    }
    let score = |w: f64, beta: f64| -> f64 {
        z.iter()
            .map(|&(k, t, v)| v * Complex::from_polar(1.0, -(w * k - beta * t)))
            .sum::<Complex<f64>>()
            .norm_sqr()
    };
    let mut best = (f64::MIN, 0.0f64, 0.0f64);
    let n = 40;
    for i in -n..=n {
        for j in -16..=16 {
            let (w, beta) = (1.6 * f64::from(i) / f64::from(n), 0.1 * f64::from(j));
            let e = score(w, beta);
            if e > best.0 {
                best = (e, w, beta);
            }
        }
    }
    let (w0, b0) = (best.1, best.2);
    for i in -10..=10 {
        for j in -10..=10 {
            let (w, beta) = (w0 + 0.004 * f64::from(i), b0 + 0.01 * f64::from(j));
            let e = score(w, beta);
            if e > best.0 {
                best = (e, w, beta);
            }
        }
    }
    let df_off = best.1 * 12_000.0 / (2.0 * std::f64::consts::PI * NSPS as f64);
    let tau = best.2 * NSPS as f64 / (2.0 * std::f64::consts::PI);
    (sc + tau.round() as i64, fc + df_off)
}

/// [`full_ladder`], but returning the message it decoded.
fn ladder_message(cs: &[Complex<f32>], nsync: u32) -> Option<String> {
    use mfsk_core::engine::llr::compute_llr_partial;
    let fec = <Ft4 as Protocol>::Fec::default();
    let verify_info =
        Some(<<Ft4 as Protocol>::Msg as MessageCodec>::verify_info as fn(&[u8]) -> bool);
    let llrs = [
        compute_llr_fast::<Ft4, f32>(cs).llra,
        compute_llr_partial::<Ft4, f32, f32>(cs, 2),
        compute_llr_partial::<Ft4, f32, f32>(
            cs,
            <Ft4 as mfsk_core::ModulationParams>::LLR_NSYM_MAX as usize,
        ),
    ];
    let text = |info: &[u8]| {
        let mut m77 = [0u8; 77];
        m77.copy_from_slice(&info[..77]);
        unpack77(&m77)
    };
    let bp = FecOpts {
        bp_max_iter: BP_MAX_ITER,
        osd_depth: 0,
        ap_mask: None,
        verify_info,
        ..FecOpts::default()
    };
    for llr in &llrs {
        if let Some(mut r) = fec.decode_soft(llr, &bp) {
            descramble_info::<Ft4>(&mut r.info);
            if let Some(m) = text(&r.info) {
                return Some(m);
            }
        }
    }
    let (attempt_min, depth3_min) = osd_escalation_gates::<Ft4>();
    if nsync >= attempt_min {
        let depth: u8 = if nsync >= depth3_min { 3 } else { 2 };
        let osd = FecOpts {
            bp_max_iter: BP_MAX_ITER,
            osd_depth: u32::from(depth),
            ap_mask: None,
            verify_info,
            ..FecOpts::default()
        };
        let max_err = DecodeStrictness::Normal.osd_max_errors(depth);
        for llr in &llrs {
            if let Some(mut r) = fec.decode_soft(llr, &osd)
                && r.hard_errors < max_err
            {
                descramble_info::<Ft4>(&mut r.info);
                if let Some(m) = text(&r.info) {
                    return Some(m);
                }
            }
        }
    }
    None
}

/// The current path on the top `n` coarse candidates: DDC, Δt search, `symbol_spectra`, the ladder. Messages decoded.
fn baseband_messages(audio: &[i16], n: usize) -> (Vec<String>, usize) {
    let mut entered = 0usize;
    let cands = ft4_coarse_sync(audio, 100.0, 3000.0, SYNC_MIN, None, n);
    let cache = build_fft_cache(audio, &FT4_DOWNSAMPLE);
    let ds_rate = 12_000.0 / <Ft4 as mfsk_core::SyncFrontEnd>::NDOWN as f32;
    let mut out = Vec::new();
    for c in &cands {
        let mut cd0 = downsample_cached(&cache, c.freq_hz, &FT4_DOWNSAMPLE);
        let sum2: f32 = cd0.iter().map(|z| z.norm_sqr()).sum::<f32>() / cd0.len() as f32;
        if sum2 > f32::EPSILON {
            let inv = 1.0 / sum2.sqrt();
            cd0.iter_mut().for_each(|z| *z *= inv);
        }
        let s2 = ft4_sync_search::<Ft4>(&cd0, c);
        let shifted = freq_shift_cd0(&cd0, s2.freq_hz - c.freq_hz, ds_rate);
        let cs = symbol_spectra::<Ft4>(&shifted, s2.i0);
        let nsync = sync_quality::<Ft4>(&cs);
        if nsync > SYNC_Q_MIN {
            entered += 1;
            if let Some(m) = ladder_message(&cs, nsync) {
                out.push(m);
            }
        }
    }
    (out, entered)
}

/// The cells path on its top `n` positions: refine by direct DFT, the direct `cs`, the same ladder.
fn cells_messages(
    audio: &[i16],
    db: &[Vec<f32>],
    n: usize,
    step: i64,
    hop: usize,
    nf: i32,
) -> (Vec<String>, usize) {
    let mut out = Vec::new();
    let mut entered = 0usize;
    // `FT4_CELLS_GATE=N`: the cells path's own `nsync > N` (the baseband path keeps `SYNC_Q_MIN`, its candidates having passed `sync_min` already)
    let gate: u32 = std::env::var("FT4_CELLS_GATE")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(SYNC_Q_MIN);
    for (b, r0, _) in cells_search(db, n, hop) {
        let (s0, f) = refine(audio, b, r0, step, hop, nf);
        let cs = direct_cs(audio, s0, f as f32);
        let nsync = sync_quality::<Ft4>(&cs);
        if nsync > gate {
            entered += 1;
            if let Some(m) = ladder_message(&cs, nsync) {
                out.push(m);
            }
        }
    }
    (out, entered)
}

/// One slot's decodes at one candidate count: (baseband path, cells path, their CPU ms).
type PathResult = (
    std::collections::BTreeSet<String>,
    std::collections::BTreeSet<String>,
    f64,
    f64,
);

#[test]
#[ignore = "needs the ft4_mult corpus (a few minutes); run with --ignored --nocapture"]
fn ft4_cells_end_to_end_against_the_baseband_path() {
    use std::collections::BTreeSet;
    use std::time::Instant;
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
    let files_per_n: usize = std::env::var("FT4_E2E_FILES")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(10);
    let ns = [12usize, 30];
    let env = |k: &str, d: i64| {
        std::env::var(k)
            .ok()
            .and_then(|v| v.parse().ok())
            .unwrap_or(d)
    };
    let (hop, step, nf) = (
        env("FT4_E2E_HOP", 144) as usize,
        env("FT4_E2E_STEP", 36),
        env("FT4_E2E_NF", 2) as i32,
    );
    eprintln!(
        "cells: {} rows a symbol (hop {hop}), refinement starts every {step} samples over +-{} and {} carriers",
        NSPS / hop,
        hop / 2,
        2 * nf + 1
    );
    eprintln!(
        "per row: truth messages | decoded by (baseband path, cells search + direct DFT) at the top 12 and 30 candidates | decodes not in the truth | CPU ms summed"
    );
    for n in [10, 20, 30] {
        let files: Vec<String> = (1..=files_per_n)
            .map(|i| format!("ft4_mult_n{n}_{i:03}.wav"))
            .collect();
        let res: Vec<_> = files
            .par_iter()
            .map(|w| {
                let audio = load_wav_i16_opt(dir.join(w))?;
                let want = truth.get(w)?.clone();
                let db: Vec<Vec<f32>> = rows(&audio, hop, 300)
                    .into_iter()
                    .map(|r| r.into_iter().map(dbv).collect())
                    .collect();
                let mut cell = Vec::new();
                for &k in &ns {
                    let t0 = Instant::now();
                    let b: BTreeSet<String> = baseband_messages(&audio, k).0.into_iter().collect();
                    let tb = t0.elapsed().as_secs_f64() * 1000.0;
                    let t0 = Instant::now();
                    let c: BTreeSet<String> = cells_messages(&audio, &db, k, step, hop, nf)
                        .0
                        .into_iter()
                        .collect();
                    let tc = t0.elapsed().as_secs_f64() * 1000.0;
                    cell.push((b, c, tb, tc));
                }
                Some((want, cell))
            })
            .collect();
        let res: Vec<_> = res.into_iter().flatten().collect();
        let total: usize = res.iter().map(|r| r.0.len()).sum();
        for (ki, &k) in ns.iter().enumerate() {
            let hit = |sel: fn(&PathResult) -> &BTreeSet<String>| -> (usize, usize) {
                let h: usize = res
                    .iter()
                    .map(|r| sel(&r.1[ki]).intersection(&r.0).count())
                    .sum();
                let x: usize = res
                    .iter()
                    .map(|r| sel(&r.1[ki]).difference(&r.0).count())
                    .sum();
                (h, x)
            };
            let (bh, bx) = hit(|c| &c.0);
            let (ch, cx) = hit(|c| &c.1);
            let tb: f64 = res.iter().map(|r| r.1[ki].2).sum();
            let tc: f64 = res.iter().map(|r| r.1[ki].3).sum();
            eprintln!(
                "n{n:<3} top {k:<3} truth {total:>4} | baseband {bh:>4} cells {ch:>4} | not in truth {bx} / {cx} | CPU ms {tb:>7.0} / {tc:>7.0}"
            );
        }
    }
}

/// Slots of white Gaussian noise, no signal: how many candidates each path sends into the ladder (`nsync > SYNC_Q_MIN`: the cost of a phantom candidate is the ladder's time) and what it decodes (anything is a phantom).
#[test]
#[ignore = "tier C: noise-only slots, a minute or two; run with --ignored --nocapture"]
fn ft4_cells_noise_only_phantoms() {
    use common::channel::AwgnChannel;
    let (hop, step, nf) = (288usize, 144i64, 1i32);
    let slots: u64 = std::env::var("FT4_NOISE_SLOTS")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(100);
    for &n in &[12usize, 30] {
        let res: Vec<(usize, usize, usize, usize)> = (0..slots)
            .into_par_iter()
            .map(|seed| {
                let mut f = vec![0.0f32; 72_576];
                AwgnChannel::new(1000.0, seed).apply(&mut f);
                let audio: Vec<i16> = f
                    .iter()
                    .map(|&x| x.round().clamp(-32768.0, 32767.0) as i16)
                    .collect();
                let db: Vec<Vec<f32>> = rows(&audio, hop, 300)
                    .into_iter()
                    .map(|r| r.into_iter().map(dbv).collect())
                    .collect();
                let (bm, be) = baseband_messages(&audio, n);
                let (cm, ce) = cells_messages(&audio, &db, n, step, hop, nf);
                for m in &cm {
                    eprintln!("phantom (cells, slot {seed}, top {n}): {m}");
                }
                (be, bm.len(), ce, cm.len())
            })
            .collect();
        let sum = |i: usize| -> usize { res.iter().map(|r| [r.0, r.1, r.2, r.3][i]).sum() };
        eprintln!(
            "noise only, {slots} slots, top {n}: candidates into the ladder per slot: baseband {:.2} / cells {:.2}; decoded (all phantoms): baseband {} / cells {}",
            sum(0) as f64 / slots as f64,
            sum(2) as f64 / slots as f64,
            sum(1),
            sum(3)
        );
    }
}

/// A weak target at 1500 Hz and a neighbour 20 dB louder `delta` Hz above, in AWGN: the baseband path's DDC band-limits the neighbour away, the direct DFT does not.
#[test]
#[ignore = "tier C: a few minutes; run with --ignored --nocapture"]
fn ft4_cells_strong_adjacent_station() {
    use common::channel::AwgnChannel;
    use mfsk_core::Mode;
    use mfsk_core::encoder::{TxAudio, encode};
    let (hop, step, nf) = (288usize, 144i64, 1i32);
    let trials: u64 = std::env::var("FT4_ADJ_TRIALS")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(20);
    let (target, neigh) = ("CQ JL1NIE PM95", "CQ K1ABC FN42");
    let tx_t = encode(Mode::Ft4, target).unwrap();
    let tx_n = encode(Mode::Ft4, neigh).unwrap();
    let start = tx_t.tx_buffer_start(12_000);
    let snr_db = std::env::var("FT4_ADJ_SNR")
        .ok()
        .and_then(|v| v.parse::<f32>().ok())
        .unwrap_or(-12.0);
    // SNR in 2500 Hz: Ps = A^2/2, N0 = sigma^2 / 6000 per Hz
    let amp_t = 1000.0f32;
    let sigma = (amp_t * amp_t / 2.0 * 6000.0 / 2500.0 / 10f32.powf(snr_db / 10.0)).sqrt();
    for delta in [0.0f32, 25.0, 40.0, 60.0, 100.0, 200.0] {
        let res: Vec<[usize; 5]> = (0..trials)
            .into_par_iter()
            .map(|seed| {
                let mut f = vec![0.0f32; 72_576];
                let shift = (seed as usize % 7) * 200;
                let t = tx_t.synthesize(&TxAudio::new(12_000, 1500.0).amplitude(amp_t));
                for (i, x) in t.iter().enumerate() {
                    f[start + shift + i] += x;
                }
                if delta > 0.0 {
                    let nz = tx_n
                        .synthesize(&TxAudio::new(12_000, 1500.0 + delta).amplitude(amp_t * 10.0));
                    for (i, x) in nz.iter().enumerate() {
                        f[start + shift / 2 + i] += x;
                    }
                }
                AwgnChannel::new(sigma, seed).apply(&mut f);
                let audio: Vec<i16> = f
                    .iter()
                    .map(|&x| x.round().clamp(-32768.0, 32767.0) as i16)
                    .collect();
                let db: Vec<Vec<f32>> = rows(&audio, hop, 300)
                    .into_iter()
                    .map(|r| r.into_iter().map(dbv).collect())
                    .collect();
                let (bm, _) = baseband_messages(&audio, 30);
                let (cm, _) = cells_messages(&audio, &db, 30, step, hop, nf);
                let has = |v: &[String], m: &str| v.iter().any(|x| x == m) as usize;
                let phantom = |v: &[String]| {
                    v.iter()
                        .filter(|x| x.as_str() != target && x.as_str() != neigh)
                        .count()
                };
                [
                    has(&bm, target),
                    has(&cm, target),
                    has(&bm, neigh),
                    has(&cm, neigh),
                    phantom(&bm) + phantom(&cm),
                ]
            })
            .collect();
        let sum = |i: usize| -> usize { res.iter().map(|r| r[i]).sum() };
        eprintln!(
            "adjacent +{delta:>5.0} Hz, target {snr_db} dB, neighbour +20 dB louder, {trials} trials: weak target decoded baseband {} / cells {}; strong neighbour baseband {} / cells {}; phantoms {}",
            sum(0),
            sum(1),
            sum(2),
            sum(3),
            sum(4)
        );
    }
}

/// The cells search's score (`cells_search`'s third field: the sum over the 16 sync symbols of tone minus the mean of the four tones, in dB) of the candidates that decode a true message against those of noise-only slots: where a floor can go so that the ladder is not fed noise.
#[test]
#[ignore = "needs the ft4_mult corpus; run with --ignored --nocapture"]
fn ft4_cells_score_gate() {
    use common::channel::AwgnChannel;
    use std::collections::BTreeSet;
    let (hop, step, nf) = (288usize, 144i64, 1i32);
    let mk_db = |audio: &[i16]| -> Vec<Vec<f32>> {
        rows(audio, hop, 300)
            .into_iter()
            .map(|r| r.into_iter().map(dbv).collect())
            .collect()
    };
    // noise: the 30 best scores of each of 100 slots
    let mut noise: Vec<f32> = (0..100u64)
        .into_par_iter()
        .flat_map(|seed| {
            let mut f = vec![0.0f32; 72_576];
            AwgnChannel::new(1000.0, seed).apply(&mut f);
            let audio: Vec<i16> = f
                .iter()
                .map(|&x| x.round().clamp(-32768.0, 32767.0) as i16)
                .collect();
            cells_search(&mk_db(&audio), 30, hop)
                .into_iter()
                .map(|c| c.2)
                .collect::<Vec<_>>()
        })
        .collect();
    noise.sort_by(|a, b| a.total_cmp(b));
    let q = |v: &[f32], p: f64| v[((v.len() - 1) as f64 * p) as usize];
    eprintln!(
        "noise-only, top-30 scores of 100 slots ({}): median {:.1}, 90% {:.1}, 99% {:.1}, 99.9% {:.1}, max {:.1}",
        noise.len(),
        q(&noise, 0.5),
        q(&noise, 0.9),
        q(&noise, 0.99),
        q(&noise, 0.999),
        noise[noise.len() - 1]
    );
    let top1: Vec<f32> = {
        let mut v: Vec<f32> = (0..100u64)
            .into_par_iter()
            .map(|seed| {
                let mut f = vec![0.0f32; 72_576];
                AwgnChannel::new(1000.0, seed).apply(&mut f);
                let audio: Vec<i16> = f
                    .iter()
                    .map(|&x| x.round().clamp(-32768.0, 32767.0) as i16)
                    .collect();
                cells_search(&mk_db(&audio), 1, hop)[0].2
            })
            .collect();
        v.sort_by(|a, b| a.total_cmp(b));
        v
    };
    eprintln!(
        "noise-only, the best score of each slot: median {:.1}, max {:.1}",
        q(&top1, 0.5),
        top1[top1.len() - 1]
    );
    // signals: the scores of the candidates (top 30) that decode a message of the truth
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
    let mut hit: Vec<f32> = Vec::new();
    let mut miss_best: Vec<f32> = Vec::new();
    for n in [10, 20, 30] {
        let r: Vec<(Vec<f32>, Vec<f32>)> = (1..=10)
            .collect::<Vec<_>>()
            .par_iter()
            .filter_map(|i| {
                let w = format!("ft4_mult_n{n}_{i:03}.wav");
                let audio = load_wav_i16_opt(dir.join(&w))?;
                let want = truth.get(&w)?.clone();
                let db = mk_db(&audio);
                let (mut h, mut m) = (Vec::new(), Vec::new());
                for (b, r0, sc) in cells_search(&db, 30, hop) {
                    let (s0, f) = refine(&audio, b, r0, step, hop, nf);
                    let cs = direct_cs(&audio, s0, f as f32);
                    let nsync = sync_quality::<Ft4>(&cs);
                    let ok = nsync > SYNC_Q_MIN
                        && ladder_message(&cs, nsync).is_some_and(|x| want.contains(&x));
                    if ok { h.push(sc) } else { m.push(sc) }
                }
                Some((h, m))
            })
            .collect();
        for (h, m) in r {
            hit.extend(h);
            miss_best.extend(m);
        }
    }
    hit.sort_by(|a, b| a.total_cmp(b));
    miss_best.sort_by(|a, b| a.total_cmp(b));
    eprintln!(
        "decoding candidates ({}): min {:.1}, 1% {:.1}, 5% {:.1}, 10% {:.1}, median {:.1}",
        hit.len(),
        hit[0],
        q(&hit, 0.01),
        q(&hit, 0.05),
        q(&hit, 0.10),
        q(&hit, 0.5)
    );
    eprintln!(
        "top-30 candidates that did not decode a true message ({}): median {:.1}, 90% {:.1}",
        miss_best.len(),
        q(&miss_best, 0.5),
        q(&miss_best, 0.9)
    );
    for floor in [10.0f32, 15.0, 20.0, 25.0, 30.0] {
        eprintln!(
            "floor {floor:>4.0}: noise candidates kept {:.3} per slot, decoding candidates kept {:.1} %",
            noise.iter().filter(|&&x| x >= floor).count() as f64 / 100.0,
            100.0 * hit.iter().filter(|&&x| x >= floor).count() as f64 / hit.len() as f64
        );
    }
}

/// `sync_quality` (hard-decision matches of the 16 sync symbols, `> SYNC_Q_MIN` feeds the ladder) after the refinement: noise-only slots against the candidates that decode a true message.
#[test]
#[ignore = "needs the ft4_mult corpus; run with --ignored --nocapture"]
fn ft4_cells_nsync_gate() {
    use common::channel::AwgnChannel;
    use std::collections::BTreeSet;
    let (hop, step, nf) = (288usize, 144i64, 1i32);
    let mk_db = |audio: &[i16]| -> Vec<Vec<f32>> {
        rows(audio, hop, 300)
            .into_iter()
            .map(|r| r.into_iter().map(dbv).collect())
            .collect()
    };
    let hist = |v: &[u32]| -> String {
        (0..=16u32)
            .map(|k| format!("{k}:{}", v.iter().filter(|&&x| x == k).count()))
            .collect::<Vec<_>>()
            .join(" ")
    };
    let noise: Vec<u32> = (0..100u64)
        .into_par_iter()
        .flat_map(|seed| {
            let mut f = vec![0.0f32; 72_576];
            AwgnChannel::new(1000.0, seed).apply(&mut f);
            let audio: Vec<i16> = f
                .iter()
                .map(|&x| x.round().clamp(-32768.0, 32767.0) as i16)
                .collect();
            let db = mk_db(&audio);
            cells_search(&db, 30, hop)
                .into_iter()
                .map(|(b, r0, _)| {
                    let (s0, fq) = refine(&audio, b, r0, step, hop, nf);
                    sync_quality::<Ft4>(&direct_cs(&audio, s0, fq as f32))
                })
                .collect::<Vec<_>>()
        })
        .collect();
    eprintln!(
        "nsync, noise-only, top 30 of 100 slots ({} candidates): {}",
        noise.len(),
        hist(&noise)
    );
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
    let mut hit: Vec<u32> = Vec::new();
    for n in [10, 20, 30] {
        let r: Vec<Vec<u32>> = (1..=10)
            .collect::<Vec<_>>()
            .par_iter()
            .filter_map(|i| {
                let w = format!("ft4_mult_n{n}_{i:03}.wav");
                let audio = load_wav_i16_opt(dir.join(&w))?;
                let want = truth.get(&w)?.clone();
                let db = mk_db(&audio);
                let mut h = Vec::new();
                for (b, r0, _) in cells_search(&db, 30, hop) {
                    let (s0, f) = refine(&audio, b, r0, step, hop, nf);
                    let cs = direct_cs(&audio, s0, f as f32);
                    let nsync = sync_quality::<Ft4>(&cs);
                    if nsync > SYNC_Q_MIN
                        && ladder_message(&cs, nsync).is_some_and(|x| want.contains(&x))
                    {
                        h.push(nsync);
                    }
                }
                Some(h)
            })
            .collect();
        hit.extend(r.into_iter().flatten());
    }
    eprintln!(
        "nsync, candidates that decode a true message ({}): {}",
        hit.len(),
        hist(&hit)
    );
    for g in [8u32, 9, 10, 11, 12] {
        eprintln!(
            "gate nsync > {g:>2}: noise entries {:.2} per slot, decoding candidates kept {:.1} %",
            noise.iter().filter(|&&x| x > g).count() as f64 / 100.0,
            100.0 * hit.iter().filter(|&&x| x > g).count() as f64 / hit.len() as f64
        );
    }
}

/// Where the cells path loses a weak target with a neighbour 20 dB louder `delta` Hz above (section 7): per trial, does the top-30 search hold a candidate within one bin (10.4 Hz) of the target's carrier, what is its `nsync` after the refinement, does the ladder give the target; and the same for the strongest candidate inside the neighbour's band, to see what the search put first.
#[test]
#[ignore = "tier C: a few minutes; run with --ignored --nocapture"]
fn ft4_cells_adjacent_station_by_stage() {
    use common::channel::AwgnChannel;
    use mfsk_core::Mode;
    use mfsk_core::encoder::{TxAudio, encode};
    let (hop, step, nf) = (288usize, 144i64, 1i32);
    let trials: u64 = std::env::var("FT4_ADJ_TRIALS")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(40);
    let (target, neigh) = ("CQ JL1NIE PM95", "CQ K1ABC FN42");
    let tx_t = encode(Mode::Ft4, target).unwrap();
    let tx_n = encode(Mode::Ft4, neigh).unwrap();
    let start = tx_t.tx_buffer_start(12_000);
    let amp_t = 1000.0f32;
    let sigma = (amp_t * amp_t / 2.0 * 6000.0 / 2500.0 / 10f32.powf(-12.0 / 10.0)).sqrt();
    for delta in [100.0f32, 200.0] {
        // [search holds a candidate near the carrier, ... refined nsync > 11, ladder decodes the target, nsync sum, target rank sum]
        let res: Vec<(bool, bool, bool, u32, usize)> = (0..trials)
            .into_par_iter()
            .map(|seed| {
                let mut f = vec![0.0f32; 72_576];
                let shift = (seed as usize % 7) * 200;
                for (i, x) in tx_t
                    .synthesize(&TxAudio::new(12_000, 1500.0).amplitude(amp_t))
                    .iter()
                    .enumerate()
                {
                    f[start + shift + i] += x;
                }
                for (i, x) in tx_n
                    .synthesize(&TxAudio::new(12_000, 1500.0 + delta).amplitude(amp_t * 10.0))
                    .iter()
                    .enumerate()
                {
                    f[start + shift / 2 + i] += x;
                }
                AwgnChannel::new(sigma, seed).apply(&mut f);
                let audio: Vec<i16> = f
                    .iter()
                    .map(|&x| x.round().clamp(-32768.0, 32767.0) as i16)
                    .collect();
                let db: Vec<Vec<f32>> = rows(&audio, hop, 300)
                    .into_iter()
                    .map(|r| r.into_iter().map(dbv).collect())
                    .collect();
                let cands = cells_search(&db, 30, hop);
                let mut near = false;
                let (mut gate_ok, mut decoded, mut ns_best, mut rank) =
                    (false, false, 0u32, 99usize);
                for (rk, (b, r0, _)) in cands.iter().enumerate() {
                    let fc = *b as f32 * BIN_HZ;
                    if (fc - 1500.0).abs() > BIN_HZ * 1.2 {
                        continue;
                    }
                    near = true;
                    rank = rank.min(rk);
                    let (s0, fq) = refine(&audio, *b, *r0, step, hop, nf);
                    let cs = direct_cs(&audio, s0, fq as f32);
                    let ns = sync_quality::<Ft4>(&cs);
                    ns_best = ns_best.max(ns);
                    gate_ok |= ns > 11;
                    if ns > SYNC_Q_MIN && ladder_message(&cs, ns).is_some_and(|m| m == target) {
                        decoded = true;
                    }
                }
                (near, gate_ok, decoded, ns_best, rank)
            })
            .collect();
        let n =
            |g: fn(&(bool, bool, bool, u32, usize)) -> bool| res.iter().filter(|r| g(r)).count();
        let mut ns: Vec<u32> = res.iter().filter(|r| r.0).map(|r| r.3).collect();
        ns.sort_unstable();
        eprintln!(
            "neighbour +{delta:.0} Hz, {trials} trials: the search holds a candidate near the target {} | its refined nsync > 11 {} | the ladder decodes it {} | nsync median {} (min {}, max {}) | best rank among the 30: median {}",
            n(|r| r.0),
            n(|r| r.1),
            n(|r| r.2),
            ns.get(ns.len() / 2).copied().unwrap_or(0),
            ns.first().copied().unwrap_or(0),
            ns.last().copied().unwrap_or(0),
            {
                let mut v: Vec<usize> = res.iter().filter(|r| r.0).map(|r| r.4).collect();
                v.sort_unstable();
                v.get(v.len() / 2).copied().unwrap_or(99)
            }
        );
    }
}
