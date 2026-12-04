//! How deep each FT4 subtraction goes on a station that fades (CCIR good / moderate / poor, `scripts/gen_ft4_faded_mult_wavs.py`).
//! Tools, `#[ignore]`d, on corpora of `scripts/gen_ft4_faded_mult_wavs.py` (`target/ft4sim/ft4sim` needed; `FT4_CELLS_DESIGN.md` section 23 has the numbers). Depth: `MFSK_FT4_SOLO_DIR=<dir holding
//! ft4s_awgn, ft4s_good, ft4s_moderate, ft4s_poor>`, each `gen_ft4_faded_mult_wavs.py <dir> --files 20 --solo 50 --mix <class>` (`--unfaded` for awgn). Crowd: `MFSK_FT4_CROWD_DIR=<a corpus dir>` made with
//! `--occ 20 --files 30 --strong 0.2` (`MFSK_FT4_RATE=8000`, `MFSK_FT4_PASSES=n`, `MFSK_FT4_BY_SNR=1`). One station a slot at +50 dB (`--solo 50`), so what is
//! left after the subtraction is the subtraction's, not the noise's. The depth is the residual's power over the frame against the audio's.
#![cfg(all(feature = "ft4", feature = "ft8", feature = "cells-flow"))]

#[allow(dead_code)]
mod common;

use mfsk_core::engine::frame::DecodeResult;
use mfsk_core::ft4::cells::{
    Ft4CellsCand, Ft4CellsOptions, Ft4CellsProducer, Ft4CellsWorker, Ft4Rate, GfskPulse,
    ft4_gain_shift_for_peak, search, subtract_cheap_blocks, subtract_symbols_linear,
    subtract_symbols_linear_refined,
};
use mfsk_core::ft4::subtract::{refine_signal_freq, subtract_signal, subtract_signal_lpf};

/// A subtraction under test.
type Subtractor = Box<dyn Fn(&mut [i16], &DecodeResult, &mut GfskPulse)>;

fn first_decode(audio: &[i16]) -> Option<DecodeResult> {
    let peak = audio.iter().map(|&v| (v as i32).abs()).max().unwrap_or(1);
    let mut p = Ft4CellsProducer::new(audio.len(), ft4_gain_shift_for_peak(peak));
    p.finish(audio);
    let cands: Vec<Ft4CellsCand> = search(p.store(), 10);
    let mut w = Ft4CellsWorker::new(&Ft4CellsOptions::p0());
    cands
        .iter()
        .find_map(|c| w.decode_candidate(audio, c, None))
}

fn power(a: &[i16], r: &std::ops::Range<usize>) -> f64 {
    a[r.clone()].iter().map(|&v| f64::from(v).powi(2)).sum()
}

/// The manifest's carrier and DT of slot `i` (`ft4_faded_n20_<i>.wav`, one station).
fn truth_of(dir: &std::path::Path, i: usize) -> (f32, f32) {
    let man = std::fs::read_to_string(dir.join("manifest.tsv")).unwrap();
    let name = format!("ft4_faded_n20_{i:03}.wav");
    let l = man.lines().find(|l| l.starts_with(&name)).unwrap();
    let f: Vec<&str> = l.split('\t').collect();
    (f[3].parse().unwrap(), f[2].parse().unwrap())
}

#[test]
#[ignore = "tool: run with --ignored --nocapture"]
fn ft4_faded_subtract_depth() {
    let root = std::env::var("MFSK_FT4_SOLO_DIR").expect("MFSK_FT4_SOLO_DIR");
    let mut pulse = GfskPulse::new();
    type Method = (
        &'static str,
        Box<dyn Fn(&mut [i16], &DecodeResult, &mut GfskPulse)>,
    );
    let methods: Vec<Method> = vec![
        (
            "subtract_signal (frame)",
            Box::new(|a, r, _| subtract_signal(a, r)),
        ),
        (
            "subtract_signal_lpf",
            Box::new(|a, r, _| subtract_signal_lpf(a, r)),
        ),
        (
            "lpf + freq refine",
            Box::new(|a, r, _| {
                let mut r2 = r.clone();
                r2.freq_hz = refine_signal_freq(a, r);
                subtract_signal_lpf(a, &r2);
            }),
        ),
        (
            "cheap blocks 8",
            Box::new(|a, r, p| subtract_cheap_blocks(a, r, p, 8)),
        ),
        (
            "cheap blocks 4",
            Box::new(|a, r, p| subtract_cheap_blocks(a, r, p, 4)),
        ),
        (
            "cheap blocks 2",
            Box::new(|a, r, p| subtract_cheap_blocks(a, r, p, 2)),
        ),
        (
            "cheap blocks 1",
            Box::new(|a, r, p| subtract_cheap_blocks(a, r, p, 1)),
        ),
        (
            "proto: steps",
            Box::new(|a, r, _| {
                subtract_tracked(
                    a,
                    r,
                    &Tracked {
                        refine_f: 0,
                        refine_dt: false,
                        interp: Interp::Steps,
                        hat: None,
                    },
                )
            }),
        ),
        (
            "proto: linear",
            Box::new(|a, r, _| {
                subtract_tracked(
                    a,
                    r,
                    &Tracked {
                        refine_f: 0,
                        refine_dt: false,
                        interp: Interp::Linear,
                        hat: None,
                    },
                )
            }),
        ),
        (
            "proto: linear + f",
            Box::new(|a, r, _| {
                subtract_tracked(
                    a,
                    r,
                    &Tracked {
                        refine_f: 2,
                        refine_dt: false,
                        interp: Interp::Linear,
                        hat: None,
                    },
                )
            }),
        ),
        (
            "proto: linear + f + dt",
            Box::new(|a, r, _| {
                subtract_tracked(
                    a,
                    r,
                    &Tracked {
                        refine_f: 2,
                        refine_dt: true,
                        interp: Interp::Linear,
                        hat: None,
                    },
                )
            }),
        ),
        (
            "proto: hat 576 + f + dt",
            Box::new(|a, r, _| {
                subtract_tracked(
                    a,
                    r,
                    &Tracked {
                        refine_f: 2,
                        refine_dt: true,
                        interp: Interp::Linear,
                        hat: Some(576),
                    },
                )
            }),
        ),
        (
            "proto: hat 288 + f + dt",
            Box::new(|a, r, _| {
                subtract_tracked(
                    a,
                    r,
                    &Tracked {
                        refine_f: 2,
                        refine_dt: true,
                        interp: Interp::Linear,
                        hat: Some(288),
                    },
                )
            }),
        ),
        (
            "proto: hat 192 + f + dt",
            Box::new(|a, r, _| {
                subtract_tracked(
                    a,
                    r,
                    &Tracked {
                        refine_f: 2,
                        refine_dt: true,
                        interp: Interp::Linear,
                        hat: Some(192),
                    },
                )
            }),
        ),
    ];
    for class in ["awgn", "good", "moderate", "poor"] {
        let dir = std::path::Path::new(&root).join(format!("ft4s_{class}"));
        let mut depths: Vec<Vec<f64>> = vec![Vec::new(); methods.len() * 2];
        let mut errs: Vec<(f32, f32)> = Vec::new();
        let (mut found, mut total) = (0, 0);
        for i in 1..=20 {
            let Some(audio) =
                common::load_wav_i16_opt(dir.join(format!("ft4_faded_n20_{i:03}.wav")))
            else {
                continue;
            };
            total += 1;
            let Some(r) = first_decode(&audio) else {
                continue;
            };
            found += 1;
            // the truth (the manifest's carrier and DT) against the decoder's estimate
            let truth = truth_of(&dir, i);
            let s0 = ((0.5 + r.dt_sec) * 12_000.0).round() as usize;
            let span = s0.saturating_sub(576)..(s0 + 105 * 576).min(audio.len());
            let base = power(&audio, &span);
            errs.push((r.freq_hz - truth.0, r.dt_sec - truth.1));
            for (m, (_, f)) in methods.iter().enumerate() {
                for (oracle, rr) in [
                    (false, r.clone()),
                    (true, {
                        let mut t = r.clone();
                        t.freq_hz = truth.0;
                        t.dt_sec = truth.1;
                        t
                    }),
                ] {
                    let mut a = audio.clone();
                    f(&mut a, &rr, &mut pulse);
                    depths[m * 2 + oracle as usize].push(10.0 * (power(&a, &span) / base).log10());
                }
            }
        }
        eprintln!(
            "{class:<9} decoded {found} of {total}; residual power over the frame, dB (mean / worst):"
        );
        let rms = |f: &dyn Fn(&(f32, f32)) -> f32| {
            (errs.iter().map(|e| f(e).powi(2)).sum::<f32>() / errs.len().max(1) as f32).sqrt()
        };
        eprintln!(
            "    decoder's error: carrier rms {:.2} Hz, DT rms {:.2} ms",
            rms(&|e| e.0),
            rms(&|e| e.1) * 1e3
        );
        for (m, (name, _)) in methods.iter().enumerate() {
            let st = |d: &Vec<f64>| {
                (
                    d.iter().sum::<f64>() / d.len().max(1) as f64,
                    d.iter().cloned().fold(f64::NEG_INFINITY, f64::max),
                )
            };
            let (a, b) = (st(&depths[m * 2]), st(&depths[m * 2 + 1]));
            eprintln!(
                "    {name:<26} decoder's {:7.1} / {:6.1}   true carrier+DT {:7.1} / {:6.1}",
                a.0, a.1, b.0, b.1
            );
        }
    }
}

// ---------------------------------------------------------------------------------------------------------------------------
// The prototype: the amplitude as a function of time, the carrier and the DT refined from the audio itself (f64, host only).

const NSPS: usize = 576;
const FS: f64 = 12_000.0;

fn erf(x: f64) -> f64 {
    // series for small |x|, the continued fraction's complement beyond
    let a = x.abs();
    let v = if a < 2.5 {
        let (mut term, mut sum, mut n) = (a, a, 0.0);
        while term.abs() > 1e-17 {
            n += 1.0;
            term *= -a * a / n;
            sum += term / (2.0 * n + 1.0);
        }
        2.0 / std::f64::consts::PI.sqrt() * sum
    } else {
        let mut f = 0.0;
        for k in (1..=60).rev() {
            f = k as f64 / 2.0 / (a + f);
        }
        1.0 - (-a * a).exp() / std::f64::consts::PI.sqrt() / (a + f)
    };
    v.copysign(x)
}

/// `gfsk_pulse(bt = 1)` over three symbols, `pulse[k - 1]` at `t = (k - 1.5 nsps) / nsps`.
fn pulse_table() -> Vec<f64> {
    let c = std::f64::consts::PI * (2.0f64 / 2.0f64.ln()).sqrt();
    (1..=3 * NSPS)
        .map(|k| {
            let t = (k as f64 - 1.5 * NSPS as f64) / NSPS as f64;
            0.5 * (erf(c * (t + 0.5)) - erf(c * (t - 0.5)))
        })
        .collect()
}

/// The frame's reference `w = exp(j phi) x ramp` (lead and tail symbols included) from the tones, at carrier `f` (the same as
/// `ft4::cells::subtract`'s, in f64).
fn reference(tones: &[u8], f: f64) -> (Vec<f64>, Vec<f64>) {
    let pulse = pulse_table();
    let nsym = tones.len();
    let nfs = nsym + 2;
    let peak = std::f64::consts::TAU / NSPS as f64;
    let tone = |j: isize| -> f64 {
        if j >= 0 && (j as usize) < nsym {
            f64::from(tones[j as usize]) * peak
        } else {
            0.0
        }
    };
    let w0 = std::f64::consts::TAU * f / FS;
    let mut phi = 0.0f64;
    let (mut re, mut im) = (
        Vec::with_capacity(nfs * NSPS),
        Vec::with_capacity(nfs * NSPS),
    );
    for sym in 0..nfs {
        let (t0, t1, t2) = (
            tone(sym as isize),
            tone(sym as isize - 1),
            tone(sym as isize - 2),
        );
        for i in 0..NSPS {
            let g = if sym == 0 {
                (1.0 - (std::f64::consts::PI * i as f64 / NSPS as f64).cos()) / 2.0
            } else if sym == nfs - 1 {
                (1.0 + (std::f64::consts::PI * i as f64 / NSPS as f64).cos()) / 2.0
            } else {
                1.0
            };
            re.push(g * phi.cos());
            im.push(g * phi.sin());
            let d = pulse[i] * t0 + pulse[NSPS + i] * t1 + pulse[2 * NSPS + i] * t2;
            phi += w0 + d;
        }
    }
    (re, im)
}

/// Per symbol: the 2x2 least-squares fit of `x ~ a w.re + b w.im`, and the energy it captures.
fn per_symbol(x: &[f64], wr: &[f64], wi: &[f64], start: i64) -> Vec<(f64, f64, f64)> {
    let nfs = wr.len() / NSPS;
    (0..nfs)
        .map(|s| {
            let (mut xr, mut xi, mut rr, mut ii, mut ri) = (0.0, 0.0, 0.0, 0.0, 0.0);
            for i in 0..NSPS {
                let n = start + (s * NSPS + i) as i64;
                if n < 0 || n as usize >= x.len() {
                    continue;
                }
                let v = x[n as usize];
                let (r, m) = (wr[s * NSPS + i], wi[s * NSPS + i]);
                xr += v * r;
                xi += v * m;
                rr += r * r;
                ii += m * m;
                ri += r * m;
            }
            let det = (rr * ii - ri * ri).max(1e-12);
            let a = (xr * ii - xi * ri) / det;
            let b = (xi * rr - xr * ri) / det;
            (a, b, a * xr + b * xi)
        })
        .collect()
}

#[derive(Clone, Copy, PartialEq)]
enum Interp {
    Steps,
    Linear,
}

/// The frame's amplitudes `(a, b)` at every sample from the symbols' fits: held for a symbol, or linear between the symbols' centres.
fn amplitude_at(fit: &[(f64, f64, f64)], k: usize, interp: Interp) -> (f64, f64) {
    let s = k / NSPS;
    match interp {
        Interp::Steps => (fit[s].0, fit[s].1),
        Interp::Linear => {
            let pos = (k as f64 + 0.5) / NSPS as f64 - 0.5;
            let s0 = pos.floor().max(0.0) as usize;
            let s1 = (s0 + 1).min(fit.len() - 1);
            let u = (pos - s0 as f64).clamp(0.0, 1.0);
            (
                fit[s0].0 * (1.0 - u) + fit[s1].0 * u,
                fit[s0].1 * (1.0 - u) + fit[s1].1 * u,
            )
        }
    }
}

struct Tracked {
    refine_f: usize,
    refine_dt: bool,
    interp: Interp,
    /// Some(K): the amplitude's knots every K samples, fitted jointly (hat functions), instead of `interp`'s per-symbol fits
    hat: Option<usize>,
}

/// The joint least-squares fit of `x ~ sum_k h_k(n) (a_k w.re + b_k w.im)`, `h_k` the hat functions on knots every `kk` samples
/// (frame sample 0 is knot 0): the amplitudes `(a_k, b_k)`. Dense normal equations (a prototype), a small ridge for the knots the
/// slot does not hold.
fn hat_fit(
    x: &[f64],
    wr: &[f64],
    wi: &[f64],
    start: i64,
    kk: usize,
    ridge: f64,
) -> Vec<(f64, f64)> {
    let m = wr.len() / kk + 2;
    let d = 2 * m;
    let mut a = vec![0.0f64; d * d];
    let mut rhs = vec![0.0f64; d];
    for k in 0..wr.len() {
        let n = start + k as i64;
        if n < 0 || n as usize >= x.len() {
            continue;
        }
        let v = x[n as usize];
        let (k0, u) = (k / kk, (k % kk) as f64 / kk as f64);
        let idx = [(k0, 1.0 - u), (k0 + 1, u)];
        // basis functions of this sample: (knot, w.re * h) and (knot, w.im * h)
        let mut basis = [(0usize, 0.0f64); 4];
        for (j, &(kn, h)) in idx.iter().enumerate() {
            basis[2 * j] = (2 * kn, wr[k] * h);
            basis[2 * j + 1] = (2 * kn + 1, wi[k] * h);
        }
        for &(p, bp) in &basis {
            rhs[p] += v * bp;
            for &(q, bq) in &basis {
                a[p * d + q] += bp * bq;
            }
        }
    }
    let tr = (0..d).map(|i| a[i * d + i]).sum::<f64>() / d as f64;
    for i in 0..d {
        a[i * d + i] += ridge * tr;
    }
    // Cholesky
    for j in 0..d {
        let mut s = a[j * d + j];
        for k in 0..j {
            s -= a[j * d + k] * a[j * d + k];
        }
        let l = s.max(1e-30).sqrt();
        a[j * d + j] = l;
        for i in j + 1..d {
            let mut s = a[i * d + j];
            for k in 0..j {
                s -= a[i * d + k] * a[j * d + k];
            }
            a[i * d + j] = s / l;
        }
    }
    let mut y = rhs;
    for i in 0..d {
        for k in 0..i {
            y[i] -= a[i * d + k] * y[k];
        }
        y[i] /= a[i * d + i];
    }
    for i in (0..d).rev() {
        for k in i + 1..d {
            y[i] -= a[k * d + i] * y[k];
        }
        y[i] /= a[i * d + i];
    }
    (0..m).map(|k| (y[2 * k], y[2 * k + 1])).collect()
}

fn subtract_tracked(audio: &mut [i16], r: &DecodeResult, o: &Tracked) {
    let tones = mfsk_core::engine::tx::message_to_tones::<mfsk_core::ft4::Ft4>(r.message77());
    let x: Vec<f64> = audio.iter().map(|&v| f64::from(v)).collect();
    let mut f = f64::from(r.freq_hz);
    let mut start = ((0.5 + f64::from(r.dt_sec)) * FS).round() as i64 - NSPS as i64;
    let (mut wr, mut wi) = reference(&tones, f);
    for _ in 0..o.refine_f {
        let fit = per_symbol(&x, &wr, &wi, start);
        // c_s = a - j b; the phase step between neighbouring symbols, weighted by their power
        let (mut sr, mut si) = (0.0, 0.0);
        for w in fit.windows(2) {
            let (c0r, c0i) = (w[0].0, -w[0].1);
            let (c1r, c1i) = (w[1].0, -w[1].1);
            sr += c0r * c1r + c0i * c1i;
            si += c0r * c1i - c0i * c1r;
        }
        f += si.atan2(sr) / (std::f64::consts::TAU * NSPS as f64 / FS);
        (wr, wi) = reference(&tones, f);
    }
    if o.refine_dt {
        let best = (-12i64..=12)
            .map(|d| {
                (
                    d,
                    per_symbol(&x, &wr, &wi, start + d)
                        .iter()
                        .map(|p| p.2)
                        .sum::<f64>(),
                )
            })
            .max_by(|a, b| a.1.total_cmp(&b.1))
            .unwrap();
        start += best.0;
    }
    let fit = per_symbol(&x, &wr, &wi, start);
    let hat = o.hat.map(|kk| (kk, hat_fit(&x, &wr, &wi, start, kk, 1e-9)));
    for k in 0..wr.len() {
        let n = start + k as i64;
        if n < 0 || n as usize >= audio.len() {
            continue;
        }
        let (a, b) = match &hat {
            Some((kk, h)) => {
                let (k0, u) = (k / kk, (k % kk) as f64 / *kk as f64);
                (
                    h[k0].0 * (1.0 - u) + h[k0 + 1].0 * u,
                    h[k0].1 * (1.0 - u) + h[k0 + 1].1 * u,
                )
            }
            None => amplitude_at(&fit, k, o.interp),
        };
        let v = x[n as usize] - (a * wr[k] + b * wi[k]);
        audio[n as usize] = v.round().clamp(-32768.0, 32767.0) as i16;
    }
}

// ---------------------------------------------------------------------------------------------------------------------------
// The crowd: what a second pass finds on the residual after each subtraction (`MFSK_FT4_CROWD_DIR=<dir with manifest.tsv>`).

fn cands_of(audio: &[i16], n: usize, rate: Ft4Rate) -> Vec<Ft4CellsCand> {
    let peak = audio.iter().map(|&v| (v as i32).abs()).max().unwrap_or(1);
    let mut p = Ft4CellsProducer::new_at(rate, audio.len(), ft4_gain_shift_for_peak(peak));
    p.finish(audio);
    search(p.store(), n)
}

fn msg_of(r: &DecodeResult) -> String {
    mfsk_core::msg::wsjt77::unpack77(r.message77()).unwrap_or_default()
}

#[test]
#[ignore = "tool: run with --ignored --nocapture"]
fn ft4_faded_crowd_sic() {
    use std::collections::{BTreeMap, BTreeSet};
    let dir =
        std::path::PathBuf::from(std::env::var("MFSK_FT4_CROWD_DIR").expect("MFSK_FT4_CROWD_DIR"));
    let man = std::fs::read_to_string(dir.join("manifest.tsv")).unwrap();
    let mut truth: BTreeMap<String, BTreeMap<String, String>> = Default::default();
    let mut snr_of: BTreeMap<(String, String), i32> = Default::default();
    // the manifest's carrier and DT of each message (the "oracle" methods subtract at these)
    let mut sync_of: BTreeMap<(String, String), (f32, f32)> = Default::default();
    for l in man.lines().skip(1) {
        let f: Vec<&str> = l.split('\t').collect();
        sync_of.insert(
            (f[0].to_string(), f[5].to_string()),
            (f[3].parse().unwrap(), f[2].parse().unwrap()),
        );
        truth
            .entry(f[0].to_string())
            .or_default()
            .insert(f[5].to_string(), f[4].to_string());
        snr_of.insert((f[0].to_string(), f[5].to_string()), f[1].parse().unwrap());
    }
    // the weak stations under a loud one (`--pairs`): below -5 dB and within 60 Hz of a station at +10 dB or more
    let under: BTreeSet<(String, String)> = snr_of
        .iter()
        .filter(|(k, s)| {
            **s < -5
                && snr_of.iter().any(|(k2, s2)| {
                    k2.0 == k.0 && *s2 >= 10 && (sync_of[k2].0 - sync_of[*k].0).abs() <= 60.0
                })
        })
        .map(|(k, _)| k.clone())
        .collect();
    // MFSK_FT4_RATE=8000: the slot resampled to 8 kHz and padded to 7.5 s, as the Pi's flow has it (only the cells methods run)
    let rate = if std::env::var("MFSK_FT4_RATE").is_ok_and(|v| v == "8000") {
        Ft4Rate::Hz8000
    } else {
        Ft4Rate::Hz12000
    };
    let mut pulse = GfskPulse::at(rate);
    type Method = (
        &'static str,
        Box<dyn Fn(&mut [i16], &DecodeResult, &mut GfskPulse)>,
    );
    let proto = |hat: Option<usize>| -> Subtractor {
        Box::new(move |a, r, _| {
            subtract_tracked(
                a,
                r,
                &Tracked {
                    refine_f: 2,
                    refine_dt: true,
                    interp: Interp::Linear,
                    hat,
                },
            )
        })
    };
    let mut methods: Vec<Method> = vec![
        ("no second pass", Box::new(|_, _, _| {})),
        (
            "subtract_signal_lpf",
            Box::new(|a, r, _| subtract_signal_lpf(a, r)),
        ),
        (
            "cheap blocks 4",
            Box::new(|a, r, p| subtract_cheap_blocks(a, r, p, 4)),
        ),
        (
            "cheap blocks 1",
            Box::new(|a, r, p| subtract_cheap_blocks(a, r, p, 1)),
        ),
        ("symbols linear (lib)", Box::new(subtract_symbols_linear)),
        (
            "lib refined all",
            Box::new(|a, r, p| subtract_symbols_linear_refined(a, r, p, -99.0)),
        ),
        (
            "lib refined >=0 dB",
            Box::new(|a, r, p| subtract_symbols_linear_refined(a, r, p, 0.0)),
        ),
        (
            "lib refined >=10 dB",
            Box::new(|a, r, p| subtract_symbols_linear_refined(a, r, p, 10.0)),
        ),
        (
            "proto steps",
            Box::new(|a, r, _| {
                subtract_tracked(
                    a,
                    r,
                    &Tracked {
                        refine_f: 0,
                        refine_dt: false,
                        interp: Interp::Steps,
                        hat: None,
                    },
                )
            }),
        ),
        (
            "proto linear",
            Box::new(|a, r, _| {
                subtract_tracked(
                    a,
                    r,
                    &Tracked {
                        refine_f: 0,
                        refine_dt: false,
                        interp: Interp::Linear,
                        hat: None,
                    },
                )
            }),
        ),
        (
            "proto linear+dt",
            Box::new(|a, r, _| {
                subtract_tracked(
                    a,
                    r,
                    &Tracked {
                        refine_f: 0,
                        refine_dt: true,
                        interp: Interp::Linear,
                        hat: None,
                    },
                )
            }),
        ),
        ("proto linear+f+dt", proto(None)),
        ("oracle symbols linear", Box::new(subtract_symbols_linear)),
        (
            "oracle proto linear",
            Box::new(|a, r, _| {
                subtract_tracked(
                    a,
                    r,
                    &Tracked {
                        refine_f: 0,
                        refine_dt: false,
                        interp: Interp::Linear,
                        hat: None,
                    },
                )
            }),
        ),
    ];
    if rate == Ft4Rate::Hz8000 {
        methods.retain(|(n, _)| {
            matches!(
                *n,
                "no second pass"
                    | "cheap blocks 4"
                    | "cheap blocks 1"
                    | "symbols linear (lib)"
                    | "lib refined all"
                    | "lib refined >=0 dB"
                    | "lib refined >=10 dB"
                    | "oracle symbols linear"
            )
        });
    }
    let mut w = Ft4CellsWorker::new(&Ft4CellsOptions::p0_for(rate));
    let mut totals = vec![(0usize, 0usize, 0usize); methods.len()]; // (hits, extra, truth)
    let mut by_class: Vec<BTreeMap<String, (usize, usize)>> =
        vec![Default::default(); methods.len()];
    // per method: SNR bin (5 dB) -> (found, total)
    let mut by_snr: Vec<BTreeMap<i32, (usize, usize)>> = vec![Default::default(); methods.len()];
    let mut under_found = vec![0usize; methods.len()];
    // per method: the subtractions' time and count (host wall clock: a tool's figure, not asserted)
    let mut sub_time = vec![(std::time::Duration::ZERO, 0usize); methods.len()];
    for (name, want) in &truth {
        let Some(audio) = common::load_wav_i16_opt(dir.join(name)) else {
            continue;
        };
        let audio = if rate == Ft4Rate::Hz8000 {
            let mut a = mfsk_core::engine::dsp::resample::resample_to_8k(&audio, 12_000);
            a.resize(60_000, 0);
            a
        } else {
            audio
        };
        let snr = mfsk_core::ft4::cells::snr_profile_at(&audio, rate);
        let first: Vec<Ft4CellsCand> = cands_of(&audio, 30, rate);
        let mut got: Vec<DecodeResult> = Vec::new();
        for c in &first {
            if let Some(r) = w.decode_candidate(&audio, c, snr.as_ref())
                && !got.iter().any(|g| g.message77() == r.message77())
            {
                got.push(r);
            }
        }
        for (m, (mname, f)) in methods.iter().enumerate() {
            let oracle = mname.starts_with("oracle");
            let mut texts: BTreeSet<String> = got.iter().map(msg_of).collect();
            if m > 0 {
                // MFSK_FT4_PASSES passes (default 2): each subtracts what the passes before it found from the audio, and searches again
                let passes: usize = std::env::var("MFSK_FT4_PASSES")
                    .ok()
                    .and_then(|v| v.parse().ok())
                    .unwrap_or(2);
                let mut known: Vec<DecodeResult> = got.clone();
                let mut resid = audio.clone();
                let mut subtracted = 0;
                for _ in 1..passes {
                    for r in &known[subtracted..] {
                        let t0 = std::time::Instant::now();
                        match sync_of.get(&(name.clone(), msg_of(r))) {
                            Some(&(hz, dt)) if oracle => {
                                let mut t = r.clone();
                                t.freq_hz = hz;
                                t.dt_sec = dt;
                                f(&mut resid, &t, &mut pulse);
                            }
                            _ => f(&mut resid, r, &mut pulse),
                        }
                        sub_time[m].0 += t0.elapsed();
                        sub_time[m].1 += 1;
                    }
                    subtracted = known.len();
                    let snr2 = mfsk_core::ft4::cells::snr_profile_at(&resid, rate);
                    for c in &cands_of(&resid, 30, rate) {
                        if let Some(r) = w.decode_candidate(&resid, c, snr2.as_ref())
                            && texts.insert(msg_of(&r))
                        {
                            known.push(r);
                        }
                    }
                    if known.len() == subtracted {
                        break;
                    }
                }
            }
            totals[m].0 += texts.iter().filter(|t| want.contains_key(*t)).count();
            totals[m].1 += texts.iter().filter(|t| !want.contains_key(*t)).count();
            totals[m].2 += want.len();
            for (msg, cls) in want {
                let e = by_class[m].entry(cls.clone()).or_default();
                e.1 += 1;
                e.0 += usize::from(texts.contains(msg));
                let b = by_snr[m]
                    .entry(snr_of[&(name.clone(), msg.clone())].div_euclid(5) * 5)
                    .or_default();
                b.1 += 1;
                b.0 += usize::from(texts.contains(msg));
                if under.contains(&(name.clone(), msg.clone())) {
                    under_found[m] += usize::from(texts.contains(msg));
                }
            }
        }
    }
    for (m, (name, _)) in methods.iter().enumerate() {
        let cls: String = by_class[m]
            .iter()
            .map(|(c, (h, t))| format!(" {c} {h}/{t}"))
            .collect();
        eprintln!(
            "{name:<22} {:>4} of {} extra {} | under a loud one {}/{} | {:.0} us a subtraction |{cls}",
            totals[m].0,
            totals[m].2,
            totals[m].1,
            under_found[m],
            under.len(),
            sub_time[m].0.as_secs_f64() * 1e6 / sub_time[m].1.max(1) as f64
        );
        if std::env::var("MFSK_FT4_BY_SNR").is_ok() {
            let h: String = by_snr[m]
                .iter()
                .map(|(b, (f, t))| format!(" {b:+}:{f}/{t}"))
                .collect();
            eprintln!("    by SNR bin (dB):{h}");
        }
    }
}
