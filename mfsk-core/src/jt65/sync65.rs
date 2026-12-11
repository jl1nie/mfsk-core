// SPDX-License-Identifier: GPL-3.0-only
//! JT65's candidate search, WSJT-X's `sync65`: one candidate per local
//! maximum over frequency of the best sync-pattern correlation, each with the
//! one time lag at which that correlation peaks.
//!
//! Ported from `lib/sync65.f90` (the search), `lib/symspec65.f90` and
//! `lib/flat65.f90` (the quarter-symbol spectra it reads), `lib/xcor.f90`
//! (the correlation), `lib/slope.f90`, `lib/peakup.f90` and `lib/pctile.f90`,
//! at v3.3.0-beta13.
//!
//! The list is what [`super::search::coarse_search`] was not: that search
//! scored every (row, bin) pair and kept the best eight, so one strong signal
//! filled the list with its own neighbours at other time offsets, and the
//! Chase decoder turned some of them into garbage-text decodes at the signal's
//! frequency (#798). `sync65` keeps one lag per frequency bin and only the
//! bins that are local maxima, in ascending frequency, the first `50 / ipass`.
//!
//! Where this differs from upstream, on purpose:
//! - `decode65a`'s frequency / drift search (`afc65b`) is not ported; the
//!   crate's demodulator has none. The candidate's frequency is refined here by
//!   a parabola through the correlation at the bin and its two neighbours
//!   (`peakup`'s formula), so a signal half a bin (0.73 Hz) off the 1.465 Hz
//!   grid is not a quarter tone off.
//! - Candidates are decoded strongest first, not in frequency order (see the end of [`sync65`]).
//! - `peakup` is given the lag's own correlation (upstream passes `ccfmax`).
//! - The `fdot` (drift) argument of `xcor` is always 0, as `sync65` passes it.

use alloc::vec;
use alloc::vec::Vec;
#[cfg(not(feature = "std"))]
#[allow(unused_imports)]
use num_traits::Float;

use super::sync_pattern::JT65_NPRC;
use crate::engine::fft::default_planner;
use crate::engine::search::SyncCandidate;

/// `symspec65.f90`'s `NFFT`.
const NFFT: usize = 8192;
/// `NSZ = NFFT * 5000 / 12000`: spectrum bins kept.
const NSZ: usize = 3413;
/// `MAXQSYM`.
const MAXQSYM: usize = 552;
/// `MAXCAND`.
const MAXCAND: usize = 300;
/// `sync65`'s lag range, in quarter symbols (`lag1`, `lag2`).
const LAG1: i32 = -32;
const LAG2: i32 = 82;
/// `symspec65.f90`: `w(i) = 0` for `i > 4458`, i.e. one 11025/4096 symbol of
/// the 8192 samples.
const WINDOW_LEN: usize = 4458;
/// The most a lag can reach before the frame starts (samples at 12 kHz): the
/// padding a caller needs so a candidate's start is never negative.
pub(crate) const MAX_EARLY_SAMPLES: usize = 35_700;
/// Quarter-symbol step, `2048 * 12000 / 11025 / 2` (`symspec65.f90:30-31`).
const QSTEP: f64 = 2048.0 * 12000.0 / 11025.0 / 2.0;

/// `pctile.f90`: the `npct`-th percentile, `tmp(nint(npts*0.01*npct))` of the
/// sorted values, 1-based and clamped.
fn pctile(x: &[f32], npct: u32) -> f32 {
    let n = x.len();
    let j = ((n as f32 * 0.01 * npct as f32).round() as usize).clamp(1, n);
    let mut tmp = x.to_vec();
    let (_, v, _) = tmp.select_nth_unstable_by(j - 1, |a, b| {
        a.partial_cmp(b).unwrap_or(core::cmp::Ordering::Equal)
    });
    *v
}

/// `symspec65.f90` and `flat65.f90`: power at quarter-symbol steps, divided by
/// the flattening reference. `ss[j * NSZ + (i - 1)]` is `ss(j+1, i)`.
/// Returns `(ss, nqsym)`; `nqsym == 0` when the audio is too short.
fn symbol_spectra(dd: &[f32]) -> (Vec<f32>, usize) {
    let npts = dd.len();
    let nqsym = if npts > NFFT {
        (((npts - NFFT) as f64 / QSTEP) as usize).min(MAXQSYM)
    } else {
        0
    };
    let nhsym = if npts > NFFT {
        ((npts - NFFT) as f64 / (QSTEP * 2.0)) as usize
    } else {
        0
    };
    if nhsym == 0 || nqsym == 0 {
        return (Vec::new(), 0);
    }
    let fft = default_planner().plan_real_forward(NFFT);
    let mut ss = vec![0f32; nqsym * NSZ];
    let mut x = vec![0f32; NFFT];
    let mut c = vec![num_complex::Complex32::new(0.0, 0.0); NFFT / 2 + 1];
    for j in 0..nqsym {
        let i0 = (j as f64 * QSTEP) as usize;
        x.fill(0.0);
        for (k, v) in x.iter_mut().enumerate().take(WINDOW_LEN) {
            *v = 1.0e-3 * dd[i0 + k];
        }
        fft.process(&mut x, &mut c);
        for i in 1..=NSZ {
            ss[j * NSZ + i - 1] = c[i].norm_sqr();
        }
    }
    // `flat65`: 28th percentile over time per bin, then over 33 bins, x4.
    let npct = 28;
    let mut stmp = vec![0f32; NSZ];
    let mut col = vec![0f32; nqsym];
    for i in 0..NSZ {
        for j in 0..nqsym {
            col[j] = ss[j * NSZ + i];
        }
        stmp[i] = pctile(&col, npct);
    }
    let nsmo = 33usize;
    let ia = nsmo / 2 + 1; // 17, 1-based
    let ib = NSZ - nsmo / 2 - 1; // 3396
    let mut reference = vec![0f32; NSZ];
    for i in ia..=ib {
        reference[i - 1] = pctile(&stmp[i - 1 - nsmo / 2..i - 1 - nsmo / 2 + nsmo], npct);
    }
    let lo = reference[ia - 1];
    let hi = reference[ib - 1];
    reference[..ia - 1].fill(lo);
    reference[ib..].fill(hi);
    for r in reference.iter_mut() {
        *r *= 4.0;
    }
    for i in 0..NSZ {
        if reference[i] > 0.0 {
            for j in 0..nqsym {
                ss[j * NSZ + i] /= reference[i];
            }
        } else {
            for j in 0..nqsym {
                ss[j * NSZ + i] = 0.0;
            }
            reference[i] = 1.0;
        }
    }
    (ss, nqsym)
}

/// `xcor.f90` with `fdot = 0`: the correlation of bin `ipk`'s time series with
/// the sync pattern at every lag. Returns `(ccf, lagpk, flip)`; `ccf[k]` is lag
/// `LAG1 + k`, negated when the negative peak is the larger (`flip = -1`).
fn xcor(ss: &[f32], nqsym: usize, ipk: usize, nrobust: bool) -> (Vec<f32>, i32, f32) {
    let mut a: Vec<f32> = (0..nqsym).map(|j| ss[j * NSZ + ipk - 1]).collect();
    if nrobust {
        let xmed = pctile(&a, 50);
        for v in a.iter_mut() {
            *v = if *v >= xmed { 1.0 } else { -1.0 };
        }
    }
    let nlag = (LAG2 - LAG1 + 1) as usize;
    let mut ccf = vec![0f32; nlag];
    let (mut ccfmax, mut ccfmin) = (0f32, 0f32);
    let (mut lagpk, mut lagmin) = (LAG1, LAG1);
    for (k, c) in ccf.iter_mut().enumerate() {
        let lag = LAG1 + k as i32;
        let mut x = 0f32;
        for i in 1..=126i32 {
            let j = 4 * i - 3 + lag;
            if j >= 1 && j as usize <= nqsym {
                let pr = 2.0 * f32::from(JT65_NPRC[(i - 1) as usize]) - 1.0;
                x += a[(j - 1) as usize] * pr;
            }
        }
        *c = 2.0 * x;
        if *c > ccfmax {
            ccfmax = *c;
            lagpk = lag;
        }
        if *c < ccfmin {
            ccfmin = *c;
            lagmin = lag;
        }
    }
    let mut flip = 1.0;
    if -ccfmin > ccfmax {
        for c in ccf.iter_mut() {
            *c = -*c;
        }
        lagpk = lagmin;
        flip = -1.0;
    }
    (ccf, lagpk, flip)
}

/// `slope.f90`: remove the best-fit line, ignoring `xpk +- 4`, and divide by
/// the rms of the rest. `y[i]` is `y(i+1)`.
fn slope(y: &mut [f32], xpk: f32) {
    let (mut sumw, mut sumx, mut sumy, mut sumx2, mut sumxy) = (0f32, 0f32, 0f32, 0f32, 0f32);
    for (k, &v) in y.iter().enumerate() {
        let x = (k + 1) as f32;
        if (x - xpk).abs() > 4.0 {
            sumw += 1.0;
            sumx += x;
            sumy += v;
            sumx2 += x * x;
            sumxy += x * v;
        }
    }
    let delta = sumw * sumx2 - sumx * sumx;
    let a = (sumx2 * sumy - sumx * sumxy) / delta;
    let b = (sumw * sumxy - sumx * sumy) / delta;
    let mut sq = 0f32;
    for (k, v) in y.iter_mut().enumerate() {
        let x = (k + 1) as f32;
        *v -= a + b * x;
        if (x - xpk).abs() > 4.0 {
            sq += *v * *v;
        }
    }
    let rms = (sq / (sumw - 4.0)).sqrt();
    if rms > 0.0 {
        for v in y.iter_mut() {
            *v /= rms;
        }
    } else {
        y.fill(0.0);
    }
}

/// `peakup.f90`.
fn peakup(ym: f32, y0: f32, yp: f32) -> f32 {
    let b = yp - ym;
    let c = yp + ym - 2.0 * y0;
    if c != 0.0 { -b / (2.0 * c) } else { 0.0 }
}

/// `sync65`, HF branch (`bVHF = .false.`), over `nfa..nfb` Hz of `dd` (12 kHz
/// audio, sample 0 the start of the period). `thresh0` and `nrobust` are the
/// pass's (`jt65_decode.f90:134-150`); `max_cand` is `50 / ipass`. Candidates
/// are in ascending frequency, as upstream's `ca` array is, and the first
/// `max_cand` are returned. `start_sample` is in `dd`'s coordinates plus
/// `pad`, which must be at least [`MAX_EARLY_SAMPLES`] so no start is negative.
pub(crate) fn sync65(
    dd: &[f32],
    nfa: f32,
    nfb: f32,
    thresh0: f32,
    nrobust: bool,
    max_cand: usize,
    pad: usize,
) -> Vec<SyncCandidate> {
    let (ss, nqsym) = symbol_spectra(dd);
    if nqsym == 0 {
        return Vec::new();
    }
    let df = 12000.0f32 / NFFT as f32;
    let ia = ((nfa / df).round().max(0.0) as usize).max(2);
    let ib = ((nfb / df).round().max(0.0) as usize).min(NSZ - 1);
    if ib < ia {
        return Vec::new();
    }
    let npk = (LAG2 - LAG1 + 1) as usize;
    // First loop: the correlation peak per bin (`ccfred`), 1-based by bin.
    let mut ccfred = vec![0f32; NSZ + 2];
    let mut ccfmax = 0f32;
    for i in ia..=ib {
        let (mut ccf, lagpk0, _flip) = xcor(&ss, nqsym, i, nrobust);
        slope(&mut ccf[..npk], (lagpk0 - LAG1) as f32 + 1.0);
        ccfred[i] = ccf[(lagpk0 - LAG1) as usize];
        if ccfred[i] > ccfmax {
            ccfmax = ccfred[i];
        }
    }
    let xmed = pctile(&ccfred[ia..=ib], 35);
    for v in &mut ccfred[ia..=ib] {
        *v -= xmed;
    }
    ccfred[ia - 1] = ccfred[ia];
    ccfred[ib + 1] = ccfred[ib];

    let mut out = Vec::new();
    for i in ia..=ib {
        if !(ccfred[i] >= thresh0 && ccfred[i] > ccfred[i - 1] && ccfred[i] > ccfred[i + 1]) {
            continue;
        }
        let (mut ccf, lagpk, _flip) = xcor(&ss, nqsym, i, nrobust);
        slope(&mut ccf[..npk], (lagpk - LAG1) as f32 + 1.0);
        let mut xlag = lagpk as f32;
        if lagpk > LAG1 && lagpk < LAG2 {
            let k = (lagpk - LAG1) as usize;
            // `sync65.f90:100` passes `ccfmax`, the band's largest correlation, as
            // the middle value, which leaves `dx2` near 0 for a weak signal; upstream's
            // `afc65b` then finds the time again. The crate has no `afc65b`, so the
            // parabola is taken through the three correlations as `peakup` is meant to.
            xlag = lagpk as f32 + peakup(ccf[k - 1], ccf[k], ccf[k + 1]);
        }
        let start = (f64::from(xlag) * QSTEP).round() as i64 + pad as i64;
        // The parabola through the bin and its neighbours, see the module doc.
        let dfreq = peakup(ccfred[i - 1], ccfred[i], ccfred[i + 1]).clamp(-1.0, 1.0);
        if start >= 0 {
            out.push(SyncCandidate {
                start_sample: start as usize,
                freq_hz: (i as f32 + dfreq) * df,
                score: ccfred[i],
            });
        }
        if out.len() == MAXCAND {
            break;
        }
    }
    out.truncate(max_cand);
    // Upstream decodes in this (ascending-frequency) order and its `afc65b` pulls a
    // side lobe's candidate onto the signal's own peak, where the repeat is dropped.
    // Without `afc65b` a side lobe decodes the same message from a weaker alignment,
    // and the first one found is the one kept; so the strongest correlation goes
    // first. The cut to `max_cand` above is still upstream's.
    out.sort_by(|a, b| {
        b.score
            .partial_cmp(&a.score)
            .unwrap_or(core::cmp::Ordering::Equal)
    });
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::jt65::tx::synthesize_standard;

    /// The signal at `lead` samples into `total`, in unit Gaussian noise
    /// (xorshift32 + Box-Muller, local: a noise-free buffer has no percentile
    /// to flatten against).
    fn padded(sig: &[f32], lead: usize, total: usize) -> Vec<f32> {
        let mut state = 0x1234_5678u32;
        let mut next = || {
            state ^= state << 13;
            state ^= state >> 17;
            state ^= state << 5;
            (state as f32 + 1.0) / (u32::MAX as f32 + 2.0)
        };
        let mut v: Vec<f32> = (0..total)
            .map(|_| (-2.0 * next().ln()).sqrt() * (core::f32::consts::TAU * next()).cos())
            .collect();
        for (d, s) in v[lead..].iter_mut().zip(sig) {
            *d += s;
        }
        v
    }

    /// A clean signal is one candidate at its frequency and time, not a list of
    /// its own neighbours.
    #[test]
    fn one_signal_is_one_candidate() {
        let sig = synthesize_standard("CQ", "K1ABC", "FN42", 12_000, 1500.0, 0.3).expect("synth");
        // `synthesize_standard` starts the frame at sample 0; the period starts
        // 1.0 s earlier in WSJT-X's coordinates.
        let dd = padded(&sig, 12_000, 52 * 12_000);
        let c = sync65(&dd, 200.0, 4000.0, 2.0, false, 50, MAX_EARLY_SAMPLES);
        assert!(!c.is_empty(), "no candidate");
        let best = c
            .iter()
            .max_by(|a, b| a.score.partial_cmp(&b.score).unwrap())
            .unwrap();
        assert!(
            (best.freq_hz - 1500.0).abs() < 1.5,
            "freq {} in {:?}",
            best.freq_hz,
            c
        );
        let start = best.start_sample as i64 - MAX_EARLY_SAMPLES as i64;
        assert!((start - 12_000).abs() < 600, "start {start}");
        let near = c
            .iter()
            .filter(|x| (x.freq_hz - best.freq_hz).abs() < 1.5)
            .count();
        // (Side lobes of the sync correlation a few Hz away are candidates upstream too.)
        assert_eq!(near, 1, "candidates at the signal's frequency: {c:?}");
    }

    #[test]
    fn short_audio_has_no_candidates() {
        assert!(
            sync65(
                &[0.0; 5000],
                200.0,
                4000.0,
                2.0,
                false,
                50,
                MAX_EARLY_SAMPLES
            )
            .is_empty()
        );
    }
}
