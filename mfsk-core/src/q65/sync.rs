// SPDX-License-Identifier: GPL-3.0-only
//! `q65_ccf_22` and `q65_ccf_22_wide`: the 22-symbol sync of WSJT-X's `q65_dec0`, on the smoothed `s1` of
//! [`super::symspec`]. Ported from `lib/qra/q65/q65.f90` (v3.3.0-beta13) 854-1086.
//!
//! It returns the "orange sync curve" `ccf2`, the best point within `nfqso ± ftol` (what `q65_dec0` decodes at first)
//! and the candidate list the main loop of `lib/q65_decode.f90` works through. Upstream syncs once, on this `s1`;
//! the crate's own two-stage sync (#551) and highest-point admission (#552) are options, not this path.

// Wired into the receiver by the next commits of #796 (the nfqso stage and the candidate loop).
#![allow(dead_code)]

use alloc::vec;
use alloc::vec::Vec;
#[cfg(not(feature = "std"))]
#[allow(unused_imports)]
// needed with no std in the graph; a dep linking std makes f32's own methods shadow it
use num_traits::Float;

use super::search::percentile;
use super::symspec::{NSTEP, S1};
use super::sync_pattern::Q65_SYNC_POSITIONS;

/// The slot timing `q65_dec0` derives from `nsps` (`q65.f90:425-431`): the `s1` column step and the lag window.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Timing {
    /// FFT bin width, Hz (`df = 12000 / nsps`).
    pub(crate) df: f32,
    /// Seconds per `s1` column (`dtstep = nsps / (8 * 12000)`).
    pub(crate) dtstep: f32,
    /// `lag1 = -1.0 / dtstep`, integer assignment.
    pub(crate) lag1: i64,
    /// `lag2 = <late> / dtstep + 0.9999`, integer assignment; `late_sec` is 1.0, or the EME delay's 5.5 / 4.0.
    pub(crate) lag2: i64,
    /// `j0 = 0.5 / dtstep`, or `1.0 / dtstep` for `nsps >= 7200`.
    pub(crate) j0: i64,
}

impl Timing {
    pub(crate) fn new(nsps: usize, sample_rate: u32, late_sec: f32) -> Self {
        Self::with_early(nsps, sample_rate, 1.0, late_sec)
    }

    /// [`Self::new`] with the early edge of the lag window too: upstream's is a fixed 1 s, the crate's
    /// `SearchParams::time_tolerance_early_sec` may be wider (a frame that starts before the buffer).
    pub(crate) fn with_early(nsps: usize, sample_rate: u32, early_sec: f32, late_sec: f32) -> Self {
        let df = sample_rate as f32 / nsps as f32;
        let dtstep = nsps as f32 / (NSTEP as f32 * sample_rate as f32);
        Self {
            df,
            dtstep,
            lag1: (-early_sec / dtstep) as i64,
            lag2: (late_sec / dtstep + 0.9999) as i64,
            j0: if nsps >= 7200 {
                (1.0 / dtstep) as i64
            } else {
                (0.5 / dtstep) as i64
            },
        }
    }
}

/// What `q65_ccf_22` reads besides `s1`.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Ccf22Params {
    pub(crate) timing: Timing,
    /// `nfa`, `nfb` of the display band, Hz (`ia = max(nfa, 100) / df`, `ib = min(nfb, 4900) / df`).
    pub(crate) nfa: f32,
    pub(crate) nfb: f32,
    /// `nfqso` (Hz) and `ntol` (= `ftol`, Hz).
    pub(crate) nfqso: f32,
    pub(crate) ntol: f32,
    /// `max_drift`, bins; non-zero narrows the window to `nfqso ± ntol`.
    pub(crate) max_drift: i64,
    /// `mode_q65` (1, 2, 4, 8, 16) and `nsps`.
    pub(crate) mode_q65: i64,
    pub(crate) nsps: usize,
    /// `maxcand = 20` upstream; a caller may ask for fewer (the strongest ones).
    pub(crate) maxcand: usize,
}

/// One entry of `candidates(:, 1:3)`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct SyncCandidate {
    pub(crate) snr: f32,
    /// The lag (columns of `s1`) behind `xdt`.
    pub(crate) lag: i64,
    pub(crate) xdt: f32,
    pub(crate) freq_hz: f32,
}

/// `q65_ccf_22`'s outputs.
#[derive(Clone, Debug)]
pub(crate) struct Ccf22 {
    /// Whether any bin within `nfqso ± ntol` had a positive correlation; upstream goes on with `f0 ~ 0` when none did.
    pub(crate) found: bool,
    /// `ipk`, in bins from `nfqso`; `jpk`, the lag of the best point.
    pub(crate) ipk: i64,
    pub(crate) jpk: i64,
    /// `f0 = nfqso + ipk * df`, `xdt = jpk * dtstep`, `drift = df * idrift_best` (Hz).
    pub(crate) f0: f32,
    pub(crate) xdt: f32,
    pub(crate) drift: f32,
    /// The candidates, in frequency order.
    pub(crate) candidates: Vec<SyncCandidate>,
    /// The sync curve, `ccf2(1..=iz)` stored `[i - 1]`, and the lag that scored each bin.
    pub(crate) ccf2: Vec<f32>,
    pub(crate) lags: Vec<i64>,
}

/// `q65_ccf_22` (`q65.f90:854-997`).
pub(crate) fn ccf_22(s1: &S1, p: &Ccf22Params) -> Ccf22 {
    let (iz, jz) = (s1.iz as i64, s1.jz as i64);
    let t = p.timing;
    let df = t.df;
    let i0 = (p.nfqso / df).round() as i64;

    let mut ia = (p.nfa.max(100.0) / df) as i64;
    let mut ib = (p.nfb.min(4900.0) / df) as i64;
    if p.max_drift != 0 {
        ia = ((100.0 / df).round() as i64).max(((p.nfqso - p.ntol) / df).round() as i64);
        ib = ((4900.0 / df).round() as i64).min(((p.nfqso + p.ntol) / df).round() as i64);
    }
    if ia >= ib {
        ia = (ib as f32 - p.ntol / df) as i64;
    }
    ia = ia.max(1);
    ib = ib.min(iz);
    let mut out = Ccf22 {
        found: false,
        ipk: 0,
        jpk: 0,
        f0: p.nfqso,
        xdt: 0.0,
        drift: 0.0,
        candidates: Vec::new(),
        ccf2: vec![0.0; iz as usize],
        lags: vec![0; iz as usize],
    };
    if ia > ib {
        return out;
    }

    // `s1avg(i) = sum(s1(i, 1:jz))`
    let mut s1avg = vec![0.0f32; iz as usize];
    for i in ia..=ib {
        s1avg[i as usize - 1] = (1..=jz).map(|j| s1.at(i as usize, j as usize)).sum();
    }
    let mut xdt2 = vec![0.0f32; iz as usize];

    let mut ccfbest = 0.0f32;
    let mut ibest = 0i64;
    let mut lagpk = 0i64;
    let mut lagbest = 0i64;
    let mut idrift_max = 0i64;
    let mut idrift_best = 0i64;
    for i in ia..=ib {
        let mut ccfmax = 0.0f32;
        for lag in t.lag1..=t.lag2 {
            for idrift in -p.max_drift..=p.max_drift {
                let mut ccft = 0.0f32;
                for &pos in Q65_SYNC_POSITIONS.iter() {
                    // Fortran `k = isync(kk)` is 1-based: `pos + 1`, so `k - 43 = pos - 42`
                    let k = pos as i64 + 1;
                    let ii = i + ((idrift * (k - 43)) as f32 / 85.0).round() as i64;
                    if ii < 1 || ii > iz {
                        continue;
                    }
                    let j = NSTEP as i64 * (k - 1) + 1 + lag + t.j0;
                    if j >= 1 && j <= jz {
                        ccft += s1.at(ii as usize, j as usize);
                    }
                }
                ccft -= (22.0 / jz as f32) * s1avg[i as usize - 1];
                if ccft > ccfmax {
                    ccfmax = ccft;
                    lagpk = lag;
                    idrift_max = idrift;
                }
            }
        }
        out.ccf2[i as usize - 1] = ccfmax;
        xdt2[i as usize - 1] = lagpk as f32 * t.dtstep;
        out.lags[i as usize - 1] = lagpk;
        if ccfmax > ccfbest && (i as f32 * df - p.nfqso).abs() <= p.ntol {
            ccfbest = ccfmax;
            ibest = i;
            lagbest = lagpk;
            idrift_best = idrift_max;
        }
    }

    out.found = ibest > 0;
    out.ipk = ibest - i0;
    out.jpk = lagbest;
    out.f0 = p.nfqso + out.ipk as f32 * df;
    out.xdt = out.jpk as f32 * t.dtstep;
    out.drift = df * idrift_best as f32;
    // `ccf2(:ia) = 0; ccf2(ib:) = 0` — both ends inclusive.
    for i in 1..=ia {
        out.ccf2[i as usize - 1] = 0.0;
    }
    for i in ib..=iz {
        out.ccf2[i as usize - 1] = 0.0;
    }

    let window = &out.ccf2[ia as usize - 1..ib as usize];
    let jzz = window.len();
    let ave = percentile(window, 50);
    let rms = percentile(window, 84) - ave;

    // `mode_q65 >= 16 .and. nsps >= 7200 .and. max_drift == 0 .and. jzz > 16`
    if p.mode_q65 >= 16 && p.nsps >= 7200 && p.max_drift == 0 && jzz > 16 {
        ccf_22_wide(s1, &s1avg, p, ia, ib, i0, ave, rms, ccfbest, &mut out);
    }

    if rms <= 0.0 {
        return out;
    }
    // `indexx(ccf2(ia:ib))`, ascending; the 20 highest, tried from the top.
    let mut order: Vec<usize> = (0..jzz).collect();
    order.sort_by(|&a, &b| {
        out.ccf2[ia as usize - 1 + a]
            .partial_cmp(&out.ccf2[ia as usize - 1 + b])
            .unwrap_or(core::cmp::Ordering::Equal)
    });
    let maxcand = p.maxcand.min(20);
    if maxcand == 0 {
        return out;
    }
    for jj in 1..=20i64 {
        let k = jzz as i64 - jj + 1;
        if k < 1 || k > iz {
            continue;
        }
        let i = order[k as usize - 1] as i64 + ia;
        let f = i as f32 * df;
        let i3 = (i - p.mode_q65).max(1);
        let i4 = (i + p.mode_q65).min(iz);
        let biggest = out.ccf2[i3 as usize - 1..i4 as usize]
            .iter()
            .cloned()
            .fold(f32::NEG_INFINITY, f32::max);
        if out.ccf2[i as usize - 1] != biggest {
            continue;
        }
        let snr = (out.ccf2[i as usize - 1] - ave) / rms;
        if snr < 6.0 {
            break;
        }
        out.candidates.push(SyncCandidate {
            snr,
            lag: (xdt2[i as usize - 1] / t.dtstep).round() as i64,
            xdt: xdt2[i as usize - 1],
            freq_hz: f,
        });
        if out.candidates.len() >= maxcand {
            break;
        }
    }
    // "Resort the candidates back into frequency order"
    out.candidates.sort_by(|a, b| {
        a.freq_hz
            .partial_cmp(&b.freq_hz)
            .unwrap_or(core::cmp::Ordering::Equal)
    });
    out
}

/// `q65_ccf_22_wide` (`q65.f90:999-1086`): a ~90 Hz FWHM two-pass boxcar of the 22-symbol correlation, adopted at
/// `nfqso ± ftol` when its normalised peak clearly beats the ordinary one. Changes `ipk`, `jpk`, `f0`, `xdt` only.
#[allow(clippy::too_many_arguments)]
fn ccf_22_wide(
    s1: &S1,
    s1avg: &[f32],
    p: &Ccf22Params,
    ia: i64,
    ib: i64,
    i0: i64,
    ave1: f32,
    rms1: f32,
    ccfbest1: f32,
    out: &mut Ccf22,
) {
    let t = p.timing;
    let nlen = (ib - ia + 1) as usize;
    let hw = (45.0 / t.df).round() as i64;
    if hw < 2 || 2 * hw + 1 >= nlen as i64 {
        return;
    }
    let jz = s1.jz as i64;
    let mut ccfw = vec![-1.0e30f32; nlen];
    let mut lagw = vec![0i64; nlen];
    let mut row = vec![0.0f32; nlen];
    let mut pref = vec![0.0f32; nlen + 1];
    let mut tmp = vec![0.0f32; nlen];
    for lag in t.lag1..=t.lag2 {
        for (r, i) in row.iter_mut().zip(ia..=ib) {
            *r = -(22.0 / jz as f32) * s1avg[i as usize - 1];
        }
        for &pos in Q65_SYNC_POSITIONS.iter() {
            let j = NSTEP as i64 * pos as i64 + 1 + lag + t.j0;
            if j >= 1 && j <= jz {
                for (r, i) in row.iter_mut().zip(ia..=ib) {
                    *r += s1.at(i as usize, j as usize);
                }
            }
        }
        // Two boxcar passes give a triangular (~90 Hz FWHM) frequency filter in O(nlen).
        for _pass in 0..2 {
            pref[0] = 0.0;
            for i in 1..=nlen {
                pref[i] = pref[i - 1] + row[i - 1];
            }
            for i in 1..=nlen as i64 {
                let ilo = (i - hw).max(1);
                let ihi = (i + hw).min(nlen as i64);
                let invw = 1.0 / (ihi - ilo + 1) as f32;
                tmp[i as usize - 1] = (pref[ihi as usize] - pref[ilo as usize - 1]) * invw;
            }
            row.copy_from_slice(&tmp);
        }
        for i in 0..nlen {
            if row[i] > ccfw[i] {
                ccfw[i] = row[i];
                lagw[i] = lag;
            }
        }
    }
    let ave_w = percentile(&ccfw, 50);
    let rms_w = percentile(&ccfw, 84) - ave_w;
    if rms_w > 0.0 {
        let mut ccfbest_w = -1.0e30f32;
        let mut ibest_w = 0i64;
        let mut lagbest_w = 0i64;
        for i in 0..nlen {
            let bin = ia + i as i64;
            if (bin as f32 * t.df - p.nfqso).abs() <= p.ntol && ccfw[i] > ccfbest_w {
                ccfbest_w = ccfw[i];
                ibest_w = bin;
                lagbest_w = lagw[i];
            }
        }
        if ibest_w > 0 {
            let z1 = if rms1 > 0.0 {
                (ccfbest1 - ave1) / rms1
            } else {
                0.0
            };
            let z2 = (ccfbest_w - ave_w) / rms_w;
            if z2 > z1 + 0.5 {
                out.ipk = ibest_w - i0;
                out.jpk = lagbest_w;
                out.f0 = p.nfqso + out.ipk as f32 * t.df;
                out.xdt = out.jpk as f32 * t.dtstep;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::q65::symspec::symspec;
    use crate::q65::{Q65a30, synthesize_standard};

    const FS: u32 = 12_000;

    fn params(nfqso: f32, ntol: f32, max_drift: i64) -> Ccf22Params {
        let nsps = 3600;
        Ccf22Params {
            timing: Timing::new(nsps, FS, 1.0),
            nfa: 200.0,
            nfb: 3000.0,
            nfqso,
            ntol,
            max_drift,
            mode_q65: 1,
            nsps,
            maxcand: 20,
        }
    }

    /// A clean Q65-30A frame at 1500 Hz, 0.5 s into the slot: the best point near the Rx frequency is that
    /// carrier, and the candidate list holds it. Fails if the sync reads the wrong columns or sync symbols (the best
    /// point lands off 1500 Hz or the lag off the 0.5 s start).
    #[test]
    fn a_clean_frame_syncs_at_its_carrier_and_start() {
        let sig = synthesize_standard("K1ABC", "JA1ABC", "-15", FS, 1500.0, 1.0).unwrap();
        let mut a = vec![0f32; 30 * FS as usize];
        a[FS as usize / 2..FS as usize / 2 + sig.len()].copy_from_slice(&sig);
        let (s1, _) = symspec::<Q65a30>(&a, FS, 0);
        let o = ccf_22(&s1, &params(1500.0, 10.0, 0));
        assert!((o.f0 - 1500.0).abs() < 3.4, "f0 {}", o.f0);
        // `xdt` is the lag step of the start against `j0 = 0.5 s`
        assert!(o.xdt.abs() < 0.1, "xdt {}", o.xdt);
        assert!(
            o.candidates
                .iter()
                .any(|c| (c.freq_hz - 1500.0).abs() < 3.4 && c.snr >= 6.0),
            "{:?}",
            o.candidates
        );
        assert!(
            o.candidates
                .windows(2)
                .all(|w| w[0].freq_hz <= w[1].freq_hz)
        );
    }

    /// With a drift search the window narrows to `nfqso ± ntol`: nothing outside it is a candidate. Fails if the
    /// `max_drift != 0` branch of the window is skipped.
    #[test]
    fn a_drift_search_looks_only_at_the_rx_window() {
        let sig = synthesize_standard("K1ABC", "JA1ABC", "-15", FS, 1500.0, 1.0).unwrap();
        let mut a = vec![0f32; 30 * FS as usize];
        a[FS as usize / 2..FS as usize / 2 + sig.len()].copy_from_slice(&sig);
        let (s1, _) = symspec::<Q65a30>(&a, FS, 0);
        let o = ccf_22(&s1, &params(1500.0, 10.0, 5));
        assert!(
            o.candidates
                .iter()
                .all(|c| (c.freq_hz - 1500.0).abs() <= 10.0 + 3.4)
        );
        assert!(
            o.ccf2[..400].iter().all(|&v| v == 0.0),
            "outside the window the curve is zero"
        );
    }

    /// No signal: the best point may sit anywhere in `ftol`, but the curve is finite and the list obeys the
    /// SNR >= 6 rule.
    #[test]
    fn noise_gives_a_finite_curve_and_only_snr_six_candidates() {
        let mut x = 12345u32;
        let a: Vec<f32> = (0..30 * FS as usize)
            .map(|_| {
                x = x.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                (x >> 8) as f32 / (1u32 << 23) as f32 - 1.0
            })
            .collect();
        let (s1, _) = symspec::<Q65a30>(&a, FS, 0);
        let o = ccf_22(&s1, &params(1500.0, 10.0, 0));
        assert!(o.ccf2.iter().all(|v| v.is_finite()));
        assert!(o.candidates.iter().all(|c| c.snr >= 6.0));
        assert!(o.candidates.len() <= 20);
    }
}
