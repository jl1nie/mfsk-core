// SPDX-License-Identifier: GPL-3.0-only
//! WSJT-X's **q3** decode: full-AP list decoding at the Rx frequency,
//! synchronised on all 85 symbols of each candidate message — a port of
//! `q65_dec0`'s list branch in `lib/qra/q65/q65.f90` (v3.2.0-rc1):
//!
//! - `q65_symspec`: symbol spectra `s1` at `NSTEP = 8` steps per symbol,
//!   every other step computed and the rest interpolated, each smoothed
//!   `nsmo = int(0.5 * mode_q65²)` times (`smo121`, none below 2).
//! - `q65_ccf_85`: for every codeword, the 2-D correlation of its 85 tones
//!   (sync included) against `s1` over `nfqso ± ia2` bins and
//!   `lag1..=lag2`; the best over `nfqso ± ntol` names the frequency, the
//!   lag and the message, and `better` is its lead over the runner-up.
//! - `q65_dec_q3` when `better >= 1.10` (or `mode_q65 >= 8`):
//!   `q65_s1_to_s3` + `q65_bzap` at that alignment, then `q65_dec1` for each
//!   `b90` in `ibwa..=ibwb`: Lorentzian fast-fading intrinsics and
//!   `q65_dec_fullaplist`, accepted when `plog > PLOG_MIN` and the message
//!   is not all zeros.
//!
//! Upstream runs this before anything else whenever it has a codeword
//! list (`ncw > 0`), and only around the Rx frequency.

use alloc::vec;
use alloc::vec::Vec;
#[cfg(not(feature = "std"))]
#[allow(unused_imports)]
// needed with no std in the graph; a dep linking std makes f32's own methods shadow it
use num_traits::Float;

use crate::engine::dsp::symbol_fft::SymbolFft;
use crate::engine::{DecodeContext, FrameLayout, ModulationParams};
use crate::fec::qra::{
    FadingModel, Q65_GUARD_BINS, Q65Codec, intrinsics_fast_fading, wide_row_len,
};
use crate::fec::qra15_65_64::QRA15_65_64_IRR_E23;

use super::rx::{
    Energies, PLOG_MIN, Q65Result, SnrAudio, default_es_no_metric, finish, ibwa_for_submode,
    likelihood_width, submode_index_from_params,
};
use super::sync_pattern::Q65_SYNC_POSITIONS;

/// `NSTEP`: time bins per symbol in `s1`.
const NSTEP: usize = 8;
/// `NBZAP` (`q65_bzap`).
const NBZAP: usize = 15;

/// Where and how widely to look — `q65_dec0`'s `nfqso`, `ntol` and the
/// window `lag1..=lag2` around the nominal start.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Q3Params {
    /// `nfqso`, the Rx frequency (tone 0), Hz.
    pub(crate) rx_freq_hz: f32,
    /// `ntol`, Hz.
    pub(crate) ftol_hz: f32,
    /// The slot's first sample in `audio` (`iwave(0)`); may be negative
    /// when the buffer starts after it, and the missing samples read as 0.
    pub(crate) slot_start: i64,
    /// `lag2` in seconds: 1.0, or the EME delay's 5.5 / 4.0.
    pub(crate) late_sec: f32,
    /// The "w3sz" stage 5 (`q65.f90:211-250`): the drift `q65_ccf_22`
    /// found near the Rx frequency, in Hz, taken out of `s1` before the
    /// 85-symbol sync. 0 for the ordinary q3 decode.
    pub(crate) drift_hz: f32,
}

/// `q65_symspec`'s `s1(iz, jz)`, stored `s1[(j - 1) * iz + (i - 1)]` for
/// Fortran's 1-based `(i, j)`; bin `i` is FFT bin `i`.
#[derive(Clone)]
struct S1 {
    iz: usize,
    jz: usize,
    data: Vec<f32>,
}

impl S1 {
    #[inline]
    fn at(&self, i: usize, j: usize) -> f32 {
        self.data[(j - 1) * self.iz + (i - 1)]
    }
}

/// `smo121`, as `ft8::list_decode` has it.
pub(super) fn smo121(x: &mut [f32]) {
    if x.len() < 3 {
        return;
    }
    let mut x0 = x[0];
    for i in 1..x.len() - 1 {
        let x1 = x[i];
        x[i] = 0.5 * x[i] + 0.25 * (x0 + x[i + 1]);
        x0 = x1;
    }
}

/// `q65_symspec` over the slot starting at `slot_start`: the smoothed `s1`, and, when `nsmo >= 8` (sub-modes C, D, E),
/// `raw_prepared` too, the same spectra before the `smo121` passes (v3.3.0-beta13 `852a9ce79`), which the q3 decode tries first.
fn symspec<P: ModulationParams + FrameLayout>(
    audio: &[f32],
    sample_rate: u32,
    slot_start: i64,
) -> (S1, Option<S1>) {
    let nsps = (sample_rate as f32 * P::SYMBOL_DT).round() as usize;
    let istep = nsps / NSTEP;
    let df = sample_rate as f32 / nsps as f32;
    let mode_q65 = 1usize << submode_index_from_params::<P>();
    let iz = (5000.0 / df) as usize;
    // v3.3.0-beta1 (`e0f89795d`, "cover complete input in symbol spectra"):
    // `jz=(ntrperiod*12000-nsps)/istep + 1`, one column per complete symbol FFT
    // window in the period. rc1 had `jz=(txt+1)*12000/istep` (`txt+2` for
    // nsps>=6912) with `txt=85*nsps/12000`, which for 60A is ~693 columns
    // against 743 now and stopped short of the end of the period.
    let period_samples = (P::T_SLOT_S * sample_rate as f32).round() as usize;
    let jz = (period_samples - nsps) / istep + 1;
    // `nsmo=int(0.5*mode_q65*mode_q65); if(nsmo.lt.1) nsmo=1`, then
    // `if(nsmo.le.1) nsmo=0` inside the loop.
    let mut nsmo = (0.5 * (mode_q65 * mode_q65) as f32) as usize;
    if nsmo <= 1 {
        nsmo = 0;
    }
    let mut data = vec![0.0f32; iz * jz];
    let mut raw = (nsmo >= 8).then(|| vec![0.0f32; iz * jz]);
    let mut fft = SymbolFft::new(nsps);
    let mut j = 1;
    while j <= jz {
        let i1 = slot_start + ((j - 1) * istep) as i64;
        let spec = fft.with_input(|b| {
            for (k, slot) in b.iter_mut().enumerate() {
                let n = i1 + k as i64;
                let x = if n >= 0 && (n as usize) < audio.len() {
                    audio[n as usize]
                } else {
                    0.0
                };
                *slot = num_complex::Complex32::new(x, 0.0);
            }
        });
        let row = &mut data[(j - 1) * iz..j * iz];
        for (i, v) in row.iter_mut().enumerate() {
            *v = spec[i + 1].norm_sqr();
        }
        if let Some(raw) = raw.as_mut() {
            raw[(j - 1) * iz..j * iz].copy_from_slice(row);
            if j >= 3 {
                for i in 0..iz {
                    raw[(j - 2) * iz + i] = 0.5 * (raw[(j - 3) * iz + i] + raw[(j - 1) * iz + i]);
                }
            }
        }
        // `nsmo >= 32` is `nsmo / 2` rounds of two alternating-buffer passes upstream (beta13): the same Jacobi
        // update with the end bins held, so `nsmo` x `smo121` (test `the_vectorised_smoothing_is_smo121_nsmo_times`).
        for _ in 0..nsmo {
            smo121(row);
        }
        if j >= 3 {
            for i in 0..iz {
                data[(j - 2) * iz + i] = 0.5 * (data[(j - 3) * iz + i] + data[(j - 1) * iz + i]);
            }
        }
        j += 2;
    }
    (S1 { iz, jz, data }, raw.map(|data| S1 { iz, jz, data }))
}

/// `q65_ccf_85`'s choice: `(ipk, jpk, imsg_best, better)`.
struct Ccf85 {
    ipk: i64,
    jpk: i64,
    better: f32,
}

#[allow(clippy::too_many_arguments)]
fn ccf_85(
    s1: &S1,
    codewords: &[[i32; 63]],
    i0: i64,
    ia: i64,
    ia2: i64,
    iia: i64,
    lag1: i64,
    lag2: i64,
    j0: i64,
    mode_q65: i64,
) -> Option<Ccf85> {
    let nlag = (lag2 - lag1 + 1).max(0) as usize;
    let ni = (2 * ia2 + 1) as usize;
    let mut ccf = vec![0.0f32; ni * nlag];
    let mut ccf_best = 0.0f32;
    let mut best_at: Option<(i64, i64, usize)> = None;
    let mut best = vec![0.0f32; codewords.len()];
    let mut itone = [0i64; 85];
    for (imsg, cw) in codewords.iter().enumerate() {
        let mut sync = Q65_SYNC_POSITIONS.iter().peekable();
        let mut k = 0;
        for (jsym, t) in itone.iter_mut().enumerate() {
            if sync.peek().is_some_and(|&&p| p as usize == jsym) {
                sync.next();
                *t = 0;
            } else {
                *t = cw[k] as i64 + 1;
                k += 1;
            }
        }
        ccf.iter_mut().for_each(|v| *v = 0.0);
        for (il, lag) in (lag1..=lag2).enumerate() {
            for (k, &t) in itone.iter().enumerate() {
                let j = j0 + (NSTEP as i64) * k as i64 + 1 + lag;
                if j < 1 || j > s1.jz as i64 {
                    continue;
                }
                for i in -ia2..=ia2 {
                    let ii = i0 + mode_q65 * t + i;
                    if ii >= iia && ii <= s1.iz as i64 && ii >= 1 {
                        ccf[il * ni + (i + ia2) as usize] += s1.at(ii as usize, j as usize);
                    }
                }
            }
        }
        // `maxval(ccf(-ia:ia,:))` and its `maxloc`: first in column order.
        let mut ccfmax = 0.0f32;
        let mut loc: Option<(i64, i64)> = None;
        for (il, lag) in (lag1..=lag2).enumerate() {
            for i in -ia..=ia {
                let v = ccf[il * ni + (i + ia2) as usize];
                if loc.is_none() || v > ccfmax {
                    ccfmax = v;
                    loc = Some((i, lag));
                }
            }
        }
        if ccfmax > ccf_best
            && let Some((i, lag)) = loc
        {
            ccf_best = ccfmax;
            best_at = Some((i, lag, imsg));
        }
        best[imsg] = ccfmax;
    }
    let (ipk, jpk, imsg_best) = best_at?;
    best[imsg_best] = 0.0;
    let runner_up = best.iter().cloned().fold(0.0f32, f32::max);
    // v3.3.0-beta1: `if(maxval(best)>0.) better=ccf_best/maxval(best)`, else 0. rc1 divided
    // unguarded, so a list with one codeword (or none that scored) got `inf` and passed the
    // `better >= 1.10` test; now it reads 0 and does not.
    let better = if runner_up > 0.0 {
        ccf_best / runner_up
    } else {
        0.0
    };
    Some(Ccf85 { ipk, jpk, better })
}

/// `q65_bzap`: a bin that holds the peak of more than NBZAP symbols
/// is a birdie; flatten it to 1.0. `s3` is 63 rows of `ll` bins.
pub(super) fn bzap(s3: &mut [f32], ll: usize) {
    let mut hist = vec![0usize; ll];
    for n in 0..63 {
        let row = &s3[n * ll..(n + 1) * ll];
        let mut pk = 0;
        for (b, &v) in row.iter().enumerate() {
            if v > row[pk] {
                pk = b;
            }
        }
        hist[pk] += 1;
    }
    if hist.iter().any(|&h| h > NBZAP) {
        for (b, &h) in hist.iter().enumerate() {
            if h > NBZAP {
                for n in 0..63 {
                    s3[n * ll + b] = 1.0;
                }
            }
        }
    }
}

/// `q65_s1_to_s3` then `q65_bzap`: the 63 data symbols' `LL = 64 * mode_q65 + 2 * Q65_GUARD_BINS` bins from
/// `i1 = i0 + ipk - Q65_GUARD_BINS + mode_q65`, laid out as the wide energies the
/// fast-fading intrinsics read. Where the window runs off the spectrum (v3.3.0-beta13 `d91be9f8e`) the part that
/// fits is copied and the rest takes that row's mean over the part that fits.
fn s1_to_s3(s1: &S1, i0: i64, ipk: i64, jpk: i64, j0: i64, mode_q65: i64) -> Vec<f32> {
    let mut s3 = copy_s1_to_s3(s1, i0, ipk, jpk, j0, mode_q65);
    bzap(&mut s3, wide_row_len(64, mode_q65 as usize));
    s3
}

/// [`s1_to_s3`] before `q65_bzap`.
fn copy_s1_to_s3(s1: &S1, i0: i64, ipk: i64, jpk: i64, j0: i64, mode_q65: i64) -> Vec<f32> {
    let ll = wide_row_len(64, mode_q65 as usize);
    let mut s3 = vec![0.0f32; ll * 63];
    let i1 = i0 + ipk - Q65_GUARD_BINS as i64 + mode_q65;
    let i2 = i1 + ll as i64 - 1;
    let ia = i1.max(1);
    let ib = i2.min(s1.iz as i64);
    if ia <= ib {
        // the copied span's offsets in a row (0-based, `ka = Fortran ka + GUARD`)
        let ka = (ia - i1) as usize;
        let kb = (ib - i1) as usize;
        let clipped = ia > i1 || ib < i2;
        let mut j = j0 + jpk - 7;
        let mut n = 0usize;
        let mut sync = Q65_SYNC_POSITIONS.iter().peekable();
        for k in 0..85u32 {
            j += NSTEP as i64;
            if sync.peek().is_some_and(|&&p| p == k) {
                sync.next();
                continue;
            }
            if j >= 1 && j <= s1.jz as i64 {
                let row = &mut s3[n * ll..(n + 1) * ll];
                for (b, v) in row[ka..=kb].iter_mut().enumerate() {
                    *v = s1.at(ia as usize + b, j as usize);
                }
                if clipped {
                    let sbase = row[ka..=kb].iter().sum::<f32>() / (kb - ka + 1) as f32;
                    row[..ka].fill(sbase);
                    row[kb + 1..].fill(sbase);
                }
            }
            n += 1;
        }
    }
    s3
}

/// The q3 decode at `params.rx_freq_hz`. `None` when the 85-symbol sync
/// does not single out a message, or no `b90` gets a list decode over
/// the thresholds.
pub(crate) fn decode_q3_for<P: ModulationParams + FrameLayout>(
    audio: &[f32],
    sample_rate: u32,
    params: Q3Params,
    codewords: &[[i32; 63]],
    ctx: &DecodeContext,
) -> Option<Q65Result> {
    if codewords.is_empty() {
        return None;
    }
    let (s1, raw) = symspec::<P>(audio, sample_rate, params.slot_start);
    decode_q3_on_s1::<P>(s1, raw, audio, sample_rate, params, codewords, ctx)
}

/// The running `s1a` of `q65_symspec` (`q65.f90:300-304`), one per
/// sequence parity: [`Self::push`] each period's spectra, then
/// [`decode_q3_averaged`] runs `iavg=1`'s q3 on the average.
pub(crate) struct AveragedSpectra {
    s1a: Option<S1>,
    navg: usize,
}

impl AveragedSpectra {
    pub(crate) fn new() -> Self {
        Self { s1a: None, navg: 0 }
    }

    /// `navg=navg+1; ntc=min(navg,4); u=1.0/ntc; s1a=u*s1+(1.0-u)*s1a`.
    /// The first period is `s1a` outright (`u = 1`).
    pub(crate) fn push<P: ModulationParams + FrameLayout>(
        &mut self,
        audio: &[f32],
        sample_rate: u32,
        slot_start: i64,
    ) {
        // `iavg >= 1` runs q3 on the smoothed average only (`q65.f90:464`: `iavg.eq.0`).
        let (s1, _raw) = symspec::<P>(audio, sample_rate, slot_start);
        self.navg += 1;
        let u = 1.0 / self.navg.min(4) as f32;
        match self.s1a.as_mut() {
            Some(a) if a.data.len() == s1.data.len() => {
                for (a, n) in a.data.iter_mut().zip(&s1.data) {
                    *a = u * n + (1.0 - u) * *a;
                }
            }
            _ => self.s1a = Some(s1),
        }
    }
}

/// `q65_dec0` with `iavg=1` (`q65.f90:148-154`): the q3 decode on the
/// averaged spectra. Upstream runs it when `navg(iseq) >= 2`
/// (`q65_decode.f90:259-263`); `None` before that.
pub(crate) fn decode_q3_averaged<P: ModulationParams + FrameLayout>(
    avg: &AveragedSpectra,
    last_audio: &[f32],
    sample_rate: u32,
    params: Q3Params,
    codewords: &[[i32; 63]],
    ctx: &DecodeContext,
) -> Option<Q65Result> {
    if codewords.is_empty() || avg.navg < 2 {
        return None;
    }
    let s1 = avg.s1a.as_ref()?.clone();
    decode_q3_on_s1::<P>(s1, None, last_audio, sample_rate, params, codewords, ctx)
}

/// `raw` is `q65_work%raw_prepared` (C, D, E at `iavg = 0`): q3 is tried on it first and, failing, on `s1`
/// (`q65.f90:464-478`; unsmoothed templates avoid smoothing twice, the smoothed spectra help mid-spread signals near q3's
/// low-SNR `plog` threshold). The drift stage works on the smoothed `s1w` only, as upstream.
#[allow(clippy::too_many_arguments)]
fn decode_q3_on_s1<P: ModulationParams>(
    mut s1: S1,
    raw: Option<S1>,
    audio: &[f32],
    sample_rate: u32,
    params: Q3Params,
    codewords: &[[i32; 63]],
    ctx: &DecodeContext,
) -> Option<Q65Result> {
    let nsps = (sample_rate as f32 * P::SYMBOL_DT).round() as usize;
    let submode = submode_index_from_params::<P>();
    let mode_q65 = 1i64 << submode;
    let df = sample_rate as f32 / nsps as f32;
    let dtstep = nsps as f32 / (NSTEP as f32 * sample_rate as f32);
    // `lag1=-1.0/dtstep`, `lag2=<late>/dtstep + 0.9999`, integer assignment.
    let lag1 = (-1.0 / dtstep) as i64;
    let lag2 = (params.late_sec / dtstep + 0.9999) as i64;
    let j0 = if nsps >= 7200 {
        (1.0 / dtstep) as i64
    } else {
        (0.5 / dtstep) as i64
    };
    let ia = (params.ftol_hz / df) as i64;
    let ia2 = ia.max(10 * mode_q65).max((100.0 / df).round() as i64);
    let iia = (200.0 / df) as i64;
    let i0 = (params.rx_freq_hz / df).round() as i64;

    let raw = if params.drift_hz == 0.0 { raw } else { None };
    if params.drift_hz != 0.0 {
        // `s1w(w3f,w3t)=s1(mm,w3t)`, `mm=w3f+nint(drift*w3t/(85*NSTEP*df))`, where
        // `mm` is in range; `s1w=s1` elsewhere.
        let src = s1.data.clone();
        let (iz, jz) = (s1.iz, s1.jz);
        for w3t in 1..=jz {
            let off = (params.drift_hz * w3t as f32 / ((85 * NSTEP) as f32 * df)).round() as i64;
            for w3f in 1..=iz {
                let mm = w3f as i64 + off;
                if mm >= 1 && mm <= iz as i64 {
                    s1.data[(w3t - 1) * iz + (w3f - 1)] = src[(w3t - 1) * iz + (mm as usize - 1)];
                }
            }
        }
    }
    let c = ccf_85(&s1, codewords, i0, ia, ia2, iia, lag1, lag2, j0, mode_q65)?;
    if !(c.better >= 1.10 || mode_q65 >= 8) {
        return None;
    }
    let baud = 1.0 / P::SYMBOL_DT;
    let ibwa = ibwa_for_submode(submode);
    let ibwb = (ibwa + 6).min(15);
    let codec = Q65Codec::new(&QRA15_65_64_IRR_E23);
    let mut intrinsics = vec![0.0f32; 64 * 63];
    let es_no = default_es_no_metric();
    // `q65_dec_q3` on one source of spectra.
    let mut attempt = |src: &S1| -> Option<Q65Result> {
        let s3 = s1_to_s3(src, i0, c.ipk, c.jpk, j0, mode_q65);
        for ibw in ibwa..=ibwb {
            let b90_ts = likelihood_width(submode, ibw) / baud;
            let state = intrinsics_fast_fading(
                &QRA15_65_64_IRR_E23,
                &mut intrinsics,
                &s3,
                submode,
                b90_ts,
                FadingModel::Lorentzian,
                es_no,
            );
            if state.noise_var.is_nan() || state.noise_var <= 0.0 {
                continue;
            }
            let Some((idx, info, plog)) =
                codec.decode_with_codeword_list_llh(&intrinsics, codewords)
            else {
                continue;
            };
            // `if(sum(dat4).le.0) irc=-2`; `if(irc.ge.0 .and. plog.gt.PLOG_MIN)`.
            if info.iter().sum::<i32>() <= 0 || plog <= PLOG_MIN {
                continue;
            }
            // `f0=nfqso+ipk*df`, `xdt=jpk*dtstep` from the nominal start.
            let f0 = params.rx_freq_hz + c.ipk as f32 * df;
            let start = params.slot_start + (j0 + c.jpk) * (nsps / NSTEP) as i64;
            let start_sample = start.max(0) as usize;
            return finish::<P>(
                &info,
                &codewords[idx],
                0,
                Energies::Wide(&s3),
                SnrAudio::Slot(audio),
                sample_rate,
                start_sample,
                f0,
                ctx,
            )
            .map(|mut r| {
                r.ap = true;
                r
            });
        }
        None
    };
    raw.as_ref().and_then(&mut attempt).or_else(|| attempt(&s1))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn smo121_matches_the_fortran() {
        let mut x = [1.0, 4.0, 2.0, 8.0];
        smo121(&mut x);
        assert_eq!(x, [1.0, 2.75, 4.0, 8.0]);
    }

    /// beta13's `nsmo >= 32` loop (`q65_symspec`): `nsmo / 2` rounds of two passes through alternating buffers, the end
    /// bins held. It is `nsmo` x `smo121`, which is what `symspec` runs for every `nsmo`.
    #[test]
    fn the_vectorised_smoothing_is_smo121_nsmo_times() {
        let mut x = 12345u32;
        let row: Vec<f32> = (0..300)
            .map(|_| {
                x = x.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                (x >> 8) as f32 / (1u32 << 24) as f32
            })
            .collect();
        for nsmo in [32usize, 128] {
            let mut want = row.clone();
            for _ in 0..nsmo {
                smo121(&mut want);
            }
            let n = row.len();
            let mut s1 = row.clone();
            let mut smoothed = vec![0.0f32; n];
            for _ in 0..nsmo / 2 {
                smoothed[0] = s1[0];
                smoothed[n - 1] = s1[n - 1];
                for i in 1..n - 1 {
                    smoothed[i] = 0.5 * s1[i] + 0.25 * (s1[i - 1] + s1[i + 1]);
                }
                for i in 1..n - 1 {
                    s1[i] = 0.5 * smoothed[i] + 0.25 * (smoothed[i - 1] + smoothed[i + 1]);
                }
            }
            let worst = want
                .iter()
                .zip(&s1)
                .map(|(a, b)| (a - b).abs())
                .fold(0.0f32, f32::max);
            assert!(worst < 1e-5, "nsmo {nsmo}: {worst}");
        }
    }

    /// `raw_prepared` exists for `nsmo >= 8` only (C, D, E), and differs from the smoothed `s1` there.
    #[test]
    fn the_raw_spectra_are_kept_for_c_d_e_only() {
        use crate::q65::{Q65a30, Q65b60, Q65c60};
        let mut x = 99u32;
        let audio: Vec<f32> = (0..720_000)
            .map(|_| {
                x = x.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                (x >> 8) as f32 / (1u32 << 24) as f32 - 0.5
            })
            .collect();
        let (_, raw_a) = symspec::<Q65a30>(&audio[..360_000], 12_000, 0);
        let (_, raw_b) = symspec::<Q65b60>(&audio, 12_000, 0);
        let (s1_c, raw_c) = symspec::<Q65c60>(&audio, 12_000, 0);
        assert!(raw_a.is_none() && raw_b.is_none());
        let raw_c = raw_c.expect("Q65-60C has nsmo = 8");
        assert_eq!((raw_c.iz, raw_c.jz), (s1_c.iz, s1_c.jz));
        assert_ne!(raw_c.data, s1_c.data);
        // smoothing preserves the mean of a row to the end bins: the raw row's sum is within a few percent of it
        let sum = |d: &[f32]| d[..s1_c.iz].iter().sum::<f32>();
        assert!((sum(&raw_c.data) / sum(&s1_c.data) - 1.0).abs() < 0.02);
    }

    /// A window that runs off the spectrum copies what fits and fills the rest of each row with that row's mean
    /// (`q65_s1_to_s3`, beta13); one that fits is copied whole.
    #[test]
    fn s1_to_s3_fills_what_runs_off_the_spectrum_with_the_row_mean() {
        let (iz, jz) = (100usize, 800usize);
        let data: Vec<f32> = (0..iz * jz)
            .map(|k| 1.0 + ((k % iz) * 7 + (k / iz) * 3 % 5) as f32)
            .collect();
        let s1 = S1 { iz, jz, data };
        let ll = wide_row_len(64, 1); // 320
        // `i1 = 50 + 0 - 128 + 1 = -77`: 78 bins below the spectrum, 100 inside, 142 above
        let s3 = copy_s1_to_s3(&s1, 50, 0, 0, 0, 1);
        let (ka, kb) = (78usize, 177usize);
        let mut checked = 0;
        for n in 0..63 {
            let row = &s3[n * ll..(n + 1) * ll];
            if row.iter().all(|&v| v == 0.0) {
                continue; // a column outside `s1`
            }
            let mean = row[ka..=kb].iter().sum::<f32>() / 100.0;
            assert!(row[..ka].iter().all(|&v| v == mean), "row {n}: below");
            assert!(row[kb + 1..].iter().all(|&v| v == mean), "row {n}: above");
            checked += 1;
        }
        assert!(checked > 40, "{checked}");
        // inside: `i1 = 60 + 0 - 127 = -67` is still off; put the window inside a wide spectrum
        let wide = S1 {
            iz: 600,
            jz,
            data: vec![2.0; 600 * jz],
        };
        let s3 = copy_s1_to_s3(&wide, 300, 0, 0, 0, 1);
        assert!(
            s3.chunks_exact(ll)
                .all(|r| r.iter().all(|&v| v == 2.0 || v == 0.0))
        );
    }
}
