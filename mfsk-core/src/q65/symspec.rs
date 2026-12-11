// SPDX-License-Identifier: GPL-3.0-only
//! The symbol spectra every `q65_dec0` stage reads, one place for them: ported from `lib/qra/q65/q65.f90`
//! (WSJT-X v3.3.0-beta13) `q65_symspec` (597-677), `q65_s1_to_s3` (1152-1188) and `q65_bzap` (1240-1267), with
//! `smo121` (`lib/smo121.f90`). Moved out of `q3.rs` so the sync (`q65_ccf_22`), the q3 decode and the q012 / loops
//! decodes share one `s1` instead of each building its own.

use alloc::vec;
use alloc::vec::Vec;
#[cfg(not(feature = "std"))]
#[allow(unused_imports)]
// needed with no std in the graph; a dep linking std makes f32's own methods shadow it
use num_traits::Float;

use crate::engine::dsp::symbol_fft::SymbolFft;
use crate::engine::{FrameLayout, ModulationParams};
use crate::fec::qra::{Q65_GUARD_BINS, wide_row_len};

use super::rx::submode_index_from_params;
use super::sync_pattern::Q65_SYNC_POSITIONS;

/// `NSTEP`: time bins per symbol in `s1`.
pub(crate) const NSTEP: usize = 8;
/// `NBZAP` (`q65_bzap`).
const NBZAP: usize = 15;

/// `q65_symspec`'s `s1(iz, jz)`, stored `s1[(j - 1) * iz + (i - 1)]` for
/// Fortran's 1-based `(i, j)`; bin `i` is FFT bin `i`.
#[derive(Clone)]
pub(crate) struct S1 {
    pub(crate) iz: usize,
    pub(crate) jz: usize,
    pub(crate) data: Vec<f32>,
}

impl S1 {
    #[inline]
    pub(crate) fn at(&self, i: usize, j: usize) -> f32 {
        self.data[(j - 1) * self.iz + (i - 1)]
    }
}

/// `smo121`, as `ft8::list_decode` has it.
pub(crate) fn smo121(x: &mut [f32]) {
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
pub(crate) fn symspec<P: ModulationParams + FrameLayout>(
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

/// `q65_bzap`: a bin that holds the peak of more than NBZAP symbols
/// is a birdie; flatten it to 1.0. `s3` is 63 rows of `ll` bins.
pub(crate) fn bzap(s3: &mut [f32], ll: usize) {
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
pub(crate) fn s1_to_s3(s1: &S1, i0: i64, ipk: i64, jpk: i64, j0: i64, mode_q65: i64) -> Vec<f32> {
    let mut s3 = copy_s1_to_s3(s1, i0, ipk, jpk, j0, mode_q65);
    bzap(&mut s3, wide_row_len(64, mode_q65 as usize));
    s3
}

/// [`s1_to_s3`] before `q65_bzap`.
pub(crate) fn copy_s1_to_s3(
    s1: &S1,
    i0: i64,
    ipk: i64,
    jpk: i64,
    j0: i64,
    mode_q65: i64,
) -> Vec<f32> {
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
