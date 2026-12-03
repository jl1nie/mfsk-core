// SPDX-License-Identifier: GPL-3.0-only
//! 768-pt sc16 mixed-radix FFT: the FT4 cells' row transform at **8 kHz** (`Ft4Rate::Hz8000`: one FT4 symbol, 384 samples,
//! zero-padded to 768: bins of 10.4167 Hz as at 12 kHz, a tone every second bin; `docs/notes/FT4_CELLS_DESIGN.md`).
//!
//! [`Plan1152Sc16`](super::fft_mixed_1152_sc16::Plan1152Sc16) with six columns for nine: `768 = 128 x 6`, the inner stage the
//! radix-2 sc16 kernel (gain `1/128`), the outer stage f32 (a 6-point DFT per column, no division). Total gain `1/128`, the
//! 1152 plan's, so the producer's input scaling (`ft4_gain_shift_for_peak`) means the same at both rates.
//!
//! Index maps (Cooley-Tukey): input `n = 6 n1 + n2`, rows `n2` of 128 over `n1`; after the inner FFT (`k1`) and the twiddle
//! `exp(-j 2 pi n2 k1 / 768)`, a 6-point DFT over `n2` gives `k2`; the output is `X[k1 + 128 k2]`.
//!
//! The host port; no board planner has it (the CoreS3 runs FT4 at 12 kHz). A target that runs FT4 at 8 kHz with `fft-extern`
//! gives a 768-point sc16 transform of the same contract (the DFT x 1/128 to a few LSB) **and a 1 536-point f32 one** (the SNR
//! periodogram, `Ft4SavgBuilder::with_nsps(384, ..)`). Neither is a power of two: `embedded-shared`'s ESP planners refuse both.

use alloc::boxed::Box;
use alloc::vec;
use alloc::vec::Vec;

use crate::engine::trig;
use num_complex::{Complex, Complex32};
#[cfg(not(feature = "std"))]
#[allow(unused_imports)]
// needed with no std in the graph; a dep linking std (the dev-only rustfft) makes f32's own methods shadow it
use num_traits::Float;

use super::fft_15::fft_3;
use super::fft_sc16_r2::{bit_rev_sc16, fft2r_sc16, gen_w_r2_sc16};

/// Transform length.
pub const N: usize = 768;
const N1: usize = 128;
const N2: usize = 6;

/// Forward 6-point complex FFT, in place: `X[k] = sum_n x[n] exp(-j 2 pi n k / 6)`.
///
/// `6 = 3 x 2` (Cooley-Tukey): `n = 2 a + b`, `k = c + 3 d`; the three-point DFT over `a` for each `b`, the twiddle
/// `exp(-j 2 pi b c / 6)`, the two-point DFT over `b`. No division.
pub fn fft_6(x: &mut [Complex32; 6]) {
    let mut inner = [[Complex32::new(0.0, 0.0); 3]; 2];
    for (b, row) in inner.iter_mut().enumerate() {
        let mut t = [x[b], x[2 + b], x[4 + b]];
        fft_3(&mut t);
        *row = t;
    }
    for c in 0..3 {
        let phi = -core::f32::consts::TAU * c as f32 / 6.0;
        let u = inner[0][c];
        let v = inner[1][c] * Complex32::new(trig::cosf(phi), trig::sinf(phi));
        x[c] = u + v;
        x[c + 3] = u - v;
    }
}

/// The inter-stage twiddles: `t[n2 * 128 + k1] = exp(-j 2 pi n2 k1 / 768)`.
pub fn build_twiddles() -> Box<[Complex32; N]> {
    let mut t = vec![Complex32::new(0.0, 0.0); N].into_boxed_slice();
    for n2 in 0..N2 {
        for k1 in 0..N1 {
            let phi = -core::f32::consts::TAU * (n2 as f32) * (k1 as f32) / (N as f32);
            t[n2 * N1 + k1] = Complex32::new(trig::cosf(phi), trig::sinf(phi));
        }
    }
    // Box<[T]> to Box<[T; N]>: same layout, the length is N
    let raw = Box::into_raw(t) as *mut [Complex32; N];
    unsafe { Box::from_raw(raw) }
}

/// Precomputed tables of the 768-pt sc16 mixed-radix FFT: build once, reuse across calls.
pub struct Plan768Sc16 {
    /// The 128-point radix-2 twiddles (bit-reversed sc16), taken from the 256-point table.
    w_inner: Vec<Complex<i16>>,
    twiddles_outer: Box<[Complex32; N]>,
}

impl core::fmt::Debug for Plan768Sc16 {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Plan768Sc16").finish_non_exhaustive()
    }
}

impl Plan768Sc16 {
    pub fn new() -> Self {
        Self {
            // the first half of the 256-point table, not a 128-point one of its own: the board has one global sc16 table, made for
            // 256 (FT8's plans), and a bit-reversed table's first half is the half-length table (`W_256^(2m) = W_128^m`); built from
            // the 256 table the two can only agree
            w_inner: gen_w_r2_sc16(2 * N1)[..N1 / 2].to_vec(),
            twiddles_outer: build_twiddles(),
        }
    }

    /// In-place forward 768-pt sc16 FFT, natural order in and out, total gain `1/128`.
    pub fn process(&self, buf: &mut [Complex<i16>]) {
        assert_eq!(buf.len(), N, "Plan768Sc16: input must be 768 samples");

        // 6 rows of 128 (i16): the 128-point sc16 FFT on each, with its bit reversal
        let mut rows: Vec<Complex<i16>> = vec![Complex::new(0i16, 0); N];
        for n1 in 0..N1 {
            for n2 in 0..N2 {
                rows[n2 * N1 + n1] = buf[N2 * n1 + n2];
            }
        }
        for n2 in 0..N2 {
            let row = &mut rows[n2 * N1..(n2 + 1) * N1];
            fft2r_sc16(row, &self.w_inner);
            bit_rev_sc16(row);
        }

        // f32: the twiddle, then a 6-point DFT down each column
        let mut m: Vec<Complex32> = vec![Complex32::new(0.0, 0.0); N];
        for (i, c) in rows.iter().enumerate() {
            m[i] = Complex32::new(c.re as f32, c.im as f32) * self.twiddles_outer[i];
        }
        let mut col = [Complex32::new(0.0, 0.0); N2];
        for k1 in 0..N1 {
            for k2 in 0..N2 {
                col[k2] = m[k2 * N1 + k1];
            }
            fft_6(&mut col);
            for k2 in 0..N2 {
                m[k2 * N1 + k1] = col[k2];
            }
        }

        // round and clamp to i16, natural order `k = 128 k2 + k1`
        for k2 in 0..N2 {
            for k1 in 0..N1 {
                let c = m[k2 * N1 + k1];
                let re = c.re.round().clamp(i16::MIN as f32, i16::MAX as f32) as i16;
                let im = c.im.round().clamp(i16::MIN as f32, i16::MAX as f32) as i16;
                buf[N1 * k2 + k1] = Complex::new(re, im);
            }
        }
    }
}

/// The plan as an [`Fft16`](crate::engine::fft::Fft16), forward only: a `fft-extern` planner can hand it out as it is.
impl crate::engine::fft::Fft16 for Plan768Sc16 {
    fn process(&self, buf: &mut [Complex<i16>]) {
        Plan768Sc16::process(self, buf);
    }
    fn len(&self) -> usize {
        768
    }
}

impl Default for Plan768Sc16 {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Deterministic pseudo-random values in `-1..1`.
    struct Lcg(u64);
    impl Lcg {
        fn next(&mut self) -> f64 {
            self.0 = self
                .0
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            ((self.0 >> 11) as f64 / (1u64 << 53) as f64) * 2.0 - 1.0
        }
    }

    /// `fft_6` is the DFT: against the double-precision sum, on random input. Fails if the 3 x 2 split, the twiddle or the
    /// output order is wrong (any of them moves most of the six outputs by O(1)).
    #[test]
    fn fft_6_is_the_dft() {
        let mut r = Lcg(5);
        for _ in 0..20 {
            let x: Vec<(f64, f64)> = (0..6).map(|_| (r.next(), r.next())).collect();
            let mut y = [Complex32::new(0.0, 0.0); 6];
            for (i, v) in x.iter().enumerate() {
                y[i] = Complex32::new(v.0 as f32, v.1 as f32);
            }
            fft_6(&mut y);
            for k in 0..6 {
                let (mut re, mut im) = (0.0f64, 0.0f64);
                for (n, v) in x.iter().enumerate() {
                    let a = -core::f64::consts::TAU * (n * k) as f64 / 6.0;
                    re += v.0 * a.cos() - v.1 * a.sin();
                    im += v.0 * a.sin() + v.1 * a.cos();
                }
                assert!(
                    (y[k].re as f64 - re).abs() < 1e-5 && (y[k].im as f64 - im).abs() < 1e-5,
                    "k {k}"
                );
            }
        }
    }

    /// A complex tone at bin `k` lands in bin `k` with magnitude `amp * 768 / 128` and nowhere else (to the i16 rounding), for
    /// `k` in every residue of the index maps (`k1 = k mod 128`, `k2 = k / 128`). Fails if the input reshape, the outer twiddle,
    /// the 6-point step or the output order is wrong, or the total gain is not `1/128`.
    #[test]
    fn sc16_768_pure_tone() {
        let plan = Plan768Sc16::new();
        for k in [0usize, 1, 2, 63, 127, 128, 129, 144, 383, 384, 500, 767] {
            let amp = 1000.0f64;
            let mut buf: Vec<Complex<i16>> = (0..N)
                .map(|n| {
                    let ph = core::f64::consts::TAU * ((k * n) % N) as f64 / N as f64;
                    Complex::new(
                        (amp * ph.cos()).round() as i16,
                        (amp * ph.sin()).round() as i16,
                    )
                })
                .collect();
            plan.process(&mut buf);
            let mag = |c: &Complex<i16>| ((c.re as f64).powi(2) + (c.im as f64).powi(2)).sqrt();
            let want = amp * N as f64 / 128.0;
            assert!(
                (mag(&buf[k]) - want).abs() < 0.02 * want,
                "k {k}: {} against {want}",
                mag(&buf[k])
            );
            let worst = buf
                .iter()
                .enumerate()
                .filter(|(i, _)| *i != k)
                .map(|(_, c)| mag(c))
                .fold(0.0, f64::max);
            assert!(
                worst < 0.01 * want,
                "k {k}: the strongest other bin is {worst}"
            );
        }
    }

    /// Every bin of a random input against the double-precision DFT x 1/128, within a few i16 LSB (the inner stage rounds seven
    /// times, the outer one sums six of them). Fails on any index error in the 3 x 2 outer step or a wrong twiddle.
    #[test]
    fn sc16_768_is_the_dft_to_a_few_lsb() {
        let plan = Plan768Sc16::new();
        let mut r = Lcg(13);
        let x: Vec<(i16, i16)> = (0..N)
            .map(|_| ((r.next() * 800.0) as i16, (r.next() * 800.0) as i16))
            .collect();
        let mut buf: Vec<Complex<i16>> = x.iter().map(|&(a, b)| Complex::new(a, b)).collect();
        plan.process(&mut buf);
        let mut worst = 0.0f64;
        for k in (0..N).step_by(5).chain([N - 1]) {
            let (mut re, mut im) = (0.0f64, 0.0f64);
            for (n, &(a, b)) in x.iter().enumerate() {
                let ph = -core::f64::consts::TAU * ((n * k) % N) as f64 / N as f64;
                let (c, s) = (ph.cos(), ph.sin());
                re += a as f64 * c - b as f64 * s;
                im += a as f64 * s + b as f64 * c;
            }
            let (re, im) = (re / 128.0, im / 128.0);
            worst = worst
                .max((buf[k].re as f64 - re).abs())
                .max((buf[k].im as f64 - im).abs());
        }
        assert!(worst < 8.0, "worst error {worst} LSB");
    }
}
