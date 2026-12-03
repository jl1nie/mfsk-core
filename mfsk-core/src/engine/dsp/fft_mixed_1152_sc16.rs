// SPDX-License-Identifier: GPL-3.0-only
//! 1152-pt sc16 mixed-radix FFT: the FT4 cells' row transform (one FT4 symbol, 576 samples at 12 kHz, zero-padded to 1152:
//! bins of 10.4167 Hz, a tone every second bin; `docs/notes/FT4_CELLS_DESIGN.md` section 4).
//!
//! The shape of [`Plan2560Sc16`](super::fft_mixed_2560_sc16::Plan2560Sc16): `1152 = 128 x 9`, the inner stage the radix-2 sc16
//! kernel (each of its seven stages halves, so the inner gain is `1/128`), the outer stage f32 (a 9-point DFT per column, no
//! division). Total gain `1/128`.
//!
//! Index maps (Cooley-Tukey): input `n = 9 n1 + n2`, rows `n2` of 128 over `n1`; after the inner FFT (`k1`) and the twiddle
//! `exp(-j 2 pi n2 k1 / 1152)`, a 9-point DFT over `n2` gives `k2`; the output is `X[k1 + 128 k2]`.
//!
//! This is the host port. The board's esp-dsp twin is to be written beside `MixedRadix2560Sc16Fft` (`embedded-shared`); nothing pins
//! the two to the same bits, only that each is the DFT to a few LSB (as for 2560 and 3840).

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
pub const N: usize = 1152;
const N1: usize = 128;
const N2: usize = 9;

/// Forward 9-point complex FFT, in place: `X[k] = sum_n x[n] exp(-j 2 pi n k / 9)`.
///
/// `9 = 3 x 3` (Cooley-Tukey): `n = 3 a + b`, `k = c + 3 d`; the three-point DFT over `a` for each `b`, the twiddle
/// `exp(-j 2 pi b c / 9)`, the three-point DFT over `b`. No division, as every outer step of these plans.
pub fn fft_9(x: &mut [Complex32; 9]) {
    let mut inner = [[Complex32::new(0.0, 0.0); 3]; 3];
    for (b, row) in inner.iter_mut().enumerate() {
        let mut t = [x[b], x[3 + b], x[6 + b]];
        fft_3(&mut t);
        *row = t;
    }
    for c in 0..3 {
        let mut t = [Complex32::new(0.0, 0.0); 3];
        for (b, tb) in t.iter_mut().enumerate() {
            let phi = -core::f32::consts::TAU * (b * c) as f32 / 9.0;
            *tb = inner[b][c] * Complex32::new(trig::cosf(phi), trig::sinf(phi));
        }
        fft_3(&mut t);
        for (d, &v) in t.iter().enumerate() {
            x[c + 3 * d] = v;
        }
    }
}

/// The inter-stage twiddles: `t[n2 * 128 + k1] = exp(-j 2 pi n2 k1 / 1152)`.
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

/// Precomputed tables of the 1152-pt sc16 mixed-radix FFT: build once, reuse across calls.
pub struct Plan1152Sc16 {
    /// The 128-point radix-2 twiddles (bit-reversed sc16), taken from the 256-point table.
    w_inner: Vec<Complex<i16>>,
    twiddles_outer: Box<[Complex32; N]>,
}

impl core::fmt::Debug for Plan1152Sc16 {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Plan1152Sc16").finish_non_exhaustive()
    }
}

impl Plan1152Sc16 {
    pub fn new() -> Self {
        Self {
            // the first half of the 256-point table, not a 128-point one of its own: the board has one global sc16 table, made for
            // 256 (FT8's plans), and a bit-reversed table's first half is the half-length table (`W_256^(2m) = W_128^m`); built from
            // the 256 table the two can only agree
            w_inner: gen_w_r2_sc16(2 * N1)[..N1 / 2].to_vec(),
            twiddles_outer: build_twiddles(),
        }
    }

    /// In-place forward 1152-pt sc16 FFT, natural order in and out, total gain `1/128`.
    pub fn process(&self, buf: &mut [Complex<i16>]) {
        assert_eq!(buf.len(), N, "Plan1152Sc16: input must be 1152 samples");

        // 9 rows of 128 (i16): the 128-point sc16 FFT on each, with its bit reversal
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

        // f32: the twiddle, then a 9-point DFT down each column
        let mut m: Vec<Complex32> = vec![Complex32::new(0.0, 0.0); N];
        for (i, c) in rows.iter().enumerate() {
            m[i] = Complex32::new(c.re as f32, c.im as f32) * self.twiddles_outer[i];
        }
        let mut col = [Complex32::new(0.0, 0.0); N2];
        for k1 in 0..N1 {
            for k2 in 0..N2 {
                col[k2] = m[k2 * N1 + k1];
            }
            fft_9(&mut col);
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
impl crate::engine::fft::Fft16 for Plan1152Sc16 {
    fn process(&self, buf: &mut [Complex<i16>]) {
        Plan1152Sc16::process(self, buf);
    }
    fn len(&self) -> usize {
        1152
    }
}

impl Default for Plan1152Sc16 {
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

    /// `fft_9` is the DFT: against the double-precision sum, on random input. Fails if the 3 x 3 split, the twiddle or the
    /// output order is wrong (any of them moves most of the nine outputs by O(1)).
    #[test]
    fn fft_9_is_the_dft() {
        let mut r = Lcg(5);
        for _ in 0..20 {
            let x: Vec<(f64, f64)> = (0..9).map(|_| (r.next(), r.next())).collect();
            let mut y = [Complex32::new(0.0, 0.0); 9];
            for (i, v) in x.iter().enumerate() {
                y[i] = Complex32::new(v.0 as f32, v.1 as f32);
            }
            fft_9(&mut y);
            for k in 0..9 {
                let (mut re, mut im) = (0.0f64, 0.0f64);
                for (n, v) in x.iter().enumerate() {
                    let a = -core::f64::consts::TAU * (n * k) as f64 / 9.0;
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

    /// A complex tone at bin `k` lands in bin `k` with magnitude `amp * 1152 / 128` and nowhere else (to the i16 rounding), for
    /// `k` in every residue of the index maps (`k1 = k mod 128`, `k2 = k / 128`). Fails if the input reshape, the outer twiddle,
    /// the 9-point step or the output order is wrong, or the total gain is not `1/128`.
    #[test]
    fn sc16_1152_pure_tone() {
        let plan = Plan1152Sc16::new();
        for k in [0usize, 1, 2, 63, 127, 128, 129, 144, 500, 576, 1000, 1151] {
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
    /// times, the outer one sums nine of them). Fails on any index error in the 3 x 3 outer step or a wrong twiddle.
    #[test]
    fn sc16_1152_is_the_dft_to_a_few_lsb() {
        let plan = Plan1152Sc16::new();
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
