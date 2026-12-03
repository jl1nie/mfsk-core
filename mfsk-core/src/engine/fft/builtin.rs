//! A pure-Rust FFT backend that needs nothing from the binary: [`BuiltinPlanner`] (f32) and [`BuiltinPlanner16`] (sc16).
//!
//! For a `no_std` target with no FFT library of its own (an ICAP app on a Cortex-A9, `docs/notes/ICAP_FIT.md`), the binary's
//! `fft-extern` factories can return these:
//!
//! ```ignore
//! #[unsafe(no_mangle)]
//! pub extern "Rust" fn mfsk_core_make_default_fft_planner() -> Box<dyn FftPlanner> {
//!     Box::new(mfsk_core::engine::fft::BuiltinPlanner)
//! }
//! #[unsafe(no_mangle)]
//! pub extern "Rust" fn mfsk_core_make_default_fft_planner_16() -> Box<dyn FftPlanner16> {
//!     Box::new(mfsk_core::engine::fft::BuiltinPlanner16)
//! }
//! ```
//!
//! What each serves:
//!
//! - **f32**: `2^a · m` points with `m` one of 1, 3, 5, 9 or 15: the cells flows' f32 lengths (the FT4 SNR periodogram,
//!   2 304 at 12 kHz and 1 536 at 8 kHz), 3 840, 5 120, and every power of two. **Not** the faithful pipelines' long or odd
//!   lengths: FT8's downsample (192 000, 3 200), WSPR (46 080, 1 474 560), MSK144 (864), JT9 (653 184, 1 512) panic here; those
//!   need a general FFT. Cooley-Tukey `n = p · m`: `m` radix-2 transforms of `p` points, a twiddle, then `p` direct `m`-point
//!   DFTs. The numbers differ from rustfft's by f32 rounding only (the tests bound it). Inverse is unnormalised, as rustfft's.
//!   A plan holds about `n · 10` bytes of tables and `n · 8` of scratch.
//! - **sc16**: the cells flows' row transforms through the same plans the host uses, so the result is the host's bit for bit:
//!   768 and 1 152 (FT4, gain `1/128`), 2 560 and 3 840 (FT8, gain `1/256`). A power of two goes through [`fft2r_sc16`]
//!   (per-stage `>> 1`, total gain `1/N`, as esp-dsp's `dsps_fft2r_sc16`), so the gain depends on the length. Inverse: the
//!   power-of-two ones only (the mixed ones are forward-only, as on the host), the DFT of the conjugate, gain `1/N`.
//!   **Headroom**: the butterflies sum in i32 as esp-dsp's do, and overflow (silently, in a release build) for inputs near full
//!   scale in both parts; keep `|re| + |im|` below 32 767, as the cells producers' gain shifts do.
//!
//! A length outside these, and 0, panics at plan time, naming it.
//!
//! **Size.** [`BuiltinPlanner16`] chooses by length at run time, so all four mixed plans are in the image (about 6 KB on
//! armv7a, `embedded-poc/armv7a-size`). An app that runs one flow can return the one plan it needs instead: each
//! `Plan*Sc16` is an [`Fft16`] (`Box::new(Plan768Sc16::new())` for FT4 at 8 kHz, `Plan2560Sc16` for FT8 at 8 kHz).

use alloc::boxed::Box;
use alloc::vec::Vec;
use core::cell::RefCell;

use crate::engine::trig;
use num_complex::{Complex, Complex32};
#[cfg(not(feature = "std"))]
#[allow(unused_imports)]
use num_traits::Float;

use super::{Fft, Fft16, FftPlanner, FftPlanner16};
use crate::engine::dsp::fft_sc16_r2::{bit_rev_sc16, fft2r_sc16, gen_w_r2_sc16};

/// The f32 planner. Stateless: each plan builds its own tables.
#[derive(Debug, Default, Clone, Copy)]
pub struct BuiltinPlanner;

/// The sc16 planner. Stateless: each plan builds its own tables.
#[derive(Debug, Default, Clone, Copy)]
pub struct BuiltinPlanner16;

/// `exp(sign · 2πi · k / n)`. In f32, as the sc16 plans make theirs: f64 `sin` / `cos` would add their own code (about 1.5 KB on
/// armv7a) to an image that has the f32 ones already. `k` is reduced mod `n` first, so the angle stays within one turn.
fn cis(k: usize, n: usize, sign: f32) -> Complex32 {
    let a = sign * core::f32::consts::TAU * ((k % n) as f32 / n as f32);
    Complex32::new(trig::cosf(a), trig::sinf(a))
}

/// `n = p · m`, `p` a power of two and `m` the odd part, if `m` is one the plan serves.
fn split(n: usize) -> Option<(usize, usize)> {
    if n == 0 {
        return None;
    }
    let p = 1usize << n.trailing_zeros();
    let m = n / p;
    matches!(m, 1 | 3 | 5 | 9 | 15).then_some((p, m))
}

/// One f32 transform of `n = p · m` points.
struct Mixed {
    n: usize,
    p: usize,
    m: usize,
    inverse: bool,
    /// Radix-2 twiddles of the `p`-point transform, `exp(-2πi k / p)`, `k < p/2`.
    w2: Vec<Complex32>,
    /// `exp(-2πi · j·k1 / n)` at `[j * p + k1]`, `j < m` (empty when `m == 1`).
    tw: Vec<Complex32>,
    /// `exp(-2πi · r / m)`, `r < m`.
    wm: Vec<Complex32>,
    /// The columns, `n` points (empty when `m == 1`): kept so `process` does not allocate.
    col: RefCell<Vec<Complex32>>,
}

impl Mixed {
    fn new(n: usize, inverse: bool) -> Self {
        let (p, m) = split(n).unwrap_or_else(|| {
            panic!("BuiltinPlanner: no f32 plan for {n} points (2^a x 1, 3, 5, 9 or 15)")
        });
        let w2 = (0..p / 2).map(|k| cis(k, p, -1.0)).collect();
        let tw = if m == 1 {
            Vec::new()
        } else {
            (0..m)
                .flat_map(|j| (0..p).map(move |k1| cis(j * k1, n, -1.0)))
                .collect()
        };
        let wm = (0..m).map(|r| cis(r, m, -1.0)).collect();
        Self {
            n,
            p,
            m,
            inverse,
            w2,
            tw,
            wm,
            col: RefCell::new(Vec::with_capacity(if m == 1 { 0 } else { n })),
        }
    }

    /// In-place forward radix-2 transform of `x` (`p` points, natural order in and out).
    fn radix2(&self, x: &mut [Complex32]) {
        let p = x.len();
        let mut j = 0usize;
        for i in 1..p {
            let mut bit = p >> 1;
            while j & bit != 0 {
                j ^= bit;
                bit >>= 1;
            }
            j |= bit;
            if i < j {
                x.swap(i, j);
            }
        }
        let mut len = 2;
        while len <= p {
            let step = p / len;
            for s in (0..p).step_by(len) {
                for k in 0..len / 2 {
                    let t = x[s + k + len / 2] * self.w2[k * step];
                    let a = x[s + k];
                    x[s + k] = a + t;
                    x[s + k + len / 2] = a - t;
                }
            }
            len <<= 1;
        }
    }

    fn forward(&self, buf: &mut [Complex32]) {
        let (p, m) = (self.p, self.m);
        if m == 1 {
            self.radix2(buf);
            return;
        }
        // Columns: x[m·n1 + j] over n1, one p-point transform each, then the twiddle.
        let mut col = self.col.borrow_mut();
        col.clear();
        for j in 0..m {
            let start = col.len();
            col.extend((0..p).map(|n1| buf[m * n1 + j]));
            self.radix2(&mut col[start..]);
            for (c, w) in col[start..].iter_mut().zip(&self.tw[j * p..(j + 1) * p]) {
                *c *= w;
            }
        }
        // Rows: X[k1 + p·k2] = Σ_j col[j][k1] · ω_m^(j·k2).
        for k1 in 0..p {
            for k2 in 0..m {
                let mut acc = Complex32::new(0.0, 0.0);
                for j in 0..m {
                    acc += col[j * p + k1] * self.wm[(j * k2) % m];
                }
                buf[k1 + p * k2] = acc;
            }
        }
    }
}

impl Fft for Mixed {
    fn process(&self, buf: &mut [Complex32]) {
        assert_eq!(buf.len(), self.n, "BuiltinPlanner: buffer length");
        if self.inverse {
            buf.iter_mut().for_each(|c| *c = c.conj());
            self.forward(buf);
            buf.iter_mut().for_each(|c| *c = c.conj());
        } else {
            self.forward(buf);
        }
    }
    fn len(&self) -> usize {
        self.n
    }
}

impl FftPlanner for BuiltinPlanner {
    fn plan_forward(&mut self, len: usize) -> Box<dyn Fft> {
        Box::new(Mixed::new(len, false))
    }
    fn plan_inverse(&mut self, len: usize) -> Box<dyn Fft> {
        Box::new(Mixed::new(len, true))
    }
}

/// A power-of-two sc16 transform: esp-dsp's radix-2 with per-stage `>> 1`.
struct Radix2Sc16 {
    w: Vec<Complex<i16>>,
    inverse: bool,
}

impl Fft16 for Radix2Sc16 {
    fn process(&self, buf: &mut [Complex<i16>]) {
        assert_eq!(
            buf.len(),
            self.w.len() * 2,
            "BuiltinPlanner16: buffer length"
        );
        let conj = |b: &mut [Complex<i16>]| b.iter_mut().for_each(|c| c.im = c.im.saturating_neg());
        if self.inverse {
            conj(buf);
        }
        fft2r_sc16(buf, &self.w);
        bit_rev_sc16(buf);
        if self.inverse {
            conj(buf);
        }
    }
    fn len(&self) -> usize {
        self.w.len() * 2
    }
}

impl FftPlanner16 for BuiltinPlanner16 {
    fn plan_forward(&mut self, len: usize) -> Box<dyn Fft16> {
        use crate::engine::dsp::*;
        match len {
            768 => Box::new(fft_mixed_768_sc16::Plan768Sc16::new()),
            1152 => Box::new(fft_mixed_1152_sc16::Plan1152Sc16::new()),
            2560 => Box::new(fft_mixed_2560_sc16::Plan2560Sc16::new()),
            3840 => Box::new(fft_mixed_3840_sc16::Plan3840Sc16::new()),
            _ => self.radix2(len, false),
        }
    }
    fn plan_inverse(&mut self, len: usize) -> Box<dyn Fft16> {
        self.radix2(len, true)
    }
}

impl BuiltinPlanner16 {
    fn radix2(&self, len: usize, inverse: bool) -> Box<dyn Fft16> {
        assert!(
            len >= 2 && len.is_power_of_two(),
            "BuiltinPlanner16: no sc16 plan for {len} points (forward: 768, 1152, 2560, 3840 or 2^a; inverse: 2^a)"
        );
        Box::new(Radix2Sc16 {
            w: gen_w_r2_sc16(len),
            inverse,
        })
    }
}

#[cfg(all(test, feature = "fft-rustfft"))]
mod tests {
    use super::*;
    use crate::engine::fft::{RustFftPlanner, RustFftPlanner16};

    fn signal(n: usize, seed: u32) -> Vec<Complex32> {
        let mut s = seed;
        let mut r = || {
            s = s.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (s >> 8) as f32 / (1u32 << 24) as f32 - 0.5
        };
        (0..n).map(|_| Complex32::new(r(), r())).collect()
    }

    /// Fails if a length the decoders plan comes out further from rustfft than f32 rounding allows, either direction.
    #[test]
    fn builtin_f32_matches_rustfft() {
        for n in [
            2,
            8,
            256,
            512,
            1024,
            1536,
            2304,
            3840,
            5120,
            4096,
            960,
            576 * 4,
        ] {
            for inverse in [false, true] {
                let x = signal(n, n as u32 + inverse as u32);
                let (mut a, mut b) = (x.clone(), x);
                let (fa, fb) = if inverse {
                    (
                        BuiltinPlanner.plan_inverse(n),
                        RustFftPlanner::new().plan_inverse(n),
                    )
                } else {
                    (
                        BuiltinPlanner.plan_forward(n),
                        RustFftPlanner::new().plan_forward(n),
                    )
                };
                fa.process(&mut a);
                fb.process(&mut b);
                let peak = b.iter().map(|c| c.norm()).fold(0.0f32, f32::max);
                let err = a
                    .iter()
                    .zip(&b)
                    .map(|(u, v)| (u - v).norm())
                    .fold(0.0f32, f32::max);
                assert!(
                    err <= 1e-5 * peak * (n as f32).log2(),
                    "n {n} inverse {inverse}: err {err}, peak {peak}"
                );
            }
        }
    }

    #[test]
    #[should_panic(expected = "no f32 plan for 1400")]
    fn builtin_f32_refuses_an_unserved_length() {
        BuiltinPlanner.plan_forward(1400);
    }

    /// Fails if the planner hands out the wrong plan for a cells-flow length (the host's backend runs the same `Plan*Sc16`, so this
    /// checks the dispatch, not the transform: `fft_mixed_*_sc16`'s own tests check those).
    #[test]
    fn builtin_sc16_mixed_is_the_hosts() {
        for n in [768, 1152, 2560, 3840] {
            let x: Vec<Complex<i16>> = signal(n, n as u32)
                .iter()
                .map(|c| Complex::new((c.re * 20000.0) as i16, (c.im * 20000.0) as i16))
                .collect();
            let (mut a, mut b) = (x.clone(), x);
            BuiltinPlanner16.plan_forward(n).process(&mut a);
            RustFftPlanner16::new().plan_forward(n).process(&mut b);
            assert_eq!(a, b, "n {n}");
        }
    }

    /// Fails if the power-of-two sc16 path is not the DFT at gain `1/N` within the per-stage rounding (`log2 N + 1` LSB), either
    /// direction; the inputs include -32 768 in the imaginary part (the inverse's conjugate saturates it).
    #[test]
    fn builtin_sc16_radix2_is_the_scaled_dft() {
        for n in [64, 256, 1024] {
            for inverse in [false, true] {
                let xf = signal(n, 7 + n as u32);
                let mut x = xf
                    .iter()
                    .map(|c| Complex::new((c.re * 30000.0) as i16, (c.im * 30000.0) as i16))
                    .collect::<Vec<_>>();
                x[1] = Complex::new(0, i16::MIN);
                let mut a = x.clone();
                let mut p = BuiltinPlanner16;
                let f = if inverse {
                    p.plan_inverse(n)
                } else {
                    p.plan_forward(n)
                };
                f.process(&mut a);
                let mut b: Vec<Complex32> = x
                    .iter()
                    .map(|c| Complex32::new(c.re as f32, c.im as f32))
                    .collect();
                let mut q = RustFftPlanner::new();
                let g = if inverse {
                    q.plan_inverse(n)
                } else {
                    q.plan_forward(n)
                };
                g.process(&mut b);
                let lsb = (n as f32).log2() + 1.0;
                for (u, v) in a.iter().zip(&b) {
                    let v = v / n as f32;
                    assert!(
                        (u.re as f32 - v.re).abs() <= lsb && (u.im as f32 - v.im).abs() <= lsb,
                        "n {n} inverse {inverse}: {u} vs {v}"
                    );
                }
            }
        }
    }
}
