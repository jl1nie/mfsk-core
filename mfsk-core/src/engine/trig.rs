//! `sin` / `cos` for `f32` without libm's large-argument reduction.
//!
//! With `std` these are `f32::sin` / `f32::cos`, unchanged. Without it, `f32::sin` resolves to
//! `num_traits::Float::sin`, i.e. `libm::sinf`, whose argument reduction carries a Payne-Hanek path
//! (`rem_pio2_large` and its tables: `rem_pio2f` is 2 060 bytes on armv7a, `docs/notes/ICAP_FIT.md`) for
//! |x| ≥ 2^28·π/2 ≈ 4.2e8. No caller in this crate passes an angle that large: phases are built as
//! `TAU · k / n` or `ω · n` over at most one slot of samples (< 1e6 rad). So the no_std build uses
//! [`port`], a copy of libm 0.2.16's `sinf.rs` / `cosf.rs` / `k_sinf.rs` / `k_cosf.rs` /
//! `rem_pio2f.rs` (itself FreeBSD's `s_sinf.c` / `s_cosf.c` / `e_rem_pio2f.c`) with only the medium
//! reduction. Below that bound its results are libm's bit for bit (test `port_is_libm_bit_for_bit`);
//! above it they are not accurate, which is the one divergence, guarded by a `debug_assert!`.

/// `sin(x)`: `f32::sin` with `std`, else [`port::sinf`].
#[inline]
pub(crate) fn sinf(x: f32) -> f32 {
    #[cfg(feature = "std")]
    {
        x.sin()
    }
    #[cfg(not(feature = "std"))]
    {
        port::sinf(x)
    }
}

/// `cos(x)`: `f32::cos` with `std`, else [`port::cosf`].
#[inline]
pub(crate) fn cosf(x: f32) -> f32 {
    #[cfg(feature = "std")]
    {
        x.cos()
    }
    #[cfg(not(feature = "std"))]
    {
        port::cosf(x)
    }
}

/// libm 0.2.16's `sinf` / `cosf`, medium reduction only. Compiled on every build so the host test
/// can hold it against libm.
#[cfg_attr(feature = "std", allow(dead_code))]
// libm's literals and its `x - x` (NaN for inf and NaN), kept as written there
#[allow(clippy::excessive_precision, clippy::approx_constant, clippy::eq_op)]
pub(crate) mod port {
    use core::f64::consts::FRAC_PI_2;

    const P1: f64 = FRAC_PI_2;
    const P2: f64 = 2. * FRAC_PI_2;
    const P3: f64 = 3. * FRAC_PI_2;
    const P4: f64 = 4. * FRAC_PI_2;

    /// Bits of |x| from which libm switches to `rem_pio2_large` (2^28·π/2).
    pub(crate) const LARGE: u32 = 0x4dc9_0fdb;

    // k_sinf.rs
    fn k_sinf(x: f64) -> f32 {
        const S1: f64 = -0.166666666416265235595;
        const S2: f64 = 0.0083333293858894631756;
        const S3: f64 = -0.000198393348360966317347;
        const S4: f64 = 0.0000027183114939898219064;
        let z = x * x;
        let w = z * z;
        let r = S3 + z * S4;
        let s = z * x;
        ((x + s * (S1 + z * S2)) + s * w * r) as f32
    }

    // k_cosf.rs
    fn k_cosf(x: f64) -> f32 {
        const C0: f64 = -0.499999997251031003120;
        const C1: f64 = 0.0416666233237390631894;
        const C2: f64 = -0.00138867637746099294692;
        const C3: f64 = 0.0000243904487962774090654;
        let z = x * x;
        let w = z * z;
        let r = C2 + z * C3;
        (((1.0 + z * C0) + w * C1) + (w * z) * r) as f32
    }

    // rem_pio2f.rs, the `ix < 0x4dc90fdb` branch only. Divergence from libm: an |x| at or above
    // `LARGE` takes this branch too instead of `rem_pio2_large`, and its result is not accurate.
    // Callers here never pass one (module doc).
    fn rem_pio2f(x: f32) -> (i32, f64) {
        const TOINT: f64 = 1.5 / f64::EPSILON;
        const INV_PIO2: f64 = 6.36619772367581382433e-01;
        const PIO2_1: f64 = 1.57079631090164184570e+00;
        const PIO2_1T: f64 = 1.58932547735281966916e-08;
        debug_assert!(
            x.to_bits() & 0x7fff_ffff < LARGE,
            "trig: |x| = {x} past the medium reduction"
        );
        let x64 = x as f64;
        let f_n = (x64 * INV_PIO2 + TOINT) - TOINT;
        (f_n as i32, x64 - f_n * PIO2_1 - f_n * PIO2_1T)
    }

    // sinf.rs (the `force_eval!` lines only raise FP flags and are dropped). Never inlined: inlined into
    // `ft4::cells::decode_slot_at` it cost 2.5 KB there (armv7a, `docs/notes/ICAP_FIT.md`).
    #[inline(never)]
    pub(crate) fn sinf(x: f32) -> f32 {
        let x64 = x as f64;
        let mut ix = x.to_bits();
        let sign = (ix >> 31) != 0;
        ix &= 0x7fff_ffff;
        if ix <= 0x3f49_0fda {
            if ix < 0x3980_0000 {
                return x;
            }
            return k_sinf(x64);
        }
        if ix <= 0x407b_53d1 {
            if ix <= 0x4016_cbe3 {
                return if sign {
                    -k_cosf(x64 + P1)
                } else {
                    k_cosf(x64 - P1)
                };
            }
            return k_sinf(if sign { -(x64 + P2) } else { -(x64 - P2) });
        }
        if ix <= 0x40e2_31d5 {
            if ix <= 0x40af_eddf {
                return if sign {
                    k_cosf(x64 + P3)
                } else {
                    -k_cosf(x64 - P3)
                };
            }
            return k_sinf(if sign { x64 + P4 } else { x64 - P4 });
        }
        if ix >= 0x7f80_0000 {
            return x - x;
        }
        let (n, y) = rem_pio2f(x);
        match n & 3 {
            0 => k_sinf(y),
            1 => k_cosf(y),
            2 => k_sinf(-y),
            _ => -k_cosf(y),
        }
    }

    // cosf.rs
    #[inline(never)]
    pub(crate) fn cosf(x: f32) -> f32 {
        let x64 = x as f64;
        let mut ix = x.to_bits();
        let sign = (ix >> 31) != 0;
        ix &= 0x7fff_ffff;
        if ix <= 0x3f49_0fda {
            if ix < 0x3980_0000 {
                return 1.;
            }
            return k_cosf(x64);
        }
        if ix <= 0x407b_53d1 {
            if ix > 0x4016_cbe3 {
                return -k_cosf(if sign { x64 + P2 } else { x64 - P2 });
            }
            return if sign {
                k_sinf(x64 + P1)
            } else {
                k_sinf(P1 - x64)
            };
        }
        if ix <= 0x40e2_31d5 {
            if ix > 0x40af_eddf {
                return k_cosf(if sign { x64 + P4 } else { x64 - P4 });
            }
            return if sign {
                k_sinf(-x64 - P3)
            } else {
                k_sinf(x64 - P3)
            };
        }
        if ix >= 0x7f80_0000 {
            return x - x;
        }
        let (n, y) = rem_pio2f(x);
        match n & 3 {
            0 => k_cosf(y),
            1 => k_sinf(-y),
            2 => -k_cosf(y),
            _ => k_sinf(y),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::port;

    /// Fails if the port differs from `libm::sinf` / `libm::cosf` in any bit for an |x| below the
    /// large-argument bound: every 7th bit pattern of each sign (about 3.7e8 inputs per function),
    /// the bound's neighbours, the branch edges of `sinf.rs` / `cosf.rs`, ±0, ±inf and NaN.
    #[test]
    fn port_is_libm_bit_for_bit() {
        let check = |x: f32| {
            let (s, c) = (port::sinf(x), port::cosf(x));
            let (ls, lc) = (libm::sinf(x), libm::cosf(x));
            assert!(
                s.to_bits() == ls.to_bits() || (s.is_nan() && ls.is_nan()),
                "sinf({x:e}) = {s:e}, libm {ls:e}"
            );
            assert!(
                c.to_bits() == lc.to_bits() || (c.is_nan() && lc.is_nan()),
                "cosf({x:e}) = {c:e}, libm {lc:e}"
            );
        };
        for sign in [0u32, 0x8000_0000] {
            let mut b = 0u32;
            while b < port::LARGE {
                check(f32::from_bits(sign | b));
                b += 7;
            }
            for e in [
                0x3980_0000,
                0x3f49_0fda,
                0x407b_53d1,
                0x4016_cbe3,
                0x40e2_31d5,
                0x40af_eddf,
            ] {
                for d in 0..3 {
                    check(f32::from_bits(sign | (e - 1 + d)));
                }
            }
            check(f32::from_bits(sign | (port::LARGE - 1)));
            check(f32::from_bits(sign | 0x7f80_0000));
        }
        check(f32::NAN);
    }
}
