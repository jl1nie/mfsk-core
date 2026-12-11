//! Belief-Propagation (log-domain) decoder, generic over [`LdpcParams`].
//!
//! Originally ported from WSJT-X `bpdecode174_91.f90`. Phase 0c-B
//! generalised the algorithm so [`Ldpc174_91`](super::Ldpc174_91) and
//! [`Ldpc240_101`](crate::fec::Ldpc240_101) share a single
//! implementation; the matrix shape comes from `P` at compile time.
//!
//! For backward compatibility (FT8's bespoke decode path goes through
//! [`bp_decode`] directly), this module also exposes a non-generic
//! [`bp_decode`] that pins `P = Ldpc174_91Params` — same behaviour as
//! before, just routed through the generic body.

#[cfg(any(feature = "fft-rustfft", feature = "osd"))]
use alloc::boxed::Box;
use alloc::vec;
use alloc::vec::Vec;

// Float methods (.atanh / .signum) are inherent on f32 under std but
// require this trait under no_std (where libm provides them).
#[cfg(not(feature = "std"))]
#[allow(unused_imports)]
// needed with no std in the graph; a dep linking std (the dev-only rustfft) makes f32's own methods shadow it
use num_traits::Float;

use super::params::{Ldpc174_91Params, LdpcParams};
use super::{LDPC_K, LDPC_N};
pub use crate::engine::BpKind;

/// Column weight (variable-node degree). Both LDPC codes in this
/// crate are uniform with `NCW = 3`.
const NCW: usize = 3;

/// `tanh` for the `SumProduct` half-message cache: a rational approximation (a degree-13 odd
/// numerator over a degree-6 even denominator, Eigen's `ptanh_float` coefficients) with no libm
/// call, so a loop of it vectorises. **A divergence from `decode174_91.f90` and the other WSJT-X
/// BPs, which call `tanh`** (#761). Measured over every `f32` in `[0, 9]` against `f64` `tanh`
/// (the function is odd; beyond 7.905 the input is clamped): absolute error at most 4.95e-7, at
/// x = 5.7797, where a libm `f32` `tanh` is within 4.87e-8. The output is clamped to `[-1, 1]`
/// (unclamped, the rational form gives 1.0000001 at x = 7.9037843, the only such `f32`). The value goes through a
/// product and [`platanh`], which is piecewise linear with a last slope of 1/0.0012 and maps
/// everything above 0.9998 to 7, so an error of 5e-7 is at most about 4e-4 in a message; the
/// tier A+B corpora and the tier C sweeps are what say whether it matters. Written with separate
/// multiply and add, not `mul_add`: without the `fma` target feature `mul_add` is a library call,
/// and without it the result is the same on every target. This runs wherever the `SumProduct`
/// kernel does — FT8, FT4, FST4, FST4W and MSK144 by default (`FecOpts::default()`), the
/// embedded FT4 path included.
#[inline]
pub(crate) fn tanh_approx(x: f32) -> f32 {
    let x = x.clamp(-7.905_311, 7.905_311);
    let x2 = x * x;
    let mut p = -2.760_768_5e-16_f32;
    p = p * x2 + 2.000_188e-13;
    p = p * x2 - 8.604_672e-11;
    p = p * x2 + 5.122_297e-8;
    p = p * x2 + 1.485_722_4e-5;
    p = p * x2 + 6.372_619_3e-4;
    p = p * x2 + 4.893_524_6e-3;
    let mut q = 1.198_258_4e-6_f32;
    q = q * x2 + 1.185_347e-4;
    q = q * x2 + 2.268_434_6e-3;
    q = q * x2 + 4.893_525e-3;
    ((x * p) / q).clamp(-1.0, 1.0)
}

/// `lib/platanh.f90` at v3.3.0-beta1, in `f32`: the piecewise-linear `atanh`
/// every WSJT-X BP calls (`decode174_91`, `decode240_101`, `decode240_74`,
/// `bpdecode128_90`, ...). Slopes 1/0.83, 1/0.322, 1/0.0524, 1/0.0012, then
/// clamped at ±7.
///
/// This was `x.atanh()` clamped at ±4.6 until #658. Swapping it moved nothing
/// measurable (tier C, same corpora, six suites, one binary switched by an
/// environment variable: FT8 -2 net decodes of 592, FT4 +4 of 555, FST4 -1 of
/// 1881, FT8 ITU 0 of 1314, FT8 busy 0 of 4441 with one more unexpected decode,
/// MSK144 identical; no 50 % crossing moved by 0.5 dB, the largest by 0.36 dB, in
/// FST4-300 CCIR-poor, where a cell holds 20 trials). The six suites
/// took 139 s against 167 s (one run each, not a controlled timing); the
/// piecewise form needs no `atanh`. FT8 again with 100 trials a cell (5200 files,
/// seeded `ft8sim`): 2561 against 2559 decodes, 12 gained and 14 lost (sign test
/// p = 0.85), no unexpected decode either way, every crossing within 0.04 dB.
#[inline]
pub(crate) fn platanh(x: f32) -> f32 {
    let mut isign = 1.0f32;
    let mut z = x;
    if x < 0.0 {
        isign = -1.0;
        z = x.abs();
    }
    if z <= 0.664 {
        x / 0.83
    } else if z <= 0.9217 {
        (isign * (z - 0.4064)) / 0.322
    } else if z <= 0.9951 {
        (isign * (z - 0.8378)) / 0.0524
    } else if z <= 0.9998 {
        (isign * (z - 0.9914)) / 0.0012
    } else {
        isign * 7.0
    }
}

/// CRC-14 (polynomial 0x2757) over `data` bytes, processed MSB-first.
/// Matches boost::augmented_crc<14, 0x2757> used in WSJT-X crc14.cpp.
pub fn crc14(data: &[u8]) -> u16 {
    let mut crc: u16 = 0;
    for &byte in data {
        for i in (0..8).rev() {
            let bit = (byte >> i) & 1;
            let msb = (crc >> 13) & 1;
            crc = ((crc << 1) | bit as u16) & 0x3FFF;
            if msb != 0 {
                crc ^= 0x2757;
            }
        }
    }
    crc
}

/// Append CRC-14 to a 77-bit message, producing the 91 info bits the
/// (174,91) encoder takes. The inverse of [`check_crc14`]: bits packed
/// MSB-first into 12 bytes, CRC over them, CRC bits appended MSB-first.
/// WSJT-X `get_crc14` in `lib/crc.f90` via `genft8.f90` / `genft4.f90`.
pub fn append_crc14(message77: &[u8; 77]) -> [u8; 91] {
    let mut bytes = [0u8; 12];
    for (i, &bit) in message77.iter().enumerate() {
        bytes[i / 8] |= (bit & 1) << (7 - i % 8);
    }
    let crc = crc14(&bytes);
    let mut info = [0u8; 91];
    info[..77].copy_from_slice(message77);
    for i in 0..14 {
        info[77 + i] = ((crc >> (13 - i)) & 1) as u8;
    }
    info
}

/// Verify CRC-14 for a 91-bit decoded word (77 msg + 14 CRC).
/// Packs bits into 12 bytes (big-endian, MSB first), zeros the CRC field,
/// computes CRC-14, then compares with the stored CRC bits.
///
/// Accepts any `&[u8]` slice; lengths other than 91 are rejected so the
/// function is suitable as a `MessageCodec::verify_info` implementation
/// passed through `FecOpts::verify_info`.
pub fn check_crc14(decoded: &[u8]) -> bool {
    if decoded.len() != LDPC_K {
        return false;
    }
    let mut bytes = [0u8; 12];
    for (i, &bit) in decoded[..77].iter().enumerate() {
        let byte_idx = i / 8;
        let bit_pos = 7 - (i % 8);
        bytes[byte_idx] |= (bit & 1) << bit_pos;
    }

    let computed = crc14(&bytes);

    let mut received: u16 = 0;
    for &bit in &decoded[77..91] {
        received = (received << 1) | (bit as u16 & 1);
    }

    computed == received
}

/// Output of a successful BP decode.
///
/// `info` is the systematic prefix (length `P::K`); `codeword` is the
/// full decoded codeword (length `P::N`). Both are heap-allocated so
/// the struct can serve any [`LdpcParams`] without const-generic
/// gymnastics. `message77` exposes the leading 77 bits as a fixed-size
/// array for the Wsjt77-family ergonomics that pre-existing FT8 code
/// relies on; non-Wsjt77 callers ignore it and read `info`.
pub struct BpResult {
    /// Leading 77 info bits (Wsjt77 message field). Same content as
    /// `info[..77]` — duplicated here for callers that take fixed-size
    /// references.
    pub message77: [u8; 77],
    /// Full systematic info (length `P::K`).
    pub info: Vec<u8>,
    /// Full codeword bits (length `P::N`).
    pub codeword: Vec<u8>,
    /// Number of hard errors (bits where hard decision disagrees with LLR sign).
    pub hard_errors: u32,
    /// Number of BP iterations executed.
    pub iterations: u32,
}

impl core::fmt::Debug for BpResult {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("BpResult")
            .field("hard_errors", &self.hard_errors)
            .field("iterations", &self.iterations)
            .finish_non_exhaustive()
    }
}

/// Generic log-domain Belief-Propagation decode.
///
/// `llr.len()` and (if present) `ap_mask.len()` must equal `P::N`.
///
/// `verify` is an optional integrity check applied to each parity-
/// converged candidate. When `Some`, BP keeps iterating past a
/// parity-only convergence whose verification fails (mirroring how
/// CRC-aware codecs behave under noise that leaves multiple valid
/// codewords near the LLR estimate). When `None`, BP returns on first
/// parity convergence — appropriate for codecs whose message codec
/// carries no internal integrity field.
pub fn bp_decode_generic<P: LdpcParams>(
    llr: &[f32],
    ap_mask: Option<&[bool]>,
    max_iter: u32,
    verify: Option<fn(&[u8]) -> bool>,
) -> Option<BpResult> {
    bp_decode_generic_kind::<P>(llr, ap_mask, max_iter, verify, BpKind::SumProduct)
}

/// Generic log-domain Belief-Propagation decode with selectable
/// check-node kernel. The default-kind wrapper [`bp_decode_generic`]
/// pins `kind = SumProduct` for backward compatibility; embedded
/// callers pick `NormalizedMinSum { alpha: 0.75 }` (or
/// `OffsetMinSum { beta: 0.5 }`) to skip the per-iteration `tanh` /
/// `atanh` cache and use a min-sum approximation instead.
///
/// **min1 / min2 + XOR-sign trick**: for both min-sum kernels the
/// check-node update precomputes `(min1, min2, sign_xor)` per check
/// once per iteration; the per-edge output then picks `min2` if the
/// edge's own |L| matches `min1`, else `min1`. This brings the
/// inner-loop cost down to O(check_degree) instead of the
/// sum-product's O(check_degree²) tanh-cache lookups, before any
/// floating-point savings are counted.
///
/// On WSJT LDPC(174,91) and LDPC(240,101), with `α = 0.75`:
/// threshold loss vs `SumProduct` is sub-0.2 dB on AWGN sweeps —
/// usually invisible at the operating point.
pub fn bp_decode_generic_kind<P: LdpcParams>(
    llr: &[f32],
    ap_mask: Option<&[bool]>,
    max_iter: u32,
    verify: Option<fn(&[u8]) -> bool>,
    kind: BpKind,
) -> Option<BpResult> {
    // One body for both entry points (#417): this used to be a second,
    // hand-kept copy of `bp_decode_generic_kind_with_scratch`'s loop.
    // A fresh scratch is exactly the state the old per-call `vec!`s
    // started from — see `BpScratch::reset`.
    let mut scratch = BpScratch::<P, f32>::new();
    bp_decode_generic_kind_with_scratch::<P>(&mut scratch, llr, ap_mask, max_iter, verify, kind)
}

/// [`bp_decode_generic_kind`] with caller-provided scratch — eliminates
/// the ~9-Vec per-call allocation churn on whichever kernel is actually
/// selected, `SumProduct` included (unlike [`bp_decode_generic_nms_with_scratch`],
/// which only pools the `NormalizedMinSum`/`OffsetMinSum` kernels —
/// `FecOpts::default()`'s `bp_kind` is `SumProduct`, and neither FT4 nor
/// any FST4 sub-mode overrides it, so this is the kernel the generic
/// pipeline's `decode_soft_pooled` (`crate::engine::pipeline`) and
/// FT8's own host-default `bp_step_select` path actually need pooled).
///
/// This is the only copy of the loop: [`bp_decode_generic_kind`] is a
/// shim that builds a fresh scratch and calls it, as
/// [`bp_decode_generic_nms`] already did for the NMS kernel (#417).
/// The kernel overview (min1/min2 + XOR-sign trick, the NMS threshold
/// loss) is on [`bp_decode_generic_kind`]; the per-step notes are in
/// the loop below.
pub fn bp_decode_generic_kind_with_scratch<P: LdpcParams>(
    scratch: &mut BpScratch<P, f32>,
    llr: &[f32],
    ap_mask: Option<&[bool]>,
    max_iter: u32,
    verify: Option<fn(&[u8]) -> bool>,
    kind: BpKind,
) -> Option<BpResult> {
    debug_assert_eq!(llr.len(), P::N, "llr length must equal P::N");
    if let Some(m) = ap_mask {
        debug_assert_eq!(m.len(), P::N, "ap_mask length must equal P::N");
    }

    let n = P::N;
    let m_checks = P::M;
    let k = P::K;
    let max_row = P::MAX_ROW;

    scratch.reset();
    // Every kind reads `c2v_idx`, which is built with `tanhtoc`, so a min-sum kind grows
    // `tanhtoc` too here (2.3 KB for FT8). This function is the `f32` path every protocol's
    // default `FecOpts` takes, the embedded FT4 path included.
    scratch.ensure_tanhtoc();
    let BpScratch {
        tov,
        toc,
        tanhtoc,
        c2v_idx,
        prod_idx,
        min1,
        min2,
        idx_min1,
        sign_xor,
        zn,
        cw,
        stats,
        ..
    } = scratch;

    // Initial messages: each check node receives the raw LLR for the
    // bits it tests.
    for j in 0..m_checks {
        let nrw_j = P::nrw(j) as usize;
        for i in 0..nrw_j {
            let bit = P::nm(j, i) as usize;
            toc[j * max_row + i] = llr[bit];
        }
    }

    let mut ncnt = 0u32;
    let mut nclast = 0u32;

    for iter in 0..=max_iter {
        // Variable-node update: zn = llr + Σ tov, except AP-locked
        // bits hold their LLR fixed.
        for i in 0..n {
            let ap = ap_mask.is_some_and(|mm| mm[i]);
            if !ap {
                let mut sum = 0.0f32;
                for k_ in 0..NCW {
                    sum += tov[i * NCW + k_];
                }
                zn[i] = llr[i] + sum;
            } else {
                zn[i] = llr[i];
            }
        }

        // Hard decisions.
        for i in 0..n {
            cw[i] = if zn[i] > 0.0 { 1 } else { 0 };
        }

        // Count parity-violating checks.
        let mut ncheck = 0u32;
        for i in 0..m_checks {
            let nrw_i = P::nrw(i) as usize;
            let mut parity = 0u8;
            for s in 0..nrw_i {
                parity ^= cw[P::nm(i, s) as usize];
            }
            if parity != 0 {
                ncheck += 1;
            }
        }

        if ncheck == 0 {
            let mut decoded = vec![0u8; k];
            decoded.copy_from_slice(&cw[..k]);
            // No verifier → accept any parity-converged candidate.
            // With a verifier (e.g. CRC-14/24 length-dispatched in
            // Wsjt77Message::verify_info) → accept only on true.
            let accept = match verify {
                Some(f) => f(&decoded),
                None => true,
            };
            if accept {
                let mut hard_errors = 0u32;
                for i in 0..n {
                    if (cw[i] == 1) != (llr[i] > 0.0) {
                        hard_errors += 1;
                    }
                }
                let mut message77 = [0u8; 77];
                message77.copy_from_slice(&decoded[..77]);
                // Codeword is small (174 / 240 bytes); clone instead of
                // moving so the scratch's `cw` Vec stays in the pool.
                stats.add(iter, true);
                return Some(BpResult {
                    message77,
                    info: decoded,
                    codeword: cw.clone(),
                    hard_errors,
                    iterations: iter,
                });
            }
        }

        // Stall detector: same heuristic as the WSJT-X reference.
        if iter > 0 {
            if ncheck < nclast {
                ncnt = 0;
            } else {
                ncnt += 1;
            }
            if ncnt >= 5 && iter >= 10 && ncheck > 15 {
                stats.add(iter, false);
                return None;
            }
        }
        nclast = ncheck;

        // Check-to-variable message update (extrinsic info).
        for j in 0..m_checks {
            let nrw_j = P::nrw(j) as usize;
            for i in 0..nrw_j {
                let ibj = P::nm(j, i) as usize;
                let e = j * max_row + i;
                toc[e] = zn[ibj] - tov[c2v_idx[e] as usize];
            }
        }

        match kind {
            BpKind::SumProduct => {
                // tanh half-message cache.
                // Over every slot, padding included (`toc` is 0 there, so `tanh` is 0): one
                // contiguous loop that vectorises.
                for (t, &c) in tanhtoc.iter_mut().zip(toc.iter()) {
                    *t = tanh_approx(-c / 2.0);
                }

                // Variable-to-check message update via 2·atanh(∏ tanh(L/2)).
                let width = max_row - 1;
                for e in 0..n * NCW {
                    let mut tmn = 1.0f32;
                    for &t in &prod_idx[e * width..(e + 1) * width] {
                        tmn *= tanhtoc[t as usize];
                    }
                    tov[e] = 2.0 * platanh(-tmn);
                }
            }
            BpKind::NormalizedMinSum { .. } | BpKind::OffsetMinSum { .. } => {
                // Min-sum kernel — α / β are pulled below.
                //
                // Pass 1: per check node, compute (min1, min2, idx_min1,
                // sign_xor) over all edges. O(check_degree).
                for i in 0..m_checks {
                    let nrw_i = P::nrw(i) as usize;
                    let mut m1 = f32::INFINITY;
                    let mut m2 = f32::INFINITY;
                    let mut imin = 0_usize;
                    let mut sx = false;
                    for s in 0..nrw_i {
                        let v = toc[i * max_row + s];
                        if v < 0.0 {
                            sx = !sx;
                        }
                        let av = v.abs();
                        if av < m1 {
                            m2 = m1;
                            m1 = av;
                            imin = s;
                        } else if av < m2 {
                            m2 = av;
                        }
                    }
                    min1[i] = m1;
                    min2[i] = m2;
                    idx_min1[i] = imin as u32;
                    sign_xor[i] = sx;
                }

                // Pass 2: per outgoing edge (variable j → check ichk),
                // emit α·sign·min1 (or min2 if this edge owns min1).
                // Sign of this edge's own input is XOR'd out so we get
                // the extrinsic sign-product.
                let alpha_eff = match kind {
                    BpKind::NormalizedMinSum { alpha } => alpha,
                    _ => 1.0,
                };
                let beta = match kind {
                    BpKind::OffsetMinSum { beta } => beta,
                    _ => 0.0,
                };
                let is_offset = matches!(kind, BpKind::OffsetMinSum { .. });

                for j in 0..n {
                    let mn_j = P::mn(j);
                    for k_ in 0..NCW {
                        let ichk = mn_j[k_] as usize;
                        // Locate this edge's slot in the check's row to
                        // pull its own sign + magnitude out.
                        let nrw_ichk = P::nrw(ichk) as usize;
                        let mut my_slot = nrw_ichk; // sentinel
                        for s in 0..nrw_ichk {
                            if P::nm(ichk, s) as usize == j {
                                my_slot = s;
                                break;
                            }
                        }
                        // If for some reason the variable isn't found in
                        // the check (shouldn't happen with well-formed
                        // tables), fall back to min1 + full sign.
                        let my_v = if my_slot < nrw_ichk {
                            toc[ichk * max_row + my_slot]
                        } else {
                            0.0
                        };
                        let my_neg = my_v < 0.0;
                        // Match the SumProduct path's sign convention. WSJT-X
                        // computes `tmn = ∏ tanh(−toc/2)` then `tov = 2 ·
                        // atanh(−tmn)`; algebra gives output sign =
                        // `(−1)^nrw · sign(∏ toc[s≠j])`. The textbook NMS
                        // formula `α · sign(∏) · min` lacks the `(−1)^nrw`
                        // factor, so on odd-row-weight checks (nrw=7 in
                        // LDPC174_91, mixed in LDPC240_101) the unflipped
                        // NMS output disagrees with SP and BP diverges.
                        // XOR'ing in `nrw_ichk & 1` gives the correct sign.
                        let nrw_odd = (nrw_ichk & 1) != 0;
                        let extrinsic_sign_neg = sign_xor[ichk] ^ my_neg ^ nrw_odd;

                        let mag = if my_slot < nrw_ichk && my_slot as u32 == idx_min1[ichk] {
                            min2[ichk]
                        } else {
                            min1[ichk]
                        };

                        let scaled = if is_offset {
                            (mag - beta).max(0.0)
                        } else {
                            alpha_eff * mag
                        };
                        tov[j * NCW + k_] = if extrinsic_sign_neg { -scaled } else { scaled };
                    }
                }
            }
        }
    }

    stats.add(max_iter.saturating_add(1), false);
    None
}

/// WSJT-X `decode240_101`'s OSD fallback does not feed OSD the raw
/// channel LLR — it feeds the running sum `zsum = Σ_{i=0}^{n_iter} zn_i`
/// of the variable-node soft estimate across the *first few* BP
/// iterations (`lib/fst4/decode240_101.f90:51-63`; `zsave(:,iter)` for
/// `iter ∈ {1,2}` when WSJT-X's `maxosd=2`).
///
/// This runs only the `SumProduct` variable/check update (the kernel
/// WSJT-X itself uses for this step) for exactly `n_iter + 1` iterations
/// (`iter = 0..=n_iter`, matching the Fortran's own indexing) and returns
/// the accumulated `zsum` — no convergence check, no early return, no AP
/// mask (callers with an AP hint should not use this; see
/// [`crate::fec::Ldpc240_101`]'s `FecCodec::decode_soft` AP gate).
///
/// Diagnostic measurement (`fst4_diag_zsum_osd` in `tests/fst4_sweep.rs (removed 2026-12-11, in git history)`,
/// issue #146) on FST4-120 near-threshold AWGN trials found this input
/// recovers real additional decodes beyond OSD-on-raw-channel-LLR (35 of
/// 106 OSD-relevant trials) at the cost of only 3 where raw succeeds and
/// this alone would not — feeding check-node-coupled values into OSD's
/// reliability-ordering step breaks OSD's usual independent-reliability
/// assumption in theory, but empirically it recovers more than it loses,
/// matching WSJT-X's own practice. [`crate::fec::Ldpc240_101`]'s
/// `FecCodec::decode_soft` therefore tries this as an *additional* OSD
/// attempt after OSD-on-raw-channel-LLR fails, never as a replacement —
/// that ordering is what makes the 3-trial loss moot (raw already had
/// first try).
pub fn bp_llr_zsum<P: LdpcParams>(llr: &[f32], n_iter: u32) -> Vec<f32> {
    // Shim over the pooled body, as `bp_decode_generic_kind` is (#417).
    let mut scratch = BpScratch::<P, f32>::new();
    bp_llr_zsum_with_scratch::<P>(&mut scratch, llr, n_iter).to_vec()
}

/// [`bp_llr_zsum`] with caller-provided scratch — eliminates the 5-Vec
/// per-call allocation churn (`tov`/`toc`/`tanhtoc`/`zn`/`zsum`) on both
/// this function's call sites: `Ldpc240_101::decode_soft` (every FST4
/// candidate that reaches OSD, via `engine::protocol::BpPooledFec::
/// decode_soft_pooled` — not a doc link since that trait is `pub(crate)`
/// outside the `internal-testing` feature) and FT8's
/// `ft8::decode_block::osd_strategy::try_fallback` (8× per
/// OSD-attempted candidate).
///
/// Returns a borrow of `scratch`'s `zsum` buffer instead of an owned
/// `Vec` — this doesn't just pool the allocation, it eliminates it:
/// [`crate::fec::ldpc::osd::osd_decode_generic`] (FST4's call site)
/// already takes `&[f32]`, so the borrow passes straight through with
/// zero copies. FT8's call site needs a fixed-size array
/// ([`crate::fec::ldpc::osd174_91`]) and still
/// `copy_from_slice`s, but from this borrow instead of from a
/// freshly-heap-allocated `Vec` — 4 of the original 5 allocations
/// still go away there.
pub fn bp_llr_zsum_with_scratch<'s, P: LdpcParams>(
    scratch: &'s mut BpScratch<P, f32>,
    llr: &[f32],
    n_iter: u32,
) -> &'s [f32] {
    bp_llr_zsum_ap_with_scratch::<P>(scratch, llr, None, n_iter)
}

/// [`bp_llr_zsum_with_scratch`] with an a-priori mask: a locked bit keeps its
/// channel/AP value in `zn` every iteration instead of taking the check
/// messages' sum, as `decode174_91.f90` does (`if(apmask(i).ne.1)
/// zn(i)=llr(i)+sum(tov(1:ncw,i)) else zn(i)=llr(i)`). Its OSD is then run on
/// `zsave(:,1)` and `zsave(:,2)` for the AP passes too, not on the raw LLR.
///
/// `ap_mask`, when given, has `P::N` entries.
pub fn bp_llr_zsum_ap_with_scratch<'s, P: LdpcParams>(
    scratch: &'s mut BpScratch<P, f32>,
    llr: &[f32],
    ap_mask: Option<&[bool]>,
    n_iter: u32,
) -> &'s [f32] {
    let n = P::N;
    let m_checks = P::M;
    let max_row = P::MAX_ROW;

    scratch.reset();
    scratch.ensure_tanhtoc();
    scratch.ensure_zsum();
    let BpScratch {
        tov,
        toc,
        tanhtoc,
        c2v_idx,
        prod_idx,
        zn,
        zsum,
        ..
    } = scratch;

    for j in 0..m_checks {
        let nrw_j = P::nrw(j) as usize;
        for i in 0..nrw_j {
            let bit = P::nm(j, i) as usize;
            toc[j * max_row + i] = llr[bit];
        }
    }

    for _iter in 0..=n_iter {
        for i in 0..n {
            if ap_mask.is_some_and(|m| m[i]) {
                zn[i] = llr[i];
                continue;
            }
            let mut sum = 0.0f32;
            for k_ in 0..NCW {
                sum += tov[i * NCW + k_];
            }
            zn[i] = llr[i] + sum;
        }
        for i in 0..n {
            zsum[i] += zn[i];
        }

        // Check-to-variable message update (extrinsic info).
        for j in 0..m_checks {
            let nrw_j = P::nrw(j) as usize;
            for i in 0..nrw_j {
                let ibj = P::nm(j, i) as usize;
                let e = j * max_row + i;
                toc[e] = zn[ibj] - tov[c2v_idx[e] as usize];
            }
        }

        for (t, &c) in tanhtoc.iter_mut().zip(toc.iter()) {
            *t = tanh_approx(-c / 2.0);
        }

        let width = max_row - 1;
        for e in 0..n * NCW {
            let mut tmn = 1.0f32;
            for &t in &prod_idx[e * width..(e + 1) * width] {
                tmn *= tanhtoc[t as usize];
            }
            tov[e] = 2.0 * platanh(-tmn);
        }
    }

    &scratch.zsum
}

/// Backward-compatible LDPC(174,91) BP decode — pins
/// [`bp_decode_generic`] to [`Ldpc174_91Params`]. Used by FT8's
/// bespoke decode loop (which consumes the shared LDPC
/// implementation through [`crate::fec::ldpc`]).
///
/// `llr[i]` follows the convention: positive = bit likely 1, negative
/// = bit likely 0. `ap_mask[i] = true` means the bit's LLR is
/// AP-locked and not updated by BP.
pub fn bp_decode(
    llr: &[f32; LDPC_N],
    ap_mask: Option<&[bool; LDPC_N]>,
    max_iter: u32,
    verify: Option<fn(&[u8]) -> bool>,
) -> Option<BpResult> {
    let ap_slice: Option<&[bool]> = ap_mask.map(|a| a.as_slice());
    bp_decode_generic::<Ldpc174_91Params>(llr.as_slice(), ap_slice, max_iter, verify)
}

/// LDPC(174,91) BP with selectable check-node kernel — same as
/// [`bp_decode`] but accepts a [`BpKind`] for the embedded /
/// FPU-poor min-sum paths.
pub fn bp_decode_kind(
    llr: &[f32; LDPC_N],
    ap_mask: Option<&[bool; LDPC_N]>,
    max_iter: u32,
    verify: Option<fn(&[u8]) -> bool>,
    kind: BpKind,
) -> Option<BpResult> {
    let ap_slice: Option<&[bool]> = ap_mask.map(|a| a.as_slice());
    bp_decode_generic_kind::<Ldpc174_91Params>(llr.as_slice(), ap_slice, max_iter, verify, kind)
}

// ──────────────────────────────────────────────────────────────────────────
// Generic NMS BP — works on any [`LlrScalar`] (`f32` for host / FPU
// targets, `Q11i16` for FPU-less / consistency-focused embedded).
// ──────────────────────────────────────────────────────────────────────────

use crate::engine::scalar::LlrScalar;

/// What the belief-propagation decoders ran on one [`BpScratch`]: the cost of BP in the unit it scales with.
///
/// A **pass** is one round of message updates (the part of an iteration that costs; about 76 000 host instructions for FT8's code through the NMS entry point before its flat edge tables, 37 600 after (BP instructions divided by the passes `BpStats` counted in the same run, three
/// recordings, x86; `ft8dec`'s `bp()` is about 48 500): a decode that converges at iteration `i` ran `i` passes, a stall exit at iteration `i` ran `i`, a call that never converges ran
/// `max_iter + 1`. Counted by [`bp_decode_generic_nms_with_scratch`] (so [`bp_decode_nms_with_scratch`]) and [`bp_decode_generic_kind_with_scratch`]
/// when they run on **this scratch**. **Not counted:** the fresh-scratch entry points (`bp_decode`, `bp_decode_kind`, `bp_decode_generic*`: the scratch,
/// and so the count, is dropped with the call), the `zsum` entry points ([`bp_llr_zsum_with_scratch`], [`bp_llr_zsum_ap_with_scratch`]: they run
/// message-update passes on the caller's scratch and report nothing, so a pooled FEC path that follows a decode with a `zsum` run undercounts), and
/// any BP that runs on another scratch. Plain integer adds, no allocation, no feature: the same on every target. It changes no result. The counters
/// saturate rather than wrap or panic.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[non_exhaustive]
pub struct BpStats {
    /// Decoder calls.
    pub calls: u32,
    /// Calls that ended with a parity-converged word the verifier accepted (every converged word when there is no verifier). Not a count of decoded
    /// candidates: a caller may still drop it (a duplicate, a validity gate).
    pub decoded: u32,
    /// Message-update passes over all the calls.
    pub passes: u64,
    /// OSD fallbacks the caller ran with this scratch (counted by the FT8 staircase when it starts one, **not** by the BP decoders: OSD makes a scratch of its own and its
    /// cost is not in `passes`).
    pub osd_runs: u32,
}

impl BpStats {
    fn add(&mut self, passes: u32, decoded: bool) {
        self.calls = self.calls.saturating_add(1);
        self.decoded = self.decoded.saturating_add(decoded as u32);
        self.passes = self.passes.saturating_add(passes as u64);
    }
}

/// Generic Normalized-Min-Sum Belief-Propagation decode.
///
/// Architectural counterpart of [`bp_decode_generic_kind`]'s NMS
/// branch, generic over the LLR scalar `T`. SumProduct and
/// OffsetMinSum stay f32-only (`tanh` / `atanh` aren't worth
/// quantising); embedded fixed-point callers only ever want NMS
/// anyway.
///
/// Behaviour matches the f32 NMS branch byte-for-byte at the bit
/// level (same convergence path on every AWGN seed I've tested),
/// including the `nrw_odd` extrinsic-sign correction that aligns
/// with WSJT-X's `tanh ∘ atanh` SumProduct convention.
/// Reusable working memory for [`bp_decode_generic_nms_with_scratch`].
///
/// Owns the seven `Vec` buffers that the NMS hot loop used to allocate
/// per call (~12 KB for `T = Q11i16`, ~24 KB for `T = f32` on FT8
/// LDPC(174,91); ~17 KB / ~33 KB on FST4 LDPC(240,101)). One instance
/// amortises N decode calls — `process_candidates_with` holds a single
/// pool across all candidates so all 5 BP calls × ~15 survivors / slot
/// share the same `Vec` backing storage instead of hammering
/// `tlsf_malloc` (the dominant non-DFT cost on Core2 stage 3).
///
/// Generic over the same `P: LdpcParams` + `T: LlrScalar` pair as the
/// decoder itself, so FT8 LDPC(174,91) and FST4/uvpacket LDPC(240,101)
/// each get the right capacity. Capacities are sized once in [`new`],
/// and the internal pre-decode reset is run automatically by every
/// [`bp_decode_generic_nms_with_scratch`] call so callers only need
/// to construct the pool once and reuse it.
///
/// `no_std + alloc` clean — only uses `Vec` + `vec!`.
///
/// [`new`]: BpScratch::new
pub struct BpScratch<P: LdpcParams, T: LlrScalar> {
    tov: Vec<T>,
    toc: Vec<T>,
    /// `SumProduct`-kernel tanh half-message cache — see
    /// [`bp_decode_generic_kind_with_scratch`]. Empty until grown by
    /// [`Self::ensure_tanhtoc`] on first use; callers that only use
    /// [`bp_decode_generic_nms_with_scratch`] pay zero extra bytes.
    /// [`bp_decode_generic_kind_with_scratch`] grows it for every kind, as
    /// it reads `c2v_idx`. Its last slot is `1.0`, the padding `prod_idx`
    /// points at; [`Self::reset`] leaves that slot alone.
    tanhtoc: Vec<T>,
    /// `SumProduct` index tables (built with `tanhtoc`, see [`Self::ensure_tanhtoc`]): for check
    /// edge `j * MAX_ROW + i`, the index into `tov` of the entry the check-to-variable update
    /// subtracts; and for variable edge `(bit * NCW + k)`, the `MAX_ROW - 1` indices into
    /// `tanhtoc` its product runs over, padded with the `1.0` slot. They replace a search over
    /// `mn` and a `bit != j` test per term with the same arithmetic in the same order (a
    /// product by `1.0` is exact), so every message is bit-identical.
    c2v_idx: Vec<u16>,
    prod_idx: Vec<u16>,
    min1: Vec<T>,
    min2: Vec<T>,
    idx_min1: Vec<u32>,
    sign_xor: Vec<bool>,
    zn: Vec<T::Wide>,
    cw: Vec<u8>,
    /// [`bp_llr_zsum_with_scratch`]-only running sum. Empty until grown
    /// by [`Self::ensure_zsum`] on first use; callers that never reach
    /// the zsum-seeded OSD retry pay zero extra bytes.
    zsum: Vec<T::Wide>,
    /// What the NMS and kind decoders have run on this scratch: [`BpStats`].
    stats: BpStats,
    /// The FT8 OSD fallback's memory, made on its first use ([`Self::osd_work`]).
    #[cfg(any(feature = "fft-rustfft", feature = "osd"))]
    osd_work: Option<Box<super::osd_emb::OsdWork>>,
    _p: core::marker::PhantomData<P>,
}

impl<P: LdpcParams, T: LlrScalar> core::fmt::Debug for BpScratch<P, T> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("BpScratch").finish_non_exhaustive()
    }
}

impl<P: LdpcParams, T: LlrScalar> BpScratch<P, T> {
    /// Note that the caller started an OSD fallback on a candidate decoded with this scratch ([`BpStats::osd_runs`]).
    #[cfg(any(feature = "fft-rustfft", feature = "osd"))]
    pub(crate) fn note_osd_run(&mut self) {
        self.stats.osd_runs = self.stats.osd_runs.saturating_add(1);
    }

    /// Allocate the seven scratch buffers at the right capacities for
    /// `P`. Single instance can be reused across many BP calls.
    /// `tanhtoc`/`zsum` start empty — grown lazily on first use by the
    /// (private) `ensure_tanhtoc`/`ensure_zsum` helpers.
    pub fn new() -> Self {
        let n = P::N;
        let m_checks = P::M;
        let max_row = P::MAX_ROW;
        Self {
            tov: vec![T::ZERO; n * NCW],
            toc: vec![T::ZERO; m_checks * max_row],
            tanhtoc: Vec::new(),
            c2v_idx: Vec::new(),
            prod_idx: Vec::new(),
            min1: vec![T::POS_INF_LIKE; m_checks],
            min2: vec![T::POS_INF_LIKE; m_checks],
            idx_min1: vec![0u32; m_checks],
            sign_xor: vec![false; m_checks],
            zn: vec![T::wide_zero(); n],
            cw: vec![0u8; n],
            zsum: Vec::new(),
            stats: BpStats::default(),
            #[cfg(any(feature = "fft-rustfft", feature = "osd"))]
            osd_work: None,
            _p: core::marker::PhantomData,
        }
    }

    /// The OSD fallback's memory (the OSD's own scratch and the f32 BP scratch for its `zsave` inputs), allocated on the first call and kept.
    #[cfg(any(feature = "fft-rustfft", feature = "osd"))]
    pub(crate) fn osd_work(&mut self) -> &mut super::osd_emb::OsdWork {
        self.osd_work
            .get_or_insert_with(|| Box::new(super::osd_emb::OsdWork::new()))
    }

    /// What the decoders have run on this scratch since it was made or since [`take_stats`](Self::take_stats).
    pub fn stats(&self) -> BpStats {
        self.stats
    }

    /// [`stats`](Self::stats), and start counting from zero again.
    pub fn take_stats(&mut self) -> BpStats {
        core::mem::take(&mut self.stats)
    }

    /// Re-establish the pre-loop state of a fresh allocation. Matches
    /// the `vec![…; cap]` initialisers of the pre-pool implementation
    /// byte-for-byte so the inner algorithm's behaviour is unchanged.
    /// `zn` / `cw` are written unconditionally on every iter so they
    /// don't need resetting; everything else does.
    #[inline]
    fn reset(&mut self) {
        for v in self.tov.iter_mut() {
            *v = T::ZERO;
        }
        for v in self.toc.iter_mut() {
            *v = T::ZERO;
        }
        // Only touch tanhtoc once it's actually been grown — matches
        // toc's semantics (every valid index gets unconditionally
        // overwritten before it's read each iteration; this reset is
        // defensive, matching toc's, not load-bearing).
        let tanh_edges = P::M * P::MAX_ROW;
        for v in self.tanhtoc.iter_mut().take(tanh_edges) {
            *v = T::ZERO;
        }
        for v in self.min1.iter_mut() {
            *v = T::POS_INF_LIKE;
        }
        for v in self.min2.iter_mut() {
            *v = T::POS_INF_LIKE;
        }
        for v in self.idx_min1.iter_mut() {
            *v = 0;
        }
        for v in self.sign_xor.iter_mut() {
            *v = false;
        }
    }

    /// Grow `tanhtoc` to its required capacity on first use. No-op on
    /// subsequent calls (capacity is fixed by `P`, and every element is
    /// unconditionally overwritten before being read each iteration —
    /// see [`Self::reset`]'s comment).
    #[inline]
    pub(crate) fn ensure_tanhtoc(&mut self) {
        // The tables hold indices as `u16`: every index must fit.
        const {
            assert!(P::M * P::MAX_ROW < u16::MAX as usize);
            assert!(P::N * NCW < u16::MAX as usize);
        }
        if self.tanhtoc.is_empty() {
            // One slot past the edges holds `1.0`: the padding of `prod_idx`.
            self.tanhtoc = vec![T::ZERO; P::M * P::MAX_ROW + 1];
            let one_slot = P::M * P::MAX_ROW;
            self.tanhtoc[one_slot] = T::from_f32(1.0);
            let mut c2v = vec![0u16; P::M * P::MAX_ROW];
            for j in 0..P::M {
                for i in 0..P::nrw(j) as usize {
                    let ibj = P::nm(j, i) as usize;
                    let mut found = None;
                    for (kk, &c) in P::mn(ibj).iter().enumerate() {
                        if c as usize == j {
                            debug_assert!(found.is_none(), "bit {ibj} in check {j} twice");
                            found = Some(ibj * NCW + kk);
                        }
                    }
                    c2v[j * P::MAX_ROW + i] = found.expect("bit not in its check's mn") as u16;
                }
            }
            let width = P::MAX_ROW - 1;
            let mut prod = vec![one_slot as u16; P::N * NCW * width];
            for j in 0..P::N {
                for (k_, &c) in P::mn(j).iter().enumerate() {
                    let ichk = c as usize;
                    let mut q = 0;
                    for s in 0..P::nrw(ichk) as usize {
                        if P::nm(ichk, s) as usize != j {
                            prod[(j * NCW + k_) * width + q] = (ichk * P::MAX_ROW + s) as u16;
                            q += 1;
                        }
                    }
                }
            }
            self.c2v_idx = c2v;
            self.prod_idx = prod;
        }
    }

    /// Grow `zsum` to its required capacity on first use, and zero it
    /// on every call — unlike `tanhtoc`, `zsum` is an accumulator that
    /// must start fresh each [`bp_llr_zsum_with_scratch`] call, not a
    /// fully-overwritten-per-iteration buffer.
    #[inline]
    pub(crate) fn ensure_zsum(&mut self) {
        if self.zsum.is_empty() {
            self.zsum = vec![T::wide_zero(); P::N];
        } else {
            for v in self.zsum.iter_mut() {
                *v = T::wide_zero();
            }
        }
    }
}

impl<P: LdpcParams, T: LlrScalar> Default for BpScratch<P, T> {
    fn default() -> Self {
        Self::new()
    }
}

/// Allocate-per-call shim over [`bp_decode_generic_nms_with_scratch`]
/// for callers that don't (yet) thread a [`BpScratch`] through. New
/// code on the embedded hot path should prefer the `_with_scratch`
/// variant — see the FT8 stage-3 driver in
/// `ft8::decode_block::process_candidates_with`.
pub fn bp_decode_generic_nms<P: LdpcParams, T: LlrScalar>(
    llr: &[T],
    ap_mask: Option<&[bool]>,
    max_iter: u32,
    verify: Option<fn(&[u8]) -> bool>,
    alpha: f32,
) -> Option<BpResult> {
    let mut scratch = BpScratch::<P, T>::new();
    bp_decode_generic_nms_with_scratch::<P, T>(&mut scratch, llr, ap_mask, max_iter, verify, alpha)
}

/// [`bp_decode_generic_nms`] with caller-provided scratch — eliminates
/// the per-call ~12 KB allocation churn on the BP staircase hot path.
pub fn bp_decode_generic_nms_with_scratch<P: LdpcParams, T: LlrScalar>(
    scratch: &mut BpScratch<P, T>,
    llr: &[T],
    ap_mask: Option<&[bool]>,
    max_iter: u32,
    verify: Option<fn(&[u8]) -> bool>,
    alpha: f32,
) -> Option<BpResult> {
    debug_assert_eq!(llr.len(), P::N);
    if let Some(m) = ap_mask {
        debug_assert_eq!(m.len(), P::N);
    }

    let n = P::N;
    let m_checks = P::M;
    let k = P::K;
    let max_row = P::MAX_ROW;

    scratch.reset();
    let edges = P::NMS_EDGES;
    let (c2v_idx, nm_flat, nrw_flat, v2c_e, v2c_chk) = (
        edges.c2v,
        edges.nm_flat,
        edges.nrw,
        edges.v2c_e,
        edges.v2c_chk,
    );
    let BpScratch {
        tov,
        toc,
        min1,
        min2,
        idx_min1,
        sign_xor,
        zn,
        cw,
        stats,
        ..
    } = scratch;

    // The lengths the unchecked reads below rely on. The scratch's and `llr`'s are checked once; the edge tables' (`P::NMS_EDGES`) are compile-time facts, and so is their
    // *content* (`edge_arrays` asserts at compile time every index in range of the array it indexes, every row weight at most `MAX_ROW`, and every check once in a bit's list).
    const {
        assert!(P::NMS_EDGES.nm_flat.len() == P::M * P::MAX_ROW);
        assert!(P::NMS_EDGES.c2v.len() == P::M * P::MAX_ROW);
        assert!(P::NMS_EDGES.nrw.len() == P::M);
        assert!(P::NMS_EDGES.v2c_e.len() == P::N * NCW);
        assert!(P::NMS_EDGES.v2c_chk.len() == P::N * NCW);
    }
    assert!(
        llr.len() == n
            && tov.len() == n * NCW
            && zn.len() == n
            && cw.len() == n
            && toc.len() == m_checks * max_row
            && min1.len() == m_checks
            && min2.len() == m_checks
            && idx_min1.len() == m_checks
            && sign_xor.len() == m_checks,
        "BpScratch / llr lengths"
    );
    // SAFETY (all `at!` / `set!` below): the index is either an affine loop variable bounded by the lengths asserted above (a check's edges are `j * max_row + i` with
    // `i < nrw[j] <= MAX_ROW`), or an entry of an edge table whose entries `edge_arrays` has checked, when the table is built at compile time, to be less than the length of the
    // array it is used on (`nm_flat` < n, `c2v` < n * NCW, `v2c_e` < m * max_row, `v2c_chk` < m).
    // (`edge_arrays` is given the row width `R` as a literal and the decoder uses `P::MAX_ROW`: they are the same number because `edge_arrays` asserts `ER == M * R` and the inline
    // `const {}` above asserts `nm_flat.len() == P::M * P::MAX_ROW`, which is what `j * max_row + i < len` relies on.)
    macro_rules! at {
        ($s:expr, $i:expr) => {{
            let i = $i;
            debug_assert!(i < $s.len());
            unsafe { *$s.get_unchecked(i) }
        }};
    }
    macro_rules! set {
        ($s:expr, $i:expr, $v:expr) => {{
            let i = $i;
            debug_assert!(i < $s.len());
            *unsafe { $s.get_unchecked_mut(i) } = $v;
        }};
    }

    // Initial messages: each check edge carries the bit's raw LLR.
    for j in 0..m_checks {
        let nrw_j = at!(nrw_flat, j) as usize;
        for i in 0..nrw_j {
            let e = j * max_row + i;
            set!(toc, e, at!(llr, at!(nm_flat, e) as usize));
        }
    }

    let mut ncnt = 0u32;
    let mut nclast = 0u32;

    for iter in 0..=max_iter {
        // Variable-node belief sum. The wide accumulator avoids
        // overflow when summing 1 LLR + NCW=3 tov entries.
        match ap_mask {
            None => {
                for ((z, &l), t) in zn.iter_mut().zip(llr).zip(tov.as_chunks::<NCW>().0) {
                    let mut sum = l.to_wide();
                    for &v in t {
                        sum = T::wide_add(sum, v.to_wide());
                    }
                    *z = sum;
                }
            }
            Some(mm) => {
                for i in 0..n {
                    if !mm[i] {
                        let mut sum = llr[i].to_wide();
                        for k_ in 0..NCW {
                            sum = T::wide_add(sum, tov[i * NCW + k_].to_wide());
                        }
                        zn[i] = sum;
                    } else {
                        zn[i] = llr[i].to_wide();
                    }
                }
            }
        }

        // Hard decisions from sign of belief.
        for (c, &z) in cw.iter_mut().zip(zn.iter()) {
            *c = if T::wide_is_positive(z) { 1 } else { 0 };
        }

        // Parity check.
        let mut ncheck = 0u32;
        for i in 0..m_checks {
            let nrw_i = at!(nrw_flat, i) as usize;
            let mut parity = 0u8;
            for s in 0..nrw_i {
                parity ^= at!(cw, at!(nm_flat, i * max_row + s) as usize);
            }
            if parity != 0 {
                ncheck += 1;
            }
        }

        if ncheck == 0 {
            let mut decoded = vec![0u8; k];
            decoded.copy_from_slice(&cw[..k]);
            let accept = match verify {
                Some(f) => f(&decoded),
                None => true,
            };
            if accept {
                let mut hard_errors = 0u32;
                for i in 0..n {
                    // Hard error iff hard decision (cw) disagrees with
                    // the LLR's sign. Mirrors the f32 path's
                    // `(cw[i] == 1) != (llr[i] > 0)`.
                    let llr_says_one = !llr[i].is_negative();
                    if (cw[i] == 1) != llr_says_one {
                        hard_errors += 1;
                    }
                }
                let mut message77 = [0u8; 77];
                message77.copy_from_slice(&decoded[..77]);
                // Codeword is small (174 / 240 bytes); clone instead
                // of moving so the scratch's `cw` Vec stays in the pool
                // for the next call.
                stats.add(iter, true);
                return Some(BpResult {
                    message77,
                    info: decoded,
                    codeword: cw.clone(),
                    hard_errors,
                    iterations: iter,
                });
            }
        }

        // Stall detector — same heuristic as the f32 SumProduct path.
        if iter > 0 {
            if ncheck < nclast {
                ncnt = 0;
            } else {
                ncnt += 1;
            }
            if ncnt >= 5 && iter >= 10 && ncheck > 15 {
                stats.add(iter, false);
                return None;
            }
        }
        nclast = ncheck;

        // Variable-to-check messages: subtract own contribution. `c2v_idx[e]` is the one `tov` entry of the bit that belongs to this check
        // (a check is in a bit's list once), the entry the search over the bit's three checks used to find.
        for j in 0..m_checks {
            let nrw_j = at!(nrw_flat, j) as usize;
            for e in j * max_row..j * max_row + nrw_j {
                let msg = T::wide_sub(
                    at!(zn, at!(nm_flat, e) as usize),
                    at!(tov, at!(c2v_idx, e) as usize).to_wide(),
                );
                set!(toc, e, T::from_wide_sat(msg));
            }
        }

        // Min-sum kernel: per check node compute the two smallest |toc|.
        for (i, row) in toc.chunks_exact(max_row).enumerate() {
            let nrw_i = at!(nrw_flat, i) as usize;
            let mut m1 = T::POS_INF_LIKE;
            let mut m2 = T::POS_INF_LIKE;
            let mut imin = 0_usize;
            let mut sx = false;
            for (s, &v) in row[..nrw_i].iter().enumerate() {
                if v.is_negative() {
                    sx = !sx;
                }
                let av = v.abs_sat();
                if av.lt_total(m1) {
                    m2 = m1;
                    m1 = av;
                    imin = s;
                } else if av.lt_total(m2) {
                    m2 = av;
                }
            }
            set!(min1, i, m1);
            set!(min2, i, m2);
            set!(idx_min1, i, imin as u32);
            set!(sign_xor, i, sx);
        }

        // Per-edge check-to-variable update with α scaling (NMS). `v2c_e[v]` is the edge's place on the check side (`check * MAX_ROW + slot`), found once instead of
        // by a search over the check's row on every pass.
        for (v, t) in tov.iter_mut().enumerate() {
            let ichk = at!(v2c_chk, v) as usize;
            let e = at!(v2c_e, v) as usize;
            let my_slot = e - ichk * max_row;
            let my_neg = at!(toc, e).is_negative();
            let nrw_odd = (at!(nrw_flat, ichk) & 1) != 0;
            let extrinsic_sign_neg = at!(sign_xor, ichk) ^ my_neg ^ nrw_odd;

            let mag = if my_slot as u32 == at!(idx_min1, ichk) {
                at!(min2, ichk)
            } else {
                at!(min1, ichk)
            };

            let scaled = mag.mul_alpha(alpha);
            *t = if extrinsic_sign_neg {
                scaled.neg_sat()
            } else {
                scaled
            };
        }
    }

    stats.add(max_iter.saturating_add(1), false);
    None
}

/// LDPC(174,91) BP NMS with caller-provided scratch. Lets the FT8 stage-3 driver instantiate
/// one [`BpScratch`] per slot and reuse it across all 5 BP calls × ~15
/// surviving candidates, saving ~900 KB of `tlsf_malloc` traffic per
/// slot on Core2.
pub fn bp_decode_nms_with_scratch<T: LlrScalar>(
    scratch: &mut BpScratch<Ldpc174_91Params, T>,
    llr: &[T; LDPC_N],
    ap_mask: Option<&[bool; LDPC_N]>,
    max_iter: u32,
    verify: Option<fn(&[u8]) -> bool>,
    alpha: f32,
) -> Option<BpResult> {
    let ap_slice: Option<&[bool]> = ap_mask.map(|a| a.as_slice());
    bp_decode_generic_nms_with_scratch::<Ldpc174_91Params, T>(
        scratch,
        llr.as_slice(),
        ap_slice,
        max_iter,
        verify,
        alpha,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    /// `tanh_approx` stays within 4e-7 of the exact `tanh` over the range BP reaches and beyond,
    /// is odd, and saturates at +-1.
    #[test]
    fn tanh_approx_matches_tanh() {
        // Every f32 in [0, 9] was checked once (#761): max 4.95e-7 at 5.7797. Here: that point,
        // a 1e-5 grid over [-10, 10], oddness and the clamp to [-1, 1].
        let worst_x = 5.779_699_3f32;
        let at_worst = (tanh_approx(worst_x) as f64 - (worst_x as f64).tanh()).abs();
        assert!(
            at_worst > 4.0e-7 && at_worst < 5.0e-7,
            "at x={worst_x}: {at_worst:e}"
        );
        let mut worst = 0.0f64;
        let mut i = -1_000_000i32;
        while i <= 1_000_000 {
            let x = i as f32 * 1.0e-5;
            let a = tanh_approx(x);
            worst = worst.max((a as f64 - (x as f64).tanh()).abs());
            assert_eq!(tanh_approx(-x), -a);
            assert!(a.abs() <= 1.0, "tanh_approx({x}) = {a}");
            i += 1;
        }
        assert!(worst < 5.0e-7, "max abs error {worst:e}");
        assert_eq!(tanh_approx(0.0), 0.0);
        assert_eq!(tanh_approx(7.95), 1.0);
        assert_eq!(tanh_approx(50.0), 1.0);
        assert_eq!(tanh_approx(-50.0), -1.0);
    }

    /// The `SumProduct` index tables against the searches they replaced (`mn` for the edge to
    /// subtract, `bit != j` for each product term), for every code that reaches the kernel.
    fn check_sp_tables<P: LdpcParams>() {
        let mut s = BpScratch::<P, f32>::new();
        s.ensure_tanhtoc();
        let one_slot = P::M * P::MAX_ROW;
        assert_eq!(s.tanhtoc.len(), one_slot + 1);
        assert_eq!(s.tanhtoc[one_slot], 1.0);
        s.reset();
        assert_eq!(s.tanhtoc[one_slot], 1.0, "reset must keep the 1.0 slot");
        for j in 0..P::M {
            for i in 0..P::nrw(j) as usize {
                let ibj = P::nm(j, i) as usize;
                let want: Vec<usize> = (0..NCW)
                    .filter(|&kk| P::mn(ibj)[kk] as usize == j)
                    .map(|kk| ibj * NCW + kk)
                    .collect();
                assert_eq!(want.len(), 1, "check {j} slot {i}");
                assert_eq!(s.c2v_idx[j * P::MAX_ROW + i] as usize, want[0]);
            }
        }
        let width = P::MAX_ROW - 1;
        for j in 0..P::N {
            for k_ in 0..NCW {
                let ichk = P::mn(j)[k_] as usize;
                let mut want: Vec<usize> = (0..P::nrw(ichk) as usize)
                    .filter(|&s_| P::nm(ichk, s_) as usize != j)
                    .map(|s_| ichk * P::MAX_ROW + s_)
                    .collect();
                want.resize(width, one_slot);
                let got: Vec<usize> = s.prod_idx[(j * NCW + k_) * width..][..width]
                    .iter()
                    .map(|&t| t as usize)
                    .collect();
                assert_eq!(got, want, "bit {j} edge {k_}");
            }
        }
    }

    #[test]
    fn sum_product_tables_match_the_searches() {
        check_sp_tables::<Ldpc174_91Params>();
        check_sp_tables::<super::super::params::Ldpc240_101Params>();
        check_sp_tables::<super::super::params::Ldpc240_74Params>();
        check_sp_tables::<super::super::params::Ldpc128_90Params>();
    }

    #[test]
    fn decode_perfect_llr_all_zeros() {
        let llr = [10.0f32; 174];
        let _result = bp_decode(&llr, None, 30, None);
    }

    #[test]
    fn crc14_known_vector() {
        assert_eq!(crc14(&[0u8; 12]), 0);
    }

    /// Deterministic pseudo-random LLR vectors (no external RNG dep) —
    /// varied enough to exercise both convergence and non-convergence
    /// across the scratch-vs-non-scratch equivalence checks below.
    fn synth_llr(n: usize, seed: u32) -> Vec<f32> {
        let mut state = seed.wrapping_mul(2654435761).wrapping_add(1);
        (0..n)
            .map(|_| {
                state = state.wrapping_mul(1103515245).wrapping_add(12345);
                // Map to roughly [-8.0, 8.0], a realistic LLR magnitude range.
                ((state >> 8) as f32 / (1u32 << 24) as f32) * 16.0 - 8.0
            })
            .collect()
    }

    /// A scratch reused across calls must decode exactly as a fresh one.
    /// Since #417 [`bp_decode_generic_kind`] *is* the fresh-scratch
    /// call, so this pins `BpScratch::reset`: the one scratch here
    /// carries state from every previous seed into the next.
    #[test]
    fn scratch_bp_matches_unpooled_sum_product() {
        let mut scratch = BpScratch::<Ldpc174_91Params, f32>::new();
        for seed in 0..8u32 {
            let llr = synth_llr(174, seed);
            let expected = bp_decode_generic_kind::<Ldpc174_91Params>(
                &llr,
                None,
                30,
                None,
                BpKind::SumProduct,
            );
            let actual = bp_decode_generic_kind_with_scratch::<Ldpc174_91Params>(
                &mut scratch,
                &llr,
                None,
                30,
                None,
                BpKind::SumProduct,
            );
            match (expected, actual) {
                (None, None) => {}
                (Some(e), Some(a)) => {
                    assert_eq!(e.info, a.info, "seed {seed}: info mismatch");
                    assert_eq!(e.codeword, a.codeword, "seed {seed}: codeword mismatch");
                    assert_eq!(
                        e.hard_errors, a.hard_errors,
                        "seed {seed}: hard_errors mismatch"
                    );
                    assert_eq!(
                        e.iterations, a.iterations,
                        "seed {seed}: iterations mismatch"
                    );
                }
                (e, a) => panic!(
                    "seed {seed}: convergence mismatch — unpooled={}, pooled={}",
                    e.is_some(),
                    a.is_some()
                ),
            }
        }
    }

    /// Same reuse check for the `NormalizedMinSum` kernel, which reads the
    /// `c2v_idx` table built with `tanhtoc` (grown for every kind since #761).
    #[test]
    fn scratch_bp_matches_unpooled_normalized_min_sum() {
        let mut scratch = BpScratch::<Ldpc174_91Params, f32>::new();
        let kind = BpKind::NormalizedMinSum { alpha: 0.75 };
        for seed in 0..8u32 {
            let llr = synth_llr(174, seed);
            let expected = bp_decode_generic_kind::<Ldpc174_91Params>(&llr, None, 30, None, kind);
            let actual = bp_decode_generic_kind_with_scratch::<Ldpc174_91Params>(
                &mut scratch,
                &llr,
                None,
                30,
                None,
                kind,
            );
            match (expected, actual) {
                (None, None) => {}
                (Some(e), Some(a)) => {
                    assert_eq!(e.info, a.info, "seed {seed}: info mismatch");
                    assert_eq!(
                        e.hard_errors, a.hard_errors,
                        "seed {seed}: hard_errors mismatch"
                    );
                }
                (e, a) => panic!(
                    "seed {seed}: convergence mismatch — unpooled={}, pooled={}",
                    e.is_some(),
                    a.is_some()
                ),
            }
        }
    }

    /// A reused scratch must give the same `zsum` as a fresh one
    /// ([`bp_llr_zsum`] since #417). Checks `ensure_zsum`'s
    /// re-zero-on-reuse path, not just first use.
    #[test]
    fn scratch_zsum_matches_unpooled() {
        let mut scratch = BpScratch::<Ldpc174_91Params, f32>::new();
        for seed in 0..5u32 {
            let llr = synth_llr(174, seed);
            let expected = bp_llr_zsum::<Ldpc174_91Params>(&llr, 2);
            let actual = bp_llr_zsum_with_scratch::<Ldpc174_91Params>(&mut scratch, &llr, 2);
            assert_eq!(expected, actual, "seed {seed}: zsum mismatch");
        }
    }

    /// `BpStats` counts the message-update passes a call ran: a call that decodes at iteration `i` ran `i`, one that never does ran `max_iter + 1`, a stall exit
    /// at iteration `s` ran `s`. **Fails if** a counter is off by one at the decode exit or the end of the loop (exact values), counts a call twice, or the
    /// kinds disagree about what a pass is; the stall exit has its own pinned table (`bp_stats_stall_exit_counts_the_iteration_it_stopped_at`), and a verifier that rejects a converged word is checked too.
    #[test]
    fn bp_stats_count_the_passes_each_call_ran() {
        // all-zero codeword, strong LLRs (LLR < 0 is bit 0): converges before any message passes
        let clean = vec![-10.0f32; 174];
        // the same with 6 weak wrong bits: converges after some passes (or not; the stats must say what the result says)
        let mut dirty = vec![-6.0f32; 174];
        for i in [3usize, 40, 77, 101, 130, 160] {
            dirty[i] = 3.0;
        }
        let mut inputs: Vec<Vec<f32>> = vec![clean, dirty];
        inputs.extend((0..8u32).map(|seed| synth_llr(174, seed)));
        let kinds = [BpKind::SumProduct, BpKind::NormalizedMinSum { alpha: 0.8 }];
        let mut scratch = BpScratch::<Ldpc174_91Params, f32>::new();
        let mut seen_end_of_loop = false;
        let mut seen_decode = false;
        for (n, llr) in inputs.iter().enumerate() {
            for (k, kind) in kinds.iter().enumerate() {
                let r = bp_decode_generic_kind_with_scratch::<Ldpc174_91Params>(
                    &mut scratch,
                    llr,
                    None,
                    30,
                    None,
                    *kind,
                );
                let st = scratch.take_stats();
                assert_eq!(st.calls, 1, "input {n} kind {k}: one call");
                assert_eq!(
                    st.decoded,
                    r.is_some() as u32,
                    "input {n} kind {k}: decoded"
                );
                match &r {
                    Some(res) => {
                        assert_eq!(
                            st.passes, res.iterations as u64,
                            "input {n} kind {k}: a decode's passes are its iterations"
                        );
                        seen_decode = true;
                    }
                    None => {
                        assert!(
                            (10..=31).contains(&st.passes),
                            "input {n} kind {k}: a failure ran {} passes",
                            st.passes
                        );
                        seen_end_of_loop |= st.passes == 31;
                    }
                }
            }
        }
        assert!(seen_decode, "the inputs include a decode");
        assert!(
            seen_end_of_loop,
            "the inputs include a call that runs to the end of the loop"
        );
        // the NMS entry point counts the same way
        let r = bp_decode_generic_nms_with_scratch::<Ldpc174_91Params, f32>(
            &mut scratch,
            &inputs[0],
            None,
            30,
            None,
            0.8,
        );
        let st = scratch.take_stats();
        assert_eq!(
            (st.calls, st.decoded, st.passes),
            (1, 1, r.unwrap().iterations as u64)
        );
        // totals accumulate over calls and `take_stats` starts again from zero
        for llr in &inputs {
            let _ = bp_decode_generic_nms_with_scratch::<Ldpc174_91Params, f32>(
                &mut scratch,
                llr,
                None,
                30,
                None,
                0.8,
            );
        }
        let total = scratch.stats();
        assert_eq!(total.calls, inputs.len() as u32);
        assert!(total.passes > 0);
        assert_eq!(scratch.take_stats(), total);
        assert_eq!(scratch.stats(), BpStats::default());
    }

    /// The passes a **stall exit** counts, pinned: for `synth_llr(174, seed)`, seeds 0..40, `max_iter` 30, the call that stops on the stall rule at iteration `s` counts `s`
    /// (the table lists every seed that stalls, with `s`; every other seed decodes or runs to the end, 31). The values are the iteration the code stops at,
    /// read from the stall rule (`ncnt >= 5 && iter >= 10 && ncheck > 15`) and the exit's position before the message update, as the review of the counter
    /// did; the check against the end of the loop is not used because it is circular (an off-by-one at the stall exit moves both sides together). **Fails if**
    /// the stall exit of the kind decoder (SumProduct, NormalizedMinSum) or of the NMS entry point counts anything but that iteration, or if the rule moves.
    #[test]
    fn bp_stats_stall_exit_counts_the_iteration_it_stopped_at() {
        const SUM_PRODUCT: [(u32, u64); 12] = [
            (1, 12),
            (2, 14),
            (4, 28),
            (11, 21),
            (13, 11),
            (19, 18),
            (21, 15),
            (22, 28),
            (29, 26),
            (33, 30),
            (34, 18),
            (37, 29),
        ];
        const NMS: [(u32, u64); 10] = [
            (1, 29),
            (7, 17),
            (9, 22),
            (10, 14),
            (11, 12),
            (12, 20),
            (19, 16),
            (25, 23),
            (26, 23),
            (35, 29),
        ];
        type Run<'a> = &'a dyn Fn(&[f32], &mut BpScratch<Ldpc174_91Params, f32>) -> bool;
        let stalls = |run: Run<'_>| -> Vec<(u32, u64)> {
            let mut out = Vec::new();
            for seed in 0..40u32 {
                let llr = synth_llr(174, seed);
                let mut sc = BpScratch::<Ldpc174_91Params, f32>::new();
                let decoded = run(&llr, &mut sc);
                let passes = sc.take_stats().passes;
                if !decoded && passes < 31 {
                    out.push((seed, passes));
                }
            }
            out
        };
        let sum = stalls(&|llr, sc| {
            bp_decode_generic_kind_with_scratch::<Ldpc174_91Params>(
                sc,
                llr,
                None,
                30,
                None,
                BpKind::SumProduct,
            )
            .is_some()
        });
        assert_eq!(sum, SUM_PRODUCT, "SumProduct stall exits");
        let kind_nms = stalls(&|llr, sc| {
            bp_decode_generic_kind_with_scratch::<Ldpc174_91Params>(
                sc,
                llr,
                None,
                30,
                None,
                BpKind::NormalizedMinSum { alpha: 0.8 },
            )
            .is_some()
        });
        assert_eq!(kind_nms, NMS, "NormalizedMinSum (kind decoder) stall exits");
        let nms = stalls(&|llr, sc| {
            bp_decode_generic_nms_with_scratch::<Ldpc174_91Params, f32>(
                sc, llr, None, 30, None, 0.8,
            )
            .is_some()
        });
        assert_eq!(nms, NMS, "NMS entry point stall exits");
    }

    /// A parity-converged word the verifier rejects is not a decode: the loop goes on, the call counts once, at its later exit. **Fails if** such a call
    /// counts as decoded, counts twice, or stops counting passes at the rejection.
    #[test]
    fn bp_stats_a_rejected_converged_word_is_not_a_decode() {
        let clean = vec![-10.0f32; 174];
        let mut sc = BpScratch::<Ldpc174_91Params, f32>::new();
        let r = bp_decode_generic_nms_with_scratch::<Ldpc174_91Params, f32>(
            &mut sc,
            &clean,
            None,
            30,
            Some(|_| false),
            0.8,
        );
        assert!(r.is_none());
        let st = sc.take_stats();
        assert_eq!((st.calls, st.decoded), (1, 0));
        assert_eq!(
            st.passes, 31,
            "ncheck stays 0, so no stall: the loop runs to its end"
        );
    }

    /// With `max_iter` 7 the stall rule (`iter >= 10`) cannot fire, so a call that does not decode runs to the end of the loop and counts `max_iter + 1 = 8`, in the kind
    /// decoder (both kernels) and in the NMS entry point. **Fails if** the loop-end exit of either decoder counts anything else.
    #[test]
    fn bp_stats_loop_end_counts_max_iter_plus_one() {
        let mut seen = [0usize; 3];
        for seed in 0..20u32 {
            let llr = synth_llr(174, seed);
            for (k, kind) in [BpKind::SumProduct, BpKind::NormalizedMinSum { alpha: 0.8 }]
                .into_iter()
                .enumerate()
            {
                let mut sc = BpScratch::<Ldpc174_91Params, f32>::new();
                if bp_decode_generic_kind_with_scratch::<Ldpc174_91Params>(
                    &mut sc, &llr, None, 7, None, kind,
                )
                .is_none()
                {
                    assert_eq!(sc.take_stats().passes, 8, "kind {k} seed {seed}");
                    seen[k] += 1;
                }
            }
            let mut sc = BpScratch::<Ldpc174_91Params, f32>::new();
            if bp_decode_generic_nms_with_scratch::<Ldpc174_91Params, f32>(
                &mut sc, &llr, None, 7, None, 0.8,
            )
            .is_none()
            {
                assert_eq!(sc.take_stats().passes, 8, "nms seed {seed}");
                seen[2] += 1;
            }
        }
        assert!(
            seen.iter().all(|&n| n >= 5),
            "every decoder needs failing inputs here: {seen:?}"
        );
    }

    /// The NMS decoder as it was before its edge tables (a search over the check's row and over the bit's three checks on every pass): the reference the flat-table decoder is checked against.
    fn nms_reference<P: LdpcParams, T: LlrScalar>(
        scratch: &mut BpScratch<P, T>,
        llr: &[T],
        ap_mask: Option<&[bool]>,
        max_iter: u32,
        verify: Option<fn(&[u8]) -> bool>,
        alpha: f32,
    ) -> Option<BpResult> {
        debug_assert_eq!(llr.len(), P::N);
        if let Some(m) = ap_mask {
            debug_assert_eq!(m.len(), P::N);
        }

        let n = P::N;
        let m_checks = P::M;
        let k = P::K;
        let max_row = P::MAX_ROW;

        scratch.reset();
        let BpScratch {
            tov,
            toc,
            min1,
            min2,
            idx_min1,
            sign_xor,
            zn,
            cw,
            stats,
            ..
        } = scratch;

        // Initial messages: each check edge carries the bit's raw LLR.
        for j in 0..m_checks {
            let nrw_j = P::nrw(j) as usize;
            for i in 0..nrw_j {
                let bit = P::nm(j, i) as usize;
                toc[j * max_row + i] = llr[bit];
            }
        }

        let mut ncnt = 0u32;
        let mut nclast = 0u32;

        for iter in 0..=max_iter {
            // Variable-node belief sum. The wide accumulator avoids
            // overflow when summing 1 LLR + NCW=3 tov entries.
            for i in 0..n {
                let ap = ap_mask.is_some_and(|mm| mm[i]);
                if !ap {
                    let mut sum = llr[i].to_wide();
                    for k_ in 0..NCW {
                        sum = T::wide_add(sum, tov[i * NCW + k_].to_wide());
                    }
                    zn[i] = sum;
                } else {
                    zn[i] = llr[i].to_wide();
                }
            }

            // Hard decisions from sign of belief.
            for i in 0..n {
                cw[i] = if T::wide_is_positive(zn[i]) { 1 } else { 0 };
            }

            // Parity check.
            let mut ncheck = 0u32;
            for i in 0..m_checks {
                let nrw_i = P::nrw(i) as usize;
                let mut parity = 0u8;
                for s in 0..nrw_i {
                    parity ^= cw[P::nm(i, s) as usize];
                }
                if parity != 0 {
                    ncheck += 1;
                }
            }

            if ncheck == 0 {
                let mut decoded = vec![0u8; k];
                decoded.copy_from_slice(&cw[..k]);
                let accept = match verify {
                    Some(f) => f(&decoded),
                    None => true,
                };
                if accept {
                    let mut hard_errors = 0u32;
                    for i in 0..n {
                        // Hard error iff hard decision (cw) disagrees with
                        // the LLR's sign. Mirrors the f32 path's
                        // `(cw[i] == 1) != (llr[i] > 0)`.
                        let llr_says_one = !llr[i].is_negative();
                        if (cw[i] == 1) != llr_says_one {
                            hard_errors += 1;
                        }
                    }
                    let mut message77 = [0u8; 77];
                    message77.copy_from_slice(&decoded[..77]);
                    // Codeword is small (174 / 240 bytes); clone instead
                    // of moving so the scratch's `cw` Vec stays in the pool
                    // for the next call.
                    stats.add(iter, true);
                    return Some(BpResult {
                        message77,
                        info: decoded,
                        codeword: cw.clone(),
                        hard_errors,
                        iterations: iter,
                    });
                }
            }

            // Stall detector — same heuristic as the f32 SumProduct path.
            if iter > 0 {
                if ncheck < nclast {
                    ncnt = 0;
                } else {
                    ncnt += 1;
                }
                if ncnt >= 5 && iter >= 10 && ncheck > 15 {
                    stats.add(iter, false);
                    return None;
                }
            }
            nclast = ncheck;

            // Variable-to-check messages: subtract own contribution.
            for j in 0..m_checks {
                let nrw_j = P::nrw(j) as usize;
                for i in 0..nrw_j {
                    let ibj = P::nm(j, i) as usize;
                    let mut msg = zn[ibj];
                    let mn_ibj = P::mn(ibj);
                    for kk in 0..NCW {
                        if mn_ibj[kk] as usize == j {
                            msg = T::wide_sub(msg, tov[ibj * NCW + kk].to_wide());
                        }
                    }
                    toc[j * max_row + i] = T::from_wide_sat(msg);
                }
            }

            // Min-sum kernel: per check node compute the two smallest |toc|.
            for i in 0..m_checks {
                let nrw_i = P::nrw(i) as usize;
                let mut m1 = T::POS_INF_LIKE;
                let mut m2 = T::POS_INF_LIKE;
                let mut imin = 0_usize;
                let mut sx = false;
                for s in 0..nrw_i {
                    let v = toc[i * max_row + s];
                    if v.is_negative() {
                        sx = !sx;
                    }
                    let av = v.abs_sat();
                    if av.lt_total(m1) {
                        m2 = m1;
                        m1 = av;
                        imin = s;
                    } else if av.lt_total(m2) {
                        m2 = av;
                    }
                }
                min1[i] = m1;
                min2[i] = m2;
                idx_min1[i] = imin as u32;
                sign_xor[i] = sx;
            }

            // Per-edge check-to-variable update with α scaling (NMS).
            for j in 0..n {
                let mn_j = P::mn(j);
                for k_ in 0..NCW {
                    let ichk = mn_j[k_] as usize;
                    let nrw_ichk = P::nrw(ichk) as usize;
                    let mut my_slot = nrw_ichk;
                    for s in 0..nrw_ichk {
                        if P::nm(ichk, s) as usize == j {
                            my_slot = s;
                            break;
                        }
                    }
                    let my_v = if my_slot < nrw_ichk {
                        toc[ichk * max_row + my_slot]
                    } else {
                        T::ZERO
                    };
                    let my_neg = my_v.is_negative();
                    let nrw_odd = (nrw_ichk & 1) != 0;
                    let extrinsic_sign_neg = sign_xor[ichk] ^ my_neg ^ nrw_odd;

                    let mag = if my_slot < nrw_ichk && my_slot as u32 == idx_min1[ichk] {
                        min2[ichk]
                    } else {
                        min1[ichk]
                    };

                    let scaled = mag.mul_alpha(alpha);
                    tov[j * NCW + k_] = if extrinsic_sign_neg {
                        scaled.neg_sat()
                    } else {
                        scaled
                    };
                }
            }
        }

        stats.add(max_iter.saturating_add(1), false);
        None
    }

    fn same_result(a: &Option<BpResult>, b: &Option<BpResult>) -> bool {
        match (a, b) {
            (None, None) => true,
            (Some(a), Some(b)) => {
                a.message77 == b.message77
                    && a.info == b.info
                    && a.codeword == b.codeword
                    && a.hard_errors == b.hard_errors
                    && a.iterations == b.iterations
            }
            _ => false,
        }
    }

    /// The flat-table NMS decoder (`P::NMS_EDGES`, built at compile time) gives **the same result and the same pass counts as the searching one**, bit for bit, for both LLR types
    /// (`f32` and the board's `Q11i16`), the codes LDPC(174,91) (the one with an NMS caller in the tree) and (240,101) (its decoder runs the kind entry point; tested here as the second code), each with and without an AP mask, with a verifier that rejects and with
    /// none, at `max_iter` 30 and 7, over inputs that decode after few passes, after many, and never (an all-zero codeword at four amplitudes with five noise levels, 0 to 4 times a
    /// pseudo-random LLR vector; the amplitudes are not 0, so no input is pure noise, but the larger noise levels fail to decode). **Not reached:** `max_iter` 0, an AP mask together with a
    /// verifier that accepts, the codes (240,74) and (128,90), saturating `Q11i16` extremes beyond 7.5. **Fails if** an edge table points at the wrong place, the slot arithmetic is off, the AP path
    /// differs, or the decode count of a stall or loop end changes.
    #[test]
    fn the_flat_table_nms_decoder_equals_the_searching_one() {
        fn run<P: LdpcParams, T: LlrScalar>(label: &str) -> (usize, usize) {
            let n = P::N;
            let mut sa = BpScratch::<P, T>::new();
            let mut sb = BpScratch::<P, T>::new();
            let (mut decoded, mut total) = (0usize, 0usize);
            let mut seed = 0u32;
            for amp in [0.5f32, 1.0, 1.5, 2.5] {
                for noise in [0.0f32, 1.0, 2.0, 3.0, 4.0] {
                    for _ in 0..6 {
                        seed += 1;
                        let noise_llr = synth_llr(n, seed);
                        // an all-zero codeword (LLR < 0 is bit 0) with noise; amplitude 0 would be pure noise
                        let llr: Vec<T> = noise_llr
                            .iter()
                            .map(|&x| T::from_f32((-amp * 4.0 + x * noise).clamp(-7.5, 7.5)))
                            .collect();
                        let mask: Vec<bool> = (0..n).map(|i| i % 11 == 0).collect();
                        for (ap, max_iter, verify) in [
                            (None, 30u32, None),
                            (None, 7, None),
                            (None, 30, Some((|_: &[u8]| false) as fn(&[u8]) -> bool)),
                            (Some(mask.as_slice()), 30, None),
                        ] {
                            let a = bp_decode_generic_nms_with_scratch::<P, T>(
                                &mut sa, &llr, ap, max_iter, verify, 0.8,
                            );
                            let b = nms_reference::<P, T>(&mut sb, &llr, ap, max_iter, verify, 0.8);
                            assert!(
                                same_result(&a, &b),
                                "{label}: amp {amp} noise {noise} seed {seed} max_iter {max_iter} ap {}",
                                ap.is_some()
                            );
                            assert_eq!(
                                sa.take_stats(),
                                sb.take_stats(),
                                "{label}: stats, amp {amp} noise {noise} seed {seed} max_iter {max_iter}"
                            );
                            total += 1;
                            decoded += a.is_some() as usize;
                        }
                    }
                }
            }
            (decoded, total)
        }
        for (label, (d, t)) in [
            ("174,91 f32", run::<Ldpc174_91Params, f32>("174,91 f32")),
            (
                "174,91 Q11",
                run::<Ldpc174_91Params, crate::engine::scalar::Q11i16>("174,91 Q11"),
            ),
            (
                "240,101 f32",
                run::<crate::fec::ldpc::params::Ldpc240_101Params, f32>("240,101 f32"),
            ),
            (
                "240,101 Q11",
                run::<crate::fec::ldpc::params::Ldpc240_101Params, crate::engine::scalar::Q11i16>(
                    "240,101 Q11",
                ),
            ),
        ] {
            assert!(
                d > t / 10 && d < t - t / 10,
                "{label}: the inputs must both decode and fail: {d} of {t}"
            );
        }
    }
}
