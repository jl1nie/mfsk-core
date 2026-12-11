//! Protocol-agnostic soft-decision LLR computation.
//!
//! Extracts complex tone spectra for each data symbol, then computes four
//! log-likelihood ratio variants (llra/b/c/d) matching WSJT-X `ft8b.f90`
//! convention — three `nsym = 1, 2, 3` grouping schemes plus a bit-by-bit
//! normalised variant. Parameterised over any [`SyncFrontEnd`]: NTONES,
//! BITS_PER_SYMBOL, and the SYNC_BLOCKS layout drive the inner loops.

use alloc::vec;
use alloc::vec::Vec;

use num_complex::Complex;
#[cfg(not(feature = "std"))]
#[allow(unused_imports)]
// needed with no std in the graph; a dep linking std (the dev-only rustfft) makes f32's own methods shadow it
use num_traits::Float;

use super::SyncFrontEnd;
use crate::engine::dsp::downsample::with_default_planner;
use crate::engine::scalar::{Cmplx, ComplexSpec, LlrScalar, SpecScalar};

// ──────────────────────────────────────────────────────────────────────────
// LLR bundle
// ──────────────────────────────────────────────────────────────────────────

/// Four LLR vectors (a, b, c, d) of length `codeword_len()` bits in
/// LDPC bit-index order, generic over the [`LlrScalar`] storage type.
/// `LlrSet<f32>` (default) is the host path; `LlrSet<Q11i16>` is the
/// embedded fixed-point path used together with `bp_decode_generic_nms`.
#[derive(Clone)]
pub struct LlrSet<T: LlrScalar = f32> {
    /// nsym=1 soft metrics, scaled (matches WSJT-X llra).
    pub llra: Vec<T>,
    /// nsym=2 soft metrics, scaled (matches WSJT-X llrb).
    pub llrb: Vec<T>,
    /// nsym=3 soft metrics, scaled (matches WSJT-X llrc).
    pub llrc: Vec<T>,
    /// nsym=1 bit-normalised (matches WSJT-X llrd).
    pub llrd: Vec<T>,
    /// Optional extra coherent-integration depth strictly between
    /// nsym=2 and nsym=`LLR_NSYM_MAX` (see
    /// [`ModulationParams::LLR_NSYM_MID`](super::ModulationParams::LLR_NSYM_MID)).
    /// Empty unless the protocol sets `LLR_NSYM_MID` and the caller used
    /// [`compute_llr`] (not [`compute_llr_generic`]/[`compute_llr_fast`]
    /// directly, which never populate this field).
    pub llre: Vec<T>,
}

impl<T: LlrScalar> core::fmt::Debug for LlrSet<T> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("LlrSet")
            .field("llra_len", &self.llra.len())
            .finish_non_exhaustive()
    }
}

/// Default LLR scale factor from WSJT-X ft8b.f90. Individual protocols may
/// override via `ModulationParams::LLR_SCALE`.
pub const LLR_SCALE: f32 = 2.83;

// ──────────────────────────────────────────────────────────────────────────
// Pre-LDPC info scrambler (FT4-only)
// ──────────────────────────────────────────────────────────────────────────

/// Apply `Protocol::INFO_SCRAMBLE_RVEC` to the first
/// `min(rvec.len(), info.len())` bits of `info`, in place. No-op when
/// the protocol doesn't define a scrambler.
///
/// Must be called *after* the FEC layer accepts the candidate and
/// produces SNR-estimation tones (since those tones must be encoded
/// from the still-scrambled `info`), but *before* the result is
/// presented to the caller / message codec — the unpacker expects
/// raw 77-bit payload, not its rvec-XORed counterpart.
///
/// Mirrors WSJT-X `ft4_decode.f90:430`
/// (`message77 = mod(message77 + rvec, 2)`).
#[inline]
pub fn descramble_info<P: super::Protocol>(info: &mut [u8]) {
    if let Some(rvec) = <P as super::ModulationParams>::INFO_SCRAMBLE_RVEC {
        let n = rvec.len().min(info.len());
        for (b, &r) in info[..n].iter_mut().zip(rvec.iter()) {
            *b = (*b ^ r) & 1;
        }
    }
}

// ──────────────────────────────────────────────────────────────────────────
// Symbol spectra
// ──────────────────────────────────────────────────────────────────────────

/// Extract complex tone spectra for every channel symbol.
///
/// Returns a flat row-major `Vec<Complex<f32>>` of length `N_SYMBOLS × NTONES`;
/// row `k` / column `t` holds the k-th symbol's t-th tone amplitude, scaled
/// by 1/1000 (matching WSJT-X).
///
/// `i_start` is the sample index in `cd0` of the first symbol, from fine sync.
/// Signed to support candidates whose dt < -0.5 s (signal starts before the
/// cd0 window — first sync block is partially or wholly truncated, but later
/// blocks may still be valid). WSJT-X `ft8b.f90:155-157` boundary policy is
/// all-or-nothing per symbol: when any of the `ds_spb` samples for a symbol
/// would fall outside `cd0`, that symbol's window is zero-filled (rather
/// than partially read). Per-element bounds checking lets edge symbols pull
/// extra signal energy and shifts the LLR sign pattern away from WSJT-X.
pub fn symbol_spectra<P: SyncFrontEnd>(cd0: &[Complex<f32>], i_start: i32) -> Vec<Cmplx<f32>> {
    let ntones = P::NTONES as usize;
    let n_sym = P::N_SYMBOLS as usize;
    let ds_spb = (P::NSPS / P::NDOWN) as usize;

    // Reuse the same thread_local planner `downsample_cached` caches
    // (#211) instead of building a fresh one every call — rustfft's own
    // `FftPlanner` caches per size internally, so sharing one instance
    // across both call sites' different sizes is free. `symbol_spectra`
    // runs once per candidate from `engine/pipeline.rs` (and, until it
    // was deleted, from the parallel AP engine in `msg/pipeline_ap.rs`),
    // rebuilding this size's twiddle table from
    // scratch every time before this fix (smaller than
    // `downsample_cached`'s FFT, so a smaller absolute cost per call,
    // but the same anti-pattern at the same call frequency).
    let fft = with_default_planner(|planner| planner.plan_forward(ds_spb));

    // cs is spec-scalar storage (`Cmplx<f32>`); buf is an FFT scratch
    // (`Complex<f32>`) — the alias makes them the same machine type
    // but the naming preserves the semantic distinction.
    let mut cs: Vec<Cmplx<f32>> = vec![Cmplx::new(0.0f32, 0.0); n_sym * ntones];
    let mut buf = vec![Complex::new(0.0f32, 0.0); ds_spb];
    let np2 = cd0.len() as i32;

    for k in 0..n_sym {
        let i1 = i_start + (k * ds_spb) as i32;
        if i1 >= 0 && i1 + ds_spb as i32 <= np2 {
            for (j, b) in buf.iter_mut().enumerate() {
                *b = cd0[(i1 as usize) + j];
            }
        } else {
            for b in buf.iter_mut() {
                *b = Complex::new(0.0, 0.0);
            }
        }
        fft.process(&mut buf);
        for (t, bin) in buf.iter().take(ntones).enumerate() {
            cs[k * ntones + t] = *bin / 1000.0;
        }
    }
    cs
}

// ──────────────────────────────────────────────────────────────────────────
// Helpers
// ──────────────────────────────────────────────────────────────────────────

// Data-chunk layout (slots between / around sync blocks) is shared
// with the TX side; reuse [`crate::engine::tx::data_chunks`] so any
// frame layout the encoder honours is decoded the same way.
use crate::engine::tx::data_chunks;

#[inline]
fn normalize_bmet(bmet: &mut [f32]) {
    let n = bmet.len() as f32;
    let mean = bmet.iter().sum::<f32>() / n;
    let mean_sq = bmet.iter().map(|&x| x * x).sum::<f32>() / n;
    let var = mean_sq - mean * mean;
    let sig = if var > 0.0 {
        var.sqrt()
    } else {
        mean_sq.sqrt()
    };
    if sig > 0.0 {
        bmet.iter_mut().for_each(|x| *x /= sig);
    }
}

// ──────────────────────────────────────────────────────────────────────────
// LLR computation
// ──────────────────────────────────────────────────────────────────────────

/// Compute soft LLRs from the flat symbol-spectra vector.
///
/// All four LLR variants (llra, llrb, llrc, llrd) are produced.
/// Costs grow with `nsym`: nsym=3 alone is ~80 % of the work
/// because nt = 512 = 8³ tone-combinations. Callers that only need
/// `llra`/`llrd` (the BP-only path) should use [`compute_llr_fast`]
/// instead — it caps at nsym=1 and skips the heavy nsym=2/3 loops.
///
/// The `Cmplx<f32>` (= `Complex<f32>` via the type alias in
/// `engine::scalar`) cs entry is a thin convenience wrapper around
/// the generic `compute_llr_generic` — use the generic form when
/// the caller already holds [`Cmplx<S>`] storage for some other
/// `S: SpecScalar` (e.g. `Q14i16` on the embedded fixed-point path).
pub fn compute_llr<P: SyncFrontEnd, T: LlrScalar>(cs: &[Cmplx<f32>]) -> LlrSet<T> {
    let mut set = compute_llr_generic::<P, f32, T>(cs, P::LLR_NSYM_MAX as usize);
    if let Some(mid) = P::LLR_NSYM_MID {
        let mut bmete = vec![0.0f32; codeword_bit_len::<P>()];
        fill_bmet_for_nsym::<P, f32>(cs, mid as usize, &mut bmete, None, false);
        set.llre = scale_bmet::<T>(bmete, P::LLR_SCALE);
    }
    set
}

/// Same as [`compute_llr`] but stops at nsym=1. `llrb`/`llrc` come
/// back zero-filled. Use when the caller will only ever read
/// `llra` (or `llrd`), e.g. Step 1 of the BP staircase. ~5× faster
/// than the full computation.
pub fn compute_llr_fast<P: SyncFrontEnd, T: LlrScalar>(cs: &[Cmplx<f32>]) -> LlrSet<T> {
    compute_llr_generic::<P, f32, T>(cs, 1)
}

/// Compute the unnormalised, unscaled bit-metric arrays for ONE
/// `nsym` level. Internal helper shared by [`compute_llr_generic`]
/// (which calls it 1..=max_nsym times) and the lazy single-nsym
/// [`compute_llr_partial`] used to feed the BP staircase one variant
/// at a time without re-doing the cheaper levels.
///
/// `bmet_primary` receives `max_one - max_zero` (= llra at nsym=1,
/// llrb at nsym=2, llrc at nsym=3). At nsym=1 only, `bmet_norm`
/// receives the bit-normalised variant (= llrd). For nsym ≥ 2 pass
/// `bmet_norm = None`.
///
/// Stack-array bounds for the per-hypothesis scratch below. FST4's
/// `LLR_NSYM_MAX=8` (`ModulationParams::LLR_NSYM_MAX` doc) is the
/// largest `nsym` any protocol uses today; both bounds are sized with
/// headroom (indexing panics if a future protocol ever exceeds them,
/// rather than silently truncating).
const MAX_NSYM: usize = 16;
const MAX_IBMAX_PLUS_1: usize = 32;

/// Complex coherent-sum table for `span` consecutive symbols starting
/// at frame symbol `ks` — one entry per `ntones^span` tone-combination
/// hypothesis, left un-normalised (magnitude is taken by the caller
/// once, at the top level only — matches WSJT-X's own `c1`/`c2`/`c4`
/// staying complex until the final `abs()`,
/// `get_fst4_bitmetrics.f90:94-162`).
///
/// Recursively splits `span` into `hi = span/2`, `lo = span - hi`,
/// builds each half, and combines via outer-sum:
/// `combined[i * lo_len + j] = half_hi[i] + half_lo[j]` — `i` (the
/// earlier `hi` symbols) in the high-order position, `j` (the later
/// `lo` symbols) in the low-order position. This matches the same
/// big-endian mixed-radix digit convention the flat direct-sum
/// computation used (symbol 0 of a group = most significant digit of
/// the hypothesis index), so index `i` means exactly the same
/// tone-combination hypothesis either way.
///
/// Base case `span == 1` is the trivial per-tone lookup (`O(ntones)`,
/// no recursion). Reduces the s2-fill loop's `O(nt * nsym)` direct-sum
/// cost to `O(nt)` at the top-level combine (plus lower-order cost
/// building the halves) — WSJT-X's own reasoning ("eliminates
/// redundant calculations") ported to this per-`nsym`-call shape. For
/// FST4's `nsym=8` rung (`nt=65536`) this cuts the s2-fill cost from
/// `65536*8=524288` adds to `65536 + 256 + 16 ≈ 65808`, ~8x.
/// **Writes into caller storage.** Every buffer this needs is sized
/// from `(span, ntones)` alone, so it can be taken once per
/// [`fill_bmet_for_nsym`] instead of once per symbol group — which is
/// what it used to be. FT4 has 87 data groups per candidate and this
/// returned a fresh 4-element `Vec` for each of them; measured on the
/// CoreS3 mirror
/// (`mfsk-core/tests/ft4_embedded_pipeline_mirror.rs`), `compute_llr_fast`
/// was **94 allocations per candidate** and this was ~87 of them. On
/// FST4's `nsym=8` rung each of those `Vec`s is 65 536 entries
/// instead, so the churn scales with the rung.
///
/// The allocations were never the arithmetic: the association order
/// below is unchanged (`half_hi[i] + half_lo[j]`, hi built before lo),
/// which is what keeps the result bit-identical to the version that
/// allocated.
fn build_group_amplitudes_into<S: SpecScalar>(
    cs: &[Cmplx<S>],
    ks: usize,
    span: usize,
    ntones: usize,
    gray_map: &[u8],
    out: &mut [Complex<f32>],
    scratch: &mut [Complex<f32>],
) {
    if span == 1 {
        for (t, o) in out.iter_mut().enumerate().take(ntones) {
            let entry = cs[ks * ntones + gray_map[t] as usize];
            *o = Complex::new(entry.re.to_f32(), entry.im.to_f32());
        }
        return;
    }
    let hi = span / 2;
    let lo = span - hi;
    let n_hi = ntones.pow(hi as u32);
    let n_lo = ntones.pow(lo as u32);
    let (halves, rest) = scratch.split_at_mut(n_hi + n_lo);
    let (half_hi, half_lo) = halves.split_at_mut(n_hi);
    build_group_amplitudes_into::<S>(cs, ks, hi, ntones, gray_map, half_hi, rest);
    build_group_amplitudes_into::<S>(cs, ks + hi, lo, ntones, gray_map, half_lo, rest);
    let mut k = 0;
    for &a in half_hi.iter() {
        for &b in half_lo.iter() {
            out[k] = a + b;
            k += 1;
        }
    }
}

/// Exactly what [`build_group_amplitudes_into`]'s `scratch` has to
/// hold, computed the same way the recursion spends it.
///
/// Sized rather than bounded: a generous `2 * ntones.pow(span)` would
/// be 1 MB on FST4's `nsym=8` rung, where the true figure is 552
/// entries — the halves shrink geometrically while only the top-level
/// `out` is full width.
fn group_scratch_len(span: usize, ntones: usize) -> usize {
    if span <= 1 {
        return 0;
    }
    let hi = span / 2;
    let lo = span - hi;
    ntones.pow(hi as u32)
        + ntones.pow(lo as u32)
        + group_scratch_len(hi, ntones).max(group_scratch_len(lo, ntones))
}

/// `squared` is WSJT-X FT8's `imetric` 2 (`ft8b.f90`: `if(imetric.eq.2)
/// s2(0:nt-1)=s2(0:nt-1)**2`, v3.0.0 onward): the group magnitudes are
/// squared before the per-bit max-when-1 / max-when-0 reduction, so the
/// metric is a power difference rather than an amplitude difference. The
/// `llrd` denominator is built from the same `s2`, so it follows. `false`
/// is the metric every other caller uses, unchanged.
fn fill_bmet_for_nsym<P: SyncFrontEnd, S: SpecScalar>(
    cs: &[Cmplx<S>],
    nsym: usize,
    bmet_primary: &mut [f32],
    bmet_norm: Option<&mut [f32]>,
    squared: bool,
) {
    let ntones = P::NTONES as usize;
    let bps = P::BITS_PER_SYMBOL as usize;
    let gray_map = P::GRAY_MAP;
    let chunks = data_chunks::<P>();
    let codeword_len = bmet_primary.len();

    let nt = ntones.pow(nsym as u32);
    let ibmax = bps * nsym - 1;
    let mut s2 = vec![0.0f32; nt];
    // Taken once for every group this call will sweep, not once per
    // group — see `build_group_amplitudes_into`.
    let mut table = vec![Complex::new(0.0f32, 0.0); nt];
    let mut group_scratch = vec![Complex::new(0.0f32, 0.0); group_scratch_len(nsym, ntones)];

    // Bit-normalised array (llrd) is only produced for nsym=1.
    let mut bmet_norm_holder = bmet_norm;

    // Inner closure: compute bit metrics for one nsym-symbol group
    // starting at frame symbol `ks`, write into `bmet_primary` /
    // `bmet_norm_holder` at relative offset `i_bit_base`. Used by
    // both the regular non-overlapping group sweep and the
    // overlap-tail patch below.
    let mut process_group =
        |ks: usize,
         i_bit_base: usize,
         bmet_primary: &mut [f32],
         bmet_norm_holder: &mut Option<&mut [f32]>| {
            build_group_amplitudes_into::<S>(
                cs,
                ks,
                nsym,
                ntones,
                gray_map,
                &mut table,
                &mut group_scratch,
            );
            for (s2_i, entry) in s2.iter_mut().zip(table.iter()) {
                *s2_i = (entry.re * entry.re + entry.im * entry.im).sqrt();
            }
            if squared {
                // `abs(...)**2` as ft8b.f90 writes it (magnitude first,
                // then squared), not `re² + im²`, so the rounding is the
                // reference's.
                for s2_i in s2.iter_mut() {
                    *s2_i *= *s2_i;
                }
            }
            // Updates every bit position's running max-when-1 /
            // max-when-0 in one sweep, instead of the previous
            // `2 * (ibmax + 1)` independent full scans (one
            // `filter().fold()` pair per bit position) — `nt * (ibmax +
            // 1)` element visits here vs. `2 * (ibmax + 1) * nt` before.
            // Loop order is `bit_sel` outer, `i` inner (issue #208
            // Stage D — swapped from the original `i`-outer nesting;
            // `i`-outer needs LLVM to vectorize across `i` while
            // re-running the whole runtime-bounded `bit_sel` loop per
            // lane, which it doesn't attempt on any target this crate
            // ships for).
            //
            // Two more rounds on top of that (issue #306, chasing
            // FST4's nsym=8 candidate-loop cost on Xtensa/ESP32-S3,
            // where `s2`'s 65536-entry sweep at nsym=8 runs 16 times
            // and is the entirety of the measured ~7.3 s/candidate LLR
            // cost — both confirmed bit-identical on every existing
            // golden/AWGN test each time, and both found by
            // disassembling this exact function, not guessed):
            //
            // 1. Plain `>`, not `f32::max`/`min` — Xtensa's FPU has no
            //    native float max/min instruction, so LLVM lowers
            //    `f32::max` to a real `callx8 fmaxf`, ~42M calls for
            //    one nsym=8 candidate. Every value here is always
            //    either `sqrt(re²+im²)` (finite, ≥ 0) or the literal
            //    `f32::NEG_INFINITY` — never NaN — so `f32::max`'s
            //    IEEE-754 NaN-propagation handling is provably dead
            //    weight and a plain compare gives the identical
            //    result while compiling to a native FP compare
            //    instead of a call.
            // 2. Block-structured reduction (VK3NV, issue #306) — for
            //    a fixed `bit_sel = b`, `(i >> b) & 1` is not a
            //    data-dependent predicate — it's the known periodic
            //    pattern `2^b` zeros then `2^b` ones, repeating (`nt =
            //    ntones^nsym` is always a power of 2 here, since every
            //    protocol's `ntones` is; `block = 2^bit_sel` therefore
            //    always divides `nt` evenly, so `chunks_exact` never
            //    drops a tail). So instead of evaluating the shift,
            //    mask and two selects for every `s2[i]`, walk `s2` in
            //    `2^bit_sel`-sized blocks directly: even-indexed
            //    blocks feed `mz` (bit=0), odd-indexed blocks feed
            //    `mo` (bit=1) — at `bit_sel = ibmax` that's two
            //    contiguous halves; at `bit_sel = 0` it's alternating
            //    single elements. Same element-visit count (`nt` per
            //    `bit_sel`, unchanged from before), only the
            //    per-element overhead (shift, mask, two selects)
            //    collapses to one compare — the inner loop is now a
            //    plain max reduction over a contiguous,
            //    loop-invariant-length chunk. Bit-identical: this
            //    changes which comparisons run, not their values or
            //    order of ties (the running max only cares about the
            //    maximum found in each half, and `mo`/`mz` accumulate
            //    across blocks exactly as the flat scan accumulated
            //    across elements filtered on the same predicate).
            let mut max_one = [f32::NEG_INFINITY; MAX_IBMAX_PLUS_1];
            let mut max_zero = [f32::NEG_INFINITY; MAX_IBMAX_PLUS_1];
            for bit_sel in 0..=ibmax {
                let block = 1usize << bit_sel;
                let mut mo = f32::NEG_INFINITY;
                let mut mz = f32::NEG_INFINITY;
                for (block_idx, chunk) in s2.chunks_exact(block).enumerate() {
                    let mut m = f32::NEG_INFINITY;
                    for &v in chunk {
                        if v > m {
                            m = v;
                        }
                    }
                    if block_idx & 1 == 1 {
                        if m > mo {
                            mo = m;
                        }
                    } else if m > mz {
                        mz = m;
                    }
                }
                max_one[bit_sel] = mo;
                max_zero[bit_sel] = mz;
            }
            for ib in 0..=ibmax {
                let bit_idx = i_bit_base + ib;
                if bit_idx >= codeword_len {
                    break;
                }
                let bit_sel = ibmax - ib;
                let (max_one, max_zero) = (max_one[bit_sel], max_zero[bit_sel]);
                let bm = max_one - max_zero;
                bmet_primary[bit_idx] = bm;
                if let Some(b) = bmet_norm_holder.as_deref_mut() {
                    let den = max_one.max(max_zero);
                    b[bit_idx] = if den > 0.0 { bm / den } else { 0.0 };
                }
            }
        };

    let mut chunk_bit_base = 0usize;
    for &(chunk_start_sym, chunk_len) in &chunks {
        let mut k = 0usize;
        while k + nsym <= chunk_len {
            let ks = chunk_start_sym + k;
            let i_bit_base = chunk_bit_base + k * bps;
            process_group(ks, i_bit_base, bmet_primary, &mut bmet_norm_holder);
            k += nsym;
        }
        // Tail patch (issue #18, slice 5):
        // when `chunk_len` is not a multiple of `nsym`, the last
        // `chunk_len - k` symbols are uncovered by the non-overlapping
        // sweep above. WSJT-X's `get_ft4_bitmetrics.f90` iterates over
        // the **whole** frame (including sync symbols) so the loop
        // structure naturally covers everything; our chunk-restricted
        // loop drops `chunk_len % nsym` data symbols per chunk = 6
        // bits total for FT4 (chunk_len=29, nsym=4). We patch by
        // running one final overlapping group at `k = chunk_len -
        // nsym` whose later bits overwrite the prior group's overlap
        // and whose new bits fill the tail. Identity for chunks that
        // are exact multiples of `nsym` (k == chunk_len there).
        //
        // `LlrTail::ContinueIntoNext` (FT8, `ft8b.f90`'s `do k=1,29,nsym`) instead starts the last
        // group at the first uncovered symbol and lets it run on into the next frame symbol. Its
        // bits past this chunk are written first and overwritten when the next chunk is swept
        // (or dropped past the end of the codeword), as the Fortran does. Where the group would
        // run past the frame there is no next symbol to sum, so the overlap patch applies.
        if k < chunk_len
            && P::LLR_TAIL == crate::engine::LlrTail::ContinueIntoNext
            && chunk_start_sym + k + nsym <= P::N_SYMBOLS as usize
        {
            let ks = chunk_start_sym + k;
            let i_bit_base = chunk_bit_base + k * bps;
            process_group(ks, i_bit_base, bmet_primary, &mut bmet_norm_holder);
        } else if k < chunk_len && chunk_len >= nsym {
            let tail_k = chunk_len - nsym;
            let ks = chunk_start_sym + tail_k;
            let i_bit_base = chunk_bit_base + tail_k * bps;
            process_group(ks, i_bit_base, bmet_primary, &mut bmet_norm_holder);
        }
        chunk_bit_base += chunk_len * bps;
    }
}

#[inline]
fn scale_bmet<T: LlrScalar>(mut v: Vec<f32>, scale: f32) -> Vec<T> {
    normalize_bmet(&mut v);
    v.into_iter().map(|x| T::from_f32(x * scale)).collect()
}

#[inline]
fn codeword_bit_len<P: SyncFrontEnd>() -> usize {
    let bps = P::BITS_PER_SYMBOL as usize;
    data_chunks::<P>().iter().map(|&(_, l)| l).sum::<usize>() * bps
}

/// Generic LLR computation accepting any [`Cmplx<S>`] cs storage.
/// Inner `bmet` arithmetic stays in `f32` (norms / max-min are
/// awkward to quantise mid-stream) — `S` only changes how we read
/// each cs entry (`S::to_f32` per component). Final scale-and-round
/// to `T` happens at the bundle boundary.
pub fn compute_llr_generic<P: SyncFrontEnd, S: SpecScalar, T: LlrScalar>(
    cs: &[Cmplx<S>],
    max_nsym: usize,
) -> LlrSet<T> {
    compute_llr_generic_metric::<P, S, T>(cs, max_nsym, false)
}

/// [`compute_llr_generic`] with the choice of metric: `squared` is FT8's
/// `imetric` 2 (`s2` squared before the per-bit max; `ft8b.f90` v3.0.0).
pub fn compute_llr_generic_metric<P: SyncFrontEnd, S: SpecScalar, T: LlrScalar>(
    cs: &[Cmplx<S>],
    max_nsym: usize,
    squared: bool,
) -> LlrSet<T> {
    let codeword_len = codeword_bit_len::<P>();
    let mut bmeta = vec![0.0f32; codeword_len];
    let mut bmetb = vec![0.0f32; codeword_len];
    let mut bmetc = vec![0.0f32; codeword_len];
    let mut bmetd = vec![0.0f32; codeword_len];

    // `max_nsym=3` (FT8 / default) → run nsym ∈ {1, 2, 3}, store
    //   results in {bmeta, bmetb, bmetc} respectively.
    // `max_nsym=4` (FT4, matching WSJT-X `get_ft4_bitmetrics.f90:71`)
    //   → run nsym ∈ {1, 2, 4}, store in {bmeta, bmetb, bmetc}; skip
    //   nsym=3. The 4-symbol coherent integration gives ~3 dB SNR
    //   gain on stable signals vs nsym=3.
    // `max_nsym=8` (FST4, matching WSJT-X `get_fst4_bitmetrics.f90`'s
    //   1/2/4/8-symbol correlation ladder) → run nsym ∈ {1, 2, 8},
    //   store in {bmeta, bmetb, bmetc}; skip 3..7. `nt = NTONES^nsym`
    //   reaches 4^8 = 65536 group hypotheses, same cost WSJT-X pays
    //   (`s2(0:65535)` in the Fortran source) — the `data_chunks`
    //   grouping + tail-patch logic below is already nsym-generic, so
    //   no new per-nsym combination table is needed.
    for nsym in 1usize..=max_nsym {
        if nsym > 2 && nsym != max_nsym {
            continue; // only the two shallow depths + the deepest (max_nsym) run
        }
        let primary: &mut [f32] = match nsym {
            1 => &mut bmeta,
            2 => &mut bmetb,
            n if n == max_nsym => &mut bmetc,
            _ => unreachable!(),
        };
        if nsym == 1 {
            // Split bmeta/bmetd borrow trick: both come from the same
            // function-local Vecs but we need disjoint &mut. The
            // explicit shadow keeps the borrow checker happy.
            let (bmeta_slice, bmetd_slice) = (&mut bmeta[..], &mut bmetd[..]);
            fill_bmet_for_nsym::<P, S>(cs, 1, bmeta_slice, Some(bmetd_slice), squared);
        } else {
            fill_bmet_for_nsym::<P, S>(cs, nsym, primary, None, squared);
        }
    }

    let s = P::LLR_SCALE;
    LlrSet {
        llra: scale_bmet::<T>(bmeta, s),
        llrb: scale_bmet::<T>(bmetb, s),
        llrc: scale_bmet::<T>(bmetc, s),
        llrd: scale_bmet::<T>(bmetd, s),
        llre: Vec::new(),
    }
}

/// WSJT-X FT8's fifth metric, `llre` (`ft8b.f90` v3.0.0, pass 5:
/// "choose best (largest) metric from 1-3"): for each codeword bit, the
/// **raw** (un-normalised) `nsym`-1/2/3 metric of largest magnitude —
/// `bmete(i)=temp(maxloc(abs(temp)))` over `(bmeta, bmetb, bmetc)`, a tie
/// going to the shallower `nsym` as `maxloc` returns the first — then
/// normalised and scaled like the others.
///
/// It needs the raw metrics, which the normalised `llra/llrb/llrc` of
/// [`compute_llr_generic_metric`] no longer are, so this recomputes them:
/// about the cost of one full [`compute_llr_generic_metric`].
pub fn compute_llre_best_of<P: SyncFrontEnd, S: SpecScalar, T: LlrScalar>(
    cs: &[Cmplx<S>],
    max_nsym: usize,
    squared: bool,
) -> Vec<T> {
    let codeword_len = codeword_bit_len::<P>();
    let mut bmeta = vec![0.0f32; codeword_len];
    let mut bmetb = vec![0.0f32; codeword_len];
    let mut bmetc = vec![0.0f32; codeword_len];
    fill_bmet_for_nsym::<P, S>(cs, 1, &mut bmeta, None, squared);
    fill_bmet_for_nsym::<P, S>(cs, 2, &mut bmetb, None, squared);
    fill_bmet_for_nsym::<P, S>(cs, max_nsym, &mut bmetc, None, squared);
    let mut bmete = vec![0.0f32; codeword_len];
    for i in 0..codeword_len {
        let mut best = bmeta[i];
        for cand in [bmetb[i], bmetc[i]] {
            if cand.abs() > best.abs() {
                best = cand;
            }
        }
        bmete[i] = best;
    }
    scale_bmet::<T>(bmete, P::LLR_SCALE)
}

/// Compute a single LLR variant at one `nsym` level, normalised +
/// scaled exactly the way [`compute_llr_generic`] would produce that
/// array on its own (nsym=1 returns the same `llra` `compute_llr_generic`
/// produces; the bit-normalised variant `llrd` isn't separately exposed
/// because callers already obtain it from [`compute_llr_fast`]'s
/// output).
///
/// Used by staircase-style decode paths to lazy-compute deeper variants
/// only once shallower ones have already failed BP — e.g. the FT8
/// stage-3 BP staircase (`nsym` up to `LLR_NSYM_MAX=3`) and the generic
/// `engine::pipeline` engine's own lazy variant loop (FST4's `nsym` up to
/// `LLR_NSYM_MAX=8`, plus `LLR_NSYM_MID=4`).
pub fn compute_llr_partial<P: SyncFrontEnd, S: SpecScalar, T: LlrScalar>(
    cs: &[Cmplx<S>],
    nsym: usize,
) -> Vec<T> {
    compute_llr_partial_metric::<P, S, T>(cs, nsym, false)
}

/// [`compute_llr_partial`] with the choice of metric (see
/// [`compute_llr_generic_metric`]).
pub fn compute_llr_partial_metric<P: SyncFrontEnd, S: SpecScalar, T: LlrScalar>(
    cs: &[Cmplx<S>],
    nsym: usize,
    squared: bool,
) -> Vec<T> {
    debug_assert!((1..=MAX_NSYM).contains(&nsym));
    let codeword_len = codeword_bit_len::<P>();
    let mut bmet = vec![0.0f32; codeword_len];
    fill_bmet_for_nsym::<P, S>(cs, nsym, &mut bmet, None, squared);
    scale_bmet::<T>(bmet, P::LLR_SCALE)
}

// ──────────────────────────────────────────────────────────────────────────
// SNR estimation
// ──────────────────────────────────────────────────────────────────────────

/// WSJT-X compatible SNR (dB) estimate from symbol spectra + decoded tones.
///
/// Signal: `Σ |cs[k][itone[k]]|²`. Noise reference: `Σ |cs[k][(itone[k] +
/// NTONES/2) mod NTONES]|²` (tone on the "opposite side" of the comb).
/// SNR_dB = `10·log10(sig/noi − 1) − 27` clamped to −24 dB floor (WSJT-X
/// convention, applied per-tone bandwidth → 2500 Hz reference).
pub fn compute_snr_db<P: SyncFrontEnd>(cs: &[Cmplx<f32>], itone: &[u8]) -> f32 {
    compute_snr_db_generic::<P, f32>(cs, itone)
}

/// `10·log10(xsig/xnoi − 1) − bw_offset_db`, clamped to
/// `[floor_db, ceil_db]`: the power-ratio-to-dB step JT65's and Q65's
/// SNR estimates share. Only the clamps differ between them: JT65 uses
/// WSJT-X's own display clamp (−30 / −1, `jt65_decode.f90:254-255`),
/// Q65 the −24 / 49 range this crate uses elsewhere. One copy since
/// #419; each caller keeps its constants and their provenance.
///
/// `xnoi` (near) zero means "no measurable noise": a clean synthetic
/// signal with an integer number of cycles per FFT window can leave
/// zero leakage in the other bins. That is the best case, so it
/// returns `ceil_db`, not the floor (`floor_db` only if the signal is
/// zero too). A ratio at or below 0.001 returns the floor.
#[cfg(any(feature = "jt65", feature = "q65"))]
pub(crate) fn snr_db_from_sig_noi(
    xsig: f32,
    xnoi: f32,
    bw_offset_db: f32,
    floor_db: f32,
    ceil_db: f32,
) -> f32 {
    if xnoi < f32::EPSILON {
        return if xsig < f32::EPSILON {
            floor_db
        } else {
            ceil_db
        };
    }
    let ratio = xsig / xnoi - 1.0;
    if ratio <= 0.001 {
        return floor_db;
    }
    (10.0 * ratio.log10() - bw_offset_db).clamp(floor_db, ceil_db)
}

/// Same as [`compute_snr_db`] but generic over the [`SpecScalar`]
/// type. The signal/noise sums use `S::Wide` accumulator and convert
/// to f32 at the boundary, so a `Cmplx<Q14i16>` cs gives a sane SNR
/// without intermediate f32 quantisation.
pub fn compute_snr_db_generic<P: SyncFrontEnd, S: SpecScalar>(
    cs: &[Cmplx<S>],
    itone: &[u8],
) -> f32 {
    match snr_ratio::<P, S>(cs, itone) {
        Some(ratio) => (10.0 * ratio.log10() - 27.0_f32).max(-24.0),
        None => -24.0,
    }
}

/// The scale-free half of [`compute_snr_db`]: `Σ|cs[k][itone[k]]|² /
/// Σ|cs[k][opposite]|² − 1`, i.e. an estimate of S/N per tone bin.
/// `None` when the noise reference is empty or the ratio is
/// degenerate.
///
/// Split out because the dB tail is **not** shared across protocols
/// while this part is: [`compute_snr_db`]'s `−27` is calibrated for
/// FT8's per-tone bandwidth against WSJT-X's 2500 Hz reference, and
/// FST4 has its own tail (see `fst4::baseline`). Both want the same
/// ratio.
///
/// Being scale-free is the property that matters for a receiver
/// without a whole-slot FFT: every term comes from the same `cs`, so
/// any normalisation applied to the baseband upstream cancels.
pub fn snr_ratio<P: SyncFrontEnd, S: SpecScalar>(cs: &[Cmplx<S>], itone: &[u8]) -> Option<f32> {
    let ntones = P::NTONES as usize;
    let n_sym = P::N_SYMBOLS as usize;
    let mut xsig = 0.0f32;
    let mut xnoi = 0.0f32;
    let offset = ntones / 2;
    for k in 0..n_sym.min(itone.len()) {
        let t = itone[k] as usize % ntones;
        xsig += cs[k * ntones + t].norm_sqr_f32();
        xnoi += cs[k * ntones + (t + offset) % ntones].norm_sqr_f32();
    }
    if xnoi < f32::EPSILON {
        return None;
    }
    let ratio = xsig / xnoi - 1.0;
    (ratio > 0.001).then_some(ratio)
}

/// Hard-decision sync quality — count sync symbols whose dominant tone
/// matches the protocol's Costas pattern. Range is 0..N_SYNC; callers
/// typically threshold on this.
pub fn sync_quality<P: SyncFrontEnd>(cs: &[Cmplx<f32>]) -> u32 {
    sync_quality_generic::<P, f32>(cs)
}

/// Generic version of [`sync_quality`]. Accepts any [`Cmplx<S>`]
/// slice; the per-tone "is this the dominant magnitude?" comparison
/// uses `S::Wide` (i32 for Q14i16) so no f32 round-trip is needed
/// on the embedded fixed-point path.
pub fn sync_quality_generic<P: SyncFrontEnd, S: SpecScalar>(cs: &[Cmplx<S>]) -> u32
where
    S::Wide: PartialOrd,
{
    let ntones = P::NTONES as usize;
    let mut count = 0u32;
    for block in P::SYNC_MODE.blocks() {
        let start = block.start_symbol as usize;
        for (t, &expected) in block.pattern.iter().enumerate() {
            let sym = start + t;
            // Fortran `maxloc(s8(:,k))` returns the FIRST index of the
            // maximum on ties. `Iterator::max_by` returns the LAST.
            // Use a manual loop with strict `>` to match WSJT-X.
            let mut best = 0usize;
            let mut best_val = cs[sym * ntones].norm_sqr_wide();
            for a in 1..ntones {
                let v = cs[sym * ntones + a].norm_sqr_wide();
                if v > best_val {
                    best_val = v;
                    best = a;
                }
            }
            if best == expected as usize {
                count += 1;
            }
        }
    }
    count
}

/// Number of known sync symbols `sync_quality_generic` inspects — the
/// buffer length [`sync_quality_soft_generic`] wants. 40 for FST4
/// (5 Costas blocks x 8), 21 for FT8, and so on.
pub fn sync_symbol_count<P: SyncFrontEnd>() -> usize {
    P::SYNC_MODE.blocks().iter().map(|b| b.pattern.len()).sum()
}

/// Soft counterpart to [`sync_quality_generic`] (issue #310, VK3NV):
/// same `nsync` return value, plus the per-sync-symbol tone energies the
/// hard version computes and throws away.
///
/// `sync_quality_generic` examines all `NTONES` energies per known sync
/// symbol, finds the winner, and reduces the observation to
/// `best == expected` — one bit. So
///
/// ```text
/// E_expected = 9.8, best wrong = 9.5   ->  +1
/// E_expected = 9.8, best wrong = 1.2   ->  +1
/// ```
///
/// contribute identically despite carrying very different confidence.
/// This fills `out[i] = (E_expected, E_best_wrong)` for each sync symbol
/// so a caller can compare margin formulations
/// (`E_exp - E_wrong`, `E_exp / E_wrong`,
/// `(E_exp - E_wrong) / (E_exp + E_wrong)`, …) offline without another
/// instrumentation pass.
///
/// **No new spectral work**: `symbol_spectra` has already produced these
/// values before any `sync_quality*` call runs. The extra cost over the
/// hard version is one comparison per tone — the loop tracks the maximum
/// over all tones (for `best`, unchanged) *and* the maximum over tones
/// other than the expected one, in the same pass.
///
/// `out` is caller-provided rather than allocated so this stays usable
/// on embedded, where a per-candidate `Vec` in the candidate loop is
/// exactly the shape that has caused trouble before. Size it with
/// [`sync_symbol_count`]; a shorter slice is filled as far as it goes
/// and the `nsync` return stays correct either way.
///
/// **Diagnostic for now.** Nothing in the decode path calls this, and
/// whether the extra information separates expensive false survivors
/// from decode-bearing candidates any better than raw `nsync` is the
/// open question (#310) — see
/// `tests/fst4_sweep.rs (removed 2026-12-11, in git history)::fst4_60_diag_soft_costas_margin_separation`.
pub fn sync_quality_soft_generic<P: SyncFrontEnd, S: SpecScalar>(
    cs: &[Cmplx<S>],
    out: &mut [(f32, f32)],
) -> u32
where
    S::Wide: PartialOrd,
{
    let ntones = P::NTONES as usize;
    let mut count = 0u32;
    let mut idx = 0usize;
    for block in P::SYNC_MODE.blocks() {
        let start = block.start_symbol as usize;
        for (t, &expected) in block.pattern.iter().enumerate() {
            let sym = start + t;
            let exp = expected as usize;

            // Tone 0 seeds both maxima. Same strict-`>` tie-break as
            // `sync_quality_generic`, which matches Fortran `maxloc`
            // returning the FIRST index on ties.
            let v0 = cs[sym * ntones].norm_sqr_wide();
            let mut best = 0usize;
            let mut best_val = v0;
            let mut e_exp = if exp == 0 { Some(v0) } else { None };
            let mut e_wrong = if exp == 0 { None } else { Some(v0) };

            for a in 1..ntones {
                let v = cs[sym * ntones + a].norm_sqr_wide();
                if v > best_val {
                    best_val = v;
                    best = a;
                }
                if a == exp {
                    e_exp = Some(v);
                } else if e_wrong.is_none_or(|w| v > w) {
                    e_wrong = Some(v);
                }
            }

            if best == exp {
                count += 1;
            }
            if let Some(slot) = out.get_mut(idx) {
                *slot = (
                    e_exp.map(S::wide_to_f32).unwrap_or(0.0),
                    e_wrong.map(S::wide_to_f32).unwrap_or(0.0),
                );
            }
            idx += 1;
        }
    }
    count
}
