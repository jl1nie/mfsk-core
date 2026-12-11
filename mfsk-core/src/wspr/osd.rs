//! This crate's own Ordered-Statistics Decoding for the WSPR K=32 r=½ convolutional code:
//! the last-resort fallback the [`Depth`](crate::decoder::Depth) mapping runs when Fano fails
//! to converge on a weak signal (e.g. W3BI at -27 dB on the WSJT-X golden).
//!
//! **Not a port of `osdwspr.f90`, and a deliberate divergence from `wsprd -o n`** (CLAUDE.md
//! §2.1). It shares the idea (reliability-sorted most-reliable basis, Gaussian elimination,
//! re-encoding of low-weight error patterns) but sweeps **every** order-1 and order-2 pattern
//! (50 + 1225 trials) with none of `osdwspr`'s `nt` / `ntheta` pruning or `npre` pattern boxes,
//! sorts with Rust's sort, not `indexx.f90` (which decides the ties), and reads the float soft
//! symbols, not `wsprd`'s quantised ones. Measured against `wsprd` on a preloaded callsign
//! table it matches none of `-o 0..5` (`docs/notes/WSPRD_PARITY.md`);
//! `wspr::osdwspr` is the line-for-line port, used for `WsprOsd::Wsprd`.
//!
//! Algorithm:
//! 1. Hard-decision the received soft codeword; reliability = |LLR|.
//! 2. Sort coded-bit columns by reliability (desc).
//! 3. Gaussian-eliminate the sorted generator matrix `G` so its first
//!    K columns form the identity (the "most reliable basis", MRB).
//! 4. Take the K hardest-decided bits as the order-0 message `m0`.
//!    Encode → order-0 codeword `c0`, distance `d0 = Σ |LLR| · err`.
//! 5. Order-1, then order-2: flip each MRB bit, then each pair, re-encode,
//!    keep the codeword with smallest distance.
//! 6. Convert the recovered codeword's K-bit message back to the 50
//!    info bits via re-running Fano on the hard codeword (zero hard
//!    errors → trivial Fano convergence).
//!
//! Order 3 (`osdwspr`'s `-o 5`) is not run. On the WSJT-X golden this recovers W3BI at
//! -27 dB SNR while keeping per-call cost under a few ms.

use alloc::vec;

use crate::engine::{FecCodec, FecOpts};
use crate::fec::ConvFano;

pub(crate) const N: usize = 162;
pub(crate) const K: usize = 50;

/// Captures every LLR vector that actually reaches [`osd_decode`]
/// during a test run — the differential-testing input a bit-packing
/// rewrite of `g` (see `docs/notes/WSPR_EMBEDDED_MEASUREMENT_RESULTS.md`'s
/// stack audit) would need.
///
/// Why capture rather than hand-construct test vectors: `osd_decode`
/// is reached only when Fano fails *and* the candidate's callsign is
/// already confirmed, so an artificial "encode a message, flip some
/// bits" input carries the flipper's assumptions about what a
/// realistic failure pattern looks like — exactly the kind of guess
/// this crate's own history (the `nhardmin ≤ 44` threshold this
/// module's own doc comment describes replacing) has shown to be
/// unreliable. Real LLR vectors from an AWGN sweep, harvested by
/// running the existing production call path, carry no such
/// assumption: whatever a rewrite is diffed against is exactly what
/// production would have handed the old implementation.
#[cfg(all(any(test, feature = "internal-testing"), feature = "std"))]
pub(crate) mod capture {
    use alloc::vec::Vec;
    use std::sync::Mutex;

    pub static INPUTS: Mutex<Vec<[f32; super::N]>> = Mutex::new(Vec::new());

    pub fn reset() {
        INPUTS.lock().expect("capture mutex poisoned").clear();
    }

    #[must_use]
    pub fn snapshot() -> Vec<[f32; super::N]> {
        INPUTS.lock().expect("capture mutex poisoned").clone()
    }
}

/// Generator matrix `G[K][N]`: row `i` = the codeword produced by
/// encoding the unit vector with `1` at position `i`. K=50 info bits
/// → N=162 coded bits via the K=32 r=½ Layland-Lushbaugh polynomial.
///
/// Built lazily on first `osd_decode` call from `ConvFano::encode`,
/// then frozen in a `OnceLock`. Saves recomputing on every call.
#[cfg(feature = "std")]
fn gen_matrix() -> &'static [[u8; N]; K] {
    use std::sync::OnceLock;
    static GEN: OnceLock<[[u8; N]; K]> = OnceLock::new();
    GEN.get_or_init(build_gen_matrix)
}

/// Without `std` there is no `OnceLock` (neither `core` nor `alloc` has a lazily set
/// static), so the matrix is built on each call. 50 short encodes, next to a Gaussian
/// elimination over 50 × 162; a `no_std` caller that decodes WSPR a lot can hold its own.
#[cfg(not(feature = "std"))]
fn gen_matrix() -> alloc::boxed::Box<[[u8; N]; K]> {
    alloc::boxed::Box::new(build_gen_matrix())
}

fn build_gen_matrix() -> [[u8; N]; K] {
    let codec = ConvFano;
    let mut g = [[0u8; N]; K];
    let mut info = [0u8; K];
    let mut codeword = vec![0u8; N];
    for i in 0..K {
        info.fill(0);
        info[i] = 1;
        codec.encode(&info, &mut codeword);
        g[i].copy_from_slice(&codeword);
    }
    g
}

/// OSD decode: returns the 50-bit info **and** the number of hard
/// errors between the recovered codeword and the input hard
/// decisions. Caller should reject results with too many hard errors
/// (typical threshold: `nhardmin ≤ 36..56` of 162) since OSD will
/// always synthesise *some* valid codeword from any input — the hard-
/// error count is the only signal of how plausible that codeword is.
///
/// `llrs` are deinterleaved soft symbols (positive → bit 0 more
/// likely, matches our Fano sign convention). Returns `None` if
/// Gaussian elimination fails (rare, signals a degenerate reliability
/// ordering) or the info-extraction Fano round-trip fails.
pub fn osd_decode(llrs: &[f32; N]) -> Option<([u8; K], u32)> {
    #[cfg(all(any(test, feature = "internal-testing"), feature = "std"))]
    capture::INPUTS
        .lock()
        .expect("capture mutex poisoned")
        .push(*llrs);

    // Hard decisions and reliability magnitudes. Our LLR sign is
    // "positive = bit 0", so hard bit = (llr < 0) as u8 (bit 1 when
    // negative).
    let mut hard = [0u8; N];
    let mut absllr = [0.0f32; N];
    for i in 0..N {
        hard[i] = if llrs[i] < 0.0 { 1 } else { 0 };
        absllr[i] = llrs[i].abs();
    }

    // Sort indices by reliability descending.
    let mut indices: [usize; N] = core::array::from_fn(|i| i);
    indices.sort_by(|&a, &b| {
        absllr[b]
            .partial_cmp(&absllr[a])
            .unwrap_or(core::cmp::Ordering::Equal)
    });

    // Reorder G's columns and the hard/absllr vectors by `indices`.
    let g0 = gen_matrix();
    let mut g: [[u8; N]; K] = [[0u8; N]; K];
    let mut hard_perm = [0u8; N];
    let mut abs_perm = [0.0f32; N];
    let mut perm = indices;
    for (col_out, &col_src) in indices.iter().enumerate() {
        for row in 0..K {
            g[row][col_out] = g0[row][col_src];
        }
        hard_perm[col_out] = hard[col_src];
        abs_perm[col_out] = absllr[col_src];
    }

    // Gaussian elimination: make the leftmost K columns of `g` the
    // identity matrix (the MRB). If a pivot can't be found in column
    // `id` within columns [id, K+20), bail out — the code is too
    // degenerate at this reliability ordering.
    for id in 0..K {
        let mut pivot_col = None;
        for icol in id..(K + 20).min(N) {
            if g[id][icol] == 1 {
                pivot_col = Some(icol);
                break;
            }
        }
        let icol = pivot_col?;
        if icol != id {
            // Swap columns `id` and `icol` across all rows.
            for row in 0..K {
                g[row].swap(id, icol);
            }
            hard_perm.swap(id, icol);
            abs_perm.swap(id, icol);
            perm.swap(id, icol);
        }
        // Eliminate other rows that have 1 in column `id`.
        for row in 0..K {
            if row != id && g[row][id] == 1 {
                for c in 0..N {
                    g[row][c] ^= g[id][c];
                }
            }
        }
    }

    // Order-0 message = first K bits of permuted hard decisions.
    let mut m0 = [0u8; K];
    m0.copy_from_slice(&hard_perm[..K]);

    let encode = |me: &[u8; K]| -> [u8; N] {
        let mut cw = [0u8; N];
        // After Gaussian elimination, columns 0..K are identity, so
        // cw[0..K] = me. cw[K..N] = Σ_i (me[i] · g[i][K..N]).
        cw[..K].copy_from_slice(me);
        for i in 0..K {
            if me[i] == 1 {
                for c in K..N {
                    cw[c] ^= g[i][c];
                }
            }
        }
        cw
    };

    let distance = |cw: &[u8; N]| -> f32 {
        let mut d = 0.0f32;
        for i in 0..N {
            if cw[i] != hard_perm[i] {
                d += abs_perm[i];
            }
        }
        d
    };

    let c0 = encode(&m0);
    let mut best_d = distance(&c0);
    let mut best_cw = c0;

    // Order-1: flip each of the K MRB bits. K = 50 trials.
    for n1 in 0..K {
        let mut me = m0;
        me[n1] ^= 1;
        let cw = encode(&me);
        let d = distance(&cw);
        if d < best_d {
            best_d = d;
            best_cw = cw;
        }
    }

    // Order-2: flip pairs of MRB bits. C(50,2) = 1225 trials. wsprd's
    // `osdwspr.f90` uses up to nord=3 (with `ndeep=5`); order-2 alone
    // covers most weak-signal recovery on the WSPR golden WAV without
    // the runtime cost of order-3 (≈ 19 600 trials).
    for n1 in 0..K {
        for n2 in (n1 + 1)..K {
            let mut me = m0;
            me[n1] ^= 1;
            me[n2] ^= 1;
            let cw = encode(&me);
            let d = distance(&cw);
            if d < best_d {
                best_d = d;
                best_cw = cw;
            }
        }
    }

    // Un-permute the codeword back to natural coded-bit order.
    let mut cw_natural = [0u8; N];
    for (perm_i, &orig_i) in perm.iter().enumerate() {
        cw_natural[orig_i] = best_cw[perm_i];
    }

    // Recover info bits: build hard-decision LLRs from the codeword
    // (±127 magnitude) and run Fano. Convergence is trivial since
    // the codeword has zero hard errors against itself.
    let mut hard_llrs = [0.0f32; N];
    for i in 0..N {
        hard_llrs[i] = if cw_natural[i] == 0 { 127.0 } else { -127.0 };
    }
    let codec = ConvFano;
    let res = codec.decode_soft(&hard_llrs, &FecOpts::default())?;
    if res.hard_errors > 0 {
        // OSD output didn't match a valid codeword — give up.
        return None;
    }
    let mut info = [0u8; K];
    info.copy_from_slice(&res.info);
    // nhardmin: bits where the recovered codeword disagrees with the
    // original hard decisions. Compute in NATURAL order (cw_natural
    // vs hard) — both vectors are in coded-bit order at this point.
    let mut nhardmin = 0u32;
    for i in 0..N {
        if cw_natural[i] != hard[i] {
            nhardmin += 1;
        }
    }
    Some((info, nhardmin))
}

/// Bit-packed variant of [`osd_decode`], same algorithm, same output
/// on every input — see `wspr_osd_packed_matches_unpacked`
/// (`tests/wspr_sweep.rs` (deleted 2026-12-11, in git history)) for the differential test this is meant to
/// pass, run against 1626+ real LLR vectors harvested from an AWGN
/// sweep rather than hand-picked cases.
///
/// Written for the embedded stack budget: `osd_decode`'s own frame is
/// ~12.2 KB, two-thirds of it `g: [[u8; N]; K]` at 8100 B — a
/// byte-per-bit copy of a matrix whose entries are only ever 0 or 1.
/// Packing each row into `PACKED_WORDS` `u32`s cuts that to ~1.2 KB,
/// and the same packing shrinks every other N-bit codeword this
/// function carries (`c0`, `best_cw`, `cw` inside `encode`) from
/// [u8; N] (162 B) to `[u32; PACKED_WORDS]` (24 B) — the *whole*
/// frame comes in under ~5 KB, not just the matrix term.
///
/// Row XOR during Gaussian elimination — the hottest inner loop,
/// O(N) per elimination and up to K·(K−1) eliminations — goes from
/// 162 per-byte XORs to `PACKED_WORDS` per-word XORs, correctness-
/// preserving because XOR is bitwise regardless of how the bits are
/// grouped. `distance` similarly turns a 162-iteration branch-per-bit
/// loop into a packed XOR plus a scan over only the *differing* bits
/// (`trailing_zeros` + clear-lowest-set-bit), touching fewer positions
/// whenever the two codewords are close — which they usually are,
/// since OSD's whole premise is searching near the hard-decision
/// starting point.
///
/// Column *permutation* (building the initial packed `g` from the
/// reliability-sorted `indices`) and column *swap* (during pivoting)
/// stay bit-at-a-time — packing buys nothing there, since those steps
/// touch one column across all `K` rows rather than one row across
/// all `N` columns, and `K` = 50 is already small.
pub fn osd_decode_packed(llrs: &[f32; N]) -> Option<([u8; K], u32)> {
    #[cfg(all(any(test, feature = "internal-testing"), feature = "std"))]
    capture::INPUTS
        .lock()
        .expect("capture mutex poisoned")
        .push(*llrs);

    const PACKED_WORDS: usize = N.div_ceil(32);
    type Packed = [u32; PACKED_WORDS];

    #[inline]
    fn get_bit(row: &Packed, i: usize) -> u8 {
        ((row[i / 32] >> (i % 32)) & 1) as u8
    }
    #[inline]
    fn set_bit(row: &mut Packed, i: usize, v: u8) {
        let mask = 1u32 << (i % 32);
        if v == 1 {
            row[i / 32] |= mask;
        } else {
            row[i / 32] &= !mask;
        }
    }
    #[inline]
    fn xor_into(a: &mut Packed, b: &Packed) {
        for w in 0..PACKED_WORDS {
            a[w] ^= b[w];
        }
    }
    fn pack(bits: &[u8]) -> Packed {
        let mut out = [0u32; PACKED_WORDS];
        for (i, &b) in bits.iter().enumerate() {
            if b == 1 {
                out[i / 32] |= 1 << (i % 32);
            }
        }
        out
    }

    let mut hard = [0u8; N];
    let mut absllr = [0.0f32; N];
    for i in 0..N {
        hard[i] = if llrs[i] < 0.0 { 1 } else { 0 };
        absllr[i] = llrs[i].abs();
    }

    let mut indices: [usize; N] = core::array::from_fn(|i| i);
    indices.sort_by(|&a, &b| {
        absllr[b]
            .partial_cmp(&absllr[a])
            .unwrap_or(core::cmp::Ordering::Equal)
    });

    // Permute-and-pack in one pass: g[row] is g0[row] with columns
    // reordered by `indices`, packed directly — no unpacked
    // intermediate the way `osd_decode` builds one.
    let g0 = gen_matrix();
    let mut g: [Packed; K] = [[0u32; PACKED_WORDS]; K];
    let mut hard_perm = [0u8; N];
    let mut abs_perm = [0.0f32; N];
    let mut perm = indices;
    for (col_out, &col_src) in indices.iter().enumerate() {
        for row in 0..K {
            if g0[row][col_src] == 1 {
                set_bit(&mut g[row], col_out, 1);
            }
        }
        hard_perm[col_out] = hard[col_src];
        abs_perm[col_out] = absllr[col_src];
    }

    // Gaussian elimination — identical structure to `osd_decode`'s,
    // operating on packed rows. Pivot search / column swap stay
    // bit-at-a-time (see doc comment); row elimination is the packed
    // win.
    for id in 0..K {
        let mut pivot_col = None;
        for icol in id..(K + 20).min(N) {
            if get_bit(&g[id], icol) == 1 {
                pivot_col = Some(icol);
                break;
            }
        }
        let icol = pivot_col?;
        if icol != id {
            for row in 0..K {
                let a = get_bit(&g[row], id);
                let b = get_bit(&g[row], icol);
                set_bit(&mut g[row], id, b);
                set_bit(&mut g[row], icol, a);
            }
            hard_perm.swap(id, icol);
            abs_perm.swap(id, icol);
            perm.swap(id, icol);
        }
        let pivot_row = g[id];
        for row in 0..K {
            if row != id && get_bit(&g[row], id) == 1 {
                xor_into(&mut g[row], &pivot_row);
            }
        }
    }

    let mut m0 = [0u8; K];
    m0.copy_from_slice(&hard_perm[..K]);
    let hard_perm_packed = pack(&hard_perm);

    // Full-width row XOR reproduces cw[0..K] = me automatically: after
    // elimination, column j < K has a 1 only in row j, so XORing rows
    // where me[row] == 1 picks out exactly me[j] in column j. Same
    // result as `osd_decode`'s `cw[..K].copy_from_slice(me)` +
    // explicit `cw[c] ^= g[i][c]` for c in K..N, just derived from one
    // packed XOR instead of two separate steps.
    let encode = |me: &[u8; K]| -> Packed {
        let mut cw = [0u32; PACKED_WORDS];
        for i in 0..K {
            if me[i] == 1 {
                xor_into(&mut cw, &g[i]);
            }
        }
        cw
    };

    let distance = |cw: &Packed| -> f32 {
        let mut d = 0.0f32;
        for w in 0..PACKED_WORDS {
            let mut diff = cw[w] ^ hard_perm_packed[w];
            while diff != 0 {
                let bit = diff.trailing_zeros() as usize;
                let i = w * 32 + bit;
                if i < N {
                    d += abs_perm[i];
                }
                diff &= diff - 1; // clear lowest set bit
            }
        }
        d
    };

    let c0 = encode(&m0);
    let mut best_d = distance(&c0);
    let mut best_cw = c0;

    for n1 in 0..K {
        let mut me = m0;
        me[n1] ^= 1;
        let cw = encode(&me);
        let d = distance(&cw);
        if d < best_d {
            best_d = d;
            best_cw = cw;
        }
    }

    for n1 in 0..K {
        for n2 in (n1 + 1)..K {
            let mut me = m0;
            me[n1] ^= 1;
            me[n2] ^= 1;
            let cw = encode(&me);
            let d = distance(&cw);
            if d < best_d {
                best_d = d;
                best_cw = cw;
            }
        }
    }

    let mut cw_natural = [0u8; N];
    for (perm_i, &orig_i) in perm.iter().enumerate() {
        cw_natural[orig_i] = get_bit(&best_cw, perm_i);
    }

    let mut hard_llrs = [0.0f32; N];
    for i in 0..N {
        hard_llrs[i] = if cw_natural[i] == 0 { 127.0 } else { -127.0 };
    }
    let codec = ConvFano;
    let res = codec.decode_soft(&hard_llrs, &FecOpts::default())?;
    if res.hard_errors > 0 {
        return None;
    }
    let mut info = [0u8; K];
    info.copy_from_slice(&res.info);
    let mut nhardmin = 0u32;
    for i in 0..N {
        if cw_natural[i] != hard[i] {
            nhardmin += 1;
        }
    }
    Some((info, nhardmin))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The matrix is the same whether it is cached (`std`) or built per call (no `std`):
    /// both come from `build_gen_matrix`, and every row is the codeword of a unit vector.
    #[test]
    fn the_generator_matrix_is_the_encode_of_each_unit_vector() {
        let g = build_gen_matrix();
        assert!(
            *gen_matrix() == g,
            "the accessor returns what the builder builds"
        );
        let mut info = [0u8; K];
        let mut codeword = vec![0u8; N];
        for i in [0, 1, K / 2, K - 1] {
            info.fill(0);
            info[i] = 1;
            ConvFano.encode(&info, &mut codeword);
            assert_eq!(g[i][..], codeword[..], "row {i}");
        }
    }

    #[test]
    fn osd_runs_without_panic() {
        // Spot-check that osd_decode handles arbitrary LLRs without
        // panicking. Recall behaviour is exercised by the WSJT-X
        // golden-recall integration test (`wspr_wsjtx_samples`),
        // which is the only practical way to validate end-to-end OSD
        // correctness for a non-systematic convolutional code.
        let llrs = [1.0f32; N];
        let _ = osd_decode(&llrs); // None or Some — both fine
    }

    #[test]
    fn osd_packed_runs_without_panic() {
        let llrs = [1.0f32; N];
        let _ = osd_decode_packed(&llrs);
    }

    /// Cheap smoke check with a handful of synthetic LLR patterns —
    /// the real bar is `wspr_osd_packed_matches_unpacked`
    /// (`tests/wspr_sweep.rs` (deleted 2026-12-11, in git history)) against harvested real inputs; this
    /// just catches a gross break early, in a unit test that runs on
    /// every `cargo test` rather than only `--ignored`.
    #[test]
    fn osd_packed_matches_unpacked_on_synthetic_inputs() {
        let patterns: [[f32; N]; 4] = [
            [1.0f32; N],
            [-1.0f32; N],
            core::array::from_fn(|i| if i % 2 == 0 { 3.0 } else { -3.0 }),
            core::array::from_fn(|i| ((i as f32 * 37.0) % 41.0) - 20.0),
        ];
        for (i, llrs) in patterns.iter().enumerate() {
            let a = osd_decode(llrs);
            let b = osd_decode_packed(llrs);
            assert_eq!(a, b, "pattern {i} diverged: unpacked={a:?} packed={b:?}");
        }
    }
}
