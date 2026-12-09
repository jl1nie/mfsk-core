//! Per-symbol complex demodulation on the 375 Hz baseband.
//!
//! Faithful port of WSJT-X `wsprd.c::noncoherent_sequence_detection`
//! (line 342). Runs four explicit complex oscillators per symbol — one
//! per WSPR tone at `fp ± 0.5·df` and `fp ± 1.5·df` — accumulates the
//! 256 baseband samples that make up one symbol, and stores the
//! resulting complex amplitude per (tone, symbol) into an `IsQs` table.
//!
//! That table feeds two paths:
//!  - **nblock = 1** (this slice): per-symbol bit metric
//!    `bm[i] = |p_data1| − |p_data0|`, matching the magnitude formula
//!    from `wsprd.c:451-468` with no coherent block sum.
//!  - **nblock = 2 / 3 / 6 / 9** (next slice): coherent block sum of
//!    complex amplitudes across consecutive symbols *with phase
//!    tracking* between symbols (`cm, sm` rotation), then take the
//!    magnitude of the coherent sum. ~3 dB SNR gain per doubling of
//!    `nblock` over non-coherent detection — this is what wsprd uses
//!    in pass 3 and what gets us the W5BIT / NM7J / W3BI weak decodes.

use alloc::vec;

use core::f32::consts::PI;
#[cfg(not(feature = "std"))]
use num_traits::Float;

use super::WSPR_SYNC_VECTOR;
use super::baseband::BASEBAND_RATE;

/// WSPR tone spacing in Hz. Identical to `df = 375.0 / 256.0` from
/// `wsprd.c:355` (line 355: `dt = 1.0/375.0`, line 357: `df = 375/256`).
pub const TONE_SPACING_HZ: f32 = BASEBAND_RATE / 256.0; // = 1.4648437...

/// Samples per symbol on the baseband. Matches `nspersym = 256` from
/// `wsprd.c:355` and `noncoherent_sequence_detection`'s inner DFT
/// length.
pub const NSPS_BASEBAND: usize = 256;

/// Total channel symbols in a WSPR frame.
pub const N_SYMBOLS: usize = 162;

/// Per-(tone, symbol) complex amplitude table, sized `[4][162]`.
/// Output of [`tone_amplitudes`]. Layout: `is[tone][symbol]`,
/// `qs[tone][symbol]` — same as wsprd's `is[4][162]` and `qs[4][162]`.
#[derive(Clone, Debug)]
pub struct IsQs {
    /// `is[tone][symbol]` — in-phase coherent sum over one symbol's
    /// 256 baseband samples mixed against the per-tone oscillator.
    pub is: [[f32; N_SYMBOLS]; 4],
    /// `qs[tone][symbol]` — quadrature counterpart.
    pub qs: [[f32; N_SYMBOLS]; 4],
    /// Per-(tone, symbol) inter-symbol phase advance (cos / sin).
    /// Used by coherent block detection (next slice) to correctly
    /// rotate the complex amplitude when summing across symbols.
    /// Matches wsprd's `cf` / `sf` arrays.
    pub cf: [[f32; N_SYMBOLS]; 4],
    pub sf: [[f32; N_SYMBOLS]; 4],
}

impl IsQs {
    /// All-zero table, for a scratch buffer whose contents are about
    /// to be overwritten by [`tone_amplitudes_into`] — not a
    /// `#[derive(Default)]` because array `Default` impls for
    /// arbitrary `N` are a newer addition and this crate's MSRV isn't
    /// pinned to require it.
    pub(crate) fn zeroed() -> Self {
        IsQs {
            is: [[0.0f32; N_SYMBOLS]; 4],
            qs: [[0.0f32; N_SYMBOLS]; 4],
            cf: [[0.0f32; N_SYMBOLS]; 4],
            sf: [[0.0f32; N_SYMBOLS]; 4],
        }
    }
}

/// Build per-tone complex amplitudes for all 162 WSPR symbols on a
/// 375 Hz complex baseband. `f0_baseband_hz` is the tone-CENTER
/// frequency relative to the 1500 Hz dial (so `f0 = 0` means tone
/// center at 1500 Hz, which is **between** tones 1 and 2 of a WSPR
/// signal whose tone 0 sits at 1500 − 1.5·df Hz). `lag` is the
/// baseband sample index where symbol 0 starts; `drift_hz` is the
/// linear-drift coefficient (full Hz of drift over the whole frame).
///
/// Mirrors `wsprd.c:354-436`. The four explicit oscillators sit at:
///   tone 0: fp − 1.5·df
///   tone 1: fp − 0.5·df
///   tone 2: fp + 0.5·df
///   tone 3: fp + 1.5·df
/// where `fp = f0 + drift/2 · (i − 81)/81` per symbol `i`. This
/// drift-compensated layout is what lets coherent block detection
/// accumulate energy across multi-second windows on real (drifting)
/// WSPR signals.
pub fn tone_amplitudes(
    idat: &[f32],
    qdat: &[f32],
    f0_baseband_hz: f32,
    lag: i32,
    drift_hz: f32,
) -> IsQs {
    let mut isqs = IsQs::zeroed();
    tone_amplitudes_into(idat, qdat, f0_baseband_hz, lag, drift_hz, &mut isqs);
    isqs
}

/// [`tone_amplitudes`], writing into a caller-owned `out` instead of
/// returning a fresh `IsQs`.
///
/// Exists so a caller doing repeated evaluations against a moving
/// alignment — `wspr::decode::refine_cascade`'s 13-eval search — can
/// hold exactly **two** `IsQs`-sized buffers (a "current" and a
/// "best", ping-ponged via [`core::mem::swap`]) for the whole search
/// instead of one fresh by-value return per call site. Each `IsQs` is
/// 10 368 B; this crate's own embedded stack audit
/// (`docs/notes/WSPR_EMBEDDED_MEASUREMENT_RESULTS.md`, "Stack") found
/// `refine_cascade`'s peak dominated by "several 10 368-byte `IsQs`
/// live at once" — plausible with the old by-value `eval` closure
/// called from five distinct source locations (one `let` binding per
/// call site is exactly the shape that defeats naive stack-slot
/// reuse), and this fixes it by construction rather than hoping the
/// optimizer coalesces temporaries it has no obligation to.
pub fn tone_amplitudes_into(
    idat: &[f32],
    qdat: &[f32],
    f0_baseband_hz: f32,
    lag: i32,
    drift_hz: f32,
    out: &mut IsQs,
) {
    #[cfg(feature = "instrument")]
    super::instrument::bump(&super::instrument::TONE_AMPLITUDES);
    debug_assert_eq!(idat.len(), qdat.len());
    let np = idat.len() as i32;
    let dt = 1.0 / BASEBAND_RATE;
    let df = TONE_SPACING_HZ;
    let twopidt = 2.0 * PI * dt;
    let df15 = df * 1.5;
    let df05 = df * 0.5;
    let isqs = out;

    // Per-tone oscillator lookup (reused across symbols when the
    // drift-corrected freq fp is unchanged from the previous symbol —
    // wsprd does this optimisation; we just rebuild every symbol for
    // clarity, the cost is trivial at NSPS=256).
    let mut c0 = [0.0f32; NSPS_BASEBAND + 1];
    let mut s0 = [0.0f32; NSPS_BASEBAND + 1];
    let mut c1 = [0.0f32; NSPS_BASEBAND + 1];
    let mut s1 = [0.0f32; NSPS_BASEBAND + 1];
    let mut c2 = [0.0f32; NSPS_BASEBAND + 1];
    let mut s2 = [0.0f32; NSPS_BASEBAND + 1];
    let mut c3 = [0.0f32; NSPS_BASEBAND + 1];
    let mut s3 = [0.0f32; NSPS_BASEBAND + 1];

    for i in 0..N_SYMBOLS {
        let fp = f0_baseband_hz + (drift_hz / 2.0) * ((i as f32 - 81.0) / 81.0);

        let dphi0 = twopidt * (fp - df15);
        let dphi1 = twopidt * (fp - df05);
        let dphi2 = twopidt * (fp + df05);
        let dphi3 = twopidt * (fp + df15);
        let (cdphi0, sdphi0) = (dphi0.cos(), dphi0.sin());
        let (cdphi1, sdphi1) = (dphi1.cos(), dphi1.sin());
        let (cdphi2, sdphi2) = (dphi2.cos(), dphi2.sin());
        let (cdphi3, sdphi3) = (dphi3.cos(), dphi3.sin());

        c0[0] = 1.0;
        s0[0] = 0.0;
        c1[0] = 1.0;
        s1[0] = 0.0;
        c2[0] = 1.0;
        s2[0] = 0.0;
        c3[0] = 1.0;
        s3[0] = 0.0;
        for j in 1..=NSPS_BASEBAND {
            c0[j] = c0[j - 1] * cdphi0 - s0[j - 1] * sdphi0;
            s0[j] = c0[j - 1] * sdphi0 + s0[j - 1] * cdphi0;
            c1[j] = c1[j - 1] * cdphi1 - s1[j - 1] * sdphi1;
            s1[j] = c1[j - 1] * sdphi1 + s1[j - 1] * cdphi1;
            c2[j] = c2[j - 1] * cdphi2 - s2[j - 1] * sdphi2;
            s2[j] = c2[j - 1] * sdphi2 + s2[j - 1] * cdphi2;
            c3[j] = c3[j - 1] * cdphi3 - s3[j - 1] * sdphi3;
            s3[j] = c3[j - 1] * sdphi3 + s3[j - 1] * cdphi3;
        }

        // wsprd `wsprd.c:413-416`: store the 256-sample-on tone phase
        // (= the inter-symbol rotation) for the coherent block step.
        isqs.cf[0][i] = c0[NSPS_BASEBAND];
        isqs.sf[0][i] = s0[NSPS_BASEBAND];
        isqs.cf[1][i] = c1[NSPS_BASEBAND];
        isqs.sf[1][i] = s1[NSPS_BASEBAND];
        isqs.cf[2][i] = c2[NSPS_BASEBAND];
        isqs.sf[2][i] = s2[NSPS_BASEBAND];
        isqs.cf[3][i] = c3[NSPS_BASEBAND];
        isqs.sf[3][i] = s3[NSPS_BASEBAND];

        // Mix one symbol's 256 baseband samples against each of the
        // 4 tone oscillators. wsprd `wsprd.c:418-435` literal port.
        let mut i0_acc = 0.0f32;
        let mut q0_acc = 0.0f32;
        let mut i1_acc = 0.0f32;
        let mut q1_acc = 0.0f32;
        let mut i2_acc = 0.0f32;
        let mut q2_acc = 0.0f32;
        let mut i3_acc = 0.0f32;
        let mut q3_acc = 0.0f32;
        for j in 0..NSPS_BASEBAND {
            let k = lag + (i as i32) * (NSPS_BASEBAND as i32) + (j as i32);
            if k > 0 && k < np {
                let id = idat[k as usize];
                let qd = qdat[k as usize];
                i0_acc += id * c0[j] + qd * s0[j];
                q0_acc += -id * s0[j] + qd * c0[j];
                i1_acc += id * c1[j] + qd * s1[j];
                q1_acc += -id * s1[j] + qd * c1[j];
                i2_acc += id * c2[j] + qd * s2[j];
                q2_acc += -id * s2[j] + qd * c2[j];
                i3_acc += id * c3[j] + qd * s3[j];
                q3_acc += -id * s3[j] + qd * c3[j];
            }
        }
        isqs.is[0][i] = i0_acc;
        isqs.qs[0][i] = q0_acc;
        isqs.is[1][i] = i1_acc;
        isqs.qs[1][i] = q1_acc;
        isqs.is[2][i] = i2_acc;
        isqs.qs[2][i] = q2_acc;
        isqs.is[3][i] = i3_acc;
        isqs.qs[3][i] = q3_acc;
    }
}

/// Per-symbol non-coherent bit metric (`nblock = 1` path of
/// `noncoherent_sequence_detection`). For each symbol `i`:
/// ```text
///   sync = WSPR_SYNC_VECTOR[i]     (∈ {0, 1})
///   data = 0 → tone (sync), data = 1 → tone (sync + 2)
///   bm[i] = |is_data1 + j·qs_data1| − |is_data0 + j·qs_data0|
/// ```
///
/// Then z-score normalise the 162-element bm vector (matches wsprd's
/// `normalizebmet` plus `symfac/fac` scale). Output is bm scaled by
/// `LLR_SCALE` so the same Fano metric calibration that works for
/// FT4 / FT8 in `core::fec::ConvFano` works here.
pub fn nblock1_bit_metrics(isqs: &IsQs) -> [f32; N_SYMBOLS] {
    nblock1_bit_metrics_opt(isqs, false)
}

/// [`nblock1_bit_metrics`] with wsprd's `bitmetric` (`bitbybit`)
/// normalisation — the fourth rung of its blocksize ladder.
///
/// `wsprd.c:465-468`:
///
/// ```c
/// fsymb[i+ib] = xm1 - xm0;
/// if (bitbybit == 1) {
///     fsymb[i+ib] = fsymb[i+ib] / (xm1 > xm0 ? xm1 : xm0);
/// }
/// ```
///
/// Dividing each symbol's metric by the larger of its two tone powers
/// turns an *absolute* difference into a *relative* one, so a symbol's
/// confidence stops scaling with its own instantaneous amplitude. The
/// z-score normalisation applied to the whole 162-symbol vector
/// afterwards cannot do this — it only removes overall scale, not
/// symbol-to-symbol amplitude variation. That is why the rung exists
/// and why it should matter most on a fading channel.
///
/// `wsprd` reaches it via `ib == 4` → `blocksize = 1, bitmetric = 1`
/// (`wsprd.c:1318-1319`), and only on passes ≥ 1 — `nblocksize` is 1
/// on pass 0 and 4 afterwards (`wsprd.c:1001,1006`). This crate had
/// the `blocksize` axis of that ladder but not this one.
pub fn nblock1_bit_metrics_opt(isqs: &IsQs, bit_by_bit: bool) -> [f32; N_SYMBOLS] {
    let mut bm = [0.0f32; N_SYMBOLS];
    for i in 0..N_SYMBOLS {
        let sync = WSPR_SYNC_VECTOR[i] as usize;
        let t0 = sync; // data = 0
        let t1 = sync + 2; // data = 1
        let p0 = (isqs.is[t0][i].powi(2) + isqs.qs[t0][i].powi(2)).sqrt();
        let p1 = (isqs.is[t1][i].powi(2) + isqs.qs[t1][i].powi(2)).sqrt();
        // LLR convention: positive → bit 0 more likely (matches our
        // existing `mags_to_llrs`, `core::fec::ConvFano::build_branch_metrics`).
        bm[i] = p0 - p1;
        if bit_by_bit {
            let m = p0.max(p1);
            if m > 0.0 {
                bm[i] /= m;
            }
        }
    }
    // z-score normalise
    let n = N_SYMBOLS as f32;
    let mean = bm.iter().sum::<f32>() / n;
    let mean_sq = bm.iter().map(|x| x * x).sum::<f32>() / n;
    let var = mean_sq - mean * mean;
    let sig = if var > 0.0 {
        var.sqrt()
    } else {
        mean_sq.sqrt()
    };
    if sig > 0.0 {
        for x in bm.iter_mut() {
            *x /= sig;
        }
    }
    // Scale to Fano-friendly LLR magnitudes. wsprd uses symfac=50 then
    // quantises to ±127; our Fano takes float scaled by `LLR_SCALE`.
    const LLR_SCALE: f32 = 2.83;
    for x in bm.iter_mut() {
        *x *= LLR_SCALE;
    }
    bm
}

/// Coherent-block-sum bit metrics for `nblock ∈ {1, 2, 3}`. Faithful
/// port of `wsprd.c:438-470`: for each block of `nblock` consecutive
/// symbols, enumerate all `2^nblock` hypotheses for the data bits in
/// the block; for each hypothesis `j`, coherently accumulate the
/// per-tone IQ amplitudes across the block with running phase
/// rotation (`cm, sm` updated by each symbol's `cf[tone], sf[tone]`);
/// take the magnitude of the coherent sum; then for each bit position
/// `bm = max_p(bit=1) − max_p(bit=0)`.
///
/// SNR gain is roughly +3 dB / doubling of `nblock`, gated by the
/// channel coherence time. wsprd's pass 2 tries nblock=1, 2, 3.
/// `nblock` higher than 3 (= 6, 9) needs `162 / nblock` to divide
/// evenly, but in practice 6 / 9 add little above 3 on real WSPR
/// channels; we stop at 3 to keep the search tree small.
/// Sync-score correlation on a precomputed `IsQs` table. Sums the
/// magnitudes of tones consistent with `WSPR_SYNC_VECTOR` minus the
/// off-tones (matching wsprd's `sync_and_demodulate` output `sync1`).
/// Used by the mode-0 lag refine and mode-1 freq refine in
/// `decode_at_baseband_nblocks` to pick the best alignment WITHOUT
/// running Fano per cell — Fano is then run once at the final
/// refined alignment.
pub fn sync_score_isqs(isqs: &IsQs) -> f32 {
    let mut ss = 0.0f32;
    let mut pow = 0.0f32;
    for i in 0..N_SYMBOLS {
        // Magnitudes for the 4 tones at symbol i.
        let m: [f32; 4] =
            core::array::from_fn(|t| (isqs.is[t][i].powi(2) + isqs.qs[t][i].powi(2)).sqrt());
        let pr3 = WSPR_SYNC_VECTOR[i] as f32;
        // wsprd `wsprd.c:280` style: ss += (2·pr3 - 1) · ((p1+p3) - (p0+p2))
        ss += (2.0 * pr3 - 1.0) * ((m[1] + m[3]) - (m[0] + m[2]));
        pow += m[0] + m[1] + m[2] + m[3];
    }
    if pow > 0.0 { ss / pow } else { 0.0 }
}

/// The 7 x 7 kernel `K = I - (I + 1.5 R)^-1` of [`fading_bit_metrics`], for a Gaussian channel correlation `R` at 256/375 s and a 0.2 Hz 2-sigma spread (quiet fading plus
/// residual frequency error). `wspr_noncoherent.c` (v3.3.0-beta11) `kernel`, digit for digit.
#[rustfmt::skip]
const FADING_KERNEL: [[f64; 7]; 7] = [
    [0.40975263571, 0.270246790252, 0.111340858874, 0.00453218200744, -0.0294107380489, -0.0178243133924, 0.00209882624111],
    [0.270246790252, 0.286026674379, 0.2192056138, 0.109161203789, 0.0180141055206, -0.0208539042457, -0.0178243133924],
    [0.111340858874, 0.2192056138, 0.265562236183, 0.21923883576, 0.114572212792, 0.0180141055206, -0.0294107380489],
    [0.00453218200744, 0.109161203789, 0.21923883576, 0.266992908965, 0.21923883576, 0.109161203789, 0.00453218200744],
    [-0.0294107380489, 0.0180141055206, 0.114572212792, 0.21923883576, 0.265562236183, 0.2192056138, 0.111340858874],
    [-0.0178243133924, -0.0208539042457, 0.0180141055206, 0.109161203789, 0.2192056138, 0.286026674379, 0.270246790252],
    [0.00209882624111, -0.0178243133924, -0.0294107380489, 0.00453218200744, 0.111340858874, 0.270246790252, 0.40975263571],
];

/// A bounded frequency offset (Hz) from the short-lag correlations of the sync-allowed tones of `real` / `imag`, shrunk when three time segments disagree.
///
/// **Ported from** `lib/wsprd/wspr_demodulation.c` `consensus_frequency` (`97ff38da6`, v3.3.0-beta13), in the C's precision (`f64`). The grid is -0.15..=0.15 Hz in 0.01 Hz
/// steps, scored relative to zero offset so that a flat spectrum selects 0; the first maximum wins (`>`), as in the C.
fn consensus_frequency(real: &[f64; N_SYMBOLS], imag: &[f64; N_SYMBOLS]) -> f64 {
    const SEGMENTS: usize = 3;
    const POOLED: usize = SEGMENTS;
    const MAX_LAG: usize = 4;
    let radians_per_hz = core::f64::consts::TAU * 256.0 / 375.0;
    let mut cr = [[0f64; MAX_LAG + 1]; SEGMENTS + 1];
    let mut ci = [[0f64; MAX_LAG + 1]; SEGMENTS + 1];
    let mut weights = [0f64; MAX_LAG + 1];
    for lag in 1..=MAX_LAG {
        let spread = radians_per_hz * 0.05 * lag as f64;
        weights[lag] = (-0.5 * spread * spread).exp();
        for i in lag..N_SYMBOLS {
            let j = i - lag;
            let x = real[i] * real[j] + imag[i] * imag[j];
            let y = imag[i] * real[j] - real[i] * imag[j];
            cr[POOLED][lag] += x;
            ci[POOLED][lag] += y;
            let segment = i / (N_SYMBOLS / SEGMENTS);
            if segment == j / (N_SYMBOLS / SEGMENTS) {
                cr[segment][lag] += x;
                ci[segment][lag] += y;
            }
        }
    }

    let mut best = [0f64; SEGMENTS + 1];
    let mut frequency = [0f64; SEGMENTS + 1];
    for grid in -15..=15i32 {
        let mut score = [0f64; SEGMENTS + 1];
        for lag in 1..=MAX_LAG {
            let angle = radians_per_hz * (f64::from(grid) * 0.01) * lag as f64;
            let x = weights[lag] * (angle.cos() - 1.0);
            let y = weights[lag] * angle.sin();
            for s in 0..=POOLED {
                score[s] += cr[s][lag] * x + ci[s][lag] * y;
            }
        }
        for s in 0..=POOLED {
            if score[s] > best[s] {
                best[s] = score[s];
                frequency[s] = f64::from(grid) * 0.01;
            }
        }
    }
    let full = frequency[POOLED];
    if full == 0.0 {
        return 0.0;
    }
    let mut disagreement = 0f64;
    for &f in &frequency[..SEGMENTS] {
        let delta = f - full;
        disagreement += delta * delta;
    }
    full * (full * full / (full * full + disagreement / SEGMENTS as f64))
}

/// The `(cos, sin)` of the phase step by which WSJT-X v3.3.0-beta13 rotates every symbol's phasor before the fading metric, or `None` when the estimate is 0 (the rotation
/// is then the identity, bit for bit).
///
/// **Ported from** `lib/wsprd/wspr_demodulation.c` `refine_fading_phase` (`97ff38da6`): the sync-allowed tones of each symbol (`tone` and `tone + 2`, summed in `f32` as the C does) are
/// brought to a common phase by the accumulated symbol-boundary phasor of tone 0, and [`consensus_frequency`] of the result is the correction. The C rotates all four tones'
/// phasors into a scratch copy; the metric reads only tone 0's ([`fading_bit_metrics`]), so only those are rotated here, on read, and nothing is copied.
fn fading_phase_correction(isqs: &IsQs) -> Option<(f64, f64)> {
    let tau = core::f64::consts::TAU;
    let period = 256.0 / 375.0;
    let mut real = [0f64; N_SYMBOLS];
    let mut imag = [0f64; N_SYMBOLS];
    let (mut phase_real, mut phase_imag) = (1f64, 0f64);
    for i in 0..N_SYMBOLS {
        let tone = WSPR_SYNC_VECTOR[i] as usize;
        let x = f64::from(isqs.is[tone][i] + isqs.is[tone + 2][i]);
        let y = f64::from(isqs.qs[tone][i] + isqs.qs[tone + 2][i]);
        real[i] = x * phase_real + y * phase_imag;
        imag[i] = y * phase_real - x * phase_imag;
        let (cf, sf) = (f64::from(isqs.cf[0][i]), f64::from(isqs.sf[0][i]));
        let next = phase_real * cf - phase_imag * sf;
        phase_imag = phase_imag * cf + phase_real * sf;
        phase_real = next;
    }
    let correction = consensus_frequency(&real, &imag);
    if correction == 0.0 {
        return None;
    }
    let angle = tau * correction * period;
    Some((angle.cos(), angle.sin()))
}

/// The fifth demodulation trial of WSJT-X v3.3.0-beta11 (its phasors refined by the frequency estimate of v3.3.0-beta13): seven-symbol overlapping likelihoods that model locally correlated (Rayleigh) fading, `blocksize` 7.
///
/// **Ported from** `lib/wsprd/wspr_noncoherent.c` `wspr_fading_soft_metrics` (`b7cf7fdf7`, `184381a6f`), in the C's own precision: the arithmetic is `f64`, the tones
/// `f32` (`is`, `qs`, `cf`, `sf` are the C's `real`, `imag`, `phase_real`, `phase_imag`), a symbol's metric is stored as `f32`. Per symbol, the window of seven symbols
/// around it (clamped to `0..=155`), the 128 data hypotheses of the window scored by `power / noise` with `power = z^H K z` (`K` is `FADING_KERNEL`; walked in Gray
/// order so that one hypothesis step changes one tone and `Kz` is updated by one column), and the metric is
/// `max1 - max0 + ln(sum exp(score - max1)) - ln(sum exp(score - max0))` over the hypotheses with the symbol's bit 1 and 0. `noise` is the mean power of the 324 tones
/// that are *not* transmitted (`1 - sync`, `3 - sync`).
///
/// Returned in this crate's sign (positive: bit 0 more likely, the C's positive is bit 1), unnormalised: the soft symbols Fano and OSD read are made from it by
/// [`wsprd_normalised_symbols`](crate::fec::conv::fano::wsprd_normalised_symbols), which is `scale_metrics` (divide by the standard deviation, `symfac`, clamp, `+ 128`).
/// All zero when `noise` is not a positive finite number, where the C writes 128 for every symbol.
pub fn fading_bit_metrics(isqs: &IsQs) -> [f32; N_SYMBOLS] {
    const WINDOW: usize = 7;
    const SEQUENCES: usize = 1 << WINDOW;
    let mut out = [0.0f32; N_SYMBOLS];

    // `noise`: the tones the symbol did not use, `real * real + imag * imag` in `f32` and added in `f64`.
    let mut noise = 0f64;
    for (symbol, &sync) in WSPR_SYNC_VECTOR.iter().enumerate() {
        let mut tone = 1 - sync as usize;
        while tone < 4 {
            let (re, im) = (isqs.is[tone][symbol], isqs.qs[tone][symbol]);
            noise += f64::from(re * re + im * im);
            tone += 2;
        }
    }
    noise /= 324.0;
    if noise.is_nan() || noise <= 0.0 || !noise.is_finite() {
        return out;
    }
    // beta13's `refine_fading_phase`: a rotation of tone 0's boundary phasors, stored as `float` as in the C
    let rotation = fading_phase_correction(isqs);
    let boundary = |s: usize| -> (f64, f64) {
        let (x, y) = (f64::from(isqs.cf[0][s]), f64::from(isqs.sf[0][s]));
        match rotation {
            Some((c, sn)) => (
                f64::from((x * c - y * sn) as f32),
                f64::from((y * c + x * sn) as f32),
            ),
            None => (x, y),
        }
    };

    for symbol in 0..N_SYMBOLS {
        let first = (symbol as isize - (WINDOW / 2) as isize)
            .clamp(0, (N_SYMBOLS - WINDOW) as isize) as usize;
        let mask = 1usize << (WINDOW - 1 - (symbol - first));
        let mut tone_real = [[0f64; 2]; WINDOW];
        let mut tone_imag = [[0f64; 2]; WINDOW];
        let (mut phase_real, mut phase_imag) = (1f64, 0f64);
        for offset in 0..WINDOW {
            let s = first + offset;
            for bit in 0..2 {
                let tone = WSPR_SYNC_VECTOR[s] as usize + 2 * bit;
                let (re, im) = (f64::from(isqs.is[tone][s]), f64::from(isqs.qs[tone][s]));
                tone_real[offset][bit] = re * phase_real + im * phase_imag;
                tone_imag[offset][bit] = im * phase_real - re * phase_imag;
            }
            // Integer tone spacing makes the boundary phase independent of the data bit.
            let (cf, sf) = boundary(s);
            let next_real = phase_real * cf - phase_imag * sf;
            phase_imag = phase_imag * cf + phase_real * sf;
            phase_real = next_real;
        }

        let mut real = [0f64; WINDOW];
        let mut imag = [0f64; WINDOW];
        let mut projected_real = [0f64; WINDOW];
        let mut projected_imag = [0f64; WINDOW];
        for i in 0..WINDOW {
            real[i] = tone_real[i][0];
            imag[i] = tone_imag[i][0];
        }
        for i in 0..WINDOW {
            for j in 0..WINDOW {
                projected_real[i] += FADING_KERNEL[i][j] * real[j];
                projected_imag[i] += FADING_KERNEL[i][j] * imag[j];
            }
        }
        let mut power = 0f64;
        for i in 0..WINDOW {
            power += real[i] * projected_real[i] + imag[i] * projected_imag[i];
        }

        let mut score = [0f64; SEQUENCES];
        let mut maximum = [f64::NEG_INFINITY; 2];
        let mut previous = 0usize;
        for index in 0..SEQUENCES {
            let sequence = index ^ (index >> 1);
            if index != 0 {
                // Gray order changes one tone, so updating `Kz` costs only one column.
                let changed = sequence ^ previous;
                let bit = changed.trailing_zeros() as usize;
                let offset = WINDOW - 1 - bit;
                let value = (sequence >> bit) & 1;
                let delta_real = tone_real[offset][value] - real[offset];
                let delta_imag = tone_imag[offset][value] - imag[offset];
                power += 2.0
                    * (delta_real * projected_real[offset] + delta_imag * projected_imag[offset])
                    + FADING_KERNEL[offset][offset]
                        * (delta_real * delta_real + delta_imag * delta_imag);
                for i in 0..WINDOW {
                    projected_real[i] += FADING_KERNEL[i][offset] * delta_real;
                    projected_imag[i] += FADING_KERNEL[i][offset] * delta_imag;
                }
                real[offset] = tone_real[offset][value];
                imag[offset] = tone_imag[offset][value];
            }
            score[sequence] = power / noise;
            let value = usize::from(sequence & mask != 0);
            if score[sequence] > maximum[value] {
                maximum[value] = score[sequence];
            }
            previous = sequence;
        }
        let mut probability = [0f64; 2];
        for (sequence, &sc) in score.iter().enumerate() {
            let value = usize::from(sequence & mask != 0);
            probability[value] += (sc - maximum[value]).exp();
        }
        let metric = maximum[1] - maximum[0] + probability[1].ln() - probability[0].ln();
        // The C stores `float metrics[162]`; this crate's sign is the opposite.
        out[symbol] = -(metric as f32);
    }
    out
}

pub fn nblock_bit_metrics(isqs: &IsQs, nblock: usize) -> [f32; N_SYMBOLS] {
    debug_assert!(matches!(nblock, 1..=3));
    if nblock == 1 {
        return nblock1_bit_metrics(isqs);
    }
    let nseq = 1usize << nblock;
    let mut bm = [0.0f32; N_SYMBOLS];
    let mut p = vec![0.0f32; nseq];

    let mut i = 0usize;
    while i + nblock <= N_SYMBOLS {
        for j in 0..nseq {
            let mut xi = 0.0f32;
            let mut xq = 0.0f32;
            let mut cm = 1.0f32;
            let mut sm = 0.0f32;
            for ib in 0..nblock {
                // bit `ib` (MSB-first) of `j` is the data bit for symbol i+ib.
                let b = (j >> (nblock - 1 - ib)) & 1;
                let itone = WSPR_SYNC_VECTOR[i + ib] as usize + 2 * b;
                let is_t = isqs.is[itone][i + ib];
                let qs_t = isqs.qs[itone][i + ib];
                xi += is_t * cm + qs_t * sm;
                xq += qs_t * cm - is_t * sm;
                let cf_t = isqs.cf[itone][i + ib];
                let sf_t = isqs.sf[itone][i + ib];
                let cmp = cf_t * cm - sf_t * sm;
                let smp = sf_t * cm + cf_t * sm;
                cm = cmp;
                sm = smp;
            }
            p[j] = (xi * xi + xq * xq).sqrt();
        }
        for ib in 0..nblock {
            let imask = 1usize << (nblock - 1 - ib);
            let mut xm1 = 0.0f32;
            let mut xm0 = 0.0f32;
            for j in 0..nseq {
                if (j & imask) != 0 {
                    if p[j] > xm1 {
                        xm1 = p[j];
                    }
                } else if p[j] > xm0 {
                    xm0 = p[j];
                }
            }
            // LLR convention: positive → bit 0 more likely.
            bm[i + ib] = xm0 - xm1;
        }
        i += nblock;
    }
    // Tail symbols (when 162 isn't divisible by nblock): fall back to
    // nblock=1 metrics for the remaining symbols. nblock=2 leaves 0
    // tail (162/2=81), nblock=3 leaves 0 tail (162/3=54). So this is a
    // no-op for the supported nblock values, but kept for safety.
    while i < N_SYMBOLS {
        let sync = WSPR_SYNC_VECTOR[i] as usize;
        let p0 = (isqs.is[sync][i].powi(2) + isqs.qs[sync][i].powi(2)).sqrt();
        let p1 = (isqs.is[sync + 2][i].powi(2) + isqs.qs[sync + 2][i].powi(2)).sqrt();
        bm[i] = p0 - p1;
        i += 1;
    }
    // z-score normalise + LLR_SCALE, identical to nblock=1 path.
    let n = N_SYMBOLS as f32;
    let mean = bm.iter().sum::<f32>() / n;
    let mean_sq = bm.iter().map(|x| x * x).sum::<f32>() / n;
    let var = mean_sq - mean * mean;
    let sig = if var > 0.0 {
        var.sqrt()
    } else {
        mean_sq.sqrt()
    };
    if sig > 0.0 {
        for x in bm.iter_mut() {
            *x /= sig;
        }
    }
    const LLR_SCALE: f32 = 2.83;
    for x in bm.iter_mut() {
        *x *= LLR_SCALE;
    }
    bm
}

/// Bit metrics from an already-decimated 375 Hz baseband at the
/// supplied (`f0_audio_hz`, `lag_audio`, `drift_hz`). Use this when
/// running many candidates against the same audio — call
/// [`super::baseband::decimate_to_baseband`] once, then this for each
/// candidate.
pub fn bit_metrics_from_baseband(
    idat: &[f32],
    qdat: &[f32],
    f0_audio_hz: f32,
    lag_audio: i32,
    drift_hz: f32,
) -> [f32; N_SYMBOLS] {
    bit_metrics_from_baseband_nblock(idat, qdat, f0_audio_hz, lag_audio, drift_hz, 1)
}

/// Coherent-block-sum variant of [`bit_metrics_from_baseband`].
/// `nblock ∈ {1, 2, 3}`. nblock = 1 matches the original noncoherent
/// per-symbol path.
pub fn bit_metrics_from_baseband_nblock(
    idat: &[f32],
    qdat: &[f32],
    f0_audio_hz: f32,
    lag_audio: i32,
    drift_hz: f32,
    nblock: usize,
) -> [f32; N_SYMBOLS] {
    let f0_baseband_hz = f0_audio_hz - super::baseband::CENTER_HZ;
    // Audio rate / baseband rate ratio is 12000 / 375 = 32; lag scales accordingly.
    let lag_baseband = lag_audio / 32;
    let isqs = tone_amplitudes(idat, qdat, f0_baseband_hz, lag_baseband, drift_hz);
    nblock_bit_metrics(&isqs, nblock)
}

/// Convenience: full 162-bit-metric pipeline at nblock=1 from
/// 12 kHz audio. Decimate → tone amplitudes at the requested
/// (`f0_audio_hz`, `lag_audio`) → bit metrics.
///
/// **Performance note**: this decimates inside the call. For the
/// hot path (multi-candidate `decode_scan`), use
/// [`bit_metrics_from_baseband`] with a cached
/// `(idat, qdat)` instead.
pub fn bit_metrics_from_audio(
    audio: &[f32],
    f0_audio_hz: f32,
    lag_audio: i32,
    drift_hz: f32,
) -> [f32; N_SYMBOLS] {
    let (idat, qdat) = super::baseband::decimate_to_baseband(audio);
    bit_metrics_from_baseband(&idat, &qdat, f0_audio_hz, lag_audio, drift_hz)
}

#[cfg(test)]
mod bitmetric_tests {
    use super::*;

    /// Build an `IsQs` where every symbol carries the same *relative*
    /// tone contrast but wildly different absolute amplitude.
    fn contrast_isqs() -> IsQs {
        let mut z = IsQs {
            is: [[0.0; N_SYMBOLS]; 4],
            qs: [[0.0; N_SYMBOLS]; 4],
            cf: [[0.0; N_SYMBOLS]; 4],
            sf: [[0.0; N_SYMBOLS]; 4],
        };
        for i in 0..N_SYMBOLS {
            // Amplitude swings 1x .. 100x across the frame — a stand-in
            // for the deep fading `bitbybit` exists to handle.
            let amp = 1.0 + (i as f32) * 0.6;
            let sync = WSPR_SYNC_VECTOR[i] as usize;
            // data = 0 twice as strong as data = 1, at every symbol.
            z.is[sync][i] = 2.0 * amp;
            z.is[sync + 2][i] = amp;
        }
        z
    }

    /// wsprd's `bitbybit` divides each symbol's metric by the larger of
    /// its two tone powers (`wsprd.c:465-468`), turning an absolute
    /// difference into a relative one. With constant tone contrast and
    /// varying amplitude, that must flatten the metric vector — which
    /// the plain metric cannot do, because it tracks amplitude.
    ///
    /// Both rungs run through this module's own z-score pass
    /// afterwards, so compare *spread*, not absolute values: the
    /// z-score removes overall scale but cannot remove symbol-to-symbol
    /// amplitude variation, which is precisely why the rung exists.
    #[test]
    fn bitbybit_normalises_away_per_symbol_amplitude() {
        let z = contrast_isqs();
        let plain = nblock1_bit_metrics_opt(&z, false);
        let bybit = nblock1_bit_metrics_opt(&z, true);

        let spread = |v: &[f32; N_SYMBOLS]| {
            let min = v.iter().cloned().fold(f32::INFINITY, f32::min);
            let max = v.iter().cloned().fold(f32::NEG_INFINITY, f32::max);
            max - min
        };

        // Plain: metric tracks the 1x..~97x amplitude ramp.
        assert!(
            spread(&plain) > 1.0,
            "plain metric should track amplitude, spread was {}",
            spread(&plain)
        );
        // bitbybit: p0 = 2·p1 at every symbol, so every relative metric
        // is (2a − a) / 2a = 0.5 regardless of `a` — a flat vector.
        assert!(
            spread(&bybit) < 1e-4,
            "bitbybit should flatten the metric, spread was {}",
            spread(&bybit)
        );
    }

    /// `nblock1_bit_metrics` must stay exactly the un-normalised rung.
    #[test]
    fn plain_wrapper_matches_opt_false() {
        let z = contrast_isqs();
        assert_eq!(nblock1_bit_metrics(&z), nblock1_bit_metrics_opt(&z, false));
    }

    /// A phasor that advances by `2 pi f 256/375` a symbol is a frequency error of `f`: `consensus_frequency` finds it with its sign (the grid is 0.01 Hz), and a
    /// flat sequence or all zeros is no error at all. (Where the segments disagree it shrinks the estimate: the oracle record with a frequency step tests that,
    /// against the C, in `tests/wspr_fading_oracle.rs`.)
    #[test]
    fn consensus_frequency_has_the_sign_of_the_error_and_is_neutral_without_one() {
        let rotating = |f: f64| {
            let step = 2.0 * core::f64::consts::PI * f * 256.0 / 375.0;
            let mut re = [0f64; N_SYMBOLS];
            let mut im = [0f64; N_SYMBOLS];
            for i in 0..N_SYMBOLS {
                (im[i], re[i]) = (step * i as f64).sin_cos();
            }
            (re, im)
        };
        for f in [0.10, -0.07, 0.03, 0.15, -0.15] {
            let (re, im) = rotating(f);
            let got = consensus_frequency(&re, &im);
            assert!((got - f).abs() < 1.0e-9, "{f}: {got}");
        }
        let (re, im) = rotating(0.0);
        assert_eq!(consensus_frequency(&re, &im), 0.0);
        assert_eq!(
            consensus_frequency(&[0.0; N_SYMBOLS], &[0.0; N_SYMBOLS]),
            0.0
        );
        // beyond the grid: the edge, not further
        let (re, im) = rotating(0.4);
        assert!(consensus_frequency(&re, &im).abs() <= 0.15 + 1.0e-9);
    }

    /// With no energy (all zero tones) there is nothing to rotate: no correction, so `fading_bit_metrics` reads the phasors as they are.
    #[test]
    fn no_correction_for_a_silent_frame() {
        assert!(fading_phase_correction(&IsQs::zeroed()).is_none());
    }
}
