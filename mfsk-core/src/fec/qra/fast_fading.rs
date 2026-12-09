//! Fast-fading intrinsic-probability metric for Q65.
//!
//! Direct port of `q65_intrinsics_fastfading` and
//! `q65_esnodb_fastfading` from `lib/qra/q65/q65.c` (Nico Palermo
//! IV3NWV / Joe Taylor K1JT). The plain AWGN
//! [`crate::fec::qra::QraCode::mfsk_bessel_metric`] front end assumes a
//! single sinusoid per tone bin; that loses 5–8 dB on channels with
//! significant Doppler spread (lunar libration at microwave EME, fast
//! aircraft scatter, etc.). The fast-fading metric models the per-tone
//! energy as smeared across a calibrated number of adjacent FFT bins
//! and recovers most of that loss.
//!
//! ## Inputs
//!
//! Both functions consume a **wide energy spectrogram** with shape
//! `nN × nBinsPerSymbol` floats laid out row-major, where:
//!
//! - `nN` is the (punctured) codeword length — 63 for Q65.
//! - `nBinsPerSymbol = nM × nBinsPerTone + 2 × `[`Q65_GUARD_BINS`] and `nM = 64`
//!   (WSJT-X v3.3.0-beta13 `d91be9f8e`; up to beta11 the pad was `nM` bins a side).
//! - `nBinsPerTone = 1 << submode` (1, 2, 4, 8, 16, 32 for sub-modes A‥F)
//!   is the number of FFT bins per tone-spacing — equivalently
//!   `tone_spacing / df` rounded.
//!
//! Per symbol slot the bin layout is `[ GUARD leading-pad | nM tones ×
//! nBinsPerTone central bins | GUARD trailing-pad ]`. The pad is
//! intentional space for the spread-weighting window's tails.
//!
//! ## Tuning parameter
//!
//! `b90_ts` is the spread bandwidth × symbol period — the fraction
//! of the symbol's spectral energy that falls inside the central
//! ±B90/2 Hz, expressed in normalised units. Typical values range
//! from ~0.05 (tight, near-AWGN) to ~5 (severe spread).
//!
//! The C reference picks the table index via
//! `hidx = log(B90 / TS_QRA64) / log(1.09) - 0.499`, floored at 0. Up to row
//! 63 the Rust port consumes the same calibration tables in
//! `super::fading_tables`; past it, beta13's `q65_analytical_fading_taps`
//! (bin-integrated Gaussian / Lorentzian taps, at most
//! [`Q65_FASTFADING_MAXWEIGHTS`] of them) replaces the old clamp to row 63.

use alloc::vec;
use alloc::vec::Vec;
#[cfg(not(feature = "std"))]
use num_traits::Float;

use super::fading_tables::{GAUSS_LEN, GAUSS_TAPS, LORENTZ_LEN, LORENTZ_TAPS};
use super::pdmath;
use super::{QraCode, QraCodeType};

/// QRA64 reference symbol period used to scale `B90·Ts` into the
/// pre-computed table index. The fading tables were generated for
/// QRA64 (where `Ts = 0.576 s`); Q65 carries the same tables but
/// rescales `B90` so they remain valid at Q65's symbol period.
const TS_QRA64: f32 = 0.576;

/// Guard bins on each side of a symbol's 64-tone window: `Q65_GUARD_BINS` of `lib/qra/q65/q65.h` (128 since WSJT-X
/// v3.3.0-beta13 `d91be9f8e`, decoupled from the alphabet size `nM = 64`).
pub const Q65_GUARD_BINS: usize = 128;

/// The longest one-sided fading window: `Q65_FASTFADING_MAXWEIGTHS` of `q65.h` (`Q65_GUARD_BINS + 1`).
pub const Q65_FASTFADING_MAXWEIGHTS: usize = Q65_GUARD_BINS + 1;

/// Length of a wide row: `nBinsPerSymbol = nM * nBinsPerTone + 2 * Q65_GUARD_BINS` (`q65.c:q65_intrinsics_fastfading`).
pub const fn wide_row_len(big_m: usize, bins_per_tone: usize) -> usize {
    big_m * bins_per_tone + 2 * Q65_GUARD_BINS
}

/// Empirical Es/No degradation at maximum Doppler spread for the
/// QRA64 / Q65 channel — 8 dB at `B90 = 240 Hz`. Used to scale the
/// decoder's effective metric Es/No for a given spread bandwidth.
/// Mirrors the constant 240.0 baked into `q65_intrinsics_fastfading`.
const MAX_SPREAD_HZ: f32 = 240.0;

/// Two fading-shape models that ship with the Q65 reference. The
/// Gaussian model fits libration-limited EME and most AWGN-with-
/// jitter scenarios; the Lorentzian model has heavier tails and fits
/// some ionoscatter / meteor-burst signatures.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum FadingModel {
    Gaussian,
    Lorentzian,
}

/// Per-frame intermediate state captured by
/// [`intrinsics_fast_fading`] and consumed by [`esnodb_fast_fading`]
/// to estimate the decoded codeword's Es/No.
#[derive(Clone, Debug)]
pub struct FastFadingState {
    /// Effective decoder Es/No metric (linear) used to compute the
    /// weights — the AWGN metric scaled down by the spread-induced
    /// degradation factor.
    pub es_no_metric: f32,
    /// Estimated noise spectral density (with a known overestimate
    /// factor that's accounted for in [`esnodb_fast_fading`]).
    pub noise_var: f32,
    /// FFT bins per tone spacing. 1/2/4/8/16 for sub-modes A‥E.
    pub n_bins_per_tone: usize,
    /// FFT bins per symbol slot (`64 × n_bins_per_tone + 2 × `[`Q65_GUARD_BINS`]).
    pub n_bins_per_symbol: usize,
    /// One-sided fading window, length `(L + 1) / 2` where `L` is
    /// the (odd) full window length. Already pre-scaled by
    /// `Es/No / (1 + tap·Es/No) / σ²`.
    pub weights: Vec<f32>,
}

/// Submode index (0..=5 ⇒ A..F).
fn validate_submode(submode: u8) -> u8 {
    assert!(
        submode <= 5,
        "fast-fading submode must be 0..=5 (got {submode})"
    );
    submode
}

fn bins_per_tone(submode: u8) -> usize {
    1usize << validate_submode(submode)
}

/// Map `B90·Ts` to the fading-table row, capped at its last one (63): row `i` is
/// `fading_tables::{GAUSS,LORENTZ}_TAPS_{i+1}` (see [`FadingRow::with_taps`]).
///
/// `q65_intrinsics_fastfading`'s own `hidx` has no cap since WSJT-X v3.3.0-beta13: past 63 it uses analytic taps
/// ([`analytic_fading_taps`]), and then `FadingRow::new` is **not** `with_taps` of row 63. [`fading_row_is_analytic`] says
/// which side of that a spread is on.
pub fn fading_table_index(b90_ts: f32) -> usize {
    table_index(b90_ts)
}

/// `true` when `b90_ts` is past the last table row, so the window is [`analytic_fading_taps`]'s and not a table's.
pub fn fading_row_is_analytic(b90_ts: f32) -> bool {
    raw_index(b90_ts) > 63
}

/// Whether `b90_ts` is a spread the metric takes: finite and positive. (The C reference returns
/// `Q65_DECODE_INVPARAMS` for the rest; here [`intrinsics_fast_fading`] and [`FadingRow`] panic, so a decoder fed a
/// caller's value checks it first.)
pub fn spread_is_valid(b90_ts: f32) -> bool {
    b90_ts.is_finite() && b90_ts > 0.0
}

/// The one-sided analytic window `q65_analytical_fading_taps` builds for a spread past table row 63 (`hlen` taps, the
/// centre one last): what [`FadingRow::new`] uses there, for a caller that gives [`FadingRow::with_taps`] its own taps.
pub fn analytic_fading_taps(model: FadingModel, b90_ts: f32) -> Vec<f32> {
    analytic_taps(model, b90_ts, Q65_FASTFADING_MAXWEIGHTS)
}

fn table_index(b90_ts: f32) -> usize {
    raw_index(b90_ts).min(63)
}

/// `q65_intrinsics_fastfading`'s `hidx`, floored at 0 and **not** capped at the table's last row (63): past it the taps
/// are analytic ([`analytic_taps`]).
fn raw_index(b90_ts: f32) -> usize {
    let b90 = b90_ts / TS_QRA64;
    // The C source uses `(int)(... - 0.499)` which truncates toward
    // zero. For non-negative arguments that's equivalent to the
    // built-in cast (which also truncates toward zero in Rust).
    let raw = (b90.ln() / 1.09_f32.ln() - 0.499).floor() as i32;
    raw.max(0) as usize
}

/// The one-sided fading window of a spread: a table row up to `hidx` 63, the analytic taps beyond it.
enum Taps {
    Table(&'static [f32]),
    Analytic(Vec<f32>),
}

impl Taps {
    fn as_slice(&self) -> &[f32] {
        match self {
            Taps::Table(t) => t,
            Taps::Analytic(v) => v,
        }
    }
}

fn taps_for(model: FadingModel, b90_ts: f32) -> Taps {
    let hidx = raw_index(b90_ts);
    if hidx <= 63 {
        let (hlen, taps) = match model {
            FadingModel::Gaussian => (GAUSS_LEN[hidx], GAUSS_TAPS[hidx]),
            FadingModel::Lorentzian => (LORENTZ_LEN[hidx], LORENTZ_TAPS[hidx]),
        };
        debug_assert_eq!(taps.len(), hlen, "fading table length mismatch");
        Taps::Table(taps)
    } else {
        Taps::Analytic(analytic_taps(model, b90_ts, Q65_FASTFADING_MAXWEIGHTS))
    }
}

/// `q65_analytical_fading_taps` (`q65.c`, beta13 `5fba54a51`): the bin-integrated Gaussian or Lorentzian window of a
/// spread `b90_ts` (in bins), `hlen = ceil(b90_ts / 2) + 1` clamped to `2..=max_half_len` taps, centre tap last.
/// `B90 / sigma = 2 Phi^-1(0.95)` for the Gaussian and `B90 / HWHM = 2 tan(0.45 pi)` for the Lorentzian.
fn analytic_taps(model: FadingModel, b90_ts: f32, max_half_len: usize) -> Vec<f32> {
    const LORENTZ_B90_PER_GAMMA: f32 = 12.627_503;
    const GAUSS_B90_PER_SIGMA: f32 = 3.289_707_2;
    // clamped as a float first: a huge spread must not overflow the integer
    let hlen = ((0.5 * b90_ts).ceil().min(max_half_len as f32) as usize + 1).clamp(2, max_half_len);
    let mut taps = vec![0.0_f32; hlen];
    match model {
        FadingModel::Gaussian => {
            let sigma = b90_ts / GAUSS_B90_PER_SIGMA;
            let inv_scale = 1.0 / (core::f32::consts::SQRT_2 * sigma);
            for (k, g) in taps.iter_mut().enumerate() {
                let off = (hlen - 1 - k) as f32;
                *g = 0.5
                    * (libm::erff((off + 0.5) * inv_scale) - libm::erff((off - 0.5) * inv_scale));
            }
        }
        FadingModel::Lorentzian => {
            let inv_gamma = LORENTZ_B90_PER_GAMMA / b90_ts;
            for (k, g) in taps.iter_mut().enumerate() {
                let off = (hlen - 1 - k) as f32;
                *g = (libm::atanf((off + 0.5) * inv_gamma) - libm::atanf((off - 0.5) * inv_gamma))
                    / core::f32::consts::PI;
            }
        }
    }
    taps
}

/// The decoder's Es/No metric scaled for a spread (`q65.c:q65_intrinsics_fastfading`, beta13 `cc8b7351c`): the
/// `8 dB * log(B90) / log(240)` degradation with `B90` held to `[1, max(240, 2 * (MAXWEIGHTS - 1) / TS_QRA64)]`, so
/// that a spread below the table floor stays at the AWGN design value and one past the window does not keep inflating.
fn scaled_es_no_metric(decoder_es_no_metric: f32, b90_ts: f32) -> f32 {
    let max_window_b90 =
        (2.0 * (Q65_FASTFADING_MAXWEIGHTS - 1) as f32 / TS_QRA64).max(MAX_SPREAD_HZ);
    let b90 = (b90_ts / TS_QRA64).clamp(1.0, max_window_b90);
    let degrade_db = 8.0 * b90.ln() / MAX_SPREAD_HZ.ln();
    decoder_es_no_metric * 10_f32.powf(degrade_db / 10.0)
}

/// Codeword length the fast-fading metric expects on the wide-energy
/// input. For Q65 (`CrcPunctured2`) this is `N - 2 = 63`.
fn punctured_codeword_len(code: &QraCode) -> usize {
    match code.code_type {
        QraCodeType::Normal | QraCodeType::Crc => code.N,
        QraCodeType::CrcPunctured => code.N - 1,
        QraCodeType::CrcPunctured2 => code.N - 2,
    }
}

/// Build per-symbol probability distributions from a wide-energy
/// spectrogram, accounting for tone-energy spread under a Gaussian or
/// Lorentzian fading model.
///
/// Equivalent of `q65_intrinsics_fastfading` from the C reference.
///
/// - `code`: the underlying QRA code (used only for `M`, the alphabet
///   size, and to derive the punctured codeword length).
/// - `intrinsics`: output buffer, length `M × punctured_codeword_len`.
/// - `energies_wide`: input spectrogram, length
///   `punctured_codeword_len × (M × nBinsPerTone + 2 × `[`Q65_GUARD_BINS`]`)`.
/// - `submode`: 0..=5 corresponding to Q65 sub-modes A..F.
/// - `b90_ts`: spread bandwidth × symbol period, dimensionless.
/// - `model`: Gaussian or Lorentzian fading shape.
/// - `decoder_es_no_metric`: the AWGN-channel decoder Es/No (linear)
///   from `q65_init` — Q65 uses 2.8 dB scaled by `m·R`.
///
/// Returns the [`FastFadingState`] that
/// [`esnodb_fast_fading`] needs to estimate the decoded SNR.
///
/// Panics if `submode` is above 5 or `b90_ts` is not [`spread_is_valid`] (the C reference returns
/// `Q65_DECODE_INVPARAMS`). A frame whose mean energy is zero or not finite (no noise variance) gets uniform
/// probabilities and a state whose `noise_var` is not positive (`q65.c`'s `fNoiseVar > 0` guard returns an error there):
/// the caller skips the decode on `!(state.noise_var > 0.0)`.
pub fn intrinsics_fast_fading(
    code: &QraCode,
    intrinsics: &mut [f32],
    energies_wide: &[f32],
    submode: u8,
    b90_ts: f32,
    model: FadingModel,
    decoder_es_no_metric: f32,
) -> FastFadingState {
    let big_m = code.M;
    let n_n = punctured_codeword_len(code);
    let bpt = bins_per_tone(submode);
    let bins_per_symbol = wide_row_len(big_m, bpt);
    let total_bins = n_n * bins_per_symbol;

    assert_eq!(
        intrinsics.len(),
        big_m * n_n,
        "intrinsics_fast_fading: intrinsics buffer must be M*N"
    );
    assert_eq!(
        energies_wide.len(),
        total_bins,
        "intrinsics_fast_fading: energies_wide must be N*(M*nBinsPerTone + 2*Q65_GUARD_BINS)"
    );
    assert!(
        spread_is_valid(b90_ts),
        "intrinsics_fast_fading: b90_ts must be finite and positive (got {b90_ts})"
    );

    // Pick the weighting window for the requested spread: a calibrated
    // table row, or the analytic taps past row 63.
    let taps = taps_for(model, b90_ts);
    let taps = taps.as_slice();
    let hlen = taps.len();

    // Effective decoder Es/No: the AWGN metric scaled down by the
    // spread-induced degradation factor.
    let es_no_metric = scaled_es_no_metric(decoder_es_no_metric, b90_ts);

    // Average bin energy = noise variance + a known signal-fraction
    // overestimate. The overestimate cancels out in `esnodb_fast_fading`.
    let mut noise_var = energies_wide.iter().sum::<f32>() / total_bins as f32;
    noise_var /= 1.0 + es_no_metric / bins_per_symbol as f32;
    if noise_var.is_nan() || noise_var <= 0.0 {
        // `q65.c`: `if (!(fNoiseVar > 0.0f)) return Q65_DECODE_INVPARAMS;`
        intrinsics.fill(1.0 / big_m as f32);
        return FastFadingState {
            es_no_metric,
            noise_var,
            n_bins_per_tone: bpt,
            n_bins_per_symbol: bins_per_symbol,
            weights: vec![0.0; hlen],
        };
    }

    // Pre-scale weights once for the whole codeword.
    let mut weights = vec![0.0_f32; hlen];
    for k in 0..hlen {
        let t = taps[k] * es_no_metric;
        weights[k] = t / (1.0 + t) / noise_var;
    }

    let hhsz = hlen - 1; // count of symmetric (off-centre) taps
    let hlast = 2 * hhsz; // index of the centre tap when traversing the full window

    let mut sym_offset = Q65_GUARD_BINS; // central bin of tone 0 in symbol 0
    let mut ix_offset = 0usize;

    for _ in 0..n_n {
        let first_bin = sym_offset + 1 - hlen; // first bin of the symbol's window (`hlen <= GUARD + 1`)
        let row = &mut intrinsics[ix_offset..ix_offset + big_m];
        let mut max_logp = 0.0_f32;

        for k in 0..big_m {
            let centre = first_bin + k * bpt;
            let mut acc = 0.0_f32;
            // Symmetric off-centre taps.
            for j in 0..hhsz {
                acc += weights[j] * (energies_wide[centre + j] + energies_wide[centre + hlast - j]);
            }
            // Centre tap.
            acc += weights[hhsz] * energies_wide[centre + hhsz];

            row[k] = acc;
            if acc > max_logp {
                max_logp = acc;
            }
        }

        // log → exp normalisation, clamped to avoid f32 overflow.
        let mut sum = 0.0_f32;
        for v in row.iter_mut() {
            let x = (*v - max_logp).clamp(-85.0, 85.0);
            let e = x.exp();
            *v = e;
            sum += e;
        }
        let inv = if sum > 0.0 { 1.0 / sum } else { 0.0 };
        for v in row.iter_mut() {
            *v *= inv;
        }
        // Belt-and-braces: enforce a strict probability vector. In
        // pathological inputs (all energies zero, NaN propagation, …)
        // pdmath::norm is a no-op safety net since we already
        // normalised above, but it also protects against drift.
        pdmath::norm(row);

        sym_offset += bins_per_symbol;
        ix_offset += big_m;
    }

    FastFadingState {
        es_no_metric,
        noise_var,
        n_bins_per_tone: bpt,
        n_bins_per_symbol: bins_per_symbol,
        weights,
    }
}

/// The fast-fading metric of **one symbol row**, and nothing else (ported from `lib/qra/q65/q65.c`
/// `q65_intrinsics_fastfading`, with the division by the noise variance moved after the window sum: the probabilities equal
/// the C ones to float rounding, not to the bit): the stateless building block under
/// [`FastFadingStream`], for a decoder that has to lay out the rows its own way (several spreads from one row, the metrics
/// of several candidates interleaved, a store to spill them to).
///
/// A row's metric ([`metric`](Self::metric)) depends on that row alone (the `M`-bin padding at each end makes its fading
/// window self-contained) and **not on the noise variance**: the rows are scored with the weights `t / (1 + t)` before the
/// division by it, and that division belongs to the end ([`probabilities`](Self::probabilities)), when the mean energy of
/// every bin of the frame is known ([`noise_var`](Self::noise_var)). So the metrics can be kept, spilled and read back, and
/// normalised once the mean is known.
///
/// For several spreads, make one `FadingRow` for each (`b90_ts` and `es_no_metric` differ, so do the weights and the noise
/// variance) and score every row with each.
///
/// ```
/// # use mfsk_core::fec::qra::{FadingModel, FadingRow};
/// # use mfsk_core::fec::qra15_65_64::QRA15_65_64_IRR_E23 as CODE;
/// let fr = FadingRow::new(&CODE, 0, 0.05, FadingModel::Gaussian, 1.5);
/// let rows = vec![vec![1.0_f32; fr.bins_per_symbol()]; 63];
/// let mut metrics = vec![0.0_f32; 63 * fr.tones()];
/// let mut energy = 0.0_f32;
/// for (row, m) in rows.iter().zip(metrics.chunks_exact_mut(fr.tones())) {
///     fr.metric(row, m); // one row at a time; `metrics` may be written to a store and read back
///     energy += row.iter().sum::<f32>();
/// }
/// let noise_var = fr.noise_var(energy / (63 * fr.bins_per_symbol()) as f32);
/// let mut probs = vec![0.0_f32; fr.tones()];
/// fr.probabilities(&metrics[..fr.tones()], noise_var, &mut probs);
/// ```
#[derive(Clone, Debug)]
pub struct FadingRow {
    big_m: usize,
    bpt: usize,
    bins_per_symbol: usize,
    es_no_metric: f32,
    /// `t / (1 + t)` per tap: the weights before the division by the noise variance.
    raw_weights: Vec<f32>,
}

impl FadingRow {
    /// The metric of `code`'s alphabet (Q65's `QRA15_65_64_IRR_E23`) at `submode` (0..=5: A..F), spread `b90_ts` and
    /// `model`; `decoder_es_no_metric` as for [`intrinsics_fast_fading`]. Panics if `submode` is above 5 or `b90_ts` is
    /// not [`spread_is_valid`].
    pub fn new(
        code: &QraCode,
        submode: u8,
        b90_ts: f32,
        model: FadingModel,
        decoder_es_no_metric: f32,
    ) -> Self {
        let taps = taps_for(model, b90_ts);
        Self::with_taps(code, submode, b90_ts, taps.as_slice(), decoder_es_no_metric)
    }

    /// [`new`](Self::new) with the table row given by the caller: `taps` must be row
    /// [`fading_table_index`]`(b90_ts)` of the model, `fading_tables::GAUSS_TAPS_{i+1}` or
    /// `fading_tables::LORENTZ_TAPS_{i+1}` (then the result is `new`'s, bit for bit), for a spread whose row is
    /// below the table's last (rows 64 and up are the analytic taps, of up to [`Q65_FASTFADING_MAXWEIGHTS`] entries:
    /// `new` builds them with [`analytic_fading_taps`], and `with_taps` takes any slice of at most that length). `new` indexes the
    /// model's table of rows, so all 64 rows are linked (both models' when the model is not a constant); a
    /// decoder that names only the rows its spread sweep reaches keeps the others out of its image. Measured
    /// (armv7a-none-eabihf, `opt-level = "z"`, LTO, the four Lorentzian rows Q65-60D's sweep reached up to WSJT-X
    /// beta11; beta13's list reaches seven rows, and more at Deep depth: not re-measured):
    /// `.rodata` 4 144 -> 752 bytes. A wrong row is not detected: the metric is then that of another spread.
    pub fn with_taps(
        code: &QraCode,
        submode: u8,
        b90_ts: f32,
        taps: &[f32],
        decoder_es_no_metric: f32,
    ) -> Self {
        let big_m = code.M;
        let bpt = bins_per_tone(submode);
        assert!(
            spread_is_valid(b90_ts),
            "FadingRow: b90_ts must be finite and positive (got {b90_ts})"
        );
        assert!(
            (1..=Q65_FASTFADING_MAXWEIGHTS).contains(&taps.len()),
            "FadingRow: a fading window is 1..={Q65_FASTFADING_MAXWEIGHTS} taps (got {})",
            taps.len()
        );
        let es_no_metric = scaled_es_no_metric(decoder_es_no_metric, b90_ts);
        let raw_weights = taps
            .iter()
            .map(|&tap| {
                let t = tap * es_no_metric;
                t / (1.0 + t)
            })
            .collect();
        Self {
            big_m,
            bpt,
            bins_per_symbol: wide_row_len(big_m, bpt),
            es_no_metric,
            raw_weights,
        }
    }

    /// Tones of a symbol (`M`): the length of a row's metric and of its probabilities.
    pub fn tones(&self) -> usize {
        self.big_m
    }

    /// FFT bins per tone spacing: 1, 2, 4, 8, 16, 32 for sub-modes A..F.
    pub fn bins_per_tone(&self) -> usize {
        self.bpt
    }

    /// Length of a row: `M x bins per tone + 2 x `[`Q65_GUARD_BINS`].
    pub fn bins_per_symbol(&self) -> usize {
        self.bins_per_symbol
    }

    /// The decoder's Es/No metric (linear) scaled down by the spread-induced degradation.
    pub fn es_no_metric(&self) -> f32 {
        self.es_no_metric
    }

    /// The one-sided fading window `t / (1 + t)`, **before** the division by the noise variance (the weights of
    /// [`FastFadingState`] are this divided by it: see [`state`](Self::state)).
    pub fn weights(&self) -> &[f32] {
        &self.raw_weights
    }

    /// The `M` logits of one wide-energy `row` (`bins_per_symbol()` long), **before** the division by the noise variance:
    /// the weighted sums of the row's window around each tone.
    pub fn metric(&self, row: &[f32], out: &mut [f32]) {
        assert_eq!(
            row.len(),
            self.bins_per_symbol,
            "FadingRow::metric: a row is M*nBinsPerTone + 2*Q65_GUARD_BINS bins"
        );
        assert_eq!(out.len(), self.big_m, "FadingRow::metric: out must be M");
        let bpt = self.bpt;
        let hlen = self.raw_weights.len();
        let hhsz = hlen - 1; // off-centre taps on each side
        let hlast = 2 * hhsz; // the full window's last index
        // the window of tone 0, centred on bin `Q65_GUARD_BINS`; `GUARD + 1 - hlen` and not `GUARD - hlen + 1`: the
        // longest window is `GUARD + 1` taps, and `GUARD - (GUARD + 1)` overflows (a panic with overflow checks on)
        let first_bin = Q65_GUARD_BINS + 1 - hlen;
        for (k, o) in out.iter_mut().enumerate() {
            let centre = first_bin + k * bpt;
            let mut acc = 0.0_f32;
            for j in 0..hhsz {
                acc += self.raw_weights[j] * (row[centre + j] + row[centre + hlast - j]);
            }
            acc += self.raw_weights[hhsz] * row[centre + hhsz];
            *o = acc;
        }
    }

    /// The noise variance from `mean_energy`, the mean over **every bin of the frame's rows** (the sum of all of them over
    /// the number of bins): the mean divided by `1 + Es/No / bins_per_symbol` (the average bin energy is the noise variance
    /// plus a known signal-fraction overestimate, which cancels in [`esnodb_fast_fading`]).
    pub fn noise_var(&self, mean_energy: f32) -> f32 {
        let mut noise_var = mean_energy;
        noise_var /= 1.0 + self.es_no_metric / self.bins_per_symbol as f32;
        noise_var
    }

    /// The [`FastFadingState`] of a frame whose noise variance is `noise_var`, the input of [`esnodb_fast_fading`].
    pub fn state(&self, noise_var: f32) -> FastFadingState {
        FastFadingState {
            es_no_metric: self.es_no_metric,
            noise_var,
            n_bins_per_tone: self.bpt,
            n_bins_per_symbol: self.bins_per_symbol,
            weights: self.raw_weights.iter().map(|&w| w / noise_var).collect(),
        }
    }

    /// One symbol's probabilities from its `metric`: divided by `noise_var`, `exp` of the excess over the largest (clamped
    /// at +-85), normalised to a probability vector. `metric` and `out` are `M` long; `noise_var` must be positive and
    /// finite; a zero, negative or NaN one (a frame with no energy, `q65.c`'s `fNoiseVar > 0` guard) gives uniform
    /// probabilities, and the caller skips the decode.
    pub fn probabilities(&self, metric: &[f32], noise_var: f32, out: &mut [f32]) {
        assert_eq!(
            metric.len(),
            self.big_m,
            "FadingRow::probabilities: metric must be M"
        );
        assert_eq!(
            out.len(),
            self.big_m,
            "FadingRow::probabilities: out must be M"
        );
        if !(noise_var > 0.0 && noise_var.is_finite()) {
            out.fill(1.0 / self.big_m as f32);
            return;
        }
        let inv_var = 1.0 / noise_var;
        let mut max_logp = 0.0_f32;
        for (v, &l) in out.iter_mut().zip(metric) {
            let acc = l * inv_var;
            *v = acc;
            if acc > max_logp {
                max_logp = acc;
            }
        }
        let mut sum = 0.0_f32;
        for v in out.iter_mut() {
            let x = (*v - max_logp).clamp(-85.0, 85.0);
            let e = x.exp();
            *v = e;
            sum += e;
        }
        let inv = if sum > 0.0 { 1.0 / sum } else { 0.0 };
        for v in out.iter_mut() {
            *v *= inv;
        }
        pdmath::norm(out);
    }
}

/// [`intrinsics_fast_fading`], fed **one symbol row at a time**: for a decoder that cannot hold the wide-energy
/// spectrogram (`N x (M x bins per tone + 2 x 128)` floats: 80 KB for sub-mode A, 322 KB for E) and so builds it a row at a
/// time, from whatever makes rows (an FFT, a store read forward) in the order of the codeword. A [`FadingRow`] and the
/// bookkeeping for one codeword and one spread; a decoder that needs more than that (several spreads from a row, the
/// metrics of several candidates interleaved or spilled) uses [`FadingRow`] directly.
///
/// What is kept is the metric and nothing else: `N x M` `f32` (16 128 B), whatever the sub-mode. Only the noise
/// variance depends on all the rows (the mean energy of every bin), so the rows are scored with the weights **not yet
/// divided by it**, and [`finish`](Self::finish) applies `1 / noise_var` to the `N x M` logits and normalises, as
/// `intrinsics_fast_fading` does. That is one pass over the rows, with no need to know the mean in advance.
///
/// The probabilities equal [`intrinsics_fast_fading`]'s to float rounding, not to the bit (a sum of products each
/// divided by `noise_var`, against the sum divided once). The returned [`FastFadingState`] (`noise_var`, the weights)
/// is the same to the bit: the energy is summed in the same order.
///
/// The state is what [`esnodb_fast_fading`] takes, and that estimate (SNR reporting, not decoding) reads the wide
/// energies again once the codeword is decoded: a caller that wants it makes the rows a second time.
///
/// ```
/// # use mfsk_core::fec::qra::{FadingModel, FastFadingStream};
/// # use mfsk_core::fec::qra15_65_64::QRA15_65_64_IRR_E23 as CODE;
/// let mut s = FastFadingStream::new(&CODE, 0, 0.05, FadingModel::Gaussian, 1.5);
/// let row = vec![1.0_f32; s.bins_per_symbol()];
/// for _ in 0..s.symbols() {
///     s.push_row(&row);
/// }
/// let mut intrinsics = vec![0.0_f32; s.symbols() * 64];
/// let _state = s.finish(&mut intrinsics);
/// ```
#[derive(Clone, Debug)]
pub struct FastFadingStream {
    row: FadingRow,
    n_n: usize,
    /// The `N x M` logits so far, not yet divided by the noise variance.
    logits: Vec<f32>,
    rows: usize,
    energy_sum: f32,
}

impl FastFadingStream {
    /// Context for one codeword of `code` (Q65's `QRA15_65_64_IRR_E23`) at `submode` (0..=5: A..F), spread `b90_ts`
    /// and `model`; `decoder_es_no_metric` as for [`intrinsics_fast_fading`].
    pub fn new(
        code: &QraCode,
        submode: u8,
        b90_ts: f32,
        model: FadingModel,
        decoder_es_no_metric: f32,
    ) -> Self {
        let row = FadingRow::new(code, submode, b90_ts, model, decoder_es_no_metric);
        let n_n = punctured_codeword_len(code);
        Self {
            logits: vec![0.0; row.tones() * n_n],
            row,
            n_n,
            rows: 0,
            energy_sum: 0.0,
        }
    }

    /// Symbols (rows) of the codeword.
    pub fn symbols(&self) -> usize {
        self.n_n
    }

    /// Length of a row: `M x bins per tone + 2 x `[`Q65_GUARD_BINS`].
    pub fn bins_per_symbol(&self) -> usize {
        self.row.bins_per_symbol()
    }

    /// Rows pushed so far.
    pub fn rows_pushed(&self) -> usize {
        self.rows
    }

    /// The next symbol's wide-energy row (`bins_per_symbol()` long), in codeword order.
    pub fn push_row(&mut self, row: &[f32]) {
        assert_eq!(
            row.len(),
            self.row.bins_per_symbol(),
            "FastFadingStream::push_row: a row is M*nBinsPerTone + 2*Q65_GUARD_BINS bins"
        );
        assert!(
            self.rows < self.n_n,
            "FastFadingStream::push_row: more rows than the codeword has"
        );
        for &e in row {
            self.energy_sum += e;
        }
        let m = self.row.tones();
        self.row
            .metric(row, &mut self.logits[self.rows * m..(self.rows + 1) * m]);
        self.rows += 1;
    }

    /// Normalise: divide the logits by the noise variance (the mean energy of every bin pushed, as
    /// [`intrinsics_fast_fading`]), and write each symbol's probabilities to `intrinsics` (`N x M`). Panics if
    /// not every row was pushed.
    pub fn finish(self, intrinsics: &mut [f32]) -> FastFadingState {
        assert_eq!(
            self.rows, self.n_n,
            "FastFadingStream::finish: {} of {} rows pushed",
            self.rows, self.n_n
        );
        let m = self.row.tones();
        assert_eq!(
            intrinsics.len(),
            m * self.n_n,
            "FastFadingStream::finish: intrinsics buffer must be M*N"
        );
        let total_bins = self.n_n * self.row.bins_per_symbol();
        let noise_var = self.row.noise_var(self.energy_sum / total_bins as f32);
        for (out, logits) in intrinsics
            .chunks_exact_mut(m)
            .zip(self.logits.chunks_exact(m))
        {
            self.row.probabilities(logits, noise_var, out);
        }
        self.row.state(noise_var)
    }
}

/// Estimate the decoded codeword's Es/No (in dB) from the same wide
/// spectrogram passed to [`intrinsics_fast_fading`] plus the decoded
/// hard-decision codeword.
///
/// Equivalent of `q65_esnodb_fastfading`. The result is mostly useful
/// for SNR reporting; the decoder itself does not need it.
pub fn esnodb_fast_fading(
    state: &FastFadingState,
    code: &QraCode,
    decoded_codeword: &[i32],
    energies_wide: &[f32],
) -> f32 {
    let n_n = punctured_codeword_len(code);
    let bpt = state.n_bins_per_tone;
    let bins_per_symbol = state.n_bins_per_symbol;
    let n_weights = state.weights.len();
    let n_tot_weights = 2 * n_weights - 1;

    assert_eq!(
        decoded_codeword.len(),
        n_n,
        "esnodb_fast_fading: decoded codeword must be of punctured length"
    );
    assert_eq!(
        energies_wide.len(),
        n_n * bins_per_symbol,
        "esnodb_fast_fading: energies_wide length"
    );

    // Sum the energies of the decoded tones over the whole window.
    let mut es_plus_w_no = 0.0_f32;
    let mut sym_offset = Q65_GUARD_BINS; // central bin of tone 0 in symbol 0
    for &y in decoded_codeword {
        let centre = sym_offset + (y as usize) * bpt;
        let first_bin = centre - (n_weights - 1);
        for j in 0..n_tot_weights {
            es_plus_w_no += energies_wide[first_bin + j];
        }
        sym_offset += bins_per_symbol;
    }
    es_plus_w_no /= n_n as f32;

    // Invert the relation that links measured energy to true Es/No,
    // following the C reference's algebra. `u` is the measured energy
    // normalised by the (overestimated) noise variance; clamping it
    // to `nTotWeights + 0.316` floors the reported Es/No at ~-5 dB
    // (matches the WSJT-X convention).
    let u = es_plus_w_no / (state.noise_var * (1.0 + state.es_no_metric / bins_per_symbol as f32));
    let u_floor = n_tot_weights as f32 + 0.316;
    let u = u.max(u_floor);
    // `q65.c` (beta13): the denominator is held at 1e-4, so a `u` near `nBinsPerSymbol` does not divide by ~0.
    let denom = (1.0 - u / bins_per_symbol as f32).max(1.0e-4);
    let es_no = (u - n_tot_weights as f32) / denom;
    10.0 * es_no.log10()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fec::qra15_65_64::QRA15_65_64_IRR_E23;

    /// `with_taps` with row `fading_table_index(b90_ts)` is `new`, bit for bit, for every row of both
    /// models and every sub-mode; the public `*_TAPS_{i+1}` statics are row `i` of the tables `new` reads.
    #[test]
    fn with_taps_is_new_for_every_row() {
        use super::super::fading_tables as ft;
        let code = &QRA15_65_64_IRR_E23;
        let b90_for = |i: usize| TS_QRA64 * (((i as f32) + 0.5 + 0.499) * 1.09_f32.ln()).exp();
        for i in 0..64 {
            let b90_ts = b90_for(i);
            assert_eq!(fading_table_index(b90_ts), i, "row {i}");
            for (model, taps) in [
                (FadingModel::Gaussian, GAUSS_TAPS[i]),
                (FadingModel::Lorentzian, LORENTZ_TAPS[i]),
            ] {
                for sub in 0..5 {
                    let a = FadingRow::new(code, sub, b90_ts, model, 1.5);
                    let b = FadingRow::with_taps(code, sub, b90_ts, taps, 1.5);
                    assert_eq!(a.es_no_metric().to_bits(), b.es_no_metric().to_bits());
                    assert_eq!(a.weights().len(), b.weights().len());
                    assert!(
                        a.weights()
                            .iter()
                            .zip(b.weights())
                            .all(|(x, y)| x.to_bits() == y.to_bits())
                    );
                }
            }
        }
        // the names: `_{i+1}` is row `i`
        assert!(core::ptr::eq(LORENTZ_TAPS[0], &ft::LORENTZ_TAPS_1[..]));
        assert!(core::ptr::eq(LORENTZ_TAPS[50], &ft::LORENTZ_TAPS_51[..]));
        assert!(core::ptr::eq(LORENTZ_TAPS[63], &ft::LORENTZ_TAPS_64[..]));
        assert!(core::ptr::eq(GAUSS_TAPS[0], &ft::GAUSS_TAPS_1[..]));
        assert!(core::ptr::eq(GAUSS_TAPS[63], &ft::GAUSS_TAPS_64[..]));
    }

    #[test]
    fn table_index_clamps_to_range() {
        // Tiny B90 → hidx clamps to 0.
        assert_eq!(table_index(1e-6), 0);
        // Huge B90 → hidx clamps to 63.
        assert_eq!(table_index(1e6), 63);
    }

    #[test]
    fn table_index_matches_c_reference_pivot_points() {
        // Pivot 1: B90Ts = TS_QRA64 (i.e. B90 = 1) → log(1)/log(1.09) - 0.499 = -0.499
        // → cast to int = 0 (clamped).
        assert_eq!(table_index(TS_QRA64), 0);
        // Pivot 2: a B90Ts that puts log(B90)/log(1.09) at 5 →
        // hidx = 5 - 0.499 → 4.
        let log109 = 1.09_f32.ln();
        let b90_for_5 = (5.0 * log109).exp(); // B90 ≈ 1.539
        assert_eq!(table_index(TS_QRA64 * b90_for_5), 4);
    }

    #[test]
    fn fading_tables_have_nonzero_lengths_and_match() {
        assert_eq!(GAUSS_LEN.len(), 64);
        assert_eq!(LORENTZ_LEN.len(), 64);
        for i in 0..64 {
            assert!(GAUSS_LEN[i] >= 2, "GAUSS_LEN[{i}] suspiciously small");
            assert_eq!(
                GAUSS_TAPS[i].len(),
                GAUSS_LEN[i],
                "GAUSS shape mismatch at {i}"
            );
            assert_eq!(
                LORENTZ_TAPS[i].len(),
                LORENTZ_LEN[i],
                "LORENTZ shape mismatch at {i}"
            );
            for &tap in GAUSS_TAPS[i] {
                assert!(tap.is_finite() && tap >= 0.0, "GAUSS tap negative or NaN");
            }
            for &tap in LORENTZ_TAPS[i] {
                assert!(tap.is_finite() && tap >= 0.0, "LORENTZ tap negative or NaN");
            }
        }
        // Largest table is the last entry, length 65 in both files.
        assert_eq!(GAUSS_LEN[63], 65);
        assert_eq!(LORENTZ_LEN[63], 65);
    }

    /// Build a wide-energy buffer with a single perfect tone per
    /// symbol: ε at every bin except the central bin of tone `c[k]`,
    /// which gets `peak`. Useful for sanity-checking the metric.
    fn synthetic_wide_energies(channel: &[i32], submode: u8, peak: f32, eps: f32) -> Vec<f32> {
        let big_m = 64;
        let bpt = 1usize << submode;
        let bins_per_symbol = wide_row_len(big_m, bpt);
        let n_n = channel.len();
        let mut e = vec![eps; n_n * bins_per_symbol];
        for (k, &sym) in channel.iter().enumerate() {
            let sym_offset = k * bins_per_symbol + Q65_GUARD_BINS;
            let centre = sym_offset + (sym as usize) * bpt;
            e[centre] = peak;
        }
        e
    }

    /// Pseudo-random wide energies (a fixed LCG): every bin different, so no row can be mistaken for another.
    fn noisy_wide_energies(n_bins: usize, seed: u32) -> Vec<f32> {
        let mut x = seed;
        (0..n_bins)
            .map(|_| {
                x = x.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                0.05 + (x >> 8) as f32 / (1u32 << 24) as f32
            })
            .collect()
    }

    /// The streaming metric is `intrinsics_fast_fading`: probabilities to float rounding, `noise_var` and the weights to
    /// the bit, for every sub-mode, both models and spreads over the whole of the table.
    #[test]
    fn the_stream_is_the_whole_spectrogram_metric() {
        let code = &QRA15_65_64_IRR_E23;
        let (big_m, n_n) = (64usize, 63usize);
        for submode in 0..=4u8 {
            let bins_per_symbol = wide_row_len(big_m, 1usize << submode);
            let mut energies = noisy_wide_energies(n_n * bins_per_symbol, 7 + submode as u32);
            // a few strong bins, so that the rows are not all alike in their softmax
            for k in 0..n_n {
                let b = k * bins_per_symbol + Q65_GUARD_BINS + (k * 5 % 64) * (1usize << submode);
                energies[b] = 40.0;
            }
            for model in [FadingModel::Gaussian, FadingModel::Lorentzian] {
                for spread in [0.05_f32, 1.0, 3.0, 20.0, 400.0] {
                    let b90_ts = spread * TS_QRA64;
                    let mut want = vec![0.0_f32; big_m * n_n];
                    let ws = intrinsics_fast_fading(
                        code, &mut want, &energies, submode, b90_ts, model, 1.5,
                    );
                    let mut s = FastFadingStream::new(code, submode, b90_ts, model, 1.5);
                    for row in energies.chunks(bins_per_symbol) {
                        s.push_row(row);
                    }
                    let mut got = vec![0.0_f32; big_m * n_n];
                    let gs = s.finish(&mut got);
                    let worst = want
                        .iter()
                        .zip(&got)
                        .map(|(a, b)| (a - b).abs())
                        .fold(0.0_f32, f32::max);
                    assert!(
                        worst < 1e-4,
                        "sub-mode {submode} {model:?} spread {spread}: worst difference {worst}"
                    );
                    assert_eq!(gs.noise_var.to_bits(), ws.noise_var.to_bits());
                    assert_eq!(gs.es_no_metric.to_bits(), ws.es_no_metric.to_bits());
                    assert_eq!(gs.weights.len(), ws.weights.len());
                    for (a, b) in gs.weights.iter().zip(&ws.weights) {
                        assert_eq!(a.to_bits(), b.to_bits());
                    }
                }
            }
        }
    }

    /// The building block as a decoder with its own layout uses it: each row scored as it comes with `metric`, the metrics
    /// kept apart (here a plain `Vec`, standing for a store they are spilled to and read back from) and the energy summed on
    /// the side, then normalised once the mean is known. It gives the stream's probabilities **to the bit** (the stream is
    /// built on it, so this pins the composition) and `intrinsics_fast_fading`'s to float rounding (an independent
    /// reference), for every sub-mode, both models and spreads across the table.
    #[test]
    fn the_row_blocks_compose_into_the_whole_spectrogram_metric() {
        let code = &QRA15_65_64_IRR_E23;
        let (big_m, n_n) = (64usize, 63usize);
        for submode in 0..=4u8 {
            let bps = wide_row_len(big_m, 1usize << submode);
            let energies = noisy_wide_energies(n_n * bps, 31 + submode as u32);
            for model in [FadingModel::Gaussian, FadingModel::Lorentzian] {
                for spread in [0.05_f32, 1.0, 20.0, 400.0] {
                    let b90_ts = spread * TS_QRA64;
                    let fr = FadingRow::new(code, submode, b90_ts, model, 1.5);
                    assert_eq!((fr.tones(), fr.bins_per_symbol()), (big_m, bps));

                    // row by row; the metrics "spilled", the energy summed on the side
                    let mut spilled = vec![0.0_f32; n_n * big_m];
                    let mut energy = 0.0_f32;
                    for (row, m) in energies
                        .chunks_exact(bps)
                        .zip(spilled.chunks_exact_mut(big_m))
                    {
                        fr.metric(row, m);
                        for &e in row {
                            energy += e;
                        }
                    }
                    // ... read back and normalised once the mean is known
                    let noise_var = fr.noise_var(energy / (n_n * bps) as f32);
                    let mut got = vec![0.0_f32; n_n * big_m];
                    for (m, out) in spilled.chunks_exact(big_m).zip(got.chunks_exact_mut(big_m)) {
                        fr.probabilities(m, noise_var, out);
                    }

                    let mut stream = FastFadingStream::new(code, submode, b90_ts, model, 1.5);
                    for row in energies.chunks_exact(bps) {
                        stream.push_row(row);
                    }
                    let mut via_stream = vec![0.0_f32; n_n * big_m];
                    let state = stream.finish(&mut via_stream);
                    assert_eq!(state.noise_var.to_bits(), noise_var.to_bits());
                    assert!(
                        got.iter()
                            .zip(&via_stream)
                            .all(|(a, b)| a.to_bits() == b.to_bits()),
                        "sub-mode {submode} {model:?} {spread}: the blocks differ from the stream"
                    );

                    let mut want = vec![0.0_f32; n_n * big_m];
                    let _ = intrinsics_fast_fading(
                        code, &mut want, &energies, submode, b90_ts, model, 1.5,
                    );
                    let worst = want
                        .iter()
                        .zip(&got)
                        .map(|(a, b)| (a - b).abs())
                        .fold(0.0_f32, f32::max);
                    assert!(
                        worst < 1e-4,
                        "sub-mode {submode} {model:?} {spread}: worst {worst}"
                    );
                }
            }
        }
    }

    /// Several spreads from the same rows: one `FadingRow` for each (its weights and its noise variance differ), every row
    /// scored with all of them, each giving what its own stream gives.
    #[test]
    fn a_bank_of_spreads_over_the_same_rows() {
        let code = &QRA15_65_64_IRR_E23;
        let (big_m, n_n, submode) = (64usize, 63usize, 3u8);
        let bps = wide_row_len(big_m, 1usize << submode);
        let energies = noisy_wide_energies(n_n * bps, 77);
        let spreads = [0.5_f32, 4.0, 60.0];
        let bank: Vec<FadingRow> = spreads
            .iter()
            .map(|&x| FadingRow::new(code, submode, x * TS_QRA64, FadingModel::Lorentzian, 1.5))
            .collect();
        let mut metrics = vec![vec![0.0_f32; n_n * big_m]; bank.len()];
        let mut energy = 0.0_f32;
        for (t, row) in energies.chunks_exact(bps).enumerate() {
            for (fr, m) in bank.iter().zip(&mut metrics) {
                fr.metric(row, &mut m[t * big_m..(t + 1) * big_m]);
            }
            for &e in row {
                energy += e;
            }
        }
        for ((fr, m), &x) in bank.iter().zip(&metrics).zip(&spreads) {
            let noise_var = fr.noise_var(energy / (n_n * bps) as f32);
            let mut got = vec![0.0_f32; n_n * big_m];
            for (mm, out) in m.chunks_exact(big_m).zip(got.chunks_exact_mut(big_m)) {
                fr.probabilities(mm, noise_var, out);
            }
            // an independent reference: the whole-spectrogram function, one spread at a time
            let mut want = vec![0.0_f32; n_n * big_m];
            let st = intrinsics_fast_fading(
                code,
                &mut want,
                &energies,
                submode,
                x * TS_QRA64,
                FadingModel::Lorentzian,
                1.5,
            );
            let worst = want
                .iter()
                .zip(&got)
                .map(|(a, b)| (a - b).abs())
                .fold(0.0_f32, f32::max);
            assert!(worst < 1e-4, "spread {x}: worst {worst}");
            assert_eq!(
                fr.state(noise_var).noise_var.to_bits(),
                st.noise_var.to_bits()
            );
            assert_eq!(fr.state(noise_var).weights.len(), st.weights.len());
        }
        // the spreads are not the same metric
        assert_ne!(
            bank[0].es_no_metric().to_bits(),
            bank[2].es_no_metric().to_bits()
        );
    }

    /// The excess over the largest logit is clamped at -85 before `exp`: a tone that dominates by far leaves the others a
    /// floor (`exp(-85)` of it, about 1e-37), not an exact zero, so a symbol's other candidates stay distinguishable from
    /// impossible ones, and the vector is still a probability vector.
    #[test]
    fn a_dominant_tone_leaves_the_others_a_floor_not_zero() {
        let fr = FadingRow::new(&QRA15_65_64_IRR_E23, 0, 0.05, FadingModel::Gaussian, 1.5);
        let mut metric = vec![0.0_f32; 64];
        metric[17] = 1.0e5;
        let mut out = vec![0.0_f32; 64];
        fr.probabilities(&metric, 1.0, &mut out);
        assert!((out[17] - 1.0).abs() < 1e-6);
        for (k, &p) in out.iter().enumerate().filter(|&(k, _)| k != 17) {
            // exp(-85) = 1.2e-37: pins the clamp (-90 gives 8e-40, no clamp gives 0)
            assert!(p > 1e-38 && p < 1e-36, "tone {k}: {p}");
        }
        let sum: f32 = out.iter().sum();
        assert!((sum - 1.0).abs() < 1e-5, "{sum}");
    }

    #[test]
    #[should_panic(expected = "a row is")]
    fn a_metric_of_a_row_of_the_wrong_length_panics() {
        let fr = FadingRow::new(&QRA15_65_64_IRR_E23, 0, 0.05, FadingModel::Gaussian, 1.5);
        fr.metric(&[1.0; 10], &mut [0.0; 64]);
    }

    #[test]
    #[should_panic(expected = "metric must be M")]
    fn probabilities_of_a_metric_of_the_wrong_length_panic() {
        let fr = FadingRow::new(&QRA15_65_64_IRR_E23, 0, 0.05, FadingModel::Gaussian, 1.5);
        fr.probabilities(&[1.0; 10], 1.0, &mut [0.0; 64]);
    }

    /// A stream that is not given the whole codeword is an error, not a metric made of what there was.
    #[test]
    #[should_panic(expected = "rows pushed")]
    fn finish_before_every_row_is_pushed_panics() {
        let code = &QRA15_65_64_IRR_E23;
        let mut s = FastFadingStream::new(code, 0, 0.05, FadingModel::Gaussian, 1.5);
        let row = vec![1.0_f32; s.bins_per_symbol()];
        s.push_row(&row);
        let mut out = vec![0.0_f32; 64 * 63];
        let _ = s.finish(&mut out);
    }

    #[test]
    #[should_panic(expected = "a row is")]
    fn a_row_of_the_wrong_length_panics() {
        let code = &QRA15_65_64_IRR_E23;
        let mut s = FastFadingStream::new(code, 0, 0.05, FadingModel::Gaussian, 1.5);
        s.push_row(&[1.0; 10]);
    }

    #[test]
    fn intrinsics_concentrate_on_correct_tone_for_clean_input() {
        // With a near-perfect tone per symbol and a tight fading
        // window, each row of the intrinsic should peak strongly on
        // the transmitted symbol.
        let code = &QRA15_65_64_IRR_E23;
        let n_n = 63usize;
        let big_m = 64usize;
        let channel: Vec<i32> = (0..n_n as i32).map(|i| (i * 7 + 3) % 64).collect();
        let energies = synthetic_wide_energies(&channel, 0, 100.0, 0.01);
        let mut intr = vec![0.0_f32; big_m * n_n];

        let _state = intrinsics_fast_fading(
            code,
            &mut intr,
            &energies,
            0,
            0.05,
            FadingModel::Gaussian,
            1.5,
        );

        for k in 0..n_n {
            let row = &intr[big_m * k..big_m * (k + 1)];
            let argmax = row
                .iter()
                .enumerate()
                .max_by(|(_, a), (_, b)| a.partial_cmp(b).unwrap())
                .unwrap()
                .0 as i32;
            assert_eq!(argmax, channel[k], "row {k} argmax wrong");
            // Probability vector must sum to ~1.
            let s: f32 = row.iter().sum();
            assert!((s - 1.0).abs() < 1e-3, "row {k} sum = {s}, not normalised");
        }
    }

    #[test]
    fn intrinsics_normalise_each_row_to_unit_sum() {
        // Even on noise-only input every row must be a valid probability vector.
        let code = &QRA15_65_64_IRR_E23;
        let n_n = 63usize;
        let big_m = 64usize;
        let bpt = 4usize; // sub-mode C
        let bins_per_symbol = wide_row_len(big_m, bpt);
        let energies: Vec<f32> = (0..n_n * bins_per_symbol)
            .map(|i| (i % 17) as f32 + 0.1)
            .collect();
        let mut intr = vec![0.0_f32; big_m * n_n];

        intrinsics_fast_fading(
            code,
            &mut intr,
            &energies,
            2,
            0.5,
            FadingModel::Gaussian,
            1.5,
        );

        for k in 0..n_n {
            let row = &intr[big_m * k..big_m * (k + 1)];
            let s: f32 = row.iter().sum();
            assert!((s - 1.0).abs() < 1e-3, "row {k} not normalised: sum = {s}");
            for &p in row {
                assert!(p >= 0.0 && p.is_finite(), "row {k} bad value {p}");
            }
        }
    }

    #[test]
    fn esnodb_returns_finite_value_above_floor() {
        let code = &QRA15_65_64_IRR_E23;
        let n_n = 63usize;
        let big_m = 64usize;
        let channel: Vec<i32> = (0..n_n as i32).map(|i| (i * 11 + 5) % 64).collect();
        let energies = synthetic_wide_energies(&channel, 1, 100.0, 0.05);
        let mut intr = vec![0.0_f32; big_m * n_n];

        let state = intrinsics_fast_fading(
            code,
            &mut intr,
            &energies,
            1,
            0.3,
            FadingModel::Gaussian,
            1.5,
        );
        let snr_db = esnodb_fast_fading(&state, code, &channel, &energies);
        assert!(snr_db.is_finite(), "esnodb returned non-finite: {snr_db}");
        // Floor is roughly -5 dB; clean signal must come out above it.
        assert!(snr_db > -10.0, "esnodb absurdly low: {snr_db}");
    }

    // ---- WSJT-X v3.3.0-beta13 `tests/unit/q65/test_q65_llh_contracts.c` (`check_wide_fading_extension`) ----

    fn ones(submode: u8) -> Vec<f32> {
        vec![1.0; 63 * wide_row_len(64, 1usize << submode)]
    }

    fn state_at(submode: u8, b90_ts: f32, model: FadingModel) -> FastFadingState {
        let mut intrinsics = vec![0.0_f32; 64 * 63];
        intrinsics_fast_fading(
            &QRA15_65_64_IRR_E23,
            &mut intrinsics,
            &ones(submode),
            submode,
            b90_ts,
            model,
            1.5,
        )
    }

    /// Past table row 63 the taps are analytic and continue the table: no jump in the centre or edge weight across
    /// `hidx` 63 -> 64 (`B90Ts` about 149.47), then the profile flattens and the window reaches the guard-band limit.
    #[test]
    fn the_wide_taps_continue_the_table_and_flatten() {
        for model in [FadingModel::Gaussian, FadingModel::Lorentzian] {
            let below = state_at(5, 148.0, model);
            let above = state_at(5, 151.0, model);
            let (cb, eb) = (below.weights[below.weights.len() - 1], below.weights[0]);
            let (ca, ea) = (above.weights[above.weights.len() - 1], above.weights[0]);
            assert!(above.weights.len() >= below.weights.len(), "{model:?}");
            assert!(
                (ca - cb).abs() / cb < 0.15,
                "{model:?}: centre {cb} -> {ca}"
            );
            assert!((ea - eb).abs() / eb < 0.25, "{model:?}: edge {eb} -> {ea}");

            let w400 = state_at(5, 400.0, model);
            assert_eq!(w400.weights.len(), Q65_FASTFADING_MAXWEIGHTS, "{model:?}");
            let r140 = ca / ea;
            let r400 = w400.weights[w400.weights.len() - 1] / w400.weights[0];
            assert!(r400 < r140 * 0.7, "{model:?}: {r140} -> {r400}");

            let w900 = state_at(5, 900.0, model);
            let r900 = w900.weights[w900.weights.len() - 1] / w900.weights[0];
            assert!(
                r900 >= 1.0 && r900 < r400,
                "{model:?}: ratio at 900 {r900} vs 400 {r400}"
            );
            assert!(w900.weights[w900.weights.len() - 1] < w400.weights[w400.weights.len() - 1]);
        }
    }

    /// `EsNoMetric` is held at the AWGN value for a spread under the table floor (`B90 < 1`) and stops growing once the
    /// window cannot hold the spread (`B90 > 2 * 128 / TS_QRA64`). Before beta13 it fell below the AWGN value for `B90 < 1`.
    #[test]
    fn es_no_metric_is_bounded_both_ways() {
        let tiny = state_at(0, 0.1, FadingModel::Lorentzian);
        assert_eq!(tiny.es_no_metric.to_bits(), 1.5_f32.to_bits());
        let at_floor = state_at(0, TS_QRA64, FadingModel::Lorentzian);
        assert_eq!(at_floor.es_no_metric.to_bits(), 1.5_f32.to_bits());
        let wide = state_at(5, 400.0, FadingModel::Lorentzian);
        let wider = state_at(5, 900.0, FadingModel::Lorentzian);
        assert_eq!(wide.es_no_metric.to_bits(), wider.es_no_metric.to_bits());
        assert!(wide.es_no_metric > 1.5);
    }

    #[test]
    #[should_panic(expected = "b90_ts must be finite and positive")]
    fn a_non_positive_spread_is_refused() {
        let _ = state_at(5, 0.0, FadingModel::Lorentzian);
    }

    /// `q65.c`'s `fNoiseVar > 0` guard: a frame with no energy gives uniform probabilities (no decode), not NaN.
    #[test]
    fn a_frame_with_no_energy_gives_uniform_probabilities() {
        let mut intrinsics = vec![0.0_f32; 64 * 63];
        let _ = intrinsics_fast_fading(
            &QRA15_65_64_IRR_E23,
            &mut intrinsics,
            &vec![0.0; 63 * wide_row_len(64, 1)],
            0,
            3.0,
            FadingModel::Lorentzian,
            1.5,
        );
        assert!(intrinsics.iter().all(|&p| p == 1.0 / 64.0));
    }

    /// `B90` is the bandwidth holding 90 % of the energy, and the window is `+-B90/2` wide: the analytic taps
    /// (`B90 / sigma = 2 Phi^-1(0.95)`, `B90 / HWHM = 2 tan(0.45 pi)`) sum to 0.90 over it, for both models.
    #[test]
    fn the_analytic_taps_hold_ninety_percent_of_the_energy() {
        for model in [FadingModel::Gaussian, FadingModel::Lorentzian] {
            let taps = analytic_taps(model, 160.0, Q65_FASTFADING_MAXWEIGHTS);
            let full: f32 = 2.0 * taps.iter().sum::<f32>() - taps[taps.len() - 1];
            assert!((0.89..=0.93).contains(&full), "{model:?}: {full}");
            assert!(
                taps.windows(2).all(|w| w[0] <= w[1]),
                "{model:?}: centre last"
            );
        }
    }

    /// `new` is `with_taps` of the analytic window past table row 63, and of the table row below it; a huge spread
    /// clamps to the guard band instead of overflowing.
    #[test]
    fn new_past_the_table_is_with_the_analytic_taps() {
        let code = &QRA15_65_64_IRR_E23;
        for model in [FadingModel::Gaussian, FadingModel::Lorentzian] {
            for b90_ts in [200.0_f32, 400.0, 1.0e30] {
                assert!(fading_row_is_analytic(b90_ts));
                let taps = analytic_fading_taps(model, b90_ts);
                assert!(taps.len() <= Q65_FASTFADING_MAXWEIGHTS);
                let a = FadingRow::new(code, 5, b90_ts, model, 1.5);
                let b = FadingRow::with_taps(code, 5, b90_ts, &taps, 1.5);
                assert!(
                    a.weights()
                        .iter()
                        .zip(b.weights())
                        .all(|(x, y)| x.to_bits() == y.to_bits())
                );
            }
            assert!(!fading_row_is_analytic(3.0));
        }
        assert!(spread_is_valid(0.05) && !spread_is_valid(0.0) && !spread_is_valid(f32::NAN));
        assert!(!spread_is_valid(f32::INFINITY) && !spread_is_valid(-1.0));
    }
}
