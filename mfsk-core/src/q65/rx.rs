// SPDX-License-Identifier: GPL-3.0-only
//! Q65 receiver: aligned audio → 64-tone energies per data symbol →
//! intrinsic probability distributions → QRA belief propagation →
//! 77-bit Wsjt77 message.
//!
//! Mirrors the data-flow stages in WSJT-X `lib/q65_decode.f90`:
//! 1. For each of the 85 symbol slots, run an NSPS-length FFT at the
//!    aligned start sample.
//! 2. Skip the 22 sync slots; for the 63 data slots, snapshot the 64
//!    data-tone bin energies (`base_bin + 1 ..= base_bin + 64`).
//! 3. Convert energies → per-symbol probability distributions over
//!    GF(64) via [`crate::fec::qra::QraCode::mfsk_bessel_metric`].
//! 4. Run [`Q65Codec::decode`] (BP + CRC verify) — recover the 13
//!    info symbols.
//! 5. Re-pack to 77 bits and unpack via the Wsjt77 message codec.
//!
//! Three decoder strategies are wired in:
//! - **Plain AWGN**: Bessel-I0 metric → BP. The default and most
//!   common path.
//! - **AWGN + AP hint**: BP biased by a single
//!   [`crate::msg::ApHint`] (~2 dB threshold gain when the hint is
//!   correct).
//! - **Fast-fading metric**: replaces the Bessel front end with the
//!   Doppler-spread-aware metric required for microwave EME.
//! - **AP list**: BP-free template matching against a pre-encoded
//!   candidate set (e.g. every standard exchange a known callsign
//!   pair could produce). Mirrors `q65_decode_fullaplist`.

use alloc::string::String;
use alloc::vec;
use alloc::vec::Vec;
#[cfg(not(feature = "std"))]
#[allow(unused_imports)]
// needed with no std in the graph; a dep linking std (the dev-only rustfft) makes f32's own methods shadow it
use num_traits::Float;

use crate::engine::dsp::symbol_fft::SymbolFft;
use crate::engine::pipeline::{ScanRow, push_unique};
use crate::engine::{DecodeContext, FrameLayout, MessageCodec, ModulationParams};
use crate::fec::qra::{
    FadingModel, Q65_GUARD_BINS, Q65Codec, intrinsics_fast_fading, spread_is_valid, wide_row_len,
};
use crate::fec::qra15_65_64::QRA15_65_64_IRR_E23;
use crate::msg::ApHint;
use crate::msg::Q65Message;
use crate::msg::q65::{ap_hint_to_q65_mask_for, unpack_flag, unpack_symbols_to_bits77};
use num_complex::Complex32;

#[cfg(test)]
use super::Q65a30;
use super::sync_pattern::Q65_SYNC_POSITIONS;

/// Es/No metric used by the Q65 intrinsic-probability front end —
/// `q65_init`'s `decoderEsNoMetric = nm * R * EbNoMetric`
/// (`lib/qra/q65/q65.c`), with `EbNodBMetric = 2.8 dB` and
/// `R = _q65_get_code_rate()`: message length over codeword length
/// *after puncturing*. Q65's code is `QRATYPE_CRCPUNCTURED2`, so that is
/// `(K-2)/(N-2)` = 13/63.
///
/// This used 15/65, the unpunctured (15,65), until 0.12.0: a metric 12 %
/// high, which lowered every list decode's log-likelihood by about 0.7
/// against WSJT-X's own and let a q3 decode at -30 dB fall under
/// `PLOG_MIN` that `jt9` accepts.
pub(crate) fn default_es_no_metric() -> f32 {
    let eb_no_db = 2.8_f32;
    let eb_no = 10.0_f32.powf(eb_no_db / 10.0);
    // BITS_PER_SYMBOL is 6 for every Q65 sub-mode.
    let nm = 6.0_f32;
    let rate = 13.0 / 63.0;
    nm * rate * eb_no
}

/// Extract a `M=64 × N=63` matrix of squared FFT-bin amplitudes for
/// the data symbols of an aligned Q65 frame in sub-mode `P`.
///
/// Layout: `out[64 * k + t]` is the squared amplitude observed for
/// data tone `t` (0..64) at data-symbol position `k` (0..63).
/// Returns `None` if `audio` does not span the full 85-symbol frame
/// at the requested `(start_sample, base_freq_hz)`.
fn extract_data_energies<P: ModulationParams>(
    audio: &[f32],
    sample_rate: u32,
    start_sample: usize,
    base_freq_hz: f32,
) -> Option<Vec<f32>> {
    let mut windows = audio;
    extract_data_energies_w::<P, _>(&mut windows, sample_rate, start_sample, base_freq_hz)
}

/// [`extract_data_energies`] over any [`SymbolWindows`](super::windows::SymbolWindows): the 63 narrow rows, one symbol's
/// samples read at a time.
pub(super) fn extract_data_energies_w<P: ModulationParams, W: super::windows::SymbolWindows>(
    audio: &mut W,
    sample_rate: u32,
    start_sample: usize,
    base_freq_hz: f32,
) -> Option<Vec<f32>> {
    let nsps = (sample_rate as f32 * P::SYMBOL_DT).round() as usize;
    let df = sample_rate as f32 / nsps as f32;
    // The carrier is taken to the nearest bin and the residual is **not** mixed
    // out, unlike JT65, WSPR and JT9's fixed-carrier path (`SymbolFft::mixed`).
    // That is `q65_symspec`'s own behaviour (`q65.f90:265-307`: `nfft = nsps`, no
    // time-domain frequency correction; the search and `i0 = nint(f0/df)`
    // quantise to bins), so correcting here would be a deliberate divergence
    // from WSJT-X, with nothing measured to pay for it (#424).
    let base_bin = (base_freq_hz / df).round() as usize;
    // Sub-mode tone-spacing multiplier in FFT bins. For sub-mode A
    // tone spacing == bin width so this is 1; for B/C/D/E it is
    // 2/4/8/16. The bin-to-tone mapping below scales accordingly.
    let bins_per_tone = (P::TONE_SPACING_HZ / df).round() as usize;

    let highest_bin = base_bin + 64 * bins_per_tone;
    if start_sample
        .checked_add(85 * nsps)
        .is_none_or(|end| end > audio.len())
        || highest_bin >= nsps / 2
    {
        return None;
    }

    // Q65 data tones are 1..=64 (tone 0 is reserved for sync). The
    // 6-bit symbol value `s` is on bin `base_bin + (s + 1) * bins_per_tone`.
    Some(collect_data_rows(
        audio,
        sample_rate,
        start_sample,
        nsps,
        64,
        |tone| base_bin + (tone + 1) * bins_per_tone,
        None,
    ))
}

/// What `q65_loops.f90:64-68` does to `spec64`'s symbol spectra before any
/// decode attempt: `spec64`'s passband-shape equalisation (45th-percentile
/// baseline per bin over the 63 symbols, smoothed over 2*25 bins), then
/// `s3 = s3 / pctile(s3, 40)`, a clip at `s3lim = 20`, and `q65_bzap`.
/// The clip is what bounds a strong wrong tone when the window is not on a
/// symbol boundary (issue #521). `energies` is 63 rows of `row_len` bins.
///
/// The clip has a measured cost as well. It is the only one of the four steps
/// that moves anything on `q65sim` corpora, and it caps the *correct* tone
/// too once the per-bin SNR at the crossing is high. At 60 trials per cell
/// that costs 0.07–0.40 dB of AWGN sensitivity on C/D/E (D-120 plain the
/// most), 0.04–0.18 dB under 5 Hz Doppler spread, nothing at 20 Hz or on
/// A/B. What it buys is the late edge: Q65-120D decodes to +2.10 s with it and
/// to +1.80 s without, and `jt9` reaches +2.0 s. Kept, as upstream keeps it.
/// With the clip, every group is still at or above `jt9 -d 1`.
/// `docs/notes/Q65_BENCHMARK.md`, "The `s3lim` clip".
fn condition_symbol_spectra(energies: &mut [f32], row_len: usize, nsps: usize) {
    use super::search::percentile;
    const NH: usize = 25;
    const S3LIM: f32 = 20.0;
    let ll = row_len;
    // Divergence from upstream: no noise floor, no conditioning (a second guard for the case
    // the floor on `base` below also answers, #735: since that floor the in-window noiseless cuts
    // decode with this guard disabled too, 0 of 184 failing in a review sweep, so it may be
    // removable; kept, being untested beyond Q65-15A and tier C). WSJT-X's
    // input is int16 audio, so `pctile(s3, 40)` is always a noise level. A
    // noise-free float synthesis leaves it at leakage level (1e-6 against a
    // mean of 3.6e5) and the clip then flattens every tone to 20. Told
    // apart by `pctile40 / pctile10`, which is ~4.8 for chi-square(2) noise:
    // 4.5-8.2 on the 48 golden cells and 512 sweep cells measured, 4.9-5.9
    // on a +27 dB signal in noise, 67 and up on noise-free frames. (Not
    // `mean / pctile40`: that is 2e3-4e3 on the +27 dB signal.) 30 sits
    // between with >3x on the noise side.
    if percentile(energies, 40) > 30.0 * percentile(energies, 10) {
        return;
    }
    let mut col = [0.0_f32; 63];
    let mut xbase0 = vec![0.0_f32; ll];
    for (i, x0) in xbase0.iter_mut().enumerate() {
        for (k, c) in col.iter_mut().enumerate() {
            *c = energies[k * ll + i];
        }
        *x0 = percentile(&col, 45);
    }
    let mut xbase = vec![0.0_f32; ll];
    // `sum(...)/(nh-1.0)` over 24 bins at the low edge but 25 at the high
    // one, and `/(2*nh+1)` over 50: upstream's arithmetic, kept as is.
    let lo = xbase0[..NH - 1].iter().sum::<f32>() / (NH as f32 - 1.0);
    let hi = xbase0[ll - NH..].iter().sum::<f32>() / (NH as f32 - 1.0);
    xbase[..NH - 1].fill(lo);
    xbase[ll - NH..].fill(hi);
    for i in NH - 1..ll - NH {
        xbase[i] = xbase0[i + 1 - NH..i + NH].iter().sum::<f32>() / (2.0 * NH as f32 + 1.0);
    }
    for row in energies.chunks_exact_mut(ll) {
        for (e, &b) in row.iter_mut().zip(&xbase) {
            *e /= b + 0.001;
        }
    }
    // Divergence from upstream: `base` is floored at the dynamic range int16
    // input can carry (#735). WSJT-X's s3 comes from int16 audio, whose
    // quantisation noise (1/12 LSB^2 a sample, nsps/12 a bin) is at least
    // (32767 nsps/2)^2 / (nsps/12) = 3 * 32767^2 * nsps below a full-scale
    // tone's bin (128 dB at Q65-15). Float input has no such floor: on an
    // aligned noiseless Q65-15A frame `pctile(s3, 40)` is the f32 rounding
    // noise, 160 dB below the peak, and the clip at 20x that saturates the
    // tones' sidelobes too, 30-67 of 192 bins a symbol tied at `s3lim`, and BP
    // fails. The floor can engage only on input with no noise above int16 quantisation, and it did
    // not on the vendored recordings (margin >= 114 dB). It can on a *noiseless* int16 file: the
    // quantisation error of a deterministic tone is not white, and that case was measured at about
    // -12 dBFS and louder (a noiseless int16 WAV then gets an `s3` that differs from `jt9`'s on the
    // same file, with the same decode). `base <= 0` below now means all-zero input only: before, 40 %
    // or more exact-zero bins also returned (skipping the clip), and a window that is mostly digital
    // silence with a little signal is now normalised by `peak / range`.
    let peak = energies.iter().copied().fold(0.0_f32, f32::max);
    let base = percentile(energies, 40).max(peak / (3.0 * 32767.0_f32 * 32767.0 * nsps as f32));
    // All-zero input (digital silence): `0 / 0` would put NaN into the metric.
    if base <= 0.0 {
        return;
    }
    for e in energies.iter_mut() {
        *e = (*e / base).min(S3LIM);
    }
    super::symspec::bzap(energies, ll);
}

/// A linear frequency drift to take out before the symbol FFTs:
/// `q65_loops.f90`'s `a(2)=-0.5*drift` through `twkfreq`, which removes
/// `drift * (n - centre) / len` Hz at sample `n`, where `len` is the
/// whole period (`npts`) and `centre` its middle (`x0`) — not the frame's.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Chirp {
    /// `drift`: the frequency change across `len` samples, in Hz.
    pub(crate) hz: f32,
    /// The period's centre, as a sample index into `audio`.
    pub(crate) centre: f32,
    /// The period's length in samples.
    pub(crate) len: f32,
    /// A constant shift taken out as well, in Hz: what `base_freq_hz` is above its FFT bin. `q65_loops.f90`'s
    /// `a(1)=-(f0+0.5*baud*ndf)` mixes exactly, so its odd `ndf` cells are half a bin off the grid (#817).
    pub(crate) offset_hz: f32,
}

/// `chirp` with what `freq_hz` is above its nearest bin (`df` wide) added to it: the mix `twkfreq` applies before
/// `spec64` in `q65_loops.f90`. `chirp` unchanged (or `None`) on a bin.
fn mix_to_bin(chirp: Option<Chirp>, freq_hz: f32, df: f32) -> Option<Chirp> {
    let offset_hz = freq_hz - (freq_hz / df).round() * df;
    if offset_hz.abs() < 1e-3 * df {
        return chirp;
    }
    let mut mix = chirp.unwrap_or(Chirp {
        hz: 0.0,
        centre: 0.0,
        len: 1.0,
        offset_hz: 0.0,
    });
    mix.offset_hz = offset_hz;
    Some(mix)
}

/// The data symbols' rows **one at a time**, in codeword order, to `sink`: `|FFT|²` at `row_len` bins (`bin_of(i)` is
/// bin `i` of the row) of each of the 63 data symbols, the 22 sync positions skipped. The one loop every extraction runs.
///
/// A row depends on its own symbol's `nsps` samples (and, with `chirp`, on the drift taken out of them: the same rows
/// after mixing each symbol by `exp(-i 2π ∫ f_off)`, `f_off(n) = chirp.hz * (n - centre) / len`, each starting at phase 0,
/// as a symbol's phase origin does not reach `|FFT|²`) and on nothing else: a caller that cannot hold all 63 rows
/// takes them as they come. `sink` is handed the same `row_len` buffer each time, so it must copy what it keeps.
/// The caller has already checked that the frame and every bin fit.
#[allow(clippy::too_many_arguments)]
pub(super) fn for_each_data_row<W: super::windows::SymbolWindows>(
    audio: &mut W,
    sample_rate: u32,
    start_sample: usize,
    nsps: usize,
    row_len: usize,
    bin_of: impl Fn(usize) -> usize,
    chirp: Option<Chirp>,
    mut sink: impl FnMut(&[f32]),
) {
    let mut fft = SymbolFft::new(nsps);
    let mut row = vec![0.0_f32; row_len];
    let mut sync_iter = Q65_SYNC_POSITIONS.iter().peekable();
    let mut k = 0usize;
    let w = core::f32::consts::TAU / sample_rate as f32;
    for sym_idx in 0..85u32 {
        if sync_iter.peek().is_some_and(|&&p| p == sym_idx) {
            sync_iter.next();
            continue;
        }
        let n0 = start_sample + sym_idx as usize * nsps;
        let win = audio.window(n0, nsps);
        let buf = match chirp {
            None => fft.real(win, 0),
            Some(chirp) => fft.with_input(|b| {
                let mut phi = 0.0f32;
                for (i, slot) in b.iter_mut().enumerate() {
                    let n = n0 + i;
                    let (sn, cs) = phi.sin_cos();
                    *slot = Complex32::new(win[i] * cs, -win[i] * sn);
                    phi = (phi
                        + w * chirp.hz * (n as f32 - chirp.centre) / chirp.len
                        + w * chirp.offset_hz)
                        % core::f32::consts::TAU;
                }
            }),
        };
        for (i, slot) in row.iter_mut().enumerate() {
            *slot = buf[bin_of(i)].norm_sqr();
        }
        sink(&row);
        k += 1;
    }
    debug_assert_eq!(k, 63);
}

/// [`for_each_data_row`] collected: the 63 rows row-major (`out[row_len * k + i]` is bin `bin_of(i)` of data symbol `k`).
#[cfg(test)]
#[allow(clippy::too_many_arguments)]
fn data_symbol_rows_chirped(
    audio: &[f32],
    sample_rate: u32,
    start_sample: usize,
    nsps: usize,
    row_len: usize,
    bin_of: impl Fn(usize) -> usize,
    chirp: Option<Chirp>,
) -> Vec<f32> {
    let mut windows = audio;
    collect_data_rows(
        &mut windows,
        sample_rate,
        start_sample,
        nsps,
        row_len,
        bin_of,
        chirp,
    )
}

/// [`data_symbol_rows_chirped`] over any [`SymbolWindows`](super::windows::SymbolWindows).
#[allow(clippy::too_many_arguments)]
pub(super) fn collect_data_rows<W: super::windows::SymbolWindows>(
    windows: &mut W,
    sample_rate: u32,
    start_sample: usize,
    nsps: usize,
    row_len: usize,
    bin_of: impl Fn(usize) -> usize,
    chirp: Option<Chirp>,
) -> Vec<f32> {
    let mut energies = Vec::with_capacity(row_len * 63);
    for_each_data_row(
        windows,
        sample_rate,
        start_sample,
        nsps,
        row_len,
        bin_of,
        chirp,
        |row| energies.extend_from_slice(row),
    );
    energies
}

/// Extract a wide-energy spectrogram suitable for the fast-fading
/// metric: per data symbol, capture `64 * bins_per_tone + 2 * Q65_GUARD_BINS`
/// consecutive FFT bins centred on the data tones, with `Q65_GUARD_BINS = 128`
/// bins of leading and trailing pad to give the spread-weighting
/// window's tails room to roam (`q65.h` since v3.3.0-beta13; `nM = 64` before).
///
/// Output layout matches `q65_intrinsics_fastfading`'s expectation
/// in `lib/qra/q65/q65.c`: row-major `n_data × nBinsPerSymbol`, where
/// `nBinsPerSymbol = 64 * bins_per_tone + 2 * Q65_GUARD_BINS` and the central bin of
/// data tone 0 in symbol 0 lives at offset `Q65_GUARD_BINS`.
///
/// Returns `None` if the audio is too short, the FFT placement falls
/// off the spectrum, or the wide window cannot fit at the requested
/// `(start_sample, base_freq_hz)` for the sub-mode.
fn extract_data_energies_wide<P: ModulationParams>(
    audio: &[f32],
    sample_rate: u32,
    start_sample: usize,
    base_freq_hz: f32,
) -> Option<Vec<f32>> {
    extract_data_energies_wide_chirped::<P>(audio, sample_rate, start_sample, base_freq_hz, None)
}

/// [`extract_data_energies_wide`] with an optional drift taken out — see
/// [`Chirp`].
fn extract_data_energies_wide_chirped<P: ModulationParams>(
    audio: &[f32],
    sample_rate: u32,
    start_sample: usize,
    base_freq_hz: f32,
    chirp: Option<Chirp>,
) -> Option<Vec<f32>> {
    let lay = wide_layout::<P>(sample_rate, base_freq_hz, audio.len(), start_sample)?;
    let mut windows = audio;
    Some(collect_wide_rows(
        &mut windows,
        sample_rate,
        start_sample,
        &lay,
        chirp,
    ))
}

/// Where the wide rows of a candidate sit in a symbol's spectrum, and whether they fit.
pub(super) struct WideLayout {
    pub(super) nsps: usize,
    /// Bins at the start of a row that fall below FFT bin 0 (a carrier within `Q65_GUARD_BINS` bins of DC): they are 0.
    /// `spec64` reads them (`if(i.lt.0) i=i+nsps`) from the negative side of `q65_analytic`'s signal, which that routine
    /// zeroes (`analytic(nfft2/2+1:nfft2-1)=0`): all that is there is the symbol window's leakage from the positive side,
    /// a few bins from DC at most. A real FFT has no negative side (its mirror image is the signal itself), so the bins
    /// are set to 0 and the leakage is ignored: a divergence, measured only by
    /// `q65_roundtrip::scan_finds_signal_at_low_dial_frequency` (Q65-30A at 400 Hz, 7 bins) and not at all for a
    /// carrier closer to DC. The row mean, as `q65_s1_to_s3` fills what runs off `s1`, was tried first and is not
    /// upstream's value here: it raises `noise_var` by `lead / bins_per_symbol` against upstream's zeros.
    pub(super) lead: usize,
    /// First FFT bin of a row that exists: `Q65_GUARD_BINS` bins before the central bin of data tone 0, or bin 0.
    pub(super) wide_start: usize,
    /// `64 * bins_per_tone + 2 * Q65_GUARD_BINS`.
    pub(super) bins_per_symbol: usize,
}

/// The geometry [`extract_data_energies_wide_chirped`] and a streamed decode share. `None` when the frame does not fit in
/// `audio_len` samples at `start_sample`, or the wide window runs past Nyquist (what lies below DC is padded, see
/// [`WideLayout::lead`]). Past Nyquist is still refused where upstream pads it (`q65_s1_to_s3`) or wraps it (`spec64`):
/// the 128 guard moves that edge 64 bins down (Q65-15A: from about 5.14 kHz to 4.71 kHz); not ported, nothing
/// measured there.
pub(super) fn wide_layout<P: ModulationParams>(
    sample_rate: u32,
    base_freq_hz: f32,
    audio_len: usize,
    start_sample: usize,
) -> Option<WideLayout> {
    let nsps = (sample_rate as f32 * P::SYMBOL_DT).round() as usize;
    let df = sample_rate as f32 / nsps as f32;
    let base_bin = (base_freq_hz / df).round() as usize;
    let bins_per_tone = (P::TONE_SPACING_HZ / df).round() as usize;

    // Central bin of data tone 0 (data tones are FFT tones 1..=64; tone 0 is sync).
    let central_data_tone0 = base_bin + bins_per_tone;
    let lead = Q65_GUARD_BINS.saturating_sub(central_data_tone0);
    let wide_start = central_data_tone0.saturating_sub(Q65_GUARD_BINS); // the leading pad
    let bins_per_symbol = wide_row_len(64, bins_per_tone);
    let wide_end_exclusive = wide_start + bins_per_symbol - lead;
    if start_sample
        .checked_add(85 * nsps)
        .is_none_or(|end| end > audio_len)
        || wide_end_exclusive > nsps / 2
    {
        return None;
    }
    Some(WideLayout {
        nsps,
        lead,
        wide_start,
        bins_per_symbol,
    })
}

/// [`for_each_data_row`] for a [`WideLayout`]: each row is `lay.bins_per_symbol` long, the first `lay.lead` bins (below
/// FFT bin 0) zero. `sink` is handed the same buffer each time.
pub(super) fn for_each_wide_row<W: super::windows::SymbolWindows>(
    audio: &mut W,
    sample_rate: u32,
    start_sample: usize,
    lay: &WideLayout,
    chirp: Option<Chirp>,
    mut sink: impl FnMut(&[f32]),
) {
    let lead = lay.lead;
    let mut full = vec![0.0_f32; lay.bins_per_symbol];
    for_each_data_row(
        audio,
        sample_rate,
        start_sample,
        lay.nsps,
        lay.bins_per_symbol - lead,
        |i| lay.wide_start + i,
        chirp,
        |row| {
            // `full[..lead]` stays 0: it is never written
            full[lead..].copy_from_slice(row);
            sink(&full);
        },
    );
}

/// [`for_each_wide_row`] collected: the 63 rows row-major.
pub(super) fn collect_wide_rows<W: super::windows::SymbolWindows>(
    audio: &mut W,
    sample_rate: u32,
    start_sample: usize,
    lay: &WideLayout,
    chirp: Option<Chirp>,
) -> Vec<f32> {
    let mut energies = Vec::with_capacity(lay.bins_per_symbol * 63);
    for_each_wide_row(audio, sample_rate, start_sample, lay, chirp, |row| {
        energies.extend_from_slice(row)
    });
    energies
}

/// Submode index (0..=4 ⇒ A..E) inferred from `P::TONE_SPACING_HZ`
/// over the FFT bin spacing. Equivalent to `log2(bins_per_tone)`.
pub(crate) fn submode_index_from_params<P: ModulationParams>() -> u8 {
    // bins_per_tone for a Q65 sub-mode is always 1, 2, 4, 8, or 16,
    // and equals `2^(letter - 1)`. The FFT length is `NSPS` so bin
    // spacing == 1 baud == TONE_SPACING_HZ for sub-mode A.
    let bpt = (P::TONE_SPACING_HZ / (12_000.0 / P::NSPS as f32)).round() as u32;
    bpt.trailing_zeros() as u8
}

/// One successful Q65 decode with its alignment metadata.
#[derive(Clone, Debug)]
#[non_exhaustive]
pub struct Q65Result {
    /// Decoded human-readable Wsjt77 message.
    pub message: String,
    /// Tone-0 frequency in Hz.
    pub freq_hz: f32,
    /// Frame start as an index into the audio buffer that was passed
    /// in.
    ///
    /// **Saturates at 0** for a frame that began *before* the buffer —
    /// which the scan can now find (issue #283). Such a frame has no
    /// valid index here; use [`Self::dt_sec`], which is signed and
    /// always authoritative.
    pub start_sample: usize,
    /// Frame start in seconds from the nominal start (#397) — the
    /// reference decoders' DT column, and the only field that can express
    /// a frame beginning *before* the buffer (issue #283), where
    /// `start_sample` saturates at 0. A [`super::decode_candidate`], which
    /// has no nominal start, reports it from the start of the buffer.
    pub dt_sec: f32,
    /// BP iterations consumed by the QRA decoder.
    pub iterations: u32,
    /// Decode-side SNR estimate in dB (WSJT-X 2500 Hz reference
    /// bandwidth convention), from the per-symbol signal-tone vs.
    /// other-tones power ratio (`snr_db_narrow`/`snr_db_wide` in
    /// `q65::rx`). Closes issue #226.
    pub snr_db: f32,
    /// The spare 78th payload bit: set by a WSJT-X 3.2 station in **Q65
    /// Pileup** mode to say it copied its correspondent's last
    /// transmission (`genq65.f90`'s `iflag`). Recovered as
    /// `q65_decode.f90:321` does (`iflagdec=iand(dat4(13),1)`); WSJT-X
    /// marks such a decode with `#` (`decoder_callbacks.f90:677`).
    pub copied_last_tx: bool,
    /// The 77 message bits, one per byte: what `message` was unpacked from,
    /// and the identity key a decoded row carries in `RowDetail::info` (#592).
    pub bits77: [u8; 77],
    /// A-priori information carried the decode: an AP hint's locked
    /// symbols, or an AP-list (q3) template. WSJT-X's `q1`-`q3` against
    /// `q0` (`idec`). Since #555 an `ap_hint`
    /// scan tries every candidate without AP first, as `q65_decode.f90`'s
    /// `ipass` loop does, so one such scan reports both kinds.
    pub ap: bool,
}

/// [`crate::engine::llr::snr_db_from_sig_noi`] with Q65's clamps, the
/// step [`snr_db_narrow`] and [`snr_db_wide`] share: a −24 dB floor,
/// and a 49 dB ceiling that is WSJT-X's own display convention (see
/// e.g. WebFT8's `_autoReport()` clamp cited in issue #226). The
/// ceiling is also the answer when there is no measurable noise; an
/// earlier version returned the floor there, caught by
/// `q65::rx::tests` reading `-24 dB` off a noiseless synth.
fn snr_db_from_sig_noi(xsig: f32, xnoi: f32, bw_offset_db: f32) -> f32 {
    const SNR_FLOOR_DB: f32 = -24.0;
    const SNR_CEIL_DB: f32 = 49.0;
    crate::engine::llr::snr_db_from_sig_noi(xsig, xnoi, bw_offset_db, SNR_FLOOR_DB, SNR_CEIL_DB)
}

/// Bandwidth-normalisation offset to WSJT-X's 2500 Hz reference:
/// `10·log10(2500/df)` where `df` is the per-tone FFT bin bandwidth —
/// same derivation as JT65's estimate (cross-checked against FT8's
/// literal `-27 dB` @ 6.25 Hz and wsprd's literal `-26.3 dB` @ ~5.1 Hz,
/// both within ~1 dB of this formula). Valid for Q65 because
/// [`extract_data_energies`] puts each tone in exactly one per-symbol
/// FFT bin, same as JT65's single-FFT demod — unlike JT9's multi-stage
/// AGC/IFFT/coherent-sum pipeline, where this shape does *not* hold
/// (see `jt9::softsym::symspec2_from_ss2`).
fn q65_bw_offset_db<P: ModulationParams>() -> f32 {
    10.0 * (2500.0 / P::TONE_SPACING_HZ).log10()
}

/// Decode-side SNR from **narrow** per-symbol energies
/// ([`extract_data_energies`] / [`averaged_data_energies`] layout,
/// `energies[64*k + t]`): signal = power at each data symbol's
/// decoded tone (from `codeword`, the 63-symbol channel codeword —
/// either re-encoded via [`fec::qra::Q65Codec::encode`] from the
/// recovered info symbols, or the winning AP-list candidate), noise =
/// mean power of the other 63 tones in the same symbol slot.
pub(super) fn snr_db_narrow<P: ModulationParams>(energies: &[f32], codeword: &[i32]) -> f32 {
    let mut xsig = 0.0f32;
    let mut xnoi = 0.0f32;
    for (k, &sym) in codeword.iter().enumerate() {
        let t = sym as usize;
        if t >= 64 || 64 * (k + 1) > energies.len() {
            continue;
        }
        let row = &energies[64 * k..64 * (k + 1)];
        let sig = row[t];
        let total: f32 = row.iter().sum();
        xsig += sig;
        xnoi += (total - sig) / 63.0;
    }
    snr_db_from_sig_noi(xsig, xnoi, q65_bw_offset_db::<P>())
}

/// Like [`snr_db_narrow`] but for the **wide** per-symbol energies
/// layout from [`extract_data_energies_wide`] /
/// [`averaged_data_energies_wide`] (used by every fast-fading-metric
/// decode path). Each tone's bin sits at row offset `Q65_GUARD_BINS + tone *
/// bins_per_tone` within the `64 * bins_per_tone + 2 * Q65_GUARD_BINS`-wide window —
/// see [`extract_data_energies_wide`]'s doc comment for the layout
/// derivation.
pub(super) fn snr_db_wide<P: ModulationParams>(
    energies: &[f32],
    sample_rate: u32,
    codeword: &[i32],
) -> f32 {
    let nsps = (sample_rate as f32 * P::SYMBOL_DT).round() as usize;
    let df = sample_rate as f32 / nsps as f32;
    let bins_per_tone = (P::TONE_SPACING_HZ / df).round().max(1.0) as usize;
    let bins_per_symbol = wide_row_len(64, bins_per_tone);
    let mut xsig = 0.0f32;
    let mut xnoi = 0.0f32;
    for (k, &sym) in codeword.iter().enumerate() {
        let t = sym as usize;
        if t >= 64 || bins_per_symbol * (k + 1) > energies.len() {
            continue;
        }
        let row = &energies[bins_per_symbol * k..bins_per_symbol * (k + 1)];
        let mut sig = 0.0f32;
        let mut total = 0.0f32;
        // `bins_per_tone >= 1` (clamped above), so `step_by` is safe;
        // the slice naturally runs out at `row.len()`, matching the
        // original manually-indexed loop's `idx >= row.len()` skip.
        let tail = row.get(Q65_GUARD_BINS..).unwrap_or(&[]);
        for (tone, &v) in tail.iter().step_by(bins_per_tone).take(64).enumerate() {
            total += v;
            if tone == t {
                sig = v;
            }
        }
        xsig += sig;
        xnoi += (total - sig) / 63.0;
    }
    snr_db_from_sig_noi(xsig, xnoi, q65_bw_offset_db::<P>())
}

/// An a-priori hint and the bit-78 policy it is applied under: with
/// `pileup`, a MyCall + DxCall hint leaves the spare 78th bit free
/// (`q65_ap.f90`, iaptype 3 under `lq65pileup`) — see
/// [`crate::msg::q65::ap_hint_to_q65_mask_for`].
#[derive(Clone, Copy)]
pub(crate) struct Q65Ap<'a> {
    pub(crate) hint: &'a ApHint,
    pub(crate) pileup: bool,
    /// `q65_ap.f90` iaptypes 4-6: `apmask(72:74)=0`, so one pass reads any of blank / RRR / RR73 / 73.
    pub(crate) blank_free: bool,
}

/// The a-priori passes of a scan, each tried after the pass without AP, in order.
///
/// Upstream builds two lists: `q65_dec_q012` runs with `nQSOProgress = 0` set in place (`q65.f90`, "TEMPORARY"), at the Rx
/// frequency's sync point; `q65_loops` takes the QSO's own `nQSOProgress` and `lapcqonly` (`q65_decode.f90`).
#[derive(Clone, Copy, Default)]
pub(crate) struct Q65Passes<'a> {
    pub(crate) q012: &'a [Q65Ap<'a>],
    /// `q65_dec_q012` on the averaged spectra (`iavg = 2`), after `q65_decode.f90` has set `npasses = 1` for `lapcqonly`.
    pub(crate) q012_averaged: &'a [Q65Ap<'a>],
    pub(crate) loops: &'a [Q65Ap<'a>],
}

/// `None` (no AP), then every pass that locks something.
fn hypotheses<'a>(passes: &'a [Q65Ap<'a>]) -> Vec<Option<Q65Ap<'a>>> {
    core::iter::once(None)
        .chain(
            passes
                .iter()
                .copied()
                .filter(|&p| ap_used(Some(p)))
                .map(Some),
        )
        .collect()
}

/// QRA BP + CRC over `intrinsics`, biased by `ap_hint` when it carries
/// information. The one copy of the match every BP decode path used to
/// write out for itself (#418).
/// Whether [`bp_decode`] locks any symbols for this hint.
pub(super) fn ap_used(ap_hint: Option<Q65Ap<'_>>) -> bool {
    matches!(ap_hint, Some(ap) if ap.hint.has_info())
}

/// BP iterations at WSJT-X's automatic depth: `q65_decode.f90:183`,
/// `maxiters=40` (60 at `ndepth` 2, 100 at 3; see [`GridDepth::maxiters`]).
/// Was 50 here, with no source. 40 is 13 % faster on noise and lost 3 of
/// 2 640 sweep trials (c60 plain at -24 dB, e60 cq at -25 dB; crossings
/// +0.05 and +0.16 dB), all decodes upstream does not make either (#555).
pub(super) const MAXITERS_DEPTH1: u32 = 40;

pub(super) fn bp_decode(
    codec: &mut Q65Codec,
    intrinsics: &[f32],
    info_syms: &mut [i32; 13],
    ap_hint: Option<Q65Ap<'_>>,
    maxiters: u32,
) -> Result<u32, crate::fec::qra::Q65DecodeError> {
    match ap_hint {
        Some(ap) if ap.hint.has_info() => {
            let (mut mask, mut syms) = ap_hint_to_q65_mask_for(ap.hint, ap.pileup);
            if ap.blank_free {
                // Message bits 71..=73 (0-based): the last bit of symbol 11, the first two of symbol 12.
                for (word, keep) in [(11, !0b00_0001), (12, !0b11_0000)] {
                    mask[word] &= keep;
                    syms[word] &= keep;
                }
            }
            codec.decode_with_ap(intrinsics, info_syms, maxiters, &mask, &syms)
        }
        _ => codec.decode(intrinsics, info_syms, maxiters),
    }
}

/// The 63-symbol channel codeword for `info_syms`, as transmitted.
pub(super) fn reencode(codec: &mut Q65Codec, info_syms: &[i32; 13]) -> [i32; 63] {
    let mut codeword = [0_i32; 63];
    codec.encode(info_syms, &mut codeword);
    codeword
}

/// Which per-symbol energies layout a decode ran on, for the fallback
/// SNR: [`extract_data_energies`]' narrow rows or
/// [`extract_data_energies_wide`]'s wide ones.
pub(crate) enum Energies<'a> {
    Narrow(&'a [f32]),
    Wide(&'a [f32]),
}

/// What the SNR estimate measures over: the one slot decoded, or the
/// slots a multi-period decode averaged.
pub(crate) enum SnrAudio<'a> {
    Slot(&'a [f32]),
    Averaged(&'a [&'a [f32]]),
}

/// Unpack a recovered message and build its [`Q65Result`]: the tail
/// every decode path shared, written out seven times before #418.
///
/// `codeword` is the channel codeword that decoded (re-encoded from
/// `info_syms` on a BP path, the winning template on an AP-list path);
/// it feeds both SNR estimates. `None` when the message does not
/// unpack.
#[allow(clippy::too_many_arguments)]
pub(crate) fn finish<P: ModulationParams>(
    info_syms: &[i32; 13],
    codeword: &[i32; 63],
    iterations: u32,
    energies: Energies<'_>,
    audio: SnrAudio<'_>,
    sample_rate: u32,
    start_sample: usize,
    base_freq_hz: f32,
    ctx: &DecodeContext,
) -> Option<Q65Result> {
    finish_with(
        info_syms,
        iterations,
        sample_rate,
        start_sample,
        base_freq_hz,
        ctx,
        || {
            let fallback = match energies {
                Energies::Narrow(e) => snr_db_narrow::<P>(e, codeword),
                Energies::Wide(e) => snr_db_wide::<P>(e, sample_rate, codeword),
            };
            match audio {
                SnrAudio::Slot(a) => super::snr::q65_snr_db::<P>(
                    a,
                    sample_rate,
                    start_sample,
                    base_freq_hz,
                    codeword,
                    fallback,
                ),
                SnrAudio::Averaged(h) => super::snr::q65_snr_db_averaged::<P>(
                    h,
                    sample_rate,
                    start_sample,
                    base_freq_hz,
                    codeword,
                    fallback,
                ),
            }
        },
    )
}

/// [`finish`] with the SNR made by `snr`, which runs only once the message has unpacked: a streamed decode makes it by
/// reading the audio a second time, and only for the (few) decodes that succeed.
pub(super) fn finish_with(
    info_syms: &[i32; 13],
    iterations: u32,
    sample_rate: u32,
    start_sample: usize,
    base_freq_hz: f32,
    ctx: &DecodeContext,
    snr: impl FnOnce() -> f32,
) -> Option<Q65Result> {
    // 13 GF(64) symbols → 77-bit Wsjt77 → human-readable.
    let bits77 = unpack_symbols_to_bits77(info_syms);
    let text = Q65Message.unpack(&bits77, ctx)?;
    let snr_db = snr();

    Some(Q65Result {
        copied_last_tx: unpack_flag(info_syms),
        bits77,
        message: text,
        freq_hz: base_freq_hz,
        start_sample,
        dt_sec: start_sample as f32 / sample_rate as f32,
        iterations,
        snr_db,
        ap: false,
    })
}

/// Decode a Q65 signal at a known `(start_sample, base_freq_hz)`
/// for sub-mode `P`.
///
/// Performs FFT-per-symbol, builds intrinsic probability distributions
/// via the Bessel metric, runs QRA belief propagation, verifies the
/// CRC-12, and unpacks the recovered 77-bit Wsjt77 message. Returns
/// `None` if the buffer is too short, BP fails to converge, the CRC
/// rejects the result, or the unpack fails.
pub(crate) fn decode_at_for<P: ModulationParams>(
    audio: &[f32],
    sample_rate: u32,
    start_sample: usize,
    base_freq_hz: f32,
    ctx: &DecodeContext,
) -> Option<Q65Result> {
    decode_at_inner::<P>(audio, sample_rate, start_sample, base_freq_hz, None, ctx)
}

/// Like [`decode_at_for`] but biases the QRA decoder with an AP
/// hint — typically a known callsign pair or "CQ" expectation.
///
/// Empirically gains 2–4 dB at threshold for Q65-30A and is the
/// dominant mechanism that makes 6 m / 70 cm EME workable. The
/// hint is converted to the Q65-specific 13-symbol GF(64) mask via
/// [`ap_hint_to_q65_mask`] and applied to the depunctured intrinsics
/// before BP.
pub(crate) fn decode_at_with_ap_for<P: ModulationParams>(
    audio: &[f32],
    sample_rate: u32,
    start_sample: usize,
    base_freq_hz: f32,
    ap_hint: Q65Ap<'_>,
    ctx: &DecodeContext,
) -> Option<Q65Result> {
    decode_at_inner::<P>(
        audio,
        sample_rate,
        start_sample,
        base_freq_hz,
        Some(ap_hint),
        ctx,
    )
}

fn decode_at_inner<P: ModulationParams>(
    audio: &[f32],
    sample_rate: u32,
    start_sample: usize,
    base_freq_hz: f32,
    ap_hint: Option<Q65Ap<'_>>,
    ctx: &DecodeContext,
) -> Option<Q65Result> {
    let energies = extract_data_energies::<P>(audio, sample_rate, start_sample, base_freq_hz)?;

    // Energies → intrinsic probability distributions over GF(64).
    let mut intrinsics = vec![0.0_f32; 64 * 63];
    QRA15_65_64_IRR_E23.mfsk_bessel_metric(&mut intrinsics, &energies, 63, default_es_no_metric());

    // QRA + CRC decode, optionally biased by the AP hint.
    let mut codec = Q65Codec::new(&QRA15_65_64_IRR_E23);
    let mut info_syms = [0_i32; 13];
    let iterations = bp_decode(
        &mut codec,
        &intrinsics,
        &mut info_syms,
        ap_hint,
        MAXITERS_DEPTH1,
    )
    .ok()?;
    let codeword = reencode(&mut codec, &info_syms);
    finish::<P>(
        &info_syms,
        &codeword,
        iterations,
        Energies::Narrow(&energies),
        SnrAudio::Slot(audio),
        sample_rate,
        start_sample,
        base_freq_hz,
        ctx,
    )
    .map(|mut r| {
        r.ap = ap_used(ap_hint);
        r
    })
}

/// Decode a Q65 signal at a known `(start_sample, base_freq_hz)`
/// using the **fast-fading metric**, optionally biased by an AP
/// hint.
///
/// Targets channels with significant Doppler spread — microwave EME,
/// fast aircraft scatter, and ionoscatter near the noise floor.
/// `b90_ts` is the spread bandwidth × symbol period (dimensionless);
/// typical values: 0.05 for near-AWGN, 0.5 for moderate spread, 2.0+
/// for severe spread (24 GHz EME). `model` selects between Gaussian
/// (libration-limited EME, default) and Lorentzian (heavier-tail
/// scattering channels) calibration shapes.
///
/// Returns `None` for the same reasons as [`decode_at_for`]: short
/// buffer, BP failure, CRC failure, or message-codec rejection.
pub(crate) fn decode_at_fading_for<P: ModulationParams>(
    audio: &[f32],
    sample_rate: u32,
    start_sample: usize,
    base_freq_hz: f32,
    b90_ts: f32,
    model: FadingModel,
    ap_hint: Option<Q65Ap<'_>>,
    ctx: &DecodeContext,
) -> Option<Q65Result> {
    if !spread_is_valid(b90_ts) {
        return None; // `q65.c`: `Q65_DECODE_INVPARAMS`
    }
    let energies = extract_data_energies_wide::<P>(audio, sample_rate, start_sample, base_freq_hz)?;

    // Wide energies → fast-fading intrinsic distributions over GF(64).
    let mut intrinsics = vec![0.0_f32; 64 * 63];
    let state = intrinsics_fast_fading(
        &QRA15_65_64_IRR_E23,
        &mut intrinsics,
        &energies,
        submode_index_from_params::<P>(),
        b90_ts,
        model,
        default_es_no_metric(),
    );
    if state.noise_var.is_nan() || state.noise_var <= 0.0 {
        return None; // a frame with no energy: `q65.c`'s `fNoiseVar > 0` guard
    }

    let mut codec = Q65Codec::new(&QRA15_65_64_IRR_E23);
    let mut info_syms = [0_i32; 13];
    let iterations = bp_decode(
        &mut codec,
        &intrinsics,
        &mut info_syms,
        ap_hint,
        MAXITERS_DEPTH1,
    )
    .ok()?;
    let codeword = reencode(&mut codec, &info_syms);
    finish::<P>(
        &info_syms,
        &codeword,
        iterations,
        Energies::Wide(&energies),
        SnrAudio::Slot(audio),
        sample_rate,
        start_sample,
        base_freq_hz,
        ctx,
    )
    .map(|mut r| {
        r.ap = ap_used(ap_hint);
        r
    })
}

/// Scan an audio buffer for Q65 frames in sub-mode `P` using the
/// fast-fading metric. Mirrors [`decode_scan_with_passes_for`] but routes each
/// candidate through [`decode_at_fading_for`] with the supplied
/// spread parameters.
#[allow(clippy::too_many_arguments)]
pub(crate) fn decode_scan_fading_for<P: ModulationParams>(
    audio: &[f32],
    sample_rate: u32,
    nominal_start_sample: usize,
    params: &super::search::SearchParams,
    b90_ts: f32,
    model: FadingModel,
    ap_hint: Option<Q65Ap<'_>>,
    on_result: Option<&(dyn Fn(&Q65Result) + Sync)>,
    ctx: &DecodeContext,
    gate: &crate::engine::pipeline::BudgetGate<'_>,
) -> Vec<Q65Result> {
    scan_with::<P>(
        audio,
        sample_rate,
        nominal_start_sample,
        params,
        0,
        on_result,
        gate,
        |c, _| {
            decode_at_fading_for::<P>(
                audio,
                sample_rate,
                c.start_sample,
                c.freq_hz,
                b90_ts,
                model,
                ap_hint,
                ctx,
            )
        },
    )
}

/// `q65_dec1`'s acceptance (`q65.f90`): `PLOG_MIN`, the floor on the
/// winning codeword's log-likelihood.
pub(crate) const PLOG_MIN: f32 = -242.0;

/// The list decode with `q65_dec1`'s acceptance on top of
/// `q65_decode_fullaplist`'s: the winner's log-likelihood must exceed
/// [`PLOG_MIN`] and its message must not be all zeros
/// (`if(sum(dat4).le.0) irc=-2`; `if(irc.ge.0 .and. plog.gt.PLOG_MIN)`).
/// The list-size threshold alone is `-260 + ln(ncw/3)`, about -256 for
/// the 206-entry standard list: 14 below the floor WSJT-X decodes with.
pub(super) fn list_decode(
    codec: &Q65Codec,
    intrinsics: &[f32],
    candidates: &[[i32; 63]],
) -> Option<(usize, [i32; 13])> {
    let (idx, info, plog) = codec.decode_with_codeword_list_llh(intrinsics, candidates)?;
    (plog > PLOG_MIN && info.iter().sum::<i32>() > 0).then_some((idx, info))
}

/// Decode a Q65 signal at a known `(start_sample, base_freq_hz)`
/// using **AP-list (template-matching) decoding** instead of belief
/// propagation.
///
/// `candidates` is a slice of pre-encoded 63-symbol GF(64) channel
/// codewords — typically built with
/// [`super::ap_list::standard_qso_codewords`] when the application
/// has a known callsign pair but no QSO context. The decoder picks
/// the candidate whose intrinsic log-likelihood exceeds the
/// list-size-adjusted [`crate::fec::qra::Q65_LLH_THRESHOLD`] and
/// has the highest score.
///
/// Returns `None` when no candidate clears the threshold (the most
/// common outcome on weak signals or when the true message is not
/// in the list) or the buffer / FFT placement is out of range.
pub(crate) fn decode_at_with_ap_list_for<P: ModulationParams>(
    audio: &[f32],
    sample_rate: u32,
    start_sample: usize,
    base_freq_hz: f32,
    candidates: &[[i32; 63]],
    ctx: &DecodeContext,
) -> Option<Q65Result> {
    if candidates.is_empty() {
        return None;
    }

    let energies = extract_data_energies::<P>(audio, sample_rate, start_sample, base_freq_hz)?;

    let mut intrinsics = vec![0.0_f32; 64 * 63];
    QRA15_65_64_IRR_E23.mfsk_bessel_metric(&mut intrinsics, &energies, 63, default_es_no_metric());

    let codec = Q65Codec::new(&QRA15_65_64_IRR_E23);
    let (idx, info_syms) = list_decode(&codec, &intrinsics, candidates)?;
    // The list path does not run BP; report 0 iterations so callers
    // can still distinguish "decoded via templates" from "decoded via
    // BP" if they care.
    finish::<P>(
        &info_syms,
        &candidates[idx],
        0,
        Energies::Narrow(&energies),
        SnrAudio::Slot(audio),
        sample_rate,
        start_sample,
        base_freq_hz,
        ctx,
    )
    .map(|mut r| {
        r.ap = true;
        r
    })
}

/// Scan an audio buffer for Q65 frames in sub-mode `P` using
/// AP-list decoding on every coarse-search candidate. Mirrors
/// [`decode_scan_with_passes_for`] but routes each candidate through
/// [`decode_at_with_ap_list_for`].
#[allow(clippy::too_many_arguments)]
pub(crate) fn decode_scan_with_ap_list_for<P: ModulationParams>(
    audio: &[f32],
    sample_rate: u32,
    nominal_start_sample: usize,
    params: &super::search::SearchParams,
    candidates: &[[i32; 63]],
    on_result: Option<&(dyn Fn(&Q65Result) + Sync)>,
    ctx: &DecodeContext,
    gate: &crate::engine::pipeline::BudgetGate<'_>,
) -> Vec<Q65Result> {
    if candidates.is_empty() {
        return Vec::new();
    }
    scan_with::<P>(
        audio,
        sample_rate,
        nominal_start_sample,
        params,
        0,
        on_result,
        gate,
        |c, _| {
            decode_at_with_ap_list_for::<P>(
                audio,
                sample_rate,
                c.start_sample,
                c.freq_hz,
                candidates,
                ctx,
            )
        },
    )
}

/// Post-decode dedup frequency window (issue #287): two candidates
/// decoding the *same* message within this window are treated as one
/// real signal, not two.
///
/// [`super::search::coarse_search_on_spec_for`]'s own frequency-domain
/// local-max suppression only rules out a second peak within
/// `±bins_per_tone` (= `±P::TONE_SPACING_HZ`) of a higher one — a
/// direct port of WSJT-X's own `q65_ccf_22` admission rule
/// (`i3=i-mode_q65, i4=i+mode_q65`). On wide sub-modes under real
/// fading (Q65-120D 10 GHz rainscatter, `q65_wsjtx_samples.rs`'s
/// `rainscatter_10ghz_120d_decodes_with_fading_metric`), that leaves
/// room for two lobes of one Doppler-spread signal to each be a local
/// maximum in its own ±1-tone-spacing neighbourhood while still being
/// separated by *more* than one tone spacing overall (measured: 993.8
/// Hz and 1001.2 Hz on `210117_0920.wav`, TONE_SPACING_HZ = 6.0 Hz,
/// 7.4 Hz apart) — both survive coarse search and both decode the
/// identical message.
///
/// The old fixed `4.0 Hz` window (this function's predecessor) was too
/// narrow to catch that on wide sub-modes; scaling to
/// `2 × TONE_SPACING_HZ` covers it with margin. `max(_, 4.0)` keeps
/// the previously-tested radius as a floor for narrow sub-modes
/// (Q65-15A..Q65-300A's `A`) rather than *shrinking* it — this dedup's
/// real safety net is exact message-text equality (a 77-bit
/// CRC-protected Wsjt77 message colliding between two different real
/// transmissions is not a realistic concern), so widening the
/// frequency window carries negligible risk of merging genuinely
/// distinct signals.
pub(super) fn dedup_freq_tol_hz<P: ModulationParams>() -> f32 {
    (2.0 * P::TONE_SPACING_HZ).max(4.0)
}

/// The single-period scan every strategy shares: coarse search, then
/// `decode` on each candidate in score order, collapsing duplicates
/// (same message, frequency within [`dedup_freq_tol_hz`], start within
/// ±1 symbol) and reporting each survivor to `on_result` as it lands.
/// Only the per-candidate decode differs between strategies; this loop
/// was three copies of itself before #418.
///
/// `max_drift` is the Max Drift search in bins (0: none); `decode` gets
/// each candidate with the drift that scored it, in Hz across the frame.
fn scan_with<P: ModulationParams>(
    audio: &[f32],
    sample_rate: u32,
    nominal_start_sample: usize,
    params: &super::search::SearchParams,
    max_drift: u32,
    on_result: Option<&(dyn Fn(&Q65Result) + Sync)>,
    gate: &crate::engine::pipeline::BudgetGate<'_>,
    mut decode: impl FnMut(&super::search::SyncCandidate, f32) -> Option<Q65Result>,
) -> Vec<Q65Result> {
    let nsps = (sample_rate as f32 * P::SYMBOL_DT).round() as usize;
    let df = sample_rate as f32 / nsps as f32;
    let spec = super::search::build_spectrogram::<P>(audio, sample_rate);
    let cands = super::search::coarse_search_drift_on_spec_for::<P>(
        &spec,
        sample_rate,
        nominal_start_sample,
        params,
        max_drift,
    );
    // The first coarse search of the call (`ncand`, `q65_decode.f90`): the list after its sync
    // threshold and `max_candidates`, before the budget, the dedup or any decode (#697).
    gate.note_candidates(cands.len());
    let mut seen: Vec<Q65Result> = Vec::new();
    // A candidate inside a signal already decoded is not tried:
    // `q65_decode.f90:629-630` skips `f0` with
    // `-baud*mode_q65 < f0-f0dec < 65*baud*mode_q65`, the decoded frame's
    // whole occupied band. Without it a strong signal's other tones each
    // ran the full grid to a failure: 50 BP calls and ~200 ms on a -12 to
    // -18 dB file, against 1 BP call and ~10-60 ms with it (#555).
    let mode_q65 = (1u32 << submode_index_from_params::<P>()) as f32;
    let baud = 1.0 / P::SYMBOL_DT;
    let inside_decoded = |seen: &[Q65Result], f: f32| {
        seen.iter().any(|r| {
            let d = f - r.freq_hz;
            d > -baud * mode_q65 && d < 65.0 * baud * mode_q65
        })
    };
    for &(c, idrift) in &cands {
        // The caller's budget, once per candidate before it is tried (#593).
        if !gate.proceed() {
            return seen;
        }
        if inside_decoded(&seen, c.freq_hz) {
            continue;
        }
        // `drift=df*idrift_best` (`q65.f90:946`).
        let Some(decode) = decode(&c, df * idrift as f32) else {
            continue;
        };
        push_unique(
            &mut seen,
            decode,
            dedup_freq_tol_hz::<P>(),
            nsps as i64,
            on_result,
        );
    }
    // A second sync, on the spectra `q65_ccf_22` syncs on: `q65_symspec`
    // smooths every symbol spectrum `nsmo` times (`smo121`, D 32, E 128)
    // first, and under Doppler spread that finds the frame's (Δt, Δf) more
    // precisely than the unsmoothed spectrogram does (issue #551).
    //
    // DIVERGENCE from WSJT-X, deliberate: upstream syncs on the smoothed
    // spectra *only*. That costs narrow signals: syncing on them alone lost
    // 0.15-0.38 dB on AWGN D/E-60 here. So this keeps the unsmoothed sync
    // above and adds the smoothed one, skipping a candidate already tried or
    // a frequency already decoded. Measured on `q65sim` corpora at 60
    // trials per cell (B/C/D/E-60, D/E-120; AWGN and 5 / 20 Hz `fDop`), it
    // lost no trial anywhere. It gained 0.40-0.79 dB on D/E-120 at 20 Hz,
    // which trailed `jt9 -d 1` by up to 0.69 dB and now matches or beats it,
    // and 0.03-0.27 dB at 5 Hz. There were no unexpected decodes, including
    // on 400 noise-only frames. A has `nsmo = 0` and is untouched.
    //
    // It doubled decode time when it landed (1.65-2.17x, D-60 and E-120,
    // one file at a time), because every scan then took the full
    // `max_candidates` from both syncs. With the coarse search's relative
    // admission (#552) most scans take one or two, and the dual sync
    // together with #552 runs at 0.09-0.29x its first cost. (An earlier
    // note here said 0-2 %: both sides of that timing had run one binary.)
    // The bins the coarse search reads: its window's sync bins
    // (`SearchWindow`'s `fmin_bin`/`fmax_bin`), each shifted by up to
    // `max_drift` across the frame (`drifted_sync_power`).
    let need = (
        ((params.freq_min_hz / spec.df).floor().max(0.0) as usize)
            .saturating_sub(max_drift as usize),
        (params.freq_max_hz / spec.df).ceil().max(0.0) as usize + max_drift as usize,
    );
    let Some(smoothed) = super::search::smoothed_for_sync::<P>(&spec, need) else {
        return seen;
    };
    let cands2 = super::search::coarse_search_drift_on_spec_for::<P>(
        &smoothed,
        sample_rate,
        nominal_start_sample,
        params,
        max_drift,
    );
    let tol = dedup_freq_tol_hz::<P>();
    for (c, idrift) in cands2 {
        if !gate.proceed() {
            break;
        }
        let same_cell = cands
            .iter()
            .any(|(r, _)| r.start_sample == c.start_sample && r.freq_hz == c.freq_hz);
        if same_cell || inside_decoded(&seen, c.freq_hz) {
            continue;
        }
        let Some(decode) = decode(&c, df * idrift as f32) else {
            continue;
        };
        push_unique(&mut seen, decode, tol, nsps as i64, on_result);
    }
    seen
}

impl ScanRow for Q65Result {
    type Message = String;
    fn scan_message(&self) -> &Self::Message {
        &self.message
    }
    fn scan_freq_hz(&self) -> f32 {
        self.freq_hz
    }
    fn scan_start_sample(&self) -> i64 {
        self.start_sample as i64
    }
}

/// AP-hint variant of [`decode_scan_with_passes_for`]. Same coarse search; each
/// candidate is decoded with the AP hint applied, which lifts the
/// effective decode threshold by 2–4 dB on Q65-30A and is essential
/// for EME on 6 m and above.
#[allow(clippy::too_many_arguments)]
pub(crate) fn decode_scan_with_ap_for<P: ModulationParams + FrameLayout>(
    audio: &[f32],
    sample_rate: u32,
    nominal_start_sample: usize,
    params: &super::search::SearchParams,
    depth: GridDepth,
    opts: &super::dec0::ScanOptions<'_>,
    ap_hint: Q65Ap<'_>,
    drift: Option<MaxDrift>,
    on_result: Option<&(dyn Fn(&Q65Result) + Sync)>,
    ctx: &DecodeContext,
    gate: &crate::engine::pipeline::BudgetGate<'_>,
) -> Vec<Q65Result> {
    decode_scan_inner::<P>(
        audio,
        sample_rate,
        nominal_start_sample,
        params,
        depth,
        opts,
        Q65Passes {
            q012: &[ap_hint],
            q012_averaged: &[ap_hint],
            loops: &[ap_hint],
        },
        drift,
        on_result,
        ctx,
        gate,
        None,
    )
}

/// Scan an audio buffer for Q65 frames in sub-mode `P` within the
/// search window: runs [`super::search::coarse_search_for`] and tries
/// [`decode_at_for`] on each candidate in score order, collapsing
/// duplicate decodes (same message, frequency within
/// [`dedup_freq_tol_hz`], start sample within ±1 symbol).
#[allow(clippy::too_many_arguments)]
pub(crate) fn decode_scan_with_passes_for<P: ModulationParams + FrameLayout>(
    audio: &[f32],
    sample_rate: u32,
    nominal_start_sample: usize,
    params: &super::search::SearchParams,
    depth: GridDepth,
    opts: &super::dec0::ScanOptions<'_>,
    passes: Q65Passes<'_>,
    drift: Option<MaxDrift>,
    on_result: Option<&(dyn Fn(&Q65Result) + Sync)>,
    ctx: &DecodeContext,
    gate: &crate::engine::pipeline::BudgetGate<'_>,
) -> Vec<Q65Result> {
    decode_scan_inner::<P>(
        audio,
        sample_rate,
        nominal_start_sample,
        params,
        depth,
        opts,
        passes,
        drift,
        on_result,
        ctx,
        gate,
        None,
    )
}

#[allow(clippy::too_many_arguments)]
fn decode_scan_inner<P: ModulationParams + FrameLayout>(
    audio: &[f32],
    sample_rate: u32,
    nominal_start_sample: usize,
    params: &super::search::SearchParams,
    depth: GridDepth,
    opts: &super::dec0::ScanOptions<'_>,
    passes: Q65Passes<'_>,
    drift: Option<MaxDrift>,
    on_result: Option<&(dyn Fn(&Q65Result) + Sync)>,
    ctx: &DecodeContext,
    gate: &crate::engine::pipeline::BudgetGate<'_>,
    avg: Option<&super::symspec::S1>,
) -> Vec<Q65Result> {
    let max_drift = drift.map_or(0, |d| d.max_bins);
    // `q65_loops` at a candidate, with the drift `q65_ccf_22` found for it.
    let loops = |c: &crate::engine::search::SyncCandidate, drift_hz: f32| {
        let chirp = drift.filter(|_| drift_hz != 0.0).map(|d| Chirp {
            hz: drift_hz,
            centre: d.period_centre,
            len: d.period_len,
            offset_hz: 0.0,
        });
        decode_at_grid_for::<P>(
            audio,
            sample_rate,
            c.start_sample,
            c.freq_hz,
            depth,
            passes.loops,
            chirp,
            ctx,
        )
    };
    let nsps = (sample_rate as f32 * P::SYMBOL_DT).round() as usize;
    let df = sample_rate as f32 / nsps as f32;
    // DIVERGENCE (#551), when asked: the first sync on the unsmoothed spectrogram.
    let pre: Vec<(crate::engine::search::SyncCandidate, f32)> = if opts.unsmoothed_sync {
        let spec = super::search::build_spectrogram::<P>(audio, sample_rate);
        super::search::coarse_search_drift_on_spec_for::<P>(
            &spec,
            sample_rate,
            nominal_start_sample,
            params,
            max_drift,
        )
        .into_iter()
        .map(|(c, idrift)| (c, df * idrift as f32))
        .collect()
    } else {
        Vec::new()
    };
    super::dec0::scan_literal::<P>(
        audio,
        sample_rate,
        nominal_start_sample,
        params,
        max_drift,
        opts,
        on_result,
        gate,
        &pre,
        avg,
        |s3, start, f0| {
            decode_q012::<P>(s3, audio, sample_rate, start, f0, depth, passes.q012, ctx)
        },
        loops,
    )
}

/// `q65_dec_q012` (`q65.f90:725-777`) on the spectra `q65_s1_to_s3` cut at the Rx frequency's best sync point: the AP
/// passes (none, then the hint), each a full, unpruned and uncapped `ibwa..=ibwb` sweep with the fast-fading
/// intrinsics (Lorentzian, `q65_dec2`, `q65.f90:1122-1150`). `s3` is not equalised or clipped: `q65_loops` does that to
/// its own spectra (`spec64`), not this stage.
#[allow(clippy::too_many_arguments)]
fn decode_q012<P: ModulationParams>(
    s3: &[f32],
    audio: &[f32],
    sample_rate: u32,
    start_sample: usize,
    base_freq_hz: f32,
    depth: GridDepth,
    passes: &[Q65Ap<'_>],
    ctx: &DecodeContext,
) -> Option<Q65Result> {
    let baud = 1.0 / P::SYMBOL_DT;
    let submode = submode_index_from_params::<P>();
    let mut ibwa = ibwa_for_submode(submode);
    let mut ibwb = (ibwa + 6).min(15);
    if depth == GridDepth::Deep {
        ibwa = (ibwa - 2).max(1);
        ibwb = (ibwb + 2).min(15);
    }
    let mut codec = Q65Codec::new(&QRA15_65_64_IRR_E23);
    let mut info_syms = [0_i32; 13];
    let mut intrinsics = vec![0.0_f32; 64 * 63];
    let es_no = default_es_no_metric();
    let hyps = hypotheses(passes);
    for &hyp in &hyps {
        // `do ibw=ibwa,q65_last_primary_trial(iaptype)` (`q65_dec_q012`, v3.3.0-beta14).
        for ibw in ibwa..=last_primary_trial(submode, hyp.is_none(), ibwb) {
            let b90_ts = likelihood_width(submode, ibw) / baud;
            let state = intrinsics_fast_fading(
                &QRA15_65_64_IRR_E23,
                &mut intrinsics,
                s3,
                submode,
                b90_ts,
                FadingModel::Lorentzian,
                es_no,
            );
            if state.noise_var.is_nan() || state.noise_var <= 0.0 {
                continue;
            }
            let Ok(iterations) = bp_decode(
                &mut codec,
                &intrinsics,
                &mut info_syms,
                hyp,
                depth.maxiters(),
            ) else {
                continue;
            };
            let codeword = reencode(&mut codec, &info_syms);
            if let Some(mut r) = finish::<P>(
                &info_syms,
                &codeword,
                iterations,
                Energies::Wide(s3),
                SnrAudio::Slot(audio),
                sample_rate,
                start_sample,
                base_freq_hz,
                ctx,
            ) {
                r.ap = ap_used(hyp);
                return Some(r);
            }
        }
    }
    None
}

/// WSJT-X's **Max Drift** for a scan: the search range in bins, and the
/// period whose centre and length `twkfreq` normalises the drift over
/// (`npts=ntrperiod*12000`, `x0=0.5*(npts+1)`), as sample positions in
/// the audio being scanned.
#[derive(Clone, Copy, Debug)]
pub(crate) struct MaxDrift {
    pub(crate) max_bins: u32,
    pub(crate) period_centre: f32,
    pub(crate) period_len: f32,
}

/// Decode depth for the internal `(Δf, Δt, b90)` grid search — mirrors WSJT-X
/// `q65_loops.f90`'s `ndepth` bit field (`iand(ndepth,3)`).
///
/// `Fast` still sweeps the full `b90` range (WSJT-X never skips that
/// dimension, even at its shallowest depth) but tries only the
/// unperturbed `(Δf, Δt) = (0, 0)` cell — no retry. `Normal` matches
/// WSJT-X's typical automatic-scan depth (`ndepth&3==2`). `Deep`
/// matches WSJT-X's "Decode Again" depth (`ndepth&3==3`,
/// `lib/q65_decode.f90:112`: `if(lagain) ndepth=ior(ndepth,3)` —
/// explicitly commented "Use 'Deep' for manual Q65 decodes", i.e.
/// never WSJT-X's own automatic per-slot default).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum GridDepth {
    Fast,
    Normal,
    Deep,
}

impl GridDepth {
    /// `(idfmax, idtmax, maxdist)` — `q65_loops.f90:28-41`.
    fn params(self) -> (i32, i32, i32) {
        match self {
            GridDepth::Fast => (1, 1, 4),
            GridDepth::Normal => (3, 3, 5),
            GridDepth::Deep => (5, 5, 5),
        }
    }

    /// `maxiters` for this depth, `q65_decode.f90:183-188`.
    fn maxiters(self) -> u32 {
        match self {
            GridDepth::Fast => MAXITERS_DEPTH1,
            GridDepth::Normal => 60,
            GridDepth::Deep => 100,
        }
    }
}

/// Submode-specific `b90` sweep lower bound (`ibwa`), matching the
/// table at `lib/q65_decode.f90:433-436` (v3.3.0-beta13 `ef9daffe0`: D and E start
/// at 1 and sample the wider widths through [`likelihood_width`]; C keeps 8).
/// `ibwb = min(15, ibwa+6)`.
pub(crate) fn ibwa_for_submode(submode: u8) -> i32 {
    match submode {
        1 => 3, // B
        2 => 8, // C
        _ => 1, // A, D, E (and F)
    }
}

/// `q65_likelihood_width(trial)` (`lib/qra/q65/q65.f90`, v3.3.0-beta13): the spread bandwidth `b90`, in Hz, that trial
/// `ibw` (`ibwa..=ibwb`) names. A, B and C step `1.72^ibw`; D, E and F (`bins_per_tone >= 8`) cover light and heavy
/// spreads in the same trial budget with the exponents `1, 3, 5, 6, 7, 8, 10, 11, 12`, so `ibw` is `1..=9` there.
pub(crate) fn likelihood_width(submode: u8, ibw: i32) -> f32 {
    const WIDE_INDICES: [i32; 9] = [1, 3, 5, 6, 7, 8, 10, 11, 12];
    debug_assert!(
        submode < 3 || (1..=9).contains(&ibw),
        "likelihood_width: trial {ibw} is outside 1..=9 for D/E/F"
    );
    if submode >= 3 {
        1.72_f32.powi(WIDE_INDICES[(ibw - 1) as usize])
    } else {
        1.72_f32.powi(ibw)
    }
}

/// `q65_last_primary_trial(iaptype)` (`lib/qra/q65/q65.f90`, v3.3.0-beta14): the last `ibw` of a trial sweep. The blind
/// pass (`iaptype == 0`, no AP hint) of D and E (`mode_q65` 8 and 16; not F) runs all nine `wide_indices` trials, so a
/// lightly or heavily spread signal is not cut off by `ibwb`; every other pass ends at `ibwb`.
pub(crate) fn last_primary_trial(submode: u8, blind: bool, ibwb: i32) -> i32 {
    if blind && (submode == 3 || submode == 4) {
        9
    } else {
        ibwb
    }
}

/// Zigzag index → signed offset: `1→0, 2→-1, 3→1, 4→-2, 5→2, ...` —
/// matches `q65_loops.f90`'s `ndf=idf/2; if(mod(idf,2).eq.0) ndf=-ndf`
/// (1-indexed Fortran integer division), so the center cell is always
/// tried first and neighbours alternate ± outward.
fn zigzag_offset(idx1: i32) -> i32 {
    let n = idx1 / 2;
    if idx1 % 2 == 0 { -n } else { n }
}

/// WSJT-X-faithful `(Δf, Δt, b90)` grid search around a coarse
/// candidate — port of `lib/qra/q65/q65_loops.f90`.
///
/// Replaces the previous narrow-window, AWGN-only Bessel metric
/// wrapped in a time-only ±3-step retry: WSJT-X has **no** separate
/// "plain BP" code path for Q65 at all — `q65_dec2` always calls the
/// fast-fading intrinsics (`q65_intrinsics_ff`), swept over a
/// submode-specific `b90` range, combined with a distance-pruned
/// `(Δf, Δt, b90)` grid. `coarse_search_for`'s timing estimate is
/// measurably imprecise at low SNR (issue #171: can land up to ~1/5 of
/// a symbol period off), which is exactly the role WSJT-X's own `idt`
/// retry loop (steps of `nsps/16`) plays — this searches the same
/// space, plus the `Δf` and `b90` dimensions WSJT-X's own decoder
/// never omits.
///
/// The extraction (FFT) is computed once per `(Δf, Δt)` cell and
/// reused across the whole `b90` sub-sweep for that cell — mirroring
/// `q65_loops.f90`'s own structure (`spec64` inside the `idt` loop,
/// `q65_dec2` inside the nested `ibw` loop) and the same
/// extract-once-reuse-many pattern already applied to
/// `decode_multi_period_for`'s fading sweep.
#[allow(clippy::too_many_arguments)]
fn decode_at_grid_for<P: ModulationParams>(
    audio: &[f32],
    sample_rate: u32,
    start_sample: usize,
    base_freq_hz: f32,
    depth: GridDepth,
    ap_passes: &[Q65Ap<'_>],
    chirp: Option<Chirp>,
    ctx: &DecodeContext,
) -> Option<Q65Result> {
    let nsps = (sample_rate as f32 * P::SYMBOL_DT).round() as usize;
    let baud = 1.0 / P::SYMBOL_DT;
    let dt_step = (nsps / 16).max(1) as i64;

    let (idfmax, idtmax, maxdist) = depth.params();
    let submode = submode_index_from_params::<P>();
    let mut ibwa = ibwa_for_submode(submode);
    let mut ibwb = (ibwa + 6).min(15);
    if depth == GridDepth::Deep {
        // `q65_decode.f90:185-187`: Deep widens the b90 sweep by 2 each way.
        ibwa = (ibwa - 2).max(1);
        ibwb = (ibwb + 2).min(15);
    }
    let ibw0 = (ibwa + ibwb) / 2;

    let mut codec = Q65Codec::new(&QRA15_65_64_IRR_E23);
    let mut info_syms = [0_i32; 13];
    let mut intrinsics = vec![0.0_f32; 64 * 63];
    let es_no = default_es_no_metric();

    // `q65_loops` itself (`q65_loops.f90:51-91`): every cell, (0,0) included, pruned by `maxdist` (not at (0,0) for
    // D/E/F, `:72`), with the drift (when there is one) taken out of the spectra. `q65_dec_q012`'s unpruned sweep is a
    // stage of its own, [`decode_q012`], at the Rx frequency only.
    let passes: &[Option<Chirp>] = &[chirp];
    // With an AP hint, every stage is tried without AP first and then with
    // it: `q65_dec_q012`'s (`q65.f90:365`) and `q65_decode.f90:237,406`'s `do ipass=0,npasses`
    // loops, `apmask=0` at `ipass=0` (#555). Before, a hinted scan tried
    // the hint alone, so a caller wanting both ran two scans.
    let hyps = hypotheses(ap_passes);
    let cells_n = (idfmax * idtmax) as usize;
    for &chirp in passes {
        // Each cell's spectra once per pass, shared by the hypotheses.
        let mut cache: Vec<Option<Option<Vec<f32>>>> = vec![None; cells_n];
        for &hyp in &hyps {
            for idf in 1..=idfmax {
                let ndf = zigzag_offset(idf);
                let freq_shift = base_freq_hz + 0.5 * baud * ndf as f32;
                for idt in 1..=idtmax {
                    let ndt = zigzag_offset(idt);
                    let ndist_ft = ndf * ndf + ndt * ndt;
                    if ndist_ft > maxdist {
                        // Even the closest b90 (distance 0) can't satisfy the
                        // bound at this (Δf,Δt) — skip the FFT extraction
                        // entirely rather than computing it for nothing.
                        continue;
                    }
                    let dt_offset = ndt as i64 * dt_step;
                    let Ok(shifted_start) = usize::try_from(start_sample as i64 + dt_offset) else {
                        continue;
                    };
                    let slot = &mut cache[((idf - 1) * idtmax + (idt - 1)) as usize];
                    let energies = slot.get_or_insert_with(|| {
                        extract_data_energies_wide_chirped::<P>(
                            audio,
                            sample_rate,
                            shifted_start,
                            freq_shift,
                            mix_to_bin(chirp, freq_shift, baud),
                        )
                        .map(|mut e| {
                            condition_symbol_spectra(
                                &mut e,
                                wide_row_len(64, 1usize << submode),
                                nsps,
                            );
                            e
                        })
                    });
                    let Some(energies) = energies.as_deref() else {
                        continue;
                    };

                    // `q65_loops.f90` (v3.3.0-beta14): `last_trial=ibwb`, and at (0,0) `q65_last_primary_trial(iaptype)`.
                    // `ibw0` stays centred on `ibwa..ibwb`.
                    let last_trial = if ndf == 0 && ndt == 0 {
                        last_primary_trial(submode, hyp.is_none(), ibwb)
                    } else {
                        ibwb
                    };
                    for ibw in ibwa..=last_trial {
                        let ndist = ndist_ft + (ibw - ibw0) * (ibw - ibw0);
                        let centre = ndf == 0 && ndt == 0;
                        // `q65_loops.f90:72` (beta13 `0e7e292d3`): the prune does not apply at (0,0) for D/E/F
                        // (`mode_q65 >= 8`), drift pass or not.
                        let unpruned = centre && submode >= 3;
                        if !unpruned && ndist > maxdist {
                            continue;
                        }
                        let b90 = likelihood_width(submode, ibw);
                        // `q65_loops.f90:74-75`: b90 capped at 345 Hz for A-C and at 700 Hz for every mode.
                        if (submode < 3 && b90 > 345.0) || b90 > 700.0 {
                            continue;
                        }
                        let b90_ts = b90 / baud;

                        // `q65_dec1`/`q65_dec2` (`q65.f90:598,627`) both
                        // hardcode `nFadingModel=1` — WSJT-X's own automatic
                        // Q65 decode always uses Lorentzian here, never
                        // Gaussian (the Gaussian/Lorentzian choice only varies
                        // in the multi-period fading sweep,
                        // `decode_multi_period_for`, which faithfully tries
                        // both).
                        let state = intrinsics_fast_fading(
                            &QRA15_65_64_IRR_E23,
                            &mut intrinsics,
                            energies,
                            submode,
                            b90_ts,
                            FadingModel::Lorentzian,
                            es_no,
                        );
                        if state.noise_var.is_nan() || state.noise_var <= 0.0 {
                            continue; // no energy in the frame: `q65.c`'s `fNoiseVar > 0` guard
                        }

                        let Ok(iterations) = bp_decode(
                            &mut codec,
                            &intrinsics,
                            &mut info_syms,
                            hyp,
                            depth.maxiters(),
                        ) else {
                            continue;
                        };
                        let codeword = reencode(&mut codec, &info_syms);
                        if let Some(mut r) = finish::<P>(
                            &info_syms,
                            &codeword,
                            iterations,
                            Energies::Wide(energies),
                            SnrAudio::Slot(audio),
                            sample_rate,
                            shifted_start,
                            freq_shift,
                            ctx,
                        ) {
                            r.ap = ap_used(hyp);
                            return Some(r);
                        }
                    }
                }
            }
        }
    }
    None
}

// ──────────────────────────────────────────────────────────────────────────
// Multi-period averaging — WSJT-X `iavg=1,2` parity.
//
// Mirrors `lib/q65_decode.f90`'s averaged decode flow: maintain an
// EMA over the per-slot spectrogram, run coarse search on the
// running average, and on each candidate try the AP-list / fading /
// plain BP ladder against energies averaged across the slots seen so
// far. Stateless (caller owns the slot buffer) — see the docstring
// on `decode_multi_period_for` for the call shape.
// ──────────────────────────────────────────────────────────────────────────

/// Average the per-symbol energies `extract` yields element-wise across
/// `audio_slots` (a plain mean over the slots that yield any). Returns
/// `None` if none does. One body for the narrow ([`extract_data_energies`])
/// and wide ([`extract_data_energies_wide`]) layouts, which were two
/// copies differing only in the extractor they called (#418).
fn averaged_energies(
    audio_slots: &[&[f32]],
    extract: impl Fn(&[f32]) -> Option<Vec<f32>>,
) -> Option<Vec<f32>> {
    let mut accum: Option<Vec<f32>> = None;
    let mut count = 0_usize;
    for &audio in audio_slots {
        let Some(e) = extract(audio) else {
            continue;
        };
        match accum.as_mut() {
            Some(a) => {
                for (slot, v) in a.iter_mut().zip(&e) {
                    *slot += *v;
                }
            }
            None => accum = Some(e),
        }
        count += 1;
    }
    let mut accum = accum?;
    if count > 1 {
        let inv = 1.0_f32 / count as f32;
        for v in &mut accum {
            *v *= inv;
        }
    }
    Some(accum)
}

/// [`averaged_energies`] over [`extract_data_energies`] (narrow rows).
fn averaged_data_energies<P: ModulationParams>(
    audio_slots: &[&[f32]],
    sample_rate: u32,
    start_sample: usize,
    base_freq_hz: f32,
) -> Option<Vec<f32>> {
    averaged_energies(audio_slots, |a| {
        extract_data_energies::<P>(a, sample_rate, start_sample, base_freq_hz)
    })
}

/// [`averaged_energies`] over [`extract_data_energies_wide`], for the
/// fast-fading metric path.
fn averaged_data_energies_wide<P: ModulationParams>(
    audio_slots: &[&[f32]],
    sample_rate: u32,
    start_sample: usize,
    base_freq_hz: f32,
) -> Option<Vec<f32>> {
    averaged_energies(audio_slots, |a| {
        extract_data_energies_wide::<P>(a, sample_rate, start_sample, base_freq_hz)
    })
}

/// Run the AP-list decoder against averaged narrow energies.
///
/// `energies` is the caller's already-extracted
/// [`averaged_data_energies`] output — see [`decode_multi_period_for`]'s
/// candidate loop, which extracts it once per candidate and passes the
/// same slice into this function and [`decode_averaged_plain_for`]
/// (Stage B and Stage C-plain used to each call `averaged_data_energies`
/// independently with identical arguments, extracting the same FFT
/// energies twice per candidate that reaches Stage C-plain).
#[allow(clippy::too_many_arguments)]
fn decode_averaged_ap_list_for<P: ModulationParams>(
    energies: &[f32],
    history: &[&[f32]],
    sample_rate: u32,
    start_sample: usize,
    base_freq_hz: f32,
    candidates: &[[i32; 63]],
    ctx: &DecodeContext,
) -> Option<Q65Result> {
    if candidates.is_empty() {
        return None;
    }

    let mut intrinsics = vec![0.0_f32; 64 * 63];
    QRA15_65_64_IRR_E23.mfsk_bessel_metric(&mut intrinsics, energies, 63, default_es_no_metric());

    let codec = Q65Codec::new(&QRA15_65_64_IRR_E23);
    let (idx, info_syms) = list_decode(&codec, &intrinsics, candidates)?;
    finish::<P>(
        &info_syms,
        &candidates[idx],
        0,
        Energies::Narrow(energies),
        SnrAudio::Averaged(history),
        sample_rate,
        start_sample,
        base_freq_hz,
        ctx,
    )
    .map(|mut r| {
        r.ap = true;
        r
    })
}

/// Run the fast-fading metric BP decoder against averaged wide
/// energies **already extracted** by the caller.
///
/// Split out of the former `decode_averaged_fading_for` so
/// [`decode_multi_period_for`]'s `b90 × model` sweep can call
/// [`averaged_data_energies_wide`] once per candidate and reuse the
/// same energies buffer across all 6 combinations, instead of paying
/// for the FFT-based extraction (and slot-averaging) redundantly on
/// every sweep step — the extraction depends only on
/// `(audio_slots, start_sample, base_freq_hz)`, never on `b90_ts`/
/// `model`, so those 6 calls were doing bit-identical extraction work
/// 6 times over.
///
/// `codec`/`intrinsics` are allocated fresh per call — **deliberately
/// not** hoisted/reused across the `b90 × model` sweep the way
/// [`decode_at_grid_for`]'s own `(Δf,Δt,ibw)` sweep hoists its codec.
/// That hoist was tried (perf-review follow-up to the FT8/FST4 pass)
/// and measured a real, reproducible ~8% regression on the Q65-30A
/// golden test (`q65_multi_period_speed_diag`) despite `Q65Codec::
/// decode`/`intrinsics_fast_fading` both fully overwriting their
/// output buffers every call — reusing the same codec across 6 calls
/// with similar-but-different intrinsics apparently perturbs
/// `Q65Codec`'s internal BP scratch/extrinsic-message state enough to
/// change the *convergence path* (not the final answer — recall tests
/// stayed byte-identical) in a way that costs more than the ~32KB
/// allocation it was meant to save. Not investigated further: BP
/// iteration cost dominating over allocation cost is the same
/// conclusion yesterday's FT8/FST4 pass reached for its own BP-scratch
/// item, just here the reuse made things *worse* instead of neutral.
#[allow(clippy::too_many_arguments)]
fn decode_fading_with_energies<P: ModulationParams>(
    energies: &[f32],
    history: &[&[f32]],
    sample_rate: u32,
    start_sample: usize,
    base_freq_hz: f32,
    b90_ts: f32,
    model: FadingModel,
    ctx: &DecodeContext,
) -> Option<Q65Result> {
    if !spread_is_valid(b90_ts) {
        return None;
    }
    let mut intrinsics = vec![0.0_f32; 64 * 63];
    let state = intrinsics_fast_fading(
        &QRA15_65_64_IRR_E23,
        &mut intrinsics,
        energies,
        submode_index_from_params::<P>(),
        b90_ts,
        model,
        default_es_no_metric(),
    );
    if state.noise_var.is_nan() || state.noise_var <= 0.0 {
        return None;
    }

    let mut codec = Q65Codec::new(&QRA15_65_64_IRR_E23);
    let mut info_syms = [0_i32; 13];
    let iterations = bp_decode(
        &mut codec,
        &intrinsics,
        &mut info_syms,
        None,
        MAXITERS_DEPTH1,
    )
    .ok()?;
    let codeword = reencode(&mut codec, &info_syms);
    finish::<P>(
        &info_syms,
        &codeword,
        iterations,
        Energies::Wide(energies),
        SnrAudio::Averaged(history),
        sample_rate,
        start_sample,
        base_freq_hz,
        ctx,
    )
}

/// Run plain Bessel-metric BP against averaged narrow energies.
///
/// `energies` — see [`decode_averaged_ap_list_for`]'s doc comment;
/// same already-extracted-by-the-caller convention.
fn decode_averaged_plain_for<P: ModulationParams>(
    energies: &[f32],
    history: &[&[f32]],
    sample_rate: u32,
    base_freq_hz: f32,
    start_sample: usize,
    ctx: &DecodeContext,
) -> Option<Q65Result> {
    let mut intrinsics = vec![0.0_f32; 64 * 63];
    QRA15_65_64_IRR_E23.mfsk_bessel_metric(&mut intrinsics, energies, 63, default_es_no_metric());

    let mut codec = Q65Codec::new(&QRA15_65_64_IRR_E23);
    let mut info_syms = [0_i32; 13];
    let iterations = bp_decode(
        &mut codec,
        &intrinsics,
        &mut info_syms,
        None,
        MAXITERS_DEPTH1,
    )
    .ok()?;
    let codeword = reencode(&mut codec, &info_syms);
    finish::<P>(
        &info_syms,
        &codeword,
        iterations,
        Energies::Narrow(energies),
        SnrAudio::Averaged(history),
        sample_rate,
        start_sample,
        base_freq_hz,
        ctx,
    )
}

/// What a Q65 decoder keeps across periods to average them: the running
/// exponential average of the symbol spectra (WSJT-X's `s1a`, weight
/// `1 / min(navg, 4)`), the q3 averaged spectra, and the periods' audio
/// (the narrow-band energies are re-extracted from all of them).
#[derive(Default)]
pub(crate) struct MultiPeriod {
    /// `s1a` of `q65_decode.f90`: the running average of the smoothed `s1`, weight `1 / min(navg, 4)`
    /// (`q65.f90:669-674`; `raw_prepared` is not averaged): what `iavg=2` syncs and decodes on.
    s1a: Option<super::symspec::S1>,
    /// The unsmoothed spectrogram's average, for the crate's own ladder ([`AvgOptions::averaging_ladder`],
    /// [`AvgOptions::averaged_ap_list`]) only.
    ema_spec: Option<super::search::Spectrogram>,
    q3_avg: Option<super::q3::AveragedSpectra>,
    history: Vec<Vec<f32>>,
    /// The candidates the last [`Self::step`]'s search kept; `None` if it ran none (the q3
    /// decode on the averaged spectra had already decoded). `SlotResult::candidates`, #697.
    pub(crate) last_candidates: Option<u32>,
}

/// What one averaged period decodes with besides upstream's flow.
#[derive(Clone, Copy)]
pub(crate) struct AvgOptions<'a> {
    pub(crate) scan: super::dec0::ScanOptions<'a>,
    pub(crate) depth: GridDepth,
    pub(crate) passes: Q65Passes<'a>,
    /// DIVERGENCE: Stage B, the AP-list decode on averaged narrow energies (not in `q65_decode.f90`).
    pub(crate) averaged_ap_list: bool,
    /// DIVERGENCE: the fast-fading {3, 8, 15} x {Gaussian, Lorentzian} and plain BP over averaged narrow energies
    /// (not in `q65_decode.f90`).
    pub(crate) averaging_ladder: bool,
}

impl Default for AvgOptions<'_> {
    fn default() -> Self {
        Self {
            scan: super::dec0::ScanOptions::default(),
            depth: GridDepth::Fast,
            passes: Q65Passes::default(),
            averaged_ap_list: false,
            averaging_ladder: false,
        }
    }
}

impl MultiPeriod {
    /// Drop the oldest periods' audio beyond `max`. Their weight in the
    /// spectra average has long decayed (`0.75^k` after navg 4).
    pub(crate) fn forget_beyond(&mut self, max: usize) {
        let extra = self.history.len().saturating_sub(max);
        self.history.drain(..extra);
    }

    /// One more period: update `s1a` and decode in `q65_decode.f90`'s order (v3.3.0-beta13): `iavg=0` at the Rx
    /// frequency on this period (q3, then `q65_dec_q012` and `q65_loops`); from the second period on, `iavg=1` (q3 on
    /// `s1a`) and `iavg=2` (`q65_ccf_22` + `q65_dec_q012` on `s1a`, no loops); then the candidate loop, from `s1a`'s
    /// candidates when `iavg=2` ran, each decoded by `q65_loops` on this period's audio and skipped inside a decoded
    /// band. The crate's own ladder over averaged narrow energies runs after that, only when [`AvgOptions`] asks.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn step<P: ModulationParams + FrameLayout>(
        &mut self,
        audio: &[f32],
        sample_rate: u32,
        nominal_start_sample: usize,
        params: &super::search::SearchParams,
        ap_codewords: Option<&[[i32; 63]]>,
        q3: Option<super::q3::Q3Params>,
        opts: &AvgOptions<'_>,
        ctx: &DecodeContext,
    ) -> Vec<Q65Result> {
        use super::search::{build_spectrogram, coarse_search_on_spec_for};

        self.last_candidates = None;
        let i = self.history.len();
        let legacy = opts.averaged_ap_list || opts.averaging_ladder;

        // `s1a` (`q65.f90:669-674`): `u = 1 / min(navg, 4)`; the first period is its own average.
        let slot_start = nominal_start_sample as i64
            - (<P as FrameLayout>::TX_START_OFFSET_S * sample_rate as f32) as i64;
        let (s1, _raw) = super::symspec::symspec::<P>(audio, sample_rate, slot_start);
        if s1.iz == 0 || s1.jz == 0 {
            return Vec::new();
        }
        let blend = |avg: &mut super::symspec::S1, new: &super::symspec::S1, u: f32| {
            if avg.iz == new.iz && avg.jz == new.jz {
                for (e, s) in avg.data.iter_mut().zip(&new.data) {
                    *e = u * *s + (1.0 - u) * *e;
                }
            }
            // (else: dimension mismatch, keep the prior average)
        };
        let u = 1.0_f32 / ((i + 1).min(4) as f32);
        match self.s1a.as_mut() {
            Some(a) => {
                blend(a, &s1, u);
            }
            None => {
                self.s1a = Some(s1);
            }
        }

        if legacy {
            if self.ema_spec.is_none() {
                // Initialise the average from the first period.
                let spec = build_spectrogram::<P>(audio, sample_rate);
                if spec.n_time > 0 {
                    self.ema_spec = Some(spec);
                }
            } else if i > 0
                && let Some(ema_spec) = self.ema_spec.as_mut()
            {
                let slot_spec = build_spectrogram::<P>(audio, sample_rate);
                // EMA update: weight = 1 / min(navg, 4), the same accumulator as `s1a`.
                if slot_spec.n_time == ema_spec.n_time
                    && slot_spec.n_freq == ema_spec.n_freq
                    && slot_spec.mags_sqr.len() == ema_spec.mags_sqr.len()
                {
                    let one_minus = 1.0 - u;
                    for (e, s) in ema_spec.mags_sqr.iter_mut().zip(&slot_spec.mags_sqr) {
                        *e = u * *s + one_minus * *e;
                    }
                    ema_spec.noise_per_bin =
                        u * slot_spec.noise_per_bin + one_minus * ema_spec.noise_per_bin;
                }
            }
        }
        let b90_ladder = [3.0_f32, 8.0, 15.0];
        let fading_models = [FadingModel::Gaussian, FadingModel::Lorentzian];
        if q3.is_some() && self.q3_avg.is_none() {
            self.q3_avg = Some(super::q3::AveragedSpectra::new());
        }

        // `q65_decode.f90` `decode`, in its order (the line numbers are v3.3.0-beta13's):
        //   iavg=0 (471-516): q3 and `q65_dec_q012` + `q65_loops` at `nfqso` on this period's `s1`;
        //   iavg=1 (520-533): q3 on the averaged `s1a`, from the second period on, if nothing decoded yet;
        //   iavg=2 (545-562): `q65_ccf_22` + `q65_dec_q012` on `s1a` (no loops at `nfqso`), if still nothing;
        //   the candidate loop (621-734) on the candidates of the last `q65_dec0` call, skipping each decoded band.
        let gate = crate::engine::pipeline::BudgetGate::new(None);
        let mut found: Vec<Q65Result> = Vec::new();
        let push = |found: &mut Vec<Q65Result>, d: Q65Result| {
            if !found.iter().any(|f| f.message == d.message) {
                found.push(d);
            }
        };
        let scan = |scan_opts: &super::dec0::ScanOptions<'_>,
                    avg: Option<&super::symspec::S1>,
                    gate,
                    passes: Q65Passes<'_>| {
            decode_scan_inner::<P>(
                audio,
                sample_rate,
                nominal_start_sample,
                params,
                opts.depth,
                scan_opts,
                passes,
                None,
                None,
                ctx,
                gate,
                avg,
            )
        };
        if q3.is_some() && self.q3_avg.is_none() {
            self.q3_avg = Some(super::q3::AveragedSpectra::new());
        }
        // iavg=0: this period alone.
        if let (Some(codewords), Some(q3p)) = (ap_codewords, q3)
            && let Some(d) = super::q3::decode_q3_for::<P>(audio, sample_rate, q3p, codewords, ctx)
        {
            push(&mut found, d);
        }
        if found.is_empty() {
            let o = super::dec0::ScanOptions {
                skip_candidates: true,
                ..opts.scan
            };
            for d in scan(&o, None, &gate, opts.passes) {
                push(&mut found, d);
            }
        }
        // iavg=1 and iavg=2: the average, once there is one (`navg >= 2`).
        let mut averaged_sync = false;
        if found.is_empty() && i >= 1 {
            if let (Some(codewords), Some(q3p), Some(avg)) =
                (ap_codewords, q3, self.q3_avg.as_mut())
            {
                avg.push::<P>(audio, sample_rate, q3p.slot_start);
                if let Some(d) =
                    super::q3::decode_q3_averaged::<P>(avg, audio, sample_rate, q3p, codewords, ctx)
                {
                    push(&mut found, d);
                }
            }
            if found.is_empty() {
                averaged_sync = true;
                let o = super::dec0::ScanOptions {
                    skip_rx_loops: true,
                    skip_candidates: true,
                    ..opts.scan
                };
                let passes = Q65Passes {
                    q012: opts.passes.q012_averaged,
                    ..opts.passes
                };
                for d in scan(&o, self.s1a.as_ref(), &gate, passes) {
                    push(&mut found, d);
                }
            }
        } else if let (Some(q3p), Some(avg)) = (q3, self.q3_avg.as_mut()) {
            // keep the averaged spectra current
            avg.push::<P>(audio, sample_rate, q3p.slot_start);
        }
        // The candidate loop: the candidates of `s1a` when `iavg=2` ran, else of this period's `s1`.
        let freqs: Vec<f32> = found.iter().map(|d| d.freq_hz).collect();
        let o = super::dec0::ScanOptions {
            skip_rx_stage: true,
            decoded_freqs: &freqs,
            ..opts.scan
        };
        for d in scan(
            &o,
            if averaged_sync {
                self.s1a.as_ref()
            } else {
                None
            },
            &gate,
            opts.passes,
        ) {
            push(&mut found, d);
        }
        self.last_candidates = gate.candidates();
        self.history.push(audio.to_vec());
        if !found.is_empty() || !legacy {
            return found;
        }

        let mut slot_decode: Option<Q65Result> = None;
        let Some(ema_spec) = self.ema_spec.as_ref() else {
            return Vec::new();
        };
        let candidates =
            coarse_search_on_spec_for::<P>(ema_spec, sample_rate, nominal_start_sample, params);
        let history_refs: Vec<&[f32]> = self.history.iter().map(Vec::as_slice).collect();
        let history = history_refs.as_slice();

        'candidate_loop: for cand in candidates {
            // Narrow energies feed both Stage B and Stage C-plain below
            // — extraction depends only on `(history, cand.start_sample,
            // cand.freq_hz)`, never on `ap_codewords`/the BP metric used,
            // so it's shared instead of each stage extracting
            // independently (was 2 redundant extractions per candidate
            // that reached Stage C-plain, mirroring the wide/fading-path
            // fix directly below). Lazy (`Option<Option<Vec<f32>>>` via
            // `get_or_insert_with`), not eager: Stage B is skipped
            // entirely when `ap_codewords` is `None`, and Stage C-plain
            // is never reached when Stage B or Stage C-fading already
            // succeeded — an eager extraction here would pay for work
            // neither stage ends up needing in either of those common
            // cases (caught by a same-session A/B measurement showing a
            // small but consistent regression vs. computing it eagerly).
            // Outer `Option` tracks "extracted yet?", inner tracks
            // "did extraction succeed?" — plain lazy-init, no closure
            // (a closure returning a borrow of its own captured state,
            // called from two different points in this loop body, runs
            // into exactly the streaming-iterator borrow-checker
            // friction Rust is known for; inlining the two call sites
            // is simpler than working around it).
            let mut energies_narrow: Option<Option<Vec<f32>>> = None;

            // Stage B — AP-list decode on averaged narrow energies.
            if let Some(codewords) = ap_codewords.filter(|_| opts.averaged_ap_list)
                && let Some(energies) = energies_narrow
                    .get_or_insert_with(|| {
                        averaged_data_energies::<P>(
                            history,
                            sample_rate,
                            cand.start_sample,
                            cand.freq_hz,
                        )
                    })
                    .as_deref()
                && let Some(d) = decode_averaged_ap_list_for::<P>(
                    energies,
                    history,
                    sample_rate,
                    cand.start_sample,
                    cand.freq_hz,
                    codewords,
                    ctx,
                )
            {
                slot_decode = Some(d);
                break 'candidate_loop;
            }

            // Stage C-fading — fast-fading metric BP, b90 × model sweep.
            // Extraction (FFT + slot-averaging) depends only on
            // `(history, cand.start_sample, cand.freq_hz)`, not on
            // `b90`/`model` — computed once here and reused across all
            // 6 sweep combinations (was 6 redundant extractions).
            // `codec`/`intrinsics` are allocated fresh inside
            // `decode_fading_with_energies` on every one of the 6 sweep
            // calls below — see that function's doc comment for why
            // this is deliberate, not an oversight.
            if opts.averaging_ladder
                && let Some(energies) = averaged_data_energies_wide::<P>(
                    history,
                    sample_rate,
                    cand.start_sample,
                    cand.freq_hz,
                )
            {
                for &b90 in &b90_ladder {
                    for &model in &fading_models {
                        if let Some(d) = decode_fading_with_energies::<P>(
                            &energies,
                            history,
                            sample_rate,
                            cand.start_sample,
                            cand.freq_hz,
                            b90,
                            model,
                            ctx,
                        ) {
                            slot_decode = Some(d);
                            break 'candidate_loop;
                        }
                    }
                }
            }

            // Stage C-plain — Bessel-metric BP fallback. Reuses Stage
            // B's extraction if it already ran (`ap_codewords: Some`),
            // or computes it fresh here on first use otherwise (never
            // computed at all if Stage B or Stage C-fading already
            // succeeded above, since this line is then unreached).
            if opts.averaging_ladder
                && let Some(energies) = energies_narrow
                    .get_or_insert_with(|| {
                        averaged_data_energies::<P>(
                            history,
                            sample_rate,
                            cand.start_sample,
                            cand.freq_hz,
                        )
                    })
                    .as_deref()
                && let Some(d) = decode_averaged_plain_for::<P>(
                    energies,
                    history,
                    sample_rate,
                    cand.freq_hz,
                    cand.start_sample,
                    ctx,
                )
            {
                slot_decode = Some(d);
                break 'candidate_loop;
            }
        }

        slot_decode.into_iter().collect()
    }
}

/// Multi-period averaging Q65 decode for sub-mode `P`. Mirrors WSJT-X's
/// `iavg=1`/`iavg=2` averaged-decode path from
/// [`q65_decode.f90`](https://sourceforge.net/p/wsjt/wsjtx/ci/main/tree/lib/q65_decode.f90)
/// — the strategy that lets ionoscatter and weak EME signals decode
/// when single-period BP/fading cannot.
///
/// The function processes the slots in order, maintaining an
/// **exponential moving average** of the per-slot spectrogram with
/// time constant `min(navg, 4)` (`u = 1.0 / min(i+1, 4)`, matching the
/// `lib/qra/q65/q65.f90:669-674` accumulator). At each slot the
/// running-average spectrogram drives a coarse sync search, and for
/// every surviving candidate a 3-stage decode ladder is tried
/// against energies averaged across all slots seen so far:
///
/// 1. **AP-list** — when `ap_codewords.is_some()`. Mirrors `iavg=1`'s
///    q3 path. Cheap relative to the rest, included when caller has a
///    plausible call/grid pair (see [`super::ap_list::standard_qso_codewords`]).
/// 2. **Fast-fading metric BP** — sweeps `b90·Ts ∈ {3, 8, 15}` ×
///    `{Gaussian, Lorentzian}`. Covers the realistic ionoscatter +
///    EME spread regimes.
/// 3. **Plain Bessel BP** — last-resort AWGN-only fallback.
///
/// Returns at most one decode per slot (the first one that succeeds
/// at any stage), deduped by `(message, ±4 Hz freq)` so a stable QSO
/// call only counts once. Single-period decodes are *not* re-run
/// inside this function — callers who want them should call
/// [`decode_scan_with_passes_for`] / [`decode_scan_fading_for`] separately.
///
/// Empty `audio_slots` returns an empty Vec.
#[allow(clippy::too_many_arguments)]
pub(crate) fn decode_multi_period_for<P: ModulationParams + FrameLayout>(
    audio_slots: &[&[f32]],
    sample_rate: u32,
    nominal_start_sample: usize,
    params: &super::search::SearchParams,
    ap_codewords: Option<&[[i32; 63]]>,
    q3: Option<super::q3::Q3Params>,
    opts: &AvgOptions<'_>,
    on_result: Option<&(dyn Fn(&Q65Result) + Sync)>,
    ctx: &DecodeContext,
) -> Vec<Q65Result> {
    let mut output: Vec<Q65Result> = Vec::new();
    let mut mp = MultiPeriod::default();
    for &audio in audio_slots {
        let step = mp.step::<P>(
            audio,
            sample_rate,
            nominal_start_sample,
            params,
            ap_codewords,
            q3,
            opts,
            ctx,
        );
        if mp.s1a.is_none() {
            // The first period has no usable spectrogram: nothing to average.
            break;
        }
        for d in step {
            let dup = output
                .iter()
                .any(|prev| prev.message == d.message && (prev.freq_hz - d.freq_hz).abs() <= 4.0);
            if !dup {
                if let Some(cb) = on_result {
                    cb(&d);
                }
                output.push(d);
            }
        }
    }
    output
}

#[cfg(test)]
mod tests {
    use super::super::decode_request::DecodeRequest;
    use super::super::tx::synthesize_standard;
    use super::*;

    /// Pseudo-random audio long enough for a Q65-30A frame (fixed LCG, f32 in [-1, 1)).
    fn noise_audio(n: usize, seed: u32) -> Vec<f32> {
        let mut x = seed;
        (0..n)
            .map(|_| {
                x = x.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                (x >> 8) as f32 / (1u32 << 23) as f32 - 1.0
            })
            .collect()
    }

    /// The rows as the two loops this one replaced made them (written out here, apart from `for_each_data_row`): a plain
    /// `fft.real` per data symbol, or the chirped mix, the 22 sync positions skipped.
    fn reference_rows(
        audio: &[f32],
        sample_rate: u32,
        start: usize,
        nsps: usize,
        row_len: usize,
        bin0: usize,
        chirp: Option<Chirp>,
    ) -> Vec<f32> {
        let mut fft = SymbolFft::new(nsps);
        let mut out = vec![0.0_f32; row_len * 63];
        let mut k = 0;
        for sym in 0..85usize {
            if Q65_SYNC_POSITIONS.contains(&(sym as u32)) {
                continue;
            }
            let n0 = start + sym * nsps;
            let buf = match chirp {
                None => fft.real(audio, n0),
                Some(c) => fft.with_input(|b| {
                    let w = core::f32::consts::TAU / sample_rate as f32;
                    let mut phi = 0.0f32;
                    for (i, slot) in b.iter_mut().enumerate() {
                        let n = n0 + i;
                        let (sn, cs) = phi.sin_cos();
                        *slot = Complex32::new(audio[n] * cs, -audio[n] * sn);
                        phi = (phi + w * c.hz * (n as f32 - c.centre) / c.len)
                            % core::f32::consts::TAU;
                    }
                }),
            };
            for i in 0..row_len {
                out[row_len * k + i] = buf[bin0 + i].norm_sqr();
            }
            k += 1;
        }
        out
    }

    /// `q65_loops`' odd `ndf` cells are half a bin off the FFT grid (#817): the mix puts such a tone on one bin.
    #[test]
    fn a_half_bin_offset_is_mixed_out() {
        let (sample_rate, nsps, start) = (12_000u32, 3_600usize, 0usize);
        let df = sample_rate as f32 / nsps as f32;
        let f = 100.5 * df;
        let audio: Vec<f32> = (0..85 * nsps)
            .map(|n| (core::f32::consts::TAU * f * n as f32 / sample_rate as f32).cos())
            .collect();
        let mix = mix_to_bin(None, f, df);
        assert!((mix.expect("off the grid").offset_hz.abs() - 0.5 * df).abs() < 1e-3);
        assert!(mix_to_bin(None, 100.0 * df, df).is_none());
        let bin = (f / df).round() as usize;
        let rows =
            |m| data_symbol_rows_chirped(&audio, sample_rate, start, nsps, 3, |i| bin - 1 + i, m);
        let (off, on) = (rows(None), rows(mix));
        // unmixed, the tone is split between two bins; mixed, its neighbours are empty
        assert!(off[1].max(off[0]) < 1.5 * off[1].min(off[0]).max(off[2]));
        assert!(on[1] > 1e3 * on[0] && on[1] > 1e3 * on[2]);
    }

    /// `for_each_data_row` gives the rows the old loops gave, to the bit, with and without a drift; the sink sees the 63
    /// rows in codeword order, each `row_len` long, and what it copies is what the collected form returns.
    #[test]
    fn the_row_callback_is_the_row_loop() {
        let (sample_rate, nsps, row_len, bin0, start) =
            (12_000u32, 3_600usize, 192usize, 40usize, 500usize);
        let audio = noise_audio(start + 85 * nsps + 10, 11);
        let chirps = [
            None,
            Some(Chirp {
                hz: 1.5,
                centre: audio.len() as f32 / 2.0,
                len: audio.len() as f32,
                offset_hz: 0.0,
            }),
        ];
        for chirp in chirps {
            let want = reference_rows(&audio, sample_rate, start, nsps, row_len, bin0, chirp);
            let mut seen = Vec::new();
            let mut calls = 0usize;
            for_each_data_row(
                &mut audio.as_slice(),
                sample_rate,
                start,
                nsps,
                row_len,
                |i| bin0 + i,
                chirp,
                |row| {
                    assert_eq!(row.len(), row_len);
                    calls += 1;
                    seen.extend_from_slice(row);
                },
            );
            assert_eq!(calls, 63);
            assert_eq!(seen.len(), want.len());
            assert!(
                seen.iter()
                    .zip(&want)
                    .all(|(a, b)| a.to_bits() == b.to_bits()),
                "chirp {chirp:?}: rows differ from the loop they replaced"
            );
            let collected = data_symbol_rows_chirped(
                &audio,
                sample_rate,
                start,
                nsps,
                row_len,
                |i| bin0 + i,
                chirp,
            );
            assert!(
                collected
                    .iter()
                    .zip(&want)
                    .all(|(a, b)| a.to_bits() == b.to_bits())
            );
        }
    }

    #[test]
    fn es_no_metric_is_q65_inits() {
        // `1.0f*nm*R*EbNoMetric` with R = 13/63 (`_q65_get_code_rate` of a
        // CRCPUNCTURED2 (15,65) code) and EbNoMetric = 10^(2.8/10).
        let want = 6.0 * (13.0 / 63.0) * 10f32.powf(0.28);
        assert!((default_es_no_metric() - want).abs() < 1e-6);
    }

    #[test]
    fn aligned_decode_recovers_clean_message() {
        let freq = 1500.0;
        let audio =
            synthesize_standard("CQ", "K1ABC", "FN42", 12_000, freq, 0.3).expect("pack + synth");
        let result = DecodeRequest::<Q65a30>::sniper(&audio, 12_000, 0, freq)
            .decode()
            .expect("clean aligned decode must succeed");
        assert_eq!(result.message, "CQ K1ABC FN42");
        assert_eq!(result.start_sample, 0);
        assert!((result.freq_hz - freq).abs() < 0.001);
    }

    #[test]
    fn scan_recovers_clean_message_without_alignment_hint() {
        let freq = 1500.0;
        let sig =
            synthesize_standard("CQ", "JA1ABC", "PM95", 12_000, freq, 0.3).expect("pack + synth");
        // The frame starts 137 samples after the nominal start, off the `nsps / 8` grid `q65_ccf_22` syncs on, in
        // light noise: the scan must find it from the sync alone (a noise-free frame on the grid decodes by luck of
        // the alignment, and one 150 samples off it does not at the default depth).
        let noise = noise_audio(sig.len() + 6_000, 11);
        let mut audio: Vec<f32> = noise.iter().map(|x| 0.02 * x).collect();
        for (a, s) in audio[137..].iter_mut().zip(&sig) {
            *a += s;
        }
        let decodes = DecodeRequest::<Q65a30>::new(
            &audio,
            12_000,
            0,
            super::super::search::default_search_params(),
        )
        .decode();
        assert!(!decodes.is_empty(), "scan must find the signal");
        assert_eq!(decodes[0].message, "CQ JA1ABC PM95");
    }

    #[test]
    fn scan_with_no_signal_returns_empty() {
        // Pure silence (well, low noise) must not produce false decodes.
        let audio = vec![0.0_f32; 12_000 * 30];
        let decodes = DecodeRequest::<Q65a30>::new(
            &audio,
            12_000,
            0,
            super::super::search::default_search_params(),
        )
        .decode();
        assert!(
            decodes.is_empty(),
            "got false decodes from silence: {decodes:#?}"
        );
    }

    /// `.hash_table(..)` — proves it actually reaches
    /// `Q65Message.unpack`'s hash-table-aware dispatch, not just that
    /// it compiles. Same differential-test shape used for MSK144's
    /// `decode_slot_with_hash_table` and, earlier the same day, for
    /// `DecodeRequest::fft_cache`: a same-audio round-trip can't
    /// distinguish "resolved" from "left unresolved" when there's
    /// nothing to resolve, so this pins a message with a genuinely
    /// hashed callsign and checks both the without- and with-table
    /// outcomes.
    #[test]
    fn sniper_hash_table_resolves_hashed_callsign() {
        use super::super::tx::encode_channel_symbols;
        use crate::msg::hash_table::CallsignHashTable;
        use crate::msg::wsjt77::pack77_type4;
        use alloc::sync::Arc;

        // Type 4: non-standard call "JL1NIE/1" + hashed standard call
        // "JA1ABC" — same recipe as msg::wsjt77's own
        // `type4_hash_register_then_resolve` and MSK144's
        // `decode_slot_with_hash_table_resolves_hashed_callsign`.
        let bits77 = pack77_type4("JL1NIE/1", "JA1ABC", "", false).expect("pack77_type4 failed");
        let tones = encode_channel_symbols(&bits77);
        let freq = 1500.0;
        let audio = crate::engine::tx::synthesize::<Q65a30>(&tones, 12_000, freq, 0.3);

        // Without a hash table: unresolved placeholder.
        let no_ht = DecodeRequest::<Q65a30>::sniper(&audio, 12_000, 0, freq)
            .decode()
            .expect("clean aligned decode must succeed");
        assert!(
            no_ht.message.contains("JL1NIE/1") && no_ht.message.contains("<...>"),
            "expected an unresolved '<...>' decode without a hash table: {no_ht:?}"
        );

        // With a hash table pre-seeded with the standard call: resolved.
        let mut ht = CallsignHashTable::new();
        ht.insert("JA1ABC");
        let with_ht = DecodeRequest::<Q65a30>::sniper(&audio, 12_000, 0, freq)
            .hash_table(Arc::new(ht))
            .decode()
            .expect("clean aligned decode must succeed");
        assert!(
            with_ht.message.contains("JL1NIE/1") && with_ht.message.contains("<JA1ABC>"),
            "expected the hashed callsign to resolve via the supplied table: {with_ht:?}"
        );
    }

    /// beta13's trial lists: `ibwa` per sub-mode, and the width a trial names (`q65_likelihood_width`).
    #[test]
    fn the_trial_widths_follow_beta13() {
        assert_eq!(
            (0..=4).map(ibwa_for_submode).collect::<Vec<_>>(),
            [1, 3, 8, 1, 1]
        );
        for ibw in 1..=15 {
            assert_eq!(likelihood_width(0, ibw), 1.72_f32.powi(ibw));
            assert_eq!(likelihood_width(2, ibw), 1.72_f32.powi(ibw));
        }
        let wide = [1, 3, 5, 6, 7, 8, 10, 11, 12];
        for sub in [3u8, 4, 5] {
            for (k, &e) in wide.iter().enumerate() {
                assert_eq!(likelihood_width(sub, k as i32 + 1), 1.72_f32.powi(e));
            }
        }
        // Deep's widest sweep, D/E: `ibwa = 1`, `ibwb = 7 + 2`
        assert_eq!((ibwa_for_submode(3) + 6).min(15) + 2, 9);
    }

    /// beta14 `q65_max_submode(period)`: 3 (D) at 15 s, 4 (E) at 30 s, 5 (F) at 60, 120 and 300 s. Upstream refuses a sub-mode past it
    /// at run time; here the ten sub-mode types are the only ones that exist, and each is inside the limit.
    #[test]
    fn every_q65_sub_mode_is_inside_upstreams_period_limit() {
        use crate::engine::FrameLayout;
        fn check<P: ModulationParams + FrameLayout>() {
            let limit = match P::T_SLOT_S as u32 {
                15 => 3,
                30 => 4,
                60 | 120 | 300 => 5,
                p => panic!("period {p}"),
            };
            assert!(submode_index_from_params::<P>() <= limit);
        }
        check::<crate::q65::Q65a15>();
        check::<crate::q65::Q65a30>();
        check::<crate::q65::Q65a60>();
        check::<crate::q65::Q65b60>();
        check::<crate::q65::Q65c60>();
        check::<crate::q65::Q65d60>();
        check::<crate::q65::Q65e60>();
        check::<crate::q65::Q65d120>();
        check::<crate::q65::Q65e120>();
        check::<crate::q65::Q65a300>();
    }

    /// beta14 `q65_last_primary_trial`: only the blind pass of D and E runs all nine trials.
    #[test]
    fn the_blind_pass_of_d_and_e_runs_every_wide_trial() {
        for sub in 0..=5u8 {
            let ibwb = (ibwa_for_submode(sub) + 6).min(15);
            let want_blind = if sub == 3 || sub == 4 { 9 } else { ibwb };
            assert_eq!(
                last_primary_trial(sub, true, ibwb),
                want_blind,
                "submode {sub}"
            );
            assert_eq!(
                last_primary_trial(sub, false, ibwb),
                ibwb,
                "AP pass, submode {sub}"
            );
        }
    }

    /// A carrier within `Q65_GUARD_BINS` bins of DC has a window that starts below bin 0: those bins are `lead`.
    #[test]
    fn a_window_below_dc_is_padded_not_refused() {
        let at = |hz: f32| wide_layout::<Q65a30>(12_000, hz, 12_000 * 30, 0).expect("fits");
        let low = at(400.0); // bin 120: central bin of tone 0 is 121, 128 - 121 = 7 below
        assert_eq!((low.lead, low.wide_start), (7, 0));
        let high = at(2000.0);
        assert_eq!(high.lead, 0);
        assert_eq!(low.bins_per_symbol, high.bins_per_symbol);
        assert_eq!(high.bins_per_symbol, 64 + 2 * Q65_GUARD_BINS);
    }

    /// The bins below FFT bin 0 are zero, and the rest is the narrow-window rows' bins as they are.
    #[test]
    fn the_bins_below_dc_are_zero() {
        let audio = synthesize_standard("CQ", "K1ABC", "FN42", 12_000, 400.0, 0.3).expect("synth");
        let mut slot = vec![0.0_f32; 12_000];
        slot.extend_from_slice(&audio);
        slot.resize(12_000 * 30, 0.0);
        let lay = wide_layout::<Q65a30>(12_000, 400.0, slot.len(), 12_000).expect("fits");
        assert_eq!(lay.lead, 7);
        let mut windows = slot.as_slice();
        let wide = collect_wide_rows(&mut windows, 12_000, 12_000, &lay, None);
        assert_eq!(wide.len(), 63 * lay.bins_per_symbol);
        for row in wide.chunks_exact(lay.bins_per_symbol) {
            assert!(row[..lay.lead].iter().all(|&v| v == 0.0));
            assert!(row[lay.lead..].iter().all(|&v| v >= 0.0));
            assert!(row[lay.lead..].iter().any(|&v| v > 0.0));
        }
    }

    /// A spread that is not finite and positive is `Q65_DECODE_INVPARAMS` upstream: nothing decodes, and nothing panics
    /// (the C ABI hands a caller's `fading_b90_ts` straight to this).
    #[test]
    fn a_bad_spread_decodes_nothing_and_does_not_panic() {
        let audio = synthesize_standard("CQ", "K1ABC", "FN42", 12_000, 1500.0, 0.3).expect("synth");
        let mut slot = vec![0.0_f32; 12_000];
        slot.extend_from_slice(&audio);
        slot.resize(12_000 * 30, 0.0);
        let ctx = DecodeContext::default();
        for b90_ts in [0.0, -1.0, f32::NAN, f32::INFINITY, 1.0e30] {
            let r = decode_at_fading_for::<Q65a30>(
                &slot,
                12_000,
                12_000,
                1500.0,
                b90_ts,
                FadingModel::Lorentzian,
                None,
                &ctx,
            );
            // 1e30 is finite and positive: the window clamps to the guard band and the decode runs
            assert!(r.is_none() || b90_ts == 1.0e30, "b90_ts {b90_ts}");
        }
    }
}
