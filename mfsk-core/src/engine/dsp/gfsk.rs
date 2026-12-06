//! Gaussian Frequency-Shift-Keying (GFSK) waveform synthesis.
//!
//! Protocol-agnostic: given an FSK tone sequence, produces phase-continuous
//! PCM with Gaussian-shaped frequency transitions. FT8, FT4 and FST4 share
//! the pulse and differ in samples-per-symbol, BT product, modulation index
//! (`hmod`) and framing: FT8's form (`gen_ft8wave.f90`: first and last symbol
//! extended, an `nsps/8` ramp), FT4's (`gen_ft4wave.f90`: a ramp symbol each
//! side, a whole-symbol ramp; [`synth_f32_lead_tail_into`]) and FST4's
//! (`gen_fst4wave.f90`: no extension, a half-symbol ramp; [`synth_f32_fst4_into`]).
//! Tone *spacing* is implicitly `sample_rate · hmod / samples_per_symbol`.
//!
//! The pulse is WSJT-X v3.3.0-beta6's polynomial form (`waveform_kernels.f90`,
//! `gfsk_pulse.f90`'s `erf` replaced by degree-7 tail polynomials), and the
//! phase runs in a `u64` turn accumulator (`engine/dsp/nco.rs`; no `f64` per sample).

use alloc::vec;
use alloc::vec::Vec;
use core::f32::consts::PI;

use super::nco::Nco;
#[cfg(not(feature = "std"))]
#[allow(unused_imports)]
// needed with no std in the graph; a dep linking std (the dev-only rustfft) makes f32's own methods shadow it
use num_traits::Float;

/// Runtime parameters of a GFSK waveform generator.
#[derive(Clone, Copy, Debug)]
pub struct GfskCfg {
    /// PCM sample rate in Hz (12 000 for WSJT).
    pub sample_rate: f32,
    /// Samples per modulation symbol (FT8 = 1920, FT4 = 576, …).
    pub samples_per_symbol: usize,
    /// Bandwidth-time product. FT8/FT4 use 2.0 (fairly wide Gaussian);
    /// FST4 uses 1.0.
    pub bt: f32,
    /// Modulation index. 1.0 for FT8 (orthogonal tones at `1/T` spacing).
    pub hmod: f32,
    /// Cosine ramp length at start/end of the waveform, in samples.
    /// `0` disables ramping. FT8 uses `samples_per_symbol / 8`.
    pub ramp_samples: usize,
}

/// Gaussian pulse matching WSJT-X `gfsk_pulse` (3-symbol wide).
///
/// For `bt` of 1 or 2 (every GFSK mode here) the pulse is built from the polynomial tail of the Gaussian
/// that WSJT-X v3.3.0-beta6 uses in `lib/waveform_kernels.f90`: no `exp`, no division, one degree-7
/// polynomial per tail. Other `bt` take the `erf` form, which is also the reference the polynomial is
/// tested against.
#[inline]
pub(crate) fn gfsk_pulse(bt: f32, t: f32) -> f32 {
    if bt == 2.0 || bt == 1.0 {
        let a = t.abs();
        // pulse = 1 - H(1/2 + |t|) - H(1/2 - |t|) for |t| <= 1/2, H(|t| - 1/2) - H(|t| + 1/2) beyond,
        // with H(s) = erfc(c * bt * s) / 2 (the same pulse as the erf form below).
        return if a <= 0.5 {
            1.0 - gauss_tail(0.5 + a, bt) - gauss_tail(0.5 - a, bt)
        } else {
            gauss_tail(a - 0.5, bt) - gauss_tail(a + 0.5, bt)
        };
    }
    gfsk_pulse_erf(bt, t)
}

/// The `erf` form of [`gfsk_pulse`], for any `bt`.
fn gfsk_pulse_erf(bt: f32, t: f32) -> f32 {
    let c = PI * (2.0_f32 / 2.0_f32.ln()).sqrt();
    0.5 * (erf(c * bt * (t + 0.5)) - erf(c * bt * (t - 0.5)))
}

/// `H(s) = erfc(2 pi sqrt(2 / ln 2) * (bt / 2) * s) / 2` for `s >= 0`, from `waveform_kernels.f90`'s
/// `gaussian_tail_coefficients`: degree-7 near-minimax fits over six equal regions of the `bt = 2`
/// argument `[0, 0.4]`; beyond that the tail is below 8e-10 and is dropped. `bt = 1` is the same
/// function at half the argument.
#[inline]
fn gauss_tail(s: f32, bt: f32) -> f32 {
    let x = s * (bt * 0.5);
    if x >= 0.4 {
        return 0.0;
    }
    let scaled = x * 15.0;
    let region = (scaled as usize).min(5);
    let u = scaled - region as f32;
    let c = &GAUSS_TAIL[region];
    let p = c[0]
        + u * (c[1] + u * (c[2] + u * (c[3] + u * (c[4] + u * (c[5] + u * (c[6] + u * c[7]))))));
    p.max(0.0)
}

/// `waveform_kernels.f90` `gaussian_tail_coefficients(0:7,0:5)` (WSJT-X v3.3.0-beta6), region by region.
// Verbatim from the Fortran (10 digits); the f32 rounding is the same.
#[allow(clippy::excessive_precision)]
const GAUSS_TAIL: [[f32; 8]; 6] = [
    [
        5.0000001060e-01,
        -4.0143699492e-01,
        2.7879711670e-05,
        6.7525139834e-02,
        8.4390282254e-04,
        -1.2019631203e-02,
        1.8832168991e-03,
        3.2416026847e-04,
    ],
    [
        1.5714766810e-01,
        -2.4196063061e-01,
        1.2248410863e-01,
        -4.0768555284e-04,
        -2.0931988665e-02,
        4.9998295295e-03,
        1.3055976697e-03,
        -5.5327145377e-04,
    ],
    [
        2.2083633794e-02,
        -5.2982998986e-02,
        5.3648991606e-02,
        -2.7283679391e-02,
        4.7874692750e-03,
        2.1822789881e-03,
        -1.4261730032e-03,
        2.5957854055e-04,
    ],
    [
        1.2691003031e-03,
        -4.2149261689e-03,
        6.4025699484e-03,
        -5.7789798419e-03,
        3.3382097089e-03,
        -1.2173568110e-03,
        2.5020123015e-04,
        -2.0330375958e-05,
    ],
    [
        2.8487585466e-05,
        -1.2180120633e-04,
        2.4641871082e-04,
        -3.1031749180e-04,
        2.6601979334e-04,
        -1.5570536506e-04,
        5.6917427841e-05,
        -9.7759014033e-06,
    ],
    [
        2.4364111365e-07,
        -1.2782691538e-06,
        3.2216653813e-06,
        -5.1118894247e-06,
        5.5147612333e-06,
        -3.9805748439e-06,
        1.7311866883e-06,
        -3.3974367042e-07,
    ],
];

/// The 3-symbol frequency-pulse table every GFSK form builds: `pulse[i]` at `t = (i + 1 - 1.5 nsps) / nsps`
/// (`do i=1,3*nsps; tt=(i-1.5*nsps)/real(nsps)`, #482). The pulse is even, so the second half is the first
/// one mirrored: half the evaluations.
pub(crate) fn pulse_table(bt: f32, nsps: usize) -> Vec<f32> {
    let n = 3 * nsps;
    let mut table = vec![0.0f32; n];
    for k in 1..=n {
        let m = n - k;
        table[k - 1] = if m >= 1 && m < k {
            table[m - 1]
        } else {
            gfsk_pulse(bt, (k as f32 - 1.5 * nsps as f32) / nsps as f32)
        };
    }
    table
}

/// Approximate erf(x) — Abramowitz & Stegun 7.1.26, accurate to ~1e-5.
#[inline]
fn erf(x: f32) -> f32 {
    let sign = if x >= 0.0 { 1.0 } else { -1.0 };
    let x = x.abs();
    let t = 1.0 / (1.0 + 0.3275911 * x);
    let poly = t
        * (0.254_829_6
            + t * (-0.284_496_72 + t * (1.421_413_8 + t * (-1.453_152_1 + t * 1.061_405_4))));
    sign * (1.0 - poly * (-x * x).exp())
}

/// Output sample count for [`synth_f32`] / [`synth_f32_into`] given a
/// tone-sequence length and the per-symbol sample count.
#[inline]
pub const fn synth_output_len(nsym: usize, samples_per_symbol: usize) -> usize {
    nsym * samples_per_symbol
}

/// How often the streaming synthesiser renormalises its phasor — the
/// same period [`super::ddc`]'s mixer uses, for the same reason.
const STREAM_RENORM_PERIOD: u32 = 4096;

/// Samples per block of [`synth_complex_f32_into`]'s phasor recurrence: the phase is taken afresh
/// from an `f64` sum at the start of each, so an error cannot grow past one block's worth (256
/// rotations of about 6e-8 each, 1.7e-5 at the worst, measured).
#[cfg(feature = "std")]
const RECURRENCE_BLOCK: usize = 256;

/// The largest modulation increment (radians per sample, either sign) the recurrence's three-term
/// series for `exp(i d)` is used at. One step's error is `d^5 / 120`, 8e-8 at 0.1, below `f32` rounding,
/// but it has the same sign every step and adds up inside a block: against the `f64` waveform the
/// error is 8e-6 at FT8's 0.023 (`dphi_peak * 7`) and 2.1e-5 at 0.1 (measured; a test runs a shape at
/// 0.092). A shape above the bound keeps the `cos`/`sin` loop.
#[cfg(feature = "std")]
const RECURRENCE_MAX_MODULATION: f32 = 0.1;

/// A GMFSK waveform produced in chunks, holding no buffer of its own.
///
/// **Why this exists.** [`synth_f32_into`] builds the whole waveform
/// before returning a sample: a `dphi` array of `(nsym + 2) * nsps`
/// floats, and [`synth_i16_into`] adds a second full-length f32
/// temporary on top. For FT8 that is 622 KB and 607 KB, and on a
/// CoreS3 the pair costs **472 ms** for one 12.64 s frame — measured
/// 2026-09-20. Against WSJT-X's own transmit schedule (audio at
/// `slot end + 0.5 s`, PTT at the boundary, ~100 ms of rig settle)
/// that puts the decoder's deadline *before* the slot it is decoding
/// has ended. There is no schedule that works with the synthesis on
/// the critical path.
///
/// A transmitter streams to a DMA in chunks — `tx::play` already sends
/// 20 ms at a time — so the waveform never has to exist all at once.
/// Per chunk the same work spreads across the 12.64 s of playback: a
/// 3.7 % duty instead of a deadline.
///
/// **Nothing about the waveform changes.** The 3-symbol Gaussian pulse
/// overlap, the dummy ramp-in and ramp-out symbols that WSJT-X's
/// `gen_ft8wave.f90` uses to keep the pulse train continuous at the
/// ends, and the half-cosine envelope over `cfg.ramp_samples` are all
/// reproduced; `stream_matches_the_reference_synthesiser` pins the
/// output against [`synth_f32`] sample for sample. That is the `gen_ft8wave` form: FT4's frame
/// ([`synth_f32_lead_tail_into`]) and FST4's are not streamed, and no embedded transmitter
/// of theirs exists yet.
///
/// **No `sin` per sample.** The phase increment varies, so the fixed
/// step `super::ddc`'s mixer uses does not apply directly — but it
/// splits: a constant carrier rotation, times a *small* modulation
/// rotation. The modulation increment is at most
/// `dphi_peak * (NTONES - 1)` ≈ 0.023 rad for FT8, where a three-term
/// series for `cos`/`sin` is accurate to ~1e-8, so the per-sample cost
/// is two complex multiplies rather than a libm call. The phasor is
/// renormalised on the same schedule the DDC uses, for the same
/// accumulation reason.
pub struct GfskStream {
    nsps: usize,
    nsym: usize,
    nwave: usize,
    ramp: usize,
    dphi_peak: f32,
    /// The 3-symbol Gaussian pulse, `3 * nsps` long. The only
    /// allocation, and it is 23 KB for FT8 against the 1.2 MB the
    /// batch path holds.
    pulse: Vec<f32>,
    tones: Vec<u8>,
    /// `exp(i · 2π f0 / Fs)`, the part of the phase increment that
    /// does not depend on the sample.
    carrier: (f32, f32),
    phasor: (f32, f32),
    k: usize,
    since_renorm: u32,
}

impl core::fmt::Debug for GfskStream {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("GfskStream")
            .field("nsps", &self.nsps)
            .field("nsym", &self.nsym)
            .field("nwave", &self.nwave)
            .field("ramp", &self.ramp)
            .field("k", &self.k)
            .finish_non_exhaustive()
    }
}

impl GfskStream {
    /// Prepare to synthesise `tones` at carrier `f0_hz`.
    ///
    /// # Panics
    ///
    /// Panics if `tones` is empty.
    pub fn new(tones: &[u8], f0_hz: f32, cfg: &GfskCfg) -> Self {
        let nsym = tones.len();
        assert!(nsym > 0, "GfskStream::new: empty tone sequence");
        let nsps = cfg.samples_per_symbol;
        let pulse = pulse_table(cfg.bt, nsps);
        let dphi_carrier = 2.0 * PI * f0_hz / cfg.sample_rate;
        Self {
            nsps,
            nsym,
            nwave: synth_output_len(nsym, nsps),
            ramp: cfg.ramp_samples.min(synth_output_len(nsym, nsps) / 2),
            dphi_peak: 2.0 * PI * cfg.hmod / nsps as f32,
            pulse,
            tones: tones.to_vec(),
            carrier: (dphi_carrier.cos(), dphi_carrier.sin()),
            phasor: (1.0, 0.0),
            k: 0,
            since_renorm: 0,
        }
    }

    /// Samples not yet produced.
    pub fn remaining(&self) -> usize {
        self.nwave - self.k
    }

    /// The modulation part of the phase increment for output sample
    /// `k`, i.e. `dphi[nsps + k]` in [`synth_f32_into`]'s array minus
    /// the carrier term.
    ///
    /// At most three symbols' pulses overlap any sample, so this is
    /// O(1) where the batch path pays a full array. The two dummy
    /// terms are the ramp-in and ramp-out symbols.
    fn modulation(&self, k: usize) -> f32 {
        let nsps = self.nsps;
        let m = nsps + k;
        let mut d = 0.0f32;
        let jhi = m / nsps;
        for j in jhi.saturating_sub(2)..=jhi {
            if j < self.nsym {
                let idx = m - j * nsps;
                if idx < self.pulse.len() {
                    d += self.dphi_peak * self.pulse[idx] * self.tones[j] as f32;
                }
            }
        }
        if m < 2 * nsps {
            d += self.dphi_peak * self.tones[0] as f32 * self.pulse[nsps + m];
        }
        let ofs = self.nsym * nsps;
        if m >= ofs && m - ofs < 2 * nsps {
            d += self.dphi_peak * self.tones[self.nsym - 1] as f32 * self.pulse[m - ofs];
        }
        d
    }

    /// The half-cosine envelope at sample `k`, `1.0` in the middle.
    fn envelope(&self, k: usize) -> f32 {
        if self.ramp == 0 {
            return 1.0;
        }
        let twopi = 2.0 * PI;
        let n = self.ramp as f32;
        if k < self.ramp {
            (1.0 - (twopi * k as f32 / (2.0 * n)).cos()) / 2.0
        } else if k >= self.nwave - self.ramp {
            let i = k - (self.nwave - self.ramp);
            (1.0 + (twopi * i as f32 / (2.0 * n)).cos()) / 2.0
        } else {
            1.0
        }
    }

    #[inline]
    fn advance(&mut self) {
        // `exp(i·d) = exp(i·carrier) · exp(i·mod)`, the second from a
        // three-term series — see the type's doc for why that is
        // enough here and a libm call is not needed.
        let md = self.modulation(self.k);
        let md2 = md * md;
        let mod_rot = (1.0 - 0.5 * md2 + md2 * md2 / 24.0, md - md2 * md / 6.0);
        let (pr, pi) = self.phasor;
        let (cr, ci) = self.carrier;
        let (ar, ai) = (pr * cr - pi * ci, pr * ci + pi * cr);
        self.phasor = (
            ar * mod_rot.0 - ai * mod_rot.1,
            ar * mod_rot.1 + ai * mod_rot.0,
        );
        self.k += 1;
        self.since_renorm += 1;
        if self.since_renorm >= STREAM_RENORM_PERIOD {
            let (r, i) = self.phasor;
            let mag = (r * r + i * i).sqrt();
            if mag > 0.0 {
                self.phasor = (r / mag, i / mag);
            }
            self.since_renorm = 0;
        }
    }

    /// Fill `out` with the next samples, returning how many were
    /// written. Short only at the end of the waveform.
    pub fn fill_f32(&mut self, out: &mut [f32], amplitude: f32) -> usize {
        let n = out.len().min(self.remaining());
        for slot in out.iter_mut().take(n) {
            *slot = amplitude * self.phasor.1 * self.envelope(self.k);
            self.advance();
        }
        n
    }

    /// The phasor `cos + j sin` of the sample about to be produced, the half-cosine envelope applied: the
    /// complex form of what [`Self::fill_f32`] writes (its `sin` part). [`Self::skip`] moves on.
    pub fn peek_complex(&self) -> (f32, f32) {
        let e = self.envelope(self.k);
        (self.phasor.0 * e, self.phasor.1 * e)
    }

    /// Move `n` samples on without producing them (stops at the end of the waveform). A reference at a
    /// lower rate than the stream's (a baseband) reads every fourth sample with `peek_complex` and `skip(4)`.
    pub fn skip(&mut self, n: usize) {
        for _ in 0..n.min(self.remaining()) {
            self.advance();
        }
    }

    /// [`Self::fill_f32`] straight to i16, with no intermediate buffer
    /// — the 607 KB temporary and the 82 ms copy `synth_i16_into`
    /// spends are what this exists to avoid.
    pub fn fill_i16(&mut self, out: &mut [i16], amplitude_i16: i16) -> usize {
        let scale = amplitude_i16 as f32;
        let n = out.len().min(self.remaining());
        for slot in out.iter_mut().take(n) {
            *slot = (scale * self.phasor.1 * self.envelope(self.k)) as i16;
            self.advance();
        }
        n
    }
}

/// Synthesise a PCM waveform from an FSK tone sequence into a caller-
/// provided output buffer. **No allocation** — `out` must already be
/// sized to [`synth_output_len`]`(tones.len(), cfg.samples_per_symbol)`.
/// Two `Vec`s are still allocated internally for the Gaussian pulse
/// table and the per-sample phase-rate buffer; the [`synth_f32`]
/// wrapper additionally allocates the output. Embedded callers driving
/// I2S DMA buffers should prefer this entry point.
///
/// - `tones[j]` is the integer tone index for symbol `j` (0..NTONES).
/// - `f0_hz` is the carrier (tone-0) frequency.
/// - `amplitude` is the peak of the f32 signal written to `out`
///   (typically 1.0).
///
/// Pipeline: build a per-sample phase-rate array `dphi` via a 3-symbol
/// Gaussian pulse shape, add the carrier offset, integrate → phase,
/// take `sin`. Finally, a half-cosine envelope of length
/// `cfg.ramp_samples` smooths both ends.
///
/// # Panics
///
/// Panics if `out.len() != synth_output_len(tones.len(),
/// cfg.samples_per_symbol)` or if `tones` is empty.
pub fn synth_f32_into(out: &mut [f32], tones: &[u8], f0_hz: f32, amplitude: f32, cfg: &GfskCfg) {
    let nsps = cfg.samples_per_symbol;
    let nsym = tones.len();
    assert!(nsym > 0, "synth_f32_into: empty tone sequence");
    let nwave = synth_output_len(nsym, nsps);
    assert_eq!(
        out.len(),
        nwave,
        "synth_f32_into: out.len() must equal synth_output_len()"
    );
    let twopi = 2.0 * PI;
    let tables = shared_tables(cfg, nwave);
    let (pulse, pk) = (&tables.pulse, &tables.pk);
    let dphi_peak = twopi * cfg.hmod / nsps as f32;

    // Phase and carrier in an integer accumulator ([`Nco`]): beta6's `waveform_kernels.f90` sums in f64,
    // which an f32 sum cannot match and an LX7 cannot afford.
    let mut nco = Nco::new(f0_hz, cfg.sample_rate);
    let mut row = vec![0.0f32; nsps];
    for s in 0..nsym {
        let dst = &mut out[s * nsps..(s + 1) * nsps];
        fill_dphi_row(&mut row, tones, s, nsps, dphi_peak, pulse, pk);
        for (o, &d) in dst.iter_mut().zip(&row) {
            *o = amplitude * nco.sin();
            nco.step(d);
        }
    }
    apply_ramps(out, cfg.ramp_samples, twopi);
}

/// [`synth_f32_into`] at unit amplitude, scaled by `scale` and truncated toward zero to 16 bits **as it goes**: the same values as the `f32` waveform then `(x * scale) as i16`
/// (`engine::tx::synthesize_i16_into`), without the `f32` buffer and its second pass over the waveform.
///
/// # Panics
///
/// As [`synth_f32_into`].
pub fn synth_scaled_i16_into(out: &mut [i16], tones: &[u8], f0_hz: f32, scale: f32, cfg: &GfskCfg) {
    let nsps = cfg.samples_per_symbol;
    let nsym = tones.len();
    assert!(nsym > 0, "synth_scaled_i16_into: empty tone sequence");
    let nwave = synth_output_len(nsym, nsps);
    assert_eq!(
        out.len(),
        nwave,
        "synth_scaled_i16_into: out.len() must equal synth_output_len()"
    );
    let twopi = 2.0 * PI;
    let tables = shared_tables(cfg, nwave);
    let (pulse, pk, env_in, env_out) = (&tables.pulse, &tables.pk, &tables.env_in, &tables.env_out);
    let dphi_peak = twopi * cfg.hmod / nsps as f32;
    let nramp = env_in.len();
    let k1 = nwave - nramp;
    let mut nco = Nco::new(f0_hz, cfg.sample_rate);
    let mut row = vec![0.0f32; nsps];
    for s in 0..nsym {
        fill_dphi_row(&mut row, tones, s, nsps, dphi_peak, pulse, pk);
        for (r, &d) in row.iter().enumerate() {
            let k = s * nsps + r;
            let mut v = 1.0f32 * nco.sin();
            nco.step(d);
            if k < nramp {
                v *= env_in[k];
            } else if k >= k1 {
                v *= env_out[k - k1];
            }
            out[k] = (v * scale) as i16;
        }
    }
}

/// [`synth_scaled_i16_into`] as a **stream**: the same 16-bit samples, a chunk at a time, in any chunk sizes, **bit for bit** the batch's. A transmitter needs the first chunk when its audio starts and
/// the rest 20 ms, 40 ms ... later: the waveform of a frame is 12.64 s of audio and costs 50 ms of a Pi Zero 2 W's core, so it can be made while it plays, and what lies between the decision to
/// transmit and the first sample is the 0.14 ms of the encoder and one chunk. Holds the pulse (`3 * nsps` `f32`) and the two ramps, nothing else: 15 KB at 8 kHz, 23 KB at 12 kHz, against the
/// batch's 600 KB. Each sample's phase increment is made when it is needed from the pulse (`dphi_peak * pulse`, the product the batch's `pk` table holds, then the same additions in the same order),
/// so neither that table nor a symbol's row is kept: on a Pico 2 W the stream had taken 36 KB of its 380 KB heap and met the tail's peak there (374 KB, 2026-12-06); 16 KB now.
///
/// ```ignore
/// let mut tx = GfskI16Stream::new(&tones, 1500.0, 20_000.0, &cfg);
/// while tx.remaining() > 0 { let n = tx.fill(&mut chunk); send(&chunk[..n]); }
/// ```
pub struct GfskI16Stream {
    tones: Vec<u8>,
    nsps: usize,
    nwave: usize,
    dphi_peak: f32,
    scale: f32,
    pulse: Vec<f32>,
    env_in: Vec<f32>,
    env_out: Vec<f32>,
    nco: Nco,
    /// the sample to make next
    k: usize,
}

impl GfskI16Stream {
    /// A stream of the frame `tones` at carrier `f0_hz`, scaled by `scale` (the 16-bit peak). The same arguments, and panics, as [`synth_scaled_i16_into`].
    pub fn new(tones: &[u8], f0_hz: f32, scale: f32, cfg: &GfskCfg) -> Self {
        let nsps = cfg.samples_per_symbol;
        let nsym = tones.len();
        assert!(nsym > 0, "GfskI16Stream: empty tone sequence");
        let nwave = synth_output_len(nsym, nsps);
        let (env_in, env_out) = ramps(cfg, nwave);
        Self {
            tones: tones.to_vec(),
            nsps,
            nwave,
            // `build_tables`'s `dphi_peak`, the same operations
            dphi_peak: 2.0 * PI * cfg.hmod / nsps as f32,
            scale,
            pulse: pulse_table(cfg.bt, nsps),
            env_in,
            env_out,
            nco: Nco::new(f0_hz, cfg.sample_rate),
            k: 0,
        }
    }

    /// The samples of the whole frame.
    pub fn len(&self) -> usize {
        self.nwave
    }

    /// No samples in the frame.
    pub fn is_empty(&self) -> bool {
        self.nwave == 0
    }

    /// The samples not made yet.
    pub fn remaining(&self) -> usize {
        self.nwave - self.k
    }

    /// Make the next `out.len()` samples (fewer at the end of the frame): returns how many were written.
    pub fn fill(&mut self, out: &mut [i16]) -> usize {
        let n = out.len().min(self.remaining());
        let nramp = self.env_in.len();
        let k1 = self.nwave - nramp;
        for o in out[..n].iter_mut() {
            let (s, r) = (self.k / self.nsps, self.k % self.nsps);
            let d = dphi_at_from_pulse(&self.tones, s, r, self.nsps, self.dphi_peak, &self.pulse);
            let mut v = 1.0f32 * self.nco.sin();
            self.nco.step(d);
            if self.k < nramp {
                v *= self.env_in[self.k];
            } else if self.k >= k1 {
                v *= self.env_out[self.k - k1];
            }
            *o = (v * self.scale) as i16;
            self.k += 1;
        }
        n
    }
}

/// [`synth_f32_lead_tail_into`]'s frame (FT4: `gen_ft4wave.f90`: a ramp symbol on each side, the first and last tone's pulse not extended) at 16 bits as a stream, [`GfskI16Stream`]'s way: the
/// samples of the batch (the waveform at unit amplitude, times `scale`, truncated toward zero) a chunk at a time, **bit for bit**, in any chunking. Holds the pulse (`3 * nsps` `f32`, made
/// once per configuration and shared) and one symbol's row of phase increments.
pub struct Ft4I16Stream {
    tones: Vec<u8>,
    nsps: usize,
    total: usize,
    scale: f32,
    pk: alloc::sync::Arc<Vec<f32>>,
    /// the whole-symbol ramps (`1 -+ cos(2 pi i / (2 nsps))) / 2`), up and down
    env_in: Vec<f32>,
    env_out: Vec<f32>,
    row: Vec<f32>,
    nco: Nco,
    k: usize,
}

/// `dphi_peak * pulse` for a configuration, made once and shared (23 040 `erf`s at 48 kHz are 2 ms of a Pi Zero 2 W's core). Without `std` it is made each call.
#[cfg(feature = "std")]
fn shared_pk(cfg: &GfskCfg) -> alloc::sync::Arc<Vec<f32>> {
    use alloc::sync::Arc;
    type Key = (u32, usize, u32);
    type Cache = Vec<(Key, Arc<Vec<f32>>)>;
    static CACHE: std::sync::Mutex<Cache> = std::sync::Mutex::new(Vec::new());
    let key = (cfg.bt.to_bits(), cfg.samples_per_symbol, cfg.hmod.to_bits());
    let mut cache = CACHE.lock().unwrap_or_else(|e| e.into_inner());
    if let Some((_, v)) = cache.iter().find(|(k, _)| *k == key) {
        return v.clone();
    }
    let v = Arc::new(build_pk(cfg));
    cache.push((key, v.clone()));
    v
}

#[cfg(not(feature = "std"))]
fn shared_pk(cfg: &GfskCfg) -> alloc::sync::Arc<Vec<f32>> {
    alloc::sync::Arc::new(build_pk(cfg))
}

fn build_pk(cfg: &GfskCfg) -> Vec<f32> {
    let nsps = cfg.samples_per_symbol;
    let dphi_peak = 2.0 * PI * cfg.hmod / nsps as f32;
    pulse_table(cfg.bt, nsps)
        .iter()
        .map(|&p| dphi_peak * p)
        .collect()
}

impl Ft4I16Stream {
    /// A stream of the frame `tones` at carrier `f0_hz`, scaled by `scale`. Panics on an empty `tones`.
    pub fn new(tones: &[u8], f0_hz: f32, scale: f32, cfg: &GfskCfg) -> Self {
        let nsps = cfg.samples_per_symbol;
        let nsym = tones.len();
        assert!(nsym > 0, "Ft4I16Stream: empty tone sequence");
        let twopi = 2.0 * PI;
        let ramp = |sign: f32| -> Vec<f32> {
            (0..nsps)
                .map(|i| {
                    let x = twopi * i as f32 / (2.0 * nsps as f32);
                    (1.0 + sign * x.cos()) / 2.0
                })
                .collect()
        };
        Self {
            tones: tones.to_vec(),
            nsps,
            total: synth_lead_tail_len(nsym, nsps),
            scale,
            pk: shared_pk(cfg),
            env_in: ramp(-1.0),
            env_out: ramp(1.0),
            row: vec![0.0; nsps],
            nco: Nco::new(f0_hz, cfg.sample_rate),
            k: 0,
        }
    }

    /// The samples of the whole frame.
    pub fn len(&self) -> usize {
        self.total
    }

    /// No samples in the frame.
    pub fn is_empty(&self) -> bool {
        self.total == 0
    }

    /// The samples not made yet.
    pub fn remaining(&self) -> usize {
        self.total - self.k
    }

    /// Phase increments of symbol row `s` (`0..nsym + 2`): the tones `s - 2`, `s - 1`, `s` whose pulses cover it, added in symbol order as the batch's array is built.
    fn fill_row(&mut self, s: usize) {
        let (nsps, nsym) = (self.nsps, self.tones.len());
        for (r, d) in self.row.iter_mut().enumerate() {
            let mut v = 0.0f32;
            for back in (0..3).rev() {
                // the pulse of symbol `s - back`, `back` symbols behind: its table index is `back * nsps + r`
                if s >= back && s - back < nsym {
                    v += self.pk[back * nsps + r] * f32::from(self.tones[s - back]);
                }
            }
            *d = v;
        }
    }

    /// Make the next `out.len()` samples (fewer at the end of the frame): returns how many were written.
    pub fn fill(&mut self, out: &mut [i16]) -> usize {
        let n = out.len().min(self.remaining());
        let (nsps, nsym) = (self.nsps, self.tones.len());
        for o in out[..n].iter_mut() {
            let (s, r) = (self.k / nsps, self.k % nsps);
            if r == 0 {
                self.fill_row(s);
            }
            let mut v = 1.0f32 * self.nco.sin();
            self.nco.step(self.row[r]);
            if s == 0 {
                v *= self.env_in[r];
            } else if s == nsym + 1 {
                v *= self.env_out[r];
            }
            *o = (v * self.scale) as i16;
            self.k += 1;
        }
        n
    }
}

/// What a GFSK frame's synthesis builds from the configuration and nothing of the message: the 3-symbol pulse, `dphi_peak * pulse` (the product the per-symbol loop formed each time) and the
/// two ends' half-cosine ramps. 23 040 `erf`s and 1 920 `cos`s at 48 kHz: 2 ms of a Pi Zero 2 W's core, which a transmitter that starts a stream each period would pay each time.
struct SynthTables {
    pulse: Vec<f32>,
    pk: Vec<f32>,
    env_in: Vec<f32>,
    env_out: Vec<f32>,
}

fn build_tables(cfg: &GfskCfg, nwave: usize) -> SynthTables {
    let nsps = cfg.samples_per_symbol;
    let twopi = 2.0 * PI;
    // `do i=1,3*nsps; tt=(i-1.5*nsps)/real(nsps)` (`gen_ft8wave.f90:22-24`,
    // and `gen_ft4wave`, `gen_fst4wave` alike): the Fortran index is
    // 1-based, so element `i` here is at `i + 1` (#482).
    let pulse = pulse_table(cfg.bt, nsps);
    let dphi_peak = twopi * cfg.hmod / nsps as f32;
    let pk = pulse.iter().map(|&p| dphi_peak * p).collect();
    let (env_in, env_out) = ramps(cfg, nwave);
    SynthTables {
        pulse,
        pk,
        env_in,
        env_out,
    }
}

/// The two ramps, as `apply_ramps` forms them.
fn ramps(cfg: &GfskCfg, nwave: usize) -> (Vec<f32>, Vec<f32>) {
    let twopi = 2.0 * PI;
    let nramp = cfg.ramp_samples.min(nwave / 2);
    let env_in = (0..nramp)
        .map(|i| (1.0 - (twopi * i as f32 / (2.0 * nramp as f32)).cos()) / 2.0)
        .collect();
    let env_out = (0..nramp)
        .map(|i| (1.0 + (twopi * i as f32 / (2.0 * nramp as f32)).cos()) / 2.0)
        .collect();
    (env_in, env_out)
}

/// [`build_tables`] made once per configuration and shared. Without `std` there is no cache and the tables are made each call.
#[cfg(feature = "std")]
fn shared_tables(cfg: &GfskCfg, nwave: usize) -> alloc::sync::Arc<SynthTables> {
    use alloc::sync::Arc;
    type Key = (u32, usize, u32, usize, usize);
    static CACHE: std::sync::Mutex<Vec<(Key, Arc<SynthTables>)>> =
        std::sync::Mutex::new(Vec::new());
    let key = (
        cfg.bt.to_bits(),
        cfg.samples_per_symbol,
        cfg.hmod.to_bits(),
        cfg.ramp_samples,
        nwave,
    );
    let mut cache = CACHE.lock().unwrap_or_else(|e| e.into_inner());
    if let Some((_, tables)) = cache.iter().find(|(k, _)| *k == key) {
        return tables.clone();
    }
    let tables = Arc::new(build_tables(cfg, nwave));
    cache.push((key, tables.clone()));
    tables
}

#[cfg(not(feature = "std"))]
fn shared_tables(cfg: &GfskCfg, nwave: usize) -> alloc::sync::Arc<SynthTables> {
    alloc::sync::Arc::new(build_tables(cfg, nwave))
}

/// The phase increment of sample `r` of symbol `s`, as `gen_ft8wave.f90` builds it: each symbol's pulse (3 symbols long) scaled by its tone is added into
/// `dphi`, in symbol order, so a sample takes the symbols `s - 1`, `s`, `s + 1` in that order; then the dummy symbol before the first and after the last (the
/// first and last tones' pulses, `dphi(0:2*nsps-1)` and `dphi(nsym*nsps:)`). The same additions in the same order as the array this replaces: bit for bit, with no array and no bounds checks.
#[inline]
fn dphi_at(
    tones: &[u8],
    s: usize,
    r: usize,
    nsps: usize,
    dphi_peak: f32,
    pulse: &[f32],
    pk: &[f32],
) -> f32 {
    let nsym = tones.len();
    let mut d = 0.0f32;
    if s >= 1 {
        d += pk[2 * nsps + r] * f32::from(tones[s - 1]);
    }
    d += pk[nsps + r] * f32::from(tones[s]);
    if s + 1 < nsym {
        d += pk[r] * f32::from(tones[s + 1]);
    }
    if s == 0 {
        d += dphi_peak * f32::from(tones[0]) * pulse[2 * nsps + r];
    }
    if s + 1 == nsym {
        d += dphi_peak * f32::from(tones[nsym - 1]) * pulse[r];
    }
    d
}

/// [`dphi_at`] with `pk[i]` made where it is read, `dphi_peak * pulse[i]` (the one multiplication `build_tables` makes it with: the same value), so that a stream holds the pulse only.
#[inline]
fn dphi_at_from_pulse(
    tones: &[u8],
    s: usize,
    r: usize,
    nsps: usize,
    dphi_peak: f32,
    pulse: &[f32],
) -> f32 {
    let nsym = tones.len();
    let pk = |i: usize| dphi_peak * pulse[i];
    let mut d = 0.0f32;
    if s >= 1 {
        d += pk(2 * nsps + r) * f32::from(tones[s - 1]);
    }
    d += pk(nsps + r) * f32::from(tones[s]);
    if s + 1 < nsym {
        d += pk(r) * f32::from(tones[s + 1]);
    }
    if s == 0 {
        d += dphi_peak * f32::from(tones[0]) * pulse[2 * nsps + r];
    }
    if s + 1 == nsym {
        d += dphi_peak * f32::from(tones[nsym - 1]) * pulse[r];
    }
    d
}

/// The `nsps` phase increments of symbol `s` into `row`: `dphi_at` for each sample, written so that the symbols with a neighbour on both sides (all but the first and the last) are a
/// plain loop over three slices (no branch, no bounds check, vectorisable), the same additions in the same order per sample.
fn fill_dphi_row(
    row: &mut [f32],
    tones: &[u8],
    s: usize,
    nsps: usize,
    dphi_peak: f32,
    pulse: &[f32],
    pk: &[f32],
) {
    let nsym = tones.len();
    if s >= 1 && s + 1 < nsym {
        let (t0, t1, t2) = (
            f32::from(tones[s - 1]),
            f32::from(tones[s]),
            f32::from(tones[s + 1]),
        );
        let (p0, p1, p2) = (&pk[2 * nsps..3 * nsps], &pk[nsps..2 * nsps], &pk[..nsps]);
        for (((d, &a), &b), &c) in row.iter_mut().zip(p0).zip(p1).zip(p2) {
            *d = 0.0 + a * t0 + b * t1 + c * t2;
        }
    } else {
        for (r, d) in row.iter_mut().enumerate() {
            *d = dphi_at(tones, s, r, nsps, dphi_peak, pulse, pk);
        }
    }
}

/// Half-cosine envelope on each end.
fn apply_ramps(out: &mut [f32], ramp_samples: usize, twopi: f32) {
    let nwave = out.len();
    let nramp = ramp_samples.min(nwave / 2);
    if nramp > 0 {
        for i in 0..nramp {
            let env = (1.0 - (twopi * i as f32 / (2.0 * nramp as f32)).cos()) / 2.0;
            out[i] *= env;
        }
        let k1 = nwave - nramp;
        for i in 0..nramp {
            let env = (1.0 + (twopi * i as f32 / (2.0 * nramp as f32)).cos()) / 2.0;
            out[k1 + i] *= env;
        }
    }
}

/// Output length of [`synth_f32_lead_tail_into`]: the tones plus one ramp
/// symbol on each side.
pub const fn synth_lead_tail_len(nsym: usize, nsps: usize) -> usize {
    (nsym + 2) * nsps
}

/// FT4's GFSK waveform, as `lib/ft4/gen_ft4wave.f90` builds it: `nsym`
/// tone symbols framed by one ramp symbol on each side, `(nsym + 2) *
/// nsps` samples in all, with `cfg.bt`'s Gaussian pulse and no extended
/// first and last symbol (unlike [`synth_f32_into`], `gen_ft8wave`'s form).
///
/// - the frequency pulse of tone symbol `j` (0-based) starts at sample
///   `j * nsps`, so the tone itself is centred in `[(j + 1) * nsps,
///   (j + 2) * nsps)`;
/// - the phase integrates from sample 0, so the lead symbol's share of
///   the first pulse is part of it (`gen_ft8wave` starts after it);
/// - the raised-cosine ramp is the whole lead symbol up and the whole tail
///   symbol down (`1 - cos(2 pi i / (2 nsps)) / 2`), not an `nsps / 8` one.
///
/// # Panics
///
/// If `out.len() != synth_lead_tail_len(tones.len(), cfg.samples_per_symbol)`
/// or `tones` is empty.
pub fn synth_f32_lead_tail_into(
    out: &mut [f32],
    tones: &[u8],
    f0_hz: f32,
    amplitude: f32,
    cfg: &GfskCfg,
) {
    let nsps = cfg.samples_per_symbol;
    let nsym = tones.len();
    assert!(nsym > 0, "synth_f32_lead_tail_into: empty tone sequence");
    let total = synth_lead_tail_len(nsym, nsps);
    assert_eq!(
        out.len(),
        total,
        "synth_f32_lead_tail_into: out.len() must equal synth_lead_tail_len()"
    );
    let twopi = 2.0 * PI;

    let pulse_len = 3 * nsps;
    // `do i=1,3*nsps; tt=(i-1.5*nsps)/real(nsps)` (`gen_ft4wave.f90`).
    let pulse = pulse_table(cfg.bt, nsps);

    let mut dphi = vec![0.0f32; total];
    let dphi_peak = twopi * cfg.hmod / nsps as f32;
    for (j, &tone) in tones.iter().enumerate() {
        let ib = j * nsps;
        for (d, &p) in dphi[ib..ib + pulse_len].iter_mut().zip(pulse.iter()) {
            *d += dphi_peak * p * tone as f32;
        }
    }
    // Phase and carrier in an integer accumulator, as for `synth_f32_into`.
    let mut nco = Nco::new(f0_hz, cfg.sample_rate);
    for (o, &d) in out.iter_mut().zip(dphi.iter()) {
        *o = amplitude * nco.sin();
        nco.step(d);
    }

    for i in 0..nsps {
        let x = twopi * i as f32 / (2.0 * nsps as f32);
        out[i] *= (1.0 - x.cos()) / 2.0;
        out[(nsym + 1) * nsps + i] *= (1.0 + x.cos()) / 2.0;
    }
}

/// [`synth_f32_lead_tail_into`]'s form as a `cos` / `sin` pair, for the subtraction reference
/// (`subtractft4.f90` builds `cref` with `gen_ft4wave`, `icmplx = 1`, over `(103 + 2) * nsps`
/// samples): the same phase, the same whole-symbol ramps on both.
///
/// # Panics
///
/// If either output is not [`synth_lead_tail_len`]`(tones.len(), cfg.samples_per_symbol)` long, or
/// `tones` is empty.
pub fn synth_complex_f32_lead_tail_into(
    out_cos: &mut [f32],
    out_sin: &mut [f32],
    tones: &[u8],
    f0_hz: f32,
    amplitude: f32,
    cfg: &GfskCfg,
) {
    let nsps = cfg.samples_per_symbol;
    let nsym = tones.len();
    assert!(
        nsym > 0,
        "synth_complex_f32_lead_tail_into: empty tone sequence"
    );
    let total = synth_lead_tail_len(nsym, nsps);
    assert_eq!(
        out_cos.len(),
        total,
        "synth_complex_f32_lead_tail_into: out_cos length"
    );
    assert_eq!(
        out_sin.len(),
        total,
        "synth_complex_f32_lead_tail_into: out_sin length"
    );
    let twopi = 2.0 * PI;
    let pulse = pulse_table(cfg.bt, nsps);
    let mut dphi = vec![0.0f32; total];
    let dphi_peak = twopi * cfg.hmod / nsps as f32;
    for (j, &tone) in tones.iter().enumerate() {
        let ib = j * nsps;
        for (d, &p) in dphi[ib..ib + 3 * nsps].iter_mut().zip(pulse.iter()) {
            *d += dphi_peak * p * tone as f32;
        }
    }
    let mut nco = Nco::new(f0_hz, cfg.sample_rate);
    for k in 0..total {
        out_cos[k] = amplitude * nco.phase().cos();
        out_sin[k] = amplitude * nco.sin();
        nco.step(dphi[k]);
    }
    for i in 0..nsps {
        let x = twopi * i as f32 / (2.0 * nsps as f32);
        let (up, down) = ((1.0 - x.cos()) / 2.0, (1.0 + x.cos()) / 2.0);
        out_cos[i] *= up;
        out_sin[i] *= up;
        out_cos[(nsym + 1) * nsps + i] *= down;
        out_sin[(nsym + 1) * nsps + i] *= down;
    }
}

/// FST4's GFSK waveform, as `lib/fst4/gen_fst4wave.f90` builds it: `tones.len() * nsps`
/// samples, `cfg.bt`'s Gaussian pulse, and **no** extension of the first and last
/// tone symbol (unlike [`synth_f32_into`], `gen_ft8wave`'s form): the first
/// symbol has no left neighbour's tail and the last no right one. The phase
/// integrates from sample 0, and `f0_hz` is the tone-0 frequency (the Fortran
/// takes the band centre and subtracts `1.5 * hmod / tsym`).
///
/// The envelope is a half-symbol raised cosine: `nsps / 4` samples up at the
/// start, and `nsps / 4` (+1, the last of which is past the frame) down from
/// sample `(n - 1) * nsps + 3 * nsps / 4` (`gen_fst4wave.f90`, `FST4_NOSHAPING`
/// off). `cfg.ramp_samples` is not read.
///
/// # Panics
///
/// If `out.len() != tones.len() * cfg.samples_per_symbol` or `tones` is empty.
pub fn synth_f32_fst4_into(
    out: &mut [f32],
    tones: &[u8],
    f0_hz: f32,
    amplitude: f32,
    cfg: &GfskCfg,
) {
    let nsps = cfg.samples_per_symbol;
    let nsym = tones.len();
    assert!(nsym > 0, "synth_f32_fst4_into: empty tone sequence");
    let total = nsym * nsps;
    assert_eq!(
        out.len(),
        total,
        "synth_f32_fst4_into: out.len() must equal tones.len() * samples_per_symbol"
    );
    let twopi = 2.0 * PI;

    let pulse = pulse_table(cfg.bt, nsps);

    let mut dphi = vec![0.0f32; total];
    let dphi_peak = twopi * cfg.hmod / nsps as f32;
    for (j, &tone) in tones.iter().enumerate() {
        if tone == 0 {
            continue;
        }
        // Symbol j's pulse spans blocks j-1, j, j+1; the part outside the frame is dropped.
        for (i, &p) in pulse.iter().enumerate() {
            let at = (j * nsps + i).wrapping_sub(nsps);
            if at < total {
                dphi[at] += dphi_peak * p * tone as f32;
            }
        }
    }

    // Phase and carrier in an integer accumulator ([`Nco`]); over FST4's 160 symbols (21 M samples at -1800)
    // an f32 sum drifts by more than a degree.
    let mut nco = Nco::new(f0_hz, cfg.sample_rate);
    for (o, &d) in out.iter_mut().zip(dphi.iter()) {
        *o = amplitude * nco.sin();
        nco.step(d);
    }

    let ramp = nsps / 4;
    let half = (nsps / 2) as f32;
    for i in 0..ramp {
        out[i] *= (1.0 - (twopi * i as f32 / half).cos()) / 2.0;
    }
    let k1 = (nsym - 1) * nsps + 3 * nsps / 4;
    for i in 0..=ramp {
        if k1 + i < total {
            out[k1 + i] *= (1.0 + (twopi * i as f32 / half).cos()) / 2.0;
        }
    }
}

/// `amplitude * cos(phi_k)` and `amplitude * sin(phi_k)` into `out_cos`/`out_sin`, where `phi_k` is
/// the sum of `carrier_step + modulation[j]` over `j < k`: [`synth_complex_f32_into`]'s phase, by a
/// phasor recurrence anchored every [`RECURRENCE_BLOCK`] samples (#762).
///
/// Per sample the phasor is multiplied by one rotation, `exp(i carrier_step) * exp(i modulation)`,
/// the second factor from a three-term series (valid while `|modulation| <=`
/// [`RECURRENCE_MAX_MODULATION`]). The two factors are multiplied into one rotation first, which
/// does not depend on the phasor, so the chain through the phasor is a single complex multiply and
/// not two. At the start of every block the phasor is replaced by `exp(i phase)`, the phase an `f64`
/// sum of the steps before it: the rounding of one block's rotations (about 6e-8 each) cannot add up
/// across the frame, and neither can the carrier's `f32` rounding.
#[cfg(feature = "std")]
fn fill_cos_sin_by_recurrence(
    out_cos: &mut [f32],
    out_sin: &mut [f32],
    modulation: &[f32],
    carrier_step: f64,
    amplitude: f32,
) {
    let (carrier_sin, carrier_cos) = carrier_step.sin_cos();
    let (car_r, car_i) = (carrier_cos as f32, carrier_sin as f32);
    let mut phase = 0.0f64;
    let blocks = modulation.chunks(RECURRENCE_BLOCK);
    let outs = out_cos
        .chunks_mut(RECURRENCE_BLOCK)
        .zip(out_sin.chunks_mut(RECURRENCE_BLOCK));
    for (block, (oc, os)) in blocks.zip(outs) {
        let (sn, cs) = phase.sin_cos();
        let (mut pr, mut pi) = (cs as f32, sn as f32);
        // `f64`: the increments vary smoothly, so the rounding of an `f32` running sum is biased and
        // adds up across blocks (1e-3 rad by the end of a frame, measured).
        let mut sum = 0.0f64;
        for ((&md, c), s) in block.iter().zip(oc.iter_mut()).zip(os.iter_mut()) {
            *c = amplitude * pr;
            *s = amplitude * pi;
            let md2 = md * md;
            let (mr, mi) = (1.0 - 0.5 * md2 + md2 * md2 / 24.0, md - md2 * md / 6.0);
            let (rr, ri) = (car_r * mr - car_i * mi, car_r * mi + car_i * mr);
            let (nr, ni) = (pr * rr - pi * ri, pr * ri + pi * rr);
            pr = nr;
            pi = ni;
            sum += f64::from(md);
        }
        phase += sum + block.len() as f64 * carrier_step;
    }
}

/// Complex GFSK synthesis: writes both `cos(phi)` and `sin(phi)` into
/// caller-provided buffers using the same phase progression as
/// [`synth_f32_into`]. Used by signal-cancellation paths that need an
/// IQ pair for least-squares amplitude estimation against arbitrary
/// channel phase.
///
/// Both `out_cos` and `out_sin` must have length
/// [`synth_output_len`]`(tones.len(), cfg.samples_per_symbol)`.
///
/// # Numerics
///
/// With `std`, and while the modulation increment `|dphi_peak * largest tone|` is at most 0.1 rad per
/// sample, the phase comes from an anchored phasor recurrence (#762) and is within about 2e-5 of the
/// exact waveform; otherwise, and without `std`, from one `cos` and one `sin` per sample of an `f32`
/// phase, which is within about 7e-4 over a full FT8 frame. The two differ in the last bits, so the
/// output is not the same with and without `std`.
pub fn synth_complex_f32_into(
    out_cos: &mut [f32],
    out_sin: &mut [f32],
    tones: &[u8],
    f0_hz: f32,
    amplitude: f32,
    cfg: &GfskCfg,
) {
    let nsps = cfg.samples_per_symbol;
    let nsym = tones.len();
    assert!(nsym > 0, "synth_complex_f32_into: empty tone sequence");
    let nwave = synth_output_len(nsym, nsps);
    assert_eq!(
        out_cos.len(),
        nwave,
        "synth_complex_f32_into: out_cos.len() must equal synth_output_len()"
    );
    assert_eq!(
        out_sin.len(),
        nwave,
        "synth_complex_f32_into: out_sin.len() must equal synth_output_len()"
    );
    let twopi = 2.0 * PI;
    let dt = 1.0 / cfg.sample_rate;

    let pulse_len = 3 * nsps;
    // `do i=1,3*nsps; tt=(i-1.5*nsps)/real(nsps)` (`gen_ft8wave.f90:22-24`,
    // and `gen_ft4wave`, `gen_fst4wave` alike): the Fortran index is
    // 1-based, so element `i` here is at `i + 1` (#482).
    let pulse = pulse_table(cfg.bt, nsps);

    let total = (nsym + 2) * nsps;
    let mut dphi = vec![0.0f32; total];
    let dphi_peak = twopi * cfg.hmod / nsps as f32;

    // Each symbol's pulse is `pulse_len = 3 * nsps` long and starts at `j * nsps`, so it ends at
    // most at `(nsym + 2) * nsps = total`: the old per-element `ib + i < total` test was always
    // true, and the slices below are exactly in range. The same holds for the two end pulses
    // (`2 * nsps` samples at 0 and at `nsym * nsps`). In the `zip` form the loop has no bound
    // check left and vectorises; each element still gets the same additions in the same order
    // (the symbols in turn, then the carrier), so every value is bit-identical (#761).
    for (j, &tone) in tones.iter().enumerate() {
        let ib = j * nsps;
        for (d, &p) in dphi[ib..ib + pulse_len].iter_mut().zip(pulse.iter()) {
            *d += dphi_peak * p * tone as f32;
        }
    }
    for (d, &p) in dphi[..2 * nsps].iter_mut().zip(pulse[nsps..].iter()) {
        *d += dphi_peak * tones[0] as f32 * p;
    }
    let ofs = nsym * nsps;
    for (d, &p) in dphi[ofs..ofs + 2 * nsps].iter_mut().zip(pulse.iter()) {
        *d += dphi_peak * tones[nsym - 1] as f32 * p;
    }
    // **A divergence from `gen_ft8wave.f90` (#762).** The Fortran takes `cos(phi)` and `sin(phi)` of a
    // single-precision `phi` summed over the whole frame, for every sample, and this did too: 0.55 ms
    // of a 1.25 ms `subtract` on x86, and an `f32` phase carrying 7e-4 of rounding by the end of the
    // frame. The recurrence below takes the phase of every 256th sample exactly (an `f64` sum) and
    // rotates a phasor by the carrier and the modulation in between: 0.39 ms in all on x86, and
    // 1.7e-5 from the exact waveform. A shape whose modulation the series does not cover keeps the
    // loop, and so does a build without `std`. The `std` gate is not a statement about embedded
    // targets: the M5Stack apps enable `std`, so they take the recurrence, but their FT8 decode runs
    // no subtraction (`decode_pipeline.rs`: no OSD, no SIC, no AP) and nothing there reaches this.
    // The recurrence does an `f64` add per sample and an `f64` `sin_cos` per block, which an
    // `f32`-only FPU does in software: not measured on any board.
    #[cfg(feature = "std")]
    let max_tone = f32::from(tones.iter().copied().max().unwrap_or(0));
    #[cfg(feature = "std")]
    let use_recurrence = (dphi_peak * max_tone).abs() <= RECURRENCE_MAX_MODULATION;
    #[cfg(not(feature = "std"))]
    let use_recurrence = false;

    if use_recurrence {
        #[cfg(feature = "std")]
        fill_cos_sin_by_recurrence(
            out_cos,
            out_sin,
            &dphi[nsps..nsps + nwave],
            // `f64` pi: `f64::from(twopi)` is `2 pi` rounded to `f32`, 1.9e-8 off, which over the
            // 119 000 rad of a frame at 1500 Hz is 2e-3 rad of drift.
            2.0 * core::f64::consts::PI * f64::from(f0_hz) / f64::from(cfg.sample_rate),
            amplitude,
        );
    } else {
        for d in dphi.iter_mut() {
            *d += twopi * f0_hz * dt;
        }
        let mut phi = 0.0f32;
        for k in 0..nwave {
            out_cos[k] = amplitude * phi.cos();
            out_sin[k] = amplitude * phi.sin();
            phi += dphi[nsps + k];
            if phi > twopi {
                phi -= twopi;
            }
        }
    }

    // Half-cosine envelope on each end (same as synth_f32_into).
    let nramp = cfg.ramp_samples.min(nwave / 2);
    if nramp > 0 {
        for i in 0..nramp {
            let env = (1.0 - (twopi * i as f32 / (2.0 * nramp as f32)).cos()) / 2.0;
            out_cos[i] *= env;
            out_sin[i] *= env;
        }
        let k1 = nwave - nramp;
        for i in 0..nramp {
            let env = (1.0 + (twopi * i as f32 / (2.0 * nramp as f32)).cos()) / 2.0;
            out_cos[k1 + i] *= env;
            out_sin[k1 + i] *= env;
        }
    }
}

/// Synthesise a PCM waveform from an FSK tone sequence.
///
/// Vec-returning convenience wrapper for [`synth_f32_into`]. Allocates
/// the output, then forwards.
#[inline]
pub fn synth_f32(tones: &[u8], f0_hz: f32, amplitude: f32, cfg: &GfskCfg) -> Vec<f32> {
    let nwave = synth_output_len(tones.len(), cfg.samples_per_symbol);
    let mut out = vec![0.0f32; nwave];
    synth_f32_into(&mut out, tones, f0_hz, amplitude, cfg);
    out
}

/// i16 variant of [`synth_f32_into`]. The peak value of the PCM written
/// to `out` equals `amplitude_i16`.
pub fn synth_i16_into(
    out: &mut [i16],
    tones: &[u8],
    f0_hz: f32,
    amplitude_i16: i16,
    cfg: &GfskCfg,
) {
    let nsps = cfg.samples_per_symbol;
    let nwave = synth_output_len(tones.len(), nsps);
    assert_eq!(
        out.len(),
        nwave,
        "synth_i16_into: out.len() must equal synth_output_len()"
    );
    let mut tmp = vec![0.0f32; nwave];
    synth_f32_into(&mut tmp, tones, f0_hz, 1.0, cfg);
    let scale = amplitude_i16 as f32;
    for (dst, &src) in out.iter_mut().zip(tmp.iter()) {
        *dst = (src * scale) as i16;
    }
}

/// i16 variant: peak value of the returned PCM equals `amplitude_i16`.
#[inline]
pub fn synth_i16(tones: &[u8], f0_hz: f32, amplitude_i16: i16, cfg: &GfskCfg) -> Vec<i16> {
    let nwave = synth_output_len(tones.len(), cfg.samples_per_symbol);
    let mut out = vec![0i16; nwave];
    synth_i16_into(&mut out, tones, f0_hz, amplitude_i16, cfg);
    out
}

#[cfg(test)]
mod tests {

    /// The polynomial pulse is the `erf` pulse to the `erf` approximation's own accuracy, for both `bt` in
    /// use, across the whole 3-symbol span and a little beyond, and exactly even.
    #[test]
    fn polynomial_pulse_matches_the_erf_pulse() {
        for bt in [1.0f32, 2.0] {
            let mut worst = 0f32;
            for k in 0..=6000 {
                let t = -1.6 + k as f32 * (3.2 / 6000.0);
                worst = worst.max((gfsk_pulse(bt, t) - gfsk_pulse_erf(bt, t)).abs());
                assert_eq!(gfsk_pulse(bt, t), gfsk_pulse(bt, -t), "bt {bt} t {t}");
            }
            assert!(worst < 3e-6, "bt {bt}: worst {worst:.2e}");
        }
    }

    /// The mirrored table is the table.
    #[test]
    fn pulse_table_is_the_pulse() {
        for (bt, nsps) in [(2.0f32, 1920usize), (1.0, 576), (2.0, 7)] {
            let t = pulse_table(bt, nsps);
            for (i, &v) in t.iter().enumerate() {
                let tt = ((i + 1) as f32 - 1.5 * nsps as f32) / nsps as f32;
                assert_eq!(v, gfsk_pulse(bt, tt), "bt {bt} nsps {nsps} i {i}");
            }
        }
    }
    use super::*;

    /// The synthesis before the per-sample `dphi` (kept as the reference): `synth_f32_into` must equal it bit for bit.
    #[allow(clippy::needless_range_loop)]
    fn synth_f32_into_reference(
        out: &mut [f32],
        tones: &[u8],
        f0_hz: f32,
        amplitude: f32,
        cfg: &GfskCfg,
    ) {
        let nsps = cfg.samples_per_symbol;
        let nsym = tones.len();
        assert!(nsym > 0, "synth_f32_into: empty tone sequence");
        let nwave = synth_output_len(nsym, nsps);
        assert_eq!(
            out.len(),
            nwave,
            "synth_f32_into: out.len() must equal synth_output_len()"
        );
        let twopi = 2.0 * PI;

        let pulse_len = 3 * nsps;
        // `do i=1,3*nsps; tt=(i-1.5*nsps)/real(nsps)` (`gen_ft8wave.f90:22-24`,
        // and `gen_ft4wave`, `gen_fst4wave` alike): the Fortran index is
        // 1-based, so element `i` here is at `i + 1` (#482).
        let pulse = pulse_table(cfg.bt, nsps);

        let total = (nsym + 2) * nsps;
        let mut dphi = vec![0.0f32; total];
        let dphi_peak = twopi * cfg.hmod / nsps as f32;

        for (j, &tone) in tones.iter().enumerate() {
            let ib = j * nsps;
            for i in 0..pulse_len {
                if ib + i < total {
                    dphi[ib + i] += dphi_peak * pulse[i] * tone as f32;
                }
            }
        }

        // Dummy symbols (ramp-in / ramp-out for smooth pulse overlap)
        for i in 0..(2 * nsps).min(total) {
            dphi[i] += dphi_peak * tones[0] as f32 * pulse[nsps + i];
        }
        let ofs = nsym * nsps;
        for i in 0..(2 * nsps) {
            if ofs + i < total {
                dphi[ofs + i] += dphi_peak * tones[nsym - 1] as f32 * pulse[i];
            }
        }

        // Phase and carrier in an integer accumulator ([`Nco`]): beta6's `waveform_kernels.f90` sums in f64,
        // which an f32 sum cannot match and an LX7 cannot afford.
        let mut nco = Nco::new(f0_hz, cfg.sample_rate);
        for k in 0..nwave {
            out[k] = amplitude * nco.sin();
            nco.step(dphi[nsps + k]);
        }

        // Half-cosine envelope on each end
        let nramp = cfg.ramp_samples.min(nwave / 2);
        if nramp > 0 {
            for i in 0..nramp {
                let env = (1.0 - (twopi * i as f32 / (2.0 * nramp as f32)).cos()) / 2.0;
                out[i] *= env;
            }
            let k1 = nwave - nramp;
            for i in 0..nramp {
                let env = (1.0 + (twopi * i as f32 / (2.0 * nramp as f32)).cos()) / 2.0;
                out[k1 + i] *= env;
            }
        }
    }

    #[test]
    fn the_i16_stream_is_the_batch_in_any_chunks() {
        let mut seed = 0x2545_f491u32;
        let mut next = move || {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (seed >> 16) as u8
        };
        for (bt, nsps, fs, nsym, ntones, ramp) in [
            (2.0f32, 1920usize, 12_000.0f32, 79usize, 8u8, 240usize),
            (2.0, 7_680, 48_000.0, 79, 8, 960),
            // FT8 at 8 kHz, as the Pico 2 W transmits it into an IC-705's network audio
            (2.0, 1_280, 8_000.0, 79, 8, 160),
            (2.0, 7, 12_000.0, 5, 8, 1),
            (2.0, 4, 12_000.0, 1, 8, 2),
        ] {
            let cfg = GfskCfg {
                sample_rate: fs,
                samples_per_symbol: nsps,
                bt,
                hmod: 1.0,
                ramp_samples: ramp,
            };
            let tones: Vec<u8> = (0..nsym).map(|_| next() % ntones).collect();
            let n = synth_output_len(nsym, nsps);
            let mut want = vec![0i16; n];
            synth_scaled_i16_into(&mut want, &tones, 1_500.0, 20_000.0, &cfg);
            for chunk in [1usize, 3, 7, 960, nsps, nsps + 1, 4_099, n, n + 5] {
                let mut tx = GfskI16Stream::new(&tones, 1_500.0, 20_000.0, &cfg);
                assert_eq!(tx.len(), n);
                let mut got = Vec::with_capacity(n);
                let mut buf = vec![0i16; chunk];
                while tx.remaining() > 0 {
                    let m = tx.fill(&mut buf);
                    got.extend_from_slice(&buf[..m]);
                }
                assert_eq!(got, want, "nsps {nsps} nsym {nsym} chunk {chunk}");
                assert_eq!(tx.fill(&mut buf), 0, "nothing after the end");
            }
        }
    }

    #[test]
    fn synth_scaled_i16_into_is_the_f32_waveform_then_the_scale() {
        let mut seed = 0x9e37_79b9u32;
        let mut next = move || {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (seed >> 16) as u8
        };
        for (bt, nsps, fs, nsym, ntones, ramp) in [
            (2.0f32, 1920usize, 12_000.0f32, 79usize, 8u8, 240usize),
            (2.0, 7_680, 48_000.0, 79, 8, 960),
            (2.0, 7, 12_000.0, 5, 8, 1),
            (2.0, 4, 12_000.0, 1, 8, 2),
            (2.0, 4, 12_000.0, 2, 8, 0),
        ] {
            let cfg = GfskCfg {
                sample_rate: fs,
                samples_per_symbol: nsps,
                bt,
                hmod: 1.0,
                ramp_samples: ramp,
            };
            for amp in [20_000i16, 32_767, 1] {
                let tones: Vec<u8> = (0..nsym).map(|_| next() % ntones).collect();
                let n = synth_output_len(nsym, nsps);
                let mut f = vec![0.0f32; n];
                synth_f32_into_reference(&mut f, &tones, 1_500.0, 1.0, &cfg);
                let want: Vec<i16> = f.iter().map(|&x| (x * f32::from(amp)) as i16).collect();
                let mut got = vec![0i16; n];
                synth_scaled_i16_into(&mut got, &tones, 1_500.0, f32::from(amp), &cfg);
                assert_eq!(got, want, "nsps {nsps} nsym {nsym} amp {amp}");
            }
        }
    }

    #[test]
    fn synth_f32_into_is_the_array_form_bit_for_bit() {
        let mut seed = 0x1234_5678u32;
        let mut next = move || {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (seed >> 16) as u8
        };
        for (bt, nsps, fs, nsym, ntones, ramp) in [
            (2.0f32, 1920usize, 12_000.0f32, 79usize, 8u8, 240usize),
            (2.0, 7_680, 48_000.0, 79, 8, 960),
            (1.0, 576, 12_000.0, 103, 4, 72),
            (2.0, 7, 12_000.0, 5, 8, 1),
            (2.0, 4, 12_000.0, 1, 8, 1),
            (2.0, 4, 12_000.0, 2, 8, 1),
        ] {
            let cfg = GfskCfg {
                sample_rate: fs,
                samples_per_symbol: nsps,
                bt,
                hmod: 1.0,
                ramp_samples: ramp,
            };
            for trial in 0..3 {
                let tones: Vec<u8> = (0..nsym).map(|_| next() % ntones).collect();
                let f0 = 1_000.0 + 137.3 * trial as f32;
                let mut a = vec![0.0f32; synth_output_len(nsym, nsps)];
                let mut b = a.clone();
                synth_f32_into_reference(&mut a, &tones, f0, 0.9, &cfg);
                synth_f32_into(&mut b, &tones, f0, 0.9, &cfg);
                assert!(
                    a.iter().zip(&b).all(|(x, y)| x.to_bits() == y.to_bits()),
                    "nsps {nsps} nsym {nsym} trial {trial}"
                );
            }
        }
    }

    fn ft8_cfg() -> GfskCfg {
        GfskCfg {
            sample_rate: 12_000.0,
            samples_per_symbol: 1920,
            bt: 2.0,
            hmod: 1.0,
            ramp_samples: 240,
        }
    }

    /// `synth_complex_f32_into` as it was before the recurrence (#762): the indexed `dphi` build and
    /// the `cos`/`sin` loop, which a shape the series does not cover still runs.
    fn complex_synthesis_with_indexed_dphi(
        tones: &[u8],
        f0_hz: f32,
        cfg: &GfskCfg,
    ) -> (Vec<f32>, Vec<f32>) {
        let nsps = cfg.samples_per_symbol;
        let nsym = tones.len();
        let nwave = synth_output_len(nsym, nsps);
        let twopi = 2.0 * PI;
        let dt = 1.0 / cfg.sample_rate;
        let pulse_len = 3 * nsps;
        let pulse = pulse_table(cfg.bt, nsps);
        let total = (nsym + 2) * nsps;
        let mut dphi = vec![0.0f32; total];
        let dphi_peak = twopi * cfg.hmod / nsps as f32;
        for (j, &tone) in tones.iter().enumerate() {
            let ib = j * nsps;
            for i in 0..pulse_len {
                if ib + i < total {
                    dphi[ib + i] += dphi_peak * pulse[i] * tone as f32;
                }
            }
        }
        for i in 0..(2 * nsps).min(total) {
            dphi[i] += dphi_peak * tones[0] as f32 * pulse[nsps + i];
        }
        let ofs = nsym * nsps;
        for i in 0..(2 * nsps) {
            if ofs + i < total {
                dphi[ofs + i] += dphi_peak * tones[nsym - 1] as f32 * pulse[i];
            }
        }
        for d in dphi.iter_mut() {
            *d += twopi * f0_hz * dt;
        }
        let (mut c, mut s) = (vec![0.0f32; nwave], vec![0.0f32; nwave]);
        let mut phi = 0.0f32;
        for k in 0..nwave {
            c[k] = phi.cos();
            s[k] = phi.sin();
            phi += dphi[nsps + k];
            if phi > twopi {
                phi -= twopi;
            }
        }
        let nramp = cfg.ramp_samples.min(nwave / 2);
        if nramp > 0 {
            for i in 0..nramp {
                let env = (1.0 - (twopi * i as f32 / (2.0 * nramp as f32)).cos()) / 2.0;
                c[i] *= env;
                s[i] *= env;
            }
            let k1 = nwave - nramp;
            for i in 0..nramp {
                let env = (1.0 + (twopi * i as f32 / (2.0 * nramp as f32)).cos()) / 2.0;
                c[k1 + i] *= env;
                s[k1 + i] *= env;
            }
        }
        (c, s)
    }

    /// The waveform `synth_complex_f32_into` aims at: the phase is the exact (`f64`) sum of the carrier
    /// step and of the very `f32` modulation increments the synthesis builds (same pulse table, same
    /// expression, same order), so what differs from it is how the phase is generated and nothing
    /// else. No ramp envelope.
    fn exact_complex_waveform(tones: &[u8], f0_hz: f32, cfg: &GfskCfg) -> (Vec<f64>, Vec<f64>) {
        let nsps = cfg.samples_per_symbol;
        let nsym = tones.len();
        let pulse = pulse_table(cfg.bt, nsps);
        let dphi_peak = 2.0 * PI * cfg.hmod / nsps as f32;
        let mut dmod = vec![0.0f32; (nsym + 2) * nsps];
        for (j, &tone) in tones.iter().enumerate() {
            for i in 0..3 * nsps {
                dmod[j * nsps + i] += dphi_peak * pulse[i] * tone as f32;
            }
        }
        for i in 0..2 * nsps {
            dmod[i] += dphi_peak * tones[0] as f32 * pulse[nsps + i];
            dmod[nsym * nsps + i] += dphi_peak * tones[nsym - 1] as f32 * pulse[i];
        }
        let step = 2.0 * core::f64::consts::PI * f64::from(f0_hz) / f64::from(cfg.sample_rate);
        let nwave = nsym * nsps;
        let (mut c, mut s) = (vec![0f64; nwave], vec![0f64; nwave]);
        let mut phi = 0f64;
        for k in 0..nwave {
            let (sn, cs) = phi.sin_cos();
            c[k] = cs;
            s[k] = sn;
            phi += step + f64::from(dmod[nsps + k]);
        }
        (c, s)
    }

    fn pseudo_random_tones(state: &mut u64, n: usize) -> Vec<u8> {
        (0..n)
            .map(|_| {
                *state ^= *state << 13;
                *state ^= *state >> 7;
                *state ^= *state << 17;
                (*state % 8) as u8
            })
            .collect()
    }

    /// **The recurrence is closer to the exact waveform than the `cos`/`sin` loop was** (#762): away
    /// from the ramps within 5e-5 of the `f64` form, and no further from it than the loop, whose `f32`
    /// phase carries about 7e-4 by the end of a full frame; and within 2e-3 of the loop's output
    /// everywhere, the ramps included (the loop's own error is most of that).
    #[cfg(feature = "std")]
    #[test]
    fn complex_synthesis_is_closer_to_the_exact_waveform_than_the_libm_loop() {
        let mut state = 0x2545_F491_4F6C_DD1Du64;
        let shapes = [
            (
                GfskCfg {
                    sample_rate: 12_000.0,
                    samples_per_symbol: 1920,
                    bt: 2.0,
                    hmod: 1.0,
                    ramp_samples: 240,
                },
                79usize,
                1500.0f32,
            ),
            (
                GfskCfg {
                    sample_rate: 12_000.0,
                    samples_per_symbol: 1920,
                    bt: 2.0,
                    hmod: 1.0,
                    ramp_samples: 240,
                },
                79,
                217.3,
            ),
            (
                GfskCfg {
                    sample_rate: 12_000.0,
                    samples_per_symbol: 576,
                    bt: 2.0,
                    hmod: 1.0,
                    ramp_samples: 72,
                },
                105,
                1203.7,
            ),
            (
                GfskCfg {
                    sample_rate: 12_000.0,
                    samples_per_symbol: 1920,
                    bt: 1.0,
                    hmod: 1.0,
                    ramp_samples: 240,
                },
                160,
                800.0,
            ),
            (
                GfskCfg {
                    sample_rate: 12_000.0,
                    samples_per_symbol: 1920,
                    bt: 2.0,
                    hmod: 1.0,
                    ramp_samples: 240,
                },
                2,
                1500.0,
            ),
            (
                GfskCfg {
                    sample_rate: 12_000.0,
                    samples_per_symbol: 1920,
                    bt: 2.0,
                    hmod: 1.0,
                    ramp_samples: 240,
                },
                1,
                1500.0,
            ),
            // The modulation at 0.092 rad per sample (hmod 4: `dphi_peak * 7`), just under the bound
            // `RECURRENCE_MAX_MODULATION`, where the series' error adds up most inside a block.
            (
                GfskCfg {
                    sample_rate: 12_000.0,
                    samples_per_symbol: 1920,
                    bt: 2.0,
                    hmod: 4.0,
                    ramp_samples: 240,
                },
                79,
                1500.0,
            ),
        ];
        for (cfg, nsym, f0) in shapes {
            let t = pseudo_random_tones(&mut state, nsym);
            let n = synth_output_len(nsym, cfg.samples_per_symbol);
            let (mut got_c, mut got_s) = (vec![0.0f32; n], vec![0.0f32; n]);
            synth_complex_f32_into(&mut got_c, &mut got_s, &t, f0, 1.0, &cfg);
            let (old_c, old_s) = complex_synthesis_with_indexed_dphi(&t, f0, &cfg);
            let (exact_c, exact_s) = exact_complex_waveform(&t, f0, &cfg);

            let nramp = cfg.ramp_samples.min(n / 2);
            let err = |c: &[f32], s: &[f32]| {
                (nramp..n - nramp)
                    .map(|k| {
                        (f64::from(c[k]) - exact_c[k])
                            .abs()
                            .max((f64::from(s[k]) - exact_s[k]).abs())
                    })
                    .fold(0f64, f64::max)
            };
            let (e_new, e_old) = (err(&got_c, &got_s), err(&old_c, &old_s));
            let shape = format!(
                "nsps {}, {nsym} symbols, bt {}, {f0} Hz",
                cfg.samples_per_symbol, cfg.bt
            );
            assert!(
                e_new < 5e-5,
                "{shape}: error {e_new:.2e} from the exact waveform"
            );
            assert!(
                e_new <= e_old * 1.5 + 1e-6,
                "{shape}: new {e_new:.2e}, loop {e_old:.2e}"
            );
            let apart = (0..n)
                .map(|k| (got_c[k] - old_c[k]).abs().max((got_s[k] - old_s[k]).abs()))
                .fold(0f32, f32::max);
            assert!(apart < 2e-3, "{shape}: {apart:.2e} from the loop's output");
            assert!(
                got_c
                    .iter()
                    .zip(&old_c)
                    .any(|(a, b)| a.to_bits() != b.to_bits()),
                "{shape}: identical to the loop, so the recurrence did not run"
            );
        }
    }

    /// A modulation the three-term series does not cover keeps the `cos`/`sin` loop, bit for bit:
    /// `hmod` 8 makes the increment `dphi_peak * 7` = 0.18 rad, above `RECURRENCE_MAX_MODULATION`.
    /// A modulation the three-term series does not cover keeps the `cos`/`sin` loop, bit for bit.
    fn assert_libm_loop_kept(hmod: f32) {
        let cfg = GfskCfg {
            sample_rate: 12_000.0,
            samples_per_symbol: 1920,
            bt: 2.0,
            hmod,
            ramp_samples: 240,
        };
        let mut state = 0x9E37_79B9_7F4A_7C15u64;
        let t = pseudo_random_tones(&mut state, 20);
        let n = synth_output_len(t.len(), cfg.samples_per_symbol);
        let (mut got_c, mut got_s) = (vec![0.0f32; n], vec![0.0f32; n]);
        synth_complex_f32_into(&mut got_c, &mut got_s, &t, 1500.0, 1.0, &cfg);
        let (want_c, want_s) = complex_synthesis_with_indexed_dphi(&t, 1500.0, &cfg);
        assert!(
            got_c
                .iter()
                .zip(&want_c)
                .all(|(a, b)| a.to_bits() == b.to_bits())
                && got_s
                    .iter()
                    .zip(&want_s)
                    .all(|(a, b)| a.to_bits() == b.to_bits()),
            "hmod {hmod}: the loop's bits changed"
        );
    }

    /// `hmod` 8 makes the increment `dphi_peak * 7` = 0.18 rad, above `RECURRENCE_MAX_MODULATION`.
    #[test]
    fn complex_synthesis_keeps_the_libm_loop_where_the_series_does_not_reach() {
        assert_libm_loop_kept(8.0);
    }

    /// The bound is on the magnitude: `GfskCfg::hmod` is public and a negative one (the sign of the
    /// modulation reversed) at `-8` is as far outside the series as `+8` (the reviewer's finding).
    #[test]
    fn complex_synthesis_keeps_the_libm_loop_for_a_negative_modulation_too() {
        assert_libm_loop_kept(-8.0);
    }

    #[test]
    fn synth_into_matches_vec_returning_variant() {
        // The caller-buffer API must be byte-identical to the
        // Vec-returning convenience wrapper.
        let cfg = ft8_cfg();
        let tones: [u8; 8] = [0, 1, 7, 3, 4, 5, 6, 2];
        let f0 = 1500.0;
        let amp = 0.7;
        let from_vec = synth_f32(&tones, f0, amp, &cfg);
        let mut into_buf = vec![0.0f32; synth_output_len(tones.len(), cfg.samples_per_symbol)];
        synth_f32_into(&mut into_buf, &tones, f0, amp, &cfg);
        assert_eq!(from_vec, into_buf);
    }

    #[test]
    #[should_panic(expected = "out.len()")]
    fn synth_into_panics_on_wrong_buffer_size() {
        let cfg = ft8_cfg();
        let tones: [u8; 4] = [0, 1, 2, 3];
        let mut buf = vec![0.0f32; 100]; // wrong size
        synth_f32_into(&mut buf, &tones, 1500.0, 1.0, &cfg);
    }
}

#[cfg(test)]
mod stream_tests {
    use super::*;

    /// FT8's own configuration — the one the measurement that
    /// motivated the stream was taken on.
    const FT8: GfskCfg = GfskCfg {
        sample_rate: 12_000.0,
        samples_per_symbol: 1920,
        bt: 2.0,
        hmod: 1.0,
        ramp_samples: 1920 / 8,
    };

    fn tones() -> Vec<u8> {
        // A Costas-ish spread so every tone index is exercised and the
        // pulse overlap has something to do at each boundary.
        (0..79u32).map(|i| ((i * 5 + 3) % 8) as u8).collect()
    }

    /// `gen_ft8wave.f90`, transliterated with its 1-based indices and in
    /// f64: the frequency pulse, the two dummy symbols, the carrier and the
    /// ramp. The synthesiser matched it only to 1.3e-2 while it sampled the
    /// pulse one sample early (#482), which is what this pins.
    #[test]
    fn synth_matches_gen_ft8wave() {
        let t = tones();
        let (nsps, nsym) = (FT8.samples_per_symbol, t.len());
        let fs = f64::from(FT8.sample_rate);
        let pulse: Vec<f64> = (1..=3 * nsps)
            .map(|i| {
                let tt = (i as f64 - 1.5 * nsps as f64) / nsps as f64;
                f64::from(gfsk_pulse(FT8.bt, tt as f32))
            })
            .collect();
        let dphi_peak = 2.0 * core::f64::consts::PI * f64::from(FT8.hmod) / nsps as f64;
        let mut dphi = vec![0f64; (nsym + 2) * nsps];
        for (j, &tone) in t.iter().enumerate() {
            let ib = j * nsps; // `ib=(j-1)*nsps`
            for i in 0..3 * nsps {
                dphi[ib + i] += dphi_peak * pulse[i] * f64::from(tone);
            }
        }
        for i in 0..2 * nsps {
            dphi[i] += dphi_peak * f64::from(t[0]) * pulse[nsps + i];
            dphi[nsym * nsps + i] += dphi_peak * f64::from(t[nsym - 1]) * pulse[i];
        }
        let f0 = 1_500.0;
        let (mut phi, nwave) = (0f64, nsym * nsps);
        let mut want = vec![0f64; nwave];
        for (k, w) in want.iter_mut().enumerate() {
            *w = phi.sin();
            phi += dphi[k + nsps] + 2.0 * core::f64::consts::PI * f0 / fs;
        }
        let got = synth_f32(&t, f0 as f32, 1.0, &FT8);
        let nramp = FT8.ramp_samples;
        let worst = (nramp..nwave - nramp)
            .map(|k| (f64::from(got[k]) - want[k]).abs())
            .fold(0f64, f64::max);
        assert!(
            worst < 2e-3,
            "worst |error| {worst:.3e} away from the ramps"
        );
    }

    /// **The stream is the same waveform.** Not "close enough": the
    /// Gaussian overlap, the dummy ramp symbols and the half-cosine
    /// envelope all have to survive being produced a chunk at a time,
    /// and the phasor has to track a `sin` it never calls.
    #[test]
    fn stream_matches_the_reference_synthesiser() {
        let t = tones();
        let reference = synth_f32(&t, 1_500.0, 1.0, &FT8);
        let mut stream = GfskStream::new(&t, 1_500.0, &FT8);
        let mut got = vec![0f32; reference.len()];
        // Deliberately awkward chunking: 20 ms is what `tx::play`
        // sends, and a ragged first chunk proves the state carries.
        let mut at = 0usize;
        for chunk in [7usize, 240, 1, 1920, 240].into_iter().cycle() {
            if at >= got.len() {
                break;
            }
            let end = (at + chunk).min(got.len());
            let n = stream.fill_f32(&mut got[at..end], 1.0);
            assert_eq!(n, end - at, "stream ran short at {at}");
            at = end;
        }
        assert_eq!(stream.remaining(), 0);

        let worst = reference
            .iter()
            .zip(got.iter())
            .map(|(a, b)| (a - b).abs())
            .fold(0.0f32, f32::max);
        // The phasor accumulates where the reference re-derives `sin`
        // from a running scalar, so exact equality is not the claim.
        // 1e-3 of full scale is ~60 dB below the signal and two orders
        // below the quantisation an i16 transmit path applies next.
        assert!(
            worst < 1e-3,
            "stream deviates from the reference by {worst} of full scale"
        );
    }

    /// The envelope is not optional: without it the transmitter keys a
    /// step, and the splatter is the reason WSJT-X ramps at all.
    #[test]
    fn the_ramp_survives_chunking() {
        let t = tones();
        let mut stream = GfskStream::new(&t, 1_500.0, &FT8);
        let mut got = vec![0f32; synth_output_len(t.len(), FT8.samples_per_symbol)];
        let mut at = 0;
        while at < got.len() {
            let end = (at + 240).min(got.len());
            at += stream.fill_f32(&mut got[at..end], 1.0);
        }
        let n = FT8.ramp_samples;
        // First and last samples are inside the ramp's zero end.
        assert!(got[0].abs() < 1e-6, "waveform starts at {}", got[0]);
        assert!(
            got[got.len() - 1].abs() < 0.02,
            "waveform ends at {}",
            got[got.len() - 1]
        );
        // And the middle of the ramp is genuinely attenuated, not just
        // the endpoints.
        let mid_ramp = got[..n].iter().fold(0.0f32, |m, v| m.max(v.abs()));
        let body = got[n..got.len() - n]
            .iter()
            .fold(0.0f32, |m, v| m.max(v.abs()));
        assert!(
            mid_ramp < body,
            "ramp peak {mid_ramp} not below body peak {body}"
        );
    }

    /// i16 without the f32 round trip must land where the f32 path
    /// scaled to i16 would have.
    #[test]
    fn i16_fill_matches_scaling_the_f32_fill() {
        let t = tones();
        let f = synth_f32(&t, 1_500.0, 1.0, &FT8);
        let mut stream = GfskStream::new(&t, 1_500.0, &FT8);
        let mut got = vec![0i16; f.len()];
        let mut at = 0;
        while at < got.len() {
            let end = (at + 960).min(got.len());
            at += stream.fill_i16(&mut got[at..end], 20_000);
        }
        let worst = f
            .iter()
            .zip(got.iter())
            .map(|(a, b)| ((a * 20_000.0) as i32 - *b as i32).abs())
            .max()
            .unwrap_or(0);
        assert!(worst <= 24, "i16 stream differs by {worst} counts");
    }

    #[test]
    fn the_ft4_stream_is_the_batch_in_any_chunks() {
        let cfg = GfskCfg {
            sample_rate: 12_000.0,
            samples_per_symbol: 96,
            bt: 1.0,
            hmod: 1.0,
            ramp_samples: 0,
        };
        let tones: Vec<u8> = (0..103u32).map(|i| ((i * 7 + i / 3) % 4) as u8).collect();
        let mut batch = vec![0.0f32; synth_lead_tail_len(tones.len(), 96)];
        synth_f32_lead_tail_into(&mut batch, &tones, 700.0, 1.0, &cfg);
        let want: Vec<i16> = batch.iter().map(|&x| (x * 14_000.0) as i16).collect();
        for chunks in [&[96usize][..], &[1], &[7, 4099, 3], &[100_000]] {
            let mut st = Ft4I16Stream::new(&tones, 700.0, 14_000.0, &cfg);
            assert_eq!(st.len(), want.len());
            let mut got = Vec::new();
            let mut i = 0;
            while st.remaining() > 0 {
                let mut buf = vec![0i16; chunks[i % chunks.len()]];
                let n = st.fill(&mut buf);
                got.extend_from_slice(&buf[..n]);
                i += 1;
            }
            assert_eq!(got, want, "chunks {chunks:?}");
        }
    }
}
