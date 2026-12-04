//! Successive interference cancellation (SIC) for phase-continuous MFSK.
//!
//! Given a tone sequence plus time/frequency coordinates, reconstructs the
//! ideal IQ waveform, estimates its complex amplitude by least-squares
//! projection onto the received signal, and subtracts a scaled copy in place.
//! Protocol-agnostic — the caller supplies tone sequence, sample rate, tone
//! spacing and timing so the same routine serves FT8/FT4/FT2/FST4.

use alloc::vec;
use alloc::vec::Vec;
use core::f32::consts::PI;
#[cfg(not(feature = "std"))]
#[allow(unused_imports)]
// needed with no std in the graph; a dep linking std (the dev-only rustfft) makes f32's own methods shadow it
use num_traits::Float;

/// Fixed DSP parameters for a single subtraction call.
#[derive(Clone, Copy, Debug)]
pub struct SubtractCfg {
    /// PCM sample rate (Hz), e.g. 12 000 for the WSJT pipeline.
    pub sample_rate: f32,
    /// Tone spacing (Hz). FT8 = 6.25, FT4 = 20.833, …
    pub tone_spacing_hz: f32,
    /// Samples per FT symbol at `sample_rate`. FT8 = 1920, FT4 = 576, …
    pub samples_per_symbol: usize,
    /// Frame origin offset within the slot buffer, seconds. WSJT convention
    /// places `t = 0` of the transmitted frame at 0.5 s for FT8, 0.5 s for
    /// FT4 as well — so typically 0.5.
    pub base_offset_s: f32,
    /// GFSK pulse-shaping parameters. `Some` → match real WSJT-style
    /// transmissions (FT8 BT=2.0, FT4 BT=2.0, FST4 BT=1.0). `None` → use
    /// abrupt phase transitions; reference will not match real signals
    /// — only retained for non-GFSK protocols and round-trip tests.
    pub gfsk: Option<GfskParams>,
}

/// Subset of [`crate::engine::dsp::gfsk::GfskCfg`] needed to shape the
/// subtract reference. `sample_rate` and `samples_per_symbol` are
/// already on `SubtractCfg` so we only carry the GFSK-specific knobs.
#[derive(Clone, Copy, Debug)]
pub struct GfskParams {
    /// Bandwidth-time product. FT8/FT4 use 2.0.
    pub bt: f32,
    /// Modulation index. 1.0 for FT8.
    pub hmod: f32,
    /// Cosine ramp length at start/end (samples). FT8 uses `nsps / 8`.
    pub ramp_samples: usize,
    /// The transmitted frame carries a ramp symbol before its first tone symbol and after its last: FT4
    /// (`gen_ft4wave`; `subtractft4.f90` builds `cref` over `(103 + 2) * nsps` samples from
    /// `nstart = dt * 12000 + 1 - nsps`). With `true`, the reference is `synth_complex_f32_lead_tail_into`'s
    /// and `ramp_samples` is not read; with `false` it is `gen_ft8wave`'s form (FT8).
    pub frame_ramp: bool,
}

impl SubtractCfg {
    /// Samples of the transmitted frame before its first tone symbol.
    fn lead_samples(&self) -> usize {
        usize::from(self.gfsk.is_some_and(|g| g.frame_ramp)) * self.samples_per_symbol
    }

    /// Samples of the reference for `ntones` tone symbols, ramp symbols included.
    fn frame_len(&self, ntones: usize) -> usize {
        ntones * self.samples_per_symbol + 2 * self.lead_samples()
    }

    /// Where the reference starts in the audio, samples (negative: before it), for a signal whose tones
    /// start at `base_offset_s + dt_sec`.
    fn frame_start(&self, dt_sec: f32) -> i64 {
        ((self.base_offset_s + dt_sec) * self.sample_rate).round() as i64
            - self.lead_samples() as i64
    }
}

/// Generate phase-continuous cosine/sine references for a symbol stream.
///
/// Returns `(w_cos, w_sin)` each of length [`SubtractCfg::frame_len`]`(tones.len())`: `tones.len() *
/// cfg.samples_per_symbol`, plus a ramp symbol each side when `GfskParams::frame_ramp`.
/// `freq_hz` is the carrier of tone 0.
///
/// When `cfg.gfsk` is `Some`, the references are GFSK-shaped (matches
/// the actual transmitted FT8/FT4 waveform — required for any subtract
/// against real WSJT-style signals). Otherwise the legacy abrupt
/// per-symbol frequency switching is used.
fn generate_iq(tones: &[u8], freq_hz: f32, cfg: &SubtractCfg) -> (Vec<f32>, Vec<f32>) {
    let n = cfg.frame_len(tones.len());
    if let Some(g) = cfg.gfsk {
        let gfsk_cfg = crate::engine::dsp::gfsk::GfskCfg {
            sample_rate: cfg.sample_rate,
            samples_per_symbol: cfg.samples_per_symbol,
            bt: g.bt,
            hmod: g.hmod,
            ramp_samples: g.ramp_samples,
        };
        let mut w_cos = vec![0.0f32; n];
        let mut w_sin = vec![0.0f32; n];
        if g.frame_ramp {
            crate::engine::dsp::gfsk::synth_complex_f32_lead_tail_into(
                &mut w_cos, &mut w_sin, tones, freq_hz, 1.0, &gfsk_cfg,
            );
        } else {
            crate::engine::dsp::gfsk::synth_complex_f32_into(
                &mut w_cos, &mut w_sin, tones, freq_hz, 1.0, &gfsk_cfg,
            );
        }
        return (w_cos, w_sin);
    }
    let mut w_cos = vec![0.0f32; n];
    let mut w_sin = vec![0.0f32; n];
    // The transmitter's own phase accumulator (`cpfsk`), so the waveform rebuilt
    // here is the one `cpfsk::synth_f32_into` sent, not a second copy of its loop.
    // That phase is an `engine::dsp::nco::Nco` turn count now (it was an `f32` wrapped at ±2π,
    // where this one wrapped at +π), advanced before the sample as the Modulator does, so the
    // reference is a sample and a constant phase from the old one, which the least-squares fit
    // absorbs. Only WSPR's `internal-testing` second SIC layer (`wspr::decode`) and tests
    // reach this branch (#425).
    crate::engine::dsp::cpfsk::for_each_phase(
        tones,
        cfg.samples_per_symbol,
        freq_hz,
        cfg.tone_spacing_hz,
        cfg.sample_rate,
        |i, nco| {
            let phase = nco.phase();
            w_cos[i] = phase.cos();
            w_sin[i] = phase.sin();
        },
    );
    (w_cos, w_sin)
}

/// LS amplitude magnitude for a candidate `(freq_hz, dt_sec)`. Returns
/// `sqrt(a² + b²)` where `(a, b)` are the cos/sin LS projections of
/// `audio` onto the GFSK reference at `freq_hz`. Higher = closer match.
///
/// `refine_freq` no longer calls this directly (see
/// [`ls_amp_mag_tweaked`]) — kept `#[cfg(test)]`-only as the frozen,
/// trusted full-resynthesis reference its differential test compares
/// against.
#[cfg(test)]
fn ls_amp_mag(audio: &[i16], tones: &[u8], freq_hz: f32, dt_sec: f32, cfg: &SubtractCfg) -> f32 {
    let (w_cos, w_sin) = generate_iq(tones, freq_hz, cfg);
    let signed_start = cfg.frame_start(dt_sec);
    let (audio_off, ref_off) = if signed_start < 0 {
        (0usize, (-signed_start) as usize)
    } else {
        (signed_start as usize, 0usize)
    };
    if ref_off >= w_cos.len() {
        return 0.0;
    }
    let len = (w_cos.len() - ref_off).min(audio.len().saturating_sub(audio_off));
    if len == 0 {
        return 0.0;
    }
    let (mut na, mut nb, mut da, mut db) = (0.0f64, 0.0f64, 0.0f64, 0.0f64);
    for i in 0..len {
        let rx = audio[audio_off + i] as f64;
        let c = w_cos[ref_off + i] as f64;
        let s = w_sin[ref_off + i] as f64;
        na += rx * c;
        nb += rx * s;
        da += c * c;
        db += s * s;
    }
    let a = if da > 0.0 { na / da } else { 0.0 };
    let b = if db > 0.0 { nb / db } else { 0.0 };
    ((a * a + b * b) as f32).sqrt()
}

/// Number of samples between rotor-magnitude renormalizations in
/// [`ls_amp_mag_tweaked`]'s incremental NCO. Bounds f32 rounding drift
/// over the ~60k (FT4, ramp symbols included) / ~334k (FT8) sample buffers `refine_freq`
/// sweeps; cheap relative to the multiply-adds it guards (one `norm()`
/// + divide every 256 samples).
const NCO_RESYNC_SAMPLES: usize = 256;

/// Same LS amplitude magnitude as [`ls_amp_mag`], but takes a
/// precomputed carrier-free (`freq_hz = 0.0`) reference phasor
/// `(base_cos, base_sin)` and applies `freq_hz` via a cheap per-sample
/// NCO rotation instead of resynthesizing the whole GFSK waveform.
///
/// Valid because `generate_iq`'s carrier term is added *uniformly* to
/// every entry of its internal phase-rate array before integration, so
/// `phi(k; f0) = phi_mod(k) + k · (2π · f0 · dt)` — i.e. any carrier
/// just adds a pure linear phase ramp on top of the carrier-free
/// (tone-modulation-only) phase `phi_mod(k)` that `base_cos`/`base_sin`
/// already encode. Rotating by that ramp via `nco(k) = exp(j · k · 2π ·
/// f0 · dt)` and combining via the angle-addition identities
/// (`cos(a+b)`, `sin(a+b)`) reproduces `generate_iq(tones, f0, cfg)`
/// without repeating its `O(nsym · pulse_len)` Gaussian-pulse
/// convolution or its `O(nwave)` `sin`/`cos` integration — both
/// independent of `f0`, and (measured) the dominant cost of
/// `refine_freq`'s ~50-100-point frequency grid search (issue #182:
/// FT4's `decode_frame_subtract` regressed from 48.8ms to ~530ms after
/// issues #178-180 wired `refine_freq` into FT4's subtract path; ~35ms
/// of that was this resynthesis, repeated per real decode).
fn ls_amp_mag_tweaked(
    audio: &[i16],
    base_cos: &[f32],
    base_sin: &[f32],
    freq_hz: f32,
    dt_sec: f32,
    dt: f32,
    cfg: &SubtractCfg,
) -> f32 {
    let signed_start = cfg.frame_start(dt_sec);
    let (audio_off, ref_off) = if signed_start < 0 {
        (0usize, (-signed_start) as usize)
    } else {
        (signed_start as usize, 0usize)
    };
    if ref_off >= base_cos.len() {
        return 0.0;
    }
    let len = (base_cos.len() - ref_off).min(audio.len().saturating_sub(audio_off));
    if len == 0 {
        return 0.0;
    }

    let step_phase = 2.0 * PI * freq_hz * dt;
    let (step_cos, step_sin) = (step_phase.cos(), step_phase.sin());
    // Seed the rotor at absolute index `ref_off` (one trig call), then
    // advance it by incremental complex multiply — matching the
    // absolute-index carrier phase `generate_iq(tones, freq_hz, cfg)`
    // would have produced at the same position.
    let seed_phase = step_phase * ref_off as f32;
    let (mut nco_re, mut nco_im) = (seed_phase.cos(), seed_phase.sin());

    let (mut na, mut nb, mut da, mut db) = (0.0f64, 0.0f64, 0.0f64, 0.0f64);
    for i in 0..len {
        let bc = base_cos[ref_off + i];
        let bs = base_sin[ref_off + i];
        let c = bc * nco_re - bs * nco_im;
        let s = bs * nco_re + bc * nco_im;

        let rx = audio[audio_off + i] as f64;
        na += rx * c as f64;
        nb += rx * s as f64;
        da += (c * c) as f64;
        db += (s * s) as f64;

        let (new_re, new_im) = (
            nco_re * step_cos - nco_im * step_sin,
            nco_re * step_sin + nco_im * step_cos,
        );
        nco_re = new_re;
        nco_im = new_im;
        if (i + 1) % NCO_RESYNC_SAMPLES == 0 {
            let norm = (nco_re * nco_re + nco_im * nco_im).sqrt();
            if norm > f32::EPSILON {
                nco_re /= norm;
                nco_im /= norm;
            }
        }
    }
    let a = if da > 0.0 { na / da } else { 0.0 };
    let b = if db > 0.0 { nb / db } else { 0.0 };
    ((a * a + b * b) as f32).sqrt()
}

/// Refine the carrier frequency around `freq_hz_init` by grid search,
/// returning the freq that maximises the LS amplitude magnitude of the
/// GFSK reference vs `audio`.
///
/// This compensates for mfsk-core's bin-resolution coarse_sync output:
/// at NFFT_SPEC=4096 / 12 kHz the carrier is reported on a 2.93 Hz grid,
/// but real signals routinely sit ±0.5..3 Hz off-bin. Over a 12.7 s FT8
/// frame even 1 Hz of error accumulates ~25π rad of phase rotation,
/// enough to wipe out a constant-amplitude LS projection — so subtract
/// can't actually remove the signal until the freq is refined.
///
/// `radius_hz` is the half-window (recommend 2.5 Hz to cover one bin
/// either side); `step_hz` is the grid resolution (0.1 Hz works on
/// host f32, embedded paths may use coarser steps for speed).
///
/// Mirrors WSJT-X's `ft8b.f90` `sync8d` + `ctwk` step (32-element
/// twiddle table over ±2.5 Hz). Builds the carrier-free GFSK reference
/// once (`ls_amp_mag_tweaked`) rather than resynthesizing it at every
/// grid step — see that function's doc comment for why this is safe.
pub fn refine_freq(
    audio: &[i16],
    tones: &[u8],
    freq_hz_init: f32,
    dt_sec: f32,
    cfg: &SubtractCfg,
    radius_hz: f32,
    step_hz: f32,
) -> f32 {
    debug_assert!(cfg.gfsk.is_some(), "refine_freq requires GFSK shaping");
    let (base_cos, base_sin) = generate_iq(tones, 0.0, cfg);
    let dt = 1.0 / cfg.sample_rate;
    let mut best_freq = freq_hz_init;
    let mut best_amp =
        ls_amp_mag_tweaked(audio, &base_cos, &base_sin, freq_hz_init, dt_sec, dt, cfg);
    let mut df = -radius_hz;
    while df <= radius_hz {
        if df.abs() > f32::EPSILON {
            let a = ls_amp_mag_tweaked(
                audio,
                &base_cos,
                &base_sin,
                freq_hz_init + df,
                dt_sec,
                dt,
                cfg,
            );
            if a > best_amp {
                best_amp = a;
                best_freq = freq_hz_init + df;
            }
        }
        df += step_hz;
    }
    best_freq
}

/// A sample the subtraction can read and write: `i16` (the boards' and the cells' buffers; a result is truncated toward
/// zero and clamped, as always) or `f32` (`subtractft8.f90`'s `dd` is `real`: no rounding between two subtractions).
pub trait Pcm: Copy + Default + Send + Sync + 'static {
    /// The sample as `f32`.
    fn load(self) -> f32;
    /// A computed value stored back.
    fn store(v: f32) -> Self;
}

impl Pcm for i16 {
    #[inline]
    fn load(self) -> f32 {
        self as f32
    }
    #[inline]
    fn store(v: f32) -> Self {
        v.clamp(-32_768.0, 32_767.0) as i16
    }
}

impl Pcm for f32 {
    #[inline]
    fn load(self) -> f32 {
        self
    }
    #[inline]
    fn store(v: f32) -> Self {
        v
    }
}

/// WSJT-X-style channel-aware subtract.
///
/// Estimates a **time-varying** complex amplitude `cfilt(t) = LPF[audio(t) *
/// conjg(cref(t))]` instead of a single global LS amplitude, then
/// subtracts `2 * Re[cfilt * cref]` sample-by-sample. The LPF tracks
/// channel fading (QSB) and slow phase drift that defeat the
/// constant-amplitude path in [`subtract_tones`].
///
/// Mirrors `WSJT-X/lib/ft8/subtractft8.f90` / `lib/ft4/subtractft4.f90`.
/// The LPF kernel is a cosine² window of length `2 * lpf_half + 1`.
/// WSJT-X uses `lpf_half = 2000` for FT8 (NFILT=4000) and `700` for
/// FT4 (NFILT=1400).
///
/// `endcorrection` mirrors WSJT-X's per-protocol choice: `subtractft8.f90`
/// boosts the near-edge (within `lpf_half` samples of the frame start/end)
/// LPF estimate to compensate for the truncated filter response there;
/// `subtractft4.f90` does not. Pass `true` for FT8, `false` for FT4.
///
/// # Cost
///
/// With the `fft-rustfft` feature (host), this runs WSJT-X's own
/// algorithm: one forward + inverse FFT of the full audio length per
/// call, against a filter-response FFT that's computed once and
/// cached (`OnceLock`) — matching `subtractft8.f90`'s `first`-gated
/// `cw` setup. O(N log N) instead of the O(`lpf_half` × NFRAME) direct
/// convolution (~608 M MACs / ~300 ms per call for FT8 on host —
/// measured as the dominant cost of `decode_block`'s multi-pass
/// subtract loop on busy-band recordings before this fix).
///
/// Without `fft-rustfft` (embedded / fixed-point, `no_std`) this falls
/// back to the direct time-domain convolution — unchanged from before
/// this function gained the FFT fast path. No embedded caller
/// currently invokes this function: `decode_block`'s embedded
/// (`not(fft-rustfft)`) variant of `decode_block_multipass` has no
/// subtract loop at all (single-pass, no SIC), so the fallback exists
/// only for other `no_std` callers (if any) and to keep the function
/// universally available.
///
/// # Requirements
///
/// Works for both GFSK (FT8/FT4 — `cfg.gfsk = Some`) and continuous-
/// phase MSK / abrupt-tone (WSPR — `cfg.gfsk = None`) modulations.
/// The reference is built via `generate_iq`, which dispatches on
/// `cfg.gfsk`.
pub fn subtract_tones_lpf<S: Pcm>(
    audio: &mut [S],
    tones: &[u8],
    freq_hz: f32,
    dt_sec: f32,
    cfg: &SubtractCfg,
    lpf_half: usize,
    endcorrection: bool,
) {
    #[cfg(feature = "fft-rustfft")]
    {
        fft_lpf::subtract_tones_lpf_fft(
            audio,
            tones,
            freq_hz,
            dt_sec,
            cfg,
            lpf_half,
            endcorrection,
        );
    }
    #[cfg(not(feature = "fft-rustfft"))]
    {
        let _ = endcorrection;
        subtract_tones_lpf_direct(audio, tones, freq_hz, dt_sec, cfg, lpf_half);
    }
}

/// `subtractft8.f90`'s `lrefinedt=.true.` subtract: probes a small
/// range of `dt` offsets around `dt_sec` and subtracts at whichever one
/// leaves the least residual energy in the signal's own tone band,
/// instead of trusting `dt_sec` exactly. See the private
/// `fft_lpf::subtract_tones_lpf_refine_dt_fft` (this function's
/// `fft-rustfft` backend) for the full port of WSJT-X's `sqf`/`peakup`
/// search.
///
/// Intended for subtracting candidates whose `dt` hasn't been through a
/// full decode pass yet — e.g. issue #180's staged-checkpoint SIC,
/// which (like `ft8_decode.f90`'s own early-decode-and-subtract
/// checkpoints) subtracts still-early candidates before the harder,
/// final search runs. Use plain [`subtract_tones_lpf`] once a
/// candidate's `dt` is already the final decode's own value
/// (`ft8b.f90:474`'s `lrefinedt=.false.` case).
///
/// Without `fft-rustfft` this falls back to the plain (non-refining)
/// direct-convolution subtract — the dt-search itself needs the
/// in-band-power FFT metric, which the `no_std` direct path has no
/// cheap equivalent for, and (per [`subtract_tones_lpf`]'s doc comment)
/// no embedded caller uses either path today.
pub fn subtract_tones_lpf_refine_dt<S: Pcm>(
    audio: &mut [S],
    tones: &[u8],
    freq_hz: f32,
    dt_sec: f32,
    cfg: &SubtractCfg,
    lpf_half: usize,
    endcorrection: bool,
) {
    #[cfg(feature = "fft-rustfft")]
    {
        fft_lpf::subtract_tones_lpf_refine_dt_fft(
            audio,
            tones,
            freq_hz,
            dt_sec,
            cfg,
            lpf_half,
            endcorrection,
        );
    }
    #[cfg(not(feature = "fft-rustfft"))]
    {
        let _ = endcorrection;
        subtract_tones_lpf_direct(audio, tones, freq_hz, dt_sec, cfg, lpf_half);
    }
}

/// Direct time-domain convolution fallback for `no_std` / non-`fft-rustfft`
/// builds. See [`subtract_tones_lpf`]'s doc comment for when this is used.
#[cfg(not(feature = "fft-rustfft"))]
fn subtract_tones_lpf_direct<S: Pcm>(
    audio: &mut [S],
    tones: &[u8],
    freq_hz: f32,
    dt_sec: f32,
    cfg: &SubtractCfg,
    lpf_half: usize,
) {
    let nframe = cfg.frame_len(tones.len());
    let (cref_re, cref_im) = generate_iq(tones, freq_hz, cfg);

    let signed_start = cfg.frame_start(dt_sec);
    let (audio_off, ref_off) = if signed_start < 0 {
        (0usize, (-signed_start) as usize)
    } else {
        (signed_start as usize, 0usize)
    };
    if ref_off >= nframe {
        return;
    }
    let len = (nframe - ref_off).min(audio.len().saturating_sub(audio_off));
    if len == 0 {
        return;
    }

    // camp(t) = audio(t) * conjg(cref(t)) = audio*(cref_re - j*cref_im)
    let mut camp_re = vec![0.0f32; len];
    let mut camp_im = vec![0.0f32; len];
    for i in 0..len {
        let rx = audio[audio_off + i].load();
        camp_re[i] = rx * cref_re[ref_off + i];
        camp_im[i] = -rx * cref_im[ref_off + i];
    }

    // Cosine² LPF kernel of length 2*lpf_half + 1, normalized so sum = 1.
    // Argument spans -pi/2..=pi/2 (NFILT = 2*lpf_half), matching
    // subtractft8.f90's `cos(pi*j/NFILT)**2` — see `fft_lpf::normalized_kernel`'s
    // doc comment (issue #180) for why the divisor must be `2*lpf_half`, not
    // `lpf_half`.
    let nk = 2 * lpf_half + 1;
    let nfilt = 2.0 * lpf_half as f32;
    let mut kern = vec![0.0f32; nk];
    let mut sumw = 0.0f32;
    for j in 0..nk {
        let x = (j as f32 - lpf_half as f32) * PI / nfilt;
        let w = x.cos().powi(2);
        kern[j] = w;
        sumw += w;
    }
    for w in kern.iter_mut() {
        *w /= sumw;
    }

    // Direct convolution: cfilt[i] = sum_k kern[k] * camp[i + k - lpf_half],
    // clamping out-of-range indices to nearest edge (effectively reflecting
    // the truncated filter response — WSJT-X uses an explicit
    // `endcorrection` factor for the same effect).
    let mut cfilt_re = vec![0.0f32; len];
    let mut cfilt_im = vec![0.0f32; len];
    for i in 0..len {
        let (mut sr, mut si, mut sw) = (0.0f32, 0.0f32, 0.0f32);
        let lo = (i as i64 - lpf_half as i64).max(0) as usize;
        let hi = (i + lpf_half + 1).min(len);
        for j in lo..hi {
            let k = j as i64 - i as i64 + lpf_half as i64;
            if k < 0 || k as usize >= nk {
                continue;
            }
            let w = kern[k as usize];
            sr += w * camp_re[j];
            si += w * camp_im[j];
            sw += w;
        }
        // End correction: renormalize for the truncated filter window.
        if sw > f32::EPSILON {
            cfilt_re[i] = sr / sw;
            cfilt_im[i] = si / sw;
        }
    }

    // Subtract: audio[i] -= 2 * Re[cfilt(t) * cref(t)]
    //         = 2 * (cfilt_re * cref_re - cfilt_im * cref_im)
    for i in 0..len {
        let cr = cref_re[ref_off + i];
        let ci = cref_im[ref_off + i];
        let sub = 2.0 * (cfilt_re[i] * cr - cfilt_im[i] * ci);
        let v = audio[audio_off + i].load() - sub;
        audio[audio_off + i] = S::store(v);
    }
}

/// FFT-based fast convolution for [`subtract_tones_lpf`], mirroring
/// `WSJT-X/lib/ft8/subtractft8.f90` / `lib/ft4/subtractft4.f90`'s own
/// `cw`-cached frequency-domain LPF exactly (not just "an" FFT
/// convolution — the same algorithm, same normalization, same
/// end-correction).
#[cfg(feature = "fft-rustfft")]
mod fft_lpf {
    use super::{Pcm, SubtractCfg, generate_iq};
    use core::f32::consts::PI;
    use rustfft::FftPlanner;
    use rustfft::num_complex::Complex32;
    use std::sync::{Arc, Mutex, OnceLock};
    use std::vec;
    use std::vec::Vec;

    /// Cached filter-response FFT, keyed by `(nfft, lpf_half)`. WSJT-X
    /// builds this once per program run (`first`/`save` in the
    /// Fortran); we build it once per distinct `(nfft, lpf_half)` pair
    /// seen (in practice exactly one for FT8, one for FT4) and reuse
    /// it for every subtract call after that.
    struct CachedWindow {
        nfft: usize,
        lpf_half: usize,
        cw: std::sync::Arc<Vec<Complex32>>,
    }

    static WINDOW_CACHE: OnceLock<Mutex<Vec<CachedWindow>>> = OnceLock::new();

    /// Cosine² LPF kernel of length `2*lpf_half+1`, normalised so the
    /// weights sum to 1. Shared by the window-FFT builder and the
    /// end-correction computation — both need the same un-FFT'd taps.
    ///
    /// `subtractft8.f90`/`subtractft4.f90`: `window(j) = cos(pi*j/NFILT)**2`
    /// for `j` in `-NFILT/2 ..= NFILT/2`, where `NFILT = 2*lpf_half` — i.e.
    /// the cosine argument spans `-pi/2 ..= pi/2` (a single taper, 1 at the
    /// centre, 0 at the edges). A prior version of this function divided
    /// by `lpf_half` instead of `2*lpf_half` (`NFILT`), doubling the
    /// argument to `-pi ..= pi`: `cos²` at that range is *not* monotonic
    /// (it dips to 0 at the quarter points and rises back to 1 at the
    /// true edges), so the kernel that shipped was two humps with a null
    /// between them, not a lowpass at all — full-weight was given to
    /// samples `lpf_half` away (166 ms, for FT8's `lpf_half=2000`), same
    /// as the centre sample. See issue #180.
    fn normalized_kernel(lpf_half: usize) -> Vec<f32> {
        let nk = 2 * lpf_half + 1;
        let nfilt = 2.0 * lpf_half as f32;
        let mut kern = vec![0.0f32; nk];
        let mut sumw = 0.0f32;
        for (j, k) in kern.iter_mut().enumerate() {
            let x = (j as f32 - lpf_half as f32) * PI / nfilt;
            let w = x.cos().powi(2);
            *k = w;
            sumw += w;
        }
        for w in kern.iter_mut() {
            *w /= sumw;
        }
        kern
    }

    /// `cw` from `subtractft8.f90`: the cosine² window placed at its
    /// circular delay positions (tap for relative offset `m` goes at
    /// index `m mod nfft`, matching Fortran's `cshift(cw, NFILT/2+1)`
    /// applied to a window initially placed at `cw(1:NFILT+1)`), FFT'd
    /// once, scaled by `1/nfft` (WSJT-X's `fac`) so the un-normalised
    /// forward/inverse FFT pair used per call needs no further scaling.
    fn cached_window_fft(nfft: usize, lpf_half: usize) -> std::sync::Arc<Vec<Complex32>> {
        let cache = WINDOW_CACHE.get_or_init(|| Mutex::new(Vec::new()));
        {
            let guard = cache.lock().unwrap();
            if let Some(e) = guard
                .iter()
                .find(|e| e.nfft == nfft && e.lpf_half == lpf_half)
            {
                return e.cw.clone();
            }
        }

        let kern = normalized_kernel(lpf_half);
        let mut cw = vec![Complex32::new(0.0, 0.0); nfft];
        for (j, &w) in kern.iter().enumerate() {
            let offset = j as isize - lpf_half as isize; // -lpf_half..=lpf_half
            let idx = offset.rem_euclid(nfft as isize) as usize;
            cw[idx] = Complex32::new(w, 0.0);
        }
        let mut planner = FftPlanner::<f32>::new();
        planner.plan_fft_forward(nfft).process(&mut cw);
        let fac = 1.0 / nfft as f32;
        for c in cw.iter_mut() {
            *c *= fac;
        }

        let arc = std::sync::Arc::new(cw);
        let mut guard = cache.lock().unwrap();
        if let Some(e) = guard
            .iter()
            .find(|e| e.nfft == nfft && e.lpf_half == lpf_half)
        {
            return e.cw.clone();
        }
        guard.push(CachedWindow {
            nfft,
            lpf_half,
            cw: arc.clone(),
        });
        arc
    }

    /// Cached forward/inverse FFT plans, keyed by `nfft`. Same idea as
    /// `cached_window_fft` (and `fill_symbol_spectra.rs`'s
    /// `SYMBOL_FFT_32`): `FftPlanner::plan_fft_{forward,inverse}`
    /// re-derives the same `nfft`-point twiddle tables on every call —
    /// measured at ~2.8 ms/call (vs ~0.7 ms for the FFT itself) for
    /// FT8's `nfft = 180 000`, i.e. plan construction cost ~4x the
    /// actual transform. `subtract_tones_lpf_fft` runs this twice
    /// (forward + inverse) per accepted decode subtracted, so this
    /// dominated the per-call cost even after `cached_window_fft`
    /// removed the filter-response rebuild.
    struct CachedPlans {
        nfft: usize,
        forward: Arc<dyn rustfft::Fft<f32>>,
        inverse: Arc<dyn rustfft::Fft<f32>>,
    }

    static PLAN_CACHE: OnceLock<Mutex<Vec<CachedPlans>>> = OnceLock::new();

    fn cached_plans(nfft: usize) -> (Arc<dyn rustfft::Fft<f32>>, Arc<dyn rustfft::Fft<f32>>) {
        let cache = PLAN_CACHE.get_or_init(|| Mutex::new(Vec::new()));
        {
            let guard = cache.lock().unwrap();
            if let Some(e) = guard.iter().find(|e| e.nfft == nfft) {
                return (e.forward.clone(), e.inverse.clone());
            }
        }

        let mut planner = FftPlanner::<f32>::new();
        let forward = planner.plan_fft_forward(nfft);
        let inverse = planner.plan_fft_inverse(nfft);

        let mut guard = cache.lock().unwrap();
        if let Some(e) = guard.iter().find(|e| e.nfft == nfft) {
            return (e.forward.clone(), e.inverse.clone());
        }
        guard.push(CachedPlans {
            nfft,
            forward: forward.clone(),
            inverse: inverse.clone(),
        });
        (forward, inverse)
    }

    /// Length of the FFT that does the circular convolution for a buffer of `n` samples.
    ///
    /// `subtractft8.f90` uses `NFFT = NMAX = 180 000 = 2^5 3^2 5^4`. On aarch64, rustfft's NEON
    /// path handles the `5^4` poorly: measured on an Apple M-series core, a 180 000-point forward
    /// FFT takes 1.2-1.5 ms and a 196 608-point (`2^16 * 3`) one 0.47 ms, and the FFT pair is 97 %
    /// of a warm `subtract` call there (20 % on x86, where the odd length costs nothing; #761).
    /// So on aarch64 the buffer is zero-padded to [`fast_fft_len`]`(n)`. **A divergence from
    /// `subtractft8.f90`**: the kernel is the same time-domain taps and a longer zero tail only
    /// adds room before the circular wrap. For a full slot (`n = 180 000`, frame 151 680) that is
    /// a difference of float rounding: neither length wraps the ±`lpf_half` kernel onto the frame.
    /// For a buffer no longer than the frame (`n = nframe`) it is more: at `n` the kernel wraps
    /// between the frame's two ends, padded it does not, so aarch64 is the one that matches
    /// WSJT-X there (`NFFT = NMAX` > `NFRAME + NFILT`), and the two targets differ by more than
    /// rounding near those ends. Elsewhere the length is `n`, unchanged and bit-identical.
    pub(super) fn fft_len(n: usize) -> usize {
        if cfg!(target_arch = "aarch64") {
            fast_fft_len(n)
        } else {
            n
        }
    }

    /// The smallest `2^a * m >= n`, `m` in `{1, 3, 5}` (0 for 0): the lengths rustfft's NEON path
    /// is fast at (a pure power of 3, 186 624 for FT8, measured as slow as 180 000). Separate from
    /// [`fft_len`] so every target's tests check it.
    pub(super) fn fast_fft_len(n: usize) -> usize {
        if n == 0 {
            return 0;
        }
        let mut best = usize::MAX;
        let mut p2 = 1usize;
        while p2 < n * 2 {
            for m in [1usize, 3, 5] {
                if p2 * m >= n {
                    best = best.min(p2 * m);
                }
            }
            p2 *= 2;
        }
        best
    }

    /// `(nfft, plan)` for each length [`cached_real_plan`] has planned.
    type RealPlanCache = Mutex<Vec<(usize, Arc<dyn realfft::RealToComplex<f32>>)>>;

    /// A real-input forward FFT plan for `nfft`, planned once per length (planning builds the
    /// twiddle tables, which costs more than a transform; see [`cached_plans`]).
    fn cached_real_plan(nfft: usize) -> Arc<dyn realfft::RealToComplex<f32>> {
        static CACHE: OnceLock<RealPlanCache> = OnceLock::new();
        let cache = CACHE.get_or_init(|| Mutex::new(Vec::new()));
        let mut guard = cache.lock().unwrap();
        if let Some((_, p)) = guard.iter().find(|(n, _)| *n == nfft) {
            return p.clone();
        }
        let plan = realfft::RealFftPlanner::<f32>::new().plan_fft_forward(nfft);
        guard.push((nfft, plan.clone()));
        plan
    }

    /// Per-edge-distance boost factor, `endcorrection(j)` in
    /// `subtractft8.f90` (`j` there is 1-indexed 1..=lpf_half+1; here
    /// `d = j-1` is the 0-indexed distance from the frame edge,
    /// `0..=lpf_half`). Literal port of:
    /// `endcorrection(j) = 1/(1 - sum(window(j-1:NFILT/2))/sumw)`.
    fn end_correction(lpf_half: usize) -> Vec<f32> {
        let kern = normalized_kernel(lpf_half); // already sums to 1
        let nk = kern.len();
        let mut ec = vec![1.0f32; lpf_half + 1];
        for (d, e) in ec.iter_mut().enumerate() {
            let k_from = d + lpf_half; // window(j-1 : NFILT/2), j-1=d
            let s: f32 = kern[k_from..nk].iter().sum();
            *e = 1.0 / (1.0 - s).max(1e-6);
        }
        ec
    }

    /// The two largest buffers one [`apply_with_reference`] call needs, kept per thread (#761): `cfilt`
    /// (`nfft` complex values, 1.44 MB for a slot) and rustfft's scratch (about as large). Allocated per call
    /// they are above glibc's `mmap` threshold unless an earlier `free` of something larger has raised it, and
    /// then every call takes fresh pages and page-faults on all of them: 18 -> 26 ms of a `Fast` decode's 17
    /// subtractions on x86 (59.7 -> 51.1 ms with the threshold fixed above them), which the change of an
    /// unrelated FFT's temporaries (`405f6e08`) was enough to cause. Kept, they are allocated once per thread
    /// and a call overwrites them (`cfilt` is zeroed), so the output does not depend on what was there.
    #[derive(Default)]
    struct Work {
        cfilt: Vec<Complex32>,
        fft: Vec<Complex32>,
    }

    std::thread_local! {
        static WORK: core::cell::RefCell<Work> = core::cell::RefCell::new(Work::default());
    }

    /// Run `f` on this thread's [`Work`]. It is taken out while `f` runs, so a nested call (there is none)
    /// would get an empty one rather than a second borrow; a panic in `f` loses the buffers, not the thread.
    fn with_work<R>(f: impl FnOnce(&mut Work) -> R) -> R {
        let mut work = WORK.with(|w| core::mem::take(&mut *w.borrow_mut()));
        let r = f(&mut work);
        WORK.with(|w| *w.borrow_mut() = work);
        r
    }

    /// `(lpf_half, table)` for each `lpf_half` [`cached_end_correction`] has built.
    type EndCorrectionCache = Mutex<Vec<(usize, Arc<Vec<f32>>)>>;

    /// [`end_correction`] for `lpf_half`, built once per distinct `lpf_half` seen (in practice one for
    /// FT8, one for FT4), as `subtractft8.f90` builds `endcorrection` once (`first`/`save`).
    ///
    /// The table depends on nothing but `lpf_half`, and building it is `lpf_half + 1` sums of up to
    /// `lpf_half + 1` taps each: about two million sequentially dependent f32 adds for FT8's 2000.
    /// It was rebuilt on every call: 0.69 ms of a 2.41 ms `subtract` call, 29 %, measured on x86 with
    /// the FFT pair at 0.48 ms (#761). The same function builds it, so every value is bit-identical
    /// to what each call computed before.
    fn cached_end_correction(lpf_half: usize) -> Arc<Vec<f32>> {
        static CACHE: OnceLock<EndCorrectionCache> = OnceLock::new();
        let cache = CACHE.get_or_init(|| Mutex::new(Vec::new()));
        {
            let guard = cache.lock().unwrap();
            if let Some((_, ec)) = guard.iter().find(|(h, _)| *h == lpf_half) {
                return ec.clone();
            }
        }
        let ec = Arc::new(end_correction(lpf_half));
        let mut guard = cache.lock().unwrap();
        if let Some((_, existing)) = guard.iter().find(|(h, _)| *h == lpf_half) {
            return existing.clone();
        }
        guard.push((lpf_half, ec.clone()));
        ec
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn subtract_tones_lpf_fft<S: Pcm>(
        audio: &mut [S],
        tones: &[u8],
        freq_hz: f32,
        dt_sec: f32,
        cfg: &SubtractCfg,
        lpf_half: usize,
        endcorrection: bool,
    ) {
        apply_at_offset(
            audio,
            tones,
            freq_hz,
            dt_sec,
            cfg,
            lpf_half,
            endcorrection,
            0,
        );
    }

    /// Core of [`subtract_tones_lpf_fft`], with an extra `idt_offset`
    /// (samples at `cfg.sample_rate`) added to the reference alignment
    /// before subtracting. `idt_offset = 0` is byte-identical to the
    /// former single-purpose `subtract_tones_lpf_fft` body. Shared by
    /// the plain subtract and by [`subtract_tones_lpf_refine_dt_fft`]'s
    /// `-90/0/+90`-sample trial search (`subtractft8.f90`'s `sqf`).
    #[allow(clippy::too_many_arguments)]
    fn apply_at_offset<S: Pcm>(
        audio: &mut [S],
        tones: &[u8],
        freq_hz: f32,
        dt_sec: f32,
        cfg: &SubtractCfg,
        lpf_half: usize,
        endcorrection: bool,
        idt_offset: i64,
    ) {
        if is_degenerate(audio.len(), cfg.frame_len(tones.len()), lpf_half) {
            return;
        }
        let (cref_re, cref_im) = generate_iq(tones, freq_hz, cfg);
        apply_with_reference(
            audio,
            &cref_re,
            &cref_im,
            tones.len(),
            dt_sec,
            cfg,
            lpf_half,
            endcorrection,
            idt_offset,
        );
    }

    /// Nothing to subtract: no frame, no audio, or no filter. `apply_at_offset` returns before it
    /// builds a reference in this case, and `generate_iq` refuses an empty tone sequence.
    fn is_degenerate(audio_len: usize, nframe: usize, lpf_half: usize) -> bool {
        nframe == 0 || audio_len.max(nframe) == 0 || lpf_half == 0
    }

    /// [`apply_at_offset`] with the reference waveform given: `cref_re`/`cref_im` are what
    /// `generate_iq` returns for the message and carrier. The reference does not depend on
    /// `idt_offset`, so [`subtract_tones_lpf_refine_dt_fft`]'s four calls build it once.
    #[allow(clippy::too_many_arguments)]
    fn apply_with_reference<S: Pcm>(
        audio: &mut [S],
        cref_re: &[f32],
        cref_im: &[f32],
        ntones: usize,
        dt_sec: f32,
        cfg: &SubtractCfg,
        lpf_half: usize,
        endcorrection: bool,
        idt_offset: i64,
    ) {
        let nframe = cfg.frame_len(ntones);
        // `subtractft8.f90`'s `NFFT = NMAX = 15*12000` (v3.2.0-rc1, lines
        // 10-11) is a *constant*, chosen to be at least `NFRAME`, so
        // `camp`/`cfilt` are always long enough to hold the whole frame and
        // a short `dd` is simply zero-filled. Sizing the FFT from
        // `audio.len()` instead holds that invariant only for a full slot:
        // on a shorter buffer `cfilt` is shorter than `nframe`, and both the
        // camp build (`cfilt[i]`) and the end correction
        // (`cfilt[nframe-1-d]`) then index past its end — which panicked
        // for any `dt` at all on the end-correction path, and for
        // `signed_start < 0` on the camp path (#567).
        //
        // Restoring the invariant also keeps the *values* right, which
        // bounding the loops alone does not. Clamping `i_hi` to the buffer
        // stops the panic but leaves the last `|signed_start|` samples of a
        // late-attached buffer with no subtraction at all, and an FFT
        // shorter than the frame wraps the LPF around its own ends. With
        // `nfft >= nframe` the frame always fits, the circular convolution
        // has room for the kernel, and the existing clamps below are
        // correct exactly as written. A full slot is unaffected: there
        // `audio.len() > nframe` already, so `nfft` does not move (except
        // that `fft_len` pads it on aarch64, where `full_slot_output_is_pinned`
        // allows the rounding that moves; #761). At `nfft == nframe` the
        // kernel does wrap between the frame's ends; see `fft_len`.
        let nfft = audio.len().max(nframe);
        if is_degenerate(audio.len(), nframe, lpf_half) {
            return;
        }

        // `nstart - 1` in WSJT-X's 1-indexed Fortran == `signed_start`
        // here: camp(i) (0-indexed i=0..nframe) reads audio at absolute
        // sample `signed_start + i`, zero when that index is out of
        // bounds (matches `if(j.ge.1.and.j.le.NMAX) camp(i)=...`).
        // `idt_offset` mirrors `subtractft8.f90`'s `sqf(idt)` inner
        // function, which probes `nstart=dt*12000+1+idt`.
        let signed_start = cfg.frame_start(dt_sec) + idt_offset;

        // `j = signed_start + i` is in-bounds (`0..audio.len()`) only for
        // `i` in `i_lo..i_hi` — clamp once instead of re-checking
        // `j >= 0 && j < audio.len()` on every one of the `2 × nframe`
        // iterations below. Out-of-range `i` has nothing to do in either
        // loop (the camp build leaves `cfilt[i]` at its zero-init value;
        // the subtract loop has no `audio[j]` to touch), so clamping the
        // range is a complete substitute for the branch, not just a fast
        // path alongside it. Only non-empty near a slot's start/end.
        let i_lo = (-signed_start).clamp(0, nframe as i64) as usize;
        let i_hi = (audio.len() as i64 - signed_start).clamp(0, nframe as i64) as usize;

        let nfft = fft_len(nfft);
        with_work(|work| {
            let cfilt = &mut work.cfilt;
            cfilt.clear();
            cfilt.resize(nfft, Complex32::new(0.0, 0.0));
            for i in i_lo..i_hi {
                let j = (signed_start + i as i64) as usize;
                let rx = audio[j].load();
                // camp = audio * conjg(cref) = rx*(cref_re - j*cref_im)
                cfilt[i] = Complex32::new(rx * cref_re[i], -rx * cref_im[i]);
            }

            let cw = cached_window_fft(nfft, lpf_half);
            let (forward, inverse) = cached_plans(nfft);
            // `Fft::process` allocates its scratch (about `nfft` complex values) on every call; the
            // same transform on a scratch kept with `cfilt`, so neither is allocated per call.
            let need = forward
                .get_inplace_scratch_len()
                .max(inverse.get_inplace_scratch_len());
            if work.fft.len() < need {
                work.fft.resize(need, Complex32::new(0.0, 0.0));
            }
            let scratch = &mut work.fft[..need];
            forward.process_with_scratch(cfilt, scratch);
            for (c, w) in cfilt.iter_mut().zip(cw.iter()) {
                *c *= *w;
            }
            inverse.process_with_scratch(cfilt, scratch);

            if endcorrection && lpf_half < nframe {
                let ec = cached_end_correction(lpf_half);
                for (d, &factor) in ec.iter().enumerate() {
                    cfilt[d] *= factor;
                    let end_idx = nframe - 1 - d;
                    if end_idx != d {
                        cfilt[end_idx] *= factor;
                    }
                }
            }

            // Subtract: audio[j] -= 2*Re[cfilt(i) * cref(i)] for i=0..nframe,
            // j = signed_start + i (same `i_lo..i_hi` range as the camp build
            // above — identical `j` formula, so identical bounds).
            for i in i_lo..i_hi {
                let j = (signed_start + i as i64) as usize;
                let z = cfilt[i] * Complex32::new(cref_re[i], cref_im[i]);
                let sub = 2.0 * z.re;
                let v = audio[j].load() - sub;
                audio[j] = S::store(v);
            }
        });
    }

    /// In-band residual power after a trial subtraction, `sqq` in
    /// `subtractft8.f90::sqf`. A real-input forward FFT of `audio` (as
    /// `sqf`'s `four2a(...,-1,0)`; a complex FFT of the zero-imaginary
    /// signal until #761) and the sum of `|X(k)|^2` over the bins spanning
    /// `[freq_hz - 1.5*tone_spacing_hz, freq_hz + 8.5*tone_spacing_hz]`
    /// — the candidate's own tone band. Used only to *rank* three trial
    /// offsets against each other.
    ///
    /// As `sqf` does it: `x` is zero and only the frame-aligned samples are
    /// copied (`x(i)=dd(j)` for `i` in `1..nframe`), so this scores the residual
    /// under the frame. Until #780 it scored the whole buffer (marked at the
    /// #761 review, "left as it is: changing it changes results"); the other
    /// signals of the slot added cross terms to the three trials' scores and
    /// moved the parabola's vertex (`test_06` `CQ DG0OFT JO50`'s leftover).
    ///
    /// `nframe` is passed rather than derived so this scores on the same
    /// grid [`apply_at_offset`] subtracted on: `sqf` runs inside the same
    /// fixed-`NFFT` call as the subtract it is scoring, and the bin edges
    /// below (`df = sample_rate / nfft`) would otherwise land differently
    /// from the FFT that produced the residual being measured.
    fn residual_band_power<S: Pcm>(
        audio: &[S],
        nframe: usize,
        signed_start: i64,
        freq_hz: f32,
        tone_spacing_hz: f32,
        sample_rate: f32,
    ) -> f32 {
        let nfft = audio.len().max(nframe);
        if nfft == 0 {
            return 0.0;
        }
        let nfft = fft_len(nfft);
        // A real-input FFT: the audio is real, and `sqf` in `subtractft8.f90` takes it through
        // `four2a(...,-1,0)`, the real transform. Half the work of the complex FFT this ran until
        // #761; the bins differ from it by rounding only, and only bins up to `nfft / 2` exist.
        // Only the frame's own samples (`x=0.; x(i)=dd(j)` for `i=1..nframe` in `sqf`): the rest of
        // the slot is zero in the transform, so the other signals outside the frame add no cross
        // terms to the three trials' scores.
        let mut input = vec![0.0f32; nfft];
        let lo = signed_start.max(0) as usize;
        let hi = ((signed_start + nframe as i64).max(0) as usize).min(audio.len());
        for j in lo..hi {
            input[j] = audio[j].load();
        }
        let mut buf = vec![Complex32::new(0.0, 0.0); nfft / 2 + 1];
        cached_real_plan(nfft)
            .process(&mut input, &mut buf)
            .expect("input is nfft samples, output nfft / 2 + 1 bins");

        let df = sample_rate / nfft as f32;
        // Fortran `ia=(f0-1.5*baud)/df` / `ib=(f0+8.5*baud)/df`: real-to-
        // integer assignment truncates toward zero, not rounds.
        let ia = ((freq_hz - 1.5 * tone_spacing_hz) / df) as i64;
        let ib = ((freq_hz + 8.5 * tone_spacing_hz) / df) as i64;
        let lo = ia.max(0) as usize;
        let hi = (ib.max(0) as usize).min(nfft / 2);
        let mut sqq = 0.0f32;
        for k in lo..=hi {
            let c = buf[k];
            sqq += c.re * c.re + c.im * c.im;
        }
        sqq
    }

    /// `subtractft8.f90`'s `lrefinedt=.true.` path: probes `idt` offsets
    /// of `-90`/`0`/`+90` samples (±7.5 ms at 12 kHz) around the
    /// candidate's own `dt_sec`, scores each trial by its resulting
    /// in-band residual power ([`residual_band_power`]), fits a
    /// parabola through the 3 points (`peakup.f90`) and subtracts at
    /// the fitted vertex offset. If the fitted vertex falls outside
    /// `±90` samples (`|dx| > 1.0`), the signal is left untouched —
    /// matching WSJT-X's `if(abs(dx).gt.1.0) return`, which treats that
    /// case as "no acceptable minimum".
    ///
    /// WSJT-X reserves this for its two "early decode, subtract before
    /// the next checkpoint" call sites (`ft8_decode.f90:132`, `:162`) —
    /// candidates whose `dt` hasn't yet had a full decode pass to lock
    /// it down. The single subtract-after-a-confirmed-decode call
    /// (`ft8b.f90:474`) always uses `lrefinedt=.false.` (plain
    /// [`subtract_tones_lpf_fft`]) since that `dt` is already final.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn subtract_tones_lpf_refine_dt_fft<S: Pcm>(
        audio: &mut [S],
        tones: &[u8],
        freq_hz: f32,
        dt_sec: f32,
        cfg: &SubtractCfg,
        lpf_half: usize,
        endcorrection: bool,
    ) {
        const SEARCH_SAMPLES: i64 = 90;

        // The reference does not depend on the offset: build it once for the three trials and the
        // final subtract (it was built four times, 0.69 ms each, #761). A degenerate call builds
        // none and, as `apply_at_offset` does, leaves the audio as it is.
        let reference = (!is_degenerate(audio.len(), cfg.frame_len(tones.len()), lpf_half))
            .then(|| generate_iq(tones, freq_hz, cfg));
        let apply = |buf: &mut [S], offset: i64| {
            if let Some((cref_re, cref_im)) = &reference {
                apply_with_reference(
                    buf,
                    cref_re,
                    cref_im,
                    tones.len(),
                    dt_sec,
                    cfg,
                    lpf_half,
                    endcorrection,
                    offset,
                );
            }
        };

        let trial = |offset: i64| -> Vec<S> {
            let mut copy = audio.to_vec();
            apply(&mut copy, offset);
            copy
        };

        // The three trials share nothing but the read-only audio and reference: each copies the
        // audio, subtracts at its offset and scores the residual (a forward FFT pair and a forward
        // FFT). They run on separate threads when `parallel` is on (each computation is the same,
        // so every sample is bit-identical); the last, best-offset, application needs their
        // scores and stays after. On a 4-core board this takes the 11 FFTs of one call to 5
        // in sequence (#761).
        let frame_len = cfg.frame_len(tones.len());
        let scored = |offset: i64| -> (Vec<S>, f32) {
            let cand = trial(offset);
            let sq = residual_band_power(
                &cand,
                frame_len,
                cfg.frame_start(dt_sec) + offset,
                freq_hz,
                cfg.tone_spacing_hz,
                cfg.sample_rate,
            );
            (cand, sq)
        };
        #[cfg(feature = "parallel")]
        let ((_, sq_m), ((_, sq_p), (cand_0, sq_0))) = rayon::join(
            || scored(-SEARCH_SAMPLES),
            || rayon::join(|| scored(SEARCH_SAMPLES), || scored(0)),
        );
        #[cfg(not(feature = "parallel"))]
        let ((_, sq_m), (_, sq_p), (cand_0, sq_0)) =
            (scored(-SEARCH_SAMPLES), scored(SEARCH_SAMPLES), scored(0));

        // peakup.f90: b=(yp-ym)/2; c=(yp+ym-2*y0)/2; dx=-b/(2*c).
        let b = (sq_p - sq_m) / 2.0;
        let c = (sq_p + sq_m - 2.0 * sq_0) / 2.0;
        if c.abs() < f32::EPSILON {
            // No curvature: fall back to the untried, unshifted subtract
            // rather than leaving the signal untouched.
            audio.copy_from_slice(&cand_0);
            return;
        }
        let dx = -b / (2.0 * c);
        if dx.abs() > 1.0 {
            // No acceptable minimum in range: don't subtract at all.
            return;
        }
        let best_offset = (SEARCH_SAMPLES as f32 * dx).round() as i64;
        apply(audio, best_offset);
    }

    #[cfg(test)]
    mod refine_dt_reference_tests {
        use super::*;
        use crate::engine::dsp::subtract::GfskParams;

        fn ft8_cfg() -> SubtractCfg {
            SubtractCfg {
                sample_rate: 12_000.0,
                tone_spacing_hz: 6.25,
                samples_per_symbol: 1920,
                base_offset_s: 0.5,
                gfsk: Some(GfskParams {
                    bt: 2.0,
                    hmod: 1.0,
                    ramp_samples: 1920 / 8,
                    frame_ramp: false,
                }),
            }
        }

        /// `refine_dt` as it was before the reference was shared: every trial and the final subtract
        /// built the reference themselves, through `apply_at_offset`.
        fn refine_dt_building_the_reference_each_time(
            audio: &mut [i16],
            tones: &[u8],
            freq_hz: f32,
            dt_sec: f32,
            cfg: &SubtractCfg,
            lpf_half: usize,
        ) {
            const SEARCH_SAMPLES: i64 = 90;
            let trial = |offset: i64| -> Vec<i16> {
                let mut copy = audio.to_vec();
                apply_at_offset(
                    &mut copy, tones, freq_hz, dt_sec, cfg, lpf_half, true, offset,
                );
                copy
            };
            let cand_m = trial(-SEARCH_SAMPLES);
            let cand_p = trial(SEARCH_SAMPLES);
            let cand_0 = trial(0);
            let nframe = cfg.frame_len(tones.len());
            let power = |a: &[i16], offset: i64| {
                residual_band_power(
                    a,
                    nframe,
                    cfg.frame_start(dt_sec) + offset,
                    freq_hz,
                    cfg.tone_spacing_hz,
                    cfg.sample_rate,
                )
            };
            let (sq_m, sq_p, sq_0) = (
                power(&cand_m, -SEARCH_SAMPLES),
                power(&cand_p, SEARCH_SAMPLES),
                power(&cand_0, 0),
            );
            let b = (sq_p - sq_m) / 2.0;
            let c = (sq_p + sq_m - 2.0 * sq_0) / 2.0;
            if c.abs() < f32::EPSILON {
                audio.copy_from_slice(&cand_0);
                return;
            }
            let dx = -b / (2.0 * c);
            if dx.abs() > 1.0 {
                return;
            }
            let best_offset = (SEARCH_SAMPLES as f32 * dx).round() as i64;
            apply_at_offset(
                audio,
                tones,
                freq_hz,
                dt_sec,
                cfg,
                lpf_half,
                true,
                best_offset,
            );
        }

        /// A frame at `freq_hz`/`dt_sec` in fixed-seed noise, `len` samples long.
        fn recording(
            tones: &[u8],
            freq_hz: f32,
            dt_sec: f32,
            len: usize,
            cfg: &SubtractCfg,
        ) -> Vec<i16> {
            let (cos, _) = generate_iq(tones, freq_hz, cfg);
            let start = cfg.frame_start(dt_sec);
            let mut state = 0x2545_F491_4F6C_DD1Du64;
            (0..len)
                .map(|i| {
                    state ^= state << 13;
                    state ^= state >> 7;
                    state ^= state << 17;
                    let noise = ((state >> 40) as f32 / (1u64 << 24) as f32 - 0.5) * 30.0;
                    let k = i as i64 - start;
                    let sig = if (0..cos.len() as i64).contains(&k) {
                        3000.0 * cos[k as usize]
                    } else {
                        0.0
                    };
                    (sig + noise).round() as i16
                })
                .collect()
        }

        /// The per-thread work buffers leave no trace: a subtract run after others of other lengths (a
        /// shorter buffer needs a shorter `cfilt`, a longer one a longer) gives the bits a fresh thread gives.
        #[test]
        fn work_buffers_reused_across_calls_leave_no_trace() {
            let cfg = ft8_cfg();
            let mut state = 0x1234_5678_9ABC_DEF1u64;
            let tones: Vec<u8> = (0..79)
                .map(|_| {
                    state ^= state << 13;
                    state ^= state >> 7;
                    state ^= state << 17;
                    (state % 8) as u8
                })
                .collect();
            let run = |len: usize, freq: f32, dt: f32| -> Vec<i16> {
                let mut audio = recording(&tones, freq, dt, len, &cfg);
                subtract_tones_lpf_fft(&mut audio, &tones, freq, dt, &cfg, 2000, true);
                audio
            };
            let fresh = |len: usize, freq: f32, dt: f32| {
                std::thread::scope(|s| s.spawn(|| run(len, freq, dt)).join().unwrap())
            };
            // On this thread, in an order that grows, shrinks and grows the buffers.
            let a = run(180_000, 1500.0, 0.10);
            let b = run(100_000, 900.0, 0.40);
            let c = run(200_000, 1203.7, -0.30);
            let a_again = run(180_000, 1500.0, 0.10);
            assert_eq!(a, a_again, "the same call after others of other lengths");
            assert_eq!(a, fresh(180_000, 1500.0, 0.10), "against a fresh thread");
            assert_eq!(b, fresh(100_000, 900.0, 0.40), "the shorter buffer");
            assert_eq!(c, fresh(200_000, 1203.7, -0.30), "the longer buffer");
            assert_ne!(
                a,
                recording(&tones, 1500.0, 0.10, 180_000, &cfg),
                "the subtract did something"
            );
        }

        /// One reference for the four applications changes no sample: the search lands on the same
        /// offset and the audio comes out the same, on a full slot, on a frame that starts before
        /// the buffer, on a buffer shorter than the frame, and with no filter at all.
        #[test]
        fn one_reference_for_the_trials_leaves_every_sample_as_it_was() {
            let cfg = ft8_cfg();
            let mut state = 0x9E37_79B9_7F4A_7C15u64;
            let tones: Vec<u8> = (0..79)
                .map(|_| {
                    state ^= state << 13;
                    state ^= state >> 7;
                    state ^= state << 17;
                    (state % 8) as u8
                })
                .collect();
            for (len, freq, dt, lpf_half) in [
                (180_000usize, 1500.0f32, 0.10f32, 2000usize),
                (180_000, 1203.7, -0.30, 2000),
                (100_000, 900.0, 0.40, 2000),
                (180_000, 1500.0, 0.10, 0),
            ] {
                let original = recording(&tones, freq, dt, len, &cfg);
                let mut want = original.clone();
                refine_dt_building_the_reference_each_time(
                    &mut want, &tones, freq, dt, &cfg, lpf_half,
                );
                let mut got = original.clone();
                subtract_tones_lpf_refine_dt_fft(&mut got, &tones, freq, dt, &cfg, lpf_half, true);
                assert_eq!(
                    got, want,
                    "len {len}, {freq} Hz, dt {dt}, lpf_half {lpf_half}"
                );
                if lpf_half > 0 {
                    assert_ne!(
                        got, original,
                        "the subtract did something (len {len}, dt {dt})"
                    );
                }
            }
        }
    }

    #[cfg(test)]
    mod end_correction_cache_tests {
        use super::*;

        /// The cache hands back what `end_correction` computes, to the bit, and builds it once.
        #[test]
        fn the_cached_table_is_the_one_end_correction_computes() {
            for lpf_half in [2000usize, 700, 3] {
                let want = end_correction(lpf_half);
                let got = cached_end_correction(lpf_half);
                assert_eq!(got.len(), want.len(), "lpf_half {lpf_half}");
                assert!(
                    got.iter()
                        .zip(&want)
                        .all(|(a, b)| a.to_bits() == b.to_bits()),
                    "lpf_half {lpf_half}: a value differs"
                );
                assert!(
                    Arc::ptr_eq(&got, &cached_end_correction(lpf_half)),
                    "lpf_half {lpf_half}: asked twice, built twice"
                );
            }
        }
    }
}

/// Subtract a tone sequence from `audio` in place, with a fractional gain.
///
/// `gain = 1.0` performs full least-squares subtraction. `gain < 1.0` is
/// useful when the channel is time-varying: over-subtraction would introduce
/// a negative-amplitude residual that poisons subsequent decode passes.
#[inline]
pub fn subtract_tones(
    audio: &mut [i16],
    tones: &[u8],
    freq_hz: f32,
    dt_sec: f32,
    gain: f32,
    cfg: &SubtractCfg,
) {
    let (w_cos, w_sin) = generate_iq(tones, freq_hz, cfg);

    // Signed start (samples). For `dt_sec < -base_offset_s` the FT8 frame
    // begins **before** the audio buffer — the leading portion of the
    // reference falls outside `audio[..]` and must be clipped.
    //
    // Pre-fix: `as usize` saturated negative values to 0, leaving
    // `start = 0` and the entire reference aligned to `audio[0..]`.
    // For e.g. `dt_sec = -0.78` (FT8 reports up to ±2.5 s) this misaligned
    // the reference by 3360 samples → near-zero LS amplitude → effectively
    // no-op subtract on legitimately-decoded signals at large negative DT.
    let signed_start = cfg.frame_start(dt_sec);
    let (audio_off, ref_off) = if signed_start < 0 {
        (0usize, (-signed_start) as usize)
    } else {
        (signed_start as usize, 0usize)
    };
    if ref_off >= w_cos.len() {
        return;
    }
    let len = (w_cos.len() - ref_off).min(audio.len().saturating_sub(audio_off));
    if len == 0 {
        return;
    }

    // Complex least-squares: rx[t] ≈ a·cos(φ(t)) + b·sin(φ(t))
    // cos / sin are near-orthogonal over the full frame so the closed-form
    // per-component projection matches the joint solve to floating-point
    // precision.
    let (num_a, num_b, den_a, den_b) =
        (0..len).fold((0.0f32, 0.0f32, 0.0f32, 0.0f32), |(na, nb, da, db), i| {
            let rx = audio[audio_off + i] as f32;
            let wc = w_cos[ref_off + i];
            let ws = w_sin[ref_off + i];
            (na + rx * wc, nb + rx * ws, da + wc * wc, db + ws * ws)
        });

    let a = if den_a > f32::EPSILON {
        num_a / den_a
    } else {
        0.0
    };
    let b = if den_b > f32::EPSILON {
        num_b / den_b
    } else {
        0.0
    };

    for i in 0..len {
        let sub = gain * (a * w_cos[ref_off + i] + b * w_sin[ref_off + i]);
        let new_val = audio[audio_off + i] as f32 - sub;
        audio[audio_off + i] = new_val.clamp(-32_768.0, 32_767.0) as i16;
    }
}

#[cfg(all(test, feature = "fft-rustfft"))]
mod refine_dt_tests {
    use super::*;
    use crate::engine::dsp::gfsk::{GfskCfg, synth_i16};

    fn ft8_cfg() -> SubtractCfg {
        SubtractCfg {
            sample_rate: 12_000.0,
            tone_spacing_hz: 6.25,
            samples_per_symbol: 1920,
            base_offset_s: 0.5,
            gfsk: Some(GfskParams {
                bt: 2.0,
                hmod: 1.0,
                ramp_samples: 1920 / 8,
                frame_ramp: false,
            }),
        }
    }

    /// Issue #180: when a candidate's reported `dt` is a few ms off from
    /// the signal's true position (as happens with early/coarse
    /// checkpoint-SIC candidates — see `ft8::decode`'s staged-checkpoint
    /// SIC), `subtract_tones_lpf_refine_dt` should leave less residual
    /// energy behind than the plain, non-refining `subtract_tones_lpf`,
    /// by re-searching ±90 samples for the best-cancelling alignment
    /// (mirrors `subtractft8.f90`'s `lrefinedt=.true.` path).
    #[test]
    fn refine_dt_beats_plain_subtract_when_dt_is_off() {
        let cfg = ft8_cfg();
        let gfsk_cfg = GfskCfg {
            sample_rate: cfg.sample_rate,
            samples_per_symbol: cfg.samples_per_symbol,
            bt: cfg.gfsk.unwrap().bt,
            hmod: cfg.gfsk.unwrap().hmod,
            ramp_samples: cfg.gfsk.unwrap().ramp_samples,
        };
        let tones: Vec<u8> = (0..79).map(|k| (k % 8) as u8).collect();
        let freq_hz = 1500.0f32;
        let true_dt_sec = 0.2f32;

        let samples = synth_i16(&tones, freq_hz, 5000, &gfsk_cfg);
        let mut audio = vec![0i16; 180_000];
        let start = ((cfg.base_offset_s + true_dt_sec) * cfg.sample_rate).round() as usize;
        for (i, &s) in samples.iter().enumerate() {
            audio[start + i] = s;
        }

        // Candidate's reported dt is 40 samples (~3.3 ms) off true —
        // within subtractft8.f90's ±90-sample search radius, comparable
        // to the timing slop an early/unrefined checkpoint-SIC candidate
        // can carry.
        let reported_dt_sec = true_dt_sec + 40.0 / cfg.sample_rate;

        let mut audio_plain = audio.clone();
        subtract_tones_lpf(
            &mut audio_plain,
            &tones,
            freq_hz,
            reported_dt_sec,
            &cfg,
            2000,
            true,
        );
        let energy_plain: f64 = audio_plain.iter().map(|&s| (s as f64).powi(2)).sum();

        let mut audio_refined = audio.clone();
        subtract_tones_lpf_refine_dt(
            &mut audio_refined,
            &tones,
            freq_hz,
            reported_dt_sec,
            &cfg,
            2000,
            true,
        );
        let energy_refined: f64 = audio_refined.iter().map(|&s| (s as f64).powi(2)).sum();

        assert!(
            energy_refined < energy_plain,
            "dt-refining subtract left more residual energy ({energy_refined:.0}) than the \
             plain subtract ({energy_plain:.0}) at a 40-sample dt offset"
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// `fast_fft_len` (the aarch64 subtract FFT length, #761) on every target: FT8's full slot and
    /// frame, the edges, and that it is the smallest `2^a * {1, 3, 5}` not below `n`.
    #[cfg(feature = "fft-rustfft")]
    #[test]
    fn fast_fft_len_is_the_next_2a_135() {
        use super::fft_lpf::fast_fft_len;
        assert_eq!(fast_fft_len(0), 0);
        assert_eq!(fast_fft_len(1), 1);
        assert_eq!(fast_fft_len(180_000), 196_608);
        assert_eq!(fast_fft_len(151_680), 163_840);
        assert_eq!(fast_fft_len(196_608), 196_608);
        assert_eq!(fast_fft_len(196_609), 262_144);
        let ok = |v: usize| {
            let mut v = v;
            while v.is_multiple_of(2) {
                v /= 2;
            }
            matches!(v, 1 | 3 | 5)
        };
        for n in 1..5_000usize {
            let f = fast_fft_len(n);
            assert!(f >= n && ok(f), "n={n} -> {f}");
            assert!(
                !(n..f).any(ok),
                "n={n}: a smaller length than {f} qualifies"
            );
        }
    }

    /// Regression test for `subtract_tones` start-clipping with negative DT.
    ///
    /// Pre-fix: `((base_offset_s + dt_sec) * sample_rate) as usize` silently
    /// saturated negative values to 0, leaving the reference misaligned by
    /// thousands of samples — the LS projection then estimated near-zero
    /// amplitude and the subtract was effectively a no-op for any decode
    /// reporting `dt_sec < -base_offset_s`.
    #[test]
    fn subtract_tones_negative_dt_aligns_via_ref_offset() {
        // Fake FT8-shape config: small frame for cheap test.
        // Tests intentionally exercise the abrupt-transition path so audio
        // and reference share identical shape (cleanest > -100 dB drop).
        // The GFSK path is exercised by `tests/ft8_subtract_self_test.rs`.
        let cfg = SubtractCfg {
            sample_rate: 12_000.0,
            tone_spacing_hz: 6.25,
            samples_per_symbol: 1920,
            base_offset_s: 0.5,
            gfsk: None,
        };
        let tones: Vec<u8> = (0..79).map(|k| (k % 8) as u8).collect();
        let (w_cos, _w_sin) = generate_iq(&tones, 1500.0, &cfg);

        // Build audio that starts mid-frame (signal began before sample 0):
        // shift the reference left by 3360 samples and take only the
        // overlapping tail. amplitude = 5000.
        let shift = 3360usize;
        let amp = 5000.0f32;
        let mut audio: Vec<i16> = vec![0i16; 180_000];
        let n = w_cos.len() - shift;
        for i in 0..n.min(audio.len()) {
            audio[i] = (amp * w_cos[shift + i]).clamp(-32_768.0, 32_767.0) as i16;
        }
        let pre_energy: f64 = audio.iter().map(|&s| (s as f64) * (s as f64)).sum();

        // Reported dt corresponds to signal-start at sample -3360, i.e.
        // dt_sec = -3360 / 12_000 = -0.28 → start = (0.5 - 0.28) * 12k = 2640.
        // With shift=3360 the actual signal-start is -3360 from sample 0, so
        // the equivalent decoded dt_sec is (0 - shift) / sample_rate -
        // base_offset_s = -shift/sr - 0.5 = -0.78 (mirroring qso3 CQ F5RXL).
        let dt_sec = -(shift as f32) / cfg.sample_rate - cfg.base_offset_s;
        subtract_tones(&mut audio, &tones, 1500.0, dt_sec, 1.0, &cfg);

        let post_energy: f64 = audio.iter().map(|&s| (s as f64) * (s as f64)).sum();
        let drop_db = 10.0 * (post_energy / pre_energy).log10();

        // With proper alignment: post energy should drop by ≥ 30 dB
        // (clean signal, exact reference match — only quantization noise left).
        assert!(
            drop_db < -30.0,
            "subtract_tones failed to remove signal at dt_sec={dt_sec:.3} \
             (drop only {drop_db:.1} dB; expected < -30 dB). \
             Pre-fix bug: `start as usize` saturated negative to 0."
        );
    }

    /// Sanity: positive DT path also works (regression check).
    #[test]
    fn subtract_tones_positive_dt_works() {
        // Tests intentionally exercise the abrupt-transition path so audio
        // and reference share identical shape (cleanest > -100 dB drop).
        // The GFSK path is exercised by `tests/ft8_subtract_self_test.rs`.
        let cfg = SubtractCfg {
            sample_rate: 12_000.0,
            tone_spacing_hz: 6.25,
            samples_per_symbol: 1920,
            base_offset_s: 0.5,
            gfsk: None,
        };
        let tones: Vec<u8> = (0..79).map(|k| (k % 8) as u8).collect();
        let (w_cos, _) = generate_iq(&tones, 1500.0, &cfg);

        let dt_sec: f32 = 0.2;
        let start = ((cfg.base_offset_s + dt_sec) * cfg.sample_rate).round() as usize;
        let amp = 5000.0f32;
        let mut audio: Vec<i16> = vec![0i16; 180_000];
        for i in 0..w_cos.len() {
            audio[start + i] = (amp * w_cos[i]).clamp(-32_768.0, 32_767.0) as i16;
        }
        let pre: f64 = audio.iter().map(|&s| (s as f64) * (s as f64)).sum();

        subtract_tones(&mut audio, &tones, 1500.0, dt_sec, 1.0, &cfg);
        let post: f64 = audio.iter().map(|&s| (s as f64) * (s as f64)).sum();
        let drop_db = 10.0 * (post / pre).log10();
        assert!(
            drop_db < -30.0,
            "positive-DT subtract drop only {drop_db:.1} dB"
        );
    }

    fn ft4_like_cfg() -> SubtractCfg {
        SubtractCfg {
            sample_rate: 12_000.0,
            tone_spacing_hz: 20.833,
            samples_per_symbol: 576,
            base_offset_s: 0.5,
            gfsk: Some(GfskParams {
                bt: 1.0,
                hmod: 1.0,
                ramp_samples: 576 / 8,
                frame_ramp: true, // as `ft4::decode::FT4_SUBTRACT`
            }),
        }
    }

    fn ft8_like_cfg() -> SubtractCfg {
        SubtractCfg {
            sample_rate: 12_000.0,
            tone_spacing_hz: 6.25,
            samples_per_symbol: 1920,
            base_offset_s: 0.5,
            gfsk: Some(GfskParams {
                bt: 2.0,
                hmod: 1.0,
                ramp_samples: 1920 / 8,
                frame_ramp: false,
            }),
        }
    }

    /// `ls_amp_mag_tweaked`'s NCO-rotation fast path must match
    /// `ls_amp_mag`'s full-resynthesis result (issue #182's FT4
    /// decode-speed fix) within a tight, measured relative tolerance
    /// across both protocols' real `refine_freq` sweep ranges.
    #[test]
    fn ls_amp_mag_tweaked_matches_full_resynthesis() {
        // `ls_amp_mag`'s LS amplitude has a comb of deep nulls a few
        // tenths of a Hz apart (an inherent property of correlating a
        // GFSK reference against itself at a near-but-not-exact carrier,
        // not an artifact of either implementation) where a purely
        // relative-error metric blows up even though the *absolute*
        // discrepancy between the two implementations stays tiny
        // relative to the signal's own amplitude scale. Use a combined
        // absolute-or-relative tolerance, with the absolute floor tied
        // to the known synth amplitude below (measured: away from
        // nulls, relative error is ~0.001-2.3%; at nulls, absolute error
        // stays under ~0.2% of the synth amplitude).
        const AMPLITUDE: f32 = 8000.0;
        const ABS_TOL: f32 = 1e-3 * AMPLITUDE;
        const REL_TOL: f32 = 3e-2;
        let mut max_abs_err = 0.0f32;
        let mut max_rel_err = 0.0f32;

        for (cfg, radius_hz, nsym) in [(ft4_like_cfg(), 5.0f32, 103), (ft8_like_cfg(), 2.5f32, 79)]
        {
            let tones: Vec<u8> = (0..nsym).map(|k| ((k * 3 + 1) % 8) as u8).collect();
            let samples = {
                let n = tones.len() * cfg.samples_per_symbol;
                let mut out = vec![0.0f32; n];
                let gfsk_cfg = crate::engine::dsp::gfsk::GfskCfg {
                    sample_rate: cfg.sample_rate,
                    samples_per_symbol: cfg.samples_per_symbol,
                    bt: cfg.gfsk.unwrap().bt,
                    hmod: cfg.gfsk.unwrap().hmod,
                    ramp_samples: cfg.gfsk.unwrap().ramp_samples,
                };
                crate::engine::dsp::gfsk::synth_f32_into(
                    &mut out, &tones, 1500.0, AMPLITUDE, &gfsk_cfg,
                );
                out
            };
            let offset = (cfg.base_offset_s * cfg.sample_rate) as usize;
            let mut audio = vec![0i16; samples.len() + offset + 4000];
            for (i, &s) in samples.iter().enumerate() {
                audio[offset + i] = s.clamp(-32_768.0, 32_767.0) as i16;
            }

            let (base_cos, base_sin) = generate_iq(&tones, 0.0, &cfg);
            let dt = 1.0 / cfg.sample_rate;

            for dt_sec in [0.0f32, 0.15, -0.2] {
                let mut df = -radius_hz;
                while df <= radius_hz {
                    let freq = 1500.0 + df;
                    let expected = ls_amp_mag(&audio, &tones, freq, dt_sec, &cfg);
                    let actual =
                        ls_amp_mag_tweaked(&audio, &base_cos, &base_sin, freq, dt_sec, dt, &cfg);
                    let abs_err = (actual - expected).abs();
                    let rel_err = abs_err / expected.abs().max(f32::EPSILON);
                    max_abs_err = max_abs_err.max(abs_err);
                    if abs_err > ABS_TOL && rel_err > REL_TOL {
                        panic!(
                            "df={df} dt_sec={dt_sec}: expected={expected} actual={actual} \
                             abs_err={abs_err} (tol {ABS_TOL}) rel_err={rel_err} (tol {REL_TOL})"
                        );
                    }
                    if abs_err > ABS_TOL {
                        // Away from a null (else the ABS_TOL branch above
                        // would have already accepted it) — relative
                        // error is meaningful here.
                        max_rel_err = max_rel_err.max(rel_err);
                    }
                    df += 0.1;
                }
            }
        }
        eprintln!("MEASURED max_abs_err={max_abs_err} max_rel_err (away from nulls)={max_rel_err}");
    }

    /// `refine_freq` must still find the true off-grid carrier after
    /// switching to the NCO-tweaked fast path, not just stay numerically
    /// close to the old per-step resynthesis on average.
    #[test]
    fn refine_freq_finds_true_offgrid_carrier() {
        let cfg = ft4_like_cfg();
        let tones: Vec<u8> = (0..103).map(|k| ((k * 5 + 2) % 8) as u8).collect();
        let freq_hz_init = 1500.0f32;
        let freq_true = freq_hz_init + 1.7;

        let samples = {
            let n = tones.len() * cfg.samples_per_symbol;
            let mut out = vec![0.0f32; n];
            let g = cfg.gfsk.unwrap();
            let gfsk_cfg = crate::engine::dsp::gfsk::GfskCfg {
                sample_rate: cfg.sample_rate,
                samples_per_symbol: cfg.samples_per_symbol,
                bt: g.bt,
                hmod: g.hmod,
                ramp_samples: g.ramp_samples,
            };
            crate::engine::dsp::gfsk::synth_f32_into(
                &mut out, &tones, freq_true, 8000.0, &gfsk_cfg,
            );
            out
        };
        let offset = (cfg.base_offset_s * cfg.sample_rate) as usize;
        let mut audio = vec![0i16; samples.len() + offset + 4000];
        for (i, &s) in samples.iter().enumerate() {
            audio[offset + i] = s.clamp(-32_768.0, 32_767.0) as i16;
        }

        let refined = refine_freq(&audio, &tones, freq_hz_init, 0.0, &cfg, 5.0, 0.1);
        assert!(
            (refined - freq_true).abs() <= 0.1 + 1e-3,
            "refine_freq picked {refined}, expected within 0.1 Hz of true carrier {freq_true}"
        );
    }
}
