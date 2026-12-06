// SPDX-License-Identifier: GPL-3.0-only
//! Wideband complex-IQ front end: one channel out of an IQ stream as the
//! 12 kHz real USB audio every decoder here takes (issue #534, phase 1).
//!
//! No decoder lives here and no device: [`IqToAudio`] is the DSP between
//! "IQ at any integer rate, centred somewhere" and "the audio a
//! transceiver's USB output would have carried for this dial frequency".
//! Feed its output to a `DecodeRequest` (after scaling to `i16`) exactly
//! as a WAV would be.
//!
//! ## Signal path
//!
//! ```text
//! IQ @ Fs ─ mix (dial + 3 kHz → DC) ─ FirStage × k ─ L/M to 12 kHz ─ sharp FIR ─ ×e^{+jπn/2} ─ Re ─ audio @ 12 kHz
//! ```
//!
//! The channel's audio band is shifted so audio 3000 Hz sits at DC, which
//! makes the wanted 0…6 kHz a symmetric ±3 kHz window a complex low-pass can
//! cut. The low-pass passes ±2800 Hz and stops at ±3200 Hz (audio 200 Hz and
//! -200 Hz), so the sideband *below* the dial — which `Re()` would otherwise
//! fold onto the wanted one — is rejected from audio -200 Hz down, and the
//! usable audio starts at about 200 Hz, which is where an SSB receiver's own
//! filter starts. A signal at 0-200 Hz is attenuated, not decoded reliably.
//!
//! **Selectivity: [`REJECT_DB`] (120 dB) everywhere outside the window**,
//! every filter a Kaiser design for it ([`kaiser_order`]). 120 dB is the noise
//! floor of an ideal 16-bit ADC in 2500 Hz at 768 kS/s (−120 dBFS; −108 for 14
//! bits, −96 for 12), so a full-scale interferer leaks no higher than the
//! quietest SDR's own floor; f32 holds it (the arithmetic floor of these FIRs
//! is −136 dBFS). Before #534's channelizer study this path used Blackman
//! windows, which stop at about 74 dB: an interferer 512 Hz below the dial
//! came through at −87 dB.
//!
//! The integer decimation is a cascade of short [`FirStage`]s, each passing
//! ±3.2 kHz and stopping where its aliases would reach the window. A
//! [`PolyphaseResampler`] `L/M` then reaches exactly 12 kHz *complex* from
//! whatever integer rate is left (so any integer `Fs` works as long as `L`
//! stays small, [`IqError::UnsupportedRate`]); it only has to stop at 8.8 kHz,
//! where its aliases land outside the window. The one sharp filter (400 Hz
//! transition) runs last, at 12 kHz, where 120 dB is 237 taps — half the
//! rate, and so half the cost, of running it before the resampler.
//!
//! The FIR stages centre their outputs on the input; the resampler's group
//! delay is a whole number of output samples by construction and is dropped,
//! so audio index 0 is IQ sample 0 (`tests/iq_front_end.rs` checks the DT the
//! decoders report against the WAV path).
//!
//! Gain: a real audio tone that entered the IQ as `A·cos(ωt)·e^{jΩt}`
//! (double sideband, as a real signal mixed up) comes out at `A/2`; an
//! analytic (single sideband) IQ tone of amplitude `A` comes out at `A`.
//! Decoders here are scale-free, so this only matters when converting to `i16`.
//!
//! `IqReceiver` (needs an FFT backend and a protocol feature) builds on this: N channels of one
//! stream, slots cut on UTC from the sample count, each decoded with its
//! mode's own request, rows carrying the absolute RF frequency.

use alloc::vec::Vec;
use core::f64::consts::TAU;

#[cfg(any(feature = "fft-rustfft", feature = "fft-extern"))]
pub mod pfb;
mod rate;
mod track;
#[cfg(any(feature = "fft-rustfft", feature = "fft-extern"))]
pub use pfb::PfbChannelizer;
pub use track::RateTrackConfig;

#[cfg(all(
    any(feature = "fft-rustfft", feature = "fft-extern"),
    any(
        feature = "ft8",
        feature = "ft4",
        feature = "fst4",
        feature = "wspr",
        feature = "jt9",
        feature = "jt65",
        feature = "q65"
    )
))]
pub mod receiver;
#[cfg(all(
    any(feature = "fft-rustfft", feature = "fft-extern"),
    any(
        feature = "ft8",
        feature = "ft4",
        feature = "fst4",
        feature = "wspr",
        feature = "jt9",
        feature = "jt65",
        feature = "q65"
    )
))]
pub use receiver::{
    ChannelId, ChannelSpec, ChannelState, Channelizer, CompletedSlot, IqReceiver, RetuneReport,
};

use crate::engine::dsp::fir_decimate::{FirStage, design_lowpass_kaiser, kaiser_order};
use crate::engine::dsp::polyphase::PolyphaseResampler;
use rate::RateStage;

#[cfg(not(feature = "std"))]
#[allow(unused_imports)]
use num_traits::Float;

/// The audio rate every decoder takes.
pub const AUDIO_RATE_HZ: u32 = 12_000;

/// The rate [`IqToAudio`] puts the audio out at.
///
/// - `Hz12000` ([`IqToAudio::new`]): what every decoder takes; audio 0-6 kHz, usable from 200 Hz up.
/// - `Hz8000` ([`IqToAudio::with_audio_rate`]): for the FT8 / FT4 cells flows, which run at 8 kHz (`Ft8Rate::Hz8000`): audio
///   200-3 800 Hz straight from the IQ, with the same 120 dB selectivity, instead of 12 kHz audio taken down again by a second
///   low-pass. Its window is the 12 kHz one scaled: centre 2 kHz, pass +-1.8 kHz, stop +-2.2 kHz (audio -200 Hz, the LSB
///   side, as at 12 kHz), so the shift back up is the same quarter-rate `e^{+jπn/2}`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Default)]
#[non_exhaustive]
pub enum AudioRate {
    /// 12 kHz.
    #[default]
    Hz12000,
    /// 8 kHz.
    Hz8000,
}

impl AudioRate {
    /// Samples per second.
    pub const fn hz(self) -> u32 {
        match self {
            AudioRate::Hz12000 => 12_000,
            AudioRate::Hz8000 => 8_000,
        }
    }

    /// The channel window at this rate.
    const fn window(self) -> Window {
        match self {
            AudioRate::Hz12000 => Window {
                rate: 12_000,
                centre_hz: AUDIO_CENTRE_HZ,
                pass_hz: 2_800.0,
                stop_hz: 3_200.0,
            },
            AudioRate::Hz8000 => Window {
                rate: 8_000,
                centre_hz: 2_000.0,
                pass_hz: 1_800.0,
                stop_hz: 2_200.0,
            },
        }
    }
}

/// The audio band as a complex window at baseband: the rate, where the band's centre is put (a quarter of the rate, so
/// the shift back up is `e^{+jπn/2}`), the channel low-pass's pass and stop edges, Hz from the centre (the stop edge is
/// audio -200 Hz on the LSB side).
#[derive(Clone, Copy, Debug)]
struct Window {
    rate: u32,
    centre_hz: f64,
    pass_hz: f64,
    stop_hz: f64,
}

/// Where audio 3000 Hz is put at 12 kHz, so the wanted 0…6 kHz is a ±3 kHz window.
pub(crate) const AUDIO_CENTRE_HZ: f64 = 3_000.0;
/// Stopband attenuation of every filter on the path, dB. See the module
/// docs for why 120.
pub const REJECT_DB: f64 = 120.0;
/// Each filter is *designed* this much above [`REJECT_DB`]: Kaiser's order
/// estimate is short at the stop edge for short filters. Designed at exactly
/// 120 dB, the 768 → 96 kHz stage passed an alias 0.8 kHz past its stop edge
/// at −117.9 dB (`tests/iq_front_end.rs`'s sweep).
pub(crate) const DESIGN_MARGIN_DB: f64 = 3.0;
/// Rate the integer decimation stops at or above, so the resampler works on
/// at least 2x the output rate.
const MIN_INTERMEDIATE_HZ: u32 = 24_000;
/// Largest interpolation factor `L` the resampler is allowed: its tap table
/// is `32 * L` floats.
const MAX_L: u32 = 2_048;
/// Interleaved I/Q converted per pass.
/// The block of input samples the chain works in, and the slack each filter stage keeps after its taps so that it compacts its history once a block
/// (`FirStage::from_taps`'s `hist_margin`): about 64 KB a stage at this size, 136 KB for an 8 kHz chain from 23 kS/s. A small target sets a smaller one
/// ([`IqToAudio::with_audio_rate_block`], [`IqReceiver::with_block`]); the output does not depend on it.
pub const DEFAULT_BLOCK: usize = 8_192;
/// Renormalise the NCO phasor this often.
const RENORM_EVERY: usize = 1_024;

/// Interleaved sample formats [`IqToAudio::push_bytes`] understands,
/// little-endian, I then Q.
///
/// The typed pushes (`push_cf32`, `push_cs16`) take the two 4- and 8-byte
/// forms already unpacked; the 8-bit and 24-bit ones exist as byte streams
/// only, which is what their sources produce.
#[non_exhaustive]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IqSampleFormat {
    /// `f32` I, `f32` Q: SDR#, libairspyhf, GNU Radio, SoapySDR.
    Cf32,
    /// `i16` I, `i16` Q, full scale 32768: IQ WAV recordings, SoapySDR.
    Cs16,
    /// `i8` I, `i8` Q, full scale 128: HackRF.
    Cs8,
    /// `u8` I, `u8` Q, 128 = zero, full scale 128: RTL-SDR.
    Cu8,
    /// 24-bit signed I, Q, full scale 8 388 608: some WAV recordings.
    Cs24,
}

impl IqSampleFormat {
    /// Bytes per complex sample.
    pub const fn bytes_per_sample(self) -> usize {
        match self {
            IqSampleFormat::Cf32 => 8,
            IqSampleFormat::Cs16 => 4,
            IqSampleFormat::Cs8 | IqSampleFormat::Cu8 => 2,
            IqSampleFormat::Cs24 => 6,
        }
    }

    /// Append the samples in `bytes` (a whole number of them) to `bi` / `bq`
    /// as floats scaled to full scale 1.0.
    pub(crate) fn convert(self, bytes: &[u8], bi: &mut Vec<f32>, bq: &mut Vec<f32>) {
        debug_assert_eq!(bytes.len() % self.bytes_per_sample(), 0);
        match self {
            IqSampleFormat::Cf32 => {
                for c in bytes.as_chunks::<8>().0 {
                    bi.push(f32::from_le_bytes([c[0], c[1], c[2], c[3]]));
                    bq.push(f32::from_le_bytes([c[4], c[5], c[6], c[7]]));
                }
            }
            IqSampleFormat::Cs16 => {
                for c in bytes.as_chunks::<4>().0 {
                    bi.push(i16::from_le_bytes([c[0], c[1]]) as f32 / 32_768.0);
                    bq.push(i16::from_le_bytes([c[2], c[3]]) as f32 / 32_768.0);
                }
            }
            IqSampleFormat::Cs8 => {
                for &[i, q] in bytes.as_chunks::<2>().0 {
                    bi.push(i as i8 as f32 / 128.0);
                    bq.push(q as i8 as f32 / 128.0);
                }
            }
            IqSampleFormat::Cu8 => {
                for &[i, q] in bytes.as_chunks::<2>().0 {
                    bi.push((i as f32 - 128.0) / 128.0);
                    bq.push((q as f32 - 128.0) / 128.0);
                }
            }
            IqSampleFormat::Cs24 => {
                // Sign-extend by placing the 24 bits at the top of an i32.
                let s24 = |b: &[u8]| (i32::from_le_bytes([0, b[0], b[1], b[2]]) >> 8) as f32;
                for c in bytes.as_chunks::<6>().0 {
                    bi.push(s24(&c[0..3]) / 8_388_608.0);
                    bq.push(s24(&c[3..6]) / 8_388_608.0);
                }
            }
        }
    }
}

/// What an IQ stream is: the receiver's tuning and the sample layout.
#[non_exhaustive]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct IqStream {
    /// Complex sample rate in Hz, any integer.
    pub sample_rate: u32,
    /// The RF frequency of DC in Hz (`f64`, so VHF/UHF and up fit).
    pub center_hz: f64,
    /// Sample layout of [`IqToAudio::push_bytes`].
    pub format: IqSampleFormat,
    /// Swap I and Q: sound-card IQ is often spectrally inverted.
    pub iq_swap: bool,
}

impl IqStream {
    /// A stream of `sample_rate` complex samples per second centred on
    /// `center_hz`, in `format`, not I/Q-swapped.
    pub const fn new(sample_rate: u32, center_hz: f64, format: IqSampleFormat) -> Self {
        Self {
            sample_rate,
            center_hz,
            format,
            iq_swap: false,
        }
    }

    /// Swap I and Q (sound-card IQ is often spectrally inverted).
    pub const fn iq_swap(mut self, swap: bool) -> Self {
        self.iq_swap = swap;
        self
    }
}

/// Why an [`IqToAudio`] could not be built, or a channel could not be updated
/// ([`IqReceiver::update_channel`]).
#[non_exhaustive]
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum IqError {
    /// `sample_rate` below 12 kHz.
    RateTooLow,
    /// No `L/M` with `L <= 2048` reaches 12 kHz from this rate; the
    /// resampler would need a huge tap table.
    UnsupportedRate,
    /// The channel's 0…6 kHz audio window is not inside `±Fs/2`.
    OutsideBand,
    /// DC (the SDR's own spike) falls inside the channel's audio band.
    TooCloseToDc,
    /// [`IqReceiver::update_channel`]: no such channel, or one that cuts no slots
    /// (an audio channel).
    UnknownChannel,
    /// [`IqReceiver::update_channel`]: the spec names another mode than the channel
    /// cuts slots for. A channel's slot grid and level belong to its mode; remove it
    /// and add another.
    ModeChange,
    /// [`IqReceiver::add_audio_channel_at`]: an audio rate other than 12 kHz on the
    /// [`Channelizer::Pfb`] path, whose bank puts out 12 kHz only; such a channel
    /// needs the `Direct` path.
    AudioRateOnBank,
}

impl core::fmt::Display for IqError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            IqError::RateTooLow => "IQ sample rate is below 12 kHz",
            IqError::UnsupportedRate => {
                "no small rational ratio from this IQ rate to the audio rate"
            }
            IqError::OutsideBand => "channel's audio window is outside the IQ band",
            IqError::AudioRateOnBank => {
                "the filter bank puts out 12 kHz audio only: another rate needs the Direct path"
            }
            IqError::TooCloseToDc => "channel's audio band contains the IQ stream's DC",
            IqError::UnknownChannel => "no such slotted channel",
            IqError::ModeChange => "a channel's mode cannot change; remove it and add another",
        })
    }
}

impl core::error::Error for IqError {}

fn gcd(a: u64, b: u64) -> u64 {
    if b == 0 { a } else { gcd(b, a % b) }
}

/// `(D, L, M)`: integer decimation `D`, then `L/M` to 12 kHz, with the
/// largest `D` that keeps the intermediate rate >= 24 kHz and `L` small.
fn plan(fs: u32) -> Result<(u32, u32, u32), IqError> {
    plan_to(fs, AUDIO_RATE_HZ)
}

/// [`plan`] to the audio rate `out_hz`.
fn plan_to(fs: u32, out_hz: u32) -> Result<(u32, u32, u32), IqError> {
    if fs < AUDIO_RATE_HZ {
        return Err(IqError::RateTooLow);
    }
    let d_max = (fs / MIN_INTERMEDIATE_HZ).max(1);
    for d in (1..=d_max).rev() {
        let num = out_hz as u64 * d as u64;
        let g = gcd(num, fs as u64);
        let (l, m) = (num / g, fs as u64 / g);
        if l <= MAX_L as u64 {
            return Ok((d, l as u32, m as u32));
        }
    }
    Err(IqError::UnsupportedRate)
}

/// The integer rate to give an [`IqStream`] for a source whose real rate is `real_hz`, and the offset to
/// give [`IqToAudio::set_rate_offset_ppm`] / `IqReceiver::set_rate_offset_ppm` for what is left (#686).
///
/// The chain is built for an integer rate with a small rational ratio to 12 kHz (`1 035 949` and
/// `998 444` are refused with [`IqError::UnsupportedRate`]); a real rate measured to the Hz is hardly
/// ever one. This looks within +-500 ppm of `real_hz` for the rate with the smallest `|offset|` among
/// those whose resampler has `L <= 256` (and, where the filter bank is built, that the bank accepts),
/// and falls back to the smallest `L`. `None` below 12 kHz or when nothing in range plans. It plans for 12 kHz: a rate it picks
/// may have no small ratio to 8 kHz (`IqToAudio::with_audio_rate(.., AudioRate::Hz8000)` then says `UnsupportedRate`; the
/// SDR rates in use, 48 k, 96 k, 184 375, 192 k, 250 k, 768 k, 912 k, 2.048 M and 2.4 M S/s, plan at both).
pub fn plannable_rate(real_hz: f64) -> Option<(u32, f64)> {
    if !(real_hz >= AUDIO_RATE_HZ as f64 && real_hz < u32::MAX as f64 / 2.0) {
        return None;
    }
    let span = (real_hz * 5e-4).ceil().max(1.0) as i64;
    let centre = real_hz.round() as i64;
    // (L, |ppm|, rate): best with L <= 256 by |ppm|; else best by L.
    let mut best: Option<(u32, f64, u32)> = None;
    for r in (centre - span).max(1)..=centre + span {
        let rate = r as u32;
        let Ok((_, l, _)) = plan(rate) else { continue };
        #[cfg(any(feature = "fft-rustfft", feature = "fft-extern"))]
        if rate >= 40_000 && pfb::pfb_plan(rate).is_err() {
            continue;
        }
        let ppm = (real_hz / rate as f64 - 1.0) * 1e6;
        let key = |l: u32, p: f64| (l > 256, if l > 256 { l as f64 } else { p.abs() });
        if best.is_none_or(|(bl, bp, _)| key(l, ppm) < key(bl, bp)) {
            best = Some((l, ppm, rate));
        }
    }
    best.map(|(_, ppm, rate)| (rate, ppm))
}

/// `d` as stage factors, none over 10 where the factorisation allows.
fn stage_factors(mut d: u32) -> Vec<u32> {
    let mut primes = Vec::new();
    let mut p = 2;
    while d > 1 {
        while d.is_multiple_of(p) {
            primes.push(p);
            d /= p;
        }
        p += 1;
        if p * p > d && d > 1 {
            primes.push(d);
            break;
        }
    }
    primes.sort_unstable_by(|a, b| b.cmp(a));
    let mut stages: Vec<u32> = Vec::new();
    for pr in primes {
        match stages.iter_mut().find(|s| **s * pr <= 10) {
            Some(s) => *s *= pr,
            None => stages.push(pr),
        }
    }
    stages
}

/// Whether a channel `off_hz` above the stream's centre can be placed at
/// `fs`: its audio 0 Hz .. 6 kHz window must lie inside the band with the
/// sharp filter's transition to spare, and must not contain DC (the SDR's own
/// spike) within 200 Hz of the used audio band 200…5800 Hz.
#[cfg(any(feature = "fft-rustfft", feature = "fft-extern"))]
pub(crate) fn check_placement(fs: f64, off_hz: f64) -> Result<(), IqError> {
    check_placement_width(fs, off_hz, 6_000.0)
}

/// [`check_placement`] for a channel at the audio rate `rate` (its audio is `0..rate/2`).
#[cfg(all(
    any(feature = "fft-rustfft", feature = "fft-extern"),
    any(
        feature = "ft8",
        feature = "ft4",
        feature = "fst4",
        feature = "wspr",
        feature = "jt9",
        feature = "jt65",
        feature = "q65"
    )
))]
pub(crate) fn check_placement_at(fs: f64, off_hz: f64, rate: AudioRate) -> Result<(), IqError> {
    check_placement_width(fs, off_hz, rate.hz() as f64 / 2.0)
}

/// [`check_placement`] for audio `0..width_hz` (half the audio rate).
fn check_placement_width(fs: f64, off_hz: f64, width_hz: f64) -> Result<(), IqError> {
    let half = fs / 2.0;
    if off_hz < -half + 200.0 || off_hz + width_hz > half - 200.0 {
        return Err(IqError::OutsideBand);
    }
    if -off_hz > -200.0 && -off_hz < width_hz {
        return Err(IqError::TooCloseToDc);
    }
    Ok(())
}

/// A complex phasor stepping by `e^{-jω}` per sample, kept in `f64`.
struct Nco {
    re: f64,
    im: f64,
    step_re: f64,
    step_im: f64,
    since_renorm: usize,
}

impl Nco {
    /// Multiplies by `e^{-j 2π f n / fs}`.
    fn new(f_hz: f64, fs: f64) -> Self {
        let w = TAU * f_hz / fs;
        Self {
            re: 1.0,
            im: 0.0,
            step_re: w.cos(),
            step_im: -w.sin(),
            since_renorm: 0,
        }
    }

    /// A new frequency or sample rate, the phase kept (a rate offset that changes while running).
    fn retune(&mut self, f_hz: f64, fs: f64) {
        let w = TAU * f_hz / fs;
        self.step_re = w.cos();
        self.step_im = -w.sin();
    }

    #[inline]
    fn mix(&mut self, i: &mut [f32], q: &mut [f32]) {
        for (xi, xq) in i.iter_mut().zip(q.iter_mut()) {
            let (pr, pi) = (self.re as f32, self.im as f32);
            let (a, b) = (*xi, *xq);
            *xi = a * pr - b * pi;
            *xq = a * pi + b * pr;
            let nr = self.re * self.step_re - self.im * self.step_im;
            let ni = self.re * self.step_im + self.im * self.step_re;
            self.re = nr;
            self.im = ni;
            self.since_renorm += 1;
            if self.since_renorm == RENORM_EVERY {
                let n = (self.re * self.re + self.im * self.im).sqrt();
                self.re /= n;
                self.im /= n;
                self.since_renorm = 0;
            }
        }
    }
}

/// One channel of a wideband IQ stream as 12 kHz real USB audio.
///
/// Streaming: push IQ in blocks of any size, in any of the typed or byte
/// forms, and audio is appended to the caller's buffer as it completes.
/// The sample count is the clock ([`Self::samples_in`]); nothing here reads
/// a time source.
pub struct IqToAudio {
    stream: IqStream,
    dial_hz: f64,
    /// The rate it puts out and that rate's window.
    audio_rate: AudioRate,
    /// Input samples a step works in, and each stage's history slack ([`Self::with_audio_rate_block`]).
    block: usize,
    window: Window,
    nco: Nco,
    stages: Vec<FirStage>,
    sharp: FirStage,
    resampler: Option<PolyphaseResampler>,
    /// Output samples still to drop: the resampler's group delay.
    skip: usize,
    /// `n mod 4` of the next output, for the `e^{+jπn/2}` shift up.
    out_phase: u8,
    samples_in: u64,
    /// Where the NCO puts DC, Hz from the stream's centre (the dial's offset plus the window's centre).
    mix_hz: f64,
    /// Real rate over nominal, `1 + eps` ([`Self::set_rate_offset_ppm`], #686).
    ratio: f64,
    /// Optional acquisition-clock ratio, independent of payload time stretching.
    acquisition_ratio: Option<f64>,
    /// The last stage, once a rate offset is set.
    rate: Option<RateStage>,
    /// Audio samples produced so far.
    out_count: u64,
    ti: Vec<f32>,
    tq: Vec<f32>,
    pending: Vec<u8>,
    bi: Vec<f32>,
    bq: Vec<f32>,
    ai: Vec<f32>,
    aq: Vec<f32>,
    ri: Vec<f32>,
    rq: Vec<f32>,
}

impl core::fmt::Debug for IqToAudio {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("IqToAudio")
            .field("stream", &self.stream)
            .field("dial_hz", &self.dial_hz)
            .field("mix_hz", &self.mix_hz)
            .field("ratio", &self.ratio)
            .field("samples_in", &self.samples_in)
            .field("out_count", &self.out_count)
            .finish_non_exhaustive()
    }
}

impl IqToAudio {
    /// A front end for the channel whose dial (audio 0 Hz) is `dial_hz`.
    pub fn new(stream: IqStream, dial_hz: f64) -> Result<Self, IqError> {
        Self::with_audio_rate(stream, dial_hz, AudioRate::Hz12000)
    }

    /// A front end putting the audio out at `rate` ([`AudioRate`]): `Hz8000` for the 8 kHz cells flows, with no second
    /// resampler after it. Audio index 0 is IQ sample 0 at either rate (the delays are dropped the same way).
    pub fn with_audio_rate(
        stream: IqStream,
        dial_hz: f64,
        rate: AudioRate,
    ) -> Result<Self, IqError> {
        // The rate first, as it always was: a rate below 12 kHz is that, not
        // a placement problem.
        plan_to(stream.sample_rate, rate.hz())?;
        let w = rate.window();
        check_placement_width(
            stream.sample_rate as f64,
            dial_hz - stream.center_hz,
            2.0 * w.centre_hz,
        )?;
        Self::build_at(stream, dial_hz, rate, DEFAULT_BLOCK)
    }

    /// [`Self::with_audio_rate`] working in blocks of `block` input samples (at least 1) instead of [`DEFAULT_BLOCK`]: the filters' history slack and
    /// the chunks `push_*` cuts its input into. **The output is the same** (to the bit) for any block; the memory is about `16 B x block` a filter stage,
    /// so a microcontroller that pushes a few hundred samples at a time takes a block of that order (measured on the host, to 8 kHz, the default block
    /// against 256: 136 -> 12 KB from 23 040 S/s, 195 -> 9 KB from 48 000; from 184 375 S/s 311 -> 125 KB, the cascade's own taps; the test
    /// `a_small_block_gives_the_same_audio_in_less_memory`). A smaller block compacts more often: about `taps / block` more copies per sample.
    pub fn with_audio_rate_block(
        stream: IqStream,
        dial_hz: f64,
        rate: AudioRate,
        block: usize,
    ) -> Result<Self, IqError> {
        plan_to(stream.sample_rate, rate.hz())?;
        let w = rate.window();
        check_placement_width(
            stream.sample_rate as f64,
            dial_hz - stream.center_hz,
            2.0 * w.centre_hz,
        )?;
        Self::build_at(stream, dial_hz, rate, block.max(1))
    }

    /// The block this chain works in ([`Self::with_audio_rate_block`]).
    pub fn block(&self) -> usize {
        self.block
    }

    /// The rate the audio comes out at.
    pub fn audio_rate(&self) -> AudioRate {
        self.audio_rate
    }

    /// The chain without the placement checks: for a caller that has placed
    /// the window itself, as the PFB does inside one of its sub-bands, where
    /// the sub-band's centre is not an SDR's DC.
    #[cfg(any(feature = "fft-rustfft", feature = "fft-extern"))]
    pub(crate) fn build(stream: IqStream, dial_hz: f64) -> Result<Self, IqError> {
        Self::build_at(stream, dial_hz, AudioRate::Hz12000, DEFAULT_BLOCK)
    }

    fn build_at(
        stream: IqStream,
        dial_hz: f64,
        audio_rate: AudioRate,
        block: usize,
    ) -> Result<Self, IqError> {
        let w = audio_rate.window();
        let (out_hz, centre, pass, stop) = (w.rate as f64, w.centre_hz, w.pass_hz, w.stop_hz);
        let fs = stream.sample_rate;
        let (d, l, m) = plan_to(fs, w.rate)?;
        let off = dial_hz - stream.center_hz;

        // Each stage passes the window (±stop) and stops where its
        // aliases would land in it (`out − stop`).
        let kaiser = |pass: f64, stop: f64, rate: f64| {
            let (n, beta) = kaiser_order(REJECT_DB + DESIGN_MARGIN_DB, (stop - pass) / rate);
            (n, beta, (pass + stop) / 2.0 / rate)
        };
        let mut stages = Vec::new();
        let mut rate = fs as f64;
        for f in stage_factors(d) {
            let out = rate / f as f64;
            let (n, beta, fc) = kaiser(stop, out - stop, rate);
            stages.push(FirStage::from_taps(
                &design_lowpass_kaiser(n, fc, beta),
                f as usize,
                block,
            ));
            rate = out;
        }
        // To the audio rate, complex: the prototype runs at `rate · L` and stops at
        // the audio rate − stop, where aliases fall outside the window. Its length
        // is rounded up to `2·M·k + 1` so the group delay is `k` whole
        // output samples.
        let resampler = if l == 1 && m == 1 {
            None
        } else {
            let up = rate * l as f64;
            let (n, beta, fc) = kaiser(stop, out_hz - stop, up);
            let two_m = 2 * m as usize;
            let n = (n - 1).div_ceil(two_m) * two_m + 1;
            Some(PolyphaseResampler::from_prototype(
                l,
                m,
                &design_lowpass_kaiser(n, fc, beta),
                block,
            ))
        };
        let skip = resampler
            .as_ref()
            .map_or(0, PolyphaseResampler::group_delay_output);
        let (n, beta, fc) = kaiser(pass, stop, out_hz);
        let sharp = FirStage::from_taps(&design_lowpass_kaiser(n, fc, beta), 1, block);

        Ok(Self {
            stream,
            dial_hz,
            audio_rate,
            block,
            window: w,
            nco: Nco::new(off + centre, fs as f64),
            mix_hz: off + centre,
            ratio: 1.0,
            acquisition_ratio: None,
            rate: None,
            out_count: 0,
            ti: Vec::new(),
            tq: Vec::new(),
            stages,
            sharp,
            resampler,
            skip,
            out_phase: 0,
            samples_in: 0,
            pending: Vec::new(),
            bi: Vec::new(),
            bq: Vec::new(),
            ai: Vec::new(),
            aq: Vec::new(),
            ri: Vec::new(),
            rq: Vec::new(),
        })
    }

    /// The stream this was built for.
    pub fn stream(&self) -> IqStream {
        self.stream
    }

    /// The channel's dial frequency (audio 0 Hz), Hz.
    pub fn dial_hz(&self) -> f64 {
        self.dial_hz
    }

    /// Complex samples consumed so far: the stream's clock.
    pub fn samples_in(&self) -> u64 {
        self.samples_in
    }

    /// The stream's real rate against its nominal one, in parts per million: `+1000` when the source
    /// delivers 0.1 % more samples per second than [`IqStream::sample_rate`] says (#686). The chain is
    /// built for the nominal rate; this retunes the NCO for the real one and resamples the 12 kHz
    /// output by `1 + ppm / 1e6`, so the audio is on a true 12 kHz grid whatever the source's clock.
    /// Meant for the small offset of a source whose rate is known to a nominal integer
    /// ([`plannable_rate`] picks one); the chain's filters stay those of the nominal rate, which is
    /// right to a few per cent (the edges of the window move 160 Hz at 5 %). May change while running (the position moves continuously); the
    /// first call mid-stream starts the stage from zeros, a 2 ms glitch once.
    pub fn set_rate_offset_ppm(&mut self, ppm: f64) {
        self.retarget(self.stream.center_hz, ppm);
    }

    /// The offset in force, ppm.
    pub fn rate_offset_ppm(&self) -> f64 {
        (self.ratio - 1.0) * 1e6
    }

    /// Pin the acquisition clock used for frequency translation, independently of
    /// the payload rate used to stretch audio. This is useful for streams with
    /// deleted samples: a lower payload rate does not imply a slower ADC clock.
    /// `None` restores the acquisition clock implied by the rate offset.
    pub fn set_acquisition_rate_ppm(&mut self, ppm: Option<f64>) {
        self.acquisition_ratio = ppm.map(|p| 1.0 + p * 1e-6);
        self.nco.retune(
            self.mix_hz,
            self.stream.sample_rate as f64 * self.acquisition_ratio.unwrap_or(self.ratio),
        );
    }

    /// [`Self::set_rate_offset_ppm`] for a stream whose true centre is `center_hz`: the PFB's
    /// sub-band, whose centre is where the bank put it, not the nominal one.
    pub(crate) fn retarget(&mut self, center_hz: f64, ppm: f64) {
        self.stream.center_hz = center_hz;
        self.mix_hz = self.dial_hz - center_hz + self.window.centre_hz;
        self.ratio = 1.0 + ppm * 1e-6;
        self.nco.retune(
            self.mix_hz,
            self.stream.sample_rate as f64 * self.acquisition_ratio.unwrap_or(self.ratio),
        );
        match self.rate.as_mut() {
            Some(r) => r.set_ratio(self.ratio),
            None if self.ratio != 1.0 => {
                self.rate = Some(RateStage::for_window(
                    self.ratio,
                    self.out_count,
                    self.window.rate as f64,
                    self.window.stop_hz,
                ));
            }
            None => {}
        }
    }

    /// Push `f32` I/Q, interleaved (`i0 q0 i1 q1 …`); a trailing odd value
    /// is ignored.
    pub fn push_cf32(&mut self, iq: &[f32], out: &mut Vec<f32>) {
        for chunk in iq.chunks(2 * self.block) {
            let n = chunk.len() / 2;
            self.bi.clear();
            self.bq.clear();
            for &[i, q] in chunk.as_chunks::<2>().0 {
                self.bi.push(i);
                self.bq.push(q);
            }
            self.run(n, out);
        }
    }

    /// Push `i16` I/Q, interleaved, full scale 32768.
    pub fn push_cs16(&mut self, iq: &[i16], out: &mut Vec<f32>) {
        const S: f32 = 1.0 / 32_768.0;
        for chunk in iq.chunks(2 * self.block) {
            let n = chunk.len() / 2;
            self.bi.clear();
            self.bq.clear();
            for &[i, q] in chunk.as_chunks::<2>().0 {
                self.bi.push(i as f32 * S);
                self.bq.push(q as f32 * S);
            }
            self.run(n, out);
        }
    }

    /// Push a byte stream in [`IqStream::format`], little-endian. A sample
    /// split across two calls is carried over.
    pub fn push_bytes(&mut self, bytes: &[u8], out: &mut Vec<f32>) {
        let w = self.stream.format.bytes_per_sample();
        self.pending.extend_from_slice(bytes);
        let usable = self.pending.len() / w * w;
        let taken: Vec<u8> = self.pending.drain(..usable).collect();
        for chunk in taken.chunks(w * self.block) {
            self.bi.clear();
            self.bq.clear();
            self.stream
                .format
                .convert(chunk, &mut self.bi, &mut self.bq);
            self.run(chunk.len() / w, out);
        }
    }

    /// Push already-converted planar I/Q (equal lengths), as
    /// `IqReceiver` does once for all its channels and [`PfbChannelizer`]
    /// does with each sub-band.
    #[cfg(any(feature = "fft-rustfft", feature = "fft-extern"))]
    pub(crate) fn push_planar(&mut self, i: &[f32], q: &[f32], out: &mut Vec<f32>) {
        debug_assert_eq!(i.len(), q.len());
        self.bi.clear();
        self.bq.clear();
        self.bi.extend_from_slice(i);
        self.bq.extend_from_slice(q);
        self.run(i.len(), out);
    }

    /// The `n` samples in `bi`/`bq` through the chain.
    fn run(&mut self, n: usize, out: &mut Vec<f32>) {
        self.samples_in += n as u64;
        if self.stream.iq_swap {
            core::mem::swap(&mut self.bi, &mut self.bq);
        }
        self.nco.mix(&mut self.bi, &mut self.bq);

        let (mut xi, mut xq) = (core::mem::take(&mut self.bi), core::mem::take(&mut self.bq));
        for st in self.stages.iter_mut() {
            self.ai.clear();
            self.aq.clear();
            st.push_block(&xi, &xq, &mut self.ai, &mut self.aq);
            core::mem::swap(&mut xi, &mut self.ai);
            core::mem::swap(&mut xq, &mut self.aq);
        }

        self.ri.clear();
        self.rq.clear();
        match self.resampler.as_mut() {
            Some(rs) => {
                self.ai.clear();
                self.aq.clear();
                for (&i, &q) in xi.iter().zip(&xq) {
                    rs.push(i, q, &mut self.ai, &mut self.aq);
                }
                // Its group delay, a whole number of samples, is dropped.
                let drop = self.skip.min(self.ai.len());
                self.skip -= drop;
                self.sharp.push_block(
                    &self.ai[drop..],
                    &self.aq[drop..],
                    &mut self.ri,
                    &mut self.rq,
                );
            }
            None => self.sharp.push_block(&xi, &xq, &mut self.ri, &mut self.rq),
        }

        // A source whose clock is not its nominal one: back onto a true 12 kHz grid.
        if let Some(stage) = self.rate.as_mut() {
            self.ti.clear();
            self.tq.clear();
            stage.push(&self.ri, &self.rq, &mut self.ti, &mut self.tq);
            core::mem::swap(&mut self.ri, &mut self.ti);
            core::mem::swap(&mut self.rq, &mut self.tq);
        }
        self.out_count += self.ri.len() as u64;

        // Shift audio 3000 Hz back up from DC: multiply by e^{+jπn/2}
        // (1, j, -1, -j), n counted from audio index 0, and keep the real part.
        for (&i, &q) in self.ri.iter().zip(&self.rq) {
            out.push(match self.out_phase {
                0 => i,
                1 => -q,
                2 => -i,
                _ => q,
            });
            self.out_phase = (self.out_phase + 1) & 3;
        }

        self.bi = xi;
        self.bq = xq;
        self.bi.clear();
        self.bq.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tone_iq(fs: u32, center: f64, rf: f64, n: usize, amp: f32) -> Vec<f32> {
        let mut v = Vec::with_capacity(2 * n);
        for k in 0..n {
            let ph = TAU * (rf - center) * k as f64 / fs as f64;
            v.push(amp * ph.cos() as f32);
            v.push(amp * ph.sin() as f32);
        }
        v
    }

    fn rms(x: &[f32]) -> f32 {
        (x.iter().map(|v| v * v).sum::<f32>() / x.len() as f32).sqrt()
    }

    fn stream(fs: u32, center: f64) -> IqStream {
        IqStream {
            sample_rate: fs,
            center_hz: center,
            format: IqSampleFormat::Cf32,
            iq_swap: false,
        }
    }

    /// An analytic tone at dial+1500 Hz comes out as a 1500 Hz real tone of
    /// the same amplitude; a tone at dial-1500 Hz (LSB side) is rejected.
    fn check_rate(fs: u32) {
        let center = 14_200_000.0;
        let dial = center + fs as f64 / 8.0;
        let mut fe = IqToAudio::new(stream(fs, center), dial).unwrap();
        let n = fs as usize * 2;
        let mut out = Vec::new();
        fe.push_cf32(&tone_iq(fs, center, dial + 1500.0, n, 0.5), &mut out);
        let tail = &out[out.len() / 2..];
        let a = rms(tail) * core::f32::consts::SQRT_2;
        assert!((a - 0.5).abs() < 0.02, "fs {fs}: amplitude {a}");
        // Frequency: zero crossings of the steady tail.
        let mut cross = 0;
        for w in tail.windows(2) {
            if w[0] < 0.0 && w[1] >= 0.0 {
                cross += 1;
            }
        }
        let f = cross as f32 * 12_000.0 / tail.len() as f32;
        assert!((f - 1500.0).abs() < 10.0, "fs {fs}: frequency {f}");

        let mut fe = IqToAudio::new(stream(fs, center), dial).unwrap();
        let mut out = Vec::new();
        fe.push_cf32(&tone_iq(fs, center, dial - 1500.0, n, 0.5), &mut out);
        let a = rms(&out[out.len() / 2..]) * core::f32::consts::SQRT_2;
        assert!(a < 0.005, "fs {fs}: LSB image {a}");
        assert_eq!(fe.samples_in(), n as u64);
    }

    #[test]
    fn tone_lands_on_audio_frequency_across_rates() {
        for fs in [48_000, 96_000, 192_000, 250_000, 768_000, 912_000] {
            check_rate(fs);
        }
    }

    #[test]
    fn rtl_rates() {
        for fs in [2_048_000, 2_400_000] {
            check_rate(fs);
        }
    }

    #[test]
    fn iq_swap_flips_the_sideband() {
        let (fs, center) = (96_000, 7_000_000.0);
        let dial = center + 10_000.0;
        let mut s = stream(fs, center);
        s.iq_swap = true;
        // Swapped, the same USB tone reads as LSB and is rejected...
        let mut fe = IqToAudio::new(s, dial).unwrap();
        let mut out = Vec::new();
        fe.push_cf32(&tone_iq(fs, center, dial + 1500.0, 96_000, 0.5), &mut out);
        assert!(rms(&out[out.len() / 2..]) < 0.005);
        // ...and the mirrored one decodes: swap(I,Q) conjugates the spectrum,
        // so the tone at -(dial+1500-center) about DC is what arrives as +.
        let mut fe = IqToAudio::new(s, dial).unwrap();
        let mut out = Vec::new();
        let mut v = tone_iq(fs, center, dial + 1500.0, 96_000, 0.5);
        for p in v.as_chunks_mut::<2>().0 {
            p.swap(0, 1);
        }
        fe.push_cf32(&v, &mut out);
        assert!(rms(&out[out.len() / 2..]) > 0.3);
    }

    #[test]
    fn cs16_and_byte_forms_match_cf32() {
        let (fs, center) = (96_000, 7_000_000.0);
        let dial = center + 10_000.0;
        let f = tone_iq(fs, center, dial + 1200.0, 48_000, 0.4);
        let i16s: Vec<i16> = f.iter().map(|v| (v * 32_768.0).round() as i16).collect();
        let mut a = IqToAudio::new(stream(fs, center), dial).unwrap();
        let mut out_f = Vec::new();
        a.push_cf32(&f, &mut out_f);

        let mut s = stream(fs, center);
        s.format = IqSampleFormat::Cs16;
        let mut b = IqToAudio::new(s, dial).unwrap();
        let mut out_b = Vec::new();
        let bytes: Vec<u8> = i16s.iter().flat_map(|v| v.to_le_bytes()).collect();
        // Split mid-sample to exercise the carry.
        b.push_bytes(&bytes[..1001], &mut out_b);
        b.push_bytes(&bytes[1001..], &mut out_b);
        assert_eq!(out_f.len(), out_b.len());
        let err = out_f
            .iter()
            .zip(&out_b)
            .map(|(x, y)| (x - y).abs())
            .fold(0.0, f32::max);
        assert!(err < 1e-3, "max diff {err}");
    }

    /// Every byte format reads back what was put in, to its own precision.
    #[test]
    fn every_format_converts_to_the_same_floats() {
        let want: [(f32, f32); 5] = [
            (0.5, -0.25),
            (-1.0, 0.0),
            (0.999, -0.5),
            (0.0, 0.0),
            (0.125, 0.75),
        ];
        for (fmt, tol) in [
            (IqSampleFormat::Cf32, 0.0),
            (IqSampleFormat::Cs16, 1.0 / 32_768.0),
            (IqSampleFormat::Cs8, 1.0 / 128.0),
            (IqSampleFormat::Cu8, 1.0 / 128.0),
            (IqSampleFormat::Cs24, 1.0 / 8_388_608.0),
        ] {
            let mut bytes = Vec::new();
            for &(i, q) in &want {
                for v in [i, q] {
                    match fmt {
                        IqSampleFormat::Cf32 => bytes.extend(v.to_le_bytes()),
                        IqSampleFormat::Cs16 => {
                            bytes.extend(((v * 32_768.0).round() as i16).to_le_bytes())
                        }
                        IqSampleFormat::Cs8 => {
                            bytes.push(((v * 128.0).round().clamp(-128.0, 127.0) as i8) as u8)
                        }
                        IqSampleFormat::Cu8 => {
                            bytes.push((v * 128.0 + 128.0).round().clamp(0.0, 255.0) as u8)
                        }
                        IqSampleFormat::Cs24 => {
                            let x =
                                (v * 8_388_608.0).round().clamp(-8_388_608.0, 8_388_607.0) as i32;
                            bytes.extend(&x.to_le_bytes()[..3]);
                        }
                    }
                }
            }
            assert_eq!(bytes.len(), want.len() * fmt.bytes_per_sample(), "{fmt:?}");
            let (mut bi, mut bq) = (Vec::new(), Vec::new());
            fmt.convert(&bytes, &mut bi, &mut bq);
            for (k, &(i, q)) in want.iter().enumerate() {
                assert!(
                    (bi[k] - i).abs() <= tol + 1e-6,
                    "{fmt:?} I[{k}] {} vs {i}",
                    bi[k]
                );
                assert!(
                    (bq[k] - q).abs() <= tol + 1e-6,
                    "{fmt:?} Q[{k}] {} vs {q}",
                    bq[k]
                );
            }
        }
    }

    /// The byte path through the front end matches `Cf32` for every format,
    /// with samples split mid-way across calls.
    #[test]
    fn byte_forms_match_cf32_for_every_format() {
        let (fs, center) = (96_000, 7_000_000.0);
        let dial = center + 10_000.0;
        let f = tone_iq(fs, center, dial + 1200.0, 48_000, 0.4);
        let mut a = IqToAudio::new(stream(fs, center), dial).unwrap();
        let mut reference = Vec::new();
        a.push_cf32(&f, &mut reference);
        for fmt in [
            IqSampleFormat::Cs8,
            IqSampleFormat::Cu8,
            IqSampleFormat::Cs24,
        ] {
            let mut bytes = Vec::new();
            for &v in &f {
                match fmt {
                    IqSampleFormat::Cs8 => {
                        bytes.push(((v * 128.0).round().clamp(-128.0, 127.0) as i8) as u8)
                    }
                    IqSampleFormat::Cu8 => {
                        bytes.push((v * 128.0 + 128.0).round().clamp(0.0, 255.0) as u8)
                    }
                    _ => bytes.extend(&((v * 8_388_608.0).round() as i32).to_le_bytes()[..3]),
                }
            }
            let mut s = stream(fs, center);
            s.format = fmt;
            let mut b = IqToAudio::new(s, dial).unwrap();
            let mut out = Vec::new();
            let cut = 1_001;
            b.push_bytes(&bytes[..cut], &mut out);
            b.push_bytes(&bytes[cut..], &mut out);
            assert_eq!(out.len(), reference.len(), "{fmt:?}");
            // 8-bit quantisation noise (1/128 per component) is spread over
            // the wideband IQ and filtered down to the channel: compare RMS
            // error to the signal's, not sample by sample.
            let err = (out
                .iter()
                .zip(&reference)
                .map(|(x, y)| (x - y).powi(2))
                .sum::<f32>()
                / out.len() as f32)
                .sqrt();
            let sig = rms(&reference);
            let limit = if fmt == IqSampleFormat::Cs24 {
                1e-4
            } else {
                0.03
            };
            assert!(
                err / sig < limit,
                "{fmt:?}: error {} of signal {}",
                err,
                sig
            );
        }
    }

    #[test]
    fn placement_is_validated() {
        let s = stream(96_000, 14_200_000.0);
        // DC inside the band: dial 1 kHz below centre.
        assert_eq!(
            IqToAudio::new(s, 14_199_000.0).err(),
            Some(IqError::TooCloseToDc)
        );
        // Band edge.
        assert_eq!(
            IqToAudio::new(s, 14_200_000.0 + 47_000.0).err(),
            Some(IqError::OutsideBand)
        );
        assert_eq!(
            IqToAudio::new(s, 14_200_000.0 - 60_000.0).err(),
            Some(IqError::OutsideBand)
        );
        assert_eq!(
            IqToAudio::new(stream(8_000, 0.0), 0.0).err(),
            Some(IqError::RateTooLow)
        );
        // A large prime rate has no small L/M to 12 kHz.
        assert_eq!(
            IqToAudio::new(stream(999_983, 0.0), 1_000.0).err(),
            Some(IqError::UnsupportedRate)
        );
    }

    #[test]
    fn plan_reaches_12k() {
        for fs in [48_000u32, 250_000, 768_000, 912_000, 2_048_000, 2_400_000] {
            let (d, l, m) = plan(fs).unwrap();
            let out = fs as f64 / d as f64 * l as f64 / m as f64;
            assert!((out - 12_000.0).abs() < 1e-6, "fs {fs}: {out}");
            assert!(fs / d >= MIN_INTERMEDIATE_HZ || d == 1);
        }
    }

    /// [`twelve_khz_output_unchanged`]'s digests: (Fs, rate offset ppm, samples out, FNV-1a), measured 2026-12-05 before the 8 kHz window.
    const DIGESTS: [(u32, f64, usize, u64); 4] = [
        (48_000, 0.0, 0x8c1c, 0xaabe_a9ac_5238_6c16),
        (184_375, 0.0, 0x8c1c, 0x57de_57de_3cbf_a9d7),
        (768_000, 0.0, 0x8c1b, 0x3f29_607b_b309_7835),
        (184_375, 37.0, 0x8c12, 0x1b58_8775_f478_9293),
    ];

    /// The 12 kHz output, bit for bit, on a fixed IQ (three tones in deterministic noise) at three rates, with and without a rate
    /// offset: FNV-1a over the f32 bits, taken on the chain as it was before the 8 kHz window was added (2026-12-05). **Fails if** a
    /// change to the shared chain moves any 12 kHz filter, the NCO, the delay dropped or the shift-up.
    #[test]
    fn twelve_khz_output_unchanged() {
        let mut got = Vec::new();
        for (fs, ppm) in [
            (48_000u32, 0.0),
            (184_375, 0.0),
            (768_000, 0.0),
            (184_375, 37.0),
        ] {
            let dial = 7_074_000.0;
            let center = dial + fs as f64 / 8.0;
            let n = fs as usize * 3;
            let mut seed = 0x2545_f491_4f6c_dd1du64;
            let mut iq = Vec::with_capacity(2 * n);
            for k in 0..n {
                let (mut i, mut q) = (0.0f64, 0.0f64);
                for (f, a) in [
                    (dial + 700.0, 0.3),
                    (dial + 1_500.5, 0.2),
                    (dial + 2_950.0, 0.1),
                ] {
                    let ph = TAU * (f - center) * k as f64 / fs as f64;
                    i += a * ph.cos();
                    q += a * ph.sin();
                }
                for v in [&mut i, &mut q] {
                    seed ^= seed << 13;
                    seed ^= seed >> 7;
                    seed ^= seed << 17;
                    *v += ((seed >> 11) as f64 / (1u64 << 53) as f64 - 0.5) * 0.05;
                }
                iq.push(i as f32);
                iq.push(q as f32);
            }
            let mut fe = IqToAudio::new(stream(fs, center), dial).unwrap();
            if ppm != 0.0 {
                fe.set_rate_offset_ppm(ppm);
            }
            let mut out = Vec::new();
            for block in iq.chunks(2 * 4_321) {
                fe.push_cf32(block, &mut out);
            }
            let mut h = 0xcbf2_9ce4_8422_2325u64;
            for v in &out {
                for b in v.to_bits().to_le_bytes() {
                    h ^= b as u64;
                    h = h.wrapping_mul(0x0000_0100_0000_01b3);
                }
            }
            got.push((fs, ppm, out.len(), h));
        }
        let want: [(u32, f64, usize, u64); 4] = DIGESTS;
        assert_eq!(got, want.to_vec(), "the 12 kHz output moved: {got:x?}");
    }

    /// The 8 kHz output of a tone: amplitude, and frequency from the phase of the steady tail (fit over the tail's last second).
    fn tone_at_8k(fs: u32, audio_hz: f64, ppm: f64) -> (f32, f64, Vec<f32>) {
        let center = 14_200_000.0;
        let dial = center + fs as f64 / 8.0;
        let mut fe =
            IqToAudio::with_audio_rate(stream(fs, center), dial, AudioRate::Hz8000).unwrap();
        // the samples are taken at fs (1 + eps): the tone's phase steps by its true frequency over fs (1 + eps)
        let eps = ppm * 1e-6;
        let n = fs as usize * 3;
        let mut iq = Vec::with_capacity(2 * n);
        for k in 0..n {
            let ph = TAU * (dial + audio_hz - center) * k as f64 / (fs as f64 * (1.0 + eps));
            iq.push(0.5 * ph.cos() as f32);
            iq.push(0.5 * ph.sin() as f32);
        }
        if ppm != 0.0 {
            fe.set_rate_offset_ppm(ppm);
        }
        let mut out = Vec::new();
        for block in iq.chunks(2 * 3_001) {
            fe.push_cf32(block, &mut out);
        }
        assert_eq!(fe.audio_rate(), AudioRate::Hz8000);
        let tail = &out[out.len() - 8_000..];
        let a = rms(tail) * core::f32::consts::SQRT_2;
        // frequency: the phase advance of the tone between the two halves of the tail
        let base = out.len() - 8_000;
        let (h1, h2) = tail.split_at(4_000);
        let phase = |part: &[f32], start: usize| {
            let (mut re, mut im) = (0.0f64, 0.0f64);
            for (j, &v) in part.iter().enumerate() {
                let ph = TAU * audio_hz * (start + j) as f64 / 8_000.0;
                re += v as f64 * ph.cos();
                im -= v as f64 * ph.sin();
            }
            im.atan2(re)
        };
        let d = phase(h2, base + 4_000) - phase(h1, base);
        let d = (d + core::f64::consts::PI).rem_euclid(TAU) - core::f64::consts::PI;
        // the phase drift over 0.5 s is the frequency error
        (a, audio_hz + d / TAU / 0.5, out)
    }

    /// An analytic tone at dial + 1500 Hz comes out of the 8 kHz chain as a 1500 Hz real tone of its amplitude, at every rate.
    /// **Fails if** the window's centre or the shift back up is wrong (the tone lands at 500 or 2 500 Hz), or the gain moves.
    #[test]
    fn eight_khz_tone_level_and_frequency() {
        for fs in [48_000u32, 96_000, 192_000, 184_375, 768_000] {
            let (a, f, _) = tone_at_8k(fs, 1_500.0, 0.0);
            assert!((a - 0.5).abs() < 0.02, "fs {fs}: amplitude {a}");
            assert!((f - 1_500.0).abs() < 0.05, "fs {fs}: frequency {f}");
        }
    }

    /// What lies outside the 8 kHz window: the other sideband (audio -500 Hz), and audio 4 500 and 6 000 Hz (past its stop edge and
    /// past the 8 kHz Nyquist): each at least 110 dB down. **Fails if** the cascade, the resampler or the sharp filter keeps the
    /// 12 kHz window's edges at 8 kHz.
    #[test]
    fn eight_khz_rejects_the_other_sideband_and_what_is_above() {
        for fs in [48_000u32, 184_375, 768_000] {
            for f in [-500.0, 4_500.0, 6_000.0] {
                let (_, _, out) = tone_at_8k(fs, f, 0.0);
                let tail = &out[out.len() - 8_000..];
                let db = 20.0
                    * ((rms(tail) * core::f32::consts::SQRT_2) / 0.5)
                        .max(1e-12)
                        .log10();
                assert!(db < -110.0, "fs {fs}: audio {f} Hz at {db:.1} dB");
            }
        }
    }

    /// Audio index 0 is IQ sample 0 at 8 kHz as at 12 kHz: a tone's phase at the 8 kHz output equals its phase at the 12 kHz
    /// output at the same instant (8 kHz index k is 12 kHz index 1.5 k). **Fails if** the 8 kHz resampler's group delay is not
    /// dropped, or dropped in 12 kHz samples (every DT would move).
    #[test]
    fn eight_khz_index_zero_is_iq_sample_zero() {
        for fs in [48_000u32, 184_375, 768_000] {
            let center = 14_200_000.0;
            let dial = center + fs as f64 / 8.0;
            let n = fs as usize * 2;
            let iq = tone_iq(fs, center, dial + 1_234.0, n, 0.5);
            let mut a8 = Vec::new();
            let mut a12 = Vec::new();
            IqToAudio::with_audio_rate(stream(fs, center), dial, AudioRate::Hz8000)
                .unwrap()
                .push_cf32(&iq, &mut a8);
            IqToAudio::new(stream(fs, center), dial)
                .unwrap()
                .push_cf32(&iq, &mut a12);
            // the phase of the 1 234 Hz tone over the same stretch of time, each from its own samples
            let phase = |x: &[f32], rate: f64, from_s: f64, len_s: f64| {
                let (a, b) = ((from_s * rate) as usize, ((from_s + len_s) * rate) as usize);
                let (mut re, mut im) = (0.0f64, 0.0f64);
                for (j, &v) in x[a..b].iter().enumerate() {
                    let ph = TAU * 1_234.0 * (a + j) as f64 / rate;
                    re += v as f64 * ph.cos();
                    im -= v as f64 * ph.sin();
                }
                im.atan2(re)
            };
            let d = phase(&a8, 8_000.0, 1.0, 0.5) - phase(&a12, 12_000.0, 1.0, 0.5);
            let turns = ((d + core::f64::consts::PI).rem_euclid(TAU) - core::f64::consts::PI) / TAU;
            assert!(
                turns.abs() < 0.02,
                "fs {fs}: 8 kHz {turns:+.4} turn off the 12 kHz output"
            );
        }
    }

    /// A source 500 ppm off its nominal rate, at 8 kHz: with the offset given, the tone is back at 1 500 Hz. **Fails if** the rate
    /// stage is not built or not applied at 8 kHz (measured with it never built: the tone 0.25 Hz off, the NCO's retune having taken
    /// out the dial's share of the offset).
    #[test]
    fn eight_khz_follows_a_rate_offset() {
        let (a, f, _) = tone_at_8k(184_375, 1_500.0, 500.0);
        assert!((a - 0.5).abs() < 0.02, "amplitude {a}");
        assert!((f - 1_500.0).abs() < 0.05, "frequency {f}");
    }
}
