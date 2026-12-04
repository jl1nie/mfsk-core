// Reached only by the low-memory decoders (`decode_block_low_mem`, `band_bb`), which are `__internal` (`internal-testing`) since 2026-12-01: without it
// nothing outside this module uses the parts of it that are for them.
#![cfg_attr(not(feature = "internal-testing"), allow(dead_code))]
// SPDX-License-Identifier: GPL-3.0-only
//! The per-symbol tone spectra of one candidate by a time-domain FIR decimator, `ft8b.f90`'s way without
//! its 192 000-point FFT: mix the candidate's tone 0 to DC, decimate the input to 200 Hz in three short stages
//! (12 kHz: 3:1, 4:1, 5:1; 8 kHz, [`Ft8Rate`]: 2:1, 4:1, 5:1), and take a 32-point DFT of each symbol's 32 samples at the 8 tone bins.
//!
//! `ft8_downsample.f90` makes the same 200 Hz baseband (`cd0`) from a 192 000-point FFT of the whole slot
//! (1.5 MB, and the FFT, which the embedded planners do not carry); `fill_symbol_spectra_goertzel` makes the
//! tone spectra straight from the 12 kHz samples, 632 DFTs of 1920 samples per candidate. This is the
//! third way: the cost is one pass over the candidate's input samples (the mixer and the first, 15-tap
//! at 12 kHz, 11-tap at 8 kHz, stage), the rest runs at 4 kHz and below. On `qso3_busy.wav`, 30 candidates, host, scalar f32: about 4.5x
//! faster than Goertzel's 632 DFTs per candidate (21.7 ms against 102.8 ms with the first, shorter filters).
//!
//! **Streaming**: a candidate's baseband is built sample by sample ([`Cd0Stream`]), each stage keeping only
//! its filter history (under 1 KB), so a candidate costs its 200 Hz baseband (3 200 complex samples, 25.6 KB)
//! and nothing else, and one forward read of the audio can feed several candidates at once
//! ([`build_group`]): the radio reads its SD card forward, in blocks, and cannot hold the slot.
//!
//! **The baseband is the slot's**, as `ft8_downsample.f90`'s is: sample `i` is centred on input sample `60 i`
//! (`40 i` at 8 kHz; `i / 200` s), `CD0_LEN` samples. `fine_refine_3stage` (`ft8b.f90`'s stages A-C) runs on it as it runs on
//! the host's, and the symbol spectra are read at `(0.5 + dt) * 200 + 32 k`: the symbol grid is the 5 ms one
//! of the 200 Hz rate, as in WSJT-X.
//!
//! **A deliberate divergence from WSJT-X**: its `cd0` is a tapered spectral window of one big FFT, this a
//! cascade of windowed-sinc FIR filters (Kaiser, `beta` 6) with the same job: pass the 8 tones and what
//! GFSK leaves around them (0-55 Hz above tone 0), refuse what would alias onto them at the 200 Hz rate.
//! The filters' group delay is an integer number of input samples, so output `i` is centred exactly on
//! input sample `60 i` (`40 i`).

use crate::engine::trig;
use alloc::vec::Vec;

#[cfg(not(feature = "std"))]
#[allow(unused_imports)]
use num_traits::Float;

use super::super::params::NN;
use super::fill_symbol_spectra::{SymMask, sym_in_mask};
use super::types::{Ft8Rate, TX_START_OFFSET_S};
use crate::engine::dsp::fir_decimate::{FirStage, design_lowpass_kaiser};
use crate::engine::dsp::nco::Rotor;
use crate::engine::scalar::Cmplx;
use crate::engine::source::PcmSource;
use crate::ft8::refine_fine::CD0_LEN;
use num_complex::Complex;

/// Stage 1: input rate -> 4 kHz. Cutoff 1972 Hz. At 12 kHz (M1 3): 15 taps, a Kaiser filter of `N` taps has a transition band of
/// about `(A - 8) / (2.285 (N - 1))` radians (`A` the stopband attenuation, 63 dB at `beta` 6), which has to
/// end before the first frequency that folds onto the tones: 3 945 Hz here, 945 Hz at stage 2, 145 Hz at 3.
/// 9 taps and 17 taps (the first try) left 990 Hz only 28 dB down; `the_cascade_is_flat_...` pins it.
/// At 8 kHz (M1 2) the same fold is at 3 945 Hz of an input whose Nyquist is 4 000: the transition is wider in
/// radians (1.55 against 1.03), so fewer taps: `the_8k_cascade_is_flat_...` fails at 7 and passes at 9 (measured), so 11
/// leaves two taps of margin.
const N1: usize = 15;
const M1: usize = 3;
const N1_8K: usize = 11;
const M1_8K: usize = 2;
/// Stage 2: 4 kHz -> 1 kHz. Cutoff 500 Hz, 25 taps; stops from 945 Hz (1000 - 55).
const N2: usize = 25;
const M2: usize = 4;
/// Stage 3: 1 kHz -> 200 Hz. Cutoff 102 Hz; stops from 145 Hz (200 - 55).
const N3: usize = 43;
const M3: usize = 5;
/// The scale of the tone spectra: the Goertzel sums' of a **12 kHz** slot (60 samples a baseband sample), whatever the input
/// rate, so that what reads them (LLRs, `sync_quality`, SNR) sees the same numbers for the same signal at either rate.
const SPECTRA_SCALE: f32 = 60.0;
/// Output (200 Hz) samples per FT8 symbol: 0.16 s.
const SYM: usize = 32;
/// `FirStage`'s history margin, samples: its history is compacted (a copy of `ntaps` samples) every this many inputs, so a
/// small one costs a few percent on the first stage and a large one costs heap per candidate (a group of 4 holds 4 cascades).
const HIST_MARGIN: usize = 32;

/// The filters and the DFT table, built once per decode and shared by all candidates.
pub(super) struct Cd0Filters {
    rate: Ft8Rate,
    /// Stage 1's decimation (3 at 12 kHz, 2 at 8 kHz).
    m1: usize,
    /// Group delay of the cascade, in input samples (an integer: all three filters have an odd length).
    delay: i64,
    /// The three stages' taps (Kaiser, `beta` 6, `engine::dsp::fir_decimate::design_lowpass_kaiser`), copied into a
    /// `FirStage` per candidate.
    t1: Vec<f32>,
    t2: Vec<f32>,
    t3: Vec<f32>,
    /// `exp(-j 2 pi k n / 32)` for the 8 tone bins `k` and the 32 samples `n` of a symbol.
    dft: [[(f32, f32); SYM]; 8],
}

impl Cd0Filters {
    pub(super) fn new(rate: Ft8Rate) -> Self {
        let (n1, m1) = match rate {
            Ft8Rate::Hz12000 => (N1, M1),
            Ft8Rate::Hz8000 => (N1_8K, M1_8K),
        };
        let mut dft = [[(0.0f32, 0.0f32); SYM]; 8];
        for (k, row) in dft.iter_mut().enumerate() {
            for (n, v) in row.iter_mut().enumerate() {
                let a = -core::f32::consts::TAU * ((k * n) % SYM) as f32 / SYM as f32;
                *v = (trig::cosf(a), trig::sinf(a));
            }
        }
        Self {
            rate,
            m1,
            delay: ((n1 - 1) / 2 + m1 * (N2 - 1) / 2 + m1 * M2 * (N3 - 1) / 2) as i64,
            t1: design_lowpass_kaiser(n1, 1972.0 / f64::from(rate.hz()), 6.0),
            t2: design_lowpass_kaiser(N2, 500.0 / 4_000.0, 6.0),
            t3: design_lowpass_kaiser(N3, 102.0 / 1_000.0, 6.0),
            dft,
        }
    }
}

/// Input samples mixed and filtered per block.
pub(super) const BLOCK: usize = 256;

/// Block scratch for [`Cd0Stream::feed`] (planar I / Q of the mixed block and of each stage's output), made once for a group
/// of candidates: about 3 KB, instead of that much per candidate.
pub(super) struct Scratch {
    /// The mixer's phasors for one block.
    pub(super) ph: ([f32; BLOCK], [f32; BLOCK]),
    pub(super) s1: (Vec<f32>, Vec<f32>),
    pub(super) s2: (Vec<f32>, Vec<f32>),
    pub(super) s3: (Vec<f32>, Vec<f32>),
}

impl Scratch {
    /// Scratch for a cascade whose first stage decimates by `m1`.
    pub(super) fn new(m1: usize) -> Self {
        let v = |n: usize| (Vec::with_capacity(n), Vec::with_capacity(n));
        Self {
            ph: ([0.0; BLOCK], [0.0; BLOCK]),
            s1: v(BLOCK / m1 + 2),
            s2: v(BLOCK / (m1 * M2) + 2),
            s3: v(BLOCK / (m1 * M2 * M3) + 2),
        }
    }
}

/// One candidate's 200 Hz baseband, being built from the audio as it arrives. Feed it the samples in order
/// with [`Cd0Stream::feed`] (it takes what it needs and ignores the rest) until [`Cd0Stream::done`].
pub(super) struct Cd0Stream {
    freq_hz: f32,
    /// First input sample the baseband needs, and the next one it expects.
    origin: i64,
    at: i64,
    /// The mixer: `exp(-j 2 pi f n / rate)` for the input sample `n` (exact in the phase, no `f64` per sample).
    rot: Rotor,
    s1: FirStage,
    s2: FirStage,
    s3: FirStage,
    out: Vec<Complex<f32>>,
}

impl Cd0Stream {
    /// A baseband for the signal whose tone 0 is at `freq_hz`.
    pub(super) fn new(f: &Cd0Filters, freq_hz: f32) -> Self {
        // `FirStage` centres its output 0 on its input 0 (its history before the stream is zeros, as the audio before
        // the slot is), so the stream starts at sample 0 and the cascade's first output is centred on it
        let origin = 0;
        Self {
            freq_hz,
            origin,
            at: origin,
            rot: Rotor::new(f64::from(freq_hz), f.rate.hz() as f32, origin),
            s1: FirStage::from_taps(&f.t1, f.m1, HIST_MARGIN),
            s2: FirStage::from_taps(&f.t2, M2, HIST_MARGIN),
            s3: FirStage::from_taps(&f.t3, M3, HIST_MARGIN),
            out: Vec::with_capacity(CD0_LEN),
        }
    }

    /// The first input sample this baseband needs.
    pub(super) fn origin(&self) -> i64 {
        self.origin
    }

    pub(super) fn done(&self) -> bool {
        self.out.len() >= CD0_LEN
    }

    /// Feed the samples `start..start + samples.len()`. They must follow what was fed before (or start
    /// before `origin`, whose earlier part is ignored); a gap is a bug in the caller. `sc` is the block
    /// scratch, shared by the streams of a group fed in turn.
    pub(super) fn feed(&mut self, start: i64, samples: &[i16], sc: &mut Scratch) {
        let end = start + samples.len() as i64;
        if self.done() || end <= self.at {
            return;
        }
        assert!(start <= self.at, "cd0 stream: a gap in the audio fed to it");
        for chunk in samples[(self.at - start) as usize..].chunks(BLOCK) {
            // the mixer writes straight into the first stage's history; the three stages a block at a time
            // (`FirStage::push_block_with` gives `push_one`'s outputs, bit for bit)
            sc.s1.0.clear();
            sc.s1.1.clear();
            let rot = &mut self.rot;
            let ph = &mut sc.ph;
            self.s1.push_block_with(
                chunk.len(),
                |di, dq, k| {
                    let n = di.len();
                    rot.fill(&mut ph.0[..n], &mut ph.1[..n]);
                    for j in 0..n {
                        let x = chunk[k + j] as f32;
                        di[j] = x * ph.0[j];
                        dq[j] = x * ph.1[j];
                    }
                },
                &mut sc.s1.0,
                &mut sc.s1.1,
            );
            self.at += chunk.len() as i64;
            sc.s2.0.clear();
            sc.s2.1.clear();
            self.s2
                .push_block(&sc.s1.0, &sc.s1.1, &mut sc.s2.0, &mut sc.s2.1);
            sc.s3.0.clear();
            sc.s3.1.clear();
            self.s3
                .push_block(&sc.s2.0, &sc.s2.1, &mut sc.s3.0, &mut sc.s3.1);
            for (&re, &im) in sc.s3.0.iter().zip(&sc.s3.1) {
                if self.out.len() < CD0_LEN {
                    self.out.push(Complex::new(re, im));
                }
            }
            if self.done() {
                break;
            }
        }
    }

    pub(super) fn finish(self) -> Cd0 {
        let mut cd0 = self.out;
        cd0.resize(CD0_LEN, Complex::new(0.0, 0.0));
        Cd0 {
            freq_hz: self.freq_hz,
            cd0,
        }
    }
}

/// One candidate's 200 Hz baseband: sample `i` is centred on input sample `60 i` (`40 i` at 8 kHz), `CD0_LEN` of them, tone 0
/// at DC.
pub(super) struct Cd0 {
    /// The frequency tone 0 was mixed to DC from.
    pub(super) freq_hz: f32,
    pub(super) cd0: Vec<Complex<f32>>,
}

impl Cd0 {
    /// Move tone 0 by `delf_hz` (a refinement of the mixing frequency): multiply by `exp(-j 2 pi delf n / 200)`,
    /// the baseband a mixer at `freq_hz + delf_hz` would have made.
    pub(super) fn shift_freq(&mut self, delf_hz: f32) {
        let mut rot = Rotor::new(f64::from(delf_hz), 200.0, 0);
        for c in self.cd0.iter_mut() {
            let (re, im) = rot.next();
            *c *= Complex::new(re, im);
        }
        self.freq_hz += delf_hz;
    }
}

/// Build the basebands of `freqs` (tone-0 frequencies, Hz) from one forward read of `src`: a [`Cd0Stream`]
/// each, all fed from the same blocks.
pub(super) fn build_group<A: PcmSource>(f: &Cd0Filters, src: &mut A, freqs: &[f32]) -> Vec<Cd0> {
    let mut streams: Vec<Cd0Stream> = freqs.iter().map(|&fr| Cd0Stream::new(f, fr)).collect();
    // every stream starts at the same sample here (the slot's origin), so the read is one sweep from there
    let mut at = streams.first().map_or(0, |s| s.origin());
    let mut block = [0i16; 1024];
    let mut sc = Scratch::new(f.m1);
    while at < src.len() as i64 + f.delay && streams.iter().any(|s| !s.done()) {
        src.read(at, &mut block);
        for s in streams.iter_mut() {
            s.feed(at, &block, &mut sc);
        }
        at += block.len() as i64;
    }
    streams.into_iter().map(Cd0Stream::finish).collect()
}

/// `fill_symbol_spectra_goertzel`'s contract from a [`Cd0`]: the 8 tone spectra of each symbol `mask`
/// names, scaled to the Goertzel sums' of a 12 kHz slot (x 60, the 12 kHz decimation, kept at every rate). The symbols start at the 200 Hz sample
/// nearest `(0.5 + dt_sec) * 200`.
pub(super) fn fill_from_cd0(
    f: &Cd0Filters,
    out: &mut [[Cmplx<f32>; 8]; 79],
    cd0: &Cd0,
    dt_sec: f32,
    mask: SymMask,
    np2: Option<i64>,
) {
    let i0 = ((TX_START_OFFSET_S + dt_sec) * 200.0).round() as i64;
    for sym in 0..NN {
        if !sym_in_mask(sym, mask) {
            continue;
        }
        let base = i0 + (SYM * sym) as i64;
        // `ft8b.f90`: `if(i1.ge.0 .and. i1+31.le.NP2-1) csymb=cd0(i1:i1+31)`, else the symbol is zero (the experiment's `FineMode::Np2`).
        if let Some(n) = np2
            && (base < 0 || base + SYM as i64 - 1 > n - 1)
        {
            for k in 0..8 {
                out[sym][k] = Cmplx { re: 0.0, im: 0.0 };
            }
            continue;
        }
        for (k, row) in f.dft.iter().enumerate() {
            let (mut a, mut b) = (0.0f32, 0.0f32);
            for n in 0..SYM {
                let idx = base + n as i64;
                if idx < 0 || idx as usize >= CD0_LEN {
                    continue;
                }
                let x = cd0.cd0[idx as usize];
                let (c, s) = row[n];
                a += x.re * c - x.im * s;
                b += x.re * s + x.im * c;
            }
            out[sym][k] = Cmplx {
                re: a * SPECTRA_SCALE,
                im: b * SPECTRA_SCALE,
            };
        }
    }
}

#[cfg(test)]
#[allow(deprecated)] // the deprecated Goertzel is the reference these tests compare the FIR chain against
mod tests {
    use super::*;
    use crate::engine::source::{CountingSource, SliceSource};
    use crate::engine::tx::{message_to_tones, synthesize_i16};
    use crate::ft8::Ft8;
    use crate::ft8::decode_block::fill_symbol_spectra::fill_symbol_spectra_goertzel;
    use crate::msg::wsjt77::pack77;

    /// A slot holding one clean signal of tone-0 frequency `freq` starting at `dt`, and its 79 tones.
    fn slot_with(freq: f32, dt: f32) -> (Vec<i16>, Vec<u8>) {
        let m77 = pack77("CQ", "K1ABC", "FN42").unwrap();
        let tones = message_to_tones::<Ft8>(&m77);
        let pcm = synthesize_i16::<Ft8>(&tones, 12_000, freq, 8000);
        let mut slot = vec![0i16; 180_000];
        let at = ((0.5 + dt) * 12_000.0).round() as usize;
        slot[at..at + pcm.len()].copy_from_slice(&pcm);
        (slot, tones)
    }

    type Spectra = [[Cmplx<f32>; 8]; 79];

    fn all_symbols(f: &mut Spectra, fill: &mut dyn FnMut(&mut Spectra, SymMask)) {
        fill(f, SymMask::SyncOnly);
        fill(f, SymMask::DataOnly);
    }

    fn one(f: &Cd0Filters, slot: &[i16], freq: f32) -> Cd0 {
        build_group(f, &mut SliceSource(slot), &[freq])
            .pop()
            .unwrap()
    }

    /// The baseband path's tone spectra are the Goertzel path's, to a few percent, on a clean signal: the same
    /// strongest tone in every one of the 79 symbols, the transmitted tone's magnitude within 5 %, and the
    /// other seven tones below 15 % of it. A symbol grid off by 5 ms, a group delay out by 90 samples or a
    /// scale that is not the 60 of the decimation moves the magnitude by more than that. (`dt` is a multiple
    /// of 5 ms here: the baseband's grid is the 200 Hz one.)
    #[test]
    fn tone_spectra_match_goertzel_on_a_clean_signal() {
        let filters = Cd0Filters::new(Ft8Rate::Hz12000);
        for (freq, dt) in [(217.3f32, -0.45f32), (1234.567, 0.31), (2987.2, 0.74)] {
            let (slot, tones) = slot_with(freq, dt);
            let mut g = [[Cmplx::<f32>::default(); 8]; 79];
            all_symbols(&mut g, &mut |cs, m| {
                fill_symbol_spectra_goertzel(cs, &slot, freq, dt, m)
            });
            let mut f = [[Cmplx::<f32>::default(); 8]; 79];
            let cd0 = one(&filters, &slot, freq);
            all_symbols(&mut f, &mut |cs, m| {
                fill_from_cd0(&filters, cs, &cd0, dt, m, None)
            });
            for (sym, &tone) in tones.iter().enumerate() {
                let tone = tone as usize;
                let mag = |c: &Cmplx<f32>| (c.re * c.re + c.im * c.im).sqrt();
                let (mg, mf) = (mag(&g[sym][tone]), mag(&f[sym][tone]));
                assert!(
                    (mf / mg - 1.0).abs() < 0.05,
                    "f {freq} dt {dt} symbol {sym}: baseband {mf} against Goertzel {mg}"
                );
                for k in (0..8).filter(|&k| k != tone) {
                    assert!(
                        mag(&f[sym][k]) < 0.15 * mf,
                        "f {freq} dt {dt} symbol {sym}: tone {k} leaks {}",
                        mag(&f[sym][k]) / mf
                    );
                }
            }
        }
    }

    /// The cascade's amplitude response to a tone `x` Hz above the carrier `f0`, at input rate `rate`: mixing it to `x` Hz
    /// and reading the baseband's amplitude (a cosine mixes to amp/2 at +x).
    fn response_at(rate: Ft8Rate, f0: f32, x: f32) -> f32 {
        let filters = Cd0Filters::new(rate);
        let hz = rate.hz() as f32;
        let amp = 8000.0f32;
        let slot: Vec<i16> = (0..15 * rate.hz() as usize)
            .map(|n| (amp * (core::f32::consts::TAU * (f0 + x) * n as f32 / hz).cos()) as i16)
            .collect();
        let cd0 = one(&filters, &slot, f0);
        // steady state, well inside the slot
        let (mut a, mut n) = (0.0f32, 0);
        for c in &cd0.cd0[1000..1000 + 4 * SYM] {
            a += c.norm();
            n += 1;
        }
        a / n as f32 / (amp / 2.0)
    }

    /// The cascade's amplitude response after mixing: flat over the 0-50 Hz the eight tones and their
    /// GFSK skirts occupy, and at least 40 dB down at the frequencies the rate changes would fold onto it.
    /// Measured by mixing a tone `x` Hz above `f0` to `x` Hz and reading the baseband's amplitude.
    #[test]
    fn the_cascade_is_flat_over_the_tones_and_blind_to_what_would_alias() {
        let (rate, f0) = (Ft8Rate::Hz12000, 1500.0f32);
        let response = |x: f32| response_at(rate, f0, x);
        for x in [0.0f32, 6.25, 20.0, 43.75, 50.0] {
            let r = response(x);
            assert!((r - 1.0).abs() < 0.02, "{x} Hz: response {r}");
        }
        // What folds onto -10..+55 Hz of the final 200 Hz baseband, stage by stage: 200 k +- 55 Hz at stage 3's
        // input (1 kHz), 1 000 k +- 55 at stage 2's (4 kHz), 4 000 +- 55 at stage 1's (12 kHz); one hazard
        // frequency each, below and above DC.
        for x in [
            -150.0f32, 150.0, 250.0, 400.0, -400.0, 950.0, 990.0, -1000.0, 1050.0, 1990.0, 3950.0,
            3990.0, 4010.0,
        ] {
            let r = response(x);
            assert!(r < 0.01, "{x} Hz: response {r} (not 40 dB down)");
        }
    }

    /// The same at 8 kHz, where stage 1 is 8 kHz -> 4 kHz (M1 2) and is the only stage that differs. A real tone
    /// of the slot reaches the baseband at two offsets from the carrier (`+x` and, from its negative-frequency
    /// image, `-(2 f0 + x)`), so the hazards are probed at two carriers: the stage-1 fold (offsets 3 945..4 000,
    /// the Nyquist of the input) is reached by the image of a tone at `3 990 - f0`, and every one of the 12 kHz list
    /// that a tone of the slot can reach (below 4 kHz) is in it. Fails if `N1_8K` is too short for the fold or
    /// `M1_8K`, the cutoff or the mixer rate is wrong.
    #[test]
    fn the_8k_cascade_is_flat_over_the_tones_and_blind_to_what_would_alias() {
        let rate = Ft8Rate::Hz8000;
        for f0 in [1500.0f32, 2200.0] {
            for x in [0.0f32, 6.25, 20.0, 43.75, 50.0] {
                let r = response_at(rate, f0, x);
                assert!((r - 1.0).abs() < 0.02, "f0 {f0}, {x} Hz: response {r}");
            }
            for x in [
                -150.0f32,
                150.0,
                250.0,
                400.0,
                -400.0,
                950.0,
                990.0,
                -1000.0,
                1050.0,
                1500.0,
                1990.0,
                3000.0 - f0,
            ] {
                // the tone itself must be below Nyquist and above DC
                if !(20.0..3980.0).contains(&(f0 + x)) {
                    continue;
                }
                let r = response_at(rate, f0, x);
                assert!(r < 0.01, "f0 {f0}, {x} Hz: response {r} (not 40 dB down)");
            }
            // the image of a tone at `3990 - f0` lands 3 990 Hz below the carrier: the stage-1 fold, folded by 4 000
            // onto +10 Hz of the baseband
            let x = 3990.0 - 2.0 * f0;
            let r = response_at(rate, f0, x);
            assert!(
                r < 0.01,
                "f0 {f0}: the image of the Nyquist fold, response {r}"
            );
        }
    }

    /// A tone that runs to the end of the slot is still in the baseband's last samples that are centred inside it: the
    /// loop that feeds the cascade runs `delay` input samples past the slot's end (zeros), so the filters' tail is
    /// flushed. A delay that is too short leaves the last few outputs (about 5 at 8 kHz, 4 at 12 kHz) at zero.
    #[test]
    fn the_baseband_reaches_the_end_of_the_slot() {
        for rate in [Ft8Rate::Hz12000, Ft8Rate::Hz8000] {
            let filters = Cd0Filters::new(rate);
            let hz = rate.hz() as f32;
            // Slots whose last 1024-sample read ends 0 and 150 samples past their end: the loop runs `delay` input samples
            // past the end, so a delay shorter than the group delay (197 at 8 kHz, 295 at 12 kHz) stops early on the second
            // and leaves the filters' tail unflushed; on the first any delay above 0 reads one more block.
            for gap in [0usize, 150] {
                let len = (15 * rate.hz() as usize) / 1024 * 1024 - gap;
                let slot: Vec<i16> = (0..len)
                    .map(|n| {
                        (8000.0 * (core::f32::consts::TAU * 1500.0 * n as f32 / hz).cos()) as i16
                    })
                    .collect();
                let cd0 = build_group(&filters, &mut SliceSource(&slot), &[1500.0])
                    .pop()
                    .unwrap();
                // the last baseband sample centred inside the slot: input (len - 1) / decim, decim = hz / 200
                let last = (slot.len() - 1) / (rate.hz() as usize / 200);
                let (inside, before) = (cd0.cd0[last - 1].norm(), cd0.cd0[last - 40].norm());
                assert!(
                    inside > 0.9 * before,
                    "{rate:?} gap {gap}: baseband sample {} is {inside} against {before} before it",
                    last - 1
                );
                // and nothing beyond what the input fed it: the samples centred after the slot decay to zero
                assert!(
                    cd0.cd0[last + 40].norm() < 0.01 * before,
                    "{rate:?} gap {gap}: after the slot"
                );
            }
        }
    }

    /// Several basebands from one forward read are each the baseband built alone: the streams share the
    /// blocks, not state. And the read is one sweep of the slot (what the radio can afford), whatever the
    /// number of candidates.
    #[test]
    fn a_group_is_built_from_one_forward_read_and_equals_the_basebands_built_alone() {
        let filters = Cd0Filters::new(Ft8Rate::Hz12000);
        let (slot, _) = slot_with(1234.567, 0.31);
        let freqs = [217.3f32, 1234.567, 1240.0, 2987.2];
        let mut src = CountingSource::new(SliceSource(&slot[..]));
        let group = build_group(&filters, &mut src, &freqs);
        let c = src.cost();
        assert_eq!(c.restarts, 0, "{c:?}");
        assert_eq!(c.samples_skipped, 0, "{c:?}");
        assert!(c.samples_read as usize <= slot.len() + 1024, "{c:?}");
        for (g, &fr) in group.iter().zip(&freqs) {
            let alone = one(&filters, &slot, fr);
            assert_eq!(alone.cd0.len(), g.cd0.len());
            for (a, b) in alone.cd0.iter().zip(&g.cd0) {
                assert_eq!(a.re.to_bits(), b.re.to_bits());
                assert_eq!(a.im.to_bits(), b.im.to_bits());
            }
        }
    }

    /// `shift_freq` is the baseband a mixer at the shifted frequency would have made.
    #[test]
    fn shifting_a_baseband_is_remixing_it() {
        let filters = Cd0Filters::new(Ft8Rate::Hz12000);
        let (slot, _) = slot_with(1000.0, 0.0);
        let mut a = one(&filters, &slot, 1000.0);
        a.shift_freq(1.5);
        let b = one(&filters, &slot, 1001.5);
        let err: f32 = a
            .cd0
            .iter()
            .zip(&b.cd0)
            .map(|(x, y)| (x - y).norm())
            .fold(0.0, f32::max);
        let peak: f32 = b.cd0.iter().map(|y| y.norm()).fold(0.0, f32::max);
        assert!(
            err < 0.01 * peak,
            "worst difference {err} against a peak of {peak}"
        );
    }
}
