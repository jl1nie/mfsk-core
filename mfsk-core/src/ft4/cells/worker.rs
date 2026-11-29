// SPDX-License-Identifier: GPL-3.0-only
//! One candidate: the refinement and the symbol spectra by a direct DFT of the audio, the gate, the decoder's ladder.

use alloc::vec;
use alloc::vec::Vec;

use num_complex::Complex;
#[cfg(not(feature = "std"))]
#[allow(unused_imports)]
// needed with no std in the graph; a dep linking std (the dev-only rustfft) makes f32's own methods shadow it
use num_traits::Float;

use crate::engine::frame::{DecodeResult, DecodeStrictness};
use crate::engine::ft4_coarse::Ft4SnrProfile;
use crate::engine::llr::sync_quality;
use crate::engine::pipeline::{AcceptAll, LadderCtx, QsoFreq, decode_cs_ladder, ft4_snr_db};
use crate::engine::sync::{SyncCandidate, sync_power_cv};
use crate::engine::{FrameLayout, ModulationParams};
use crate::ft4::Ft4;

use super::options::Ft4CellsOptions;
use super::search::{COSTAS, Ft4CellsCand};
use super::{NSPS, SAMPLE_RATE_HZ};

/// BP iterations: `ft4_decode.f90:194` (the faithful path's value for FT4).
const BP_MAX_ITER: u32 = 40;
/// Carrier step of the refinement, Hz (a quarter of a bin).
const REF_CARRIER_STEP_HZ: f32 = 2.6;
/// The DFT of `x[..NSPS]` at `w` radians a sample, f32, the phasor advanced a sample at a time (`x` past its end is zero).
fn dft_symbol(x: &[i16], w: f32) -> Complex<f32> {
    let step = Complex::new(w.cos(), w.sin());
    let mut ph = Complex::new(1.0f32, 0.0);
    let mut acc = Complex::new(0.0f32, 0.0);
    for &v in x.iter().take(NSPS) {
        acc += ph * f32::from(v);
        ph *= step;
    }
    acc
}

/// Radians a sample of tone `t` above carrier `f`.
fn tone_w(f: f32, t: usize) -> f32 {
    let df = SAMPLE_RATE_HZ as f32 / NSPS as f32;
    -core::f32::consts::TAU * (f + t as f32 * df) / SAMPLE_RATE_HZ as f32
}

/// The symbol at `start`, `None` if any of its samples is outside `audio`.
fn symbol(audio: &[i16], start: i64) -> Option<&[i16]> {
    (start >= 0 && start as usize + NSPS <= audio.len())
        .then(|| &audio[start as usize..start as usize + NSPS])
}

/// How much of the four tones' power the 16 sync symbols' own tones hold, at start `s0` and carrier `f`: the refinement's score.
fn sync_energy(audio: &[i16], s0: i64, f: f32) -> f32 {
    let (mut on, mut all) = (0.0f32, 0.0f32);
    for (start, pat) in COSTAS {
        for (i, &tone) in pat.iter().enumerate() {
            let Some(x) = symbol(audio, s0 + ((start + i) * NSPS) as i64) else {
                continue;
            };
            for t in 0..4 {
                let p = dft_symbol(x, tone_w(f, t)).norm_sqr();
                all += p;
                if t == tone {
                    on += p;
                }
            }
        }
    }
    on / all.max(1e-9)
}

/// The candidate's start and carrier refined on the audio: the starts within half a row of the cells' (every
/// `opts.ref_step` samples) x the carriers `opts.ref_carriers` either side of the cells' (2.6 Hz apart); the best
/// [`sync_energy`]. Returns `(start sample, carrier Hz, energy)`.
pub fn refine(audio: &[i16], cand: &Ft4CellsCand, opts: &Ft4CellsOptions) -> (i64, f32, f32) {
    let (sc, fc) = (cand.start_sample(), cand.freq_hz());
    let half = super::HOP as i64 / 2;
    let mut best = (f32::MIN, sc, fc);
    let mut ds = -half;
    while ds <= half {
        for k in -opts.ref_carriers..=opts.ref_carriers {
            let f = fc + REF_CARRIER_STEP_HZ * k as f32;
            let e = sync_energy(audio, sc + ds, f);
            if e > best.0 {
                best = (e, sc + ds, f);
            }
        }
        ds += opts.ref_step.max(1);
    }
    (best.1, best.2, best.0)
}

/// The symbol spectra of the frame at start `s0` and carrier `f`, `/1000`-scaled as `symbol_spectra`'s: for each of the 103
/// symbols the DFT at the four tones, with the baseband path's phase reference (the carrier taken off against the slot's sample
/// index, the tones against the index in the symbol), so that the coherent LLR rungs see what they see on a baseband. A symbol
/// outside the audio is zero.
pub fn direct_cs(audio: &[i16], s0: i64, f: f32) -> Vec<Complex<f32>> {
    let n_sym = <Ft4 as FrameLayout>::N_SYMBOLS as usize;
    let ntones = <Ft4 as ModulationParams>::NTONES as usize;
    let mut cs = vec![Complex::new(0.0f32, 0.0); n_sym * ntones];
    let w: [f32; 4] = core::array::from_fn(|t| tone_w(f, t));
    for k in 0..n_sym {
        let start = s0 + (k * NSPS) as i64;
        let Some(x) = symbol(audio, start) else {
            continue;
        };
        // the carrier's phase at `start`, reduced to a turn before it reaches f32 (`f * start` runs to millions of cycles)
        let turns = (f64::from(f) * start as f64 / f64::from(SAMPLE_RATE_HZ)).fract();
        let a = -core::f32::consts::TAU * turns as f32;
        let carrier = Complex::new(a.cos(), a.sin());
        for t in 0..ntones {
            cs[k * ntones + t] = carrier * dft_symbol(x, w[t]) / 1000.0;
        }
    }
    cs
}

/// The sync tones' power of each Costas block (the faithful path's `fine_sync_power_per_block`, from the symbol spectra).
fn sync_block_power(cs: &[Complex<f32>]) -> [f32; 4] {
    core::array::from_fn(|b| {
        let (start, pat) = COSTAS[b];
        pat.iter()
            .enumerate()
            .map(|(i, &tone)| cs[(start + i) * 4 + tone].norm_sqr())
            .sum()
    })
}

/// The decode of one candidate at a time (nothing kept between candidates but the options).
pub struct Ft4CellsWorker {
    opts: Ft4CellsOptions,
}

impl Ft4CellsWorker {
    pub fn new(opts: &Ft4CellsOptions) -> Self {
        Self { opts: *opts }
    }

    /// Refine `cand` on the slot's `audio` (sample 0 = the slot's start), take its symbol spectra, and run the decoder's ladder if
    /// `nsync > opts.nsync_gate`. The result's `freq_hz` is the refined carrier, `dt_sec` the refined start less the FT4 offset, and
    /// `snr_db` WSJT-X's (`ft4_decode.f90`: from `getcandidates4.f90`'s score, read off `snr` at the refined carrier); `NaN` without
    /// a profile. `sync_score` is the refinement's energy ratio (0..1: the sync tones' share of the four tones' power over the 16
    /// sync symbols), not the faithful path's coherent sync score.
    pub fn decode_candidate(
        &mut self,
        audio: &[i16],
        cand: &Ft4CellsCand,
        snr: Option<&Ft4SnrProfile>,
    ) -> Option<DecodeResult> {
        let (s0, f, energy) = refine(audio, cand, &self.opts);
        let cs = direct_cs(audio, s0, f);
        let nsync = sync_quality::<Ft4>(&cs);
        if nsync <= self.opts.nsync_gate {
            return None;
        }
        let refined = SyncCandidate {
            freq_hz: f,
            dt_sec: s0 as f32 / SAMPLE_RATE_HZ as f32 - <Ft4 as FrameLayout>::TX_START_OFFSET_S,
            score: energy,
        };
        let ctx = LadderCtx {
            depth: self.opts.depth,
            strictness: DecodeStrictness::Normal,
            // no earlier decodes: the OSD's skip of a candidate within 20 Hz of one is a multi-pass rule, and this is one pass
            known: &[],
            cand_freq_hz: f,
            ap: &[],
            skip_snr: false,
            skip_llr_nsym_max: false,
            accept: &AcceptAll,
            qso: QsoFreq::Unknown,
            nsync,
            bp_max_iter: BP_MAX_ITER,
            refined: &refined,
            sync_cv: sync_power_cv(&sync_block_power(&cs)),
        };
        let snr_db = snr.map_or(f32::NAN, |p| ft4_snr_db(p.score_at(f)));
        decode_cs_ladder::<Ft4, AcceptAll, _>(&cs, &ctx, |_, _| snr_db)
    }
}
