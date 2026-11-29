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

/// The refinement's grid: `w` (the carrier offset as radians a symbol) and `beta` (the start offset as radians a tone step) each over
/// +-1.6 rad, the cells' +-5.2 Hz and +-144 samples; coarse, then fine around the best.
const W_MAX: f32 = 1.6;
const COARSE_W: i32 = 40;
const COARSE_BETA: i32 = 16;
const FINE: i32 = 10;
const FINE_W_STEP: f32 = 0.004;
const FINE_BETA_STEP: f32 = 0.01;

/// The candidate's start and carrier refined from the phases of its 16 sync symbols (`FT4_CELLS_DESIGN.md` section 11): FT4 keeps its
/// phase across symbols and a symbol is a whole number of cycles of every tone, so at the cells' start and carrier the DFT of sync
/// symbol `k` at its own tone `t_k` (the baseband path's phase reference) reads `phi + w k - beta t_k`, `w = 2 pi dF 576 / fs` for a
/// carrier `dF` off and `beta = 2 pi df tau / fs` for a start `tau` samples late, one `phi` for the whole frame. The `(w, beta)` that
/// make the 16 add up coherently are the offsets. 16 DFTs at one tone each, then arithmetic. Returns `(start sample, carrier Hz,
/// coherence)`, the last the best sum's power over 16 times the symbols' total (0..1).
///
/// A divergence: `sync4d.f90` searches start and carrier by correlation over a grid of hypotheses on a baseband.
pub fn refine(audio: &[i16], cand: &Ft4CellsCand, _opts: &Ft4CellsOptions) -> (i64, f32, f32) {
    let (sc, fc) = (cand.start_sample(), cand.freq_hz());
    let mut z = [(0.0f32, 0.0f32, Complex::new(0.0f32, 0.0)); 16];
    let mut total = 0.0f32;
    let mut n = 0;
    for (start, pat) in COSTAS {
        for (i, &tone) in pat.iter().enumerate() {
            let k = start + i;
            let st = sc + (k * NSPS) as i64;
            let Some(x) = symbol(audio, st) else {
                continue;
            };
            let v = carrier_phase(fc, st) * dft_symbol(x, tone_w(fc, tone));
            total += v.norm_sqr();
            z[n] = (k as f32, tone as f32, v);
            n += 1;
        }
    }
    let z = &z[..n];
    let score = |w: f32, beta: f32| -> f32 {
        z.iter()
            .map(|&(k, t, v)| {
                let a = -(w * k - beta * t);
                v * Complex::new(a.cos(), a.sin())
            })
            .sum::<Complex<f32>>()
            .norm_sqr()
    };
    let mut best = (f32::MIN, 0.0f32, 0.0f32);
    for i in -COARSE_W..=COARSE_W {
        for j in -COARSE_BETA..=COARSE_BETA {
            let (w, beta) = (
                W_MAX * i as f32 / COARSE_W as f32,
                W_MAX * j as f32 / COARSE_BETA as f32,
            );
            let e = score(w, beta);
            if e > best.0 {
                best = (e, w, beta);
            }
        }
    }
    let (w0, b0) = (best.1, best.2);
    for i in -FINE..=FINE {
        for j in -FINE..=FINE {
            let (w, beta) = (w0 + FINE_W_STEP * i as f32, b0 + FINE_BETA_STEP * j as f32);
            let e = score(w, beta);
            if e > best.0 {
                best = (e, w, beta);
            }
        }
    }
    let df_off = best.1 * SAMPLE_RATE_HZ as f32 / (core::f32::consts::TAU * NSPS as f32);
    let tau = best.2 * NSPS as f32 / core::f32::consts::TAU;
    let coherence = best.0 / (16.0 * total).max(1e-12);
    (sc + tau.round() as i64, fc + df_off, coherence)
}

/// `exp(-j 2 pi f start / fs)`: the carrier taken off against the slot's sample index, the phase reduced to a turn before it reaches f32
/// (`f * start` runs to millions of cycles).
fn carrier_phase(f: f32, start: i64) -> Complex<f32> {
    let turns = (f64::from(f) * start as f64 / f64::from(SAMPLE_RATE_HZ)).fract();
    let a = -core::f32::consts::TAU * turns as f32;
    Complex::new(a.cos(), a.sin())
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
        let carrier = carrier_phase(f, start);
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
    /// a profile. `sync_score` is the refinement's coherence (0..1: the power of the 16
    /// sync symbols coherently summed at the refined offsets, over 16 times their total), not the faithful path's coherent sync score.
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
